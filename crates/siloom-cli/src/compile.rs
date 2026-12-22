//! The compile pipeline: map a design, then place, route and refine it.
//!
//! The `siloom` binary, `cargo xtask bench` and the end-to-end tests all go
//! through here, so a benchmark measures the flow that users get. Reading
//! files, timing policy, emission and printing stay with the caller.

use crate::targets::refine_gowin_enables;
use siloom_arch_gowin::{GowinArch, GowinCst, GowinDb, GowinPacker, promote_global_clocks};
use siloom_arch_ice40::{Ice40Arch, Ice40Device, Ice40Packer, Ice40Pcf};
use siloom_flow::{
    Effort, FlowConfig, FlowError, LutOpt, OptOutcome, PnrOutcome, maybe_phys_remap,
    place_route_and_refine_with_config,
};
use siloom_ir::Netlist;
use siloom_pack::{PackError, Packer};
use siloom_physdb::{Arch, DeviceView};
use siloom_sta::SdcConstraints;
use siloom_synth::TechLibrary;
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Debug, thiserror::Error)]
pub enum CompileError {
    #[error(transparent)]
    Pack(#[from] PackError),
    #[error(transparent)]
    Flow(#[from] FlowError),
    /// Neither clock routing alternative worked.
    #[error("{direct}; with buffered global clocks: {buffered}")]
    Clocks {
        direct: Box<CompileError>,
        buffered: Box<CompileError>,
    },
}

/// A design as it enters the pipeline.
pub enum Input {
    /// Elaborated RTL, still to be mapped to the target's LUTs.
    Rtl(Netlist),
    /// Technology-mapped netlist (e.g. from Yosys), kept as supplied.
    Mapped(Netlist),
}

/// Map RTL to `lib`; with `verify`, prove every step. Cells matching
/// `protected` instance names are left alone.
pub fn map(
    input: Input,
    lib: &TechLibrary,
    protected: &[String],
    effort: Effort,
    verify: bool,
) -> Result<OptOutcome, CompileError> {
    let (mode, netlist) = match input {
        Input::Mapped(netlist) => (LutOpt::Off, netlist),
        Input::Rtl(netlist) if verify => (LutOpt::OnVerified, netlist),
        Input::Rtl(netlist) => (LutOpt::On, netlist),
    };
    Ok(mode.optimize_with_protected(netlist, lib, protected, effort)?)
}

/// A placed and routed design, before timing policy and emission.
pub struct Implementation {
    pub outcome: PnrOutcome,
    /// Whether a physical remap won, if one was considered.
    pub phys_remap: Option<bool>,
    /// Wall time from packing through the last refinement.
    pub elapsed: Duration,
}

pub struct Ice40Target<'a> {
    pub device: &'a Ice40Device,
    /// `device` itself or its archive.
    pub view: &'a dyn DeviceView,
    pub lib: &'a TechLibrary,
    pub pcf: &'a Ice40Pcf,
}

impl Ice40Target<'_> {
    pub fn implement(
        &self,
        design: &OptOutcome,
        sdc: &SdcConstraints,
        config: FlowConfig,
    ) -> Result<Implementation, CompileError> {
        let flow = Flow {
            view: self.view,
            arch: &Ice40Arch::for_device(self.device),
            lib: self.lib,
            packer: &Ice40Packer {
                device: self.device,
                pcf: self.pcf,
            },
            sdc,
            config,
        };
        let started = Instant::now();
        let outcome = flow.route(&design.netlist)?;
        flow.remap(design, &design.netlist, outcome, started)
    }
}

/// Which long-wire links the emitted configuration can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GowinLinks {
    /// Fabric routing only: external packers do not model the fixed links.
    Fabric,
    /// Also try LW0 and LW1 for a large register-enable bank.
    LongWires,
}

pub struct GowinTarget<'a> {
    pub device: Arc<dyn GowinDb>,
    pub lib: &'a TechLibrary,
    pub cst: &'a GowinCst,
    pub links: GowinLinks,
}

impl GowinTarget<'_> {
    /// Also returns the device view that the winning route uses. Timing,
    /// verification and emission must use that view.
    pub fn implement(
        &self,
        design: &OptOutcome,
        sdc: &SdcConstraints,
        config: FlowConfig,
    ) -> Result<(Implementation, Arc<dyn GowinDb>), CompileError> {
        let device = self.device.as_ref();
        let arch = GowinArch::from_device(device);
        let flow = Flow {
            view: device,
            arch: &arch,
            lib: self.lib,
            packer: &GowinPacker {
                device,
                cst: self.cst,
            },
            sdc,
            config,
        };
        let mut buffered = design.netlist.clone();
        let promoted = promote_global_clocks(device, &mut buffered)? > 0;
        let started = Instant::now();
        let direct = flow.route(&design.netlist);
        let (netlist, outcome) = if promoted {
            flow.compare_buffered_clocks(&design.netlist, direct, &buffered)?
        } else {
            (&design.netlist, direct?)
        };
        let mut done = flow.remap(design, netlist, outcome, started)?;
        let view = match self.links {
            GowinLinks::Fabric => self.device.clone(),
            GowinLinks::LongWires => refine_gowin_enables(
                self.device.clone(),
                &mut done.outcome,
                &arch,
                sdc,
                config.threads,
            ),
        };
        done.elapsed = started.elapsed();
        Ok((done, view))
    }
}

/// What every candidate of one run shares.
struct Flow<'a> {
    view: &'a dyn DeviceView,
    arch: &'a dyn Arch,
    lib: &'a TechLibrary,
    packer: &'a dyn Packer,
    sdc: &'a SdcConstraints,
    config: FlowConfig,
}

impl Flow<'_> {
    fn route(&self, netlist: &Netlist) -> Result<PnrOutcome, CompileError> {
        let packed = self.packer.pack(netlist, self.view)?;
        Ok(place_route_and_refine_with_config(
            self.view,
            self.arch,
            packed,
            self.lib.clone(),
            self.sdc,
            self.config,
        )?)
    }

    /// Clock-capable pads can already reach global spines directly, so compare
    /// actual routes instead of forcing a quadrant buffer based on fanout.
    fn compare_buffered_clocks<'n>(
        &self,
        direct_nl: &'n Netlist,
        direct: Result<PnrOutcome, CompileError>,
        buffered_nl: &'n Netlist,
    ) -> Result<(&'n Netlist, PnrOutcome), CompileError> {
        let buffered = self.route(buffered_nl);
        match (direct, buffered) {
            (Ok(mut direct), Ok(mut buffered)) => {
                if buffered.improves_on(&direct) {
                    buffered.internal_errors.extend(direct.internal_errors);
                    let note = "selected buffered global clocks";
                    buffered.diagnostics.push(note.into());
                    Ok((buffered_nl, buffered))
                } else {
                    direct.internal_errors.extend(buffered.internal_errors);
                    let note = "kept direct clock routing";
                    direct.diagnostics.push(note.into());
                    Ok((direct_nl, direct))
                }
            }
            (Err(err), Ok(mut buffered)) => {
                buffered.diagnostics.extend([
                    format!("unbuffered clock route failed: {err}"),
                    "selected buffered global clocks".into(),
                ]);
                Ok((buffered_nl, buffered))
            }
            (Ok(mut direct), Err(err)) => {
                let note = format!("buffered clock candidate failed: {err}");
                direct.diagnostics.push(note);
                Ok((direct_nl, direct))
            }
            (Err(direct), Err(buffered)) => Err(CompileError::Clocks {
                direct: Box::new(direct),
                buffered: Box::new(buffered),
            }),
        }
    }

    /// Try remapping the critical cones of the winning netlist.
    fn remap(
        &self,
        design: &OptOutcome,
        netlist: &Netlist,
        mut outcome: PnrOutcome,
        started: Instant,
    ) -> Result<Implementation, CompileError> {
        let accepted = maybe_phys_remap(
            self.view,
            self.arch,
            self.packer,
            netlist,
            self.lib,
            self.sdc,
            design.mode,
            self.config,
            &mut outcome,
        )?;
        let considered = design.mode.is_enabled() && self.config.effort != Effort::Fast;
        Ok(Implementation {
            outcome,
            phys_remap: considered.then_some(accepted),
            elapsed: started.elapsed(),
        })
    }
}
