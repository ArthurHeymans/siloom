//! Standalone synthesis subcommand (`siloom synth`) targeting Xilinx UNISIM
//! structural Verilog for Vivado handoff (`read_verilog` + `link_design`).

use crate::args::SourceArgs;
use clap::{Args, ValueEnum};
use siloom_arch_interchange::{
    XilinxCarryKind, emit_xilinx_verilog, lower_generic_to_xilinx_with_carry, xilinx_tech_library,
};
use siloom_flow::FlowResult;
use siloom_frontend::{FrontendOptions, TargetCapabilities, elaborate_sv_args};
use siloom_ir::Netlist;
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass,
};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::Instant;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(crate) enum SynthTarget {
    /// Xilinx 7-Series / UltraScale+ / Versal UNISIM (`LUT1..6`, `FDRE/SE/CE/PE`).
    #[default]
    Xilinx,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(crate) enum CarryArg {
    /// UltraScale / UltraScale+ / Versal `CARRY8` chains.
    #[default]
    Carry8,
    /// Xilinx 7-Series `CARRY4` chains.
    Carry4,
    /// Disable carry-chain inference (map arithmetic through LUTs).
    None,
}

#[derive(Debug, Args)]
pub(crate) struct SynthArgs {
    #[command(flatten)]
    pub(crate) source: SourceArgs,
    /// Target primitive library.
    #[arg(long, value_enum, default_value_t = SynthTarget::Xilinx)]
    pub(crate) target: SynthTarget,
    /// Carry-chain primitive for arithmetic (`carry8` for US+/Versal, `carry4` for 7-Series, `none` for LUT-only).
    #[arg(long, value_enum, default_value_t = CarryArg::Carry8)]
    pub(crate) carry: CarryArg,
    /// Preprocessor define (`NAME` or `NAME=VALUE`, repeatable).
    #[arg(short = 'D', long = "define")]
    pub(crate) defines: Vec<String>,
    /// Extra `` `include `` search directory (repeatable).
    #[arg(short = 'I', long = "include")]
    pub(crate) include_dirs: Vec<PathBuf>,
    /// Maximum memory depth (words) to blast into registers.
    #[arg(long, default_value_t = 256)]
    pub(crate) blast_memories_up_to: usize,
    /// Preserve named module(s) as opaque black-box instances (repeatable; e.g. SRAM/BRAM wrappers).
    #[arg(long = "blackbox")]
    pub(crate) blackbox: Vec<String>,
    /// Fail closed on undriven internal signals instead of tying them to `1'b0`.
    #[arg(long)]
    pub(crate) strict_undriven: bool,
    /// Run AIG K-LUT optimization (`LUT1..6` for Xilinx).
    #[arg(long)]
    pub(crate) opt: bool,
    /// Run AIG K-LUT optimization and prove combinational equivalence via `ConeEquivOracle`.
    #[arg(long)]
    pub(crate) verify_opt: bool,
    /// Path to write structural Verilog-2001 netlist for Vivado (`read_verilog`).
    #[arg(short = 'o', long = "out-verilog")]
    pub(crate) out_verilog: Option<String>,
}

pub(crate) fn run(args: SynthArgs) -> FlowResult<()> {
    args.source.validate()?;
    let t0 = Instant::now();

    let mut opts = FrontendOptions {
        single_unit: true,
        top: args.source.top.clone(),
        include_dirs: args.include_dirs.clone(),
        blast_memories_up_to: args.blast_memories_up_to,
        black_box_modules: args.blackbox.clone(),
        allow_undriven_zero: !args.strict_undriven,
        target: TargetCapabilities {
            alu_carry_chains: args.carry != CarryArg::None,
            extended_dffs: true,
            ..TargetCapabilities::default()
        },
        ..FrontendOptions::default()
    };
    for raw in &args.defines {
        match raw.split_once('=') {
            Some((k, v)) => opts.defines.push((k.to_owned(), Some(v.to_owned()))),
            None => opts.defines.push((raw.clone(), None)),
        }
    }

    let generic_nl = if let Some(ref json_path) = args.source.json {
        let json = std::fs::read_to_string(json_path)?;
        Netlist::from_yosys_json(&json, args.source.top.as_deref())?
    } else {
        elaborate_sv_args(args.source.sv_args(), &opts)?
    };
    let t_fe = t0.elapsed();

    let carry_kind = match args.carry {
        CarryArg::Carry4 => XilinxCarryKind::Carry4,
        CarryArg::Carry8 | CarryArg::None => XilinxCarryKind::Carry8,
    };
    let (mut nl, lib) = match args.target {
        SynthTarget::Xilinx => (
            lower_generic_to_xilinx_with_carry(&generic_nl, carry_kind)?,
            xilinx_tech_library(),
        ),
    };

    let mut verify_status = "skipped";
    if args.opt || args.verify_opt {
        let reference = args.verify_opt.then(|| nl.clone());
        AigLutMapper::with_library(lib.clone()).run(&mut nl)?;
        if let Some(ref orig) = reference {
            match ConeEquivOracle::default()
                .with_library(lib)
                .check_combinational(orig, &nl)
            {
                EquivalenceResult::Verified => verify_status = "verified",
                EquivalenceResult::Counterexample(ce) => {
                    return Err(format!("--verify-opt failed (counterexample): {ce}").into());
                }
                EquivalenceResult::NotVerified(reason) => {
                    return Err(format!("--verify-opt not verified: {reason}").into());
                }
            }
        }
    }
    let t_opt = t0.elapsed();

    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for cell in &nl.cells {
        *counts.entry(nl.interner.resolve(cell.kind)).or_default() += 1;
    }

    if let Some(ref out_path) = args.out_verilog {
        let verilog = match args.target {
            SynthTarget::Xilinx => emit_xilinx_verilog(&nl)?,
        };
        std::fs::write(out_path, verilog)?;
        println!("wrote structural Verilog: {out_path}");
    }

    println!(
        "synth ({:?}): top={} ports={} nets={} cells={} (fe={:.2?}, total={:.2?}, verify_opt={})",
        args.target,
        nl.top_module,
        nl.top_ports.len(),
        nl.nets.len(),
        nl.cells.len(),
        t_fe,
        t_opt,
        verify_status
    );
    for (kind, count) in counts {
        println!("  {kind:<12} {count}");
    }
    Ok(())
}
