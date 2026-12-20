//! Steps shared by the `ice40` and `gowin` flows: design loading, place and
//! route with optional physical remapping, emission, and the summary line.

use crate::CliResult;
use crate::args::{OptArgs, RunArgs, SourceArgs, TimingPolicy};
use siloom_flow::{
    Effort, FlowConfig, LutOpt, OptOutcome, PnrOutcome, maybe_phys_remap,
    place_route_and_refine_with_config,
};
use siloom_frontend::FrontendOptions;
use siloom_ir::Netlist;
use siloom_pack::Packer;
use siloom_physdb::{Arch, DeviceView};
use siloom_sta::SdcConstraints;
use siloom_synth::TechLibrary;
use std::fs;
use std::time::{Duration, Instant};

/// How the device database was obtained for this run (`--archive`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ArchiveUse {
    TextOnly,
    Hit,
    Rebuilt,
}

impl std::fmt::Display for ArchiveUse {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::TextOnly => "text",
            Self::Hit => "archive-hit",
            Self::Rebuilt => "archive-rebuilt",
        })
    }
}

/// Load the design from Yosys JSON or SystemVerilog and run LUT optimization.
///
/// Map RTL, but preserve technology-mapped JSON as supplied.
pub(crate) fn load_design(
    src: &SourceArgs,
    run: &RunArgs,
    effort: Effort,
    frontend: FrontendOptions,
    protected_instances: &[String],
) -> CliResult<OptOutcome> {
    let lib = frontend.lib.clone();
    let raw = match &src.json {
        Some(path) => Netlist::from_yosys_json(&fs::read_to_string(path)?, None)?,
        None => {
            let opts = FrontendOptions {
                top: src.top.clone(),
                ..frontend
            };
            siloom_frontend::elaborate_sv_args(src.sv_args(), &opts)?
        }
    };
    let mode = match (&src.json, run.verify) {
        (Some(_), _) => LutOpt::Off,
        (None, true) => LutOpt::OnVerified,
        (None, false) => LutOpt::On,
    };
    let out = mode.optimize_with_protected(raw, &lib, protected_instances, effort)?;
    if mode.is_enabled() {
        if out.mode.is_verified() {
            println!("siloom: LUT optimization equivalence verified");
        }
        println!("siloom: LUT count {} → {}", out.before_luts, out.after_luts);
    }
    Ok(out)
}

/// Explicit archives are user outputs. Implicit caches are best effort.
pub(crate) fn archive_path(target: &str, digest: u64) -> Option<String> {
    let dir = siloom_route::cache_dir()?.join("devices");
    fs::create_dir_all(&dir).ok()?;
    dir.join(format!("{target}-{digest:016x}.slmar"))
        .into_os_string()
        .into_string()
        .ok()
}

/// Parse `--sdc`, or use empty constraints.
pub(crate) fn load_sdc(path: Option<&str>) -> CliResult<SdcConstraints> {
    Ok(match path {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    })
}

/// Result of [`Routed::emit`].
pub(crate) enum Emission {
    Emitted,
    RejectedByTiming(String),
}

impl Emission {
    pub(crate) fn finish(self, reports: impl FnOnce() -> CliResult<()>) -> CliResult<()> {
        match self {
            Self::Emitted => reports(),
            Self::RejectedByTiming(reason) => match reports() {
                Ok(()) => Err(reason.into()),
                Err(err) => Err(format!("{reason}; diagnostic report failed: {err}").into()),
            },
        }
    }
}

pub(crate) struct Implemented {
    pub(crate) outcome: PnrOutcome,
    /// Whether a physical remap won, if considered.
    pub(crate) phys_remap: Option<bool>,
    /// Keep a rejected design available for the requested path and HTML reports.
    pub(crate) emission: Emission,
    /// Wall time from packing through writing the output.
    pub(crate) pnr_time: Duration,
}

/// Device and architecture inputs for [`route`].
pub(crate) struct Target<'a> {
    pub(crate) view: &'a dyn DeviceView,
    pub(crate) arch: &'a dyn Arch,
    pub(crate) lib: &'a TechLibrary,
    pub(crate) packer: &'a dyn Packer,
    pub(crate) buffered: Option<&'a Netlist>,
}

/// Evaluate the final routed design, not an intermediate refinement candidate.
fn timing_rejection(
    args: &RunArgs,
    outcome: &PnrOutcome,
    view: &dyn DeviceView,
    arch: &dyn Arch,
    sdc: &SdcConstraints,
) -> CliResult<Option<String>> {
    let r = &outcome.report;
    let mut violations = Vec::new();
    let mut gaps = Vec::new();
    let coverage = if args.timing_json.is_some() || args.timing_policy == TimingPolicy::Signoff {
        let legal = &outcome.legal;
        let audit = siloom_sta::StaEngine::default().full_analyze_detailed(
            view,
            arch,
            legal.packed(),
            legal.pr(),
            sdc,
            0,
        )?;
        if audit.report != *r {
            gaps.push("full timing analysis differs from the routed report".to_owned());
        }
        let coverage = audit.details.coverage;
        if coverage.setup_checks == 0 || coverage.hold_checks == 0 {
            gaps.push(format!(
                "{} setup and {} hold checks",
                coverage.setup_checks, coverage.hold_checks
            ));
        }
        for (n, label) in [
            (coverage.estimated_arcs.len(), "estimated timing arcs"),
            (coverage.unconstrained.len(), "unconstrained timing checks"),
            (coverage.unused_exceptions.len(), "unused path exceptions"),
            (coverage.incomplete_io.len(), "incomplete I/O constraints"),
        ] {
            if n != 0 {
                gaps.push(format!("{n} {label}"));
            }
        }
        Some(coverage)
    } else {
        None
    };
    if args.timing_policy == TimingPolicy::Signoff {
        violations.extend(gaps.iter().cloned());
    }
    for (number, bound) in &r.bus_skew {
        if bound.slack_ps < 0 {
            violations.push(format!("bus skew #{number} slack {} ps", bound.slack_ps));
        }
    }
    if r.wns_ps < 0 {
        violations.push(format!("setup slack {} ps", r.wns_ps));
    }
    if r.whs_ps < 0 {
        violations.push(format!("hold slack {} ps", r.whs_ps));
    }
    if r.unconstrained_endpoints != 0 {
        violations.push(format!(
            "{} unconstrained endpoints",
            r.unconstrained_endpoints
        ));
    }
    if !r.unmatched_clocks.is_empty() {
        violations.push(format!(
            "unmatched clocks: {}",
            r.unmatched_clocks.join(", ")
        ));
    }
    if let Some(path) = &args.timing_json {
        // Exclude internal sink maps: their keys are netlist-local pin IDs.
        let summary = serde_json::json!({
            "wns_ps": r.wns_ps, "whs_ps": r.whs_ps,
            "fmax_mhz": r.fmax_mhz, "reg_to_reg_fmax_mhz": r.reg_to_reg_fmax_mhz,
            "clock_domains": r.clock_domains, "derived_clocks": r.derived_clocks,
            "unconstrained_endpoints": r.unconstrained_endpoints,
            "unmatched_clocks": r.unmatched_clocks, "violations": violations,
            "estimated_timing_arcs": r.estimated_timing_arcs, "coverage": coverage, "coverage_gaps": gaps,
            "bus_skew": r.bus_skew,
        });
        fs::write(path, serde_json::to_string_pretty(&summary)?)?;
    }
    if !violations.is_empty() {
        let message = format!("timing: {}", violations.join("; "));
        match args.timing_policy {
            TimingPolicy::Strict | TimingPolicy::Signoff => return Ok(Some(message)),
            TimingPolicy::Report => eprintln!("siloom: warning: {message}"),
        }
    }
    Ok(None)
}

/// Targets may refine the routed result before timing policy and emission.
pub(crate) struct Routed {
    pub(crate) outcome: PnrOutcome,
    phys_remap: Option<bool>,
    started: Instant,
}

pub(crate) fn route(
    target: &Target<'_>,
    design: &OptOutcome,
    sdc: &SdcConstraints,
    opt: &OptArgs,
) -> CliResult<Routed> {
    let t_pnr = Instant::now();
    let Target {
        view,
        arch,
        lib,
        packer,
        buffered,
    } = *target;
    let effort = Effort::from(opt.effort);
    let flow_cfg = FlowConfig::from_effort(effort, opt.threads).with_seed(opt.seed);
    let route = |nl: &Netlist| -> CliResult<PnrOutcome> {
        let packed = packer.pack(nl, view)?;
        Ok(place_route_and_refine_with_config(
            view,
            arch,
            packed,
            lib.clone(),
            sdc,
            flow_cfg,
        )?)
    };
    let mut netlist = &design.netlist;
    let mut baseline = route(netlist);
    // Clock-capable pads can already reach global spines directly. Compare
    // actual routes rather than forcing a quadrant buffer based on fanout.
    if let Some(alt) = buffered {
        match route(alt) {
            Ok(mut candidate) => {
                if baseline
                    .as_ref()
                    .ok()
                    .is_none_or(|base| candidate.improves_on(base))
                {
                    match baseline {
                        Ok(base) => candidate.internal_errors.extend(base.internal_errors),
                        Err(err) => candidate
                            .diagnostics
                            .push(format!("unbuffered clock route failed: {err}")),
                    }
                    candidate
                        .diagnostics
                        .push("selected buffered global clocks".into());
                    netlist = alt;
                    baseline = Ok(candidate);
                } else if let Ok(base) = &mut baseline {
                    base.internal_errors.extend(candidate.internal_errors);
                    base.diagnostics.push("kept direct clock routing".into());
                }
            }
            Err(err) => eprintln!("siloom: buffered clock candidate failed: {err}"),
        }
    }
    let mut outcome = baseline?;
    let accepted = maybe_phys_remap(
        view,
        arch,
        packer,
        netlist,
        lib,
        sdc,
        design.mode,
        effort,
        opt.threads,
        &mut outcome,
    )?;
    Ok(Routed {
        outcome,
        phys_remap: (design.mode.is_enabled() && effort != Effort::Fast).then_some(accepted),
        started: t_pnr,
    })
}

impl Routed {
    pub(crate) fn emit(
        self,
        run: &RunArgs,
        view: &dyn DeviceView,
        arch: &dyn Arch,
        sdc: &SdcConstraints,
        emit: impl FnOnce(&siloom_physdb::LegalDesign) -> CliResult<()>,
    ) -> CliResult<Implemented> {
        let Self {
            outcome,
            phys_remap,
            started,
        } = self;
        for msg in &outcome.diagnostics {
            eprintln!("siloom: {msg}");
        }
        for msg in &outcome.internal_errors {
            eprintln!("siloom: internal error (please report): {msg}");
        }
        let emission = if let Some(reason) = timing_rejection(run, &outcome, view, arch, sdc)? {
            Emission::RejectedByTiming(reason)
        } else {
            emit(&outcome.legal)?;
            Emission::Emitted
        };
        Ok(Implemented {
            outcome,
            phys_remap,
            emission,
            pnr_time: started.elapsed(),
        })
    }
}

/// Print the one-line `siloom <target> OK: ...` summary.
///
/// `device` and `db_load` are target-specific `key=value` fields describing
/// the device and how long loading its database took.
pub(crate) fn print_summary(
    target: &str,
    device: &str,
    db_load: &str,
    run: &Implemented,
    archive_use: ArchiveUse,
    started: Instant,
) {
    let o = &run.outcome;
    let r = &o.report;
    let phys_remap = match run.phys_remap {
        Some(true) => " phys_remap=yes",
        Some(false) => " phys_remap=no",
        None => "",
    };
    let clocks = if r.clock_domains.is_empty() {
        String::new()
    } else {
        let items: Vec<String> = r
            .clock_domains
            .iter()
            .map(|(name, d)| format!("{name}:{}MHz(wns={}ps)", d.fmax_mhz, d.wns_ps))
            .collect();
        format!(" clocks=[{}]", items.join(", "))
    };
    let derived_clocks = if r.derived_clocks.is_empty() {
        String::new()
    } else {
        format!(" derived_clocks={}", r.derived_clocks.len())
    };
    println!(
        "siloom {target} OK: {device} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{phys_remap} wns={}ps whs={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}){clocks} unconstrained={} unmatched_clocks={:?}{derived_clocks} device={archive_use} {db_load} place={}ms route={}ms(iters={},pops={}) sta={}ms refine={}ms pnr={}ms total={}ms",
        o.packed().netlist.cells.len(),
        o.packed().netlist.nets.len(),
        o.pr().total_pips(),
        o.hpwl,
        o.pin_swaps,
        if o.td_place { "yes" } else { "no" },
        r.wns_ps,
        r.whs_ps,
        r.fmax_mhz,
        r.reg_to_reg_fmax_mhz,
        o.initial_reg_fmax,
        o.initial_wns,
        o.td_passes,
        r.unconstrained_endpoints,
        r.unmatched_clocks,
        o.timings.place_ms,
        o.timings.route_ms,
        o.route_stats.iterations,
        o.route_stats.heap_pops,
        o.timings.sta_ms,
        o.timings.refine_ms,
        run.pnr_time.as_millis(),
        started.elapsed().as_millis()
    );
}

pub(crate) fn write_summary_json(
    path: &str,
    target: &str,
    meta: &siloom_physdb::DeviceMeta,
    run: &Implemented,
    started: Instant,
) -> CliResult<()> {
    let o = &run.outcome;
    let r = &o.report;
    let summary = serde_json::json!({
        "target": target,
        "part": meta.part,
        "package": meta.package,
        "speed_grade": meta.speed_grade,
        "cells": o.packed().netlist.cells.len(),
        "nets": o.packed().netlist.nets.len(),
        "pips": o.pr().total_pips(),
        "hpwl": o.hpwl,
        "pin_swaps": o.pin_swaps,
        "td_place": o.td_place,
        "td_passes": o.td_passes,
        "phys_remap": run.phys_remap,
        "wns_ps": r.wns_ps,
        "whs_ps": r.whs_ps,
        "fmax_mhz": r.fmax_mhz,
        "reg_to_reg_fmax_mhz": r.reg_to_reg_fmax_mhz,
        "initial_reg_fmax_mhz": o.initial_reg_fmax,
        "initial_wns_ps": o.initial_wns,
        "unconstrained_endpoints": r.unconstrained_endpoints,
        "unmatched_clocks": r.unmatched_clocks,
        "estimated_timing_arcs": r.estimated_timing_arcs,
        "place_ms": o.timings.place_ms,
        "route_ms": o.timings.route_ms,
        "sta_ms": o.timings.sta_ms,
        "refine_ms": o.timings.refine_ms,
        "pnr_ms": run.pnr_time.as_millis(),
        "total_ms": started.elapsed().as_millis(),
    });
    let json = serde_json::to_string_pretty(&summary)?;
    std::fs::write(path, json)?;
    Ok(())
}
