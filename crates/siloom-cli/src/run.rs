//! Steps shared by the `ice40` and `gowin` flows: design loading, place and
//! route with optional physical remapping, emission, and the summary line.

use crate::CliResult;
use crate::args::{OptArgs, RunArgs, SourceArgs, TimingPolicy};
use siloom_flow::{LutOpt, PnrOutcome, maybe_phys_remap, place_route_and_refine_with_gpu};
use siloom_frontend::FrontendOptions;
use siloom_ir::Netlist;
use siloom_pack::{BitstreamEmitter, Packer};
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
/// SystemVerilog input is always optimized (the frontend emits unmapped
/// logic); Yosys JSON only with `--opt` / `--verify-opt`.
pub(crate) fn load_design(
    src: &SourceArgs,
    opt: &OptArgs,
    frontend: FrontendOptions,
) -> CliResult<Netlist> {
    load_design_with_protected(src, opt, frontend, &[])
}

pub(crate) fn load_design_with_protected(
    src: &SourceArgs,
    opt: &OptArgs,
    frontend: FrontendOptions,
    protected_instances: &[String],
) -> CliResult<Netlist> {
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
    let mut flags = opt.opt_flags();
    if src.json.is_none() && !flags.lut_opt.is_enabled() {
        flags.lut_opt = LutOpt::On;
    }
    let out = flags.optimize_with_protected(raw, &lib, protected_instances)?;
    if flags.lut_opt.is_enabled() {
        if out.mode.is_verified() {
            println!("siloom: LUT optimization equivalence verified");
        }
        println!("siloom: LUT count {} → {}", out.before_luts, out.after_luts);
    }
    Ok(out.netlist)
}

/// Parse `--sdc`, or use empty constraints.
pub(crate) fn load_sdc(path: Option<&str>) -> CliResult<SdcConstraints> {
    Ok(match path {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    })
}

/// Result of [`implement`].
pub(crate) enum Emission {
    Emitted(String),
    RejectedByTiming(String),
}

impl Emission {
    pub(crate) fn finish(self, reports: impl FnOnce() -> CliResult<()>) -> CliResult<()> {
        match self {
            Self::Emitted(_) => reports(),
            Self::RejectedByTiming(reason) => match reports() {
                Ok(()) => Err(reason.into()),
                Err(err) => Err(format!("{reason}; diagnostic report failed: {err}").into()),
            },
        }
    }
}

pub(crate) struct Implemented {
    pub(crate) outcome: PnrOutcome,
    /// `Some(accepted)` when `--phys-remap` ran.
    pub(crate) phys_remap: Option<bool>,
    /// Keep a rejected design available for the requested path and HTML reports.
    pub(crate) emission: Emission,
    /// Wall time from packing through writing the output.
    pub(crate) pnr_time: Duration,
}

/// Everything [`implement`] needs about the target.
pub(crate) struct Target<'a> {
    pub(crate) view: &'a dyn DeviceView,
    pub(crate) arch: &'a dyn Arch,
    pub(crate) lib: &'a TechLibrary,
    pub(crate) packer: &'a dyn Packer,
    pub(crate) emitter: &'a dyn BitstreamEmitter,
}

/// Evaluate the final routed design, not an intermediate refinement candidate.
fn timing_rejection(args: &RunArgs, r: &siloom_sta::TimingReport) -> CliResult<Option<String>> {
    let mut violations = Vec::new();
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
        });
        fs::write(path, serde_json::to_string_pretty(&summary)?)?;
    }
    if !violations.is_empty() {
        let message = format!("timing: {}", violations.join("; "));
        match args.timing_policy {
            TimingPolicy::Strict => return Ok(Some(message)),
            TimingPolicy::Report => eprintln!("siloom: warning: {message}"),
        }
    }
    Ok(None)
}

/// Pack, place, route, refine, optionally remap, then emit to `output`.
pub(crate) fn implement(
    target: &Target<'_>,
    netlist: &Netlist,
    sdc: &SdcConstraints,
    opt: &OptArgs,
    run: &RunArgs,
    output: &str,
) -> CliResult<Implemented> {
    let t_pnr = Instant::now();
    let Target {
        view,
        arch,
        lib,
        packer,
        emitter,
    } = *target;
    let packed = packer.pack(netlist, view)?;
    let effort = opt.effort.into();
    let mut outcome = place_route_and_refine_with_gpu(
        view,
        arch,
        packed,
        lib.clone(),
        sdc,
        effort,
        opt.threads,
        opt.gpu,
    )?;
    let flags = opt.opt_flags();
    let accepted = maybe_phys_remap(
        view,
        arch,
        packer,
        netlist,
        lib,
        sdc,
        &flags,
        effort,
        opt.threads,
        &mut outcome,
    )?;
    for msg in &outcome.diagnostics {
        eprintln!("siloom: {msg}");
    }
    for msg in &outcome.internal_errors {
        eprintln!("siloom: internal error (please report): {msg}");
    }
    let emission = if let Some(reason) = timing_rejection(run, &outcome.report)? {
        Emission::RejectedByTiming(reason)
    } else {
        let config = emitter.emit_config(view, &outcome.legal)?;
        fs::write(output, &config)?;
        Emission::Emitted(config)
    };
    Ok(Implemented {
        outcome,
        phys_remap: flags.phys_remap.then_some(accepted),
        emission,
        pnr_time: t_pnr.elapsed(),
    })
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
