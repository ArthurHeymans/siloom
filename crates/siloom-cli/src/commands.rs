use clap::{Args, Subcommand};
use siloom_board::{
    BoardProfile, PreflightOptions, PreflightReport, preflight_gowin_cst, preflight_ice40_pcf,
};
use siloom_flow::FlowResult;
use siloom_ir::Netlist;
use siloom_physdb::{Arch, DeviceView, PackedDesign, PlacedRouted};
use siloom_report::{Design, render_html_report};
use siloom_sta::{SdcConstraints, SourceLoc, StaEngine, TimingPath};
use siloom_synth::EquivalenceResult;
use siloom_verify::{Ice40BitDb, verify_gowin_pnr_json, verify_ice40_asc};
use std::fs;
use std::path::Path;
use std::sync::Arc;

#[derive(Debug, Args)]
pub struct PreflightArgs {
    /// Built-in board profile (`tangnano9k`, `mch2022`) or path to a custom board `.toml`.
    #[arg(long)]
    pub board: String,
    /// Path to Gowin `.cst` constraint file (mutually exclusive with `--pcf`).
    #[arg(long)]
    pub cst: Option<String>,
    /// Path to Lattice iCE40 `.pcf` constraint file (mutually exclusive with `--cst`).
    #[arg(long)]
    pub pcf: Option<String>,
    /// Fail if any electrical/board fact remains unchecked (`!report.is_strictly_ok()`).
    #[arg(long)]
    pub strict: bool,
}

#[derive(Debug, Subcommand)]
pub enum VerifyTarget {
    /// Independently decode an iCE40 `.asc` bitstream and prove equivalence vs. Yosys JSON.
    Ice40 {
        #[arg(long)]
        json: String,
        #[arg(long)]
        asc: String,
        #[arg(long)]
        chipdb: String,
        #[arg(long)]
        pcf: String,
        #[arg(long, default_value = "sg48")]
        package: String,
    },
    /// Independently decode Gowin PNR JSON and prove equivalence vs. pre-PnR Yosys JSON.
    Gowin {
        #[arg(long)]
        json: String,
        #[arg(long)]
        pnr_json: String,
        #[arg(long)]
        top: Option<String>,
    },
}

#[derive(Debug, Args)]
pub struct VerifyArgs {
    #[command(subcommand)]
    pub target: VerifyTarget,
}

pub fn load_board_profile(spec: &str) -> FlowResult<BoardProfile> {
    if let Some(profile) = BoardProfile::builtin(spec) {
        return Ok(profile);
    }
    let path = Path::new(spec);
    if path.exists() {
        let raw = fs::read_to_string(path)?;
        return Ok(BoardProfile::from_toml_str(&raw)?);
    }
    Err(format!(
        "unknown board profile `{spec}` (built-ins: {:?}, or pass a .toml file path)",
        BoardProfile::builtin_names()
    )
    .into())
}

pub fn format_preflight_summary(board: &BoardProfile, report: &PreflightReport) {
    println!(
        "siloom preflight ({} / {}): errors={} warnings={} unchecked={} overridden={}",
        board.meta().name,
        board.meta().part,
        report.errors.len(),
        report.warnings.len(),
        report.unchecked.len(),
        report.overridden.len()
    );
    for err in &report.errors {
        eprintln!("  [ERROR {:?}] {}", err.code, err.message);
    }
    for warn in &report.warnings {
        eprintln!("  [WARN  {:?}] {}", warn.code, warn.message);
    }
    for item in &report.unchecked {
        eprintln!("  [UNCHECKED {:?}] {}", item.reason, item.message);
    }
}

pub fn check_board_preflight(
    board_spec: &str,
    constraints_path: &str,
    is_cst: bool,
    strict: bool,
) -> FlowResult<PreflightReport> {
    let profile = load_board_profile(board_spec)?;
    let raw = fs::read_to_string(constraints_path)?;
    let opts = PreflightOptions::default();
    let report = if is_cst {
        preflight_gowin_cst(&profile, &raw, &opts)
    } else {
        preflight_ice40_pcf(&profile, &raw, &opts)
    };
    format_preflight_summary(&profile, &report);
    if !report.is_ok() {
        return Err(format!(
            "board preflight failed with {} error(s)",
            report.errors.len()
        )
        .into());
    }
    if strict && !report.is_strictly_ok() {
        return Err(format!(
            "strict board preflight failed: {} unchecked item(s)",
            report.unchecked.len()
        )
        .into());
    }
    Ok(report)
}

fn format_sources(sources: &[SourceLoc]) -> String {
    if sources.is_empty() {
        String::new()
    } else {
        let joined: Vec<String> = sources.iter().map(ToString::to_string).collect();
        format!(" [{}]", joined.join(", "))
    }
}

fn print_path(idx: usize, path: &TimingPath) {
    let launch = path.launch_clock.as_deref().unwrap_or("<unclocked>");
    let capture = path.capture_clock.as_deref().unwrap_or("<unclocked>");
    let src = format_sources(&path.endpoint_sources);
    println!(
        "  #{}: slack={}ps arrival={}ps required={}ps ({launch} -> {capture}) endpoint={}{src}",
        idx + 1,
        path.slack_ps,
        path.arrival_ps,
        path.required_ps,
        path.endpoint_name
    );
    if idx == 0 {
        for stage in &path.stages {
            let port_str = match (&stage.in_port, &stage.out_port) {
                (Some(i), Some(o)) => format!(" .{i}->.{o}"),
                (None, Some(o)) => format!(" .{o}"),
                (Some(i), None) => format!(" .{i}"),
                (None, None) => String::new(),
            };
            let ssrc = format_sources(&stage.sources);
            println!(
                "      arr={}ps (+{}ps cell, +{}ps wire) {} ({}){port_str}{ssrc}",
                stage.arrival_ps,
                stage.cell_delay_ps,
                stage.wire_delay_ps,
                stage.cell_name,
                stage.cell_kind
            );
        }
    }
}

pub fn print_detailed_timing_report(
    label: &str,
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    sdc: &SdcConstraints,
    max_paths: usize,
) -> FlowResult<()> {
    let mut sta = StaEngine::default();
    let detailed = sta.full_analyze_detailed(db, arch, packed, pr, sdc, max_paths)?;
    println!(
        "siloom {label} timing details: setup_wns={}ps hold_wns={}ps hold_tns={}ps",
        detailed.report.wns_ps, detailed.details.hold_wns_ps, detailed.details.hold_tns_ps
    );
    if !detailed.details.setup_paths.is_empty() {
        println!(
            "siloom {label} top {} worst setup path(s):",
            detailed.details.setup_paths.len()
        );
        for (idx, path) in detailed.details.setup_paths.iter().enumerate() {
            print_path(idx, path);
        }
    }
    if !detailed.details.hold_paths.is_empty() {
        println!(
            "siloom {label} top {} worst hold path(s):",
            detailed.details.hold_paths.len()
        );
        for (idx, path) in detailed.details.hold_paths.iter().enumerate() {
            print_path(idx, path);
        }
    }
    Ok(())
}

pub fn maybe_write_html_report(
    path: Option<&str>,
    db: Arc<dyn DeviceView>,
    arch: Arc<dyn Arch>,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    sdc: &SdcConstraints,
) -> FlowResult<()> {
    let Some(out_path) = path else {
        return Ok(());
    };
    let design = Design::new(db, arch, packed.clone(), pr.clone(), sdc.clone())?;
    let html = render_html_report(&design, 10);
    fs::write(out_path, html)?;
    println!("siloom: wrote HTML report to `{out_path}`");
    Ok(())
}

pub fn run_preflight(args: PreflightArgs) -> FlowResult<()> {
    match (&args.cst, &args.pcf) {
        (Some(cst), None) => {
            check_board_preflight(&args.board, cst, true, args.strict)?;
            Ok(())
        }
        (None, Some(pcf)) => {
            check_board_preflight(&args.board, pcf, false, args.strict)?;
            Ok(())
        }
        (Some(_), Some(_)) => Err("cannot combine --cst and --pcf".into()),
        (None, None) => Err("missing --cst <path> or --pcf <path>".into()),
    }
}

pub fn run_verify(args: VerifyArgs) -> FlowResult<()> {
    match args.target {
        VerifyTarget::Ice40 {
            json,
            asc,
            chipdb,
            pcf,
            package,
        } => {
            let reference = Netlist::from_yosys_json(&fs::read_to_string(&json)?, None)?;
            let asc_txt = fs::read_to_string(&asc)?;
            let chipdb_txt = fs::read_to_string(&chipdb)?;
            let pcf_txt = fs::read_to_string(&pcf)?;
            let db = Ice40BitDb::parse(&chipdb_txt)?;
            let verdict = verify_ice40_asc(&reference, &asc_txt, &db, &pcf_txt, &package, None);
            report_verdict("ice40", &verdict)
        }
        VerifyTarget::Gowin {
            json,
            pnr_json,
            top,
        } => {
            let reference = Netlist::from_yosys_json(&fs::read_to_string(&json)?, None)?;
            let pnr_txt = fs::read_to_string(&pnr_json)?;
            let verdict = verify_gowin_pnr_json(&reference, &pnr_txt, top.as_deref(), None);
            report_verdict("gowin", &verdict)
        }
    }
}

pub fn report_verdict(target: &str, verdict: &siloom_verify::Verdict) -> FlowResult<()> {
    match &verdict.result {
        EquivalenceResult::Verified => {
            println!(
                "siloom verify {target} OK: equivalence verified (coverage={:?})",
                verdict.coverage
            );
            Ok(())
        }
        EquivalenceResult::Counterexample(ce) => {
            Err(format!("siloom verify {target} FAILED: counterexample found ({ce:?})").into())
        }
        EquivalenceResult::NotVerified(reason) => Err(format!(
            "siloom verify {target} NOT VERIFIED ({:?}): {reason}",
            verdict.coverage
        )
        .into()),
    }
}
