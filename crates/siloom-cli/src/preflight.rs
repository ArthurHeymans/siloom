//! `siloom preflight` and the `--board` check run before implementation.

use crate::CliResult;
use clap::Args;
use siloom_board::{
    BoardProfile, PreflightOptions, PreflightReport, preflight_gowin_cst, preflight_ice40_pcf,
};
use siloom_ir::TopPort;
use std::fs;

#[derive(Debug, Args)]
pub(crate) struct PreflightArgs {
    /// Built-in board profile (`tangnano9k`, `mch2022`) or path to a custom board `.toml`.
    #[arg(long)]
    pub(crate) board: String,
    /// Path to Gowin `.cst` constraint file (mutually exclusive with `--pcf`).
    #[arg(long)]
    pub(crate) cst: Option<String>,
    /// Path to Lattice iCE40 `.pcf` constraint file (mutually exclusive with `--cst`).
    #[arg(long)]
    pub(crate) pcf: Option<String>,
    /// Fail if any electrical/board fact remains unchecked (`!report.is_strictly_ok()`).
    #[arg(long)]
    pub(crate) strict: bool,
}

/// Pin-constraint file format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Constraints<'a> {
    /// Gowin `.cst`.
    Cst,
    /// Lattice iCE40 `.pcf`, bound to the design's top ports when given.
    Pcf(Option<&'a [TopPort]>),
}

pub(crate) fn run(args: PreflightArgs) -> CliResult<()> {
    match (&args.cst, &args.pcf) {
        (Some(cst), None) => check_board(&args.board, cst, Constraints::Cst, args.strict),
        (None, Some(pcf)) => check_board(&args.board, pcf, Constraints::Pcf(None), args.strict),
        (Some(_), Some(_)) => Err("cannot combine --cst and --pcf".into()),
        (None, None) => Err("missing --cst <path> or --pcf <path>".into()),
    }
}

/// Check `constraints_path` against board profile `board_spec`, print the
/// findings, and fail on errors (or, with `strict`, on unchecked facts).
pub(crate) fn check_board(
    board_spec: &str,
    constraints_path: &str,
    format: Constraints,
    strict: bool,
) -> CliResult<()> {
    let profile = BoardProfile::resolve(board_spec)?;
    let raw = fs::read_to_string(constraints_path)?;
    let opts = PreflightOptions::default();
    let report = match format {
        Constraints::Cst => preflight_gowin_cst(&profile, &raw, &opts),
        Constraints::Pcf(top_ports) => {
            let top_port_bits =
                top_ports.map(|tps| tps.iter().flat_map(TopPort::bit_names).collect());
            preflight_ice40_pcf(&profile, &raw, top_port_bits, &opts)
        }
    };
    print_report(&profile, &report);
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
    Ok(())
}

fn print_report(board: &BoardProfile, report: &PreflightReport) {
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
