//! Command-line argument groups shared by the `ice40` and `gowin` subcommands.

use crate::CliResult;
use clap::{Args, ValueEnum};
use siloom_flow::{Effort, FlowConfig};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, ValueEnum)]
pub(crate) enum EffortArg {
    Fast,
    #[default]
    Default,
    High,
}

impl From<EffortArg> for Effort {
    fn from(value: EffortArg) -> Self {
        match value {
            EffortArg::Fast => Effort::Fast,
            EffortArg::Default => Effort::Default,
            EffortArg::High => Effort::High,
        }
    }
}

/// Design input: a Yosys JSON netlist or SystemVerilog sources.
#[derive(Debug, Args)]
pub(crate) struct SourceArgs {
    /// Path to Yosys JSON netlist (mutually exclusive with `--sv` / `-f` / `-F`).
    #[arg(long)]
    pub(crate) json: Option<String>,
    /// SystemVerilog / Verilog source file(s) (pure-Rust `svlang` frontend).
    #[arg(long = "sv", alias = "verilog")]
    pub(crate) sv: Vec<String>,
    #[command(flatten)]
    pub(crate) rtl: RtlArgs,
}

/// How SystemVerilog sources are found and configured.
#[derive(Debug, Clone, Args)]
pub(crate) struct RtlArgs {
    /// SystemVerilog filelist (`-f`, repeatable).
    #[arg(short = 'f')]
    pub(crate) filelist: Vec<String>,
    /// SystemVerilog relative filelist (`-F`, repeatable).
    #[arg(short = 'F')]
    pub(crate) rel_filelist: Vec<String>,
    /// SystemVerilog preprocessor macro definition (`-D NAME` or `-D NAME=VAL`, repeatable).
    #[arg(short = 'D', long = "define")]
    pub(crate) defines: Vec<String>,
    /// SystemVerilog include search directory (`-I DIR`, repeatable).
    #[arg(short = 'I', long = "incdir")]
    pub(crate) incdirs: Vec<String>,
    /// Top-level SystemVerilog parameter override (`-G NAME=VAL`, repeatable).
    #[arg(short = 'G', long = "param")]
    pub(crate) params: Vec<String>,
    /// Explicit top-level module name.
    #[arg(long)]
    pub(crate) top: Option<String>,
}

impl RtlArgs {
    /// `svlang` driver arguments (`+define+`, `+incdir+`, `-G`, `-f`/`-F` filelists, then `sources`).
    pub(crate) fn sv_args(&self, sources: &[String]) -> Vec<String> {
        let defines = self.defines.iter().map(|d| format!("+define+{d}"));
        let incdirs = self.incdirs.iter().map(|i| format!("+incdir+{i}"));
        let params = self
            .params
            .iter()
            .flat_map(|p| ["-G".to_owned(), p.clone()]);
        let filelists = self.filelist.iter().map(|f| ("-f", f));
        let rel_filelists = self.rel_filelist.iter().map(|f| ("-F", f));
        defines
            .chain(incdirs)
            .chain(params)
            .chain(
                filelists
                    .chain(rel_filelists)
                    .flat_map(|(flag, f)| [flag.to_owned(), f.clone()]),
            )
            .chain(sources.iter().cloned())
            .collect()
    }
}

impl SourceArgs {
    pub(crate) fn sv_args(&self) -> Vec<String> {
        self.rtl.sv_args(&self.sv)
    }

    /// Require exactly one of `--json` or SystemVerilog sources.
    pub(crate) fn validate(&self) -> CliResult<()> {
        let has_sv = !(self.sv.is_empty()
            && self.rtl.filelist.is_empty()
            && self.rtl.rel_filelist.is_empty());
        match (self.json.is_some(), has_sv) {
            (true, true) => Err("cannot combine --json with --sv/--verilog/-f/-F".into()),
            (false, false) => Err("missing --json <path> or --sv <path>".into()),
            _ => Ok(()),
        }
    }
}

/// Synthesis and place-and-route tuning.
#[derive(Debug, Args)]
pub(crate) struct OptArgs {
    /// Search budget. Fast skips post-route refinement (except GW2A long-wire trials in `--fs`-only builds).
    #[arg(long, value_enum, default_value_t = EffortArg::Default)]
    pub(crate) effort: EffortArg,
    /// Worker limit for placement and routing. Does not change the seed budget.
    #[arg(long, default_value_t = 4)]
    pub(crate) threads: usize,
    /// Starting placement seed (defaults to 1).
    #[arg(long)]
    pub(crate) seed: Option<u64>,
}

impl OptArgs {
    pub(crate) fn flow_config(&self) -> FlowConfig {
        FlowConfig::from_effort(self.effort.into(), self.threads).with_seed(self.seed)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub(crate) enum TimingPolicy {
    Report,
    Strict,
    /// Require full STA coverage as well as passing setup and hold slack.
    Signoff,
}

/// Constraints, caching, checks, and reports common to every target.
#[derive(Debug, Args)]
pub(crate) struct RunArgs {
    /// Optional path to `.sdc` timing constraint file.
    #[arg(long)]
    pub(crate) sdc: Option<String>,
    /// Optional `.slmar` binary chip archive cache path.
    #[arg(long)]
    pub(crate) archive: Option<String>,
    /// Optional board profile (built-in name or `.toml` path) for electrical preflight checks.
    #[arg(long)]
    pub(crate) board: Option<String>,
    /// Strict rejects negative setup/hold slack, unmatched clocks and unconstrained captures before emission.
    #[arg(long, value_enum, default_value = "report")]
    pub(crate) timing_policy: TimingPolicy,
    /// Write the final STA summary even when strict timing rejects the design.
    #[arg(long)]
    pub(crate) timing_json: Option<String>,
    /// Write a machine-readable JSON compile summary (cells, pips, timing, runtime).
    #[arg(long)]
    pub(crate) summary_json: Option<String>,
    /// Print the N worst setup/hold timing paths with HDL provenance (0 = off).
    #[arg(long, default_value_t = 0)]
    pub(crate) report_timing: usize,
    /// Optional path to write a self-contained HTML floorplan/timing report.
    #[arg(long)]
    pub(crate) html_report: Option<String>,
    /// Optional path to write an IEEE 1497 SDF 3.0 back-annotation timing file.
    #[arg(long)]
    pub(crate) sdf: Option<String>,
    /// Optional path to write a `.slm` design checkpoint for later restore/inspection.
    #[arg(long)]
    pub(crate) checkpoint_out: Option<String>,
    /// Check synthesis transformations and independently verify the emitted configuration.
    #[arg(long)]
    pub(crate) verify: bool,
}

/// Every file one run reads and writes, so no output can overwrite an input or
/// another output.
#[derive(Default)]
pub(crate) struct Paths {
    inputs: Vec<PathBuf>,
    outputs: Vec<(&'static str, PathBuf)>,
}

impl Paths {
    /// Files named by the arguments every target shares.
    pub(crate) fn new(source: &SourceArgs, run: &RunArgs) -> CliResult<Self> {
        let mut paths = Self::default();
        // A board may be a built-in name instead of a file.
        let board = run.board.as_ref().filter(|p| Path::new(p).is_file());
        for path in [source.json.as_ref(), run.sdc.as_ref(), board]
            .into_iter()
            .flatten()
        {
            paths.input(path);
        }
        let sources = siloom_frontend::sv_input_files(source.sv_args())?;
        paths.inputs.extend(sources);
        for (flag, path) in [
            ("--archive", &run.archive),
            ("--timing-json", &run.timing_json),
            ("--summary-json", &run.summary_json),
            ("--html-report", &run.html_report),
            ("--sdf", &run.sdf),
            ("--checkpoint-out", &run.checkpoint_out),
        ] {
            paths.output(flag, path.as_ref());
        }
        Ok(paths)
    }

    pub(crate) fn input(&mut self, path: impl Into<PathBuf>) {
        self.inputs.push(path.into());
    }

    pub(crate) fn output(&mut self, flag: &'static str, path: Option<impl Into<PathBuf>>) {
        self.outputs.extend(path.map(|p| (flag, p.into())));
    }

    /// Reject an output that names an input or an earlier output.
    pub(crate) fn check(&self) -> CliResult<()> {
        let mut taken: BTreeMap<PathBuf, &Path> = self
            .inputs
            .iter()
            .map(|p| (resolved(p), p.as_path()))
            .collect();
        for (flag, path) in &self.outputs {
            if let Some(other) = taken.insert(resolved(path), path) {
                return Err(format!(
                    "{flag} requires a separate output path from {}",
                    other.display()
                )
                .into());
            }
        }
        Ok(())
    }
}

/// Output files need not exist yet, so resolve their directory instead.
fn resolved(path: &Path) -> PathBuf {
    path.canonicalize().unwrap_or_else(|_| {
        let absolute = std::path::absolute(path).unwrap_or_else(|_| path.to_owned());
        match (absolute.parent(), absolute.file_name()) {
            (Some(dir), Some(file)) => dir
                .canonicalize()
                .unwrap_or_else(|_| dir.to_owned())
                .join(file),
            _ => absolute,
        }
    })
}
