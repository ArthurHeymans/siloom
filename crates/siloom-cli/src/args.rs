//! Command-line argument groups shared by the `ice40` and `gowin` subcommands.

use crate::CliResult;
use clap::{Args, ValueEnum};
use siloom_flow::{Effort, LutOpt, OptFlags};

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
    /// SystemVerilog filelist (`-f`, repeatable).
    #[arg(short = 'f')]
    pub(crate) filelist: Vec<String>,
    /// SystemVerilog relative filelist (`-F`, repeatable).
    #[arg(short = 'F')]
    pub(crate) rel_filelist: Vec<String>,
    /// Explicit top-level module name for `--sv`.
    #[arg(long)]
    pub(crate) top: Option<String>,
}

impl SourceArgs {
    /// `svlang` driver arguments (`-f`/`-F` filelists, then source files).
    pub(crate) fn sv_args(&self) -> Vec<String> {
        let filelists = self.filelist.iter().map(|f| ("-f", f));
        let rel_filelists = self.rel_filelist.iter().map(|f| ("-F", f));
        filelists
            .chain(rel_filelists)
            .flat_map(|(flag, f)| [flag.to_owned(), f.clone()])
            .chain(self.sv.iter().cloned())
            .collect()
    }

    /// Require exactly one of `--json` or SystemVerilog sources.
    pub(crate) fn validate(&self) -> CliResult<()> {
        let has_sv =
            !(self.sv.is_empty() && self.filelist.is_empty() && self.rel_filelist.is_empty());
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
    /// Enable AIG LUT optimization before packing.
    #[arg(long)]
    pub(crate) opt: bool,
    /// Enable AIG LUT optimization and formally verify equivalence.
    #[arg(long)]
    pub(crate) verify_opt: bool,
    /// Run post-PnR critical-cone physical LUT remapping.
    #[arg(long)]
    pub(crate) phys_remap: bool,
    /// PnR optimization effort preset.
    #[arg(long, value_enum, default_value_t = EffortArg::Default)]
    pub(crate) effort: EffortArg,
    /// Number of router worker threads.
    #[arg(long, default_value_t = 4)]
    pub(crate) threads: usize,
    /// Enable optional CUDA GPU acceleration for tile lookahead precomputation
    /// (requires building with `--features gpu`; falls back to CPU if unavailable).
    #[arg(long)]
    pub(crate) gpu: bool,
}

impl OptArgs {
    pub(crate) fn opt_flags(&self) -> OptFlags {
        let lut_opt = if self.verify_opt {
            LutOpt::OnVerified
        } else if self.opt {
            LutOpt::On
        } else {
            LutOpt::Off
        };
        OptFlags {
            lut_opt,
            phys_remap: self.phys_remap,
        }
    }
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
    /// Print the N worst setup/hold timing paths with HDL provenance (0 = off).
    #[arg(long, default_value_t = 0)]
    pub(crate) report_timing: usize,
    /// Optional path to write a self-contained HTML floorplan/timing report.
    #[arg(long)]
    pub(crate) html_report: Option<String>,
    /// Independently decode the emitted configuration and prove functional equivalence.
    #[arg(long)]
    pub(crate) verify: bool,
}
