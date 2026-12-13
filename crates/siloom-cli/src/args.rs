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
    /// Worker limit for placement and routing. Does not change the seed budget.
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub(crate) enum TimingPolicy {
    Report,
    Strict,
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

impl RunArgs {
    pub(crate) fn validate_timing_output(
        &self,
        source: &SourceArgs,
        target_paths: &[&str],
    ) -> CliResult<()> {
        let Some(path) = self.timing_json.as_deref() else {
            return Ok(());
        };
        self.validate_output("--timing-json", path, source, target_paths)
    }

    pub(crate) fn validate_output(
        &self,
        flag: &str,
        path: &str,
        source: &SourceArgs,
        target_paths: &[&str],
    ) -> CliResult<()> {
        // Output files need not exist yet. Resolve their parent directories too.
        fn resolved(name: &str) -> std::path::PathBuf {
            let path = std::path::Path::new(name);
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
        let output = resolved(path);
        for other in [
            source.json.as_deref(),
            self.board
                .as_deref()
                .filter(|p| std::path::Path::new(p).is_file()),
            self.html_report.as_deref(),
            self.archive.as_deref(),
            self.sdc.as_deref(),
        ]
        .into_iter()
        .flatten()
        .chain(target_paths.iter().copied())
        .chain(
            source
                .sv
                .iter()
                .chain(&source.filelist)
                .chain(&source.rel_filelist)
                .map(String::as_str),
        ) {
            if output == resolved(other) {
                return Err(format!("{flag} requires a separate output path from {other}").into());
            }
        }
        Ok(())
    }
}
