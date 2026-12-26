//! `siloom prove` and `siloom diff`.

use std::fs;
use std::path::PathBuf;
use std::time::Duration;

use clap::{Args, ValueEnum};
use siloom_cli::targets::prove_frontend_options;
use siloom_prove::{
    BlindSpots, CheckReport, CheckResult, DiffReport, DiffVerdict, Direction, FaultKind,
    MissingFact, Options, OutputResult, PowerUp, Report, Role, Trace, TraceSignal, Verdict,
    Version, is_directly_in,
};

use crate::CliResult;
use crate::args::RtlArgs;

/// Shown by `--help`, so that a language model needs nothing but the binary.
pub(crate) const GUIDE: &str = include_str!("../../../docs/proving.md");

#[derive(Debug, Args)]
pub(crate) struct ProveArgs {
    /// Specification file (repeatable): the module that instantiates the design and states the claim.
    #[arg(long, required = true)]
    spec: Vec<PathBuf>,
    /// Hint file (repeatable): binds modules to the design whose assertions help the proof.
    #[arg(long, value_name = "FILE")]
    hint: Vec<PathBuf>,
    /// Design files. Nothing in them is trusted.
    design: Vec<String>,
    #[command(flatten)]
    rtl: RtlArgs,
    #[command(flatten)]
    search: SearchArgs,
    /// Fail unless the claim has this hash. The hash covers the specification, its top module and settings.
    #[arg(long, value_name = "HASH")]
    expect_claim: Option<String>,
}

#[derive(Debug, Args)]
pub(crate) struct DiffArgs {
    /// File of the old version (repeatable).
    #[arg(long, required = true)]
    old: Vec<String>,
    /// File of the new version (repeatable).
    #[arg(long, required = true)]
    new: Vec<String>,
    /// Files both versions use.
    shared: Vec<String>,
    #[command(flatten)]
    rtl: RtlArgs,
    #[command(flatten)]
    search: SearchArgs,
}

#[derive(Debug, Args)]
struct SearchArgs {
    /// Search at most this many clock steps for a counterexample.
    #[arg(long, default_value_t = 40)]
    depth: usize,
    /// Stop searching after this many seconds.
    #[arg(long, default_value_t = 120)]
    timeout: u64,
    /// Largest memory, in words, that is modelled.
    #[arg(long, default_value_t = 256)]
    max_memory_words: usize,
    /// What registers without an initial value hold after power-up.
    #[arg(long, value_enum, default_value_t = PowerUpArg::Unknown)]
    power_up: PowerUpArg,
    /// Print the full result as JSON.
    #[arg(long)]
    json: bool,
    /// Write a waveform of every failure into this directory.
    #[arg(long, value_name = "DIR")]
    vcd: Option<PathBuf>,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum PowerUpArg {
    Unknown,
    Zero,
}

impl SearchArgs {
    fn options(&self, rtl: &RtlArgs) -> Options {
        let mut frontend = prove_frontend_options(self.max_memory_words);
        frontend.top.clone_from(&rtl.top);
        Options {
            frontend,
            depth: self.depth,
            timeout: Duration::from_secs(self.timeout),
            power_up: match self.power_up {
                PowerUpArg::Unknown => PowerUp::Unknown,
                PowerUpArg::Zero => PowerUp::Zero,
            },
        }
    }

    fn write_vcd(&self, name: &str, trace: &Trace) -> CliResult<()> {
        if let Some(dir) = &self.vcd {
            fs::create_dir_all(dir)?;
            let path = dir.join(format!("{name}.vcd"));
            fs::write(&path, trace.to_vcd())?;
            if !self.json {
                println!("  waveform: {}", path.display());
            }
        }
        Ok(())
    }
}

pub(crate) fn prove(args: ProveArgs) -> CliResult<()> {
    let options = args.search.options(&args.rtl);
    let report = siloom_prove::prove(
        &args.spec,
        &args.hint,
        &args.rtl.sv_args(&args.design),
        &options,
    )?;
    if args.search.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print_report(&report);
    }
    for check in &report.checks {
        if let CheckResult::Broken { trace, .. } = &check.result {
            args.search.write_vcd(&check.name, trace)?;
        }
    }
    if let Some(expected) = &args.expect_claim
        && *expected != report.claim
    {
        return Err(format!(
            "the claim changed: expected {expected}, this one is {}",
            report.claim
        )
        .into());
    }
    match report.verdict {
        Verdict::Proved { .. } => Ok(()),
        Verdict::Failed => Err("failed: the design breaks a promise".into()),
        Verdict::Undecided { .. } => Err("undecided: neither proved nor broken".into()),
        Verdict::Empty => Err("empty: the specification does not claim what it seems to".into()),
    }
}

fn print_report(report: &Report) {
    let verdict = match report.verdict {
        Verdict::Proved { .. } => "PROVED",
        Verdict::Failed => "FAILED",
        Verdict::Undecided { .. } => "UNDECIDED",
        Verdict::Empty => "EMPTY",
    };
    println!("{verdict} {}", report.top);
    for reason in &report.reasons {
        println!("  {reason}");
    }
    println!("claim {}", report.claim);
    for setting in &report.settings {
        println!("  {setting}");
    }
    section("assumed", report.assumptions.iter(), |a| {
        format!("{}  {}", a.name, a.source)
    });
    if !report.black_boxes.is_empty() {
        println!(
            "unknown contents, outputs can be anything: {}",
            report.black_boxes.join(", ")
        );
    }
    let of = |wanted: fn(Role) -> bool| report.checks.iter().filter(move |c| wanted(c.role));
    let line = |c: &CheckReport| format!("{:<9} {}  {}", outcome(c), c.name, c.source);
    section(
        "promised",
        of(|r| matches!(r, Role::Promise | Role::BusAgrees)),
        line,
    );
    section(
        "assumed by the design, so proved here",
        of(|r| r == Role::CallerDuty),
        line,
    );
    section("hints", of(|r| r == Role::Hint), line);
    section(
        "must be possible",
        of(|r| matches!(r, Role::Scenario | Role::Trigger)),
        line,
    );
    section(
        "asked by the design or a hint",
        of(|r| r == Role::Probe),
        line,
    );

    for check in &report.checks {
        if let CheckResult::Broken { step, trace } = &check.result {
            if check.role == Role::Hint {
                println!(
                    "\n{} is a wrong hint, not a fault of the design: it does not hold in step \
                     {step}.",
                    check.name
                );
            } else {
                println!("\n{} breaks in step {step}:", check.name);
            }
            print_trace(trace, trace.in_scope(&report.top));
        }
    }
    match &report.verdict {
        Verdict::Proved { blind_spots } => print_blind_spots(blind_spots),
        Verdict::Undecided { missing_facts } => print_missing_facts(&report.top, missing_facts),
        Verdict::Failed | Verdict::Empty => {}
    }
}

fn print_missing_facts(top: &str, facts: &[MissingFact]) {
    let Some((missing, others)) = facts.split_first() else {
        return;
    };
    println!(
        "\nno proof of {}: it would break one step after this state, although everything claimed \
         holds in it. If the design never gets there, assert a hint that says why.",
        missing.check
    );
    let state = missing
        .trace
        .signals
        .iter()
        .filter(|s| !is_array_word(s) && (s.register || is_directly_in(&s.name, top)));
    print_trace(&missing.trace, state);
    if !others.is_empty() {
        let names = families(others.iter().map(|m| m.check.as_str()));
        let names: Vec<String> = names.into_iter().map(|(name, _)| name).collect();
        println!("  also without proof: {}", names.join(", "));
    }
    println!("  --json shows memories and every state");
}

fn print_blind_spots(spots: &BlindSpots) {
    if !spots.found.is_empty() {
        println!("\nblind spots: with one of these faults the design acts differently, but no");
        println!("promise breaks. Promise more, or be sure that it does not matter.");
    }
    for spot in &spots.found {
        let fault = match spot.fault {
            FaultKind::NeverChanges => "never changes",
            FaultKind::AlwaysZero => "always 0",
            FaultKind::AlwaysOne => "always 1",
        };
        let evidence = spot
            .searched_steps
            .map_or_else(String::new, |steps| format!(", searched {steps} steps"));
        println!(
            "  {} {fault}  {}  (changes {}{evidence})",
            spot.signal,
            spot.source,
            spot.changes.join(", ")
        );
    }
    if spots.unsettled > 0 {
        println!(
            "blind spots: {} fault(s) not settled within --timeout and --depth",
            spots.unsettled
        );
    }
}

fn section<'a, T: 'a>(
    title: &str,
    items: impl Iterator<Item = &'a T>,
    line: impl Fn(&T) -> String,
) {
    let lines: Vec<String> = items.map(line).collect();
    if !lines.is_empty() {
        println!("{title}:");
    }
    for (line, count) in families(lines.iter().map(String::as_str)) {
        if count > 1 {
            println!("  {line}  ({count} of them)");
        } else {
            println!("  {line}");
        }
    }
}

/// Merge names that differ only in their indices, as the instances of a
/// generate loop do: `g[0].x`, `g[1].x` become `g[*].x`.
fn families<'a>(names: impl Iterator<Item = &'a str>) -> Vec<(String, usize)> {
    let mut merged: Vec<(String, usize, &str)> = Vec::new();
    for name in names {
        let mut family = String::new();
        for (i, part) in name.split('[').enumerate() {
            match part.split_once(']') {
                Some((index, rest)) if i > 0 && index.bytes().all(|b| b.is_ascii_digit()) => {
                    family.push_str("[*]");
                    family.push_str(rest);
                }
                _ if i > 0 => {
                    family.push('[');
                    family.push_str(part);
                }
                _ => family.push_str(part),
            }
        }
        match merged.iter_mut().find(|(known, ..)| *known == family) {
            Some((_, count, _)) => *count += 1,
            None => merged.push((family, 1, name)),
        }
    }
    merged
        .into_iter()
        .map(|(family, count, first)| {
            if count == 1 {
                (first.to_owned(), 1)
            } else {
                (family, count)
            }
        })
        .collect()
}

fn outcome(check: &CheckReport) -> String {
    match &check.result {
        CheckResult::Proved => "proved".into(),
        CheckResult::Broken { step, .. } if check.role == Role::Hint => format!("wrong@{step}"),
        CheckResult::Broken { step, .. } => format!("BREAKS@{step}"),
        CheckResult::Open { steps } => format!("open>{steps}"),
        CheckResult::Reached { step, .. } => format!("step {step}"),
        CheckResult::Impossible => "NEVER".into(),
        CheckResult::NotReached { steps } => format!("unseen>{steps}"),
    }
}

/// `ram[3]`, as opposed to a register or `u_arr[1].q`.
fn is_array_word(signal: &TraceSignal) -> bool {
    signal
        .name
        .rsplit('.')
        .next()
        .is_some_and(|leaf| leaf.contains('['))
}

fn print_trace<'a>(trace: &Trace, signals: impl Iterator<Item = &'a TraceSignal>) {
    let signals: Vec<_> = signals.collect();
    let title = "step (values in hex)";
    let name = signals.iter().map(|s| s.name.len()).max().unwrap_or(0);
    let name = name.max(title.len());
    let last = trace.steps.saturating_sub(1).to_string().len();
    let width = |s: &TraceSignal| s.values.first().map_or(0, String::len);
    let cell = signals
        .iter()
        .map(|s| width(s))
        .max()
        .unwrap_or(0)
        .max(last);
    let header: String = (0..trace.steps).map(|i| format!(" {i:>cell$}")).collect();
    println!("  {title:<name$}{header}");
    for signal in signals {
        let values: String = signal
            .values
            .iter()
            .map(|v| format!(" {v:>cell$}"))
            .collect();
        println!("  {:<name$}{values}", signal.name);
    }
}

pub(crate) fn diff(args: DiffArgs) -> CliResult<()> {
    let options = args.search.options(&args.rtl);
    let version = |files: &[String]| {
        let files: Vec<String> = args.shared.iter().chain(files).cloned().collect();
        args.rtl.sv_args(&files)
    };
    if let Some(same) = args.old.iter().find(|old| {
        args.new
            .iter()
            .any(|new| matches!((fs::canonicalize(old), fs::canonicalize(new)), (Ok(a), Ok(b)) if a == b))
    }) {
        return Err(format!("`{same}` is given as both the old and the new version").into());
    }
    let report = siloom_prove::diff(&version(&args.old), &version(&args.new), &options)?;
    if args.search.json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        print_diff(&report);
    }
    for output in &report.outputs {
        if let OutputResult::Differs { trace, .. } | OutputResult::Unclear { trace, .. } =
            &output.result
        {
            args.search.write_vcd(&output.output, trace)?;
        }
    }
    match report.verdict {
        DiffVerdict::Same => Ok(()),
        DiffVerdict::Changed => Err("changed: the versions behave differently".into()),
        DiffVerdict::Undecided => Err("undecided: neither same nor changed".into()),
    }
}

fn print_diff(report: &DiffReport) {
    match report.verdict {
        DiffVerdict::Same if report.port_changes.is_empty() => println!(
            "SAME {}: every output matches for every input sequence",
            report.top
        ),
        DiffVerdict::Same => println!(
            "SAME {}, except for its ports: every output that both versions have matches for \
             every input sequence",
            report.top
        ),
        DiffVerdict::Changed => println!("CHANGED {}", report.top),
        DiffVerdict::Undecided => println!("UNDECIDED {}", report.top),
    }
    if report.verdict != DiffVerdict::Changed {
        for reason in &report.reasons {
            println!("  {reason}");
        }
    }
    for change in &report.port_changes {
        let what = match change.only_in {
            Version::Old => "removed",
            Version::New => "new",
        };
        println!("  {what} {} `{}`", change.direction, change.name);
    }
    if report.verdict == DiffVerdict::Undecided && !report.unpaired_registers.is_empty() {
        println!(
            "  registers without a namesake in the old version: {}",
            report.unpaired_registers.join(", ")
        );
    }
    let differing: Vec<(&str, &Trace)> = report
        .outputs
        .iter()
        .filter_map(|o| match &o.result {
            OutputResult::Differs { trace, .. } | OutputResult::Unclear { trace, .. } => {
                Some((o.output.as_str(), trace))
            }
            _ => None,
        })
        .collect();
    let new_inputs: Vec<String> = report
        .port_changes
        .iter()
        .filter(|c| c.only_in == Version::New && c.direction == Direction::Input)
        .map(|c| format!("new.{}", c.name))
        .collect();
    for (output, trace) in differing {
        println!("\n`{output}` differs in step {}:", trace.steps - 1);
        let compared = [format!("old.{output}"), format!("new.{output}")];
        let around = trace
            .in_scope("old")
            .filter(|s| !is_array_word(s) && !compared.contains(&s.name));
        let named = |names: &'_ [String]| -> Vec<&TraceSignal> {
            let signals = trace.signals.iter();
            signals.filter(|s| names.contains(&s.name)).collect()
        };
        print_trace(
            trace,
            around.chain(named(&new_inputs)).chain(named(&compared)),
        );
    }
}
