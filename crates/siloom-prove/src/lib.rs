//! Proves properties of Verilog designs, and the absence of changes between
//! two versions of one.
//!
//! [`prove`] takes a *specification* and a design. The specification is a
//! SystemVerilog module that instantiates the design and states what is
//! assumed about its surroundings (`assume`), what the design promises
//! (`assert`) and what must remain possible (`cover`). It is the only input a
//! person has to trust. The design and any hint files may come from an
//! author who wants the proof to pass: an assumption there is proved instead
//! of believed, and a hint is only used once it is proved itself.
//!
//! [`diff`] compares two versions of a design output by output, without a
//! specification.
//!
//! The engine searches for a counterexample and for a proof in turn. Every
//! counterexample is replayed on the design by simulation, and every proof is
//! checked again by an independent formula builder and solver before it is
//! reported.
//!
//! What is trusted: `svlang`'s reading of the source, its bit-level model
//! (two-valued logic, one clock, asynchronous resets taken at the clock
//! edge), and the checker's SAT solver.

mod between;
mod blind;
mod certificate;
mod copy;
mod diff;
mod engine;
mod known;
mod model;
mod pdr;
mod sim;
mod trace;
mod unroll;

use std::fmt::Write as _;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use serde::Serialize;
use sha2::{Digest, Sha256};
use siloom_frontend::{CheckedRtl, FrontendError, FrontendOptions, elaborate_checks};
use thiserror::Error;

pub use blind::{BlindSpot, BlindSpots, FaultKind};
pub use diff::{Direction, PortChange, Version};
pub use model::Role;
pub use trace::{Trace, TraceSignal, is_directly_in};

use diff::Compare;
use engine::{Decision, Limits};
use model::Model;

#[derive(Debug, Error)]
pub enum ProveError {
    #[error(transparent)]
    Frontend(#[from] FrontendError),
    #[error("cannot read `{0}`: {1}")]
    Read(String, std::io::Error),
    #[error("cannot model this design: {0}")]
    Unsupported(String),
    #[error("the two versions cannot be compared: {0}")]
    Interface(String),
    #[error("internal error, please report it: {0}")]
    Internal(String),
}

/// What registers without an initial value hold after power-up.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum PowerUp {
    /// Anything.
    #[default]
    Unknown,
    /// Zero, as iCE40 and Gowin flip-flops do.
    Zero,
}

#[derive(Debug, Clone)]
pub struct Options {
    /// Frontend settings; use the ones the design is built with.
    pub frontend: FrontendOptions,
    /// Search at most this many clock steps for a counterexample.
    pub depth: usize,
    /// For the search. Checking a proof and looking for blind spots may each
    /// take as long again.
    pub timeout: Duration,
    pub power_up: PowerUp,
}

impl Options {
    fn limits(&self) -> Limits {
        Limits {
            depth: self.depth.max(1),
            deadline: Instant::now() + self.timeout,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
#[serde(tag = "verdict", rename_all = "snake_case")]
pub enum Verdict {
    /// Every promise holds in every run, and every scenario can happen.
    Proved { blind_spots: BlindSpots },
    /// A promise breaks. The trace shows how.
    Failed,
    /// Neither a proof nor a counterexample was found.
    Undecided { missing_facts: Vec<MissingFact> },
    /// The specification does not say what it seems to: it promises
    /// nothing, or rules out what it wants to happen.
    Empty,
}

/// Whether something happens in any run.
#[derive(Debug, Clone)]
pub(crate) enum Status {
    /// It does not. The proof has been checked.
    Never,
    /// It does, in this step.
    Happens { step: usize, trace: Trace },
    /// Not in the first `steps` steps. Nothing is known beyond.
    NotSeen { steps: usize },
}

/// The answer to an `assert` or `assume`, or to a `cover`.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "snake_case", tag = "result")]
pub enum CheckResult {
    /// Holds in every run.
    Proved,
    /// Does not hold in this step.
    Broken { step: usize, trace: Trace },
    /// Holds in the first `steps` steps. Nothing is known beyond.
    Open { steps: usize },
    /// Can happen in this step.
    Reached { step: usize, trace: Trace },
    /// Can never happen.
    Impossible,
    /// Does not happen in the first `steps` steps. Nothing is known beyond.
    NotReached { steps: usize },
}

impl CheckResult {
    fn new(role: Role, status: Status) -> Self {
        match (role.is_cover(), status) {
            (false, Status::Never) => Self::Proved,
            (false, Status::Happens { step, trace }) => Self::Broken { step, trace },
            (false, Status::NotSeen { steps }) => Self::Open { steps },
            (true, Status::Never) => Self::Impossible,
            (true, Status::Happens { step, trace }) => Self::Reached { step, trace },
            (true, Status::NotSeen { steps }) => Self::NotReached { steps },
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct CheckReport {
    pub name: String,
    pub role: Role,
    pub source: String,
    #[serde(flatten)]
    pub result: CheckResult,
}

#[derive(Debug, Clone, Serialize)]
pub struct Assumption {
    pub name: String,
    pub source: String,
}

/// A two-step run that starts in a state where everything claimed holds and
/// ends with `check` broken. If no real run gets to that state, a hint that
/// excludes it brings the proof forward.
#[derive(Debug, Clone, Serialize)]
pub struct MissingFact {
    pub check: String,
    pub trace: Trace,
}

#[derive(Debug, Clone, Serialize)]
pub struct Report {
    #[serde(flatten)]
    pub verdict: Verdict,
    /// Why the verdict is not better, one sentence per reason.
    pub reasons: Vec<String>,
    pub top: String,
    /// Changes whenever the specification or its settings do.
    pub claim: String,
    pub settings: Vec<String>,
    pub assumptions: Vec<Assumption>,
    pub checks: Vec<CheckReport>,
    pub steps_per_cycle: u32,
    /// Modules whose contents are unknown: their outputs can be anything.
    pub black_boxes: Vec<String>,
}

/// Prove that the design `args` satisfies the specification in `spec`. The
/// files `hints` bind modules to it whose assertions may help.
///
/// `args` are `svlang` driver arguments, as for
/// [`siloom_frontend::elaborate_sv_args`].
pub fn prove(
    spec: &[PathBuf],
    hints: &[PathBuf],
    args: &[String],
    options: &Options,
) -> Result<Report, ProveError> {
    if spec.is_empty() {
        return Err(ProveError::Unsupported("no specification given".into()));
    }
    let rtl = elaborate_checks(spec, hints, args, &options.frontend)?;
    let (top, settings) = (rtl.netlist.top.clone(), rtl.settings.clone());
    let black_boxes = rtl.black_boxes.clone();
    let claim = claim(&rtl.spec, &top, &settings, options.power_up)?;
    let half_cycles = rtl.half_cycles;
    let model = Model::new(rtl, options.power_up, half_cycles)?;
    let decision = engine::decide(&model, options.limits(), options.timeout)?;
    let (judgement, reasons) = judge(&model, &decision, options.depth);
    let name = |target: usize| model.targets[target].name.clone();
    let verdict = match judgement {
        Judgement::Proved => Verdict::Proved {
            blind_spots: blind::find(&model, options.depth, options.timeout)?,
        },
        Judgement::Failed => Verdict::Failed,
        Judgement::Undecided => Verdict::Undecided {
            missing_facts: decision
                .stuck
                .iter()
                .map(|stuck| MissingFact {
                    check: name(stuck.target),
                    trace: stuck.trace.clone(),
                })
                .collect(),
        },
        Judgement::Empty => Verdict::Empty,
    };
    let targets = model.targets.into_iter().zip(decision.statuses);
    let checks = targets.map(|(target, status)| CheckReport {
        name: target.name,
        role: target.role,
        source: target.source,
        result: CheckResult::new(target.role, status),
    });
    let assumptions = model.assumptions.into_iter();
    Ok(Report {
        verdict,
        reasons,
        top,
        claim,
        settings,
        assumptions: assumptions
            .map(|(name, source)| Assumption { name, source })
            .collect(),
        checks: checks.collect(),
        steps_per_cycle: model.steps_per_cycle,
        black_boxes,
    })
}

/// SHA-256 over everything that decides what is claimed.
fn claim(
    spec: &[PathBuf],
    top: &str,
    settings: &[String],
    power_up: PowerUp,
) -> Result<String, ProveError> {
    let mut hash = Sha256::new();
    let mut part = |bytes: &[u8]| {
        hash.update((bytes.len() as u64).to_le_bytes());
        hash.update(bytes);
    };
    part(top.as_bytes());
    part(format!("{power_up:?}").as_bytes());
    for setting in settings {
        part(setting.as_bytes());
    }
    for path in spec {
        let text =
            std::fs::read(path).map_err(|e| ProveError::Read(path.display().to_string(), e))?;
        part(&text);
    }
    let mut hex = String::new();
    for byte in hash.finalize() {
        let _ = write!(hex, "{byte:02x}");
    }
    Ok(hex)
}

/// What the answers for all targets amount to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Judgement {
    Proved,
    Failed,
    Undecided,
    Empty,
}

/// Also gives the reasons for anything but [`Judgement::Proved`].
fn judge(model: &Model, decision: &Decision, depth: usize) -> (Judgement, Vec<String>) {
    let mut broken = Vec::new();
    let mut empty = Vec::new();
    let mut open = Vec::new();
    if !model.targets.iter().any(|t| t.role == Role::Promise) {
        empty.push("the specification promises nothing (no assert)".to_owned());
    }
    if let Some(step) = decision.dead_end {
        empty.push(format!(
            "the assumptions contradict each other or the design: no run is longer than {step} \
             steps"
        ));
    }
    for (i, (target, status)) in model.targets.iter().zip(&decision.statuses).enumerate() {
        let name = &target.name;
        let limit = |steps: usize| {
            // An invariant search can have found a reason to go further.
            if steps == depth {
                ", the limit of --depth"
            } else {
                ""
            }
        };
        match status {
            Status::Happens { .. } if target.role.is_required() => {
                broken.push(format!("`{name}` breaks"));
            }
            Status::Never if target.role.is_witness() => {
                empty.push(format!("`{name}` can never happen"));
            }
            Status::NotSeen { .. } if decision.unchecked.contains(&i) => open.push(format!(
                "a proof for `{name}` was found, but not checked in time; raise --timeout"
            )),
            Status::NotSeen { steps } if target.role.is_required() => open.push(format!(
                "`{name}` holds for {steps} steps{}, no proof for longer runs",
                limit(*steps)
            )),
            Status::NotSeen { steps } if target.role.is_witness() => open.push(format!(
                "`{name}` was not reached in {steps} steps{}",
                limit(*steps)
            )),
            _ => {}
        }
    }
    if !broken.is_empty() {
        (Judgement::Failed, broken)
    } else if !empty.is_empty() {
        (Judgement::Empty, empty)
    } else if !open.is_empty() {
        (Judgement::Undecided, open)
    } else {
        (Judgement::Proved, Vec::new())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DiffVerdict {
    /// The new version does nothing that the old one could not do.
    Same,
    /// An output differs. The trace shows how.
    Changed,
    Undecided,
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "snake_case", tag = "result")]
pub enum OutputResult {
    /// Whatever the new version does, the old one can do as well.
    Same,
    /// Differs in this step, where the inputs determine the old value.
    Differs { step: usize, trace: Trace },
    /// Differs in this step, where the old value may depend on what the
    /// registers hold after power-up.
    Unclear { step: usize, trace: Trace },
    /// Does not differ in the first `steps` steps. Nothing is known beyond.
    Open { steps: usize },
}

#[derive(Debug, Clone, Serialize)]
pub struct OutputReport {
    pub output: String,
    #[serde(flatten)]
    pub result: OutputResult,
}

#[derive(Debug, Clone, Serialize)]
pub struct DiffReport {
    pub verdict: DiffVerdict,
    pub reasons: Vec<String>,
    pub top: String,
    pub outputs: Vec<OutputReport>,
    /// Registers of the new version without a namesake in the old one.
    pub unpaired_registers: Vec<String>,
    /// Ports only one version has. Such an input was left free, such an
    /// output was not compared.
    pub port_changes: Vec<PortChange>,
    pub steps_per_cycle: u32,
}

/// Compare the design in `old` with the one in `new`, both given as `svlang`
/// driver arguments, for all inputs.
pub fn diff(old: &[String], new: &[String], options: &Options) -> Result<DiffReport, ProveError> {
    let load = |args: &[String]| -> Result<CheckedRtl, ProveError> {
        let rtl = elaborate_checks(&[], &[], args, &options.frontend)?;
        if let Some(name) = rtl.black_boxes.first() {
            return Err(ProveError::Unsupported(format!(
                "`{name}` is a black box; compare the modules around it"
            )));
        }
        Ok(rtl)
    };
    let (old, new) = (load(old)?, load(new)?);
    let top = new.netlist.top.clone();
    let half_cycles = old.half_cycles | new.half_cycles;
    let old = Model::new(old, options.power_up, half_cycles)?;
    let new = Model::new(new, options.power_up, half_cycles)?;
    let run = |compare| -> Result<(diff::Pair, Decision, Judgement, Vec<String>), ProveError> {
        let pair = diff::pair(&old, &new, compare)?;
        let decision = engine::decide(&pair.model, options.limits(), options.timeout)?;
        let (judgement, reasons) = judge(&pair.model, &decision, options.depth);
        Ok((pair, decision, judgement, reasons))
    };
    let (exact, exact_decision, judgement, exact_reasons) = run(Compare::Everything)?;
    let mut outputs = output_results(&exact.model, exact_decision, |step, trace| {
        OutputResult::Unclear { step, trace }
    });
    let (verdict, reasons) = if judgement == Judgement::Proved {
        (DiffVerdict::Same, Vec::new())
    } else {
        // Is one of the differences more than power-up garbage?
        let (pair, decision, judgement, reasons) = run(Compare::Determined)?;
        let never_known: Vec<&str> = pair
            .model
            .targets
            .iter()
            .zip(&decision.statuses)
            .filter(|(t, status)| t.role == Role::Scenario && matches!(status, Status::Never))
            .map(|(target, _)| target.name.as_str())
            .collect();
        let mut why: Vec<String> = never_known
            .iter()
            .map(|name| {
                format!(
                    "the old version never determines `{name}`, for lack of a reset or an \
                     initial value"
                )
            })
            .collect();
        if !pair.model.targets.iter().any(|t| t.role == Role::Promise) {
            why.push("the versions have no output in common".into());
        }
        let certain = output_results(&pair.model, decision, |step, trace| OutputResult::Differs {
            step,
            trace,
        });
        if judgement == Judgement::Failed {
            outputs = certain;
            (DiffVerdict::Changed, reasons)
        } else {
            let unclear = outputs
                .iter()
                .filter(|o| matches!(o.result, OutputResult::Unclear { .. }));
            let has_garbage = options.power_up == PowerUp::Unknown && !old.registers.is_empty();
            why.extend(unclear.map(|o| match has_garbage {
                true => format!(
                    "`{}` can differ while the old value depends on what registers hold after \
                     power-up. If the device clears its registers, as iCE40 and Gowin do, compare \
                     with --power-up zero",
                    o.output
                ),
                false => format!(
                    "`{}` can differ while the old value is unknown, because nothing drives a \
                     signal or a constant has x or z bits",
                    o.output
                ),
            }));
            if judgement == Judgement::Undecided {
                why.extend(reasons);
            } else if why.is_empty() {
                why.extend(exact_reasons);
            }
            (DiffVerdict::Undecided, why)
        }
    };
    Ok(DiffReport {
        verdict,
        reasons,
        top,
        outputs,
        unpaired_registers: exact.unpaired,
        port_changes: exact.port_changes,
        steps_per_cycle: exact.model.steps_per_cycle,
    })
}

/// The answer for every output that both versions have.
fn output_results(
    model: &Model,
    decision: Decision,
    differs: impl Fn(usize, Trace) -> OutputResult,
) -> Vec<OutputReport> {
    let targets = model.targets.iter().zip(decision.statuses);
    targets
        .filter(|(target, _)| target.role == Role::Promise)
        .map(|(target, status)| OutputReport {
            output: target.name.clone(),
            result: match status {
                Status::Never => OutputResult::Same,
                Status::Happens { step, trace } => differs(step, trace),
                Status::NotSeen { steps } => OutputResult::Open { steps },
            },
        })
        .collect()
}
