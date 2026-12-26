//! Judges a specification by what it fails to notice.
//!
//! Every register of the design is frozen in turn, and every one-bit signal
//! is tied to 0 and to 1. When that changes what the design does, but breaks
//! no promise, the specification would accept a design with this fault.

use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

use rayon::prelude::*;
use serde::Serialize;
use svlang::aiger::{self, Aig, Lit, Node};

use crate::copy::{Comparison, Copy, Fault};
use crate::engine::{Limits, decide};
use crate::model::{Model, Role, Signal, Target, require_known};
use crate::trace::is_directly_in;
use crate::{ProveError, Status};

/// A fault that no promise notices.
#[derive(Debug, Clone, Serialize)]
pub struct BlindSpot {
    pub signal: String,
    pub source: String,
    pub fault: FaultKind,
    /// Signals around the design that the fault changes, in a run that shows
    /// it early.
    pub changes: Vec<String>,
    /// `None` if the promises are proved to hold with the fault. Otherwise
    /// they do for this many steps, and nothing is known beyond.
    pub searched_steps: Option<usize>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultKind {
    NeverChanges,
    AlwaysZero,
    AlwaysOne,
}

/// The faults that no promise notices, and the number of faults for which
/// that is not settled.
#[derive(Debug, Clone, Default, Serialize)]
pub struct BlindSpots {
    pub found: Vec<BlindSpot>,
    pub unsettled: usize,
}

const TIME_PER_FAULT: Duration = Duration::from_secs(15);

/// A fault by the name of the signal it is on.
struct Candidate<'m> {
    signal: &'m str,
    source: &'m str,
    kind: FaultKind,
    fault: Fault,
}

enum Effect {
    /// The result is not a proof.
    Noticed,
    /// Nothing around the design changes.
    Harmless,
    Unnoticed(BlindSpot),
    Unsettled,
}

pub(crate) fn find(
    model: &Model,
    depth: usize,
    timeout: Duration,
) -> Result<BlindSpots, ProveError> {
    let deadline = Instant::now() + timeout;
    let around: Vec<&Signal> = model
        .signals
        .iter()
        .filter(|s| is_directly_in(&s.name, &model.top))
        .collect();
    let effects: Vec<Effect> = candidates(model, &around)
        .into_par_iter()
        .map(|candidate| {
            let limits = Limits {
                depth,
                deadline: deadline.min(Instant::now() + TIME_PER_FAULT),
            };
            effect(model, &around, &candidate, limits)
        })
        .collect::<Result<_, _>>()?;
    let mut spots = BlindSpots::default();
    for effect in effects {
        match effect {
            Effect::Noticed | Effect::Harmless => {}
            Effect::Unnoticed(spot) => spots.found.push(spot),
            Effect::Unsettled => spots.unsettled += 1,
        }
    }
    Ok(spots)
}

fn candidates<'m>(model: &'m Model, around: &[&Signal]) -> Vec<Candidate<'m>> {
    // A memory is one register here: `ram[3]` and `ram[4]` are alike.
    let mut registers: BTreeMap<&str, (&str, Vec<Lit>)> = BTreeMap::new();
    for register in model.registers.iter().filter(|r| r.of_design) {
        let leaf = register.name.rfind('.').map_or(0, |dot| dot + 1);
        let end = register.name[leaf..]
            .find('[')
            .map_or(register.name.len(), |bracket| leaf + bracket);
        registers
            .entry(&register.name[..end])
            .or_insert((&register.source, Vec::new()))
            .1
            .extend(&register.bits);
    }
    let mut candidates: Vec<Candidate<'m>> = registers
        .into_iter()
        .filter(|(_, (_, bits))| bits.len() > 1)
        .map(|(signal, (source, bits))| Candidate {
            signal,
            source,
            kind: FaultKind::NeverChanges,
            fault: Fault::Frozen(bits),
        })
        .collect();

    // Names of one literal are one fault. A register gives it its name, as
    // it is where the value comes from. A register of the specification is
    // not the design's to break, and neither is a free input.
    let of_spec: BTreeSet<Lit> = around
        .iter()
        .filter(|s| s.register && !s.of_design)
        .flat_map(|s| s.bits.iter().map(|bit| bit & !1))
        .collect();
    let mut done: BTreeSet<Lit> = BTreeSet::new();
    let mut signals: Vec<&Signal> = model.signals.iter().filter(|s| s.of_design).collect();
    signals.sort_by_key(|s| !s.register);
    for signal in signals {
        let &[lit] = signal.bits.as_slice() else {
            continue;
        };
        let node = &model.aig.nodes[aiger::var(lit) as usize];
        let is_free = matches!(node, Node::Input | Node::Const);
        if is_free || of_spec.contains(&(lit & !1)) || !done.insert(lit & !1) {
            continue;
        }
        for (value, kind) in [(false, FaultKind::AlwaysZero), (true, FaultKind::AlwaysOne)] {
            candidates.push(Candidate {
                signal: &signal.name,
                source: &signal.source,
                kind,
                fault: Fault::Stuck(lit, value),
            });
        }
    }
    candidates
}

fn effect(
    model: &Model,
    around: &[&Signal],
    candidate: &Candidate<'_>,
    limits: Limits,
) -> Result<Effect, ProveError> {
    let faulty = faulty(model, around, &candidate.fault);
    let decision = decide(&faulty, limits, TIME_PER_FAULT)?;
    let all = || faulty.targets.iter().zip(&decision.statuses);
    // Contradicted assumptions and impossible scenarios make the result
    // empty.
    let is_noticed = |(target, status): (&Target, &Status)| match status {
        Status::Happens { .. } => target.role.is_required(),
        Status::Never => target.role == Role::Trigger,
        Status::NotSeen { .. } => false,
    };
    if decision.dead_end.is_some() || all().any(is_noticed) {
        return Ok(Effect::Noticed);
    }
    if all().any(|(t, status)| t.role == Role::Scenario && matches!(status, Status::Never)) {
        return Ok(Effect::Harmless);
    }
    let mut searched_steps: Option<usize> = None;
    let mut changes = Vec::new();
    for (target, status) in all() {
        match (target.role, status) {
            (Role::Scenario, Status::Happens { trace, .. }) => {
                let shown = trace
                    .signals
                    .iter()
                    .filter(|s| s.values.last().is_some_and(|value| value == "1"));
                changes = shown.map(|s| s.name.clone()).collect();
            }
            (Role::Scenario | Role::Trigger, Status::NotSeen { .. }) => {
                return Ok(Effect::Unsettled);
            }
            (role, Status::NotSeen { steps }) if role.is_required() => {
                searched_steps = Some(searched_steps.map_or(*steps, |least| least.min(*steps)));
            }
            _ => {}
        }
    }
    Ok(Effect::Unnoticed(BlindSpot {
        signal: candidate.signal.to_owned(),
        source: candidate.source.to_owned(),
        fault: candidate.kind,
        changes,
        searched_steps,
    }))
}

/// The design with `fault` and all claims about it. Its one scenario is that
/// a signal around the design differs from what it is without the fault.
fn faulty(model: &Model, around: &[&Signal], fault: &Fault) -> Model {
    let mut aig = Aig::new();
    let inputs: BTreeMap<Lit, Lit> = model
        .aig
        .inputs
        .iter()
        .map(|&input| (input, aig.input()))
        .collect();
    let with_fault = fault.applied_to(&model.aig);
    let good = Copy::new(&mut aig, &model.aig, &inputs);
    let bad = Copy::new(&mut aig, &with_fault, &inputs);
    let both = Comparison::new(&mut aig, &model.aig, good, bad, |i| {
        model.chosen.contains(&i)
    });
    let signals: Vec<Signal> = around
        .iter()
        .map(|&signal| {
            let differs: Vec<Lit> = signal
                .bits
                .iter()
                .map(|&bit| both.differs(&mut aig, bit, bit))
                .collect();
            Signal {
                bits: vec![aig.or_all(&differs)],
                ..signal.clone()
            }
        })
        .collect();
    let changes: Vec<Lit> = signals.iter().map(|s| s.bits[0]).collect();
    let claims = model.targets.iter().filter(|t| t.role != Role::Probe);
    let mut targets: Vec<Target> = claims
        .map(|target| Target {
            bad: both.new.lit(target.event),
            // Both make the result empty when they become impossible.
            role: match target.role {
                Role::Scenario => Role::Trigger,
                role => role,
            },
            ..target.clone()
        })
        .collect();
    // What is known follows from the faulty design, not from the good one.
    let place = |lit| both.new.lit(lit);
    require_known(&mut aig, &with_fault, &model.chosen, place, &mut targets);
    let change = aig.or_all(&changes);
    targets.push(Target {
        name: "change".into(),
        role: Role::Scenario,
        source: String::new(),
        event: change,
        bad: change,
    });
    // The design has to work in surroundings that keep to the assumptions as
    // the faulty design sees them.
    let constraints = model.aig.constraints.iter().map(|&c| both.new.lit(c));
    aig.constraints = constraints.collect();
    Model {
        aig,
        targets,
        signals,
        ..Model::default()
    }
}
