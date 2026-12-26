//! Decides which targets can happen.
//!
//! Two activities share the effort equally. The *search* looks for a run
//! that reaches a target, one step further each time (bounded model
//! checking), and lets every target advance at its own pace, so that a hard
//! one does not hold up the others. The *proof* attempts show that targets
//! never happen: by induction over all of them together, so that hints
//! support promises and each other, and by searching for an invariant
//! ([`crate::pdr`]).

use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

use batsat::Lit as SatLit;

use crate::certificate::{Stage, certify};
use crate::model::{Model, Target};
use crate::pdr::{Pdr, Search};
use crate::sim;
use crate::trace::{Trace, replay};
use crate::unroll::{Answer, Start, Unroll};
use crate::{ProveError, Status};

/// Longest induction hypothesis that is tried.
const MAX_INDUCTION: usize = 12;
/// Work that a proof method may do before the others get a turn.
const SLICE: u64 = 40_000;

/// What the search and the proof methods came up with. The stages are only
/// candidates until [`certify`] has checked them.
#[derive(Debug)]
struct Evidence {
    found: Vec<Found>,
    /// Proof steps in order; each may use the ones before it.
    stages: Vec<Stage>,
    /// The assumptions allow no run longer than this.
    dead_end: Option<usize>,
}

#[derive(Debug, Clone)]
enum Found {
    /// Does not happen in the first `steps` steps. `attainable` if it is known
    /// to happen later, so that there is no point in proving it.
    Open { steps: usize, attainable: bool },
    /// In a stage.
    Excluded { steps: usize },
    /// Happens in this step of a replayed run.
    Hit { step: usize, trace: Trace },
}

/// A state from which `target` breaks although everything claimed held until
/// then, so that there is no proof. The state may be unreachable.
#[derive(Debug, Clone)]
pub(crate) struct Stuck {
    pub(crate) target: usize,
    pub(crate) trace: Trace,
}

/// The answer for every target of a model.
#[derive(Debug)]
pub(crate) struct Decision {
    pub(crate) statuses: Vec<Status>,
    /// Targets with a proof that could not be checked in time.
    pub(crate) unchecked: BTreeSet<usize>,
    pub(crate) dead_end: Option<usize>,
    pub(crate) stuck: Vec<Stuck>,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Limits {
    pub(crate) depth: usize,
    pub(crate) deadline: Instant,
}

/// Search, prove, and check the proofs, for which `checking` more time is
/// allowed.
pub(crate) fn decide(
    model: &Model,
    limits: Limits,
    checking: Duration,
) -> Result<Decision, ProveError> {
    let mut engine = Engine::new(model, limits);
    engine.run()?;
    let stuck = engine.explain()?;
    if engine.is_broken() {
        // The answer is a failure whatever else holds. Checking the proofs
        // found on the way would only delay it.
        engine.out.stages.clear();
    }
    let Evidence {
        found,
        stages,
        dead_end,
    } = engine.out;
    let certified = certify(model, &stages, Instant::now() + checking)?;
    let proposed = stages.iter().flat_map(Stage::members).copied();
    let unchecked = proposed.filter(|&i| !certified.contains(i)).collect();
    let statuses = found
        .into_iter()
        .enumerate()
        .map(|(i, found)| match found {
            Found::Hit { step, trace } => Status::Happens { step, trace },
            Found::Excluded { .. } if certified.contains(i) => Status::Never,
            Found::Excluded { steps } | Found::Open { steps, .. } => Status::NotSeen { steps },
        })
        .collect();
    Ok(Decision {
        statuses,
        unchecked,
        dead_end,
        stuck,
    })
}

/// Whether the verdict depends on this target.
fn matters(target: &Target) -> bool {
    target.role.is_required() || target.role.is_witness()
}

/// Targets that are searched together.
struct Lane {
    targets: Vec<usize>,
    /// The next step to look at.
    step: usize,
    work: u64,
}

impl Lane {
    fn of(targets: Vec<usize>) -> Self {
        Self {
            targets,
            step: 0,
            work: 0,
        }
    }
}

/// Where the induction stands.
enum Induction<'m> {
    /// The search has to look at this many steps before a round of this
    /// length can start.
    WaitingFor(usize),
    Running(Box<Round<'m>>),
    Exhausted,
}

impl Induction<'_> {
    /// Steps that the search has to have looked at.
    fn needs(&self) -> usize {
        match self {
            Self::WaitingFor(length) => *length,
            Self::Running(round) => round.length,
            Self::Exhausted => 0,
        }
    }
}

/// A try to show that `length` steps without any of `open` are always
/// followed by another one.
struct Round<'m> {
    length: usize,
    solver: Unroll<'m>,
    open: Vec<usize>,
    /// Everything in `open` before this index has been decided.
    at: usize,
    /// Targets that can follow. Whatever can follow now can also follow a
    /// smaller set, so one round collects many before the next one starts.
    dropped: Vec<bool>,
}

impl Round<'_> {
    /// `false` when the allowed work ran out.
    fn advance(&mut self) -> bool {
        let model = self.solver.model;
        while let Some(&next) = self.open.get(self.at) {
            if !self.dropped[next] {
                let bad = self.solver.lit(self.length, model.targets[next].bad);
                match self.solver.solve(&[bad]) {
                    Answer::GaveUp => return false,
                    Answer::Unsat => self.solver.clause([!bad]),
                    Answer::Sat => {
                        for &i in &self.open {
                            let bad = model.targets[i].bad;
                            self.dropped[i] |= self.solver.is_true(self.length, bad);
                        }
                    }
                }
            }
            self.at += 1;
        }
        true
    }
}

struct Engine<'m> {
    model: &'m Model,
    limits: Limits,
    search: Unroll<'m>,
    /// `guards[t]` switches on the assumptions of steps `0..=t`.
    guards: Vec<SatLit>,
    lanes: Vec<Lane>,
    induction: Induction<'m>,
    induction_work: u64,
    /// The invariant searches under way, by target.
    searches: BTreeMap<usize, Pdr<'m>>,
    invariant_work: u64,
    out: Evidence,
}

impl<'m> Engine<'m> {
    fn new(model: &'m Model, limits: Limits) -> Self {
        let all = 0..model.targets.len();
        let (mine, rest): (Vec<usize>, Vec<usize>) = all.partition(|&i| matters(&model.targets[i]));
        let mut lanes: Vec<Lane> = mine.into_iter().map(|i| Lane::of(vec![i])).collect();
        if !rest.is_empty() {
            lanes.push(Lane::of(rest));
        }
        Self {
            model,
            limits,
            search: Unroll::new(model, Start::PowerUp, limits.deadline),
            guards: Vec::new(),
            lanes,
            induction: Induction::WaitingFor(1),
            induction_work: 0,
            searches: BTreeMap::new(),
            invariant_work: 0,
            out: Evidence {
                found: sim::seen(model)
                    .into_iter()
                    .map(|attainable| Found::Open {
                        steps: 0,
                        attainable,
                    })
                    .collect(),
                stages: Vec::new(),
                dead_end: None,
            },
        }
    }

    fn has_hit(&self, target: usize) -> bool {
        matches!(self.out.found[target], Found::Hit { .. })
    }

    fn is_open(&self, target: usize) -> bool {
        matches!(self.out.found[target], Found::Open { .. })
    }

    /// Open, and not known to happen.
    fn may_be_provable(&self, target: usize) -> bool {
        matches!(
            self.out.found[target],
            Found::Open {
                attainable: false,
                ..
            }
        )
    }

    fn open(&self, wanted: impl Fn(&Target) -> bool) -> Vec<usize> {
        (0..self.model.targets.len())
            .filter(|&i| self.is_open(i) && wanted(&self.model.targets[i]))
            .collect()
    }

    fn is_broken(&self) -> bool {
        (0..self.model.targets.len())
            .any(|i| self.model.targets[i].role.is_required() && self.has_hit(i))
    }

    fn run(&mut self) -> Result<(), ProveError> {
        while !self.is_broken()
            && !self.open(matters).is_empty()
            && Instant::now() < self.limits.deadline
        {
            // Induction starts from what the search has established.
            let behind = (0..self.lanes.len())
                .filter(|&l| self.is_active(l) && self.lanes[l].step < self.induction.needs())
                .min_by_key(|&l| self.lanes[l].step);
            if let Some(lane) = behind {
                self.look(lane)?;
                continue;
            }
            let lane = self.next_lane();
            let searched: u64 = self.lanes.iter().map(|l| l.work).sum();
            let proving = self.induction_work + self.invariant_work;
            let proof_is_due = lane.is_none() || proving <= searched;
            match lane {
                _ if proof_is_due && self.prove() => {}
                Some(lane) => self.look(lane)?,
                None => break,
            }
        }
        Ok(())
    }

    /// Whether looking further in this lane is possible and of any use.
    fn is_active(&self, lane: usize) -> bool {
        let lane = &self.lanes[lane];
        lane.step < self.out.dead_end.unwrap_or(self.limits.depth)
            && lane.targets.iter().any(|&i| self.is_open(i))
    }

    /// The lane that has cost least so far.
    fn next_lane(&self) -> Option<usize> {
        (0..self.lanes.len())
            .filter(|&l| self.is_active(l))
            .min_by_key(|&l| (self.lanes[l].work, self.lanes[l].step))
    }

    /// Extend the runs by a step. `false` if the assumptions rule that out.
    fn open_step(&mut self, step: usize) -> bool {
        while self.guards.len() <= step {
            let next = self.guards.len();
            let guard = self.search.fresh();
            if let Some(&before) = self.guards.last() {
                self.search.clause([!guard, before]);
            }
            self.search.constrain_if(guard, next);
            self.guards.push(guard);
            if self.search.solve(&[guard]) == Answer::Unsat {
                self.out.dead_end = Some(next);
                return false;
            }
        }
        self.out.dead_end.is_none_or(|end| step < end)
    }

    /// Look one step further in `lane`.
    fn look(&mut self, lane: usize) -> Result<(), ProveError> {
        let before = self.search.work();
        let step = self.lanes[lane].step;
        let finished = !self.open_step(step) || self.look_at(lane, step)?;
        if finished {
            self.lanes[lane].step += 1;
        }
        // Even an easy step costs something, or one lane would run ahead.
        self.lanes[lane].work += self.search.work() - before + 100;
        Ok(())
    }

    /// Find all targets of `lane` that can happen in `step`. `false` when
    /// time ran out.
    fn look_at(&mut self, lane: usize, step: usize) -> Result<bool, ProveError> {
        let guard = self.guards[step];
        let mut open: Vec<usize> = self.lanes[lane].targets.clone();
        open.retain(|&i| self.is_open(i));
        while !open.is_empty() {
            let bads: Vec<_> = open
                .iter()
                .map(|&i| self.search.lit(step, self.model.targets[i].bad))
                .collect();
            let any = self.search.fresh();
            self.search.clause(bads.iter().copied().chain([!any]));
            match self.search.solve(&[guard, any]) {
                Answer::GaveUp => return Ok(false),
                Answer::Unsat => {
                    for (&i, bad) in open.iter().zip(bads) {
                        self.search.clause([!guard, !bad]);
                        if let Found::Open { steps, .. } = &mut self.out.found[i] {
                            *steps = step + 1;
                        }
                    }
                    break;
                }
                Answer::Sat => {
                    let run = self.search.run(step + 1);
                    let (hit, rest): (Vec<usize>, Vec<usize>) = open
                        .into_iter()
                        .partition(|&i| self.search.is_true(step, self.model.targets[i].bad));
                    if hit.is_empty() {
                        return Err(ProveError::Internal("a run without an event".into()));
                    }
                    for i in hit {
                        let bad = self.model.targets[i].bad;
                        let trace = replay(self.model, &run, Start::PowerUp, bad)?;
                        self.out.found[i] = Found::Hit { step, trace };
                    }
                    open = rest;
                }
            }
        }
        Ok(true)
    }

    /// Give the proof method that has cost less another turn. `false` when
    /// neither has anything left to try.
    fn prove(&mut self) -> bool {
        let invariant = self.next_invariant();
        match (&self.induction, invariant) {
            (Induction::Exhausted, None) => return false,
            (Induction::Exhausted, Some(target)) => self.try_invariant(target),
            (_, Some(target)) if self.invariant_work < self.induction_work => {
                self.try_invariant(target);
            }
            _ => self.try_induction(),
        }
        true
    }

    fn try_induction(&mut self) {
        let induction = std::mem::replace(&mut self.induction, Induction::Exhausted);
        let mut round = match induction {
            Induction::Exhausted => return,
            Induction::Running(round) => *round,
            Induction::WaitingFor(length) => {
                let mut open = self.open(|_| true);
                open.retain(|&i| self.may_be_provable(i));
                self.new_round(length, open)
            }
        };
        round.solver.allow(SLICE);
        let before = round.solver.work();
        let finished = round.advance();
        self.induction_work += round.solver.work() - before + 100;
        if !finished {
            self.induction = Induction::Running(Box::new(round));
            return;
        }
        // The search may have reached a target in the meantime.
        let kept: Vec<usize> = round
            .open
            .iter()
            .copied()
            .filter(|&i| !round.dropped[i] && !self.has_hit(i))
            .collect();
        if kept.len() < round.open.len() && !kept.is_empty() {
            self.induction = Induction::Running(Box::new(self.new_round(round.length, kept)));
            return;
        }
        let members: Vec<usize> = kept.into_iter().filter(|&i| self.is_open(i)).collect();
        if !members.is_empty() {
            self.finish(Stage::Induction {
                length: round.length,
                members,
            });
        }
        // A dead end leaves nothing to start a longer one from.
        let longest = self.out.dead_end.unwrap_or(self.limits.depth);
        if round.length < MAX_INDUCTION.min(longest) {
            self.induction = Induction::WaitingFor(round.length + 1);
        }
    }

    fn new_round(&self, length: usize, open: Vec<usize>) -> Round<'m> {
        let mut solver = Unroll::new(self.model, Start::Anywhere, self.limits.deadline);
        for step in 0..=length {
            solver.constrain(step);
            self.use_proved(&mut solver, step);
        }
        for &i in &open {
            for step in 0..length {
                let bad = solver.lit(step, self.model.targets[i].bad);
                solver.clause([!bad]);
            }
        }
        Round {
            length,
            solver,
            open,
            at: 0,
            dropped: vec![false; self.model.targets.len()],
        }
    }

    fn use_proved(&self, solver: &mut Unroll<'_>, step: usize) {
        for &i in self.out.stages.iter().flat_map(Stage::members) {
            let bad = solver.lit(step, self.model.targets[i].bad);
            solver.clause([!bad]);
        }
    }

    fn finish(&mut self, stage: Stage) {
        for &i in stage.members() {
            if let Found::Open { steps, .. } = self.out.found[i] {
                self.out.found[i] = Found::Excluded { steps };
            }
        }
        self.out.stages.push(stage);
    }

    /// The invariant search that has cost least: for an open promise, or for
    /// a scenario that may be impossible.
    fn next_invariant(&mut self) -> Option<usize> {
        let mut open = self.open(matters);
        open.retain(|&i| self.may_be_provable(i));
        self.searches.retain(|i, _| open.contains(i));
        open.into_iter()
            .min_by_key(|i| self.searches.get(i).map_or(0, Pdr::work))
    }

    fn try_invariant(&mut self, i: usize) {
        let known: Vec<_> = self
            .out
            .stages
            .iter()
            .flat_map(Stage::members)
            .map(|&i| self.model.targets[i].bad)
            .collect();
        let (model, deadline) = (self.model, self.limits.deadline);
        let search = self
            .searches
            .entry(i)
            .or_insert_with(|| Pdr::new(model, model.targets[i].bad, deadline));
        let (found, work) = search.advance(&known, SLICE);
        match found {
            Search::Invariant(clauses) => self.finish(Stage::Invariant {
                members: vec![i],
                clauses,
            }),
            // The search will find the run too, with a trace.
            Search::Reached { steps } => {
                self.limits.depth = self.limits.depth.max(steps);
                if let Found::Open { attainable, .. } = &mut self.out.found[i] {
                    *attainable = true;
                }
            }
            Search::GaveUp => {}
        }
        self.invariant_work += work + 100;
    }

    /// For each open promise, find what the proof is missing.
    fn explain(&self) -> Result<Vec<Stuck>, ProveError> {
        if self.is_broken() || self.open(|t| t.role.is_required()).is_empty() {
            return Ok(Vec::new());
        }
        // An unproved hint is what is missing as much as the promise is.
        let claimed = self.open(|t| !t.role.is_cover());
        // This runs after the deadline, on two copies of the design only.
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut solver = Unroll::new(self.model, Start::Anywhere, deadline);
        for step in 0..=1 {
            solver.constrain(step);
            self.use_proved(&mut solver, step);
        }
        for &i in &claimed {
            let bad = solver.lit(0, self.model.targets[i].bad);
            solver.clause([!bad]);
        }
        let mut stuck = Vec::new();
        for i in claimed {
            let bad = self.model.targets[i].bad;
            let last = solver.lit(1, bad);
            if solver.solve(&[last]) == Answer::Sat {
                let trace = replay(self.model, &solver.run(2), Start::Anywhere, bad)?;
                stuck.push(Stuck { target: i, trace });
            }
        }
        Ok(stuck)
    }
}

#[cfg(test)]
mod tests {
    use proptest::prelude::*;
    use svlang::aiger::{self, Aig, Init, Lit};

    use super::*;
    use crate::model::Role;

    const LATCHES: usize = 5;
    const INPUTS: usize = 2;

    /// Gates and picks are indices into the literals built so far.
    #[derive(Debug, Clone)]
    struct Recipe {
        inits: Vec<u8>,
        gates: Vec<(usize, usize)>,
        nexts: Vec<usize>,
        bads: Vec<usize>,
        constraint: Option<usize>,
    }

    fn recipe() -> impl Strategy<Value = Recipe> {
        let pick = any::<usize>;
        (
            prop::collection::vec(0u8..5, LATCHES),
            prop::collection::vec((pick(), pick()), 4..24),
            prop::collection::vec(pick(), LATCHES),
            prop::collection::vec((pick(), pick(), pick()), 3),
            prop::option::of(pick()),
        )
            .prop_map(|(inits, mut gates, nexts, wide, constraint)| {
                // Rare events make for deep runs and real invariants.
                let mut bads = Vec::new();
                for (a, b, c) in wide {
                    gates.push((a, b));
                    let last = 2 * (LATCHES + INPUTS + gates.len());
                    gates.push((last, c));
                    bads.push(last + 2);
                }
                Recipe {
                    inits,
                    gates,
                    nexts,
                    bads,
                    constraint,
                }
            })
    }

    fn build(recipe: &Recipe) -> Model {
        let mut aig = Aig::new();
        let mut lits: Vec<Lit> = vec![aiger::FALSE, aiger::TRUE];
        let latches: Vec<Lit> = recipe
            .inits
            .iter()
            .map(|i| match i {
                0 | 1 => aig.latch(Init::Zero),
                2 | 3 => aig.latch(Init::One),
                _ => aig.latch(Init::Free),
            })
            .collect();
        for &latch in &latches {
            lits.extend([latch, latch ^ 1]);
        }
        for _ in 0..INPUTS {
            let input = aig.input();
            lits.extend([input, input ^ 1]);
        }
        for &(a, b) in &recipe.gates {
            let gate = aig.and(lits[a % lits.len()], lits[b % lits.len()]);
            lits.extend([gate, gate ^ 1]);
        }
        for (&latch, next) in latches.iter().zip(&recipe.nexts) {
            aig.set_next(latch, lits[next % lits.len()]);
        }
        let targets = recipe
            .bads
            .iter()
            .enumerate()
            .map(|(i, bad)| Target {
                name: format!("t{i}"),
                role: [Role::Promise, Role::Hint, Role::Scenario][i],
                source: String::new(),
                event: lits[bad % lits.len()],
                bad: lits[bad % lits.len()],
            })
            .collect();
        aig.constraints
            .extend(recipe.constraint.map(|c| lits[c % lits.len()]));
        Model {
            aig,
            targets,
            ..Model::default()
        }
    }

    /// The first step in which each target can happen, and the first step
    /// that no run reaches, by visiting every state.
    fn exhaustive(model: &Model) -> (Vec<Option<usize>>, Option<usize>) {
        let aig = &model.aig;
        let mut first = vec![None; model.targets.len()];
        let mut layer: BTreeSet<u32> = (0..1 << LATCHES)
            .filter(|state| {
                aig.latches.iter().enumerate().all(|(i, l)| match l.init {
                    Init::Zero => state >> i & 1 == 0,
                    Init::One => state >> i & 1 == 1,
                    _ => true,
                })
            })
            .collect();
        for step in 0..=1usize << LATCHES {
            let mut after = BTreeSet::new();
            for state in &layer {
                for input in 0..1u32 << INPUTS {
                    let values = aig.eval(|leaf| {
                        let leaf = leaf & !1;
                        let at = |of: usize| aig.inputs[of] == leaf;
                        match aig.latches.iter().position(|l| l.lit == leaf) {
                            Some(i) => state >> i & 1 == 1,
                            None => (0..INPUTS).any(|i| at(i) && input >> i & 1 == 1),
                        }
                    });
                    if aig.constraints.iter().any(|&c| !aiger::lit_val(&values, c)) {
                        continue;
                    }
                    for (first, target) in first.iter_mut().zip(&model.targets) {
                        if aiger::lit_val(&values, target.bad) {
                            first.get_or_insert(step);
                        }
                    }
                    let next = aig.latches.iter().enumerate();
                    after.insert(
                        next.map(|(i, l)| u32::from(aiger::lit_val(&values, l.next)) << i)
                            .sum(),
                    );
                }
            }
            if after.is_empty() {
                return (first, Some(step));
            }
            layer = after;
        }
        (first, None)
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(4000))]

        /// Every verdict agrees with a visit to all reachable states.
        #[test]
        fn verdicts_match_exhaustive_search(recipe in recipe()) {
            let model = build(&recipe);
            let limits = Limits {
                depth: 40,
                deadline: Instant::now() + Duration::from_secs(60),
            };
            let (truth, end) = exhaustive(&model);
            let minute = Duration::from_secs(60);
            let out = decide(&model, limits, minute).unwrap();
            prop_assert!(out.unchecked.is_empty());
            let broken = truth[0].is_some();
            for ((status, truth), target) in out.statuses.iter().zip(&truth).zip(&model.targets) {
                match status {
                    Status::Never => prop_assert_eq!(*truth, None),
                    Status::Happens { step, trace } => {
                        prop_assert_eq!(*truth, Some(*step));
                        prop_assert_eq!(trace.steps, step + 1);
                    }
                    Status::NotSeen { steps } => {
                        prop_assert!(truth.is_none_or(|t| t >= *steps));
                        // Only a dead end or a broken promise ends early.
                        if target.role == Role::Promise {
                            prop_assert!(end.is_some(), "a small promise was left open");
                        }
                        prop_assert!(broken || end.is_some() || target.role != Role::Scenario);
                    }
                }
            }
            if let Some(dead) = out.dead_end {
                prop_assert_eq!(end, Some(dead));
            }
            // The checker must not wave through a claim that is false.
            for (i, truth) in truth.iter().enumerate() {
                if truth.is_some() {
                    let lies = [
                        Stage::Induction {
                            length: 1,
                            members: vec![i],
                        },
                        Stage::Invariant {
                            members: vec![i],
                            clauses: vec![vec![(0, true)]],
                        },
                    ];
                    for lie in lies {
                        prop_assert!(certify(&model, &[lie], Instant::now() + minute).is_err());
                    }
                }
            }
        }
    }
}
