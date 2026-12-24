//! Copies of the design, one per clock step, inside an incremental solver.

use std::time::Instant;

use batsat::{Callbacks, ClauseKind, Lit as SatLit, Solver, SolverInterface, lbool};
use svlang::aiger::{self, Aig, Init, Lit, Node};

use crate::model::Model;

/// Easy questions cause no conflicts but still take time.
const PROPAGATIONS_PER_CONFLICT: u64 = 1000;

/// Counts the solver's conflicts, and stops it when that or the time runs out.
pub(crate) struct Meter {
    deadline: Instant,
    conflicts: u64,
    max_conflicts: u64,
}

impl Callbacks for Meter {
    fn on_new_clause(&mut self, _: &[SatLit], source: ClauseKind) {
        self.conflicts += u64::from(source == ClauseKind::Learnt);
    }

    fn stop(&self) -> bool {
        self.conflicts >= self.max_conflicts || Instant::now() >= self.deadline
    }
}

/// The state that step 0 starts from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Start {
    PowerUp,
    /// Any state at all, reachable or not.
    Anywhere,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Answer {
    Sat,
    Unsat,
    GaveUp,
}

/// Input values per step, and the state before the first one.
#[derive(Debug, Clone)]
pub(crate) struct Run {
    pub(crate) state: Vec<bool>,
    pub(crate) inputs: Vec<Vec<bool>>,
}

pub(crate) struct Unroll<'m> {
    pub(crate) model: &'m Model,
    aig: &'m Aig,
    start: Start,
    solver: Solver<Meter>,
    /// The solver literal of each node per step, once something needs it.
    steps: Vec<Vec<Option<SatLit>>>,
    /// Index into `aig.latches` by variable.
    latch_of: Vec<Option<u32>>,
    yes: SatLit,
    max_work: u64,
}

impl<'m> Unroll<'m> {
    pub(crate) fn new(model: &'m Model, start: Start, deadline: Instant) -> Self {
        let aig = &model.aig;
        let meter = Meter {
            deadline,
            conflicts: 0,
            max_conflicts: u64::MAX,
        };
        let mut solver = Solver::new(batsat::SolverOpts::default(), meter);
        let yes = SatLit::new(solver.new_var_default(), true);
        solver.add_clause_reuse(&mut vec![yes]);
        let mut latch_of = vec![None; aig.nodes.len()];
        for (i, latch) in aig.latches.iter().enumerate() {
            latch_of[aiger::var(latch.lit) as usize] = Some(i as u32);
        }
        Self {
            model,
            aig,
            start,
            solver,
            steps: Vec::new(),
            latch_of,
            yes,
            max_work: u64::MAX,
        }
    }

    /// Effort so far. Unlike time, it is the same in every run.
    pub(crate) fn work(&self) -> u64 {
        self.solver.cb().conflicts + self.solver.num_propagations() / PROPAGATIONS_PER_CONFLICT
    }

    /// Give up after this much more work.
    pub(crate) fn allow(&mut self, work: u64) {
        self.max_work = self.work().saturating_add(work);
    }

    pub(crate) fn fresh(&mut self) -> SatLit {
        SatLit::new(self.solver.new_var_default(), true)
    }

    pub(crate) fn clause(&mut self, lits: impl IntoIterator<Item = SatLit>) {
        let mut lits: Vec<SatLit> = lits.into_iter().collect();
        self.solver.add_clause_reuse(&mut lits);
    }

    /// Require the assumptions of the specification to hold in `step`.
    pub(crate) fn constrain(&mut self, step: usize) {
        self.constrain_if(self.yes, step);
    }

    /// The same, but only while `guard` holds.
    pub(crate) fn constrain_if(&mut self, guard: SatLit, step: usize) {
        for i in 0..self.aig.constraints.len() {
            let holds = self.lit(step, self.aig.constraints[i]);
            self.clause([!guard, holds]);
        }
    }

    /// The solver literal for `lit` in `step`, encoding its logic if needed.
    pub(crate) fn lit(&mut self, step: usize, lit: Lit) -> SatLit {
        while self.steps.len() <= step {
            self.steps.push(vec![None; self.aig.nodes.len()]);
        }
        let mut todo = vec![(step, aiger::var(lit))];
        while let Some(&(at, var)) = todo.last() {
            if self.steps[at][var as usize].is_some() {
                todo.pop();
                continue;
            }
            let value = match self.aig.nodes[var as usize] {
                Node::Const => Some(!self.yes),
                Node::Input => Some(self.fresh()),
                Node::And(a, b) => match (self.known(at, a), self.known(at, b)) {
                    (Some(a), Some(b)) => Some(self.and(a, b)),
                    (a_known, b_known) => {
                        if a_known.is_none() {
                            todo.push((at, aiger::var(a)));
                        }
                        if b_known.is_none() {
                            todo.push((at, aiger::var(b)));
                        }
                        None
                    }
                },
                Node::Latch => {
                    let index = self.latch_of[var as usize].expect("latch node has a latch");
                    let latch = &self.aig.latches[index as usize];
                    if at > 0 {
                        let next = latch.next;
                        let value = self.known(at - 1, next);
                        if value.is_none() {
                            todo.push((at - 1, aiger::var(next)));
                        }
                        value
                    } else {
                        Some(match (self.start, latch.init) {
                            (Start::PowerUp, Init::Zero) => !self.yes,
                            (Start::PowerUp, Init::One) => self.yes,
                            _ => self.fresh(),
                        })
                    }
                }
            };
            if let Some(value) = value {
                self.steps[at][var as usize] = Some(value);
                todo.pop();
            }
        }
        self.known(step, lit).expect("just encoded")
    }

    fn known(&self, step: usize, lit: Lit) -> Option<SatLit> {
        let value = self.steps[step][aiger::var(lit) as usize]?;
        Some(value ^ aiger::is_neg(lit))
    }

    fn and(&mut self, a: SatLit, b: SatLit) -> SatLit {
        if a == !self.yes || b == !self.yes || a == !b {
            return !self.yes;
        }
        if a == self.yes || a == b {
            return b;
        }
        if b == self.yes {
            return a;
        }
        let out = self.fresh();
        self.clause([!out, a]);
        self.clause([!out, b]);
        self.clause([out, !a, !b]);
        out
    }

    pub(crate) fn solve(&mut self, given: &[SatLit]) -> Answer {
        let left = self.max_work.saturating_sub(self.work());
        if left == 0 {
            return Answer::GaveUp;
        }
        let meter = self.solver.cb_mut();
        meter.max_conflicts = meter.conflicts.saturating_add(left);
        let result = self.solver.solve_limited(given);
        if result == lbool::TRUE {
            Answer::Sat
        } else if result == lbool::FALSE {
            Answer::Unsat
        } else {
            Answer::GaveUp
        }
    }

    /// Whether `lit` was needed for the last `Unsat`.
    pub(crate) fn in_core(&self, lit: SatLit) -> bool {
        self.solver.unsat_core().contains(&lit) || self.solver.unsat_core().contains(&!lit)
    }

    /// The value of `lit` in the last model; `None` if it did not matter.
    pub(crate) fn value(&self, step: usize, lit: Lit) -> Option<bool> {
        let lit = self.steps.get(step).and_then(|_| self.known(step, lit))?;
        let value = self.solver.value_lit(lit);
        (value != lbool::UNDEF).then(|| value == lbool::TRUE)
    }

    pub(crate) fn is_true(&self, step: usize, lit: Lit) -> bool {
        self.value(step, lit) == Some(true)
    }

    /// The last model as a run of `steps` steps. What did not matter is 0.
    pub(crate) fn run(&self, steps: usize) -> Run {
        let latches = self.aig.latches.iter();
        let state = match self.start {
            Start::Anywhere => latches.map(|l| self.is_true(0, l.lit)).collect(),
            Start::PowerUp => latches
                .map(|l| match l.init {
                    Init::One => true,
                    Init::Zero => false,
                    _ => self.is_true(0, l.lit),
                })
                .collect(),
        };
        let inputs = (0..steps)
            .map(|step| {
                self.aig
                    .inputs
                    .iter()
                    .map(|&input| self.is_true(step, input))
                    .collect()
            })
            .collect();
        Run { state, inputs }
    }
}
