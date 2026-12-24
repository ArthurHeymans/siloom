//! Checks a finished proof again, from the design alone.
//!
//! The search uses a fast solver on lazily built copies of the design, with
//! clauses added and retired along the way. A mistake there could claim a
//! proof that does not exist. This module shares none of it: it writes each
//! proof obligation out as a plain formula and gives it to a second,
//! unrelated SAT solver.

use std::collections::BTreeSet;
use std::time::Instant;

use rayon::prelude::*;
use svlang::aiger::{self, Init, Lit, Node};
use varisat::ExtendFormula;

use crate::ProveError;
use crate::model::Model;
use crate::pdr::Cube;

/// One step of a proof. It may rely on the members of earlier stages.
#[derive(Debug, Clone)]
pub(crate) enum Stage {
    /// No member happens in the first `length` steps of a run, and `length`
    /// steps without any member are always followed by another.
    Induction { length: usize, members: Vec<usize> },
    /// No reachable state is in any of the cubes, and no member can happen
    /// outside them.
    Invariant {
        members: Vec<usize>,
        clauses: Vec<Cube>,
    },
}

impl Stage {
    pub(crate) fn members(&self) -> &[usize] {
        match self {
            Self::Induction { members, .. } | Self::Invariant { members, .. } => members,
        }
    }
}

/// Targets shown never to happen. Only [`certify`] can make one.
#[derive(Debug)]
pub(crate) struct Certified(BTreeSet<usize>);

impl Certified {
    pub(crate) fn contains(&self, target: usize) -> bool {
        self.0.contains(&target)
    }
}

/// Check `stages` in order. A stage that takes too long is left out, and so
/// is a later one that needed it.
pub(crate) fn certify(
    model: &Model,
    stages: &[Stage],
    deadline: Instant,
) -> Result<Certified, ProveError> {
    let mut certified = BTreeSet::new();
    let mut complete = true;
    for stage in stages {
        let proved: Vec<Lit> = certified
            .iter()
            .map(|&i: &usize| model.targets[i].bad)
            .collect();
        let answers = obligations(model, stage, &proved)
            .into_iter()
            .map(|formula| formula.solve(deadline));
        match answers.max().unwrap_or(Check::Holds) {
            Check::Holds => certified.extend(stage.members()),
            Check::Fails if complete => {
                return Err(ProveError::Internal("a proof failed its check".into()));
            }
            Check::Fails | Check::OutOfTime => complete = false,
        }
    }
    Ok(Certified(certified))
}

/// Ordered from best to worst.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Check {
    Holds,
    OutOfTime,
    Fails,
}

/// Formulas that must all hold for `stage` to be right.
fn obligations(model: &Model, stage: &Stage, proved: &[Lit]) -> Vec<Formula> {
    let bads: Vec<Lit> = stage
        .members()
        .iter()
        .map(|&i| model.targets[i].bad)
        .collect();
    match stage {
        Stage::Induction { length, .. } => {
            // Within the first steps of a run ...
            let mut all: Vec<Formula> = (0..*length)
                .map(|last| {
                    let mut f = Formula::default();
                    let steps = f.steps(model, true, last + 1);
                    f.any(&steps[last], &bads);
                    f
                })
                .collect();
            // ... and after `length` clean ones from any state.
            let mut f = Formula::default();
            let steps = f.steps(model, false, length + 1);
            for step in &steps {
                f.none(step, proved);
            }
            for step in &steps[..*length] {
                f.none(step, &bads);
            }
            f.any(&steps[*length], &bads);
            all.push(f);
            all
        }
        Stage::Invariant { clauses, .. } => {
            let latches: Vec<Lit> = model.aig.latches.iter().map(|l| l.lit).collect();
            let enters = |f: &mut Formula, step: &[i32]| {
                let inside: Vec<i32> = clauses
                    .iter()
                    .map(|cube| {
                        let parts: Vec<i32> = cube
                            .iter()
                            .map(|&(i, v)| signed(value(step, latches[i as usize]), v))
                            .collect();
                        f.and(&parts)
                    })
                    .collect();
                f.never.extend(inside);
            };
            let outside = |f: &mut Formula, step: &[i32]| {
                for cube in clauses {
                    let clause = cube
                        .iter()
                        .map(|&(i, v)| -signed(value(step, latches[i as usize]), v))
                        .collect();
                    f.clauses.push(clause);
                }
            };
            let mut start = Formula::default();
            let steps = start.steps(model, true, 1);
            enters(&mut start, &steps[0]);

            let mut stays = Formula::default();
            let steps = stays.steps(model, false, 2);
            stays.none(&steps[0], proved);
            outside(&mut stays, &steps[0]);
            enters(&mut stays, &steps[1]);

            let mut safe = Formula::default();
            let steps = safe.steps(model, false, 1);
            safe.none(&steps[0], proved);
            outside(&mut safe, &steps[0]);
            safe.any(&steps[0], &bads);
            vec![start, stays, safe]
        }
    }
}

fn signed(lit: i32, value: bool) -> i32 {
    if value { lit } else { -lit }
}

fn value(step: &[i32], lit: Lit) -> i32 {
    signed(step[aiger::var(lit) as usize], !aiger::is_neg(lit))
}

/// Clauses over variables `1..=vars`, in DIMACS form, and literals that must
/// each be impossible together with them.
#[derive(Default)]
struct Formula {
    vars: i32,
    clauses: Vec<Vec<i32>>,
    never: Vec<i32>,
}

impl Formula {
    fn fresh(&mut self) -> i32 {
        self.vars += 1;
        self.vars
    }

    fn and(&mut self, parts: &[i32]) -> i32 {
        let out = self.fresh();
        self.clauses.extend(parts.iter().map(|&p| vec![-out, p]));
        let back = parts.iter().map(|&p| -p).chain([out]).collect();
        self.clauses.push(back);
        out
    }

    /// `count` consecutive steps in which the assumptions hold, as the
    /// variable of every node.
    fn steps(&mut self, model: &Model, from_start: bool, count: usize) -> Vec<Vec<i32>> {
        let aig = &model.aig;
        let no = self.fresh();
        self.clauses.push(vec![-no]);
        let mut steps: Vec<Vec<i32>> = Vec::with_capacity(count);
        for at in 0..count {
            let mut step = vec![0; aig.nodes.len()];
            for latch in &aig.latches {
                step[aiger::var(latch.lit) as usize] = match (steps.last(), latch.init) {
                    (Some(before), _) => value(before, latch.next),
                    (None, Init::Zero) if from_start => no,
                    (None, Init::One) if from_start => -no,
                    (None, _) => self.fresh(),
                };
            }
            // Operands come before the gates that use them.
            for (var, node) in aig.nodes.iter().enumerate() {
                match *node {
                    Node::Const => step[var] = no,
                    Node::Input => step[var] = self.fresh(),
                    Node::Latch => {}
                    Node::And(a, b) => {
                        let parts = [value(&step, a), value(&step, b)];
                        assert!(!parts.contains(&0), "gate {var} before its operand");
                        step[var] = self.and(&parts);
                    }
                }
            }
            debug_assert_eq!(steps.len(), at);
            for &constraint in &aig.constraints {
                self.clauses.push(vec![value(&step, constraint)]);
            }
            steps.push(step);
        }
        steps
    }

    fn any(&mut self, step: &[i32], lits: &[Lit]) {
        self.never.extend(lits.iter().map(|&l| value(step, l)));
    }

    fn none(&mut self, step: &[i32], lits: &[Lit]) {
        self.clauses
            .extend(lits.iter().map(|&l| vec![-value(step, l)]));
    }

    /// Whether every literal in `never` is impossible.
    fn solve(&self, deadline: Instant) -> Check {
        if self.never.is_empty() {
            return Check::Holds;
        }
        let literal = |&lit: &i32| varisat::Lit::from_dimacs(lit as isize);
        // Many small questions are far easier than a single large one, and
        // what a solver learns from one helps with the next.
        let share = self.never.len().div_ceil(rayon::current_num_threads());
        self.never
            .par_chunks(share)
            .map(|cases| {
                let mut solver = varisat::Solver::new();
                for clause in &self.clauses {
                    solver.add_clause(&clause.iter().map(literal).collect::<Vec<_>>());
                }
                for lit in cases {
                    if Instant::now() >= deadline {
                        return Check::OutOfTime;
                    }
                    solver.assume(&[literal(lit)]);
                    match solver.solve() {
                        Ok(false) => {}
                        Ok(true) => return Check::Fails,
                        Err(_) => return Check::OutOfTime,
                    }
                }
                Check::Holds
            })
            .max()
            .unwrap_or(Check::Holds)
    }
}
