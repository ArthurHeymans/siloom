//! Property-directed reachability: finds an inductive invariant on its own.
//!
//! Follows Eén, Mishchenko and Brayton, *Efficient Implementation of Property
//! Directed Reachability* (FMCAD 2011). Frame `k` over-approximates the
//! states reachable in `k` steps, as a set of blocked cubes. A state that
//! leads to the bad one is blocked in the frame before it, or traced back to
//! a start state.

use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::time::Instant;

use batsat::Lit as SatLit;
use svlang::aiger::{Init, Lit};

use crate::model::Model;
use crate::unroll::{Answer, Start, Unroll};

/// A partial state: values of some latches, by index into `Aig::latches`,
/// sorted.
pub(crate) type Cube = Vec<(u32, bool)>;

pub(crate) enum Search {
    /// No reachable state is in any of these cubes, and none outside them
    /// can make the target happen or step into one.
    Invariant(Vec<Cube>),
    /// The target happens within this many steps.
    Reached {
        steps: usize,
    },
    GaveUp,
}

/// The allowed work or time ran out.
struct GaveUp;

/// A search for one invariant. It can be interrupted and continued.
pub(crate) struct Pdr<'m> {
    model: &'m Model,
    bad: Lit,
    /// One step of the design from a state in the frames.
    step: Unroll<'m>,
    /// One step without assumptions, to generalize a state.
    lift: Unroll<'m>,
    /// `frames[k]` holds the cubes blocked in frame `k` but not in `k + 1`.
    frames: Vec<Vec<Cube>>,
    guards: Vec<SatLit>,
}

impl<'m> Pdr<'m> {
    pub(crate) fn new(model: &'m Model, bad: Lit, deadline: Instant) -> Self {
        let mut step = Unroll::new(model, Start::Anywhere, deadline);
        step.constrain(0);
        let start = step.fresh();
        for latch in &model.aig.latches {
            let value = match latch.init {
                Init::Zero => false,
                Init::One => true,
                _ => continue,
            };
            let lit = step.lit(0, latch.lit);
            step.clause([!start, lit ^ !value]);
        }
        let mut pdr = Self {
            model,
            bad,
            step,
            lift: Unroll::new(model, Start::Anywhere, deadline),
            frames: vec![Vec::new()],
            guards: vec![start],
        };
        pdr.add_frame();
        pdr
    }

    fn add_frame(&mut self) {
        self.frames.push(Vec::new());
        let guard = self.step.fresh();
        self.guards.push(guard);
    }

    /// Search on until the allowed work is spent. The `known` literals never
    /// become true. Also returns the work done.
    pub(crate) fn advance(&mut self, known: &[Lit], allowed: u64) -> (Search, u64) {
        for &lit in known {
            let never = self.step.lit(0, lit);
            self.step.clause([!never]);
        }
        let before = self.work();
        self.step.allow(allowed);
        self.lift.allow(allowed);
        let found = self.run().unwrap_or(Search::GaveUp);
        (found, self.work() - before)
    }

    pub(crate) fn work(&self) -> u64 {
        self.step.work() + self.lift.work()
    }

    fn run(&mut self) -> Result<Search, GaveUp> {
        loop {
            let top = self.frames.len() - 1;
            while let Some(state) = self.bad_state(top)? {
                if let Some(steps) = self.block(state, top)? {
                    return Ok(Search::Reached { steps });
                }
            }
            if let Some(fixed) = self.propagate()? {
                return Ok(Search::Invariant(self.frames.split_off(fixed + 1).concat()));
            }
            self.add_frame();
        }
    }

    /// Literals that restrict the state to frame `frame`.
    fn in_frame(&self, frame: usize) -> impl Iterator<Item = SatLit> {
        self.guards[frame..].iter().copied()
    }

    fn sat(answer: Answer) -> Result<bool, GaveUp> {
        match answer {
            Answer::Sat => Ok(true),
            Answer::Unsat => Ok(false),
            Answer::GaveUp => Err(GaveUp),
        }
    }

    /// The literal for "latch has this value", now or after the step.
    fn latch(unroll: &mut Unroll<'_>, (index, value): (u32, bool), after: bool) -> SatLit {
        let latch = &unroll.model.aig.latches[index as usize];
        let lit = unroll.lit(0, if after { latch.next } else { latch.lit });
        lit ^ !value
    }

    /// A generalized state in frame `frame` where the target happens.
    fn bad_state(&mut self, frame: usize) -> Result<Option<Cube>, GaveUp> {
        let bad = self.step.lit(0, self.bad);
        let given: Vec<_> = self.in_frame(frame).chain([bad]).collect();
        if !Self::sat(self.step.solve(&given))? {
            return Ok(None);
        }
        let bad = self.lift.lit(0, self.bad);
        self.generalize(&[bad]).map(Some)
    }

    /// The part of the current model's state that is enough, with the same
    /// inputs, to respect the assumptions and reach `goal`.
    fn generalize(&mut self, goal: &[SatLit]) -> Result<Cube, GaveUp> {
        let aig = &self.model.aig;
        let escape = self.lift.fresh();
        let mut clause = vec![!escape];
        clause.extend(goal.iter().map(|&g| !g));
        for &constraint in &aig.constraints {
            clause.push(!self.lift.lit(0, constraint));
        }
        self.lift.clause(clause);
        let mut given = vec![escape];
        for &input in &aig.inputs {
            if let Some(value) = self.step.value(0, input) {
                given.push(self.lift.lit(0, input) ^ !value);
            }
        }
        let state: Vec<((u32, bool), SatLit)> = aig
            .latches
            .iter()
            .enumerate()
            .filter_map(|(i, latch)| Some((i as u32, self.step.value(0, latch.lit)?)))
            .map(|part| (part, Self::latch(&mut self.lift, part, false)))
            .collect();
        given.extend(state.iter().map(|&(_, lit)| lit));
        let cube = if Self::sat(self.lift.solve(&given))? {
            // An input the solver left open matters after all.
            state.iter().map(|&(part, _)| part).collect()
        } else {
            state
                .iter()
                .filter(|&&(_, lit)| self.lift.in_core(lit))
                .map(|&(part, _)| part)
                .collect()
        };
        self.lift.clause([!escape]);
        Ok(cube)
    }

    fn has_start_state(&self, cube: &[(u32, bool)]) -> bool {
        cube.iter().all(
            |&(i, value)| match self.model.aig.latches[i as usize].init {
                Init::Zero => !value,
                Init::One => value,
                _ => true,
            },
        )
    }

    /// Whether `cube` can be entered from frame `frame` and outside itself.
    /// If not, the part of it that is already enough for that.
    fn unreachable_part(&mut self, cube: &Cube, frame: usize) -> Result<Option<Cube>, GaveUp> {
        let outside = self.step.fresh();
        let mut clause = vec![!outside];
        for &part in cube {
            clause.push(!Self::latch(&mut self.step, part, false));
        }
        self.step.clause(clause);
        let after: Vec<SatLit> = cube
            .iter()
            .map(|&part| Self::latch(&mut self.step, part, true))
            .collect();
        let given: Vec<_> = self
            .in_frame(frame)
            .chain([outside])
            .chain(after.iter().copied())
            .collect();
        if Self::sat(self.step.solve(&given))? {
            // Not retired yet: the caller reads the model.
            return Ok(None);
        }
        let mut part: Cube = cube
            .iter()
            .zip(&after)
            .filter(|&(_, &lit)| self.step.in_core(lit))
            .map(|(&part, _)| part)
            .collect();
        self.step.clause([!outside]);
        if self.has_start_state(&part) {
            // Keep one latch that no start state agrees with.
            let differs = cube.iter().find(|&&one| !self.has_start_state(&[one]));
            part.extend(differs);
            part.sort_unstable();
        }
        Ok(Some(part))
    }

    /// Block `state` in frame `top`, with everything that leads to it.
    /// `Some(steps)` if a start state does.
    fn block(&mut self, state: Cube, top: usize) -> Result<Option<usize>, GaveUp> {
        // Lowest frame first; the second number is the distance to the target.
        let mut todo = BinaryHeap::from([Reverse((top, 0usize, state))]);
        while let Some(Reverse((frame, distance, cube))) = todo.pop() {
            if frame == 0 || self.has_start_state(&cube) {
                return Ok(Some(frame + distance + 1));
            }
            if self.is_blocked(&cube, frame) {
                continue;
            }
            match self.unreachable_part(&cube, frame - 1)? {
                Some(part) => {
                    let mut part = self.shrink(part, frame - 1)?;
                    let mut frame = frame;
                    while frame < top {
                        match self.unreachable_part(&part, frame)? {
                            Some(smaller) => part = smaller,
                            None => break,
                        }
                        frame += 1;
                    }
                    self.add(part, frame);
                    if frame < top {
                        todo.push(Reverse((frame + 1, distance, cube)));
                    }
                }
                None => {
                    let goal: Vec<SatLit> = cube
                        .iter()
                        .map(|&part| Self::latch(&mut self.lift, part, true))
                        .collect();
                    let before = self.generalize(&goal)?;
                    todo.push(Reverse((frame - 1, distance + 1, before)));
                    todo.push(Reverse((frame, distance, cube)));
                }
            }
        }
        Ok(None)
    }

    fn is_blocked(&self, cube: &Cube, frame: usize) -> bool {
        self.frames[frame..]
            .iter()
            .flatten()
            .any(|blocked| contains(cube, blocked))
    }

    /// Drop latches one at a time while the cube stays unreachable.
    fn shrink(&mut self, mut cube: Cube, frame: usize) -> Result<Cube, GaveUp> {
        let mut i = 0;
        while i < cube.len() && cube.len() > 1 {
            let mut smaller = cube.clone();
            smaller.remove(i);
            if self.has_start_state(&smaller) {
                i += 1;
                continue;
            }
            match self.unreachable_part(&smaller, frame)? {
                Some(part) => cube = part,
                None => i += 1,
            }
        }
        Ok(cube)
    }

    fn add(&mut self, cube: Cube, frame: usize) {
        for older in &mut self.frames[..=frame] {
            older.retain(|old| !contains(old, &cube));
        }
        let mut clause = vec![!self.guards[frame]];
        for &part in &cube {
            clause.push(!Self::latch(&mut self.step, part, false));
        }
        self.step.clause(clause);
        self.frames[frame].push(cube);
    }

    /// Move cubes to later frames where they still hold. `Some(k)` when frame
    /// `k` and the one after it are the same: nothing new can be reached.
    fn propagate(&mut self) -> Result<Option<usize>, GaveUp> {
        for frame in 1..self.frames.len() - 1 {
            for cube in self.frames[frame].clone() {
                if self.unreachable_part(&cube, frame)?.is_some() {
                    self.add(cube, frame + 1);
                }
            }
            if self.frames[frame].is_empty() {
                return Ok(Some(frame));
            }
        }
        Ok(None)
    }
}

/// Whether every state of `cube` is one of `wider`.
fn contains(cube: &Cube, wider: &Cube) -> bool {
    wider.iter().all(|part| cube.binary_search(part).is_ok())
}
