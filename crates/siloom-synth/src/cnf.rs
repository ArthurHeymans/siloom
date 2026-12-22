//! CNF encoding of AIG cones for the SAT solver.
//!
//! Callers choose the variables and the order of the clauses: both steer the
//! solver, so changing them changes which proofs fit in a step budget.

use crate::sat::{self, SatResult};

/// Clauses of at most three DIMACS literals; zero marks an unused place.
#[derive(Default)]
pub(crate) struct Cnf(Vec<[i32; 3]>);

impl Cnf {
    /// `lit` is true.
    pub(crate) fn assert(&mut self, lit: i32) {
        self.0.push([lit, 0, 0]);
    }

    /// `out == a & b`.
    pub(crate) fn and(&mut self, out: i32, a: i32, b: i32) {
        self.0.extend([[-out, a, 0], [-out, b, 0], [out, -a, -b]]);
    }

    /// `a != b`, the question of an equivalence proof.
    pub(crate) fn differ(&mut self, a: i32, b: i32) {
        self.0.extend([[a, b, 0], [-a, -b, 0]]);
    }

    pub(crate) fn solve(&self, num_vars: usize, budget: &mut u64) -> SatResult {
        let len = |c: &[i32; 3]| c.iter().position(|&l| l == 0).unwrap_or(3);
        let clauses: Vec<&[i32]> = self.0.iter().map(|c| &c[..len(c)]).collect();
        sat::solve(num_vars, &clauses, budget)
    }
}
