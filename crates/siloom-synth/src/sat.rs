//! Small deterministic CDCL SAT solver for equivalence checking.
//!
//! Two watched literals, first-UIP clause learning, VSIDS-style variable
//! activity, phase saving and Luby restarts. Clauses use DIMACS-style
//! literals (`v` / `-v`, variables `1..=num_vars`). Every clause visit and
//! decision costs one step of the caller's budget, so results are
//! deterministic for a given budget.

/// Outcome of [`solve`]: `Ok(Some(model))` (indexed by variable, `1` true or
/// `-1` false for every variable `1..=num_vars`; index 0 is unused),
/// `Ok(None)` for UNSAT, or `Err(())` when the budget ran out.
pub(crate) type SatResult = Result<Option<Vec<i8>>, ()>;

const NO_REASON: usize = usize::MAX;

struct Solver {
    clauses: Vec<Vec<u32>>,
    watches: Vec<Vec<usize>>,
    value: Vec<i8>,
    level: Vec<u32>,
    reason: Vec<usize>,
    phase: Vec<bool>,
    activity: Vec<f64>,
    bump: f64,
    trail: Vec<u32>,
    trail_lim: Vec<usize>,
    qhead: usize,
    seen: Vec<bool>,
}

/// Literal code: `2 * var + negated`.
fn code(lit: i32) -> u32 {
    debug_assert!(lit != 0, "0 is not a literal");
    (lit.unsigned_abs() << 1) | u32::from(lit < 0)
}

fn var(c: u32) -> usize {
    (c >> 1) as usize
}

fn lit_value(value: &[i8], c: u32) -> i8 {
    let v = value[var(c)];
    if c & 1 == 1 { -v } else { v }
}

/// Outcome of [`Solver::solve_loop`] distinguishing an assumption-specific
/// UNSAT from a level-0 conflict proving the base clauses themselves UNSAT.
#[derive(Clone, Copy, PartialEq, Eq)]
enum LoopOutcome {
    Sat,
    Unsat,
    UnsatBase,
}

impl Solver {
    fn new(num_vars: usize) -> Self {
        let n = num_vars + 1;
        Self {
            clauses: Vec::new(),
            watches: vec![Vec::new(); 2 * n],
            value: vec![0; n],
            level: vec![0; n],
            reason: vec![NO_REASON; n],
            phase: vec![false; n],
            activity: vec![0.0; n],
            bump: 1.0,
            trail: Vec::new(),
            trail_lim: Vec::new(),
            qhead: 0,
            seen: vec![false; n],
        }
    }

    /// Truth value of literal code `c` (`1`, `-1`, or `0` if unassigned).
    fn lit_value(&self, c: u32) -> i8 {
        lit_value(&self.value, c)
    }

    fn assign(&mut self, c: u32, reason: usize) {
        let v = var(c);
        self.value[v] = if c & 1 == 1 { -1 } else { 1 };
        self.level[v] = self.trail_lim.len() as u32;
        self.reason[v] = reason;
        self.trail.push(c);
    }

    /// Add a clause at decision level 0; `false` if it makes the formula UNSAT.
    fn add_clause(&mut self, lits: &[i32]) -> bool {
        let mut c: Vec<u32> = lits.iter().map(|&l| code(l)).collect();
        c.sort_unstable();
        c.dedup();
        if c.windows(2).any(|w| w[0] ^ 1 == w[1]) {
            return true; // tautology
        }
        c.retain(|&l| self.lit_value(l) != -1);
        if c.iter().any(|&l| self.lit_value(l) == 1) {
            return true;
        }
        match c.len() {
            0 => false,
            1 => {
                self.assign(c[0], NO_REASON);
                true
            }
            _ => {
                let idx = self.clauses.len();
                self.watches[c[0] as usize].push(idx);
                self.watches[c[1] as usize].push(idx);
                self.clauses.push(c);
                true
            }
        }
    }

    /// Unit propagation; returns a conflicting clause index, if any.
    fn propagate(&mut self, budget: &mut u64) -> Result<Option<usize>, ()> {
        while self.qhead < self.trail.len() {
            let false_lit = self.trail[self.qhead] ^ 1;
            self.qhead += 1;
            let mut watchers = std::mem::take(&mut self.watches[false_lit as usize]);
            let mut i = 0;
            while i < watchers.len() {
                let Some(next_b) = budget.checked_sub(1) else {
                    self.watches[false_lit as usize] = watchers;
                    self.qhead -= 1;
                    return Err(());
                };
                *budget = next_b;
                let ci = watchers[i];
                let value = &self.value;
                let clause = &mut self.clauses[ci];
                if clause[0] == false_lit {
                    clause.swap(0, 1);
                }
                let first = clause[0];
                if lit_value(value, first) == 1 {
                    i += 1;
                    continue;
                }
                if let Some(k) = (2..clause.len()).find(|&k| lit_value(value, clause[k]) != -1) {
                    clause.swap(1, k);
                    let new_watch = clause[1];
                    self.watches[new_watch as usize].push(ci);
                    watchers.swap_remove(i);
                    continue;
                }
                if self.lit_value(first) == -1 {
                    self.watches[false_lit as usize] = watchers;
                    return Ok(Some(ci));
                }
                self.assign(first, ci);
                i += 1;
            }
            self.watches[false_lit as usize] = watchers;
        }
        Ok(None)
    }

    fn bump_var(&mut self, v: usize) {
        self.activity[v] += self.bump;
        if self.activity[v] > 1e100 {
            for a in &mut self.activity {
                *a *= 1e-100;
            }
            self.bump *= 1e-100;
        }
    }

    /// First-UIP conflict analysis: learnt clause (asserting literal first)
    /// and the level to backjump to.
    fn analyze(&mut self, mut conflict: usize) -> (Vec<u32>, u32) {
        let current = self.trail_lim.len() as u32;
        let mut learnt = vec![0u32];
        let mut pending = 0;
        let mut index = self.trail.len();
        let mut p: Option<u32> = None;
        loop {
            let clause_len = self.clauses[conflict].len();
            for idx in 0..clause_len {
                let q = self.clauses[conflict][idx];
                if Some(q) == p {
                    continue;
                }
                let v = var(q);
                if !self.seen[v] && self.level[v] > 0 {
                    self.seen[v] = true;
                    self.bump_var(v);
                    if self.level[v] == current {
                        pending += 1;
                    } else {
                        learnt.push(q);
                    }
                }
            }
            // Next seen literal on the trail at the current level.
            loop {
                index -= 1;
                if self.seen[var(self.trail[index])] {
                    break;
                }
            }
            let lit = self.trail[index];
            p = Some(lit);
            self.seen[var(lit)] = false;
            pending -= 1;
            if pending == 0 {
                learnt[0] = lit ^ 1;
                break;
            }
            conflict = self.reason[var(lit)];
        }
        for &q in &learnt[1..] {
            self.seen[var(q)] = false;
        }
        let back = learnt[1..]
            .iter()
            .map(|&q| self.level[var(q)])
            .max()
            .unwrap_or(0);
        // Put a literal of the backjump level second, so it is watched.
        if let Some(k) = (1..learnt.len()).find(|&k| self.level[var(learnt[k])] == back) {
            learnt.swap(1, k);
        }
        self.bump *= 1.0 / 0.95;
        (learnt, back)
    }

    fn backtrack(&mut self, level: u32) {
        let Some(&lim) = self.trail_lim.get(level as usize) else {
            return;
        };
        for &c in &self.trail[lim..] {
            let v = var(c);
            self.phase[v] = c & 1 == 0;
            self.value[v] = 0;
            self.reason[v] = NO_REASON;
        }
        self.trail.truncate(lim);
        self.trail_lim.truncate(level as usize);
        self.qhead = lim;
    }

    /// Unassigned variable with the highest activity (lowest index on ties).
    fn pick(&self) -> Option<usize> {
        let mut best: Option<usize> = None;
        for v in 1..self.value.len() {
            if self.value[v] == 0 && best.is_none_or(|b| self.activity[v] > self.activity[b]) {
                best = Some(v);
            }
        }
        best
    }
    /// Core CDCL loop with optional unit `assumptions` enforced at decision
    /// levels `1..=assumptions.len()`.
    ///
    /// On `Ok(LoopOutcome::Sat)` the satisfying assignment remains in `self.value`.
    /// On `Err(())` the budget ran out with watch lists and `qhead` intact.
    fn solve_loop(&mut self, assumptions: &[i32], budget: &mut u64) -> Result<LoopOutcome, ()> {
        let mut restarts = 0u64;
        let mut conflicts_left = 100 * luby(0);
        loop {
            if let Some(conflict) = self.propagate(budget)? {
                if self.trail_lim.is_empty() {
                    return Ok(LoopOutcome::UnsatBase);
                }
                let (learnt, back) = self.analyze(conflict);
                self.backtrack(back);
                let asserting = learnt[0];
                if learnt.len() == 1 {
                    self.assign(asserting, NO_REASON);
                } else {
                    let idx = self.clauses.len();
                    self.watches[learnt[0] as usize].push(idx);
                    self.watches[learnt[1] as usize].push(idx);
                    self.clauses.push(learnt);
                    self.assign(asserting, idx);
                }
                conflicts_left = conflicts_left.saturating_sub(1);
                continue;
            }
            if conflicts_left == 0 {
                restarts += 1;
                conflicts_left = 100 * luby(restarts);
                self.backtrack(0);
                continue;
            }
            // Enforce assumptions at decision levels `1..=assumptions.len()`.
            let mut decided_assumption = false;
            while self.trail_lim.len() < assumptions.len() {
                let a = code(assumptions[self.trail_lim.len()]);
                match self.lit_value(a) {
                    1 => {
                        self.trail_lim.push(self.trail.len());
                    }
                    -1 => {
                        return Ok(LoopOutcome::Unsat);
                    }
                    _ => {
                        self.trail_lim.push(self.trail.len());
                        self.assign(a, NO_REASON);
                        decided_assumption = true;
                        break;
                    }
                }
            }
            if decided_assumption {
                continue;
            }
            *budget = budget.checked_sub(1).ok_or(())?;
            let Some(v) = self.pick() else {
                return Ok(LoopOutcome::Sat);
            };
            self.trail_lim.push(self.trail.len());
            let c = ((v as u32) << 1) | u32::from(!self.phase[v]);
            self.assign(c, NO_REASON);
        }
    }
}

/// Luby sequence (1, 1, 2, 1, 1, 2, 4, ...), 0-based.
fn luby(mut i: u64) -> u64 {
    let (mut size, mut seq) = (1u64, 0u32);
    while size < i + 1 {
        seq += 1;
        size = 2 * size + 1;
    }
    while size - 1 != i {
        size = (size - 1) >> 1;
        seq -= 1;
        i %= size;
    }
    1 << seq
}

/// Solve `clauses` over variables `1..=num_vars` within `budget` steps.
pub(crate) fn solve(num_vars: usize, clauses: &[&[i32]], budget: &mut u64) -> SatResult {
    let mut s = Solver::new(num_vars);
    for c in clauses {
        if !s.add_clause(c) {
            return Ok(None);
        }
    }
    match s.solve_loop(&[], budget)? {
        LoopOutcome::Sat => Ok(Some(s.value)),
        LoopOutcome::Unsat | LoopOutcome::UnsatBase => Ok(None),
    }
}

/// Reusable CDCL SAT solver supporting incremental unit-assumption queries
/// while retaining learned clauses across calls (no clause deletion; intended
/// for short-lived window queries).
pub(crate) struct IncrementalSolver {
    inner: Solver,
    unsat_base: bool,
}

impl IncrementalSolver {
    pub(crate) fn new(num_vars: usize, clauses: &[Vec<i32>]) -> Self {
        let mut inner = Solver::new(num_vars);
        let mut unsat_base = false;
        for c in clauses {
            if !inner.add_clause(c) {
                unsat_base = true;
                break;
            }
        }
        Self { inner, unsat_base }
    }

    /// Check satisfiability of base clauses conjoined with unit `assumptions`.
    /// Returns `Ok(true)` if SAT, `Ok(false)` if UNSAT, or `Err(())` if `budget` ran out.
    ///
    /// Safe to reuse after `Err(())`: interrupted propagation restores both
    /// watch lists and the propagation cursor before backtracking to level 0.
    pub(crate) fn solve_assumptions(
        &mut self,
        assumptions: &[i32],
        budget: &mut u64,
    ) -> Result<bool, ()> {
        if self.unsat_base {
            return Ok(false);
        }
        self.inner.backtrack(0);
        let res = self.inner.solve_loop(assumptions, budget);
        self.inner.backtrack(0);
        match res? {
            LoopOutcome::Sat => Ok(true),
            LoopOutcome::Unsat => Ok(false),
            LoopOutcome::UnsatBase => {
                self.unsat_base = true;
                Ok(false)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(num_vars: usize, clauses: &[&[i32]]) -> Option<Vec<i8>> {
        let mut budget = 1_000_000;
        let result = solve(num_vars, clauses, &mut budget).expect("within budget");
        if let Some(model) = &result {
            for c in clauses {
                assert!(
                    c.iter()
                        .any(|&l| model[l.unsigned_abs() as usize] == l.signum() as i8),
                    "model violates {c:?}"
                );
            }
        }
        result
    }

    #[test]
    fn solves_small_formulas() {
        assert!(check(2, &[&[1, 2], &[-1], &[-2, 1]]).is_none());
        assert!(check(3, &[&[1, 2], &[-1, 3], &[-2, 3], &[-3, 1]]).is_some());
        assert!(check(1, &[]).is_some());
        assert!(check(1, &[&[]]).is_none());
    }

    #[test]
    fn proves_pigeonhole_unsat() {
        // 4 pigeons in 3 holes; var(p, h) = 3p + h + 1.
        let v = |p: i32, h: i32| 3 * p + h + 1;
        let mut clauses: Vec<Vec<i32>> =
            (0..4).map(|p| (0..3).map(|h| v(p, h)).collect()).collect();
        for h in 0..3 {
            for p in 0..4 {
                for q in p + 1..4 {
                    clauses.push(vec![-v(p, h), -v(q, h)]);
                }
            }
        }
        let refs: Vec<&[i32]> = clauses.iter().map(Vec::as_slice).collect();
        assert!(check(12, &refs).is_none());
    }

    #[test]
    fn proves_reassociated_xor_chains_equal() {
        // a = x1 ^ ... ^ x12 built left-to-right, b built right-to-left; assert a != b.
        let n = 12;
        let mut clauses: Vec<Vec<i32>> = Vec::new();
        let mut next = n + 1;
        let mut xor = |a: i32, b: i32, clauses: &mut Vec<Vec<i32>>| {
            let o = next;
            next += 1;
            clauses.extend([
                vec![-o, a, b],
                vec![-o, -a, -b],
                vec![o, -a, b],
                vec![o, a, -b],
            ]);
            o
        };
        let mut a = 1;
        for x in 2..=n {
            a = xor(a, x, &mut clauses);
        }
        let mut b = n;
        for x in (1..n).rev() {
            b = xor(x, b, &mut clauses);
        }
        clauses.push(vec![a, b]);
        clauses.push(vec![-a, -b]);
        let refs: Vec<&[i32]> = clauses.iter().map(Vec::as_slice).collect();
        let mut budget = 10_000_000;
        assert_eq!(solve((next - 1) as usize, &refs, &mut budget), Ok(None));
    }

    struct Lcg(u64);
    impl Lcg {
        fn next_u64(&mut self) -> u64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            self.0
        }
        fn range(&mut self, upper: usize) -> usize {
            ((self.next_u64() >> 16) as usize) % upper
        }
    }

    fn gen_random_cnf(
        rng: &mut Lcg,
        num_vars: usize,
        num_clauses: usize,
        max_k: usize,
    ) -> Vec<Vec<i32>> {
        (0..num_clauses)
            .map(|_| {
                let k = 1 + rng.range(max_k);
                (0..k)
                    .map(|_| {
                        let v = 1 + rng.range(num_vars) as i32;
                        if rng.range(2) == 0 { v } else { -v }
                    })
                    .collect()
            })
            .collect()
    }

    fn bruteforce_sat(num_vars: usize, clauses: &[Vec<i32>]) -> bool {
        debug_assert!(num_vars <= 16);
        for mask in 0u32..(1u32 << num_vars) {
            let sat = clauses.iter().all(|c| {
                c.iter().any(|&lit| {
                    let v = lit.unsigned_abs() - 1;
                    let val = ((mask >> v) & 1) != 0;
                    if lit > 0 { val } else { !val }
                })
            });
            if sat {
                return true;
            }
        }
        false
    }

    fn varisat_sat(clauses: &[Vec<i32>]) -> bool {
        use varisat::{ExtendFormula, Lit, Solver as VariSolver};
        let mut solver = VariSolver::new();
        for c in clauses {
            let lits: Vec<Lit> = c.iter().map(|&l| Lit::from_dimacs(l as isize)).collect();
            solver.add_clause(&lits);
        }
        solver.solve().expect("varisat solve")
    }

    #[test]
    fn differential_against_bruteforce_small_cnfs() {
        let mut rng = Lcg(0x51a7_d1ff_0000_0001);
        let mut sat_count = 0usize;
        let mut unsat_count = 0usize;
        for case in 0..300 {
            let num_vars = 4 + rng.range(9); // 4..=12
            let num_clauses = 1 + rng.range(num_vars * 6);
            let clauses = gen_random_cnf(&mut rng, num_vars, num_clauses, 4);
            let refs: Vec<&[i32]> = clauses.iter().map(Vec::as_slice).collect();
            let got = check(num_vars, &refs).is_some();
            let expected = bruteforce_sat(num_vars, &clauses);
            assert_eq!(
                got,
                expected,
                "case {case}: siloom sat={got}, bruteforce={expected} (vars={num_vars}, clauses={})",
                clauses.len()
            );
            if expected {
                sat_count += 1;
            } else {
                unsat_count += 1;
            }
        }
        assert!(
            sat_count > 50 && unsat_count > 50,
            "weak mix: {sat_count}/{unsat_count}"
        );
    }

    #[test]
    fn differential_against_varisat_phase_transition() {
        let mut rng = Lcg(0x51a7_d1ff_0000_0002);
        let mut sat_count = 0usize;
        let mut unsat_count = 0usize;
        for case in 0..120 {
            let num_vars = 18 + rng.range(22); // 18..=39
            // Hover around the 3-SAT phase transition (~4.26x) to force deep CDCL + restarts.
            let num_clauses = (num_vars * (38 + rng.range(12))) / 10;
            let clauses: Vec<Vec<i32>> = (0..num_clauses)
                .map(|_| {
                    (0..3)
                        .map(|_| {
                            let v = 1 + rng.range(num_vars) as i32;
                            if rng.range(2) == 0 { v } else { -v }
                        })
                        .collect()
                })
                .collect();
            let refs: Vec<&[i32]> = clauses.iter().map(Vec::as_slice).collect();
            let mut budget = 20_000_000;
            let Ok(res) = solve(num_vars, &refs, &mut budget) else {
                continue;
            };
            if let Some(model) = &res {
                for c in &clauses {
                    assert!(
                        c.iter()
                            .any(|&l| model[l.unsigned_abs() as usize] == l.signum() as i8),
                        "case {case}: model violates {c:?}"
                    );
                }
            }
            let got = res.is_some();
            let expected = varisat_sat(&clauses);
            assert_eq!(
                got, expected,
                "case {case}: siloom sat={got}, varisat={expected} (vars={num_vars}, clauses={num_clauses})"
            );
            if expected {
                sat_count += 1;
            } else {
                unsat_count += 1;
            }
        }
        assert!(
            sat_count > 20 && unsat_count > 20,
            "weak mix: {sat_count}/{unsat_count}"
        );
    }

    #[test]
    fn incremental_solver_matches_bruteforce_under_assumptions() {
        let mut rng = Lcg(0x51a7_1234_abcd_0001);
        let mut sat_q = 0usize;
        let mut unsat_q = 0usize;
        for case in 0..60 {
            let num_vars = 6 + rng.range(6); // 6..=11
            let num_clauses = 4 + rng.range(num_vars * 4);
            let clauses = gen_random_cnf(&mut rng, num_vars, num_clauses, 3);
            let mut inc = IncrementalSolver::new(num_vars, &clauses);
            for q in 0..16 {
                let k = 1 + rng.range(4);
                let mut assumps = Vec::with_capacity(k);
                for _ in 0..k {
                    let v = 1 + rng.range(num_vars) as i32;
                    let lit = if rng.range(2) == 0 { v } else { -v };
                    if !assumps.iter().any(|&a: &i32| a.abs() == v) {
                        assumps.push(lit);
                    }
                }
                let mut budget = 1_000_000;
                let got = inc
                    .solve_assumptions(&assumps, &mut budget)
                    .expect("within budget");
                let mut full = clauses.clone();
                for &a in &assumps {
                    full.push(vec![a]);
                }
                let expected = bruteforce_sat(num_vars, &full);
                assert_eq!(
                    got, expected,
                    "case {case} q {q}: inc={got} expected={expected} assumps={assumps:?}"
                );
                if expected {
                    sat_q += 1;
                } else {
                    unsat_q += 1;
                }
            }
        }
        assert!(sat_q > 100 && unsat_q > 100, "weak mix: {sat_q}/{unsat_q}");
    }

    #[test]
    fn incremental_solver_timeout_preserves_watches_and_soundness() {
        // Minimal watch-loss reproducer: base clause (a | b).
        // Interrupt propagation on [-a] and [-b] with budget=0, then query [-a, -b].
        let mut inc = IncrementalSolver::new(2, &[vec![1, 2]]);
        let mut b0 = 0;
        assert_eq!(inc.solve_assumptions(&[-1], &mut b0), Err(()));
        let mut b1 = 0;
        assert_eq!(inc.solve_assumptions(&[-2], &mut b1), Err(()));
        let mut b2 = 1_000;
        assert_eq!(
            inc.solve_assumptions(&[-1, -2], &mut b2),
            Ok(false),
            "timed-out queries must not drop watches and cause false SAT"
        );

        // Interruption during level-0 unit propagation must resume cleanly.
        // Order binary clauses before unit `[1]` so they remain watched until propagate().
        let mut lvl0 = IncrementalSolver::new(3, &[vec![-2, 3], vec![-1, 2], vec![1]]);
        let mut b = 0;
        assert_eq!(lvl0.solve_assumptions(&[-3], &mut b), Err(()));
        let mut b_full = 1_000;
        assert_eq!(lvl0.solve_assumptions(&[-3], &mut b_full), Ok(false));
        let mut b_sat = 1_000;
        assert_eq!(lvl0.solve_assumptions(&[3], &mut b_sat), Ok(true));

        // Randomized alternating tight-budget timeouts and full-budget queries
        // on the same solver instance.
        let mut rng = Lcg(0xdead_beef_cafe_0002);
        let mut timeouts = 0usize;
        let mut verified = 0usize;
        for case in 0..40 {
            let num_vars = 6 + rng.range(5);
            let num_clauses = 6 + rng.range(num_vars * 4);
            let clauses = gen_random_cnf(&mut rng, num_vars, num_clauses, 3);
            let mut inc = IncrementalSolver::new(num_vars, &clauses);
            for q in 0..20 {
                let k = 1 + rng.range(4);
                let mut assumps = Vec::with_capacity(k);
                for _ in 0..k {
                    let v = 1 + rng.range(num_vars) as i32;
                    let lit = if rng.range(2) == 0 { v } else { -v };
                    if !assumps.iter().any(|&a: &i32| a.abs() == v) {
                        assumps.push(lit);
                    }
                }
                // Alternate tiny budgets (0..=5) with full budgets.
                let mut budget = if q % 2 == 0 {
                    rng.range(6) as u64
                } else {
                    1_000_000
                };
                match inc.solve_assumptions(&assumps, &mut budget) {
                    Err(()) => {
                        timeouts += 1;
                    }
                    Ok(got) => {
                        let mut full = clauses.clone();
                        for &a in &assumps {
                            full.push(vec![a]);
                        }
                        let expected = bruteforce_sat(num_vars, &full);
                        assert_eq!(
                            got, expected,
                            "case {case} q {q}: inc={got} expected={expected} assumps={assumps:?}"
                        );
                        verified += 1;
                    }
                }
            }
        }
        assert!(timeouts > 50, "expected timeouts, got {timeouts}");
        assert!(verified > 300, "expected verified queries, got {verified}");
    }
}
