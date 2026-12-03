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
                *budget = budget.checked_sub(1).ok_or(())?;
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
            let lits = self.clauses[conflict].clone();
            for &q in lits.iter().filter(|&&q| Some(q) != p) {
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
    let mut restarts = 0u64;
    let mut conflicts_left = 100 * luby(0);
    loop {
        if let Some(conflict) = s.propagate(budget)? {
            if s.trail_lim.is_empty() {
                return Ok(None);
            }
            let (learnt, back) = s.analyze(conflict);
            s.backtrack(back);
            let asserting = learnt[0];
            if learnt.len() == 1 {
                s.assign(asserting, NO_REASON);
            } else {
                let idx = s.clauses.len();
                s.watches[learnt[0] as usize].push(idx);
                s.watches[learnt[1] as usize].push(idx);
                s.clauses.push(learnt);
                s.assign(asserting, idx);
            }
            conflicts_left = conflicts_left.saturating_sub(1);
            continue;
        }
        if conflicts_left == 0 {
            restarts += 1;
            conflicts_left = 100 * luby(restarts);
            s.backtrack(0);
            continue;
        }
        *budget = budget.checked_sub(1).ok_or(())?;
        let Some(v) = s.pick() else {
            return Ok(Some(s.value));
        };
        s.trail_lim.push(s.trail.len());
        let c = ((v as u32) << 1) | u32::from(!s.phase[v]);
        s.assign(c, NO_REASON);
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
}
