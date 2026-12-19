//! Unified fixed-capacity truth table (`0..=10` variables, `<= 1024` bits)
//! shared by LUT collapsing, Ashenhurst-Curtis / Shannon decomposition,
//! exact windowed ODC/SDC resubstitution, and DFF don't-care simplification.

use siloom_ir::Signal;

use crate::truth_table::VAR_TT_6;

/// Maximum variables supported by [`Tt`].
pub(crate) const MAX_TT_VARS: usize = 10;

/// 10-variable truth table backing array (1024 bits), exposed for `dff_opt`.
pub(crate) type Tt10 = [u64; 16];

/// Fixed-capacity truth table over `0..=10` variables.
///
/// Only the first `words_for(n_vars)` 64-bit words are active; hot loops
/// touch only those words (1 word for `<= 6` vars, 2 for 7, 8 for 9, 16 for 10).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Tt {
    words: [u64; 16],
    n_vars: usize,
}

impl Tt {
    #[inline]
    pub(crate) const fn n_vars(&self) -> usize {
        self.n_vars
    }

    #[inline]
    pub(crate) const fn word(&self, idx: usize) -> u64 {
        self.words[idx]
    }

    #[inline]
    pub(crate) fn set_word_or(&mut self, idx: usize, val: u64) {
        self.words[idx] |= val;
    }

    #[inline]
    pub(crate) const fn words_for(n_vars: usize) -> usize {
        if n_vars <= 6 {
            1
        } else {
            1usize << (n_vars - 6)
        }
    }

    #[inline]
    pub(crate) const fn valid_mask(n_vars: usize) -> u64 {
        if n_vars >= 6 {
            u64::MAX
        } else {
            (1u64 << (1usize << n_vars)) - 1
        }
    }

    #[inline]
    pub(crate) const fn words_len(&self) -> usize {
        Self::words_for(self.n_vars)
    }

    #[inline]
    pub(crate) const fn zero(n_vars: usize) -> Self {
        assert!(n_vars <= MAX_TT_VARS);
        Self {
            words: [0u64; 16],
            n_vars,
        }
    }

    #[inline]
    pub(crate) fn one(n_vars: usize) -> Self {
        assert!(n_vars <= MAX_TT_VARS);
        let mut words = [0u64; 16];
        let nw = Self::words_for(n_vars);
        let mask = Self::valid_mask(n_vars);
        for w in words.iter_mut().take(nw) {
            *w = mask;
        }
        Self { words, n_vars }
    }

    #[inline]
    pub(crate) fn from_words(n_vars: usize, mut words: [u64; 16]) -> Self {
        assert!(n_vars <= MAX_TT_VARS);
        if n_vars < 6 {
            words[0] &= Self::valid_mask(n_vars);
        }
        Self { words, n_vars }
    }

    /// Truth table of variable `v < n_vars` over `n_vars` variables.
    pub(crate) fn var(n_vars: usize, v: usize) -> Self {
        assert!(n_vars <= MAX_TT_VARS && v < n_vars);
        let mut words = [0u64; 16];
        let nw = Self::words_for(n_vars);
        let mask = Self::valid_mask(n_vars);
        if v < 6 {
            let pat = VAR_TT_6[v] & mask;
            for w in words.iter_mut().take(nw) {
                *w = pat;
            }
        } else {
            let bit = 1usize << (v - 6);
            for (w, slot) in words.iter_mut().enumerate().take(nw) {
                if (w & bit) != 0 {
                    *slot = u64::MAX;
                }
            }
        }
        Self { words, n_vars }
    }

    #[inline]
    pub(crate) fn get_bit(&self, m: usize) -> bool {
        ((self.words[m >> 6] >> (m & 63)) & 1) != 0
    }

    #[inline]
    pub(crate) fn set_bit(&mut self, m: usize) {
        self.words[m >> 6] |= 1u64 << (m & 63);
    }

    #[inline]
    pub(crate) fn is_zero(&self) -> bool {
        self.words[..self.words_len()].iter().all(|&w| w == 0)
    }

    #[inline]
    pub(crate) fn is_one(&self) -> bool {
        let mask = Self::valid_mask(self.n_vars);
        self.words[..self.words_len()].iter().all(|&w| w == mask)
    }

    /// Evaluate a `<= 4`-input LUT (`table`, `arity`) over `n_vars`-variable inputs.
    pub(crate) fn eval_lut(n_vars: usize, table: u16, in_tts: &[Tt]) -> Self {
        let arity = in_tts.len();
        let nw = Self::words_for(n_vars);
        let valid = Self::valid_mask(n_vars);
        let mut out = [0u64; 16];
        for row in 0..(1usize << arity) {
            if ((table >> row) & 1) == 0 {
                continue;
            }
            for (w, word) in out[..nw].iter_mut().enumerate() {
                let mut term = valid;
                for (bit, itt) in in_tts.iter().enumerate() {
                    if ((row >> bit) & 1) != 0 {
                        term &= itt.words[w];
                    } else {
                        term &= !itt.words[w];
                    }
                }
                *word |= term;
            }
        }
        Self { words: out, n_vars }
    }

    /// Return true iff this truth table depends on variable `v < self.n_vars`.
    pub(crate) fn depends_on(&self, v: usize) -> bool {
        let nw = self.words_len();
        if v < 6 {
            let mask = VAR_TT_6[v] & Self::valid_mask(self.n_vars);
            let shift = 1usize << v;
            let valid = Self::valid_mask(self.n_vars);
            for &word in self.words.iter().take(nw) {
                let lo = word & (!mask & valid);
                let hi = (word & mask) >> shift;
                if lo != hi {
                    return true;
                }
            }
            false
        } else {
            let step = 1usize << (v - 6);
            for w in 0..nw {
                if (w & step) == 0 && self.words[w] != self.words[w | step] {
                    return true;
                }
            }
            false
        }
    }

    /// Strip redundant support variables, returning `(essential_signals, reduced_tt)`.
    pub(crate) fn reduce(&self, vars: &[Signal]) -> (Vec<Signal>, Tt) {
        let mut ess: Vec<usize> = Vec::with_capacity(vars.len());
        for v in 0..vars.len() {
            if self.depends_on(v) {
                ess.push(v);
            }
        }
        let k = ess.len();
        if k == vars.len() {
            return (vars.to_vec(), *self);
        }
        let mut out = Tt::zero(k);
        for m in 0..(1usize << k) {
            let mut src = 0usize;
            for (bit, &v) in ess.iter().enumerate() {
                if ((m >> bit) & 1) != 0 {
                    src |= 1usize << v;
                }
            }
            if self.get_bit(src) {
                out.set_bit(m);
            }
        }
        let out_vars = ess.into_iter().map(|v| vars[v]).collect();
        (out_vars, out)
    }

    /// Extract a `<= 4`-input `(signals, table_u16)` iff essential support has `<= 4` variables.
    pub(crate) fn extract_lut4(&self, vars: &[Signal]) -> Option<(Vec<Signal>, u16)> {
        let mut ess: Vec<usize> = Vec::with_capacity(4);
        for v in 0..vars.len() {
            if self.depends_on(v) {
                if ess.len() >= 4 {
                    return None;
                }
                ess.push(v);
            }
        }
        let k = ess.len();
        let mut out_tt = 0u16;
        for row in 0..(1usize << k) {
            let mut src = 0usize;
            for (bit, &v) in ess.iter().enumerate() {
                if ((row >> bit) & 1) != 0 {
                    src |= 1usize << v;
                }
            }
            if self.get_bit(src) {
                out_tt |= 1u16 << row;
            }
        }
        let out_vars = ess.into_iter().map(|v| vars[v]).collect();
        Some((out_vars, out_tt))
    }

    /// Check if `f` can be realized as a `cand_tts.len()`-input LUT (`<= 4`)
    /// over `cand_tts` on all minterms where `care` is 1.
    pub(crate) fn fit_under_care(f: &Tt, care: &Tt, cand_tts: &[Tt]) -> Option<u16> {
        let k = cand_tts.len();
        debug_assert!(k <= 4);
        let nw = f.words_len();
        let mut out_tt = 0u16;
        for row in 0..(1usize << k) {
            let mut has0 = false;
            let mut has1 = false;
            for w in 0..nw {
                let mut m = care.words[w];
                for (bit, ctt) in cand_tts.iter().enumerate() {
                    if ((row >> bit) & 1) != 0 {
                        m &= ctt.words[w];
                    } else {
                        m &= !ctt.words[w];
                    }
                }
                if m == 0 {
                    continue;
                }
                if (m & f.words[w]) != 0 {
                    has1 = true;
                }
                if (m & !f.words[w]) != 0 {
                    has0 = true;
                }
                if has0 && has1 {
                    return None;
                }
            }
            if has1 {
                out_tt |= 1u16 << row;
            }
        }
        Some(out_tt)
    }

    /// Exact fit over all minterms (full care set).
    #[inline]
    pub(crate) fn fit_exact(f: &Tt, cand_tts: &[Tt]) -> Option<u16> {
        let care = Tt::one(f.n_vars);
        Self::fit_under_care(f, &care, cand_tts)
    }
}

/// Pure stack-only core of [`reduce_lut4_inputs`], returning
/// `(essential_indices, count, reduced_table)` for `n <= 4`.
fn reduce_lut4_mask(n: usize, table: u16) -> ([usize; 4], usize, u16) {
    assert!(n <= 4);
    let mut ess = [0usize; 4];
    let mut k = 0usize;
    for v in 0..n {
        let step = 1usize << v;
        let mut dep = false;
        for row in 0..(1usize << n) {
            if (row & step) == 0 && (((table >> row) ^ (table >> (row | step))) & 1) != 0 {
                dep = true;
                break;
            }
        }
        if dep {
            ess[k] = v;
            k += 1;
        }
    }
    let mut out_tt = 0u16;
    for row in 0..(1usize << k) {
        let mut old = 0usize;
        #[expect(
            clippy::needless_range_loop,
            reason = "indexed loop avoids Enumerate<Take<Iter>> pointer checks in Kani/CBMC"
        )]
        for bit in 0..k {
            if ((row >> bit) & 1) != 0 {
                old |= 1usize << ess[bit];
            }
        }
        if ((table >> old) & 1) != 0 {
            out_tt |= 1u16 << row;
        }
    }
    (ess, k, out_tt)
}

/// Strip redundant inputs from a `<= 4`-input `(inputs, table)` pair.
pub(crate) fn reduce_lut4_inputs(inputs: &[Signal], table: u16) -> (Vec<Signal>, u16) {
    let (ess, k, out_tt) = reduce_lut4_mask(inputs.len(), table);
    let out_in = ess[..k].iter().map(|&v| inputs[v]).collect();
    (out_in, out_tt)
}

/// 10-variable `Tt10` helper for `dff_opt`.
pub(crate) fn var_tt10(v: usize) -> Tt10 {
    Tt::var(MAX_TT_VARS, v).words
}

/// 10-variable LUT evaluation helper for `dff_opt`.
pub(crate) fn eval_lut_on_10vars(table: u16, arity: usize, in_tts: &[Tt10]) -> Tt10 {
    let mut buf = [Tt::zero(MAX_TT_VARS); 4];
    for (dst, &src) in buf.iter_mut().zip(in_tts.iter().take(arity)) {
        *dst = Tt::from_words(MAX_TT_VARS, src);
    }
    Tt::eval_lut(MAX_TT_VARS, table, &buf[..arity]).words
}

/// 10-variable care-set LUT fitting helper for `dff_opt`.
pub(crate) fn fit_lut_under_care(f_tt: &Tt10, care: &Tt10, cand_tts: &[Tt10]) -> Option<u16> {
    let f = Tt::from_words(MAX_TT_VARS, *f_tt);
    let c = Tt::from_words(MAX_TT_VARS, *care);
    let mut buf = [Tt::zero(MAX_TT_VARS); 4];
    for (dst, &src) in buf.iter_mut().zip(cand_tts.iter()) {
        *dst = Tt::from_words(MAX_TT_VARS, src);
    }
    Tt::fit_under_care(&f, &c, &buf[..cand_tts.len()])
}

#[cfg(kani)]
mod kani_proofs {
    use super::*;
    use crate::truth_table::{VAR_TT_4, cofactor0_u64};

    fn mk_tt_1w(n_vars: usize, w0: u64) -> Tt {
        let mut words = [0u64; 16];
        words[0] = w0;
        Tt::from_words(n_vars, words)
    }

    #[kani::proof]
    fn prove_words_for_and_valid_mask_in_bounds() {
        let n_vars: usize = kani::any();
        kani::assume(n_vars <= MAX_TT_VARS);
        let nw = Tt::words_for(n_vars);
        let bits = 1usize << n_vars;
        assert!(nw >= 1 && nw <= 16);
        assert!(nw * 64 >= bits);
        if n_vars > 6 {
            assert_eq!(nw * 64, bits);
        }
        let mask = Tt::valid_mask(n_vars);
        if n_vars >= 6 {
            assert_eq!(mask, u64::MAX);
        } else {
            assert_eq!(mask.count_ones(), bits as u32);
            assert_eq!(mask.trailing_ones(), bits as u32);
        }
    }

    #[kani::proof]
    #[kani::unwind(2)]
    fn prove_var_semantics() {
        let n_vars: usize = kani::any();
        let v: usize = kani::any();
        let u: usize = kani::any();
        kani::assume((1..=6).contains(&n_vars) && v < n_vars && u < n_vars);
        let t = Tt::var(n_vars, v);
        let m: usize = kani::any();
        kani::assume(m < (1usize << n_vars));
        assert_eq!(t.get_bit(m), ((m >> v) & 1) != 0);
        assert_eq!(t.word(0) & !Tt::valid_mask(n_vars), 0);
        assert!(t.depends_on(v));
        if u != v {
            assert!(!t.depends_on(u));
        }
    }

    #[kani::proof]
    #[kani::unwind(17)]
    fn prove_var_semantics_10vars() {
        // Covers all `v < 10`, including the multi-word `v < 6` copy loop.
        let v: usize = kani::any();
        kani::assume(v < MAX_TT_VARS);
        let t = Tt::var(MAX_TT_VARS, v);
        let m: usize = kani::any();
        kani::assume(m < (1usize << MAX_TT_VARS));
        assert_eq!(t.get_bit(m), ((m >> v) & 1) != 0);
        assert!(t.depends_on(v));
    }

    #[kani::proof]
    #[kani::unwind(2)]
    fn prove_depends_on_low_vars_bidirectional() {
        let n_vars: usize = kani::any();
        let v: usize = kani::any();
        kani::assume((1..=6).contains(&n_vars) && v < n_vars);
        let raw: u64 = kani::any();
        let t = mk_tt_1w(n_vars, raw);
        let m: usize = kani::any();
        kani::assume(m < (1usize << n_vars));
        if !t.depends_on(v) {
            assert_eq!(t.get_bit(m), t.get_bit(m ^ (1usize << v)));
        }
        // Converse: any `v`-independent table (constructed via `cofactor0_u64`)
        // must report `!depends_on(v)`, ruling out `depends_on() -> true`.
        let indep = mk_tt_1w(n_vars, cofactor0_u64(raw, v));
        assert!(!indep.depends_on(v));
    }

    #[kani::proof]
    #[kani::unwind(5)]
    fn prove_depends_on_high_vars_bidirectional() {
        let v: usize = kani::any();
        kani::assume(v == 6 || v == 7);
        let w0: u64 = kani::any();
        let w1: u64 = kani::any();
        let w2: u64 = kani::any();
        let w3: u64 = kani::any();
        let mut words = [0u64; 16];
        words[..4].copy_from_slice(&[w0, w1, w2, w3]);
        let t = Tt::from_words(8, words);
        let m: usize = kani::any();
        kani::assume(m < 256);
        if !t.depends_on(v) {
            assert_eq!(t.get_bit(m), t.get_bit(m ^ (1usize << v)));
        }
        let mut indep_words = [0u64; 16];
        if v == 6 {
            indep_words[..4].copy_from_slice(&[w0, w0, w2, w2]);
        } else {
            indep_words[..4].copy_from_slice(&[w0, w1, w0, w1]);
        }
        let indep = Tt::from_words(8, indep_words);
        assert!(!indep.depends_on(v));
    }

    #[kani::proof]
    #[kani::unwind(17)]
    fn prove_eval_lut4_matches_lookup() {
        const N_VARS: usize = 4;
        let table: u16 = kani::any();
        let c0 = mk_tt_1w(N_VARS, u64::from(kani::any::<u16>()));
        let c1 = mk_tt_1w(N_VARS, u64::from(kani::any::<u16>()));
        let c2 = mk_tt_1w(N_VARS, u64::from(kani::any::<u16>()));
        let c3 = mk_tt_1w(N_VARS, u64::from(kani::any::<u16>()));
        let in_tts = [c0, c1, c2, c3];
        let out = Tt::eval_lut(N_VARS, table, &in_tts);
        assert_eq!(out.word(0) & !Tt::valid_mask(N_VARS), 0);
        let m: usize = kani::any();
        kani::assume(m < (1usize << N_VARS));
        let row = usize::from(c0.get_bit(m))
            | (usize::from(c1.get_bit(m)) << 1)
            | (usize::from(c2.get_bit(m)) << 2)
            | (usize::from(c3.get_bit(m)) << 3);
        assert_eq!(out.get_bit(m), ((table >> row) & 1) != 0);
    }

    #[kani::proof]
    #[kani::unwind(9)]
    fn prove_fit_under_care_sound_and_complete() {
        const N_VARS: usize = 3;
        let f = mk_tt_1w(N_VARS, u64::from(kani::any::<u8>()));
        let care = mk_tt_1w(N_VARS, u64::from(kani::any::<u8>()));
        let c0 = mk_tt_1w(N_VARS, u64::from(kani::any::<u8>()));
        let c1 = mk_tt_1w(N_VARS, u64::from(kani::any::<u8>()));
        let c2 = mk_tt_1w(N_VARS, u64::from(kani::any::<u8>()));
        let cands = [c0, c1, c2];
        let m: usize = kani::any();
        kani::assume(m < (1usize << N_VARS));
        let row = usize::from(c0.get_bit(m))
            | (usize::from(c1.get_bit(m)) << 1)
            | (usize::from(c2.get_bit(m)) << 2);
        match Tt::fit_under_care(&f, &care, &cands) {
            Some(tbl) => {
                // Direct per-minterm check (independent of `eval_lut`).
                if care.get_bit(m) {
                    assert_eq!(((tbl >> row) & 1) != 0, f.get_bit(m));
                }
            }
            None => {
                // Completeness: no 3-LUT table agrees with `f` on `care`.
                let any_tbl = u16::from(kani::any::<u8>());
                let mut mismatch = false;
                for i in 0..(1usize << N_VARS) {
                    if care.get_bit(i) {
                        let ri = usize::from(c0.get_bit(i))
                            | (usize::from(c1.get_bit(i)) << 1)
                            | (usize::from(c2.get_bit(i)) << 2);
                        mismatch |= (((any_tbl >> ri) & 1) != 0) != f.get_bit(i);
                    }
                }
                assert!(mismatch);
            }
        }
    }

    fn check_reduce_lut4_mask_spec<const N: usize>(table: u16) {
        let (ess, k, out_tt) = reduce_lut4_mask(N, table);
        assert!(k <= N);
        if k < 4 {
            assert_eq!(out_tt >> (1usize << k), 0);
        }
        // Strict monotonicity (order-preserving, no duplicates) & minimality.
        for bit in 0..k {
            assert!(ess[bit] < N);
            if bit > 0 {
                assert!(ess[bit - 1] < ess[bit]);
            }
            let var_mask = VAR_TT_4[bit];
            let shift = 1u32 << bit;
            assert_ne!((out_tt & !var_mask) << shift, out_tt & var_mask);
        }
        // Semantic equivalence on every minterm in `0..2^N`.
        if N > 0 {
            let m: usize = kani::any();
            kani::assume(m < (1usize << N));
            let mut red_row = 0usize;
            #[expect(
                clippy::needless_range_loop,
                reason = "indexed loop avoids Enumerate<Take<Iter>> pointer checks in Kani/CBMC"
            )]
            for bit in 0..k {
                if ((m >> ess[bit]) & 1) != 0 {
                    red_row |= 1usize << bit;
                }
            }
            assert_eq!((out_tt >> red_row) & 1, (table >> m) & 1);
        } else {
            assert_eq!(out_tt, table & 1);
        }
    }

    #[kani::proof]
    #[kani::unwind(9)]
    fn prove_reduce_lut4_mask_n0_and_n3() {
        check_reduce_lut4_mask_spec::<0>(kani::any());
        check_reduce_lut4_mask_spec::<3>(kani::any());
    }

    #[kani::proof]
    #[kani::unwind(17)]
    fn prove_reduce_lut4_mask_n4() {
        check_reduce_lut4_mask_spec::<4>(kani::any());
    }
}
