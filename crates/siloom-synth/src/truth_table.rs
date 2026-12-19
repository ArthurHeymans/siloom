//! Shared crate-internal truth-table constants and cofactoring helpers.

/// Truth tables of variables `0..4` in a 4-variable (`u16`) table.
pub(crate) const VAR_TT_4: [u16; 4] = [0xAAAA, 0xCCCC, 0xF0F0, 0xFF00];

/// Truth tables of variables `0..6` in a 6-variable (`u64`) table.
pub(crate) const VAR_TT_6: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

/// 8-variable truth table (256 bits).
pub(crate) type Tt8 = [u64; 4];

/// Truth tables of variables `0..8` in an 8-variable (`Tt8`) table.
pub(crate) const VAR_TT_8: [Tt8; 8] = [
    [VAR_TT_6[0]; 4],
    [VAR_TT_6[1]; 4],
    [VAR_TT_6[2]; 4],
    [VAR_TT_6[3]; 4],
    [VAR_TT_6[4]; 4],
    [VAR_TT_6[5]; 4],
    [0, !0, 0, !0],
    [0, 0, !0, !0],
];

/// Bitwise negation of an 8-variable truth table.
#[inline]
pub(crate) const fn tt8_not(t: Tt8) -> Tt8 {
    [!t[0], !t[1], !t[2], !t[3]]
}

/// Bitwise AND of two 8-variable truth tables.
#[inline]
pub(crate) const fn tt8_and(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] & b[0], a[1] & b[1], a[2] & b[2], a[3] & b[3]]
}

/// Bitwise OR of two 8-variable truth tables.
#[inline]
pub(crate) const fn tt8_or(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] | b[0], a[1] | b[1], a[2] | b[2], a[3] | b[3]]
}

/// Bitwise `a & !b` of two 8-variable truth tables.
#[inline]
pub(crate) const fn tt8_and_not(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] & !b[0], a[1] & !b[1], a[2] & !b[2], a[3] & !b[3]]
}

/// Combine two cofactors `f0` (`v = 0`) and `f1` (`v = 1`) along `v in 0..8`.
#[inline]
pub(crate) const fn tt8_combine(v: usize, f0: Tt8, f1: Tt8) -> Tt8 {
    let m = VAR_TT_8[v];
    [
        (f0[0] & !m[0]) | (f1[0] & m[0]),
        (f0[1] & !m[1]) | (f1[1] & m[1]),
        (f0[2] & !m[2]) | (f1[2] & m[2]),
        (f0[3] & !m[3]) | (f1[3] & m[3]),
    ]
}

/// Negative cofactor of a 6-variable truth table along `v in 0..6`.
#[inline]
pub(crate) const fn cofactor0_u64(tt: u64, v: usize) -> u64 {
    let m = VAR_TT_6[v];
    let lo = tt & !m;
    lo | (lo << (1u32 << v))
}

/// Positive cofactor of a 6-variable truth table along `v in 0..6`.
#[inline]
pub(crate) const fn cofactor1_u64(tt: u64, v: usize) -> u64 {
    let m = VAR_TT_6[v];
    let hi = tt & m;
    hi | (hi >> (1u32 << v))
}

/// Negative cofactor of an 8-variable truth table along `v in 0..8`.
#[inline]
pub(crate) const fn tt8_cofactor0(t: Tt8, v: usize) -> Tt8 {
    match v {
        0..=5 => [
            cofactor0_u64(t[0], v),
            cofactor0_u64(t[1], v),
            cofactor0_u64(t[2], v),
            cofactor0_u64(t[3], v),
        ],
        6 => [t[0], t[0], t[2], t[2]],
        7 => [t[0], t[1], t[0], t[1]],
        _ => unreachable!(),
    }
}

/// Positive cofactor of an 8-variable truth table along `v in 0..8`.
#[inline]
pub(crate) const fn tt8_cofactor1(t: Tt8, v: usize) -> Tt8 {
    match v {
        0..=5 => [
            cofactor1_u64(t[0], v),
            cofactor1_u64(t[1], v),
            cofactor1_u64(t[2], v),
            cofactor1_u64(t[3], v),
        ],
        6 => [t[1], t[1], t[3], t[3]],
        7 => [t[2], t[3], t[2], t[3]],
        _ => unreachable!(),
    }
}

/// Compact cofactor of an `arity`-variable (`1..=4`) truth table `tt` with
/// input `var < arity` fixed to `val`, returning the `(arity - 1)`-variable
/// truth table over the remaining inputs in order.
#[inline]
pub(crate) fn cofactor_u16(tt: u16, arity: usize, var: usize, val: bool) -> u16 {
    assert!((1..=4).contains(&arity) && var < arity);
    let rem = arity - 1;
    let mut out = 0u16;
    for m in 0..(1usize << rem) {
        let low = m & ((1 << var) - 1);
        let high = (m >> var) << (var + 1);
        let idx = high | (usize::from(val) << var) | low;
        out |= ((tt >> idx) & 1) << m;
    }
    out
}

/// Truth table of variable `var < arity` in an `arity`-variable (`1..=4`) table.
#[inline]
pub(crate) fn var_tt_u16(arity: usize, var: usize) -> u16 {
    assert!((1..=4).contains(&arity) && var < arity);
    let mask = if arity == 4 {
        u16::MAX
    } else {
        (1u16 << (1usize << arity)) - 1
    };
    VAR_TT_4[var] & mask
}

#[cfg(kani)]
mod kani_proofs {
    use super::*;

    #[kani::proof]
    fn prove_cofactor_u64_shannon_identity() {
        let tt: u64 = kani::any();
        let v: usize = kani::any();
        kani::assume(v < 6);
        let c0 = cofactor0_u64(tt, v);
        let c1 = cofactor1_u64(tt, v);
        let m = VAR_TT_6[v];
        // Pointwise bit-level spec rules out trivial `cof0 = cof1 = id` models.
        let idx: u32 = kani::any();
        kani::assume(idx < 64);
        let bit = 1u32 << v;
        assert_eq!((m >> idx) & 1, u64::from((idx >> v) & 1));
        assert_eq!((c0 >> idx) & 1, (tt >> (idx & !bit)) & 1);
        assert_eq!((c1 >> idx) & 1, (tt >> (idx | bit)) & 1);
        assert_eq!((c0 & !m) | (c1 & m), tt);
    }

    #[kani::proof]
    fn prove_tt8_shannon_identity() {
        let t: Tt8 = kani::any();
        let v: usize = kani::any();
        kani::assume(v == 6 || v == 7);
        let c0 = tt8_cofactor0(t, v);
        let c1 = tt8_cofactor1(t, v);
        let idx: usize = kani::any();
        kani::assume(idx < 256);
        let bit = 1usize << v;
        let i0 = idx & !bit;
        let i1 = idx | bit;
        assert_eq!(
            (c0[idx >> 6] >> (idx & 63)) & 1,
            (t[i0 >> 6] >> (i0 & 63)) & 1
        );
        assert_eq!(
            (c1[idx >> 6] >> (idx & 63)) & 1,
            (t[i1 >> 6] >> (i1 & 63)) & 1
        );
        assert_eq!(tt8_combine(v, c0, c1), t);
        let f0: Tt8 = kani::any();
        let f1: Tt8 = kani::any();
        let comb = tt8_combine(v, f0, f1);
        let expected_src = if (idx & bit) != 0 { f1 } else { f0 };
        assert_eq!(
            (comb[idx >> 6] >> (idx & 63)) & 1,
            (expected_src[idx >> 6] >> (idx & 63)) & 1
        );
    }

    #[kani::proof]
    fn prove_tt8_low_vars_match_u64() {
        // For `v < 6`, `tt8_cofactor0/1` and `tt8_combine` lift the `u64`
        // helpers identically across all 4 words; combining with
        // `prove_cofactor_u64_shannon_identity` covers all 256 bits in < 1 s.
        let t: Tt8 = kani::any();
        let v: usize = kani::any();
        let wi: usize = kani::any();
        kani::assume(v < 6 && wi < 4);
        assert_eq!(tt8_cofactor0(t, v)[wi], cofactor0_u64(t[wi], v));
        assert_eq!(tt8_cofactor1(t, v)[wi], cofactor1_u64(t[wi], v));
        let f0: Tt8 = kani::any();
        let f1: Tt8 = kani::any();
        let m = VAR_TT_6[v];
        assert_eq!(tt8_combine(v, f0, f1)[wi], (f0[wi] & !m) | (f1[wi] & m));
    }

    #[kani::proof]
    #[kani::unwind(9)]
    fn prove_cofactor_u16_matches_bit_indexing() {
        let tt: u16 = kani::any();
        let arity: usize = kani::any();
        let var: usize = kani::any();
        let val: bool = kani::any();
        kani::assume((1..=4).contains(&arity) && var < arity);
        let rem = arity - 1;
        let out = cofactor_u16(tt, arity, var, val);
        // Declarative inverse mapping: pick `idx` with bit `var == val` and
        // project out bit `var` to obtain `m`.
        let idx: usize = kani::any();
        kani::assume(idx < (1usize << arity) && ((idx >> var) & 1) == usize::from(val));
        let low_mask = (1usize << var) - 1;
        let m = (idx & low_mask) | ((idx >> (var + 1)) << var);
        assert_eq!((out >> m) & 1, (tt >> idx) & 1);
        let rem_mask = (1u16 << (1usize << rem)) - 1;
        assert_eq!(out & !rem_mask, 0);
    }

    #[kani::proof]
    fn prove_var_tt_u16_semantics() {
        let arity: usize = kani::any();
        let var: usize = kani::any();
        kani::assume((1..=4).contains(&arity) && var < arity);
        let tt = var_tt_u16(arity, var);
        let m: usize = kani::any();
        kani::assume(m < 16);
        let expected = if m < (1usize << arity) {
            ((m >> var) & 1) as u16
        } else {
            0
        };
        assert_eq!((tt >> m) & 1, expected);
    }
}
