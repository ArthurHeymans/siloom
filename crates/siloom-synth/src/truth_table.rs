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
