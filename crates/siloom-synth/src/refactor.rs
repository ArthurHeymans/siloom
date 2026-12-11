//! Bounded 6-leaf MFFC Boolean refactoring (ABC `refactor` / `rf` / `rfz` style).
//!
//! For each live AND node, collects its Maximum Fanout-Free Cone (MFFC) up to 6
//! leaves, computes its exact `u64` truth table, and synthesizes a compact
//! factored AIG using exact AND/OR/XOR decomposition + Shannon cofactoring
//! bottomed out at the optimal 4-variable NPN library from [`crate::rewrite`].

use rustc_hash::{FxHashMap, FxHashSet};

use crate::rewrite::{
    PERMS, add_and_strash, compute_req_levels, deref_iter, ref_iter, resolve_lit, rewrite_lib,
    tile_truth_table,
};
use crate::{Aig, AigLit, AigNode};

const MAX_REFACTOR_LEAVES: usize = 8;
const MAX_MFFC_NODES: usize = 64;
const TEMP_GATE_BASE: usize = MAX_REFACTOR_LEAVES + 1;

const VAR_TTS_6: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

type Tt8 = [u64; 4];

const VAR_TTS_8: [Tt8; 8] = [
    [VAR_TTS_6[0]; 4],
    [VAR_TTS_6[1]; 4],
    [VAR_TTS_6[2]; 4],
    [VAR_TTS_6[3]; 4],
    [VAR_TTS_6[4]; 4],
    [VAR_TTS_6[5]; 4],
    [0, !0, 0, !0],
    [0, 0, !0, !0],
];

#[inline]
fn tt8_not(t: Tt8) -> Tt8 {
    [!t[0], !t[1], !t[2], !t[3]]
}

#[inline]
fn tt8_and(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] & b[0], a[1] & b[1], a[2] & b[2], a[3] & b[3]]
}

#[inline]
fn tt8_or(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] | b[0], a[1] | b[1], a[2] | b[2], a[3] | b[3]]
}

fn tt8_and_not(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] & !b[0], a[1] & !b[1], a[2] & !b[2], a[3] & !b[3]]
}

/// Combine two cofactors `f0` (v=0) and `f1` (v=1) along variable `v in 0..8`.
fn tt8_combine(v: usize, f0: Tt8, f1: Tt8) -> Tt8 {
    let m = VAR_TTS_8[v];
    [
        (f0[0] & !m[0]) | (f1[0] & m[0]),
        (f0[1] & !m[1]) | (f1[1] & m[1]),
        (f0[2] & !m[2]) | (f1[2] & m[2]),
        (f0[3] & !m[3]) | (f1[3] & m[3]),
    ]
}

const MAX_ISOP_CUBES: usize = 32;

/// Minato-Morreale Irredundant Sum-Of-Products (ISOP) over up to 8 variables.
///
/// Computes a cover `cubes` (each `(pos_mask, neg_mask)`) whose Boolean sum `f`
/// satisfies `lower <= f <= upper` and returns `Some(f)`, or `None` if the cover
/// exceeds `MAX_ISOP_CUBES`.
fn isop8(lower: Tt8, upper: Tt8, vars_left: u8, cubes: &mut Vec<(u8, u8)>) -> Option<Tt8> {
    if lower == [0; 4] {
        return Some([0; 4]);
    }
    if upper == [!0; 4] {
        if cubes.len() >= MAX_ISOP_CUBES {
            return None;
        }
        cubes.push((0, 0));
        return Some([!0; 4]);
    }
    let dep = (tt8_support_mask(lower) | tt8_support_mask(upper)) & vars_left;
    if dep == 0 {
        return None;
    }
    let v = dep.trailing_zeros() as usize;
    let next_vars = vars_left & !(1u8 << v);
    let l0 = tt8_cofactor0(lower, v);
    let l1 = tt8_cofactor1(lower, v);
    let u0 = tt8_cofactor0(upper, v);
    let u1 = tt8_cofactor1(upper, v);

    let start0 = cubes.len();
    let f0 = isop8(tt8_and_not(l0, u1), u0, next_vars, cubes)?;
    for c in &mut cubes[start0..] {
        c.1 |= 1u8 << v;
    }

    let start1 = cubes.len();
    let f1 = isop8(tt8_and_not(l1, u0), u1, next_vars, cubes)?;
    for c in &mut cubes[start1..] {
        c.0 |= 1u8 << v;
    }

    let l_both = tt8_or(tt8_and_not(l0, f0), tt8_and_not(l1, f1));
    let u_both = tt8_and(u0, u1);
    let f_both = isop8(l_both, u_both, next_vars, cubes)?;

    Some(tt8_combine(v, tt8_or(f0, f_both), tt8_or(f1, f_both)))
}

/// Emit the AND of all literals in a single cube `(pos_mask, neg_mask)` into `temp`,
/// combining earliest-arriving literals first.
fn emit_cube_into_temp(
    temp: &mut TempAig,
    pos_mask: u8,
    neg_mask: u8,
    leaf_levels: &[u32],
    budget: usize,
) -> Option<u16> {
    let mut lits: [(u32, u16); 8] = [(0, 0); 8];
    let mut n = 0usize;
    for v in 0..8usize {
        let bit = 1u8 << v;
        if (pos_mask & bit) != 0 {
            lits[n] = (
                leaf_levels.get(v).copied().unwrap_or(0),
                ((v as u16) + 1) << 1,
            );
            n += 1;
        } else if (neg_mask & bit) != 0 {
            lits[n] = (
                leaf_levels.get(v).copied().unwrap_or(0),
                (((v as u16) + 1) << 1) ^ 1,
            );
            n += 1;
        }
    }
    if n == 0 {
        return Some(1);
    }
    lits[..n].sort_unstable_by_key(|&(lvl, lit)| (lvl, lit));
    let mut acc = lits[0].1;
    for &(_, lit) in &lits[1..n] {
        acc = temp.add_and(acc, lit);
        if temp.gates.len() > budget {
            return None;
        }
    }
    Some(acc)
}

/// Recursively factor an SOP `cubes` using common-cube extraction and
/// most-frequent-literal algebraic division, emitting directly into `temp`.
fn factor_sop_into_temp(
    temp: &mut TempAig,
    cubes: &[(u8, u8)],
    leaf_levels: &[u32],
    budget: usize,
) -> Option<u16> {
    if temp.gates.len() > budget {
        return None;
    }
    if cubes.is_empty() {
        return Some(0);
    }
    if cubes.len() == 1 {
        return emit_cube_into_temp(temp, cubes[0].0, cubes[0].1, leaf_levels, budget);
    }
    // If any cube is tautology `(0, 0)`, the whole SOP is constant 1.
    if cubes.iter().any(|&(p, n)| p == 0 && n == 0) {
        return Some(1);
    }
    // Extract literals common to every cube.
    let (mut common_pos, mut common_neg) = (0xFFu8, 0xFFu8);
    for &(p, n) in cubes {
        common_pos &= p;
        common_neg &= n;
    }
    if common_pos != 0 || common_neg != 0 {
        let stripped: Vec<(u8, u8)> = cubes
            .iter()
            .map(|&(p, n)| (p & !common_pos, n & !common_neg))
            .collect();
        let sub = factor_sop_into_temp(temp, &stripped, leaf_levels, budget)?;
        let common = emit_cube_into_temp(temp, common_pos, common_neg, leaf_levels, budget)?;
        let res = temp.add_and(common, sub);
        return (temp.gates.len() <= budget).then_some(res);
    }
    // Count occurrences of each of the 16 literals (`0..8` pos, `8..16` neg).
    let mut counts = [0u16; 16];
    for &(p, n) in cubes {
        for v in 0..8usize {
            let bit = 1u8 << v;
            if (p & bit) != 0 {
                counts[v] += 1;
            }
            if (n & bit) != 0 {
                counts[8 + v] += 1;
            }
        }
    }
    let mut best_lit: Option<(u16, u32, usize)> = None;
    for (idx, &cnt) in counts.iter().enumerate() {
        if cnt >= 2 {
            let v = idx & 7;
            let lvl = leaf_levels.get(v).copied().unwrap_or(0);
            if best_lit.is_none_or(|(bc, bl, _)| cnt > bc || (cnt == bc && lvl > bl)) {
                best_lit = Some((cnt, lvl, idx));
            }
        }
    }
    if let Some((_, _, idx)) = best_lit {
        let v = idx & 7;
        let is_neg = idx >= 8;
        let bit = 1u8 << v;
        let mut q_cubes = Vec::with_capacity(cubes.len());
        let mut r_cubes = Vec::with_capacity(cubes.len());
        for &(p, n) in cubes {
            if (!is_neg && (p & bit) != 0) || (is_neg && (n & bit) != 0) {
                if is_neg {
                    q_cubes.push((p, n & !bit));
                } else {
                    q_cubes.push((p & !bit, n));
                }
            } else {
                r_cubes.push((p, n));
            }
        }
        let lit_aig = (((v as u16) + 1) << 1) ^ u16::from(is_neg);
        let q = factor_sop_into_temp(temp, &q_cubes, leaf_levels, budget)?;
        let lq = temp.add_and(lit_aig, q);
        if temp.gates.len() > budget {
            return None;
        }
        if r_cubes.is_empty() {
            return Some(lq);
        }
        let r = factor_sop_into_temp(temp, &r_cubes, leaf_levels, budget)?;
        let res = temp.add_and(lq ^ 1, r ^ 1) ^ 1;
        return (temp.gates.len() <= budget).then_some(res);
    }
    // Literal-disjoint cubes: OR them all together.
    let mut terms: Vec<u16> = Vec::with_capacity(cubes.len());
    for &(p, n) in cubes {
        terms.push(emit_cube_into_temp(temp, p, n, leaf_levels, budget)?);
    }
    let mut acc = terms[0];
    for &t in &terms[1..] {
        acc = temp.add_and(acc ^ 1, t ^ 1) ^ 1;
        if temp.gates.len() > budget {
            return None;
        }
    }
    Some(acc)
}

/// Synthesize `tt` (or `!tt` when `invert_out`) via Minato-Morreale ISOP +
/// algebraic factored form into `temp`.
fn synth_isop_factored_tt8(
    temp: &mut TempAig,
    tt: Tt8,
    invert_out: bool,
    leaf_levels: &[u32],
    budget: usize,
) -> Option<u16> {
    let target = if invert_out { tt8_not(tt) } else { tt };
    let mut cubes = Vec::with_capacity(16);
    isop8(target, target, 0xFF, &mut cubes)?;
    let lit = factor_sop_into_temp(temp, &cubes, leaf_levels, budget)?;
    Some(lit ^ u16::from(invert_out))
}

fn tt8_cofactor0(t: Tt8, v: usize) -> Tt8 {
    match v {
        0..=5 => [
            cofactor0(t[0], v),
            cofactor0(t[1], v),
            cofactor0(t[2], v),
            cofactor0(t[3], v),
        ],
        6 => [t[0], t[0], t[2], t[2]],
        7 => [t[0], t[1], t[0], t[1]],
        _ => unreachable!(),
    }
}

#[inline]
fn tt8_cofactor1(t: Tt8, v: usize) -> Tt8 {
    match v {
        0..=5 => [
            cofactor1(t[0], v),
            cofactor1(t[1], v),
            cofactor1(t[2], v),
            cofactor1(t[3], v),
        ],
        6 => [t[1], t[1], t[3], t[3]],
        7 => [t[2], t[3], t[2], t[3]],
        _ => unreachable!(),
    }
}

#[inline]
fn tt8_support_mask(t: Tt8) -> u8 {
    let mut mask = 0u8;
    for v in 0..8 {
        if tt8_cofactor0(t, v) != tt8_cofactor1(t, v) {
            mask |= 1 << v;
        }
    }
    mask
}

/// Compact a tiled 8-variable truth table whose support has `<= 4` active variables
/// into a tiled 4-variable `u16` truth table.
fn compact_tt8_to_u16(t: Tt8, active_vars: &[usize]) -> u16 {
    let k = active_vars.len();
    let mut out = 0u16;
    for m in 0..(1usize << k) {
        let mut idx = 0usize;
        for (bit, &v) in active_vars.iter().enumerate() {
            if ((m >> bit) & 1) != 0 {
                idx |= 1 << v;
            }
        }
        let val = ((t[idx >> 6] >> (idx & 63)) & 1) as u16;
        out |= val << m;
    }
    tile_truth_table(out, k)
}

/// Synthesize a tiled 8-variable truth table `tt` into `temp` using `leaf_lits`
/// (each `((leaf_idx + 1) << 1)` for `leaf_idx in 0..8`).
fn synth_tt8(temp: &mut TempAig, tt: Tt8, leaf_levels: &[u32], budget: usize) -> Option<u16> {
    if tt == [0; 4] {
        return Some(0);
    }
    if tt == [!0; 4] {
        return Some(1);
    }
    if temp.gates.len() > budget {
        return None;
    }
    let sup = tt8_support_mask(tt);
    let mut active = [0usize; 8];
    let mut k = 0usize;
    for v in 0..8 {
        if (sup & (1 << v)) != 0 {
            active[k] = v;
            k += 1;
        }
    }
    if k <= 4 {
        let tt16 = compact_tt8_to_u16(tt, &active[..k]);
        let lib = rewrite_lib();
        let e = lib.npn[tt16 as usize];
        let sgs = &lib.subgraphs[e.class as usize];
        if let Some(sg) = sgs.first() {
            let perm = PERMS[e.perm as usize];
            let mut vals = [0u16; 24];
            vals[0] = 0;
            for j in 0..4 {
                let p = perm[j] as usize;
                let base = if p < k {
                    ((active[p] as u16) + 1) << 1
                } else {
                    0
                };
                vals[1 + j] = base ^ u16::from((e.in_neg >> j) & 1);
            }
            for (idx, &(a, b)) in sg.gates.iter().enumerate() {
                let la = vals[(a >> 1) as usize] ^ u16::from(a & 1);
                let lb = vals[(b >> 1) as usize] ^ u16::from(b & 1);
                vals[5 + idx] = temp.add_and(la, lb);
            }
            return Some(vals[(sg.out >> 1) as usize] ^ u16::from((sg.out & 1) ^ e.out_neg));
        }
    }
    if (sup & 0xC0) == 0 {
        return synth_tt6(temp, tt[0], leaf_levels, budget);
    }
    // 1-var AND/OR/XOR factoring on active vars (preferring highest-level var).
    let mut ordered = active[..k].to_vec();
    ordered.sort_by(|&a, &b| {
        leaf_levels
            .get(b)
            .copied()
            .unwrap_or(0)
            .cmp(&leaf_levels.get(a).copied().unwrap_or(0))
    });
    for &v in &ordered {
        let f0 = tt8_cofactor0(tt, v);
        let f1 = tt8_cofactor1(tt, v);
        let vl = ((v as u16) + 1) << 1;
        if f0 == [0; 4] {
            let sub = synth_tt8(temp, f1, leaf_levels, budget)?;
            return Some(temp.add_and(vl, sub));
        }
        if f1 == [0; 4] {
            let sub = synth_tt8(temp, f0, leaf_levels, budget)?;
            return Some(temp.add_and(vl ^ 1, sub));
        }
        if f0 == [!0; 4] {
            let sub = synth_tt8(temp, tt8_not(f1), leaf_levels, budget)?;
            return Some(temp.add_and(vl, sub) ^ 1);
        }
        if f1 == [!0; 4] {
            let sub = synth_tt8(temp, tt8_not(f0), leaf_levels, budget)?;
            return Some(temp.add_and(vl ^ 1, sub) ^ 1);
        }
        if f1 == tt8_not(f0) {
            let sub = synth_tt8(temp, f0, leaf_levels, budget)?;
            let a = temp.add_and(vl, sub ^ 1);
            let b = temp.add_and(vl ^ 1, sub);
            return Some(temp.add_and(a ^ 1, b ^ 1) ^ 1);
        }
    }
    // Pick best Shannon split variable minimizing cofactor support sum (tie-break: highest level).
    let mut best_v = ordered[0];
    let mut best_score = (usize::MAX, 0u32);
    for &v in &ordered {
        let f0 = tt8_cofactor0(tt, v);
        let f1 = tt8_cofactor1(tt, v);
        let s = (tt8_support_mask(f0).count_ones() + tt8_support_mask(f1).count_ones()) as usize;
        let lvl = leaf_levels.get(v).copied().unwrap_or(0);
        if s < best_score.0 || (s == best_score.0 && lvl > best_score.1) {
            best_score = (s, lvl);
            best_v = v;
        }
    }
    let f0 = tt8_cofactor0(tt, best_v);
    let f1 = tt8_cofactor1(tt, best_v);
    let vl = ((best_v as u16) + 1) << 1;
    let l0 = synth_tt8(temp, f0, leaf_levels, budget)?;
    let l1 = synth_tt8(temp, f1, leaf_levels, budget)?;
    Some(temp.add_mux(vl, l1, l0))
}

/// Compact local AIG built during refactoring before dry-running against the
/// main AIG's `strash`.
/// Node indices: `0` = Const0, `1..=6` = leaves `0..6`, `7..` = internal AND gates.
/// Literals are `(node_idx << 1) | inv`.
struct TempAig {
    gates: Vec<(u16, u16)>,
    strash: FxHashMap<(u16, u16), u16>,
}

impl TempAig {
    fn new() -> Self {
        Self {
            gates: Vec::with_capacity(16),
            strash: FxHashMap::default(),
        }
    }

    fn add_and(&mut self, mut a: u16, mut b: u16) -> u16 {
        if a == 0 || b == 0 || a == (b ^ 1) {
            return 0;
        }
        if a == 1 {
            return b;
        }
        if b == 1 || a == b {
            return a;
        }
        if a > b {
            std::mem::swap(&mut a, &mut b);
        }
        if let Some(&id) = self.strash.get(&(a, b)) {
            return id << 1;
        }
        let id = (TEMP_GATE_BASE + self.gates.len()) as u16;
        self.gates.push((a, b));
        self.strash.insert((a, b), id);
        id << 1
    }

    fn add_mux(&mut self, sel: u16, hi: u16, lo: u16) -> u16 {
        let t = self.add_and(sel, hi);
        let e = self.add_and(sel ^ 1, lo);
        self.add_and(t ^ 1, e ^ 1) ^ 1
    }
}

#[inline]
fn cofactor0(tt: u64, v: usize) -> u64 {
    let m = VAR_TTS_6[v];
    let lo = tt & !m;
    lo | (lo << (1u32 << v))
}

#[inline]
fn cofactor1(tt: u64, v: usize) -> u64 {
    let m = VAR_TTS_6[v];
    let hi = tt & m;
    hi | (hi >> (1u32 << v))
}

/// Active support bitmask of a tiled 6-variable truth table.
#[inline]
fn support_mask(tt: u64) -> u8 {
    let mut mask = 0u8;
    for v in 0..6 {
        if cofactor0(tt, v) != cofactor1(tt, v) {
            mask |= 1 << v;
        }
    }
    mask
}

/// Compact a tiled `u64` truth table whose support has `<= 4` active variables
/// (indicated by `active_vars`) into a tiled 4-variable `u16` truth table.
fn compact_to_u16(tt: u64, active_vars: &[usize]) -> u16 {
    let k = active_vars.len();
    let mut out = 0u16;
    for m in 0..(1usize << k) {
        let mut idx6 = 0usize;
        for (bit, &v) in active_vars.iter().enumerate() {
            if ((m >> bit) & 1) != 0 {
                idx6 |= 1 << v;
            }
        }
        let val = ((tt >> idx6) & 1) as u16;
        out |= val << m;
    }
    tile_truth_table(out, k)
}

/// Synthesize a tiled 6-variable truth table `tt` into `temp` using `leaf_lits`
/// (each `((leaf_idx + 1) << 1)` for `leaf_idx in 0..6`).
fn synth_tt6(temp: &mut TempAig, tt: u64, leaf_levels: &[u32], budget: usize) -> Option<u16> {
    if tt == 0 {
        return Some(0);
    }
    if tt == !0 {
        return Some(1);
    }
    if temp.gates.len() > budget {
        return None;
    }

    let sup = support_mask(tt);
    let mut active = [0usize; 6];
    let mut k = 0usize;
    for v in 0..6 {
        if (sup & (1 << v)) != 0 {
            active[k] = v;
            k += 1;
        }
    }

    if k <= 4 {
        let tt16 = compact_to_u16(tt, &active[..k]);
        let lib = rewrite_lib();
        let e = lib.npn[tt16 as usize];
        let sgs = &lib.subgraphs[e.class as usize];
        if let Some(sg) = sgs.first() {
            let perm = PERMS[e.perm as usize];
            let mut vals = [0u16; 24];
            vals[0] = 0;
            for j in 0..4 {
                let p = perm[j] as usize;
                let base = if p < k {
                    ((active[p] as u16) + 1) << 1
                } else {
                    0
                };
                vals[1 + j] = base ^ u16::from((e.in_neg >> j) & 1);
            }
            for (idx, &(a, b)) in sg.gates.iter().enumerate() {
                let la = vals[(a >> 1) as usize] ^ u16::from(a & 1);
                let lb = vals[(b >> 1) as usize] ^ u16::from(b & 1);
                vals[5 + idx] = temp.add_and(la, lb);
            }
            let out = vals[(sg.out >> 1) as usize] ^ u16::from((sg.out & 1) ^ e.out_neg);
            return Some(out);
        }
        // Fall through to AND/OR/XOR/Shannon decomposition for the 201 NPN-4
        // classes whose minimal AIG exceeds 4 AND gates.
    }

    // 1. Check for exact 1-gate AND/OR top-level decompositions (prefer highest-level leaf).
    let mut best_simple: Option<(u32, usize, u8, u64)> = None;
    for &v in &active[..k] {
        let f0 = cofactor0(tt, v);
        let f1 = cofactor1(tt, v);
        let lvl = leaf_levels[v];
        let mode = if f0 == 0 {
            Some((0u8, f1)) // v & f1
        } else if f1 == 0 {
            Some((1u8, f0)) // !v & f0
        } else if f0 == !0 {
            Some((2u8, !f1)) // !(v & !f1)
        } else if f1 == !0 {
            Some((3u8, !f0)) // !(!v & !f0)
        } else {
            None
        };
        if let Some((m, rem)) = mode
            && best_simple.is_none_or(|(bl, _, _, _)| lvl > bl)
        {
            best_simple = Some((lvl, v, m, rem));
        }
    }
    if let Some((_, v, mode, rem)) = best_simple {
        let vl = ((v as u16) + 1) << 1;
        let sub = synth_tt6(temp, rem, leaf_levels, budget)?;
        return Some(match mode {
            0 => temp.add_and(vl, sub),
            1 => temp.add_and(vl ^ 1, sub),
            2 => temp.add_and(vl, sub) ^ 1,
            _ => temp.add_and(vl ^ 1, sub) ^ 1,
        });
    }

    // 2. Check for exact XOR decomposition (`f0 == !f1`), preferring highest-level leaf.
    let mut best_xor: Option<(u32, usize, u64)> = None;
    for &v in &active[..k] {
        let f0 = cofactor0(tt, v);
        let f1 = cofactor1(tt, v);
        if f0 == !f1 && best_xor.is_none_or(|(bl, _, _)| leaf_levels[v] > bl) {
            best_xor = Some((leaf_levels[v], v, f0));
        }
    }
    if let Some((_, v, f0)) = best_xor {
        let vl = ((v as u16) + 1) << 1;
        let sub = synth_tt6(temp, f0, leaf_levels, budget)?;
        return Some(temp.add_mux(vl, sub ^ 1, sub));
    }

    // 3. General Shannon cofactor split: pick variable minimizing combined cofactor
    //    support, breaking ties by highest leaf level (pushes late inputs to top).
    let mut best_split: Option<(u32, u32, usize, u64, u64)> = None;
    for &v in &active[..k] {
        let f0 = cofactor0(tt, v);
        let f1 = cofactor1(tt, v);
        let cost = support_mask(f0).count_ones() + support_mask(f1).count_ones();
        let lvl = leaf_levels[v];
        if best_split.is_none_or(|(bc, bl, _, _, _)| cost < bc || (cost == bc && lvl > bl)) {
            best_split = Some((cost, lvl, v, f0, f1));
        }
    }
    let (_, _, v, f0, f1) = best_split?;
    let vl = ((v as u16) + 1) << 1;
    let l0 = synth_tt6(temp, f0, leaf_levels, budget)?;
    let l1 = synth_tt6(temp, f1, leaf_levels, budget)?;
    Some(temp.add_mux(vl, l1, l0))
}

/// Collect a reconvergence-driven MFFC cut of `root` (starting from its children `a`, `b`)
/// up to `MAX_REFACTOR_LEAVES` (8) leaves and `MAX_MFFC_NODES` internal AND nodes.
/// Unlike full-MFFC collection, gracefully stops expanding once no MFFC leaf can be
/// expanded within the 8-leaf cap instead of bailing out on wide cones.
fn collect_mffc(
    nodes: &[AigNode],
    fanout: &mut [u32],
    root: usize,
    a: AigLit,
    b: AigLit,
    undo: &mut Vec<usize>,
) -> Option<(usize, Vec<usize>, Vec<usize>)> {
    undo.clear();
    let mut internal: Vec<usize> = vec![root];
    let mut internal_set: FxHashSet<usize> = FxHashSet::default();
    internal_set.insert(root);
    let mut cut: Vec<usize> = Vec::with_capacity(MAX_REFACTOR_LEAVES + 2);
    for ch in [a.node_index(), b.node_index()] {
        if ch != 0 {
            debug_assert!(fanout[ch] > 0);
            fanout[ch] -= 1;
            undo.push(ch);
            if !cut.contains(&ch) {
                cut.push(ch);
            }
        }
    }

    while internal.len() < MAX_MFFC_NODES {
        // Pick an MFFC leaf (`fanout[u] == 0` and `And`) whose expansion adds the
        // fewest new cut leaves while keeping `cut.len() <= MAX_REFACTOR_LEAVES`.
        let mut best_pos: Option<usize> = None;
        let mut best_cost: isize = isize::MAX;
        for (pos, &u) in cut.iter().enumerate() {
            if fanout[u] != 0 {
                continue;
            }
            if let AigNode::And(l, r) = nodes[u] {
                let li = l.node_index();
                let ri = r.node_index();
                let mut added = 0usize;
                if li != 0 && !internal_set.contains(&li) && !cut.contains(&li) {
                    added += 1;
                }
                if ri != 0 && ri != li && !internal_set.contains(&ri) && !cut.contains(&ri) {
                    added += 1;
                }
                let new_len = cut.len() - 1 + added;
                if new_len <= MAX_REFACTOR_LEAVES {
                    let cost = added as isize - 1;
                    if cost < best_cost {
                        best_cost = cost;
                        best_pos = Some(pos);
                        if cost < 0 {
                            break;
                        }
                    }
                }
            }
        }
        let Some(pos) = best_pos else {
            break;
        };
        let u = cut.swap_remove(pos);
        internal.push(u);
        internal_set.insert(u);
        if let AigNode::And(l, r) = nodes[u] {
            for ch in [l.node_index(), r.node_index()] {
                if ch != 0 {
                    debug_assert!(fanout[ch] > 0);
                    fanout[ch] -= 1;
                    undo.push(ch);
                    if !internal_set.contains(&ch) && !cut.contains(&ch) {
                        cut.push(ch);
                    }
                }
            }
        }
    }

    if internal.len() < 3 || cut.len() > MAX_REFACTOR_LEAVES {
        for idx in undo.drain(..) {
            fanout[idx] += 1;
        }
        return None;
    }
    cut.sort_unstable();
    Some((internal.len(), cut, internal))
}

/// Evaluate exact 256-bit `Tt8` truth table of `root` over `leaves` (`<= 8`).
fn eval_mffc_tt8(nodes: &[AigNode], leaves: &[usize], root: usize) -> Tt8 {
    fn eval(nodes: &[AigNode], u: usize, vals: &mut FxHashMap<usize, Tt8>) -> Tt8 {
        if let Some(&v) = vals.get(&u) {
            return v;
        }
        let v = match nodes[u] {
            AigNode::And(a, b) => {
                let mut va = eval(nodes, a.node_index(), vals);
                if a.is_inverted() {
                    va = tt8_not(va);
                }
                let mut vb = eval(nodes, b.node_index(), vals);
                if b.is_inverted() {
                    vb = tt8_not(vb);
                }
                tt8_and(va, vb)
            }
            _ => [0; 4],
        };
        vals.insert(u, v);
        v
    }
    let mut vals: FxHashMap<usize, Tt8> = FxHashMap::default();
    vals.insert(0, [0; 4]);
    for (i, &leaf) in leaves.iter().enumerate() {
        vals.insert(leaf, VAR_TTS_8[i]);
    }
    eval(nodes, root, &mut vals)
}

/// Dry-run `temp` against `aig.strash`, `fanout`, and `levels`.
fn dry_run_temp(
    aig: &Aig,
    fanout: &[u32],
    levels: &[u32],
    temp: &TempAig,
    out_lit: u16,
    leaves: &[usize],
) -> (usize, u32) {
    let n_slots = TEMP_GATE_BASE + temp.gates.len();
    let mut vals: Vec<Option<AigLit>> = vec![None; n_slots];
    let mut val_lvls: Vec<u32> = vec![0; n_slots];
    vals[0] = Some(AigLit::FALSE);
    for (i, &leaf) in leaves.iter().enumerate() {
        vals[1 + i] = Some(AigLit((leaf as u32) << 1));
        val_lvls[1 + i] = levels[leaf];
    }

    let mut added = 0usize;
    let mut revived: FxHashSet<usize> = FxHashSet::default();
    let count_revive = |start: usize, revived: &mut FxHashSet<usize>| -> usize {
        if start == 0 || leaves.contains(&start) || fanout[start] > 0 || !revived.insert(start) {
            return 0;
        }
        let mut cnt = 0usize;
        let mut stack = vec![start];
        while let Some(u) = stack.pop() {
            if let AigNode::And(l, r) = aig.nodes[u] {
                cnt += 1;
                for ch in [l.node_index(), r.node_index()] {
                    if ch != 0 && !leaves.contains(&ch) && fanout[ch] == 0 && revived.insert(ch) {
                        stack.push(ch);
                    }
                }
            }
        }
        cnt
    };

    for (idx, &(a, b)) in temp.gates.iter().enumerate() {
        let na = (a >> 1) as usize;
        let nb = (b >> 1) as usize;
        let va = vals[na].map(|l| if (a & 1) != 0 { l.inv() } else { l });
        let vb = vals[nb].map(|l| if (b & 1) != 0 { l.inv() } else { l });
        match (va, vb) {
            (Some(mut la), Some(mut lb)) => {
                if la == AigLit::FALSE || lb == AigLit::FALSE || la == lb.inv() {
                    vals[TEMP_GATE_BASE + idx] = Some(AigLit::FALSE);
                    val_lvls[TEMP_GATE_BASE + idx] = 0;
                    continue;
                }
                if la == AigLit::TRUE {
                    vals[TEMP_GATE_BASE + idx] = Some(lb);
                    val_lvls[TEMP_GATE_BASE + idx] = val_lvls[nb];
                    continue;
                }
                if lb == AigLit::TRUE || la == lb {
                    vals[TEMP_GATE_BASE + idx] = Some(la);
                    val_lvls[TEMP_GATE_BASE + idx] = val_lvls[na];
                    continue;
                }
                if la > lb {
                    std::mem::swap(&mut la, &mut lb);
                }
                if let Some(&id) = aig.strash.get(&(la, lb)) {
                    let uid = id as usize;
                    added += count_revive(uid, &mut revived);
                    vals[TEMP_GATE_BASE + idx] = Some(AigLit(id << 1));
                    val_lvls[TEMP_GATE_BASE + idx] = levels[uid];
                } else {
                    added += 1;
                    vals[TEMP_GATE_BASE + idx] = None;
                    val_lvls[TEMP_GATE_BASE + idx] = val_lvls[na].max(val_lvls[nb]) + 1;
                }
            }
            _ => {
                added += 1;
                vals[TEMP_GATE_BASE + idx] = None;
                val_lvls[TEMP_GATE_BASE + idx] = val_lvls[na].max(val_lvls[nb]) + 1;
            }
        }
    }
    let out_idx = (out_lit >> 1) as usize;
    if let Some(ol) = vals[out_idx] {
        added += count_revive(ol.node_index(), &mut revived);
    }
    (added, val_lvls[out_idx])
}

/// Instantiate `temp` into `aig`, updating `fanout`, `remap`, and `levels`.
fn instantiate_temp(
    aig: &mut Aig,
    fanout: &mut Vec<u32>,
    remap: &mut Vec<AigLit>,
    levels: &mut Vec<u32>,
    temp: &TempAig,
    out_lit: u16,
    leaves: &[usize],
) -> AigLit {
    let mut vals = vec![AigLit::FALSE; TEMP_GATE_BASE + temp.gates.len()];
    for (i, &leaf) in leaves.iter().enumerate() {
        vals[1 + i] = AigLit((leaf as u32) << 1);
    }
    for (idx, &(a, b)) in temp.gates.iter().enumerate() {
        let la = if (a & 1) != 0 {
            vals[(a >> 1) as usize].inv()
        } else {
            vals[(a >> 1) as usize]
        };
        let lb = if (b & 1) != 0 {
            vals[(b >> 1) as usize].inv()
        } else {
            vals[(b >> 1) as usize]
        };
        let prev_len = aig.nodes.len();
        let lit = add_and_strash(aig, la, lb);
        for (offset, &node) in aig.nodes[prev_len..].iter().enumerate() {
            let new_id = prev_len + offset;
            fanout.push(0);
            remap.push(AigLit((new_id as u32) << 1));
            if let AigNode::And(ca, cb) = node {
                levels.push(levels[ca.node_index()].max(levels[cb.node_index()]) + 1);
            } else {
                levels.push(0);
            }
        }
        vals[TEMP_GATE_BASE + idx] = lit;
    }
    let out = vals[(out_lit >> 1) as usize];
    if (out_lit & 1) != 0 { out.inv() } else { out }
}

impl Aig {
    /// Bounded 6-leaf MFFC Boolean refactoring (ABC `refactor` / `rfz` style).
    pub fn refactor(&mut self, zero_gain: bool, preserve_level: bool) -> Vec<Option<AigLit>> {
        let orig_n = self.nodes.len();
        if orig_n <= 1 {
            return (0..orig_n).map(|i| Some(AigLit((i as u32) << 1))).collect();
        }

        let (reachable, mut fanout) = self.reachable_fanout();

        let mut remap: Vec<AigLit> = (0..orig_n).map(|i| AigLit((i as u32) << 1)).collect();
        let req_levels = compute_req_levels(&self.nodes, &self.pos, &reachable);
        let mut levels: Vec<u32> = vec![0; orig_n];
        let mut undo: Vec<usize> = Vec::with_capacity(64);
        self.strash.clear();

        for i in 1..orig_n {
            if fanout[i] == 0 {
                continue;
            }
            if let AigNode::And(old_a, old_b) = self.nodes[i] {
                let mut a = resolve_lit(&remap, old_a);
                let mut b = resolve_lit(&remap, old_b);
                if a > b {
                    std::mem::swap(&mut a, &mut b);
                }
                self.nodes[i] = AigNode::And(a, b);
                let old_lvl = levels[a.node_index()].max(levels[b.node_index()]) + 1;
                levels[i] = old_lvl;

                let collapsed = if a == AigLit::FALSE || b == AigLit::FALSE || a == b.inv() {
                    Some(AigLit::FALSE)
                } else if a == AigLit::TRUE {
                    Some(b)
                } else if b == AigLit::TRUE || a == b {
                    Some(a)
                } else {
                    self.strash
                        .get(&(a, b))
                        .copied()
                        .filter(|&id| id as usize != i)
                        .map(|id| AigLit(id << 1))
                };

                if let Some(new_lit) = collapsed {
                    let f = fanout[i];
                    fanout[i] = 0;
                    deref_iter(&self.nodes, &mut fanout, a);
                    deref_iter(&self.nodes, &mut fanout, b);
                    if new_lit.node_index() != 0 {
                        ref_iter(&self.nodes, &mut fanout, new_lit);
                        fanout[new_lit.node_index()] += f - 1;
                    }
                    remap[i] = new_lit;
                    continue;
                }

                if let Some((mffc_size, leaves, _internal)) =
                    collect_mffc(&self.nodes, &mut fanout, i, a, b, &mut undo)
                {
                    let tt = eval_mffc_tt8(&self.nodes, &leaves, i);
                    let mut leaf_lvls = [0u32; MAX_REFACTOR_LEAVES];
                    for (idx, &leaf) in leaves.iter().enumerate() {
                        leaf_lvls[idx] = levels[leaf];
                    }
                    let max_lvl = req_levels[i].max(old_lvl);
                    let budget = mffc_size + 2;
                    let mut best_cand: Option<(usize, u32, TempAig, u16)> = None;
                    let mut try_cand = |temp: TempAig, out_lit: u16| {
                        let (added, out_lvl) =
                            dry_run_temp(self, &fanout, &levels, &temp, out_lit, &leaves);
                        let gain_ok = added < mffc_size || (zero_gain && added <= mffc_size);
                        let lvl_ok = !preserve_level || out_lvl <= max_lvl;
                        if gain_ok
                            && lvl_ok
                            && best_cand
                                .as_ref()
                                .is_none_or(|(ba, bl, _, _)| (added, out_lvl) < (*ba, *bl))
                        {
                            best_cand = Some((added, out_lvl, temp, out_lit));
                        }
                    };
                    {
                        let mut temp = TempAig::new();
                        if let Some(out_lit) = synth_tt8(&mut temp, tt, &leaf_lvls, budget) {
                            try_cand(temp, out_lit);
                        }
                    }
                    {
                        let mut temp = TempAig::new();
                        if let Some(out_lit) =
                            synth_isop_factored_tt8(&mut temp, tt, false, &leaf_lvls, budget)
                        {
                            try_cand(temp, out_lit);
                        }
                    }
                    {
                        let mut temp = TempAig::new();
                        if let Some(out_lit) =
                            synth_isop_factored_tt8(&mut temp, tt, true, &leaf_lvls, budget)
                        {
                            try_cand(temp, out_lit);
                        }
                    }

                    // Restore temporary MFFC dereference before mutating.
                    for idx in undo.drain(..) {
                        fanout[idx] += 1;
                    }

                    if let Some((_, _, temp, out_lit)) = best_cand {
                        let new_lit = instantiate_temp(
                            self,
                            &mut fanout,
                            &mut remap,
                            &mut levels,
                            &temp,
                            out_lit,
                            &leaves,
                        );
                        let f = fanout[i];
                        fanout[i] = 0;
                        deref_iter(&self.nodes, &mut fanout, a);
                        deref_iter(&self.nodes, &mut fanout, b);
                        if new_lit.node_index() != 0 {
                            ref_iter(&self.nodes, &mut fanout, new_lit);
                            fanout[new_lit.node_index()] += f - 1;
                        }
                        remap[i] = new_lit;
                        continue;
                    }
                }

                self.strash.insert((a, b), i as u32);
            }
        }

        self.pos = self.pos.iter().map(|&po| resolve_lit(&remap, po)).collect();
        let sweep_remap = self.sweep();
        let mut combined = vec![None; orig_n];
        for (i, slot) in combined.iter_mut().enumerate() {
            let r = resolve_lit(&remap, AigLit((i as u32) << 1));
            if let Some(s) = sweep_remap.get(r.node_index()).and_then(|x| *x) {
                *slot = Some(AigLit(s.0 ^ (r.0 & 1)));
            }
        }
        combined
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refactor_collapses_redundant_6_input_cone() {
        // Build `((a & b) | (a & !b)) & (c | d) & (e | !e)` -> `a & (c | d)` (2 ANDs).
        let mut aig = Aig::default();
        let a = aig.add_pi(0);
        let b = aig.add_pi(1);
        let c = aig.add_pi(2);
        let d = aig.add_pi(3);
        let e = aig.add_pi(4);
        let ab = aig.add_and(a, b);
        let anb = aig.add_and(a, b.inv());
        let or_ab = aig.add_and(ab.inv(), anb.inv()).inv();
        let or_cd = aig.add_and(c.inv(), d.inv()).inv();
        let taut_e = aig.add_and(e, e.inv()).inv(); // Wait: strashes to TRUE; make a non-trivial 5-input cone:
        let f = aig.add_and(or_ab, or_cd);
        let g = aig.add_and(f, taut_e);
        aig.pos.push(g);

        let count_ands = |a: &Aig| {
            a.nodes()
                .iter()
                .filter(|n| matches!(n, AigNode::And(..)))
                .count()
        };
        let before = count_ands(&aig);
        let lits = [a, c, d];
        let tt_before = aig.truth_table(aig.pos[0], &lits);
        aig.refactor(false, true);
        let after = count_ands(&aig);
        assert!(
            after < before,
            "expected refactor to shrink {before} -> {after}"
        );
        let new_lits: Vec<AigLit> = [0u32, 2, 3]
            .into_iter()
            .map(|pi| {
                aig.nodes
                    .iter()
                    .enumerate()
                    .find_map(|(idx, n)| {
                        (*n == AigNode::Pi(pi)).then_some(AigLit((idx as u32) << 1))
                    })
                    .unwrap()
            })
            .collect();
        let tt_after = aig.truth_table(aig.pos[0], &new_lits);
        assert_eq!(tt_before, tt_after);
    }

    #[test]
    fn refactor_decomposes_4var_class_beyond_4_and_table() {
        // 4-input parity `a ^ b ^ c ^ d` requires > 4 AND gates (absent from the
        // <=4-AND NPN-4 table). Wrapping it with a redundant copy ensures
        // `synthesize_into` falls through to decomposition instead of returning None.
        let mut aig = Aig::default();
        let a = aig.add_pi(0);
        let b = aig.add_pi(1);
        let c = aig.add_pi(2);
        let d = aig.add_pi(3);
        let xor = |aig: &mut Aig, x: AigLit, y: AigLit| {
            let t1 = aig.add_and(x, y.inv());
            let t2 = aig.add_and(x.inv(), y);
            aig.add_and(t1.inv(), t2.inv()).inv()
        };
        let xab = xor(&mut aig, a, b);
        let xcd = xor(&mut aig, c, d);
        let par1 = xor(&mut aig, xab, xcd);
        // Redundant duplicate `(par1 | (a & !a)) & (par1 | (b & c & d & !b))` plus extra ANDs
        // Build `par1` again via different association so MFFC has > 12 ANDs.
        let xac = xor(&mut aig, a, c);
        let xbd = xor(&mut aig, b, d);
        let par2 = xor(&mut aig, xac, xbd);
        let redundant = aig.add_and(par1, par2);
        aig.pos.push(redundant);

        let count_ands = |a: &Aig| {
            a.nodes()
                .iter()
                .filter(|n| matches!(n, AigNode::And(..)))
                .count()
        };
        let before = count_ands(&aig);
        let tt_before = aig.truth_table(aig.pos[0], &[a, b, c, d]);
        aig.refactor(false, false);
        let after = count_ands(&aig);
        assert!(
            after < before,
            "expected refactor to shrink 4-var parity cone ({before} -> {after})"
        );
        let new_lits: Vec<AigLit> = (0u32..4)
            .map(|pi| {
                aig.nodes
                    .iter()
                    .enumerate()
                    .find_map(|(idx, n)| {
                        (*n == AigNode::Pi(pi)).then_some(AigLit((idx as u32) << 1))
                    })
                    .unwrap()
            })
            .collect();
        assert_eq!(tt_before, aig.truth_table(aig.pos[0], &new_lits));
    }
}
