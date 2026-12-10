//! Fast simulation-guided 0- and 1-resubstitution for AIGs (ABC `resub` style).
//!
//! Uses 64-bit parallel random simulation to filter candidate divisors in O(1)
//! bit-operations, then verifies exact equivalence over a common `<= 6`-leaf
//! cut before committing any replacement. Unlike `rewrite` and `refactor`,
//! `resub` reuses existing live nodes outside the target's MFFC, uncovering
//! cross-cone sharing without increasing critical-path AIG depth.

use rustc_hash::{FxHashMap, FxHashSet};

use crate::rewrite::{add_and_strash, compute_req_levels, deref_iter, ref_iter, resolve_lit};
use crate::{Aig, AigLit, AigNode};

const MAX_DIVISORS: usize = 96;
const MAX_BINATE_DIVISORS: usize = 40;
const MAX_BINATE_CUBES: usize = 48;
const MAX_MFFC_NODES: usize = 32;
const MAX_VERIFY_LEAVES: usize = 8;

type Tt8 = [u64; 4];

const VAR_TTS_8: [Tt8; 8] = [
    [0xAAAA_AAAA_AAAA_AAAA; 4],
    [0xCCCC_CCCC_CCCC_CCCC; 4],
    [0xF0F0_F0F0_F0F0_F0F0; 4],
    [0xFF00_FF00_FF00_FF00; 4],
    [0xFFFF_0000_FFFF_0000; 4],
    [0xFFFF_FFFF_0000_0000; 4],
    [0, !0, 0, !0],
    [0, 0, !0, !0],
];

#[inline]
fn tt8_not(t: Tt8) -> Tt8 {
    [!t[0], !t[1], !t[2], !t[3]]
}

#[inline]
fn tt8_or(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] | b[0], a[1] | b[1], a[2] | b[2], a[3] | b[3]]
}

#[inline]
fn tt8_and(a: Tt8, b: Tt8) -> Tt8 {
    [a[0] & b[0], a[1] & b[1], a[2] & b[2], a[3] & b[3]]
}

/// Deterministic splitmix64 PRNG for repeatable 64-bit simulation patterns.
#[inline]
fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// Collect a reconvergence-driven MFFC cut of `root` (starting from `a`, `b`)
/// up to `MAX_VERIFY_LEAVES` (8) leaves and return `(mffc_set, boundary_leaves)`.
/// Restores `fanout` before returning.
fn collect_mffc_and_leaves(
    nodes: &[AigNode],
    fanout: &mut [u32],
    root: usize,
    a: AigLit,
    b: AigLit,
    undo: &mut Vec<usize>,
) -> Option<(FxHashSet<usize>, Vec<usize>)> {
    undo.clear();
    let mut mffc: FxHashSet<usize> = FxHashSet::default();
    mffc.insert(root);
    let mut cut: Vec<usize> = Vec::with_capacity(MAX_VERIFY_LEAVES + 2);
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
    while mffc.len() < MAX_MFFC_NODES {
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
                if li != 0 && !mffc.contains(&li) && !cut.contains(&li) {
                    added += 1;
                }
                if ri != 0 && ri != li && !mffc.contains(&ri) && !cut.contains(&ri) {
                    added += 1;
                }
                let new_len = cut.len() - 1 + added;
                if new_len <= MAX_VERIFY_LEAVES {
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
        mffc.insert(u);
        if let AigNode::And(l, r) = nodes[u] {
            for ch in [l.node_index(), r.node_index()] {
                if ch != 0 {
                    debug_assert!(fanout[ch] > 0);
                    fanout[ch] -= 1;
                    undo.push(ch);
                    if !mffc.contains(&ch) && !cut.contains(&ch) {
                        cut.push(ch);
                    }
                }
            }
        }
    }
    for idx in undo.drain(..) {
        fanout[idx] += 1;
    }
    if cut.len() > MAX_VERIFY_LEAVES {
        return None;
    }
    Some((mffc, cut))
}

/// Collect candidate divisors supported ONLY on `leaves` (up to `MAX_DIVISORS`),
/// walking fanouts of `leaves` (via `fanout_list`) in topological order so every
/// divisor is guaranteed to be expressible over `leaves` with zero extra support!
#[allow(clippy::too_many_arguments)]
fn collect_supported_divisors(
    nodes: &[AigNode],
    fanout: &[u32],
    levels: &[u32],
    fanout_list: &[Vec<usize>],
    mffc: &FxHashSet<usize>,
    leaves: &[usize],
    root: usize,
    max_div_lvl: u32,
) -> Vec<usize> {
    let mut in_support: FxHashSet<usize> = leaves.iter().copied().collect();
    in_support.insert(0);
    let mut divs: Vec<usize> = leaves
        .iter()
        .copied()
        .filter(|&l| levels[l] <= max_div_lvl)
        .collect();
    let mut queue: Vec<usize> = leaves.to_vec();
    let mut head = 0usize;
    while head < queue.len() && divs.len() < MAX_DIVISORS {
        let u = queue[head];
        head += 1;
        for &fo in &fanout_list[u] {
            if fo >= root
                || fo == 0
                || fanout[fo] == 0
                || mffc.contains(&fo)
                || in_support.contains(&fo)
            {
                continue;
            }
            if levels[fo] > max_div_lvl {
                continue;
            }
            if let AigNode::And(ca, cb) = nodes[fo]
                && in_support.contains(&ca.node_index())
                && in_support.contains(&cb.node_index())
            {
                in_support.insert(fo);
                divs.push(fo);
                queue.push(fo);
                if divs.len() >= MAX_DIVISORS {
                    break;
                }
            }
        }
    }
    divs
}

/// Evaluate exact 256-bit `Tt8` truth tables over `leaves` (`<= 8`) for `root` and all `divs`.
fn eval_tt8(nodes: &[AigNode], u: usize, cache: &mut FxHashMap<usize, Tt8>) -> Tt8 {
    if let Some(&v) = cache.get(&u) {
        return v;
    }
    let v = match nodes[u] {
        AigNode::And(a, b) => {
            let mut va = eval_tt8(nodes, a.node_index(), cache);
            if a.is_inverted() {
                va = tt8_not(va);
            }
            let mut vb = eval_tt8(nodes, b.node_index(), cache);
            if b.is_inverted() {
                vb = tt8_not(vb);
            }
            tt8_and(va, vb)
        }
        _ => [0; 4],
    };
    cache.insert(u, v);
    v
}

impl Aig {
    /// Simulation-guided 0- and 1-resubstitution over `<= 6`-leaf MFFC support.
    /// Reuses existing live divisors outside each node's MFFC while respecting
    /// `req_levels` so no PO's AIG depth increases.
    pub fn resub(&mut self, preserve_level: bool) -> Vec<Option<AigLit>> {
        let orig_n = self.nodes.len();
        if orig_n <= 1 {
            return (0..orig_n).map(|i| Some(AigLit((i as u32) << 1))).collect();
        }

        let (reachable, mut fanout) = self.reachable_fanout();

        let req_levels = compute_req_levels(&self.nodes, &self.pos, &reachable);
        let mut remap: Vec<AigLit> = (0..orig_n).map(|i| AigLit((i as u32) << 1)).collect();
        let mut levels: Vec<u32> = vec![0; orig_n];
        let mut sim: Vec<u64> = vec![0; orig_n];
        let mut fanout_list: Vec<Vec<usize>> = vec![Vec::new(); orig_n];
        let mut undo: Vec<usize> = Vec::with_capacity(64);
        self.strash.clear();

        let mut pi_seed = 0x1234_5678_9ABC_DEF0u64;
        for i in 1..orig_n {
            if fanout[i] == 0 {
                continue;
            }
            match self.nodes[i] {
                AigNode::Const0 => {}
                AigNode::Pi(_) => {
                    pi_seed = splitmix64(pi_seed ^ (i as u64));
                    sim[i] = pi_seed;
                }
                AigNode::And(old_a, old_b) => {
                    let mut a = resolve_lit(&remap, old_a);
                    let mut b = resolve_lit(&remap, old_b);
                    if a > b {
                        std::mem::swap(&mut a, &mut b);
                    }
                    self.nodes[i] = AigNode::And(a, b);
                    let old_lvl = levels[a.node_index()].max(levels[b.node_index()]) + 1;
                    levels[i] = old_lvl;
                    let sa = sim[a.node_index()] ^ if a.is_inverted() { !0 } else { 0 };
                    let sb = sim[b.node_index()] ^ if b.is_inverted() { !0 } else { 0 };
                    let si = sa & sb;
                    sim[i] = si;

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

                    let max_lvl = if preserve_level {
                        req_levels[i].max(old_lvl)
                    } else {
                        u32::MAX
                    };

                    let mut replacement: Option<AigLit> = None;
                    if let Some((mffc, leaves)) =
                        collect_mffc_and_leaves(&self.nodes, &mut fanout, i, a, b, &mut undo)
                    {
                        let divs = collect_supported_divisors(
                            &self.nodes,
                            &fanout,
                            &levels,
                            &fanout_list,
                            &mffc,
                            &leaves,
                            i,
                            max_lvl,
                        );
                        if !divs.is_empty() {
                            // Lazy exact truth-table cache (built only on a 64-bit sim hit!).
                            let mut tt_cache: Option<(Tt8, FxHashMap<usize, Tt8>)> = None;
                            let get_tt = |nodes: &[AigNode],
                                          node_u: usize,
                                          cache_opt: &mut Option<(Tt8, FxHashMap<usize, Tt8>)>|
                             -> (Tt8, Tt8) {
                                let (root_tt, map) = cache_opt.get_or_insert_with(|| {
                                    let mut m: FxHashMap<usize, Tt8> = FxHashMap::default();
                                    m.insert(0, [0; 4]);
                                    for (li, &leaf) in leaves.iter().enumerate() {
                                        m.insert(leaf, VAR_TTS_8[li]);
                                    }
                                    let r = eval_tt8(nodes, i, &mut m);
                                    (r, m)
                                });
                                let du = eval_tt8(nodes, node_u, map);
                                (*root_tt, du)
                            };

                            // 0-resub: check constant or single divisor.
                            if si == 0 || si == !0 {
                                let (root_tt, _) = get_tt(&self.nodes, 0, &mut tt_cache);
                                if root_tt == [0; 4] {
                                    replacement = Some(AigLit::FALSE);
                                } else if root_tt == [!0; 4] {
                                    replacement = Some(AigLit::TRUE);
                                }
                            }
                            if replacement.is_none() {
                                for &d in &divs {
                                    if sim[d] == si || sim[d] == !si {
                                        let (root_tt, dt) = get_tt(&self.nodes, d, &mut tt_cache);
                                        if dt == root_tt {
                                            replacement = Some(AigLit((d as u32) << 1));
                                            break;
                                        } else if dt == tt8_not(root_tt) {
                                            replacement = Some(AigLit(((d as u32) << 1) | 1));
                                            break;
                                        }
                                    }
                                }
                            }

                            // 1-resub (when MFFC >= 2 AND gates): find `d1 & d2 == i` or `!(d1 & d2) == i`.
                            if replacement.is_none() && mffc.len() >= 2 && max_lvl >= 1 {
                                let max_and_lvl = max_lvl - 1;
                                // Collect unate divisors for `i` (`si => lit(d)`) and `!i` (`!si => lit(d)`).
                                let mut pos_unate: Vec<(usize, bool, u64)> = Vec::new();
                                let mut neg_unate: Vec<(usize, bool, u64)> = Vec::new();
                                for &d in &divs {
                                    if levels[d] > max_and_lvl {
                                        continue;
                                    }
                                    let sd = sim[d];
                                    if (si & !sd) == 0 {
                                        pos_unate.push((d, false, sd));
                                    } else if (si & sd) == 0 {
                                        pos_unate.push((d, true, !sd));
                                    }
                                    if (!si & !sd) == 0 {
                                        neg_unate.push((d, false, sd));
                                    } else if (!si & sd) == 0 {
                                        neg_unate.push((d, true, !sd));
                                    }
                                }
                                // Check `pos_unate` pairs for `lit(d1) & lit(d2) == i`.
                                'outer_pos: for idx1 in 0..pos_unate.len() {
                                    let (d1, inv1, s1) = pos_unate[idx1];
                                    for &(d2, inv2, s2) in &pos_unate[(idx1 + 1)..] {
                                        if (s1 & s2) == si {
                                            let (root_tt, t1_raw) =
                                                get_tt(&self.nodes, d1, &mut tt_cache);
                                            let (_, t2_raw) =
                                                get_tt(&self.nodes, d2, &mut tt_cache);
                                            let t1 = if inv1 { tt8_not(t1_raw) } else { t1_raw };
                                            let t2 = if inv2 { tt8_not(t2_raw) } else { t2_raw };
                                            if tt8_and(t1, t2) == root_tt {
                                                let l1 =
                                                    AigLit(((d1 as u32) << 1) | u32::from(inv1));
                                                let l2 =
                                                    AigLit(((d2 as u32) << 1) | u32::from(inv2));
                                                let (ka, kb) =
                                                    if l1 <= l2 { (l1, l2) } else { (l2, l1) };
                                                if let Some(&hit) = self.strash.get(&(ka, kb))
                                                    && fanout[hit as usize] == 0
                                                {
                                                    continue;
                                                }
                                                let prev_len = self.nodes.len();
                                                let lit = add_and_strash(self, l1, l2);
                                                if self.nodes.len() > prev_len {
                                                    let nid = prev_len;
                                                    fanout.push(0);
                                                    remap.push(lit);
                                                    levels.push(levels[d1].max(levels[d2]) + 1);
                                                    sim.push(si);
                                                    fanout_list.push(Vec::new());
                                                    fanout_list[d1].push(nid);
                                                    fanout_list[d2].push(nid);
                                                }
                                                replacement = Some(lit);
                                                break 'outer_pos;
                                            }
                                        }
                                    }
                                }
                                // Check `neg_unate` pairs for `!(lit(d1) & lit(d2)) == i`.
                                if replacement.is_none() {
                                    'outer_neg: for idx1 in 0..neg_unate.len() {
                                        let (d1, inv1, s1) = neg_unate[idx1];
                                        for &(d2, inv2, s2) in &neg_unate[(idx1 + 1)..] {
                                            if (s1 & s2) == !si {
                                                let (root_tt, t1_raw) =
                                                    get_tt(&self.nodes, d1, &mut tt_cache);
                                                let (_, t2_raw) =
                                                    get_tt(&self.nodes, d2, &mut tt_cache);
                                                let t1 =
                                                    if inv1 { tt8_not(t1_raw) } else { t1_raw };
                                                let t2 =
                                                    if inv2 { tt8_not(t2_raw) } else { t2_raw };
                                                if tt8_and(t1, t2) == tt8_not(root_tt) {
                                                    let l1 = AigLit(
                                                        ((d1 as u32) << 1) | u32::from(inv1),
                                                    );
                                                    let l2 = AigLit(
                                                        ((d2 as u32) << 1) | u32::from(inv2),
                                                    );
                                                    let (ka, kb) =
                                                        if l1 <= l2 { (l1, l2) } else { (l2, l1) };
                                                    if let Some(&hit) = self.strash.get(&(ka, kb))
                                                        && fanout[hit as usize] == 0
                                                    {
                                                        continue;
                                                    }
                                                    let prev_len = self.nodes.len();
                                                    let lit = add_and_strash(self, l1, l2);
                                                    if self.nodes.len() > prev_len {
                                                        let nid = prev_len;
                                                        fanout.push(0);
                                                        remap.push(lit);
                                                        levels.push(levels[d1].max(levels[d2]) + 1);
                                                        sim.push(!si);
                                                        fanout_list.push(Vec::new());
                                                        fanout_list[d1].push(nid);
                                                        fanout_list[d2].push(nid);
                                                    }
                                                    replacement = Some(lit.inv());
                                                    break 'outer_neg;
                                                }
                                            }
                                        }
                                    }
                                }
                                // 2-resub (when MFFC >= 3): 3-input AND (`d1 & d2 & d3`) or
                                // 3-input OR (`!(d1 & d2 & d3)`).
                                if replacement.is_none() && mffc.len() >= 3 && max_lvl >= 2 {
                                    let max_inner_lvl = max_lvl - 2;
                                    'tri_pos: for idx1 in 0..pos_unate.len() {
                                        let (d1, inv1, s1) = pos_unate[idx1];
                                        if levels[d1] > max_inner_lvl {
                                            continue;
                                        }
                                        for idx2 in (idx1 + 1)..pos_unate.len() {
                                            let (d2, inv2, s2) = pos_unate[idx2];
                                            if levels[d2] > max_inner_lvl {
                                                continue;
                                            }
                                            let s12 = s1 & s2;
                                            if s12 == s1 || s12 == s2 {
                                                continue;
                                            }
                                            for &(d3, inv3, s3) in &pos_unate[(idx2 + 1)..] {
                                                if (s12 & s3) == si {
                                                    let (root_tt, t1_raw) =
                                                        get_tt(&self.nodes, d1, &mut tt_cache);
                                                    let (_, t2_raw) =
                                                        get_tt(&self.nodes, d2, &mut tt_cache);
                                                    let (_, t3_raw) =
                                                        get_tt(&self.nodes, d3, &mut tt_cache);
                                                    let t1 =
                                                        if inv1 { tt8_not(t1_raw) } else { t1_raw };
                                                    let t2 =
                                                        if inv2 { tt8_not(t2_raw) } else { t2_raw };
                                                    let t3 =
                                                        if inv3 { tt8_not(t3_raw) } else { t3_raw };
                                                    if tt8_and(tt8_and(t1, t2), t3) == root_tt {
                                                        let l1 = AigLit(
                                                            ((d1 as u32) << 1) | u32::from(inv1),
                                                        );
                                                        let l2 = AigLit(
                                                            ((d2 as u32) << 1) | u32::from(inv2),
                                                        );
                                                        let l3 = AigLit(
                                                            ((d3 as u32) << 1) | u32::from(inv3),
                                                        );
                                                        let (ka, kb) = if l1 <= l2 {
                                                            (l1, l2)
                                                        } else {
                                                            (l2, l1)
                                                        };
                                                        if let Some(&hit) =
                                                            self.strash.get(&(ka, kb))
                                                            && fanout[hit as usize] == 0
                                                        {
                                                            continue;
                                                        }
                                                        let prev1 = self.nodes.len();
                                                        let l12 = add_and_strash(self, l1, l2);
                                                        if self.nodes.len() > prev1 {
                                                            let nid = prev1;
                                                            fanout.push(0);
                                                            remap.push(l12);
                                                            levels.push(
                                                                levels[d1].max(levels[d2]) + 1,
                                                            );
                                                            sim.push(s12);
                                                            fanout_list.push(Vec::new());
                                                            fanout_list[d1].push(nid);
                                                            fanout_list[d2].push(nid);
                                                        }
                                                        let (kc, kd) = if l12 <= l3 {
                                                            (l12, l3)
                                                        } else {
                                                            (l3, l12)
                                                        };
                                                        if let Some(&hit) =
                                                            self.strash.get(&(kc, kd))
                                                            && fanout[hit as usize] == 0
                                                        {
                                                            continue;
                                                        }
                                                        let prev2 = self.nodes.len();
                                                        let lit = add_and_strash(self, l12, l3);
                                                        if self.nodes.len() > prev2 {
                                                            let nid = prev2;
                                                            fanout.push(0);
                                                            remap.push(lit);
                                                            levels.push(
                                                                levels[l12.node_index()]
                                                                    .max(levels[d3])
                                                                    + 1,
                                                            );
                                                            sim.push(si);
                                                            fanout_list.push(Vec::new());
                                                            fanout_list[l12.node_index()].push(nid);
                                                            fanout_list[d3].push(nid);
                                                        }
                                                        replacement = Some(lit);
                                                        break 'tri_pos;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                    if replacement.is_none() {
                                        'tri_neg: for idx1 in 0..neg_unate.len() {
                                            let (d1, inv1, s1) = neg_unate[idx1];
                                            if levels[d1] > max_inner_lvl {
                                                continue;
                                            }
                                            for idx2 in (idx1 + 1)..neg_unate.len() {
                                                let (d2, inv2, s2) = neg_unate[idx2];
                                                if levels[d2] > max_inner_lvl {
                                                    continue;
                                                }
                                                let s12 = s1 & s2;
                                                if s12 == s1 || s12 == s2 {
                                                    continue;
                                                }
                                                for &(d3, inv3, s3) in &neg_unate[(idx2 + 1)..] {
                                                    if (s12 & s3) == !si {
                                                        let (root_tt, t1_raw) =
                                                            get_tt(&self.nodes, d1, &mut tt_cache);
                                                        let (_, t2_raw) =
                                                            get_tt(&self.nodes, d2, &mut tt_cache);
                                                        let (_, t3_raw) =
                                                            get_tt(&self.nodes, d3, &mut tt_cache);
                                                        let t1 = if inv1 {
                                                            tt8_not(t1_raw)
                                                        } else {
                                                            t1_raw
                                                        };
                                                        let t2 = if inv2 {
                                                            tt8_not(t2_raw)
                                                        } else {
                                                            t2_raw
                                                        };
                                                        let t3 = if inv3 {
                                                            tt8_not(t3_raw)
                                                        } else {
                                                            t3_raw
                                                        };
                                                        if tt8_and(tt8_and(t1, t2), t3)
                                                            == tt8_not(root_tt)
                                                        {
                                                            let l1 = AigLit(
                                                                ((d1 as u32) << 1)
                                                                    | u32::from(inv1),
                                                            );
                                                            let l2 = AigLit(
                                                                ((d2 as u32) << 1)
                                                                    | u32::from(inv2),
                                                            );
                                                            let l3 = AigLit(
                                                                ((d3 as u32) << 1)
                                                                    | u32::from(inv3),
                                                            );
                                                            let (ka, kb) = if l1 <= l2 {
                                                                (l1, l2)
                                                            } else {
                                                                (l2, l1)
                                                            };
                                                            if let Some(&hit) =
                                                                self.strash.get(&(ka, kb))
                                                                && fanout[hit as usize] == 0
                                                            {
                                                                continue;
                                                            }
                                                            let prev1 = self.nodes.len();
                                                            let l12 = add_and_strash(self, l1, l2);
                                                            if self.nodes.len() > prev1 {
                                                                let nid = prev1;
                                                                fanout.push(0);
                                                                remap.push(l12);
                                                                levels.push(
                                                                    levels[d1].max(levels[d2]) + 1,
                                                                );
                                                                sim.push(s12);
                                                                fanout_list.push(Vec::new());
                                                                fanout_list[d1].push(nid);
                                                                fanout_list[d2].push(nid);
                                                            }
                                                            let (kc, kd) = if l12 <= l3 {
                                                                (l12, l3)
                                                            } else {
                                                                (l3, l12)
                                                            };
                                                            if let Some(&hit) =
                                                                self.strash.get(&(kc, kd))
                                                                && fanout[hit as usize] == 0
                                                            {
                                                                continue;
                                                            }
                                                            let prev2 = self.nodes.len();
                                                            let lit = add_and_strash(self, l12, l3);
                                                            if self.nodes.len() > prev2 {
                                                                let nid = prev2;
                                                                fanout.push(0);
                                                                remap.push(lit);
                                                                levels.push(
                                                                    levels[l12.node_index()]
                                                                        .max(levels[d3])
                                                                        + 1,
                                                                );
                                                                sim.push(!si);
                                                                fanout_list.push(Vec::new());
                                                                fanout_list[l12.node_index()]
                                                                    .push(nid);
                                                                fanout_list[d3].push(nid);
                                                            }
                                                            replacement = Some(lit.inv());
                                                            break 'tri_neg;
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }

                                // Binate 2-resub (`(l1 & l2) | l3` or `!((l1 & l2) | l3)` when MFFC >= 3)
                                // and 3-resub (`(l1 & l2) | (l3 & l4)` / MUX / XOR when MFFC >= 4).
                                if replacement.is_none() && mffc.len() >= 3 && max_lvl >= 2 {
                                    let max_inner_lvl = max_lvl - 2;
                                    // Collect binate candidate literals (level <= max_inner_lvl).
                                    let mut blits: Vec<(usize, bool, u64)> =
                                        Vec::with_capacity(MAX_BINATE_DIVISORS * 2);
                                    for &d in divs.iter().take(MAX_BINATE_DIVISORS) {
                                        if levels[d] <= max_inner_lvl {
                                            let sd = sim[d];
                                            if sd != 0 && sd != !0 {
                                                blits.push((d, false, sd));
                                                blits.push((d, true, !sd));
                                            }
                                        }
                                    }
                                    // Helper to emit an AND gate safely (avoiding dead strash hits).
                                    let emit_and_safe =
                                        |aig: &mut Aig,
                                         fanout: &mut Vec<u32>,
                                         remap: &mut Vec<AigLit>,
                                         levels: &mut Vec<u32>,
                                         sim: &mut Vec<u64>,
                                         fanout_list: &mut Vec<Vec<usize>>,
                                         la: AigLit,
                                         lb: AigLit,
                                         s_ab: u64|
                                         -> Option<AigLit> {
                                            let (ka, kb) =
                                                if la <= lb { (la, lb) } else { (lb, la) };
                                            if let Some(&hit) = aig.strash.get(&(ka, kb))
                                                && fanout[hit as usize] == 0
                                            {
                                                return None;
                                            }
                                            let prev = aig.nodes.len();
                                            let lit = add_and_strash(aig, la, lb);
                                            if aig.nodes.len() > prev {
                                                let nid = prev;
                                                fanout.push(0);
                                                remap.push(lit);
                                                levels.push(
                                                    levels[la.node_index()]
                                                        .max(levels[lb.node_index()])
                                                        + 1,
                                                );
                                                sim.push(s_ab);
                                                fanout_list.push(Vec::new());
                                                fanout_list[la.node_index()].push(nid);
                                                fanout_list[lb.node_index()].push(nid);
                                            }
                                            Some(lit)
                                        };

                                    // Collect 2-literal implicants of `i` (`(s1 & s2) => si`) and `!i` (`(s1 & s2) => !si`).
                                    let mut pos_cubes: Vec<(usize, bool, usize, bool, u64)> =
                                        Vec::new();
                                    let mut neg_cubes: Vec<(usize, bool, usize, bool, u64)> =
                                        Vec::new();
                                    for a_i in 0..blits.len() {
                                        let (d1, inv1, s1) = blits[a_i];
                                        for &(d2, inv2, s2) in &blits[(a_i + 1)..] {
                                            if d1 == d2 {
                                                continue;
                                            }
                                            let s12 = s1 & s2;
                                            if s12 == 0 || s12 == s1 || s12 == s2 {
                                                continue;
                                            }
                                            if pos_cubes.len() < MAX_BINATE_CUBES
                                                && (s12 & !si) == 0
                                            {
                                                pos_cubes.push((d1, inv1, d2, inv2, s12));
                                            }
                                            if neg_cubes.len() < MAX_BINATE_CUBES && (s12 & si) == 0
                                            {
                                                neg_cubes.push((d1, inv1, d2, inv2, s12));
                                            }
                                        }
                                    }

                                    // 2-resub: `(l1 & l2) | !d3 == i` (where `d3` is in `neg_unate`, so `!d3 => i`).
                                    'bin2_pos: for &(d1, inv1, d2, inv2, s12) in &pos_cubes {
                                        for &(d3, inv3, s3) in &neg_unate {
                                            if (s12 | !s3) == si {
                                                let (root_tt, t1r) =
                                                    get_tt(&self.nodes, d1, &mut tt_cache);
                                                let (_, t2r) =
                                                    get_tt(&self.nodes, d2, &mut tt_cache);
                                                let (_, t3r) =
                                                    get_tt(&self.nodes, d3, &mut tt_cache);
                                                let t1 = if inv1 { tt8_not(t1r) } else { t1r };
                                                let t2 = if inv2 { tt8_not(t2r) } else { t2r };
                                                let t3 = if inv3 { t3r } else { tt8_not(t3r) };
                                                if tt8_or(tt8_and(t1, t2), t3) == root_tt {
                                                    let l1 = AigLit(
                                                        ((d1 as u32) << 1) | u32::from(inv1),
                                                    );
                                                    let l2 = AigLit(
                                                        ((d2 as u32) << 1) | u32::from(inv2),
                                                    );
                                                    let l3 = AigLit(
                                                        ((d3 as u32) << 1) | u32::from(inv3),
                                                    );
                                                    if let Some(l12) = emit_and_safe(
                                                        self,
                                                        &mut fanout,
                                                        &mut remap,
                                                        &mut levels,
                                                        &mut sim,
                                                        &mut fanout_list,
                                                        l1,
                                                        l2,
                                                        s12,
                                                    ) && let Some(or_inv) = emit_and_safe(
                                                        self,
                                                        &mut fanout,
                                                        &mut remap,
                                                        &mut levels,
                                                        &mut sim,
                                                        &mut fanout_list,
                                                        l12.inv(),
                                                        l3,
                                                        !si,
                                                    ) {
                                                        replacement = Some(or_inv.inv());
                                                        break 'bin2_pos;
                                                    }
                                                }
                                            }
                                        }
                                    }

                                    // 2-resub dual: `(l1 & l2) | !d3 == !i` (where `d3` is in `pos_unate`, so `!d3 => !i`).
                                    if replacement.is_none() {
                                        'bin2_neg: for &(d1, inv1, d2, inv2, s12) in &neg_cubes {
                                            for &(d3, inv3, s3) in &pos_unate {
                                                if (s12 | !s3) == !si {
                                                    let (root_tt, t1r) =
                                                        get_tt(&self.nodes, d1, &mut tt_cache);
                                                    let (_, t2r) =
                                                        get_tt(&self.nodes, d2, &mut tt_cache);
                                                    let (_, t3r) =
                                                        get_tt(&self.nodes, d3, &mut tt_cache);
                                                    let t1 = if inv1 { tt8_not(t1r) } else { t1r };
                                                    let t2 = if inv2 { tt8_not(t2r) } else { t2r };
                                                    let t3 = if inv3 { t3r } else { tt8_not(t3r) };
                                                    if tt8_or(tt8_and(t1, t2), t3)
                                                        == tt8_not(root_tt)
                                                    {
                                                        let l1 = AigLit(
                                                            ((d1 as u32) << 1) | u32::from(inv1),
                                                        );
                                                        let l2 = AigLit(
                                                            ((d2 as u32) << 1) | u32::from(inv2),
                                                        );
                                                        let l3 = AigLit(
                                                            ((d3 as u32) << 1) | u32::from(inv3),
                                                        );
                                                        if let Some(l12) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l1,
                                                            l2,
                                                            s12,
                                                        ) && let Some(res) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l12.inv(),
                                                            l3,
                                                            si,
                                                        ) {
                                                            replacement = Some(res);
                                                            break 'bin2_neg;
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }

                                    // 3-resub (MFFC >= 4): `(l1 & l2) | (l3 & l4) == i` (covers MUX & XOR!).
                                    if replacement.is_none() && mffc.len() >= 4 {
                                        'bin3_pos: for ci in 0..pos_cubes.len() {
                                            let (d1, inv1, d2, inv2, s12) = pos_cubes[ci];
                                            for &(d3, inv3, d4, inv4, s34) in &pos_cubes[(ci + 1)..]
                                            {
                                                if (s12 | s34) == si {
                                                    let (root_tt, t1r) =
                                                        get_tt(&self.nodes, d1, &mut tt_cache);
                                                    let (_, t2r) =
                                                        get_tt(&self.nodes, d2, &mut tt_cache);
                                                    let (_, t3r) =
                                                        get_tt(&self.nodes, d3, &mut tt_cache);
                                                    let (_, t4r) =
                                                        get_tt(&self.nodes, d4, &mut tt_cache);
                                                    let t1 = if inv1 { tt8_not(t1r) } else { t1r };
                                                    let t2 = if inv2 { tt8_not(t2r) } else { t2r };
                                                    let t3 = if inv3 { tt8_not(t3r) } else { t3r };
                                                    let t4 = if inv4 { tt8_not(t4r) } else { t4r };
                                                    if tt8_or(tt8_and(t1, t2), tt8_and(t3, t4))
                                                        == root_tt
                                                    {
                                                        let l1 = AigLit(
                                                            ((d1 as u32) << 1) | u32::from(inv1),
                                                        );
                                                        let l2 = AigLit(
                                                            ((d2 as u32) << 1) | u32::from(inv2),
                                                        );
                                                        let l3 = AigLit(
                                                            ((d3 as u32) << 1) | u32::from(inv3),
                                                        );
                                                        let l4 = AigLit(
                                                            ((d4 as u32) << 1) | u32::from(inv4),
                                                        );
                                                        if let Some(l12) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l1,
                                                            l2,
                                                            s12,
                                                        ) && let Some(l34) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l3,
                                                            l4,
                                                            s34,
                                                        ) && let Some(or_inv) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l12.inv(),
                                                            l34.inv(),
                                                            !si,
                                                        ) {
                                                            replacement = Some(or_inv.inv());
                                                            break 'bin3_pos;
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }

                                    // 3-resub dual (MFFC >= 4): `(l1 & l2) | (l3 & l4) == !i`.
                                    if replacement.is_none() && mffc.len() >= 4 {
                                        'bin3_neg: for ci in 0..neg_cubes.len() {
                                            let (d1, inv1, d2, inv2, s12) = neg_cubes[ci];
                                            for &(d3, inv3, d4, inv4, s34) in &neg_cubes[(ci + 1)..]
                                            {
                                                if (s12 | s34) == !si {
                                                    let (root_tt, t1r) =
                                                        get_tt(&self.nodes, d1, &mut tt_cache);
                                                    let (_, t2r) =
                                                        get_tt(&self.nodes, d2, &mut tt_cache);
                                                    let (_, t3r) =
                                                        get_tt(&self.nodes, d3, &mut tt_cache);
                                                    let (_, t4r) =
                                                        get_tt(&self.nodes, d4, &mut tt_cache);
                                                    let t1 = if inv1 { tt8_not(t1r) } else { t1r };
                                                    let t2 = if inv2 { tt8_not(t2r) } else { t2r };
                                                    let t3 = if inv3 { tt8_not(t3r) } else { t3r };
                                                    let t4 = if inv4 { tt8_not(t4r) } else { t4r };
                                                    if tt8_or(tt8_and(t1, t2), tt8_and(t3, t4))
                                                        == tt8_not(root_tt)
                                                    {
                                                        let l1 = AigLit(
                                                            ((d1 as u32) << 1) | u32::from(inv1),
                                                        );
                                                        let l2 = AigLit(
                                                            ((d2 as u32) << 1) | u32::from(inv2),
                                                        );
                                                        let l3 = AigLit(
                                                            ((d3 as u32) << 1) | u32::from(inv3),
                                                        );
                                                        let l4 = AigLit(
                                                            ((d4 as u32) << 1) | u32::from(inv4),
                                                        );
                                                        if let Some(l12) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l1,
                                                            l2,
                                                            s12,
                                                        ) && let Some(l34) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l3,
                                                            l4,
                                                            s34,
                                                        ) && let Some(res) = emit_and_safe(
                                                            self,
                                                            &mut fanout,
                                                            &mut remap,
                                                            &mut levels,
                                                            &mut sim,
                                                            &mut fanout_list,
                                                            l12.inv(),
                                                            l34.inv(),
                                                            si,
                                                        ) {
                                                            replacement = Some(res);
                                                            break 'bin3_neg;
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }

                    if let Some(new_lit) = replacement {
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

                    self.strash.insert((a, b), i as u32);
                    fanout_list[a.node_index()].push(i);
                    fanout_list[b.node_index()].push(i);
                }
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
    fn resub_reuses_external_divisor_across_cones() {
        // Cone 1: d = a & b (PO 0)
        // Cone 2: x = (a & c) & (b & c) (PO 1) — shares `d` outside MFFC -> `d & c`!
        let mut aig = Aig::default();
        let a = aig.add_pi(0);
        let b = aig.add_pi(1);
        let c = aig.add_pi(2);
        let d = aig.add_and(a, b);
        let ac = aig.add_and(a, c);
        let bc = aig.add_and(b, c);
        let x = aig.add_and(ac, bc);
        aig.pos.push(d);
        aig.pos.push(x);

        let count_ands = |g: &Aig| {
            g.nodes()
                .iter()
                .filter(|n| matches!(n, AigNode::And(..)))
                .count()
        };
        let before = count_ands(&aig);
        let tt0 = aig.truth_table(aig.pos[0], &[a, b, c]);
        let tt1 = aig.truth_table(aig.pos[1], &[a, b, c]);
        aig.resub(true);
        let after = count_ands(&aig);
        assert!(
            after < before,
            "expected resub to shrink {before} -> {after}"
        );
        let pis: Vec<AigLit> = (0..3)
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
        assert_eq!(aig.truth_table(aig.pos[0], &pis), tt0);
        assert_eq!(aig.truth_table(aig.pos[1], &pis), tt1);
    }
}
