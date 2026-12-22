//! Dense And-Inverter Graph (AIG), synthesis passes, and the formal
//! equivalence oracle result.

use rustc_hash::FxHashMap;
use thiserror::Error;

mod cnf;
mod cone;
mod dff_factor;
mod dff_opt;
mod equiv;
mod fraig;
pub mod generic;
mod lut_opt;
mod mapper;
mod mffc;
mod netlist_query;
mod npn4_lib;
mod refactor;
mod register_map;
mod resub;
mod rewrite;
mod sat;
mod scorr;
pub mod tech;
mod truth_table;

/// Deterministic `splitmix64` PRNG for repeatable 64-bit simulation patterns.
#[inline]
pub(crate) fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

pub use cone::{Gate, INPUTS as LUT_INPUTS, parse_lut, parse_lut_partial};
pub use dff_factor::{factor_dff_controls, factor_dff_controls_with_protected};
pub use dff_opt::{
    optimize_dffs_with_protected, simplify_dff_d_dont_cares,
    simplify_dff_d_dont_cares_with_protected,
};
pub use equiv::ConeEquivOracle;
pub use lut_opt::{
    Mfs2Outcome, optimize_mfs2, optimize_mfs2_with_protected, pack_luts, pack_luts_with_protected,
};
pub use mapper::AigLutMapper;
pub use mapper::is_keep_attr;
pub use netlist_query::ProtectedCells;
pub use register_map::RegisterMap;
pub use scorr::scorr_dffs_with_protected;
pub use tech::{
    CombCellSpec, DffControlFactoring, DffPowerUp, FfDRouting, FlopSchema, HardMuxes, LutSpec,
    TechLibrary, WideMux,
};

#[cfg(test)]
mod tests;

/// Compact AIG literal: `(node_id << 1) | inverted_bit`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct AigLit(pub u32);

impl AigLit {
    pub const FALSE: Self = Self(0);
    pub const TRUE: Self = Self(1);

    pub const fn inv(self) -> Self {
        Self(self.0 ^ 1)
    }

    pub const fn node_index(self) -> usize {
        (self.0 >> 1) as usize
    }

    pub const fn is_inverted(self) -> bool {
        (self.0 & 1) != 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AigNode {
    Const0,
    Pi(u32),
    And(AigLit, AigLit),
}

/// Dense And-Inverter Graph for fast logic optimization and K-LUT mapping.
#[derive(Debug, Clone)]
pub struct Aig {
    nodes: Vec<AigNode>,
    pub pos: Vec<AigLit>,
    // Used only for lookups. Node numbering follows insertion order.
    strash: FxHashMap<(AigLit, AigLit), u32>,
    pis: FxHashMap<u32, AigLit>,
}

impl Default for Aig {
    fn default() -> Self {
        Self {
            nodes: vec![AigNode::Const0],
            pos: Vec::new(),
            strash: FxHashMap::default(),
            pis: FxHashMap::default(),
        }
    }
}

impl Aig {
    pub fn nodes(&self) -> &[AigNode] {
        &self.nodes
    }

    pub fn add_pi(&mut self, idx: u32) -> AigLit {
        if let Some(&lit) = self.pis.get(&idx) {
            return lit;
        }
        let lit = AigLit((self.nodes.len() as u32) << 1);
        self.nodes.push(AigNode::Pi(idx));
        self.pis.insert(idx, lit);
        lit
    }

    pub fn add_and(&mut self, mut a: AigLit, mut b: AigLit) -> AigLit {
        'fold: loop {
            if a == AigLit::FALSE || b == AigLit::FALSE || a == b.inv() {
                return AigLit::FALSE;
            }
            if a == AigLit::TRUE {
                return b;
            }
            if b == AigLit::TRUE || a == b {
                return a;
            }
            for (term, other) in [(a, b), (b, a)] {
                if let AigNode::And(l, r) = self.nodes[term.node_index()] {
                    for (child, sibling) in [(l, r), (r, l)] {
                        if child == other.inv() {
                            return if term.is_inverted() {
                                other
                            } else {
                                AigLit::FALSE
                            };
                        }
                        if child == other {
                            if !term.is_inverted() {
                                return term;
                            }
                            // other & !(other & sibling) == other & !sibling
                            (a, b) = (other, sibling.inv());
                            continue 'fold;
                        }
                    }
                }
            }
            break;
        }
        let (mut l, mut r) = if a <= b { (a, b) } else { (b, a) };
        // Brummayer-Biere 2-level AIG rewriting (O(1) local algebraic rules).
        // 1. Contradiction / idempotency / substitution against direct AND children.
        for _ in 0..2 {
            if !r.is_inverted()
                && let AigNode::And(c, d) = self.nodes[r.node_index()]
            {
                if l == c || l == d {
                    return r;
                }
                if l == c.inv() || l == d.inv() {
                    return AigLit::FALSE;
                }
            }
            if r.is_inverted()
                && let AigNode::And(c, d) = self.nodes[r.node_index()]
            {
                if l == c {
                    return self.add_and(l, d.inv());
                }
                if l == d {
                    return self.add_and(l, c.inv());
                }
                if l == c.inv() || l == d.inv() {
                    return l;
                }
            }
            std::mem::swap(&mut l, &mut r);
        }
        // 2. Resolution: `!(a & b) & !(!a & b) == !b`.
        if l.is_inverted()
            && r.is_inverted()
            && let (AigNode::And(a1, b1), AigNode::And(a2, b2)) =
                (self.nodes[l.node_index()], self.nodes[r.node_index()])
        {
            if a1 == a2.inv() && b1 == b2 {
                return b1.inv();
            }
            if a1 == b2.inv() && b1 == a2 {
                return b1.inv();
            }
            if b1 == a2.inv() && a1 == b2 {
                return a1.inv();
            }
            if b1 == b2.inv() && a1 == a2 {
                return a1.inv();
            }
        }
        if l > r {
            std::mem::swap(&mut l, &mut r);
        }
        if let Some(&id) = self.strash.get(&(l, r)) {
            return AigLit(id << 1);
        }
        let id = self.nodes.len() as u32;
        self.nodes.push(AigNode::And(l, r));
        self.strash.insert((l, r), id);
        AigLit(id << 1)
    }

    /// `s ? t : f`.
    pub(crate) fn add_mux(&mut self, s: AigLit, t: AigLit, f: AigLit) -> AigLit {
        let a = self.add_and(s, t);
        let b = self.add_and(s.inv(), f);
        self.add_and(a.inv(), b.inv()).inv()
    }

    /// Shannon decomposition, with `inputs[0]` the least-significant index
    /// bit of `table`. Constant cofactors and equal branches collapse early.
    pub fn add_lut(&mut self, inputs: &[AigLit], table: u64) -> AigLit {
        assert!(inputs.len() <= 6);
        let mask = truth_mask(inputs.len());
        let table = table & mask;
        if table == 0 || table == mask {
            return if table == 0 {
                AigLit::FALSE
            } else {
                AigLit::TRUE
            };
        }
        let (&select, rest) = inputs.split_last().unwrap();
        let lo_table = table & truth_mask(rest.len());
        let hi_table = table >> (1 << rest.len());
        if select == AigLit::FALSE || hi_table == lo_table {
            return self.add_lut(rest, lo_table);
        }
        if select == AigLit::TRUE {
            return self.add_lut(rest, hi_table);
        }
        let lo = self.add_lut(rest, lo_table);
        let hi = self.add_lut(rest, hi_table);
        if lo == hi {
            return lo;
        }
        let left = self.add_and(select.inv(), lo);
        let right = self.add_and(select, hi);
        self.add_and(left.inv(), right.inv()).inv()
    }

    /// Evaluate an output over up to six ordered cut leaves. A leaf may be
    /// any positive AIG node, and is treated as an independent input. Returns
    /// `None` if a reachable PI is not covered by the leaves.
    pub fn truth_table(&self, output: AigLit, leaves: &[AigLit]) -> Option<u64> {
        const VAR_MASKS: [u64; 6] = [
            0xaaaa_aaaa_aaaa_aaaa,
            0xcccc_cccc_cccc_cccc,
            0xf0f0_f0f0_f0f0_f0f0,
            0xff00_ff00_ff00_ff00,
            0xffff_0000_ffff_0000,
            0xffff_ffff_0000_0000,
        ];
        if leaves.len() > 6 || output.node_index() >= self.nodes.len() {
            return None;
        }
        let mask = truth_mask(leaves.len());
        let mut values = FxHashMap::from_iter([(0, 0u64)]);
        for (i, leaf) in leaves.iter().enumerate() {
            if leaf.is_inverted()
                || leaf.node_index() >= self.nodes.len()
                || leaf.node_index() == 0
                || values
                    .insert(leaf.node_index(), VAR_MASKS[i] & mask)
                    .is_some()
            {
                return None;
            }
        }
        let mut stack = vec![(output.node_index(), false)];
        while let Some((node, ready)) = stack.pop() {
            if values.contains_key(&node) {
                continue;
            }
            let AigNode::And(a, b) = self.nodes[node] else {
                return None;
            };
            if ready {
                let read = |lit: AigLit| {
                    values[&lit.node_index()] ^ if lit.is_inverted() { mask } else { 0 }
                };
                values.insert(node, read(a) & read(b));
            } else {
                stack.extend([
                    (node, true),
                    (a.node_index(), false),
                    (b.node_index(), false),
                ]);
            }
        }
        Some(values[&output.node_index()] ^ if output.is_inverted() { mask } else { 0 })
    }

    /// Nodes reachable from `pos`, and per-node fanout counted over reachable
    /// ANDs plus POs only, so dead intermediates (e.g. left by `balance()`)
    /// never inflate it.
    pub(crate) fn reachable_fanout(&self) -> (Vec<bool>, Vec<u32>) {
        let n = self.nodes.len();
        let mut reachable = vec![false; n];
        let mut stack: Vec<usize> = self.pos.iter().map(|po| po.node_index()).collect();
        while let Some(u) = stack.pop() {
            if !std::mem::replace(&mut reachable[u], true)
                && let AigNode::And(a, b) = self.nodes[u]
            {
                stack.push(a.node_index());
                stack.push(b.node_index());
            }
        }
        let mut fanout = vec![0u32; n];
        for (idx, node) in self.nodes.iter().enumerate().skip(1) {
            if reachable[idx]
                && let AigNode::And(a, b) = *node
            {
                fanout[a.node_index()] += 1;
                fanout[b.node_index()] += 1;
            }
        }
        for &po in &self.pos {
            fanout[po.node_index()] += 1;
        }
        (reachable, fanout)
    }

    /// Compact to nodes reachable from `pos` in topological order. Old literals
    /// must be translated through the returned (positive node) map, then have
    /// their phase reapplied.
    pub fn sweep(&mut self) -> Vec<Option<AigLit>> {
        let n = self.nodes.len();
        let mut remap: Vec<Option<AigLit>> = vec![None; n];
        remap[0] = Some(AigLit::FALSE);
        let mut compact = Self::default();
        let mut stack: Vec<(usize, bool)> = Vec::new();
        for &po in &self.pos {
            let idx = po.node_index();
            if remap[idx].is_none() {
                stack.push((idx, false));
            }
        }
        while let Some((i, ready)) = stack.pop() {
            if remap[i].is_some() {
                continue;
            }
            match self.nodes[i] {
                AigNode::Const0 => {
                    remap[i] = Some(AigLit::FALSE);
                }
                AigNode::Pi(pi) => {
                    remap[i] = Some(compact.add_pi(pi));
                }
                AigNode::And(a, b) => {
                    if ready {
                        remap[i] =
                            Some(compact.add_and(translate(&remap, a), translate(&remap, b)));
                    } else {
                        stack.push((i, true));
                        if remap[b.node_index()].is_none() {
                            stack.push((b.node_index(), false));
                        }
                        if remap[a.node_index()].is_none() {
                            stack.push((a.node_index(), false));
                        }
                    }
                }
            }
        }
        compact.pos = self.pos.iter().map(|&lit| translate(&remap, lit)).collect();
        *self = compact;
        remap
    }

    /// Recognize `!(a & b) & !(!a & !b)` as XOR of signed literals.
    /// Both products must be private so rebalancing won't duplicate them.
    fn xor_inputs(&self, idx: usize, fanout: &[u32]) -> Option<(AigLit, AigLit)> {
        let AigNode::And(l, r) = self.nodes[idx] else {
            return None;
        };
        if !l.is_inverted()
            || !r.is_inverted()
            || fanout[l.node_index()] != 1
            || fanout[r.node_index()] != 1
        {
            return None;
        }
        let (AigNode::And(a, b), AigNode::And(c, d)) =
            (self.nodes[l.node_index()], self.nodes[r.node_index()])
        else {
            return None;
        };
        ((a == c.inv() && b == d.inv()) || (a == d.inv() && b == c.inv())).then_some((a, b))
    }

    /// Associative AND/XOR balancing: flattens maximal
    /// non-inverted single-fanout AND supergates and rebuilds them as minimum-depth
    /// binary trees, cutting logic depth on wide reductions and comparisons without
    /// duplicating shared fanout cones.
    pub fn balance(&mut self) -> Vec<Option<AigLit>> {
        self.balance_for_cuts(true)
    }

    fn balance_for_cuts(&mut self, balance_xor: bool) -> Vec<Option<AigLit>> {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;

        let n = self.nodes.len();
        let mut fanout = vec![0u32; n];
        for node in self.nodes.iter().skip(1) {
            if let AigNode::And(a, b) = *node {
                fanout[a.node_index()] += 1;
                fanout[b.node_index()] += 1;
            }
        }
        for &po in &self.pos {
            fanout[po.node_index()] += 1;
        }

        // Each private XOR operand feeds both product terms. Mark interior
        // nodes once so a long chain isn't flattened at every prefix.
        let mut interior = vec![false; n];
        if balance_xor {
            for i in 1..n {
                if let Some((a, b)) = self.xor_inputs(i, &fanout) {
                    for x in [a, b] {
                        if fanout[x.node_index()] == 2
                            && self.xor_inputs(x.node_index(), &fanout).is_some()
                        {
                            interior[x.node_index()] = true;
                        }
                    }
                }
            }
        }
        let mut balanced = Self::default();
        let mut remap: Vec<Option<AigLit>> = vec![None; n];
        remap[0] = Some(AigLit::FALSE);
        let mut levels: Vec<u32> = vec![0]; // indexed by node index in `balanced`

        let level_of = |lit: AigLit, levels: &[u32]| -> u32 { levels[lit.node_index()] };

        for i in 1..n {
            match self.nodes[i] {
                AigNode::Const0 => {}
                AigNode::Pi(pi) => {
                    let lit = balanced.add_pi(pi);
                    if levels.len() <= lit.node_index() {
                        levels.resize(lit.node_index() + 1, 0);
                    }
                    remap[i] = Some(lit);
                }
                AigNode::And(a, b) => {
                    if balance_xor
                        && !interior[i]
                        && let Some((l, r)) = self.xor_inputs(i, &fanout)
                        && (interior[l.node_index()] || interior[r.node_index()])
                    {
                        let mut stack = vec![l, r];
                        let mut heap = BinaryHeap::new();
                        let mut inverted = false;
                        while let Some(x) = stack.pop() {
                            let idx = x.node_index();
                            if interior[idx]
                                && let Some((p, q)) = self.xor_inputs(idx, &fanout)
                            {
                                inverted ^= x.is_inverted();
                                stack.extend([p, q]);
                            } else {
                                let leaf = translate(&remap, x);
                                heap.push(Reverse((level_of(leaf, &levels), leaf)));
                            }
                        }
                        while heap.len() > 1 {
                            let Reverse((_, x)) = heap.pop().unwrap();
                            let Reverse((_, y)) = heap.pop().unwrap();
                            let merged = balanced.add_lut(&[x, y], 0b0110);
                            for node in &balanced.nodes[levels.len()..] {
                                let AigNode::And(p, q) = *node else {
                                    unreachable!()
                                };
                                levels.push(1 + level_of(p, &levels).max(level_of(q, &levels)));
                            }
                            heap.push(Reverse((level_of(merged, &levels), merged)));
                        }
                        let Reverse((_, out)) = heap.pop().unwrap();
                        remap[i] = Some(if inverted { out.inv() } else { out });
                        continue;
                    }
                    // Collect associative non-inverted AND supergate leaves.
                    let mut raw_leaves: Vec<AigLit> = Vec::with_capacity(8);
                    let mut stack = vec![a, b];
                    while let Some(cur) = stack.pop() {
                        let ci = cur.node_index();
                        if !cur.is_inverted()
                            && fanout[ci] == 1
                            && let AigNode::And(l, r) = self.nodes[ci]
                        {
                            stack.push(l);
                            stack.push(r);
                        } else {
                            raw_leaves.push(cur);
                        }
                    }

                    // Translate leaves into `balanced`, deduplicating and checking constants.
                    let mut leaves: Vec<AigLit> = Vec::with_capacity(raw_leaves.len());
                    let mut zero = false;
                    for raw in raw_leaves {
                        let lit = translate(&remap, raw);
                        if lit == AigLit::FALSE {
                            zero = true;
                            break;
                        }
                        if lit == AigLit::TRUE {
                            continue;
                        }
                        if leaves.contains(&lit.inv()) {
                            zero = true;
                            break;
                        }
                        if !leaves.contains(&lit) {
                            leaves.push(lit);
                        }
                    }

                    let out_lit = if zero {
                        AigLit::FALSE
                    } else if leaves.is_empty() {
                        AigLit::TRUE
                    } else if leaves.len() == 1 {
                        leaves[0]
                    } else {
                        let mut heap: BinaryHeap<(Reverse<u32>, Reverse<AigLit>)> = leaves
                            .into_iter()
                            .map(|lit| (Reverse(level_of(lit, &levels)), Reverse(lit)))
                            .collect();
                        while heap.len() > 1 {
                            let (Reverse(lv1), Reverse(l1)) = heap.pop().unwrap();
                            let (Reverse(lv2), Reverse(l2)) = heap.pop().unwrap();
                            let merged = balanced.add_and(l1, l2);
                            let idx = merged.node_index();
                            if levels.len() <= idx {
                                levels.resize(idx + 1, lv1.max(lv2) + 1);
                            }
                            heap.push((Reverse(levels[idx]), Reverse(merged)));
                        }
                        heap.pop().unwrap().1.0
                    };
                    remap[i] = Some(out_lit);
                }
            }
        }
        balanced.pos = self.pos.iter().map(|&lit| translate(&remap, lit)).collect();
        *self = balanced;
        remap
    }
}

fn translate(remap: &[Option<AigLit>], lit: AigLit) -> AigLit {
    AigLit(remap[lit.node_index()].unwrap().0 ^ (lit.0 & 1))
}

use siloom_ir::param::lut_mask as truth_mask;

#[derive(Debug, Error)]
pub enum SynthError {
    #[error("synthesis pass failed: {0}")]
    Failed(String),
}

/// Explicit formal verification outcome—timeouts and unsupported constructs
/// must return `NotVerified`, never silently pass.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EquivalenceResult {
    Verified,
    Counterexample(String),
    NotVerified(String),
}
