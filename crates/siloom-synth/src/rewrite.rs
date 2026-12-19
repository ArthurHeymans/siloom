//! Bounded 4-leaf DAG-aware Boolean AIG rewriting (Mishchenko/ABC `rewrite` style).
//!
//! Uses a lazily-initialized 4-variable NPN canonicalization table (222 classes)
//! and precomputed minimal AIG subgraphs (up to 4 AND gates) to replace 4-feasible
//! cuts whose MFFC has strictly more AND gates than the net new/revived gates
//! required by an equivalent subgraph (accounting for live `strash` sharing).

use std::sync::OnceLock;

use rustc_hash::FxHashSet;

use crate::{Aig, AigLit, AigNode};

const MAX_REWRITE_CUTS: usize = 16;
#[cfg(test)]
use crate::truth_table::VAR_TT_4 as VAR_TTS;

pub(crate) const PERMS: [[u8; 4]; 24] = [
    [0, 1, 2, 3],
    [0, 1, 3, 2],
    [0, 2, 1, 3],
    [0, 2, 3, 1],
    [0, 3, 1, 2],
    [0, 3, 2, 1],
    [1, 0, 2, 3],
    [1, 0, 3, 2],
    [1, 2, 0, 3],
    [1, 2, 3, 0],
    [1, 3, 0, 2],
    [1, 3, 2, 0],
    [2, 0, 1, 3],
    [2, 0, 3, 1],
    [2, 1, 0, 3],
    [2, 1, 3, 0],
    [2, 3, 0, 1],
    [2, 3, 1, 0],
    [3, 0, 1, 2],
    [3, 0, 2, 1],
    [3, 1, 0, 2],
    [3, 1, 2, 0],
    [3, 2, 0, 1],
    [3, 2, 1, 0],
];

/// Mapping from a 4-variable truth table `tt` to its canonical NPN class.
/// Evaluating the class's canonical subgraph on `y_j = x_{perm[j]} ^ in_neg_j`
/// and XORing the output with `out_neg` reproduces `tt`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct NpnEntry {
    pub(crate) class: u8,
    pub(crate) perm: u8,
    pub(crate) in_neg: u8,
    pub(crate) out_neg: u8,
}

/// Compact 4-input AIG subgraph.
/// Node indices: `0` = Const0, `1..=4` = inputs `y0..y3`, `5..` = internal AND gates.
/// Literals are `(node_idx << 1) | inv`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub(crate) struct Subgraph {
    pub(crate) gates: Vec<(u8, u8)>,
    pub(crate) out: u8,
}

pub(crate) struct RewriteLib {
    pub(crate) npn: Vec<NpnEntry>,
    #[cfg(test)]
    canon_tts: Vec<u16>,
    pub(crate) subgraphs: Vec<Vec<Subgraph>>,
}

static REWRITE_LIB: OnceLock<RewriteLib> = OnceLock::new();

pub(crate) fn rewrite_lib() -> &'static RewriteLib {
    REWRITE_LIB.get_or_init(build_rewrite_lib)
}

fn eval_transform(canon_tt: u16, perm: [u8; 4], in_neg: u8, out_neg: u8) -> u16 {
    let mut out = 0u16;
    for m in 0..16u16 {
        let mut ym = 0u16;
        for (j, &p) in perm.iter().enumerate() {
            let bit = ((m >> p) & 1) ^ (u16::from(in_neg >> j) & 1);
            ym |= bit << j;
        }
        let val = ((canon_tt >> ym) & 1) ^ u16::from(out_neg);
        out |= val << m;
    }
    out
}

#[cfg(test)]
fn eval_subgraph(sg: &Subgraph) -> u16 {
    let mut vals = [0u16; 24];
    vals[0] = 0x0000;
    vals[1] = VAR_TTS[0];
    vals[2] = VAR_TTS[1];
    vals[3] = VAR_TTS[2];
    vals[4] = VAR_TTS[3];
    for (idx, &(a, b)) in sg.gates.iter().enumerate() {
        let va = vals[(a >> 1) as usize] ^ if (a & 1) != 0 { 0xFFFF } else { 0 };
        let vb = vals[(b >> 1) as usize] ^ if (b & 1) != 0 { 0xFFFF } else { 0 };
        vals[5 + idx] = va & vb;
    }
    vals[(sg.out >> 1) as usize] ^ if (sg.out & 1) != 0 { 0xFFFF } else { 0 }
}

fn build_rewrite_lib() -> RewriteLib {
    // 1. Build 65,536-entry NPN-4 canonicalizer (222 classes).
    let mut npn = vec![
        NpnEntry {
            class: u8::MAX,
            perm: 0,
            in_neg: 0,
            out_neg: 0,
        };
        65_536
    ];
    let mut canon_tts = Vec::with_capacity(222);
    for canon_tt in 0..=u16::MAX {
        if npn[canon_tt as usize].class != u8::MAX {
            continue;
        }
        let class = canon_tts.len() as u8;
        canon_tts.push(canon_tt);
        for (p_idx, &perm) in PERMS.iter().enumerate() {
            for in_neg in 0..16u8 {
                for out_neg in 0..2u8 {
                    let tt = eval_transform(canon_tt, perm, in_neg, out_neg);
                    let slot = &mut npn[tt as usize];
                    if slot.class == u8::MAX {
                        *slot = NpnEntry {
                            class,
                            perm: p_idx as u8,
                            in_neg,
                            out_neg,
                        };
                    }
                }
            }
        }
    }

    // 2. Load precomputed minimal AIG subgraphs for all 222 NPN-4 classes.
    use crate::npn4_lib::{NPN4_CLASS_RANGES, NPN4_GATES, NPN4_SUBGRAPHS};
    let mut subgraphs: Vec<Vec<Subgraph>> = Vec::with_capacity(canon_tts.len());
    for &(start, end) in &NPN4_CLASS_RANGES {
        let mut cls = Vec::with_capacity((end - start) as usize);
        for &(gate_off, gate_len, out) in &NPN4_SUBGRAPHS[start as usize..end as usize] {
            let off = gate_off as usize;
            let len = gate_len as usize;
            cls.push(Subgraph {
                gates: NPN4_GATES[off..off + len].to_vec(),
                out,
            });
        }
        subgraphs.push(cls);
    }

    RewriteLib {
        npn,
        #[cfg(test)]
        canon_tts,
        subgraphs,
    }
}

pub(crate) fn tile_truth_table(tt: u16, arity: usize) -> u16 {
    match arity {
        0 => {
            if (tt & 1) != 0 {
                0xFFFF
            } else {
                0x0000
            }
        }
        1 => {
            let v = tt & 0x3;
            v | (v << 2) | (v << 4) | (v << 6) | (v << 8) | (v << 10) | (v << 12) | (v << 14)
        }
        2 => {
            let v = tt & 0xF;
            v | (v << 4) | (v << 8) | (v << 12)
        }
        3 => {
            let v = tt & 0xFF;
            v | (v << 8)
        }
        _ => tt,
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct Cut4 {
    len: u8,
    leaves: [u32; 4],
    table: u16,
}

impl Cut4 {
    #[inline]
    fn empty(table: u16) -> Self {
        Self {
            len: 0,
            leaves: [0; 4],
            table: table & 1,
        }
    }

    #[inline]
    fn unit(node: usize) -> Self {
        Self {
            len: 1,
            leaves: [node as u32, 0, 0, 0],
            table: 0b10,
        }
    }

    #[inline]
    fn as_slice(&self) -> &[u32] {
        &self.leaves[..self.len as usize]
    }

    #[inline]
    fn is_subset_of(&self, other: &Self) -> bool {
        if self.len > other.len {
            return false;
        }
        let sa = self.as_slice();
        let sb = other.as_slice();
        let (mut ia, mut ib) = (0usize, 0usize);
        while ia < sa.len() && ib < sb.len() {
            if sa[ia] == sb[ib] {
                ia += 1;
                ib += 1;
            } else if sa[ia] > sb[ib] {
                ib += 1;
            } else {
                return false;
            }
        }
        ia == sa.len()
    }
}

#[inline]
fn merge_cut4(a: Cut4, inv_a: bool, b: Cut4, inv_b: bool) -> Option<Cut4> {
    let sa = a.as_slice();
    let sb = b.as_slice();
    let (mut ia, mut ib) = (0usize, 0usize);
    let mut leaves = [0u32; 4];
    let mut pos_a = [0u8; 4];
    let mut pos_b = [0u8; 4];
    let mut len = 0usize;
    while ia < sa.len() || ib < sb.len() {
        if len == 4 {
            return None;
        }
        let next = if ia < sa.len() && ib < sb.len() {
            if sa[ia] == sb[ib] {
                pos_a[ia] = len as u8;
                pos_b[ib] = len as u8;
                let v = sa[ia];
                ia += 1;
                ib += 1;
                v
            } else if sa[ia] < sb[ib] {
                pos_a[ia] = len as u8;
                let v = sa[ia];
                ia += 1;
                v
            } else {
                pos_b[ib] = len as u8;
                let v = sb[ib];
                ib += 1;
                v
            }
        } else if ia < sa.len() {
            pos_a[ia] = len as u8;
            let v = sa[ia];
            ia += 1;
            v
        } else {
            pos_b[ib] = len as u8;
            let v = sb[ib];
            ib += 1;
            v
        };
        leaves[len] = next;
        len += 1;
    }
    let ka = sa.len();
    let kb = sb.len();
    let inv_a_bit = u16::from(inv_a);
    let inv_b_bit = u16::from(inv_b);
    let mut table = 0u16;
    for m in 0..(1usize << len) {
        let mut ma = 0usize;
        for (j, &p) in pos_a[..ka].iter().enumerate() {
            ma |= ((m >> p) & 1) << j;
        }
        let mut mb = 0usize;
        for (j, &p) in pos_b[..kb].iter().enumerate() {
            mb |= ((m >> p) & 1) << j;
        }
        let va = ((a.table >> ma) & 1) ^ inv_a_bit;
        let vb = ((b.table >> mb) & 1) ^ inv_b_bit;
        table |= (va & vb) << m;
    }
    // Inline redundant-support reduction so collapsed constants/wires/subcuts surface immediately.
    for bit in (0..len).rev() {
        let stride = 1usize << bit;
        let mut compact = 0u16;
        let mut redundant = true;
        for i in 0..(1usize << (len - 1)) {
            let low = (i & (stride - 1)) | ((i & !(stride - 1)) << 1);
            let v = (table >> low) & 1;
            if ((table >> (low | stride)) & 1) != v {
                redundant = false;
                break;
            }
            compact |= v << i;
        }
        if redundant {
            for k in bit..(len - 1) {
                leaves[k] = leaves[k + 1];
            }
            len -= 1;
            leaves[len] = 0;
            table = compact;
        }
    }
    Some(Cut4 {
        len: len as u8,
        leaves,
        table,
    })
}

fn compute_node_cuts(node_id: usize, a: AigLit, b: AigLit, cuts: &[Vec<Cut4>]) -> Vec<Cut4> {
    let ia = a.node_index();
    let ib = b.node_index();
    let inv_a = a.is_inverted();
    let inv_b = b.is_inverted();
    let mut merged: Vec<Cut4> = Vec::with_capacity(cuts[ia].len() * cuts[ib].len());
    for &ca in &cuts[ia] {
        for &cb in &cuts[ib] {
            if let Some(c) = merge_cut4(ca, inv_a, cb, inv_b) {
                merged.push(c);
            }
        }
    }
    // Sort ascending for dominance pruning so smaller cuts eliminate redundant supersets,
    // then prioritize larger (4-leaf) cuts when truncating to `MAX_REWRITE_CUTS` while
    // always keeping trivial `len <= 1` constant/wire collapses.
    merged.sort_unstable_by_key(|c| (c.len, c.leaves, c.table));
    merged.dedup_by(|x, y| x.len == y.len && x.leaves == y.leaves && x.table == y.table);
    let mut undominated: Vec<Cut4> = Vec::with_capacity(merged.len());
    for c in merged {
        if !undominated.iter().any(|u| u.is_subset_of(&c)) {
            undominated.push(c);
        }
    }
    undominated.sort_unstable_by_key(|c| (c.len > 1, std::cmp::Reverse(c.len), c.leaves));
    undominated.truncate(MAX_REWRITE_CUTS);
    undominated.push(Cut4::unit(node_id));
    undominated
}

pub(crate) fn resolve_lit(remap: &[AigLit], mut lit: AigLit) -> AigLit {
    let mut inv = 0u32;
    loop {
        inv ^= lit.0 & 1;
        let idx = lit.node_index();
        let next = remap[idx];
        if next.node_index() == idx {
            return AigLit(next.0 ^ inv);
        }
        lit = next;
    }
}

/// Compute `(levels, req_levels)` for all live nodes in an AIG.
/// Each PO's required level equals its current arrival level so no PO's depth
/// increases, while off-critical fanins receive slack for area-saving rewrites.
pub(crate) fn compute_req_levels(
    nodes: &[AigNode],
    pos: &[AigLit],
    reachable: &[bool],
) -> Vec<u32> {
    let n = nodes.len();
    let mut levels = vec![0u32; n];
    for (i, node) in nodes.iter().enumerate().skip(1) {
        if reachable[i]
            && let AigNode::And(a, b) = *node
        {
            levels[i] = levels[a.node_index()].max(levels[b.node_index()]) + 1;
        }
    }
    let mut req = vec![u32::MAX; n];
    for &po in pos {
        let idx = po.node_index();
        req[idx] = req[idx].min(levels[idx]);
    }
    for i in (1..n).rev() {
        if reachable[i]
            && req[i] != u32::MAX
            && let AigNode::And(a, b) = nodes[i]
        {
            let child_req = req[i].saturating_sub(1);
            let ai = a.node_index();
            let bi = b.node_index();
            req[ai] = req[ai].min(child_req);
            req[bi] = req[bi].min(child_req);
        }
    }
    req
}

const MAX_MFFC_WALK: usize = 32;

pub(crate) fn deref_iter(nodes: &[AigNode], fanout: &mut [u32], root: AigLit) {
    let mut stack = vec![root.node_index()];
    while let Some(idx) = stack.pop() {
        if idx == 0 {
            continue;
        }
        debug_assert!(fanout[idx] > 0);
        fanout[idx] -= 1;
        if fanout[idx] == 0
            && let AigNode::And(a, b) = nodes[idx]
        {
            stack.push(a.node_index());
            stack.push(b.node_index());
        }
    }
}

pub(crate) fn ref_iter(nodes: &[AigNode], fanout: &mut [u32], root: AigLit) {
    let mut stack = vec![root.node_index()];
    while let Some(idx) = stack.pop() {
        if idx == 0 {
            continue;
        }
        fanout[idx] += 1;
        if fanout[idx] == 1
            && let AigNode::And(a, b) = nodes[idx]
        {
            stack.push(a.node_index());
            stack.push(b.node_index());
        }
    }
}

/// Temporarily dereference the MFFC of node `i` strictly inside `cut` (stopping
/// at cut leaves and bounding work at `MAX_MFFC_WALK`), recording decremented
/// node indices in `undo` for O(k) restoration.
fn deref_cut_mffc(
    nodes: &[AigNode],
    fanout: &mut [u32],
    a: AigLit,
    b: AigLit,
    cut: &[usize],
    undo: &mut Vec<usize>,
) -> usize {
    undo.clear();
    let mut removed = 1usize;
    let mut stack = vec![a.node_index(), b.node_index()];
    while let Some(idx) = stack.pop() {
        if idx == 0 {
            continue;
        }
        debug_assert!(fanout[idx] > 0);
        fanout[idx] -= 1;
        undo.push(idx);
        if fanout[idx] == 0
            && !cut.contains(&idx)
            && removed < MAX_MFFC_WALK
            && let AigNode::And(l, r) = nodes[idx]
        {
            removed += 1;
            stack.push(l.node_index());
            stack.push(r.node_index());
        }
    }
    removed
}

fn undo_cut_mffc(fanout: &mut [u32], undo: &mut Vec<usize>) {
    for idx in undo.drain(..) {
        fanout[idx] += 1;
    }
}

/// Dry-run a candidate subgraph against live `strash` + `fanout` (with the cut's
/// internal MFFC temporarily dereferenced) to compute `(added, out_level)`:
/// the exact number of new or revived AND gates it would add relative to `cut`
/// and the resulting AIG depth of its output.
fn dry_run_added(
    aig: &Aig,
    fanout: &[u32],
    levels: &[u32],
    sg: &Subgraph,
    e: NpnEntry,
    cut_lits: &[AigLit],
    cut: &[usize],
) -> (usize, u32) {
    let perm = PERMS[e.perm as usize];
    let mut vals: [Option<AigLit>; 24] = [None; 24];
    let mut val_lvls: [u32; 24] = [0; 24];
    vals[0] = Some(AigLit::FALSE);
    for j in 0..4 {
        let leaf_idx = perm[j] as usize;
        let base = cut_lits.get(leaf_idx).copied().unwrap_or(AigLit::FALSE);
        let lit = if ((e.in_neg >> j) & 1) != 0 {
            base.inv()
        } else {
            base
        };
        vals[1 + j] = Some(lit);
        val_lvls[1 + j] = levels[base.node_index()];
    }

    let mut added = 0usize;
    let mut revived: FxHashSet<usize> = FxHashSet::default();
    let count_revive = |start: usize, revived: &mut FxHashSet<usize>| -> usize {
        if start == 0 || cut.contains(&start) || fanout[start] > 0 || !revived.insert(start) {
            return 0;
        }
        let mut cnt = 0usize;
        let mut stack = vec![start];
        while let Some(u) = stack.pop() {
            if let AigNode::And(l, r) = aig.nodes[u] {
                cnt += 1;
                for ch in [l.node_index(), r.node_index()] {
                    if ch != 0 && !cut.contains(&ch) && fanout[ch] == 0 && revived.insert(ch) {
                        stack.push(ch);
                    }
                }
            }
        }
        cnt
    };

    for (idx, &(a, b)) in sg.gates.iter().enumerate() {
        let na = (a >> 1) as usize;
        let nb = (b >> 1) as usize;
        let va = vals[na].map(|l| if (a & 1) != 0 { l.inv() } else { l });
        let vb = vals[nb].map(|l| if (b & 1) != 0 { l.inv() } else { l });
        match (va, vb) {
            (Some(mut la), Some(mut lb)) => {
                if la == AigLit::FALSE || lb == AigLit::FALSE || la == lb.inv() {
                    vals[5 + idx] = Some(AigLit::FALSE);
                    val_lvls[5 + idx] = 0;
                    continue;
                }
                if la == AigLit::TRUE {
                    vals[5 + idx] = Some(lb);
                    val_lvls[5 + idx] = val_lvls[nb];
                    continue;
                }
                if lb == AigLit::TRUE || la == lb {
                    vals[5 + idx] = Some(la);
                    val_lvls[5 + idx] = val_lvls[na];
                    continue;
                }
                if la > lb {
                    std::mem::swap(&mut la, &mut lb);
                }
                if let Some(&id) = aig.strash.get(&(la, lb)) {
                    let uid = id as usize;
                    added += count_revive(uid, &mut revived);
                    vals[5 + idx] = Some(AigLit(id << 1));
                    val_lvls[5 + idx] = levels[uid];
                } else {
                    added += 1;
                    vals[5 + idx] = None;
                    val_lvls[5 + idx] = val_lvls[na].max(val_lvls[nb]) + 1;
                }
            }
            _ => {
                added += 1;
                vals[5 + idx] = None;
                val_lvls[5 + idx] = val_lvls[na].max(val_lvls[nb]) + 1;
            }
        }
    }
    let out_idx = (sg.out >> 1) as usize;
    if let Some(out_lit) = vals[out_idx] {
        added += count_revive(out_lit.node_index(), &mut revived);
    }
    (added, val_lvls[out_idx])
}

/// Structural-hashing AND without peeking below cut leaves, matching `dry_run_added`
/// so newly instantiated subgraphs stay strictly above `cut_lits`.
pub(crate) fn add_and_strash(aig: &mut Aig, mut a: AigLit, mut b: AigLit) -> AigLit {
    if a == AigLit::FALSE || b == AigLit::FALSE || a == b.inv() {
        return AigLit::FALSE;
    }
    if a == AigLit::TRUE {
        return b;
    }
    if b == AigLit::TRUE || a == b {
        return a;
    }
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    if let Some(&id) = aig.strash.get(&(a, b)) {
        return AigLit(id << 1);
    }
    let id = aig.nodes.len() as u32;
    aig.nodes.push(AigNode::And(a, b));
    aig.strash.insert((a, b), id);
    AigLit(id << 1)
}

/// Instantiate a winning subgraph into `aig`, growing `fanout`, `remap`, and `cuts`
/// for any newly created AND nodes. Returns `(out_lit, hit_cut_leaf)`.
#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
fn instantiate_subgraph(
    aig: &mut Aig,
    fanout: &mut Vec<u32>,
    remap: &mut Vec<AigLit>,
    levels: &mut Vec<u32>,
    cuts: &mut Vec<Vec<Cut4>>,
    sg: &Subgraph,
    e: NpnEntry,
    cut_lits: &[AigLit],
    cut: &[usize],
) -> (AigLit, bool) {
    let perm = PERMS[e.perm as usize];
    let mut vals = [AigLit::FALSE; 24];
    vals[0] = AigLit::FALSE;
    for j in 0..4 {
        let leaf_idx = perm[j] as usize;
        let base = cut_lits.get(leaf_idx).copied().unwrap_or(AigLit::FALSE);
        vals[1 + j] = if ((e.in_neg >> j) & 1) != 0 {
            base.inv()
        } else {
            base
        };
    }
    let mut hit_cut_leaf = false;
    for (idx, &(a, b)) in sg.gates.iter().enumerate() {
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
        if lit.node_index() < prev_len && cut.contains(&lit.node_index()) {
            hit_cut_leaf = true;
        }
        for (offset, &node) in aig.nodes[prev_len..].iter().enumerate() {
            let new_id = prev_len + offset;
            fanout.push(0);
            remap.push(AigLit((new_id as u32) << 1));
            if let AigNode::And(ca, cb) = node {
                let lvl = levels[ca.node_index()].max(levels[cb.node_index()]) + 1;
                levels.push(lvl);
                let c = compute_node_cuts(new_id, ca, cb, cuts);
                cuts.push(c);
            } else {
                levels.push(0);
                cuts.push(vec![Cut4::unit(new_id)]);
            }
        }
        vals[5 + idx] = lit;
    }
    let out = vals[(sg.out >> 1) as usize];
    let inv = (sg.out & 1) ^ e.out_neg;
    (if inv != 0 { out.inv() } else { out }, hit_cut_leaf)
}

impl Aig {
    /// Bounded 4-leaf DAG-aware Boolean rewriting (level-preserving, strict gain).
    pub fn rewrite(&mut self) -> Vec<Option<AigLit>> {
        self.rewrite_ex(false, true)
    }

    /// Bounded 4-leaf DAG-aware Boolean rewriting with configurable zero-gain
    /// restructuring (`rwz`) and level preservation (`-l`).
    pub fn rewrite_ex(&mut self, zero_gain: bool, preserve_level: bool) -> Vec<Option<AigLit>> {
        let lib = rewrite_lib();
        let orig_n = self.nodes.len();
        if orig_n <= 1 {
            return (0..orig_n).map(|i| Some(AigLit((i as u32) << 1))).collect();
        }

        let (reachable, mut fanout) = self.reachable_fanout();

        let mut remap: Vec<AigLit> = (0..orig_n).map(|i| AigLit((i as u32) << 1)).collect();
        let req_levels = compute_req_levels(&self.nodes, &self.pos, &reachable);
        let mut levels: Vec<u32> = vec![0; orig_n];
        let mut cuts: Vec<Vec<Cut4>> = vec![Vec::new(); orig_n];
        cuts[0] = vec![Cut4::empty(0)];
        let mut undo: Vec<usize> = Vec::with_capacity(64);

        // Clear and rebuild `strash` incrementally as nodes are visited with their
        // resolved children so lookups only hit already-visited live/valid structures.
        self.strash.clear();

        for i in 1..orig_n {
            if fanout[i] == 0 {
                continue;
            }
            match self.nodes[i] {
                AigNode::Const0 => {}
                AigNode::Pi(_) => {
                    cuts[i] = vec![Cut4::unit(i)];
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

                    // Check trivial collapse or strash hit after resolving children.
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

                    cuts[i] = compute_node_cuts(i, a, b, &cuts);

                    // Immediate constant / single-wire collapse discovered by inline cut TT reduction.
                    let mut trivial_lit: Option<AigLit> = None;
                    for &c in &cuts[i] {
                        if c.len == 0 {
                            trivial_lit = Some(if (c.table & 1) != 0 {
                                AigLit::TRUE
                            } else {
                                AigLit::FALSE
                            });
                            break;
                        }
                        if c.len == 1 && (c.leaves[0] as usize) != i {
                            let lit = AigLit(c.leaves[0] << 1);
                            trivial_lit = Some(if c.table == 0b01 { lit.inv() } else { lit });
                            break;
                        }
                    }
                    if let Some(new_lit) = trivial_lit {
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

                    let max_lvl = req_levels[i].max(old_lvl);
                    // `(gain, out_level, cut_idx, sg_idx, e, raw_tt)`
                    let mut best: Option<(usize, u32, usize, usize, NpnEntry, u16)> = None;
                    for (cut_idx, &cut) in cuts[i].iter().enumerate() {
                        let clen = cut.len as usize;
                        if !(2..=4).contains(&clen) {
                            continue;
                        }
                        let raw_tt = cut.table;
                        let tt16 = tile_truth_table(raw_tt, clen);
                        let e = lib.npn[tt16 as usize];
                        let sgs = &lib.subgraphs[e.class as usize];
                        if sgs.is_empty() {
                            continue;
                        }
                        let mut cut_usize = [0usize; 4];
                        let mut leaf_lits = [AigLit::FALSE; 4];
                        for (k, &l) in cut.as_slice().iter().enumerate() {
                            cut_usize[k] = l as usize;
                            leaf_lits[k] = AigLit(l << 1);
                        }
                        let mffc = deref_cut_mffc(
                            &self.nodes,
                            &mut fanout,
                            a,
                            b,
                            &cut_usize[..clen],
                            &mut undo,
                        );
                        for (sg_idx, sg) in sgs.iter().enumerate() {
                            let (added, out_lvl) = dry_run_added(
                                self,
                                &fanout,
                                &levels,
                                sg,
                                e,
                                &leaf_lits[..clen],
                                &cut_usize[..clen],
                            );
                            if preserve_level && out_lvl > max_lvl {
                                continue;
                            }
                            let ok = added < mffc || (zero_gain && added == mffc);
                            if ok {
                                let gain = mffc - added;
                                if best.is_none_or(|(bg, bl, _, _, _, _)| {
                                    gain > bg || (gain == bg && out_lvl < bl)
                                }) {
                                    best = Some((gain, out_lvl, cut_idx, sg_idx, e, raw_tt));
                                }
                            }
                        }
                        undo_cut_mffc(&mut fanout, &mut undo);
                    }

                    if let Some((_gain, _out_lvl, cut_idx, sg_idx, e, orig_tt)) = best {
                        let cut = cuts[i][cut_idx];
                        let clen = cut.len as usize;
                        let mut cut_usize = [0usize; 4];
                        let mut leaf_lits = [AigLit::FALSE; 4];
                        for (k, &l) in cut.as_slice().iter().enumerate() {
                            cut_usize[k] = l as usize;
                            leaf_lits[k] = AigLit(l << 1);
                        }
                        let sg = &lib.subgraphs[e.class as usize][sg_idx];
                        let (new_lit, hit_cut_leaf) = instantiate_subgraph(
                            self,
                            &mut fanout,
                            &mut remap,
                            &mut levels,
                            &mut cuts,
                            sg,
                            e,
                            &leaf_lits[..clen],
                            &cut_usize[..clen],
                        );
                        // When no gate strashed onto an overlapping cut leaf, `new_lit`
                        // must match `orig_tt` even treating cut leaves as independent.
                        if !hit_cut_leaf {
                            debug_assert_eq!(
                                self.truth_table(new_lit, &leaf_lits[..clen]),
                                Some(u64::from(orig_tt))
                            );
                        }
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

                    // No rewrite applied: register `i` in strash.
                    self.strash.insert((a, b), i as u32);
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
    fn npn_table_has_222_classes_and_exact_roundtrip() {
        let lib = rewrite_lib();
        assert_eq!(lib.canon_tts.len(), 222);
        for tt in 0..=u16::MAX {
            let e = lib.npn[tt as usize];
            let recon = eval_transform(
                lib.canon_tts[e.class as usize],
                PERMS[e.perm as usize],
                e.in_neg,
                e.out_neg,
            );
            assert_eq!(recon, tt, "NPN mismatch at tt=0x{tt:04x}");
        }
        let covered = lib.subgraphs.iter().filter(|v| !v.is_empty()).count();
        assert_eq!(
            covered, 222,
            "expected all 222 NPN-4 classes covered, got {covered}"
        );
        for (c, sgs) in lib.subgraphs.iter().enumerate() {
            for sg in sgs {
                assert_eq!(
                    eval_subgraph(sg),
                    lib.canon_tts[c],
                    "subgraph truth-table mismatch for class {c}"
                );
            }
        }
    }

    #[test]
    fn rewrite_reduces_redundant_mux_and_preserves_truth_table() {
        // Build `mux(s, a & b, a & c)` = `a & mux(s, b, c)` (can save ANDs).
        let mut aig = Aig::default();
        let s = aig.add_pi(0);
        let a = aig.add_pi(1);
        let b = aig.add_pi(2);
        let c = aig.add_pi(3);
        let ab = aig.add_and(a, b);
        let ac = aig.add_and(a, c);
        let left = aig.add_and(s, ab);
        let right = aig.add_and(s.inv(), ac);
        let mux = aig.add_and(left.inv(), right.inv()).inv();
        aig.pos.push(mux);

        let before_tt = aig.truth_table(aig.pos[0], &[s, a, b, c]).unwrap();
        let before_nodes = aig.nodes().len();
        aig.rewrite();
        let pi_lits: Vec<AigLit> = (0..4).map(|p| aig.add_pi(p)).collect();
        let after_tt = aig.truth_table(aig.pos[0], &pi_lits).unwrap();
        assert_eq!(after_tt, before_tt);
        assert!(
            aig.nodes().len() < before_nodes,
            "expected rewrite to shrink {} -> {}",
            before_nodes,
            aig.nodes().len()
        );
    }

    #[test]
    fn rewrite_handles_overlapping_cut_leaf_and_deep_chain() {
        // Overlapping cut repro (`p = b & c` alongside `b`, `c`).
        let mut aig = Aig::default();
        let a = aig.add_pi(0);
        let b = aig.add_pi(1);
        let c = aig.add_pi(2);
        let p = aig.add_and(b, c);
        let r = aig.add_and(a.inv(), b);
        let s = aig.add_and(c.inv(), r);
        let q = aig.add_and(a, p.inv());
        let v = aig.add_and(q.inv(), r.inv());
        let w = aig.add_and(s.inv(), v.inv());
        aig.pos.extend([w, q]);
        let before_w = aig.truth_table(aig.pos[0], &[a, b, c]).unwrap();
        let before_q = aig.truth_table(aig.pos[1], &[a, b, c]).unwrap();
        aig.rewrite();
        let pis: Vec<AigLit> = (0..3).map(|p| aig.add_pi(p)).collect();
        assert_eq!(aig.truth_table(aig.pos[0], &pis).unwrap(), before_w);
        assert_eq!(aig.truth_table(aig.pos[1], &pis).unwrap(), before_q);

        // Deep 3,000-node NAND chain must not stack-overflow or blow up quadratically.
        let mut chain = Aig::default();
        let mut acc = chain.add_pi(0);
        for i in 1..3000u32 {
            let pi = chain.add_pi(i);
            acc = chain.add_and(acc, pi).inv();
        }
        chain.pos.push(acc);
        chain.rewrite();
        assert_eq!(chain.pos.len(), 1);
    }
}
