//! Maximum fanout-free cones: the nodes that disappear with their root, as
//! needed by resubstitution and refactoring.

use rustc_hash::{FxHashMap, FxHashSet};

use crate::truth_table::{Tt8, VAR_TT_8, tt8_and, tt8_not};
use crate::{AigLit, AigNode};

/// Widest cut, so that its function fits a [`Tt8`].
pub(crate) const MAX_LEAVES: usize = 8;

pub(crate) struct MffcCut {
    /// Cone nodes, `root` included.
    pub(crate) nodes: FxHashSet<usize>,
    /// Cut leaves. More than [`MAX_LEAVES`] if no legal cut was found.
    pub(crate) leaves: Vec<usize>,
}

impl MffcCut {
    /// Grow a reconvergence-driven cut from the `children` of `root`, always
    /// expanding the leaf that adds the fewest new ones, up to `max_nodes`.
    ///
    /// Removes the cone's references from `fanout` and lists them in `undo`.
    pub(crate) fn detach(
        nodes: &[AigNode],
        fanout: &mut [u32],
        root: usize,
        children: [AigLit; 2],
        max_nodes: usize,
        undo: &mut Vec<usize>,
    ) -> Self {
        undo.clear();
        let mut mffc: FxHashSet<usize> = FxHashSet::default();
        mffc.insert(root);
        let mut cut: Vec<usize> = Vec::with_capacity(MAX_LEAVES + 2);
        for ch in children.map(AigLit::node_index) {
            if ch != 0 {
                debug_assert!(fanout[ch] > 0);
                fanout[ch] -= 1;
                undo.push(ch);
                if !cut.contains(&ch) {
                    cut.push(ch);
                }
            }
        }
        while mffc.len() < max_nodes {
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
                    if new_len <= MAX_LEAVES {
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
        Self {
            nodes: mffc,
            leaves: cut,
        }
    }
}

/// Truth tables of the constant node and of up to [`MAX_LEAVES`] cut leaves.
pub(crate) fn leaf_tables(leaves: &[usize]) -> FxHashMap<usize, Tt8> {
    let vars = leaves.iter().copied().zip(VAR_TT_8);
    std::iter::once((0, [0; 4])).chain(vars).collect()
}

/// Exact truth table of node `u`; `cache` starts as [`leaf_tables`].
pub(crate) fn eval_tt8(nodes: &[AigNode], u: usize, cache: &mut FxHashMap<usize, Tt8>) -> Tt8 {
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
