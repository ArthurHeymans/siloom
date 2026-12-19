//! Compact 4-ary min-heap and reusable A* scratch arrays.

use siloom_physdb::{PipId, WireId};

/// Compact 24-byte heap entry with deterministic `(f, wire)` ordering.
#[derive(Clone, Copy)]
pub(crate) struct HeapEntry {
    pub(crate) f: i64,
    pub(crate) g: i64,
    pub(crate) wire: WireId,
}

impl HeapEntry {
    #[inline(always)]
    fn less_than(self, other: Self) -> bool {
        self.f < other.f || (self.f == other.f && self.wire.0 < other.wire.0)
    }
}

/// Cache-friendly 4-ary min-heap with deterministic `(f, wire)` tie-breaking
/// (half the tree height and far fewer branch mispredicts than `BinaryHeap`).
pub(crate) struct MinHeap4 {
    data: Vec<HeapEntry>,
}

impl MinHeap4 {
    pub(crate) fn new() -> Self {
        Self { data: Vec::new() }
    }

    #[inline]
    pub(crate) fn clear(&mut self) {
        self.data.clear();
    }

    #[inline]
    pub(crate) fn push(&mut self, item: HeapEntry) {
        let mut idx = self.data.len();
        self.data.push(item);
        while idx > 0 {
            let parent = (idx - 1) >> 2;
            let p_val = self.data[parent];
            if item.less_than(p_val) {
                self.data[idx] = p_val;
                idx = parent;
            } else {
                break;
            }
        }
        self.data[idx] = item;
    }

    #[inline]
    pub(crate) fn pop(&mut self) -> Option<HeapEntry> {
        if self.data.is_empty() {
            return None;
        }
        let min = self.data[0];
        let last = self.data.pop().unwrap();
        let len = self.data.len();
        if len > 0 {
            let mut idx = 0usize;
            loop {
                let first = (idx << 2) + 1;
                if first >= len {
                    break;
                }
                let end = (first + 4).min(len);
                let mut best = first;
                let mut best_val = self.data[first];
                let mut c = first + 1;
                while c < end {
                    let v = self.data[c];
                    if v.less_than(best_val) {
                        best = c;
                        best_val = v;
                    }
                    c += 1;
                }
                if best_val.less_than(last) {
                    self.data[idx] = best_val;
                    idx = best;
                } else {
                    break;
                }
            }
            self.data[idx] = last;
        }
        Some(min)
    }
}

/// Colocated per-wire search state (32 bytes = exact half cache line) with O(1)
/// stamp-based reset so each A* relaxation hits only 1 scratch cache line.
#[derive(Clone, Copy)]
#[repr(C)]
pub(crate) struct ScratchNode {
    pub(crate) dist: i64,
    pub(crate) delay_from_drv: i64,
    pub(crate) parent_wire: WireId,
    pub(crate) parent_pip: PipId,
    pub(crate) tree_stamp: u32,
    pub(crate) dist_stamp: u32,
}

impl ScratchNode {
    const EMPTY: Self = Self {
        dist: i64::MAX,
        delay_from_drv: 0,
        parent_wire: WireId(0),
        parent_pip: PipId(0),
        tree_stamp: 0,
        dist_stamp: 0,
    };
}

/// Per-search dense scratch arrays (reset in O(1) via `dist_stamp`).
pub(crate) struct Scratch {
    pub(crate) nodes: Vec<ScratchNode>,
    stamp: u32,
    dist_stamp: u32,
    pub(crate) heap: MinHeap4,
    pub(crate) ranked: Vec<(i64, WireId, i64)>,
    pub(crate) heap_pops: u64,
    pub(crate) edges_relaxed: u64,
}

impl Scratch {
    pub(crate) fn new(num_wires: usize) -> Self {
        Self {
            nodes: vec![ScratchNode::EMPTY; num_wires],
            stamp: 0,
            dist_stamp: 0,
            heap: MinHeap4::new(),
            ranked: Vec::new(),
            heap_pops: 0,
            edges_relaxed: 0,
        }
    }

    #[inline]
    pub(crate) fn reset_dist(&mut self) {
        self.dist_stamp = self.dist_stamp.wrapping_add(1);
        if self.dist_stamp == 0 {
            for n in &mut self.nodes {
                n.dist_stamp = 0;
            }
            self.dist_stamp = 1;
        }
        self.heap.clear();
    }

    #[inline]
    pub(crate) fn next_tree_stamp(&mut self) -> u32 {
        self.stamp = self.stamp.wrapping_add(1);
        if self.stamp == 0 {
            for n in &mut self.nodes {
                n.tree_stamp = 0;
            }
            self.stamp = 1;
        }
        self.stamp
    }

    #[inline(always)]
    pub(crate) fn is_stale(&self, w: WireId, g: i64) -> bool {
        let n = &self.nodes[w.0 as usize];
        n.dist_stamp != self.dist_stamp || g > n.dist
    }

    #[inline(always)]
    pub(crate) fn relax(&mut self, w: WireId, g: i64) -> bool {
        let ds = self.dist_stamp;
        let n = &mut self.nodes[w.0 as usize];
        if n.dist_stamp != ds || g < n.dist {
            n.dist_stamp = ds;
            n.dist = g;
            true
        } else {
            false
        }
    }
}

#[cfg(kani)]
mod kani_proofs {
    use super::*;

    #[kani::proof]
    #[kani::unwind(5)]
    fn prove_reset_dist_invalidates_all() {
        // Seed symbolic prior-epoch stamps (including `1` from 2^32 epochs ago)
        // under the invariant `node.dist_stamp <= self.dist_stamp`, so deleting
        // the wraparound clear loop produces an immediate counterexample.
        let mut s = Scratch::new(3);
        s.dist_stamp = kani::any();
        for n in &mut s.nodes {
            n.dist_stamp = kani::any();
            n.dist = kani::any();
            kani::assume(n.dist_stamp <= s.dist_stamp);
        }
        s.reset_dist();
        assert_ne!(s.dist_stamp, 0);
        for k in 0..3u32 {
            let g: i64 = kani::any();
            assert!(s.nodes[k as usize].dist_stamp < s.dist_stamp);
            assert!(s.is_stale(WireId(k), g));
            assert!(s.relax(WireId(k), g));
            assert!(!s.is_stale(WireId(k), g));
        }
    }

    #[kani::proof]
    #[kani::unwind(5)]
    fn prove_next_tree_stamp_invalidates_all() {
        let mut s = Scratch::new(3);
        s.stamp = kani::any();
        for n in &mut s.nodes {
            n.tree_stamp = kani::any();
            kani::assume(n.tree_stamp <= s.stamp);
        }
        let fresh = s.next_tree_stamp();
        assert_ne!(fresh, 0);
        for k in 0..3usize {
            assert!(s.nodes[k].tree_stamp < fresh);
        }
    }
}
