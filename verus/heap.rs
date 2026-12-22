//! Unbounded Verus proof for the 4-ary min-heap mirroring
//! `crates/siloom-route/src/heap.rs::MinHeap4`.
//!
//! Run with (Rust `1.100.1-x86_64-unknown-linux-gnu` via rustup):
//! `verus verus/heap.rs`
//!
//! Proves for arbitrary heap lengths (`< usize::MAX / 4`, always satisfied by
//! a `Vec` of 24-byte `HeapEntry` values):
//! - 4-ary min-heap order invariant (`parent <= child` under `(f, wire)`),
//! - exact multiset preservation on `push` and `pop`,
//! - `pop` returns the global minimum over all elements in the heap.
//!
//! Mirror notes:
//! - Uses `idx * 4 + 1` (equivalent to production `(idx << 2) + 1` under the
//!   length bound) and `if len - first < 4 { len } else { first + 4 }`
//!   (equivalent to `(first + 4).min(len)`).
//! - Writes the hole element before returning early in `push`/`pop` rather than
//!   breaking out to a shared final write.

use vstd::multiset::Multiset;
use vstd::prelude::*;

verus! {

#[derive(Clone, Copy, PartialEq, Eq)]
struct HeapEntry {
    f: i64,
    g: i64,
    wire: u32,
}

spec fn entry_le(a: HeapEntry, b: HeapEntry) -> bool {
    a.f < b.f || (a.f == b.f && a.wire <= b.wire)
}

spec fn entry_lt(a: HeapEntry, b: HeapEntry) -> bool {
    a.f < b.f || (a.f == b.f && a.wire < b.wire)
}

spec fn parent_idx(i: int) -> int {
    (i - 1) / 4
}

spec fn heap_inv(s: Seq<HeapEntry>) -> bool {
    forall|i: int| #![trigger s[i]] 1 <= i < s.len() ==> entry_le(s[parent_idx(i)], s[i])
}

/// Root of a valid 4-ary min-heap is `<=` every element in the heap.
proof fn lemma_root_is_min(s: Seq<HeapEntry>, i: int)
    requires
        heap_inv(s),
        0 <= i < s.len(),
    ensures
        entry_le(s[0], s[i]),
    decreases i,
{
    if i > 0 {
        let p = parent_idx(i);
        lemma_root_is_min(s, p);
    }
}

spec fn seq_multiset(s: Seq<HeapEntry>) -> Multiset<HeapEntry> {
    s.to_multiset()
}

/// Mirrors `crates/siloom-route/src/heap.rs::HeapEntry::less_than` (source 337d12303d89a076).
fn less_than(a: HeapEntry, b: HeapEntry) -> (res: bool)
    ensures
        res == entry_lt(a, b),
{
    a.f < b.f || (a.f == b.f && a.wire < b.wire)
}

struct MinHeap4 {
    data: Vec<HeapEntry>,
}

impl MinHeap4 {
    spec fn inv(&self) -> bool {
        heap_inv(self.data@)
    }

    spec fn ms(&self) -> Multiset<HeapEntry> {
        seq_multiset(self.data@)
    }

    /// Mirrors `crates/siloom-route/src/heap.rs::MinHeap4::new` (source c683ed6229b285cb).
    fn new() -> (h: Self)
        ensures
            h.inv(),
            h.data@.len() == 0,
            h.ms() == Multiset::empty(),
    {
        let h = MinHeap4 { data: Vec::new() };
        proof {
            assert(h.data@ =~= Seq::<HeapEntry>::empty());
            h.data@.to_multiset_ensures();
            assert(h.ms() =~= Multiset::empty());
        }
        h
    }

    /// Mirrors `crates/siloom-route/src/heap.rs::MinHeap4::push` (source 834bf4d025e74312).
    fn push(&mut self, item: HeapEntry)
        requires
            old(self).inv(),
        ensures
            final(self).inv(),
            final(self).data@.len() == old(self).data@.len() + 1,
            final(self).ms() == old(self).ms().insert(item),
    {
        let mut idx = self.data.len();
        self.data.push(item);
        proof {
            assert(self.data@ == old(self).data@.push(item));
            lemma_push_multiset(old(self).data@, item);
            assert(self.ms() == old(self).ms().insert(item));
        }
        while idx > 0
            invariant
                self.data@.len() == old(self).data@.len() + 1,
                idx < self.data@.len(),
                self.ms().remove(self.data@[idx as int]).insert(item) == old(self).ms().insert(item),
                self.ms().contains(self.data@[idx as int]),
                forall|i: int|
                    #![trigger self.data@[i]]
                    1 <= i < self.data@.len() && i != idx as int
                        ==> entry_le(self.data@[parent_idx(i)], self.data@[i]),
                forall|c: int|
                    #![trigger self.data@[c]]
                    1 <= c < self.data@.len() && parent_idx(c) == idx as int
                        ==> entry_le(item, self.data@[c]),
                idx > 0 && idx < self.data@.len() ==> forall|c: int|
                    #![trigger self.data@[c]]
                    1 <= c < self.data@.len() && parent_idx(c) == idx as int
                        ==> entry_le(self.data@[parent_idx(idx as int)], self.data@[c]),
            decreases idx,
        {
            let parent = (idx - 1) / 4;
            let p_val = self.data[parent];
            if less_than(item, p_val) {
                let ghost before = self.data@;
                let ghost old_hole = before[idx as int];
                self.data.set(idx, p_val);
                proof {
                    lemma_update_multiset(before, idx as int, p_val);
                    assert(self.data@ == before.update(idx as int, p_val));
                    assert(self.ms() == before.to_multiset().remove(old_hole).insert(p_val));
                    assert(self.data@[parent as int] == p_val);
                    lemma_seq_to_multiset_contains(self.data@, parent as int);
                    assert(self.ms().remove(p_val).insert(item) =~= old(self).ms().insert(item));
                }
                idx = parent;
            } else {
                let ghost before_final = self.data@;
                let ghost final_hole = before_final[idx as int];
                self.data.set(idx, item);
                proof {
                    lemma_update_multiset(before_final, idx as int, item);
                    assert(self.data@ == before_final.update(idx as int, item));
                    assert(self.ms() =~= before_final.to_multiset().remove(final_hole).insert(item));
                    assert(self.ms() == old(self).ms().insert(item));
                    assert(entry_le(p_val, item));
                    assert forall|i: int| #![trigger self.data@[i]] 1 <= i < self.data@.len() implies entry_le(self.data@[parent_idx(i)], self.data@[i]) by {
                        if i == idx as int {
                            assert(self.data@[parent_idx(i)] == p_val);
                        }
                    };
                }
                return;
            }
        }
        let ghost before_final = self.data@;
        let ghost final_hole = before_final[idx as int];
        self.data.set(idx, item);
        proof {
            lemma_update_multiset(before_final, idx as int, item);
            assert(self.data@ == before_final.update(idx as int, item));
            assert(self.ms() =~= before_final.to_multiset().remove(final_hole).insert(item));
            assert(self.ms() == old(self).ms().insert(item));
            assert forall|i: int| #![trigger self.data@[i]] 1 <= i < self.data@.len() implies entry_le(self.data@[parent_idx(i)], self.data@[i]) by {
                assert(idx == 0);
            };
        }
    }

    /// Mirrors `crates/siloom-route/src/heap.rs::MinHeap4::pop` (source ad0c03f136959dd8).
    fn pop(&mut self) -> (res: Option<HeapEntry>)
        requires
            old(self).inv(),
            old(self).data@.len() < usize::MAX / 4,
        ensures
            final(self).inv(),
            match res {
                None => old(self).data@.len() == 0 && final(self).data@.len() == 0,
                Some(min) => {
                    &&& old(self).data@.len() > 0
                    &&& min == old(self).data@[0]
                    &&& final(self).data@.len() == old(self).data@.len() - 1
                    &&& final(self).ms().insert(min) == old(self).ms()
                    &&& forall|i: int| 0 <= i < old(self).data@.len() ==> entry_le(min, #[trigger] old(self).data@[i])
                },
            },
    {
        if self.data.len() == 0 {
            return None;
        }
        let min = self.data[0];
        let last = self.data.pop().unwrap();
        let len = self.data.len();
        proof {
            assert forall|i: int| 0 <= i < old(self).data@.len() implies entry_le(min, #[trigger] old(self).data@[i]) by {
                lemma_root_is_min(old(self).data@, i);
            };
            assert(old(self).data@ == self.data@.push(last));
            lemma_push_multiset(self.data@, last);
            assert(self.ms().insert(last) == old(self).ms());
            if len > 0 {
                lemma_seq_to_multiset_contains(self.data@, 0);
            }
        }
        if len > 0 {
            let mut idx: usize = 0;
            while idx < len
                invariant
                    self.data@.len() == len,
                    len == old(self).data@.len() - 1,
                    len < usize::MAX / 4,
                    len > 0,
                    idx < len,
                    min == old(self).data@[0],
                    forall|i: int| 0 <= i < old(self).data@.len() ==> entry_le(min, #[trigger] old(self).data@[i]),
                    self.ms().remove(self.data@[idx as int]).insert(last).insert(min) == old(self).ms(),
                    self.ms().contains(self.data@[idx as int]),
                    forall|i: int|
                        #![trigger self.data@[i]]
                        1 <= i < len && i != idx as int && parent_idx(i) != idx as int
                            ==> entry_le(self.data@[parent_idx(i)], self.data@[i]),
                    idx > 0 ==> forall|c: int|
                        #![trigger self.data@[c]]
                        1 <= c < len && parent_idx(c) == idx as int
                            ==> entry_le(self.data@[parent_idx(idx as int)], self.data@[c]),
                    idx > 0 ==> entry_le(self.data@[parent_idx(idx as int)], last),
                decreases len - idx,
            {
                let first = (idx * 4) + 1;
                if first >= len {
                    let ghost before_final = self.data@;
                    self.data.set(idx, last);
                    proof {
                        lemma_update_multiset(before_final, idx as int, last);
                        assert(self.data@ == before_final.update(idx as int, last));
                        assert(self.ms().insert(min) =~= old(self).ms());
                        assert forall|i: int| #![trigger self.data@[i]] 1 <= i < len implies entry_le(self.data@[parent_idx(i)], self.data@[i]) by {
                            assert(parent_idx(i) != idx as int);
                        };
                    }
                    return Some(min);
                }
                let end = if len - first < 4 { len } else { first + 4 };
                let mut best = first;
                let mut best_val = self.data[first];
                let mut c = first + 1;
                while c < end
                    invariant
                        first <= best < c <= end <= len,
                        end <= first + 4,
                        best_val == self.data@[best as int],
                        self.data@.len() == len,
                        forall|k: int| first <= k < c ==> entry_le(best_val, #[trigger] self.data@[k]),
                    decreases end - c,
                {
                    let v = self.data[c];
                    if less_than(v, best_val) {
                        best = c;
                        best_val = v;
                    }
                    c += 1;
                }
                if less_than(best_val, last) {
                    let ghost before = self.data@;
                    self.data.set(idx, best_val);
                    proof {
                        lemma_update_multiset(before, idx as int, best_val);
                        assert(self.data@ == before.update(idx as int, best_val));
                        assert(self.data@[best as int] == best_val);
                        lemma_seq_to_multiset_contains(self.data@, best as int);
                        assert(self.ms().remove(best_val).insert(last).insert(min) =~= old(self).ms());
                    }
                    idx = best;
                } else {
                    let ghost before_final = self.data@;
                    self.data.set(idx, last);
                    proof {
                        lemma_update_multiset(before_final, idx as int, last);
                        assert(self.data@ == before_final.update(idx as int, last));
                        assert(self.ms().insert(min) =~= old(self).ms());
                        assert(entry_le(last, best_val));
                        assert forall|i: int| #![trigger self.data@[i]] 1 <= i < len implies entry_le(self.data@[parent_idx(i)], self.data@[i]) by {
                            if parent_idx(i) == idx as int {
                                assert(first <= i < end);
                                assert(entry_le(best_val, before_final[i]));
                            }
                        };
                    }
                    return Some(min);
                }
            }
            proof { assert(false); }
        }
        Some(min)
    }
}

proof fn lemma_push_multiset<T>(s: Seq<T>, v: T)
    ensures
        s.push(v).to_multiset() == s.to_multiset().insert(v),
{
    s.to_multiset_ensures();
    s.push(v).to_multiset_ensures();
}

proof fn lemma_seq_to_multiset_contains<T>(s: Seq<T>, i: int)
    requires
        0 <= i < s.len(),
    ensures
        s.to_multiset().contains(s[i]),
    decreases s.len(),
{
    if i == s.len() - 1 {
        assert(s == s.drop_last().push(s[i]));
        lemma_push_multiset(s.drop_last(), s[i]);
    } else {
        assert(s == s.drop_last().push(s.last()));
        lemma_push_multiset(s.drop_last(), s.last());
        lemma_seq_to_multiset_contains(s.drop_last(), i);
    }
}

proof fn lemma_update_multiset<T>(s: Seq<T>, i: int, v: T)
    requires
        0 <= i < s.len(),
    ensures
        s.update(i, v).to_multiset() == s.to_multiset().remove(s[i]).insert(v),
    decreases s.len(),
{
    let last = s.len() - 1;
    if i == last {
        assert(s == s.drop_last().push(s[i]));
        assert(s.update(i, v) == s.drop_last().push(v));
        lemma_push_multiset(s.drop_last(), s[i]);
        lemma_push_multiset(s.drop_last(), v);
        assert(s.to_multiset().remove(s[i]).insert(v) =~= s.drop_last().to_multiset().insert(v));
    } else {
        let s0 = s.drop_last();
        let e = s.last();
        assert(s == s0.push(e));
        assert(s.update(i, v) =~= s0.update(i, v).push(e));
        lemma_push_multiset(s0, e);
        lemma_push_multiset(s0.update(i, v), e);
        lemma_update_multiset(s0, i, v);
        lemma_seq_to_multiset_contains(s0, i);
        assert(s.update(i, v).to_multiset() =~= s.to_multiset().remove(s[i]).insert(v));
    }
}

fn main() {}

} // verus!
