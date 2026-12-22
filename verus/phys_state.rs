//! Unbounded Verus proofs for placement bijection and exact transactional
//! rollback mirroring `crates/siloom-place/src/state.rs`.
//!
//! Run with (Rust `1.100.1-x86_64-unknown-linux-gnu` via rustup):
//! `verus verus/phys_state.rs`
//!
//! Keep the exec bodies in sync with `crates/siloom-place/src/state.rs`.
//! Assumptions / differences from production:
//! - Callers must pass valid `CellId` (`cell.0 < cell_to_bel.len()`).
//! - `place_cell_permanent` takes a ghost empty journal (`journal@.len() == 0`)
//!   as a precondition (in production this is the caller's responsibility: initial
//!   placement only).
//! - `UndoJournal::commit` clears the journal; `drop_journal` encodes the
//!   `Drop` debug assertion (`journal@.len() == 0`, omitting the panicking skip).
//! - `rollback` inlines `swap_cells_inner` (matching production under `journal_valid`).
//! - `place_cell` omits the redundant `prev_bel != Some(bel)` check (implied by
//!   `occupant.is_none()` under `well_formed()`).

use vstd::prelude::*;

verus! {

#[derive(Clone, Copy, PartialEq, Eq)]
struct CellId(u32);

#[derive(Clone, Copy, PartialEq, Eq)]
struct BelId(u32);

#[derive(Clone, Copy)]
enum UndoOp {
    RestoreMove { cell: CellId, prev_bel: Option<BelId>, new_bel: BelId },
    RestoreSwap { a: CellId, b: CellId },
}

struct PhysState {
    cell_to_bel: Vec<Option<BelId>>,
    bel_to_cell: Vec<Option<CellId>>,
}

impl PhysState {
    /// Exact partial bijection between `cell_to_bel` and `bel_to_cell`.
    spec fn bijection(&self) -> bool {
        &&& forall|ci: int|
            0 <= ci < self.cell_to_bel@.len() ==> match #[trigger] self.cell_to_bel@[ci] {
                Some(b) => {
                    &&& 0 <= (b.0 as int) < self.bel_to_cell@.len()
                    &&& self.bel_to_cell@[b.0 as int] == Some(CellId(ci as u32))
                },
                None => true,
            }
        &&& forall|bi: int|
            0 <= bi < self.bel_to_cell@.len() ==> match #[trigger] self.bel_to_cell@[bi] {
                Some(c) => {
                    &&& 0 <= (c.0 as int) < self.cell_to_bel@.len()
                    &&& self.cell_to_bel@[c.0 as int] == Some(BelId(bi as u32))
                },
                None => true,
            }
    }

    spec fn well_formed(&self) -> bool {
        &&& self.cell_to_bel@.len() <= u32::MAX as int
        &&& self.bel_to_cell@.len() <= u32::MAX as int
        &&& self.bijection()
    }

    /// Pure ghost inverse of a single `UndoOp`.
    spec fn apply_undo_op(c2b: Seq<Option<BelId>>, b2c: Seq<Option<CellId>>, op: UndoOp) -> (Seq<Option<BelId>>, Seq<Option<CellId>>) {
        match op {
            UndoOp::RestoreMove { cell, prev_bel, new_bel } => {
                let b2c1 = b2c.update(new_bel.0 as int, None);
                let c2b1 = c2b.update(cell.0 as int, prev_bel);
                let b2c2 = match prev_bel {
                    Some(p) => b2c1.update(p.0 as int, Some(cell)),
                    None => b2c1,
                };
                (c2b1, b2c2)
            },
            UndoOp::RestoreSwap { a, b } => {
                if a.0 == b.0 {
                    (c2b, b2c)
                } else {
                    match (c2b[a.0 as int], c2b[b.0 as int]) {
                        (Some(ba), Some(bb)) => (
                            c2b.update(a.0 as int, Some(bb)).update(b.0 as int, Some(ba)),
                            b2c.update(ba.0 as int, Some(b)).update(bb.0 as int, Some(a)),
                        ),
                        _ => (c2b, b2c),
                    }
                }
            },
        }
    }

    /// Pure ghost replay of a journal in reverse order (matching `rollback`).
    spec fn replay_undo(c2b: Seq<Option<BelId>>, b2c: Seq<Option<CellId>>, ops: Seq<UndoOp>) -> (Seq<Option<BelId>>, Seq<Option<CellId>>)
        decreases ops.len(),
    {
        if ops.len() == 0 {
            (c2b, b2c)
        } else {
            let last = ops[ops.len() - 1];
            let (c2b1, b2c1) = Self::apply_undo_op(c2b, b2c, last);
            Self::replay_undo(c2b1, b2c1, ops.drop_last())
        }
    }

    spec fn journal_valid(&self, ops: Seq<UndoOp>) -> bool {
        Self::journal_valid_raw(self.cell_to_bel@, self.bel_to_cell@, ops)
    }

    spec fn journal_valid_raw(c2b: Seq<Option<BelId>>, b2c: Seq<Option<CellId>>, ops: Seq<UndoOp>) -> bool
        decreases ops.len(),
    {
        if ops.len() == 0 {
            true
        } else {
            let last = ops[ops.len() - 1];
            let ok_last = match last {
                UndoOp::RestoreMove { cell, prev_bel, new_bel } => {
                    &&& (cell.0 as int) < c2b.len()
                    &&& (new_bel.0 as int) < b2c.len()
                    &&& c2b[cell.0 as int] == Some(new_bel)
                    &&& b2c[new_bel.0 as int] == Some(cell)
                    &&& match prev_bel {
                        Some(p) => {
                            &&& (p.0 as int) < b2c.len()
                            &&& p.0 != new_bel.0
                            &&& b2c[p.0 as int] is None
                        },
                        None => true,
                    }
                },
                UndoOp::RestoreSwap { a, b } => {
                    &&& (a.0 as int) < c2b.len()
                    &&& (b.0 as int) < c2b.len()
                    &&& a.0 != b.0
                    &&& c2b[a.0 as int] is Some
                    &&& c2b[b.0 as int] is Some
                },
            };
            let (c2b1, b2c1) = Self::apply_undo_op(c2b, b2c, last);
            ok_last && Self::journal_valid_raw(c2b1, b2c1, ops.drop_last())
        }
    }

    /// Mirrors `crates/siloom-place/src/state.rs::PhysState::new` (source ef89835b2cb9a40f).
    fn new(num_cells: usize, num_bels: usize) -> (s: Self)
        requires
            num_cells <= u32::MAX as usize,
            num_bels <= u32::MAX as usize,
        ensures
            s.well_formed(),
            s.cell_to_bel@.len() == num_cells,
            s.bel_to_cell@.len() == num_bels,
    {
        let mut cell_to_bel = Vec::with_capacity(num_cells);
        let mut bel_to_cell = Vec::with_capacity(num_bels);
        let mut i = 0;
        while i < num_cells
            invariant
                cell_to_bel@.len() == i,
                i <= num_cells,
                forall|k: int| 0 <= k < i ==> cell_to_bel@[k] is None,
            decreases num_cells - i,
        {
            cell_to_bel.push(None);
            i += 1;
        }
        let mut j = 0;
        while j < num_bels
            invariant
                bel_to_cell@.len() == j,
                j <= num_bels,
                forall|k: int| 0 <= k < j ==> bel_to_cell@[k] is None,
            decreases num_bels - j,
        {
            bel_to_cell.push(None);
            j += 1;
        }
        PhysState { cell_to_bel, bel_to_cell }
    }

    /// Mirrors `crates/siloom-place/src/state.rs::PhysState::place_cell_inner` (source 570fd7084c3ea50e).
    fn place_cell_inner(
        &mut self,
        cell: CellId,
        bel: BelId,
    ) -> (res: Result<Option<BelId>, ()>)
        requires
            old(self).well_formed(),
            (cell.0 as int) < old(self).cell_to_bel@.len(),
        ensures
            final(self).well_formed(),
            final(self).cell_to_bel@.len() == old(self).cell_to_bel@.len(),
            final(self).bel_to_cell@.len() == old(self).bel_to_cell@.len(),
            res is Ok <==> {
                &&& (bel.0 as int) < old(self).bel_to_cell@.len()
                &&& match old(self).bel_to_cell@[bel.0 as int] {
                    Some(occ) => occ.0 == cell.0,
                    None => true,
                }
            },
            res is Err ==> {
                &&& final(self).cell_to_bel@ == old(self).cell_to_bel@
                &&& final(self).bel_to_cell@ == old(self).bel_to_cell@
            },
            match res {
                Ok(prev_bel) => {
                    &&& prev_bel == old(self).cell_to_bel@[cell.0 as int]
                    &&& final(self).cell_to_bel@[cell.0 as int] == Some(bel)
                    &&& final(self).bel_to_cell@[bel.0 as int] == Some(cell)
                    &&& forall|ci: int|
                        0 <= ci < final(self).cell_to_bel@.len() && ci != cell.0 as int
                            ==> final(self).cell_to_bel@[ci] == old(self).cell_to_bel@[ci]
                    &&& match prev_bel {
                        Some(p) if p.0 != bel.0 => final(self).bel_to_cell@[p.0 as int] is None,
                        _ => true,
                    }
                    &&& forall|bi: int|
                        0 <= bi < final(self).bel_to_cell@.len()
                            && bi != bel.0 as int
                            && prev_bel != Some(BelId(bi as u32))
                            ==> final(self).bel_to_cell@[bi] == old(self).bel_to_cell@[bi]
                    &&& prev_bel == Some(bel) ==> {
                        &&& final(self).cell_to_bel@ == old(self).cell_to_bel@
                        &&& final(self).bel_to_cell@ == old(self).bel_to_cell@
                    }
                },
                Err(()) => true,
            },
    {
        let bi = bel.0 as usize;
        if bi >= self.bel_to_cell.len() {
            return Err(());
        }
        let occupant = self.bel_to_cell[bi];
        if let Some(occ) = occupant {
            if occ.0 != cell.0 {
                return Err(());
            }
            return Ok(Some(bel));
        }
        let ci = cell.0 as usize;
        let prev_bel = self.cell_to_bel[ci];
        if let Some(old_bel) = prev_bel {
            self.bel_to_cell.set(old_bel.0 as usize, None);
        }
        self.cell_to_bel.set(ci, Some(bel));
        self.bel_to_cell.set(bi, Some(cell));
        Ok(prev_bel)
    }

    /// Mirrors `crates/siloom-place/src/state.rs::PhysState::place_cell` (source 442644dfdbbf65ee).
    fn place_cell(
        &mut self,
        cell: CellId,
        bel: BelId,
        journal: &mut Vec<UndoOp>,
    ) -> (res: Result<(), ()>)
        requires
            old(self).well_formed(),
            (cell.0 as int) < old(self).cell_to_bel@.len(),
        ensures
            final(self).well_formed(),
            final(self).cell_to_bel@.len() == old(self).cell_to_bel@.len(),
            final(self).bel_to_cell@.len() == old(self).bel_to_cell@.len(),
            old(self).journal_valid(old(journal)@) ==> final(self).journal_valid(final(journal)@),
            res is Ok <==> {
                &&& (bel.0 as int) < old(self).bel_to_cell@.len()
                &&& match old(self).bel_to_cell@[bel.0 as int] {
                    Some(occ) => occ.0 == cell.0,
                    None => true,
                }
            },
            res is Err ==> {
                &&& final(self).cell_to_bel@ == old(self).cell_to_bel@
                &&& final(self).bel_to_cell@ == old(self).bel_to_cell@
                &&& final(journal)@ == old(journal)@
            },
            res is Ok ==> {
                &&& final(self).cell_to_bel@[cell.0 as int] == Some(bel)
                &&& final(self).bel_to_cell@[bel.0 as int] == Some(cell)
                &&& forall|ci: int|
                    0 <= ci < final(self).cell_to_bel@.len() && ci != cell.0 as int
                        ==> final(self).cell_to_bel@[ci] == old(self).cell_to_bel@[ci]
                &&& Self::replay_undo(final(self).cell_to_bel@, final(self).bel_to_cell@, final(journal)@)
                    == Self::replay_undo(old(self).cell_to_bel@, old(self).bel_to_cell@, old(journal)@)
            },
    {
        let prev_bel = self.place_cell_inner(cell, bel)?;
        if match prev_bel {
            Some(p) => p.0 != bel.0,
            None => true,
        } {
            let op = UndoOp::RestoreMove { cell, prev_bel, new_bel: bel };
            journal.push(op);
            proof {
                assert(journal@.drop_last() == old(journal)@);
                let (rc, rb) = Self::apply_undo_op(self.cell_to_bel@, self.bel_to_cell@, op);
                assert(rc =~= old(self).cell_to_bel@);
                assert(rb =~= old(self).bel_to_cell@);
            }
        }
        Ok(())
    }

    /// Mirrors `crates/siloom-place/src/state.rs::PhysState::place_cell_permanent` (source 7273004bf2530a20).
    /// Requires no open journal so prior speculative undo entries stay valid.
    fn place_cell_permanent(
        &mut self,
        cell: CellId,
        bel: BelId,
        journal: Ghost<Seq<UndoOp>>,
    ) -> (res: Result<(), ()>)
        requires
            old(self).well_formed(),
            (cell.0 as int) < old(self).cell_to_bel@.len(),
            journal@.len() == 0,
        ensures
            final(self).well_formed(),
            final(self).cell_to_bel@.len() == old(self).cell_to_bel@.len(),
            final(self).bel_to_cell@.len() == old(self).bel_to_cell@.len(),
            res is Ok <==> {
                &&& (bel.0 as int) < old(self).bel_to_cell@.len()
                &&& match old(self).bel_to_cell@[bel.0 as int] {
                    Some(occ) => occ.0 == cell.0,
                    None => true,
                }
            },
            res is Err ==> {
                &&& final(self).cell_to_bel@ == old(self).cell_to_bel@
                &&& final(self).bel_to_cell@ == old(self).bel_to_cell@
            },
            res is Ok ==> {
                &&& final(self).cell_to_bel@[cell.0 as int] == Some(bel)
                &&& final(self).bel_to_cell@[bel.0 as int] == Some(cell)
                &&& forall|ci: int|
                    0 <= ci < final(self).cell_to_bel@.len() && ci != cell.0 as int
                        ==> final(self).cell_to_bel@[ci] == old(self).cell_to_bel@[ci]
            },
    {
        self.place_cell_inner(cell, bel).map(|_| ())
    }

    /// Mirrors `crates/siloom-place/src/state.rs::PhysState::swap_cells` (source 706dc41ecfade961)
    /// and inlines it. Mirrors `crates/siloom-place/src/state.rs::PhysState::swap_cells_inner` (source f867d24beca9bebe).
    fn swap_cells(
        &mut self,
        a: CellId,
        b: CellId,
        journal: &mut Vec<UndoOp>,
    ) -> (res: Result<(), ()>)
        requires
            old(self).well_formed(),
            (a.0 as int) < old(self).cell_to_bel@.len(),
            (b.0 as int) < old(self).cell_to_bel@.len(),
        ensures
            final(self).well_formed(),
            final(self).cell_to_bel@.len() == old(self).cell_to_bel@.len(),
            final(self).bel_to_cell@.len() == old(self).bel_to_cell@.len(),
            old(self).journal_valid(old(journal)@) ==> final(self).journal_valid(final(journal)@),
            res is Ok <==> (a.0 == b.0
                || (old(self).cell_to_bel@[a.0 as int] is Some
                    && old(self).cell_to_bel@[b.0 as int] is Some)),
            res is Err ==> {
                &&& final(self).cell_to_bel@ == old(self).cell_to_bel@
                &&& final(self).bel_to_cell@ == old(self).bel_to_cell@
                &&& final(journal)@ == old(journal)@
            },
            res is Ok ==> {
                &&& final(self).cell_to_bel@[a.0 as int] == old(self).cell_to_bel@[b.0 as int]
                &&& final(self).cell_to_bel@[b.0 as int] == old(self).cell_to_bel@[a.0 as int]
                &&& forall|ci: int|
                    0 <= ci < final(self).cell_to_bel@.len() && ci != a.0 as int && ci != b.0 as int
                        ==> final(self).cell_to_bel@[ci] == old(self).cell_to_bel@[ci]
                &&& Self::replay_undo(final(self).cell_to_bel@, final(self).bel_to_cell@, final(journal)@)
                    == Self::replay_undo(old(self).cell_to_bel@, old(self).bel_to_cell@, old(journal)@)
            },
    {
        if a.0 == b.0 {
            return Ok(());
        }
        let bel_a = match self.cell_to_bel[a.0 as usize] {
            Some(ba) => ba,
            None => return Err(()),
        };
        let bel_b = match self.cell_to_bel[b.0 as usize] {
            Some(bb) => bb,
            None => return Err(()),
        };
        self.cell_to_bel.set(a.0 as usize, Some(bel_b));
        self.cell_to_bel.set(b.0 as usize, Some(bel_a));
        self.bel_to_cell.set(bel_a.0 as usize, Some(b));
        self.bel_to_cell.set(bel_b.0 as usize, Some(a));
        let op = UndoOp::RestoreSwap { a, b };
        journal.push(op);
        proof {
            assert(journal@.drop_last() == old(journal)@);
            let (rc, rb) = Self::apply_undo_op(self.cell_to_bel@, self.bel_to_cell@, op);
            assert(rc =~= old(self).cell_to_bel@);
            assert(rb =~= old(self).bel_to_cell@);
        }
        Ok(())
    }

    /// Mirrors `crates/siloom-place/src/state.rs::PhysState::rollback` (source 4f2d7a118ae9e2b4).
    fn rollback(&mut self, journal: &mut Vec<UndoOp>)
        requires
            old(self).well_formed(),
            old(self).journal_valid(old(journal)@),
        ensures
            final(self).well_formed(),
            final(journal)@.len() == 0,
            (final(self).cell_to_bel@, final(self).bel_to_cell@)
                == Self::replay_undo(old(self).cell_to_bel@, old(self).bel_to_cell@, old(journal)@),
    {
        while journal.len() > 0
            invariant
                self.well_formed(),
                self.cell_to_bel@.len() == old(self).cell_to_bel@.len(),
                self.bel_to_cell@.len() == old(self).bel_to_cell@.len(),
                self.journal_valid(journal@),
                Self::replay_undo(self.cell_to_bel@, self.bel_to_cell@, journal@)
                    == Self::replay_undo(old(self).cell_to_bel@, old(self).bel_to_cell@, old(journal)@),
            decreases journal@.len(),
        {
            let ghost prev_ops = journal@;
            let op = journal.pop().unwrap();
            proof {
                assert(journal@ == prev_ops.drop_last());
                assert(prev_ops[prev_ops.len() - 1] == op);
            }
            match op {
                UndoOp::RestoreMove { cell, prev_bel, new_bel } => {
                    self.bel_to_cell.set(new_bel.0 as usize, None);
                    self.cell_to_bel.set(cell.0 as usize, prev_bel);
                    if let Some(p) = prev_bel {
                        self.bel_to_cell.set(p.0 as usize, Some(cell));
                    }
                },
                UndoOp::RestoreSwap { a, b } => {
                    let bel_a = self.cell_to_bel[a.0 as usize].unwrap();
                    let bel_b = self.cell_to_bel[b.0 as usize].unwrap();
                    self.cell_to_bel.set(a.0 as usize, Some(bel_b));
                    self.cell_to_bel.set(b.0 as usize, Some(bel_a));
                    self.bel_to_cell.set(bel_a.0 as usize, Some(b));
                    self.bel_to_cell.set(bel_b.0 as usize, Some(a));
                },
            }
        }
    }
}

/// Mirrors `crates/siloom-place/src/state.rs::UndoJournal::commit` (source ecb9154c0244c283): finalizes all recorded moves and opens a
/// fresh empty journal without touching `PhysState`.
fn commit_journal(journal: &mut Vec<UndoOp>)
    ensures
        final(journal)@.len() == 0,
{
    journal.clear();
}

/// Models `UndoJournal::drop`'s contract: a journal must be committed or
/// rolled back (empty) before being dropped.
fn drop_journal(journal: Vec<UndoOp>)
    requires
        journal@.len() == 0,
{
}

fn verify_transactional_round_trip(
    st: &mut PhysState,
    c0: CellId,
    c1: CellId,
    b0: BelId,
    b1: BelId,
)
    requires
        old(st).well_formed(),
        (c0.0 as int) < old(st).cell_to_bel@.len(),
        (c1.0 as int) < old(st).cell_to_bel@.len(),
    ensures
        final(st).well_formed(),
        final(st).cell_to_bel@ == old(st).cell_to_bel@,
        final(st).bel_to_cell@ == old(st).bel_to_cell@,
{
    let mut journal: Vec<UndoOp> = Vec::new();
    let _ = st.place_cell(c0, b0, &mut journal);
    let _ = st.swap_cells(c0, c1, &mut journal);
    let _ = st.place_cell(c1, b1, &mut journal);
    st.rollback(&mut journal);
    drop_journal(journal);
}

fn verify_commit_then_rollback(
    st: &mut PhysState,
    c0: CellId,
    c1: CellId,
    b0: BelId,
    b1: BelId,
    b2: BelId,
)
    requires
        old(st).well_formed(),
        (c0.0 as int) < old(st).cell_to_bel@.len(),
        (c1.0 as int) < old(st).cell_to_bel@.len(),
    ensures
        final(st).well_formed(),
        final(st).cell_to_bel@.len() == old(st).cell_to_bel@.len(),
        final(st).bel_to_cell@.len() == old(st).bel_to_cell@.len(),
{
    let mut journal: Vec<UndoOp> = Vec::new();
    let _ = st.place_cell_permanent(c0, b0, Ghost(journal@));
    let _ = st.place_cell(c1, b1, &mut journal);
    let _ = st.swap_cells(c0, c1, &mut journal);
    commit_journal(&mut journal);
    let ghost committed_c2b = st.cell_to_bel@;
    let ghost committed_b2c = st.bel_to_cell@;
    let _ = st.place_cell(c0, b2, &mut journal);
    let _ = st.swap_cells(c0, c1, &mut journal);
    let _ = st.place_cell(c1, b0, &mut journal);
    st.rollback(&mut journal);
    assert(st.cell_to_bel@ == committed_c2b);
    assert(st.bel_to_cell@ == committed_b2c);
    drop_journal(journal);
}

fn main() {}

} // verus!
