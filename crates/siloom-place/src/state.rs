//! Dense placement state and transactional updates.

use siloom_ir::{CellId, Netlist};
use siloom_physdb::{BelId, DeviceView, PlacedRouted};
use std::collections::BTreeMap;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum PlaceError {
    #[error("insufficient BELs of kind `{kind}` (need {need}, available {avail})")]
    InsufficientBels {
        kind: String,
        need: usize,
        avail: usize,
    },
    #[error("BEL {bel:?} is already occupied by cell {occupant:?}")]
    BelOccupied { bel: BelId, occupant: CellId },
    #[error("BEL {0:?} is out of range")]
    InvalidBel(BelId),
    #[error("cannot swap unplaced cell {0:?}")]
    UnplacedCell(CellId),
}

#[derive(Debug, Clone, Copy)]
enum UndoOp {
    RestoreMove {
        cell: CellId,
        prev_bel: Option<BelId>,
        new_bel: BelId,
    },
    RestoreSwap {
        a: CellId,
        b: CellId,
    },
}

/// Lightweight transactional journal for microsecond physical-synthesis moves.
///
/// Must be finalized with [`Self::commit`] or undone via [`PhysState::rollback`]
/// before being dropped; dropping a non-empty journal triggers a debug assertion.
#[must_use]
#[derive(Debug, Default)]
pub struct UndoJournal {
    ops: Vec<UndoOp>,
}

impl Drop for UndoJournal {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            debug_assert!(
                self.ops.is_empty(),
                "UndoJournal dropped with {} uncommitted/unrolled-back move(s)",
                self.ops.len()
            );
        }
    }
}

impl UndoJournal {
    /// Finalize all recorded moves so subsequent rollbacks will not undo them.
    pub fn commit(&mut self) {
        self.ops.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.ops.is_empty()
    }
}

/// Mutable placement state backed by dense vectors (SoA-friendly) with
/// atomic moves, swaps, and exact rollback support.
///
/// The bijection between `cell_to_bel` and `bel_to_cell` is encapsulated:
/// external code can only read via accessors and mutate through transactional
/// methods.
#[derive(Debug, Clone)]
pub struct PhysState {
    cell_to_bel: Vec<Option<BelId>>,
    bel_to_cell: Vec<Option<CellId>>,
    revision: u64,
}

impl PhysState {
    pub fn new(num_cells: usize, num_bels: usize) -> Self {
        Self {
            cell_to_bel: vec![None; num_cells],
            bel_to_cell: vec![None; num_bels],
            revision: 0,
        }
    }

    #[inline]
    pub fn bel_of(&self, cell: CellId) -> Option<BelId> {
        self.cell_to_bel.get(cell.0 as usize).copied().flatten()
    }

    #[inline]
    pub fn cell_at(&self, bel: BelId) -> Option<CellId> {
        self.bel_to_cell.get(bel.0 as usize).copied().flatten()
    }

    #[inline]
    pub fn cell_to_bel(&self) -> &[Option<BelId>] {
        &self.cell_to_bel
    }

    #[inline]
    pub fn bel_to_cell(&self) -> &[Option<CellId>] {
        &self.bel_to_cell
    }

    #[inline]
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// Copy the full placement bijection from `other` into `self` without
    /// reallocating. Validates matching dimensions before mutating either map.
    pub fn restore_from(&mut self, other: &Self) {
        assert_eq!(
            self.cell_to_bel.len(),
            other.cell_to_bel.len(),
            "PhysState::restore_from cell_to_bel length mismatch"
        );
        assert_eq!(
            self.bel_to_cell.len(),
            other.bel_to_cell.len(),
            "PhysState::restore_from bel_to_cell length mismatch"
        );
        self.cell_to_bel.copy_from_slice(&other.cell_to_bel);
        self.bel_to_cell.copy_from_slice(&other.bel_to_cell);
        self.revision += 1;
    }

    /// Verify that `cell_to_bel` and `bel_to_cell` form an exact partial bijection.
    pub fn check_bijection(&self) -> bool {
        for (ci, &bel_opt) in self.cell_to_bel.iter().enumerate() {
            if let Some(bel) = bel_opt
                && self.bel_to_cell.get(bel.0 as usize).copied().flatten()
                    != Some(CellId(ci as u32))
            {
                return false;
            }
        }
        for (bi, &cell_opt) in self.bel_to_cell.iter().enumerate() {
            if let Some(cell) = cell_opt
                && self.cell_to_bel.get(cell.0 as usize).copied().flatten()
                    != Some(BelId(bi as u32))
            {
                return false;
            }
        }
        true
    }

    /// Atomically place `cell` onto an unoccupied `bel`, recording the move in
    /// `journal` for exact rollback. Rejects occupied BELs before mutating any state.
    pub fn place_cell(
        &mut self,
        cell: CellId,
        bel: BelId,
        journal: &mut UndoJournal,
    ) -> Result<(), PlaceError> {
        let prev_bel = self.place_cell_inner(cell, bel)?;
        if prev_bel != Some(bel) {
            journal.ops.push(UndoOp::RestoreMove {
                cell,
                prev_bel,
                new_bel: bel,
            });
        }
        Ok(())
    }

    /// Permanently place `cell` onto an unoccupied `bel` without journaling
    /// (for initial fixed-BEL placement before speculative search begins).
    pub fn place_cell_permanent(&mut self, cell: CellId, bel: BelId) -> Result<(), PlaceError> {
        self.place_cell_inner(cell, bel).map(|_| ())
    }

    fn place_cell_inner(&mut self, cell: CellId, bel: BelId) -> Result<Option<BelId>, PlaceError> {
        let Some(&occupant) = self.bel_to_cell.get(bel.0 as usize) else {
            return Err(PlaceError::InvalidBel(bel));
        };
        if let Some(occ) = occupant {
            if occ != cell {
                return Err(PlaceError::BelOccupied { bel, occupant: occ });
            }
            return Ok(Some(bel));
        }
        let prev_bel = self.cell_to_bel[cell.0 as usize];
        if let Some(old_bel) = prev_bel {
            self.bel_to_cell[old_bel.0 as usize] = None;
        }
        self.cell_to_bel[cell.0 as usize] = Some(bel);
        self.bel_to_cell[bel.0 as usize] = Some(cell);
        self.revision += 1;
        Ok(prev_bel)
    }

    /// Atomically swap the BEL assignments of two placed cells, recording the
    /// swap in `journal`.
    pub fn swap_cells(
        &mut self,
        a: CellId,
        b: CellId,
        journal: &mut UndoJournal,
    ) -> Result<(), PlaceError> {
        if self.swap_cells_inner(a, b)? {
            journal.ops.push(UndoOp::RestoreSwap { a, b });
        }
        Ok(())
    }

    fn swap_cells_inner(&mut self, a: CellId, b: CellId) -> Result<bool, PlaceError> {
        if a == b {
            return Ok(false);
        }
        let bel_a = self.cell_to_bel[a.0 as usize].ok_or(PlaceError::UnplacedCell(a))?;
        let bel_b = self.cell_to_bel[b.0 as usize].ok_or(PlaceError::UnplacedCell(b))?;
        self.cell_to_bel[a.0 as usize] = Some(bel_b);
        self.cell_to_bel[b.0 as usize] = Some(bel_a);
        self.bel_to_cell[bel_a.0 as usize] = Some(b);
        self.bel_to_cell[bel_b.0 as usize] = Some(a);
        self.revision += 1;
        Ok(true)
    }

    /// Roll back all moves recorded in `journal` in exact reverse order.
    pub fn rollback(&mut self, journal: &mut UndoJournal) {
        while let Some(op) = journal.ops.pop() {
            match op {
                UndoOp::RestoreMove {
                    cell,
                    prev_bel,
                    new_bel,
                } => {
                    self.bel_to_cell[new_bel.0 as usize] = None;
                    self.cell_to_bel[cell.0 as usize] = prev_bel;
                    if let Some(p) = prev_bel {
                        self.bel_to_cell[p.0 as usize] = Some(cell);
                    }
                    self.revision += 1;
                }
                UndoOp::RestoreSwap { a, b } => {
                    let _ = self.swap_cells_inner(a, b);
                }
            }
        }
    }

    pub fn to_placed_routed(&self) -> PlacedRouted {
        let mut map = BTreeMap::new();
        for (idx, bel) in self.cell_to_bel.iter().enumerate() {
            if let Some(b) = bel {
                map.insert(CellId(idx as u32), *b);
            }
        }
        PlacedRouted {
            cell_to_bel: map,
            net_pips: BTreeMap::new(),
        }
    }

    /// Half-perimeter wirelength of the current placement (see [`siloom_physdb::hpwl`]).
    pub fn hpwl(&self, db: &dyn DeviceView, netlist: &Netlist) -> u64 {
        siloom_physdb::hpwl(db, netlist, |cell| self.cell_to_bel[cell.0 as usize])
    }
}
