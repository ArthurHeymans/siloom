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
#[derive(Debug, Default)]
pub struct UndoJournal {
    ops: Vec<UndoOp>,
}

impl UndoJournal {
    pub(crate) fn clear(&mut self) {
        self.ops.clear();
    }
}

/// Mutable placement state backed by dense vectors (SoA-friendly) with
/// atomic moves, swaps, and exact rollback support.
#[derive(Debug, Clone)]
pub struct PhysState {
    pub cell_to_bel: Vec<Option<BelId>>,
    pub bel_to_cell: Vec<Option<CellId>>,
    pub revision: u64,
}

impl PhysState {
    pub fn new(num_cells: usize, num_bels: usize) -> Self {
        Self {
            cell_to_bel: vec![None; num_cells],
            bel_to_cell: vec![None; num_bels],
            revision: 0,
        }
    }

    /// Atomically place `cell` onto an unoccupied `bel`. Rejects occupied BELs
    /// before mutating any state.
    pub fn place_cell(
        &mut self,
        cell: CellId,
        bel: BelId,
        journal: Option<&mut UndoJournal>,
    ) -> Result<(), PlaceError> {
        let Some(&occupant) = self.bel_to_cell.get(bel.0 as usize) else {
            return Err(PlaceError::InvalidBel(bel));
        };
        if let Some(occ) = occupant {
            if occ != cell {
                return Err(PlaceError::BelOccupied { bel, occupant: occ });
            }
            return Ok(());
        }
        let prev_bel = self.cell_to_bel[cell.0 as usize];
        if let Some(old_bel) = prev_bel {
            self.bel_to_cell[old_bel.0 as usize] = None;
        }
        self.cell_to_bel[cell.0 as usize] = Some(bel);
        self.bel_to_cell[bel.0 as usize] = Some(cell);
        self.revision += 1;
        if let Some(j) = journal {
            j.ops.push(UndoOp::RestoreMove {
                cell,
                prev_bel,
                new_bel: bel,
            });
        }
        Ok(())
    }

    /// Atomically swap the BEL assignments of two placed cells.
    pub fn swap_cells(
        &mut self,
        a: CellId,
        b: CellId,
        journal: Option<&mut UndoJournal>,
    ) -> Result<(), PlaceError> {
        if a == b {
            return Ok(());
        }
        let bel_a = self.cell_to_bel[a.0 as usize].ok_or(PlaceError::UnplacedCell(a))?;
        let bel_b = self.cell_to_bel[b.0 as usize].ok_or(PlaceError::UnplacedCell(b))?;
        self.cell_to_bel[a.0 as usize] = Some(bel_b);
        self.cell_to_bel[b.0 as usize] = Some(bel_a);
        self.bel_to_cell[bel_a.0 as usize] = Some(b);
        self.bel_to_cell[bel_b.0 as usize] = Some(a);
        self.revision += 1;
        if let Some(j) = journal {
            j.ops.push(UndoOp::RestoreSwap { a, b });
        }
        Ok(())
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
                    let _ = self.swap_cells(a, b, None);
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

    /// Compute Half-Perimeter Wirelength (HPWL) across all multi-pin nets.
    pub fn hpwl(&self, db: &dyn DeviceView, netlist: &Netlist) -> u64 {
        let mut total = 0u64;
        for net in &netlist.nets {
            let mut min_x = u16::MAX;
            let mut max_x = 0u16;
            let mut min_y = u16::MAX;
            let mut max_y = 0u16;
            let mut count = 0usize;

            let mut visit = |cell: CellId| {
                if let Some(c) = self.cell_to_bel[cell.0 as usize].and_then(|b| db.bel_coord(b)) {
                    min_x = min_x.min(c.x);
                    max_x = max_x.max(c.x);
                    min_y = min_y.min(c.y);
                    max_y = max_y.max(c.y);
                    count += 1;
                }
            };

            if let Some(drv) = &net.driver {
                visit(drv.cell);
            }
            for u in &net.users {
                visit(u.cell);
            }
            if count >= 2 {
                total += (max_x - min_x) as u64 + (max_y - min_y) as u64;
            }
        }
        total
    }
}
