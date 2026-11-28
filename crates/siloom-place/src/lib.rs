//! Placement state (`PhysState`) with atomic moves & swaps, transactional
//! [`UndoJournal`], CPU/GPU solver seam traits, and a deterministic baseline placer.

use siloom_ir::{CellId, Netlist};
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, PlacedRouted};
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
                if let Some(bel) = self.cell_to_bel[cell.0 as usize] {
                    if let Some(c) = db.bel_coord(bel) {
                        min_x = min_x.min(c.x);
                        max_x = max_x.max(c.x);
                        min_y = min_y.min(c.y);
                        max_y = max_y.max(c.y);
                        count += 1;
                    }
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

/// Pluggable density-gradient solver seam (CPU SIMD reference or GPU `wgpu`/CUDA).
pub trait DensitySolver: Send + Sync {
    fn compute_density_grad(&self, xs: &[f32], ys: &[f32], grad_x: &mut [f32], grad_y: &mut [f32]);
}

/// Pluggable wirelength-gradient solver seam.
pub trait WirelengthGrad: Send + Sync {
    fn compute_wl_grad(&self, xs: &[f32], ys: &[f32], grad_x: &mut [f32], grad_y: &mut [f32]);
}

/// Placer interface.
pub trait Placer: Send + Sync {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
    ) -> Result<PhysState, PlaceError>;
}

/// Deterministic Gate-0 baseline placer honoring fixed BELs.
#[derive(Debug, Default)]
pub struct BaselinePlacer;

impl Placer for BaselinePlacer {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        _seed: u64,
    ) -> Result<PhysState, PlaceError> {
        let netlist = &packed.netlist;
        let mut state = PhysState::new(netlist.cells.len(), db.num_bels());

        // 1. Place fixed BEL locks first.
        let mut partial_map: BTreeMap<CellId, BelId> = BTreeMap::new();
        for (&cell, &bel) in &packed.fixed_bels {
            state.place_cell(cell, bel, None)?;
            partial_map.insert(cell, bel);
        }

        // Build `(x, y, z, kind) -> BelId` lookup for O(1) cluster placement.
        let mut bel_by_loc: std::collections::HashMap<(u16, u16, u16, &str), BelId> =
            std::collections::HashMap::new();
        for idx in 0..db.num_bels() {
            let bid = BelId(idx as u32);
            if let (Some(c), Some(z), Some(k)) = (db.bel_coord(bid), db.bel_z(bid), db.bel_kind(bid))
            {
                bel_by_loc.insert((c.x, c.y, z, k), bid);
            }
        }

        // 2. Place relative placement clusters (e.g. carry chains) atomically,
        //    honoring any fixed BEL locks on the root or members.
        for cluster in &packed.clusters {
            let root_kind = netlist
                .interner
                .resolve(netlist.cells[cluster.root.0 as usize].kind);
            let mut placed_cluster = false;

            'candidate: for idx in 0..db.num_bels() {
                let root_bel = BelId(idx as u32);
                if let Some(&locked) = packed.fixed_bels.get(&cluster.root) {
                    if locked != root_bel {
                        continue;
                    }
                }
                if let Some(occ) = state.bel_to_cell[idx] {
                    if occ != cluster.root {
                        continue;
                    }
                }
                let Some(bk) = db.bel_kind(root_bel) else {
                    continue;
                };
                if !arch.bel_accepts_cell(bk, root_kind) {
                    continue;
                }
                let (Some(rc), Some(rz)) = (db.bel_coord(root_bel), db.bel_z(root_bel)) else {
                    continue;
                };
                if let Some(req_z) = cluster.require_root_z {
                    if rz != req_z {
                        continue;
                    }
                }

                // Resolve all member BELs relative to `(rc.x, rc.y, rz)`.
                let mut assignments: Vec<(CellId, BelId)> =
                    Vec::with_capacity(1 + cluster.members.len());
                assignments.push((cluster.root, root_bel));
                let mut used_in_cand = std::collections::HashSet::new();
                used_in_cand.insert(root_bel);

                for &(m_cell, dx, dy, dz) in &cluster.members {
                    let tx = rc.x as i32 + dx as i32;
                    let ty = rc.y as i32 + dy as i32;
                    let tz = rz as i32 + dz as i32;
                    if tx < 0 || ty < 0 || tz < 0 {
                        continue 'candidate;
                    }
                    let m_kind = netlist
                        .interner
                        .resolve(netlist.cells[m_cell.0 as usize].kind);
                    let Some(&m_bel) =
                        bel_by_loc.get(&(tx as u16, ty as u16, tz as u16, m_kind))
                    else {
                        continue 'candidate;
                    };
                    if let Some(&locked) = packed.fixed_bels.get(&m_cell) {
                        if locked != m_bel {
                            continue 'candidate;
                        }
                    }
                    if let Some(occ) = state.bel_to_cell[m_bel.0 as usize] {
                        if occ != m_cell {
                            continue 'candidate;
                        }
                    }
                    if !used_in_cand.insert(m_bel) {
                        continue 'candidate;
                    }
                    assignments.push((m_cell, m_bel));
                }

                // Check architecture legality on the whole cluster.
                let mut inserted_keys = Vec::new();
                for &(c, b) in &assignments {
                    if !partial_map.contains_key(&c) {
                        partial_map.insert(c, b);
                        inserted_keys.push(c);
                    }
                }
                if arch.check_placement_legality(db, packed, &partial_map).is_ok() {
                    for &(c, b) in &assignments {
                        if state.cell_to_bel[c.0 as usize].is_none() {
                            state.place_cell(c, b, None)?;
                        }
                    }
                    placed_cluster = true;
                    break;
                } else {
                    for c in inserted_keys {
                        partial_map.remove(&c);
                    }
                }
            }

            if !placed_cluster {
                return Err(PlaceError::InsufficientBels {
                    kind: format!("cluster({root_kind}, len={})", 1 + cluster.members.len()),
                    need: 1 + cluster.members.len(),
                    avail: 0,
                });
            }
        }

        // 3. Deterministic legal assignment for remaining unclustered cells.
        for cell in &netlist.cells {
            if state.cell_to_bel[cell.id.0 as usize].is_some() {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            let mut chosen = None;
            for idx in 0..db.num_bels() {
                let bid = BelId(idx as u32);
                if state.bel_to_cell[idx].is_none()
                    && db
                        .bel_kind(bid)
                        .is_some_and(|bk| arch.bel_accepts_cell(bk, kind))
                {
                    partial_map.insert(cell.id, bid);
                    if arch.check_placement_legality(db, packed, &partial_map).is_ok() {
                        chosen = Some(bid);
                        break;
                    }
                    partial_map.remove(&cell.id);
                }
            }
            let bel = chosen.ok_or_else(|| PlaceError::InsufficientBels {
                kind: kind.to_owned(),
                need: 1,
                avail: 0,
            })?;
            state.place_cell(cell.id, bel, None)?;
        }

        Ok(state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn occupied_move_is_rejected_and_swap_rollback_is_exact() {
        let mut state = PhysState::new(2, 4);
        state.place_cell(CellId(0), BelId(0), None).unwrap();
        state.place_cell(CellId(1), BelId(1), None).unwrap();

        let err = state.place_cell(CellId(0), BelId(1), None).unwrap_err();
        assert!(matches!(err, PlaceError::BelOccupied { .. }));

        let snap_c = state.cell_to_bel.clone();
        let snap_b = state.bel_to_cell.clone();

        let mut j = UndoJournal::default();
        state.swap_cells(CellId(0), CellId(1), Some(&mut j)).unwrap();
        state.place_cell(CellId(0), BelId(3), Some(&mut j)).unwrap();
        state.rollback(&mut j);

        assert_eq!(state.cell_to_bel, snap_c);
        assert_eq!(state.bel_to_cell, snap_b);
    }
}
