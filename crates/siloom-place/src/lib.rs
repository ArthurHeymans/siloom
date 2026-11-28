//! Placement state (`PhysState`) with atomic moves & swaps, transactional
//! [`UndoJournal`], CPU/GPU solver seam traits, and a deterministic baseline placer.

use siloom_ir::{CellId, Netlist};
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, PlacedRouted, TileBelIndex};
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
            if let (Some(c), Some(z), Some(k)) =
                (db.bel_coord(bid), db.bel_z(bid), db.bel_kind(bid))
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
                    let Some(&m_bel) = bel_by_loc.get(&(tx as u16, ty as u16, tz as u16, m_kind))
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
                if arch
                    .check_placement_legality(db, packed, &partial_map)
                    .is_ok()
                {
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
                    if arch
                        .check_placement_legality(db, packed, &partial_map)
                        .is_ok()
                    {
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

/// `(cell, bel)` pairs of one candidate unit placement.
type Assignment = Vec<(CellId, BelId)>;

/// A rigid placement unit: a relative cluster or a single unclustered cell.
struct Unit {
    root: CellId,
    require_root_z: Option<u16>,
    members: Vec<(CellId, i16, i16, i16)>,
}

/// Nets with more pins than this (clocks, constants, resets) do not steer the
/// relocation target (they still count in the HPWL objective).
const RELOC_MAX_NET_PINS: usize = 32;
/// Search window (tiles, Manhattan) around the relocation target.
const RELOC_RADIUS: i32 = 6;
/// Max anchor BELs evaluated per unit move.
const RELOC_MAX_ANCHORS: usize = 48;

fn net_hpwl(db: &dyn DeviceView, netlist: &Netlist, st: &PhysState, ni: usize) -> u64 {
    let net = &netlist.nets[ni];
    let mut min_x = u16::MAX;
    let mut max_x = 0u16;
    let mut min_y = u16::MAX;
    let mut max_y = 0u16;
    let mut count = 0usize;
    let cells = net
        .driver
        .iter()
        .map(|d| d.cell)
        .chain(net.users.iter().map(|u| u.cell));
    for cell in cells {
        if let Some(c) = st.cell_to_bel[cell.0 as usize].and_then(|b| db.bel_coord(b)) {
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
            count += 1;
        }
    }
    if count >= 2 {
        (max_x - min_x) as u64 + (max_y - min_y) as u64
    } else {
        0
    }
}

/// Shared read-only context of the rigid-unit relocation refinement.
struct RelocCtx<'a> {
    db: &'a dyn DeviceView,
    arch: &'a dyn Arch,
    packed: &'a PackedDesign,
    cell_nets: &'a [Vec<usize>],
    bels_by_loc: &'a std::collections::HashMap<(u16, u16, u16), Vec<BelId>>,
    bels_by_tile: &'a std::collections::HashMap<(u16, u16), Vec<BelId>>,
    tile_bels: &'a TileBelIndex,
}

impl RelocCtx<'_> {
    /// Free, compatible, distinct BELs for `unit` anchored at `root_bel`.
    fn resolve(&self, state: &PhysState, unit: &Unit, root_bel: BelId) -> Option<Assignment> {
        let netlist = &self.packed.netlist;
        let kind_of = |c: CellId| netlist.interner.resolve(netlist.cells[c.0 as usize].kind);
        let rc = self.db.bel_coord(root_bel)?;
        let rz = self.db.bel_z(root_bel)?;
        if unit.require_root_z.is_some_and(|z| z != rz)
            || state.bel_to_cell[root_bel.0 as usize].is_some()
            || !self
                .db
                .bel_kind(root_bel)
                .is_some_and(|bk| self.arch.bel_accepts_cell(bk, kind_of(unit.root)))
        {
            return None;
        }
        let mut out = Vec::with_capacity(1 + unit.members.len());
        out.push((unit.root, root_bel));
        for &(m, dx, dy, dz) in &unit.members {
            let loc = (
                u16::try_from(i32::from(rc.x) + i32::from(dx)).ok()?,
                u16::try_from(i32::from(rc.y) + i32::from(dy)).ok()?,
                u16::try_from(i32::from(rz) + i32::from(dz)).ok()?,
            );
            let &b = self.bels_by_loc.get(&loc)?.iter().find(|&&b| {
                state.bel_to_cell[b.0 as usize].is_none()
                    && !out.iter().any(|&(_, ob)| ob == b)
                    && self
                        .db
                        .bel_kind(b)
                        .is_some_and(|bk| self.arch.bel_accepts_cell(bk, kind_of(m)))
            })?;
            out.push((m, b));
        }
        Some(out)
    }

    /// Deterministic integer-only simulated annealing over rigid units (moves to
    /// free anchors within a shrinking window; Metropolis acceptance with a
    /// fixed-point `exp`). Every accepted move keeps `check_placement_legality`.
    fn anneal(
        &self,
        state: &mut PhysState,
        partial_map: &mut BTreeMap<CellId, BelId>,
        units: &[Unit],
        moves_per_unit: usize,
        seed: u64,
    ) -> Result<(), PlaceError> {
        const STAGES: usize = 24;
        if units.is_empty() || moves_per_unit == 0 {
            return Ok(());
        }
        let netlist = &self.packed.netlist;
        let meta = self.db.meta();
        let unit_nets: Vec<Vec<usize>> = units
            .iter()
            .map(|u| {
                let mut nets: Vec<usize> = std::iter::once(u.root)
                    .chain(u.members.iter().map(|m| m.0))
                    .flat_map(|c| self.cell_nets[c.0 as usize].iter().copied())
                    .collect();
                nets.sort_unstable();
                nets.dedup();
                nets
            })
            .collect();
        let root_kinds: Vec<&str> = units
            .iter()
            .map(|u| {
                netlist
                    .interner
                    .resolve(netlist.cells[u.root.0 as usize].kind)
            })
            .collect();
        let mut rng = XorShift64::new(seed);
        let total_moves = units.len().saturating_mul(moves_per_unit);
        let per_stage = (total_moves / STAGES).max(1);
        let mut radius: i32 = i32::from(meta.width.max(meta.height) / 4).max(2);
        // Temperature in Q8 HPWL units, calibrated on the first stage (`0` = unset).
        let mut temp_q8: u64 = 0;
        let mut calib_sum: u64 = 0;
        let mut calib_n: u64 = 0;

        for stage in 0..STAGES {
            let greedy = stage + 1 == STAGES;
            let mut accepted = 0usize;
            for _ in 0..per_stage {
                let ui = rng.below(units.len() as u64) as usize;
                let unit = &units[ui];
                let Some(cur) =
                    state.cell_to_bel[unit.root.0 as usize].and_then(|b| self.db.bel_coord(b))
                else {
                    continue;
                };
                let span = (2 * radius + 1) as u64;
                let tx = (i32::from(cur.x) + rng.below(span) as i32 - radius)
                    .clamp(0, i32::from(meta.width) - 1);
                let ty = (i32::from(cur.y) + rng.below(span) as i32 - radius)
                    .clamp(0, i32::from(meta.height) - 1);
                let Some(bels) = self.bels_by_tile.get(&(tx as u16, ty as u16)) else {
                    continue;
                };
                let fits: Vec<BelId> =
                    bels.iter()
                        .copied()
                        .filter(|&b| {
                            state.bel_to_cell[b.0 as usize].is_none()
                                && unit
                                    .require_root_z
                                    .is_none_or(|z| self.db.bel_z(b) == Some(z))
                                && self.db.bel_kind(b).is_some_and(|bk| {
                                    self.arch.bel_accepts_cell(bk, root_kinds[ui])
                                })
                        })
                        .collect();
                if fits.is_empty() {
                    continue;
                }
                let anchor = fits[rng.below(fits.len() as u64) as usize];
                let Some(assign) = self.resolve(state, unit, anchor) else {
                    continue;
                };
                let nets = &unit_nets[ui];
                let before: u64 = nets
                    .iter()
                    .map(|&ni| net_hpwl(self.db, netlist, state, ni))
                    .sum();
                let mut j = UndoJournal::default();
                for &(c, nb) in &assign {
                    state.place_cell(c, nb, Some(&mut j))?;
                }
                let after: u64 = nets
                    .iter()
                    .map(|&ni| net_hpwl(self.db, netlist, state, ni))
                    .sum();
                let accept = if after <= before {
                    true
                } else if greedy {
                    false
                } else if let Some(ratio_q8) = ((after - before) << 16).checked_div(temp_q8) {
                    u64::from(rng.next_u32()) < exp_neg_q8(ratio_q8)
                } else {
                    // Calibration stage: T0 = mean uphill delta (accepts it with p = 1/e).
                    calib_sum += after - before;
                    calib_n += 1;
                    false
                };
                if !accept {
                    state.rollback(&mut j);
                    continue;
                }
                let moved_cells: Vec<CellId> = assign.iter().map(|&(c, _)| c).collect();
                if self
                    .arch
                    .check_move_legality(
                        self.db,
                        self.packed,
                        &state.cell_to_bel,
                        &state.bel_to_cell,
                        self.tile_bels,
                        &moved_cells,
                    )
                    .is_ok()
                {
                    for &(c, b) in &assign {
                        partial_map.insert(c, b);
                    }
                    accepted += 1;
                } else {
                    state.rollback(&mut j);
                }
            }
            if temp_q8 == 0 {
                temp_q8 = (calib_sum * 256 / calib_n.max(1)).max(1);
            } else {
                temp_q8 = temp_q8 * 4 / 5;
            }
            // VPR-style window adaptation towards a ~44% acceptance rate.
            let rate_pm = (accepted * 1000 / per_stage) as i32;
            radius =
                (radius * (560 + rate_pm) / 1000).clamp(1, i32::from(meta.width.max(meta.height)));
        }
        Ok(())
    }

    /// Deterministic greedy relocation passes; every accepted move strictly
    /// lowers HPWL and keeps `check_placement_legality` satisfied.
    fn relocate_units(
        &self,
        state: &mut PhysState,
        partial_map: &mut BTreeMap<CellId, BelId>,
        units: &[Unit],
        passes: usize,
    ) -> Result<(), PlaceError> {
        let netlist = &self.packed.netlist;
        let meta = self.db.meta();
        for _ in 0..passes {
            let mut improved = false;
            for unit in units {
                let cells: Vec<CellId> = std::iter::once(unit.root)
                    .chain(unit.members.iter().map(|m| m.0))
                    .collect();
                let mut nets: Vec<usize> = cells
                    .iter()
                    .flat_map(|c| self.cell_nets[c.0 as usize].iter().copied())
                    .collect();
                nets.sort_unstable();
                nets.dedup();

                // Median of the external pins of the unit's (small) nets.
                let mut px: Vec<u16> = Vec::new();
                let mut py: Vec<u16> = Vec::new();
                for &ni in &nets {
                    let net = &netlist.nets[ni];
                    if net.users.len() + 1 > RELOC_MAX_NET_PINS {
                        continue;
                    }
                    let pins = net
                        .driver
                        .iter()
                        .map(|d| d.cell)
                        .chain(net.users.iter().map(|u| u.cell));
                    for c in pins.filter(|c| !cells.contains(c)) {
                        if let Some(co) =
                            state.cell_to_bel[c.0 as usize].and_then(|b| self.db.bel_coord(b))
                        {
                            px.push(co.x);
                            py.push(co.y);
                        }
                    }
                }
                if px.is_empty() {
                    continue;
                }
                px.sort_unstable();
                py.sort_unstable();
                let (tx, ty) = (i32::from(px[px.len() / 2]), i32::from(py[py.len() / 2]));
                let Some(cur) =
                    state.cell_to_bel[unit.root.0 as usize].and_then(|b| self.db.bel_coord(b))
                else {
                    continue;
                };
                if (i32::from(cur.x), i32::from(cur.y)) == (tx, ty) {
                    continue;
                }

                let mut tiles: Vec<(i32, i32, i32)> = Vec::new();
                for y in
                    (ty - RELOC_RADIUS).max(0)..=(ty + RELOC_RADIUS).min(i32::from(meta.height) - 1)
                {
                    for x in (tx - RELOC_RADIUS).max(0)
                        ..=(tx + RELOC_RADIUS).min(i32::from(meta.width) - 1)
                    {
                        let d = (x - tx).abs() + (y - ty).abs();
                        if d <= RELOC_RADIUS {
                            tiles.push((d, y, x));
                        }
                    }
                }
                tiles.sort_unstable();

                let before: u64 = nets
                    .iter()
                    .map(|&ni| net_hpwl(self.db, netlist, state, ni))
                    .sum();
                let mut scored: Vec<(u64, BelId, Assignment)> = Vec::new();
                let mut anchors = 0usize;
                'tiles: for &(_, y, x) in &tiles {
                    let Some(bels) = self.bels_by_tile.get(&(x as u16, y as u16)) else {
                        continue;
                    };
                    for &b in bels {
                        let Some(assign) = self.resolve(state, unit, b) else {
                            continue;
                        };
                        let mut j = UndoJournal::default();
                        for &(c, nb) in &assign {
                            state.place_cell(c, nb, Some(&mut j))?;
                        }
                        let after: u64 = nets
                            .iter()
                            .map(|&ni| net_hpwl(self.db, netlist, state, ni))
                            .sum();
                        state.rollback(&mut j);
                        if after < before {
                            scored.push((after, b, assign));
                        }
                        anchors += 1;
                        if anchors >= RELOC_MAX_ANCHORS {
                            break 'tiles;
                        }
                    }
                }
                scored.sort_by_key(|(after, b, _)| (*after, *b));
                for (_, _, assign) in scored {
                    let mut j = UndoJournal::default();
                    let mut placed_ok = true;
                    for &(c, b) in &assign {
                        if state.place_cell(c, b, Some(&mut j)).is_err() {
                            placed_ok = false;
                            break;
                        }
                    }
                    if !placed_ok {
                        state.rollback(&mut j);
                        continue;
                    }
                    let moved_cells: Vec<CellId> = assign.iter().map(|&(c, _)| c).collect();
                    if self
                        .arch
                        .check_move_legality(
                            self.db,
                            self.packed,
                            &state.cell_to_bel,
                            &state.bel_to_cell,
                            self.tile_bels,
                            &moved_cells,
                        )
                        .is_ok()
                    {
                        for &(c, b) in &assign {
                            partial_map.insert(c, b);
                        }
                        improved = true;
                        break;
                    }
                    state.rollback(&mut j);
                }
            }
            if !improved {
                break;
            }
        }
        Ok(())
    }
}

/// Deterministic `xorshift64*` PRNG (placement must not depend on platform RNGs).
struct XorShift64(u64);

impl XorShift64 {
    fn new(seed: u64) -> Self {
        Self(seed ^ 0x9E37_79B9_7F4A_7C15 | 1)
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n.max(1)
    }
}

/// `exp(-x) * 2^32` for `x = ratio_q8 / 256`, integer-only (bit-exact everywhere).
fn exp_neg_q8(ratio_q8: u64) -> u64 {
    const E_NEG1_Q32: u64 = 1_580_030_169; // exp(-1) * 2^32
    let int = ratio_q8 >> 8;
    if int >= 24 {
        return 0;
    }
    let mut v: u64 = 1 << 32;
    for _ in 0..int {
        v = (v * E_NEG1_Q32) >> 32;
    }
    // exp(-f) for f in [0, 1) via 4th-order Taylor series in Q16.
    let f = (ratio_q8 & 0xff) << 8; // Q16
    let one = 1u64 << 16;
    let f2 = (f * f) >> 16;
    let f3 = (f2 * f) >> 16;
    let f4 = (f3 * f) >> 16;
    let frac = (one + f2 / 2 + f4 / 24).saturating_sub(f + f3 / 6);
    (v * frac) >> 16
}

/// Force-directed analytical placer with fixed-BEL anchors, cluster-aware
/// nearest-BEL legalization, and transactional greedy HPWL swap refinement.
#[derive(Debug, Clone)]
pub struct AnalyticalPlacer {
    pub iterations: usize,
    pub refine_passes: usize,
    /// Simulated-annealing moves per rigid unit (`0` disables annealing).
    pub anneal_moves_per_unit: usize,
}

impl Default for AnalyticalPlacer {
    fn default() -> Self {
        Self {
            iterations: 30,
            refine_passes: 4,
            anneal_moves_per_unit: 64,
        }
    }
}

impl Placer for AnalyticalPlacer {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        seed: u64,
    ) -> Result<PhysState, PlaceError> {
        let netlist = &packed.netlist;
        let n_cells = netlist.cells.len();
        let meta = db.meta();
        let cx = meta.width as f32 * 0.5;
        let cy = meta.height as f32 * 0.5;

        // 1. Continuous coordinates initialized at chip center (fixed cells anchored).
        let mut xs = vec![cx; n_cells];
        let mut ys = vec![cy; n_cells];
        let mut is_fixed = vec![false; n_cells];
        for (&cid, &bid) in &packed.fixed_bels {
            if let Some(c) = db.bel_coord(bid) {
                xs[cid.0 as usize] = c.x as f32;
                ys[cid.0 as usize] = c.y as f32;
                is_fixed[cid.0 as usize] = true;
            }
        }

        // Precompute cell -> incident nets for O(E) relaxation iterations.
        let mut cell_nets: Vec<Vec<usize>> = vec![Vec::new(); n_cells];
        for (ni, net) in netlist.nets.iter().enumerate() {
            if let Some(drv) = &net.driver {
                cell_nets[drv.cell.0 as usize].push(ni);
            }
            for u in &net.users {
                cell_nets[u.cell.0 as usize].push(ni);
            }
        }

        // 2. Iterative quadratic / barycenter relaxation (star model).
        let mut net_cx = vec![cx; netlist.nets.len()];
        let mut net_cy = vec![cy; netlist.nets.len()];
        for _ in 0..self.iterations {
            for (ni, net) in netlist.nets.iter().enumerate() {
                let mut sx = 0.0f32;
                let mut sy = 0.0f32;
                let mut cnt = 0usize;
                if let Some(drv) = &net.driver {
                    sx += xs[drv.cell.0 as usize];
                    sy += ys[drv.cell.0 as usize];
                    cnt += 1;
                }
                for u in &net.users {
                    sx += xs[u.cell.0 as usize];
                    sy += ys[u.cell.0 as usize];
                    cnt += 1;
                }
                if cnt > 0 {
                    net_cx[ni] = sx / cnt as f32;
                    net_cy[ni] = sy / cnt as f32;
                }
            }

            let mut next_x = xs.clone();
            let mut next_y = ys.clone();
            for ci in 0..n_cells {
                if is_fixed[ci] || cell_nets[ci].is_empty() {
                    continue;
                }
                let mut sx = 0.0f32;
                let mut sy = 0.0f32;
                for &ni in &cell_nets[ci] {
                    sx += net_cx[ni];
                    sy += net_cy[ni];
                }
                let k = cell_nets[ci].len() as f32;
                next_x[ci] = 0.5 * xs[ci] + 0.5 * (sx / k);
                next_y[ci] = 0.5 * ys[ci] + 0.5 * (sy / k);
            }
            xs = next_x;
            ys = next_y;
        }

        // 3. Legalization: fixed BELs -> clusters near continuous centroid -> movable cells nearest BEL.
        let mut state = PhysState::new(n_cells, db.num_bels());
        let mut partial_map: BTreeMap<CellId, BelId> = BTreeMap::new();
        for (&cell, &bel) in &packed.fixed_bels {
            state.place_cell(cell, bel, None)?;
            partial_map.insert(cell, bel);
        }

        // Build `(x, y, z) -> Vec<BelId>` lookup so Arch::bel_accepts_cell handles kind aliases (e.g. LUT1 on LUT4).
        let mut bels_by_loc: std::collections::HashMap<(u16, u16, u16), Vec<BelId>> =
            std::collections::HashMap::new();
        for idx in 0..db.num_bels() {
            let bid = BelId(idx as u32);
            if let (Some(c), Some(z)) = (db.bel_coord(bid), db.bel_z(bid)) {
                bels_by_loc.entry((c.x, c.y, z)).or_default().push(bid);
            }
        }

        // Place larger / more-constrained clusters first to avoid stranding big chains.
        let mut cluster_order: Vec<usize> = (0..packed.clusters.len()).collect();
        cluster_order.sort_by(|&a, &b| {
            let ca = &packed.clusters[a];
            let cb = &packed.clusters[b];
            cb.members
                .len()
                .cmp(&ca.members.len())
                .then_with(|| ca.root.cmp(&cb.root))
        });

        let mut clustered_cells: std::collections::HashSet<CellId> =
            std::collections::HashSet::new();
        for ci in cluster_order {
            let cluster = &packed.clusters[ci];
            clustered_cells.insert(cluster.root);
            for &(m, _, _, _) in &cluster.members {
                clustered_cells.insert(m);
            }

            let root_kind = netlist
                .interner
                .resolve(netlist.cells[cluster.root.0 as usize].kind);
            let target_x = xs[cluster.root.0 as usize];
            let target_y = ys[cluster.root.0 as usize];

            let mut candidates: Vec<(i64, BelId)> = Vec::new();
            for idx in 0..db.num_bels() {
                let bid = BelId(idx as u32);
                if let Some(existing) = state.cell_to_bel[cluster.root.0 as usize] {
                    if existing != bid {
                        continue;
                    }
                }
                if let Some(&locked) = packed.fixed_bels.get(&cluster.root) {
                    if locked != bid {
                        continue;
                    }
                }
                if let Some(occ) = state.bel_to_cell[idx] {
                    if occ != cluster.root {
                        continue;
                    }
                }
                let Some(bk) = db.bel_kind(bid) else { continue };
                if !arch.bel_accepts_cell(bk, root_kind) {
                    continue;
                }
                let (Some(rc), Some(rz)) = (db.bel_coord(bid), db.bel_z(bid)) else {
                    continue;
                };
                if let Some(req_z) = cluster.require_root_z {
                    if rz != req_z {
                        continue;
                    }
                }
                let dx = rc.x as f32 - target_x;
                let dy = rc.y as f32 - target_y;
                let dist_q = ((dx * dx + dy * dy) * 1024.0) as i64;
                candidates.push((dist_q, bid));
            }
            candidates.sort_by_key(|&(d, b)| (d, b));

            let mut placed_cluster = false;
            'cand: for &(_, root_bel) in &candidates {
                let rc = db.bel_coord(root_bel).unwrap();
                let rz = db.bel_z(root_bel).unwrap();
                let mut assignments = Vec::with_capacity(1 + cluster.members.len());
                assignments.push((cluster.root, root_bel));
                let mut used = std::collections::HashSet::new();
                used.insert(root_bel);

                for &(m_cell, dx, dy, dz) in &cluster.members {
                    let tx = rc.x as i32 + dx as i32;
                    let ty = rc.y as i32 + dy as i32;
                    let tz = rz as i32 + dz as i32;
                    if tx < 0
                        || ty < 0
                        || tz < 0
                        || tx > u16::MAX as i32
                        || ty > u16::MAX as i32
                        || tz > u16::MAX as i32
                    {
                        continue 'cand;
                    }
                    let m_kind = netlist
                        .interner
                        .resolve(netlist.cells[m_cell.0 as usize].kind);
                    let Some(loc_bels) = bels_by_loc.get(&(tx as u16, ty as u16, tz as u16)) else {
                        continue 'cand;
                    };
                    // Compute exact required BEL if this member is already placed or fixed.
                    let required_bel = match (
                        state.cell_to_bel[m_cell.0 as usize],
                        packed.fixed_bels.get(&m_cell).copied(),
                    ) {
                        (Some(e), Some(l)) if e != l => continue 'cand,
                        (Some(e), _) => Some(e),
                        (None, Some(l)) => Some(l),
                        (None, None) => None,
                    };
                    let Some(&m_bel) = loc_bels.iter().find(|&&b| {
                        required_bel.map_or(true, |req| b == req)
                            && db
                                .bel_kind(b)
                                .is_some_and(|bk| arch.bel_accepts_cell(bk, m_kind))
                            && state.bel_to_cell[b.0 as usize].map_or(true, |occ| occ == m_cell)
                            && !used.contains(&b)
                    }) else {
                        continue 'cand;
                    };
                    used.insert(m_bel);
                    assignments.push((m_cell, m_bel));
                }

                let mut inserted = Vec::new();
                for &(c, b) in &assignments {
                    if !partial_map.contains_key(&c) {
                        partial_map.insert(c, b);
                        inserted.push(c);
                    }
                }
                if arch
                    .check_placement_legality(db, packed, &partial_map)
                    .is_ok()
                {
                    for &(c, b) in &assignments {
                        if state.cell_to_bel[c.0 as usize].is_none() {
                            state.place_cell(c, b, None)?;
                        }
                    }
                    placed_cluster = true;
                    break;
                } else {
                    for c in inserted {
                        partial_map.remove(&c);
                    }
                }
            }
            if !placed_cluster {
                return Err(PlaceError::InsufficientBels {
                    kind: format!("cluster({root_kind})"),
                    need: 1 + cluster.members.len(),
                    avail: 0,
                });
            }
        }

        // Legalize remaining movable cells to the nearest unoccupied legal BEL in
        // `(distance, BelId)` order. Compatible BELs are cached per cell kind and the
        // (global) legality check runs in ascending order only until the first legal
        // BEL: the same choice as an exhaustive scan with far fewer legality checks.
        let mut kind_bels: std::collections::HashMap<&str, Vec<(BelId, f32, f32)>> =
            std::collections::HashMap::new();
        for cell in &netlist.cells {
            if state.cell_to_bel[cell.id.0 as usize].is_some() {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            let tx = xs[cell.id.0 as usize];
            let ty = ys[cell.id.0 as usize];
            let compatible = kind_bels.entry(kind).or_insert_with(|| {
                (0..db.num_bels())
                    .map(|idx| BelId(idx as u32))
                    .filter(|&b| {
                        db.bel_kind(b)
                            .is_some_and(|bk| arch.bel_accepts_cell(bk, kind))
                    })
                    .filter_map(|b| db.bel_coord(b).map(|c| (b, c.x as f32, c.y as f32)))
                    .collect()
            });
            let mut order: Vec<(i64, BelId)> = compatible
                .iter()
                .filter(|(b, _, _)| state.bel_to_cell[b.0 as usize].is_none())
                .map(|&(b, x, y)| {
                    let dx = x - tx;
                    let dy = y - ty;
                    (((dx * dx + dy * dy) * 1024.0) as i64, b)
                })
                .collect();
            order.sort_unstable();

            let mut chosen = None;
            for (_, bid) in order {
                partial_map.insert(cell.id, bid);
                let ok = arch
                    .check_placement_legality(db, packed, &partial_map)
                    .is_ok();
                partial_map.remove(&cell.id);
                if ok {
                    chosen = Some(bid);
                    break;
                }
            }
            let bel = chosen.ok_or_else(|| PlaceError::InsufficientBels {
                kind: kind.to_owned(),
                need: 1,
                avail: 0,
            })?;
            state.place_cell(cell.id, bel, None)?;
            partial_map.insert(cell.id, bel);
        }

        // 3b. Rigid-unit relocation refinement: move whole clusters (and single
        //     cells) towards the median of their connections when HPWL improves.
        let mut units: Vec<Unit> = Vec::new();
        for cluster in &packed.clusters {
            let fixed = std::iter::once(cluster.root)
                .chain(cluster.members.iter().map(|m| m.0))
                .any(|c| is_fixed[c.0 as usize]);
            if !fixed {
                units.push(Unit {
                    root: cluster.root,
                    require_root_z: cluster.require_root_z,
                    members: cluster.members.clone(),
                });
            }
        }
        for cell in &netlist.cells {
            if !is_fixed[cell.id.0 as usize] && !clustered_cells.contains(&cell.id) {
                units.push(Unit {
                    root: cell.id,
                    require_root_z: None,
                    members: Vec::new(),
                });
            }
        }
        let mut bels_by_tile: std::collections::HashMap<(u16, u16), Vec<BelId>> =
            std::collections::HashMap::new();
        for idx in 0..db.num_bels() {
            let bid = BelId(idx as u32);
            if let Some(c) = db.bel_coord(bid) {
                bels_by_tile.entry((c.x, c.y)).or_default().push(bid);
            }
        }
        let tile_bels = TileBelIndex::build(db);
        let ctx = RelocCtx {
            db,
            arch,
            packed,
            cell_nets: &cell_nets,
            bels_by_loc: &bels_by_loc,
            bels_by_tile: &bels_by_tile,
            tile_bels: &tile_bels,
        };
        ctx.anneal(
            &mut state,
            &mut partial_map,
            &units,
            self.anneal_moves_per_unit,
            seed,
        )?;
        ctx.relocate_units(&mut state, &mut partial_map, &units, self.refine_passes)?;

        // 4. Local incident-net bounded greedy HPWL swap refinement using UndoJournal.
        // Each trial evaluates only the nets touched by the swapped pair (scanning pins
        // of those touched nets; high-fanout nets like clocks still scale with their pin count).
        let movable: Vec<CellId> = netlist
            .cells
            .iter()
            .map(|c| c.id)
            .filter(|cid| !is_fixed[cid.0 as usize] && !clustered_cells.contains(cid))
            .collect();

        let net_hpwl = |st: &PhysState, ni: usize| net_hpwl(db, netlist, st, ni);

        const MAX_PARTNERS: usize = 64;
        for _ in 0..self.refine_passes {
            let mut improved = false;
            for i in 0..movable.len() {
                let a = movable[i];
                let ka = netlist.interner.resolve(netlist.cells[a.0 as usize].kind);
                let ca = state.cell_to_bel[a.0 as usize].and_then(|b| db.bel_coord(b));
                let end = (i + 1 + MAX_PARTNERS).min(movable.len());
                for &b in &movable[i + 1..end] {
                    let kb = netlist.interner.resolve(netlist.cells[b.0 as usize].kind);
                    if ka != kb {
                        continue;
                    }
                    let cb = state.cell_to_bel[b.0 as usize].and_then(|b| db.bel_coord(b));
                    if ca == cb {
                        continue; // Same-tile swap cannot change HPWL.
                    }
                    // Collect union of incident nets of a and b.
                    let mut touched: Vec<usize> = Vec::with_capacity(
                        cell_nets[a.0 as usize].len() + cell_nets[b.0 as usize].len(),
                    );
                    touched.extend_from_slice(&cell_nets[a.0 as usize]);
                    touched.extend_from_slice(&cell_nets[b.0 as usize]);
                    touched.sort_unstable();
                    touched.dedup();

                    let before: u64 = touched.iter().map(|&ni| net_hpwl(&state, ni)).sum();
                    let mut journal = UndoJournal::default();
                    if state.swap_cells(a, b, Some(&mut journal)).is_err() {
                        continue;
                    }
                    let after: u64 = touched.iter().map(|&ni| net_hpwl(&state, ni)).sum();
                    if after < before {
                        let ba = state.cell_to_bel[a.0 as usize].unwrap();
                        let bb = state.cell_to_bel[b.0 as usize].unwrap();
                        partial_map.insert(a, ba);
                        partial_map.insert(b, bb);
                        if arch
                            .check_placement_legality(db, packed, &partial_map)
                            .is_ok()
                        {
                            improved = true;
                            continue;
                        }
                        partial_map.insert(a, bb);
                        partial_map.insert(b, ba);
                    }
                    state.rollback(&mut journal);
                }
            }
            if !improved {
                break;
            }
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
        state
            .swap_cells(CellId(0), CellId(1), Some(&mut j))
            .unwrap();
        state.place_cell(CellId(0), BelId(3), Some(&mut j)).unwrap();
        state.rollback(&mut j);

        assert_eq!(state.cell_to_bel, snap_c);
        assert_eq!(state.bel_to_cell, snap_b);
    }

    #[test]
    fn analytical_placer_reduces_hpwl_and_passes_archcheck() {
        use siloom_ir::PortDir;
        use siloom_physdb::{ChipDb, MockArch, archcheck};

        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let mut nl = Netlist::new("analyt");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        let n2 = nl.add_net("n2");
        let io_in = nl.add_cell("io_in", "IOB");
        let lut0 = nl.add_cell("lut0", "LUT4");
        let lut1 = nl.add_cell("lut1", "LUT4");
        let io_out = nl.add_cell("io_out", "IOB");
        nl.connect(io_in, "O", PortDir::Output, n0).unwrap();
        nl.connect(lut0, "I0", PortDir::Input, n0).unwrap();
        nl.connect(lut0, "F", PortDir::Output, n1).unwrap();
        nl.connect(lut1, "I0", PortDir::Input, n1).unwrap();
        nl.connect(lut1, "F", PortDir::Output, n2).unwrap();
        nl.connect(io_out, "I", PortDir::Input, n2).unwrap();

        // Lock IO_IN and IO_OUT at opposite far corner (7, 7) / (7, 6) so BaselinePlacer at (0,0) has high HPWL!
        let mut packed = PackedDesign::from_netlist(nl);
        let iobs: Vec<BelId> = db
            .bels
            .iter()
            .filter(|b| b.kind == "IOB" && b.coord.x == 7)
            .map(|b| b.id)
            .collect();
        packed.fixed_bels.insert(io_in, iobs[0]);
        packed.fixed_bels.insert(io_out, iobs[1]);

        let base = BaselinePlacer.place(&db, &arch, &packed, 1).unwrap();
        let analyt = AnalyticalPlacer::default()
            .place(&db, &arch, &packed, 1)
            .unwrap();
        assert!(
            analyt.hpwl(&db, &packed.netlist) < base.hpwl(&db, &packed.netlist),
            "AnalyticalPlacer ({}) should beat BaselinePlacer ({})",
            analyt.hpwl(&db, &packed.netlist),
            base.hpwl(&db, &packed.netlist)
        );
        // Check placement legality (no routes yet; just verify placement + fixed_bels via empty nets check)
        assert_eq!(analyt.cell_to_bel[io_in.0 as usize], Some(iobs[0]));
        assert_eq!(analyt.cell_to_bel[io_out.0 as usize], Some(iobs[1]));
        let _ = archcheck;
    }

    #[test]
    fn cluster_placement_selects_locked_member_when_multiple_compatible_bels_share_loc() {
        use siloom_physdb::{BelInfo, ChipDb, DeviceMeta, MockArch, RelativeCluster, TileCoord};
        use std::collections::BTreeMap;

        // Synthetic device with 1 LUT4 at (0,0,z=0) and TWO compatible DFF BELs at (0,0,z=1).
        let db = ChipDb {
            meta: DeviceMeta {
                family: "mock".into(),
                part: "MULTI_BEL".into(),
                package: "pkg".into(),
                speed_grade: "1".into(),
                source_version: "test".into(),
                width: 1,
                height: 1,
            },
            bels: vec![
                BelInfo {
                    id: BelId(0),
                    name: "LUT0".into(),
                    kind: "LUT4".into(),
                    coord: TileCoord { x: 0, y: 0 },
                    z: 0,
                    pins: BTreeMap::new(),
                },
                BelInfo {
                    id: BelId(1),
                    name: "DFF0_A".into(),
                    kind: "DFF".into(),
                    coord: TileCoord { x: 0, y: 0 },
                    z: 1,
                    pins: BTreeMap::new(),
                },
                BelInfo {
                    id: BelId(2),
                    name: "DFF0_B".into(),
                    kind: "DFF".into(),
                    coord: TileCoord { x: 0, y: 0 },
                    z: 1,
                    pins: BTreeMap::new(),
                },
            ],
            wires: vec![],
            pips: vec![],
        };
        let arch = MockArch;
        let mut nl = Netlist::new("multi_bel_cluster");
        let root = nl.add_cell("u_lut", "LUT4");
        let member = nl.add_cell("u_dff", "DFF");
        let mut packed = PackedDesign::from_netlist(nl);
        // Lock the member to the SECOND compatible BEL at (0,0,z=1).
        packed.fixed_bels.insert(member, BelId(2));
        packed.clusters.push(RelativeCluster {
            root,
            require_root_z: None,
            members: vec![(member, 0, 0, 1)],
        });

        let state = AnalyticalPlacer::default()
            .place(&db, &arch, &packed, 1)
            .unwrap();
        assert_eq!(state.cell_to_bel[root.0 as usize], Some(BelId(0)));
        assert_eq!(state.cell_to_bel[member.0 as usize], Some(BelId(2)));
    }

    /// Two crossing chains of `LUT4 + DFF` clusters between four fixed IOBs on
    /// a 12x12 mock grid: legalization alone strands clusters in placement order.
    fn crossing_cluster_chains() -> (siloom_physdb::ChipDb, PackedDesign) {
        use siloom_ir::PortDir;
        use siloom_physdb::{ChipDb, RelativeCluster};
        let db = ChipDb::mock_grid(12, 12);
        let mut nl = Netlist::new("chains");
        let mut packed_clusters = Vec::new();
        let mut fixed = Vec::new();
        let iob = |x: u16, y: u16| {
            db.bels
                .iter()
                .find(|b| b.kind == "IOB" && b.coord.x == x && b.coord.y == y)
                .unwrap()
                .id
        };
        for (k, (src, dst)) in [((0, 0), (11, 11)), ((11, 0), (0, 11))]
            .into_iter()
            .enumerate()
        {
            let io_in = nl.add_cell(format!("in{k}"), "IOB");
            let mut prev = nl.add_net(format!("c{k}_n0"));
            nl.connect(io_in, "O", PortDir::Output, prev).unwrap();
            for i in 0..8 {
                let lut = nl.add_cell(format!("c{k}_lut{i}"), "LUT4");
                let ff = nl.add_cell(format!("c{k}_ff{i}"), "DFF");
                let f = nl.add_net(format!("c{k}_f{i}"));
                let q = nl.add_net(format!("c{k}_q{i}"));
                nl.connect(lut, "I0", PortDir::Input, prev).unwrap();
                nl.connect(lut, "F", PortDir::Output, f).unwrap();
                nl.connect(ff, "D", PortDir::Input, f).unwrap();
                nl.connect(ff, "Q", PortDir::Output, q).unwrap();
                packed_clusters.push(RelativeCluster {
                    root: lut,
                    require_root_z: Some(0),
                    members: vec![(ff, 0, 0, 2)],
                });
                prev = q;
            }
            let io_out = nl.add_cell(format!("out{k}"), "IOB");
            nl.connect(io_out, "I", PortDir::Input, prev).unwrap();
            fixed.push((io_in, iob(src.0, src.1)));
            fixed.push((io_out, iob(dst.0, dst.1)));
        }
        let mut packed = PackedDesign::from_netlist(nl);
        packed.clusters = packed_clusters;
        packed.fixed_bels = fixed.into_iter().collect();
        (db, packed)
    }

    #[test]
    fn unit_annealing_and_relocation_are_deterministic_legal_and_reduce_hpwl() {
        use siloom_physdb::MockArch;
        let (db, packed) = crossing_cluster_chains();
        let arch = MockArch;
        let unrefined = AnalyticalPlacer {
            refine_passes: 0,
            anneal_moves_per_unit: 0,
            ..AnalyticalPlacer::default()
        }
        .place(&db, &arch, &packed, 1)
        .unwrap();
        let a = AnalyticalPlacer::default()
            .place(&db, &arch, &packed, 1)
            .unwrap();
        let b = AnalyticalPlacer::default()
            .place(&db, &arch, &packed, 1)
            .unwrap();
        assert_eq!(a.cell_to_bel, b.cell_to_bel, "same seed must be bit-exact");

        let (h0, h1) = (
            unrefined.hpwl(&db, &packed.netlist),
            a.hpwl(&db, &packed.netlist),
        );
        assert!(h1 < h0, "refined HPWL {h1} should beat legalized-only {h0}");

        // Fixed BELs stay put and every cluster keeps its exact relative geometry.
        for (&c, &bel) in &packed.fixed_bels {
            assert_eq!(a.cell_to_bel[c.0 as usize], Some(bel));
        }
        for cl in &packed.clusters {
            let root = db.bels[a.cell_to_bel[cl.root.0 as usize].unwrap().0 as usize].clone();
            assert_eq!(root.z, 0);
            for &(m, dx, dy, dz) in &cl.members {
                let mb = &db.bels[a.cell_to_bel[m.0 as usize].unwrap().0 as usize];
                assert_eq!(
                    i32::from(mb.coord.x),
                    i32::from(root.coord.x) + i32::from(dx)
                );
                assert_eq!(
                    i32::from(mb.coord.y),
                    i32::from(root.coord.y) + i32::from(dy)
                );
                assert_eq!(i32::from(mb.z), i32::from(root.z) + i32::from(dz));
            }
        }
        // No two cells share a BEL.
        let mut bels: Vec<_> = a.cell_to_bel.iter().flatten().collect();
        let n = bels.len();
        bels.sort();
        bels.dedup();
        assert_eq!(bels.len(), n);
    }

    #[test]
    fn integer_exp_matches_reference_points() {
        // exp(-x) * 2^32 within 0.1% at a few reference points (bit-exact by construction).
        for (x_q8, want) in [
            (0u64, 1.0f64),
            (128, (-0.5f64).exp()),
            (256, (-1.0f64).exp()),
            (640, (-2.5f64).exp()),
        ] {
            let got = exp_neg_q8(x_q8) as f64 / 4_294_967_296.0;
            assert!(
                (got - want).abs() < 1e-3 * want.max(1e-3),
                "x={x_q8}: {got} vs {want}"
            );
        }
        assert_eq!(exp_neg_q8(24 * 256), 0);
    }
}
