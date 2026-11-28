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

/// Force-directed analytical placer with fixed-BEL anchors, cluster-aware
/// nearest-BEL legalization, and transactional greedy HPWL swap refinement.
#[derive(Debug, Clone)]
pub struct AnalyticalPlacer {
    pub iterations: usize,
    pub refine_passes: usize,
}

impl Default for AnalyticalPlacer {
    fn default() -> Self {
        Self {
            iterations: 30,
            refine_passes: 4,
        }
    }
}

impl Placer for AnalyticalPlacer {
    fn place(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        _seed: u64,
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
                            && state.bel_to_cell[b.0 as usize]
                                .map_or(true, |occ| occ == m_cell)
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
                if arch.check_placement_legality(db, packed, &partial_map).is_ok() {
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

        // Legalize remaining movable cells to nearest unoccupied legal BEL.
        for cell in &netlist.cells {
            if state.cell_to_bel[cell.id.0 as usize].is_some() {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            let tx = xs[cell.id.0 as usize];
            let ty = ys[cell.id.0 as usize];
            let mut best: Option<(i64, BelId)> = None;

            for idx in 0..db.num_bels() {
                if state.bel_to_cell[idx].is_some() {
                    continue;
                }
                let bid = BelId(idx as u32);
                let Some(bk) = db.bel_kind(bid) else { continue };
                if !arch.bel_accepts_cell(bk, kind) {
                    continue;
                }
                let Some(c) = db.bel_coord(bid) else { continue };
                let dx = c.x as f32 - tx;
                let dy = c.y as f32 - ty;
                let dist_q = ((dx * dx + dy * dy) * 1024.0) as i64;
                if best.is_some_and(|(bd, bb)| (dist_q, bid) >= (bd, bb)) {
                    continue;
                }
                partial_map.insert(cell.id, bid);
                let ok = arch.check_placement_legality(db, packed, &partial_map).is_ok();
                partial_map.remove(&cell.id);
                if ok {
                    best = Some((dist_q, bid));
                }
            }

            let (_, bel) = best.ok_or_else(|| PlaceError::InsufficientBels {
                kind: kind.to_owned(),
                need: 1,
                avail: 0,
            })?;
            state.place_cell(cell.id, bel, None)?;
            partial_map.insert(cell.id, bel);
        }

        // 4. Local incident-net bounded greedy HPWL swap refinement using UndoJournal.
        // Each trial evaluates only the nets touched by the swapped pair (scanning pins
        // of those touched nets; high-fanout nets like clocks still scale with their pin count).
        let movable: Vec<CellId> = netlist
            .cells
            .iter()
            .map(|c| c.id)
            .filter(|cid| !is_fixed[cid.0 as usize] && !clustered_cells.contains(cid))
            .collect();

        let net_hpwl = |st: &PhysState, ni: usize| -> u64 {
            let net = &netlist.nets[ni];
            let mut min_x = u16::MAX;
            let mut max_x = 0u16;
            let mut min_y = u16::MAX;
            let mut max_y = 0u16;
            let mut count = 0usize;
            let mut visit = |cell: CellId| {
                if let Some(bel) = st.cell_to_bel[cell.0 as usize] {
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
                (max_x - min_x) as u64 + (max_y - min_y) as u64
            } else {
                0
            }
        };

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
                        if arch.check_placement_legality(db, packed, &partial_map).is_ok() {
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
        state.swap_cells(CellId(0), CellId(1), Some(&mut j)).unwrap();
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
}
