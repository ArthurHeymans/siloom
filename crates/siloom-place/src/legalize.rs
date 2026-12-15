use crate::{PhysState, PlaceError, UndoJournal, global::SCALE};
use rustc_hash::FxHashMap;
use siloom_ir::CellId;
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, TileBelIndex, TileCoord};
use std::{
    cmp::Reverse,
    collections::{BTreeMap, BinaryHeap},
};

pub(crate) type Point = (i64, i64);
pub(crate) type Assignment = Vec<(CellId, BelId)>;

struct LegalizeScratch<'a> {
    heap: &'a mut BinaryHeap<Reverse<(i64, BelId)>>,
    assign: &'a mut Assignment,
    moved: &'a mut Vec<CellId>,
    journal: &'a mut UndoJournal,
}

/// A single cell or a rigid relative-placement cluster.
pub(crate) struct Unit {
    pub root: CellId,
    require_root_z: Option<u16>,
    // Ordered by relative offset, for matching footprints in swaps.
    pub members: Vec<(CellId, i16, i16, i16)>,
}

impl Unit {
    pub fn cells(&self) -> impl Iterator<Item = CellId> + '_ {
        std::iter::once(self.root).chain(self.members.iter().map(|m| m.0))
    }
}

pub(crate) struct PlacementCtx<'a> {
    pub db: &'a dyn DeviceView,
    pub arch: &'a dyn Arch,
    pub packed: &'a PackedDesign,
    pub tiles: TileBelIndex,
    pub coords: Vec<Option<TileCoord>>,
    pub bel_kinds: Vec<Option<&'a str>>,
    pub cell_kinds: Vec<&'a str>,
    pub units: Vec<Unit>,
    // Dense kind IDs keep compatibility checks out of the string-based arch API
    // during annealing. Only the kind pairs, not all cell/BEL pairs, are stored.
    cell_row: Vec<usize>,
    bel_column: Vec<usize>,
    accepts: Vec<Vec<bool>>,
    bels_by_loc: FxHashMap<(u16, u16, u16), Vec<BelId>>,
}

impl<'a> PlacementCtx<'a> {
    pub fn new(db: &'a dyn DeviceView, arch: &'a dyn Arch, packed: &'a PackedDesign) -> Self {
        let nl = &packed.netlist;
        let cell_kinds: Vec<_> = nl
            .cells
            .iter()
            .map(|c| nl.interner.resolve(c.kind))
            .collect();
        let mut coords = Vec::with_capacity(db.num_bels());
        let mut bel_kinds = Vec::with_capacity(db.num_bels());
        let mut bels_by_loc: FxHashMap<_, Vec<_>> = FxHashMap::default();
        for i in 0..db.num_bels() {
            let b = BelId(i as u32);
            let coord = db.bel_coord(b);
            coords.push(coord);
            bel_kinds.push(db.bel_kind(b));
            if !packed.clusters.is_empty()
                && let (Some(c), Some(z)) = (coord, db.bel_z(b))
            {
                bels_by_loc.entry((c.x, c.y, z)).or_default().push(b);
            }
        }
        let mut columns = FxHashMap::default();
        let bel_column = bel_kinds
            .iter()
            .map(|&kind| {
                let next = columns.len();
                *columns.entry(kind).or_insert(next)
            })
            .collect();
        let mut rows = FxHashMap::default();
        let mut accepts = Vec::new();
        let cell_row = cell_kinds
            .iter()
            .map(|&cell| {
                *rows.entry(cell).or_insert_with(|| {
                    let mut row = vec![false; columns.len()];
                    for (&bel, &column) in &columns {
                        row[column] = bel.is_some_and(|kind| arch.bel_accepts_cell(kind, cell));
                    }
                    accepts.push(row);
                    accepts.len() - 1
                })
            })
            .collect();
        let mut clustered = vec![false; nl.cells.len()];
        let mut units = Vec::new();
        for c in &packed.clusters {
            let mut members = c.members.clone();
            members.sort_unstable_by_key(|&(cell, x, y, z)| (x, y, z, cell));
            let unit = Unit {
                root: c.root,
                require_root_z: c.require_root_z,
                members,
            };
            for cell in unit.cells() {
                clustered[cell.0 as usize] = true;
            }
            units.push(unit);
        }
        // Reserve the most constrained footprints before assigning single cells.
        units.sort_unstable_by_key(|u| {
            (
                Reverse(u.cells().any(|c| packed.fixed_bels.contains_key(&c))),
                Reverse(u.cells().any(|c| packed.cell_regions.contains_key(&c))),
                Reverse(u.members.len()),
                u.root,
            )
        });
        units.extend(
            nl.cells
                .iter()
                .filter(|c| !clustered[c.id.0 as usize])
                .map(|c| Unit {
                    root: c.id,
                    require_root_z: None,
                    members: Vec::new(),
                }),
        );
        Self {
            db,
            arch,
            packed,
            tiles: TileBelIndex::build(db),
            coords,
            bel_kinds,
            cell_kinds,
            units,
            cell_row,
            bel_column,
            accepts,
            bels_by_loc,
        }
    }

    pub fn fits(&self, cell: CellId, bel: BelId) -> bool {
        if !self.accepts[self.cell_row[cell.0 as usize]][self.bel_column[bel.0 as usize]] {
            return false;
        }
        if let Some(region) = self.packed.cell_regions.get(&cell) {
            return self.coords[bel.0 as usize].is_some_and(|c| region.contains(c));
        }
        true
    }

    pub fn root_fits(&self, unit: &Unit, bel: BelId) -> bool {
        self.fits(unit.root, bel)
            && unit
                .require_root_z
                .is_none_or(|z| self.db.bel_z(bel) == Some(z))
    }

    /// Resolve a unit onto empty BELs (or its own BELs) at the requested anchor.
    pub fn resolve(
        &self,
        state: &PhysState,
        unit: &Unit,
        anchor: BelId,
        out: &mut Assignment,
    ) -> bool {
        out.clear();
        if state.cell_at(anchor).is_some_and(|c| c != unit.root) || !self.root_fits(unit, anchor) {
            return false;
        }
        out.push((unit.root, anchor));
        if unit.members.is_empty() {
            return true;
        }
        let (Some(coord), Some(z)) = (self.coords[anchor.0 as usize], self.db.bel_z(anchor)) else {
            return false;
        };
        for &(cell, dx, dy, dz) in &unit.members {
            let Some(loc) = offset(coord, z, (dx, dy, dz)) else {
                return false;
            };
            let locked = self.packed.fixed_bels.get(&cell).copied();
            let Some(&bel) = self.bels_by_loc.get(&loc).and_then(|bels| {
                bels.iter().find(|&&b| {
                    locked.is_none_or(|expected| expected == b)
                        && state.cell_at(b).is_none_or(|occ| occ == cell)
                        && self.fits(cell, b)
                        && !out.iter().any(|&(_, used)| used == b)
                })
            }) else {
                return false;
            };
            out.push((cell, bel));
        }
        true
    }

    /// Resolve the BEL footprint of `unit` anchored at `anchor` without
    /// requiring target BELs to be empty (used for cluster-vs-singles moves).
    pub fn resolve_footprint(&self, unit: &Unit, anchor: BelId, out: &mut Assignment) -> bool {
        out.clear();
        if !self.root_fits(unit, anchor) {
            return false;
        }
        out.push((unit.root, anchor));
        if unit.members.is_empty() {
            return true;
        }
        let (Some(coord), Some(z)) = (self.coords[anchor.0 as usize], self.db.bel_z(anchor)) else {
            return false;
        };
        for &(cell, dx, dy, dz) in &unit.members {
            let Some(loc) = offset(coord, z, (dx, dy, dz)) else {
                return false;
            };
            let locked = self.packed.fixed_bels.get(&cell).copied();
            let Some(&bel) = self.bels_by_loc.get(&loc).and_then(|bels| {
                bels.iter().find(|&&b| {
                    locked.is_none_or(|expected| expected == b)
                        && self.fits(cell, b)
                        && !out.iter().any(|&(_, used)| used == b)
                })
            }) else {
                return false;
            };
            out.push((cell, bel));
        }
        true
    }

    pub fn is_legal(&self, state: &PhysState, moved: &[CellId]) -> bool {
        self.arch
            .check_move_legality(
                self.db,
                self.packed,
                state.cell_to_bel(),
                state.bel_to_cell(),
                &self.tiles,
                moved,
            )
            .is_ok()
    }

    pub fn legalize(&self, positions: Option<&[Point]>) -> Result<PhysState, PlaceError> {
        let mut state = self.init_fixed_state()?;
        self.legalize_units(&mut state, positions, None)?;
        Ok(state)
    }

    /// Stage 1.5 of two-stage HeAP placement: legalize fixed-column/scarce
    /// macros (BRAMs, DSPs, PLLs, global buffers) and multi-cell rigid clusters
    /// (carry chains, wide-LUT muxes) first so a second analytical pass can
    /// solve logic positions around their actual legal tiles.
    ///
    /// Returns `Ok(None)` when the design has no movable macros or no movable
    /// non-macro logic units (so a single legalization pass suffices).
    pub fn legalize_macros(&self, positions: &[Point]) -> Result<Option<PhysState>, PlaceError> {
        let compatible = self.compatible_bel_counts();
        let max_bels = compatible.values().copied().max().unwrap_or(0);
        if max_bels == 0 {
            return Ok(None);
        }
        let scarce_limit = (max_bels / 4).max(1);
        let is_macro = |u: &Unit| -> bool {
            if u.cells().any(|c| self.packed.fixed_bels.contains_key(&c)) {
                return false;
            }
            if !u.members.is_empty() {
                return true;
            }
            let kind = self.cell_kinds[u.root.0 as usize];
            compatible.get(kind).copied().unwrap_or(0) < scarce_limit
        };
        let mut has_macro = false;
        let mut has_logic = false;
        let mask: Vec<bool> = self
            .units
            .iter()
            .map(|u| {
                let m = is_macro(u);
                if m {
                    has_macro = true;
                } else if !u.cells().any(|c| self.packed.fixed_bels.contains_key(&c)) {
                    has_logic = true;
                }
                m
            })
            .collect();
        if !has_macro || !has_logic {
            return Ok(None);
        }
        let mut state = self.init_fixed_state()?;
        self.legalize_units(&mut state, Some(positions), Some(&mask))?;
        Ok(Some(state))
    }

    /// Stage 2.5: legalize all remaining unplaced units into a partially
    /// legalized `state` (after macro-anchored analytical re-solve).
    pub fn legalize_remaining(
        &self,
        state: &mut PhysState,
        positions: &[Point],
    ) -> Result<(), PlaceError> {
        self.legalize_units(state, Some(positions), None)
    }

    fn init_fixed_state(&self) -> Result<PhysState, PlaceError> {
        let mut state = PhysState::new(self.cell_kinds.len(), self.db.num_bels());
        for (&cell, &bel) in &self.packed.fixed_bels {
            state.place_cell_permanent(cell, bel)?;
        }
        let moved: Vec<_> = self.packed.fixed_bels.keys().copied().collect();
        if !moved.is_empty() && !self.is_legal(&state, &moved) {
            return Err(PlaceError::InsufficientBels {
                kind: "fixed BEL locks".into(),
                need: moved.len(),
                avail: 0,
            });
        }
        Ok(state)
    }

    fn compatible_bel_counts(&self) -> BTreeMap<&'a str, usize> {
        let mut counts = BTreeMap::new();
        for (&kind, &row) in self.cell_kinds.iter().zip(&self.cell_row) {
            counts.entry(kind).or_insert_with(|| {
                self.bel_column
                    .iter()
                    .filter(|&&col| self.accepts[row][col])
                    .count()
            });
        }
        counts
    }

    fn legalize_units(
        &self,
        state: &mut PhysState,
        positions: Option<&[Point]>,
        unit_mask: Option<&[bool]>,
    ) -> Result<(), PlaceError> {
        let mut moved = Vec::new();
        let mut journal = UndoJournal::default();
        let mut assign = Vec::new();
        let mut heap: BinaryHeap<Reverse<(i64, BelId)>> = BinaryHeap::new();
        let mut compatible = BTreeMap::new();
        for (ui, unit) in self.units.iter().enumerate() {
            if let Some(mask) = unit_mask
                && !mask[ui]
            {
                continue;
            }
            let root_idx = unit.root.0 as usize;
            if unit.cells().all(|c| state.bel_of(c).is_some()) {
                continue;
            }
            let kind = self.cell_kinds[root_idx];
            let candidates = compatible.entry(kind).or_insert_with(|| {
                let row = &self.accepts[self.cell_row[root_idx]];
                self.bel_column
                    .iter()
                    .enumerate()
                    .filter_map(|(i, &col)| row[col].then_some(BelId(i as u32)))
                    .collect::<Vec<_>>()
            });
            let fixed = state.cell_to_bel()[root_idx];
            let found = if let Some(bel) = fixed {
                self.try_place_unit(state, unit, bel, &mut assign, &mut moved, &mut journal)?
            } else if let Some(pos) = positions.filter(|_| !candidates.is_empty()) {
                self.try_nearest(
                    state,
                    unit,
                    pos[root_idx],
                    &mut LegalizeScratch {
                        heap: &mut heap,
                        assign: &mut assign,
                        moved: &mut moved,
                        journal: &mut journal,
                    },
                )?
            } else {
                let mut found = false;
                for &bel in candidates.iter() {
                    if state.cell_at(bel).is_none_or(|c| c == unit.root)
                        && self.root_fits(unit, bel)
                        && self.try_place_unit(
                            state,
                            unit,
                            bel,
                            &mut assign,
                            &mut moved,
                            &mut journal,
                        )?
                    {
                        found = true;
                        break;
                    }
                }
                found
            };
            if !found {
                return Err(PlaceError::InsufficientBels {
                    kind: kind.to_owned(),
                    need: 1 + unit.members.len(),
                    avail: 0,
                });
            }
        }
        Ok(())
    }

    fn try_place_unit(
        &self,
        state: &mut PhysState,
        unit: &Unit,
        bel: BelId,
        assign: &mut Assignment,
        moved: &mut Vec<CellId>,
        journal: &mut UndoJournal,
    ) -> Result<bool, PlaceError> {
        if !self.resolve(state, unit, bel, assign) {
            return Ok(false);
        }
        moved.clear();
        for &(cell, bel) in assign.iter() {
            state.place_cell(cell, bel, journal)?;
            moved.push(cell);
        }
        if self.is_legal(state, moved) {
            journal.commit();
            Ok(true)
        } else {
            state.rollback(journal);
            Ok(false)
        }
    }

    /// Visit candidate BELs in increasing (Euclidean distance, BelId) order,
    /// without sorting the device-wide BEL list once for each cell. Only
    /// unoccupied, root-compatible BELs enter the heap, preserving the exact
    /// `(d2, BelId)` tie-break order while avoiding ~98% of heap churn on dense chips.
    fn try_nearest(
        &self,
        state: &mut PhysState,
        unit: &Unit,
        (px, py): Point,
        scratch: &mut LegalizeScratch<'_>,
    ) -> Result<bool, PlaceError> {
        let LegalizeScratch {
            heap,
            assign,
            moved,
            journal,
        } = scratch;
        let (w, h) = (
            i32::from(self.db.meta().width),
            i32::from(self.db.meta().height),
        );
        if w == 0 || h == 0 {
            return Ok(false);
        }
        let cx = ((px + SCALE / 2) / SCALE).clamp(0, i64::from(w - 1)) as i32;
        let cy = ((py + SCALE / 2) / SCALE).clamp(0, i64::from(h - 1)) as i32;
        let last = cx.max(w - 1 - cx).max(cy.max(h - 1 - cy));
        heap.clear();
        for r in 0..=last {
            {
                let mut add_tile = |x: i32, y: i32| {
                    if x < 0 || x >= w || y < 0 || y >= h {
                        return;
                    }
                    let dx = i64::from(x) * SCALE - px;
                    let dy = i64::from(y) * SCALE - py;
                    let d2 = dx * dx + dy * dy;
                    for &b in self.tiles.tile_bels(x as u16, y as u16) {
                        if state.cell_at(b).is_none_or(|c| c == unit.root)
                            && self.root_fits(unit, b)
                        {
                            heap.push(Reverse((d2, b)));
                        }
                    }
                };
                if r == 0 {
                    add_tile(cx, cy);
                } else {
                    for x in (cx - r).max(0)..=(cx + r).min(w - 1) {
                        add_tile(x, cy - r);
                        add_tile(x, cy + r);
                    }
                    for y in (cy - r + 1).max(0)..=(cy + r - 1).min(h - 1) {
                        add_tile(cx - r, y);
                        add_tile(cx + r, y);
                    }
                }
            }
            let lower_bound = (i64::from(r) * SCALE + SCALE / 2).pow(2);
            while heap
                .peek()
                .is_some_and(|&Reverse((d2, _))| r == last || d2 < lower_bound)
            {
                let Reverse((_, b)) = heap.pop().unwrap();
                if self.try_place_unit(state, unit, b, assign, moved, journal)? {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}

fn offset(coord: TileCoord, z: u16, (dx, dy, dz): (i16, i16, i16)) -> Option<(u16, u16, u16)> {
    let add = |a: u16, b: i16| u16::try_from(i32::from(a) + i32::from(b)).ok();
    Some((add(coord.x, dx)?, add(coord.y, dy)?, add(z, dz)?))
}
