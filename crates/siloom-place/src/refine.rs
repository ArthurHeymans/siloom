use crate::{
    PhysState, PlaceError, UndoJournal,
    global::SteeringNets,
    legalize::{Assignment, PlacementCtx},
    rng::{XorShift64, exp_neg_q8},
    timing::PlacementTiming,
};
use siloom_ir::{CellId, NetId};
use siloom_physdb::{BelId, DelayTable, TileCoord};
use std::collections::BTreeMap;

pub(crate) struct RelocData {
    unit_nets: Vec<Vec<usize>>,
    movable: Vec<usize>,
    netted: Vec<usize>,
    root_to_unit: Vec<Option<usize>>,
    cell_to_unit: Vec<Option<usize>>,
    same_tile_delay_ps: u64,
    hop_delay_ps: u64,
}

impl RelocData {
    pub fn new(ctx: &PlacementCtx<'_>, nets: &SteeringNets, delay_table: &DelayTable) -> Self {
        let mut movable = Vec::new();
        let mut netted = Vec::new();
        let mut root_to_unit = vec![None; nets.by_cell.len()];
        let mut cell_to_unit = vec![None; nets.by_cell.len()];
        let mut unit_nets = Vec::with_capacity(ctx.units.len());
        for (i, u) in ctx.units.iter().enumerate() {
            let mut incident: Vec<_> = u
                .cells()
                .flat_map(|c| nets.by_cell[c.0 as usize].iter().copied())
                .collect();
            incident.sort_unstable();
            incident.dedup();
            for c in u.cells() {
                cell_to_unit[c.0 as usize] = Some(i);
            }
            if !u.cells().any(|c| ctx.packed.fixed_bels.contains_key(&c)) {
                root_to_unit[u.root.0 as usize] = Some(i);
                movable.push(i);
                if !incident.is_empty() {
                    netted.push(i);
                }
            }
            unit_nets.push(incident);
        }
        let same_tile_delay_ps = delay_table
            .est_delay_ps(TileCoord { x: 0, y: 0 }, TileCoord { x: 0, y: 0 })
            .max(0) as u64;
        let hop1_raw = delay_table
            .est_delay_ps(TileCoord { x: 0, y: 0 }, TileCoord { x: 1, y: 0 })
            .max(0) as u64;
        let hop2_raw = delay_table
            .est_delay_ps(TileCoord { x: 0, y: 0 }, TileCoord { x: 2, y: 0 })
            .max(0) as u64;
        // On architectures with direct neighbor LocalMux (e.g. iCE40), `(0,0)`
        // and `(1,0)` have identical sink-pin delay, so fall back to half the
        // 2-tile span delay (floored at 150 ps) to avoid exploding `delay_q8`.
        let hop_delay_ps = hop1_raw
            .saturating_sub(same_tile_delay_ps)
            .max(hop2_raw.saturating_sub(same_tile_delay_ps) / 2)
            .max(150);
        Self {
            unit_nets,
            movable,
            netted,
            root_to_unit,
            cell_to_unit,
            same_tile_delay_ps,
            hop_delay_ps,
        }
    }
}

pub(crate) struct RelocCtx<'a, 'db> {
    ctx: &'a PlacementCtx<'db>,
    nets: &'a SteeringNets,
    data: &'a RelocData,
    delay_table: &'a DelayTable,
}

impl std::ops::Deref for RelocCtx<'_, '_> {
    type Target = RelocData;
    #[inline]
    fn deref(&self) -> &Self::Target {
        self.data
    }
}

struct RefineBuffers<'a> {
    weights: &'a mut [u64],
    costs: &'a mut [u64],
    crit_edges: &'a mut CritEdges,
}

#[derive(Clone, Copy)]
enum CriticalGuidance<'a> {
    Placer {
        pt: &'a PlacementTiming<'a>,
        ext_crits: &'a BTreeMap<NetId, u32>,
    },
    Routed {
        pt: &'a PlacementTiming<'a>,
        ext_crits: &'a BTreeMap<NetId, u32>,
        ext_edges: &'a [(CellId, CellId, u32)],
    },
}

/// Per-edge critical timing term (`weight * manhattan(drv, sink)`) evaluated
/// alongside HPWL so moving a single critical sink closer to its driver on a
/// multi-sink or high-fanout (> 64 pin) net produces a direct cost improvement.
#[derive(Default)]
struct CritEdges {
    edges: Vec<(CellId, CellId, u64)>,
    by_unit: Vec<Vec<usize>>,
    costs: Vec<u64>,
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct NetBBox {
    min_x: u16,
    max_x: u16,
    min_y: u16,
    max_y: u16,
    cnt_min_x: u16,
    cnt_max_x: u16,
    cnt_min_y: u16,
    cnt_max_y: u16,
}

impl NetBBox {
    /// O(1) HPWL (`dx + dy`) when a single pin on this net moves `old -> new`,
    /// returning `None` only when `old` is the unique pin on a boundary edge.
    #[inline]
    fn fast_hpwl_after_move(&self, old: TileCoord, new: TileCoord) -> Option<u64> {
        if (old.x == self.min_x && self.cnt_min_x == 1)
            || (old.x == self.max_x && self.cnt_max_x == 1)
            || (old.y == self.min_y && self.cnt_min_y == 1)
            || (old.y == self.max_y && self.cnt_max_y == 1)
        {
            return None;
        }
        let nx0 = self.min_x.min(new.x);
        let nx1 = self.max_x.max(new.x);
        let ny0 = self.min_y.min(new.y);
        let ny1 = self.max_y.max(new.y);
        Some(u64::from(nx1 - nx0) + u64::from(ny1 - ny0))
    }

    /// O(1) in-place update when a single pin moves `old -> new`. Returns `false`
    /// if `old` was the unique pin on a boundary edge (caller must recompute).
    #[inline]
    fn try_apply_move(&mut self, old: TileCoord, new: TileCoord) -> bool {
        if old == new {
            return true;
        }
        if (old.x == self.min_x && self.cnt_min_x == 1)
            || (old.x == self.max_x && self.cnt_max_x == 1)
            || (old.y == self.min_y && self.cnt_min_y == 1)
            || (old.y == self.max_y && self.cnt_max_y == 1)
        {
            return false;
        }
        if old.x == self.min_x {
            self.cnt_min_x -= 1;
        }
        if old.x == self.max_x {
            self.cnt_max_x -= 1;
        }
        if old.y == self.min_y {
            self.cnt_min_y -= 1;
        }
        if old.y == self.max_y {
            self.cnt_max_y -= 1;
        }
        if new.x < self.min_x {
            self.min_x = new.x;
            self.cnt_min_x = 1;
        } else if new.x == self.min_x {
            self.cnt_min_x += 1;
        }
        if new.x > self.max_x {
            self.max_x = new.x;
            self.cnt_max_x = 1;
        } else if new.x == self.max_x {
            self.cnt_max_x += 1;
        }
        if new.y < self.min_y {
            self.min_y = new.y;
            self.cnt_min_y = 1;
        } else if new.y == self.min_y {
            self.cnt_min_y += 1;
        }
        if new.y > self.max_y {
            self.max_y = new.y;
            self.cnt_max_y = 1;
        } else if new.y == self.max_y {
            self.cnt_max_y += 1;
        }
        true
    }
}

#[derive(Clone, Copy)]
enum FastMove {
    Single { old: TileCoord },
    Swap { a: TileCoord, b: TileCoord },
}

#[derive(Default)]
struct Trial {
    journal: UndoJournal,
    assignment: Assignment,
    pairs: Vec<(CellId, CellId)>,
    moved: Vec<CellId>,
    sources: Vec<TileCoord>,
    touched: Vec<usize>,
    touched_mask: Vec<u8>,
    costs: Vec<u64>,
    touched_edges: Vec<usize>,
    edge_costs: Vec<u64>,
    bboxes: Vec<NetBBox>,
    fast_move: Option<FastMove>,
}

/// Policy for [`RelocCtx::staged_anneal`].
struct AnnealSchedule<'p> {
    seed: u64,
    /// Units whose roots propose moves, drawn uniformly.
    pool: &'p [usize],
    stages: usize,
    moves_per_stage: usize,
    /// Proposals sampled to calibrate the starting temperature.
    calibration_moves: usize,
    /// Starting temperature (q8) as a multiple of the mean sampled `|delta|`.
    temp_scale: u64,
    radius: i32,
    max_radius: i32,
    /// Refresh timing weights every this many stages (`None` never refreshes).
    refresh_every: Option<usize>,
}

/// Total HPWL plus critical-edge cost.
fn placement_cost(costs: &[u64], crit_edges: &CritEdges) -> i64 {
    costs.iter().map(|&c| c as i64).sum::<i64>()
        + crit_edges.costs.iter().map(|&c| c as i64).sum::<i64>()
}

impl RelocCtx<'_, '_> {
    pub fn new<'a, 'db>(
        ctx: &'a PlacementCtx<'db>,
        nets: &'a SteeringNets,
        data: &'a RelocData,
        delay_table: &'a DelayTable,
    ) -> RelocCtx<'a, 'db> {
        RelocCtx {
            ctx,
            nets,
            data,
            delay_table,
        }
    }

    pub fn run(
        &self,
        state: &mut PhysState,
        moves_per_unit: usize,
        passes: usize,
        seed: u64,
        timing: Option<&PlacementTiming<'_>>,
        ext_crits: &BTreeMap<NetId, u32>,
    ) -> Result<(), PlaceError> {
        let mut weights: Vec<u64> = self.nets.nets.iter().map(|n| n.weight).collect();
        let mut costs: Vec<_> = (0..self.nets.nets.len())
            .map(|n| self.net_cost(state, n, weights[n]))
            .collect();
        let mut crit_edges = CritEdges::default();
        let mut trial = Trial::default();
        self.anneal(
            state,
            &mut RefineBuffers {
                weights: &mut weights,
                costs: &mut costs,
                crit_edges: &mut crit_edges,
            },
            moves_per_unit,
            seed,
            timing,
            ext_crits,
        )?;
        self.init_bboxes(state, &mut trial.bboxes);
        for _ in 0..passes {
            let relocated =
                self.relocate(state, &weights, &mut costs, &mut crit_edges, &mut trial)?;
            let swapped =
                self.greedy_swaps(state, &weights, &mut costs, &mut crit_edges, &mut trial)?;
            if !relocated && !swapped {
                break;
            }
        }
        if let Some(pt) = timing {
            self.tighten_critical(
                state,
                &mut RefineBuffers {
                    weights: &mut weights,
                    costs: &mut costs,
                    crit_edges: &mut crit_edges,
                },
                &mut trial,
                CriticalGuidance::Placer { pt, ext_crits },
            )?;
        }
        Ok(())
    }

    /// Low-temperature incremental timing-driven refinement starting from an
    /// already-placed `state`, guided by real routed STA criticalities and
    /// per-sink critical edges (`ext_edges`). Preserves global HPWL while
    /// pulling critical cones together.
    pub fn run_incremental_timing(
        &self,
        state: &mut PhysState,
        seed: u64,
        pt: &PlacementTiming<'_>,
        ext_crits: &BTreeMap<NetId, u32>,
        ext_edges: &[(CellId, CellId, u32)],
    ) -> Result<(), PlaceError> {
        const STAGES: usize = 12;
        const MAX_MOVES: usize = 400_000;
        if self.netted.is_empty() {
            return Ok(());
        }
        let (live, mut raw_edges) = pt.placement_critical_edges(state, &self.ctx.coords, 850);
        raw_edges.extend_from_slice(ext_edges);

        let mut weights = vec![0; self.nets.nets.len()];
        let mut costs = vec![0; self.nets.nets.len()];
        self.reweight_nets(state, &live, ext_crits, &mut weights, &mut costs);
        let mut crit_edges = CritEdges::default();
        self.rebuild_crit_edges(state, &raw_edges, &mut crit_edges);

        // Focus proposals on movable units touching truly critical nets/edges
        // (`>= 850`, falling back to `>= 700` if empty) so incremental TD
        // placement concentrates moves on critical paths while keeping the
        // dirty-net set compact for fast incremental rerouting.
        let mut focus_units: Vec<usize> = self
            .movable
            .iter()
            .copied()
            .filter(|&i| {
                crit_edges.by_unit.get(i).is_some_and(|v| !v.is_empty())
                    || self.unit_nets[i].iter().any(|&ni| {
                        let nid = self.nets.nets[ni].id;
                        live.get(&nid).copied().unwrap_or(0) >= 850
                            || ext_crits.get(&nid).copied().unwrap_or(0) >= 850
                    })
            })
            .collect();
        if focus_units.is_empty() {
            focus_units = self
                .movable
                .iter()
                .copied()
                .filter(|&i| {
                    self.unit_nets[i].iter().any(|&ni| {
                        let nid = self.nets.nets[ni].id;
                        live.get(&nid).copied().unwrap_or(0) >= 700
                            || ext_crits.get(&nid).copied().unwrap_or(0) >= 700
                    })
                })
                .collect();
        }
        let pool = if focus_units.is_empty() {
            &self.netted
        } else {
            &focus_units
        };

        let meta = self.ctx.db.meta();
        let mut trial = Trial::default();
        self.init_bboxes(state, &mut trial.bboxes);
        let per_stage = (pool.len().saturating_mul(120))
            .clamp(8_000, MAX_MOVES)
            .div_ceil(STAGES);
        self.staged_anneal(
            state,
            &mut weights,
            &mut costs,
            &mut crit_edges,
            AnnealSchedule {
                seed,
                pool,
                stages: STAGES,
                moves_per_stage: per_stage,
                calibration_moves: (per_stage / 2).clamp(64, 512),
                // Low initial temperature (1/6 of normal SA) to preserve global placement.
                temp_scale: 64,
                radius: 10i32.min(i32::from(meta.width.max(meta.height) / 3).max(2)),
                max_radius: 8,
                // Refresh live in-placer timing every 4 stages so secondary critical
                // paths get pulled once the primary path shortens.
                refresh_every: Some(4),
            },
            |state, weights, costs, crit_edges| {
                let (live_now, mut refreshed_edges) =
                    pt.placement_critical_edges(state, &self.ctx.coords, 850);
                refreshed_edges.extend_from_slice(ext_edges);
                self.reweight_nets(state, &live_now, ext_crits, weights, costs);
                self.rebuild_crit_edges(state, &refreshed_edges, crit_edges);
                true
            },
        )?;
        self.init_bboxes(state, &mut trial.bboxes);
        self.tighten_critical(
            state,
            &mut RefineBuffers {
                weights: &mut weights,
                costs: &mut costs,
                crit_edges: &mut crit_edges,
            },
            &mut trial,
            CriticalGuidance::Routed {
                pt,
                ext_crits,
                ext_edges,
            },
        )?;
        Ok(())
    }

    fn rebuild_crit_edges(
        &self,
        state: &PhysState,
        raw_edges: &[(CellId, CellId, u32)],
        crit_edges: &mut CritEdges,
    ) {
        crit_edges.edges.clear();
        crit_edges.costs.clear();
        crit_edges.by_unit.resize(self.ctx.units.len(), Vec::new());
        for v in &mut crit_edges.by_unit {
            v.clear();
        }
        for &(drv, sink, crit) in raw_edges {
            let Some(du) = self.cell_to_unit.get(drv.0 as usize).copied().flatten() else {
                continue;
            };
            let Some(su) = self.cell_to_unit.get(sink.0 as usize).copied().flatten() else {
                continue;
            };
            if du == su {
                continue;
            }
            let c = u64::from(crit.min(1000));
            // Steep cubic per-edge weight above c=700 (~588 at c=800, ~4,700 at c=900,
            // ~15,900 at c=1000) so critical `(drv, sink)` pairs pull tight even on
            // multi-sink nets without inflating global HPWL on non-critical sinks.
            let excess = c.saturating_sub(700);
            let w = ((excess * excess * excess) / 1_700).max(200);
            let ei = crit_edges.edges.len();
            crit_edges.edges.push((drv, sink, w));
            crit_edges.costs.push(self.edge_cost(state, drv, sink, w));
            crit_edges.by_unit[du].push(ei);
            crit_edges.by_unit[su].push(ei);
        }
    }

    #[inline]
    fn edge_cost(&self, state: &PhysState, drv: CellId, sink: CellId, weight: u64) -> u64 {
        match (self.coord(state, drv), self.coord(state, sink)) {
            (Some(a), Some(b)) => {
                let manhattan = u64::from(a.x.abs_diff(b.x)) + u64::from(a.y.abs_diff(b.y));
                let delay_ps = self.delay_table.est_delay_ps(a, b).max(0) as u64;
                let rel_ps = delay_ps.saturating_sub(self.same_tile_delay_ps);
                let delay_q8 = rel_ps.saturating_mul(256) / self.hop_delay_ps;
                // Blend 75% calibrated (dx, dy) delay + 25% Manhattan tie-breaker so
                // same-tile packing and anisotropic span delays are rewarded while
                // flat span plateaus still converge toward the driver.
                weight.saturating_mul(delay_q8 * 3 + manhattan * 256) >> 10
            }
            _ => 0,
        }
    }

    fn compute_bbox(&self, state: &PhysState, ni: usize) -> NetBBox {
        let net = &self.nets.nets[ni];
        let mut bb = NetBBox {
            min_x: u16::MAX,
            max_x: 0,
            min_y: u16::MAX,
            max_y: 0,
            cnt_min_x: 0,
            cnt_max_x: 0,
            cnt_min_y: 0,
            cnt_max_y: 0,
        };
        for c in net.pins.iter().filter_map(|&c| self.coord(state, c)) {
            if c.x < bb.min_x {
                bb.min_x = c.x;
                bb.cnt_min_x = 1;
            } else if c.x == bb.min_x {
                bb.cnt_min_x += 1;
            }
            if c.x > bb.max_x {
                bb.max_x = c.x;
                bb.cnt_max_x = 1;
            } else if c.x == bb.max_x {
                bb.cnt_max_x += 1;
            }
            if c.y < bb.min_y {
                bb.min_y = c.y;
                bb.cnt_min_y = 1;
            } else if c.y == bb.min_y {
                bb.cnt_min_y += 1;
            }
            if c.y > bb.max_y {
                bb.max_y = c.y;
                bb.cnt_max_y = 1;
            } else if c.y == bb.max_y {
                bb.cnt_max_y += 1;
            }
        }
        bb
    }

    fn init_bboxes(&self, state: &PhysState, bboxes: &mut Vec<NetBBox>) {
        bboxes.resize(self.nets.nets.len(), NetBBox::default());
        for (ni, net) in self.nets.nets.iter().enumerate() {
            if net.pins.len() > 4 {
                bboxes[ni] = self.compute_bbox(state, ni);
            }
        }
    }

    fn net_cost(&self, state: &PhysState, ni: usize, weight: u64) -> u64 {
        let net = &self.nets.nets[ni];
        let (mut min_x, mut min_y, mut max_x, mut max_y) = (u16::MAX, u16::MAX, 0, 0);
        for c in net.pins.iter().filter_map(|&c| self.coord(state, c)) {
            min_x = min_x.min(c.x);
            min_y = min_y.min(c.y);
            max_x = max_x.max(c.x);
            max_y = max_y.max(c.y);
        }
        weight * (u64::from(max_x.saturating_sub(min_x)) + u64::from(max_y.saturating_sub(min_y)))
    }

    fn coord(&self, state: &PhysState, cell: CellId) -> Option<TileCoord> {
        state
            .bel_of(cell)
            .and_then(|bel| self.ctx.coords[bel.0 as usize])
    }

    fn root_at(&self, state: &PhysState, bel: BelId) -> Option<usize> {
        state
            .cell_at(bel)
            .and_then(|c| self.root_to_unit[c.0 as usize])
    }

    fn start_trial(
        &self,
        state: &PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        i: usize,
        j: Option<usize>,
    ) {
        trial.moved.clear();
        trial.sources.clear();
        trial.touched.clear();
        trial.touched_mask.clear();
        trial.touched_edges.clear();
        trial.moved.extend(self.ctx.units[i].cells());
        if !crit_edges.edges.is_empty() {
            trial
                .touched_edges
                .extend_from_slice(&crit_edges.by_unit[i]);
        }
        if let Some(j) = j {
            // Merge two already-sorted `unit_nets` lists in O(|i| + |j|), tagging
            // whether each touched net belongs to unit `i` (1), unit `j` (2), or both (3).
            let a = &self.unit_nets[i];
            let b = &self.unit_nets[j];
            let (mut ia, mut ib) = (0usize, 0usize);
            while ia < a.len() && ib < b.len() {
                if a[ia] == b[ib] {
                    trial.touched.push(a[ia]);
                    trial.touched_mask.push(3);
                    ia += 1;
                    ib += 1;
                } else if a[ia] < b[ib] {
                    trial.touched.push(a[ia]);
                    trial.touched_mask.push(1);
                    ia += 1;
                } else {
                    trial.touched.push(b[ib]);
                    trial.touched_mask.push(2);
                    ib += 1;
                }
            }
            while ia < a.len() {
                trial.touched.push(a[ia]);
                trial.touched_mask.push(1);
                ia += 1;
            }
            while ib < b.len() {
                trial.touched.push(b[ib]);
                trial.touched_mask.push(2);
                ib += 1;
            }
            trial.moved.extend(self.ctx.units[j].cells());
            if !crit_edges.edges.is_empty() {
                trial
                    .touched_edges
                    .extend_from_slice(&crit_edges.by_unit[j]);
                trial.touched_edges.sort_unstable();
                trial.touched_edges.dedup();
            }
            trial.fast_move = if self.ctx.units[i].members.is_empty()
                && self.ctx.units[j].members.is_empty()
                && let (Some(ca), Some(cb)) = (
                    self.coord(state, self.ctx.units[i].root),
                    self.coord(state, self.ctx.units[j].root),
                ) {
                Some(FastMove::Swap { a: ca, b: cb })
            } else {
                None
            };
        } else {
            trial.touched.extend_from_slice(&self.unit_nets[i]);
            trial.touched_mask.resize(self.unit_nets[i].len(), 1);
            trial.fast_move = if self.ctx.units[i].members.is_empty()
                && let Some(old) = self.coord(state, self.ctx.units[i].root)
            {
                Some(FastMove::Single { old })
            } else {
                None
            };
        }
        for &cell in &trial.moved {
            if let Some(c) = self.coord(state, cell)
                && !trial.sources.contains(&c)
            {
                trial.sources.push(c);
            }
        }
    }

    fn try_move(
        &self,
        state: &mut PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        i: usize,
        bel: BelId,
    ) -> Result<bool, PlaceError> {
        if state.cell_at(bel).is_some()
            || !self
                .ctx
                .resolve(state, &self.ctx.units[i], bel, &mut trial.assignment)
        {
            return Ok(false);
        }
        self.start_trial(state, crit_edges, trial, i, None);
        for &(cell, dest) in &trial.assignment {
            state.place_cell(cell, dest, &mut trial.journal)?;
        }
        Ok(true)
    }

    fn try_swap(
        &self,
        state: &mut PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        i: usize,
        j: usize,
    ) -> Result<bool, PlaceError> {
        if i == j {
            return Ok(false);
        }
        let (a, b) = (&self.ctx.units[i], &self.ctx.units[j]);
        let bel_of = |cell: CellId| state.bel_of(cell).unwrap();
        if a.members.len() != b.members.len()
            || !self.ctx.root_fits(a, bel_of(b.root))
            || !self.ctx.root_fits(b, bel_of(a.root))
            || self.coord(state, a.root) == self.coord(state, b.root)
        {
            return Ok(false);
        }
        trial.pairs.clear();
        trial.pairs.push((a.root, b.root));
        for (&(ca, ax, ay, az), &(cb, bx, by, bz)) in a.members.iter().zip(&b.members) {
            if (ax, ay, az) != (bx, by, bz)
                || !self.ctx.fits(ca, bel_of(cb))
                || !self.ctx.fits(cb, bel_of(ca))
            {
                return Ok(false);
            }
            trial.pairs.push((ca, cb));
        }
        self.start_trial(state, crit_edges, trial, i, Some(j));
        for &(ca, cb) in &trial.pairs {
            state.swap_cells(ca, cb, &mut trial.journal)?;
        }
        Ok(true)
    }

    /// Relocate a multi-cell rigid cluster `i` (e.g. a short carry chain) to
    /// `anchor`, swapping any single-cell movable occupants in its target
    /// footprint into the cluster's vacated BELs.
    fn try_evict_move_cluster(
        &self,
        state: &mut PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        i: usize,
        anchor: BelId,
        displaced_cells: &mut Vec<CellId>,
    ) -> Result<bool, PlaceError> {
        let unit = &self.ctx.units[i];
        if unit.members.is_empty() || unit.members.len() > 15 {
            return Ok(false);
        }
        if !self
            .ctx
            .resolve_footprint(unit, anchor, &mut trial.assignment)
        {
            return Ok(false);
        }
        let k = trial.assignment.len();
        let mut src_bels = [BelId(0); 16];
        for (m, &(cell, _)) in trial.assignment.iter().enumerate() {
            let Some(sb) = state.bel_of(cell) else {
                return Ok(false);
            };
            src_bels[m] = sb;
        }
        // Require disjoint source and destination BEL sets for clean 1-for-1 swaps.
        for &(_, dbel) in &trial.assignment {
            if src_bels[..k].contains(&dbel) {
                return Ok(false);
            }
        }
        let mut evicted: [Option<(CellId, usize)>; 16] = [None; 16];
        for (m, &(_, dbel)) in trial.assignment.iter().enumerate() {
            if let Some(occ) = state.cell_at(dbel) {
                let Some(ju) = self.root_to_unit[occ.0 as usize] else {
                    return Ok(false);
                };
                if ju == i
                    || !self.ctx.units[ju].members.is_empty()
                    || !self.ctx.fits(occ, src_bels[m])
                {
                    return Ok(false);
                }
                evicted[m] = Some((occ, ju));
            }
        }

        displaced_cells.clear();
        trial.moved.clear();
        trial.sources.clear();
        trial.touched.clear();
        trial.touched_mask.clear();
        trial.touched_edges.clear();
        trial.fast_move = None;
        trial.touched.extend_from_slice(&self.unit_nets[i]);
        trial.moved.extend(unit.cells());
        if !crit_edges.edges.is_empty() {
            trial
                .touched_edges
                .extend_from_slice(&crit_edges.by_unit[i]);
        }
        for &(occ, ju) in evicted[..k].iter().flatten() {
            displaced_cells.push(occ);
            trial.moved.push(occ);
            trial.touched.extend_from_slice(&self.unit_nets[ju]);
            if !crit_edges.edges.is_empty() {
                trial
                    .touched_edges
                    .extend_from_slice(&crit_edges.by_unit[ju]);
            }
        }
        trial.touched.sort_unstable();
        trial.touched.dedup();
        if !crit_edges.edges.is_empty() {
            trial.touched_edges.sort_unstable();
            trial.touched_edges.dedup();
        }
        for &cell in &trial.moved {
            if let Some(c) = self.coord(state, cell)
                && !trial.sources.contains(&c)
            {
                trial.sources.push(c);
            }
        }
        for (&(cell, dbel), &ev) in trial.assignment.iter().zip(&evicted[..k]) {
            if let Some((occ, _)) = ev {
                state.swap_cells(cell, occ, &mut trial.journal)?;
            } else {
                state.place_cell(cell, dbel, &mut trial.journal)?;
            }
        }
        Ok(true)
    }

    /// Atomically relocate `k` (`2..=4`) single-cell units `group` to distinct
    /// BELs `bels` (each either empty or occupied by a distinct movable
    /// single-cell partner outside `group`), populating `trial` for scoring and
    /// rollback.
    fn try_group_relocate(
        &self,
        state: &mut PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        group: &[usize],
        bels: &[BelId],
    ) -> Result<bool, PlaceError> {
        let k = group.len();
        if !(2..=4).contains(&k) || bels.len() != k {
            return Ok(false);
        }
        let mut cur_bels = [BelId(0); 4];
        let mut partners: [Option<usize>; 4] = [None; 4];
        for idx in 0..k {
            let u = group[idx];
            let bel = bels[idx];
            if group[..idx].contains(&u) || bels[..idx].contains(&bel) {
                return Ok(false);
            }
            let unit = &self.ctx.units[u];
            if !unit.members.is_empty() || !self.ctx.root_fits(unit, bel) {
                return Ok(false);
            }
            let Some(cb) = state.bel_of(unit.root) else {
                return Ok(false);
            };
            cur_bels[idx] = cb;
            if let Some(occ) = state.cell_at(bel) {
                let Some(j) = self.root_to_unit[occ.0 as usize] else {
                    return Ok(false);
                };
                if group.contains(&j)
                    || partners[..idx].contains(&Some(j))
                    || !self.ctx.units[j].members.is_empty()
                    || !self.ctx.root_fits(&self.ctx.units[j], cb)
                {
                    return Ok(false);
                }
                partners[idx] = Some(j);
            }
        }

        trial.moved.clear();
        trial.sources.clear();
        trial.touched.clear();
        trial.touched_mask.clear();
        trial.touched_edges.clear();
        trial.fast_move = None;
        for idx in 0..k {
            for u in [Some(group[idx]), partners[idx]].into_iter().flatten() {
                trial.touched.extend_from_slice(&self.unit_nets[u]);
                trial.moved.push(self.ctx.units[u].root);
                if !crit_edges.edges.is_empty() {
                    trial
                        .touched_edges
                        .extend_from_slice(&crit_edges.by_unit[u]);
                }
            }
        }
        trial.touched.sort_unstable();
        trial.touched.dedup();
        trial.touched_edges.sort_unstable();
        trial.touched_edges.dedup();
        for &cell in &trial.moved {
            if let Some(c) = self.coord(state, cell)
                && !trial.sources.contains(&c)
            {
                trial.sources.push(c);
            }
        }

        for idx in 0..k {
            let root = self.ctx.units[group[idx]].root;
            if let Some(j) = partners[idx] {
                state.swap_cells(root, self.ctx.units[j].root, &mut trial.journal)?;
            } else {
                state.place_cell(root, bels[idx], &mut trial.journal)?;
            }
        }
        Ok(true)
    }

    fn legal_trial(&self, state: &PhysState, trial: &mut Trial) -> bool {
        // The architecture indexes checked tiles by post-move BEL. Include a
        // remaining resident on a vacated source tile so removal is checked too.
        for &c in &trial.sources {
            if !trial
                .moved
                .iter()
                .any(|&id| self.coord(state, id) == Some(c))
                && let Some(resident) = self
                    .ctx
                    .tiles
                    .tile_bels(c.x, c.y)
                    .iter()
                    .find_map(|b| state.cell_at(*b))
            {
                trial.moved.push(resident);
            }
        }
        self.ctx.is_legal(state, &trial.moved)
    }

    /// Rigid moves and evictions can move several pins of one net. If every
    /// source and destination is strictly inside its box, even the boundary
    /// counts are unchanged. Checking the whole move avoids a pin membership
    /// lookup and is conservative for cells on unrelated nets.
    fn interior_move(&self, state: &PhysState, trial: &Trial, n: usize) -> bool {
        if self.nets.nets[n].pins.len() <= 4 {
            return false;
        }
        let b = &trial.bboxes[n];
        let inside =
            |c: TileCoord| b.min_x < c.x && c.x < b.max_x && b.min_y < c.y && c.y < b.max_y;
        trial.sources.iter().copied().all(inside)
            && trial
                .moved
                .iter()
                .all(|&id| self.coord(state, id).is_some_and(inside))
    }

    fn score_trial(
        &self,
        state: &PhysState,
        trial: &mut Trial,
        weights: &[u64],
        costs: &[u64],
        crit_edges: &CritEdges,
    ) -> i64 {
        trial.costs.clear();
        let mut delta = 0i64;
        match trial.fast_move {
            Some(FastMove::Single { old }) => {
                if let Some(new) = self.coord(state, trial.moved[0]) {
                    if old == new {
                        for &n in &trial.touched {
                            trial.costs.push(costs[n]);
                        }
                    } else {
                        for &n in &trial.touched {
                            let cost = if self.nets.nets[n].pins.len() > 4
                                && let Some(hpwl) = trial.bboxes[n].fast_hpwl_after_move(old, new)
                            {
                                weights[n] * hpwl
                            } else {
                                self.net_cost(state, n, weights[n])
                            };
                            debug_assert_eq!(cost, self.net_cost(state, n, weights[n]));
                            delta += cost as i64 - costs[n] as i64;
                            trial.costs.push(cost);
                        }
                    }
                } else {
                    for &n in &trial.touched {
                        let cost = self.net_cost(state, n, weights[n]);
                        delta += cost as i64 - costs[n] as i64;
                        trial.costs.push(cost);
                    }
                }
            }
            Some(FastMove::Swap { a, b }) => {
                if a == b {
                    for &n in &trial.touched {
                        trial.costs.push(costs[n]);
                    }
                } else {
                    for (&n, &mask) in trial.touched.iter().zip(&trial.touched_mask) {
                        let cost = if mask == 3 {
                            costs[n]
                        } else if self.nets.nets[n].pins.len() > 4 {
                            let (old, new) = if mask == 1 { (a, b) } else { (b, a) };
                            if let Some(hpwl) = trial.bboxes[n].fast_hpwl_after_move(old, new) {
                                weights[n] * hpwl
                            } else {
                                self.net_cost(state, n, weights[n])
                            }
                        } else {
                            self.net_cost(state, n, weights[n])
                        };
                        debug_assert_eq!(cost, self.net_cost(state, n, weights[n]));
                        delta += cost as i64 - costs[n] as i64;
                        trial.costs.push(cost);
                    }
                }
            }
            None => {
                for &n in &trial.touched {
                    let cost = if self.interior_move(state, trial, n) {
                        costs[n]
                    } else {
                        self.net_cost(state, n, weights[n])
                    };
                    debug_assert_eq!(cost, self.net_cost(state, n, weights[n]));
                    delta += cost as i64 - costs[n] as i64;
                    trial.costs.push(cost);
                }
            }
        }
        trial.edge_costs.clear();
        for &ei in &trial.touched_edges {
            let (drv, sink, w) = crit_edges.edges[ei];
            let cost = self.edge_cost(state, drv, sink, w);
            delta += cost as i64 - crit_edges.costs[ei] as i64;
            trial.edge_costs.push(cost);
        }
        delta
    }

    fn accept_trial(
        &self,
        state: &PhysState,
        trial: &mut Trial,
        costs: &mut [u64],
        crit_edges: &mut CritEdges,
    ) {
        match trial.fast_move {
            Some(FastMove::Single { old }) => {
                let new_opt = self.coord(state, trial.moved[0]);
                for (&n, &cost) in trial.touched.iter().zip(&trial.costs) {
                    costs[n] = cost;
                    if self.nets.nets[n].pins.len() > 4 {
                        if let Some(new) = new_opt {
                            if !trial.bboxes[n].try_apply_move(old, new) {
                                trial.bboxes[n] = self.compute_bbox(state, n);
                            }
                        } else {
                            trial.bboxes[n] = self.compute_bbox(state, n);
                        }
                        debug_assert_eq!(trial.bboxes[n], self.compute_bbox(state, n));
                    }
                }
            }
            Some(FastMove::Swap { a, b }) => {
                for ((&n, &mask), &cost) in trial
                    .touched
                    .iter()
                    .zip(&trial.touched_mask)
                    .zip(&trial.costs)
                {
                    costs[n] = cost;
                    if mask != 3 && self.nets.nets[n].pins.len() > 4 {
                        let (old, new) = if mask == 1 { (a, b) } else { (b, a) };
                        if !trial.bboxes[n].try_apply_move(old, new) {
                            trial.bboxes[n] = self.compute_bbox(state, n);
                        }
                        debug_assert_eq!(trial.bboxes[n], self.compute_bbox(state, n));
                    }
                }
            }
            None => {
                for (&n, &cost) in trial.touched.iter().zip(&trial.costs) {
                    costs[n] = cost;
                    if self.nets.nets[n].pins.len() > 4 {
                        if !self.interior_move(state, trial, n) {
                            trial.bboxes[n] = self.compute_bbox(state, n);
                        }
                        debug_assert_eq!(trial.bboxes[n], self.compute_bbox(state, n));
                    }
                }
            }
        }
        for (&ei, &cost) in trial.touched_edges.iter().zip(&trial.edge_costs) {
            crit_edges.costs[ei] = cost;
        }
        trial.journal.commit();
    }

    fn random_trial(
        &self,
        pool: &[usize],
        state: &mut PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        rng: &mut XorShift64,
        radius: i32,
    ) -> Result<bool, PlaceError> {
        let i = pool[rng.below(pool.len() as u64) as usize];
        self.random_trial_for(state, crit_edges, trial, rng, i, radius)
    }

    fn random_trial_for(
        &self,
        state: &mut PhysState,
        crit_edges: &CritEdges,
        trial: &mut Trial,
        rng: &mut XorShift64,
        i: usize,
        radius: i32,
    ) -> Result<bool, PlaceError> {
        let Some(cur) = self.coord(state, self.ctx.units[i].root) else {
            return Ok(false);
        };
        let meta = self.ctx.db.meta();
        let span = (2 * radius + 1) as u64;
        let x = i32::from(cur.x) + rng.below(span) as i32 - radius;
        let y = i32::from(cur.y) + rng.below(span) as i32 - radius;
        if x < 0 || y < 0 || x >= i32::from(meta.width) || y >= i32::from(meta.height) {
            return Ok(false);
        }
        let bels = self.ctx.tiles.tile_bels(x as u16, y as u16);
        let offset = rng.below(bels.len() as u64) as usize;
        for &bel in bels[offset..].iter().chain(&bels[..offset]) {
            // Moves and swaps both require the proposed root to fit. Skip
            // impossible anchors without changing the random offset or order.
            if !self.ctx.fits(self.ctx.units[i].root, bel) {
                continue;
            }
            if let Some(j) = self.root_at(state, bel) {
                if self.try_swap(state, crit_edges, trial, i, j)? {
                    return Ok(true);
                }
            } else if self.try_move(state, crit_edges, trial, i, bel)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    fn anneal(
        &self,
        state: &mut PhysState,
        bufs: &mut RefineBuffers<'_>,
        moves_per_unit: usize,
        seed: u64,
        timing: Option<&PlacementTiming<'_>>,
        ext_crits: &BTreeMap<NetId, u32>,
    ) -> Result<(), PlaceError> {
        let weights = &mut *bufs.weights;
        let costs = &mut *bufs.costs;
        let crit_edges = &mut *bufs.crit_edges;
        const STAGES: usize = 24;
        const MAX_MOVES: usize = 4_000_000;
        if self.netted.is_empty() || moves_per_unit == 0 {
            return Ok(());
        }
        let meta = self.ctx.db.meta();
        let n = self.movable.len();
        // VPR-style N^(4/3) attempt scaling, with a cap for larger designs.
        let scale = (4..=16usize).rev().find(|&s| s.pow(3) <= n).unwrap_or(4);
        let total = n.saturating_mul(moves_per_unit).saturating_mul(scale) / 4;
        let per_stage = total.min(MAX_MOVES).div_ceil(STAGES);

        // Seed timing weights + per-edge critical delay terms before temperature
        // calibration so early wide-radius SA stages preserve and improve global
        // timing instead of undoing it for pure unweighted HPWL.
        let refresh_timing = |state: &PhysState,
                              weights: &mut [u64],
                              costs: &mut [u64],
                              crit_edges: &mut CritEdges| {
            let Some(pt) = timing else {
                return false;
            };
            let (crits, raw_edges) = pt.placement_critical_edges(state, &self.ctx.coords, 750);
            if crits.is_empty() && ext_crits.is_empty() {
                return false;
            }
            self.reweight_nets(state, &crits, ext_crits, weights, costs);
            self.rebuild_crit_edges(state, &raw_edges, crit_edges);
            true
        };
        refresh_timing(state, weights, costs, crit_edges);

        self.staged_anneal(
            state,
            weights,
            costs,
            crit_edges,
            AnnealSchedule {
                seed,
                pool: &self.netted,
                stages: STAGES,
                moves_per_stage: per_stage,
                calibration_moves: (per_stage / 2).clamp(96, 1024),
                temp_scale: 384,
                radius: i32::from(meta.width.max(meta.height) / 3).max(2),
                max_radius: i32::from(meta.width.max(meta.height)).max(1),
                // Refresh timing weights + per-edge critical delay terms every 3 stages
                // (8x per anneal) so SA tracks shifting critical cones without churning.
                refresh_every: timing.map(|_| 3),
            },
            refresh_timing,
        )
    }

    /// Staged simulated annealing shared by global and incremental placement:
    /// calibrate the temperature on unbiased legal proposals, cool by 3/4 per
    /// stage while adapting the radius to the acceptance rate, `refresh` timing
    /// from the best state (`false` if nothing changed), finish with a greedy
    /// stage, and keep the best placement seen.
    fn staged_anneal(
        &self,
        state: &mut PhysState,
        weights: &mut [u64],
        costs: &mut [u64],
        crit_edges: &mut CritEdges,
        sched: AnnealSchedule<'_>,
        mut refresh: impl FnMut(&PhysState, &mut [u64], &mut [u64], &mut CritEdges) -> bool,
    ) -> Result<(), PlaceError> {
        let (pool, mut radius) = (sched.pool, sched.radius);
        let rng = &mut XorShift64::new(sched.seed);
        let trial = &mut Trial::default();
        self.init_bboxes(state, &mut trial.bboxes);
        let (mut sum, mut samples) = (0u64, 0u64);
        for _ in 0..sched.calibration_moves {
            if self.random_trial(pool, state, crit_edges, trial, rng, radius)? {
                if self.legal_trial(state, trial) {
                    let magnitude = self
                        .score_trial(state, trial, weights, costs, crit_edges)
                        .unsigned_abs();
                    if magnitude != 0 {
                        sum = sum.saturating_add(magnitude);
                        samples += 1;
                    }
                }
                state.rollback(&mut trial.journal);
            }
        }
        let mut temp_q8 = (sum / samples.max(1))
            .saturating_mul(sched.temp_scale)
            .max(1);
        let mut total_cost = placement_cost(costs, crit_edges);
        let mut best_cost = total_cost;
        let mut best_state = state.clone();
        for stage in 0..sched.stages {
            if sched
                .refresh_every
                .is_some_and(|k| stage > 0 && stage % k == 0)
            {
                let restored = total_cost > best_cost;
                if restored {
                    state.restore_from(&best_state);
                    self.init_bboxes(state, &mut trial.bboxes);
                }
                if refresh(state, weights, costs, crit_edges) {
                    total_cost = placement_cost(costs, crit_edges);
                    best_cost = total_cost;
                    best_state.restore_from(state);
                } else if restored {
                    self.recompute_costs(state, weights, costs, crit_edges);
                    total_cost = best_cost;
                }
            }
            let greedy = stage + 1 == sched.stages;
            let (mut proposed, mut accepted) = (0, 0);
            for _ in 0..sched.moves_per_stage {
                if !self.random_trial(pool, state, crit_edges, trial, rng, radius)? {
                    continue;
                }
                proposed += 1;
                let delta = self.score_trial(state, trial, weights, costs, crit_edges);
                let accept = delta < 0
                    || (!greedy
                        && (delta == 0 || {
                            let ratio_q8 = (delta as u64).saturating_mul(1 << 16) / temp_q8;
                            u64::from(rng.next_u32()) < exp_neg_q8(ratio_q8)
                        }));
                if accept && self.legal_trial(state, trial) {
                    self.accept_trial(state, trial, costs, crit_edges);
                    total_cost += delta;
                    accepted += 1;
                } else {
                    state.rollback(&mut trial.journal);
                }
            }
            if total_cost < best_cost {
                best_cost = total_cost;
                best_state.restore_from(state);
            }
            temp_q8 = (temp_q8.saturating_mul(3) / 4).max(1);
            let rate_pm = accepted * 1000 / proposed.max(1);
            // Round to nearest so a ~44% acceptance rate maintains the window.
            radius = ((radius * (560 + rate_pm) + 500) / 1000).clamp(1, sched.max_radius);
        }
        if best_cost < total_cost {
            state.restore_from(&best_state);
            self.init_bboxes(state, &mut trial.bboxes);
            self.recompute_costs(state, weights, costs, crit_edges);
        }
        Ok(())
    }

    /// Set each net's weight from its criticality (the larger of `crits` and
    /// `ext_crits`) and recompute its cost.
    fn reweight_nets(
        &self,
        state: &PhysState,
        crits: &BTreeMap<NetId, u32>,
        ext_crits: &BTreeMap<NetId, u32>,
        weights: &mut [u64],
        costs: &mut [u64],
    ) {
        for (ni, net) in self.nets.nets.iter().enumerate() {
            let c = crits
                .get(&net.id)
                .copied()
                .unwrap_or(0)
                .max(ext_crits.get(&net.id).copied().unwrap_or(0));
            weights[ni] = smooth_crit_weight(c, net.pins.len());
            costs[ni] = self.net_cost(state, ni, weights[ni]);
        }
    }

    /// Recompute every net and critical-edge cost at the current placement.
    fn recompute_costs(
        &self,
        state: &PhysState,
        weights: &[u64],
        costs: &mut [u64],
        crit_edges: &mut CritEdges,
    ) {
        for (n, cost) in costs.iter_mut().enumerate() {
            *cost = self.net_cost(state, n, weights[n]);
        }
        for (ei, &(drv, sink, w)) in crit_edges.edges.iter().enumerate() {
            crit_edges.costs[ei] = self.edge_cost(state, drv, sink, w);
        }
    }

    /// Search free anchors near the weighted median of incident external pins.
    fn relocate(
        &self,
        state: &mut PhysState,
        weights: &[u64],
        costs: &mut [u64],
        crit_edges: &mut CritEdges,
        trial: &mut Trial,
    ) -> Result<bool, PlaceError> {
        const MAX_ANCHORS: usize = 36;
        let (mut px, mut py) = (Vec::new(), Vec::new());
        let mut improved = false;
        for &i in &self.netted {
            let unit = &self.ctx.units[i];
            px.clear();
            py.clear();
            for &n in &self.unit_nets[i] {
                let net = &self.nets.nets[n];
                let pin_w = (weights[n] / (net.pins.len().saturating_sub(1).max(1) as u64)).max(1);
                for &pin in &net.pins {
                    if !unit.cells().any(|c| c == pin)
                        && let Some(p) = self.coord(state, pin)
                    {
                        px.push((p.x, pin_w));
                        py.push((p.y, pin_w));
                    }
                }
            }
            if !crit_edges.edges.is_empty() {
                for &ei in &crit_edges.by_unit[i] {
                    let (drv, sink, w) = crit_edges.edges[ei];
                    let other = if self.cell_to_unit[drv.0 as usize] == Some(i) {
                        sink
                    } else {
                        drv
                    };
                    if let Some(p) = self.coord(state, other) {
                        px.push((p.x, w));
                        py.push((p.y, w));
                    }
                }
            }
            if px.is_empty() {
                continue;
            }
            let target = TileCoord {
                x: weighted_median(&mut px),
                y: weighted_median(&mut py),
            };
            let cur = self.coord(state, unit.root);
            let is_single = unit.members.is_empty();
            let mut scanned = 0;
            let mut best = None;
            for bel in self.nearby_bels(target, 6) {
                if is_single && self.ctx.coords[bel.0 as usize] == cur {
                    continue;
                }
                if !self.try_move(state, crit_edges, trial, i, bel)? {
                    continue;
                }
                scanned += 1;
                let delta = self.score_trial(state, trial, weights, costs, crit_edges);
                if delta < 0
                    && best.is_none_or(|(d, _)| delta < d)
                    && self.legal_trial(state, trial)
                {
                    best = Some((delta, bel));
                }
                state.rollback(&mut trial.journal);
                if scanned == MAX_ANCHORS {
                    break;
                }
            }
            if let Some((_, bel)) = best {
                let applied = self.try_move(state, crit_edges, trial, i, bel)?;
                debug_assert!(applied);
                self.score_trial(state, trial, weights, costs, crit_edges);
                self.accept_trial(state, trial, costs, crit_edges);
                improved = true;
            }
        }
        Ok(improved)
    }

    fn greedy_swaps(
        &self,
        state: &mut PhysState,
        weights: &[u64],
        costs: &mut [u64],
        crit_edges: &mut CritEdges,
        trial: &mut Trial,
    ) -> Result<bool, PlaceError> {
        const MAX_PARTNERS: usize = 24;
        let mut improved = false;
        for &i in &self.netted {
            let Some(cur) = self.coord(state, self.ctx.units[i].root) else {
                continue;
            };
            let is_single = self.ctx.units[i].members.is_empty();
            let mut scanned = 0;
            for bel in self.nearby_bels(cur, 5) {
                if is_single && self.ctx.coords[bel.0 as usize] == Some(cur) {
                    continue;
                }
                let Some(j) = self.root_at(state, bel) else {
                    continue;
                };
                if !self.try_swap(state, crit_edges, trial, i, j)? {
                    continue;
                }
                scanned += 1;
                if self.score_trial(state, trial, weights, costs, crit_edges) < 0
                    && self.legal_trial(state, trial)
                {
                    self.accept_trial(state, trial, costs, crit_edges);
                    improved = true;
                    break;
                }
                state.rollback(&mut trial.journal);
                if scanned == MAX_PARTNERS {
                    break;
                }
            }
        }
        Ok(improved)
    }

    /// Targeted critical-path tightening: moves *or swaps* units on high-criticality
    /// nets or per-sink critical edges (`crit >= 750`, including >64-pin nets)
    /// directly into the neighborhood of their criticality-weighted median,
    /// refreshing in-placer timing between passes.
    fn tighten_critical(
        &self,
        state: &mut PhysState,
        bufs: &mut RefineBuffers<'_>,
        trial: &mut Trial,
        guidance: CriticalGuidance<'_>,
    ) -> Result<(), PlaceError> {
        let (pt, ext_crits, ext_edges, allow_cluster_evict) = match guidance {
            CriticalGuidance::Placer { pt, ext_crits } => (pt, ext_crits, &[][..], false),
            CriticalGuidance::Routed {
                pt,
                ext_crits,
                ext_edges,
            } => (pt, ext_crits, ext_edges, true),
        };
        let weights = &mut *bufs.weights;
        let costs = &mut *bufs.costs;
        let crit_edges = &mut *bufs.crit_edges;
        const CRIT_MIN: u32 = 750;
        const PASSES: usize = 6;
        const MAX_CRIT_UNITS: usize = 256;
        const MAX_CANDIDATES: usize = 64;

        let (mut px, mut py) = (Vec::new(), Vec::new());
        let mut unit_i_cells: Vec<CellId> = Vec::new();
        let mut touched_cells: Vec<CellId> = Vec::new();
        let mut displaced_cells: Vec<CellId> = Vec::new();
        for _ in 0..PASSES {
            let (live, mut raw_edges, snap) =
                pt.placement_critical_edges_with_snapshot(state, &self.ctx.coords, 650);
            raw_edges.extend_from_slice(ext_edges);
            if live.is_empty() && ext_crits.is_empty() && raw_edges.is_empty() {
                break;
            }
            self.reweight_nets(state, &live, ext_crits, weights, costs);
            self.rebuild_crit_edges(state, &raw_edges, crit_edges);

            let mut crit_units: Vec<(u32, usize)> = self
                .movable
                .iter()
                .filter_map(|&i| {
                    let net_c = self.unit_nets[i]
                        .iter()
                        .map(|&ni| {
                            let nid = self.nets.nets[ni].id;
                            live.get(&nid)
                                .copied()
                                .unwrap_or(0)
                                .max(ext_crits.get(&nid).copied().unwrap_or(0))
                        })
                        .max()
                        .unwrap_or(0);
                    let edge_c = if crit_edges.by_unit.get(i).is_some_and(|v| !v.is_empty()) {
                        CRIT_MIN
                    } else {
                        0
                    };
                    let max_c = net_c.max(edge_c);
                    (max_c >= CRIT_MIN).then_some((max_c, i))
                })
                .collect();
            if crit_units.is_empty() {
                break;
            }
            crit_units.sort_unstable_by_key(|&(c, i)| (std::cmp::Reverse(c), i));
            crit_units.truncate(MAX_CRIT_UNITS);

            let mut improved = false;
            for (_, i) in crit_units {
                let unit = &self.ctx.units[i];
                px.clear();
                py.clear();
                for &n in &self.unit_nets[i] {
                    let net = &self.nets.nets[n];
                    let pin_w =
                        (weights[n] / (net.pins.len().saturating_sub(1).max(1) as u64)).max(1);
                    for &pin in &net.pins {
                        if !unit.cells().any(|c| c == pin)
                            && let Some(p) = self.coord(state, pin)
                        {
                            px.push((p.x, pin_w));
                            py.push((p.y, pin_w));
                        }
                    }
                }
                let mut crit_box: Option<(u16, u16, u16, u16)> = None;
                if !crit_edges.edges.is_empty() {
                    for &ei in &crit_edges.by_unit[i] {
                        let (drv, sink, w) = crit_edges.edges[ei];
                        let other = if self.cell_to_unit[drv.0 as usize] == Some(i) {
                            sink
                        } else {
                            drv
                        };
                        if let Some(p) = self.coord(state, other) {
                            px.push((p.x, w));
                            py.push((p.y, w));
                            crit_box = Some(match crit_box {
                                Some((x0, x1, y0, y1)) => {
                                    (x0.min(p.x), x1.max(p.x), y0.min(p.y), y1.max(p.y))
                                }
                                None => (p.x, p.x, p.y, p.y),
                            });
                        }
                    }
                }
                if px.is_empty() {
                    continue;
                }
                let target = TileCoord {
                    x: weighted_median(&mut px),
                    y: weighted_median(&mut py),
                };
                let crit_mid = crit_box.map(|(x0, x1, y0, y1)| TileCoord {
                    x: u16::midpoint(x0, x1),
                    y: u16::midpoint(y0, y1),
                });
                type TightenKey = (i64, i32, i64, i64);
                #[derive(Clone, Copy)]
                enum TightenMove {
                    Move(BelId),
                    Swap(usize),
                    EvictCluster(BelId),
                }
                let mut best: Option<(TightenKey, TightenMove)> = None;
                let origins = [
                    (Some(target), 6i32, MAX_CANDIDATES),
                    (crit_mid.filter(|&m| m != target), 4i32, 32usize),
                ];
                unit_i_cells.clear();
                unit_i_cells.extend(self.ctx.units[i].cells());
                let unit_i_before =
                    pt.local_cells_slack(&snap, state, &self.ctx.coords, &unit_i_cells);
                let unit_i_bel = state.bel_of(self.ctx.units[i].root).unwrap();
                let unit_i_len = self.ctx.units[i].members.len();
                for (origin_opt, radius, limit) in origins {
                    let Some(origin) = origin_opt else {
                        continue;
                    };
                    let mut scanned = 0usize;
                    for bel in self.nearby_bels(origin, radius) {
                        if !self.ctx.root_fits(&self.ctx.units[i], bel) {
                            continue;
                        }
                        let partner = self.root_at(state, bel);
                        let (mv, before_wns, before_tns) = if let Some(j) = partner
                            && j != i
                            && self.ctx.units[j].members.len() == unit_i_len
                            && self.ctx.root_fits(&self.ctx.units[j], unit_i_bel)
                        {
                            if !self.try_swap(state, crit_edges, trial, i, j)? {
                                continue;
                            }
                            touched_cells.clear();
                            touched_cells.extend_from_slice(&unit_i_cells);
                            touched_cells.extend(self.ctx.units[j].cells());
                            // Note: compute before-slack by briefly rolling back? No, compute before trying!
                            state.rollback(&mut trial.journal);
                            let (bw, bt) = pt.local_cells_slack(
                                &snap,
                                state,
                                &self.ctx.coords,
                                &touched_cells,
                            );
                            if !self.try_swap(state, crit_edges, trial, i, j)? {
                                continue;
                            }
                            (TightenMove::Swap(j), bw, bt)
                        } else if partner.is_none()
                            && state.cell_at(bel).is_none()
                            && self.try_move(state, crit_edges, trial, i, bel)?
                        {
                            touched_cells.clear();
                            touched_cells.extend_from_slice(&unit_i_cells);
                            (TightenMove::Move(bel), unit_i_before.0, unit_i_before.1)
                        } else if allow_cluster_evict && unit_i_len > 0 && unit_i_len <= 15 {
                            if !self.try_evict_move_cluster(
                                state,
                                crit_edges,
                                trial,
                                i,
                                bel,
                                &mut displaced_cells,
                            )? {
                                continue;
                            }
                            touched_cells.clear();
                            touched_cells.extend_from_slice(&unit_i_cells);
                            touched_cells.extend_from_slice(&displaced_cells);
                            state.rollback(&mut trial.journal);
                            let (bw, bt) = pt.local_cells_slack(
                                &snap,
                                state,
                                &self.ctx.coords,
                                &touched_cells,
                            );
                            if !self.try_evict_move_cluster(
                                state,
                                crit_edges,
                                trial,
                                i,
                                bel,
                                &mut displaced_cells,
                            )? {
                                continue;
                            }
                            (TightenMove::EvictCluster(bel), bw, bt)
                        } else {
                            continue;
                        };
                        scanned += 1;
                        let delta = self.score_trial(state, trial, weights, costs, crit_edges);
                        let (after_wns, after_tns) =
                            pt.local_cells_slack(&snap, state, &self.ctx.coords, &touched_cells);
                        let dwns = after_wns.saturating_sub(before_wns);
                        let dtns = after_tns.saturating_sub(before_tns);
                        let max_pos_delta = if before_wns < 500 && dwns > 0 {
                            (i64::from(dwns) * 20).min(12_000)
                        } else if before_wns < 500 && dwns == 0 && dtns > 0 {
                            (dtns * 5).min(3_000)
                        } else {
                            -1
                        };
                        let acceptable =
                            (dwns >= 0 && dtns >= 0 && delta < 0) || (delta <= max_pos_delta);
                        let score = i64::from(dwns) * 32 + dtns.clamp(-4_000, 4_000) * 4 - delta;
                        let key = (score, dwns, dtns, -delta);
                        if acceptable
                            && best.is_none_or(|(bk, _)| key > bk)
                            && self.legal_trial(state, trial)
                        {
                            best = Some((key, mv));
                        }
                        state.rollback(&mut trial.journal);
                        if scanned == limit {
                            break;
                        }
                    }
                }
                if let Some((_, mv)) = best {
                    let applied = match mv {
                        TightenMove::Swap(j) => self.try_swap(state, crit_edges, trial, i, j)?,
                        TightenMove::Move(bel) => {
                            self.try_move(state, crit_edges, trial, i, bel)?
                        }
                        TightenMove::EvictCluster(bel) => self.try_evict_move_cluster(
                            state,
                            crit_edges,
                            trial,
                            i,
                            bel,
                            &mut displaced_cells,
                        )?,
                    };
                    debug_assert!(applied);
                    self.score_trial(state, trial, weights, costs, crit_edges);
                    self.accept_trial(state, trial, costs, crit_edges);
                    improved = true;
                }
            }

            // Coordinated chain moves: pull tightly-coupled critical unit chains
            // (2..=4 units with `dist <= 3`) together toward their external
            // critical-edge midpoint (or halfway) to escape local plateaus.
            if self.tighten_critical_chains(
                state,
                &mut RefineBuffers {
                    weights,
                    costs,
                    crit_edges,
                },
                trial,
                pt,
                &snap,
            )? {
                improved = true;
            }
            if !improved {
                break;
            }
        }
        Ok(())
    }

    fn tighten_critical_chains(
        &self,
        state: &mut PhysState,
        bufs: &mut RefineBuffers<'_>,
        trial: &mut Trial,
        pt: &PlacementTiming<'_>,
        snap: &crate::timing::TimingSnapshot,
    ) -> Result<bool, PlaceError> {
        let weights = &*bufs.weights;
        let costs = &mut *bufs.costs;
        let crit_edges = &mut *bufs.crit_edges;
        const MIN_PAIR_EDGE_W: u64 = 3_500;
        const MAX_GROUPS: usize = 64;
        const MAX_TILES_PER_ORIGIN: usize = 12;

        if crit_edges.edges.is_empty() || snap.worst_reg <= 0 {
            return Ok(false);
        }
        // Build adjacency of tightly-coupled critical single-cell pairs (`dist <= 3`).
        let mut pairs: Vec<(u64, usize, usize)> = Vec::new();
        for &(drv, sink, w) in &crit_edges.edges {
            if w < MIN_PAIR_EDGE_W {
                continue;
            }
            // Only movable units have an entry here. A fixed unit keeps its BEL,
            // so it cannot join a group that moves.
            let (Some(ua), Some(ub)) = (
                self.root_to_unit[drv.0 as usize],
                self.root_to_unit[sink.0 as usize],
            ) else {
                continue;
            };
            if ua == ub
                || !self.ctx.units[ua].members.is_empty()
                || !self.ctx.units[ub].members.is_empty()
            {
                continue;
            }
            let (Some(ca), Some(cb)) = (
                self.coord(state, self.ctx.units[ua].root),
                self.coord(state, self.ctx.units[ub].root),
            ) else {
                continue;
            };
            let dist = ca.x.abs_diff(cb.x) + ca.y.abs_diff(cb.y);
            if dist <= 16 {
                let (lo, hi) = if ua < ub { (ua, ub) } else { (ub, ua) };
                pairs.push((w, lo, hi));
            }
        }
        if pairs.is_empty() {
            return Ok(false);
        }
        pairs.sort_unstable_by_key(|&(w, lo, hi)| (std::cmp::Reverse(w), lo, hi));

        // Collect unique 2-unit pairs and greedily grown 3..=4-unit critical chains.
        let mut groups: Vec<Vec<usize>> = Vec::with_capacity(MAX_GROUPS);
        for &(_, lo, hi) in &pairs {
            if groups.len() >= MAX_GROUPS {
                break;
            }
            let mut pair = vec![lo, hi];
            pair.sort_unstable();
            if !groups.contains(&pair) {
                groups.push(pair.clone());
            }
            // Grow up to 4 units by adding strongest adjacent tightly-coupled critical units.
            let mut chain = pair;
            while chain.len() < 4 {
                let next = pairs.iter().find_map(|&(_, a, b)| {
                    if chain.contains(&a) && !chain.contains(&b) {
                        Some(b)
                    } else if chain.contains(&b) && !chain.contains(&a) {
                        Some(a)
                    } else {
                        None
                    }
                });
                let Some(nu) = next else {
                    break;
                };
                chain.push(nu);
                chain.sort_unstable();
                if groups.len() < MAX_GROUPS && !groups.contains(&chain) {
                    groups.push(chain.clone());
                }
            }
        }
        // Try larger chains (4 -> 3 -> 2) first so whole U-turn blocks move cleanly.
        groups.sort_by_key(|g| std::cmp::Reverse(g.len()));

        let mut improved = false;
        let mut touched_cells: Vec<CellId> = Vec::new();
        for group in groups {
            let mut cur_box: Option<(u16, u16, u16, u16)> = None;
            for &u in &group {
                let Some(p) = self.coord(state, self.ctx.units[u].root) else {
                    cur_box = None;
                    break;
                };
                cur_box = Some(match cur_box {
                    Some((x0, x1, y0, y1)) => (x0.min(p.x), x1.max(p.x), y0.min(p.y), y1.max(p.y)),
                    None => (p.x, p.x, p.y, p.y),
                });
            }
            let Some((cx0, cx1, cy0, cy1)) = cur_box else {
                continue;
            };
            let cur_mid = TileCoord {
                x: u16::midpoint(cx0, cx1),
                y: u16::midpoint(cy0, cy1),
            };
            // External critical-edge bounding-box midpoint (excluding internal group edges).
            let mut ext_box: Option<(u16, u16, u16, u16)> = None;
            for &u in &group {
                for &ei in &crit_edges.by_unit[u] {
                    let (drv, sink, _) = crit_edges.edges[ei];
                    let other = if self.cell_to_unit[drv.0 as usize] == Some(u) {
                        sink
                    } else {
                        drv
                    };
                    if let Some(ou) = self.cell_to_unit[other.0 as usize]
                        && group.contains(&ou)
                    {
                        continue;
                    }
                    if let Some(p) = self.coord(state, other) {
                        ext_box = Some(match ext_box {
                            Some((x0, x1, y0, y1)) => {
                                (x0.min(p.x), x1.max(p.x), y0.min(p.y), y1.max(p.y))
                            }
                            None => (p.x, p.x, p.y, p.y),
                        });
                    }
                }
            }
            let Some((x0, x1, y0, y1)) = ext_box else {
                continue;
            };
            let ext_mid = TileCoord {
                x: u16::midpoint(x0, x1),
                y: u16::midpoint(y0, y1),
            };
            if ext_mid.x.abs_diff(cur_mid.x) + ext_mid.y.abs_diff(cur_mid.y) < 2 {
                continue;
            }
            let half_mid = TileCoord {
                x: u16::midpoint(cur_mid.x, ext_mid.x),
                y: u16::midpoint(cur_mid.y, ext_mid.y),
            };
            let origins = [
                Some(ext_mid),
                (half_mid != ext_mid && half_mid != cur_mid).then_some(half_mid),
            ];

            type GroupKey = (i64, i32, i64, i64);
            let mut best: Option<(GroupKey, Vec<BelId>)> = None;
            let mut cand_bels: Vec<BelId> = Vec::with_capacity(group.len());
            for origin in origins.into_iter().flatten() {
                let mut tiles_checked = 0usize;
                for r in 0..=4i32 {
                    if tiles_checked >= MAX_TILES_PER_ORIGIN {
                        break;
                    }
                    for dy in -r..=r {
                        let dx_abs = r - dy.abs();
                        for dx in [Some(-dx_abs), (dx_abs != 0).then_some(dx_abs)]
                            .into_iter()
                            .flatten()
                        {
                            if tiles_checked >= MAX_TILES_PER_ORIGIN {
                                break;
                            }
                            let (Ok(tx), Ok(ty)) = (
                                u16::try_from(i32::from(origin.x) + dx),
                                u16::try_from(i32::from(origin.y) + dy),
                            ) else {
                                continue;
                            };
                            let tile_bels = self.ctx.tiles.tile_bels(tx, ty);
                            if tile_bels.len() < group.len() {
                                continue;
                            }
                            cand_bels.clear();
                            let mut ok = true;
                            for &u in &group {
                                let unit = &self.ctx.units[u];
                                let chosen = tile_bels
                                    .iter()
                                    .copied()
                                    .find(|&b| {
                                        !cand_bels.contains(&b)
                                            && state.cell_at(b).is_none()
                                            && self.ctx.root_fits(unit, b)
                                    })
                                    .or_else(|| {
                                        tile_bels.iter().copied().find(|&b| {
                                            !cand_bels.contains(&b)
                                                && self.ctx.root_fits(unit, b)
                                                && self.root_at(state, b).is_some_and(|j| {
                                                    !group.contains(&j)
                                                        && self.ctx.units[j].members.is_empty()
                                                })
                                        })
                                    });
                                if let Some(b) = chosen {
                                    cand_bels.push(b);
                                } else {
                                    ok = false;
                                    break;
                                }
                            }
                            if !ok {
                                continue;
                            }
                            tiles_checked += 1;

                            touched_cells.clear();
                            for &u in &group {
                                touched_cells.push(self.ctx.units[u].root);
                            }
                            for &b in &cand_bels {
                                if let Some(j) = self.root_at(state, b) {
                                    touched_cells.push(self.ctx.units[j].root);
                                }
                            }
                            let (before_wns, before_tns) =
                                pt.local_cells_slack(snap, state, &self.ctx.coords, &touched_cells);

                            if !self
                                .try_group_relocate(state, crit_edges, trial, &group, &cand_bels)?
                            {
                                continue;
                            }
                            let delta = self.score_trial(state, trial, weights, costs, crit_edges);
                            let (after_wns, after_tns) =
                                pt.local_cells_slack(snap, state, &self.ctx.coords, &touched_cells);
                            let dwns = after_wns.saturating_sub(before_wns);
                            let dtns = after_tns.saturating_sub(before_tns);
                            let cap = 12_000 + (group.len() as i64 - 2) * 3_000;
                            let max_pos_delta = if before_wns < 500 && dwns > 0 {
                                (i64::from(dwns) * 24).min(cap)
                            } else {
                                -1
                            };
                            let acceptable =
                                (dwns >= 0 && dtns >= 0 && delta < 0) || (delta <= max_pos_delta);
                            let score =
                                i64::from(dwns) * 32 + dtns.clamp(-4_000, 4_000) * 4 - delta;
                            let key = (score, dwns, dtns, -delta);
                            if acceptable
                                && best.as_ref().is_none_or(|&(bk, _)| key > bk)
                                && self.legal_trial(state, trial)
                            {
                                best = Some((key, cand_bels.clone()));
                            }
                            state.rollback(&mut trial.journal);
                        }
                    }
                }
            }
            if let Some((_, bels)) = best {
                let applied = self.try_group_relocate(state, crit_edges, trial, &group, &bels)?;
                debug_assert!(applied);
                self.score_trial(state, trial, weights, costs, crit_edges);
                self.accept_trial(state, trial, costs, crit_edges);
                improved = true;
            }
        }
        Ok(improved)
    }

    fn nearby_bels(&self, origin: TileCoord, radius: i32) -> impl Iterator<Item = BelId> + '_ {
        (0..=radius)
            .flat_map(move |r| {
                (-r..=r).flat_map(move |dy| {
                    let dx = r - dy.abs();
                    [Some(-dx), (dx != 0).then_some(dx)]
                        .into_iter()
                        .flatten()
                        .filter_map(move |dx| {
                            let x = u16::try_from(i32::from(origin.x) + dx).ok()?;
                            let y = u16::try_from(i32::from(origin.y) + dy).ok()?;
                            Some((x, y))
                        })
                })
            })
            .flat_map(|(x, y)| self.ctx.tiles.tile_bels(x, y).iter().copied())
    }
}

/// Mild, cliff-free net HPWL criticality weight (`1.0x` at `c=0` up to `3.0x` at
/// `c=1000`, attenuated by `1/sqrt(fanout)` for multi-sink nets). Per-edge
/// `CritEdges` carries the strong timing pull for critical `(drv, sink)` pairs
/// so non-critical sinks on multi-fanout nets do not drag drivers off-path.
#[inline]
fn smooth_crit_weight(crit: u32, pin_count: usize) -> u64 {
    let c = u64::from(crit.min(1000));
    let c2 = (c * c) / 1000;
    let c4 = (c2 * c2) / 1000;
    // Steep VPR/nextpnr-style criticality curve (`1x` at crit=0, `~2.2x` at
    // crit=500, `~15x` at crit=1000) so truly critical paths win over
    // non-critical fanouts during SA and incremental TD placement.
    let base = 1000 + 2 * c2 + 12 * c4;
    let fanout_div = if pin_count > 4 {
        ((pin_count as u64 - 1).isqrt()).max(1)
    } else {
        1
    };
    (base / fanout_div).max(100)
}

fn weighted_median(points: &mut [(u16, u64)]) -> u16 {
    points.sort_unstable();
    let half = points.iter().map(|&(_, w)| w).sum::<u64>().div_ceil(2);
    let mut weight = 0;
    for &(p, w) in points.iter() {
        weight += w;
        if weight >= half {
            return p;
        }
    }
    unreachable!("median of an empty pin set")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn recompute_bbox(pins: &[TileCoord]) -> NetBBox {
        let mut min_x = u16::MAX;
        let mut max_x = 0u16;
        let mut min_y = u16::MAX;
        let mut max_y = 0u16;
        for &c in pins {
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
        }
        let mut cnt_min_x = 0u16;
        let mut cnt_max_x = 0u16;
        let mut cnt_min_y = 0u16;
        let mut cnt_max_y = 0u16;
        for &c in pins {
            if c.x == min_x {
                cnt_min_x += 1;
            }
            if c.x == max_x {
                cnt_max_x += 1;
            }
            if c.y == min_y {
                cnt_min_y += 1;
            }
            if c.y == max_y {
                cnt_max_y += 1;
            }
        }
        NetBBox {
            min_x,
            max_x,
            min_y,
            max_y,
            cnt_min_x,
            cnt_max_x,
            cnt_min_y,
            cnt_max_y,
        }
    }

    #[test]
    fn net_bbox_incremental_matches_full_recompute() {
        let mut state = 0x1234_5678_9abc_def0u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };

        let mut fast_hits = 0usize;
        let mut fallbacks = 0usize;
        for _ in 0..20 {
            let n_pins = 5 + (next() as usize % 12);
            let mut pins: Vec<TileCoord> = (0..n_pins)
                .map(|_| TileCoord {
                    x: (next() % 10) as u16,
                    y: (next() % 10) as u16,
                })
                .collect();
            let mut bbox = recompute_bbox(&pins);

            for _ in 0..200 {
                let idx = next() as usize % n_pins;
                let old = pins[idx];
                let new = TileCoord {
                    x: (next() % 12) as u16,
                    y: (next() % 12) as u16,
                };
                let fast_hpwl = bbox.fast_hpwl_after_move(old, new);
                pins[idx] = new;
                let expected = recompute_bbox(&pins);
                let expected_hpwl = u64::from(expected.max_x - expected.min_x)
                    + u64::from(expected.max_y - expected.min_y);
                if let Some(hpwl) = fast_hpwl {
                    assert_eq!(
                        hpwl, expected_hpwl,
                        "fast_hpwl mismatch on {old:?} -> {new:?}"
                    );
                    fast_hits += 1;
                } else {
                    fallbacks += 1;
                }
                if !bbox.try_apply_move(old, new) {
                    bbox = recompute_bbox(&pins);
                }
                assert_eq!(bbox, expected, "bbox drift after {old:?} -> {new:?}");
            }
        }
        assert!(fast_hits > 1000 && fallbacks > 200);
    }
}
