use crate::{
    PhysState, PlaceError, UndoJournal,
    global::SteeringNets,
    legalize::{Assignment, PlacementCtx},
    rng::{XorShift64, exp_neg_q8},
    timing::PlacementTiming,
};
use siloom_ir::{CellId, NetId};
use siloom_physdb::{BelId, TileCoord};
use std::collections::BTreeMap;

pub(crate) struct RelocCtx<'a, 'db> {
    ctx: &'a PlacementCtx<'db>,
    nets: &'a SteeringNets,
    unit_nets: Vec<Vec<usize>>,
    movable: Vec<usize>,
    netted: Vec<usize>,
    root_to_unit: Vec<Option<usize>>,
}

#[derive(Default)]
struct Trial {
    journal: UndoJournal,
    assignment: Assignment,
    pairs: Vec<(CellId, CellId)>,
    moved: Vec<CellId>,
    sources: Vec<TileCoord>,
    touched: Vec<usize>,
    costs: Vec<u64>,
}

impl RelocCtx<'_, '_> {
    pub fn new<'a, 'db>(ctx: &'a PlacementCtx<'db>, nets: &'a SteeringNets) -> RelocCtx<'a, 'db> {
        let mut movable = Vec::new();
        let mut netted = Vec::new();
        let mut root_to_unit = vec![None; nets.by_cell.len()];
        let mut unit_nets = Vec::with_capacity(ctx.units.len());
        for (i, u) in ctx.units.iter().enumerate() {
            let mut incident: Vec<_> = u
                .cells()
                .flat_map(|c| nets.by_cell[c.0 as usize].iter().copied())
                .collect();
            incident.sort_unstable();
            incident.dedup();
            if !u.cells().any(|c| ctx.packed.fixed_bels.contains_key(&c)) {
                root_to_unit[u.root.0 as usize] = Some(i);
                movable.push(i);
                if !incident.is_empty() {
                    netted.push(i);
                }
            }
            unit_nets.push(incident);
        }
        RelocCtx {
            ctx,
            nets,
            unit_nets,
            movable,
            netted,
            root_to_unit,
        }
    }

    pub fn run(
        &self,
        state: &mut PhysState,
        moves_per_unit: usize,
        passes: usize,
        seed: u64,
        timing: Option<&PlacementTiming>,
        ext_crits: &BTreeMap<NetId, u32>,
    ) -> Result<(), PlaceError> {
        let mut weights: Vec<u64> = self.nets.nets.iter().map(|n| n.weight).collect();
        let mut costs: Vec<_> = (0..self.nets.nets.len())
            .map(|n| self.net_cost(state, n, weights[n]))
            .collect();
        let mut trial = Trial::default();
        self.anneal(
            state,
            &mut weights,
            &mut costs,
            &mut trial,
            moves_per_unit,
            seed,
            timing,
            ext_crits,
        )?;
        for _ in 0..passes {
            let relocated = self.relocate(state, &weights, &mut costs, &mut trial)?;
            let swapped = self.greedy_swaps(state, &weights, &mut costs, &mut trial)?;
            if !relocated && !swapped {
                break;
            }
        }
        if let Some(pt) = timing {
            self.tighten_critical(state, &mut weights, &mut costs, &mut trial, pt, ext_crits)?;
        }
        Ok(())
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
        state.cell_to_bel[cell.0 as usize].and_then(|bel| self.ctx.coords[bel.0 as usize])
    }

    fn root_at(&self, state: &PhysState, bel: BelId) -> Option<usize> {
        state.bel_to_cell[bel.0 as usize].and_then(|c| self.root_to_unit[c.0 as usize])
    }

    fn start_trial(&self, state: &PhysState, trial: &mut Trial, i: usize, j: Option<usize>) {
        trial.moved.clear();
        trial.sources.clear();
        trial.touched.clear();
        trial.touched.extend_from_slice(&self.unit_nets[i]);
        trial.moved.extend(self.ctx.units[i].cells());
        if let Some(j) = j {
            trial.touched.extend_from_slice(&self.unit_nets[j]);
            trial.touched.sort_unstable();
            trial.touched.dedup();
            trial.moved.extend(self.ctx.units[j].cells());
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
        trial: &mut Trial,
        i: usize,
        bel: BelId,
    ) -> Result<bool, PlaceError> {
        if state.bel_to_cell[bel.0 as usize].is_some()
            || !self
                .ctx
                .resolve(state, &self.ctx.units[i], bel, &mut trial.assignment)
        {
            return Ok(false);
        }
        self.start_trial(state, trial, i, None);
        for &(cell, dest) in &trial.assignment {
            state.place_cell(cell, dest, Some(&mut trial.journal))?;
        }
        Ok(true)
    }

    fn try_swap(
        &self,
        state: &mut PhysState,
        trial: &mut Trial,
        i: usize,
        j: usize,
    ) -> Result<bool, PlaceError> {
        if i == j {
            return Ok(false);
        }
        let (a, b) = (&self.ctx.units[i], &self.ctx.units[j]);
        let bel_of = |cell: CellId| state.cell_to_bel[cell.0 as usize].unwrap();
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
        self.start_trial(state, trial, i, Some(j));
        for &(ca, cb) in &trial.pairs {
            state.swap_cells(ca, cb, Some(&mut trial.journal))?;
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
                    .find_map(|b| state.bel_to_cell[b.0 as usize])
            {
                trial.moved.push(resident);
            }
        }
        self.ctx.is_legal(state, &trial.moved)
    }

    fn score_trial(
        &self,
        state: &PhysState,
        trial: &mut Trial,
        weights: &[u64],
        costs: &[u64],
    ) -> i64 {
        trial.costs.clear();
        let mut delta = 0;
        for &n in &trial.touched {
            let cost = self.net_cost(state, n, weights[n]);
            delta += cost as i64 - costs[n] as i64;
            trial.costs.push(cost);
        }
        delta
    }

    fn accept_trial(&self, trial: &mut Trial, costs: &mut [u64]) {
        for (&n, &cost) in trial.touched.iter().zip(&trial.costs) {
            costs[n] = cost;
        }
        trial.journal.clear();
    }

    fn random_trial(
        &self,
        state: &mut PhysState,
        trial: &mut Trial,
        rng: &mut XorShift64,
        radius: i32,
    ) -> Result<bool, PlaceError> {
        let i = self.netted[rng.below(self.netted.len() as u64) as usize];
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
            if let Some(j) = self.root_at(state, bel) {
                if self.try_swap(state, trial, i, j)? {
                    return Ok(true);
                }
            } else if self.try_move(state, trial, i, bel)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    #[allow(clippy::too_many_arguments)]
    fn anneal(
        &self,
        state: &mut PhysState,
        weights: &mut [u64],
        costs: &mut [u64],
        trial: &mut Trial,
        moves_per_unit: usize,
        seed: u64,
        timing: Option<&PlacementTiming>,
        ext_crits: &BTreeMap<NetId, u32>,
    ) -> Result<(), PlaceError> {
        const STAGES: usize = 24;
        const MAX_MOVES: usize = 300_000;
        if self.netted.is_empty() || moves_per_unit == 0 {
            return Ok(());
        }
        let meta = self.ctx.db.meta();
        let mut radius = i32::from(meta.width.max(meta.height) / 3).max(2);
        let mut rng = XorShift64::new(seed);
        let n = self.movable.len();
        // VPR-style N^(4/3) attempt scaling, with a cap for larger designs.
        let scale = (4..=16usize).rev().find(|&s| s.pow(3) <= n).unwrap_or(4);
        let total = n.saturating_mul(moves_per_unit).saturating_mul(scale) / 4;
        let per_stage = total.min(MAX_MOVES).div_ceil(STAGES);

        // Sample random *legal* proposals at the starting placement without
        // applying a greedy pass or otherwise biasing the sample by acceptance.
        let (mut sum, mut samples) = (0u64, 0u64);
        for _ in 0..(per_stage / 2).clamp(96, 1024) {
            if self.random_trial(state, trial, &mut rng, radius)? {
                if self.legal_trial(state, trial) {
                    let magnitude = self.score_trial(state, trial, weights, costs).unsigned_abs();
                    if magnitude != 0 {
                        sum = sum.saturating_add(magnitude);
                        samples += 1;
                    }
                }
                state.rollback(&mut trial.journal);
            }
        }
        let mut temp_q8 = (sum / samples.max(1)).saturating_mul(384).max(1);
        let mut total_cost: i64 = costs.iter().map(|&c| c as i64).sum();
        let mut best_cost = total_cost;
        let mut best_state = state.clone();
        for stage in 0..STAGES {
            // Once the first half of annealing has compacted the design, apply
            // moderate timing weights to the top critical paths (crit >= 500)
            // without destabilizing the temperature schedule for non-critical nets.
            if let Some(pt) = timing
                && (stage == STAGES / 2 || stage == (STAGES * 3) / 4)
            {
                if total_cost > best_cost {
                    state.cell_to_bel.copy_from_slice(&best_state.cell_to_bel);
                    state.bel_to_cell.copy_from_slice(&best_state.bel_to_cell);
                }
                let crits = pt.placement_criticality(state, &self.ctx.coords);
                if !crits.is_empty() || !ext_crits.is_empty() {
                    for (ni, net) in self.nets.nets.iter().enumerate() {
                        let c = crits
                            .get(&net.id)
                            .copied()
                            .unwrap_or(0)
                            .max(ext_crits.get(&net.id).copied().unwrap_or(0));
                        weights[ni] = smooth_crit_weight(c, net.pins.len());
                        costs[ni] = self.net_cost(state, ni, weights[ni]);
                    }
                    total_cost = costs.iter().map(|&c| c as i64).sum();
                    best_cost = total_cost;
                    best_state.cell_to_bel.copy_from_slice(&state.cell_to_bel);
                    best_state.bel_to_cell.copy_from_slice(&state.bel_to_cell);
                }
            }
            let greedy = stage + 1 == STAGES;
            let (mut proposed, mut accepted) = (0, 0);
            for _ in 0..per_stage {
                if !self.random_trial(state, trial, &mut rng, radius)? {
                    continue;
                }
                proposed += 1;
                let delta = self.score_trial(state, trial, weights, costs);
                let accept = delta < 0
                    || (!greedy
                        && (delta == 0 || {
                            let ratio_q8 = (delta as u64).saturating_mul(1 << 16) / temp_q8;
                            u64::from(rng.next_u32()) < exp_neg_q8(ratio_q8)
                        }));
                if accept && self.legal_trial(state, trial) {
                    self.accept_trial(trial, costs);
                    total_cost += delta;
                    accepted += 1;
                } else {
                    state.rollback(&mut trial.journal);
                }
            }
            if total_cost < best_cost {
                best_cost = total_cost;
                best_state.cell_to_bel.copy_from_slice(&state.cell_to_bel);
                best_state.bel_to_cell.copy_from_slice(&state.bel_to_cell);
            }
            temp_q8 = (temp_q8.saturating_mul(3) / 4).max(1);
            let rate_pm = accepted * 1000 / proposed.max(1);
            // Round to nearest so a ~44% acceptance rate maintains the window.
            radius = ((radius * (560 + rate_pm) + 500) / 1000)
                .clamp(1, i32::from(meta.width.max(meta.height)).max(1));
        }
        if best_cost < total_cost {
            state.cell_to_bel = best_state.cell_to_bel;
            state.bel_to_cell = best_state.bel_to_cell;
            state.revision += 1;
            for (n, cost) in costs.iter_mut().enumerate() {
                *cost = self.net_cost(state, n, weights[n]);
            }
        }
        Ok(())
    }

    /// Search free anchors near the weighted median of incident external pins.
    fn relocate(
        &self,
        state: &mut PhysState,
        weights: &[u64],
        costs: &mut [u64],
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
                let w = weights[n];
                for &pin in &net.pins {
                    if !unit.cells().any(|c| c == pin)
                        && let Some(p) = self.coord(state, pin)
                    {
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
            let mut scanned = 0;
            let mut best = None;
            for bel in self.nearby_bels(target, 6) {
                if !self.try_move(state, trial, i, bel)? {
                    continue;
                }
                scanned += 1;
                let delta = self.score_trial(state, trial, weights, costs);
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
                let applied = self.try_move(state, trial, i, bel)?;
                debug_assert!(applied);
                self.score_trial(state, trial, weights, costs);
                self.accept_trial(trial, costs);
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
        trial: &mut Trial,
    ) -> Result<bool, PlaceError> {
        const MAX_PARTNERS: usize = 24;
        let mut improved = false;
        for &i in &self.netted {
            let Some(cur) = self.coord(state, self.ctx.units[i].root) else {
                continue;
            };
            let mut scanned = 0;
            for bel in self.nearby_bels(cur, 5) {
                let Some(j) = self.root_at(state, bel) else {
                    continue;
                };
                if !self.try_swap(state, trial, i, j)? {
                    continue;
                }
                scanned += 1;
                if self.score_trial(state, trial, weights, costs) < 0
                    && self.legal_trial(state, trial)
                {
                    self.accept_trial(trial, costs);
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
    /// nets (`crit >= 800`) directly into the neighborhood of their criticality-weighted
    /// median, refreshing in-placer timing between passes so dense regions don't block
    /// critical cells from converging.
    fn tighten_critical(
        &self,
        state: &mut PhysState,
        weights: &mut [u64],
        costs: &mut [u64],
        trial: &mut Trial,
        pt: &PlacementTiming,
        ext_crits: &BTreeMap<NetId, u32>,
    ) -> Result<(), PlaceError> {
        const CRIT_MIN: u32 = 800;
        const PASSES: usize = 3;
        const MAX_CANDIDATES: usize = 48;

        let (mut px, mut py) = (Vec::new(), Vec::new());
        for _ in 0..PASSES {
            let live = pt.placement_criticality(state, &self.ctx.coords);
            if live.is_empty() && ext_crits.is_empty() {
                break;
            }
            for (ni, net) in self.nets.nets.iter().enumerate() {
                let c = live
                    .get(&net.id)
                    .copied()
                    .unwrap_or(0)
                    .max(ext_crits.get(&net.id).copied().unwrap_or(0));
                weights[ni] = smooth_crit_weight(c, net.pins.len());
                costs[ni] = self.net_cost(state, ni, weights[ni]);
            }

            let mut crit_units: Vec<(u32, usize)> = self
                .netted
                .iter()
                .filter_map(|&i| {
                    let max_c = self.unit_nets[i]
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
                    (max_c >= CRIT_MIN).then_some((max_c, i))
                })
                .collect();
            if crit_units.is_empty() {
                break;
            }
            crit_units.sort_unstable_by_key(|&(c, i)| (std::cmp::Reverse(c), i));

            let mut improved = false;
            for (_, i) in crit_units {
                let unit = &self.ctx.units[i];
                px.clear();
                py.clear();
                for &n in &self.unit_nets[i] {
                    let net = &self.nets.nets[n];
                    let w = weights[n];
                    for &pin in &net.pins {
                        if !unit.cells().any(|c| c == pin)
                            && let Some(p) = self.coord(state, pin)
                        {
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
                let mut scanned = 0usize;
                let mut best: Option<(i64, BelId, Option<usize>)> = None;
                for bel in self.nearby_bels(target, 4) {
                    let partner = self.root_at(state, bel);
                    let tried = if let Some(j) = partner {
                        self.try_swap(state, trial, i, j)?
                    } else {
                        self.try_move(state, trial, i, bel)?
                    };
                    if !tried {
                        continue;
                    }
                    scanned += 1;
                    let delta = self.score_trial(state, trial, weights, costs);
                    if delta < 0
                        && best.is_none_or(|(d, _, _)| delta < d)
                        && self.legal_trial(state, trial)
                    {
                        best = Some((delta, bel, partner));
                    }
                    state.rollback(&mut trial.journal);
                    if scanned == MAX_CANDIDATES {
                        break;
                    }
                }
                if let Some((_, bel, partner)) = best {
                    let applied = if let Some(j) = partner {
                        self.try_swap(state, trial, i, j)?
                    } else {
                        self.try_move(state, trial, i, bel)?
                    };
                    debug_assert!(applied);
                    self.score_trial(state, trial, weights, costs);
                    self.accept_trial(trial, costs);
                    improved = true;
                }
            }
            if !improved {
                break;
            }
        }
        Ok(())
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

/// Smooth, cliff-free criticality weight (`1.0x` at `c=0` up to `11x` at `c=1000`,
/// attenuated by `1/sqrt(fanout)` for high-fanout nets). Avoiding step discontinuities
/// prevents `c=805` nets from displacing `c=795` neighbors onto worse paths.
#[inline]
fn smooth_crit_weight(crit: u32, pin_count: usize) -> u64 {
    let c = u64::from(crit.min(1000));
    let base = 1000 + (c * c * c) / 100_000;
    let fanout_div = if pin_count > 8 {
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
