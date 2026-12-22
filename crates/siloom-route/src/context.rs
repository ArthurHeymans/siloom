//! The persistent router session and its negotiation loops.

use crate::graph::{ClassLookahead, PreparedGraph, UphillGraph};
use crate::heap::Scratch;
use crate::net::{NetSpec, collect_nets, route_order};
use crate::search::{CostModel, ForwardSearch, SearchMode, astar_to_target};
use crate::state::{IterStep, RouteEnv, RouteState, defer_stuck, net_used_wires, update_streak};
use crate::tile_la;
use crate::tree::{Keep, NetRouteConfig, compute_keep, route_net};
use crate::{
    COST_SCALE, CRITICALITY_CAP, Criticality, RouteDiff, RouteError, RouteOptions, RouteStats,
    RouteTarget, SinkCritKey,
};
use siloom_ir::NetId;
use siloom_physdb::{Arch, DelayTable, DeviceView, FastRouterGraph, PipId, PlacedRouted, WireId};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Mutex;

/// Iteration-dependent criticality cap for bounded incremental repair.
#[inline]
pub(crate) fn incremental_crit_cap(iter: usize) -> i64 {
    (980 - 20 * iter as i64).max(860)
}

/// Iteration-dependent criticality cap for full PathFinder routing.
///
/// Early iterations prioritize timing; later iterations progressively hand
/// priority to congestion resolution so contested critical nets converge
/// quickly instead of oscillating for dozens of iterations.
#[inline]
pub(crate) fn full_crit_cap(iter: usize) -> i64 {
    match iter {
        0 => CRITICALITY_CAP,
        1 => 970,
        2 => 960,
        3 => 950,
        4..=6 => (950 - 15 * (iter as i64 - 3)).max(900),
        _ => (905 - 45 * (iter as i64 - 6)).max(600),
    }
}

/// Persistent router session owning reusable PathFinder buffers, A* scratch
/// arrays, an optional Rayon thread pool, and a fallback [`PreparedGraph`] when
/// `db` does not expose a zero-copy [`FastRouterGraph`].
///
/// A context is bound to the device and architecture passed to
/// [`RouterCtx::new`]; every [`RouteTarget`] given to it must use the same
/// ones.
pub struct RouterCtx {
    owned_graph: Option<PreparedGraph>,
    uphill_graph: Option<UphillGraph>,
    class_lookahead: Option<ClassLookahead>,
    tile_la: Option<tile_la::TileLookahead>,
    tile_la_attempted: bool,
    delay_table: DelayTable,
    max_fabric_span: i64,
    state: RouteState,
    scratch: Scratch,
    worker_scratches: Vec<Mutex<Option<Scratch>>>,
    batch_wire_stamp: Vec<u32>,
    cur_batch_stamp: u32,
    pool: Option<rayon::ThreadPool>,
    last_stats: RouteStats,
    last_pin_moves: BTreeMap<SinkCritKey, String>,
}

impl RouterCtx {
    /// Prepare a reusable routing context for `db` with `num_threads` worker
    /// threads, calibrated for `arch` (its maximum fabric PIP span and
    /// logic-BEL delay seed pin).
    pub fn new(db: &dyn DeviceView, arch: &dyn Arch, num_threads: usize) -> Self {
        let delay_table = DelayTable::build(db, arch);
        Self::with_delay_table(db, arch, delay_table, num_threads)
    }

    /// Like [`Self::new`], reusing a prebuilt [`DelayTable`] so callers can
    /// share one calibrated table across placement, pin swapping, and routing.
    pub fn with_delay_table(
        db: &dyn DeviceView,
        arch: &dyn Arch,
        delay_table: DelayTable,
        num_threads: usize,
    ) -> Self {
        let max_span = i64::from(arch.max_fabric_pip_span().max(1));
        Self::new_with_parts(db, delay_table, max_span, num_threads)
    }

    fn new_with_parts(
        db: &dyn DeviceView,
        delay_table: DelayTable,
        max_fabric_span: i64,
        num_threads: usize,
    ) -> Self {
        let (owned_graph, num_wires) = match db.fast_router_graph() {
            Some(fg) => (None, fg.wire_coords.len()),
            None => {
                let g = PreparedGraph::new_with_max_span(db, max_fabric_span);
                let nw = g.wire_coords.len();
                (Some(g), nw)
            }
        };
        let threads = num_threads.max(1);
        let pool = if threads > 1 {
            rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .ok()
        } else {
            None
        };
        let worker_scratches = (0..threads).map(|_| Mutex::new(None)).collect();
        Self {
            owned_graph,
            uphill_graph: None,
            class_lookahead: None,
            tile_la: None,
            tile_la_attempted: false,
            delay_table,
            max_fabric_span,
            state: RouteState::new(num_wires, max_fabric_span),
            scratch: Scratch::new(num_wires),
            worker_scratches,
            batch_wire_stamp: vec![0u32; num_wires],
            cur_batch_stamp: 0,
            pool,
            last_stats: RouteStats::default(),
            last_pin_moves: BTreeMap::new(),
        }
    }

    /// Lazily build `uphill_graph`, static per-wire topology flags/classes, and
    /// the direction-aware `ClassLookahead` table once per `RouterCtx`.
    fn ensure_graph_meta(&mut self, graph: &FastRouterGraph<'_>) {
        if self.uphill_graph.is_none() {
            let up = UphillGraph::build(graph);
            self.state.init_static_meta(graph, &up);
            self.uphill_graph = Some(up);
        }
        if self.class_lookahead.is_none() {
            self.class_lookahead = Some(ClassLookahead::build(
                graph,
                &self.state.wires,
                self.max_fabric_span,
                self.pool.as_ref(),
            ));
        }
    }

    /// Run `f` on the device's own routing graph, or on the one extracted for
    /// this context.
    fn with_graph<T>(
        &mut self,
        db: &dyn DeviceView,
        f: impl FnOnce(&mut Self, &FastRouterGraph<'_>) -> T,
    ) -> T {
        if let Some(graph) = db.fast_router_graph() {
            return f(self, &graph);
        }
        let owned = self
            .owned_graph
            .take()
            .unwrap_or_else(|| PreparedGraph::new_with_max_span(db, self.max_fabric_span));
        let result = f(self, &owned.as_fast());
        self.owned_graph = Some(owned);
        result
    }

    fn reroute_net(
        &mut self,
        graph: &FastRouterGraph<'_>,
        spec: &NetSpec,
        step: IterStep,
    ) -> Result<(), RouteError> {
        let env = RouteEnv {
            graph,
            uphill: self.uphill_graph.as_ref(),
            delay_table: &self.delay_table,
            class_lookahead: self.class_lookahead.as_ref(),
            tile_la: self.tile_la.as_ref(),
        };
        self.state.reroute(&env, spec, step, &mut self.scratch)
    }

    /// Tile delay fields built on CPU, built on CUDA, or read from disk.
    pub fn lookahead_fields(&self) -> Option<(usize, usize, usize)> {
        self.tile_la.as_ref().map(|la| la.field_counts())
    }

    pub fn last_stats(&self) -> RouteStats {
        self.last_stats
    }

    /// Take the `(cell, old_port) -> new_port` reassignments chosen by the router's
    /// multi-target free-pin A* during the most recent routing call.
    pub fn take_pin_moves(&mut self) -> BTreeMap<SinkCritKey, String> {
        std::mem::take(&mut self.last_pin_moves)
    }

    /// Full timing-driven PathFinder route of every net, in batches of nets with
    /// disjoint bounding boxes, so the result does not depend on the thread count. With
    /// `opts.free_pins`, call [`Self::take_pin_moves`] after a successful route
    /// to retrieve the `(cell, old_port) -> new_port` reassignments chosen by A*.
    pub fn route(
        &mut self,
        target: RouteTarget<'_>,
        pr: &mut PlacedRouted,
        crit: Criticality<'_>,
        opts: RouteOptions<'_>,
    ) -> Result<(), RouteError> {
        let RouteTarget { db, arch, packed } = target;
        let Criticality {
            nets: net_criticality,
            sinks: sink_criticality,
        } = crit;
        let RouteOptions {
            max_iters,
            free_pins,
        } = opts;
        self.last_pin_moves.clear();
        self.with_graph(db, |ctx, graph| {
            let (nets, alt_records) = collect_nets(
                RouteTarget::new(db, arch, packed),
                graph,
                pr,
                Criticality::new(net_criticality, sink_criticality),
                free_pins,
            )?;
            ctx.state.clear();
            ctx.ensure_graph_meta(graph);
            ctx.ensure_tile_lookahead(db, graph, &nets);
            ctx.scratch.heap_pops = 0;
            ctx.scratch.edges_relaxed = 0;

            let out = ctx.negotiate(graph, nets, pr, max_iters);
            if out.is_ok() && !alt_records.is_empty() {
                for rec in alt_records {
                    if let Some(ws) = ctx.state.net_wires(rec.net_id)
                        && let Some((chosen_port, _)) = rec
                            .alts
                            .into_iter()
                            .find(|&(_, aw)| ws.binary_search(&aw).is_ok())
                        && chosen_port != rec.primary_port
                    {
                        ctx.last_pin_moves.insert(rec.key, chosen_port);
                    }
                }
            }
            out
        })
    }

    /// Initialise the tile-class lookahead on first use (when the device exposes
    /// wire tile classes) and extend it with any sink classes in `nets` not yet
    /// covered, so reused `RouterCtx` instances behave independently of call order.
    fn ensure_tile_lookahead(
        &mut self,
        db: &dyn DeviceView,
        graph: &FastRouterGraph<'_>,
        nets: &[NetSpec],
    ) {
        if !self.tile_la_attempted {
            self.tile_la_attempted = true;
            if let Some(raw_classes) = db.wire_tile_classes() {
                self.tile_la = tile_la::TileLookahead::new(graph, &self.state.wires, &raw_classes);
            }
        }
        let (Some(la), Some(up)) = (self.tile_la.as_mut(), self.uphill_graph.as_ref()) else {
            return;
        };
        let mut targets: Vec<WireId> = Vec::new();
        for spec in nets.iter().filter(|s| !s.is_clock) {
            targets.extend_from_slice(&spec.sinks);
            for alts in &spec.alt_targets {
                targets.extend(alts.iter().map(|&(w, _)| w));
            }
        }
        la.ensure_targets(
            up,
            &self.state.wires,
            &targets,
            self.max_fabric_span,
            self.pool.as_ref(),
            cfg!(feature = "gpu"),
        );
    }

    fn negotiate(
        &mut self,
        graph: &FastRouterGraph<'_>,
        mut nets: Vec<NetSpec>,
        pr: &mut PlacedRouted,
        max_iters: usize,
    ) -> Result<(), RouteError> {
        use rayon::prelude::*;

        const MAX_DISJOINT_BATCH: usize = 64;
        const PACK_HALO: i32 = 0;

        let num_wires = graph.wire_coords.len();
        let chip_area = i64::from(graph.width.max(1)) * i64::from(graph.height.max(1));

        // Deterministic base ordering: clocks first, then most critical first.
        nets.sort_by_key(route_order);
        let mut clock_indices = Vec::new();
        let mut fabric_iter0_indices = Vec::with_capacity(nets.len());
        for (i, spec) in nets.iter().enumerate() {
            if spec.is_clock {
                clock_indices.push(i);
            } else {
                fabric_iter0_indices.push(i);
            }
        }
        let mut fabric_conflict_indices = fabric_iter0_indices.clone();
        fabric_conflict_indices.sort_by_key(|&i| (nets[i].crit, nets[i].id));

        if self.batch_wire_stamp.len() != num_wires {
            self.batch_wire_stamp.resize(num_wires, 0);
            self.cur_batch_stamp = 0;
        }
        let mut parallel_pops: u64 = 0;
        let mut parallel_relaxed: u64 = 0;

        let mut pres_fac_fp: i64 = COST_SCALE / 2;
        let mut routed_count = 0usize;
        let mut streak: Vec<u32> = vec![0; nets.len()];
        let mut in_conflict: Vec<bool> = vec![false; nets.len()];

        for iter in 0..max_iters {
            let crit_cap = full_crit_cap(iter);
            // 1. Route any unrouted / conflicted clock nets serially first.
            for &ci in &clock_indices {
                let spec = &nets[ci];
                if self.state.needs_reroute(spec.id) {
                    self.reroute_net(
                        graph,
                        spec,
                        IterStep {
                            pres_fac_fp,
                            crit_cap,
                            iter,
                            max_iters,
                        },
                    )?;
                    routed_count += 1;
                }
            }

            // 2. Gather active fabric nets (most-critical first on iter 0,
            //    least-critical first on conflict iterations).
            let order = if iter == 0 {
                &fabric_iter0_indices
            } else {
                &fabric_conflict_indices
            };
            let mut active: Vec<usize> = order
                .iter()
                .copied()
                .filter(|&i| self.state.needs_reroute(nets[i].id))
                .collect();
            if iter > 0 {
                update_streak(&mut streak, &mut in_conflict, &active);
                defer_stuck(&streak, &mut active);
            }

            // 3. Pack active nets into deterministic bbox-disjoint batches (`PACK_HALO = 0`)
            //    so parallelism stays high on all iterations; if two nets in the same batch
            //    ever touch a shared wire, the later one is replayed serially at commit time.
            let mut batches: Vec<Vec<usize>> = Vec::new();
            let mut batch_boxes: Vec<Vec<(i32, i32, i32, i32)>> = Vec::new();
            let mut singleton_nets: Vec<usize> = Vec::new();
            for &idx in &active {
                let spec = &nets[idx];
                let x0 = spec.bbox.0 - PACK_HALO;
                let x1 = spec.bbox.1 + PACK_HALO;
                let y0 = spec.bbox.2 - PACK_HALO;
                let y1 = spec.bbox.3 + PACK_HALO;
                let area = i64::from((x1 - x0 + 1).max(1)) * i64::from((y1 - y0 + 1).max(1));
                if spec.sinks.len() > 64 || area * 3 > chip_area {
                    singleton_nets.push(idx);
                    continue;
                }
                let mut placed = false;
                let scan_start = batches.len().saturating_sub(128);
                for bi in scan_start..batches.len() {
                    if batches[bi].len() >= MAX_DISJOINT_BATCH {
                        continue;
                    }
                    let overlaps = batch_boxes[bi].iter().any(|&(bx0, bx1, by0, by1)| {
                        x0 <= bx1 && x1 >= bx0 && y0 <= by1 && y1 >= by0
                    });
                    if !overlaps {
                        batches[bi].push(idx);
                        batch_boxes[bi].push((x0, x1, y0, y1));
                        placed = true;
                        break;
                    }
                }
                if !placed {
                    batches.push(vec![idx]);
                    batch_boxes.push(vec![(x0, x1, y0, y1)]);
                }
            }
            for idx in singleton_nets {
                batches.push(vec![idx]);
            }

            // 4. Execute each batch: singletons serially, multi-net disjoint batches against
            //    a shared read-only snapshot (bit-exact across 1, 4, and 16 threads!).
            for batch in batches {
                if batch.len() == 1 {
                    let idx = batch[0];
                    let spec = &nets[idx];
                    if self.state.needs_reroute(spec.id) {
                        self.reroute_net(
                            graph,
                            spec,
                            IterStep {
                                pres_fac_fp,
                                crit_cap,
                                iter,
                                max_iters,
                            },
                        )?;
                        routed_count += 1;
                    }
                    continue;
                }

                // Rip up all nets in this disjoint batch before routing against the shared snapshot.
                let keeps: Vec<Option<Keep>> = batch
                    .iter()
                    .map(|&idx| compute_keep(graph, &self.state, &nets[idx]))
                    .collect();
                let keeps = &keeps;
                for &idx in &batch {
                    self.state.rip_up(nets[idx].id);
                    routed_count += 1;
                }

                let wires_snap = &self.state.wires;
                let delay_table = &self.delay_table;
                let class_lookahead = self.class_lookahead.as_ref();
                let tile_la = self.tile_la.as_ref();
                let cost = CostModel {
                    wires: wires_snap,
                    delay_table,
                    class_lookahead,
                    tile_la,
                    pres_fac_fp,
                    fabric_h_per_tile: graph.fabric_h_per_tile,
                    crit_cap,
                    max_fabric_span: self.max_fabric_span,
                };
                let nets_ref = &nets;
                let uphill_ref = self.uphill_graph.as_ref();
                let worker_scratches = &self.worker_scratches;
                let results: Vec<Result<Vec<PipId>, RouteError>> = if let Some(ref pool) = self.pool
                {
                    let n_slots = worker_scratches.len();
                    pool.install(|| {
                        batch
                            .par_iter()
                            .enumerate()
                            .map(|(bpos, &idx)| {
                                let tid = rayon::current_thread_index().unwrap_or(0) % n_slots;
                                let mut guard = worker_scratches[tid].lock().unwrap();
                                let local_scratch =
                                    guard.get_or_insert_with(|| Scratch::new(num_wires));
                                let spec = &nets_ref[idx];
                                route_net(
                                    graph,
                                    uphill_ref,
                                    spec,
                                    &cost,
                                    local_scratch,
                                    NetRouteConfig::for_iter(iter, max_iters, keeps[bpos].as_ref()),
                                )
                                .ok_or(RouteError::Unroutable(spec.id, iter + 1))
                            })
                            .collect()
                    })
                } else {
                    batch
                        .iter()
                        .enumerate()
                        .map(|(bpos, &idx)| {
                            let spec = &nets_ref[idx];
                            route_net(
                                graph,
                                uphill_ref,
                                spec,
                                &cost,
                                &mut self.scratch,
                                NetRouteConfig::for_iter(iter, max_iters, keeps[bpos].as_ref()),
                            )
                            .ok_or(RouteError::Unroutable(spec.id, iter + 1))
                        })
                        .collect()
                };

                // Commit in deterministic batch order; if a net touches any wire already
                // claimed by an earlier net in the SAME batch, replay it serially as a
                // whole-net reroute so there are zero intra-batch collisions.
                self.cur_batch_stamp = self.cur_batch_stamp.wrapping_add(1);
                if self.cur_batch_stamp == 0 {
                    self.batch_wire_stamp.fill(0);
                    self.cur_batch_stamp = 1;
                }
                let stamp_now = self.cur_batch_stamp;
                for (&idx, res) in batch.iter().zip(results) {
                    let spec = &nets[idx];
                    let pips = res?;
                    let used = net_used_wires(graph, spec.drv, &pips);
                    let collided_in_batch = used
                        .iter()
                        .any(|w| self.batch_wire_stamp[w.0 as usize] == stamp_now);
                    if collided_in_batch {
                        self.reroute_net(
                            graph,
                            spec,
                            IterStep {
                                pres_fac_fp,
                                crit_cap,
                                iter,
                                max_iters,
                            },
                        )?;
                        if let Some(ws) = self.state.net_wires(spec.id) {
                            for &w in ws {
                                self.batch_wire_stamp[w.0 as usize] = stamp_now;
                            }
                        }
                    } else {
                        for &w in &used {
                            self.batch_wire_stamp[w.0 as usize] = stamp_now;
                        }
                        self.state.commit_with_wires(spec, used, pips);
                    }
                }
            }

            // Accumulate parallel worker pop/edge counters.
            for slot in &self.worker_scratches {
                if let Some(ref mut s) = *slot.lock().unwrap() {
                    parallel_pops += s.heap_pops;
                    parallel_relaxed += s.edges_relaxed;
                    s.heap_pops = 0;
                    s.edges_relaxed = 0;
                }
            }

            let overused = self.state.update_history(iter);
            if overused == 0 {
                pr.net_pips = self.state.take_staged_pips();
                self.last_stats = RouteStats {
                    iterations: iter + 1,
                    heap_pops: self.scratch.heap_pops + parallel_pops,
                    edges_relaxed: self.scratch.edges_relaxed + parallel_relaxed,
                    nets_routed: routed_count,
                };
                return Ok(());
            }
            pres_fac_fp = if iter < 3 {
                pres_fac_fp.saturating_mul(3) / 2
            } else {
                pres_fac_fp.saturating_mul(2)
            }
            .min(COST_SCALE * 16_384);
        }

        let bad = nets
            .iter()
            .find(|s| self.state.needs_reroute(s.id))
            .or_else(|| nets.first())
            .map_or(NetId(0), |s| s.id);
        Err(RouteError::Unroutable(bad, max_iters))
    }

    /// Selectively rip up and reroute only `dirty_nets` (plus any nets that become
    /// congested with them), preserving all other existing routes in `pr.net_pips`.
    pub fn reroute_nets(
        &mut self,
        target: RouteTarget<'_>,
        pr: &mut PlacedRouted,
        dirty_nets: &[NetId],
        crit: Criticality<'_>,
        max_iters: usize,
    ) -> Result<RouteDiff, RouteError> {
        let RouteTarget { db, arch, packed } = target;
        let Criticality {
            nets: net_criticality,
            sinks: sink_criticality,
        } = crit;
        if dirty_nets.is_empty() {
            return Ok(RouteDiff::default());
        }
        self.with_graph(db, |ctx, graph| {
            let (mut nets, _) = collect_nets(
                RouteTarget::new(db, arch, packed),
                graph,
                pr,
                Criticality::new(net_criticality, sink_criticality),
                &BTreeMap::new(),
            )?;
            nets.sort_by_key(route_order);
            let dirty_set: BTreeSet<NetId> = dirty_nets.iter().copied().collect();
            ctx.ensure_graph_meta(graph);
            ctx.ensure_tile_lookahead(db, graph, &nets);
            ctx.scratch.heap_pops = 0;
            ctx.scratch.edges_relaxed = 0;
            ctx.state.seed_trial(graph, &nets, pr, &dirty_set);

            // Start with a moderate present-congestion penalty (`4x`) so `crit >= 950`
            // dirty nets can step onto low-criticality occupants' local wires while
            // still avoiding protected high-fanout nets (`256x` history). On `iter > 0`,
            // reroute conflicted nets least-critical first so non-critical occupants
            // vacate contested wires and critical nets keep their direct paths.
            let mut pres_fac_fp: i64 = COST_SCALE * 4;
            let mut routed_count = 0usize;
            let mut changed_nets: BTreeSet<NetId> = dirty_set.clone();
            let mut conflict_order: Vec<usize> = (0..nets.len()).collect();
            conflict_order.sort_by_key(|&idx| (nets[idx].crit, nets[idx].id));
            for iter in 0..max_iters {
                let crit_cap = incremental_crit_cap(iter);
                if iter == 0 {
                    for spec in &nets {
                        if ctx.state.needs_reroute(spec.id) {
                            changed_nets.insert(spec.id);
                            ctx.reroute_net(
                                graph,
                                spec,
                                IterStep {
                                    pres_fac_fp,
                                    crit_cap,
                                    iter,
                                    max_iters,
                                },
                            )?;
                            routed_count += 1;
                        }
                    }
                } else {
                    for &idx in &conflict_order {
                        let spec = &nets[idx];
                        if ctx.state.needs_reroute(spec.id) {
                            changed_nets.insert(spec.id);
                            ctx.reroute_net(
                                graph,
                                spec,
                                IterStep {
                                    pres_fac_fp,
                                    crit_cap,
                                    iter,
                                    max_iters,
                                },
                            )?;
                            routed_count += 1;
                        }
                    }
                }
                if ctx.state.update_history(iter) == 0 {
                    ctx.last_stats = RouteStats {
                        iterations: iter + 1,
                        heap_pops: ctx.scratch.heap_pops,
                        edges_relaxed: ctx.scratch.edges_relaxed,
                        nets_routed: routed_count,
                    };
                    return Ok(ctx.state.publish_trial(pr, changed_nets));
                }
                pres_fac_fp = pres_fac_fp.saturating_mul(2);
            }

            let bad = nets
                .iter()
                .find(|s| ctx.state.needs_reroute(s.id))
                .map(|s| s.id)
                .or_else(|| dirty_nets.first().copied())
                .unwrap_or(NetId(0));
            Err(RouteError::Unroutable(bad, max_iters))
        })
    }

    /// Single-branch ripup and reroute (`router2::ripup_arc` style) for ONE
    /// critical sink wire `target_sink` on `net_id` (including high-fanout
    /// `SR`/`CE` nets). Prunes only the exclusive tail leading to `target_sink`,
    /// preserves the shared trunk and all other sinks, routes `target_sink` with
    /// high timing criticality, and resolves any bumped low-criticality nets.
    pub fn reroute_sink_branch(
        &mut self,
        target: RouteTarget<'_>,
        pr: &mut PlacedRouted,
        net_id: NetId,
        target_sink: WireId,
        crit: Criticality<'_>,
        max_iters: usize,
    ) -> Result<RouteDiff, RouteError> {
        let RouteTarget { db, arch, packed } = target;
        let Criticality {
            nets: net_criticality,
            sinks: sink_criticality,
        } = crit;
        let Some(existing_pips) = pr.net_pips.get(&net_id).cloned() else {
            return Ok(RouteDiff::default());
        };
        self.with_graph(db, |ctx, graph| {
            let (mut nets, _) = collect_nets(
                RouteTarget::new(db, arch, packed),
                graph,
                pr,
                Criticality::new(net_criticality, sink_criticality),
                &BTreeMap::new(),
            )?;
            nets.sort_by_key(route_order);
            let Some(target_idx) = nets.iter().position(|s| s.id == net_id) else {
                return Ok(RouteDiff::default());
            };
            let target_spec = &nets[target_idx];
            if target_spec.is_clock || !target_spec.sinks.contains(&target_sink) {
                return Ok(RouteDiff::default());
            }

            // Build parent map & out-degree for `net_id`'s existing Steiner tree,
            // then prune ONLY the exclusive tail leading to `target_sink`.
            let mut parent_pip: BTreeMap<WireId, (WireId, PipId)> = BTreeMap::new();
            let mut out_deg: BTreeMap<WireId, usize> = BTreeMap::new();
            for &pid in &existing_pips {
                let u = graph.pip_src[pid.0 as usize];
                let v = graph.pip_dst[pid.0 as usize];
                parent_pip.insert(v, (u, pid));
                *out_deg.entry(u).or_insert(0) += 1;
            }
            let other_sinks: BTreeSet<WireId> = target_spec
                .sinks
                .iter()
                .copied()
                .filter(|&w| w != target_sink)
                .collect();
            let mut removed: BTreeSet<PipId> = BTreeSet::new();
            let mut cur = target_sink;
            while cur != target_spec.drv {
                if other_sinks.contains(&cur) || out_deg.get(&cur).copied().unwrap_or(0) > 0 {
                    break;
                }
                let Some(&(u, pid)) = parent_pip.get(&cur) else {
                    break;
                };
                removed.insert(pid);
                if let Some(d) = out_deg.get_mut(&u) {
                    *d = d.saturating_sub(1);
                }
                cur = u;
            }
            if removed.is_empty() {
                return Ok(RouteDiff::default());
            }

            let mut kept_pips: Vec<PipId> = existing_pips
                .iter()
                .copied()
                .filter(|p| !removed.contains(p))
                .collect();

            // BFS from `drv` along `kept_pips` to compute exact driver-to-wire
            // accumulated delays for `tree_seed_cost`.
            let mut adj: BTreeMap<WireId, Vec<(WireId, i32)>> = BTreeMap::new();
            for &pid in &kept_pips {
                let u = graph.pip_src[pid.0 as usize];
                let v = graph.pip_dst[pid.0 as usize];
                let d = graph.pip_delay_max[pid.0 as usize];
                adj.entry(u).or_default().push((v, d));
            }
            let mut tree_wires: Vec<WireId> = vec![target_spec.drv];
            let mut tree_delays: Vec<(WireId, i64)> = vec![(target_spec.drv, 0)];
            let mut q = std::collections::VecDeque::new();
            q.push_back((target_spec.drv, 0i64));
            let mut seen: BTreeSet<WireId> = BTreeSet::new();
            seen.insert(target_spec.drv);
            while let Some((u, du)) = q.pop_front() {
                if let Some(nexts) = adj.get(&u) {
                    for &(v, step) in nexts {
                        if seen.insert(v) {
                            let dv = du.saturating_add(i64::from(step.max(1)));
                            tree_wires.push(v);
                            tree_delays.push((v, dv));
                            q.push_back((v, dv));
                        }
                    }
                }
            }

            ctx.ensure_graph_meta(graph);
            ctx.scratch.heap_pops = 0;
            ctx.scratch.edges_relaxed = 0;
            let mut changed_nets = BTreeSet::from([net_id]);
            ctx.state.seed_trial(graph, &nets, pr, &changed_nets);
            ctx.state.commit(graph, target_spec, kept_pips.clone());

            // Route ONLY `target_sink` from the pruned tree with high timing priority.
            let pres_fac_fp: i64 = COST_SCALE * 4;
            let crit_cap = incremental_crit_cap(0);
            let stamp = ctx.scratch.next_tree_stamp();
            for &(w, d) in &tree_delays {
                let node = &mut ctx.scratch.nodes[w.0 as usize];
                node.tree_stamp = stamp;
                node.delay_from_drv = d;
            }
            let cost = ctx.state.cost(
                graph,
                &ctx.delay_table,
                ctx.class_lookahead.as_ref(),
                ctx.tile_la.as_ref(),
                pres_fac_fp,
                crit_cap,
            );
            let base_h = cost.base_h_per_tile();
            let found = astar_to_target(
                graph,
                target_spec,
                &cost,
                &mut ctx.scratch,
                ForwardSearch {
                    tree: &tree_wires,
                    stamp,
                    target: target_sink,
                    alt_targets: &[],
                    sink_crit: CRITICALITY_CAP,
                    edge_crit: CRITICALITY_CAP,
                    h_per_tile: base_h,
                    h_scale_q8: 256,
                    bbox: None,
                    mode: SearchMode::Fabric {
                        seed_all_tree: true,
                        local_tieoffs: &[],
                    },
                },
            );
            let Some(hit_wire) = found else {
                return Err(RouteError::Unroutable(net_id, 1));
            };
            let mut cur = hit_wire;
            while ctx.scratch.nodes[cur.0 as usize].tree_stamp != stamp {
                let node = ctx.scratch.nodes[cur.0 as usize];
                kept_pips.push(node.parent_pip);
                cur = node.parent_wire;
            }
            kept_pips.sort_unstable();
            kept_pips.dedup();
            ctx.state.rip_up(net_id);
            ctx.state.commit(graph, target_spec, kept_pips);

            if ctx.state.update_history(0) == 0 {
                return Ok(ctx.state.publish_trial(pr, changed_nets));
            }

            // Resolve only bumped non-target nets so `net_id`'s new fast branch stays intact.
            let mut pf = pres_fac_fp.saturating_mul(2);
            let mut conflict_order: Vec<usize> =
                (0..nets.len()).filter(|&i| nets[i].id != net_id).collect();
            conflict_order.sort_by_key(|&idx| (nets[idx].crit, nets[idx].id));
            for iter in 1..max_iters {
                let cc = incremental_crit_cap(iter);
                for &idx in &conflict_order {
                    let spec = &nets[idx];
                    if ctx.state.needs_reroute(spec.id) {
                        changed_nets.insert(spec.id);
                        ctx.reroute_net(
                            graph,
                            spec,
                            IterStep {
                                pres_fac_fp: pf,
                                crit_cap: cc,
                                iter,
                                max_iters,
                            },
                        )?;
                    }
                }
                if ctx.state.update_history(iter) == 0 {
                    return Ok(ctx.state.publish_trial(pr, changed_nets));
                }
                pf = pf.saturating_mul(2);
            }
            Err(RouteError::Unroutable(net_id, max_iters))
        })
    }
}
