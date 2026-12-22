//! A* searches over the routing graph and their cost model.

use crate::graph::{
    ClassLookahead, UphillGraph, WIRE_FLAG_CAN_ENTER_TILE_UP, WIRE_FLAG_CAN_EXIT_TILE_DOWN,
    WIRE_FLAG_HAS_DOWNHILL, WIRE_FLAG_HAS_UPHILL, WireState, graph_downhill,
};
use crate::heap::{HeapEntry, Scratch};
use crate::net::NetSpec;
use crate::tile_la;
use crate::{COST_SCALE, MAX_ZERO_CRIT_SEEDS};
use siloom_physdb::{DelayTable, FastEdge, FastRouterGraph, PipId, TileCoord, WireId};

/// Whether the downhill edge to a wire is a dead end for reaching the target tile.
#[inline(always)]
pub(crate) fn prune_downhill(
    v_flags: u8,
    vc: TileCoord,
    tx: i32,
    ty: i32,
    v_is_target: bool,
    all_alts_in_target_tile: bool,
) -> bool {
    if v_is_target {
        return false;
    }
    if all_alts_in_target_tile {
        let in_target_tile = i32::from(vc.x) == tx && i32::from(vc.y) == ty;
        if !in_target_tile && (v_flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN) == 0 {
            return true;
        }
        if (v_flags & WIRE_FLAG_HAS_DOWNHILL) == 0 && !in_target_tile {
            return true;
        }
    }
    false
}

/// Whether the uphill edge to a wire is a dead end for reaching the driver.
#[inline(always)]
fn prune_uphill(u_flags: u8, uc: TileCoord, dx: i32, dy: i32, u_is_drv: bool) -> bool {
    if u_is_drv {
        return false;
    }
    if (u_flags & WIRE_FLAG_HAS_UPHILL) == 0 {
        return true;
    }
    if (u_flags & WIRE_FLAG_CAN_ENTER_TILE_UP) == 0
        && (i32::from(uc.x) != dx || i32::from(uc.y) != dy)
    {
        return true;
    }
    false
}

#[derive(Clone, Copy)]
pub(crate) struct BackwardSearch {
    pub(crate) drv: WireId,
    pub(crate) target: WireId,
    pub(crate) edge_crit: i64,
    pub(crate) h_per_tile: i64,
    pub(crate) h_scale_q8: i64,
    pub(crate) bbox: Option<(i32, i32, i32, i32)>,
}

/// Backward A* from `target` uphill to `drv` for single-sink fabric nets.
/// Evaluates the exact same wire step cost (`cost.step(v, base, edge_crit)`) on
/// the PIP destination wire `v` so path costs match forward A* identically.
pub(crate) fn astar_backward_single_sink(
    uphill: &UphillGraph,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    req: BackwardSearch,
) -> Option<Vec<PipId>> {
    let BackwardSearch {
        drv,
        target,
        edge_crit,
        h_per_tile,
        h_scale_q8,
        bbox,
    } = req;
    s.reset_dist();
    let dc = cost.wires[drv.0 as usize].coord;
    let (dx, dy) = (i32::from(dc.x), i32::from(dc.y));

    if s.relax(target, 0) {
        let tc = cost.wires[target.0 as usize].coord;
        let f = cost.heuristic(h_per_tile, h_scale_q8, tc, dx, dy);
        s.heap.push(HeapEntry {
            f,
            g: 0,
            wire: target,
        });
    }

    while let Some(HeapEntry {
        f: _,
        g: g_v,
        wire: v,
    }) = s.heap.pop()
    {
        s.heap_pops += 1;
        if s.is_stale(v, g_v) {
            continue;
        }
        if v == drv {
            let mut pips = Vec::new();
            let mut cur = drv;
            while cur != target {
                let node = s.nodes[cur.0 as usize];
                pips.push(node.parent_pip);
                cur = node.parent_wire;
            }
            pips.sort_unstable();
            pips.dedup();
            return Some(pips);
        }
        let v_ws = cost.wires[v.0 as usize];
        let vc = v_ws.coord;
        for &edge in uphill.uphill(v) {
            let u = edge.dst; // pip_src
            let u_ws = cost.wires[u.0 as usize];
            let uc = u_ws.coord;
            if prune_uphill(u_ws.flags, uc, dx, dy, u == drv) {
                continue;
            }
            if let Some((bx0, bx1, by0, by1)) = bbox {
                let (ux, uy) = (i32::from(uc.x), i32::from(uc.y));
                if (ux < bx0 || ux > bx1 || uy < by0 || uy > by1) && u != drv {
                    continue;
                }
                let span = i64::from((i32::from(vc.x) - ux).unsigned_abs())
                    + i64::from((i32::from(vc.y) - uy).unsigned_abs());
                if span > cost.max_fabric_span {
                    continue;
                }
            }
            let base = i64::from(edge.delay_max);
            let cand = g_v.saturating_add(cost.step_wire(v_ws, base, edge_crit));
            if s.relax(u, cand) {
                s.edges_relaxed += 1;
                let node = &mut s.nodes[u.0 as usize];
                node.parent_wire = v;
                node.parent_pip = edge.pip;
                let f = cand.saturating_add(cost.heuristic(h_per_tile, h_scale_q8, uc, dx, dy));
                s.heap.push(HeapEntry {
                    f,
                    g: cand,
                    wire: u,
                });
            }
        }
    }
    None
}

/// Fixed-point congestion / delay cost model shared by all routers.
#[derive(Clone, Copy)]
pub(crate) struct CostModel<'a> {
    pub(crate) wires: &'a [WireState],
    pub(crate) delay_table: &'a DelayTable,
    pub(crate) class_lookahead: Option<&'a ClassLookahead>,
    pub(crate) tile_la: Option<&'a tile_la::TileLookahead>,
    pub(crate) pres_fac_fp: i64,
    pub(crate) fabric_h_per_tile: i64,
    pub(crate) crit_cap: i64,
    pub(crate) max_fabric_span: i64,
}

impl CostModel<'_> {
    #[inline]
    pub(crate) fn cong_floor_ps(&self) -> i64 {
        (self.delay_table.lookahead_delay_ps(1, 0) / 2).max(1)
    }

    #[inline]
    pub(crate) fn min_h_per_tile(&self) -> i64 {
        (self.delay_table.lookahead_delay_ps(1, 0) / 8)
            .max(1)
            .saturating_mul(COST_SCALE)
    }

    /// Unweighted A* cost per tile: the fabric lower bound, floored at one
    /// eighth of the device's one-tile lookahead delay.
    #[inline]
    pub(crate) fn base_h_per_tile(&self) -> i64 {
        self.fabric_h_per_tile.max(self.min_h_per_tile())
    }

    /// Weighted-A* `(h_per_tile, h_scale_q8)` for a non-clock sink.
    ///
    /// `fabric_h_per_tile` is a conservative lower bound set by span-8 wires
    /// (~40 ps/tile vs ~250 ps/tile actual), so mild inflation keeps paths
    /// near-optimal while cutting search pops dramatically. Only genuinely
    /// critical sinks need the tighter heuristic; slack-rich and high-fanout
    /// sinks route at full speed. Non-critical sinks get a further 2x boost on
    /// middle iterations (pres_fac 4x..24x) only, so final convergence can
    /// always take longer detours around stubborn switchbox conflicts.
    pub(crate) fn sink_heuristic(&self, eff_sink_crit: i64) -> (i64, i64) {
        let base_h = self.base_h_per_tile();
        let late_boost = if eff_sink_crit < 500
            && self.pres_fac_fp > COST_SCALE * 4
            && self.pres_fac_fp <= COST_SCALE * 24
        {
            2
        } else {
            1
        };
        if eff_sink_crit >= 800 {
            (base_h.saturating_mul(3) / 2, 256)
        } else if eff_sink_crit >= 500 {
            (
                base_h.saturating_mul(2).saturating_mul(late_boost),
                294 * late_boost,
            )
        } else {
            (
                base_h.saturating_mul(3).saturating_mul(late_boost),
                346 * late_boost,
            )
        }
    }

    #[inline(always)]
    pub(crate) fn step_wire(&self, ws: WireState, base: i64, crit: i64) -> i64 {
        let delay = base.saturating_mul(COST_SCALE);
        let occ = i64::from(ws.present_use);
        let hist_raw = ws.history_fp;
        let hist = COST_SCALE + hist_raw;
        let pres = COST_SCALE.saturating_add(self.pres_fac_fp.saturating_mul(occ));
        // Only apply the device-calibrated congestion floor when the wire is
        // actually contested (`occ > 0` or historical overuse) so unoccupied
        // low-delay pin/output wires pay their exact delay without distortion.
        let cong_base = if occ > 0 || hist_raw > 0 {
            base.max(self.cong_floor_ps())
        } else {
            base
        };
        let cong = cong_base
            .saturating_mul(hist)
            .saturating_mul(pres)
            .saturating_div(COST_SCALE);
        let eff_crit = crit.min(self.crit_cap);
        if eff_crit == 0 {
            return cong;
        }
        // Map `eff_crit` from `0..=1000` to `0..=1024` (power-of-2) so the hot-loop
        // timing/congestion mix uses shifts instead of `i128` `__divti3`.
        let ec_q10 = ((eff_crit * 1049) >> 10).min(1024);
        let cong_w = ((1024 * 1024 - ec_q10 * ec_q10) >> 10).max(51);
        let delay_w = 1024 - cong_w;
        let mixed =
            (i128::from(delay_w) * i128::from(delay) + i128::from(cong_w) * i128::from(cong)) >> 10;
        i64::try_from(mixed).unwrap_or(i64::MAX)
    }

    #[inline]
    pub(crate) fn heuristic(
        &self,
        h_per_tile: i64,
        h_scale_q8: i64,
        c: TileCoord,
        tx: i32,
        ty: i32,
    ) -> i64 {
        let dx = (i32::from(c.x) - tx).unsigned_abs();
        let dy = (i32::from(c.y) - ty).unsigned_abs();
        let linear = i64::from(dx + dy).saturating_mul(h_per_tile);
        if h_scale_q8 == 0 {
            return linear;
        }
        let table = (self
            .delay_table
            .lookahead_delay_ps(dx, dy)
            .saturating_mul(COST_SCALE)
            .saturating_mul(h_scale_q8))
            >> 8;
        linear.max(table)
    }

    #[inline]
    pub(crate) fn heuristic_class(
        &self,
        h_per_tile: i64,
        h_scale_q8: i64,
        wire_class: u8,
        c: TileCoord,
        tx: i32,
        ty: i32,
    ) -> i64 {
        let dx = tx - i32::from(c.x);
        let dy = ty - i32::from(c.y);
        let manhattan = i64::from(dx.unsigned_abs() + dy.unsigned_abs());
        let linear = manhattan.saturating_mul(h_per_tile);
        if h_scale_q8 == 0 {
            return linear;
        }
        let delay_ps = if let Some(cl) = self.class_lookahead {
            cl.lookahead_delay_ps(wire_class, dx, dy, self.delay_table)
        } else {
            self.delay_table
                .lookahead_delay_ps(dx.unsigned_abs(), dy.unsigned_abs())
        };
        let table = (delay_ps
            .saturating_mul(COST_SCALE)
            .saturating_mul(h_scale_q8))
            >> 8;
        linear.max(table)
    }
}

/// Delay-aware seed cost for tapping tree wire `tw` at accumulated driver delay
/// `delay_ps`: `sink_crit * delay * COST_SCALE / CRITICALITY_SCALE`.
/// Zero-criticality and clock sinks seed at `0` so high-fanout trees tap freely.
#[inline]
pub(crate) fn tree_seed_cost(is_clock: bool, sink_crit: i64, delay_ps: i64) -> i64 {
    if is_clock || sink_crit <= 0 || delay_ps <= 0 {
        return 0;
    }
    let sc_q10 = ((sink_crit * 1049) >> 10).min(1024);
    let g = (i128::from(sc_q10) * i128::from(delay_ps) * i128::from(COST_SCALE)) >> 10;
    i64::try_from(g).unwrap_or(i64::MAX)
}

/// Resolve tile-class lookahead targets for a non-clock search.
pub(crate) fn resolve_la_targets<'a>(
    cost: &'a CostModel<'_>,
    target: WireId,
    tc: TileCoord,
    alt_targets: &[(WireId, i32)],
) -> Option<(
    &'a tile_la::TileLookahead,
    [tile_la::LaTarget; tile_la::MAX_LA_TARGETS],
    usize,
)> {
    let la = cost.tile_la?;
    let mut resolved = [tile_la::LaTarget::default(); tile_la::MAX_LA_TARGETS];
    if alt_targets.is_empty() {
        resolved[0] = la.target(target, tc, 0)?;
        return Some((la, resolved, 1));
    }
    if alt_targets.len() > tile_la::MAX_LA_TARGETS {
        return None;
    }
    for (dst, &(w, extra_ps)) in resolved.iter_mut().zip(alt_targets) {
        *dst = la.target(w, cost.wires[w.0 as usize].coord, i64::from(extra_ps))?;
    }
    Some((la, resolved, alt_targets.len()))
}

/// Run a single-sink A* search from `tree` to `target`.
///
/// When `bbox` is `Some`, only wires inside `bbox` and edges with Manhattan span
/// `<= cost.max_fabric_span` are traversed, keeping `fabric_h_per_tile` strictly
/// admissible on the searched subgraph. When `seed_all_tree` is `true`, every
/// wire in `tree` is seeded so no tap can be missed on fallback.
#[derive(Clone, Copy)]
pub(crate) enum SearchMode<'a> {
    Fabric {
        seed_all_tree: bool,
        local_tieoffs: &'a [FastEdge],
    },
    ClockOnly,
}

#[derive(Clone, Copy)]
pub(crate) struct ForwardSearch<'a> {
    pub(crate) tree: &'a [WireId],
    pub(crate) stamp: u32,
    pub(crate) target: WireId,
    pub(crate) alt_targets: &'a [(WireId, i32)],
    pub(crate) sink_crit: i64,
    pub(crate) edge_crit: i64,
    pub(crate) h_per_tile: i64,
    pub(crate) h_scale_q8: i64,
    pub(crate) bbox: Option<(i32, i32, i32, i32)>,
    pub(crate) mode: SearchMode<'a>,
}

/// Forward A* from `tree` to `target` (or any equivalent `alt_targets` pin).
///
/// Only fabric edges whose tile span is `<= cost.max_fabric_span` are
/// traversed, keeping `fabric_h_per_tile` strictly admissible on the searched
/// subgraph. Under [`SearchMode::Fabric`] with `seed_all_tree`, or under
/// [`SearchMode::ClockOnly`], every wire in `tree` is seeded so no tap is
/// missed.
pub(crate) fn astar_to_target(
    graph: &FastRouterGraph<'_>,
    spec: &NetSpec,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    req: ForwardSearch<'_>,
) -> Option<WireId> {
    let ForwardSearch {
        tree,
        stamp,
        target,
        alt_targets,
        sink_crit,
        edge_crit,
        h_per_tile,
        h_scale_q8,
        bbox,
        mode,
    } = req;
    let (seed_all_tree, clock_only, local_tieoffs) = match mode {
        SearchMode::Fabric {
            seed_all_tree,
            local_tieoffs,
        } => (seed_all_tree, false, local_tieoffs),
        SearchMode::ClockOnly => (true, true, &[][..]),
    };
    s.reset_dist();
    let tc = cost.wires[target.0 as usize].coord;
    let (tx, ty) = (i32::from(tc.x), i32::from(tc.y));
    let all_alts_in_target_tile = alt_targets.iter().all(|&(w, _)| {
        let ac = cost.wires[w.0 as usize].coord;
        i32::from(ac.x) == tx && i32::from(ac.y) == ty
    });

    // Approximate tile-class lookahead, resolved once per non-clock search.
    let la_bundle = if !spec.is_clock && !clock_only {
        resolve_la_targets(cost, target, tc, alt_targets)
    } else {
        None
    };
    let hf = |w: WireId, wire_class: u8, c: TileCoord| -> i64 {
        if let Some((la, ref targets, n)) = la_bundle
            && let Some(ps) = la.delay_ps(&targets[..n], w, c)
        {
            return ps.saturating_mul(COST_SCALE);
        }
        cost.heuristic_class(h_per_tile, h_scale_q8, wire_class, c, tx, ty)
    };

    if !local_tieoffs.is_empty() {
        // Global tie-off / constant driver (e.g. VSS/VCC at X0Y0) has direct PIPs
        // landing right inside/near the target tile: seed them directly so A*
        // connects in 1-2 local PIPs instead of snaking fabric wires from X0Y0.
        for &edge in local_tieoffs {
            let v = edge.dst;
            if s.nodes[v.0 as usize].tree_stamp == stamp {
                continue;
            }
            let v_ws = cost.wires[v.0 as usize];
            let cand = cost.step_wire(v_ws, i64::from(edge.delay_max), edge_crit);
            if s.relax(v, cand) {
                s.edges_relaxed += 1;
                let node = &mut s.nodes[v.0 as usize];
                node.parent_wire = spec.drv;
                node.parent_pip = edge.pip;
                let f = cand.saturating_add(hf(v, v_ws.wire_class, v_ws.coord));
                s.heap.push(HeapEntry {
                    f,
                    g: cand,
                    wire: v,
                });
            }
        }
    }

    if seed_all_tree || tree.len() <= MAX_ZERO_CRIT_SEEDS * 2 {
        for &tw in tree {
            let g = tree_seed_cost(
                spec.is_clock,
                sink_crit,
                s.nodes[tw.0 as usize].delay_from_drv,
            );
            if s.relax(tw, g) {
                let tw_ws = cost.wires[tw.0 as usize];
                let f = g.saturating_add(hf(tw, tw_ws.wire_class, tw_ws.coord));
                s.heap.push(HeapEntry { f, g, wire: tw });
            }
        }
    } else {
        // High-fanout sink: seed driver + top `MAX_ZERO_CRIT_SEEDS` expandable tree wires
        // deterministically by `(f, WireId)` using Scratch's reusable `ranked` buffer.
        // Skip dead-end sink pins (no downhill edges) so they never crowd out live tap wires.
        s.ranked.clear();
        for &tw in tree {
            let tw_ws = cost.wires[tw.0 as usize];
            if (tw_ws.flags & WIRE_FLAG_HAS_DOWNHILL) == 0 {
                continue;
            }
            let g = tree_seed_cost(
                spec.is_clock,
                sink_crit,
                s.nodes[tw.0 as usize].delay_from_drv,
            );
            let f = g.saturating_add(hf(tw, tw_ws.wire_class, tw_ws.coord));
            s.ranked.push((f, tw, g));
        }
        let k = MAX_ZERO_CRIT_SEEDS.min(s.ranked.len());
        if k > 0 {
            s.ranked
                .select_nth_unstable_by_key(k - 1, |&(f, tw, _)| (f, tw));
            for i in 0..k {
                let (f, tw, g) = s.ranked[i];
                if s.relax(tw, g) {
                    s.heap.push(HeapEntry { f, g, wire: tw });
                }
            }
        }
        if s.relax(spec.drv, 0) {
            let drv_ws = cost.wires[spec.drv.0 as usize];
            let f = hf(spec.drv, drv_ws.wire_class, drv_ws.coord);
            s.heap.push(HeapEntry {
                f,
                g: 0,
                wire: spec.drv,
            });
        }
    }

    let mut best_alt: Option<(i64, WireId)> = None;
    while let Some(HeapEntry {
        f: f_u,
        g: g_u,
        wire: u,
    }) = s.heap.pop()
    {
        s.heap_pops += 1;
        if let Some((best_cost, best_w)) = best_alt
            && f_u >= best_cost
        {
            return Some(best_w);
        }
        if s.is_stale(u, g_u) {
            continue;
        }
        if !alt_targets.is_empty() {
            if let Some(&(_, extra_ps)) = alt_targets.iter().find(|&&(w, _)| w == u) {
                let total = g_u.saturating_add(i64::from(extra_ps).saturating_mul(COST_SCALE));
                if best_alt.is_none_or(|(bc, _)| total < bc) {
                    best_alt = Some((total, u));
                }
                continue;
            }
        } else if u == target {
            return Some(target);
        }
        let uc = cost.wires[u.0 as usize].coord;
        for &edge in graph_downhill(graph, u) {
            if clock_only && !edge.is_clock() {
                continue;
            }
            let v = edge.dst;
            if s.nodes[v.0 as usize].tree_stamp == stamp {
                continue;
            }
            let v_ws = cost.wires[v.0 as usize];
            let vc = v_ws.coord;
            if prune_downhill(v_ws.flags, vc, tx, ty, v == target, all_alts_in_target_tile) {
                continue;
            }
            if let Some((bx0, bx1, by0, by1)) = bbox {
                let (vx, vy) = (i32::from(vc.x), i32::from(vc.y));
                if (vx < bx0 || vx > bx1 || vy < by0 || vy > by1) && v != target {
                    continue;
                }
                let span = i64::from((i32::from(uc.x) - vx).unsigned_abs())
                    + i64::from((i32::from(uc.y) - vy).unsigned_abs());
                if span > cost.max_fabric_span {
                    continue;
                }
            }
            let base = i64::from(edge.delay_max);
            let cand = g_u.saturating_add(cost.step_wire(v_ws, base, edge_crit));
            if s.relax(v, cand) {
                s.edges_relaxed += 1;
                let node = &mut s.nodes[v.0 as usize];
                node.parent_wire = u;
                node.parent_pip = edge.pip;
                let f = cand.saturating_add(hf(v, v_ws.wire_class, vc));
                s.heap.push(HeapEntry {
                    f,
                    g: cand,
                    wire: v,
                });
            }
        }
    }
    best_alt.map(|(_, w)| w)
}

/// Backward clock tap search: Dijkstra from `target` uphill over clock-only
/// edges to the cheapest wire already in the route tree (`stamp`). On success
/// the scratch parent pointers describe the tree-to-target path, as `route_net`
/// expects from a forward search, and `target` is returned.
pub(crate) fn clock_tap_backward(
    up: &UphillGraph,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    stamp: u32,
    target: WireId,
    edge_crit: i64,
) -> Option<WireId> {
    s.reset_dist();
    if s.relax(target, 0) {
        s.heap.push(HeapEntry {
            f: 0,
            g: 0,
            wire: target,
        });
    }
    let mut tap = None;
    while let Some(HeapEntry {
        g: g_v, wire: v, ..
    }) = s.heap.pop()
    {
        s.heap_pops += 1;
        if s.is_stale(v, g_v) {
            continue;
        }
        if s.nodes[v.0 as usize].tree_stamp == stamp {
            tap = Some(v);
            break;
        }
        let v_ws = cost.wires[v.0 as usize];
        for &edge in up.uphill(v) {
            if !edge.is_clock() {
                continue;
            }
            let u = edge.dst;
            let cand =
                g_v.saturating_add(cost.step_wire(v_ws, i64::from(edge.delay_max), edge_crit));
            if s.relax(u, cand) {
                s.edges_relaxed += 1;
                // Temporarily: the next wire toward the sink and the PIP into it.
                let node = &mut s.nodes[u.0 as usize];
                node.parent_wire = v;
                node.parent_pip = edge.pip;
                s.heap.push(HeapEntry {
                    f: cand,
                    g: cand,
                    wire: u,
                });
            }
        }
    }
    let tap = tap?;
    // Reverse the links along the found path so they lead back to the tree.
    let mut path: Vec<(WireId, WireId, PipId)> = Vec::new();
    let mut cur = tap;
    while cur != target {
        let node = s.nodes[cur.0 as usize];
        path.push((cur, node.parent_wire, node.parent_pip));
        cur = node.parent_wire;
    }
    for (from, to, pip) in path {
        let node = &mut s.nodes[to.0 as usize];
        node.parent_wire = from;
        node.parent_pip = pip;
    }
    Some(target)
}
