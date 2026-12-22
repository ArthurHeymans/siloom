//! Negotiated-congestion state shared by all nets.

use crate::graph::{
    ClassLookahead, UphillGraph, WIRE_FLAG_CAN_ENTER_TILE_UP, WIRE_FLAG_CAN_EXIT_TILE_DOWN,
    WIRE_FLAG_HAS_DOWNHILL, WIRE_FLAG_HAS_UPHILL, WireState, graph_downhill,
};
use crate::heap::Scratch;
use crate::net::NetSpec;
use crate::search::CostModel;
use crate::tile_la;
use crate::tree::{NetRouteConfig, compute_keep, route_net};
use crate::{COST_SCALE, RouteDiff, RouteError};
use siloom_ir::NetId;
use siloom_physdb::{DelayTable, FastRouterGraph, PipId, PlacedRouted, WireId};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) const HIST_RAMP_MAX_Q8: i64 = 256 * 8;

/// Per-iteration history-cost ramp in Q8 fixed-point (`64/256 = +25%/iter`),
/// capped at 8x so long runs do not let history swamp present congestion.
pub(crate) const HIST_RAMP_Q8: i64 = 64;

/// Consecutive conflicted iterations after which a net is deferred to the end
/// of the active list.
pub(crate) const STUCK_LAST_STREAK: u32 = 3;

/// Wires occupied by a routed net (driver + every PIP endpoint), sorted.
pub(crate) fn net_used_wires(
    graph: &FastRouterGraph<'_>,
    drv: WireId,
    pips: &[PipId],
) -> Vec<WireId> {
    let mut used = Vec::with_capacity(2 * pips.len() + 1);
    used.push(drv);
    for &pid in pips {
        let idx = pid.0 as usize;
        if idx < graph.pip_src.len() {
            used.push(graph.pip_src[idx]);
            used.push(graph.pip_dst[idx]);
        }
    }
    used.sort_unstable();
    used.dedup();
    used
}

/// The driver occupies a wire even for an empty PIP list.
pub(crate) struct StagedRoute {
    pub(crate) driver: WireId,
    pub(crate) pips: Vec<PipId>,
}

/// Shared negotiated-congestion state (reusable across routing calls).
pub(crate) struct RouteState {
    pub(crate) wires: Vec<WireState>,
    pub(crate) meta_initialized: bool,
    pub(crate) max_fabric_span: i64,
    pub(crate) overused: Vec<WireId>,
    pub(crate) history_touched: Vec<WireId>,
    pub(crate) net_wires: Vec<Option<Vec<WireId>>>,
    pub(crate) staged_pips: Vec<Option<StagedRoute>>,
    pub(crate) touched_nets: Vec<NetId>,
}

/// Maximum early PathFinder iterations during which global clock nets stay
/// restricted to dedicated clock-tree PIPs before allowing general-fabric
/// fallback.
pub(crate) const MAX_CLOCK_RESTRICTED_ITERS: usize = 8;

/// Whether iteration `iter` (out of `max_iters`) should keep global clock nets
/// restricted to dedicated clock-tree resources. Always reserves at least 2
/// unrestricted fallback passes when `max_iters` is small.
#[inline]
pub(crate) fn allow_clock_restricted_for_iter(iter: usize, max_iters: usize) -> bool {
    let limit = MAX_CLOCK_RESTRICTED_ITERS.min(max_iters.saturating_sub(2).max(1));
    iter < limit
}

impl RouteState {
    pub(crate) fn new(num_wires: usize, max_fabric_span: i64) -> Self {
        Self {
            wires: vec![WireState::EMPTY; num_wires],
            meta_initialized: false,
            max_fabric_span,
            overused: Vec::new(),
            history_touched: Vec::new(),
            net_wires: Vec::new(),
            staged_pips: Vec::new(),
            touched_nets: Vec::new(),
        }
    }

    #[inline]
    pub(crate) fn net_wires(&self, net: NetId) -> Option<&[WireId]> {
        self.net_wires
            .get(net.0 as usize)
            .and_then(|o| o.as_deref())
    }

    pub(crate) fn take_staged_pips(&mut self) -> BTreeMap<NetId, Vec<PipId>> {
        let mut out = BTreeMap::new();
        for &nid in &self.touched_nets {
            let idx = nid.0 as usize;
            if let Some(route) = self.staged_pips.get_mut(idx).and_then(Option::take) {
                out.insert(nid, route.pips);
            }
        }
        out
    }

    /// Populate static per-wire coordinates, topology reachability flags, and
    /// `(span_bucket, dir_mask)` wire classes once per device.
    pub(crate) fn init_static_meta(&mut self, graph: &FastRouterGraph<'_>, uphill: &UphillGraph) {
        if self.meta_initialized {
            return;
        }
        let num_wires = graph.wire_coords.len();
        if self.wires.len() != num_wires {
            self.wires.resize(num_wires, WireState::EMPTY);
        }

        // Pass 1: coordinates, direct degrees, direct cross-tile exits/entries, and wire class.
        let mut exit_queue: Vec<WireId> = Vec::new();
        let mut enter_queue: Vec<WireId> = Vec::new();
        for w in 0..num_wires {
            let wc = graph.wire_coords[w];
            let mut flags = 0u8;
            let down = graph_downhill(graph, WireId(w as u32));
            let mut dir_mask = 0u8;
            let mut max_span = 0i64;
            if !down.is_empty() {
                flags |= WIRE_FLAG_HAS_DOWNHILL;
                for &e in down {
                    let vc = graph.wire_coords[e.dst.0 as usize];
                    if vc.x != wc.x || vc.y != wc.y {
                        flags |= WIRE_FLAG_CAN_EXIT_TILE_DOWN;
                    }
                    if !e.is_clock() {
                        let dx = i32::from(vc.x) - i32::from(wc.x);
                        let dy = i32::from(vc.y) - i32::from(wc.y);
                        let span = i64::from(dx.unsigned_abs()) + i64::from(dy.unsigned_abs());
                        if span <= self.max_fabric_span {
                            if dx > 0 {
                                dir_mask |= 1 << 0;
                            } else if dx < 0 {
                                dir_mask |= 1 << 1;
                            }
                            if dy > 0 {
                                dir_mask |= 1 << 2;
                            } else if dy < 0 {
                                dir_mask |= 1 << 3;
                            }
                            if span > max_span {
                                max_span = span;
                            }
                        }
                    }
                }
            }
            let up = uphill.uphill(WireId(w as u32));
            if !up.is_empty() {
                flags |= WIRE_FLAG_HAS_UPHILL;
                for &e in up {
                    let uc = graph.wire_coords[e.dst.0 as usize];
                    if uc.x != wc.x || uc.y != wc.y {
                        flags |= WIRE_FLAG_CAN_ENTER_TILE_UP;
                        break;
                    }
                }
            }
            let span_bucket: u8 = match max_span {
                0 => 0,
                1 => 1,
                2..=3 => 2,
                _ => 3,
            };
            let wire_class = (span_bucket << 4) | dir_mask;
            self.wires[w].coord = wc;
            self.wires[w].flags = flags;
            self.wires[w].wire_class = wire_class;
            if (flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN) != 0 {
                exit_queue.push(WireId(w as u32));
            }
            if (flags & WIRE_FLAG_CAN_ENTER_TILE_UP) != 0 {
                enter_queue.push(WireId(w as u32));
            }
        }

        // Pass 2: propagate CAN_EXIT_TILE_DOWN backward along intra-tile edges.
        let mut head = 0usize;
        while head < exit_queue.len() {
            let v = exit_queue[head];
            head += 1;
            let vc = self.wires[v.0 as usize].coord;
            for &e in uphill.uphill(v) {
                let u = e.dst;
                let u_ws = &mut self.wires[u.0 as usize];
                if (u_ws.flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN) == 0 && u_ws.coord == vc {
                    u_ws.flags |= WIRE_FLAG_CAN_EXIT_TILE_DOWN;
                    exit_queue.push(u);
                }
            }
        }

        // Pass 3: propagate CAN_ENTER_TILE_UP forward along intra-tile edges.
        head = 0;
        while head < enter_queue.len() {
            let u = enter_queue[head];
            head += 1;
            let uc = self.wires[u.0 as usize].coord;
            for &e in graph_downhill(graph, u) {
                let v = e.dst;
                let v_ws = &mut self.wires[v.0 as usize];
                if (v_ws.flags & WIRE_FLAG_CAN_ENTER_TILE_UP) == 0 && v_ws.coord == uc {
                    v_ws.flags |= WIRE_FLAG_CAN_ENTER_TILE_UP;
                    enter_queue.push(v);
                }
            }
        }

        self.meta_initialized = true;
    }

    /// Clear all touched dynamic entries in O(touched) time, preserving static wire metadata.
    pub(crate) fn clear(&mut self) {
        for nid in self.touched_nets.drain(..) {
            let idx = nid.0 as usize;
            if let Some(ws) = self.net_wires.get_mut(idx).and_then(Option::take) {
                for w in ws {
                    self.wires[w.0 as usize].present_use = 0;
                }
            }
            if let Some(slot) = self.staged_pips.get_mut(idx) {
                *slot = None;
            }
        }
        self.clear_history();
    }

    pub(crate) fn clear_history(&mut self) {
        for w in self.history_touched.drain(..) {
            self.wires[w.0 as usize].history_fp = 0;
        }
        self.overused.clear();
    }

    pub(crate) fn rip_up(&mut self, net: NetId) {
        if let Some(old) = self
            .net_wires
            .get_mut(net.0 as usize)
            .and_then(Option::take)
        {
            for w in old {
                let u = &mut self.wires[w.0 as usize].present_use;
                *u = u.saturating_sub(1);
            }
        }
    }

    pub(crate) fn commit(&mut self, graph: &FastRouterGraph<'_>, spec: &NetSpec, pips: Vec<PipId>) {
        let used = net_used_wires(graph, spec.drv, &pips);
        self.commit_with_wires(spec, used, pips);
    }

    pub(crate) fn commit_with_wires(
        &mut self,
        spec: &NetSpec,
        used: Vec<WireId>,
        pips: Vec<PipId>,
    ) {
        let net_id = spec.id;
        for &w in &used {
            let slot = &mut self.wires[w.0 as usize].present_use;
            *slot = slot.saturating_add(1);
            if *slot == 2 {
                self.overused.push(w);
            }
        }
        let idx = net_id.0 as usize;
        if idx >= self.net_wires.len() {
            self.net_wires.resize_with(idx + 1, || None);
            self.staged_pips.resize_with(idx + 1, || None);
        }
        if self.net_wires[idx].is_none() && self.staged_pips[idx].is_none() {
            self.touched_nets.push(net_id);
        }
        self.net_wires[idx] = Some(used);
        self.staged_pips[idx] = Some(StagedRoute {
            driver: spec.drv,
            pips,
        });
    }

    /// Reconcile the previous trial with the caller's routes. The caller may
    /// have rolled back, changed pins, or supplied a different design. Only
    /// identical drivers and PIPs imply identical wire occupancy.
    pub(crate) fn seed_trial(
        &mut self,
        graph: &FastRouterGraph<'_>,
        nets: &[NetSpec],
        pr: &PlacedRouted,
        dirty: &BTreeSet<NetId>,
    ) {
        // A full route drains the staging slots. A failed trial can leave
        // unresolved conflicts or a ripped-up net. Start cold in either case.
        if !self.overused.is_empty()
            || self.touched_nets.len() != nets.len()
            || nets.iter().any(|spec| {
                let i = spec.id.0 as usize;
                self.net_wires(spec.id).is_none() || self.staged_pips[i].is_none()
            })
        {
            self.clear();
        } else {
            self.clear_history();
        }
        for spec in nets {
            let id = spec.id;
            if dirty.contains(&id) {
                self.rip_up(id);
                continue;
            }
            let Some(pips) = pr.net_pips.get(&id) else {
                self.rip_up(id);
                continue;
            };
            let cached = self.staged_pips.get(id.0 as usize).and_then(Option::as_ref);
            if !cached.is_some_and(|r| r.driver == spec.drv && r.pips == *pips) {
                self.rip_up(id);
                self.commit(graph, spec, pips.clone());
            }
            // Avoid displacing a whole clock, constant or global reset for a local edit.
            if spec.sinks.len() > 64 {
                self.penalize_net_history(id, COST_SCALE * 256);
            }
        }
    }

    /// Publish only after negotiation has converged. The staged routes stay
    /// available for the next trial, independent of the caller's rollback.
    pub(crate) fn publish_trial(
        &self,
        pr: &mut PlacedRouted,
        mut touched: BTreeSet<NetId>,
    ) -> RouteDiff {
        let mut previous = Vec::new();
        for &id in &touched {
            if self.net_wires(id).is_some()
                && let Some(route) = &self.staged_pips[id.0 as usize]
                && pr.net_pips.get(&id) != Some(&route.pips)
            {
                previous.push((id, pr.net_pips.insert(id, route.pips.clone())));
            }
        }
        // A pin or netlist edit can remove the last sink of a routed net.
        pr.net_pips.retain(|&id, pips| {
            if self.net_wires(id).is_some() {
                return true;
            }
            touched.insert(id);
            previous.push((id, Some(std::mem::take(pips))));
            false
        });
        RouteDiff {
            touched: touched.into_iter().collect(),
            previous,
        }
    }

    pub(crate) fn cost<'a>(
        &'a self,
        graph: &FastRouterGraph<'_>,
        delay_table: &'a DelayTable,
        class_lookahead: Option<&'a ClassLookahead>,
        tile_la: Option<&'a tile_la::TileLookahead>,
        pres_fac_fp: i64,
        crit_cap: i64,
    ) -> CostModel<'a> {
        CostModel {
            wires: &self.wires,
            delay_table,
            class_lookahead,
            tile_la,
            pres_fac_fp,
            fabric_h_per_tile: graph.fabric_h_per_tile,
            crit_cap,
            max_fabric_span: self.max_fabric_span,
        }
    }

    /// Serially rip up and reroute `spec` against the live state.
    pub(crate) fn reroute(
        &mut self,
        env: &RouteEnv<'_>,
        spec: &NetSpec,
        step: IterStep,
        scratch: &mut Scratch,
    ) -> Result<(), RouteError> {
        let keep = compute_keep(env.graph, self, spec);
        self.rip_up(spec.id);
        let pips = route_net(
            env.graph,
            env.uphill,
            spec,
            &self.cost(
                env.graph,
                env.delay_table,
                env.class_lookahead,
                env.tile_la,
                step.pres_fac_fp,
                step.crit_cap,
            ),
            scratch,
            NetRouteConfig::for_iter(step.iter, step.max_iters, keep.as_ref()),
        )
        .ok_or(RouteError::Unroutable(spec.id, step.iter + 1))?;
        self.commit(env.graph, spec, pips);
        Ok(())
    }

    pub(crate) fn penalize_net_history(&mut self, net: NetId, bonus_fp: i64) {
        if let Some(Some(ws)) = self.net_wires.get(net.0 as usize) {
            for &w in ws {
                let idx = w.0 as usize;
                if self.wires[idx].history_fp == 0 {
                    self.history_touched.push(w);
                }
                self.wires[idx].history_fp = self.wires[idx].history_fp.saturating_add(bonus_fp);
            }
        }
    }

    /// Whether `net` must be (re)routed: never routed yet, or touching an over-used wire.
    pub(crate) fn needs_reroute(&self, net: NetId) -> bool {
        self.net_wires(net)
            .is_none_or(|ws| ws.iter().any(|w| self.wires[w.0 as usize].present_use > 1))
    }

    /// Update history for over-used wires only; return the number of over-used wires.
    pub(crate) fn update_history(&mut self, iter: usize) -> usize {
        self.overused.sort_unstable();
        self.overused.dedup();
        self.overused
            .retain(|&w| self.wires[w.0 as usize].present_use > 1);
        let gain_q8 = (256 + HIST_RAMP_Q8.saturating_mul(iter as i64)).min(HIST_RAMP_MAX_Q8);
        for &w in &self.overused {
            let idx = w.0 as usize;
            let occ = self.wires[idx].present_use;
            let h = &mut self.wires[idx].history_fp;
            if *h == 0 {
                self.history_touched.push(w);
            }
            *h = h.saturating_add(((COST_SCALE / 2) * i64::from(occ - 1) * gain_q8) >> 8);
        }
        self.overused.len()
    }
}

/// Update consecutive-conflict streaks for every net index using a reusable
/// scratch mask `in_conflict`.
pub(crate) fn update_streak(streak: &mut [u32], in_conflict: &mut [bool], active: &[usize]) {
    in_conflict.fill(false);
    for &i in active {
        in_conflict[i] = true;
    }
    for (i, s) in streak.iter_mut().enumerate() {
        *s = if in_conflict[i] {
            s.saturating_add(1)
        } else {
            0
        };
    }
}

/// Stably defer nets stuck for at least [`STUCK_LAST_STREAK`] consecutive
/// iterations to the end of `order`.
pub(crate) fn defer_stuck(streak: &[u32], order: &mut [usize]) {
    order.sort_by_key(|&i| {
        let s = streak[i];
        if s >= STUCK_LAST_STREAK { s } else { 0 }
    });
}

#[derive(Clone, Copy)]
pub(crate) struct RouteEnv<'a> {
    pub(crate) graph: &'a FastRouterGraph<'a>,
    pub(crate) uphill: Option<&'a UphillGraph>,
    pub(crate) delay_table: &'a DelayTable,
    pub(crate) class_lookahead: Option<&'a ClassLookahead>,
    pub(crate) tile_la: Option<&'a tile_la::TileLookahead>,
}

#[derive(Clone, Copy)]
pub(crate) struct IterStep {
    pub(crate) pres_fac_fp: i64,
    pub(crate) crit_cap: i64,
    pub(crate) iter: usize,
    pub(crate) max_iters: usize,
}
