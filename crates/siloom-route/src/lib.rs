//! Deterministic negotiated-congestion A* router (fixed-point integer costs,
//! explicit tie-breaking, per-sink timing criticality, flat CSR device graph,
//! per-net bounding boxes, persistent [`RouterCtx`], and atomic publication).

use siloom_ir::{NetId, PinKey};
use siloom_physdb::{
    Arch, DelayTable, DeviceView, FastEdge, FastRouterGraph, PackedDesign, PipId, PlacedRouted,
    TileCoord, WireId,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Mutex;
use thiserror::Error;

const COST_SCALE: i64 = 1024;

/// Fixed-point criticality scale: `0` = slack-rich, `1000` = fully critical.
pub const CRITICALITY_SCALE: u32 = 1000;
/// Effective criticality cap so congestion is never ignored completely and
/// PathFinder negotiation still converges for fully critical nets.
const CRITICALITY_CAP: i64 = 980;
/// Iteration-dependent criticality cap for full PathFinder routing.
///
/// Early iterations prioritize timing; later iterations progressively hand
/// priority to congestion resolution so contested critical nets converge
/// quickly instead of oscillating for dozens of iterations.
#[inline]
fn full_crit_cap(iter: usize) -> i64 {
    match iter {
        0 => CRITICALITY_CAP,
        1 => 970,
        2 => 960,
        3 => 950,
        4..=6 => (950 - 15 * (iter as i64 - 3)).max(900),
        _ => (905 - 45 * (iter as i64 - 6)).max(600),
    }
}

/// Iteration-dependent criticality cap for bounded incremental repair.
#[inline]
fn incremental_crit_cap(iter: usize) -> i64 {
    (980 - 20 * iter as i64).max(860)
}

/// Expanding per-net bounding-box margin by PathFinder iteration, capped at 12
/// tiles on middle iterations and falling back to unbounded (`None`) on the
/// final passes so congested nets can always explore wide conflict-free detours.
#[inline]
fn bb_margin_for_iter(iter: usize, max_iters: usize) -> Option<i32> {
    if max_iters >= 8 && iter + 4 >= max_iters {
        return None;
    }
    match iter {
        0 => Some(4),
        1 => Some(6),
        2 => Some(8),
        3 => Some(10),
        _ => Some(12),
    }
}
/// Maximum tree wires seeded per sink when a net's Steiner tree grows large,
/// avoiding quadratic per-sink reseeding on high-fanout nets.
const MAX_ZERO_CRIT_SEEDS: usize = 128;
/// Minimum sink count for connection-level partial rip-up on conflicted nets.
const PARTIAL_MIN_SINKS: usize = 2;
/// Minimum sink count on non-clock nets to try a per-sink bounding box first
/// during early iterations.
const SINK_BB_MIN_SINKS: usize = 32;
/// Consecutive conflicted iterations after which a net is deferred to the end
/// of the active list.
const STUCK_LAST_STREAK: u32 = 3;
/// Per-iteration history-cost ramp in Q8 fixed-point (`64/256 = +25%/iter`),
/// capped at 8x so long runs do not let history swamp present congestion.
const HIST_RAMP_Q8: i64 = 64;
const HIST_RAMP_MAX_Q8: i64 = 256 * 8;

#[derive(Debug, Error)]
pub enum RouteError {
    #[error("failed to route net {0:?} after {1} iterations")]
    Unroutable(NetId, usize),
    #[error("missing pin `{pin}` on BEL for net {net:?}")]
    MissingPin { net: NetId, pin: String },
}

pub trait Router: Send + Sync {
    fn route(&self, target: RouteTarget<'_>, pr: &mut PlacedRouted) -> Result<(), RouteError>;
}

/// A packed, placed design to route on a device.
///
/// When used with a [`RouterCtx`], `db` and `arch` must be the device and
/// architecture the context was created for: the context caches a routing
/// graph and per-wire state indexed by that device's wire IDs.
#[derive(Clone, Copy)]
pub struct RouteTarget<'a> {
    pub db: &'a dyn DeviceView,
    pub arch: &'a dyn Arch,
    pub packed: &'a PackedDesign,
}

impl std::fmt::Debug for RouteTarget<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RouteTarget")
            .field("arch", &self.arch.name())
            .field("cells", &self.packed.netlist.cells.len())
            .field("nets", &self.packed.netlist.nets.len())
            .finish_non_exhaustive()
    }
}

impl<'a> RouteTarget<'a> {
    pub fn new(db: &'a dyn DeviceView, arch: &'a dyn Arch, packed: &'a PackedDesign) -> Self {
        Self { db, arch, packed }
    }
}

static NO_NET_CRIT: BTreeMap<NetId, u32> = BTreeMap::new();
static NO_SINK_CRIT: BTreeMap<SinkCritKey, u32> = BTreeMap::new();
static NO_FREE_PINS: FreePinAlts = BTreeMap::new();

/// Timing guidance for a routing call: fixed-point criticality
/// `0..=CRITICALITY_SCALE` per net and per sink pin. Empty maps mean no
/// guidance; with no sink map, each sink inherits its net's criticality.
#[derive(Debug, Clone, Copy)]
pub struct Criticality<'a> {
    pub nets: &'a BTreeMap<NetId, u32>,
    pub sinks: &'a BTreeMap<SinkCritKey, u32>,
}

impl Criticality<'static> {
    /// Congestion-only routing.
    pub const NONE: Self = Self {
        nets: &NO_NET_CRIT,
        sinks: &NO_SINK_CRIT,
    };
}

impl<'a> Criticality<'a> {
    pub fn new(nets: &'a BTreeMap<NetId, u32>, sinks: &'a BTreeMap<SinkCritKey, u32>) -> Self {
        Self { nets, sinks }
    }

    /// Per-net criticality only.
    pub fn nets(nets: &'a BTreeMap<NetId, u32>) -> Self {
        Self {
            nets,
            sinks: &NO_SINK_CRIT,
        }
    }

    /// Per-sink criticality only.
    pub fn sinks(sinks: &'a BTreeMap<SinkCritKey, u32>) -> Self {
        Self {
            nets: &NO_NET_CRIT,
            sinks,
        }
    }
}

/// Options for a full routing pass ([`RouterCtx::route`]).
///
/// [`RouteOptions::new`] defaults to **serial** routing; call
/// [`RouteOptions::parallel`] to use the context's threads. Incremental
/// reroutes ([`RouterCtx::reroute_nets`], [`RouterCtx::reroute_sink_branch`])
/// are always serial and take only an iteration limit.
#[derive(Debug, Clone, Copy)]
pub struct RouteOptions<'a> {
    /// PathFinder negotiation iterations before giving up.
    pub max_iters: usize,
    /// Route in deterministic spatial batches across the context's threads.
    pub parallel: bool,
    /// Equivalent LUT input pins A* may target instead of a sink's nominal
    /// pin; see [`RouterCtx::take_pin_moves`].
    pub free_pins: &'a FreePinAlts,
}

impl RouteOptions<'static> {
    /// Serial routing with `max_iters` iterations and no free-pin alternatives.
    pub fn new(max_iters: usize) -> Self {
        Self {
            max_iters,
            parallel: false,
            free_pins: &NO_FREE_PINS,
        }
    }
}

impl<'a> RouteOptions<'a> {
    #[must_use]
    pub fn parallel(self, parallel: bool) -> Self {
        Self { parallel, ..self }
    }

    #[must_use]
    pub fn free_pins<'b>(self, free_pins: &'b FreePinAlts) -> RouteOptions<'b> {
        RouteOptions {
            max_iters: self.max_iters,
            parallel: self.parallel,
            free_pins,
        }
    }
}

/// Per-sink criticality key: `(sink cell, interned logical port)` (matches the
/// STA's `SinkPinKey`).
pub type SinkCritKey = PinKey;

/// Alternative equivalent free LUT input pin `(port_name, wire_id, extra_cell_delay_ps)`
/// that the router may target instead of a sink's nominal pin when switchbox
/// congestion makes the nominal pin slower.
pub type AltSinkPin = (String, WireId, i32);

/// Map from a sink's `(cell, logical_port)` to disjoint unused equivalent input pins
/// on the same BEL.
pub type FreePinAlts = BTreeMap<SinkCritKey, Vec<AltSinkPin>>;

/// Summary statistics from the most recent routing call on a [`RouterCtx`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct RouteStats {
    pub iterations: usize,
    pub heap_pops: u64,
    pub edges_relaxed: u64,
    pub nets_routed: usize,
}

/// A routing trial can touch a net without changing its PIPs. Keep the full
/// invalidation set for STA, but save only changed routes for rollback.
#[derive(Debug, Default, Clone)]
pub struct RouteDiff {
    touched: Vec<NetId>,
    previous: Vec<(NetId, Option<Vec<PipId>>)>,
}

impl RouteDiff {
    /// Every net touched by the incremental reroute (suitable for incremental STA).
    pub fn touched(&self) -> &[NetId] {
        &self.touched
    }

    /// True if no route edits are outstanding. Even then, callers that changed
    /// placement or pins must invalidate the nets returned by [`Self::touched`].
    pub fn is_empty(&self) -> bool {
        self.previous.is_empty()
    }

    /// Restore the previous routes once. The touched list remains available for STA.
    pub fn rollback(&mut self, pr: &mut PlacedRouted) {
        for (net, old) in self.previous.drain(..) {
            if let Some(pips) = old {
                pr.net_pips.insert(net, pips);
            } else {
                pr.net_pips.remove(&net);
            }
        }
    }
}

mod graph;
mod heap;
mod tile_la;

pub use graph::PreparedGraph;
use graph::{
    ClassLookahead, UphillGraph, WIRE_FLAG_CAN_ENTER_TILE_UP, WIRE_FLAG_CAN_EXIT_TILE_DOWN,
    WIRE_FLAG_HAS_DOWNHILL, WIRE_FLAG_HAS_UPHILL, WireState, graph_downhill,
};
#[cfg(test)]
use heap::MinHeap4;
use heap::{HeapEntry, Scratch};

/// Zero-sized compile-time routing policy for monomorphizing the A* inner loop
/// without dynamic dispatch or architecture branches.
trait RoutePolicy {
    /// Whether downhill edge to `v` can be pruned before evaluating congestion cost.
    fn prune_downhill(
        v_flags: u8,
        vc: TileCoord,
        tx: i32,
        ty: i32,
        v_is_target: bool,
        all_alts_in_target_tile: bool,
    ) -> bool;

    /// Whether uphill edge to `u` can be pruned before evaluating congestion cost.
    fn prune_uphill(u_flags: u8, uc: TileCoord, dx: i32, dy: i32, u_is_drv: bool) -> bool;

    /// Forward A* heuristic from wire `(wire_class, c)` to `(tx, ty)`.
    fn heuristic_forward(
        cost: &CostModel<'_>,
        h_per_tile: i64,
        h_scale_q8: i64,
        wire_class: u8,
        c: TileCoord,
        tx: i32,
        ty: i32,
    ) -> i64;
}

/// Default architecture-agnostic policy using topology-derived dead-end pruning
/// and signed `(dx, dy)` wire-class lookahead.
struct ClassAwarePolicy;

impl RoutePolicy for ClassAwarePolicy {
    #[inline(always)]
    fn prune_downhill(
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

    #[inline(always)]
    fn heuristic_forward(
        cost: &CostModel<'_>,
        h_per_tile: i64,
        h_scale_q8: i64,
        wire_class: u8,
        c: TileCoord,
        tx: i32,
        ty: i32,
    ) -> i64 {
        cost.heuristic_class(h_per_tile, h_scale_q8, wire_class, c, tx, ty)
    }
}

#[derive(Clone, Copy)]
struct BackwardSearch {
    drv: WireId,
    target: WireId,
    edge_crit: i64,
    h_per_tile: i64,
    h_scale_q8: i64,
    bbox: Option<(i32, i32, i32, i32)>,
}

/// Backward A* from `target` uphill to `drv` for single-sink fabric nets.
/// Evaluates the exact same wire step cost (`cost.step(v, base, edge_crit)`) on
/// the PIP destination wire `v` so path costs match forward A* identically.
fn astar_backward_single_sink<P: RoutePolicy>(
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
            if P::prune_uphill(u_ws.flags, uc, dx, dy, u == drv) {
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

/// One routable net: driver wire, sink wires, criticalities, and clock flag.
#[derive(Debug, Clone)]
struct NetSpec {
    id: NetId,
    drv: WireId,
    is_clock: bool,
    /// Sink wires, sorted by descending sink criticality (ties keep pin order).
    sinks: Vec<WireId>,
    /// Optional alternative free input-pin `(wire, extra_cell_delay_ps)` targets per sink.
    alt_targets: Vec<Vec<(WireId, i32)>>,
    /// Fixed-point sink criticality (`0..=CRITICALITY_SCALE`) for tree seeding.
    sink_crit: Vec<i64>,
    /// Fixed-point edge criticality (`0..=CRITICALITY_CAP`) for A* step cost.
    edge_crit: Vec<i64>,
    /// Effective net-level criticality in `0..=CRITICALITY_CAP` for net ordering.
    crit: i64,
    /// Bounding box `(min_x, max_x, min_y, max_y)` of driver and all sinks.
    bbox: (i32, i32, i32, i32),
}

/// Deterministic routing order: clocks first (so they claim global spines cleanly),
/// then most critical nets first, then `NetId`.
fn route_order(a: &NetSpec) -> (Reverse<bool>, Reverse<i64>, NetId) {
    (Reverse(a.is_clock), Reverse(a.crit), a.id)
}

/// Metadata for sinks that offered alternative LUT pins, used after convergence
/// to report which sinks routed to a non-nominal pin wire.
struct AltPinRecord {
    net_id: NetId,
    key: SinkCritKey,
    primary_port: String,
    alts: Vec<(String, WireId)>,
}

/// Collect routable nets in `NetId` order.
fn collect_nets(
    target: RouteTarget<'_>,
    graph: &FastRouterGraph<'_>,
    pr: &PlacedRouted,
    crit: Criticality<'_>,
    free_pins: &FreePinAlts,
) -> Result<(Vec<NetSpec>, Vec<AltPinRecord>), RouteError> {
    let RouteTarget { db, arch, packed } = target;
    let net_criticality = crit.nets;
    let sink_criticality = crit.sinks;
    let netlist = &packed.netlist;
    let has_sink_crit = !sink_criticality.is_empty();
    let has_free_pins = !free_pins.is_empty();
    let mut out = Vec::new();
    let mut alt_records = Vec::new();
    for net in &netlist.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        if net.users.is_empty() {
            continue;
        }
        let drv_bel = pr.cell_to_bel[&drv.cell];
        let drv_port = packed.physical_pin(drv.cell, drv.port);
        let drv_wire =
            db.bel_pin_wire(drv_bel, drv_port)
                .ok_or_else(|| RouteError::MissingPin {
                    net: net.id,
                    pin: drv_port.to_owned(),
                })?;
        let dc = graph.wire_coords[drv_wire.0 as usize];
        let (mut min_x, mut max_x) = (i32::from(dc.x), i32::from(dc.x));
        let (mut min_y, mut max_y) = (i32::from(dc.y), i32::from(dc.y));

        let net_crit_fallback = net_criticality
            .get(&net.id)
            .map_or(0, |&c| i64::from(c.min(CRITICALITY_SCALE)));
        let mut is_clock = net.is_clock;
        type SinkEntry = (i64, WireId, Vec<(WireId, i32)>);
        let mut sinks: Vec<SinkEntry> = Vec::with_capacity(net.users.len());
        for u in &net.users {
            let u_bel = pr.cell_to_bel[&u.cell];
            let logical = netlist.interner.resolve(u.port);
            if !is_clock {
                let ukind = netlist.cell_kind(u.cell);
                if arch.is_clock_port(ukind, logical) {
                    is_clock = true;
                }
            }
            let key = (u.cell, u.port);
            let sc = if !has_sink_crit {
                net_crit_fallback
            } else {
                sink_criticality
                    .get(&key)
                    .map_or(0, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            };
            let u_port = packed.physical_pin(u.cell, u.port);
            let u_wire = db
                .bel_pin_wire(u_bel, u_port)
                .ok_or_else(|| RouteError::MissingPin {
                    net: net.id,
                    pin: u_port.to_owned(),
                })?;
            let uc = graph.wire_coords[u_wire.0 as usize];
            min_x = min_x.min(i32::from(uc.x));
            max_x = max_x.max(i32::from(uc.x));
            min_y = min_y.min(i32::from(uc.y));
            max_y = max_y.max(i32::from(uc.y));
            let mut alts_for_sink = Vec::new();
            if has_free_pins
                && !is_clock
                && let Some(alt_list) = free_pins.get(&key)
                && !alt_list.is_empty()
            {
                let mut meta_alts = Vec::with_capacity(alt_list.len());
                for (ap, aw, extra_ps) in alt_list {
                    alts_for_sink.push((*aw, *extra_ps));
                    meta_alts.push((ap.clone(), *aw));
                }
                alt_records.push(AltPinRecord {
                    net_id: net.id,
                    key,
                    primary_port: logical.to_owned(),
                    alts: meta_alts,
                });
            }
            sinks.push((sc, u_wire, alts_for_sink));
        }
        let max_sink = sinks.iter().map(|&(c, _, _)| c).max().unwrap_or(0);
        let crit = net_criticality
            .get(&net.id)
            .map_or(max_sink, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            .min(CRITICALITY_CAP);
        sinks.sort_by_key(|&(c, _, _)| Reverse(c));
        let mut sink_crit: Vec<i64> = sinks.iter().map(|&(c, _, _)| c).collect();
        let edge_crit: Vec<i64> = if has_sink_crit {
            sink_crit.iter().map(|&c| c.min(CRITICALITY_CAP)).collect()
        } else {
            vec![crit; sink_crit.len()]
        };
        // Tree seeding is independent of the congestion cost above. On a
        // register bank every load is a capture endpoint, so 150 is a floor,
        // not a replacement for the measured priority of a slower branch.
        if sinks.len() > 64 {
            let bank = !is_clock && siloom_physdb::drives_register_bank(arch, netlist, net);
            for priority in &mut sink_crit {
                if *priority < 750 {
                    *priority = if is_clock {
                        0
                    } else if bank {
                        (*priority).max(150)
                    } else {
                        150
                    };
                }
            }
        }
        let mut sink_wires = Vec::with_capacity(sinks.len());
        let mut alt_targets = Vec::with_capacity(sinks.len());
        for (_, w, alts) in sinks {
            sink_wires.push(w);
            alt_targets.push(alts);
        }
        out.push(NetSpec {
            id: net.id,
            drv: drv_wire,
            is_clock,
            sink_crit,
            edge_crit,
            sinks: sink_wires,
            alt_targets,
            crit,
            bbox: (min_x, max_x, min_y, max_y),
        });
    }
    Ok((out, alt_records))
}

/// Fixed-point congestion / delay cost model shared by all routers.
#[derive(Clone, Copy)]
struct CostModel<'a> {
    wires: &'a [WireState],
    delay_table: &'a DelayTable,
    class_lookahead: Option<&'a ClassLookahead>,
    tile_la: Option<&'a tile_la::TileLookahead>,
    pres_fac_fp: i64,
    fabric_h_per_tile: i64,
    crit_cap: i64,
    max_fabric_span: i64,
}

impl CostModel<'_> {
    #[inline]
    fn cong_floor_ps(&self) -> i64 {
        (self.delay_table.lookahead_delay_ps(1, 0) / 2).max(1)
    }

    #[inline]
    fn min_h_per_tile(&self) -> i64 {
        (self.delay_table.lookahead_delay_ps(1, 0) / 8)
            .max(1)
            .saturating_mul(COST_SCALE)
    }

    /// Unweighted A* cost per tile: the fabric lower bound, floored at one
    /// eighth of the device's one-tile lookahead delay.
    #[inline]
    fn base_h_per_tile(&self) -> i64 {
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
    fn sink_heuristic(&self, eff_sink_crit: i64) -> (i64, i64) {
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
    fn step_wire(&self, ws: WireState, base: i64, crit: i64) -> i64 {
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
    fn heuristic(&self, h_per_tile: i64, h_scale_q8: i64, c: TileCoord, tx: i32, ty: i32) -> i64 {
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
    fn heuristic_class(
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
fn tree_seed_cost(is_clock: bool, sink_crit: i64, delay_ps: i64) -> i64 {
    if is_clock || sink_crit <= 0 || delay_ps <= 0 {
        return 0;
    }
    let sc_q10 = ((sink_crit * 1049) >> 10).min(1024);
    let g = (i128::from(sc_q10) * i128::from(delay_ps) * i128::from(COST_SCALE)) >> 10;
    i64::try_from(g).unwrap_or(i64::MAX)
}

/// Resolve tile-class lookahead targets for a non-clock search.
fn resolve_la_targets<'a>(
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
enum SearchMode<'a> {
    Fabric {
        seed_all_tree: bool,
        local_tieoffs: &'a [FastEdge],
    },
    ClockOnly,
}

#[derive(Clone, Copy)]
struct ForwardSearch<'a> {
    tree: &'a [WireId],
    stamp: u32,
    target: WireId,
    alt_targets: &'a [(WireId, i32)],
    sink_crit: i64,
    edge_crit: i64,
    h_per_tile: i64,
    h_scale_q8: i64,
    bbox: Option<(i32, i32, i32, i32)>,
    mode: SearchMode<'a>,
}

/// Forward A* from `tree` to `target` (or any equivalent `alt_targets` pin).
///
/// Only fabric edges whose tile span is `<= cost.max_fabric_span` are
/// traversed, keeping `fabric_h_per_tile` strictly admissible on the searched
/// subgraph. Under [`SearchMode::Fabric`] with `seed_all_tree`, or under
/// [`SearchMode::ClockOnly`], every wire in `tree` is seeded so no tap is
/// missed.
fn astar_to_target<P: RoutePolicy>(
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
        P::heuristic_forward(cost, h_per_tile, h_scale_q8, wire_class, c, tx, ty)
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
            if P::prune_downhill(v_ws.flags, vc, tx, ty, v == target, all_alts_in_target_tile) {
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
fn clock_tap_backward(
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

/// Surviving clean branches of a partially ripped-up multi-sink net.
struct Keep {
    wires: Vec<(WireId, i64)>,
    pips: Vec<PipId>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum BranchState {
    Unknown,
    Clean,
    Dirty,
}

/// Decide which branches of `spec`'s current route survive a rip-up. Returns
/// `None` to request a whole-net reroute (small net, no previous route, driver
/// contested, non-tree PIPs, or nothing worth keeping).
fn compute_keep(graph: &FastRouterGraph<'_>, state: &RouteState, spec: &NetSpec) -> Option<Keep> {
    if spec.sinks.len() < PARTIAL_MIN_SINKS {
        return None;
    }
    let ws = state.net_wires(spec.id)?;
    let pips = &state.staged_pips.get(spec.id.0 as usize)?.as_ref()?.pips;
    const NONE: u32 = u32::MAX;
    let n = ws.len();
    let index = |w: WireId| ws.binary_search(&w).ok();
    let mut parent = vec![NONE; n];
    let mut ppip = vec![PipId(0); n];
    for &pip in pips {
        let (src, dst) = (graph.pip_src[pip.0 as usize], graph.pip_dst[pip.0 as usize]);
        let (Some(si), Some(di)) = (index(src), index(dst)) else {
            return None;
        };
        if parent[di] != NONE {
            // Non-tree route (duplicate destination PIP): fall back to full reroute.
            return None;
        }
        parent[di] = si as u32;
        ppip[di] = pip;
    }
    let drv_i = index(spec.drv)?;
    if parent[drv_i] != NONE || state.wires[spec.drv.0 as usize].present_use > 1 {
        return None;
    }
    let mut st = vec![BranchState::Unknown; n];
    let mut delay = vec![0i64; n];
    st[drv_i] = BranchState::Clean;
    let mut chain: Vec<usize> = Vec::new();
    let mut resolve = |leaf: usize, st: &mut [BranchState], delay: &mut [i64]| -> BranchState {
        chain.clear();
        let mut cur = leaf;
        while st[cur] == BranchState::Unknown {
            chain.push(cur);
            if parent[cur] == NONE || chain.len() > n {
                for &c in &chain {
                    st[c] = BranchState::Dirty;
                }
                return BranchState::Dirty;
            }
            cur = parent[cur] as usize;
        }
        let mut up_state = st[cur];
        let mut up_delay = delay[cur];
        for &c in chain.iter().rev() {
            if up_state == BranchState::Clean && state.wires[ws[c].0 as usize].present_use > 1 {
                up_state = BranchState::Dirty;
            }
            up_delay = up_delay.saturating_add(i64::from(graph.pip_delay_max[ppip[c].0 as usize]));
            st[c] = up_state;
            delay[c] = up_delay;
        }
        st[leaf]
    };
    let mut keep = vec![false; n];
    let (mut kept_sinks, mut dirty_sinks) = (0usize, 0usize);
    for (i, &t) in spec.sinks.iter().enumerate() {
        // Check the nominal sink and any free-pin alternatives; keep the first
        // endpoint whose path to the driver is clean.
        let clean_leaf = std::iter::once(t)
            .chain(spec.alt_targets[i].iter().map(|&(w, _)| w))
            .filter_map(index)
            .find(|&leaf| resolve(leaf, &mut st, &mut delay) == BranchState::Clean);
        let Some(leaf) = clean_leaf else {
            dirty_sinks += 1;
            continue;
        };
        kept_sinks += 1;
        let mut cur = leaf;
        while !keep[cur] && cur != drv_i {
            keep[cur] = true;
            cur = parent[cur] as usize;
        }
    }
    if kept_sinks == 0 || dirty_sinks == 0 {
        return None;
    }
    let mut out = Keep {
        wires: Vec::new(),
        pips: Vec::new(),
    };
    for i in 0..n {
        if keep[i] {
            out.wires.push((ws[i], delay[i]));
            out.pips.push(ppip[i]);
        }
    }
    Some(out)
}

#[derive(Clone, Copy)]
struct NetRouteConfig<'a> {
    bb_margin: Option<i32>,
    allow_clock_restricted: bool,
    allow_sink_bb: bool,
    keep: Option<&'a Keep>,
}

impl<'a> NetRouteConfig<'a> {
    fn for_iter(iter: usize, max_iters: usize, keep: Option<&'a Keep>) -> Self {
        Self {
            bb_margin: bb_margin_for_iter(iter, max_iters),
            allow_clock_restricted: allow_clock_restricted_for_iter(iter, max_iters),
            allow_sink_bb: iter < 4,
            keep,
        }
    }
}

/// Steiner router: routes single-sink fabric nets backward via `uphill` when
/// no tile-class lookahead covers the sink, and multi-sink/clock/free-pin nets
/// forward with tile-local tie-off seeding for high-fanout constant drivers.
fn route_net<P: RoutePolicy>(
    graph: &FastRouterGraph<'_>,
    uphill: Option<&UphillGraph>,
    spec: &NetSpec,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    cfg: NetRouteConfig<'_>,
) -> Option<Vec<PipId>> {
    let NetRouteConfig {
        bb_margin,
        allow_clock_restricted,
        allow_sink_bb,
        keep,
    } = cfg;
    // Fast path: backward A* (`target -> drv`) for single-sink fabric nets without
    // free-pin alternatives when the tile-class lookahead does not cover `target`.
    if let Some(up) = uphill
        && !spec.is_clock
        && spec.sinks.len() == 1
        && spec.alt_targets[0].is_empty()
        && graph_downhill(graph, spec.drv).len() < 64
    {
        let target = spec.sinks[0];
        let tc = cost.wires[target.0 as usize].coord;
        let has_tile_la = cost
            .tile_la
            .is_some_and(|la| la.target(target, tc, 0).is_some());
        if !has_tile_la {
            if target == spec.drv {
                return Some(Vec::new());
            }
            let edge_crit = spec.edge_crit[0];
            let (h_per_tile, h_scale_q8) =
                cost.sink_heuristic(spec.sink_crit[0].min(cost.crit_cap));
            let bbox = bb_margin.map(|m| {
                (
                    spec.bbox.0 - m,
                    spec.bbox.1 + m,
                    spec.bbox.2 - m,
                    spec.bbox.3 + m,
                )
            });
            let found = astar_backward_single_sink::<P>(
                up,
                cost,
                s,
                BackwardSearch {
                    drv: spec.drv,
                    target,
                    edge_crit,
                    h_per_tile,
                    h_scale_q8,
                    bbox,
                },
            )
            .or_else(|| {
                if bbox.is_some() {
                    astar_backward_single_sink::<P>(
                        up,
                        cost,
                        s,
                        BackwardSearch {
                            drv: spec.drv,
                            target,
                            edge_crit,
                            h_per_tile: cost.base_h_per_tile().saturating_mul(2),
                            h_scale_q8: 256,
                            bbox: None,
                        },
                    )
                } else {
                    None
                }
            });
            return found;
        }
    }
    let stamp = s.next_tree_stamp();
    let drv_node = &mut s.nodes[spec.drv.0 as usize];
    drv_node.tree_stamp = stamp;
    drv_node.delay_from_drv = 0;
    let mut net_pips = Vec::new();
    let mut tree = vec![spec.drv];
    let mut path: Vec<(WireId, PipId)> = Vec::new();
    if let Some(keep) = keep {
        // Connection-level rip-up: start from the surviving clean branches.
        for &(w, d) in &keep.wires {
            let node = &mut s.nodes[w.0 as usize];
            node.tree_stamp = stamp;
            node.delay_from_drv = d;
            if (cost.wires[w.0 as usize].flags & WIRE_FLAG_HAS_DOWNHILL) != 0 {
                tree.push(w);
            }
        }
        net_pips.extend_from_slice(&keep.pips);
    }

    // Architecture-agnostic global tie-off / constant driver index:
    // If a driver fans out directly to >= 64 non-clock PIPs (e.g. global VSS/VCC
    // nodes sitting at X0Y0 with direct tile-local tie-off PIPs, even if a sink
    // happens to be an LSR/clock-like pin), index them by destination tile so
    // each sink seeds its own tile-local tie-offs directly.
    let drv_edges = graph_downhill(graph, spec.drv);
    let tieoff_by_tile: Option<BTreeMap<(u16, u16), Vec<FastEdge>>> = if drv_edges.len() >= 64 {
        let mut map: BTreeMap<(u16, u16), Vec<FastEdge>> = BTreeMap::new();
        for &e in drv_edges {
            if !e.is_clock() {
                let vc = graph.wire_coords[e.dst.0 as usize];
                map.entry((vc.x, vc.y)).or_default().push(e);
            }
        }
        if map.len() >= 32 { Some(map) } else { None }
    } else {
        None
    };
    let mut local_tieoffs: Vec<FastEdge> = Vec::new();

    let bbox = if spec.is_clock {
        None
    } else {
        bb_margin.map(|m| {
            (
                spec.bbox.0 - m,
                spec.bbox.1 + m,
                spec.bbox.2 - m,
                spec.bbox.3 + m,
            )
        })
    };
    for idx in 0..spec.sinks.len() {
        let target = spec.sinks[idx];
        let eff_sink_crit = spec.sink_crit[idx].min(cost.crit_cap);
        let edge_crit = spec.edge_crit[idx];
        if s.nodes[target.0 as usize].tree_stamp == stamp {
            continue;
        }
        if keep.is_some()
            && spec.alt_targets[idx]
                .iter()
                .any(|&(w, _)| s.nodes[w.0 as usize].tree_stamp == stamp)
        {
            // Already connected through a kept free-pin alternative.
            continue;
        }
        local_tieoffs.clear();
        if let Some(ref map) = tieoff_by_tile {
            let tc = graph.wire_coords[target.0 as usize];
            if let Some(es) = map.get(&(tc.x, tc.y)) {
                local_tieoffs.extend_from_slice(es);
            }
            if local_tieoffs.is_empty() {
                for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = i32::from(tc.x) + dx;
                        let ny = i32::from(tc.y) + dy;
                        if nx >= 0
                            && ny >= 0
                            && let Some(es) = map.get(&(nx as u16, ny as u16))
                        {
                            local_tieoffs.extend_from_slice(es);
                        }
                    }
                }
            }
        }
        let base_h = cost.base_h_per_tile();
        let (h_per_tile, h_scale_q8) = if spec.is_clock {
            (base_h.saturating_mul(2), 0)
        } else {
            cost.sink_heuristic(eff_sink_crit)
        };
        let fallback_h = base_h.saturating_mul(2);
        let fallback_h_scale_q8 = 256;
        // During the first conflict-resolution passes (`allow_clock_restricted`,
        // `iter < 8`), try a dedicated global-clock-only search using
        // architecture-tagged clock PIPs (`edge.is_clock()`) with full tree
        // seeding so global clocks resolve `GB`/branch conflicts on alternate
        // clock branches instead of spilling onto general fabric. On later
        // retries (`iter >= 8`) or unreachable sinks (e.g. LUT-driven clocks
        // or two-clock bottlenecks with no alternate clock wire), fall back to
        // the full graph with A* heuristic guidance so routability is never
        // lost without full-chip Dijkstra floods.
        let alts = spec.alt_targets[idx].as_slice();
        let found = if spec.is_clock {
            let base_req = ForwardSearch {
                tree: &tree,
                stamp,
                target,
                alt_targets: alts,
                sink_crit: eff_sink_crit,
                edge_crit,
                h_per_tile: fallback_h,
                h_scale_q8: fallback_h_scale_q8,
                bbox: None,
                mode: SearchMode::Fabric {
                    seed_all_tree: false,
                    local_tieoffs: &local_tieoffs,
                },
            };
            if allow_clock_restricted {
                match (uphill, alts.is_empty()) {
                    // The backward tap search is complete for single-target clock
                    // sinks: if it finds nothing, no clock-only route exists.
                    (Some(up), true) => clock_tap_backward(up, cost, s, stamp, target, edge_crit),
                    _ => astar_to_target::<P>(
                        graph,
                        spec,
                        cost,
                        s,
                        ForwardSearch {
                            h_per_tile,
                            h_scale_q8,
                            mode: SearchMode::ClockOnly,
                            ..base_req
                        },
                    ),
                }
            } else {
                None
            }
            .or_else(|| astar_to_target::<P>(graph, spec, cost, s, base_req))
            .or_else(|| {
                if tree.len() > MAX_ZERO_CRIT_SEEDS * 2 {
                    astar_to_target::<P>(
                        graph,
                        spec,
                        cost,
                        s,
                        ForwardSearch {
                            mode: SearchMode::Fabric {
                                seed_all_tree: true,
                                local_tieoffs: &local_tieoffs,
                            },
                            ..base_req
                        },
                    )
                } else {
                    None
                }
            })
        } else {
            let restricted = bbox.is_some() || tree.len() > MAX_ZERO_CRIT_SEEDS * 2;
            // On early iterations, high-fanout nets first search a box around
            // the sink; later conflict iterations widen to the full net bbox.
            let sink_box = match (bbox, bb_margin) {
                (Some((bx0, bx1, by0, by1)), Some(m))
                    if allow_sink_bb && spec.sinks.len() >= SINK_BB_MIN_SINKS =>
                {
                    let tc = graph.wire_coords[target.0 as usize];
                    let (tx, ty) = (i32::from(tc.x), i32::from(tc.y));
                    Some((
                        (tx - m).max(bx0),
                        (tx + m).min(bx1),
                        (ty - m).max(by0),
                        (ty + m).min(by1),
                    ))
                }
                _ => None,
            };
            let base_req = ForwardSearch {
                tree: &tree,
                stamp,
                target,
                alt_targets: alts,
                sink_crit: eff_sink_crit,
                edge_crit,
                h_per_tile,
                h_scale_q8,
                bbox,
                mode: SearchMode::Fabric {
                    seed_all_tree: false,
                    local_tieoffs: &local_tieoffs,
                },
            };
            let near = sink_box.and_then(|sb| {
                astar_to_target::<P>(
                    graph,
                    spec,
                    cost,
                    s,
                    ForwardSearch {
                        bbox: Some(sb),
                        ..base_req
                    },
                )
            });
            near.or_else(|| astar_to_target::<P>(graph, spec, cost, s, base_req))
                .or_else(|| {
                    if restricted {
                        astar_to_target::<P>(
                            graph,
                            spec,
                            cost,
                            s,
                            ForwardSearch {
                                h_per_tile: fallback_h,
                                h_scale_q8: fallback_h_scale_q8,
                                bbox: None,
                                mode: SearchMode::Fabric {
                                    seed_all_tree: true,
                                    local_tieoffs: &local_tieoffs,
                                },
                                ..base_req
                            },
                        )
                    } else {
                        None
                    }
                })
        };
        let hit_wire = found?;

        // Backtrack to the tree attach point, then stamp forward so every new
        // wire records its accumulated delay from the driver.
        path.clear();
        let mut cur = hit_wire;
        while s.nodes[cur.0 as usize].tree_stamp != stamp {
            let node = s.nodes[cur.0 as usize];
            path.push((cur, node.parent_pip));
            cur = node.parent_wire;
        }
        let mut acc = s.nodes[cur.0 as usize].delay_from_drv;
        for &(w, pip_id) in path.iter().rev() {
            let d = i64::from(graph.pip_delay_max[pip_id.0 as usize]);
            acc = acc.saturating_add(d);
            let node = &mut s.nodes[w.0 as usize];
            node.delay_from_drv = acc;
            node.tree_stamp = stamp;
            net_pips.push(pip_id);
            if (cost.wires[w.0 as usize].flags & WIRE_FLAG_HAS_DOWNHILL) != 0 {
                tree.push(w);
            }
        }
    }
    net_pips.sort_unstable();
    net_pips.dedup();
    Some(net_pips)
}

/// Wires occupied by a routed net (driver + every PIP endpoint), sorted.
fn net_used_wires(graph: &FastRouterGraph<'_>, drv: WireId, pips: &[PipId]) -> Vec<WireId> {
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
struct StagedRoute {
    driver: WireId,
    pips: Vec<PipId>,
}

/// Shared negotiated-congestion state (reusable across routing calls).
struct RouteState {
    wires: Vec<WireState>,
    meta_initialized: bool,
    max_fabric_span: i64,
    overused: Vec<WireId>,
    history_touched: Vec<WireId>,
    net_wires: Vec<Option<Vec<WireId>>>,
    staged_pips: Vec<Option<StagedRoute>>,
    touched_nets: Vec<NetId>,
}

/// Maximum early PathFinder iterations during which global clock nets stay
/// restricted to dedicated clock-tree PIPs before allowing general-fabric
/// fallback.
const MAX_CLOCK_RESTRICTED_ITERS: usize = 8;

/// Whether iteration `iter` (out of `max_iters`) should keep global clock nets
/// restricted to dedicated clock-tree resources. Always reserves at least 2
/// unrestricted fallback passes when `max_iters` is small.
#[inline]
fn allow_clock_restricted_for_iter(iter: usize, max_iters: usize) -> bool {
    let limit = MAX_CLOCK_RESTRICTED_ITERS.min(max_iters.saturating_sub(2).max(1));
    iter < limit
}

impl RouteState {
    fn new(num_wires: usize, max_fabric_span: i64) -> Self {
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
    fn net_wires(&self, net: NetId) -> Option<&[WireId]> {
        self.net_wires
            .get(net.0 as usize)
            .and_then(|o| o.as_deref())
    }

    fn take_staged_pips(&mut self) -> BTreeMap<NetId, Vec<PipId>> {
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
    fn init_static_meta(&mut self, graph: &FastRouterGraph<'_>, uphill: &UphillGraph) {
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
    fn clear(&mut self) {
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

    fn clear_history(&mut self) {
        for w in self.history_touched.drain(..) {
            self.wires[w.0 as usize].history_fp = 0;
        }
        self.overused.clear();
    }

    fn rip_up(&mut self, net: NetId) {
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

    fn commit(&mut self, graph: &FastRouterGraph<'_>, spec: &NetSpec, pips: Vec<PipId>) {
        let used = net_used_wires(graph, spec.drv, &pips);
        self.commit_with_wires(spec, used, pips);
    }

    fn commit_with_wires(&mut self, spec: &NetSpec, used: Vec<WireId>, pips: Vec<PipId>) {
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
    fn seed_trial(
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
    fn publish_trial(&self, pr: &mut PlacedRouted, mut touched: BTreeSet<NetId>) -> RouteDiff {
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

    fn cost<'a>(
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
    fn reroute(
        &mut self,
        env: &RouteEnv<'_>,
        spec: &NetSpec,
        step: IterStep,
        scratch: &mut Scratch,
    ) -> Result<(), RouteError> {
        let keep = compute_keep(env.graph, self, spec);
        self.rip_up(spec.id);
        let pips = route_net::<ClassAwarePolicy>(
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

    fn penalize_net_history(&mut self, net: NetId, bonus_fp: i64) {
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
    fn needs_reroute(&self, net: NetId) -> bool {
        self.net_wires(net)
            .is_none_or(|ws| ws.iter().any(|w| self.wires[w.0 as usize].present_use > 1))
    }

    /// Update history for over-used wires only; return the number of over-used wires.
    fn update_history(&mut self, iter: usize) -> usize {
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
fn update_streak(streak: &mut [u32], in_conflict: &mut [bool], active: &[usize]) {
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
fn defer_stuck(streak: &[u32], order: &mut [usize]) {
    order.sort_by_key(|&i| {
        let s = streak[i];
        if s >= STUCK_LAST_STREAK { s } else { 0 }
    });
}

#[derive(Clone, Copy)]
struct RouteEnv<'a> {
    graph: &'a FastRouterGraph<'a>,
    uphill: Option<&'a UphillGraph>,
    delay_table: &'a DelayTable,
    class_lookahead: Option<&'a ClassLookahead>,
    tile_la: Option<&'a tile_la::TileLookahead>,
}

#[derive(Clone, Copy)]
struct IterStep {
    pres_fac_fp: i64,
    crit_cap: i64,
    iter: usize,
    max_iters: usize,
}

/// Absolute per-user directory for disposable Siloom caches.
pub fn cache_dir() -> Option<std::path::PathBuf> {
    use std::path::PathBuf;
    let absolute = |name| {
        std::env::var_os(name)
            .map(PathBuf::from)
            .filter(|p| p.is_absolute())
    };
    let base = absolute("XDG_CACHE_HOME").or_else(|| absolute("HOME").map(|p| p.join(".cache")))?;
    Some(base.join("siloom"))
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

    /// Full timing-driven PathFinder route of every net (serial, or
    /// deterministic 4-quadrant batches with `opts.parallel`). With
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
            parallel,
            free_pins,
        } = opts;
        let owned = self.owned_graph.take();
        let fallback;
        let graph = if let Some(fg) = db.fast_router_graph() {
            fg
        } else if let Some(ref og) = owned {
            og.as_fast()
        } else {
            fallback = PreparedGraph::new_with_max_span(db, self.max_fabric_span);
            fallback.as_fast()
        };
        self.last_pin_moves.clear();
        let res = (|| {
            let (mut nets, alt_records) = collect_nets(
                RouteTarget::new(db, arch, packed),
                &graph,
                pr,
                Criticality::new(net_criticality, sink_criticality),
                free_pins,
            )?;
            self.state.clear();
            self.ensure_graph_meta(&graph);
            self.ensure_tile_lookahead(db, &graph, &nets);
            self.scratch.heap_pops = 0;
            self.scratch.edges_relaxed = 0;

            let out = if parallel {
                self.run_parallel(&graph, nets, pr, max_iters)
            } else {
                nets.sort_by_key(route_order);
                self.run_serial(&graph, &nets, pr, max_iters)
            };
            if out.is_ok() && !alt_records.is_empty() {
                for rec in alt_records {
                    if let Some(ws) = self.state.net_wires(rec.net_id)
                        && let Some((chosen_port, _)) = rec
                            .alts
                            .into_iter()
                            .find(|&(_, aw)| ws.binary_search(&aw).is_ok())
                        && chosen_port != rec.primary_port
                    {
                        self.last_pin_moves.insert(rec.key, chosen_port);
                    }
                }
            }
            out
        })();
        self.owned_graph = owned;
        res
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

    fn run_serial(
        &mut self,
        graph: &FastRouterGraph<'_>,
        nets: &[NetSpec],
        pr: &mut PlacedRouted,
        max_iters: usize,
    ) -> Result<(), RouteError> {
        let mut pres_fac_fp: i64 = COST_SCALE / 2;
        let mut routed_count = 0usize;
        let mut conflict_order: Vec<usize> = (0..nets.len()).collect();
        conflict_order.sort_by_key(|&i| (nets[i].crit, nets[i].id));
        let mut streak: Vec<u32> = vec![0; nets.len()];
        let mut in_conflict: Vec<bool> = vec![false; nets.len()];
        for iter in 0..max_iters {
            let crit_cap = full_crit_cap(iter);
            // On iter 0 route most-critical first so critical nets claim ideal
            // direct wires; on conflict-resolution iterations (`iter > 0`) reroute
            // least-critical first (preserving ascending NetId tie-breaks) so
            // non-critical nets yield contested wires and critical nets stay put,
            // deferring long-stuck nets to the end while still checking live
            // conflicts so nets bumped mid-iteration are rerouted in the same pass.
            if iter == 0 {
                for spec in nets {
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
            } else {
                let mut order = conflict_order.clone();
                let active_snapshot: Vec<usize> = order
                    .iter()
                    .copied()
                    .filter(|&i| self.state.needs_reroute(nets[i].id))
                    .collect();
                update_streak(&mut streak, &mut in_conflict, &active_snapshot);
                defer_stuck(&streak, &mut order);
                for i in order {
                    let spec = &nets[i];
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
            }
            if self.state.update_history(iter) == 0 {
                pr.net_pips = self.state.take_staged_pips();
                self.last_stats = RouteStats {
                    iterations: iter + 1,
                    heap_pops: self.scratch.heap_pops,
                    edges_relaxed: self.scratch.edges_relaxed,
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

    fn run_parallel(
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
                                route_net::<ClassAwarePolicy>(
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
                            route_net::<ClassAwarePolicy>(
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
        let owned = self.owned_graph.take();
        let fallback;
        let graph = if let Some(fg) = db.fast_router_graph() {
            fg
        } else if let Some(ref og) = owned {
            og.as_fast()
        } else {
            fallback = PreparedGraph::new_with_max_span(db, self.max_fabric_span);
            fallback.as_fast()
        };
        let res = (|| {
            let (mut nets, _) = collect_nets(
                RouteTarget::new(db, arch, packed),
                &graph,
                pr,
                Criticality::new(net_criticality, sink_criticality),
                &BTreeMap::new(),
            )?;
            nets.sort_by_key(route_order);
            let dirty_set: BTreeSet<NetId> = dirty_nets.iter().copied().collect();
            self.ensure_graph_meta(&graph);
            self.ensure_tile_lookahead(db, &graph, &nets);
            self.scratch.heap_pops = 0;
            self.scratch.edges_relaxed = 0;
            self.state.seed_trial(&graph, &nets, pr, &dirty_set);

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
                        if self.state.needs_reroute(spec.id) {
                            changed_nets.insert(spec.id);
                            self.reroute_net(
                                &graph,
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
                        if self.state.needs_reroute(spec.id) {
                            changed_nets.insert(spec.id);
                            self.reroute_net(
                                &graph,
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
                if self.state.update_history(iter) == 0 {
                    self.last_stats = RouteStats {
                        iterations: iter + 1,
                        heap_pops: self.scratch.heap_pops,
                        edges_relaxed: self.scratch.edges_relaxed,
                        nets_routed: routed_count,
                    };
                    return Ok(self.state.publish_trial(pr, changed_nets));
                }
                pres_fac_fp = pres_fac_fp.saturating_mul(2);
            }

            let bad = nets
                .iter()
                .find(|s| self.state.needs_reroute(s.id))
                .map(|s| s.id)
                .or_else(|| dirty_nets.first().copied())
                .unwrap_or(NetId(0));
            Err(RouteError::Unroutable(bad, max_iters))
        })();
        self.owned_graph = owned;
        res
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
        let owned = self.owned_graph.take();
        let fallback;
        let graph = if let Some(fg) = db.fast_router_graph() {
            fg
        } else if let Some(ref og) = owned {
            og.as_fast()
        } else {
            fallback = PreparedGraph::new_with_max_span(db, self.max_fabric_span);
            fallback.as_fast()
        };
        let res = (|| {
            let (mut nets, _) = collect_nets(
                RouteTarget::new(db, arch, packed),
                &graph,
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

            self.ensure_graph_meta(&graph);
            self.scratch.heap_pops = 0;
            self.scratch.edges_relaxed = 0;
            let mut changed_nets = BTreeSet::from([net_id]);
            self.state.seed_trial(&graph, &nets, pr, &changed_nets);
            self.state.commit(&graph, target_spec, kept_pips.clone());

            // Route ONLY `target_sink` from the pruned tree with high timing priority.
            let pres_fac_fp: i64 = COST_SCALE * 4;
            let crit_cap = incremental_crit_cap(0);
            let stamp = self.scratch.next_tree_stamp();
            for &(w, d) in &tree_delays {
                let node = &mut self.scratch.nodes[w.0 as usize];
                node.tree_stamp = stamp;
                node.delay_from_drv = d;
            }
            let cost = self.state.cost(
                &graph,
                &self.delay_table,
                self.class_lookahead.as_ref(),
                self.tile_la.as_ref(),
                pres_fac_fp,
                crit_cap,
            );
            let base_h = cost.base_h_per_tile();
            let found = astar_to_target::<ClassAwarePolicy>(
                &graph,
                target_spec,
                &cost,
                &mut self.scratch,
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
            while self.scratch.nodes[cur.0 as usize].tree_stamp != stamp {
                let node = self.scratch.nodes[cur.0 as usize];
                kept_pips.push(node.parent_pip);
                cur = node.parent_wire;
            }
            kept_pips.sort_unstable();
            kept_pips.dedup();
            self.state.rip_up(net_id);
            self.state.commit(&graph, target_spec, kept_pips);

            if self.state.update_history(0) == 0 {
                return Ok(self.state.publish_trial(pr, changed_nets));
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
                    if self.state.needs_reroute(spec.id) {
                        changed_nets.insert(spec.id);
                        self.reroute_net(
                            &graph,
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
                if self.state.update_history(iter) == 0 {
                    return Ok(self.state.publish_trial(pr, changed_nets));
                }
                pf = pf.saturating_mul(2);
            }
            Err(RouteError::Unroutable(net_id, max_iters))
        })();
        self.owned_graph = owned;
        res
    }

    /// Bounded, conflict-free detour reroute for a single hold-violating sink
    /// branch (`target_sink` on `net_id`).
    ///
    /// Preserves the shared trunk and all other sinks of `net_id`, never bumps
    /// any other net, and searches for a longer min-corner path (`>= cur_min +
    /// min_delay_increase_ps`) whose max-corner delay stays within
    /// `cur_max + max_setup_budget_ps`. Returns an empty [`RouteDiff`] if no
    /// improving legal detour exists.
    pub fn reroute_sink_for_hold(
        &mut self,
        target: RouteTarget<'_>,
        pr: &mut PlacedRouted,
        net_id: NetId,
        target_sink: WireId,
        min_delay_increase_ps: i32,
        max_setup_budget_ps: i32,
    ) -> Result<RouteDiff, RouteError> {
        use std::cmp::Reverse;
        use std::collections::{BinaryHeap, VecDeque};

        let RouteTarget { db, packed, .. } = target;
        if min_delay_increase_ps <= 0 || packed.netlist.nets[net_id].is_clock {
            return Ok(RouteDiff::default());
        }
        let Some(existing_pips) = pr.net_pips.get(&net_id) else {
            return Ok(RouteDiff::default());
        };
        let net = &packed.netlist.nets[net_id];
        let Some(drv) = &net.driver else {
            return Ok(RouteDiff::default());
        };
        let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) else {
            return Ok(RouteDiff::default());
        };
        let drv_port = packed.netlist.interner.resolve(drv.port);
        let Some(drv_wire) = db.bel_pin_wire(drv_bel, drv_port) else {
            return Ok(RouteDiff::default());
        };
        if drv_wire == target_sink {
            return Ok(RouteDiff::default());
        }

        // Collect all other sink wires on `net_id` so we never prune shared branches.
        let mut other_sinks: BTreeSet<WireId> = BTreeSet::new();
        let mut has_target_sink = false;
        for u in &net.users {
            if let Some(&bel) = pr.cell_to_bel.get(&u.cell) {
                let port = packed.netlist.interner.resolve(u.port);
                if let Some(w) = db.bel_pin_wire(bel, port) {
                    if w == target_sink {
                        has_target_sink = true;
                    } else {
                        other_sinks.insert(w);
                    }
                }
            }
        }
        if !has_target_sink {
            return Ok(RouteDiff::default());
        }

        // Build parent map & out-degree for `net_id`'s existing tree, then prune
        // only the exclusive tail leading to `target_sink`.
        let mut parent_pip: BTreeMap<WireId, (WireId, PipId)> = BTreeMap::new();
        let mut out_deg: BTreeMap<WireId, usize> = BTreeMap::new();
        let mut full_adj: BTreeMap<WireId, Vec<(WireId, PipId)>> = BTreeMap::new();
        for &pid in existing_pips {
            let (Some(u), Some(v)) = (db.pip_src(pid), db.pip_dst(pid)) else {
                continue;
            };
            parent_pip.insert(v, (u, pid));
            *out_deg.entry(u).or_insert(0) += 1;
            full_adj.entry(u).or_default().push((v, pid));
        }

        // Compute current (min, max) delay at `target_sink` on the existing tree.
        let mut existing_delay: BTreeMap<WireId, (i32, i32)> = BTreeMap::new();
        existing_delay.insert(drv_wire, (0, 0));
        let mut q = VecDeque::from([drv_wire]);
        while let Some(u) = q.pop_front() {
            let (u_min, u_max) = existing_delay[&u];
            if let Some(edges) = full_adj.get(&u) {
                for &(v, pid) in edges {
                    let dp = db.pip_delay(pid).unwrap_or_default();
                    let next = (
                        u_min.saturating_add(dp.min.0),
                        u_max.saturating_add(dp.max.0),
                    );
                    if let std::collections::btree_map::Entry::Vacant(e) = existing_delay.entry(v) {
                        e.insert(next);
                        q.push_back(v);
                    }
                }
            }
        }
        let Some(&(cur_min_ps, cur_max_ps)) = existing_delay.get(&target_sink) else {
            return Ok(RouteDiff::default());
        };

        let mut removed: BTreeSet<PipId> = BTreeSet::new();
        let mut cur = target_sink;
        while cur != drv_wire {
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

        let kept_pips: Vec<PipId> = existing_pips
            .iter()
            .copied()
            .filter(|p| !removed.contains(p))
            .collect();

        // Collect all wires in the kept tree (roots for the detour) and all
        // wires occupied by other nets (forbidden so we never introduce conflicts).
        let mut kept_wires: BTreeMap<WireId, (i32, i32)> = BTreeMap::new();
        kept_wires.insert(drv_wire, (0, 0));
        for &pid in &kept_pips {
            if let Some(v) = db.pip_dst(pid)
                && let Some(&d) = existing_delay.get(&v)
            {
                kept_wires.insert(v, d);
            }
        }

        let mut occupied = vec![false; db.num_wires()];
        for (&other_nid, pips) in &pr.net_pips {
            if other_nid == net_id {
                continue;
            }
            for &pid in pips {
                if let Some(u) = db.pip_src(pid) {
                    occupied[u.0 as usize] = true;
                }
                if let Some(v) = db.pip_dst(pid) {
                    occupied[v.0 as usize] = true;
                }
            }
        }
        for &w in kept_wires.keys() {
            occupied[w.0 as usize] = true;
        }

        let target_min_ps = cur_min_ps.saturating_add(min_delay_increase_ps);
        let max_allowed_ps = cur_max_ps.saturating_add(max_setup_budget_ps.max(0));
        let sink_coord = db.wire_coord(target_sink);

        // Node arena for cycle-free path reconstruction.
        struct Node {
            wire: WireId,
            parent: Option<usize>,
            pip: Option<PipId>,
            min_ps: i32,
            max_ps: i32,
        }
        let mut nodes: Vec<Node> = Vec::new();
        // Priority: maximize achieved min delay (capped at target_min_ps), then
        // minimize max delay, then minimize Manhattan distance to sink, then WireId.
        type HoldKey = (i32, Reverse<i32>, Reverse<u32>, Reverse<u32>, usize);
        let mut heap: BinaryHeap<HoldKey> = BinaryHeap::new();

        let mut sorted_roots: Vec<(WireId, (i32, i32))> = kept_wires.into_iter().collect();
        sorted_roots.sort_by_key(|(w, _)| w.0);
        for (w, (min_ps, max_ps)) in sorted_roots {
            let idx = nodes.len();
            nodes.push(Node {
                wire: w,
                parent: None,
                pip: None,
                min_ps,
                max_ps,
            });
            let dist = match (db.wire_coord(w), sink_coord) {
                (Some(a), Some(b)) => u32::from(a.x.abs_diff(b.x) + a.y.abs_diff(b.y)),
                _ => 0,
            };
            heap.push((
                min_ps.min(target_min_ps),
                Reverse(max_ps),
                Reverse(dist),
                Reverse(w.0),
                idx,
            ));
        }

        // Per-wire best (achieved_min, max_ps) to bound search while allowing
        // longer detours to supersede shorter paths when needed for hold.
        let mut best_wire: BTreeMap<WireId, (i32, i32)> = BTreeMap::new();
        let mut best_sink_node: Option<(i32, i32, usize)> = None; // (min_ps, max_ps, node_idx)
        const MAX_POPS: usize = 4096;
        let mut pops = 0usize;

        while let Some((_, _, _, _, idx)) = heap.pop() {
            if pops >= MAX_POPS {
                break;
            }
            pops += 1;
            let u = nodes[idx].wire;
            let u_min = nodes[idx].min_ps;
            let u_max = nodes[idx].max_ps;

            if u == target_sink {
                if u_min > cur_min_ps && u_max <= max_allowed_ps {
                    let better = match best_sink_node {
                        None => true,
                        Some((b_min, b_max, _)) => {
                            let u_meets = u_min >= target_min_ps;
                            let b_meets = b_min >= target_min_ps;
                            match (u_meets, b_meets) {
                                (true, false) => true,
                                (false, true) => false,
                                (true, true) => u_max < b_max,
                                (false, false) => {
                                    u_min > b_min || (u_min == b_min && u_max < b_max)
                                }
                            }
                        }
                    };
                    if better {
                        best_sink_node = Some((u_min, u_max, idx));
                        if u_min >= target_min_ps {
                            break;
                        }
                    }
                }
                continue;
            }

            let Some(pips) = db.wire_downhill_pips(u) else {
                continue;
            };
            for &pid in pips {
                let Some(v) = db.pip_dst(pid) else {
                    continue;
                };
                if v != target_sink && occupied[v.0 as usize] {
                    continue;
                }
                let dp = db.pip_delay(pid).unwrap_or_default();
                let next_min = u_min.saturating_add(dp.min.0);
                let next_max = u_max.saturating_add(dp.max.0);
                if next_max > max_allowed_ps {
                    continue;
                }
                // Prevent cycles along the current candidate path.
                let mut anc = Some(idx);
                let mut cycle = false;
                while let Some(ai) = anc {
                    if nodes[ai].wire == v {
                        cycle = true;
                        break;
                    }
                    anc = nodes[ai].parent;
                }
                if cycle {
                    continue;
                }

                let achieved = next_min.min(target_min_ps);
                if v != target_sink {
                    if let Some(&(old_ach, old_max)) = best_wire.get(&v)
                        && (achieved < old_ach || (achieved == old_ach && next_max >= old_max))
                    {
                        continue;
                    }
                    best_wire.insert(v, (achieved, next_max));
                }

                let next_idx = nodes.len();
                nodes.push(Node {
                    wire: v,
                    parent: Some(idx),
                    pip: Some(pid),
                    min_ps: next_min,
                    max_ps: next_max,
                });
                let dist = match (db.wire_coord(v), sink_coord) {
                    (Some(a), Some(b)) => u32::from(a.x.abs_diff(b.x) + a.y.abs_diff(b.y)),
                    _ => 0,
                };
                heap.push((
                    achieved,
                    Reverse(next_max),
                    Reverse(dist),
                    Reverse(v.0),
                    next_idx,
                ));
            }
        }

        let Some((_, _, sink_idx)) = best_sink_node else {
            return Ok(RouteDiff::default());
        };

        let mut detour_pips = Vec::new();
        let mut cur_idx = Some(sink_idx);
        while let Some(i) = cur_idx {
            if let Some(pid) = nodes[i].pip {
                detour_pips.push(pid);
            }
            cur_idx = nodes[i].parent;
        }
        detour_pips.reverse();

        let mut new_net_pips = kept_pips;
        new_net_pips.extend(detour_pips);

        let previous = pr
            .net_pips
            .insert(net_id, new_net_pips)
            .expect("routed net");
        Ok(RouteDiff {
            touched: vec![net_id],
            previous: vec![(net_id, Some(previous))],
        })
    }
}

/// Deterministic PathFinder router using fixed-point integer costs and a
/// deterministic A* search (distance heuristic, `(f, WireId)` tie-breaking).
/// Never mutates `pr.net_pips` until a 0-congestion route is found.
///
/// When `parallel_batches` is enabled (see [`Self::parallel`]), nets are routed
/// in spatial quadrant batches via `rayon` with output **bit-exact identical**
/// regardless of `num_threads`.
#[derive(Debug, Clone)]
pub struct PathFinderRouter {
    pub max_iters: usize,
    pub num_threads: usize,
    pub parallel_batches: bool,
}

impl Default for PathFinderRouter {
    fn default() -> Self {
        Self {
            max_iters: 32,
            num_threads: 1,
            parallel_batches: false,
        }
    }
}

impl PathFinderRouter {
    /// Deterministic parallel PathFinder router with spatial quadrant batching.
    pub fn parallel(num_threads: usize) -> Self {
        Self {
            max_iters: 32,
            num_threads,
            parallel_batches: true,
        }
    }

    /// One-shot timing-driven route with a fresh [`RouterCtx`].
    pub fn route_timing_driven(
        &self,
        target: RouteTarget<'_>,
        pr: &mut PlacedRouted,
        crit: Criticality<'_>,
    ) -> Result<(), RouteError> {
        let mut ctx = RouterCtx::new(target.db, target.arch, self.num_threads);
        ctx.route(
            target,
            pr,
            crit,
            RouteOptions::new(self.max_iters).parallel(self.parallel_batches),
        )
    }

    /// Selectively rip up and reroute only `dirty_nets` (plus any nets that become
    /// congested with them during PathFinder negotiation).
    ///
    /// `num_threads` only parallelizes the lookahead table builds; the net
    /// repair loop itself is serial.
    pub fn reroute_nets(
        &self,
        target: RouteTarget<'_>,
        pr: &mut PlacedRouted,
        dirty_nets: &[NetId],
        crit: Criticality<'_>,
    ) -> Result<RouteDiff, RouteError> {
        let mut ctx = RouterCtx::new(target.db, target.arch, self.num_threads);
        ctx.reroute_nets(target, pr, dirty_nets, crit, self.max_iters)
    }
}

impl Router for PathFinderRouter {
    fn route(&self, target: RouteTarget<'_>, pr: &mut PlacedRouted) -> Result<(), RouteError> {
        self.route_timing_driven(target, pr, Criticality::NONE)
    }
}

#[cfg(test)]
mod tests;
