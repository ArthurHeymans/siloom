//! Deterministic negotiated-congestion A* router (fixed-point integer costs,
//! explicit tie-breaking, per-sink timing criticality, flat CSR device graph,
//! per-net bounding boxes, persistent [`RouterCtx`], and atomic publication).

use siloom_ir::{CellId, NetId};
use siloom_physdb::{
    Arch, DelayTable, DeviceView, FAST_EDGE_CLOCK, FastEdge, FastRouterGraph, PackedDesign, PipId,
    PlacedRouted, TileCoord, WireId,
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

/// Expanding per-net bounding-box margin by PathFinder iteration.
///
/// `route_net` automatically falls back to an unbounded search if the bounded
/// search cannot connect a sink, so keeping a generous bbox on middle
/// iterations avoids full-chip A* floods without sacrificing routability.
#[inline]
fn bb_margin_for_iter(iter: usize) -> Option<i32> {
    match iter {
        0 => Some(4),
        1 => Some(6),
        2 => Some(8),
        3 => Some(10),
        4..=5 => Some(14),
        6..=8 => Some(20),
        _ => None,
    }
}
/// Maximum Manhattan span (tiles) considered a fabric PIP when computing the
/// admissible fabric A* heuristic (excludes chip-spanning clock spines).
const FABRIC_PIP_MAX_SPAN: i64 = 8;
/// Maximum tree wires seeded per sink when a net's Steiner tree grows large,
/// avoiding quadratic per-sink reseeding on high-fanout nets.
const MAX_ZERO_CRIT_SEEDS: usize = 32;

#[derive(Debug, Error)]
pub enum RouteError {
    #[error("failed to route net {0:?} after {1} iterations")]
    Unroutable(NetId, usize),
    #[error("missing pin `{pin}` on BEL for net {net:?}")]
    MissingPin { net: NetId, pin: String },
}

pub trait Router: Send + Sync {
    fn route(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
    ) -> Result<(), RouteError>;
}

/// Per-sink criticality key: `(sink cell, logical port name)` (matches the STA's `SinkPinKey`).
pub type SinkCritKey = (CellId, String);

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

/// Flat CSR routing graph extracted once from a [`DeviceView`] when the device
/// does not already expose a zero-copy [`FastRouterGraph`].
pub struct PreparedGraph {
    width: u16,
    height: u16,
    wire_coords: Vec<TileCoord>,
    downhill_offsets: Vec<u32>,
    downhill_edges: Vec<FastEdge>,
    pip_src: Vec<WireId>,
    pip_dst: Vec<WireId>,
    pip_delay_max: Vec<i32>,
    fabric_h_per_tile: i64,
    global_h_per_tile: i64,
}

impl PreparedGraph {
    /// Build a flat CSR routing graph and compute exact A* heuristics once.
    pub fn new(db: &dyn DeviceView) -> Self {
        Self::new_with_max_span(db, FABRIC_PIP_MAX_SPAN)
    }

    /// Build a flat CSR routing graph using `max_fabric_span` to classify fabric vs. global PIPs.
    pub fn new_with_max_span(db: &dyn DeviceView, max_fabric_span: i64) -> Self {
        let meta = db.meta();
        let num_wires = db.num_wires();
        let num_pips = db.num_pips();

        let mut wire_coords = Vec::with_capacity(num_wires);
        for w in 0..num_wires {
            wire_coords.push(
                db.wire_coord(WireId(w as u32))
                    .unwrap_or(TileCoord { x: 0, y: 0 }),
            );
        }

        let mut pip_src = Vec::with_capacity(num_pips);
        let mut pip_dst = Vec::with_capacity(num_pips);
        let mut pip_delay_max = Vec::with_capacity(num_pips);
        let mut global_min = i64::MAX;
        let mut fabric_min = i64::MAX;

        for p in 0..num_pips {
            let pid = PipId(p as u32);
            let src = db.pip_src(pid).unwrap_or(WireId(0));
            let dst = db.pip_dst(pid).unwrap_or(WireId(0));
            let d = db.pip_delay(pid).map_or(1, |dp| dp.max.0.max(1));
            pip_src.push(src);
            pip_dst.push(dst);
            pip_delay_max.push(d);

            if (src.0 as usize) < num_wires && (dst.0 as usize) < num_wires {
                let sc = wire_coords[src.0 as usize];
                let dc = wire_coords[dst.0 as usize];
                let dist = i64::from((i32::from(sc.x) - i32::from(dc.x)).unsigned_abs())
                    + i64::from((i32::from(sc.y) - i32::from(dc.y)).unsigned_abs());
                if dist > 0 {
                    let rate = i64::from(d).saturating_mul(COST_SCALE) / dist;
                    global_min = global_min.min(rate);
                    if dist <= max_fabric_span {
                        fabric_min = fabric_min.min(rate);
                    }
                }
            }
        }

        let mut downhill_offsets = Vec::with_capacity(num_wires + 1);
        let mut downhill_edges = Vec::with_capacity(num_pips);
        downhill_offsets.push(0);
        for w in 0..num_wires {
            if let Some(pips) = db.wire_downhill_pips(WireId(w as u32)) {
                for &pid in pips {
                    let idx = pid.0 as usize;
                    if idx < num_pips {
                        downhill_edges.push(FastEdge {
                            dst: pip_dst[idx],
                            pip: pid,
                            delay_max: pip_delay_max[idx],
                            flags: if db.pip_is_clock(pid) {
                                FAST_EDGE_CLOCK
                            } else {
                                0
                            },
                        });
                    }
                }
            }
            downhill_offsets.push(downhill_edges.len() as u32);
        }

        let global_h_per_tile = if global_min == i64::MAX {
            0
        } else {
            global_min
        };
        let fabric_h_per_tile = if fabric_min == i64::MAX {
            global_h_per_tile
        } else {
            fabric_min
        };

        Self {
            width: meta.width,
            height: meta.height,
            wire_coords,
            downhill_offsets,
            downhill_edges,
            pip_src,
            pip_dst,
            pip_delay_max,
            fabric_h_per_tile,
            global_h_per_tile,
        }
    }

    #[inline]
    fn as_fast(&self) -> FastRouterGraph<'_> {
        FastRouterGraph {
            width: self.width,
            height: self.height,
            wire_coords: &self.wire_coords,
            downhill_offsets: &self.downhill_offsets,
            downhill_edges: &self.downhill_edges,
            pip_src: &self.pip_src,
            pip_dst: &self.pip_dst,
            pip_delay_max: &self.pip_delay_max,
            fabric_h_per_tile: self.fabric_h_per_tile,
            global_h_per_tile: self.global_h_per_tile,
        }
    }
}

#[inline]
fn graph_downhill<'a>(graph: &FastRouterGraph<'a>, w: WireId) -> &'a [FastEdge] {
    let idx = w.0 as usize;
    let start = graph.downhill_offsets[idx] as usize;
    let end = graph.downhill_offsets[idx + 1] as usize;
    &graph.downhill_edges[start..end]
}

/// Flat uphill CSR built once from [`FastRouterGraph`] for fast backward A*
/// (`target -> drv`) on single-sink fabric nets where sink pin-access fan-in
/// is much smaller than driver fan-out.
struct UphillGraph {
    offsets: Vec<u32>,
    /// Each `FastEdge` stores `dst = pip_src` (the uphill predecessor wire).
    edges: Vec<FastEdge>,
}

impl UphillGraph {
    fn build(graph: &FastRouterGraph<'_>) -> Self {
        let num_wires = graph.wire_coords.len();
        let mut counts = vec![0u32; num_wires];
        for e in graph.downhill_edges {
            let dst = e.dst.0 as usize;
            if dst < num_wires {
                counts[dst] += 1;
            }
        }
        let mut offsets = Vec::with_capacity(num_wires + 1);
        let mut total = 0u32;
        offsets.push(0);
        for &c in &counts {
            total += c;
            offsets.push(total);
        }
        let mut edges = vec![
            FastEdge {
                dst: WireId(0),
                pip: PipId(0),
                delay_max: 0,
                flags: 0,
            };
            total as usize
        ];
        let mut cursor = offsets[..num_wires].to_vec();
        for u in 0..num_wires {
            let s = graph.downhill_offsets[u] as usize;
            let e = graph.downhill_offsets[u + 1] as usize;
            for &edge in &graph.downhill_edges[s..e] {
                let v = edge.dst.0 as usize;
                if v < num_wires {
                    let pos = cursor[v] as usize;
                    edges[pos] = FastEdge {
                        dst: WireId(u as u32),
                        pip: edge.pip,
                        delay_max: edge.delay_max,
                        flags: edge.flags,
                    };
                    cursor[v] += 1;
                }
            }
        }
        Self { offsets, edges }
    }

    #[inline]
    fn uphill(&self, v: WireId) -> &[FastEdge] {
        let idx = v.0 as usize;
        let s = self.offsets[idx] as usize;
        let e = self.offsets[idx + 1] as usize;
        &self.edges[s..e]
    }
}

/// Per-wire static topology flags packed into [`WireState::flags`].
const WIRE_FLAG_HAS_DOWNHILL: u8 = 1 << 0;
const WIRE_FLAG_CAN_EXIT_TILE_DOWN: u8 = 1 << 1;
const WIRE_FLAG_HAS_UPHILL: u8 = 1 << 2;
const WIRE_FLAG_CAN_ENTER_TILE_UP: u8 = 1 << 3;

/// Number of topology-derived wire classes (`4 span buckets × 16 direction masks`).
const NUM_WIRE_CLASSES: usize = 64;
/// Signed `(dx, dy)` lookahead radius per wire class (`-8..=8`).
const CLASS_LOOKAHEAD_RAD: i32 = 8;
const CLASS_LOOKAHEAD_DIM: usize = (CLASS_LOOKAHEAD_RAD as usize) * 2 + 1;

/// Colocated per-wire state (16 bytes = 4 entries per 64-byte cache line):
/// combines dynamic PathFinder congestion (`history_fp`, `present_use`) with
/// static routing geometry (`coord`, `wire_class`, `flags`) so every relaxed
/// edge needs only 1 shared read-only cache-line fetch.
#[derive(Clone, Copy)]
#[repr(C)]
struct WireState {
    history_fp: i64,
    coord: TileCoord,
    present_use: u16,
    wire_class: u8,
    flags: u8,
}

impl WireState {
    const EMPTY: Self = Self {
        history_fp: 0,
        coord: TileCoord { x: 0, y: 0 },
        present_use: 0,
        wire_class: 0,
        flags: 0,
    };
}

/// Direction- and span-class-aware A* delay lookahead (`lookahead[class][dy][dx]`),
/// precomputed once per device from interior representative wires of each class.
struct ClassLookahead {
    /// Flat `[NUM_WIRE_CLASSES * CLASS_LOOKAHEAD_DIM * CLASS_LOOKAHEAD_DIM]` table
    /// storing minimum downhill delay (ps) from a wire of `class` to relative offset
    /// `(dx, dy)` in `[-RAD..=RAD]`. `i32::MAX` means unreachable/unpopulated.
    table: Vec<i32>,
}

impl ClassLookahead {
    fn build(
        graph: &FastRouterGraph<'_>,
        wires: &[WireState],
        max_fabric_span: i64,
        pool: Option<&rayon::ThreadPool>,
    ) -> Self {
        use rayon::prelude::*;

        let num_wires = wires.len();
        let stride = CLASS_LOOKAHEAD_DIM * CLASS_LOOKAHEAD_DIM;
        let cx = i32::from(graph.width) / 2;
        let cy = i32::from(graph.height) / 2;

        // Pick up to 2 interior representative wires per wire class (deterministic).
        let mut class_samples: [Vec<WireId>; NUM_WIRE_CLASSES] =
            std::array::from_fn(|_| Vec::new());
        let mut best_dist: [[i32; 2]; NUM_WIRE_CLASSES] = [[i32::MAX; 2]; NUM_WIRE_CLASSES];
        let mut best_wire: [[Option<WireId>; 2]; NUM_WIRE_CLASSES] = [[None; 2]; NUM_WIRE_CLASSES];

        for (idx, ws) in wires.iter().enumerate() {
            if (ws.flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN) == 0 {
                continue;
            }
            let cls = (ws.wire_class as usize).min(NUM_WIRE_CLASSES - 1);
            let wx = i32::from(ws.coord.x);
            let wy = i32::from(ws.coord.y);
            // Slot 0: closest to chip center; Slot 1: offset quadrant interior.
            let d0 = (wx - cx).abs() + (wy - cy).abs();
            if d0 < best_dist[cls][0] {
                best_dist[cls][0] = d0;
                best_wire[cls][0] = Some(WireId(idx as u32));
            }
            let qx = i32::from(graph.width) / 3;
            let qy = i32::from(graph.height) / 3;
            let d1 = (wx - qx).abs() + (wy - qy).abs();
            if d1 < best_dist[cls][1] && best_wire[cls][0] != Some(WireId(idx as u32)) {
                best_dist[cls][1] = d1;
                best_wire[cls][1] = Some(WireId(idx as u32));
            }
        }
        for cls in 0..NUM_WIRE_CLASSES {
            if let Some(w0) = best_wire[cls][0] {
                class_samples[cls].push(w0);
            }
            if let Some(w1) = best_wire[cls][1]
                && !class_samples[cls].contains(&w1)
            {
                class_samples[cls].push(w1);
            }
        }

        let compute_class = |cls: usize| -> Vec<i32> {
            let mut local = vec![i32::MAX; stride];
            let samples = &class_samples[cls];
            if samples.is_empty() {
                return local;
            }
            let mut dist = vec![i32::MAX; num_wires];
            let mut touched: Vec<WireId> = Vec::new();
            let mut heap = MinHeap4::new();

            for &start in samples {
                for w in touched.drain(..) {
                    dist[w.0 as usize] = i32::MAX;
                }
                heap.clear();
                let sc = wires[start.0 as usize].coord;
                let (sx, sy) = (i32::from(sc.x), i32::from(sc.y));

                dist[start.0 as usize] = 0;
                touched.push(start);
                heap.push(HeapEntry {
                    f: 0,
                    g: 0,
                    wire: start,
                });

                let mut pops = 0usize;
                while let Some(entry) = heap.pop() {
                    let u = entry.wire;
                    let g_u = entry.g as i32;
                    if g_u > dist[u.0 as usize] {
                        continue;
                    }
                    pops += 1;
                    if pops > 40_000 {
                        break;
                    }
                    let uc = wires[u.0 as usize].coord;
                    let rdx = i32::from(uc.x) - sx;
                    let rdy = i32::from(uc.y) - sy;
                    if rdx.abs() <= CLASS_LOOKAHEAD_RAD && rdy.abs() <= CLASS_LOOKAHEAD_RAD {
                        let slot = (rdy + CLASS_LOOKAHEAD_RAD) as usize * CLASS_LOOKAHEAD_DIM
                            + (rdx + CLASS_LOOKAHEAD_RAD) as usize;
                        if g_u < local[slot] {
                            local[slot] = g_u;
                        }
                    }
                    for &edge in graph_downhill(graph, u) {
                        if edge.is_clock() {
                            continue;
                        }
                        let v = edge.dst;
                        let vc = wires[v.0 as usize].coord;
                        let vdx = i32::from(vc.x) - sx;
                        let vdy = i32::from(vc.y) - sy;
                        if vdx.abs() > CLASS_LOOKAHEAD_RAD || vdy.abs() > CLASS_LOOKAHEAD_RAD {
                            continue;
                        }
                        let span = i64::from((i32::from(uc.x) - i32::from(vc.x)).unsigned_abs())
                            + i64::from((i32::from(uc.y) - i32::from(vc.y)).unsigned_abs());
                        if span > max_fabric_span {
                            continue;
                        }
                        let cand = g_u.saturating_add(edge.delay_max.max(1));
                        if cand < dist[v.0 as usize] {
                            if dist[v.0 as usize] == i32::MAX {
                                touched.push(v);
                            }
                            dist[v.0 as usize] = cand;
                            heap.push(HeapEntry {
                                f: i64::from(cand),
                                g: i64::from(cand),
                                wire: v,
                            });
                        }
                    }
                }
            }
            local[CLASS_LOOKAHEAD_RAD as usize * CLASS_LOOKAHEAD_DIM
                + CLASS_LOOKAHEAD_RAD as usize] = 0;
            local
        };

        let per_class: Vec<Vec<i32>> = if let Some(p) = pool {
            p.install(|| {
                (0..NUM_WIRE_CLASSES)
                    .into_par_iter()
                    .map(compute_class)
                    .collect()
            })
        } else {
            (0..NUM_WIRE_CLASSES).map(compute_class).collect()
        };

        let mut table = Vec::with_capacity(NUM_WIRE_CLASSES * stride);
        for chunk in per_class {
            table.extend_from_slice(&chunk);
        }
        Self { table }
    }

    #[inline]
    fn lookahead_delay_ps(
        &self,
        wire_class: u8,
        dx: i32,
        dy: i32,
        delay_table: &DelayTable,
    ) -> i64 {
        let cls = (wire_class as usize).min(NUM_WIRE_CLASSES - 1);
        let cx = dx.clamp(-CLASS_LOOKAHEAD_RAD, CLASS_LOOKAHEAD_RAD);
        let cy = dy.clamp(-CLASS_LOOKAHEAD_RAD, CLASS_LOOKAHEAD_RAD);
        let idx = cls * (CLASS_LOOKAHEAD_DIM * CLASS_LOOKAHEAD_DIM)
            + (cy + CLASS_LOOKAHEAD_RAD) as usize * CLASS_LOOKAHEAD_DIM
            + (cx + CLASS_LOOKAHEAD_RAD) as usize;
        let base = self.table[idx];
        if base == i32::MAX {
            return delay_table.lookahead_delay_ps(dx.unsigned_abs(), dy.unsigned_abs());
        }
        let rem_x = (dx - cx).unsigned_abs();
        let rem_y = (dy - cy).unsigned_abs();
        if rem_x == 0 && rem_y == 0 {
            i64::from(base)
        } else {
            i64::from(base).saturating_add(delay_table.lookahead_delay_ps(rem_x, rem_y))
        }
    }
}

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

/// Backward A* from `target` uphill to `drv` for single-sink fabric nets.
/// Evaluates the exact same wire step cost (`cost.step(v, base, edge_crit)`) on
/// the PIP destination wire `v` so path costs match forward A* identically.
#[allow(clippy::too_many_arguments)]
fn astar_backward_single_sink<P: RoutePolicy>(
    uphill: &UphillGraph,
    drv: WireId,
    target: WireId,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    edge_crit: i64,
    h_per_tile: i64,
    h_scale_q8: i64,
    bbox: Option<(i32, i32, i32, i32)>,
) -> Option<Vec<PipId>> {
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
#[allow(clippy::too_many_arguments)]
fn collect_nets(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    graph: &FastRouterGraph<'_>,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    net_criticality: &BTreeMap<NetId, u32>,
    sink_criticality: &BTreeMap<SinkCritKey, u32>,
    free_pins: &FreePinAlts,
) -> Result<(Vec<NetSpec>, Vec<AltPinRecord>), RouteError> {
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
        let drv_port = packed.physical_pin(drv.cell, netlist.interner.resolve(drv.port));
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
                let ukind = netlist
                    .interner
                    .resolve(netlist.cells[u.cell.0 as usize].kind);
                if arch.is_clock_port(ukind, logical) {
                    is_clock = true;
                }
            }
            let sc = if !has_sink_crit {
                net_crit_fallback
            } else {
                sink_criticality
                    .get(&(u.cell, logical.to_owned()))
                    .map_or(0, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            };
            let u_port = packed.physical_pin(u.cell, logical);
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
            if has_free_pins && !is_clock {
                let key = (u.cell, logical.to_owned());
                if let Some(alt_list) = free_pins.get(&key)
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
            }
            sinks.push((sc, u_wire, alts_for_sink));
        }
        let max_sink = sinks.iter().map(|&(c, _, _)| c).max().unwrap_or(0);
        let crit = net_criticality
            .get(&net.id)
            .map_or(max_sink, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            .min(CRITICALITY_CAP);
        sinks.sort_by_key(|&(c, _, _)| Reverse(c));
        let sink_crit: Vec<i64> = sinks.iter().map(|&(c, _, _)| c).collect();
        let edge_crit: Vec<i64> = if has_sink_crit {
            sink_crit.iter().map(|&c| c.min(CRITICALITY_CAP)).collect()
        } else {
            vec![crit; sink_crit.len()]
        };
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

/// Compact 24-byte heap entry with deterministic `(f, wire)` ordering.
#[derive(Clone, Copy)]
struct HeapEntry {
    f: i64,
    g: i64,
    wire: WireId,
}

impl HeapEntry {
    #[inline(always)]
    fn less_than(self, other: Self) -> bool {
        self.f < other.f || (self.f == other.f && self.wire.0 < other.wire.0)
    }
}

/// Cache-friendly 4-ary min-heap with deterministic `(f, wire)` tie-breaking
/// (half the tree height and far fewer branch mispredicts than `BinaryHeap`).
struct MinHeap4 {
    data: Vec<HeapEntry>,
}

impl MinHeap4 {
    fn new() -> Self {
        Self { data: Vec::new() }
    }

    #[inline]
    fn clear(&mut self) {
        self.data.clear();
    }

    #[inline]
    fn push(&mut self, item: HeapEntry) {
        let mut idx = self.data.len();
        self.data.push(item);
        while idx > 0 {
            let parent = (idx - 1) >> 2;
            let p_val = self.data[parent];
            if item.less_than(p_val) {
                self.data[idx] = p_val;
                idx = parent;
            } else {
                break;
            }
        }
        self.data[idx] = item;
    }

    #[inline]
    fn pop(&mut self) -> Option<HeapEntry> {
        if self.data.is_empty() {
            return None;
        }
        let min = self.data[0];
        let last = self.data.pop().unwrap();
        let len = self.data.len();
        if len > 0 {
            let mut idx = 0usize;
            loop {
                let first = (idx << 2) + 1;
                if first >= len {
                    break;
                }
                let end = (first + 4).min(len);
                let mut best = first;
                let mut best_val = self.data[first];
                let mut c = first + 1;
                while c < end {
                    let v = self.data[c];
                    if v.less_than(best_val) {
                        best = c;
                        best_val = v;
                    }
                    c += 1;
                }
                if best_val.less_than(last) {
                    self.data[idx] = best_val;
                    idx = best;
                } else {
                    break;
                }
            }
            self.data[idx] = last;
        }
        Some(min)
    }
}

/// Colocated per-wire search state (32 bytes = exact half cache line) with O(1)
/// stamp-based reset so each A* relaxation hits only 1 scratch cache line.
#[derive(Clone, Copy)]
#[repr(C)]
struct ScratchNode {
    dist: i64,
    delay_from_drv: i64,
    parent_wire: WireId,
    parent_pip: PipId,
    tree_stamp: u32,
    dist_stamp: u32,
}

impl ScratchNode {
    const EMPTY: Self = Self {
        dist: i64::MAX,
        delay_from_drv: 0,
        parent_wire: WireId(0),
        parent_pip: PipId(0),
        tree_stamp: 0,
        dist_stamp: 0,
    };
}

/// Per-search dense scratch arrays (reset in O(1) via `dist_stamp`).
struct Scratch {
    nodes: Vec<ScratchNode>,
    stamp: u32,
    dist_stamp: u32,
    heap: MinHeap4,
    ranked: Vec<(i64, WireId, i64)>,
    heap_pops: u64,
    edges_relaxed: u64,
}

impl Scratch {
    fn new(num_wires: usize) -> Self {
        Self {
            nodes: vec![ScratchNode::EMPTY; num_wires],
            stamp: 0,
            dist_stamp: 0,
            heap: MinHeap4::new(),
            ranked: Vec::new(),
            heap_pops: 0,
            edges_relaxed: 0,
        }
    }

    #[inline]
    fn reset_dist(&mut self) {
        self.dist_stamp = self.dist_stamp.wrapping_add(1);
        if self.dist_stamp == 0 {
            for n in &mut self.nodes {
                n.dist_stamp = 0;
            }
            self.dist_stamp = 1;
        }
        self.heap.clear();
    }

    #[inline]
    fn next_tree_stamp(&mut self) -> u32 {
        self.stamp = self.stamp.wrapping_add(1);
        if self.stamp == 0 {
            for n in &mut self.nodes {
                n.tree_stamp = 0;
            }
            self.stamp = 1;
        }
        self.stamp
    }

    #[inline(always)]
    fn is_stale(&self, w: WireId, g: i64) -> bool {
        let n = &self.nodes[w.0 as usize];
        n.dist_stamp != self.dist_stamp || g > n.dist
    }

    #[inline(always)]
    fn relax(&mut self, w: WireId, g: i64) -> bool {
        let ds = self.dist_stamp;
        let n = &mut self.nodes[w.0 as usize];
        if n.dist_stamp != ds || g < n.dist {
            n.dist_stamp = ds;
            n.dist = g;
            true
        } else {
            false
        }
    }
}

/// Fixed-point congestion / delay cost model shared by all routers.
#[derive(Clone, Copy)]
struct CostModel<'a> {
    wires: &'a [WireState],
    delay_table: &'a DelayTable,
    class_lookahead: Option<&'a ClassLookahead>,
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

/// Run a single-sink A* search from `tree` to `target`.
///
/// When `bbox` is `Some`, only wires inside `bbox` and edges with Manhattan span
/// `<= FABRIC_PIP_MAX_SPAN` are traversed, keeping `fabric_h_per_tile` strictly
/// admissible on the searched subgraph. When `seed_all_tree` is `true`, every
/// wire in `tree` is seeded so no tap can be missed on fallback.
#[allow(clippy::too_many_arguments)]
fn astar_to_target<P: RoutePolicy>(
    graph: &FastRouterGraph<'_>,
    spec: &NetSpec,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    tree: &[WireId],
    stamp: u32,
    target: WireId,
    alt_targets: &[(WireId, i32)],
    sink_crit: i64,
    edge_crit: i64,
    h_per_tile: i64,
    h_scale_q8: i64,
    bbox: Option<(i32, i32, i32, i32)>,
    seed_all_tree: bool,
    clock_only: bool,
    local_tieoffs: &[FastEdge],
) -> Option<WireId> {
    s.reset_dist();
    let tc = cost.wires[target.0 as usize].coord;
    let (tx, ty) = (i32::from(tc.x), i32::from(tc.y));
    let all_alts_in_target_tile = alt_targets.iter().all(|&(w, _)| {
        let ac = cost.wires[w.0 as usize].coord;
        i32::from(ac.x) == tx && i32::from(ac.y) == ty
    });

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
                let f = cand.saturating_add(P::heuristic_forward(
                    cost,
                    h_per_tile,
                    h_scale_q8,
                    v_ws.wire_class,
                    v_ws.coord,
                    tx,
                    ty,
                ));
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
                let f = g.saturating_add(P::heuristic_forward(
                    cost,
                    h_per_tile,
                    h_scale_q8,
                    tw_ws.wire_class,
                    tw_ws.coord,
                    tx,
                    ty,
                ));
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
            let f = g.saturating_add(P::heuristic_forward(
                cost,
                h_per_tile,
                h_scale_q8,
                tw_ws.wire_class,
                tw_ws.coord,
                tx,
                ty,
            ));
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
            let f = P::heuristic_forward(
                cost,
                h_per_tile,
                h_scale_q8,
                drv_ws.wire_class,
                drv_ws.coord,
                tx,
                ty,
            );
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
                let f = cand.saturating_add(P::heuristic_forward(
                    cost,
                    h_per_tile,
                    h_scale_q8,
                    v_ws.wire_class,
                    vc,
                    tx,
                    ty,
                ));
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

/// Steiner router: routes single-sink fabric nets backward via `uphill` when
/// available, and multi-sink/clock/free-pin nets forward with tile-local tie-off
/// seeding for high-fanout constant drivers.
#[allow(clippy::too_many_arguments)]
fn route_net<P: RoutePolicy>(
    graph: &FastRouterGraph<'_>,
    uphill: Option<&UphillGraph>,
    spec: &NetSpec,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    bb_margin: Option<i32>,
    allow_clock_restricted: bool,
) -> Option<Vec<PipId>> {
    // Fast path: backward A* (`target -> drv`) for single-sink fabric nets without
    // free-pin alternatives, exploiting tiny LUT/DFF input pin fan-in.
    if let Some(up) = uphill
        && !spec.is_clock
        && spec.sinks.len() == 1
        && spec.alt_targets[0].is_empty()
        && graph_downhill(graph, spec.drv).len() < 64
    {
        let target = spec.sinks[0];
        if target == spec.drv {
            return Some(Vec::new());
        }
        let eff_sink_crit = spec.sink_crit[0].min(cost.crit_cap);
        let edge_crit = spec.edge_crit[0];
        let base_h = cost.fabric_h_per_tile.max(cost.min_h_per_tile());
        let late_boost = if eff_sink_crit < 500
            && cost.pres_fac_fp > COST_SCALE * 4
            && cost.pres_fac_fp <= COST_SCALE * 24
        {
            2
        } else {
            1
        };
        let (h_per_tile, h_scale_q8) = if eff_sink_crit >= 800 {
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
        };
        let bbox = bb_margin.map(|m| {
            (
                spec.bbox.0 - m,
                spec.bbox.1 + m,
                spec.bbox.2 - m,
                spec.bbox.3 + m,
            )
        });
        let found = astar_backward_single_sink::<P>(
            up, spec.drv, target, cost, s, edge_crit, h_per_tile, h_scale_q8, bbox,
        )
        .or_else(|| {
            if bbox.is_some() {
                astar_backward_single_sink::<P>(
                    up,
                    spec.drv,
                    target,
                    cost,
                    s,
                    edge_crit,
                    base_h.saturating_mul(2),
                    256,
                    None,
                )
            } else {
                None
            }
        });
        return found;
    }
    let stamp = s.next_tree_stamp();
    let drv_node = &mut s.nodes[spec.drv.0 as usize];
    drv_node.tree_stamp = stamp;
    drv_node.delay_from_drv = 0;
    let mut net_pips = Vec::new();
    let mut tree = vec![spec.drv];
    let mut path: Vec<(WireId, PipId)> = Vec::new();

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
        let raw_sink_crit = spec.sink_crit[idx];
        // On high-fanout non-clock nets (> 64 sinks), keep full timing-driven
        // branching for critical sinks (`>= 750`) and a small shallow-tree
        // delay floor (`150`) for slack-rich sinks so 1,000+-sink synchronous
        // resets/CEs form shallow ~2–3 ns trees instead of 9+ ns daisy chains.
        let eff_sink_crit = if spec.sinks.len() > 64 && raw_sink_crit < 750 {
            if spec.is_clock { 0 } else { 150 }
        } else {
            raw_sink_crit.min(cost.crit_cap)
        };
        let edge_crit = spec.edge_crit[idx];
        if s.nodes[target.0 as usize].tree_stamp == stamp {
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
        // Weighted A*: `fabric_h_per_tile` is a conservative lower bound set by
        // span-8 wires (~40 ps/tile vs ~250 ps/tile actual), so mild inflation
        // keeps paths near-optimal while cutting search pops dramatically.
        // Only genuinely critical sinks need the tighter heuristic; slack-rich
        // and high-fanout sinks route at full speed.
        let base_h = cost.fabric_h_per_tile.max(cost.min_h_per_tile());
        // Mild heuristic boost only on middle iterations (pres_fac 4x..16x) for
        // non-critical sinks; reverts to 1x on late iterations so final convergence
        // can always take longer detours around stubborn switchbox conflicts.
        let late_boost = if eff_sink_crit < 500
            && cost.pres_fac_fp > COST_SCALE * 4
            && cost.pres_fac_fp <= COST_SCALE * 24
        {
            2
        } else {
            1
        };
        let (h_per_tile, h_scale_q8) = if spec.is_clock {
            (base_h.saturating_mul(2), 0)
        } else if eff_sink_crit >= 800 {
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
        };
        let fallback_h = base_h.saturating_mul(2);
        let fallback_h_scale_q8 = 256;
        // On iter 0 (`allow_clock_restricted`), try a dedicated global-clock-only
        // search using architecture-tagged clock PIPs (`edge.is_clock()`) with full
        // tree seeding so global clocks stay completely off general fabric. On
        // conflict retries (`iter > 0`) or unreachable sinks (e.g. LUT-driven clocks
        // or two-clock bottlenecks), fall back to the full graph with A* heuristic
        // guidance so routability is never lost without full-chip Dijkstra floods.
        let alts = spec.alt_targets[idx].as_slice();
        let found = if spec.is_clock {
            if allow_clock_restricted {
                astar_to_target::<P>(
                    graph,
                    spec,
                    cost,
                    s,
                    &tree,
                    stamp,
                    target,
                    alts,
                    eff_sink_crit,
                    edge_crit,
                    h_per_tile,
                    h_scale_q8,
                    None,
                    true,
                    true,
                    &[],
                )
            } else {
                None
            }
            .or_else(|| {
                astar_to_target::<P>(
                    graph,
                    spec,
                    cost,
                    s,
                    &tree,
                    stamp,
                    target,
                    alts,
                    eff_sink_crit,
                    edge_crit,
                    fallback_h,
                    fallback_h_scale_q8,
                    None,
                    false,
                    false,
                    &local_tieoffs,
                )
            })
            .or_else(|| {
                if tree.len() > MAX_ZERO_CRIT_SEEDS * 2 {
                    astar_to_target::<P>(
                        graph,
                        spec,
                        cost,
                        s,
                        &tree,
                        stamp,
                        target,
                        alts,
                        eff_sink_crit,
                        edge_crit,
                        fallback_h,
                        fallback_h_scale_q8,
                        None,
                        true,
                        false,
                        &local_tieoffs,
                    )
                } else {
                    None
                }
            })
        } else {
            let restricted = bbox.is_some() || tree.len() > MAX_ZERO_CRIT_SEEDS * 2;
            astar_to_target::<P>(
                graph,
                spec,
                cost,
                s,
                &tree,
                stamp,
                target,
                alts,
                eff_sink_crit,
                edge_crit,
                h_per_tile,
                h_scale_q8,
                bbox,
                false,
                false,
                &local_tieoffs,
            )
            .or_else(|| {
                if restricted {
                    astar_to_target::<P>(
                        graph,
                        spec,
                        cost,
                        s,
                        &tree,
                        stamp,
                        target,
                        alts,
                        eff_sink_crit,
                        edge_crit,
                        fallback_h,
                        fallback_h_scale_q8,
                        None,
                        true,
                        false,
                        &local_tieoffs,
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

/// Shared negotiated-congestion state (reusable across routing calls).
struct RouteState {
    wires: Vec<WireState>,
    meta_initialized: bool,
    max_fabric_span: i64,
    overused: Vec<WireId>,
    history_touched: Vec<WireId>,
    net_wires: BTreeMap<NetId, Vec<WireId>>,
    staged_pips: BTreeMap<NetId, Vec<PipId>>,
}

impl RouteState {
    fn new(num_wires: usize, max_fabric_span: i64) -> Self {
        Self {
            wires: vec![WireState::EMPTY; num_wires],
            meta_initialized: false,
            max_fabric_span,
            overused: Vec::new(),
            history_touched: Vec::new(),
            net_wires: BTreeMap::new(),
            staged_pips: BTreeMap::new(),
        }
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
        for ws in self.net_wires.values() {
            for &w in ws {
                self.wires[w.0 as usize].present_use = 0;
            }
        }
        for w in self.history_touched.drain(..) {
            self.wires[w.0 as usize].history_fp = 0;
        }
        self.overused.clear();
        self.net_wires.clear();
        self.staged_pips.clear();
    }

    fn rip_up(&mut self, net: NetId) {
        if let Some(old) = self.net_wires.remove(&net) {
            for w in old {
                let u = &mut self.wires[w.0 as usize].present_use;
                *u = u.saturating_sub(1);
            }
        }
    }

    fn commit(&mut self, graph: &FastRouterGraph<'_>, spec: &NetSpec, pips: Vec<PipId>) {
        let used = net_used_wires(graph, spec.drv, &pips);
        self.commit_with_wires(spec.id, used, pips);
    }

    fn commit_with_wires(&mut self, net_id: NetId, used: Vec<WireId>, pips: Vec<PipId>) {
        for &w in &used {
            let slot = &mut self.wires[w.0 as usize].present_use;
            *slot = slot.saturating_add(1);
            if *slot == 2 {
                self.overused.push(w);
            }
        }
        self.net_wires.insert(net_id, used);
        self.staged_pips.insert(net_id, pips);
    }

    fn cost<'a>(
        &'a self,
        graph: &FastRouterGraph<'_>,
        delay_table: &'a DelayTable,
        class_lookahead: Option<&'a ClassLookahead>,
        pres_fac_fp: i64,
        crit_cap: i64,
    ) -> CostModel<'a> {
        CostModel {
            wires: &self.wires,
            delay_table,
            class_lookahead,
            pres_fac_fp,
            fabric_h_per_tile: graph.fabric_h_per_tile,
            crit_cap,
            max_fabric_span: self.max_fabric_span,
        }
    }

    /// Serially rip up and reroute `spec` against the live state.
    #[allow(clippy::too_many_arguments)]
    fn reroute(
        &mut self,
        graph: &FastRouterGraph<'_>,
        uphill: Option<&UphillGraph>,
        delay_table: &DelayTable,
        class_lookahead: Option<&ClassLookahead>,
        spec: &NetSpec,
        pres_fac_fp: i64,
        crit_cap: i64,
        scratch: &mut Scratch,
        iter: usize,
    ) -> Result<(), RouteError> {
        self.rip_up(spec.id);
        let bb_margin = bb_margin_for_iter(iter);
        let pips = route_net::<ClassAwarePolicy>(
            graph,
            uphill,
            spec,
            &self.cost(graph, delay_table, class_lookahead, pres_fac_fp, crit_cap),
            scratch,
            bb_margin,
            iter == 0,
        )
        .ok_or(RouteError::Unroutable(spec.id, iter + 1))?;
        self.commit(graph, spec, pips);
        Ok(())
    }

    /// Whether `net` must be (re)routed: never routed yet, or touching an over-used wire.
    fn needs_reroute(&self, net: NetId) -> bool {
        self.net_wires
            .get(&net)
            .is_none_or(|ws| ws.iter().any(|w| self.wires[w.0 as usize].present_use > 1))
    }

    /// Update history for over-used wires only; return the number of over-used wires.
    fn update_history(&mut self) -> usize {
        self.overused.sort_unstable();
        self.overused.dedup();
        self.overused
            .retain(|&w| self.wires[w.0 as usize].present_use > 1);
        for &w in &self.overused {
            let idx = w.0 as usize;
            let occ = self.wires[idx].present_use;
            let h = &mut self.wires[idx].history_fp;
            if *h == 0 {
                self.history_touched.push(w);
            }
            *h = h.saturating_add((COST_SCALE / 2) * i64::from(occ - 1));
        }
        self.overused.len()
    }
}

/// Persistent router session owning reusable PathFinder buffers, A* scratch
/// arrays, an optional Rayon thread pool, and a fallback [`PreparedGraph`] when
/// `db` does not expose a zero-copy [`FastRouterGraph`].
pub struct RouterCtx {
    owned_graph: Option<PreparedGraph>,
    uphill_graph: Option<UphillGraph>,
    class_lookahead: Option<ClassLookahead>,
    delay_table: DelayTable,
    fabric_h_per_tile: i64,
    global_h_per_tile: i64,
    max_fabric_span: i64,
    state: RouteState,
    scratch: Scratch,
    worker_scratches: Vec<Mutex<Option<Scratch>>>,
    batch_wire_stamp: Vec<u32>,
    cur_batch_stamp: u32,
    pool: Option<rayon::ThreadPool>,
    num_threads: usize,
    last_stats: RouteStats,
    last_pin_moves: BTreeMap<SinkCritKey, String>,
}

impl RouterCtx {
    /// Prepare a reusable routing context for `db` with `num_threads` worker threads.
    pub fn new(db: &dyn DeviceView, num_threads: usize) -> Self {
        Self::new_with_parts(db, DelayTable::build(db), FABRIC_PIP_MAX_SPAN, num_threads)
    }

    /// Prepare a reusable routing context calibrated for `arch` (using `arch`'s
    /// maximum fabric PIP span and logic-BEL delay seed pin).
    pub fn new_for_arch(db: &dyn DeviceView, arch: &dyn Arch, num_threads: usize) -> Self {
        let delay_table = DelayTable::build_for_arch(db, arch);
        Self::new_for_arch_with_delay(db, arch, delay_table, num_threads)
    }

    /// Prepare a reusable routing context using a prebuilt [`DelayTable`] so
    /// callers can share one calibrated table across placement, pin swapping, and routing.
    pub fn new_for_arch_with_delay(
        db: &dyn DeviceView,
        arch: &dyn Arch,
        delay_table: DelayTable,
        num_threads: usize,
    ) -> Self {
        let max_span = i64::from(arch.max_fabric_pip_span().max(1));
        Self::new_with_parts(db, delay_table, max_span, num_threads)
    }

    /// Return the prebuilt `(dx, dy)` delay table held by this routing context.
    pub fn delay_table(&self) -> &DelayTable {
        &self.delay_table
    }

    fn new_with_parts(
        db: &dyn DeviceView,
        delay_table: DelayTable,
        max_fabric_span: i64,
        num_threads: usize,
    ) -> Self {
        let (owned_graph, num_wires, fabric_h_per_tile, global_h_per_tile) =
            if let Some(fg) = db.fast_router_graph() {
                (
                    None,
                    fg.wire_coords.len(),
                    fg.fabric_h_per_tile,
                    fg.global_h_per_tile,
                )
            } else {
                let g = PreparedGraph::new_with_max_span(db, max_fabric_span);
                let nw = g.wire_coords.len();
                let fh = g.fabric_h_per_tile;
                let gh = g.global_h_per_tile;
                (Some(g), nw, fh, gh)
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
            delay_table,
            fabric_h_per_tile,
            global_h_per_tile,
            max_fabric_span,
            state: RouteState::new(num_wires, max_fabric_span),
            scratch: Scratch::new(num_wires),
            worker_scratches,
            batch_wire_stamp: vec![0u32; num_wires],
            cur_batch_stamp: 0,
            pool,
            num_threads: threads,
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

    pub fn last_stats(&self) -> RouteStats {
        self.last_stats
    }

    /// Take the `(cell, old_port) -> new_port` reassignments chosen by the router's
    /// multi-target free-pin A* during the most recent routing call.
    pub fn take_pin_moves(&mut self) -> BTreeMap<SinkCritKey, String> {
        std::mem::take(&mut self.last_pin_moves)
    }

    pub fn fabric_heuristic_per_tile(&self) -> i64 {
        self.fabric_h_per_tile
    }

    pub fn global_heuristic_per_tile(&self) -> i64 {
        self.global_h_per_tile
    }

    /// Full timing-driven PathFinder route (serial when `num_threads == 1`,
    /// deterministic 4-quadrant parallel when `num_threads > 1`).
    #[allow(clippy::too_many_arguments)]
    pub fn route_with_sink_criticality(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
        max_iters: usize,
        parallel: bool,
    ) -> Result<(), RouteError> {
        self.route_with_sink_criticality_and_free_pins(
            db,
            arch,
            packed,
            pr,
            net_criticality,
            sink_criticality,
            &BTreeMap::new(),
            max_iters,
            parallel,
        )
    }

    /// Full timing-driven PathFinder route with optional multi-target free-pin
    /// alternatives (`free_pins`). After a successful route, call
    /// [`Self::take_pin_moves`] to retrieve any `(cell, old_port) -> new_port`
    /// pin reassignments chosen by A*.
    #[allow(clippy::too_many_arguments)]
    pub fn route_with_sink_criticality_and_free_pins(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
        free_pins: &FreePinAlts,
        max_iters: usize,
        parallel: bool,
    ) -> Result<(), RouteError> {
        let owned = self.owned_graph.take();
        let fallback;
        let graph = if let Some(fg) = db.fast_router_graph() {
            fg
        } else if let Some(ref og) = owned {
            og.as_fast()
        } else {
            fallback = PreparedGraph::new(db);
            fallback.as_fast()
        };
        self.last_pin_moves.clear();
        let res = (|| {
            let (mut nets, alt_records) = collect_nets(
                db,
                arch,
                &graph,
                packed,
                pr,
                net_criticality,
                sink_criticality,
                free_pins,
            )?;
            self.state.clear();
            self.ensure_graph_meta(&graph);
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
                    if let Some(ws) = self.state.net_wires.get(&rec.net_id)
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

    fn run_serial(
        &mut self,
        graph: &FastRouterGraph<'_>,
        nets: &[NetSpec],
        pr: &mut PlacedRouted,
        max_iters: usize,
    ) -> Result<(), RouteError> {
        let mut pres_fac_fp: i64 = COST_SCALE / 2;
        let mut routed_count = 0usize;
        let mut conflict_order: Vec<&NetSpec> = nets.iter().collect();
        conflict_order.sort_by_key(|s| (s.crit, s.id));
        for iter in 0..max_iters {
            let crit_cap = full_crit_cap(iter);
            // On iter 0 route most-critical first so critical nets claim ideal
            // direct wires; on conflict-resolution iterations (`iter > 0`) reroute
            // least-critical first (preserving ascending NetId tie-breaks) so
            // non-critical nets yield contested wires and critical nets stay put.
            let order: &[&NetSpec] = if iter == 0 { &[] } else { &conflict_order };
            if iter == 0 {
                for spec in nets {
                    if self.state.needs_reroute(spec.id) {
                        self.state.reroute(
                            graph,
                            self.uphill_graph.as_ref(),
                            &self.delay_table,
                            self.class_lookahead.as_ref(),
                            spec,
                            pres_fac_fp,
                            crit_cap,
                            &mut self.scratch,
                            iter,
                        )?;
                        routed_count += 1;
                    }
                }
            } else {
                for &spec in order {
                    if self.state.needs_reroute(spec.id) {
                        self.state.reroute(
                            graph,
                            self.uphill_graph.as_ref(),
                            &self.delay_table,
                            self.class_lookahead.as_ref(),
                            spec,
                            pres_fac_fp,
                            crit_cap,
                            &mut self.scratch,
                            iter,
                        )?;
                        routed_count += 1;
                    }
                }
            }
            if self.state.update_history() == 0 {
                pr.net_pips = std::mem::take(&mut self.state.staged_pips);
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
            };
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

        for iter in 0..max_iters {
            let bb_margin = bb_margin_for_iter(iter);
            let crit_cap = full_crit_cap(iter);
            // 1. Route any unrouted / conflicted clock nets serially first.
            for &ci in &clock_indices {
                let spec = &nets[ci];
                if self.state.needs_reroute(spec.id) {
                    self.state.reroute(
                        graph,
                        None,
                        &self.delay_table,
                        self.class_lookahead.as_ref(),
                        spec,
                        pres_fac_fp,
                        crit_cap,
                        &mut self.scratch,
                        iter,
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
            let active: Vec<usize> = order
                .iter()
                .copied()
                .filter(|&i| self.state.needs_reroute(nets[i].id))
                .collect();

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
                        self.state.reroute(
                            graph,
                            self.uphill_graph.as_ref(),
                            &self.delay_table,
                            self.class_lookahead.as_ref(),
                            spec,
                            pres_fac_fp,
                            crit_cap,
                            &mut self.scratch,
                            iter,
                        )?;
                        routed_count += 1;
                    }
                    continue;
                }

                // Rip up all nets in this disjoint batch before routing against the shared snapshot.
                for &idx in &batch {
                    self.state.rip_up(nets[idx].id);
                    routed_count += 1;
                }

                let wires_snap = &self.state.wires;
                let delay_table = &self.delay_table;
                let class_lookahead = self.class_lookahead.as_ref();
                let cost = CostModel {
                    wires: wires_snap,
                    delay_table,
                    class_lookahead,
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
                            .map(|&idx| {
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
                                    bb_margin,
                                    iter == 0,
                                )
                                .ok_or(RouteError::Unroutable(spec.id, iter + 1))
                            })
                            .collect()
                    })
                } else {
                    batch
                        .iter()
                        .map(|&idx| {
                            let spec = &nets_ref[idx];
                            route_net::<ClassAwarePolicy>(
                                graph,
                                uphill_ref,
                                spec,
                                &cost,
                                &mut self.scratch,
                                bb_margin,
                                iter == 0,
                            )
                            .ok_or(RouteError::Unroutable(spec.id, iter + 1))
                        })
                        .collect()
                };

                // Commit in deterministic batch order; if a net touches any wire already
                // claimed by an earlier net in the SAME batch, replay it serially so there
                // are zero intra-batch collisions!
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
                        self.state.reroute(
                            graph,
                            self.uphill_graph.as_ref(),
                            &self.delay_table,
                            self.class_lookahead.as_ref(),
                            spec,
                            pres_fac_fp,
                            crit_cap,
                            &mut self.scratch,
                            iter,
                        )?;
                        if let Some(ws) = self.state.net_wires.get(&spec.id) {
                            for &w in ws {
                                self.batch_wire_stamp[w.0 as usize] = stamp_now;
                            }
                        }
                    } else {
                        for &w in &used {
                            self.batch_wire_stamp[w.0 as usize] = stamp_now;
                        }
                        self.state.commit_with_wires(spec.id, used, pips);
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

            let overused = self.state.update_history();
            if overused == 0 {
                pr.net_pips = std::mem::take(&mut self.state.staged_pips);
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
            };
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
    #[allow(clippy::too_many_arguments)]
    pub fn reroute_nets(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        dirty_nets: &[NetId],
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
        max_iters: usize,
    ) -> Result<(), RouteError> {
        if dirty_nets.is_empty() {
            return Ok(());
        }
        let owned = self.owned_graph.take();
        let fallback;
        let graph = if let Some(fg) = db.fast_router_graph() {
            fg
        } else if let Some(ref og) = owned {
            og.as_fast()
        } else {
            fallback = PreparedGraph::new(db);
            fallback.as_fast()
        };
        let res = (|| {
            let (mut nets, _) = collect_nets(
                db,
                arch,
                &graph,
                packed,
                pr,
                net_criticality,
                sink_criticality,
                &BTreeMap::new(),
            )?;
            nets.sort_by_key(route_order);
            let dirty_set: BTreeSet<NetId> = dirty_nets.iter().copied().collect();
            self.state.clear();
            self.ensure_graph_meta(&graph);
            self.scratch.heap_pops = 0;
            self.scratch.edges_relaxed = 0;

            // Protect high-fanout non-dirty nets (clocks, constants, global resets) from
            // being bumped during bounded incremental repair: bumping a 3,000-sink net
            // single-threaded would turn a millisecond repair into a full-chip reroute.
            const PROTECTED_FANOUT: usize = 64;
            for spec in &nets {
                if !dirty_set.contains(&spec.id)
                    && let Some(existing_pips) = pr.net_pips.get(&spec.id)
                {
                    self.state.commit(&graph, spec, existing_pips.clone());
                    if spec.sinks.len() > PROTECTED_FANOUT
                        && let Some(ws) = self.state.net_wires.get(&spec.id)
                    {
                        for &w in ws {
                            let idx = w.0 as usize;
                            if self.state.wires[idx].history_fp == 0 {
                                self.state.history_touched.push(w);
                            }
                            self.state.wires[idx].history_fp = self.state.wires[idx]
                                .history_fp
                                .saturating_add(COST_SCALE * 256);
                        }
                    }
                }
            }

            // Start with a moderate present-congestion penalty (`4x`) so `crit >= 950`
            // dirty nets can step onto low-criticality occupants' local wires while
            // still avoiding protected high-fanout nets (`256x` history). On `iter > 0`,
            // reroute conflicted nets least-critical first so non-critical occupants
            // vacate contested wires and critical nets keep their direct paths.
            let mut pres_fac_fp: i64 = COST_SCALE * 4;
            let mut routed_count = 0usize;
            let mut conflict_order: Vec<usize> = (0..nets.len()).collect();
            conflict_order.sort_by_key(|&idx| (nets[idx].crit, nets[idx].id));
            for iter in 0..max_iters {
                let crit_cap = incremental_crit_cap(iter);
                if iter == 0 {
                    for spec in &nets {
                        if self.state.needs_reroute(spec.id) {
                            self.state.reroute(
                                &graph,
                                self.uphill_graph.as_ref(),
                                &self.delay_table,
                                self.class_lookahead.as_ref(),
                                spec,
                                pres_fac_fp,
                                crit_cap,
                                &mut self.scratch,
                                iter,
                            )?;
                            routed_count += 1;
                        }
                    }
                } else {
                    for &idx in &conflict_order {
                        let spec = &nets[idx];
                        if self.state.needs_reroute(spec.id) {
                            self.state.reroute(
                                &graph,
                                self.uphill_graph.as_ref(),
                                &self.delay_table,
                                self.class_lookahead.as_ref(),
                                spec,
                                pres_fac_fp,
                                crit_cap,
                                &mut self.scratch,
                                iter,
                            )?;
                            routed_count += 1;
                        }
                    }
                }
                if self.state.update_history() == 0 {
                    pr.net_pips = std::mem::take(&mut self.state.staged_pips);
                    self.last_stats = RouteStats {
                        iterations: iter + 1,
                        heap_pops: self.scratch.heap_pops,
                        edges_relaxed: self.scratch.edges_relaxed,
                        nets_routed: routed_count,
                    };
                    return Ok(());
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
    #[allow(clippy::too_many_arguments)]
    pub fn reroute_sink_branch(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_id: NetId,
        target_sink: WireId,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
        max_iters: usize,
    ) -> Result<(), RouteError> {
        let Some(existing_pips) = pr.net_pips.get(&net_id).cloned() else {
            return Ok(());
        };
        let owned = self.owned_graph.take();
        let fallback;
        let graph = if let Some(fg) = db.fast_router_graph() {
            fg
        } else if let Some(ref og) = owned {
            og.as_fast()
        } else {
            fallback = PreparedGraph::new(db);
            fallback.as_fast()
        };
        let res = (|| {
            let (mut nets, _) = collect_nets(
                db,
                arch,
                &graph,
                packed,
                pr,
                net_criticality,
                sink_criticality,
                &BTreeMap::new(),
            )?;
            nets.sort_by_key(route_order);
            let Some(target_idx) = nets.iter().position(|s| s.id == net_id) else {
                return Ok(());
            };
            let target_spec = &nets[target_idx];
            if target_spec.is_clock || !target_spec.sinks.contains(&target_sink) {
                return Ok(());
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
                return Ok(());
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

            self.state.clear();
            self.ensure_graph_meta(&graph);
            self.scratch.heap_pops = 0;
            self.scratch.edges_relaxed = 0;

            const PROTECTED_FANOUT: usize = 64;
            for spec in &nets {
                if spec.id == net_id {
                    self.state
                        .commit_with_wires(net_id, tree_wires.clone(), kept_pips.clone());
                } else if let Some(ep) = pr.net_pips.get(&spec.id) {
                    self.state.commit(&graph, spec, ep.clone());
                    if spec.sinks.len() > PROTECTED_FANOUT
                        && let Some(ws) = self.state.net_wires.get(&spec.id)
                    {
                        for &w in ws {
                            let idx = w.0 as usize;
                            if self.state.wires[idx].history_fp == 0 {
                                self.state.history_touched.push(w);
                            }
                            self.state.wires[idx].history_fp = self.state.wires[idx]
                                .history_fp
                                .saturating_add(COST_SCALE * 256);
                        }
                    }
                }
            }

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
                pres_fac_fp,
                crit_cap,
            );
            let base_h = cost.fabric_h_per_tile.max(cost.min_h_per_tile());
            let found = astar_to_target::<ClassAwarePolicy>(
                &graph,
                target_spec,
                &cost,
                &mut self.scratch,
                &tree_wires,
                stamp,
                target_sink,
                &[],
                CRITICALITY_CAP,
                CRITICALITY_CAP,
                base_h,
                256,
                None,
                true,
                false,
                &[],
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

            if self.state.update_history() == 0 {
                pr.net_pips = std::mem::take(&mut self.state.staged_pips);
                return Ok(());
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
                        self.state.reroute(
                            &graph,
                            self.uphill_graph.as_ref(),
                            &self.delay_table,
                            self.class_lookahead.as_ref(),
                            spec,
                            pf,
                            cc,
                            &mut self.scratch,
                            iter,
                        )?;
                    }
                }
                if self.state.update_history() == 0 {
                    pr.net_pips = std::mem::take(&mut self.state.staged_pips);
                    return Ok(());
                }
                pf = pf.saturating_mul(2);
            }
            Err(RouteError::Unroutable(net_id, max_iters))
        })();
        self.owned_graph = owned;
        res
    }

    pub fn num_threads(&self) -> usize {
        self.num_threads
    }
}

/// Deterministic PathFinder router using fixed-point integer costs and a
/// deterministic A* search (distance heuristic, `(f, WireId)` tie-breaking).
/// Never mutates `pr.net_pips` until a 0-congestion route is found.
#[derive(Debug)]
pub struct PathFinderRouter {
    pub max_iters: usize,
}

impl Default for PathFinderRouter {
    fn default() -> Self {
        Self { max_iters: 32 }
    }
}

impl PathFinderRouter {
    /// Timing-driven routing: `net_criticality` maps nets to fixed-point
    /// criticality `0..=1000` (`CRITICALITY_SCALE`).
    pub fn route_with_criticality(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
    ) -> Result<(), RouteError> {
        self.route_with_sink_criticality(db, arch, packed, pr, net_criticality, &BTreeMap::new())
    }

    /// Timing-driven routing with per-sink criticality (`(cell, logical port)` -> `0..=1000`).
    pub fn route_with_sink_criticality(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        let mut ctx = RouterCtx::new(db, 1);
        ctx.route_with_sink_criticality(
            db,
            arch,
            packed,
            pr,
            net_criticality,
            sink_criticality,
            self.max_iters,
            false,
        )
    }

    /// Selectively rip up and reroute only `dirty_nets` (plus any nets that become
    /// congested with them during PathFinder negotiation).
    #[allow(clippy::too_many_arguments)]
    pub fn reroute_nets(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        dirty_nets: &[NetId],
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        let mut ctx = RouterCtx::new(db, 1);
        ctx.reroute_nets(
            db,
            arch,
            packed,
            pr,
            dirty_nets,
            net_criticality,
            sink_criticality,
            self.max_iters,
        )
    }
}

impl Router for PathFinderRouter {
    fn route(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
    ) -> Result<(), RouteError> {
        self.route_with_criticality(db, arch, packed, pr, &BTreeMap::new())
    }
}

/// Deterministic parallel PathFinder router using `rayon` with fixed-bin
/// spatial quadrant partitioning. Output is **bit-exact identical** regardless
/// of `num_threads`.
#[derive(Debug, Clone)]
pub struct ParallelPathFinderRouter {
    pub max_iters: usize,
    pub num_threads: usize,
}

impl Default for ParallelPathFinderRouter {
    fn default() -> Self {
        Self {
            max_iters: 32,
            num_threads: 4,
        }
    }
}

impl ParallelPathFinderRouter {
    pub fn route_with_criticality(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
    ) -> Result<(), RouteError> {
        self.route_with_sink_criticality(db, arch, packed, pr, net_criticality, &BTreeMap::new())
    }

    pub fn route_with_sink_criticality(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        let mut ctx = RouterCtx::new(db, self.num_threads);
        ctx.route_with_sink_criticality(
            db,
            arch,
            packed,
            pr,
            net_criticality,
            sink_criticality,
            self.max_iters,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn reroute_nets(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        dirty_nets: &[NetId],
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        let mut ctx = RouterCtx::new(db, 1);
        ctx.reroute_nets(
            db,
            arch,
            packed,
            pr,
            dirty_nets,
            net_criticality,
            sink_criticality,
            self.max_iters,
        )
    }
}

impl Router for ParallelPathFinderRouter {
    fn route(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
    ) -> Result<(), RouteError> {
        self.route_with_criticality(db, arch, packed, pr, &BTreeMap::new())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_ir::{Netlist, PortDir};
    use siloom_physdb::{BelId, ChipDb, MockArch, archcheck};

    #[test]
    fn parallel_router_is_bit_exact_across_1_and_4_threads() {
        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let mut nl = Netlist::new("par_route");
        let mut cells = Vec::new();
        for i in 0..8 {
            cells.push(nl.add_cell(format!("l{i}"), "LUT4"));
        }
        // Create 4 quadrant-local nets + 2 cross-quadrant nets.
        for i in 0..7 {
            let n = nl.add_net(format!("n{i}"));
            nl.connect(cells[i], "F", PortDir::Output, n).unwrap();
            nl.connect(cells[i + 1], "I0", PortDir::Input, n).unwrap();
        }
        let packed = PackedDesign::from_netlist(nl);

        // Place pairs in all 4 quadrants.
        let lut_at = |x: u16, y: u16, z: u16| -> BelId {
            db.bels
                .iter()
                .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == z)
                .unwrap()
                .id
        };
        let mut pr1 = PlacedRouted::default();
        let locs = [
            (1, 1, 0),
            (2, 1, 0),
            (6, 1, 0),
            (5, 2, 0),
            (1, 6, 0),
            (2, 6, 0),
            (6, 6, 0),
            (5, 5, 0),
        ];
        for (i, &(x, y, z)) in locs.iter().enumerate() {
            pr1.cell_to_bel.insert(cells[i], lut_at(x, y, z));
        }
        let mut pr4 = pr1.clone();

        ParallelPathFinderRouter {
            max_iters: 32,
            num_threads: 1,
        }
        .route(&db, &arch, &packed, &mut pr1)
        .unwrap();
        ParallelPathFinderRouter {
            max_iters: 32,
            num_threads: 4,
        }
        .route(&db, &arch, &packed, &mut pr4)
        .unwrap();

        archcheck(&db, &arch, &packed, &pr1).unwrap();
        assert_eq!(pr1.net_pips, pr4.net_pips);
    }

    #[test]
    fn parallel_router_breaks_cross_quadrant_equal_cost_symmetry() {
        use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};

        // Construct the exact counterexample: 2 nets in different quadrants (x=0 vs x=3)
        // that can each route through two equal-cost shared wires A (id=4) or B (id=5).
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "sym".into(),
                part: "SYM".into(),
                package: "V".into(),
                speed_grade: "1".into(),
                source_version: "test".into(),
                width: 4,
                height: 4,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let mut add_w = |x: u16, y: u16, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x, y },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let d0 = add_w(0, 0, "d0");
        let s0 = add_w(0, 0, "s0");
        let d1 = add_w(3, 0, "d1");
        let s1 = add_w(3, 0, "s1");
        let wa = add_w(1, 0, "A");
        let wb = add_w(2, 0, "B");

        let mut add_p = |src: WireId, dst: WireId| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(100),
                is_clock: false,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };
        // Both nets can use either A or B with identical cost.
        add_p(d0, wa);
        add_p(wa, s0);
        add_p(d0, wb);
        add_p(wb, s0);
        add_p(d1, wa);
        add_p(wa, s1);
        add_p(d1, wb);
        add_p(wb, s1);

        let mut add_bel = |x: u16, p: &str, w: WireId| -> BelId {
            let id = BelId(db.bels.len() as u32);
            let mut pins = BTreeMap::new();
            pins.insert(p.into(), w);
            db.bels.push(BelInfo {
                id,
                name: format!("B{}", id.0),
                kind: "LUT4".into(),
                coord: TileCoord { x, y: 0 },
                z: id.0 as u16,
                pins,
            });
            id
        };
        let b_d0 = add_bel(0, "F", d0);
        let b_s0 = add_bel(0, "I0", s0);
        let b_d1 = add_bel(3, "F", d1);
        let b_s1 = add_bel(3, "I0", s1);

        let mut nl = Netlist::new("sym");
        let c0 = nl.add_cell("c0", "LUT4");
        let c1 = nl.add_cell("c1", "LUT4");
        let c2 = nl.add_cell("c2", "LUT4");
        let c3 = nl.add_cell("c3", "LUT4");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        nl.connect(c0, "F", PortDir::Output, n0).unwrap();
        nl.connect(c1, "I0", PortDir::Input, n0).unwrap();
        nl.connect(c2, "F", PortDir::Output, n1).unwrap();
        nl.connect(c3, "I0", PortDir::Input, n1).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let mut pr1 = PlacedRouted::default();
        pr1.cell_to_bel.insert(c0, b_d0);
        pr1.cell_to_bel.insert(c1, b_s0);
        pr1.cell_to_bel.insert(c2, b_d1);
        pr1.cell_to_bel.insert(c3, b_s1);
        let mut pr4 = pr1.clone();

        ParallelPathFinderRouter {
            max_iters: 8,
            num_threads: 1,
        }
        .route(&db, &MockArch, &packed, &mut pr1)
        .unwrap();
        ParallelPathFinderRouter {
            max_iters: 8,
            num_threads: 4,
        }
        .route(&db, &MockArch, &packed, &mut pr4)
        .unwrap();
        archcheck(&db, &MockArch, &packed, &pr1).unwrap();
        assert_eq!(pr1.net_pips, pr4.net_pips);
    }

    /// Two nets (`n0`, `n1`) that both want the 2-PIP path through shared wire `S`;
    /// each also has a private 4-PIP detour. Returns `(db, packed, pr, n0, n1, S)`.
    fn contested_short_path() -> (ChipDb, PackedDesign, PlacedRouted, NetId, NetId, WireId) {
        use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "crit".into(),
                part: "CRIT".into(),
                package: "V".into(),
                speed_grade: "1".into(),
                source_version: "test".into(),
                width: 2,
                height: 2,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let add_w = |db: &mut ChipDb, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x: 0, y: 0 },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(100),
                is_clock: false,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };
        let add_bel = |db: &mut ChipDb, pin: &str, w: WireId| -> BelId {
            let id = BelId(db.bels.len() as u32);
            let mut pins = BTreeMap::new();
            pins.insert(pin.into(), w);
            db.bels.push(BelInfo {
                id,
                name: format!("B{}", id.0),
                kind: "LUT4".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: id.0 as u16,
                pins,
            });
            id
        };
        let short = add_w(&mut db, "S");
        let mut nl = Netlist::new("crit");
        let mut pr = PlacedRouted::default();
        let mut nets = Vec::new();
        for k in 0..2 {
            let d = add_w(&mut db, &format!("d{k}"));
            let s = add_w(&mut db, &format!("s{k}"));
            add_p(&mut db, d, short);
            add_p(&mut db, short, s);
            let mut prev = d;
            for j in 0..3 {
                let w = add_w(&mut db, &format!("long{k}_{j}"));
                add_p(&mut db, prev, w);
                prev = w;
            }
            add_p(&mut db, prev, s);
            let bd = add_bel(&mut db, "F", d);
            let bs = add_bel(&mut db, "I0", s);
            let cd = nl.add_cell(format!("drv{k}"), "LUT4");
            let cs = nl.add_cell(format!("snk{k}"), "LUT4");
            let n = nl.add_net(format!("n{k}"));
            nl.connect(cd, "F", PortDir::Output, n).unwrap();
            nl.connect(cs, "I0", PortDir::Input, n).unwrap();
            pr.cell_to_bel.insert(cd, bd);
            pr.cell_to_bel.insert(cs, bs);
            nets.push(n);
        }
        (
            db,
            PackedDesign::from_netlist(nl),
            pr,
            nets[0],
            nets[1],
            short,
        )
    }

    fn net_delay(db: &ChipDb, pr: &PlacedRouted, n: NetId) -> i64 {
        pr.net_pips[&n]
            .iter()
            .map(|&p| i64::from(db.pip_delay(p).unwrap().max.0))
            .sum()
    }

    #[test]
    fn critical_net_wins_the_short_path_over_a_low_criticality_net() {
        let (db, packed, pr0, n0, n1, short) = contested_short_path();
        let uses_short = |pr: &PlacedRouted, n: NetId| {
            pr.net_pips[&n]
                .iter()
                .any(|&p| db.pip_dst(p) == Some(short))
        };

        // Baseline (no criticality): negotiation hands `S` to n1, n0 detours.
        let mut base = pr0.clone();
        PathFinderRouter::default()
            .route(&db, &MockArch, &packed, &mut base)
            .unwrap();
        assert!(uses_short(&base, n1) && !uses_short(&base, n0));
        // An empty criticality map is exactly `Router::route`.
        let mut empty = pr0.clone();
        PathFinderRouter::default()
            .route_with_criticality(&db, &MockArch, &packed, &mut empty, &BTreeMap::new())
            .unwrap();
        assert_eq!(empty.net_pips, base.net_pips);

        // Whichever net is critical takes the shorter-delay path, for both routers.
        for (hi, lo) in [(n0, n1), (n1, n0)] {
            let crit = BTreeMap::from([(hi, CRITICALITY_SCALE), (lo, 50)]);
            let mut serial = pr0.clone();
            PathFinderRouter::default()
                .route_with_criticality(&db, &MockArch, &packed, &mut serial, &crit)
                .unwrap();
            archcheck(&db, &MockArch, &packed, &serial).unwrap();
            assert!(uses_short(&serial, hi) && !uses_short(&serial, lo));
            assert_eq!(net_delay(&db, &serial, hi), 200);
            assert_eq!(net_delay(&db, &serial, lo), 400);
            for threads in [1, 4] {
                let mut par = pr0.clone();
                ParallelPathFinderRouter {
                    max_iters: 32,
                    num_threads: threads,
                }
                .route_with_criticality(&db, &MockArch, &packed, &mut par, &crit)
                .unwrap();
                assert_eq!(par.net_pips, serial.net_pips, "threads={threads}");
            }
        }
    }

    #[test]
    fn criticality_routing_is_bit_exact_across_1_and_4_threads() {
        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let mut nl = Netlist::new("crit_par");
        let cells: Vec<_> = (0..12)
            .map(|i| nl.add_cell(format!("l{i}"), "LUT4"))
            .collect();
        let mut nets = Vec::new();
        for i in 0..11 {
            let n = nl.add_net(format!("n{i}"));
            nl.connect(cells[i], "F", PortDir::Output, n).unwrap();
            nl.connect(cells[i + 1], "I0", PortDir::Input, n).unwrap();
            // A fanout sink on every third net to build multi-sink trees.
            if i % 3 == 0 {
                nl.connect(cells[(i + 5) % 12], "I1", PortDir::Input, n)
                    .unwrap();
            }
            nets.push(n);
        }
        let packed = PackedDesign::from_netlist(nl);
        let lut_at = |x: u16, y: u16| -> BelId {
            db.bels
                .iter()
                .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == 0)
                .unwrap()
                .id
        };
        let locs = [
            (1, 1),
            (2, 1),
            (6, 1),
            (5, 2),
            (1, 6),
            (2, 6),
            (6, 6),
            (5, 5),
            (3, 3),
            (4, 4),
            (1, 4),
            (6, 3),
        ];
        let mut pr0 = PlacedRouted::default();
        for (i, &(x, y)) in locs.iter().enumerate() {
            pr0.cell_to_bel.insert(cells[i], lut_at(x, y));
        }
        // Deterministic fixed-point criticalities, including ties and out-of-range values.
        let crit: BTreeMap<NetId, u32> = nets
            .iter()
            .enumerate()
            .map(|(i, &n)| (n, [1000, 0, 750, 750, 20, 5000, 999, 1, 500, 0, 300][i]))
            .collect();

        let mut serial = pr0.clone();
        PathFinderRouter::default()
            .route_with_criticality(&db, &arch, &packed, &mut serial, &crit)
            .unwrap();
        archcheck(&db, &arch, &packed, &serial).unwrap();

        let mut results = Vec::new();
        for threads in [1, 4, 1, 4] {
            let mut pr = pr0.clone();
            ParallelPathFinderRouter {
                max_iters: 32,
                num_threads: threads,
            }
            .route_with_criticality(&db, &arch, &packed, &mut pr, &crit)
            .unwrap();
            archcheck(&db, &arch, &packed, &pr).unwrap();
            results.push(pr.net_pips);
        }
        assert!(results.windows(2).all(|w| w[0] == w[1]));
        assert_eq!(results[0].len(), nets.len());

        // Per-sink criticality: also bit-exact across thread counts and serial.
        let mut sink_crit: BTreeMap<SinkCritKey, u32> = BTreeMap::new();
        for (i, net) in packed.netlist.nets.iter().enumerate() {
            for (j, u) in net.users.iter().enumerate() {
                let port = packed.netlist.interner.resolve(u.port).to_owned();
                sink_crit.insert((u.cell, port), [0, 1000, 400, 999, 50][(i + 3 * j) % 5]);
            }
        }
        let mut serial = pr0.clone();
        PathFinderRouter::default()
            .route_with_sink_criticality(&db, &arch, &packed, &mut serial, &crit, &sink_crit)
            .unwrap();
        archcheck(&db, &arch, &packed, &serial).unwrap();
        let mut results = Vec::new();
        for threads in [1, 4, 1, 4] {
            let mut pr = pr0.clone();
            ParallelPathFinderRouter {
                max_iters: 32,
                num_threads: threads,
            }
            .route_with_sink_criticality(&db, &arch, &packed, &mut pr, &BTreeMap::new(), &sink_crit)
            .unwrap();
            archcheck(&db, &arch, &packed, &pr).unwrap();
            results.push(pr.net_pips);
        }
        assert!(results.windows(2).all(|w| w[0] == w[1]));
        assert_eq!(results[0].len(), nets.len());
    }

    /// Net `n` drives `far` (only reachable via a 4-PIP meandering branch
    /// `d→b0→b1→b2→b3→far`) and `s2`, reachable either by 1 PIP from the branch
    /// end `b3` or by 2 PIPs from the driver (`d→x→s2`).
    /// Returns `(db, packed, pr, far_cell, s2_cell, b3, x)`.
    fn meandering_branch() -> (
        ChipDb,
        PackedDesign,
        PlacedRouted,
        CellId,
        CellId,
        WireId,
        WireId,
    ) {
        use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "tree".into(),
                part: "TREE".into(),
                package: "V".into(),
                speed_grade: "1".into(),
                source_version: "test".into(),
                width: 2,
                height: 2,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let add_w = |db: &mut ChipDb, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x: 0, y: 0 },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(100),
                is_clock: false,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };
        let add_bel = |db: &mut ChipDb, pin: &str, w: WireId| -> BelId {
            let id = BelId(db.bels.len() as u32);
            let mut pins = BTreeMap::new();
            pins.insert(pin.into(), w);
            db.bels.push(BelInfo {
                id,
                name: format!("B{}", id.0),
                kind: "LUT4".into(),
                coord: TileCoord { x: 0, y: 0 },
                z: id.0 as u16,
                pins,
            });
            id
        };
        let d = add_w(&mut db, "d");
        let mut prev = d;
        for j in 0..4 {
            let w = add_w(&mut db, &format!("b{j}"));
            add_p(&mut db, prev, w);
            prev = w;
        }
        let b3 = prev;
        let far = add_w(&mut db, "far");
        let s2 = add_w(&mut db, "s2");
        let x = add_w(&mut db, "x");
        add_p(&mut db, b3, far);
        add_p(&mut db, b3, s2);
        add_p(&mut db, d, x);
        add_p(&mut db, x, s2);

        let mut nl = Netlist::new("tree");
        let cd = nl.add_cell("drv", "LUT4");
        let cf = nl.add_cell("far", "LUT4");
        let cs = nl.add_cell("s2", "LUT4");
        let n = nl.add_net("n");
        nl.connect(cd, "F", PortDir::Output, n).unwrap();
        nl.connect(cf, "I0", PortDir::Input, n).unwrap();
        nl.connect(cs, "I0", PortDir::Input, n).unwrap();
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(cd, add_bel(&mut db, "F", d));
        pr.cell_to_bel.insert(cf, add_bel(&mut db, "I0", far));
        pr.cell_to_bel.insert(cs, add_bel(&mut db, "I0", s2));
        (db, PackedDesign::from_netlist(nl), pr, cf, cs, b3, x)
    }

    #[test]
    fn critical_sink_branches_near_driver_instead_of_tapping_far_branch() {
        let (db, packed, pr0, cf, cs, b3, x) = meandering_branch();
        let net = packed.netlist.nets[0].id;
        let s2_src = |pr: &PlacedRouted| -> WireId {
            let s2 = db.bels[pr.cell_to_bel[&cs].0 as usize].pins["I0"];
            pr.net_pips[&net]
                .iter()
                .find(|&&p| db.pip_dst(p) == Some(s2))
                .and_then(|&p| db.pip_src(p))
                .unwrap()
        };
        let route = |sink_crit: &BTreeMap<SinkCritKey, u32>, threads: usize| {
            let mut serial = pr0.clone();
            PathFinderRouter::default()
                .route_with_sink_criticality(
                    &db,
                    &MockArch,
                    &packed,
                    &mut serial,
                    &BTreeMap::new(),
                    sink_crit,
                )
                .unwrap();
            archcheck(&db, &MockArch, &packed, &serial).unwrap();
            let mut par = pr0.clone();
            ParallelPathFinderRouter {
                max_iters: 32,
                num_threads: threads,
            }
            .route_with_sink_criticality(
                &db,
                &MockArch,
                &packed,
                &mut par,
                &BTreeMap::new(),
                sink_crit,
            )
            .unwrap();
            assert_eq!(par.net_pips, serial.net_pips, "threads={threads}");
            serial
        };

        // Plain routing (and a 0-criticality s2) reuses the far branch end `b3`.
        let mut plain = pr0.clone();
        PathFinderRouter::default()
            .route(&db, &MockArch, &packed, &mut plain)
            .unwrap();
        assert_eq!(s2_src(&plain), b3);
        for threads in [1, 4] {
            let slack_rich = BTreeMap::from([((cf, "I0".into()), 1000), ((cs, "I0".into()), 0)]);
            let pr = route(&slack_rich, threads);
            assert_eq!(s2_src(&pr), b3);
            assert_eq!(pr.net_pips[&net].len(), 6);

            // A fully critical s2 (tied with `far`, so routed second) branches at the driver.
            let critical = BTreeMap::from([((cf, "I0".into()), 1000), ((cs, "I0".into()), 1000)]);
            let pr = route(&critical, threads);
            assert_eq!(s2_src(&pr), x);
            assert_eq!(pr.net_pips[&net].len(), 7);

            // A more critical s2 routes first and also takes the direct path.
            let first = BTreeMap::from([((cf, "I0".into()), 10), ((cs, "I0".into()), 900)]);
            assert_eq!(s2_src(&route(&first, threads)), x);
        }
    }

    #[test]
    fn reroute_nets_updates_only_dirty_nets_and_stays_legal() {
        let db = ChipDb::mock_grid(6, 6);
        let arch = MockArch;
        let mut nl = Netlist::new("partial_reroute");
        let l0 = nl.add_cell("l0", "LUT4");
        let l1 = nl.add_cell("l1", "LUT4");
        let l2 = nl.add_cell("l2", "LUT4");
        let l3 = nl.add_cell("l3", "LUT4");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        let n2 = nl.add_net("n2");
        nl.connect(l0, "F", PortDir::Output, n0).unwrap();
        nl.connect(l1, "I0", PortDir::Input, n0).unwrap();
        nl.connect(l1, "F", PortDir::Output, n1).unwrap();
        nl.connect(l2, "I0", PortDir::Input, n1).unwrap();
        nl.connect(l2, "F", PortDir::Output, n2).unwrap();
        nl.connect(l3, "I0", PortDir::Input, n2).unwrap();

        let mut packed = PackedDesign::from_netlist(nl);
        let lut_at = |x: u16, y: u16, z: u16| -> BelId {
            db.bels
                .iter()
                .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == z)
                .unwrap()
                .id
        };
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(l0, lut_at(0, 0, 0));
        pr.cell_to_bel.insert(l1, lut_at(2, 0, 0));
        pr.cell_to_bel.insert(l2, lut_at(4, 0, 0));
        pr.cell_to_bel.insert(l3, lut_at(5, 2, 0));

        let router = PathFinderRouter::default();
        router.route(&db, &arch, &packed, &mut pr).unwrap();
        archcheck(&db, &arch, &packed, &pr).unwrap();

        let saved_n0 = pr.net_pips[&n0].clone();
        let saved_n1 = pr.net_pips[&n1].clone();

        // Retarget `n2`'s sink on `l3` from `I0` to `I3`.
        let i3_sym = packed.netlist.interner.intern("I3");
        packed.netlist.cells[l3.0 as usize].ports[0].port = i3_sym;
        packed.netlist.nets[n2.0 as usize].users[0].port = i3_sym;

        router
            .reroute_nets(
                &db,
                &arch,
                &packed,
                &mut pr,
                &[n2],
                &BTreeMap::new(),
                &BTreeMap::new(),
            )
            .unwrap();
        archcheck(&db, &arch, &packed, &pr).unwrap();

        // Untouched nets keep their exact PIPs; `n2` now reaches `I3`.
        assert_eq!(pr.net_pips[&n0], saved_n0);
        assert_eq!(pr.net_pips[&n1], saved_n1);
        let i3_wire = db.bel_pin_wire(pr.cell_to_bel[&l3], "I3").unwrap();
        assert!(
            pr.net_pips[&n2]
                .iter()
                .any(|&pid| db.pip_dst(pid) == Some(i3_wire))
        );
    }

    #[test]
    fn high_fanout_wave_is_legal_and_bit_exact_across_1_and_4_threads() {
        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let mut nl = Netlist::new("high_fanout");
        let drv = nl.add_cell("drv", "LUT4");
        let net = nl.add_net("fanout");
        nl.connect(drv, "F", PortDir::Output, net).unwrap();

        let lut_at = |x: u16, y: u16, z: u16| -> BelId {
            db.bels
                .iter()
                .find(|b| b.kind == "LUT4" && b.coord.x == x && b.coord.y == y && b.z == z)
                .unwrap()
                .id
        };
        let mut pr0 = PlacedRouted::default();
        pr0.cell_to_bel.insert(drv, lut_at(0, 0, 0));

        // 24 sinks spread across all 4 quadrants.
        let mut idx = 0usize;
        for y in (1..8).step_by(2) {
            for x in (1..8).step_by(2) {
                for z in 0..2u16 {
                    if idx >= 24 {
                        break;
                    }
                    let c = nl.add_cell(format!("s{idx}"), "LUT4");
                    nl.connect(c, "I0", PortDir::Input, net).unwrap();
                    pr0.cell_to_bel.insert(c, lut_at(x, y, z));
                    idx += 1;
                }
            }
        }
        let packed = PackedDesign::from_netlist(nl);

        let mut serial = pr0.clone();
        PathFinderRouter::default()
            .route(&db, &arch, &packed, &mut serial)
            .unwrap();
        archcheck(&db, &arch, &packed, &serial).unwrap();

        let mut pr1 = pr0.clone();
        ParallelPathFinderRouter {
            max_iters: 32,
            num_threads: 1,
        }
        .route(&db, &arch, &packed, &mut pr1)
        .unwrap();
        let mut pr4 = pr0.clone();
        ParallelPathFinderRouter {
            max_iters: 32,
            num_threads: 4,
        }
        .route(&db, &arch, &packed, &mut pr4)
        .unwrap();
        archcheck(&db, &arch, &packed, &pr1).unwrap();
        assert_eq!(pr1.net_pips, pr4.net_pips);
        assert_eq!(pr1.net_pips, serial.net_pips);

        // Verify prepared graph heuristic is positive and deterministic.
        assert!(db.num_pips() > 1024);
        let g1 = PreparedGraph::new(&db);
        let g2 = PreparedGraph::new(&db);
        assert!(g1.fabric_h_per_tile > 0);
        assert_eq!(g1.fabric_h_per_tile, g2.fabric_h_per_tile);
        assert_eq!(g1.global_h_per_tile, g2.global_h_per_tile);
    }

    #[test]
    fn high_fanout_fallback_reaches_omitted_tree_tap() {
        use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, TileCoord, WireInfo};

        // Build a chain of 70 wires (exceeding `MAX_ZERO_CRIT_SEEDS * 2 = 64`) where
        // the final sink is only reachable from a single far tap (`w_tap` at x=50)
        // while 65 closer tree wires sit near the sink at x=0..1.
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "tap".into(),
                part: "TAP".into(),
                package: "V".into(),
                speed_grade: "1".into(),
                source_version: "test".into(),
                width: 60,
                height: 2,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x, y: 0 },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(100),
                is_clock: false,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };
        let drv = add_w(&mut db, 0, "drv");
        let far_tap = add_w(&mut db, 50, "far_tap");
        add_p(&mut db, drv, far_tap);
        let mut prev = drv;
        let mut sink_wires = vec![far_tap];
        for i in 0..66 {
            let w = add_w(&mut db, 1, &format!("near_{i}"));
            add_p(&mut db, prev, w);
            prev = w;
            sink_wires.push(w);
        }
        // Final sink at x=0 is ONLY reachable via `far_tap` (distance 50), so the
        // 32-nearest-seed subset omits `far_tap` and must fall back to seeding all tree wires.
        let orphan_sink = add_w(&mut db, 0, "orphan");
        add_p(&mut db, far_tap, orphan_sink);
        sink_wires.push(orphan_sink);

        let mut nl = Netlist::new("omitted_tap");
        let net = nl.add_net("n");
        let mut pr = PlacedRouted::default();
        let add_bel = |db: &mut ChipDb, pin: &str, w: WireId| -> BelId {
            let id = BelId(db.bels.len() as u32);
            let mut pins = BTreeMap::new();
            pins.insert(pin.into(), w);
            db.bels.push(BelInfo {
                id,
                name: format!("B{}", id.0),
                kind: "LUT4".into(),
                coord: db.wires[w.0 as usize].coord,
                z: id.0 as u16,
                pins,
            });
            id
        };
        let c_drv = nl.add_cell("drv", "LUT4");
        nl.connect(c_drv, "F", PortDir::Output, net).unwrap();
        pr.cell_to_bel.insert(c_drv, add_bel(&mut db, "F", drv));
        for (i, &sw) in sink_wires.iter().enumerate() {
            let c = nl.add_cell(format!("s{i}"), "LUT4");
            nl.connect(c, "I0", PortDir::Input, net).unwrap();
            pr.cell_to_bel.insert(c, add_bel(&mut db, "I0", sw));
        }
        let packed = PackedDesign::from_netlist(nl);
        PathFinderRouter::default()
            .route(&db, &MockArch, &packed, &mut pr)
            .unwrap();
        archcheck(&db, &MockArch, &packed, &pr).unwrap();
    }

    #[test]
    fn two_clocks_sharing_low_delay_bottleneck_resolve_via_fabric_detour() {
        use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, WireInfo};
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "mock".into(),
                part: "mock".into(),
                package: "mock".into(),
                speed_grade: "0".into(),
                source_version: "test".into(),
                width: 4,
                height: 2,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x, y: 0 },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let add_p = |db: &mut ChipDb, src: WireId, dst: WireId, delay_ps: i32, is_clock: bool| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(delay_ps),
                is_clock,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };
        let add_bel = |db: &mut ChipDb, kind: &str, pin: &str, w: WireId| -> BelId {
            let id = BelId(db.bels.len() as u32);
            let mut pins = BTreeMap::new();
            pins.insert(pin.into(), w);
            db.bels.push(BelInfo {
                id,
                name: format!("B{}", id.0),
                kind: kind.into(),
                coord: db.wires[w.0 as usize].coord,
                z: id.0 as u16,
                pins,
            });
            id
        };

        let d0 = add_w(&mut db, 0, "clk0_drv");
        let d1 = add_w(&mut db, 0, "clk1_drv");
        let shared_gclk = add_w(&mut db, 1, "shared_gclk");
        let fabric_detour = add_w(&mut db, 1, "fabric_detour");
        let s0 = add_w(&mut db, 2, "clk0_sink");
        let s1 = add_w(&mut db, 2, "clk1_sink");
        // Both clocks share an architecture-tagged global bottleneck (even at 250 ps),
        // while clk1 also has a cheaper 10 ps non-clock fabric detour that must only
        // be used on conflict fallback (iter > 0), not during the clock-only pass.
        add_p(&mut db, d0, shared_gclk, 250, true);
        add_p(&mut db, d1, shared_gclk, 250, true);
        add_p(&mut db, shared_gclk, s0, 250, true);
        add_p(&mut db, shared_gclk, s1, 250, true);
        add_p(&mut db, d1, fabric_detour, 10, false);
        add_p(&mut db, fabric_detour, s1, 10, false);

        let mut nl = Netlist::new("two_clks");
        let c0 = nl.add_net("clk0");
        let c1 = nl.add_net("clk1");
        nl.nets[c0.0 as usize].is_clock = true;
        nl.nets[c1.0 as usize].is_clock = true;
        let b0 = nl.add_cell("b0", "IOB");
        let b1 = nl.add_cell("b1", "IOB");
        let f0 = nl.add_cell("f0", "DFF");
        let f1 = nl.add_cell("f1", "DFF");
        nl.connect(b0, "O", PortDir::Output, c0).unwrap();
        nl.connect(b1, "O", PortDir::Output, c1).unwrap();
        nl.connect(f0, "CLK", PortDir::Input, c0).unwrap();
        nl.connect(f1, "CLK", PortDir::Input, c1).unwrap();

        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(b0, add_bel(&mut db, "IOB", "O", d0));
        pr.cell_to_bel.insert(b1, add_bel(&mut db, "IOB", "O", d1));
        pr.cell_to_bel
            .insert(f0, add_bel(&mut db, "DFF", "CLK", s0));
        pr.cell_to_bel
            .insert(f1, add_bel(&mut db, "DFF", "CLK", s1));
        let packed = PackedDesign::from_netlist(nl);

        PathFinderRouter::default()
            .route(&db, &MockArch, &packed, &mut pr)
            .unwrap();
        archcheck(&db, &MockArch, &packed, &pr).unwrap();
    }

    #[test]
    fn multi_target_free_pin_astar_avoids_detour_and_reports_move() {
        use siloom_physdb::{BelInfo, DelayPair, DeviceMeta, PipInfo, WireInfo};
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "mock".into(),
                part: "mock".into(),
                package: "mock".into(),
                speed_grade: "0".into(),
                source_version: "test".into(),
                width: 3,
                height: 1,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x, y: 0 },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let add_p = |db: &mut ChipDb, src: WireId, dst: WireId, delay_ps: i32| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(delay_ps),
                is_clock: false,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };

        let drv = add_w(&mut db, 0, "drv");
        let mid_slow = add_w(&mut db, 1, "mid_slow");
        let mid_fast = add_w(&mut db, 1, "mid_fast");
        let i3 = add_w(&mut db, 2, "i3");
        let i2 = add_w(&mut db, 2, "i2");
        // Nominal I3 path takes 1,000 ps; free alt I2 path takes 200 ps (+90 ps cell diff = 290 ps).
        add_p(&mut db, drv, mid_slow, 500);
        add_p(&mut db, mid_slow, i3, 500);
        add_p(&mut db, drv, mid_fast, 100);
        add_p(&mut db, mid_fast, i2, 100);

        let drv_bel = BelId(0);
        db.bels.push(BelInfo {
            id: drv_bel,
            name: "DRV".into(),
            kind: "LUT4".into(),
            coord: TileCoord { x: 0, y: 0 },
            z: 0,
            pins: BTreeMap::from([("F".into(), drv)]),
        });
        let sink_bel = BelId(1);
        db.bels.push(BelInfo {
            id: sink_bel,
            name: "SINK".into(),
            kind: "LUT4".into(),
            coord: TileCoord { x: 2, y: 0 },
            z: 0,
            pins: BTreeMap::from([("I3".into(), i3), ("I2".into(), i2)]),
        });

        let mut nl = Netlist::new("free_pin_test");
        let net = nl.add_net("n");
        let c_drv = nl.add_cell("drv", "LUT4");
        let c_sink = nl.add_cell("sink", "LUT4");
        nl.connect(c_drv, "F", PortDir::Output, net).unwrap();
        nl.connect(c_sink, "I3", PortDir::Input, net).unwrap();

        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(c_drv, drv_bel);
        pr.cell_to_bel.insert(c_sink, sink_bel);
        let packed = PackedDesign::from_netlist(nl);

        let mut free_pins = FreePinAlts::new();
        free_pins.insert(
            (c_sink, "I3".into()),
            vec![("I3".into(), i3, 0), ("I2".into(), i2, 90)],
        );

        let mut ctx = RouterCtx::new(&db, 1);
        ctx.route_with_sink_criticality_and_free_pins(
            &db,
            &MockArch,
            &packed,
            &mut pr,
            &BTreeMap::from([(net, 1000)]),
            &BTreeMap::new(),
            &free_pins,
            8,
            false,
        )
        .unwrap();
        let moves = ctx.take_pin_moves();
        assert_eq!(
            moves.get(&(c_sink, "I3".into())).map(String::as_str),
            Some("I2")
        );
        assert!(pr.net_pips[&net].iter().any(|&p| db.pip_dst(p) == Some(i2)));
    }

    #[test]
    fn min_heap4_orders_deterministically_by_f_then_wire() {
        let mut h = MinHeap4::new();
        let inputs = [
            (50, WireId(3)),
            (10, WireId(7)),
            (10, WireId(2)),
            (30, WireId(1)),
            (10, WireId(5)),
            (5, WireId(9)),
            (20, WireId(4)),
            (50, WireId(0)),
            (15, WireId(6)),
        ];
        for (f, wire) in inputs {
            h.push(HeapEntry { f, g: f, wire });
        }
        let mut popped = Vec::new();
        while let Some(e) = h.pop() {
            popped.push((e.f, e.wire.0));
        }
        let mut expected: Vec<(i64, u32)> = inputs.iter().map(|&(f, w)| (f, w.0)).collect();
        expected.sort_unstable();
        assert_eq!(popped, expected);
    }

    #[test]
    fn dead_end_tile_local_flags_prune_trapped_wires_only() {
        use siloom_physdb::{DelayPair, DeviceMeta, PipInfo, WireInfo};
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "test".into(),
                part: "t".into(),
                package: String::new(),
                speed_grade: String::new(),
                source_version: String::new(),
                width: 3,
                height: 1,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };
        let add_w = |db: &mut ChipDb, x: u16, name: &str| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name: name.into(),
                coord: TileCoord { x, y: 0 },
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };
        let add_p = |db: &mut ChipDb, src: WireId, dst: WireId| {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair::uniform(100),
                is_clock: false,
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
        };
        // Tile 0: drv -> local_bridge -> exit_w -> Tile 1: sink_pin
        // Tile 0 also has trapped_a -> trapped_b (never exits tile 0).
        let drv = add_w(&mut db, 0, "drv");
        let local_bridge = add_w(&mut db, 0, "local_bridge");
        let exit_w = add_w(&mut db, 0, "exit_w");
        let trapped_a = add_w(&mut db, 0, "trapped_a");
        let trapped_b = add_w(&mut db, 0, "trapped_b");
        let sink_pin = add_w(&mut db, 1, "sink_pin");
        add_p(&mut db, drv, local_bridge);
        add_p(&mut db, local_bridge, exit_w);
        add_p(&mut db, exit_w, sink_pin);
        add_p(&mut db, drv, trapped_a);
        add_p(&mut db, trapped_a, trapped_b);

        let pg = PreparedGraph::new(&db);
        let fg = pg.as_fast();
        let up = UphillGraph::build(&fg);
        let mut st = RouteState::new(db.wires.len(), FABRIC_PIP_MAX_SPAN);
        st.init_static_meta(&fg, &up);

        // `local_bridge` reaches `exit_w` intra-tile, so it CAN exit tile 0.
        assert_ne!(
            st.wires[local_bridge.0 as usize].flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN,
            0
        );
        // `trapped_a` and `trapped_b` cannot exit tile 0 -> pruned when targeting tile 1.
        assert_eq!(
            st.wires[trapped_a.0 as usize].flags & WIRE_FLAG_CAN_EXIT_TILE_DOWN,
            0
        );
        assert!(ClassAwarePolicy::prune_downhill(
            st.wires[trapped_a.0 as usize].flags,
            st.wires[trapped_a.0 as usize].coord,
            1,
            0,
            false,
            true,
        ));
        // Never pruned when targeting tile 0 itself or when `v == target`.
        assert!(!ClassAwarePolicy::prune_downhill(
            st.wires[trapped_a.0 as usize].flags,
            st.wires[trapped_a.0 as usize].coord,
            0,
            0,
            false,
            true,
        ));
        assert!(!ClassAwarePolicy::prune_downhill(
            st.wires[sink_pin.0 as usize].flags,
            st.wires[sink_pin.0 as usize].coord,
            1,
            0,
            true,
            true,
        ));
    }

    #[test]
    fn deterministic_fuzz_random_netlists_route_legal_and_1t_4t_bit_exact() {
        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let lut_bels: Vec<BelId> = db
            .bels
            .iter()
            .filter(|b| b.kind == "LUT4")
            .map(|b| b.id)
            .collect();
        let mut rng: u64 = 0xfeed_face_cafe_beef;
        let next_u64 = |s: &mut u64| -> u64 {
            *s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            *s
        };

        for seed in 0..12u32 {
            let mut nl = Netlist::new(format!("route_fuzz_{seed}"));
            let n_cells = 10 + (next_u64(&mut rng) as usize % 12);
            let mut bels = lut_bels.clone();
            // Deterministic Fisher-Yates shuffle for BEL assignment.
            for i in (1..bels.len()).rev() {
                let j = (next_u64(&mut rng) as usize) % (i + 1);
                bels.swap(i, j);
            }

            let mut pr_base = PlacedRouted::default();
            let mut nets = Vec::new();
            for (i, &bel) in bels.iter().enumerate().take(n_cells) {
                let c = nl.add_cell(format!("c_{i}"), "LUT4");
                pr_base.cell_to_bel.insert(c, bel);
                let o = nl.add_net(format!("n_{i}"));
                nl.connect(c, "F", PortDir::Output, o).unwrap();
                if !nets.is_empty() {
                    let arity = 1 + (next_u64(&mut rng) as usize % 3);
                    let mut used = Vec::new();
                    for p in 0..arity {
                        let pick = nets[next_u64(&mut rng) as usize % nets.len()];
                        if !used.contains(&pick) {
                            used.push(pick);
                            nl.connect(c, &format!("I{p}"), PortDir::Input, pick)
                                .unwrap();
                        }
                    }
                }
                nets.push(o);
            }

            let packed = PackedDesign::from_netlist(nl);
            let mut pr_1t = pr_base.clone();
            let mut pr_4t = pr_base;
            RouterCtx::new(&db, 1)
                .route_with_sink_criticality(
                    &db,
                    &arch,
                    &packed,
                    &mut pr_1t,
                    &Default::default(),
                    &Default::default(),
                    64,
                    true,
                )
                .expect("1T route must succeed");
            RouterCtx::new(&db, 4)
                .route_with_sink_criticality(
                    &db,
                    &arch,
                    &packed,
                    &mut pr_4t,
                    &Default::default(),
                    &Default::default(),
                    64,
                    true,
                )
                .expect("4T route must succeed");

            archcheck(&db, &arch, &packed, &pr_1t).expect("1T route must pass archcheck");
            assert_eq!(
                pr_1t.net_pips, pr_4t.net_pips,
                "1T vs 4T routing diverged on fuzz seed {seed}"
            );
        }
    }
}
