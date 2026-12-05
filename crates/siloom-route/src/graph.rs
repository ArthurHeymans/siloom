//! Flat CSR routing graph, uphill transpose, per-wire state, and wire-class lookahead.

use crate::heap::{HeapEntry, MinHeap4};
use crate::{COST_SCALE, FABRIC_PIP_MAX_SPAN};
use siloom_physdb::{
    DelayTable, DeviceView, FAST_EDGE_CLOCK, FastEdge, FastRouterGraph, PipId, TileCoord, WireId,
};

/// Flat CSR routing graph extracted once from a [`DeviceView`] when the device
/// does not already expose a zero-copy [`FastRouterGraph`].
pub struct PreparedGraph {
    pub(crate) width: u16,
    pub(crate) height: u16,
    pub(crate) wire_coords: Vec<TileCoord>,
    pub(crate) downhill_offsets: Vec<u32>,
    pub(crate) downhill_edges: Vec<FastEdge>,
    pub(crate) pip_src: Vec<WireId>,
    pub(crate) pip_dst: Vec<WireId>,
    pub(crate) pip_delay_max: Vec<i32>,
    pub(crate) fabric_h_per_tile: i64,
    pub(crate) global_h_per_tile: i64,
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
    pub(crate) fn as_fast(&self) -> FastRouterGraph<'_> {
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
pub(crate) fn graph_downhill<'a>(graph: &FastRouterGraph<'a>, w: WireId) -> &'a [FastEdge] {
    let idx = w.0 as usize;
    let start = graph.downhill_offsets[idx] as usize;
    let end = graph.downhill_offsets[idx + 1] as usize;
    &graph.downhill_edges[start..end]
}

/// Flat uphill CSR built once from [`FastRouterGraph`] for fast backward A*
/// (`target -> drv`) on single-sink fabric nets where sink pin-access fan-in
/// is much smaller than driver fan-out.
pub(crate) struct UphillGraph {
    offsets: Vec<u32>,
    /// Each `FastEdge` stores `dst = pip_src` (the uphill predecessor wire).
    edges: Vec<FastEdge>,
}

impl UphillGraph {
    pub(crate) fn build(graph: &FastRouterGraph<'_>) -> Self {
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
    pub(crate) fn uphill(&self, v: WireId) -> &[FastEdge] {
        let idx = v.0 as usize;
        let s = self.offsets[idx] as usize;
        let e = self.offsets[idx + 1] as usize;
        &self.edges[s..e]
    }
}

/// Per-wire static topology flags packed into [`WireState::flags`].
pub(crate) const WIRE_FLAG_HAS_DOWNHILL: u8 = 1 << 0;
pub(crate) const WIRE_FLAG_CAN_EXIT_TILE_DOWN: u8 = 1 << 1;
pub(crate) const WIRE_FLAG_HAS_UPHILL: u8 = 1 << 2;
pub(crate) const WIRE_FLAG_CAN_ENTER_TILE_UP: u8 = 1 << 3;

/// Number of topology-derived wire classes (`4 span buckets × 16 direction masks`).
pub(crate) const NUM_WIRE_CLASSES: usize = 64;
/// Signed `(dx, dy)` lookahead radius per wire class (`-8..=8`).
const CLASS_LOOKAHEAD_RAD: i32 = 8;
const CLASS_LOOKAHEAD_DIM: usize = (CLASS_LOOKAHEAD_RAD as usize) * 2 + 1;

/// Colocated per-wire state (16 bytes = 4 entries per 64-byte cache line):
/// combines dynamic PathFinder congestion (`history_fp`, `present_use`) with
/// static routing geometry (`coord`, `wire_class`, `flags`) so every relaxed
/// edge needs only 1 shared read-only cache-line fetch.
#[derive(Clone, Copy)]
#[repr(C)]
pub(crate) struct WireState {
    pub(crate) history_fp: i64,
    pub(crate) coord: TileCoord,
    pub(crate) present_use: u16,
    pub(crate) wire_class: u8,
    pub(crate) flags: u8,
}

impl WireState {
    pub(crate) const EMPTY: Self = Self {
        history_fp: 0,
        coord: TileCoord { x: 0, y: 0 },
        present_use: 0,
        wire_class: 0,
        flags: 0,
    };
}

/// Direction- and span-class-aware A* delay lookahead (`lookahead[class][dy][dx]`),
/// precomputed once per device from interior representative wires of each class.
pub(crate) struct ClassLookahead {
    /// Flat `[NUM_WIRE_CLASSES * CLASS_LOOKAHEAD_DIM * CLASS_LOOKAHEAD_DIM]` table
    /// storing minimum downhill delay (ps) from a wire of `class` to relative offset
    /// `(dx, dy)` in `[-RAD..=RAD]`. `i32::MAX` means unreachable/unpopulated.
    table: Vec<i32>,
}

impl ClassLookahead {
    pub(crate) fn build(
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
    pub(crate) fn lookahead_delay_ps(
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
