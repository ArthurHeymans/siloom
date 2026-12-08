//! Approximate, translation-invariant tile-class lookahead heuristic.
//!
//! On periodic FPGA fabrics, a wire's tile-local role hint
//! ([`siloom_physdb::DeviceView::wire_tile_classes`]) approximates its
//! uncongested delay to a sink pin of class `b` as a function of `(a, b, dx, dy)`.
//! For each sink class used by a design, a backward Dijkstra from a
//! representative target pin near the die centre fills a dense `[y][x][a]`
//! delay field; lookups translate queries into that pin's coordinate frame.
//!
//! This is an ordering heuristic, not a strict lower bound: die-edge effects,
//! heterogeneous columns (BRAM/DSP), and skipped long/clock edges can cause
//! small overestimates relative to an unrestricted forward search.

use crate::graph::{UphillGraph, WIRE_FLAG_HAS_DOWNHILL, WireState};
use crate::heap::{HeapEntry, MinHeap4};
use siloom_physdb::{FastRouterGraph, TileCoord, WireId};
use std::collections::BTreeMap;

const NO_CLASS: u16 = u16::MAX;
const NO_SLOT: u32 = u32::MAX;
const UNREACHED: u16 = u16::MAX;
/// Aggregate memory budget for all delay fields in one [`TileLookahead`].
const MAX_TABLE_BYTES: usize = 1024 * 1024 * 1024;

/// One resolved search target: table slot, translation into the slot's
/// representative frame, and extra cost for choosing this pin.
#[derive(Clone, Copy, Default)]
pub(crate) struct LaTarget {
    slot: u32,
    ox: i32,
    oy: i32,
    extra: i64,
}

/// Maximum free-pin alternatives resolved per search.
pub(crate) const MAX_LA_TARGETS: usize = 8;

pub(crate) struct TileLookahead {
    width: i32,
    height: i32,
    num_tiles: usize,
    /// Number of dense fabric wire classes (`A`).
    num_dense: usize,
    /// Per-wire dense fabric class, or [`NO_CLASS`].
    cls: Vec<u16>,
    /// Per-wire remapped class ID (`0..num_classes`).
    remapped: Vec<u32>,
    /// Remapped class ID -> table slot (or [`NO_SLOT`]).
    slot_of_class: Vec<u32>,
    /// Representative pin coordinate per slot.
    reps: Vec<(i32, i32)>,
    /// Per slot: `[(y * width + x) * A + a]` delay in ps.
    tables: Vec<Vec<u16>>,
    total_bytes: usize,
}

/// Backward Dijkstra from `rep` over non-clock edges within `max_fabric_span`,
/// recording the minimum delay (ps) to reach `rep` from each `(x, y, dense_cls)`.
fn compute_field(
    uphill: &UphillGraph,
    wires: &[WireState],
    cls: &[u16],
    rep: WireId,
    dims: (usize, usize, usize),
    max_fabric_span: i64,
) -> Vec<u16> {
    let (width, num_tiles, num_dense) = dims;
    let mut table = vec![UNREACHED; num_tiles * num_dense];
    let mut dist = vec![i32::MAX; wires.len()];
    let mut heap = MinHeap4::new();
    dist[rep.0 as usize] = 0;
    heap.push(HeapEntry {
        f: 0,
        g: 0,
        wire: rep,
    });
    while let Some(HeapEntry { g, wire: v, .. }) = heap.pop() {
        let d = g as i32;
        if d > dist[v.0 as usize] {
            continue;
        }
        let v_ws = wires[v.0 as usize];
        let a = cls[v.0 as usize];
        if a != NO_CLASS {
            let idx = (usize::from(v_ws.coord.y) * width + usize::from(v_ws.coord.x)) * num_dense
                + usize::from(a);
            let e = d.clamp(0, i32::from(UNREACHED) - 1) as u16;
            if e < table[idx] {
                table[idx] = e;
            }
        }
        for &edge in uphill.uphill(v) {
            if edge.is_clock() {
                continue;
            }
            let u = edge.dst;
            let uc = wires[u.0 as usize].coord;
            let span = i64::from(
                (i32::from(uc.x) - i32::from(v_ws.coord.x)).unsigned_abs()
                    + (i32::from(uc.y) - i32::from(v_ws.coord.y)).unsigned_abs(),
            );
            if span > max_fabric_span {
                continue;
            }
            let cand = d.saturating_add(edge.delay_max.max(0));
            if cand < dist[u.0 as usize] {
                dist[u.0 as usize] = cand;
                heap.push(HeapEntry {
                    f: i64::from(cand),
                    g: i64::from(cand),
                    wire: u,
                });
            }
        }
    }
    table
}

impl TileLookahead {
    /// Initialise dense fabric class metadata from opaque per-wire class IDs.
    /// Returns `None` when dimensions overflow, `raw_classes` has the wrong
    /// length, or no dense fabric wire classes exist.
    pub(crate) fn new(
        graph: &FastRouterGraph<'_>,
        wires: &[WireState],
        raw_classes: &[u32],
    ) -> Option<Self> {
        if raw_classes.len() != wires.len() {
            return None;
        }
        let width_u = usize::from(graph.width);
        let height_u = usize::from(graph.height);
        let num_tiles = width_u.checked_mul(height_u)?;
        if num_tiles == 0 {
            return None;
        }
        let width = i32::from(graph.width);
        let height = i32::from(graph.height);

        // Deterministically remap opaque raw class IDs into dense `0..num_classes`
        // so sparse or large IDs (including `u32::MAX`) never cause oversized allocations.
        let mut id_map: BTreeMap<u32, u32> = BTreeMap::new();
        let mut remapped = Vec::with_capacity(raw_classes.len());
        for &r in raw_classes {
            let next = id_map.len() as u32;
            let id = *id_map.entry(r).or_insert(next);
            remapped.push(id);
        }
        let num_classes = id_map.len();
        if num_classes == 0 {
            return None;
        }

        // Dense fabric classes: classes present in at least 1/8 of all tiles
        // that can carry a route (have a downhill edge).
        let mut count = vec![0u32; num_classes];
        for (w, &c) in remapped.iter().enumerate() {
            if (wires[w].flags & WIRE_FLAG_HAS_DOWNHILL) != 0 {
                count[c as usize] += 1;
            }
        }
        let mut dense_of_class = vec![NO_CLASS; num_classes];
        let mut num_dense = 0usize;
        for (c, &n) in count.iter().enumerate() {
            if (n as usize).saturating_mul(8) >= num_tiles && num_dense < usize::from(NO_CLASS) {
                dense_of_class[c] = num_dense as u16;
                num_dense += 1;
            }
        }
        if num_dense == 0 {
            return None;
        }
        // Verify a single field fits in memory without overflow.
        let field_bytes = num_tiles.checked_mul(num_dense)?.checked_mul(2)?;
        if field_bytes > MAX_TABLE_BYTES {
            return None;
        }
        let cls: Vec<u16> = remapped
            .iter()
            .map(|&c| dense_of_class[c as usize])
            .collect();

        Some(Self {
            width,
            height,
            num_tiles,
            num_dense,
            cls,
            remapped,
            slot_of_class: vec![NO_SLOT; num_classes],
            reps: Vec::new(),
            tables: Vec::new(),
            total_bytes: 0,
        })
    }

    /// Ensure delay fields exist for every target class present in `target_wires`.
    /// Existing slots are preserved so a reused `RouterCtx` extends incrementally.
    pub(crate) fn ensure_targets(
        &mut self,
        uphill: &UphillGraph,
        wires: &[WireState],
        target_wires: &[WireId],
        max_fabric_span: i64,
        pool: Option<&rayon::ThreadPool>,
    ) {
        use rayon::prelude::*;
        let (cx, cy) = (self.width / 2, self.height / 2);

        // Identify newly requested classes from `target_wires`, then pick the
        // representative pin nearest the die centre among all wires of each class
        // so the translated coordinate frame stays in-bounds across the die.
        let mut wanted = vec![false; self.slot_of_class.len()];
        let mut any_wanted = false;
        for &w in target_wires {
            let Some(&c) = self.remapped.get(w.0 as usize) else {
                continue;
            };
            if self.slot_of_class[c as usize] == NO_SLOT {
                wanted[c as usize] = true;
                any_wanted = true;
            }
        }
        if !any_wanted {
            return;
        }
        let mut best: BTreeMap<u32, (i32, WireId)> = BTreeMap::new();
        for (w, &c) in self.remapped.iter().enumerate() {
            if !wanted[c as usize] {
                continue;
            }
            let wc = wires[w].coord;
            let d = (i32::from(wc.x) - cx).abs() + (i32::from(wc.y) - cy).abs();
            let wid = WireId(w as u32);
            best.entry(c)
                .and_modify(|cur| {
                    if (d, wid) < *cur {
                        *cur = (d, wid);
                    }
                })
                .or_insert((d, wid));
        }
        if best.is_empty() {
            return;
        }

        let field_bytes = self.num_tiles * self.num_dense * 2;
        let mut new_classes: Vec<(u32, WireId)> = Vec::new();
        for (c, (_, rep)) in best {
            if self.total_bytes.saturating_add(field_bytes) > MAX_TABLE_BYTES {
                break;
            }
            self.total_bytes += field_bytes;
            new_classes.push((c, rep));
        }
        if new_classes.is_empty() {
            return;
        }

        let dims = (self.width as usize, self.num_tiles, self.num_dense);
        let cls = &self.cls;
        let built: Vec<Vec<u16>> = if let Some(p) = pool {
            p.install(|| {
                new_classes
                    .par_iter()
                    .map(|&(_, rep)| compute_field(uphill, wires, cls, rep, dims, max_fabric_span))
                    .collect()
            })
        } else {
            new_classes
                .iter()
                .map(|&(_, rep)| compute_field(uphill, wires, cls, rep, dims, max_fabric_span))
                .collect()
        };

        for ((c, rep), table) in new_classes.into_iter().zip(built) {
            let slot = self.tables.len() as u32;
            self.slot_of_class[c as usize] = slot;
            let rc = wires[rep.0 as usize].coord;
            self.reps.push((i32::from(rc.x), i32::from(rc.y)));
            self.tables.push(table);
        }
    }

    /// Resolve a search target; `None` when its class has no field.
    #[inline]
    pub(crate) fn target(&self, w: WireId, c: TileCoord, extra: i64) -> Option<LaTarget> {
        let class = *self.remapped.get(w.0 as usize)?;
        let slot = self.slot_of_class[class as usize];
        if slot == NO_SLOT {
            return None;
        }
        let (rx, ry) = self.reps[slot as usize];
        Some(LaTarget {
            slot,
            ox: rx - i32::from(c.x),
            oy: ry - i32::from(c.y),
            extra,
        })
    }

    /// Approximate uncongested delay (ps) from wire `w` at `c` to the cheapest
    /// of `targets`, plus that target's extra cost; `None` when `targets` is
    /// empty or any target field has no entry.
    #[inline(always)]
    pub(crate) fn delay_ps(&self, targets: &[LaTarget], w: WireId, c: TileCoord) -> Option<i64> {
        if targets.is_empty() {
            return None;
        }
        let a = self.cls[w.0 as usize];
        if a == NO_CLASS {
            return None;
        }
        let mut best = i64::MAX;
        for t in targets {
            let x = i32::from(c.x) + t.ox;
            let y = i32::from(c.y) + t.oy;
            if x < 0 || x >= self.width || y < 0 || y >= self.height {
                return None;
            }
            let idx =
                (y as usize * self.width as usize + x as usize) * self.num_dense + usize::from(a);
            let e = self.tables[t.slot as usize][idx];
            if e == UNREACHED {
                return None;
            }
            best = best.min(i64::from(e).saturating_add(t.extra));
        }
        Some(best)
    }
}
