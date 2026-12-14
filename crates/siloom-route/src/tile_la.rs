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
use std::io::{Read, Write};
use std::path::PathBuf;
use std::{fs, io};

/// Deterministic 64-bit FNV-1a hasher for stable on-disk cache keys and checksums
/// across Rust releases and target architectures.
struct Fnv1a64(u64);

impl Fnv1a64 {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01b3;

    const fn new() -> Self {
        Self(Self::OFFSET)
    }

    fn write_bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(Self::PRIME);
        }
    }

    fn write_u16(&mut self, v: u16) {
        self.write_bytes(&v.to_le_bytes());
    }

    fn write_u32(&mut self, v: u32) {
        self.write_bytes(&v.to_le_bytes());
    }

    fn write_u64(&mut self, v: u64) {
        self.write_bytes(&v.to_le_bytes());
    }

    fn write_i32(&mut self, v: i32) {
        self.write_bytes(&v.to_le_bytes());
    }

    fn write_i64(&mut self, v: i64) {
        self.write_bytes(&v.to_le_bytes());
    }

    const fn finish(&self) -> u64 {
        self.0
    }
}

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
    /// Flat per-slot tables: `slot * (num_tiles * A) + (y * width + x) * A + a` delay in ps.
    tables: Vec<u16>,
    total_bytes: usize,
    pub(super) cached_fields: usize,
    pub(super) gpu_fields: usize,
}

/// Each entry is one representative's little-endian delay field followed by a
/// checksum bound to its key. Cache files are disposable, never required inputs.
struct FieldCache {
    dir: PathBuf,
    graph: u64,
}

impl FieldCache {
    fn open(
        la: &TileLookahead,
        uphill: &UphillGraph,
        wires: &[WireState],
        span: i64,
    ) -> Option<Self> {
        let root = crate::cache_dir()?.join("lookahead");
        // Fingerprint the actual graph rather than a part name or archive path.
        // Congestion and design-specific state never enter compute_field_into.
        let mut h = Fnv1a64::new();
        h.write_i32(la.width);
        h.write_i32(la.height);
        h.write_u64(la.num_dense as u64);
        h.write_i64(span);
        h.write_u64(la.cls.len() as u64);
        for &c in &la.cls {
            h.write_u16(c);
        }
        for (i, w) in wires.iter().enumerate() {
            h.write_u16(w.coord.x);
            h.write_u16(w.coord.y);
            let edges = uphill.uphill(WireId(i as u32));
            h.write_u64(edges.len() as u64);
            for e in edges {
                h.write_u32(e.dst.0);
                h.write_i32(e.delay_max);
                h.write_bytes(&[u8::from(e.is_clock())]);
            }
        }
        let graph = h.finish();
        let dir = root.join(format!("v2-{graph:016x}"));
        fs::create_dir_all(&dir).ok()?;
        Some(Self { dir, graph })
    }

    fn checksum(&self, rep: WireId, data: &[u8]) -> [u8; 8] {
        let mut h = Fnv1a64::new();
        h.write_u64(self.graph);
        h.write_u32(rep.0);
        h.write_bytes(data);
        h.finish().to_le_bytes()
    }

    fn load(&self, rep: WireId, bytes: usize, tables: &mut Vec<u16>) -> io::Result<()> {
        let mut f = fs::File::open(self.dir.join(rep.0.to_string()))?;
        if f.metadata()?.len() != bytes as u64 + 8 {
            return Err(io::ErrorKind::InvalidData.into());
        }
        let mut data = vec![0; bytes];
        f.read_exact(&mut data)?;
        let mut checksum = [0; 8];
        f.read_exact(&mut checksum)?;
        if self.checksum(rep, &data) != checksum {
            return Err(io::ErrorKind::InvalidData.into());
        }
        tables.extend(
            data.as_chunks::<2>()
                .0
                .iter()
                .copied()
                .map(u16::from_le_bytes),
        );
        Ok(())
    }

    fn store(&self, rep: WireId, field: &[u16]) -> io::Result<()> {
        use std::sync::atomic::{AtomicU64, Ordering};
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let tmp = self.dir.join(format!(
            ".{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        let mut file = fs::File::create_new(&tmp)?;
        let data: Vec<_> = field.iter().flat_map(|x| x.to_le_bytes()).collect();
        let result = file
            .write_all(&data)
            .and_then(|_| file.write_all(&self.checksum(rep, &data)))
            .and_then(|_| fs::rename(&tmp, self.dir.join(rep.0.to_string())));
        if result.is_err() {
            let _ = fs::remove_file(tmp);
        }
        result
    }
}

/// Backward Dijkstra from `rep` over non-clock edges within `max_fabric_span`,
/// recording the minimum delay (ps) to reach `rep` from each `(x, y, dense_cls)`
/// directly into `table` (pre-filled with [`UNREACHED`]).
fn compute_field_into(
    uphill: &UphillGraph,
    wires: &[WireState],
    cls: &[u16],
    rep: WireId,
    dims: (usize, usize, usize),
    max_fabric_span: i64,
    table: &mut [u16],
) {
    let (width, _num_tiles, num_dense) = dims;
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
}

#[cfg(feature = "gpu")]
fn build_fields_gpu(
    uphill: &UphillGraph,
    wires: &[WireState],
    cls: &[u16],
    new_classes: &[(u32, WireId)],
    dims: (usize, usize, usize),
    max_fabric_span: i64,
    pool: Option<&rayon::ThreadPool>,
) -> Option<Vec<u16>> {
    use rayon::prelude::*;
    let (width, num_tiles, num_dense) = dims;
    let num_wires = wires.len();
    let table_len = num_tiles * num_dense;

    // Parallel chunked edge filter into flat CSR.
    const CHUNK_WIRES: usize = 16_384;
    let num_chunks = num_wires.div_ceil(CHUNK_WIRES);
    let build_chunk = |ci: usize| -> Option<(Vec<u32>, Vec<u32>, Vec<u16>)> {
        let start = ci * CHUNK_WIRES;
        let end = (start + CHUNK_WIRES).min(num_wires);
        let mut counts = Vec::with_capacity(end - start);
        let mut dsts = Vec::with_capacity((end - start) * 12);
        let mut delays = Vec::with_capacity((end - start) * 12);
        for (v, v_ws) in wires[start..end].iter().enumerate() {
            let wid = WireId((start + v) as u32);
            let mut c = 0u32;
            for &edge in uphill.uphill(wid) {
                if edge.is_clock() {
                    continue;
                }
                let u = edge.dst;
                let uc = wires[u.0 as usize].coord;
                let span = i64::from(
                    (i32::from(uc.x) - i32::from(v_ws.coord.x)).unsigned_abs()
                        + (i32::from(uc.y) - i32::from(v_ws.coord.y)).unsigned_abs(),
                );
                if span <= max_fabric_span {
                    if edge.delay_max > i32::from(u16::MAX) {
                        return None;
                    }
                    dsts.push(u.0);
                    delays.push(edge.delay_max.max(0) as u16);
                    c = c.checked_add(1)?;
                }
            }
            counts.push(c);
        }
        Some((counts, dsts, delays))
    };
    let chunks: Vec<(Vec<u32>, Vec<u32>, Vec<u16>)> = if let Some(p) = pool {
        p.install(|| {
            (0..num_chunks)
                .into_par_iter()
                .map(build_chunk)
                .collect::<Option<Vec<_>>>()
        })?
    } else {
        (0..num_chunks)
            .map(build_chunk)
            .collect::<Option<Vec<_>>>()?
    };

    let total_edges: usize = chunks.iter().map(|(_, d, _)| d.len()).sum();
    let mut up_offsets = Vec::with_capacity(num_wires + 1);
    let mut up_dst = Vec::with_capacity(total_edges);
    let mut up_delay = Vec::with_capacity(total_edges);
    let mut running = 0u32;
    up_offsets.push(0u32);
    for (counts, dsts, delays) in chunks {
        for c in counts {
            running = running.checked_add(c)?;
            up_offsets.push(running);
        }
        up_dst.extend_from_slice(&dsts);
        up_delay.extend_from_slice(&delays);
    }

    let wire_table_idx: Vec<u32> = wires
        .iter()
        .zip(cls.iter())
        .map(|(ws, &a)| {
            if a == NO_CLASS {
                u32::MAX
            } else {
                ((usize::from(ws.coord.y) * width + usize::from(ws.coord.x)) * num_dense
                    + usize::from(a)) as u32
            }
        })
        .collect();

    let reps: Vec<u32> = new_classes.iter().map(|&(_, rep)| rep.0).collect();
    let gpu = siloom_gpu::GpuStaticGraph::new(
        &up_offsets,
        &up_dst,
        &up_delay,
        &wire_table_idx,
        table_len,
    )
    .ok()?;
    gpu.compute_tile_lookahead_fields(&reps).ok()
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
            cached_fields: 0,
            gpu_fields: 0,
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
        use_gpu: bool,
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
        // Unit tests compare independent CPU and GPU computations, never cached fields.
        let cache = if cfg!(test) {
            None
        } else {
            FieldCache::open(self, uphill, wires, max_fabric_span)
        };
        let table_len = field_bytes / 2;
        // Slot IDs are private. Append hits first, keeping the class mapping in
        // lockstep, so the remaining misses still form one contiguous batch.
        if let Some(cache) = &cache {
            self.tables.reserve_exact(new_classes.len() * table_len);
            new_classes.retain(|&(c, rep)| {
                if cache.load(rep, field_bytes, &mut self.tables).is_err() {
                    return true;
                }
                self.record_slot(c, wires[rep.0 as usize].coord);
                self.cached_fields += 1;
                false
            });
            if new_classes.is_empty() {
                return;
            }
        }
        let base = self.tables.len();
        let cls = &self.cls;

        #[cfg(feature = "gpu")]
        let gpu_built: Option<Vec<u16>> = if use_gpu {
            build_fields_gpu(
                uphill,
                wires,
                cls,
                &new_classes,
                dims,
                max_fabric_span,
                pool,
            )
        } else {
            None
        };
        #[cfg(not(feature = "gpu"))]
        let gpu_built: Option<Vec<u16>> = {
            let _ = use_gpu;
            None
        };

        if let Some(flat) = gpu_built {
            self.gpu_fields += new_classes.len();
            if self.tables.is_empty() {
                self.tables = flat;
            } else {
                self.tables.extend_from_slice(&flat);
            }
        } else {
            self.tables
                .resize(base + new_classes.len() * table_len, UNREACHED);
            let dst = &mut self.tables[base..];
            if let Some(p) = pool {
                p.install(|| {
                    dst.par_chunks_mut(table_len)
                        .zip(new_classes.par_iter())
                        .for_each(|(table, &(_, rep))| {
                            compute_field_into(
                                uphill,
                                wires,
                                cls,
                                rep,
                                dims,
                                max_fabric_span,
                                table,
                            );
                        });
                });
            } else {
                dst.chunks_mut(table_len)
                    .zip(new_classes.iter())
                    .for_each(|(table, &(_, rep))| {
                        compute_field_into(uphill, wires, cls, rep, dims, max_fabric_span, table);
                    });
            }
        }

        for (i, (c, rep)) in new_classes.into_iter().enumerate() {
            if let Some(cache) = &cache {
                let start = base + i * table_len;
                let _ = cache.store(rep, &self.tables[start..start + table_len]);
            }
            self.record_slot(c, wires[rep.0 as usize].coord);
        }
    }

    pub(super) fn field_counts(&self) -> (usize, usize, usize) {
        (
            self.reps.len() - self.cached_fields - self.gpu_fields,
            self.gpu_fields,
            self.cached_fields,
        )
    }

    fn record_slot(&mut self, class: u32, rc: TileCoord) {
        self.slot_of_class[class as usize] = self.reps.len() as u32;
        self.reps.push((i32::from(rc.x), i32::from(rc.y)));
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
        let table_len = self.num_tiles * self.num_dense;
        let mut best = i64::MAX;
        for t in targets {
            let x = i32::from(c.x) + t.ox;
            let y = i32::from(c.y) + t.oy;
            if x < 0 || x >= self.width || y < 0 || y >= self.height {
                return None;
            }
            let idx = (t.slot as usize) * table_len
                + (y as usize * self.width as usize + x as usize) * self.num_dense
                + usize::from(a);
            let e = self.tables[idx];
            if e == UNREACHED {
                return None;
            }
            best = best.min(i64::from(e).saturating_add(t.extra));
        }
        Some(best)
    }
}

#[cfg(all(test, feature = "gpu"))]
mod gpu_tests {
    use super::*;
    use siloom_physdb::{FAST_EDGE_CLOCK, FastEdge, PipId};

    #[test]
    fn gpu_tile_lookahead_matches_cpu_bit_exact_or_falls_back_cleanly() {
        let width: u16 = 4;
        let height: u16 = 4;
        let num_tiles = usize::from(width) * usize::from(height);
        // 3 wires per tile: class 0 (fabric A), class 1 (fabric B), class 2 (sink pin).
        // Plus 1 isolated unreachable wire at (0, 0) of class 0.
        let mut wire_coords = Vec::with_capacity(num_tiles * 3 + 1);
        let mut raw_classes = Vec::with_capacity(num_tiles * 3 + 1);
        for y in 0..height {
            for x in 0..width {
                for c in 0..3u32 {
                    wire_coords.push(TileCoord { x, y });
                    raw_classes.push(c);
                }
            }
        }
        wire_coords.push(TileCoord { x: 0, y: 0 });
        raw_classes.push(0);

        let num_wires = wire_coords.len();
        let wid = |x: u16, y: u16, c: u16| -> u32 {
            (usize::from(y) * usize::from(width) + usize::from(x)) as u32 * 3 + u32::from(c)
        };

        let mut adj: Vec<Vec<FastEdge>> = vec![Vec::new(); num_wires];
        let mut pip_src = Vec::new();
        let mut pip_dst = Vec::new();
        let mut pip_delay_max = Vec::new();
        let mut add_edge = |src: u32, dst: u32, delay: i32, flags: u32| {
            let pid = PipId(pip_src.len() as u32);
            pip_src.push(WireId(src));
            pip_dst.push(WireId(dst));
            pip_delay_max.push(delay);
            adj[src as usize].push(FastEdge {
                dst: WireId(dst),
                pip: pid,
                delay_max: delay,
                flags,
            });
        };

        for y in 0..height {
            for x in 0..width {
                let w0 = wid(x, y, 0);
                let w1 = wid(x, y, 1);
                let wsink = wid(x, y, 2);
                add_edge(w0, w1, 130, 0);
                add_edge(w1, wsink, 85, 0);
                if x + 1 < width {
                    add_edge(w0, wid(x + 1, y, 0), 210, 0);
                    add_edge(wid(x + 1, y, 0), w0, 215, 0);
                    add_edge(w1, wid(x + 1, y, 1), 190, 0);
                }
                if y + 1 < height {
                    add_edge(w0, wid(x, y + 1, 0), 240, 0);
                    add_edge(wid(x, y + 1, 0), w0, 245, 0);
                    add_edge(w1, wid(x, y + 1, 1), 205, 0);
                }
            }
        }
        // Add a clock edge and an over-span edge to ensure both are filtered identically.
        add_edge(wid(0, 0, 0), wid(2, 2, 2), 10, FAST_EDGE_CLOCK);
        add_edge(wid(0, 0, 0), wid(3, 3, 2), 15, 0);

        let mut downhill_offsets = Vec::with_capacity(num_wires + 1);
        let mut downhill_edges = Vec::new();
        downhill_offsets.push(0u32);
        for edges in adj {
            downhill_edges.extend(edges);
            downhill_offsets.push(downhill_edges.len() as u32);
        }
        let fast = FastRouterGraph {
            width,
            height,
            wire_coords: &wire_coords,
            downhill_offsets: &downhill_offsets,
            downhill_edges: &downhill_edges,
            pip_src: &pip_src,
            pip_dst: &pip_dst,
            pip_delay_max: &pip_delay_max,
            fabric_h_per_tile: 0,
            global_h_per_tile: 0,
        };
        let uphill = UphillGraph::build(&fast);
        let wires: Vec<WireState> = (0..num_wires)
            .map(|w| {
                let has_down = downhill_offsets[w] < downhill_offsets[w + 1];
                WireState {
                    coord: wire_coords[w],
                    flags: if has_down { WIRE_FLAG_HAS_DOWNHILL } else { 0 },
                    ..WireState::EMPTY
                }
            })
            .collect();

        let targets = [WireId(wid(2, 2, 2)), WireId(wid(1, 1, 1))];
        let max_fabric_span = 2;

        let mut cpu_la = TileLookahead::new(&fast, &wires, &raw_classes).expect("tile la");
        cpu_la.ensure_targets(&uphill, &wires, &targets, max_fabric_span, None, false);

        let mut gpu_la = TileLookahead::new(&fast, &wires, &raw_classes).expect("tile la");
        gpu_la.ensure_targets(&uphill, &wires, &targets, max_fabric_span, None, true);

        assert_eq!(gpu_la.reps, cpu_la.reps);
        assert_eq!(gpu_la.tables, cpu_la.tables);

        // Also exercise `build_fields_gpu` directly; if a CUDA device is present,
        // verify it produces the exact same tables as CPU.
        let new_classes = vec![(2u32, WireId(wid(2, 2, 2))), (1u32, WireId(wid(2, 2, 1)))];
        let dims = (usize::from(width), num_tiles, cpu_la.num_dense);
        if let Some(gpu_flat) = build_fields_gpu(
            &uphill,
            &wires,
            &cpu_la.cls,
            &new_classes,
            dims,
            max_fabric_span,
            None,
        ) {
            let table_len = num_tiles * cpu_la.num_dense;
            let mut cpu_flat = vec![UNREACHED; new_classes.len() * table_len];
            for (slot, &(_, rep)) in new_classes.iter().enumerate() {
                compute_field_into(
                    &uphill,
                    &wires,
                    &cpu_la.cls,
                    rep,
                    dims,
                    max_fabric_span,
                    &mut cpu_flat[slot * table_len..(slot + 1) * table_len],
                );
            }
            assert_eq!(gpu_flat, cpu_flat);
        } else if std::env::var_os("SILOOM_REQUIRE_GPU").is_some() {
            panic!("SILOOM_REQUIRE_GPU set but CUDA lookahead returned no fields");
        }
    }
}
