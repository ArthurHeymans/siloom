//! Deterministic negotiated-congestion A* router (fixed-point integer costs,
//! explicit tie-breaking, optional fixed-point per-net timing criticality, and
//! atomic publication on success).

use siloom_ir::{CellId, NetId};
use siloom_physdb::{Arch, DeviceView, PackedDesign, PipId, PlacedRouted, WireId};
use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::sync::{Mutex, OnceLock};
use thiserror::Error;

const COST_SCALE: i64 = 1024;

/// Fixed-point criticality scale: `0` = slack-rich, `1000` = fully critical.
pub const CRITICALITY_SCALE: u32 = 1000;
/// Effective criticality cap so congestion is never ignored completely and
/// PathFinder negotiation still converges for fully critical nets.
const CRITICALITY_CAP: i64 = 990;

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

/// One routable net: driver wire, sink wires, and effective criticality.
#[derive(Debug, Clone)]
struct NetSpec {
    id: NetId,
    drv: WireId,
    /// Sink wires, sorted by descending sink criticality (ties keep pin order).
    sinks: Vec<WireId>,
    /// Fixed-point sink criticality (`0..=CRITICALITY_SCALE`), parallel to `sinks`.
    sink_crit: Vec<i64>,
    /// Effective fixed-point criticality in `0..=CRITICALITY_CAP`.
    crit: i64,
}

/// Deterministic routing order: most critical first, then `NetId`.
fn route_order(a: &NetSpec) -> (Reverse<i64>, NetId) {
    (Reverse(a.crit), a.id)
}

/// Collect routable nets in `NetId` order.
///
/// A net missing from `net_criticality` inherits the max of its sink
/// criticalities. Sinks are ordered by descending sink criticality, ties broken
/// by netlist pin order (a stable sort, so an empty `sink_criticality` keeps
/// the plain netlist order).
fn collect_nets(
    db: &dyn DeviceView,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    net_criticality: &BTreeMap<NetId, u32>,
    sink_criticality: &BTreeMap<SinkCritKey, u32>,
) -> Result<Vec<NetSpec>, RouteError> {
    let netlist = &packed.netlist;
    let mut out = Vec::new();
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
        let mut sinks: Vec<(i64, WireId)> = Vec::with_capacity(net.users.len());
        for u in &net.users {
            let u_bel = pr.cell_to_bel[&u.cell];
            let logical = netlist.interner.resolve(u.port);
            let sc = if sink_criticality.is_empty() {
                0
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
            sinks.push((sc, u_wire));
        }
        let max_sink = sinks.iter().map(|&(c, _)| c).max().unwrap_or(0);
        let crit = net_criticality
            .get(&net.id)
            .map_or(max_sink, |&c| i64::from(c.min(CRITICALITY_SCALE)))
            .min(CRITICALITY_CAP);
        sinks.sort_by_key(|&(c, _)| Reverse(c));
        out.push(NetSpec {
            id: net.id,
            drv: drv_wire,
            sink_crit: sinks.iter().map(|&(c, _)| c).collect(),
            sinks: sinks.into_iter().map(|(_, w)| w).collect(),
            crit,
        });
    }
    Ok(out)
}

/// Per-search dense scratch arrays (reset lazily via a touched list / stamps),
/// replacing per-sink `HashMap`s; results are independent of reuse history.
struct Scratch {
    dist: Vec<i64>,
    parent: Vec<(WireId, PipId)>,
    touched: Vec<WireId>,
    tree_stamp: Vec<u32>,
    target_stamp: Vec<u32>,
    /// Accumulated PIP max delay (ps) from the net driver along the routed tree;
    /// valid only where `tree_stamp == stamp`.
    delay_from_drv: Vec<i64>,
    stamp: u32,
    heap: BinaryHeap<(Reverse<i64>, Reverse<WireId>, i64)>,
}

impl Scratch {
    fn new(num_wires: usize) -> Self {
        Self {
            dist: vec![i64::MAX; num_wires],
            parent: vec![(WireId(0), PipId(0)); num_wires],
            touched: Vec::new(),
            tree_stamp: vec![0; num_wires],
            target_stamp: vec![0; num_wires],
            delay_from_drv: vec![0; num_wires],
            stamp: 0,
            heap: BinaryHeap::new(),
        }
    }

    fn reset_dist(&mut self) {
        for w in self.touched.drain(..) {
            self.dist[w.0 as usize] = i64::MAX;
        }
        self.heap.clear();
    }

    fn relax(&mut self, w: WireId, g: i64) -> bool {
        let d = &mut self.dist[w.0 as usize];
        if g < *d {
            if *d == i64::MAX {
                self.touched.push(w);
            }
            *d = g;
            true
        } else {
            false
        }
    }
}

/// Fixed-point congestion / delay cost model shared by all routers.
#[derive(Clone, Copy)]
struct CostModel<'a> {
    present_use: &'a [u32],
    history_fp: &'a [i64],
    pres_fac_fp: i64,
    /// Heuristic cost per tile of Manhattan distance.
    h_per_tile: i64,
}

impl CostModel<'_> {
    /// Cost of entering wire `v` through a PIP with max delay `base`.
    ///
    /// `crit = 0` reproduces the pure negotiated-congestion cost exactly;
    /// higher criticality blends in the raw (congestion-free) delay term.
    fn step(&self, v: WireId, base: i64, crit: i64) -> i64 {
        let delay = base.saturating_mul(COST_SCALE);
        let occ = i64::from(self.present_use[v.0 as usize]);
        let hist = COST_SCALE + self.history_fp[v.0 as usize];
        let pres = COST_SCALE.saturating_add(self.pres_fac_fp.saturating_mul(occ));
        // base * (hist/SCALE) * (pres/SCALE) * SCALE
        let cong = base
            .saturating_mul(hist)
            .saturating_mul(pres)
            .saturating_div(COST_SCALE);
        if crit == 0 {
            return cong;
        }
        let s = i64::from(CRITICALITY_SCALE);
        let mixed = (i128::from(crit) * i128::from(delay)
            + i128::from(s - crit) * i128::from(cong))
            / i128::from(s);
        i64::try_from(mixed).unwrap_or(i64::MAX)
    }

    fn heuristic(&self, db: &dyn DeviceView, w: WireId, target: Option<(i32, i32)>) -> i64 {
        match (target, db.wire_coord(w)) {
            (Some((tx, ty)), Some(c)) => {
                let d = i64::from((i32::from(c.x) - tx).unsigned_abs())
                    + i64::from((i32::from(c.y) - ty).unsigned_abs());
                d.saturating_mul(self.h_per_tile)
            }
            _ => 0,
        }
    }
}

/// Exact admissible A* lower bound on search cost per tile of Manhattan progress:
/// `min` over all inter-tile PIPs of `(delay.max(1) * COST_SCALE) / manhattan(src, dst)`.
/// Same-coordinate intra-tile PIPs (e.g. `F->XD`, `ISB`) make zero Manhattan progress
/// and are excluded so they never collapse the heuristic.
fn heuristic_per_tile(db: &dyn DeviceView) -> i64 {
    let mut min_per_tile = i64::MAX;
    for p in 0..db.num_pips() {
        let pid = PipId(p as u32);
        let (Some(d), Some(src), Some(dst)) = (db.pip_delay(pid), db.pip_src(pid), db.pip_dst(pid))
        else {
            continue;
        };
        let (Some(sc), Some(dc)) = (db.wire_coord(src), db.wire_coord(dst)) else {
            continue;
        };
        let dist = i64::from((i32::from(sc.x) - i32::from(dc.x)).unsigned_abs())
            + i64::from((i32::from(sc.y) - i32::from(dc.y)).unsigned_abs());
        if dist == 0 {
            continue;
        }
        let step_min = i64::from(d.max.0.max(1)).saturating_mul(COST_SCALE);
        min_per_tile = min_per_tile.min(step_min / dist);
    }
    if min_per_tile == i64::MAX {
        0
    } else {
        min_per_tile
    }
}

/// Structural device fingerprint used to cache `heuristic_per_tile` across
/// repeated `route` / `reroute_nets` calls without depending on memory addresses.
#[derive(PartialEq, Eq)]
struct DeviceFingerprint {
    family: String,
    part: String,
    package: String,
    speed_grade: String,
    source_version: String,
    width: u16,
    height: u16,
    num_bels: usize,
    num_wires: usize,
    num_pips: usize,
    sample_hash: u64,
}

impl DeviceFingerprint {
    fn of(db: &dyn DeviceView) -> Self {
        let meta = db.meta();
        let num_pips = db.num_pips();
        let mut h = 0xcbf29ce484222325u64;
        let mix = |h: &mut u64, v: u64| {
            *h ^= v;
            *h = h.wrapping_mul(0x100000001b3);
        };
        const SAMPLES: usize = 16;
        if num_pips > 0 {
            for i in 0..SAMPLES {
                let p = (i * (num_pips - 1)) / (SAMPLES - 1);
                let pid = PipId(p as u32);
                if let (Some(d), Some(src), Some(dst)) =
                    (db.pip_delay(pid), db.pip_src(pid), db.pip_dst(pid))
                {
                    mix(&mut h, u64::from(src.0));
                    mix(&mut h, u64::from(dst.0));
                    mix(&mut h, d.max.0 as u64);
                    if let (Some(sc), Some(dc)) = (db.wire_coord(src), db.wire_coord(dst)) {
                        mix(
                            &mut h,
                            (u64::from(sc.x) << 48)
                                | (u64::from(sc.y) << 32)
                                | (u64::from(dc.x) << 16)
                                | u64::from(dc.y),
                        );
                    }
                }
            }
        }
        Self {
            family: meta.family.clone(),
            part: meta.part.clone(),
            package: meta.package.clone(),
            speed_grade: meta.speed_grade.clone(),
            source_version: meta.source_version.clone(),
            width: meta.width,
            height: meta.height,
            num_bels: db.num_bels(),
            num_wires: db.num_wires(),
            num_pips,
            sample_hash: h,
        }
    }
}

/// Cached [`heuristic_per_tile`] lookup so repeated `reroute_nets` / `route`
/// calls on large devices do not rescan all PIPs.
fn cached_heuristic_per_tile(db: &dyn DeviceView) -> i64 {
    const MIN_PIPS_TO_CACHE: usize = 1024;
    const MAX_CACHE_ENTRIES: usize = 16;
    if db.num_pips() <= MIN_PIPS_TO_CACHE {
        return heuristic_per_tile(db);
    }
    static CACHE: OnceLock<Mutex<Vec<(DeviceFingerprint, i64)>>> = OnceLock::new();
    let fp = DeviceFingerprint::of(db);
    let cache = CACHE.get_or_init(|| Mutex::new(Vec::new()));
    if let Ok(guard) = cache.lock()
        && let Some(&(_, val)) = guard.iter().find(|(k, _)| *k == fp)
    {
        return val;
    }
    let val = heuristic_per_tile(db);
    if let Ok(mut guard) = cache.lock()
        && !guard.iter().any(|(k, _)| *k == fp)
    {
        if guard.len() >= MAX_CACHE_ENTRIES {
            guard.remove(0);
        }
        guard.push((fp, val));
    }
    val
}

/// Delay-aware seed cost for tapping tree wire `tw` at accumulated driver
/// delay `delay_ps`: `sink_crit * delay * COST_SCALE / CRITICALITY_SCALE`.
fn tree_seed_cost(sink_crit: i64, delay_ps: i64) -> i64 {
    if sink_crit <= 0 || delay_ps <= 0 {
        return 0;
    }
    let g = i128::from(sink_crit) * i128::from(delay_ps) * i128::from(COST_SCALE)
        / i128::from(CRITICALITY_SCALE);
    i64::try_from(g).unwrap_or(i64::MAX)
}

/// Minimum number of remaining zero-criticality sinks before switching from
/// per-sink A* to a single multi-target Prim/Dijkstra Steiner wave.
const MULTI_TARGET_MIN_SINKS: usize = 4;

/// Single-wave Prim/Dijkstra Steiner tree expansion for high-fanout
/// zero-criticality sink groups. Deterministic (`(cost, WireId)` heap order)
/// and exact for minimum-cost incremental tree attachment.
#[allow(clippy::too_many_arguments)]
fn route_zero_crit_wave(
    db: &dyn DeviceView,
    spec: &NetSpec,
    cost: &CostModel<'_>,
    s: &mut Scratch,
    tree: &mut Vec<WireId>,
    net_pips: &mut Vec<PipId>,
    path: &mut Vec<(WireId, PipId)>,
    stamp: u32,
    targets: &[WireId],
) -> bool {
    let mut remaining = 0usize;
    for &t in targets {
        let tidx = t.0 as usize;
        if s.tree_stamp[tidx] != stamp && s.target_stamp[tidx] != stamp {
            s.target_stamp[tidx] = stamp;
            remaining += 1;
        }
    }
    if remaining == 0 {
        return true;
    }

    s.reset_dist();
    for &tw in tree.iter() {
        if s.relax(tw, 0) {
            s.heap.push((Reverse(0), Reverse(tw), 0));
        }
    }

    while let Some((_, Reverse(u), g_u)) = s.heap.pop() {
        if g_u > s.dist[u.0 as usize] {
            continue;
        }
        if s.target_stamp[u.0 as usize] == stamp {
            path.clear();
            let mut cur = u;
            while s.tree_stamp[cur.0 as usize] != stamp {
                let (prev, pip_id) = s.parent[cur.0 as usize];
                path.push((cur, pip_id));
                cur = prev;
            }
            let mut acc = s.delay_from_drv[cur.0 as usize];
            for &(w, pip_id) in path.iter().rev() {
                let d = db.pip_delay(pip_id).map_or(1, |d| d.max.0.max(1) as i64);
                acc = acc.saturating_add(d);
                let widx = w.0 as usize;
                s.delay_from_drv[widx] = acc;
                s.tree_stamp[widx] = stamp;
                if s.target_stamp[widx] == stamp {
                    s.target_stamp[widx] = 0;
                    remaining -= 1;
                }
                net_pips.push(pip_id);
                tree.push(w);
            }
            if remaining == 0 {
                return true;
            }
            for &(w, _) in path.iter() {
                s.dist[w.0 as usize] = 0;
                s.heap.push((Reverse(0), Reverse(w), 0));
            }
            continue;
        }

        let Some(downhill) = db.wire_downhill_pips(u) else {
            continue;
        };
        for &pip_id in downhill {
            let (Some(v), Some(delay)) = (db.pip_dst(pip_id), db.pip_delay(pip_id)) else {
                continue;
            };
            if s.tree_stamp[v.0 as usize] == stamp {
                continue;
            }
            let base = delay.max.0.max(1) as i64;
            let cand = g_u.saturating_add(cost.step(v, base, spec.crit));
            if s.relax(v, cand) {
                s.parent[v.0 as usize] = (u, pip_id);
                s.heap.push((Reverse(cand), Reverse(v), cand));
            }
        }
    }

    for &t in targets {
        if s.target_stamp[t.0 as usize] == stamp {
            s.target_stamp[t.0 as usize] = 0;
        }
    }
    false
}

/// Route one net as a Steiner tree of A* searches (sinks in descending
/// sink-criticality order, lowest `(f, WireId)` popped first so ties break
/// deterministically). Every existing tree wire is seeded with a cost
/// proportional to its driver delay scaled by the sink's criticality, so
/// critical sinks branch near the driver while slack-rich sinks reuse branches.
fn route_net(
    db: &dyn DeviceView,
    spec: &NetSpec,
    cost: &CostModel<'_>,
    s: &mut Scratch,
) -> Option<Vec<PipId>> {
    s.stamp = s.stamp.wrapping_add(1);
    if s.stamp == 0 {
        s.tree_stamp.iter_mut().for_each(|t| *t = 0);
        s.target_stamp.iter_mut().for_each(|t| *t = 0);
        s.stamp = 1;
    }
    let stamp = s.stamp;
    let mut tree: Vec<WireId> = vec![spec.drv];
    s.tree_stamp[spec.drv.0 as usize] = stamp;
    s.delay_from_drv[spec.drv.0 as usize] = 0;
    let mut net_pips: Vec<PipId> = Vec::new();
    let mut path: Vec<(WireId, PipId)> = Vec::new();

    for (idx, (&target, &sink_crit)) in spec.sinks.iter().zip(&spec.sink_crit).enumerate() {
        if sink_crit == 0 {
            let unreached = spec.sinks[idx..]
                .iter()
                .filter(|&&t| s.tree_stamp[t.0 as usize] != stamp)
                .count();
            if unreached >= MULTI_TARGET_MIN_SINKS {
                if !route_zero_crit_wave(
                    db,
                    spec,
                    cost,
                    s,
                    &mut tree,
                    &mut net_pips,
                    &mut path,
                    stamp,
                    &spec.sinks[idx..],
                ) {
                    s.reset_dist();
                    return None;
                }
                break;
            }
        }
        if s.tree_stamp[target.0 as usize] == stamp {
            continue;
        }
        s.reset_dist();
        let tcoord = db
            .wire_coord(target)
            .map(|c| (i32::from(c.x), i32::from(c.y)));
        for &tw in &tree {
            let g = tree_seed_cost(sink_crit, s.delay_from_drv[tw.0 as usize]);
            if s.relax(tw, g) {
                let f = g.saturating_add(cost.heuristic(db, tw, tcoord));
                s.heap.push((Reverse(f), Reverse(tw), g));
            }
        }

        let mut found = false;
        while let Some((_, Reverse(u), g_u)) = s.heap.pop() {
            if g_u > s.dist[u.0 as usize] {
                continue;
            }
            if u == target {
                found = true;
                break;
            }
            let Some(downhill) = db.wire_downhill_pips(u) else {
                continue;
            };
            for &pip_id in downhill {
                let (Some(v), Some(delay)) = (db.pip_dst(pip_id), db.pip_delay(pip_id)) else {
                    continue;
                };
                let base = delay.max.0.max(1) as i64;
                let in_tree = s.tree_stamp[v.0 as usize] == stamp;
                // Never relax into an already-committed tree wire: backtracking stops at
                // `tree_stamp == stamp` and keeps its original driver path.
                if in_tree {
                    continue;
                }
                let cand = g_u.saturating_add(cost.step(v, base, spec.crit));
                if s.relax(v, cand) {
                    s.parent[v.0 as usize] = (u, pip_id);
                    let f = cand.saturating_add(cost.heuristic(db, v, tcoord));
                    s.heap.push((Reverse(f), Reverse(v), cand));
                }
            }
        }
        if !found {
            s.reset_dist();
            return None;
        }

        // Backtrack to the tree attach point, then stamp forward so every new
        // wire records its accumulated delay from the driver.
        path.clear();
        let mut cur = target;
        while s.tree_stamp[cur.0 as usize] != stamp {
            let (prev, pip_id) = s.parent[cur.0 as usize];
            path.push((cur, pip_id));
            cur = prev;
        }
        let mut acc = s.delay_from_drv[cur.0 as usize];
        for &(w, pip_id) in path.iter().rev() {
            let d = db.pip_delay(pip_id).map_or(1, |d| d.max.0.max(1) as i64);
            acc = acc.saturating_add(d);
            s.delay_from_drv[w.0 as usize] = acc;
            s.tree_stamp[w.0 as usize] = stamp;
            net_pips.push(pip_id);
            tree.push(w);
        }
    }
    s.reset_dist();
    net_pips.sort_unstable();
    net_pips.dedup();
    Some(net_pips)
}

/// Wires occupied by a routed net (driver + every PIP endpoint), sorted.
fn net_used_wires(db: &dyn DeviceView, drv: WireId, pips: &[PipId]) -> Vec<WireId> {
    let mut used = Vec::with_capacity(2 * pips.len() + 1);
    used.push(drv);
    for &pid in pips {
        if let (Some(s), Some(d)) = (db.pip_src(pid), db.pip_dst(pid)) {
            used.push(s);
            used.push(d);
        }
    }
    used.sort_unstable();
    used.dedup();
    used
}

/// Shared negotiated-congestion state.
struct RouteState {
    present_use: Vec<u32>,
    history_fp: Vec<i64>,
    overused: Vec<WireId>,
    history_touched: Vec<WireId>,
    net_wires: BTreeMap<NetId, Vec<WireId>>,
    staged_pips: BTreeMap<NetId, Vec<PipId>>,
}

impl RouteState {
    fn new(num_wires: usize) -> Self {
        Self::from_buffers(vec![0; num_wires], vec![0; num_wires])
    }

    fn from_buffers(present_use: Vec<u32>, history_fp: Vec<i64>) -> Self {
        Self {
            present_use,
            history_fp,
            overused: Vec::new(),
            history_touched: Vec::new(),
            net_wires: BTreeMap::new(),
            staged_pips: BTreeMap::new(),
        }
    }

    /// Reset all touched entries back to zero and return the backing buffers
    /// for reuse by subsequent [`PathFinderRouter::reroute_nets`] calls.
    fn reset_and_into_buffers(mut self) -> (Vec<u32>, Vec<i64>) {
        for ws in self.net_wires.values() {
            for &w in ws {
                self.present_use[w.0 as usize] = 0;
            }
        }
        for w in self.history_touched {
            self.history_fp[w.0 as usize] = 0;
        }
        (self.present_use, self.history_fp)
    }

    fn rip_up(&mut self, net: NetId) {
        if let Some(old) = self.net_wires.remove(&net) {
            for w in old {
                let u = &mut self.present_use[w.0 as usize];
                *u = u.saturating_sub(1);
            }
        }
    }

    fn commit(&mut self, db: &dyn DeviceView, spec: &NetSpec, pips: Vec<PipId>) {
        let used = net_used_wires(db, spec.drv, &pips);
        for &w in &used {
            let slot = &mut self.present_use[w.0 as usize];
            *slot += 1;
            if *slot == 2 {
                self.overused.push(w);
            }
        }
        self.net_wires.insert(spec.id, used);
        self.staged_pips.insert(spec.id, pips);
    }

    fn cost(&self, pres_fac_fp: i64, h_per_tile: i64) -> CostModel<'_> {
        CostModel {
            present_use: &self.present_use,
            history_fp: &self.history_fp,
            pres_fac_fp,
            h_per_tile,
        }
    }

    /// Serially rip up and reroute `spec` against the live state.
    fn reroute(
        &mut self,
        db: &dyn DeviceView,
        spec: &NetSpec,
        pres_fac_fp: i64,
        h_per_tile: i64,
        scratch: &mut Scratch,
        iter: usize,
    ) -> Result<(), RouteError> {
        self.rip_up(spec.id);
        let pips = route_net(db, spec, &self.cost(pres_fac_fp, h_per_tile), scratch)
            .ok_or(RouteError::Unroutable(spec.id, iter + 1))?;
        self.commit(db, spec, pips);
        Ok(())
    }

    /// Whether `net` must be (re)routed: never routed yet, or touching an over-used wire.
    /// Nets with legal routes keep them (incremental PathFinder, as nextpnr `router2`).
    fn needs_reroute(&self, net: NetId) -> bool {
        self.net_wires
            .get(&net)
            .is_none_or(|ws| ws.iter().any(|w| self.present_use[w.0 as usize] > 1))
    }

    /// Update history for over-used wires only; return the number of over-used wires.
    fn update_history(&mut self) -> usize {
        self.overused.sort_unstable();
        self.overused.dedup();
        self.overused.retain(|&w| self.present_use[w.0 as usize] > 1);
        for &w in &self.overused {
            let idx = w.0 as usize;
            let occ = self.present_use[idx];
            let h = &mut self.history_fp[idx];
            if *h == 0 {
                self.history_touched.push(w);
            }
            *h = h.saturating_add((COST_SCALE / 2) * i64::from(occ - 1));
        }
        self.overused.len()
    }
}

/// Reusable dense buffers for [`PathFinderRouter::reroute_nets`] so trial
/// reroutes on large devices avoid allocating/zeroing full-device arrays.
struct RerouteBuffers {
    present_use: Vec<u32>,
    history_fp: Vec<i64>,
    scratch: Scratch,
}

thread_local! {
    static REROUTE_BUFFERS: RefCell<Option<RerouteBuffers>> = const { RefCell::new(None) };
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
    /// criticality `0..=1000` (`CRITICALITY_SCALE`). Critical nets route first
    /// (then `NetId` order) and weight PIP delay over congestion. An empty map
    /// is exactly [`Router::route`].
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

    /// Timing-driven routing with per-sink criticality (`(cell, logical port)`
    /// → `0..=1000`). Each net's sinks route in descending criticality order,
    /// and existing Steiner-tree wires are seeded with
    /// `sink_crit * delay_from_driver` so critical sinks branch near the
    /// driver. Nets absent from `net_criticality` use their max sink criticality.
    pub fn route_with_sink_criticality(
        &self,
        db: &dyn DeviceView,
        _arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        let mut nets = collect_nets(db, packed, pr, net_criticality, sink_criticality)?;
        nets.sort_by_key(route_order);
        let h_per_tile = cached_heuristic_per_tile(db);
        let mut st = RouteState::new(db.num_wires());
        let mut scratch = Scratch::new(db.num_wires());

        let mut pres_fac_fp: i64 = COST_SCALE / 2; // 0.5 in fixed-point
        for iter in 0..self.max_iters {
            for spec in &nets {
                if st.needs_reroute(spec.id) {
                    st.reroute(db, spec, pres_fac_fp, h_per_tile, &mut scratch, iter)?;
                }
            }
            if st.update_history() == 0 {
                // Atomic publication: replace `pr.net_pips` only on complete success.
                pr.net_pips = st.staged_pips;
                return Ok(());
            }
            pres_fac_fp = pres_fac_fp.saturating_mul(3) / 2;
        }

        let bad = nets.first().map_or(NetId(0), |s| s.id);
        Err(RouteError::Unroutable(bad, self.max_iters))
    }

    /// Rip up and reroute only `dirty_nets` (plus any nets that become
    /// congested with them during PathFinder negotiation), preserving all
    /// Selectively rip up and reroute only `dirty_nets` (plus any nets that become
    /// congested with them during PathFinder negotiation), preserving all other
    /// existing routes in `pr.net_pips`.
    ///
    /// **Precondition:** every net whose driver or sink wire changed must be listed
    /// in `dirty_nets`, and all non-dirty routes already present in `pr.net_pips`
    /// must be valid for the current placement/pin assignment.
    ///
    /// Atomic on failure: `pr.net_pips` is only updated when a 0-congestion
    /// route is found.
    #[allow(clippy::too_many_arguments)]
    pub fn reroute_nets(
        &self,
        db: &dyn DeviceView,
        _arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        dirty_nets: &[NetId],
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        if dirty_nets.is_empty() {
            return Ok(());
        }
        let mut nets = collect_nets(db, packed, pr, net_criticality, sink_criticality)?;
        nets.sort_by_key(route_order);
        let dirty_set: BTreeSet<NetId> = dirty_nets.iter().copied().collect();
        let h_per_tile = cached_heuristic_per_tile(db);
        let num_wires = db.num_wires();
        let (mut st, mut scratch) = REROUTE_BUFFERS.with(|cell| {
            if let Some(bufs) = cell.borrow_mut().take()
                && bufs.present_use.len() == num_wires
            {
                (
                    RouteState::from_buffers(bufs.present_use, bufs.history_fp),
                    bufs.scratch,
                )
            } else {
                (RouteState::new(num_wires), Scratch::new(num_wires))
            }
        });

        for spec in &nets {
            if !dirty_set.contains(&spec.id)
                && let Some(existing_pips) = pr.net_pips.get(&spec.id)
            {
                st.commit(db, spec, existing_pips.clone());
            }
        }

        let mut pres_fac_fp: i64 = COST_SCALE / 2;
        let mut result: Result<(), RouteError> = Err(RouteError::Unroutable(
            dirty_nets
                .first()
                .copied()
                .or_else(|| nets.first().map(|s| s.id))
                .unwrap_or(NetId(0)),
            self.max_iters,
        ));
        for iter in 0..self.max_iters {
            let mut iter_err = None;
            for spec in &nets {
                if st.needs_reroute(spec.id)
                    && let Err(e) = st.reroute(db, spec, pres_fac_fp, h_per_tile, &mut scratch, iter)
                {
                    iter_err = Some(e);
                    break;
                }
            }
            if let Some(e) = iter_err {
                result = Err(e);
                break;
            }
            if st.update_history() == 0 {
                pr.net_pips = std::mem::take(&mut st.staged_pips);
                result = Ok(());
                break;
            }
            pres_fac_fp = pres_fac_fp.saturating_mul(3) / 2;
        }

        let (present_use, history_fp) = st.reset_and_into_buffers();
        REROUTE_BUFFERS.with(|cell| {
            *cell.borrow_mut() = Some(RerouteBuffers {
                present_use,
                history_fp,
                scratch,
            });
        });
        result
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
/// spatial quadrant partitioning (modeled after nextpnr `router2`).
///
/// Quadrant workers route strictly-contained nets against a read-only snapshot
/// of `present_use`/`history_fp` and commit in fixed quadrant order `0..4`,
/// followed by serial routing of boundary-crossing nets. Within every bin nets
/// route in `(criticality desc, NetId)` order. Output is **bit-exact
/// identical** regardless of `num_threads`.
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
    /// Timing-driven parallel routing (see [`PathFinderRouter::route_with_criticality`]).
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

    /// Timing-driven parallel routing with per-sink criticality (see
    /// [`PathFinderRouter::route_with_sink_criticality`]); bit-exact across
    /// thread counts.
    pub fn route_with_sink_criticality(
        &self,
        db: &dyn DeviceView,
        _arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        net_criticality: &BTreeMap<NetId, u32>,
        sink_criticality: &BTreeMap<SinkCritKey, u32>,
    ) -> Result<(), RouteError> {
        use rayon::prelude::*;

        let nets = collect_nets(db, packed, pr, net_criticality, sink_criticality)?;
        let first_net = nets.first().map(|s| s.id);
        let num_wires = db.num_wires();
        let h_per_tile = cached_heuristic_per_tile(db);
        let mut st = RouteState::new(num_wires);
        let mut scratch = Scratch::new(num_wires);
        let mut quad_scratches: [Option<Scratch>; 4] = [None, None, None, None];
        let mut quad_uses: [Vec<u32>; 4] = Default::default();

        let mid_x = db.meta().width / 2;
        let mid_y = db.meta().height / 2;
        let classify = |w: WireId| -> u8 {
            let c = db
                .wire_coord(w)
                .unwrap_or(siloom_physdb::TileCoord { x: 0, y: 0 });
            let qx = u8::from(c.x >= mid_x);
            let qy = u8::from(c.y >= mid_y);
            1u8 << (qy * 2 + qx)
        };

        // Partition nets deterministically into 4 spatial quadrants + 1 crossing bin.
        let mut quad_bins: [Vec<NetSpec>; 4] = Default::default();
        let mut crossing: Vec<NetSpec> = Vec::new();
        for spec in nets {
            let q_mask = spec
                .sinks
                .iter()
                .fold(classify(spec.drv), |m, &w| m | classify(w));
            if q_mask.count_ones() == 1 {
                quad_bins[q_mask.trailing_zeros() as usize].push(spec);
            } else {
                crossing.push(spec);
            }
        }
        for bin in &mut quad_bins {
            bin.sort_by_key(route_order);
        }
        crossing.sort_by_key(route_order);

        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(self.num_threads.max(1))
            .build()
            .map_err(|_| RouteError::Unroutable(first_net.unwrap_or(NetId(0)), 0))?;

        let mut pres_fac_fp: i64 = COST_SCALE / 2;
        for iter in 0..self.max_iters {
            // 1. Select (from the previous iteration's congestion) and rip up the quadrant
            //    nets to reroute before the snapshot, so each quadrant sees a clean baseline.
            let selected: Vec<Vec<bool>> = quad_bins
                .iter()
                .map(|bin| bin.iter().map(|s| st.needs_reroute(s.id)).collect())
                .collect();
            for (bin, sel) in quad_bins.iter().zip(&selected) {
                for (spec, _) in bin.iter().zip(sel).filter(|(_, s)| **s) {
                    st.rip_up(spec.id);
                }
            }

            // 2. Route the 4 quadrants in parallel against a shared read-only snapshot.
            //    Collect an indexed Vec<Result<...>> so error selection is deterministic in quadrant order.
            let pres_snap = &st.present_use;
            let hist_snap = &st.history_fp;
            let quad_results: Vec<Result<Vec<Vec<PipId>>, RouteError>> = pool.install(|| {
                quad_bins
                    .par_iter()
                    .zip(selected.par_iter())
                    .zip(quad_scratches.par_iter_mut())
                    .zip(quad_uses.par_iter_mut())
                    .map(|(((bin, sel), q_scratch), local_use)| {
                        let mut out = Vec::with_capacity(bin.len());
                        if !sel.contains(&true) {
                            return Ok(out);
                        }
                        if local_use.len() != num_wires {
                            *local_use = pres_snap.clone();
                        } else {
                            local_use.copy_from_slice(pres_snap);
                        }
                        let local_scratch =
                            q_scratch.get_or_insert_with(|| Scratch::new(num_wires));
                        for (spec, _) in bin.iter().zip(sel).filter(|(_, s)| **s) {
                            let cost = CostModel {
                                present_use: local_use,
                                history_fp: hist_snap,
                                pres_fac_fp,
                                h_per_tile,
                            };
                            let pips = route_net(db, spec, &cost, local_scratch)
                                .ok_or(RouteError::Unroutable(spec.id, iter + 1))?;
                            for w in net_used_wires(db, spec.drv, &pips) {
                                local_use[w.0 as usize] += 1;
                            }
                            out.push(pips);
                        }
                        Ok(out)
                    })
                    .collect()
            });

            // 3. Deterministic commit of quadrants 0..4 in fixed order.
            for ((bin, sel), res) in quad_bins.iter().zip(&selected).zip(quad_results) {
                let routed = bin.iter().zip(sel).filter(|(_, s)| **s);
                for ((spec, _), pips) in routed.zip(res?) {
                    st.commit(db, spec, pips);
                }
            }

            // 3b. Deterministic cross-bin symmetry breaker: if two parallel quadrants
            //     picked overlapping wires, serially reroute only the conflicting quadrant
            //     nets in canonical (criticality, NetId) order so equal-cost ties cannot livelock!
            let mut conflicted: Vec<&NetSpec> = quad_bins
                .iter()
                .flatten()
                .filter(|spec| {
                    st.net_wires
                        .get(&spec.id)
                        .is_some_and(|ws| ws.iter().any(|w| st.present_use[w.0 as usize] > 1))
                })
                .collect();
            conflicted.sort_by_key(|s| route_order(s));
            for spec in conflicted {
                st.reroute(db, spec, pres_fac_fp, h_per_tile, &mut scratch, iter)?;
            }

            // 4. Route boundary-crossing nets serially in deterministic order.
            for spec in &crossing {
                if st.needs_reroute(spec.id) {
                    st.reroute(db, spec, pres_fac_fp, h_per_tile, &mut scratch, iter)?;
                }
            }

            if st.update_history() == 0 {
                pr.net_pips = st.staged_pips;
                return Ok(());
            }
            pres_fac_fp = pres_fac_fp.saturating_mul(3) / 2;
        }

        Err(RouteError::Unroutable(
            first_net.unwrap_or(NetId(0)),
            self.max_iters,
        ))
    }

    /// Rip up and reroute only `dirty_nets` (see [`PathFinderRouter::reroute_nets`]).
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
        PathFinderRouter {
            max_iters: self.max_iters,
        }
        .reroute_nets(
            db,
            arch,
            packed,
            pr,
            dirty_nets,
            net_criticality,
            sink_criticality,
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

        // Verify cached heuristic matches direct computation on a >1024-PIP grid.
        assert!(db.num_pips() > 1024);
        assert_eq!(cached_heuristic_per_tile(&db), heuristic_per_tile(&db));
        assert_eq!(cached_heuristic_per_tile(&db), heuristic_per_tile(&db));
    }
}
