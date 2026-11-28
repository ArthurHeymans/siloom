//! Deterministic negotiated-congestion Dijkstra router (fixed-point integer
//! costs, explicit tie-breaking, atomic publication on success).

use siloom_ir::NetId;
use siloom_physdb::{Arch, DeviceView, PackedDesign, PipId, PlacedRouted, WireId};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};
use thiserror::Error;

const COST_SCALE: i64 = 1024;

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

/// Deterministic PathFinder router using fixed-point integer costs and
/// guaranteed-admissible Dijkstra (`h = 0`) as the Gate-0 reference.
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
    fn route_net_dijkstra(
        db: &dyn DeviceView,
        drv_wire: WireId,
        sink_wires: &[WireId],
        present_use: &[u32],
        history_fp: &[i64],
        pres_fac_fp: i64,
    ) -> Option<Vec<PipId>> {
        let mut net_pips: BTreeSet<PipId> = BTreeSet::new();
        let mut tree_wires: BTreeSet<WireId> = BTreeSet::new();
        tree_wires.insert(drv_wire);

        for &target in sink_wires {
            if tree_wires.contains(&target) {
                continue;
            }
            let mut dist: HashMap<WireId, i64> = HashMap::new();
            let mut parent: HashMap<WireId, (WireId, PipId)> = HashMap::new();
            // Explicit deterministic tie-breaker: lowest cost, then lowest WireId.
            let mut heap: BinaryHeap<(Reverse<i64>, Reverse<WireId>)> = BinaryHeap::new();

            for &tw in &tree_wires {
                dist.insert(tw, 0);
                heap.push((Reverse(0), Reverse(tw)));
            }

            let mut found = false;
            while let Some((Reverse(g_u), Reverse(u))) = heap.pop() {
                if g_u > *dist.get(&u).unwrap_or(&i64::MAX) {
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
                    let step = if tree_wires.contains(&v) {
                        base * COST_SCALE
                    } else {
                        let occ = present_use[v.0 as usize] as i64;
                        let hist = COST_SCALE + history_fp[v.0 as usize];
                        let pres = COST_SCALE + pres_fac_fp * occ;
                        // Fixed-point multiplication: base * (hist/SCALE) * (pres/SCALE) * SCALE
                        base.saturating_mul(hist)
                            .saturating_mul(pres)
                            .saturating_div(COST_SCALE)
                    };
                    let cand = g_u.saturating_add(step);
                    let cur_best = *dist.get(&v).unwrap_or(&i64::MAX);
                    if cand < cur_best {
                        dist.insert(v, cand);
                        parent.insert(v, (u, pip_id));
                        heap.push((Reverse(cand), Reverse(v)));
                    }
                }
            }

            if !found {
                return None;
            }

            let mut cur = target;
            while !tree_wires.contains(&cur) {
                let (prev, pip_id) = parent[&cur];
                net_pips.insert(pip_id);
                tree_wires.insert(cur);
                cur = prev;
            }
        }

        Some(net_pips.into_iter().collect())
    }
}

impl Router for PathFinderRouter {
    fn route(
        &self,
        db: &dyn DeviceView,
        _arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
    ) -> Result<(), RouteError> {
        let netlist = &packed.netlist;
        let num_wires = db.num_wires();
        let mut present_use = vec![0u32; num_wires];
        let mut history_fp = vec![0i64; num_wires];
        let mut net_wires: BTreeMap<NetId, Vec<WireId>> = BTreeMap::new();
        let mut staged_pips: BTreeMap<NetId, Vec<PipId>> = BTreeMap::new();

        // Collect routable nets in deterministic NetId order.
        let mut routable: Vec<(NetId, WireId, Vec<WireId>)> = Vec::new();
        for net in &netlist.nets {
            let Some(drv) = &net.driver else {
                continue;
            };
            if net.users.is_empty() {
                continue;
            }
            let drv_bel = pr.cell_to_bel[&drv.cell];
            let drv_port = packed.physical_pin(drv.cell, netlist.interner.resolve(drv.port));
            let drv_wire = db
                .bel_pin_wire(drv_bel, drv_port)
                .ok_or_else(|| RouteError::MissingPin {
                    net: net.id,
                    pin: drv_port.to_owned(),
                })?;

            let mut sinks = Vec::with_capacity(net.users.len());
            for u in &net.users {
                let u_bel = pr.cell_to_bel[&u.cell];
                let u_port = packed.physical_pin(u.cell, netlist.interner.resolve(u.port));
                let u_wire = db
                    .bel_pin_wire(u_bel, u_port)
                    .ok_or_else(|| RouteError::MissingPin {
                        net: net.id,
                        pin: u_port.to_owned(),
                    })?;
                sinks.push(u_wire);
            }
            routable.push((net.id, drv_wire, sinks));
        }

        let mut pres_fac_fp: i64 = COST_SCALE / 2; // 0.5 in fixed-point
        for iter in 0..self.max_iters {
            for &(net_id, drv_wire, ref sinks) in &routable {
                if let Some(old_ws) = net_wires.remove(&net_id) {
                    for w in old_ws {
                        present_use[w.0 as usize] = present_use[w.0 as usize].saturating_sub(1);
                    }
                }
                let pips = Self::route_net_dijkstra(
                    db,
                    drv_wire,
                    sinks,
                    &present_use,
                    &history_fp,
                    pres_fac_fp,
                )
                .ok_or(RouteError::Unroutable(net_id, iter + 1))?;

                let mut used = BTreeSet::new();
                used.insert(drv_wire);
                for &pip_id in &pips {
                    if let (Some(src), Some(dst)) = (db.pip_src(pip_id), db.pip_dst(pip_id)) {
                        used.insert(src);
                        used.insert(dst);
                    }
                }
                for &w in &used {
                    present_use[w.0 as usize] += 1;
                }
                net_wires.insert(net_id, used.into_iter().collect());
                staged_pips.insert(net_id, pips);
            }

            let mut congested = 0usize;
            for (i, &occ) in present_use.iter().enumerate() {
                if occ > 1 {
                    congested += 1;
                    history_fp[i] = history_fp[i]
                        .saturating_add((COST_SCALE / 2) * (occ - 1) as i64);
                }
            }
            if congested == 0 {
                // Atomic publication: replace `pr.net_pips` only on complete success.
                pr.net_pips = staged_pips;
                return Ok(());
            }
            pres_fac_fp = pres_fac_fp.saturating_mul(3) / 2;
        }

        let bad = routable.first().map_or(NetId(0), |&(nid, _, _)| nid);
        Err(RouteError::Unroutable(bad, self.max_iters))
    }
}

/// Deterministic parallel PathFinder router using `rayon` with fixed-bin
/// spatial quadrant partitioning (modeled after nextpnr `router2`).
///
/// Quadrant workers route strictly-contained nets against a read-only snapshot
/// of `present_use`/`history_fp` and commit in fixed quadrant order `0..4`,
/// followed by serial routing of boundary-crossing nets. Output is **bit-exact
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

impl Router for ParallelPathFinderRouter {
    fn route(
        &self,
        db: &dyn DeviceView,
        _arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
    ) -> Result<(), RouteError> {
        use rayon::prelude::*;

        let netlist = &packed.netlist;
        let num_wires = db.num_wires();
        let mut present_use = vec![0u32; num_wires];
        let mut history_fp = vec![0i64; num_wires];
        let mut net_wires: BTreeMap<NetId, Vec<WireId>> = BTreeMap::new();
        let mut staged_pips: BTreeMap<NetId, Vec<PipId>> = BTreeMap::new();

        let mid_x = db.meta().width / 2;
        let mid_y = db.meta().height / 2;

        // Partition nets deterministically into 4 spatial quadrants + 1 crossing bin.
        type NetSpec = (NetId, WireId, Vec<WireId>);
        let mut quad_bins: [Vec<NetSpec>; 4] = [Vec::new(), Vec::new(), Vec::new(), Vec::new()];
        let mut crossing: Vec<NetSpec> = Vec::new();
        let mut first_net: Option<NetId> = None;

        for net in &netlist.nets {
            let Some(drv) = &net.driver else { continue };
            if net.users.is_empty() {
                continue;
            }
            if first_net.is_none() {
                first_net = Some(net.id);
            }
            let drv_bel = pr.cell_to_bel[&drv.cell];
            let drv_port = packed.physical_pin(drv.cell, netlist.interner.resolve(drv.port));
            let drv_wire = db
                .bel_pin_wire(drv_bel, drv_port)
                .ok_or_else(|| RouteError::MissingPin {
                    net: net.id,
                    pin: drv_port.to_owned(),
                })?;

            let mut sinks = Vec::with_capacity(net.users.len());
            let mut q_mask: u8 = 0;
            let classify_w = |w: WireId| -> u8 {
                let c = db.wire_coord(w).unwrap_or(siloom_physdb::TileCoord { x: 0, y: 0 });
                let qx = u8::from(c.x >= mid_x);
                let qy = u8::from(c.y >= mid_y);
                1u8 << (qy * 2 + qx)
            };
            q_mask |= classify_w(drv_wire);

            for u in &net.users {
                let u_bel = pr.cell_to_bel[&u.cell];
                let u_port = packed.physical_pin(u.cell, netlist.interner.resolve(u.port));
                let u_wire = db
                    .bel_pin_wire(u_bel, u_port)
                    .ok_or_else(|| RouteError::MissingPin {
                        net: net.id,
                        pin: u_port.to_owned(),
                    })?;
                q_mask |= classify_w(u_wire);
                sinks.push(u_wire);
            }

            let spec = (net.id, drv_wire, sinks);
            if q_mask.count_ones() == 1 {
                let q_idx = q_mask.trailing_zeros() as usize;
                quad_bins[q_idx].push(spec);
            } else {
                crossing.push(spec);
            }
        }

        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(self.num_threads.max(1))
            .build()
            .map_err(|_| RouteError::Unroutable(first_net.unwrap_or(NetId(0)), 0))?;

        let mut pres_fac_fp: i64 = COST_SCALE / 2;
        for iter in 0..self.max_iters {
            // 1. Rip up all quadrant nets before snapshot so each quadrant sees clean baseline.
            for bin in &quad_bins {
                for &(net_id, _, _) in bin {
                    if let Some(old_ws) = net_wires.remove(&net_id) {
                        for w in old_ws {
                            present_use[w.0 as usize] = present_use[w.0 as usize].saturating_sub(1);
                        }
                    }
                }
            }

            // 2. Route the 4 quadrants in parallel against a shared read-only snapshot.
            //    Collect an indexed Vec<Result<...>> so error selection is deterministic in quadrant order.
            let pres_snap = &present_use;
            let hist_snap = &history_fp;
            let quad_results: Vec<Result<Vec<(NetId, WireId, Vec<PipId>)>, RouteError>> =
                pool.install(|| {
                    quad_bins
                        .par_iter()
                        .map(|bin| {
                            let mut local_use = pres_snap.clone();
                            let mut out = Vec::with_capacity(bin.len());
                            for &(net_id, drv_wire, ref sinks) in bin {
                                let pips = PathFinderRouter::route_net_dijkstra(
                                    db,
                                    drv_wire,
                                    sinks,
                                    &local_use,
                                    hist_snap,
                                    pres_fac_fp,
                                )
                                .ok_or(RouteError::Unroutable(net_id, iter + 1))?;
                                let mut used = BTreeSet::new();
                                used.insert(drv_wire);
                                for &pid in &pips {
                                    if let (Some(s), Some(d)) = (db.pip_src(pid), db.pip_dst(pid)) {
                                        used.insert(s);
                                        used.insert(d);
                                    }
                                }
                                for &w in &used {
                                    local_use[w.0 as usize] += 1;
                                }
                                out.push((net_id, drv_wire, pips));
                            }
                            Ok(out)
                        })
                        .collect()
                });

            // 3. Deterministic commit of quadrants 0..4 in fixed order.
            for res in quad_results {
                let q_out = res?;
                for (net_id, drv_wire, pips) in q_out {
                    let mut used = BTreeSet::new();
                    used.insert(drv_wire);
                    for &pid in &pips {
                        if let (Some(s), Some(d)) = (db.pip_src(pid), db.pip_dst(pid)) {
                            used.insert(s);
                            used.insert(d);
                        }
                    }
                    for &w in &used {
                        present_use[w.0 as usize] += 1;
                    }
                    net_wires.insert(net_id, used.into_iter().collect());
                    staged_pips.insert(net_id, pips);
                }
            }

            // 3b. Deterministic cross-bin symmetry breaker: if two parallel quadrants
            //     picked overlapping wires, serially reroute only the conflicting quadrant
            //     nets in canonical NetId order so equal-cost ties cannot livelock!
            let mut conflicted_quad: Vec<(NetId, WireId, Vec<WireId>)> = Vec::new();
            for bin in &quad_bins {
                for &(net_id, drv_wire, ref sinks) in bin {
                    if let Some(ws) = net_wires.get(&net_id) {
                        if ws.iter().any(|w| present_use[w.0 as usize] > 1) {
                            conflicted_quad.push((net_id, drv_wire, sinks.clone()));
                        }
                    }
                }
            }
            conflicted_quad.sort_by_key(|&(nid, _, _)| nid);
            for (net_id, drv_wire, sinks) in conflicted_quad {
                if let Some(old_ws) = net_wires.remove(&net_id) {
                    for w in old_ws {
                        present_use[w.0 as usize] = present_use[w.0 as usize].saturating_sub(1);
                    }
                }
                let pips = PathFinderRouter::route_net_dijkstra(
                    db,
                    drv_wire,
                    &sinks,
                    &present_use,
                    &history_fp,
                    pres_fac_fp,
                )
                .ok_or(RouteError::Unroutable(net_id, iter + 1))?;
                let mut used = BTreeSet::new();
                used.insert(drv_wire);
                for &pid in &pips {
                    if let (Some(s), Some(d)) = (db.pip_src(pid), db.pip_dst(pid)) {
                        used.insert(s);
                        used.insert(d);
                    }
                }
                for &w in &used {
                    present_use[w.0 as usize] += 1;
                }
                net_wires.insert(net_id, used.into_iter().collect());
                staged_pips.insert(net_id, pips);
            }

            // 4. Route boundary-crossing nets serially in deterministic NetId order.
            for &(net_id, drv_wire, ref sinks) in &crossing {
                if let Some(old_ws) = net_wires.remove(&net_id) {
                    for w in old_ws {
                        present_use[w.0 as usize] = present_use[w.0 as usize].saturating_sub(1);
                    }
                }
                let pips = PathFinderRouter::route_net_dijkstra(
                    db,
                    drv_wire,
                    sinks,
                    &present_use,
                    &history_fp,
                    pres_fac_fp,
                )
                .ok_or(RouteError::Unroutable(net_id, iter + 1))?;

                let mut used = BTreeSet::new();
                used.insert(drv_wire);
                for &pid in &pips {
                    if let (Some(s), Some(d)) = (db.pip_src(pid), db.pip_dst(pid)) {
                        used.insert(s);
                        used.insert(d);
                    }
                }
                for &w in &used {
                    present_use[w.0 as usize] += 1;
                }
                net_wires.insert(net_id, used.into_iter().collect());
                staged_pips.insert(net_id, pips);
            }

            let mut congested = 0usize;
            for (i, &occ) in present_use.iter().enumerate() {
                if occ > 1 {
                    congested += 1;
                    history_fp[i] =
                        history_fp[i].saturating_add((COST_SCALE / 2) * (occ - 1) as i64);
                }
            }
            if congested == 0 {
                pr.net_pips = staged_pips;
                return Ok(());
            }
            pres_fac_fp = pres_fac_fp.saturating_mul(3) / 2;
        }

        Err(RouteError::Unroutable(
            first_net.unwrap_or(NetId(0)),
            self.max_iters,
        ))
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
}
