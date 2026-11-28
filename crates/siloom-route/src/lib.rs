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
