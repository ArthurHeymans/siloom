//! Detours that repair hold violations.

use crate::{RouteDiff, RouteTarget};
use siloom_ir::NetId;
use siloom_physdb::{PipId, PlacedRouted, WireId};
use std::collections::{BTreeMap, BTreeSet};

/// Bounded, conflict-free detour reroute for a single hold-violating sink
/// branch (`target_sink` on `net_id`).
///
/// Preserves the shared trunk and all other sinks of `net_id`, never bumps
/// any other net, and searches for a longer min-corner path (`>= cur_min +
/// min_delay_increase_ps`) whose max-corner delay stays within
/// `cur_max + max_setup_budget_ps`. Returns an empty [`RouteDiff`] if no
/// improving legal detour exists.
pub fn reroute_sink_for_hold(
    target: RouteTarget<'_>,
    pr: &mut PlacedRouted,
    net_id: NetId,
    target_sink: WireId,
    min_delay_increase_ps: i32,
    max_setup_budget_ps: i32,
) -> RouteDiff {
    use std::cmp::Reverse;
    use std::collections::{BinaryHeap, VecDeque};

    let RouteTarget { db, packed, .. } = target;
    if min_delay_increase_ps <= 0 || packed.netlist.nets[net_id].is_clock {
        return RouteDiff::default();
    }
    let Some(existing_pips) = pr.net_pips.get(&net_id) else {
        return RouteDiff::default();
    };
    let net = &packed.netlist.nets[net_id];
    let Some(drv) = &net.driver else {
        return RouteDiff::default();
    };
    let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) else {
        return RouteDiff::default();
    };
    let drv_port = packed.netlist.interner.resolve(drv.port);
    let Some(drv_wire) = db.bel_pin_wire(drv_bel, drv_port) else {
        return RouteDiff::default();
    };
    if drv_wire == target_sink {
        return RouteDiff::default();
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
        return RouteDiff::default();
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
        return RouteDiff::default();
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
        return RouteDiff::default();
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
                            (false, false) => u_min > b_min || (u_min == b_min && u_max < b_max),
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
        return RouteDiff::default();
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
    RouteDiff {
        touched: vec![net_id],
        previous: vec![(net_id, Some(previous))],
    }
}
