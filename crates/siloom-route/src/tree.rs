//! Routing of one net: its Steiner tree and the branches kept on rip-up.

use crate::MAX_ZERO_CRIT_SEEDS;
use crate::graph::{UphillGraph, WIRE_FLAG_HAS_DOWNHILL, graph_downhill};
use crate::heap::Scratch;
use crate::net::NetSpec;
use crate::search::{
    BackwardSearch, CostModel, ForwardSearch, SearchMode, astar_backward_single_sink,
    astar_to_target, clock_tap_backward,
};
use crate::state::{RouteState, allow_clock_restricted_for_iter};
use siloom_physdb::{FastEdge, FastRouterGraph, PipId, WireId};
use std::collections::BTreeMap;

/// Expanding per-net bounding-box margin by PathFinder iteration, capped at 12
/// tiles on middle iterations and falling back to unbounded (`None`) on the
/// final passes so congested nets can always explore wide conflict-free detours.
#[inline]
pub(crate) fn bb_margin_for_iter(iter: usize, max_iters: usize) -> Option<i32> {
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

/// Minimum sink count on non-clock nets to try a per-sink bounding box first
/// during early iterations.
pub(crate) const SINK_BB_MIN_SINKS: usize = 32;

/// Minimum sink count for connection-level partial rip-up on conflicted nets.
pub(crate) const PARTIAL_MIN_SINKS: usize = 2;

/// Surviving clean branches of a partially ripped-up multi-sink net.
pub(crate) struct Keep {
    pub(crate) wires: Vec<(WireId, i64)>,
    pub(crate) pips: Vec<PipId>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum BranchState {
    Unknown,
    Clean,
    Dirty,
}

/// Decide which branches of `spec`'s current route survive a rip-up. Returns
/// `None` to request a whole-net reroute (small net, no previous route, driver
/// contested, non-tree PIPs, or nothing worth keeping).
pub(crate) fn compute_keep(
    graph: &FastRouterGraph<'_>,
    state: &RouteState,
    spec: &NetSpec,
) -> Option<Keep> {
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
pub(crate) struct NetRouteConfig<'a> {
    pub(crate) bb_margin: Option<i32>,
    pub(crate) allow_clock_restricted: bool,
    pub(crate) allow_sink_bb: bool,
    pub(crate) keep: Option<&'a Keep>,
}

impl<'a> NetRouteConfig<'a> {
    pub(crate) fn for_iter(iter: usize, max_iters: usize, keep: Option<&'a Keep>) -> Self {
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
pub(crate) fn route_net(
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
            let found = astar_backward_single_sink(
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
                    astar_backward_single_sink(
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
                    _ => astar_to_target(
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
            .or_else(|| astar_to_target(graph, spec, cost, s, base_req))
            .or_else(|| {
                if tree.len() > MAX_ZERO_CRIT_SEEDS * 2 {
                    astar_to_target(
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
                astar_to_target(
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
            near.or_else(|| astar_to_target(graph, spec, cost, s, base_req))
                .or_else(|| {
                    if restricted {
                        astar_to_target(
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
