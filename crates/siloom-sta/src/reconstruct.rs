//! Worst-path reconstruction with HDL provenance.

use crate::EndpointKey;
use crate::clocks::clamp_i64_to_i32;
use crate::filters::{ClassKey, ClassNetArrival, PathCandidate, PredArc, class_arrival_get};
use crate::paths::{CheckKind, PathStage, TimingPath, resolve_stage_sources};
use rustc_hash::FxHashSet;
use siloom_ir::Netlist;

pub(crate) fn build_worst_paths(
    netlist: &Netlist,
    class_keys: &[ClassKey],
    net_arrivals: &[Vec<(usize, ClassNetArrival)>],
    mut cands: Vec<PathCandidate>,
    max_paths: usize,
) -> Vec<TimingPath> {
    if max_paths == 0 || cands.is_empty() {
        return Vec::new();
    }
    cands.sort_by(|a, b| {
        a.slack_ps
            .cmp(&b.slack_ps)
            .then_with(|| a.sink_key.cmp(&b.sink_key))
            .then_with(|| a.class_id.cmp(&b.class_id))
    });
    let mut seen_ep: FxHashSet<EndpointKey> = FxHashSet::default();
    let mut out = Vec::new();
    for cand in cands {
        if !seen_ep.insert(cand.sink_key.clone()) {
            continue;
        }
        let path = reconstruct_path(netlist, class_keys, net_arrivals, &cand);
        out.push(path);
        if out.len() >= max_paths {
            break;
        }
    }
    out
}

pub(crate) fn reconstruct_path(
    netlist: &Netlist,
    class_keys: &[ClassKey],
    net_arrivals: &[Vec<(usize, ClassNetArrival)>],
    cand: &PathCandidate,
) -> TimingPath {
    let mut rev_stages: Vec<PathStage> = Vec::new();

    let (ep_name, ep_cell_name, ep_cell_kind) = match (cand.endpoint_cell, &cand.endpoint_port) {
        (Some(cid), Some(pin)) => {
            let c = &netlist.cells[cid];
            let kind = netlist.interner.resolve(c.kind).to_owned();
            (format!("{}/{pin}", c.hier_name), c.hier_name.clone(), kind)
        }
        _ => {
            let nname = netlist.nets[cand.endpoint_net].hier_name.clone();
            (nname.clone(), nname, "PORT".to_owned())
        }
    };
    let endpoint_sources = resolve_stage_sources(
        netlist,
        cand.endpoint_cell,
        Some(cand.endpoint_net),
        cand.endpoint_io_net,
    );
    rev_stages.push(PathStage {
        cell: cand.endpoint_cell,
        cell_name: ep_cell_name,
        cell_kind: ep_cell_kind,
        in_port: cand.endpoint_port.clone(),
        out_port: cand.endpoint_out_port.clone(),
        net: Some(cand.endpoint_net),
        net_name: Some(netlist.nets[cand.endpoint_net].hier_name.clone()),
        cell_delay_ps: clamp_i64_to_i32(cand.endpoint_cell_delay_ps),
        wire_delay_ps: clamp_i64_to_i32(cand.wire_delay_ps),
        arrival_ps: clamp_i64_to_i32(cand.arrival_ps),
        sources: endpoint_sources.clone(),
    });

    let mut cur_net = cand.endpoint_net;
    let mut guard = 0usize;
    let max_hops = netlist.nets.len().saturating_add(1);
    while guard < max_hops {
        guard += 1;
        let Some(arr) = class_arrival_get(&net_arrivals[cur_net.0 as usize], cand.class_id) else {
            break;
        };
        let (pred_opt, drv_arr) = match cand.check {
            CheckKind::Setup => (&arr.pred_max, arr.max.unwrap_or(0)),
            CheckKind::Hold => (&arr.pred_min, arr.min.unwrap_or(0)),
        };
        let Some(pred) = pred_opt else {
            break;
        };
        let cur_net_name = netlist.nets[cur_net].hier_name.clone();
        match pred {
            PredArc::Startpoint {
                cell,
                clock_port,
                out_port,
                io_net,
                delay_ps,
            } => {
                let (cname, ckind) = match *cell {
                    Some(cid) => {
                        let c = &netlist.cells[cid];
                        (
                            c.hier_name.clone(),
                            netlist.interner.resolve(c.kind).to_owned(),
                        )
                    }
                    None => (cur_net_name.clone(), "PORT".to_owned()),
                };
                rev_stages.push(PathStage {
                    cell: *cell,
                    cell_name: cname,
                    cell_kind: ckind,
                    in_port: clock_port.clone(),
                    out_port: out_port.clone(),
                    net: Some(cur_net),
                    net_name: Some(cur_net_name),
                    cell_delay_ps: clamp_i64_to_i32(*delay_ps),
                    wire_delay_ps: 0,
                    arrival_ps: clamp_i64_to_i32(drv_arr),
                    sources: resolve_stage_sources(netlist, *cell, Some(cur_net), *io_net),
                });
                break;
            }
            PredArc::CombStep {
                cell,
                in_port,
                out_port,
                in_net,
                cell_delay_ps,
                wire_delay_ps,
            } => {
                let c = &netlist.cells[*cell];
                rev_stages.push(PathStage {
                    cell: Some(*cell),
                    cell_name: c.hier_name.clone(),
                    cell_kind: netlist.interner.resolve(c.kind).to_owned(),
                    in_port: Some(in_port.clone()),
                    out_port: Some(out_port.clone()),
                    net: Some(cur_net),
                    net_name: Some(cur_net_name),
                    cell_delay_ps: clamp_i64_to_i32(*cell_delay_ps),
                    wire_delay_ps: clamp_i64_to_i32(*wire_delay_ps),
                    arrival_ps: clamp_i64_to_i32(drv_arr),
                    sources: resolve_stage_sources(netlist, Some(*cell), Some(cur_net), None),
                });
                cur_net = *in_net;
            }
        }
    }

    rev_stages.reverse();
    TimingPath {
        check: cand.check,
        launch_clock: class_keys[cand.class_id].clock.clone(),
        capture_clock: cand.capture_clock.clone(),
        endpoint_name: ep_name,
        endpoint_sources,
        arrival_ps: clamp_i64_to_i32(cand.arrival_ps),
        required_ps: clamp_i64_to_i32(cand.required_ps),
        slack_ps: clamp_i64_to_i32(cand.slack_ps),
        setup_ps: clamp_i64_to_i32(cand.setup_ps),
        stages: rev_stages,
    }
}
