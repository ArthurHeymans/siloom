//! Path-exception filters (`-from`/`-to`), I/O delay resolution, and STA graph types.

use crate::clocks::{ClockInfo, NameIndex};
use crate::paths::CheckKind;
use crate::sdc::{IoDelayEntry, PathFilter, TargetKind};
use crate::{EndpointKey, StaError, SymPinKey};
use rustc_hash::FxHashMap;
use siloom_ir::{CellId, NetId, Netlist, PortDir};
use siloom_physdb::{CellRole, ClockEdge, DelayPair, DelayPs};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum LaunchKind {
    Reg,
    IoConstrained,
    IoUnconstrained,
    Constant,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct ClassKey {
    pub(crate) kind: LaunchKind,
    pub(crate) clock: Option<String>,
    pub(crate) launch_edge: ClockEdge,
    /// Sorted `(exception_idx, matched_from_specificity)` pairs for this launch.
    pub(crate) from_matches: Vec<(u32, u8)>,
}

#[derive(Debug, Clone)]
pub(crate) enum PredArc {
    Startpoint {
        cell: Option<CellId>,
        clock_port: Option<String>,
        out_port: Option<String>,
        io_net: Option<NetId>,
        delay_ps: i64,
    },
    CombStep {
        cell: CellId,
        in_port: String,
        out_port: String,
        in_net: NetId,
        cell_delay_ps: i64,
        wire_delay_ps: i64,
    },
}

#[derive(Debug, Clone, Default)]
pub(crate) struct ClassNetArrival {
    pub(crate) max: Option<i64>,
    pub(crate) min: Option<i64>,
    pub(crate) pred_max: Option<PredArc>,
    pub(crate) pred_min: Option<PredArc>,
}

#[derive(Debug, Clone)]
pub(crate) struct ResolvedIoDelay {
    pub(crate) net: NetId,
    pub(crate) clock_info: ClockInfo,
    pub(crate) min: Option<DelayPs>,
    pub(crate) max: Option<DelayPs>,
}

#[derive(Debug, Clone)]
pub(crate) struct CaptureEndpoint {
    pub(crate) sink_key: EndpointKey,
    pub(crate) sym_key: Option<SymPinKey>,
    pub(crate) cell: Option<CellId>,
    pub(crate) in_port: Option<String>,
    pub(crate) io_out_port: Option<String>,
    pub(crate) net: NetId,
    /// Optional pad/port net when `set_output_delay` targeted an `IOB`'s pad net.
    pub(crate) io_net: Option<NetId>,
    pub(crate) capture_clock: Option<ClockInfo>,
    pub(crate) capture_edge: ClockEdge,
    pub(crate) capture_clock_pin: Option<SymPinKey>,
    pub(crate) is_io: bool,
    /// `Some((max_offset, min_offset))` for constrained outputs, where a `None`
    /// offset skips that corner's check; `None` for registers or unconstrained I/O.
    pub(crate) output_delay: Option<(Option<i64>, Option<i64>)>,
    /// Output buffer cell delay (to `Arch::io_pad_port` or the pad-side port) for constrained I/O.
    pub(crate) io_cell_delay: DelayPair,
    pub(crate) io_arc_estimated: bool,
    pub(crate) setup_time_ps: i64,
    pub(crate) hold_time_ps: i64,
}

pub(crate) struct PathCandidate {
    pub(crate) check: CheckKind,
    pub(crate) slack_ps: i64,
    pub(crate) arrival_ps: i64,
    pub(crate) required_ps: i64,
    pub(crate) setup_ps: i64,
    pub(crate) sink_key: EndpointKey,
    pub(crate) endpoint_cell: Option<CellId>,
    pub(crate) endpoint_port: Option<String>,
    pub(crate) endpoint_out_port: Option<String>,
    pub(crate) endpoint_net: NetId,
    pub(crate) endpoint_io_net: Option<NetId>,
    pub(crate) endpoint_cell_delay_ps: i64,
    pub(crate) wire_delay_ps: i64,
    pub(crate) class_id: usize,
    pub(crate) capture_clock: Option<String>,
}

fn register_matches(pattern: &str, netlist: &Netlist, idx: &NameIndex<'_>, cell: CellId) -> bool {
    let cell = &netlist.cells[cell];
    let name = cell.hier_name.as_str();
    pattern
        .strip_suffix('*')
        .map_or(name == pattern, |prefix| name.starts_with(prefix))
        && idx.arch.cell_role(netlist, cell) == CellRole::Register
}

pub(crate) fn validate_path_filter(
    filter: &PathFilter,
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    clock_infos: &FxHashMap<String, ClockInfo>,
    net_to_clock: &FxHashMap<NetId, ClockInfo>,
) -> Result<(), StaError> {
    match filter {
        PathFilter::Clock(c) => {
            if !clock_infos.contains_key(c) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_clocks {c}` matched no clock"
                )));
            }
        }
        PathFilter::Port(p) => {
            if !idx.top_port_to_net.contains_key(p.as_str()) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_ports {p}` matched no top-level port"
                )));
            }
        }
        PathFilter::Net(n) => {
            if !idx.raw_net_name_to_id.contains_key(n.as_str()) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_nets {n}` matched no net"
                )));
            }
        }
        PathFilter::Register(pattern) => {
            if !netlist
                .cells
                .iter()
                .any(|cell| register_matches(pattern, netlist, idx, cell.id))
            {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_regs {pattern}` matched no register"
                )));
            }
        }
        PathFilter::Cell(c) => {
            if !idx.cell_name_to_id.contains_key(c.as_str()) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_cells {c}` matched no cell"
                )));
            }
        }
        PathFilter::Pin { cell, pin } => {
            let ok = idx.cell_name_to_id.get(cell.as_str()).is_some_and(|&cid| {
                netlist.cells[cid]
                    .ports
                    .iter()
                    .any(|p| netlist.interner.resolve(p.port) == pin)
            });
            if !ok {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_pins {cell}/{pin}` matched no pin"
                )));
            }
        }
        PathFilter::Any(name) => {
            let is_clk = clock_infos.contains_key(name);
            let port_nid = idx.top_port_to_net.get(name.as_str()).map(|&(n, _)| n);
            let raw_nid = idx.raw_net_name_to_id.get(name.as_str()).copied();
            let is_cell = idx.cell_name_to_id.contains_key(name.as_str());
            let is_pin = idx.resolve_pin_net(netlist, name).is_some();

            if let (Some(pn), Some(rn)) = (port_nid, raw_nid)
                && pn != rn
            {
                return Err(StaError::UnmatchedConstraint(format!(
                    "ambiguous bare selector `{name}` matches distinct top port and internal net; use get_ports or get_nets"
                )));
            }
            let matched_net = port_nid.or(raw_nid);
            let clk_distinct_from_net = is_clk
                && matched_net.is_some_and(|nid| {
                    net_to_clock.get(&nid).map(|c| c.name.as_str()) != Some(name.as_str())
                });
            if clk_distinct_from_net {
                return Err(StaError::UnmatchedConstraint(format!(
                    "ambiguous bare selector `{name}` matches both a clock and an unrelated net/port; use get_clocks/get_ports/get_nets"
                )));
            }
            let categories = usize::from(is_clk || matched_net.is_some())
                + usize::from(is_cell)
                + usize::from(is_pin);
            if categories == 0 {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `{name}` matched no clock, port, net, cell, or pin"
                )));
            }
            if categories > 1 {
                return Err(StaError::UnmatchedConstraint(format!(
                    "ambiguous bare selector `{name}`; use explicit get_clocks/get_ports/get_nets/get_cells/get_pins"
                )));
            }
        }
    }
    Ok(())
}

pub(crate) struct PointRef<'a> {
    pub(crate) clock_name: Option<&'a str>,
    pub(crate) cell: Option<CellId>,
    pub(crate) port: Option<&'a str>,
    pub(crate) net: NetId,
    pub(crate) io_net: Option<NetId>,
}

pub(crate) fn filter_matches_point(
    filter: &PathFilter,
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    pt: &PointRef<'_>,
) -> bool {
    let raw_net_matches = |target: &str| -> bool {
        idx.raw_net_name_to_id
            .get(target)
            .is_some_and(|&nid| nid == pt.net || pt.io_net == Some(nid))
    };
    let port_matches = |target: &str| -> bool {
        idx.top_port_to_net
            .get(target)
            .is_some_and(|&(nid, _)| nid == pt.net || pt.io_net == Some(nid))
    };
    match filter {
        PathFilter::Clock(c) => pt.clock_name == Some(c.as_str()),
        PathFilter::Port(p) => port_matches(p),
        PathFilter::Net(n) => raw_net_matches(n),
        PathFilter::Register(pattern) => pt
            .cell
            .is_some_and(|cell| register_matches(pattern, netlist, idx, cell)),
        PathFilter::Cell(c) => pt
            .cell
            .is_some_and(|cid| netlist.cells[cid].hier_name == *c),
        PathFilter::Pin {
            cell: cname,
            pin: pname,
        } => {
            pt.cell
                .is_some_and(|cid| netlist.cells[cid].hier_name == *cname)
                && pt.port == Some(pname.as_str())
        }
        PathFilter::Any(name) => {
            pt.clock_name == Some(name.as_str())
                || port_matches(name)
                || raw_net_matches(name)
                || pt
                    .cell
                    .is_some_and(|cid| netlist.cells[cid].hier_name == *name)
                || name.rsplit_once('/').is_some_and(|(cname, pname)| {
                    pt.cell
                        .is_some_and(|cid| netlist.cells[cid].hier_name == cname)
                        && pt.port == Some(pname)
                })
        }
    }
}

pub(crate) fn filter_list_matches(
    filters: &[PathFilter],
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    pt: &PointRef<'_>,
) -> Option<u8> {
    if filters.is_empty() {
        return Some(0);
    }
    let mut best: Option<u8> = None;
    for f in filters {
        if filter_matches_point(f, netlist, idx, pt) {
            let spec = f.specificity();
            best = Some(best.map_or(spec, |b| b.max(spec)));
        }
    }
    best
}

pub(crate) fn resolve_io_delays(
    source_entries: &[IoDelayEntry],
    idx: &NameIndex<'_>,
    clock_infos: &FxHashMap<String, ClockInfo>,
    is_input: bool,
) -> Result<Vec<ResolvedIoDelay>, StaError> {
    let kind_label = if is_input {
        "set_input_delay"
    } else {
        "set_output_delay"
    };

    let mut out = Vec::with_capacity(source_entries.len());
    for entry in source_entries {
        let target = entry.target.as_str();
        let Some(clock_info) = clock_infos.get(&entry.clock).cloned() else {
            return Err(StaError::UnmatchedConstraint(format!(
                "{kind_label} for `{target}` references unknown clock `{}`",
                entry.clock
            )));
        };

        let check_port_dir = |dir: PortDir| -> Result<(), StaError> {
            let ok = if is_input {
                matches!(dir, PortDir::Input | PortDir::Inout)
            } else {
                matches!(dir, PortDir::Output | PortDir::Inout)
            };
            if !ok {
                return Err(StaError::UnmatchedConstraint(format!(
                    "{kind_label} target `{target}` has incompatible port direction {dir:?}"
                )));
            }
            Ok(())
        };

        let net = match entry.target_kind {
            TargetKind::Port => {
                let Some(&(nid, dir)) = idx.top_port_to_net.get(target) else {
                    return Err(StaError::UnmatchedConstraint(format!(
                        "{kind_label} target `get_ports {target}` not found in top_ports"
                    )));
                };
                check_port_dir(dir)?;
                nid
            }
            TargetKind::Net => {
                let Some(&nid) = idx.raw_net_name_to_id.get(target) else {
                    return Err(StaError::UnmatchedConstraint(format!(
                        "{kind_label} target `get_nets {target}` not found in netlist"
                    )));
                };
                nid
            }
            TargetKind::Any => {
                if let Some(&(nid, dir)) = idx.top_port_to_net.get(target) {
                    check_port_dir(dir)?;
                    nid
                } else if let Some(&nid) = idx.raw_net_name_to_id.get(target) {
                    nid
                } else {
                    return Err(StaError::UnmatchedConstraint(format!(
                        "{kind_label} target `{target}` not found in netlist"
                    )));
                }
            }
            other => {
                return Err(StaError::UnmatchedConstraint(format!(
                    "{kind_label} does not support selector kind {other:?} for `{target}`"
                )));
            }
        };

        out.push(ResolvedIoDelay {
            net,
            clock_info,
            min: entry.min,
            max: entry.max,
        });
    }
    // Merge aliased targets that resolve to the same `NetId` (e.g. `[get_ports led]`
    // and `[get_nets core_led]`), failing closed if they disagree on clock or duplicate a corner.
    let mut by_net: BTreeMap<NetId, ResolvedIoDelay> = BTreeMap::new();
    for item in out {
        if let Some(existing) = by_net.get_mut(&item.net) {
            if existing.clock_info.name != item.clock_info.name {
                return Err(StaError::UnmatchedConstraint(format!(
                    "aliased {kind_label} constraints on net {:?} specify conflicting clocks `{}` and `{}`",
                    item.net, existing.clock_info.name, item.clock_info.name
                )));
            }
            if (existing.min.is_some() && item.min.is_some())
                || (existing.max.is_some() && item.max.is_some())
            {
                return Err(StaError::UnmatchedConstraint(format!(
                    "aliased {kind_label} constraints on net {:?} specify the same min/max corner twice",
                    item.net
                )));
            }
            existing.min = existing.min.or(item.min);
            existing.max = existing.max.or(item.max);
        } else {
            by_net.insert(item.net, item);
        }
    }
    Ok(by_net.into_values().collect())
}

#[inline]
pub(crate) fn class_arrival_get(
    entries: &[(usize, ClassNetArrival)],
    cid: usize,
) -> Option<&ClassNetArrival> {
    entries
        .iter()
        .find_map(|(id, arr)| (*id == cid).then_some(arr))
}

#[inline]
pub(crate) fn class_arrival_entry_mut(
    entries: &mut Vec<(usize, ClassNetArrival)>,
    cid: usize,
) -> &mut ClassNetArrival {
    if let Some(pos) = entries.iter().position(|(id, _)| *id == cid) {
        return &mut entries[pos].1;
    }
    let pos = entries.partition_point(|(id, _)| *id < cid);
    entries.insert(pos, (cid, ClassNetArrival::default()));
    &mut entries[pos].1
}
