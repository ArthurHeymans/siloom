//! Deterministic read-only analyses over a [`Design`]:
//! design summary, timing paths + TNS, routing congestion map, and HPWL.

use crate::design::Design;
use serde::Serialize;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, SpanId};
use siloom_physdb::{Arch, BelId, DeviceView, PackedDesign, PlacedRouted, WireId};
use siloom_sta::{SdcConstraints, TimingReport, resolve_clock_periods};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Maximum number of provenance spans attached to a single timing path step.
const MAX_SPANS_PER_STEP: usize = 4;

/// Compute total half-perimeter wirelength (HPWL) directly from `pr.cell_to_bel`.
///
/// Matches `PhysState::hpwl` without requiring a `PhysState` allocation.
pub fn compute_hpwl(db: &dyn DeviceView, netlist: &Netlist, pr: &PlacedRouted) -> u64 {
    netlist
        .nets
        .iter()
        .map(|net| {
            let mut min_x = u16::MAX;
            let mut max_x = 0u16;
            let mut min_y = u16::MAX;
            let mut max_y = 0u16;
            let mut count = 0usize;

            let mut visit = |cell: CellId| {
                if let Some(c) = pr.cell_to_bel.get(&cell).and_then(|&b| db.bel_coord(b)) {
                    min_x = min_x.min(c.x);
                    max_x = max_x.max(c.x);
                    min_y = min_y.min(c.y);
                    max_y = max_y.max(c.y);
                    count += 1;
                }
            };

            if let Some(drv) = &net.driver {
                visit(drv.cell);
            }
            for u in &net.users {
                visit(u.cell);
            }
            if count >= 2 {
                u64::from(max_x - min_x) + u64::from(max_y - min_y)
            } else {
                0
            }
        })
        .sum()
}

/// Device metadata summary.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct DeviceSummary {
    pub family: String,
    pub part: String,
    pub package: String,
    pub speed_grade: String,
    pub width: u16,
    pub height: u16,
}

/// Cell count for a single logical cell kind.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct CellKindCount {
    pub kind: String,
    pub count: usize,
}

/// Cell summary section.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct CellSummary {
    pub total: usize,
    pub placed: usize,
    pub by_kind: Vec<CellKindCount>,
}

/// Net summary section.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct NetSummary {
    pub total: usize,
    pub routed: usize,
    pub clock: usize,
    pub total_pips: usize,
}

/// BEL utilization breakdown for a single BEL kind.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct BelKindUtilization {
    pub kind: String,
    pub used: usize,
    pub total: usize,
    /// Utilization in permille (`0..=1000`).
    pub utilization_permille: u32,
}

/// Compact timing headline included in [`DesignSummary`].
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct TimingHeadline {
    pub wns_ps: i32,
    pub tns_ps: i64,
    pub fmax_mhz: u32,
    pub reg_to_reg_fmax_mhz: u32,
}

/// Structured output of `siloom_design_summary`.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct DesignSummary {
    pub design: String,
    pub revision: u64,
    pub arch: String,
    pub device: DeviceSummary,
    pub cells: CellSummary,
    pub nets: NetSummary,
    pub bels: Vec<BelKindUtilization>,
    pub hpwl: u64,
    pub timing: TimingHeadline,
}

/// Compute the structured design summary for `design`.
pub fn design_summary(design: &Design) -> DesignSummary {
    let db = &*design.db;
    let nl = &design.packed.netlist;
    let meta = db.meta();

    let mut cell_kind_counts: BTreeMap<String, usize> = BTreeMap::new();
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind).to_owned();
        *cell_kind_counts.entry(kind).or_insert(0) += 1;
    }
    let by_kind = cell_kind_counts
        .into_iter()
        .map(|(kind, count)| CellKindCount { kind, count })
        .collect();

    let mut bel_totals: BTreeMap<String, usize> = BTreeMap::new();
    for idx in 0..db.num_bels() {
        if let Some(kind) = db.bel_kind(BelId(idx as u32)) {
            *bel_totals.entry(kind.to_owned()).or_insert(0) += 1;
        }
    }
    let mut bel_used: BTreeMap<String, usize> = BTreeMap::new();
    for &bel in design.pr.cell_to_bel.values() {
        if let Some(kind) = db.bel_kind(bel) {
            *bel_used.entry(kind.to_owned()).or_insert(0) += 1;
        }
    }
    let bels = bel_totals
        .into_iter()
        .map(|(kind, total)| {
            let used = bel_used.get(&kind).copied().unwrap_or(0);
            let utilization_permille = permille(used, total);
            BelKindUtilization {
                kind,
                used,
                total,
                utilization_permille,
            }
        })
        .collect();

    let total_pips: usize = design.pr.net_pips.values().map(Vec::len).sum();
    let routed = design
        .pr
        .net_pips
        .values()
        .filter(|pips| !pips.is_empty())
        .count();
    let clock = nl.nets.iter().filter(|n| n.is_clock).count();

    let tns_ps = compute_endpoint_tns(&*design.arch, nl, &design.report, &design.sdc);

    DesignSummary {
        design: nl.top_module.clone(),
        revision: nl.revision,
        arch: design.arch.name().to_owned(),
        device: DeviceSummary {
            family: meta.family.clone(),
            part: meta.part.clone(),
            package: meta.package.clone(),
            speed_grade: meta.speed_grade.clone(),
            width: meta.width,
            height: meta.height,
        },
        cells: CellSummary {
            total: nl.cells.len(),
            placed: design.pr.cell_to_bel.len(),
            by_kind,
        },
        nets: NetSummary {
            total: nl.nets.len(),
            routed,
            clock,
            total_pips,
        },
        bels,
        hpwl: compute_hpwl(db, nl, &design.pr),
        timing: TimingHeadline {
            wns_ps: design.report.wns_ps,
            tns_ps,
            fmax_mhz: design.report.fmax_mhz,
            reg_to_reg_fmax_mhz: design.report.reg_to_reg_fmax_mhz,
        },
    }
}

/// HDL source span resolved from `Netlist::provenance`.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct ResolvedSpan {
    pub file: String,
    pub start_line: u32,
    pub start_col: u32,
    pub end_line: u32,
    pub end_col: u32,
}

/// Named pin endpoint on a cell.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct PinEndpoint {
    pub cell_id: u32,
    pub cell: String,
    pub port: String,
}

/// Single step along a reconstructed critical path.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct PathStep {
    /// `"cell"` or `"net"`.
    pub kind: &'static str,
    pub name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cell_kind: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from_port: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub to_port: Option<String>,
    pub delay_ps: i32,
    pub arrival_ps: i32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fanout: Option<usize>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub spans: Vec<ResolvedSpan>,
}

/// Reconstructed timing path from launch point to capture endpoint.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct CriticalPath {
    pub rank: usize,
    pub slack_ps: i32,
    pub arrival_ps: i32,
    pub setup_ps: i32,
    pub startpoint: PinEndpoint,
    pub endpoint: PinEndpoint,
    pub logic_delay_ps: i32,
    pub route_delay_ps: i32,
    pub steps: Vec<PathStep>,
    /// Ordered tile coordinates `(x, y)` traversed by cells on this path.
    pub tiles: Vec<(u16, u16)>,
}

/// Derived clock entry.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct DerivedClockEntry {
    pub name: String,
    pub period_ps: i32,
}

/// Structured output of `siloom_timing_report`.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct TimingReportOutput {
    pub wns_ps: i32,
    pub tns_ps: i64,
    pub whs_ps: i32,
    pub fmax_mhz: u32,
    pub reg_to_reg_fmax_mhz: u32,
    pub worst_reg_period_ps: i32,
    pub unconstrained_endpoints: usize,
    pub unmatched_clocks: Vec<String>,
    pub derived_clocks: Vec<DerivedClockEntry>,
    pub paths: Vec<CriticalPath>,
}

/// Predecessor recorded during forward arrival propagation for one net driver.
#[derive(Debug, Clone)]
struct NetArrival {
    drv_arr: i32,
    /// For combinational drivers: `(input_port_name, input_net_id, input_sink_arr, cell_delay)`.
    pred: Option<(String, NetId, i32, i32)>,
}

/// Endpoint in the selected constrained WNS/TNS population.
#[derive(Debug, Clone)]
struct ConstrainedEndpoint {
    slack_ps: i32,
    arrival_ps: i32,
    setup_ps: i32,
    cell_id: CellId,
    port: String,
    net_id: NetId,
}

/// Population-consistent forward arrival tables and constrained endpoints
/// mirroring `StaEngine::build_report` so WNS, TNS, and traced paths always
/// agree even under mixed I/O + register launches or partial constraints.
struct TimingAnalysisState {
    reg_only: bool,
    selected_arrivals: Vec<Option<NetArrival>>,
    endpoints: Vec<ConstrainedEndpoint>,
}

fn wire_delay_for_sink(report: &TimingReport, net_id: NetId, cell_id: CellId, port: &str) -> i32 {
    let full_drv = report.driver_arrival_max.get(&net_id).map_or(0, |d| d.0);
    let full_sink = report
        .sink_arrival_max
        .get(&(cell_id, port.to_owned()))
        .map_or(full_drv, |d| d.0);
    (full_sink - full_drv).max(0)
}

fn propagate_arrivals(
    arch: &dyn Arch,
    nl: &Netlist,
    report: &TimingReport,
    topo_nets: &[NetId],
    reg_only: bool,
) -> Vec<Option<NetArrival>> {
    let mut arrs: Vec<Option<NetArrival>> = vec![None; nl.nets.len()];
    for &nid in topo_nets {
        let net = &nl.nets[nid.0 as usize];
        let Some(drv) = &net.driver else {
            if !reg_only {
                arrs[nid.0 as usize] = Some(NetArrival {
                    drv_arr: report.driver_arrival_max.get(&nid).map_or(0, |d| d.0),
                    pred: None,
                });
            }
            continue;
        };
        let dcell = &nl.cells[drv.cell.0 as usize];
        let dkind = nl.interner.resolve(dcell.kind);
        let out_port = nl.interner.resolve(drv.port);
        if arch.is_timing_endpoint(nl, dcell) {
            if reg_only && arch.is_io_endpoint(nl, dcell) {
                continue;
            }
            let drv_arr = if reg_only {
                arch.cell_delay(dkind, "CLK", out_port).max.0
            } else {
                report
                    .driver_arrival_max
                    .get(&nid)
                    .map_or_else(|| arch.cell_delay(dkind, "CLK", out_port).max.0, |d| d.0)
            };
            arrs[nid.0 as usize] = Some(NetArrival {
                drv_arr,
                pred: None,
            });
            continue;
        }

        if reg_only {
            let mut best: Option<(i32, String, NetId, i32, i32)> = None;
            for p in &dcell.ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_nid) = p.signal
                    && let Some(in_info) = &arrs[in_nid.0 as usize]
                {
                    let in_port = nl.interner.resolve(p.port);
                    let wire_d = wire_delay_for_sink(report, in_nid, dcell.id, in_port);
                    let in_sink_arr = in_info.drv_arr + wire_d;
                    let cd = arch.cell_delay(dkind, in_port, out_port).max.0;
                    let cand = in_sink_arr + cd;
                    let better = match &best {
                        None => true,
                        Some((best_arr, best_port, _, _, _)) => {
                            cand > *best_arr || (cand == *best_arr && in_port < best_port.as_str())
                        }
                    };
                    if better {
                        best = Some((cand, in_port.to_owned(), in_nid, in_sink_arr, cd));
                    }
                }
            }
            if let Some((drv_arr, in_port, in_nid, in_sink_arr, cd)) = best {
                arrs[nid.0 as usize] = Some(NetArrival {
                    drv_arr,
                    pred: Some((in_port, in_nid, in_sink_arr, cd)),
                });
            }
        } else {
            // Unrestricted fallback mirrors `StaEngine::compute_driver_arrival`:
            // uses STA's recorded arrivals and 0-floored combinational max.
            let recorded_drv = report.driver_arrival_max.get(&nid).map_or(0, |d| d.0);
            let mut best: Option<(i32, String, NetId, i32)> = None;
            for p in &dcell.ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_nid) = p.signal
                {
                    let in_port = nl.interner.resolve(p.port);
                    let in_sink_arr = report
                        .sink_arrival_max
                        .get(&(dcell.id, in_port.to_owned()))
                        .map_or(0, |d| d.0);
                    let cd = arch.cell_delay(dkind, in_port, out_port).max.0;
                    let cand = in_sink_arr + cd;
                    let better = match &best {
                        None => true,
                        Some((best_arr, best_port, _, _)) => {
                            cand > *best_arr || (cand == *best_arr && in_port < best_port.as_str())
                        }
                    };
                    if better {
                        best = Some((cand, in_port.to_owned(), in_nid, in_sink_arr));
                    }
                }
            }
            let pred = best.filter(|(cand, _, _, _)| *cand >= recorded_drv).map(
                |(_, in_port, in_nid, in_sink_arr)| {
                    (in_port, in_nid, in_sink_arr, recorded_drv - in_sink_arr)
                },
            );
            arrs[nid.0 as usize] = Some(NetArrival {
                drv_arr: recorded_drv,
                pred,
            });
        }
    }
    arrs
}

fn analyze_constrained_endpoints(
    arch: &dyn Arch,
    nl: &Netlist,
    report: &TimingReport,
    sdc: &SdcConstraints,
) -> TimingAnalysisState {
    let clock_periods = resolve_clock_periods(arch, nl, sdc);
    let n_nets = nl.nets.len();

    let mut indeg = vec![0u32; n_nets];
    let mut net_succs: Vec<Vec<NetId>> = vec![Vec::new(); n_nets];
    for net in &nl.nets {
        for u in &net.users {
            let ucell = &nl.cells[u.cell.0 as usize];
            if arch.is_timing_endpoint(nl, ucell) {
                continue;
            }
            for p in &ucell.ports {
                if p.dir == PortDir::Output
                    && let Signal::Net(on) = p.signal
                {
                    net_succs[net.id.0 as usize].push(on);
                    indeg[on.0 as usize] += 1;
                }
            }
        }
    }
    let mut q = VecDeque::new();
    for (i, &deg) in indeg.iter().enumerate() {
        if deg == 0 {
            q.push_back(NetId(i as u32));
        }
    }
    let mut topo_nets = Vec::with_capacity(n_nets);
    while let Some(nid) = q.pop_front() {
        topo_nets.push(nid);
        for &succ in &net_succs[nid.0 as usize] {
            indeg[succ.0 as usize] -= 1;
            if indeg[succ.0 as usize] == 0 {
                q.push_back(succ);
            }
        }
    }

    let reg_arrs = propagate_arrivals(arch, nl, report, &topo_nets, true);
    let all_arrs = propagate_arrivals(arch, nl, report, &topo_nets, false);

    let mut reg_endpoints: Vec<ConstrainedEndpoint> = Vec::new();
    let mut all_endpoints: Vec<ConstrainedEndpoint> = Vec::new();

    for cell in &nl.cells {
        if !arch.is_timing_endpoint(nl, cell) {
            continue;
        }
        let kind = nl.interner.resolve(cell.kind);
        let is_io = arch.is_io_endpoint(nl, cell);

        let cell_clk_net = cell.ports.iter().find_map(|p| {
            if p.dir == PortDir::Input {
                let pname = nl.interner.resolve(p.port);
                if arch.is_clock_port(kind, pname)
                    && let Signal::Net(nid) = p.signal
                {
                    return Some(nid);
                }
            }
            None
        });
        let Some(period) = cell_clk_net.and_then(|nid| clock_periods.get(&nid).copied()) else {
            continue;
        };

        for p in &cell.ports {
            if p.dir != PortDir::Input {
                continue;
            }
            let pname = nl.interner.resolve(p.port);
            if arch.is_clock_port(kind, pname) {
                continue;
            }
            let Signal::Net(nid) = p.signal else {
                continue;
            };
            let setup = arch.setup_time(kind, pname).0;
            let wire_d = wire_delay_for_sink(report, nid, cell.id, pname);

            if !is_io && let Some(reg_info) = &reg_arrs[nid.0 as usize] {
                let arrival_ps = reg_info.drv_arr + wire_d;
                let slack_ps = period - (arrival_ps + setup);
                reg_endpoints.push(ConstrainedEndpoint {
                    slack_ps,
                    arrival_ps,
                    setup_ps: setup,
                    cell_id: cell.id,
                    port: pname.to_owned(),
                    net_id: nid,
                });
            }

            let arrival_ps = report
                .sink_arrival_max
                .get(&(cell.id, pname.to_owned()))
                .map_or(0, |d| d.0);
            let slack_ps = period - (arrival_ps + setup);
            all_endpoints.push(ConstrainedEndpoint {
                slack_ps,
                arrival_ps,
                setup_ps: setup,
                cell_id: cell.id,
                port: pname.to_owned(),
                net_id: nid,
            });
        }
    }

    // Mirror `StaEngine::build_report`: if any constrained register-to-register
    // endpoint exists, WNS/TNS/paths come from the reg-to-reg population.
    let (reg_only, selected_arrivals, mut endpoints) = if !reg_endpoints.is_empty() {
        (true, reg_arrs, reg_endpoints)
    } else {
        (false, all_arrs, all_endpoints)
    };

    endpoints.sort_by(|a, b| {
        a.slack_ps
            .cmp(&b.slack_ps)
            .then(a.cell_id.cmp(&b.cell_id))
            .then(a.port.cmp(&b.port))
    });

    TimingAnalysisState {
        reg_only,
        selected_arrivals,
        endpoints,
    }
}

/// Total Negative Slack (TNS) across all constrained capture endpoints in the
/// selected WNS population, before any top-N truncation.
pub fn compute_endpoint_tns(
    arch: &dyn Arch,
    nl: &Netlist,
    report: &TimingReport,
    sdc: &SdcConstraints,
) -> i64 {
    analyze_constrained_endpoints(arch, nl, report, sdc)
        .endpoints
        .into_iter()
        .filter(|ep| ep.slack_ps < 0)
        .map(|ep| i64::from(ep.slack_ps))
        .sum()
}

fn resolve_spans(nl: &Netlist, span_ids: &[SpanId]) -> Vec<ResolvedSpan> {
    span_ids
        .iter()
        .take(MAX_SPANS_PER_STEP)
        .map(|&sid| {
            let sp = nl.provenance.span(sid);
            ResolvedSpan {
                file: nl.provenance.file_path(sp.file).to_owned(),
                start_line: sp.start_line,
                start_col: sp.start_col,
                end_line: sp.end_line,
                end_col: sp.end_col,
            }
        })
        .collect()
}

/// Reconstruct the launch-to-capture path ending at `ep` using the same
/// population arrival/predecessor table that produced `ep.slack_ps`.
fn backtrace_path(
    design: &Design,
    state: &TimingAnalysisState,
    rank: usize,
    ep: &ConstrainedEndpoint,
) -> CriticalPath {
    let db = &*design.db;
    let arch = &*design.arch;
    let pr = &design.pr;
    let report = &design.report;
    let nl = &design.packed.netlist;
    let arrivals = &state.selected_arrivals;

    let end_cell = &nl.cells[ep.cell_id.0 as usize];
    let endpoint = PinEndpoint {
        cell_id: ep.cell_id.0,
        cell: end_cell.hier_name.clone(),
        port: ep.port.clone(),
    };

    let mut rev_steps: Vec<PathStep> = Vec::new();
    let mut rev_tiles: Vec<(u16, u16)> = Vec::new();
    if let Some(c) = pr
        .cell_to_bel
        .get(&ep.cell_id)
        .and_then(|&b| db.bel_coord(b))
    {
        rev_tiles.push((c.x, c.y));
    }

    let mut cur_net_id = ep.net_id;
    let mut cur_sink_cell = ep.cell_id;
    let mut cur_sink_port = ep.port.clone();
    let mut cur_sink_arr = ep.arrival_ps;
    let mut startpoint = endpoint.clone();
    let max_hops = nl.cells.len().max(1);

    for _ in 0..max_hops {
        let net = &nl.nets[cur_net_id.0 as usize];
        let Some(net_info) = &arrivals[cur_net_id.0 as usize] else {
            break;
        };
        let wire_d = if state.reg_only {
            wire_delay_for_sink(report, cur_net_id, cur_sink_cell, &cur_sink_port)
        } else {
            cur_sink_arr - net_info.drv_arr
        };
        rev_steps.push(PathStep {
            kind: "net",
            name: net.hier_name.clone(),
            cell_kind: None,
            from_port: None,
            to_port: Some(cur_sink_port.clone()),
            delay_ps: wire_d,
            arrival_ps: cur_sink_arr,
            fanout: Some(net.users.len()),
            spans: resolve_spans(nl, nl.provenance.net_spans(cur_net_id)),
        });

        let Some(drv) = &net.driver else {
            break;
        };
        let drv_cell_id = drv.cell;
        let drv_cell = &nl.cells[drv_cell_id.0 as usize];
        let drv_kind = nl.interner.resolve(drv_cell.kind);
        let drv_out_port = nl.interner.resolve(drv.port).to_owned();

        if let Some(c) = pr
            .cell_to_bel
            .get(&drv_cell_id)
            .and_then(|&b| db.bel_coord(b))
            && rev_tiles.last().copied() != Some((c.x, c.y))
        {
            rev_tiles.push((c.x, c.y));
        }

        if arch.is_timing_endpoint(nl, drv_cell) {
            rev_steps.push(PathStep {
                kind: "cell",
                name: drv_cell.hier_name.clone(),
                cell_kind: Some(drv_kind.to_owned()),
                from_port: Some("CLK".to_owned()),
                to_port: Some(drv_out_port.clone()),
                delay_ps: net_info.drv_arr,
                arrival_ps: net_info.drv_arr,
                fanout: None,
                spans: resolve_spans(nl, nl.provenance.cell_spans(drv_cell_id)),
            });
            startpoint = PinEndpoint {
                cell_id: drv_cell_id.0,
                cell: drv_cell.hier_name.clone(),
                port: drv_out_port,
            };
            break;
        }

        match &net_info.pred {
            Some((in_port, in_nid, in_sink_arr, cell_delay)) => {
                rev_steps.push(PathStep {
                    kind: "cell",
                    name: drv_cell.hier_name.clone(),
                    cell_kind: Some(drv_kind.to_owned()),
                    from_port: Some(in_port.clone()),
                    to_port: Some(drv_out_port),
                    delay_ps: *cell_delay,
                    arrival_ps: net_info.drv_arr,
                    fanout: None,
                    spans: resolve_spans(nl, nl.provenance.cell_spans(drv_cell_id)),
                });
                cur_net_id = *in_nid;
                cur_sink_cell = drv_cell_id;
                cur_sink_port = in_port.clone();
                cur_sink_arr = *in_sink_arr;
            }
            None => {
                rev_steps.push(PathStep {
                    kind: "cell",
                    name: drv_cell.hier_name.clone(),
                    cell_kind: Some(drv_kind.to_owned()),
                    from_port: None,
                    to_port: Some(drv_out_port.clone()),
                    delay_ps: net_info.drv_arr,
                    arrival_ps: net_info.drv_arr,
                    fanout: None,
                    spans: resolve_spans(nl, nl.provenance.cell_spans(drv_cell_id)),
                });
                startpoint = PinEndpoint {
                    cell_id: drv_cell_id.0,
                    cell: drv_cell.hier_name.clone(),
                    port: drv_out_port,
                };
                break;
            }
        }
    }

    rev_steps.reverse();
    rev_tiles.reverse();

    let logic_delay_ps: i32 = rev_steps
        .iter()
        .filter(|s| s.kind == "cell")
        .map(|s| s.delay_ps)
        .sum();
    let route_delay_ps: i32 = rev_steps
        .iter()
        .filter(|s| s.kind == "net")
        .map(|s| s.delay_ps)
        .sum();

    CriticalPath {
        rank,
        slack_ps: ep.slack_ps,
        arrival_ps: ep.arrival_ps,
        setup_ps: ep.setup_ps,
        startpoint,
        endpoint,
        logic_delay_ps,
        route_delay_ps,
        steps: rev_steps,
        tiles: rev_tiles,
    }
}

/// Build the structured timing report with endpoint TNS and top-`top_n` critical paths.
pub fn timing_report(design: &Design, top_n: usize) -> TimingReportOutput {
    let nl = &design.packed.netlist;
    let report = &design.report;
    let state = analyze_constrained_endpoints(&*design.arch, nl, report, &design.sdc);
    let tns_ps: i64 = state
        .endpoints
        .iter()
        .filter(|ep| ep.slack_ps < 0)
        .map(|ep| i64::from(ep.slack_ps))
        .sum();

    let paths = state
        .endpoints
        .iter()
        .take(top_n)
        .enumerate()
        .map(|(rank, ep)| backtrace_path(design, &state, rank, ep))
        .collect();

    let derived_clocks = report
        .derived_clocks
        .iter()
        .map(|(name, &period_ps)| DerivedClockEntry {
            name: name.clone(),
            period_ps,
        })
        .collect();

    TimingReportOutput {
        wns_ps: report.wns_ps,
        tns_ps,
        whs_ps: report.whs_ps,
        fmax_mhz: report.fmax_mhz,
        reg_to_reg_fmax_mhz: report.reg_to_reg_fmax_mhz,
        worst_reg_period_ps: report.worst_reg_period_ps,
        unconstrained_endpoints: report.unconstrained_endpoints,
        unmatched_clocks: report.unmatched_clocks.clone(),
        derived_clocks,
        paths,
    }
}

/// Bounding box in tile coordinates.
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct TileBBox {
    pub x0: u16,
    pub y0: u16,
    pub x1: u16,
    pub y1: u16,
}

/// Per-tile routing congestion summary.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct TileCongestion {
    pub x: u16,
    pub y: u16,
    pub used_wires: usize,
    pub total_wires: usize,
    /// Wire utilization in permille (`0..=1000`).
    pub utilization_permille: u32,
    pub nets: usize,
}

/// Top routing-resource-consuming net entry.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct NetCongestion {
    pub net_id: u32,
    pub net: String,
    pub pips: usize,
    pub tiles: usize,
    pub bbox: TileBBox,
    pub max_tile_utilization_permille: u32,
}

/// Structured output of `siloom_congestion_map`.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct CongestionMap {
    pub width: u16,
    pub height: u16,
    pub total_wires: usize,
    pub used_wires: usize,
    pub overused_wires: usize,
    pub mean_utilization_permille: u32,
    pub max_utilization_permille: u32,
    pub top_tiles: Vec<TileCongestion>,
    pub top_nets: Vec<NetCongestion>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub grid: Option<Vec<Vec<u32>>>,
}

struct CongestionAcc {
    width: usize,
    ntiles: usize,
    wire_owners: BTreeMap<WireId, BTreeSet<NetId>>,
    tile_used_wires: Vec<BTreeSet<WireId>>,
    tile_nets: Vec<BTreeSet<NetId>>,
    net_tiles: BTreeMap<NetId, BTreeSet<(u16, u16)>>,
}

impl CongestionAcc {
    fn new(width: usize, ntiles: usize) -> Self {
        Self {
            width,
            ntiles,
            wire_owners: BTreeMap::new(),
            tile_used_wires: vec![BTreeSet::new(); ntiles],
            tile_nets: vec![BTreeSet::new(); ntiles],
            net_tiles: BTreeMap::new(),
        }
    }

    fn record_wire(&mut self, db: &dyn DeviceView, wire: WireId, net_id: NetId) {
        self.wire_owners.entry(wire).or_default().insert(net_id);
        if let Some(c) = db.wire_coord(wire) {
            let ti = usize::from(c.y) * self.width + usize::from(c.x);
            if ti < self.ntiles {
                self.tile_used_wires[ti].insert(wire);
                self.tile_nets[ti].insert(net_id);
                self.net_tiles.entry(net_id).or_default().insert((c.x, c.y));
            }
        }
    }

    fn record_direct_connections(
        &mut self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) {
        let nl = &packed.netlist;
        for net in &nl.nets {
            if net.is_clock || net.users.is_empty() {
                continue;
            }
            let Some(drv) = &net.driver else {
                continue;
            };
            let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) else {
                continue;
            };
            let drv_port = packed.physical_pin(drv.cell, nl.interner.resolve(drv.port));
            let Some(drv_wire) = db.bel_pin_wire(drv_bel, drv_port) else {
                continue;
            };
            let has_direct_sink = net.users.iter().any(|u| {
                pr.cell_to_bel.get(&u.cell).is_some_and(|&sink_bel| {
                    let sink_port = packed.physical_pin(u.cell, nl.interner.resolve(u.port));
                    db.bel_pin_wire(sink_bel, sink_port) == Some(drv_wire)
                })
            });
            if has_direct_sink {
                self.record_wire(db, drv_wire, net.id);
            }
        }
    }
}

/// Compute per-tile wire utilization, overused wires, and top congested tiles & nets.
///
/// Counts both endpoints (`src` and `dst`) of every non-clock PIP as well as
/// direct zero-PIP fabric wire connections, deduplicated by `(wire, net)`.
/// Dedicated clock PIPs (`DeviceView::pip_is_clock`) are excluded.
pub fn congestion_map(design: &Design, top_n: usize, include_grid: bool) -> CongestionMap {
    let db = &*design.db;
    let nl = &design.packed.netlist;
    let width = usize::from(db.meta().width);
    let height = usize::from(db.meta().height);
    let ntiles = width.saturating_mul(height);

    let mut tile_total_wires = vec![0usize; ntiles];
    for idx in 0..db.num_wires() {
        if let Some(c) = db.wire_coord(WireId(idx as u32)) {
            let ti = usize::from(c.y) * width + usize::from(c.x);
            if ti < ntiles {
                tile_total_wires[ti] += 1;
            }
        }
    }

    let mut acc = CongestionAcc::new(width, ntiles);
    let mut net_fabric_pips: BTreeMap<NetId, usize> = BTreeMap::new();

    for (&net_id, pips) in &design.pr.net_pips {
        for &pip in pips {
            if db.pip_is_clock(pip) {
                continue;
            }
            *net_fabric_pips.entry(net_id).or_insert(0) += 1;
            if let Some(src_wire) = db.pip_src(pip) {
                acc.record_wire(db, src_wire, net_id);
            }
            if let Some(dst_wire) = db.pip_dst(pip) {
                acc.record_wire(db, dst_wire, net_id);
            }
        }
    }

    acc.record_direct_connections(db, &design.packed, &design.pr);

    let used_wires = acc.wire_owners.len();
    let overused_wires = acc.wire_owners.values().filter(|s| s.len() > 1).count();
    let total_wires = db.num_wires();

    let mut tile_utils = vec![0u32; ntiles];
    let mut all_tiles: Vec<TileCongestion> = Vec::with_capacity(ntiles);
    let mut non_empty_tile_count = 0usize;
    let mut sum_util = 0u64;
    let mut max_util = 0u32;

    for y in 0..height {
        for x in 0..width {
            let ti = y * width + x;
            let tot = tile_total_wires[ti];
            let used = acc.tile_used_wires[ti].len();
            let util = permille(used, tot);
            tile_utils[ti] = util;
            if tot > 0 {
                non_empty_tile_count += 1;
                sum_util += u64::from(util);
                max_util = max_util.max(util);
            }
            if used > 0 {
                all_tiles.push(TileCongestion {
                    x: x as u16,
                    y: y as u16,
                    used_wires: used,
                    total_wires: tot,
                    utilization_permille: util,
                    nets: acc.tile_nets[ti].len(),
                });
            }
        }
    }

    // Exact fractional ordering via cross-multiplication, ties broken by (y, x).
    all_tiles.sort_by(|a, b| {
        let lhs = (a.used_wires as u128).saturating_mul(b.total_wires.max(1) as u128);
        let rhs = (b.used_wires as u128).saturating_mul(a.total_wires.max(1) as u128);
        rhs.cmp(&lhs)
            .then(b.used_wires.cmp(&a.used_wires))
            .then(a.y.cmp(&b.y))
            .then(a.x.cmp(&b.x))
    });
    all_tiles.truncate(top_n);

    let mut top_nets: Vec<NetCongestion> = net_fabric_pips
        .into_iter()
        .filter(|(_, pips)| *pips > 0)
        .filter_map(|(net_id, pips)| {
            let net = nl.nets.get(net_id.0 as usize)?;
            let tiles = acc.net_tiles.get(&net_id);
            let mut x0 = u16::MAX;
            let mut y0 = u16::MAX;
            let mut x1 = 0u16;
            let mut y1 = 0u16;
            let mut max_tile_util = 0u32;
            let tile_count = tiles.map_or(0, BTreeSet::len);
            if let Some(ts) = tiles {
                for &(tx, ty) in ts {
                    x0 = x0.min(tx);
                    y0 = y0.min(ty);
                    x1 = x1.max(tx);
                    y1 = y1.max(ty);
                    let ti = usize::from(ty) * width + usize::from(tx);
                    if ti < ntiles {
                        max_tile_util = max_tile_util.max(tile_utils[ti]);
                    }
                }
            }
            if tile_count == 0 {
                x0 = 0;
                y0 = 0;
            }
            Some(NetCongestion {
                net_id: net_id.0,
                net: net.hier_name.clone(),
                pips,
                tiles: tile_count,
                bbox: TileBBox { x0, y0, x1, y1 },
                max_tile_utilization_permille: max_tile_util,
            })
        })
        .collect();
    top_nets.sort_by(|a, b| b.pips.cmp(&a.pips).then(a.net_id.cmp(&b.net_id)));
    top_nets.truncate(top_n);

    let mean_utilization_permille = if non_empty_tile_count > 0 {
        (sum_util / non_empty_tile_count as u64) as u32
    } else {
        0
    };

    let grid = include_grid.then(|| {
        (0..height)
            .map(|y| (0..width).map(|x| tile_utils[y * width + x]).collect())
            .collect()
    });

    CongestionMap {
        width: db.meta().width,
        height: db.meta().height,
        total_wires,
        used_wires,
        overused_wires,
        mean_utilization_permille,
        max_utilization_permille: max_util,
        top_tiles: all_tiles,
        top_nets,
        grid,
    }
}

#[inline]
pub(crate) fn permille(used: usize, total: usize) -> u32 {
    if total == 0 {
        0
    } else {
        ((used as u64).saturating_mul(1000) / total as u64).min(1000) as u32
    }
}
