//! Deterministic read-only analyses over a [`Design`]:
//! design summary, timing paths + TNS, routing congestion map, and HPWL.

use crate::design::{DEFAULT_REPORT_PATHS, Design};
use serde::Serialize;
use siloom_ir::{NetId, Netlist, SpanId};
use siloom_physdb::{BelId, DeviceView, PackedDesign, PlacedRouted, WireId};
use siloom_sta::{SourceLoc, StaEngine, TimingPath};
use std::collections::{BTreeMap, BTreeSet};

/// Maximum number of provenance spans attached to a single timing path step.
const MAX_SPANS_PER_STEP: usize = 4;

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

    let total_pips = design.pr.total_pips();
    let routed = design
        .pr
        .net_pips
        .values()
        .filter(|pips| !pips.is_empty())
        .count();
    let clock = nl.nets.iter().filter(|n| n.is_clock).count();

    let tns_ps = design.details.setup_tns_ps;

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
        hpwl: design.pr.hpwl(db, nl),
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
    pub required_ps: i32,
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

fn resolve_source_locs(sources: &[SourceLoc]) -> Vec<ResolvedSpan> {
    sources
        .iter()
        .take(MAX_SPANS_PER_STEP)
        .map(|loc| ResolvedSpan {
            file: loc.file.clone(),
            start_line: loc.start_line,
            start_col: loc.start_col,
            end_line: loc.end_line,
            end_col: loc.end_col,
        })
        .collect()
}

fn convert_timing_path(design: &Design, rank: usize, path: &TimingPath) -> CriticalPath {
    let db = &*design.db;
    let pr = &design.pr;
    let nl = &design.packed.netlist;

    let mut steps: Vec<PathStep> = Vec::new();
    let mut tiles: Vec<(u16, u16)> = Vec::new();

    for stage in &path.stages {
        if let Some(cid) = stage.cell
            && let Some(c) = pr.cell_to_bel.get(&cid).and_then(|&b| db.bel_coord(b))
            && tiles.last().copied() != Some((c.x, c.y))
        {
            tiles.push((c.x, c.y));
        }
    }

    let startpoint = match path.stages.first() {
        Some(start) => PinEndpoint {
            cell_id: start.cell.map_or(u32::MAX, |c| c.0),
            cell: start.cell_name.clone(),
            port: start.out_port.clone().unwrap_or_default(),
        },
        None => PinEndpoint {
            cell_id: u32::MAX,
            cell: String::new(),
            port: String::new(),
        },
    };
    let endpoint = match path.stages.last() {
        Some(end) => PinEndpoint {
            cell_id: end.cell.map_or(u32::MAX, |c| c.0),
            cell: end.cell_name.clone(),
            port: end.in_port.clone().unwrap_or_default(),
        },
        None => startpoint.clone(),
    };

    if let Some(start) = path.stages.first()
        && start.cell.is_some()
    {
        steps.push(PathStep {
            kind: "cell",
            name: start.cell_name.clone(),
            cell_kind: Some(start.cell_kind.clone()),
            from_port: start.in_port.clone(),
            to_port: start.out_port.clone(),
            delay_ps: start.cell_delay_ps,
            arrival_ps: start.arrival_ps,
            fanout: None,
            spans: resolve_source_locs(&start.sources),
        });
    }

    for i in 1..path.stages.len() {
        let s = &path.stages[i];
        let is_last = i + 1 == path.stages.len();
        let net_id: Option<NetId> = if is_last {
            s.net
        } else {
            path.stages[i - 1].net
        };
        if let Some(nid) = net_id {
            let net = &nl.nets[nid];
            let net_arr = s.arrival_ps.saturating_sub(s.cell_delay_ps);
            steps.push(PathStep {
                kind: "net",
                name: net.hier_name.clone(),
                cell_kind: None,
                from_port: None,
                to_port: s.in_port.clone(),
                delay_ps: s.wire_delay_ps,
                arrival_ps: net_arr,
                fanout: Some(net.users.len()),
                spans: resolve_spans(nl, nl.provenance.net_spans(nid)),
            });
        }
        if !is_last || s.cell_delay_ps != 0 {
            steps.push(PathStep {
                kind: "cell",
                name: s.cell_name.clone(),
                cell_kind: Some(s.cell_kind.clone()),
                from_port: s.in_port.clone(),
                to_port: s.out_port.clone(),
                delay_ps: s.cell_delay_ps,
                arrival_ps: s.arrival_ps,
                fanout: None,
                spans: resolve_source_locs(&s.sources),
            });
        }
    }

    let logic_delay_ps: i32 = steps
        .iter()
        .filter(|s| s.kind == "cell")
        .map(|s| s.delay_ps)
        .sum();
    let route_delay_ps: i32 = steps
        .iter()
        .filter(|s| s.kind == "net")
        .map(|s| s.delay_ps)
        .sum();

    CriticalPath {
        rank,
        slack_ps: path.slack_ps,
        arrival_ps: path.arrival_ps,
        required_ps: path.required_ps,
        setup_ps: path.setup_ps,
        startpoint,
        endpoint,
        logic_delay_ps,
        route_delay_ps,
        steps,
        tiles,
    }
}

/// Build the structured timing report with endpoint TNS and top-`top_n` critical paths
/// directly from [`StaEngine::full_analyze_detailed`].
pub fn timing_report(design: &Design, top_n: usize) -> TimingReportOutput {
    let report = &design.report;
    let extra_details = if top_n > DEFAULT_REPORT_PATHS
        && design.details.setup_paths.len() >= DEFAULT_REPORT_PATHS
    {
        StaEngine::default()
            .full_analyze_detailed(
                &*design.db,
                &*design.arch,
                &design.packed,
                &design.pr,
                &design.sdc,
                top_n,
            )
            .ok()
            .map(|d| d.details)
    } else {
        None
    };
    let details = extra_details.as_ref().unwrap_or(&design.details);

    let paths = details
        .setup_paths
        .iter()
        .take(top_n)
        .enumerate()
        .map(|(rank, path)| convert_timing_path(design, rank, path))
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
        tns_ps: details.setup_tns_ps,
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
            let drv_port = packed.netlist.interner.resolve(drv.port);
            let Some(drv_wire) = db.bel_pin_wire(drv_bel, drv_port) else {
                continue;
            };
            let has_direct_sink = net.users.iter().any(|u| {
                pr.cell_to_bel.get(&u.cell).is_some_and(|&sink_bel| {
                    let sink_port = packed.netlist.interner.resolve(u.port);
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
