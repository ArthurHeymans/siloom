//! Fast in-placer static timing & `(dx, dy)` interconnect delay estimator.
//!
//! Runs in O(V + E) (~0.2 ms on 1k-cell designs) so both global placement and
//! simulated annealing can refresh per-net criticalities directly from the live
//! physical placement without cloning `BTreeMap`s or calling full routed STA.

use crate::PhysState;
use siloom_ir::{CellId, NetId, Netlist, PinKey, SymId};
use siloom_physdb::{Arch, DelayTable, TileCoord};
use siloom_sta::{SdcConstraints, SetupTargets, TimingGraph};
use std::collections::BTreeMap;

type CritEdge = (CellId, CellId, u32);
type SinkCritMap = BTreeMap<PinKey, u32>;

struct CombFanin {
    in_net: NetId,
    in_drv: Option<CellId>,
    cell_arc_ps: i32,
    dedicated: bool,
}

#[derive(Clone, Copy)]
struct Capture {
    group: usize,
    setup_ps: i32,
}

struct NetSink {
    cell: CellId,
    port: SymId,
    /// Capture group and setup time, if the sink is a register input.
    capture: Option<Capture>,
    dedicated: bool,
}

struct CombSink {
    cell: CellId,
    port: SymId,
    out_net: NetId,
    cell_arc_ps: i32,
    dedicated: bool,
}

struct RegInputArc {
    in_net: NetId,
    in_drv: Option<CellId>,
    capture: Capture,
    dedicated: bool,
}

/// Times of one analysis, per launch group and net.
pub(crate) struct TimingSnapshot {
    /// Arrival at the driver, if the group reaches the net.
    pub arr: Vec<Vec<Option<i32>>>,
    /// Required time at the driver, or `i32::MAX` if no path from here is timed.
    pub req: Vec<Vec<i32>>,
    pub worst_reg: i32,
    pub min_constrained_slack: Option<i32>,
}

pub(crate) struct PlacementTiming<'a> {
    num_nets: usize,
    topo_nets: Vec<NetId>,
    net_drv_cell: Vec<Option<CellId>>,
    /// For each net driven by a register endpoint: its `CLK -> Q` delay (ps).
    reg_launch_ps: Vec<Option<i32>>,
    targets: SetupTargets,
    /// For each net driven by a combinational cell: incoming combinational arcs.
    comb_fanin: Vec<Vec<CombFanin>>,
    /// For each net: sink pins (register endpoints and combinational inputs).
    net_sinks: Vec<Vec<NetSink>>,
    /// For each net: combinational downstream arcs for per-sink required times.
    net_comb_sinks: Vec<Vec<CombSink>>,
    /// Per-cell outgoing nets (for O(degree) local slack evaluation).
    cell_out_nets: Vec<Vec<NetId>>,
    /// Per-cell register endpoint input arcs (for O(degree) local slack evaluation).
    cell_reg_inputs: Vec<Vec<RegInputArc>>,
    /// Per-device `(dx, dy)` fabric wire delay table.
    delay_table: &'a DelayTable,
    /// Architecture-supplied `(max_dx, max_dy)` reach for zero-delay dedicated wires.
    dedicated_zero_delay_reach: (u16, u16),
}

impl<'a> PlacementTiming<'a> {
    pub fn new(
        arch: &dyn Arch,
        nl: &Netlist,
        sdc: &SdcConstraints,
        delay_table: &'a DelayTable,
    ) -> Self {
        let num_nets = nl.nets.len();
        let num_cells = nl.cells.len();
        let mut net_drv_cell = vec![None; num_nets];
        let mut reg_launch_ps = vec![None; num_nets];
        let mut comb_fanin: Vec<Vec<CombFanin>> = (0..num_nets).map(|_| Vec::new()).collect();
        let mut net_sinks: Vec<Vec<NetSink>> = (0..num_nets).map(|_| Vec::new()).collect();
        let mut net_comb_sinks: Vec<Vec<CombSink>> = (0..num_nets).map(|_| Vec::new()).collect();
        let mut cell_out_nets: Vec<Vec<NetId>> = (0..num_cells).map(|_| Vec::new()).collect();
        let mut cell_reg_inputs: Vec<Vec<RegInputArc>> =
            (0..num_cells).map(|_| Vec::new()).collect();

        let graph = TimingGraph::build(arch, nl);
        let targets = SetupTargets::build(arch, nl, sdc, &graph);
        for net in &nl.nets {
            let ni = net.id.0 as usize;
            let drv_kind = net.driver.as_ref().map(|d| nl.cell_kind(d.cell));
            let drv_port = net.driver.as_ref().map(|d| nl.interner.resolve(d.port));
            if let Some(drv) = &net.driver {
                let dcell = &nl.cells[drv.cell];
                let dkind = nl.interner.resolve(dcell.kind);
                net_drv_cell[ni] = Some(drv.cell);
                cell_out_nets[drv.cell.0 as usize].push(net.id);
                if let Some(launch) = graph.launch(net.id)
                    && !launch.role.is_io()
                {
                    reg_launch_ps[ni] = Some(launch.arc.delay().max.0);
                }
                for input in graph.fanin(net.id) {
                    let (cell, port) = input.pin;
                    let cell_arc_ps = input.arc.delay().max.0;
                    let in_drv = nl.nets[input.net].driver.as_ref();
                    let dedicated = arch.is_dedicated_wire(
                        in_drv.map(|d| nl.cell_kind(d.cell)),
                        in_drv.map(|d| nl.interner.resolve(d.port)),
                        dkind,
                        nl.interner.resolve(port),
                    );
                    comb_fanin[ni].push(CombFanin {
                        in_net: input.net,
                        in_drv: in_drv.map(|d| d.cell),
                        cell_arc_ps,
                        dedicated,
                    });
                    net_comb_sinks[input.net.0 as usize].push(CombSink {
                        cell,
                        port,
                        out_net: net.id,
                        cell_arc_ps,
                        dedicated,
                    });
                }
            }
            for u in &net.users {
                let ucell = &nl.cells[u.cell];
                let ukind = nl.interner.resolve(ucell.kind);
                let uport = nl.interner.resolve(u.port);
                if arch.is_clock_port(ukind, uport) {
                    continue;
                }
                let capture = targets
                    .capture_group((u.cell, u.port))
                    .map(|group| Capture {
                        group,
                        setup_ps: arch.setup_time(ukind, uport).0,
                    });
                let dedicated = arch.is_dedicated_wire(drv_kind, drv_port, ukind, uport);
                if let Some(capture) = capture {
                    cell_reg_inputs[u.cell.0 as usize].push(RegInputArc {
                        in_net: net.id,
                        in_drv: net_drv_cell[ni],
                        capture,
                        dedicated,
                    });
                }
                net_sinks[ni].push(NetSink {
                    cell: u.cell,
                    port: u.port,
                    capture,
                    dedicated,
                });
            }
        }

        // Fail-safe on combinational cycles: without an order there is no timing
        // guidance, but placement stays legal.
        let topo_nets = graph.order().unwrap_or_default();

        Self {
            num_nets,
            topo_nets,
            net_drv_cell,
            reg_launch_ps,
            targets,
            comb_fanin,
            net_sinks,
            net_comb_sinks,
            cell_out_nets,
            cell_reg_inputs,
            delay_table,
            dedicated_zero_delay_reach: arch.dedicated_wire_zero_delay_reach(),
        }
    }

    /// Slack at a register input that launch group `launch` reaches after
    /// `arrival_ps`, or `None` if such paths are not timed. Without a clock
    /// constraint, paths compete against the worst period in the design.
    fn setup_slack(
        &self,
        launch: usize,
        capture: Capture,
        arrival_ps: i32,
        worst_reg: i32,
    ) -> Option<i32> {
        let target = self.targets.target(launch, capture.group)?;
        let limit = target
            .limit_ps
            .unwrap_or(worst_reg.saturating_mul(target.cycles));
        Some(limit.saturating_sub(capture.setup_ps.saturating_add(arrival_ps)))
    }

    #[inline]
    fn est_wire_ps(&self, a: Option<TileCoord>, b: Option<TileCoord>, dedicated: bool) -> i32 {
        match (a, b) {
            (Some(ca), Some(cb)) => {
                // Dedicated wires only have zero fabric delay within the
                // architecture-declared `(max_dx, max_dy)` reach; inter-tile
                // bypass routes beyond that reach pay normal wire delay.
                if dedicated
                    && ca.x.abs_diff(cb.x) <= self.dedicated_zero_delay_reach.0
                    && ca.y.abs_diff(cb.y) <= self.dedicated_zero_delay_reach.1
                {
                    return 0;
                }
                self.delay_table.est_delay_ps(ca, cb)
            }
            _ => 0,
        }
    }

    /// Compute per-net criticalities (`0..=1000`) using estimated `(dx, dy)` wire
    /// delays from the live placement `state`.
    pub fn placement_criticality(
        &self,
        state: &PhysState,
        coords: &[Option<TileCoord>],
    ) -> BTreeMap<NetId, u32> {
        self.compute_timing(
            |c| {
                let bel = state.bel_of(c)?;
                coords.get(bel.0 as usize).copied().flatten()
            },
            false,
        )
        .net_crits
    }

    /// Compute both per-net and per-sink criticalities (`0..=1000`) from the live
    /// placement `state`, used to seed initial routing with sink-specific Steiner
    /// priorities.
    pub fn placement_criticality_with_sinks(
        &self,
        state: &PhysState,
        coords: &[Option<TileCoord>],
    ) -> (BTreeMap<NetId, u32>, SinkCritMap) {
        let res = self.compute_timing(
            |c| {
                let bel = state.bel_of(c)?;
                coords.get(bel.0 as usize).copied().flatten()
            },
            true,
        );
        (res.net_crits, res.sink_crits)
    }

    /// Compute per-net criticalities and per-edge `(drv_cell, sink_cell, crit)`
    /// for all non-dedicated critical edges (`crit >= min_edge_crit`), including
    /// high-fanout nets that are excluded from HPWL steering.
    pub fn placement_critical_edges(
        &self,
        state: &PhysState,
        coords: &[Option<TileCoord>],
        min_edge_crit: u32,
    ) -> (BTreeMap<NetId, u32>, Vec<CritEdge>) {
        let (net_crit, edges, _) =
            self.placement_critical_edges_with_snapshot(state, coords, min_edge_crit);
        (net_crit, edges)
    }

    /// Like [`Self::placement_critical_edges`], also returning the frozen arrival
    /// and required-time [`TimingSnapshot`] for O(degree) local-slack move scoring.
    pub fn placement_critical_edges_with_snapshot(
        &self,
        state: &PhysState,
        coords: &[Option<TileCoord>],
        min_edge_crit: u32,
    ) -> (BTreeMap<NetId, u32>, Vec<CritEdge>, TimingSnapshot) {
        let res = self.compute_timing(
            |c| {
                let bel = state.bel_of(c)?;
                coords.get(bel.0 as usize).copied().flatten()
            },
            true,
        );
        let filtered = res
            .edges
            .into_iter()
            .filter(|&(_, _, c)| c >= min_edge_crit)
            .collect();
        (res.net_crits, filtered, res.snapshot)
    }

    /// Evaluate the exact 1-hop local `(worst_slack_ps, local_tns_ps)` for all
    /// timing arcs incident to `cells` under the live placement `state` against
    /// the frozen upstream arrivals / downstream required times in `snap`.
    ///
    /// Runs in O(degree) using the device's real `(dx, dy)` [`DelayTable`].
    pub fn local_cells_slack(
        &self,
        snap: &TimingSnapshot,
        state: &PhysState,
        coords: &[Option<TileCoord>],
        cells: &[CellId],
    ) -> (i32, i64) {
        if snap.worst_reg <= 0 {
            return (i32::MAX, 0);
        }
        let cell_coord = |c: CellId| -> Option<TileCoord> {
            let bel = state.bel_of(c)?;
            coords.get(bel.0 as usize).copied().flatten()
        };
        let groups = 0..snap.arr.len();
        let mut min_slack = i32::MAX;
        let mut tns = 0i64;
        // Worst slack of one arc over the launch groups that reach it.
        let mut record = |slack: Option<i32>| {
            let Some(slack) = slack else {
                return;
            };
            min_slack = min_slack.min(slack);
            if slack < 0 {
                tns += i64::from(slack);
            }
        };

        for &c in cells {
            let ci = c.0 as usize;
            let cc = cell_coord(c);
            if let Some(reg_ins) = self.cell_reg_inputs.get(ci) {
                for ra in reg_ins {
                    let in_ni = ra.in_net.0 as usize;
                    let w_ps = self.est_wire_ps(ra.in_drv.and_then(cell_coord), cc, ra.dedicated);
                    record(
                        groups
                            .clone()
                            .filter_map(|g| {
                                let arrival = snap.arr[g][in_ni]? + w_ps;
                                self.setup_slack(g, ra.capture, arrival, snap.worst_reg)
                            })
                            .min(),
                    );
                }
            }
            if let Some(out_nets) = self.cell_out_nets.get(ci) {
                for &out_nid in out_nets {
                    let ni = out_nid.0 as usize;
                    let mut new_arr: Vec<Option<i32>> = vec![None; groups.len()];
                    if let (Some(t_cq), Some(g)) =
                        (self.reg_launch_ps[ni], self.targets.launch_group(out_nid))
                    {
                        new_arr[g] = Some(t_cq);
                    } else {
                        for f in &self.comb_fanin[ni] {
                            let in_ni = f.in_net.0 as usize;
                            let w_ps =
                                self.est_wire_ps(f.in_drv.and_then(cell_coord), cc, f.dedicated);
                            let mut worst: Option<i32> = None;
                            for g in groups.clone() {
                                let Some(in_arr) = snap.arr[g][in_ni] else {
                                    continue;
                                };
                                let cand = in_arr + w_ps + f.cell_arc_ps;
                                new_arr[g] = new_arr[g].max(Some(cand));
                                let out_req = snap.req[g][ni];
                                if out_req < i32::MAX {
                                    let slack = out_req - cand;
                                    worst = Some(worst.map_or(slack, |w| w.min(slack)));
                                }
                            }
                            record(worst);
                        }
                    }
                    let fanout = self.net_sinks[ni].len() + self.net_comb_sinks[ni].len();
                    if fanout > 128 {
                        continue;
                    }
                    for s in &self.net_sinks[ni] {
                        let Some(capture) = s.capture else {
                            continue;
                        };
                        let w_ps = self.est_wire_ps(cc, cell_coord(s.cell), s.dedicated);
                        let slacks = groups.clone().filter_map(|g| {
                            self.setup_slack(g, capture, new_arr[g]? + w_ps, snap.worst_reg)
                        });
                        record(slacks.min());
                    }
                    for cs in &self.net_comb_sinks[ni] {
                        let w_ps = self.est_wire_ps(cc, cell_coord(cs.cell), cs.dedicated);
                        let slacks = groups.clone().filter_map(|g| {
                            let arrival = new_arr[g]? + w_ps;
                            let out_req = snap.req[g][cs.out_net.0 as usize];
                            (out_req < i32::MAX).then(|| out_req - cs.cell_arc_ps - arrival)
                        });
                        record(slacks.min());
                    }
                }
            }
        }
        (min_slack, tns)
    }

    /// Compute per-net criticalities (`0..=1000`) and per-edge critical
    /// `(drv_cell, sink_cell, crit)` tuples from continuous global-placer
    /// coordinates `(x * SCALE, y * SCALE)`.
    pub fn point_critical_edges(
        &self,
        pos: &[(i64, i64)],
        scale: i64,
        min_edge_crit: u32,
    ) -> (BTreeMap<NetId, u32>, Vec<CritEdge>) {
        let half = scale / 2;
        let res = self.compute_timing(
            |c| {
                let &(px, py) = pos.get(c.0 as usize)?;
                Some(TileCoord {
                    x: ((px + half) / scale).clamp(0, i64::from(u16::MAX)) as u16,
                    y: ((py + half) / scale).clamp(0, i64::from(u16::MAX)) as u16,
                })
            },
            true,
        );
        let filtered = res
            .edges
            .into_iter()
            .filter(|&(_, _, c)| c >= min_edge_crit)
            .collect();
        (res.net_crits, filtered)
    }

    /// Arrivals and required times per launch group, so that every path is held
    /// to the target of its own launch and capture.
    fn compute_timing(
        &self,
        cell_coord: impl Fn(CellId) -> Option<TileCoord>,
        want_sinks: bool,
    ) -> TimingResult {
        let num_doms = self.targets.num_launch_groups();

        let mut arr_dom: Vec<Vec<Option<i32>>> = vec![vec![None; self.num_nets]; num_doms];
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            if let (Some(t_cq), Some(dom)) =
                (self.reg_launch_ps[ni], self.targets.launch_group(nid))
            {
                arr_dom[dom][ni] = Some(t_cq);
                continue;
            }
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            for f in &self.comb_fanin[ni] {
                let f_ni = f.in_net.0 as usize;
                let mut w_ps: Option<i32> = None;
                for arr_d in &mut arr_dom {
                    if let Some(in_arr) = arr_d[f_ni] {
                        let w = *w_ps.get_or_insert_with(|| {
                            self.est_wire_ps(f.in_drv.and_then(&cell_coord), dcoord, f.dedicated)
                        });
                        let cand = in_arr + w + f.cell_arc_ps;
                        arr_d[ni] = Some(arr_d[ni].map_or(cand, |b| b.max(cand)));
                    }
                }
            }
        }

        let mut worst_reg = 0i32;
        let mut min_constrained_slack = i32::MAX;
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            if !arr_dom.iter().any(|a| a[ni].is_some()) {
                continue;
            }
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            for s in &self.net_sinks[ni] {
                let Some(capture) = s.capture else {
                    continue;
                };
                let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                for (d, arr_d) in arr_dom.iter().enumerate() {
                    let Some(drv_arr) = arr_d[ni] else {
                        continue;
                    };
                    let Some(target) = self.targets.target(d, capture.group) else {
                        continue;
                    };
                    let total = drv_arr + w_ps + capture.setup_ps;
                    // A path with several cycles needs only part of its delay
                    // per period.
                    let per_cycle = total / target.cycles + i32::from(total % target.cycles > 0);
                    worst_reg = worst_reg.max(per_cycle);
                    if let Some(limit) = target.limit_ps {
                        min_constrained_slack = min_constrained_slack.min(limit - total);
                    }
                }
            }
        }
        if worst_reg <= 0 {
            return TimingResult {
                net_crits: BTreeMap::new(),
                sink_crits: BTreeMap::new(),
                edges: Vec::new(),
                snapshot: TimingSnapshot {
                    arr: Vec::new(),
                    req: Vec::new(),
                    worst_reg: 0,
                    min_constrained_slack: None,
                },
            };
        }

        let mut req_dom: Vec<Vec<i32>> = vec![vec![i32::MAX; self.num_nets]; num_doms];
        for &nid in self.topo_nets.iter().rev() {
            let ni = nid.0 as usize;
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            for s in &self.net_sinks[ni] {
                let Some(capture) = s.capture else {
                    continue;
                };
                let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                for (d, req_d) in req_dom.iter_mut().enumerate() {
                    // Slack left for the arrival at the driver.
                    if let Some(req) = self.setup_slack(d, capture, w_ps, worst_reg) {
                        req_d[ni] = req_d[ni].min(req);
                    }
                }
            }
            if req_dom.iter().any(|r| r[ni] < i32::MAX) {
                for f in &self.comb_fanin[ni] {
                    let w_ps =
                        self.est_wire_ps(f.in_drv.and_then(&cell_coord), dcoord, f.dedicated);
                    let f_ni = f.in_net.0 as usize;
                    for req_d in &mut req_dom {
                        let r = req_d[ni];
                        if r < i32::MAX {
                            req_d[f_ni] = req_d[f_ni].min(r - f.cell_arc_ps - w_ps);
                        }
                    }
                }
            }
        }

        let slack_floor = if min_constrained_slack == i32::MAX {
            0i64
        } else {
            i64::from(min_constrained_slack)
        };
        let span = i64::from(worst_reg.max(self.targets.max_period_ps()).max(1));
        let slack_to_crit = |slack: i32| -> u32 {
            let rel_slack = (i64::from(slack) - slack_floor).max(0);
            (((span - rel_slack) * 1000) / span).clamp(0, 1000) as u32
        };

        let mut net_out = BTreeMap::new();
        for i in 0..self.num_nets {
            let slacks = arr_dom.iter().zip(&req_dom).filter_map(|(arr, req)| {
                let arrival = arr[i]?;
                (req[i] < i32::MAX).then(|| req[i] - arrival)
            });
            let crit = slacks.min().map_or(0, slack_to_crit);
            if crit > 0 {
                net_out.insert(NetId(i as u32), crit);
            }
        }

        let mut sink_out = BTreeMap::new();
        let mut edges_out = Vec::new();
        if want_sinks {
            for i in 0..self.num_nets {
                if !arr_dom.iter().any(|a| a[i].is_some()) {
                    continue;
                }
                let drv_cell = self.net_drv_cell[i];
                let dcoord = drv_cell.and_then(&cell_coord);
                for s in &self.net_sinks[i] {
                    let Some(capture) = s.capture else {
                        continue;
                    };
                    let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                    let mut worst_s_slack = i32::MAX;
                    for (d, arr_d) in arr_dom.iter().enumerate() {
                        if let Some(drv_arr) = arr_d[i]
                            && let Some(slack) =
                                self.setup_slack(d, capture, drv_arr + w_ps, worst_reg)
                        {
                            worst_s_slack = worst_s_slack.min(slack);
                        }
                    }
                    if worst_s_slack == i32::MAX {
                        continue;
                    }
                    let crit = slack_to_crit(worst_s_slack);
                    if crit > 0 {
                        sink_out
                            .entry((s.cell, s.port))
                            .and_modify(|c: &mut u32| *c = (*c).max(crit))
                            .or_insert(crit);
                        if !s.dedicated
                            && let Some(dc) = drv_cell
                            && dc != s.cell
                        {
                            edges_out.push((dc, s.cell, crit));
                        }
                    }
                }
                for cs in &self.net_comb_sinks[i] {
                    let out_ni = cs.out_net.0 as usize;
                    let w_ps = self.est_wire_ps(dcoord, cell_coord(cs.cell), cs.dedicated);
                    let mut worst_s_slack = i32::MAX;
                    for d in 0..num_doms {
                        let (Some(drv_arr), out_req) = (arr_dom[d][i], req_dom[d][out_ni]) else {
                            continue;
                        };
                        if out_req < i32::MAX {
                            worst_s_slack =
                                worst_s_slack.min((out_req - cs.cell_arc_ps) - (drv_arr + w_ps));
                        }
                    }
                    if worst_s_slack < i32::MAX {
                        let crit = slack_to_crit(worst_s_slack);
                        if crit > 0 {
                            sink_out
                                .entry((cs.cell, cs.port))
                                .and_modify(|c: &mut u32| *c = (*c).max(crit))
                                .or_insert(crit);
                            if !cs.dedicated
                                && let Some(dc) = drv_cell
                                && dc != cs.cell
                            {
                                edges_out.push((dc, cs.cell, crit));
                            }
                        }
                    }
                }
            }
        }

        TimingResult {
            net_crits: net_out,
            sink_crits: sink_out,
            edges: edges_out,
            snapshot: TimingSnapshot {
                arr: arr_dom,
                req: req_dom,
                worst_reg,
                min_constrained_slack: (min_constrained_slack < i32::MAX)
                    .then_some(min_constrained_slack),
            },
        }
    }
}

struct TimingResult {
    net_crits: BTreeMap<NetId, u32>,
    sink_crits: SinkCritMap,
    edges: Vec<CritEdge>,
    snapshot: TimingSnapshot,
}
