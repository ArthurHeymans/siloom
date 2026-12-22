//! Fast in-placer static timing & `(dx, dy)` interconnect delay estimator.
//!
//! Runs in O(V + E) (~0.2 ms on 1k-cell designs) so both global placement and
//! simulated annealing can refresh per-net criticalities directly from the live
//! physical placement without cloning `BTreeMap`s or calling full routed STA.

use crate::PhysState;
use siloom_ir::{CellId, NetId, Netlist, PinKey, PortDir, Signal, SymId};
use siloom_physdb::{ArcStart, Arch, DelayTable, TileCoord};
use std::collections::{BTreeMap, VecDeque};

type CritEdge = (CellId, CellId, u32);
type SinkCritMap = BTreeMap<PinKey, u32>;

struct CombFanin {
    in_net: NetId,
    in_drv: Option<CellId>,
    cell_arc_ps: i32,
    dedicated: bool,
}

struct NetSink {
    cell: CellId,
    port: SymId,
    is_reg_ep: bool,
    setup_ps: i32,
    period_ps: Option<i32>,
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
    setup_ps: i32,
    period_ps: Option<i32>,
    dedicated: bool,
}

pub(crate) struct TimingSnapshot {
    pub arr: Vec<Option<i32>>,
    pub req: Vec<i32>,
    pub net_launch_period: Vec<Option<i32>>,
    pub worst_reg: i32,
    pub min_constrained_slack: Option<i32>,
}

pub(crate) struct PlacementTiming<'a> {
    num_nets: usize,
    topo_nets: Vec<NetId>,
    net_drv_cell: Vec<Option<CellId>>,
    /// For each net driven by a register endpoint: its `CLK -> Q` delay (ps).
    reg_launch_ps: Vec<Option<i32>>,
    /// Distinct sorted constrained clock periods (ps); empty or length 1 uses
    /// the single-domain fast path.
    launch_periods: Vec<i32>,
    /// Launch domain index for each register-driven net (`0..launch_periods.len()`
    /// for constrained clocks, `launch_periods.len()` for unconstrained launches).
    reg_launch_dom: Vec<Option<u16>>,
    /// Whether any register-driven net lacks a constrained clock period.
    has_unconstrained_launch: bool,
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
    /// Maximum constrained clock period (ps) seen across endpoints, if any.
    max_clock_period_ps: i32,
    /// Per-device `(dx, dy)` fabric wire delay table.
    delay_table: &'a DelayTable,
    /// Architecture-supplied `(max_dx, max_dy)` reach for zero-delay dedicated wires.
    dedicated_zero_delay_reach: (u16, u16),
}

impl<'a> PlacementTiming<'a> {
    pub fn with_clock_periods_and_delay(
        arch: &dyn Arch,
        nl: &Netlist,
        clock_periods: &BTreeMap<NetId, i32>,
        delay_table: &'a DelayTable,
    ) -> Self {
        let num_nets = nl.nets.len();
        let num_cells = nl.cells.len();
        let mut net_drv_cell = vec![None; num_nets];
        let mut reg_launch_ps = vec![None; num_nets];
        let mut reg_launch_dom = vec![None; num_nets];
        let mut has_unconstrained_launch = false;
        let mut launch_periods: Vec<i32> =
            clock_periods.values().copied().filter(|&p| p > 0).collect();
        launch_periods.sort_unstable();
        launch_periods.dedup();
        let mut comb_fanin: Vec<Vec<CombFanin>> = (0..num_nets).map(|_| Vec::new()).collect();
        let mut net_sinks: Vec<Vec<NetSink>> = (0..num_nets).map(|_| Vec::new()).collect();
        let mut net_comb_sinks: Vec<Vec<CombSink>> = (0..num_nets).map(|_| Vec::new()).collect();
        let mut cell_out_nets: Vec<Vec<NetId>> = (0..num_cells).map(|_| Vec::new()).collect();
        let mut cell_reg_inputs: Vec<Vec<RegInputArc>> =
            (0..num_cells).map(|_| Vec::new()).collect();
        let mut indeg = vec![0u32; num_nets];
        let mut succs: Vec<Vec<NetId>> = vec![Vec::new(); num_nets];
        let mut max_clock_period_ps = 0i32;

        // Precompute each register cell's constrained clock period (if any).
        let cell_clock_period: Vec<Option<i32>> = if clock_periods.is_empty() {
            vec![None; nl.cells.len()]
        } else {
            nl.cells
                .iter()
                .map(|cell| {
                    let kind = nl.interner.resolve(cell.kind);
                    let mut best: Option<i32> = None;
                    for p in &cell.ports {
                        if p.dir == PortDir::Input
                            && arch.is_clock_port(kind, nl.interner.resolve(p.port))
                            && let Signal::Net(clk_nid) = p.signal
                            && let Some(&per) = clock_periods.get(&clk_nid)
                            && per > 0
                        {
                            best = Some(best.map_or(per, |b| b.min(per)));
                        }
                    }
                    best
                })
                .collect()
        };

        for net in &nl.nets {
            let ni = net.id.0 as usize;
            let drv_kind = net.driver.as_ref().map(|d| nl.cell_kind(d.cell));
            let drv_port = net.driver.as_ref().map(|d| nl.interner.resolve(d.port));
            if let Some(drv) = &net.driver {
                let dcell = &nl.cells[drv.cell];
                let dkind = nl.interner.resolve(dcell.kind);
                let out_port = nl.interner.resolve(drv.port);
                net_drv_cell[ni] = Some(drv.cell);
                cell_out_nets[drv.cell.0 as usize].push(net.id);
                let is_ep = arch.cell_role(nl, dcell).is_endpoint();
                let is_comb_out = is_ep && arch.is_comb_output_on_endpoint(dkind, out_port);
                if is_ep && !is_comb_out && !arch.cell_role(nl, dcell).is_io() {
                    reg_launch_ps[ni] =
                        Some(arch.arc(dkind, ArcStart::Clock, out_port).delay().max.0);
                    let dom = match cell_clock_period[drv.cell.0 as usize]
                        .and_then(|p| launch_periods.binary_search(&p).ok())
                    {
                        Some(idx) => idx as u16,
                        None => {
                            has_unconstrained_launch = true;
                            launch_periods.len() as u16
                        }
                    };
                    reg_launch_dom[ni] = Some(dom);
                }
                if !is_ep
                    || is_comb_out
                    || dcell.ports.iter().any(|p| {
                        p.dir == PortDir::Input
                            && arch.is_comb_arc_on_endpoint(
                                dkind,
                                nl.interner.resolve(p.port),
                                out_port,
                            )
                    })
                {
                    for p in &dcell.ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_nid) = p.signal
                        {
                            let in_port = nl.interner.resolve(p.port);
                            if is_ep && !arch.is_comb_arc_on_endpoint(dkind, in_port, out_port) {
                                continue;
                            }
                            let cd = arch
                                .arc(dkind, ArcStart::Pin(in_port), out_port)
                                .delay()
                                .max
                                .0;
                            let in_drv_ref = nl.nets[in_nid].driver.as_ref();
                            let in_drv = in_drv_ref.map(|d| d.cell);
                            let in_drv_kind = in_drv_ref.map(|d| nl.cell_kind(d.cell));
                            let in_drv_port = in_drv_ref.map(|d| nl.interner.resolve(d.port));
                            let dedicated =
                                arch.is_dedicated_wire(in_drv_kind, in_drv_port, dkind, in_port);
                            comb_fanin[ni].push(CombFanin {
                                in_net: in_nid,
                                in_drv,
                                cell_arc_ps: cd,
                                dedicated,
                            });
                            net_comb_sinks[in_nid.0 as usize].push(CombSink {
                                cell: dcell.id,
                                port: p.port,
                                out_net: net.id,
                                cell_arc_ps: cd,
                                dedicated,
                            });
                            succs[in_nid.0 as usize].push(net.id);
                            indeg[ni] += 1;
                        }
                    }
                }
            }
            for u in &net.users {
                let ucell = &nl.cells[u.cell];
                let ukind = nl.interner.resolve(ucell.kind);
                let uport = nl.interner.resolve(u.port);
                if arch.is_clock_port(ukind, uport) {
                    continue;
                }
                let is_reg_ep =
                    arch.cell_role(nl, ucell).is_endpoint() && !arch.cell_role(nl, ucell).is_io();
                let setup = if is_reg_ep {
                    arch.setup_time(ukind, uport).0
                } else {
                    0
                };
                let period = if is_reg_ep {
                    let p = cell_clock_period[u.cell.0 as usize];
                    if let Some(pv) = p {
                        max_clock_period_ps = max_clock_period_ps.max(pv);
                    }
                    p
                } else {
                    None
                };
                let dedicated = arch.is_dedicated_wire(drv_kind, drv_port, ukind, uport);
                if is_reg_ep {
                    cell_reg_inputs[u.cell.0 as usize].push(RegInputArc {
                        in_net: net.id,
                        in_drv: net_drv_cell[ni],
                        setup_ps: setup,
                        period_ps: period,
                        dedicated,
                    });
                }
                net_sinks[ni].push(NetSink {
                    cell: u.cell,
                    port: u.port,
                    is_reg_ep,
                    setup_ps: setup,
                    period_ps: period,
                    dedicated,
                });
            }
        }

        let mut q = VecDeque::new();
        for (i, &deg) in indeg.iter().enumerate() {
            if deg == 0 {
                q.push_back(NetId(i as u32));
            }
        }
        let mut topo_nets = Vec::with_capacity(num_nets);
        while let Some(nid) = q.pop_front() {
            topo_nets.push(nid);
            for &s in &succs[nid.0 as usize] {
                indeg[s.0 as usize] -= 1;
                if indeg[s.0 as usize] == 0 {
                    q.push_back(s);
                }
            }
        }
        // Fail-safe on combinational cycles: leave `topo_nets` empty so placement stays legal.
        if topo_nets.len() != num_nets {
            topo_nets.clear();
        }

        Self {
            num_nets,
            topo_nets,
            net_drv_cell,
            reg_launch_ps,
            launch_periods,
            reg_launch_dom,
            has_unconstrained_launch,
            comb_fanin,
            net_sinks,
            net_comb_sinks,
            cell_out_nets,
            cell_reg_inputs,
            max_clock_period_ps,
            delay_table,
            dedicated_zero_delay_reach: arch.dedicated_wire_zero_delay_reach(),
        }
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
        self.compute_timing_with(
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
        let res = self.compute_timing_with(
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
        let res = self.compute_timing_with(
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
        let mut min_slack = i32::MAX;
        let mut tns = 0i64;
        let mut record = |slack: i32| {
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
                    if let Some(in_arr) = snap.arr[ra.in_net.0 as usize] {
                        let w_ps =
                            self.est_wire_ps(ra.in_drv.and_then(cell_coord), cc, ra.dedicated);
                        let target = match (
                            snap.net_launch_period
                                .get(ra.in_net.0 as usize)
                                .copied()
                                .flatten(),
                            ra.period_ps,
                        ) {
                            (Some(lp), Some(cp)) => lp.min(cp),
                            (_, Some(cp)) => cp,
                            _ => snap.worst_reg,
                        };
                        record((target - ra.setup_ps) - (in_arr + w_ps));
                    }
                }
            }
            if let Some(out_nets) = self.cell_out_nets.get(ci) {
                for &out_nid in out_nets {
                    let ni = out_nid.0 as usize;
                    let new_arr = if let Some(t_cq) = self.reg_launch_ps[ni] {
                        Some(t_cq)
                    } else {
                        let out_req = snap.req[ni];
                        let mut best: Option<i32> = None;
                        for f in &self.comb_fanin[ni] {
                            if let Some(in_arr) = snap.arr[f.in_net.0 as usize] {
                                let w_ps = self.est_wire_ps(
                                    f.in_drv.and_then(cell_coord),
                                    cc,
                                    f.dedicated,
                                );
                                let cand = in_arr + w_ps + f.cell_arc_ps;
                                best = Some(best.map_or(cand, |b| b.max(cand)));
                                if out_req < i32::MAX {
                                    record(out_req - cand);
                                }
                            }
                        }
                        best
                    };
                    let Some(drv_arr) = new_arr else {
                        continue;
                    };
                    let fanout = self.net_sinks[ni].len() + self.net_comb_sinks[ni].len();
                    if fanout > 128 {
                        continue;
                    }
                    for s in &self.net_sinks[ni] {
                        if s.is_reg_ep {
                            let w_ps = self.est_wire_ps(cc, cell_coord(s.cell), s.dedicated);
                            let target = match (
                                snap.net_launch_period.get(ni).copied().flatten(),
                                s.period_ps,
                            ) {
                                (Some(lp), Some(cp)) => lp.min(cp),
                                (_, Some(cp)) => cp,
                                _ => snap.worst_reg,
                            };
                            record((target - s.setup_ps) - (drv_arr + w_ps));
                        }
                    }
                    for cs in &self.net_comb_sinks[ni] {
                        let out_req = snap.req[cs.out_net.0 as usize];
                        if out_req < i32::MAX {
                            let w_ps = self.est_wire_ps(cc, cell_coord(cs.cell), cs.dedicated);
                            record((out_req - cs.cell_arc_ps) - (drv_arr + w_ps));
                        }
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
        let res = self.compute_timing_with(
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

    fn compute_timing_with(
        &self,
        cell_coord: impl Fn(CellId) -> Option<TileCoord>,
        want_sinks: bool,
    ) -> TimingResult {
        let empty_snap = || TimingSnapshot {
            arr: Vec::new(),
            req: Vec::new(),
            net_launch_period: Vec::new(),
            worst_reg: 0,
            min_constrained_slack: None,
        };
        if self.topo_nets.is_empty() {
            return TimingResult {
                net_crits: BTreeMap::new(),
                sink_crits: BTreeMap::new(),
                edges: Vec::new(),
                snapshot: empty_snap(),
            };
        }
        if self.launch_periods.len() > 1 {
            return self.compute_timing_multi_domain(&cell_coord, want_sinks);
        }

        // Forward pass: register-launched arrival times (ps).
        let mut arr: Vec<Option<i32>> = vec![None; self.num_nets];
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            if let Some(t_cq) = self.reg_launch_ps[ni] {
                arr[ni] = Some(t_cq);
                continue;
            }
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            let mut best: Option<i32> = None;
            for f in &self.comb_fanin[ni] {
                if let Some(in_arr) = arr[f.in_net.0 as usize] {
                    let w_ps =
                        self.est_wire_ps(f.in_drv.and_then(&cell_coord), dcoord, f.dedicated);
                    let cand = in_arr + w_ps + f.cell_arc_ps;
                    best = Some(best.map_or(cand, |b| b.max(cand)));
                }
            }
            arr[ni] = best;
        }

        // Find worst reg-to-reg path delay and minimum slack across constrained
        // clock domains so slower passing clocks never steal criticality from
        // tighter failing clocks.
        let mut worst_reg = 0i32;
        let mut min_constrained_slack = i32::MAX;
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            let Some(drv_arr) = arr[ni] else {
                continue;
            };
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            for s in &self.net_sinks[ni] {
                if s.is_reg_ep {
                    let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                    let total = drv_arr + w_ps + s.setup_ps;
                    worst_reg = worst_reg.max(total);
                    if let Some(per) = s.period_ps {
                        min_constrained_slack = min_constrained_slack.min(per - total);
                    }
                }
            }
        }
        if worst_reg <= 0 {
            return TimingResult {
                net_crits: BTreeMap::new(),
                sink_crits: BTreeMap::new(),
                edges: Vec::new(),
                snapshot: empty_snap(),
            };
        }

        // Backward pass: required time at each net's driver pin.
        let mut req = vec![i32::MAX; self.num_nets];
        for &nid in self.topo_nets.iter().rev() {
            let ni = nid.0 as usize;
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            let mut r = req[ni];
            for s in &self.net_sinks[ni] {
                if s.is_reg_ep {
                    let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                    let target_per = s.period_ps.unwrap_or(worst_reg);
                    r = r.min(target_per - s.setup_ps - w_ps);
                }
            }
            req[ni] = r;
            if r < i32::MAX {
                for f in &self.comb_fanin[ni] {
                    let w_ps =
                        self.est_wire_ps(f.in_drv.and_then(&cell_coord), dcoord, f.dedicated);
                    let in_req = r - f.cell_arc_ps - w_ps;
                    req[f.in_net.0 as usize] = req[f.in_net.0 as usize].min(in_req);
                }
            }
        }

        let slack_floor = if min_constrained_slack == i32::MAX {
            0i64
        } else {
            i64::from(min_constrained_slack)
        };
        let span = i64::from(worst_reg.max(self.max_clock_period_ps).max(1));
        let slack_to_crit = |slack: i32| -> u32 {
            let rel_slack = (i64::from(slack) - slack_floor).max(0);
            (((span - rel_slack) * 1000) / span).clamp(0, 1000) as u32
        };

        let mut net_out = BTreeMap::new();
        for (i, (&arr_i, &req_i)) in arr.iter().zip(&req).enumerate() {
            if let Some(a) = arr_i
                && req_i < i32::MAX
            {
                let crit = slack_to_crit(req_i - a);
                if crit > 0 {
                    net_out.insert(NetId(i as u32), crit);
                }
            }
        }

        let mut sink_out = BTreeMap::new();
        let mut edges_out = Vec::new();
        if want_sinks {
            for (i, &arr_i) in arr.iter().enumerate() {
                let Some(drv_arr) = arr_i else {
                    continue;
                };
                let drv_cell = self.net_drv_cell[i];
                let dcoord = drv_cell.and_then(&cell_coord);
                // Register endpoint sinks on this net.
                for s in &self.net_sinks[i] {
                    if s.is_reg_ep {
                        let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                        let target_per = s.period_ps.unwrap_or(worst_reg);
                        let s_slack = (target_per - s.setup_ps) - (drv_arr + w_ps);
                        let crit = slack_to_crit(s_slack);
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
                }
                // Combinational sinks on this net.
                for cs in &self.net_comb_sinks[i] {
                    let out_req = req[cs.out_net.0 as usize];
                    if out_req < i32::MAX {
                        let w_ps = self.est_wire_ps(dcoord, cell_coord(cs.cell), cs.dedicated);
                        let s_slack = (out_req - cs.cell_arc_ps) - (drv_arr + w_ps);
                        let crit = slack_to_crit(s_slack);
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
                arr,
                req,
                net_launch_period: Vec::new(),
                worst_reg,
                min_constrained_slack: (min_constrained_slack < i32::MAX)
                    .then_some(min_constrained_slack),
            },
        }
    }

    /// Multi-clock-period timing analysis: tracks arrivals and required times
    /// per distinct launch clock period so fast-clock-to-slow-clock paths use
    /// `min(launch_period, capture_period)` instead of only the capture period.
    fn compute_timing_multi_domain(
        &self,
        cell_coord: &impl Fn(CellId) -> Option<TileCoord>,
        want_sinks: bool,
    ) -> TimingResult {
        let num_doms = self.launch_periods.len() + usize::from(self.has_unconstrained_launch);
        let dom_period = |d: usize| self.launch_periods.get(d).copied();
        let eff_period = |d: usize, cap_per: Option<i32>| -> Option<i32> {
            match (dom_period(d), cap_per) {
                (Some(lp), Some(cp)) => Some(lp.min(cp)),
                (None, Some(cp)) => Some(cp),
                _ => None,
            }
        };

        let mut arr_dom: Vec<Vec<Option<i32>>> = vec![vec![None; self.num_nets]; num_doms];
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            if let (Some(t_cq), Some(dom)) = (self.reg_launch_ps[ni], self.reg_launch_dom[ni]) {
                arr_dom[usize::from(dom)][ni] = Some(t_cq);
                continue;
            }
            let dcoord = self.net_drv_cell[ni].and_then(cell_coord);
            for f in &self.comb_fanin[ni] {
                let f_ni = f.in_net.0 as usize;
                let mut w_ps: Option<i32> = None;
                for arr_d in &mut arr_dom {
                    if let Some(in_arr) = arr_d[f_ni] {
                        let w = *w_ps.get_or_insert_with(|| {
                            self.est_wire_ps(f.in_drv.and_then(cell_coord), dcoord, f.dedicated)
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
            let dcoord = self.net_drv_cell[ni].and_then(cell_coord);
            for s in &self.net_sinks[ni] {
                if !s.is_reg_ep {
                    continue;
                }
                let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                for (d, arr_d) in arr_dom.iter().enumerate() {
                    let Some(drv_arr) = arr_d[ni] else {
                        continue;
                    };
                    let total = drv_arr + w_ps + s.setup_ps;
                    worst_reg = worst_reg.max(total);
                    if let Some(per) = eff_period(d, s.period_ps) {
                        min_constrained_slack = min_constrained_slack.min(per - total);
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
                    net_launch_period: Vec::new(),
                    worst_reg: 0,
                    min_constrained_slack: None,
                },
            };
        }

        let mut req_dom: Vec<Vec<i32>> = vec![vec![i32::MAX; self.num_nets]; num_doms];
        for &nid in self.topo_nets.iter().rev() {
            let ni = nid.0 as usize;
            let dcoord = self.net_drv_cell[ni].and_then(cell_coord);
            for s in &self.net_sinks[ni] {
                if !s.is_reg_ep {
                    continue;
                }
                let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                for (d, req_d) in req_dom.iter_mut().enumerate() {
                    let target_per = eff_period(d, s.period_ps).unwrap_or(worst_reg);
                    req_d[ni] = req_d[ni].min(target_per - s.setup_ps - w_ps);
                }
            }
            if req_dom.iter().any(|r| r[ni] < i32::MAX) {
                for f in &self.comb_fanin[ni] {
                    let w_ps = self.est_wire_ps(f.in_drv.and_then(cell_coord), dcoord, f.dedicated);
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
        let span = i64::from(worst_reg.max(self.max_clock_period_ps).max(1));
        let slack_to_crit = |slack: i32| -> u32 {
            let rel_slack = (i64::from(slack) - slack_floor).max(0);
            (((span - rel_slack) * 1000) / span).clamp(0, 1000) as u32
        };

        let mut net_out = BTreeMap::new();
        let mut snap_arr = vec![None; self.num_nets];
        let mut snap_req = vec![i32::MAX; self.num_nets];
        let mut snap_lp = vec![None; self.num_nets];
        for i in 0..self.num_nets {
            let mut best_slack = i32::MAX;
            let mut best_dom: Option<usize> = None;
            let mut max_arr: Option<(i32, usize)> = None;
            for d in 0..num_doms {
                let Some(a) = arr_dom[d][i] else {
                    continue;
                };
                if max_arr.is_none_or(|(ma, _)| a > ma) {
                    max_arr = Some((a, d));
                }
                let r = req_dom[d][i];
                if r < i32::MAX {
                    let sl = r - a;
                    if sl < best_slack {
                        best_slack = sl;
                        best_dom = Some(d);
                    }
                }
            }
            if let Some(d) = best_dom {
                snap_arr[i] = arr_dom[d][i];
                snap_req[i] = req_dom[d][i];
                snap_lp[i] = dom_period(d);
                let crit = slack_to_crit(best_slack);
                if crit > 0 {
                    net_out.insert(NetId(i as u32), crit);
                }
            } else if let Some((a, d)) = max_arr {
                snap_arr[i] = Some(a);
                snap_lp[i] = dom_period(d);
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
                let dcoord = drv_cell.and_then(cell_coord);
                for s in &self.net_sinks[i] {
                    if !s.is_reg_ep {
                        continue;
                    }
                    let w_ps = self.est_wire_ps(dcoord, cell_coord(s.cell), s.dedicated);
                    let mut worst_s_slack = i32::MAX;
                    for (d, arr_d) in arr_dom.iter().enumerate() {
                        if let Some(drv_arr) = arr_d[i] {
                            let target_per = eff_period(d, s.period_ps).unwrap_or(worst_reg);
                            worst_s_slack =
                                worst_s_slack.min((target_per - s.setup_ps) - (drv_arr + w_ps));
                        }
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
                arr: snap_arr,
                req: snap_req,
                net_launch_period: snap_lp,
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
