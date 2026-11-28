//! Fast in-placer static timing & `(dx, dy)` interconnect delay estimator.
//!
//! Runs in O(V + E) (~0.2 ms on 1k-cell designs) so both global placement and
//! simulated annealing can refresh per-net criticalities directly from the live
//! physical placement without cloning `BTreeMap`s or calling full routed STA.

use crate::PhysState;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_physdb::{Arch, TileCoord};
use std::collections::{BTreeMap, VecDeque};

pub(crate) struct PlacementTiming {
    num_nets: usize,
    topo_nets: Vec<NetId>,
    net_drv_cell: Vec<Option<CellId>>,
    /// For each net driven by a register endpoint: its `CLK -> Q` delay (ps).
    reg_launch_ps: Vec<Option<i32>>,
    /// For each net driven by a combinational cell: `(in_net, in_cell_opt, cell_arc_ps)`.
    comb_fanin: Vec<Vec<(NetId, Option<CellId>, i32)>>,
    /// For each net: `(sink_cell, is_reg_endpoint, setup_ps, clock_period_ps)`.
    net_sinks: Vec<Vec<(CellId, bool, i32, Option<i32>)>>,
    /// Maximum constrained clock period (ps) seen across endpoints, if any.
    max_clock_period_ps: i32,
}

impl PlacementTiming {
    pub fn with_clock_periods(
        arch: &dyn Arch,
        nl: &Netlist,
        clock_periods: &BTreeMap<NetId, i32>,
    ) -> Self {
        let num_nets = nl.nets.len();
        let mut net_drv_cell = vec![None; num_nets];
        let mut reg_launch_ps = vec![None; num_nets];
        let mut comb_fanin: Vec<Vec<(NetId, Option<CellId>, i32)>> = vec![Vec::new(); num_nets];
        let mut net_sinks: Vec<Vec<(CellId, bool, i32, Option<i32>)>> = vec![Vec::new(); num_nets];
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
            if let Some(drv) = &net.driver {
                let dcell = &nl.cells[drv.cell.0 as usize];
                let dkind = nl.interner.resolve(dcell.kind);
                let out_port = nl.interner.resolve(drv.port);
                net_drv_cell[ni] = Some(drv.cell);
                if arch.is_timing_endpoint(nl, dcell) {
                    if !arch.is_io_endpoint(nl, dcell) {
                        reg_launch_ps[ni] = Some(arch.cell_delay(dkind, "CLK", out_port).max.0);
                    }
                } else {
                    for p in &dcell.ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_nid) = p.signal
                        {
                            let in_port = nl.interner.resolve(p.port);
                            let cd = arch.cell_delay(dkind, in_port, out_port).max.0;
                            let in_drv = nl.nets[in_nid.0 as usize].driver.as_ref().map(|d| d.cell);
                            comb_fanin[ni].push((in_nid, in_drv, cd));
                            succs[in_nid.0 as usize].push(net.id);
                            indeg[ni] += 1;
                        }
                    }
                }
            }
            for u in &net.users {
                let ucell = &nl.cells[u.cell.0 as usize];
                let ukind = nl.interner.resolve(ucell.kind);
                let uport = nl.interner.resolve(u.port);
                if arch.is_clock_port(ukind, uport) {
                    continue;
                }
                let is_reg_ep =
                    arch.is_timing_endpoint(nl, ucell) && !arch.is_io_endpoint(nl, ucell);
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
                net_sinks[ni].push((u.cell, is_reg_ep, setup, period));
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
            comb_fanin,
            net_sinks,
            max_clock_period_ps,
        }
    }

    #[inline]
    fn est_wire_ps(a: Option<TileCoord>, b: Option<TileCoord>) -> i32 {
        match (a, b) {
            (Some(ca), Some(cb)) => {
                let d = i32::from((i32::from(ca.x) - i32::from(cb.x)).unsigned_abs() as u16)
                    + i32::from((i32::from(ca.y) - i32::from(cb.y)).unsigned_abs() as u16);
                if d == 0 { 0 } else { 250 + 280 * d }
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
        self.compute_criticality_with(|c| {
            let bel = state.cell_to_bel[c.0 as usize]?;
            coords.get(bel.0 as usize).copied().flatten()
        })
    }

    /// Compute per-net criticalities (`0..=1000`) from continuous global-placer
    /// coordinates `(x * SCALE, y * SCALE)`.
    pub fn point_criticality(&self, pos: &[(i64, i64)], scale: i64) -> BTreeMap<NetId, u32> {
        let half = scale / 2;
        self.compute_criticality_with(|c| {
            let &(px, py) = pos.get(c.0 as usize)?;
            Some(TileCoord {
                x: ((px + half) / scale).clamp(0, i64::from(u16::MAX)) as u16,
                y: ((py + half) / scale).clamp(0, i64::from(u16::MAX)) as u16,
            })
        })
    }

    fn compute_criticality_with(
        &self,
        cell_coord: impl Fn(CellId) -> Option<TileCoord>,
    ) -> BTreeMap<NetId, u32> {
        if self.topo_nets.is_empty() {
            return BTreeMap::new();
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
            for &(in_nid, in_drv, cd) in &self.comb_fanin[ni] {
                if let Some(in_arr) = arr[in_nid.0 as usize] {
                    let w_ps = Self::est_wire_ps(in_drv.and_then(&cell_coord), dcoord);
                    let cand = in_arr + w_ps + cd;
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
            for &(scell, is_reg_ep, setup, period_opt) in &self.net_sinks[ni] {
                if is_reg_ep {
                    let w_ps = Self::est_wire_ps(dcoord, cell_coord(scell));
                    let total = drv_arr + w_ps + setup;
                    worst_reg = worst_reg.max(total);
                    if let Some(per) = period_opt {
                        min_constrained_slack = min_constrained_slack.min(per - total);
                    }
                }
            }
        }
        if worst_reg <= 0 {
            return BTreeMap::new();
        }

        // Backward pass: required time at each net's driver pin.
        let mut req = vec![i32::MAX; self.num_nets];
        for &nid in self.topo_nets.iter().rev() {
            let ni = nid.0 as usize;
            let dcoord = self.net_drv_cell[ni].and_then(&cell_coord);
            let mut r = req[ni];
            for &(scell, is_reg_ep, setup, period_opt) in &self.net_sinks[ni] {
                if is_reg_ep {
                    let w_ps = Self::est_wire_ps(dcoord, cell_coord(scell));
                    let target_per = period_opt.unwrap_or(worst_reg);
                    r = r.min(target_per - setup - w_ps);
                }
            }
            req[ni] = r;
            if r < i32::MAX {
                for &(in_nid, in_drv, cd) in &self.comb_fanin[ni] {
                    let w_ps = Self::est_wire_ps(in_drv.and_then(&cell_coord), dcoord);
                    let in_req = r - cd - w_ps;
                    req[in_nid.0 as usize] = req[in_nid.0 as usize].min(in_req);
                }
            }
        }

        let slack_floor = if min_constrained_slack == i32::MAX {
            0i64
        } else {
            i64::from(min_constrained_slack)
        };
        let span = i64::from(worst_reg.max(self.max_clock_period_ps).max(1));
        let mut out = BTreeMap::new();
        for i in 0..self.num_nets {
            if let Some(a) = arr[i]
                && req[i] < i32::MAX
            {
                let rel_slack = (i64::from(req[i] - a) - slack_floor).max(0);
                let crit = (((span - rel_slack) * 1000) / span).clamp(0, 1000) as u32;
                if crit > 0 {
                    out.insert(NetId(i as u32), crit);
                }
            }
        }
        out
    }
}
