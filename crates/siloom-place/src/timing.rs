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
    /// For each net: `(sink_cell, is_reg_endpoint, setup_ps)`.
    net_sinks: Vec<Vec<(CellId, bool, i32)>>,
}

impl PlacementTiming {
    pub fn new(arch: &dyn Arch, nl: &Netlist) -> Self {
        let num_nets = nl.nets.len();
        let mut net_drv_cell = vec![None; num_nets];
        let mut reg_launch_ps = vec![None; num_nets];
        let mut comb_fanin: Vec<Vec<(NetId, Option<CellId>, i32)>> = vec![Vec::new(); num_nets];
        let mut net_sinks: Vec<Vec<(CellId, bool, i32)>> = vec![Vec::new(); num_nets];
        let mut indeg = vec![0u32; num_nets];
        let mut succs: Vec<Vec<NetId>> = vec![Vec::new(); num_nets];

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
                net_sinks[ni].push((u.cell, is_reg_ep, setup));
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
        self.compute_criticality_impl(Some(state), coords)
    }

    fn compute_criticality_impl(
        &self,
        state: Option<&PhysState>,
        coords: &[Option<TileCoord>],
    ) -> BTreeMap<NetId, u32> {
        if self.topo_nets.is_empty() {
            return BTreeMap::new();
        }
        let cell_coord = |c: CellId| -> Option<TileCoord> {
            let st = state?;
            let bel = st.cell_to_bel[c.0 as usize]?;
            coords.get(bel.0 as usize).copied().flatten()
        };

        // Forward pass: register-launched arrival times (ps).
        let mut arr: Vec<Option<i32>> = vec![None; self.num_nets];
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            if let Some(t_cq) = self.reg_launch_ps[ni] {
                arr[ni] = Some(t_cq);
                continue;
            }
            let dcoord = self.net_drv_cell[ni].and_then(cell_coord);
            let mut best: Option<i32> = None;
            for &(in_nid, in_drv, cd) in &self.comb_fanin[ni] {
                if let Some(in_arr) = arr[in_nid.0 as usize] {
                    let w_ps = if state.is_some() {
                        Self::est_wire_ps(in_drv.and_then(cell_coord), dcoord)
                    } else {
                        0
                    };
                    let cand = in_arr + w_ps + cd;
                    best = Some(best.map_or(cand, |b| b.max(cand)));
                }
            }
            arr[ni] = best;
        }

        // Find worst reg-to-reg path delay.
        let mut worst_reg = 0i32;
        for &nid in &self.topo_nets {
            let ni = nid.0 as usize;
            let Some(drv_arr) = arr[ni] else {
                continue;
            };
            let dcoord = self.net_drv_cell[ni].and_then(cell_coord);
            for &(scell, is_reg_ep, setup) in &self.net_sinks[ni] {
                if is_reg_ep {
                    let w_ps = if state.is_some() {
                        Self::est_wire_ps(dcoord, cell_coord(scell))
                    } else {
                        0
                    };
                    worst_reg = worst_reg.max(drv_arr + w_ps + setup);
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
            let dcoord = self.net_drv_cell[ni].and_then(cell_coord);
            let mut r = req[ni];
            for &(scell, is_reg_ep, setup) in &self.net_sinks[ni] {
                if is_reg_ep {
                    let w_ps = if state.is_some() {
                        Self::est_wire_ps(dcoord, cell_coord(scell))
                    } else {
                        0
                    };
                    r = r.min(worst_reg - setup - w_ps);
                }
            }
            req[ni] = r;
            if r < i32::MAX {
                for &(in_nid, in_drv, cd) in &self.comb_fanin[ni] {
                    let w_ps = if state.is_some() {
                        Self::est_wire_ps(in_drv.and_then(cell_coord), dcoord)
                    } else {
                        0
                    };
                    let in_req = r - cd - w_ps;
                    req[in_nid.0 as usize] = req[in_nid.0 as usize].min(in_req);
                }
            }
        }

        let span = i64::from(worst_reg.max(1));
        let mut out = BTreeMap::new();
        for i in 0..self.num_nets {
            if let Some(a) = arr[i]
                && req[i] < i32::MAX
            {
                let slack = i64::from(req[i] - a).max(0);
                let crit = (((span - slack) * 1000) / span).clamp(0, 1000) as u32;
                if crit > 0 {
                    out.insert(NetId(i as u32), crit);
                }
            }
        }
        out
    }
}
