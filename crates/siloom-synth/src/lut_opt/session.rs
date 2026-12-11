//! Checked LUT-network editing session.
//!
//! Centralizes liveness (`dead`), instance protection (`ProtectedCells`),
//! boundary-net guards (top ports, inout users, hard-mux `I0`/`I1` data pins,
//! flop `D` pins), topological LUT levels/required-levels, fail-closed cycle
//! checks, and atomic netlist edits.

use std::collections::VecDeque;

use rustc_hash::FxHashSet;
use siloom_ir::param::widen_lut_table;
use siloom_ir::{CellId, NetId, Netlist, PinRef, PortConn, PortDir, Signal};

use crate::TechLibrary;
use crate::cone::{INPUTS, parse_lut4};
use crate::netlist_query::{ProtectedCells, has_inout_user, top_port_nets};

/// Parsed live 4-LUT cell snapshot.
#[derive(Clone, Debug)]
pub(crate) struct Lut {
    pub(crate) cell: CellId,
    pub(crate) family: &'static str,
    pub(crate) output: NetId,
    pub(crate) inputs: Vec<Signal>,
    pub(crate) table: u16,
}

/// Active editing session for post-mapping 4-LUT optimization passes.
pub(crate) struct LutSession<'a> {
    pub(crate) nl: &'a mut Netlist,
    pub(crate) lib: &'a TechLibrary,
    protected: &'a ProtectedCells,
    top_nets: FxHashSet<NetId>,
    dead: FxHashSet<CellId>,
    pub(crate) levels: Vec<u16>,
    pub(crate) req_levels: Vec<u16>,
}

impl<'a> LutSession<'a> {
    pub(crate) fn new(
        nl: &'a mut Netlist,
        lib: &'a TechLibrary,
        protected: &'a ProtectedCells,
    ) -> Self {
        let top_nets = top_port_nets(nl);
        let n_nets = nl.nets.len();
        Self {
            nl,
            lib,
            protected,
            top_nets,
            dead: FxHashSet::default(),
            levels: vec![0; n_nets],
            req_levels: vec![u16::MAX; n_nets],
        }
    }

    #[inline]
    pub(crate) fn is_dead(&self, cid: CellId) -> bool {
        self.dead.contains(&cid)
    }

    #[inline]
    pub(crate) fn is_protected(&self, cid: CellId) -> bool {
        self.protected.is_protected_cell(self.nl, cid)
    }

    #[inline]
    pub(crate) fn is_top_net(&self, net: NetId) -> bool {
        self.top_nets.contains(&net)
    }

    /// Parse `cid` as a live `<= 4`-input LUT (even if protected).
    pub(crate) fn live_lut(&self, cid: CellId) -> Option<Lut> {
        if self.dead.contains(&cid) {
            return None;
        }
        let Ok(Some((spec_idx, gate))) = parse_lut4(self.nl, &self.nl.cells[cid], self.lib) else {
            return None;
        };
        Some(Lut {
            cell: cid,
            family: self.lib.luts[spec_idx].family,
            output: gate.output,
            inputs: gate.inputs,
            table: gate.table,
        })
    }

    /// Parse `cid` as a live, unprotected `<= 4`-input LUT that may be edited or removed.
    pub(crate) fn editable_lut(&self, cid: CellId) -> Option<Lut> {
        if self.dead.contains(&cid) || self.is_protected(cid) {
            return None;
        }
        self.live_lut(cid)
    }

    /// Whether `net` drives a hard wide-mux data pin (`I0`/`I1`).
    pub(crate) fn is_hard_mux_data_net(&self, net: NetId) -> bool {
        self.nl.nets[net].users.iter().any(|u| {
            !self.dead.contains(&u.cell)
                && matches!(self.nl.interner.resolve(u.port), "I0" | "I1")
                && self
                    .lib
                    .wide_mux
                    .is_hard_mux(self.nl.interner.resolve(self.nl.cells[u.cell].kind))
        })
    }

    /// Whether `net` drives a hard wide-mux data pin (`I0`/`I1`) or a flop `D` pin
    /// where removing its driving LUT is illegal or breaks LUT-flop pairing.
    pub(crate) fn is_protected_sink_net(&self, net: NetId) -> bool {
        self.nl.nets[net].users.iter().any(|u| {
            if self.dead.contains(&u.cell) {
                return false;
            }
            let kind = self.nl.interner.resolve(self.nl.cells[u.cell].kind);
            let pname = self.nl.interner.resolve(u.port);
            if self.lib.wide_mux.is_hard_mux(kind) && matches!(pname, "I0" | "I1") {
                return true;
            }
            pname == "D"
                && self
                    .lib
                    .flops
                    .iter()
                    .any(|f| kind.starts_with(f.kind_prefix))
        })
    }

    /// Whether `net` is observed by a top-level port or an `inout` pin.
    #[inline]
    pub(crate) fn is_external_net(&self, net: NetId) -> bool {
        self.top_nets.contains(&net) || has_inout_user(self.nl, &self.dead, net)
    }

    /// Whether the LUT driving `net` may be completely eliminated (bypassed or
    /// folded to a constant).
    #[inline]
    pub(crate) fn can_eliminate_net(&self, net: NetId) -> bool {
        !self.is_external_net(net) && !self.is_protected_sink_net(net)
    }

    /// Deduplicated live user cells of `net`.
    pub(crate) fn live_users(&self, net: NetId) -> Vec<CellId> {
        let mut users: Vec<CellId> = self.nl.nets[net]
            .users
            .iter()
            .map(|u| u.cell)
            .filter(|c| !self.dead.contains(c))
            .collect();
        users.sort_unstable();
        users.dedup();
        users
    }

    /// Whether every live user of `net` is in `allowed`.
    pub(crate) fn users_subset_of(&self, net: NetId, allowed: &[CellId]) -> bool {
        !self.nl.nets[net]
            .users
            .iter()
            .any(|u| !self.dead.contains(&u.cell) && !allowed.contains(&u.cell))
    }

    /// If `sig` is driven by a live, editable LUT whose only live user is `parent`
    /// (and whose output is not external), return that child [`Lut`].
    /// If `family` is `Some(fam)`, also require matching LUT family.
    pub(crate) fn sole_user_child(
        &self,
        parent: CellId,
        sig: Signal,
        family: Option<&str>,
    ) -> Option<Lut> {
        let Signal::Net(net) = sig else {
            return None;
        };
        if self.is_external_net(net) {
            return None;
        }
        let drv = self.nl.nets[net].driver.as_ref()?;
        if drv.cell == parent {
            return None;
        }
        if !self.users_subset_of(net, &[parent]) {
            return None;
        }
        let lut = self.editable_lut(drv.cell)?;
        if let Some(fam) = family
            && lut.family != fam
        {
            return None;
        }
        Some(lut)
    }

    /// Whether `family` has a LUT primitive of at least `arity` inputs.
    pub(crate) fn supports_arity(&self, family: &str, arity: usize) -> bool {
        let target = arity.max(1);
        self.lib
            .luts
            .iter()
            .any(|s| s.family == family && s.arity >= target)
    }

    #[inline]
    pub(crate) fn sig_level(&self, sig: Signal) -> u16 {
        match sig {
            Signal::Net(n) => self.levels[n.0 as usize],
            Signal::Const(_) => 0,
        }
    }

    #[inline]
    pub(crate) fn lut_level(&self, inputs: &[Signal]) -> u16 {
        inputs
            .iter()
            .map(|&s| self.sig_level(s))
            .max()
            .unwrap_or(0)
            .saturating_add(1)
    }

    #[inline]
    pub(crate) fn req_budget(&self, out_net: NetId) -> u16 {
        let lvl = self.levels[out_net.0 as usize];
        self.req_levels[out_net.0 as usize].min(lvl.saturating_add(1))
    }

    /// Recompute exact topological LUT arrival levels and required levels.
    pub(crate) fn recompute_levels(&mut self) {
        let n_nets = self.nl.nets.len();
        self.levels.resize(n_nets, 0);
        self.levels.fill(0);
        self.req_levels.resize(n_nets, u16::MAX);
        self.req_levels.fill(u16::MAX);

        let mut lut_gates: Vec<Lut> = Vec::new();
        let mut net_to_lut: Vec<Option<usize>> = vec![None; n_nets];
        for ci in 0..self.nl.cells.len() {
            let cid = CellId(ci as u32);
            if let Some(lut) = self.live_lut(cid) {
                let idx = lut_gates.len();
                net_to_lut[lut.output.0 as usize] = Some(idx);
                lut_gates.push(lut);
            }
        }
        let n_luts = lut_gates.len();
        let mut indeg = vec![0u32; n_luts];
        let mut succs: Vec<Vec<usize>> = vec![Vec::new(); n_luts];
        for (i, lut) in lut_gates.iter().enumerate() {
            for &sig in &lut.inputs {
                if let Signal::Net(n) = sig
                    && let Some(p) = net_to_lut[n.0 as usize]
                    && p != i
                {
                    indeg[i] += 1;
                    succs[p].push(i);
                }
            }
        }
        let mut q: VecDeque<usize> = (0..n_luts).filter(|&i| indeg[i] == 0).collect();
        let mut topo: Vec<usize> = Vec::with_capacity(n_luts);
        while let Some(i) = q.pop_front() {
            topo.push(i);
            let out_lvl = lut_gates[i]
                .inputs
                .iter()
                .filter_map(|s| match *s {
                    Signal::Net(n) => Some(self.levels[n.0 as usize]),
                    Signal::Const(_) => None,
                })
                .max()
                .unwrap_or(0)
                .saturating_add(1);
            self.levels[lut_gates[i].output.0 as usize] = out_lvl;
            for &s in &succs[i] {
                indeg[s] -= 1;
                if indeg[s] == 0 {
                    q.push_back(s);
                }
            }
        }

        // Seed required levels at non-LUT sinks (DFFs, ALUs, BSRAMs, hard muxes, top ports).
        for lut in &lut_gates {
            let out_net = lut.output;
            let feeds_non_lut = self.top_nets.contains(&out_net)
                || self.nl.nets[out_net].users.iter().any(|u| {
                    !self.dead.contains(&u.cell)
                        && !self
                            .lib
                            .is_lut_kind(self.nl.interner.resolve(self.nl.cells[u.cell].kind))
                });
            if feeds_non_lut {
                let l = self.levels[out_net.0 as usize];
                let r = &mut self.req_levels[out_net.0 as usize];
                if l < *r {
                    *r = l;
                }
            }
        }
        // Reverse-topological propagation of required levels.
        for &i in topo.iter().rev() {
            let out_req = self.req_levels[lut_gates[i].output.0 as usize];
            if out_req == u16::MAX {
                continue;
            }
            let in_req = out_req.saturating_sub(1);
            for &sig in &lut_gates[i].inputs {
                if let Signal::Net(n) = sig {
                    let r = &mut self.req_levels[n.0 as usize];
                    if in_req < *r {
                        *r = in_req;
                    }
                }
            }
        }
        for (r, &l) in self.req_levels.iter_mut().zip(self.levels.iter()) {
            if *r == u16::MAX {
                *r = l;
            }
        }
    }

    /// Fail-closed cycle check: returns `true` iff `cand` is guaranteed not to
    /// transitively depend on `u_out` through any non-flop combinational cell.
    pub(crate) fn is_cycle_free_divisor(&self, u_out: NetId, cand: NetId) -> bool {
        if cand == u_out {
            return false;
        }
        let mut seen: FxHashSet<NetId> = FxHashSet::default();
        let mut stack = vec![cand];
        let mut steps = 0usize;
        while let Some(cur) = stack.pop() {
            if cur == u_out {
                return false;
            }
            if !seen.insert(cur) {
                continue;
            }
            steps += 1;
            if steps > 64 {
                return false;
            }
            if let Some(drv) = self.nl.nets[cur].driver.as_ref()
                && !self.dead.contains(&drv.cell)
            {
                let kind = self.nl.interner.resolve(self.nl.cells[drv.cell].kind);
                let is_flop = self
                    .lib
                    .flops
                    .iter()
                    .any(|f| kind.starts_with(f.kind_prefix));
                if !is_flop {
                    for p in &self.nl.cells[drv.cell].ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_n) = p.signal
                        {
                            stack.push(in_n);
                        }
                    }
                }
            }
        }
        true
    }

    /// Rewrite a LUT cell in-place to implement `(inputs, table)` in `family`
    /// and update `self.levels[out_net]`.
    pub(crate) fn rewrite_lut(
        &mut self,
        cid: CellId,
        family: &str,
        out_net: NetId,
        inputs: &[Signal],
        table: u16,
    ) -> bool {
        let target_arity = inputs.len().max(1);
        let Some(spec) = self
            .lib
            .luts
            .iter()
            .filter(|s| s.family == family && s.arity >= target_arity)
            .min_by_key(|s| s.arity)
        else {
            return false;
        };

        let expanded_tt = widen_lut_table(u64::from(table), inputs.len(), spec.arity);
        let width = 1usize << spec.arity;

        let old_inputs: Vec<NetId> = self.nl.cells[cid]
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .filter_map(|p| match p.signal {
                Signal::Net(n) => Some(n),
                Signal::Const(_) => None,
            })
            .collect();
        for old_n in old_inputs {
            self.nl.nets[old_n].users.retain(|u| u.cell != cid);
        }

        let new_kind = self.nl.interner.intern(spec.kind);
        let out_port = self.nl.interner.intern(spec.output_port);
        let mut new_ports = Vec::with_capacity(spec.arity + 1);
        let mut new_net_refs = Vec::with_capacity(inputs.len());
        for (idx, &port_name) in INPUTS.iter().enumerate().take(spec.arity) {
            let sig = inputs
                .get(idx)
                .copied()
                .unwrap_or(Signal::Const(siloom_ir::ConstBit::Zero));
            let sym = self.nl.interner.intern(port_name);
            new_ports.push(PortConn {
                port: sym,
                dir: PortDir::Input,
                signal: sig,
            });
            if let Signal::Net(n) = sig {
                new_net_refs.push((n, sym));
            }
        }
        new_ports.push(PortConn {
            port: out_port,
            dir: PortDir::Output,
            signal: Signal::Net(out_net),
        });

        let cell = &mut self.nl.cells[cid];
        cell.kind = new_kind;
        cell.ports = new_ports;
        cell.params.insert(
            spec.init_param.to_owned(),
            format!("{expanded_tt:0width$b}"),
        );

        for (n, sym) in new_net_refs {
            self.nl.nets[n].users.push(PinRef {
                cell: cid,
                port: sym,
            });
        }
        if let Some(drv) = self.nl.nets[out_net].driver.as_mut()
            && drv.cell == cid
        {
            drv.port = out_port;
        }
        self.levels[out_net.0 as usize] = self.lut_level(inputs);
        true
    }

    /// Redirect every live user of `out_net` to `replacement` and kill `cid`.
    pub(crate) fn redirect_and_kill(&mut self, cid: CellId, out_net: NetId, replacement: Signal) {
        let users = std::mem::take(&mut self.nl.nets[out_net].users);
        for u_ref in users {
            if self.dead.contains(&u_ref.cell) {
                continue;
            }
            let cell = &mut self.nl.cells[u_ref.cell];
            for p in &mut cell.ports {
                if p.dir == PortDir::Input
                    && p.port == u_ref.port
                    && p.signal == Signal::Net(out_net)
                {
                    p.signal = replacement;
                }
            }
            if let Signal::Net(rep_net) = replacement {
                self.nl.nets[rep_net].users.push(u_ref);
            }
        }
        self.kill_lut(cid, out_net);
    }

    /// Detach a dead LUT cell's inputs/output and mark it for removal.
    pub(crate) fn kill_lut(&mut self, cid: CellId, out_net: NetId) {
        self.nl.nets[out_net].driver = None;
        let in_nets: Vec<NetId> = self.nl.cells[cid]
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .filter_map(|p| match p.signal {
                Signal::Net(n) => Some(n),
                Signal::Const(_) => None,
            })
            .collect();
        for in_n in in_nets {
            self.nl.nets[in_n].users.retain(|u| u.cell != cid);
        }
        self.nl.cells[cid].ports.clear();
        self.dead.insert(cid);
    }

    /// Collect `cid`, its live fanouts, and its live input drivers before an edit
    /// (since `redirect_and_kill` clears `users` and `ports`).
    pub(crate) fn neighborhood(&self, cid: CellId, out_net: NetId) -> Vec<CellId> {
        let mut out = Vec::with_capacity(8);
        out.push(cid);
        for u in &self.nl.nets[out_net].users {
            if !self.dead.contains(&u.cell) {
                out.push(u.cell);
            }
        }
        for p in &self.nl.cells[cid].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(in_n) = p.signal
                && let Some(drv) = &self.nl.nets[in_n].driver
                && !self.dead.contains(&drv.cell)
            {
                out.push(drv.cell);
            }
        }
        out
    }

    /// Mark a previously captured neighborhood (plus any new inputs/users of `cid`)
    /// as dirty for the next round.
    pub(crate) fn mark_cells_dirty(&self, dirty: &mut [bool], cells: &[CellId]) {
        for &c in cells {
            if !self.dead.contains(&c)
                && let Some(slot) = dirty.get_mut(c.0 as usize)
            {
                *slot = true;
            }
        }
    }

    /// Compact dead cells out of the netlist.
    pub(crate) fn finish(self) {
        if !self.dead.is_empty() {
            let dead = self.dead;
            self.nl.remove_cells(|c| dead.contains(&c.id));
        }
    }
}
