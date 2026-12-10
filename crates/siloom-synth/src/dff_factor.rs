//! Post-AIG shared flip-flop control factoring (`RESET`/`SET` and `CE`).
//!
//! Scans groups of `>= MIN_GROUP_SIZE` flip-flops sharing identical clock and
//! control nets whose single-fanout `D`-input LUTs share a common synchronous
//! reset/set condition (`f|_{c=pol} == 0/1`) or hold condition
//! (`f|_{e=pol} == Q`). Factors the shared condition into a single shared LUT
//! driving `RESET`/`SET` or `CE` across the entire word, eliminating or
//! shrinking every per-bit `D` LUT without fragmenting CLS control sets.

use std::collections::BTreeMap;

use rustc_hash::FxHashSet;
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};

use crate::cone::{INPUTS, parse_lut};
use crate::generic::{DffReset, GenericDff};
use crate::mapper::is_keep_attr;
use crate::{EquivalenceResult, TechLibrary};

const MIN_GROUP_SIZE: usize = 4;
/// Maximum LUT depth permitted for a factored `CE` or `RESET`/`SET` control net
/// so high-fanout control signals never become the critical path.
const MAX_CTRL_LEVEL: u16 = 4;

/// Compute combinational LUT depth of every net in `nl` (0 for non-LUT drivers).
fn compute_net_levels(nl: &Netlist, lib: &TechLibrary) -> Vec<u16> {
    let mut levels = vec![0u16; nl.nets.len()];
    let mut lut_cells: Vec<CellId> = Vec::new();
    let mut lut_idx_by_cell: Vec<Option<usize>> = vec![None; nl.cells.len()];
    for cell in &nl.cells {
        if lib.is_lut_kind(nl.interner.resolve(cell.kind)) {
            lut_idx_by_cell[cell.id.0 as usize] = Some(lut_cells.len());
            lut_cells.push(cell.id);
        }
    }
    if lut_cells.is_empty() {
        return levels;
    }
    let n = lut_cells.len();
    let mut indeg = vec![0u32; n];
    let mut succs: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (li, &cid) in lut_cells.iter().enumerate() {
        for p in &nl.cells[cid].ports {
            if p.dir == PortDir::Input
                && let Signal::Net(nid) = p.signal
                && let Some(drv) = &nl.nets[nid].driver
                && let Some(drv_li) = lut_idx_by_cell[drv.cell.0 as usize]
                && drv_li != li
            {
                indeg[li] += 1;
                succs[drv_li].push(li);
            }
        }
    }
    let mut q: std::collections::VecDeque<usize> = (0..n).filter(|&i| indeg[i] == 0).collect();
    while let Some(li) = q.pop_front() {
        let cid = lut_cells[li];
        let mut max_in = 0u16;
        let mut out_net = None;
        for p in &nl.cells[cid].ports {
            match (p.dir, p.signal) {
                (PortDir::Input, Signal::Net(nid)) => {
                    max_in = max_in.max(levels[nid.0 as usize]);
                }
                (PortDir::Output, Signal::Net(nid)) => {
                    out_net = Some(nid);
                }
                _ => {}
            }
        }
        if let Some(nid) = out_net {
            levels[nid.0 as usize] = max_in.saturating_add(1);
        }
        for &s in &succs[li] {
            indeg[s] -= 1;
            if indeg[s] == 0 {
                q.push_back(s);
            }
        }
    }
    levels
}

fn port_net(nl: &Netlist, cid: CellId, port: &str) -> Option<NetId> {
    nl.cells[cid].ports.iter().find_map(|p| {
        if nl.interner.resolve(p.port) == port {
            match p.signal {
                Signal::Net(n) => Some(n),
                _ => None,
            }
        } else {
            None
        }
    })
}

/// Evaluate cofactor of an `arity`-variable truth table `tt` with input `var`
/// fixed to `val` (`false` = 0, `true` = 1), returning the `(arity - 1)`-var
/// truth table over the remaining inputs in order.
fn cofactor(tt: u16, arity: usize, var: usize, val: bool) -> u16 {
    let rem = arity - 1;
    let mut out = 0u16;
    for m in 0..(1usize << rem) {
        let low = m & ((1 << var) - 1);
        let high = (m >> var) << (var + 1);
        let idx = high | (usize::from(val) << var) | low;
        out |= ((tt >> idx) & 1) << m;
    }
    out
}

/// Truth table of variable `var` in an `arity`-variable table.
fn var_tt(arity: usize, var: usize) -> u16 {
    let mut out = 0u16;
    for m in 0..(1usize << arity) {
        if ((m >> var) & 1) != 0 {
            out |= 1 << m;
        }
    }
    out
}

/// Strip redundant support variables from `(inputs, table)`.
fn reduce_inputs(mut inputs: Vec<Signal>, mut table: u16) -> (Vec<Signal>, u16) {
    for bit in (0..inputs.len()).rev() {
        let f0 = cofactor(table, inputs.len(), bit, false);
        let f1 = cofactor(table, inputs.len(), bit, true);
        if f0 == f1 {
            inputs.remove(bit);
            table = f0;
        }
    }
    (inputs, table)
}

fn fresh_cell_name(nl: &Netlist, counter: &mut usize, tag: &str) -> String {
    loop {
        let name = format!("$dff_factor${tag}${}", *counter);
        *counter += 1;
        if !nl.cells.iter().any(|c| c.hier_name == name) {
            return name;
        }
    }
}

fn fresh_net_name(nl: &Netlist, counter: &mut usize, tag: &str) -> String {
    loop {
        let name = format!("$dff_factor${tag}${}", *counter);
        *counter += 1;
        if !nl.nets.iter().any(|n| n.hier_name == name) {
            return name;
        }
    }
}

/// Emit a single LUT cell (selecting from `lib` family `spec_idx`) driving a new net.
fn emit_ctrl_lut(
    nl: &mut Netlist,
    lib: &TechLibrary,
    spec_idx: usize,
    inputs: &[NetId],
    table: u16,
    counter: &mut usize,
    tag: &str,
) -> NetId {
    let spec = lib.select_lut(spec_idx, inputs.len());
    let pin_count = spec.arity;
    let width = 1usize << pin_count;
    let mut init = 0u16;
    for i in 0..width {
        let row = i & ((1 << inputs.len()) - 1);
        init |= ((table >> row) & 1) << i;
    }
    let cname = fresh_cell_name(nl, counter, tag);
    let nname = fresh_net_name(nl, counter, tag);
    let out_net = nl.add_net(nname);
    let cid = nl.add_cell(cname, spec.kind);
    nl.cells[cid]
        .params
        .insert(spec.init_param.into(), format!("{init:0width$b}"));
    for (i, pin) in INPUTS[..pin_count].iter().enumerate() {
        let sig = inputs
            .get(i)
            .map_or(Signal::Const(ConstBit::Zero), |&n| Signal::Net(n));
        nl.connect_signal(cid, pin, PortDir::Input, sig)
            .expect("connect ctrl lut input");
    }
    nl.connect_signal(cid, spec.output_port, PortDir::Output, Signal::Net(out_net))
        .expect("connect ctrl lut output");
    out_net
}

/// Rewrite a DFF's driving LUT to `(rem_inputs, rem_table)` or bypass it if it
/// collapsed to a single positive wire or constant. Returns `true` if `lut_cid`
/// was bypassed and should be removed.
fn rewrite_or_bypass_d_lut(
    nl: &mut Netlist,
    lib: &TechLibrary,
    dff_cid: CellId,
    lut_cid: CellId,
    spec_idx: usize,
    rem_inputs: Vec<Signal>,
    rem_table: u16,
) -> bool {
    let (rem_inputs, rem_table) = reduce_inputs(rem_inputs, rem_table);
    // Bypass directly when the simplified expression is a single positive net.
    if rem_inputs.len() == 1
        && rem_table == 0b10
        && let Signal::Net(src_net) = rem_inputs[0]
    {
        nl.disconnect_port(dff_cid, "D");
        nl.connect(dff_cid, "D", PortDir::Input, src_net)
            .expect("rewire bypassed DFF.D");
        return true;
    }

    let spec = lib.select_lut(spec_idx, rem_inputs.len());
    let pin_count = spec.arity;
    let width = 1usize << pin_count;
    let mut init = 0u16;
    for i in 0..width {
        let row = i & ((1 << rem_inputs.len()) - 1);
        init |= ((rem_table >> row) & 1) << i;
    }
    let out_net = port_net(nl, lut_cid, spec.output_port).expect("LUT output net");
    for pin in INPUTS {
        nl.disconnect_port(lut_cid, pin);
    }
    nl.disconnect_port(lut_cid, spec.output_port);
    nl.cells[lut_cid].kind = nl.interner.intern(spec.kind);
    nl.cells[lut_cid]
        .params
        .insert(spec.init_param.into(), format!("{init:0width$b}"));
    for (i, pin) in INPUTS[..pin_count].iter().enumerate() {
        let sig = rem_inputs
            .get(i)
            .copied()
            .unwrap_or(Signal::Const(ConstBit::Zero));
        nl.connect_signal(lut_cid, pin, PortDir::Input, sig)
            .expect("reconnect simplified D-LUT input");
    }
    nl.connect_signal(
        lut_cid,
        spec.output_port,
        PortDir::Output,
        Signal::Net(out_net),
    )
    .expect("reconnect simplified D-LUT output");
    false
}

/// Whether bypassing the D-LUT with `(rem_inputs, rem_table)` would connect
/// `DFF.D` directly to a non-pairable driver (requiring a passthrough LUT on
/// fabrics where `!lib.ff_d_direct_from_routing`).
///
/// Ordinary LUT drivers and target-declared [`TechLibrary::ff_d_pairable_drivers`]
/// pair directly into the DFF's slice without a passthrough LUT, so they return
/// `false`. Constant cofactors (`red_in.is_empty()`) return `true` because the
/// follow-up re-map turns them into constant drivers that need a passthrough LUT.
fn bypasses_to_non_pairable(
    nl: &Netlist,
    lib: &TechLibrary,
    rem_inputs: &[Signal],
    rem_table: u16,
) -> bool {
    let (red_in, red_tt) = reduce_inputs(rem_inputs.to_vec(), rem_table);
    if red_in.is_empty() {
        return true;
    }
    if red_in.len() == 1 && red_tt == 0b10 {
        match red_in[0] {
            Signal::Net(src_net) => {
                let Some(drv) = nl.nets[src_net].driver.as_ref() else {
                    return true;
                };
                let drv_kind = nl.interner.resolve(nl.cells[drv.cell].kind);
                let drv_port = nl.interner.resolve(drv.port);
                let is_pairable_lut = lib.is_lut_kind(drv_kind);
                let is_pairable_hard = lib.is_ff_d_pairable_driver(drv_kind, drv_port);
                !(is_pairable_lut || is_pairable_hard)
            }
            _ => true,
        }
    } else {
        false
    }
}

fn collect_top_port_nets(nl: &Netlist) -> FxHashSet<NetId> {
    let mut out = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(n) = *sig {
                out.insert(n);
            }
        }
    }
    out
}

/// Factor shared synchronous `RESET`/`SET` and nested `CE` controls out of
/// single-fanout `D`-input LUTs across groups of `>= 4` matching flip-flops.
///
/// Only runs when [`TechLibrary::supports_dff_control_factoring`] is set (e.g.
/// Gowin, where combined `CE` + reset primitives exist and synchronous reset
/// overrides `CE`).
///
/// Returns the number of flip-flops whose `D`-input LUT was simplified or
/// eliminated.
pub fn factor_dff_controls(nl: &mut Netlist, lib: &TechLibrary) -> usize {
    if !lib.supports_dff_control_factoring {
        return 0;
    }
    let mut total_factored = 0usize;
    let mut counter = 0usize;
    for _ in 0..4 {
        let n = factor_nested_ce(nl, lib, &mut counter);
        total_factored += n;
        if n == 0 {
            break;
        }
    }
    total_factored += factor_sync_reset_set(nl, lib, &mut counter);
    total_factored
}

/// Pass 1: Factor shared nested hold enables (`f|_{e=hold_pol} == Q`) into `CE`.
fn factor_nested_ce(nl: &mut Netlist, lib: &TechLibrary, counter: &mut usize) -> usize {
    #[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
    struct CeGroupKey {
        clk: NetId,
        negedge: bool,
        ce: Option<NetId>,
        rst_kind: u8,
        rst: Option<NetId>,
        en: NetId,
        hold_pol: bool,
    }

    struct CeCand {
        dff: CellId,
        lut: CellId,
        spec_idx: usize,
        dff_desc: GenericDff,
        rem_inputs: Vec<Signal>,
        rem_table: u16,
    }

    let top_port_nets = collect_top_port_nets(nl);
    let mut groups: BTreeMap<CeGroupKey, Vec<CeCand>> = BTreeMap::new();
    for cell in &nl.cells {
        if is_keep_attr(cell) {
            continue;
        }
        let Some(dff_desc) = GenericDff::parse(nl.interner.resolve(cell.kind)) else {
            continue;
        };
        let (Some(clk), Some(d_net), Some(q_net)) = (
            port_net(nl, cell.id, "CLK"),
            port_net(nl, cell.id, "D"),
            port_net(nl, cell.id, "Q"),
        ) else {
            continue;
        };
        // Only rewrite single-fanout D-LUTs not observed by any top-level port.
        if nl.nets[d_net].users.len() != 1 || top_port_nets.contains(&d_net) {
            continue;
        }
        let Some(drv) = nl.nets[d_net].driver.as_ref() else {
            continue;
        };
        let lut_cid = drv.cell;
        if is_keep_attr(&nl.cells[lut_cid]) {
            continue;
        }
        let Ok(Some((spec_idx, gate))) = parse_lut(nl, &nl.cells[lut_cid], lib) else {
            continue;
        };
        let arity = gate.inputs.len();
        if arity < 2 {
            continue;
        }
        // Find `q_net` among the LUT's inputs.
        let Some(q_idx) = gate.inputs.iter().position(|&s| s == Signal::Net(q_net)) else {
            continue;
        };
        // Require existing CE / reset pins to be driven by real nets (not constants),
        // so constant-tied controls are never mistaken for absent controls.
        let ce = if dff_desc.enable {
            let Some(n) = port_net(nl, cell.id, "CE") else {
                continue;
            };
            Some(n)
        } else {
            None
        };
        let rst = if let Some(p) = dff_desc.reset.port() {
            let Some(n) = port_net(nl, cell.id, p) else {
                continue;
            };
            Some(n)
        } else {
            None
        };
        let rst_kind = match dff_desc.reset {
            DffReset::None => 0,
            DffReset::SyncReset => 1,
            DffReset::SyncSet => 2,
            DffReset::AsyncClear => 3,
            DffReset::AsyncPreset => 4,
        };
        for (k, &sig) in gate.inputs.iter().enumerate() {
            if k == q_idx {
                continue;
            }
            let Signal::Net(en_net) = sig else {
                continue;
            };
            let new_q_idx = if q_idx > k { q_idx - 1 } else { q_idx };
            let q_tt = var_tt(arity - 1, new_q_idx);
            let f0 = cofactor(gate.table, arity, k, false);
            let f1 = cofactor(gate.table, arity, k, true);
            for (hold_pol, hold_tt, active_tt) in [(false, f0, f1), (true, f1, f0)] {
                if hold_tt == q_tt {
                    let mut rem_inputs = gate.inputs.clone();
                    rem_inputs.remove(k);
                    if !lib.ff_d_direct_from_routing
                        && bypasses_to_non_pairable(nl, lib, &rem_inputs, active_tt)
                    {
                        continue;
                    }
                    groups
                        .entry(CeGroupKey {
                            clk,
                            negedge: dff_desc.negedge,
                            ce,
                            rst_kind,
                            rst,
                            en: en_net,
                            hold_pol,
                        })
                        .or_default()
                        .push(CeCand {
                            dff: cell.id,
                            lut: lut_cid,
                            spec_idx,
                            dff_desc,
                            rem_inputs,
                            rem_table: active_tt,
                        });
                }
            }
        }
    }

    let mut ranked: Vec<(CeGroupKey, Vec<CeCand>)> = groups
        .into_iter()
        .filter(|(_, v)| v.len() >= MIN_GROUP_SIZE)
        .collect();
    ranked.sort_by_key(|(k, v)| (std::cmp::Reverse(v.len()), *k));

    let net_levels = compute_net_levels(nl, lib);
    let mut used_dffs: FxHashSet<CellId> = FxHashSet::default();
    let mut dead_luts: FxHashSet<CellId> = FxHashSet::default();
    let mut factored = 0usize;

    for (key, cands) in ranked {
        let new_ce_level = match (key.ce, key.hold_pol) {
            (None, false) => net_levels[key.en.0 as usize],
            (None, true) => net_levels[key.en.0 as usize].saturating_add(1),
            (Some(old_ce), _) => net_levels[old_ce.0 as usize]
                .max(net_levels[key.en.0 as usize])
                .saturating_add(1),
        };
        if new_ce_level > MAX_CTRL_LEVEL {
            continue;
        }
        let active: Vec<CeCand> = cands
            .into_iter()
            .filter(|c| !used_dffs.contains(&c.dff))
            .collect();
        if active.len() < MIN_GROUP_SIZE {
            continue;
        }
        let spec_idx = active[0].spec_idx;
        let new_ce_net = match (key.ce, key.hold_pol) {
            (None, false) => key.en,
            (None, true) => emit_ctrl_lut(nl, lib, spec_idx, &[key.en], 0b01, counter, "ce"),
            (Some(old_ce), false) => {
                emit_ctrl_lut(nl, lib, spec_idx, &[old_ce, key.en], 0b1000, counter, "ce")
            }
            (Some(old_ce), true) => {
                emit_ctrl_lut(nl, lib, spec_idx, &[old_ce, key.en], 0b0010, counter, "ce")
            }
        };
        for cand in active {
            used_dffs.insert(cand.dff);
            let mut new_desc = cand.dff_desc;
            new_desc.enable = true;
            nl.cells[cand.dff].kind = nl.interner.intern(new_desc.kind());
            nl.disconnect_port(cand.dff, "CE");
            nl.connect(cand.dff, "CE", PortDir::Input, new_ce_net)
                .expect("connect factored CE");
            if rewrite_or_bypass_d_lut(
                nl,
                lib,
                cand.dff,
                cand.lut,
                cand.spec_idx,
                cand.rem_inputs,
                cand.rem_table,
            ) {
                dead_luts.insert(cand.lut);
            }
            factored += 1;
        }
    }

    if !dead_luts.is_empty() {
        nl.remove_cells(|c| dead_luts.contains(&c.id));
    }
    factored
}

/// Pass 2: Factor shared synchronous reset/set (`f|_{c=active_hi} == 0/1`) into `RESET`/`SET`.
fn factor_sync_reset_set(nl: &mut Netlist, lib: &TechLibrary, counter: &mut usize) -> usize {
    #[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
    struct RstGroupKey {
        clk: NetId,
        negedge: bool,
        ce: Option<NetId>,
        existing_rst: Option<NetId>,
        ctrl: NetId,
        active_hi: bool,
        target_one: bool,
    }

    struct RstCand {
        dff: CellId,
        lut: CellId,
        spec_idx: usize,
        dff_desc: GenericDff,
        rem_inputs: Vec<Signal>,
        rem_table: u16,
    }

    let top_port_nets = collect_top_port_nets(nl);
    let mut groups: BTreeMap<RstGroupKey, Vec<RstCand>> = BTreeMap::new();
    for cell in &nl.cells {
        if is_keep_attr(cell) {
            continue;
        }
        let Some(dff_desc) = GenericDff::parse(nl.interner.resolve(cell.kind)) else {
            continue;
        };
        // Only apply to no-reset or matching sync-reset/sync-set DFFs.
        if matches!(dff_desc.reset, DffReset::AsyncClear | DffReset::AsyncPreset) {
            continue;
        }
        let (Some(clk), Some(d_net)) = (port_net(nl, cell.id, "CLK"), port_net(nl, cell.id, "D"))
        else {
            continue;
        };
        if nl.nets[d_net].users.len() != 1 || top_port_nets.contains(&d_net) {
            continue;
        }
        let Some(drv) = nl.nets[d_net].driver.as_ref() else {
            continue;
        };
        let lut_cid = drv.cell;
        if is_keep_attr(&nl.cells[lut_cid]) {
            continue;
        }
        let Ok(Some((spec_idx, gate))) = parse_lut(nl, &nl.cells[lut_cid], lib) else {
            continue;
        };
        let arity = gate.inputs.len();
        if arity < 2 {
            continue;
        }
        // Require existing CE / reset pins to be driven by real nets (not constants).
        let ce = if dff_desc.enable {
            let Some(n) = port_net(nl, cell.id, "CE") else {
                continue;
            };
            Some(n)
        } else {
            None
        };
        let existing_rst = if let Some(p) = dff_desc.reset.port() {
            let Some(n) = port_net(nl, cell.id, p) else {
                continue;
            };
            Some(n)
        } else {
            None
        };
        let full_mask = (1u16 << (1usize << (arity - 1))) - 1;

        for (k, &sig) in gate.inputs.iter().enumerate() {
            let Signal::Net(ctrl_net) = sig else {
                continue;
            };
            let f0 = cofactor(gate.table, arity, k, false);
            let f1 = cofactor(gate.table, arity, k, true);
            for (active_hi, forced_tt, rem_tt) in [(false, f0, f1), (true, f1, f0)] {
                let target_one = if forced_tt == 0 {
                    false
                } else if forced_tt == full_mask {
                    true
                } else {
                    continue;
                };
                // Must preserve hardware power-up init state: on Gowin, `DFF`/`DFFE`/`DFFR`/`DFFRE`
                // power up at 0 while `DFFS`/`DFFSE` power up at 1, so only factor a sync SET
                // into a flip-flop that is already a `SyncSet` variant.
                match (dff_desc.reset, target_one) {
                    (DffReset::None, true)
                    | (DffReset::SyncReset, true)
                    | (DffReset::SyncSet, false) => continue,
                    _ => {}
                }
                let mut rem_inputs = gate.inputs.clone();
                rem_inputs.remove(k);
                if !lib.ff_d_direct_from_routing
                    && bypasses_to_non_pairable(nl, lib, &rem_inputs, rem_tt)
                {
                    continue;
                }
                groups
                    .entry(RstGroupKey {
                        clk,
                        negedge: dff_desc.negedge,
                        ce,
                        existing_rst,
                        ctrl: ctrl_net,
                        active_hi,
                        target_one,
                    })
                    .or_default()
                    .push(RstCand {
                        dff: cell.id,
                        lut: lut_cid,
                        spec_idx,
                        dff_desc,
                        rem_inputs,
                        rem_table: rem_tt,
                    });
            }
        }
    }

    let mut ranked: Vec<(RstGroupKey, Vec<RstCand>)> = groups
        .into_iter()
        .filter(|(_, v)| v.len() >= MIN_GROUP_SIZE)
        .collect();
    ranked.sort_by_key(|(k, v)| (std::cmp::Reverse(v.len()), *k));

    let net_levels = compute_net_levels(nl, lib);
    let mut used_dffs: FxHashSet<CellId> = FxHashSet::default();
    let mut dead_luts: FxHashSet<CellId> = FxHashSet::default();
    let mut factored = 0usize;

    for (key, cands) in ranked {
        let new_rst_level = match (key.existing_rst, key.ce, key.active_hi) {
            (None, None, true) => net_levels[key.ctrl.0 as usize],
            (None, None, false) => net_levels[key.ctrl.0 as usize].saturating_add(1),
            (None, Some(ce), _) => net_levels[key.ctrl.0 as usize]
                .max(net_levels[ce.0 as usize])
                .saturating_add(1),
            (Some(r), None, _) => net_levels[key.ctrl.0 as usize]
                .max(net_levels[r.0 as usize])
                .saturating_add(1),
            (Some(r), Some(ce), _) => net_levels[key.ctrl.0 as usize]
                .max(net_levels[ce.0 as usize])
                .max(net_levels[r.0 as usize])
                .saturating_add(1),
        };
        if new_rst_level > MAX_CTRL_LEVEL {
            continue;
        }
        let active: Vec<RstCand> = cands
            .into_iter()
            .filter(|c| !used_dffs.contains(&c.dff))
            .collect();
        if active.len() < MIN_GROUP_SIZE {
            continue;
        }
        let spec_idx = active[0].spec_idx;
        // `new_rst = existing_rst | (ce & (ctrl == active_hi))`
        // Truth table bit index: i0 = ctrl, i1 = ce, i2 = existing_rst.
        let new_rst_net = match (key.existing_rst, key.ce, key.active_hi) {
            (None, None, true) => key.ctrl,
            (None, None, false) => {
                emit_ctrl_lut(nl, lib, spec_idx, &[key.ctrl], 0b01, counter, "rst")
            }
            (None, Some(ce), true) => {
                // ctrl & ce
                emit_ctrl_lut(nl, lib, spec_idx, &[key.ctrl, ce], 0b1000, counter, "rst")
            }
            (None, Some(ce), false) => {
                // !ctrl & ce -> bit (ctrl=0, ce=1) = idx 2 -> 0b0100
                emit_ctrl_lut(nl, lib, spec_idx, &[key.ctrl, ce], 0b0100, counter, "rst")
            }
            (Some(r), None, true) => {
                // ctrl | r
                emit_ctrl_lut(nl, lib, spec_idx, &[key.ctrl, r], 0b1110, counter, "rst")
            }
            (Some(r), None, false) => {
                // !ctrl | r -> false only at (ctrl=1, r=0) = idx 1 -> 0b1101
                emit_ctrl_lut(nl, lib, spec_idx, &[key.ctrl, r], 0b1101, counter, "rst")
            }
            (Some(r), Some(ce), true) => {
                // r | (ctrl & ce): i0=ctrl, i1=ce, i2=r -> 1 when i2=1 (bits 4..7) or (i0=1,i1=1) (bit 3)
                emit_ctrl_lut(
                    nl,
                    lib,
                    spec_idx,
                    &[key.ctrl, ce, r],
                    0b1111_1000,
                    counter,
                    "rst",
                )
            }
            (Some(r), Some(ce), false) => {
                // r | (!ctrl & ce): i0=ctrl, i1=ce, i2=r -> 1 when i2=1 (bits 4..7) or (i0=0,i1=1) (bit 2)
                emit_ctrl_lut(
                    nl,
                    lib,
                    spec_idx,
                    &[key.ctrl, ce, r],
                    0b1111_0100,
                    counter,
                    "rst",
                )
            }
        };

        let rst_kind = if key.target_one {
            DffReset::SyncSet
        } else {
            DffReset::SyncReset
        };
        let rst_port = rst_kind.port().expect("sync reset/set port");

        for cand in active {
            used_dffs.insert(cand.dff);
            let mut new_desc = cand.dff_desc;
            new_desc.reset = rst_kind;
            nl.cells[cand.dff].kind = nl.interner.intern(new_desc.kind());
            nl.disconnect_port(cand.dff, rst_port);
            nl.connect(cand.dff, rst_port, PortDir::Input, new_rst_net)
                .expect("connect factored RESET/SET");
            if rewrite_or_bypass_d_lut(
                nl,
                lib,
                cand.dff,
                cand.lut,
                cand.spec_idx,
                cand.rem_inputs,
                cand.rem_table,
            ) {
                dead_luts.insert(cand.lut);
            }
            factored += 1;
        }
    }

    if !dead_luts.is_empty() {
        nl.remove_cells(|c| dead_luts.contains(&c.id));
    }
    factored
}

/// Why [`check_dff_factoring`] rejected a factoring.
enum DffCheckFailure {
    /// The check hit a proof limit (support size, cone depth, missing net).
    Inconclusive(String),
    /// Factoring provably changed a flip-flop's behavior or structure.
    Mismatch(String),
}

/// Exhaustively verify that [`factor_dff_controls`] preserved sequential
/// next-state semantics, clock polarity, async reset, and power-up init state
/// for every flip-flop in `after` relative to `before`.
///
/// Returns [`EquivalenceResult::Counterexample`] for a proven change and
/// [`EquivalenceResult::NotVerified`] when a proof limit is hit.
pub fn verify_dff_factoring(
    before: &Netlist,
    after: &Netlist,
    lib: &TechLibrary,
) -> EquivalenceResult {
    match check_dff_factoring(before, after, lib) {
        Ok(()) => EquivalenceResult::Verified,
        Err(DffCheckFailure::Inconclusive(reason)) => EquivalenceResult::NotVerified(reason),
        Err(DffCheckFailure::Mismatch(details)) => EquivalenceResult::Counterexample(details),
    }
}

fn check_dff_factoring(
    before: &Netlist,
    after: &Netlist,
    lib: &TechLibrary,
) -> Result<(), DffCheckFailure> {
    const MAX_VERIFY_SUPPORT: usize = 12;

    let before_dffs: BTreeMap<&str, CellId> = before
        .cells
        .iter()
        .filter(|c| GenericDff::parse(before.interner.resolve(c.kind)).is_some())
        .map(|c| (c.hier_name.as_str(), c.id))
        .collect();
    let after_dffs: BTreeMap<&str, CellId> = after
        .cells
        .iter()
        .filter(|c| GenericDff::parse(after.interner.resolve(c.kind)).is_some())
        .map(|c| (c.hier_name.as_str(), c.id))
        .collect();
    if before_dffs.len() != after_dffs.len() {
        return Err(DffCheckFailure::Mismatch(format!(
            "DFF count mismatch after factoring: before {}, after {}",
            before_dffs.len(),
            after_dffs.len()
        )));
    }

    let before_net_names: FxHashSet<&str> =
        before.nets.iter().map(|n| n.hier_name.as_str()).collect();

    fn dff_init_is_one(desc: GenericDff) -> bool {
        matches!(desc.reset, DffReset::SyncSet | DffReset::AsyncPreset)
    }

    fn is_async_reset(r: DffReset) -> bool {
        matches!(r, DffReset::AsyncClear | DffReset::AsyncPreset)
    }

    #[allow(clippy::too_many_arguments)]
    fn collect_support<'a>(
        nl: &'a Netlist,
        lib: &TechLibrary,
        sig: Signal,
        stop_nets: &FxHashSet<&str>,
        expand_nets: &FxHashSet<NetId>,
        support: &mut Vec<&'a str>,
        seen: &mut FxHashSet<&'a str>,
        depth: usize,
    ) -> Result<(), String> {
        if depth > 8 {
            return Err("exceeded combinational cone depth during DFF factoring check".into());
        }
        let Signal::Net(nid) = sig else {
            return Ok(());
        };
        let name = nl.nets[nid].hier_name.as_str();
        let should_expand = expand_nets.contains(&nid) || !stop_nets.contains(name);
        if !should_expand {
            if seen.insert(name) {
                support.push(name);
            }
            return Ok(());
        }
        let Some(drv) = nl.nets[nid].driver.as_ref() else {
            if seen.insert(name) {
                support.push(name);
            }
            return Ok(());
        };
        let Ok(Some((_, gate))) = parse_lut(nl, &nl.cells[drv.cell], lib) else {
            if seen.insert(name) {
                support.push(name);
            }
            return Ok(());
        };
        for &inp in &gate.inputs {
            collect_support(
                nl,
                lib,
                inp,
                stop_nets,
                expand_nets,
                support,
                seen,
                depth + 1,
            )?;
        }
        Ok(())
    }

    fn eval_sig(
        nl: &Netlist,
        lib: &TechLibrary,
        sig: Signal,
        stop_nets: &FxHashSet<&str>,
        expand_nets: &FxHashSet<NetId>,
        env: &BTreeMap<&str, bool>,
    ) -> Result<bool, String> {
        match sig {
            Signal::Const(ConstBit::One) => Ok(true),
            Signal::Const(_) => Ok(false),
            Signal::Net(nid) => {
                let name = nl.nets[nid].hier_name.as_str();
                if let Some(&v) = env.get(name) {
                    return Ok(v);
                }
                let should_expand = expand_nets.contains(&nid) || !stop_nets.contains(name);
                if !should_expand {
                    return Err(format!(
                        "missing support net `{name}` in DFF factoring check"
                    ));
                }
                let Some(drv) = nl.nets[nid].driver.as_ref() else {
                    return Err(format!(
                        "undriven internal net `{name}` in DFF factoring check"
                    ));
                };
                let Ok(Some((_, gate))) = parse_lut(nl, &nl.cells[drv.cell], lib) else {
                    return Err(format!(
                        "non-LUT internal net `{name}` in DFF factoring check"
                    ));
                };
                let mut idx = 0usize;
                for (bit, &inp) in gate.inputs.iter().enumerate() {
                    if eval_sig(nl, lib, inp, stop_nets, expand_nets, env)? {
                        idx |= 1 << bit;
                    }
                }
                Ok(((gate.table >> idx) & 1) != 0)
            }
        }
    }

    fn port_sig(nl: &Netlist, cid: CellId, port: &str) -> Option<Signal> {
        nl.cells[cid]
            .ports
            .iter()
            .find(|p| nl.interner.resolve(p.port) == port)
            .map(|p| p.signal)
    }

    fn eval_next_state(
        nl: &Netlist,
        lib: &TechLibrary,
        cid: CellId,
        desc: GenericDff,
        stop_nets: &FxHashSet<&str>,
        expand_nets: &FxHashSet<NetId>,
        env: &BTreeMap<&str, bool>,
    ) -> Result<bool, String> {
        let q = eval_sig(
            nl,
            lib,
            port_sig(nl, cid, "Q").ok_or("missing Q port")?,
            stop_nets,
            expand_nets,
            env,
        )?;
        let d = eval_sig(
            nl,
            lib,
            port_sig(nl, cid, "D").ok_or("missing D port")?,
            stop_nets,
            expand_nets,
            env,
        )?;
        let ce = if desc.enable {
            eval_sig(
                nl,
                lib,
                port_sig(nl, cid, "CE").ok_or("missing CE port")?,
                stop_nets,
                expand_nets,
                env,
            )?
        } else {
            true
        };
        let rst = if let Some(p) = desc.reset.port() {
            eval_sig(
                nl,
                lib,
                port_sig(nl, cid, p).ok_or("missing reset port")?,
                stop_nets,
                expand_nets,
                env,
            )?
        } else {
            false
        };
        Ok(match desc.reset {
            DffReset::None => {
                if ce {
                    d
                } else {
                    q
                }
            }
            DffReset::SyncReset | DffReset::AsyncClear => {
                if rst {
                    false
                } else if ce {
                    d
                } else {
                    q
                }
            }
            DffReset::SyncSet | DffReset::AsyncPreset => {
                if rst {
                    true
                } else if ce {
                    d
                } else {
                    q
                }
            }
        })
    }

    for (&name, &b_cid) in &before_dffs {
        let Some(&a_cid) = after_dffs.get(name) else {
            return Err(DffCheckFailure::Mismatch(format!(
                "DFF `{name}` missing after factoring"
            )));
        };
        let b_kind = before.interner.resolve(before.cells[b_cid].kind);
        let a_kind = after.interner.resolve(after.cells[a_cid].kind);
        let b_desc = GenericDff::parse(b_kind).ok_or_else(|| {
            DffCheckFailure::Inconclusive(format!("DFF `{name}` has unknown kind `{b_kind}`"))
        })?;
        // The after-netlist only contains flip-flops whose kind parses (see
        // `after_dffs`), so this cannot fail; a kind change is checked below.
        let a_desc = GenericDff::parse(a_kind).ok_or_else(|| {
            DffCheckFailure::Mismatch(format!("DFF `{name}` became unknown kind `{a_kind}`"))
        })?;

        if b_desc.negedge != a_desc.negedge {
            return Err(DffCheckFailure::Mismatch(format!(
                "DFF `{name}` clock polarity changed"
            )));
        }
        if dff_init_is_one(b_desc) != dff_init_is_one(a_desc) {
            return Err(DffCheckFailure::Mismatch(format!(
                "DFF `{name}` power-up init state changed"
            )));
        }
        if is_async_reset(b_desc.reset) != is_async_reset(a_desc.reset)
            || (is_async_reset(b_desc.reset) && b_desc.reset != a_desc.reset)
        {
            return Err(DffCheckFailure::Mismatch(format!(
                "DFF `{name}` async reset kind changed"
            )));
        }
        fn net_name<'a>(nl: &'a Netlist, cid: CellId, p: &str) -> Option<&'a str> {
            port_net(nl, cid, p).map(|n| nl.nets[n].hier_name.as_str())
        }
        if net_name(before, b_cid, "CLK") != net_name(after, a_cid, "CLK")
            || net_name(before, b_cid, "Q") != net_name(after, a_cid, "Q")
        {
            return Err(DffCheckFailure::Mismatch(format!(
                "DFF `{name}` CLK or Q net changed"
            )));
        }
        // A control port the after-cell's kind requires but that is no longer
        // connected is a structural change, not a proof limit.
        let required = ["D"]
            .into_iter()
            .chain(a_desc.enable.then_some("CE"))
            .chain(a_desc.reset.port());
        for port in required {
            if port_sig(after, a_cid, port).is_none() {
                return Err(DffCheckFailure::Mismatch(format!(
                    "DFF `{name}` lost its `{port}` connection"
                )));
            }
        }
        if is_async_reset(b_desc.reset) {
            let rp = b_desc.reset.port().unwrap();
            if net_name(before, b_cid, rp) != net_name(after, a_cid, rp) {
                return Err(DffCheckFailure::Mismatch(format!(
                    "DFF `{name}` async reset net changed"
                )));
            }
        }

        // Fast skip if kind, CE, reset, and D net/LUT are completely unchanged.
        let same_kind = b_kind == a_kind;
        let same_ce =
            !b_desc.enable || net_name(before, b_cid, "CE") == net_name(after, a_cid, "CE");
        let same_rst = b_desc
            .reset
            .port()
            .is_none_or(|rp| net_name(before, b_cid, rp) == net_name(after, a_cid, rp));
        let same_d_net = net_name(before, b_cid, "D") == net_name(after, a_cid, "D");
        if same_kind && same_ce && same_rst && same_d_net {
            continue;
        }

        let mut b_expand: FxHashSet<NetId> = FxHashSet::default();
        if let Some(bd) = port_net(before, b_cid, "D") {
            b_expand.insert(bd);
        }
        let mut a_expand: FxHashSet<NetId> = FxHashSet::default();
        if let Some(ad) = port_net(after, a_cid, "D") {
            // Only expand `after`'s D net if it was the rewritten D-LUT (same name as `before`'s D).
            if port_net(before, b_cid, "D")
                .is_some_and(|bd| before.nets[bd].hier_name == after.nets[ad].hier_name)
            {
                a_expand.insert(ad);
            }
        }

        let mut support: Vec<&str> = Vec::new();
        let mut seen: FxHashSet<&str> = FxHashSet::default();
        for (nl, cid, desc, exp) in [
            (before, b_cid, b_desc, &b_expand),
            (after, a_cid, a_desc, &a_expand),
        ] {
            for port in [
                Some("Q"),
                Some("D"),
                desc.enable.then_some("CE"),
                desc.reset.port(),
            ]
            .into_iter()
            .flatten()
            {
                if let Some(sig) = port_sig(nl, cid, port) {
                    collect_support(
                        nl,
                        lib,
                        sig,
                        &before_net_names,
                        exp,
                        &mut support,
                        &mut seen,
                        0,
                    )
                    .map_err(DffCheckFailure::Inconclusive)?;
                }
            }
        }
        if support.len() > MAX_VERIFY_SUPPORT {
            return Err(DffCheckFailure::Inconclusive(format!(
                "DFF `{name}` support size {} exceeds exhaustive verification limit {MAX_VERIFY_SUPPORT}",
                support.len()
            )));
        }

        let mut env: BTreeMap<&str, bool> = BTreeMap::new();
        for mask in 0..(1usize << support.len()) {
            env.clear();
            for (bit, &sname) in support.iter().enumerate() {
                env.insert(sname, ((mask >> bit) & 1) != 0);
            }
            let b_next = eval_next_state(
                before,
                lib,
                b_cid,
                b_desc,
                &before_net_names,
                &b_expand,
                &env,
            )
            .map_err(DffCheckFailure::Inconclusive)?;
            let a_next = eval_next_state(
                after,
                lib,
                a_cid,
                a_desc,
                &before_net_names,
                &a_expand,
                &env,
            )
            .map_err(DffCheckFailure::Inconclusive)?;
            if b_next != a_next {
                return Err(DffCheckFailure::Mismatch(format!(
                    "DFF `{name}` next-state mismatch after factoring at assignment {mask:#x}: before={b_next}, after={a_next}"
                )));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TechLibrary;

    fn gowin_like_lib() -> TechLibrary {
        let mut lib = TechLibrary::generic();
        lib.supports_dff_control_factoring = true;
        lib.ff_d_direct_from_routing = true;
        lib.ff_d_pairable_drivers = vec![("ALU", "SUM")];
        lib
    }

    /// Evaluate combinational net value recursively for small test netlists.
    fn eval_net(nl: &Netlist, lib: &TechLibrary, net: NetId, env: &BTreeMap<NetId, bool>) -> bool {
        if let Some(&v) = env.get(&net) {
            return v;
        }
        let drv = nl.nets[net].driver.as_ref().expect("driven net");
        let (_, gate) = parse_lut(nl, &nl.cells[drv.cell], lib)
            .unwrap()
            .expect("LUT driver");
        let mut idx = 0usize;
        for (bit, sig) in gate.inputs.iter().enumerate() {
            let v = match *sig {
                Signal::Const(ConstBit::One) => true,
                Signal::Const(_) => false,
                Signal::Net(n) => eval_net(nl, lib, n, env),
            };
            if v {
                idx |= 1 << bit;
            }
        }
        ((gate.table >> idx) & 1) != 0
    }

    /// Evaluate Gowin next-state equation (`SR overrides CE`, async clear/preset).
    fn eval_dff_next_state(
        nl: &Netlist,
        lib: &TechLibrary,
        dff_name: &str,
        env: &BTreeMap<NetId, bool>,
    ) -> bool {
        let cell = nl.cells.iter().find(|c| c.hier_name == dff_name).unwrap();
        let desc = GenericDff::parse(nl.interner.resolve(cell.kind)).unwrap();
        let q = eval_net(nl, lib, port_net(nl, cell.id, "Q").unwrap(), env);
        let d = eval_net(nl, lib, port_net(nl, cell.id, "D").unwrap(), env);
        let ce = if desc.enable {
            eval_net(nl, lib, port_net(nl, cell.id, "CE").unwrap(), env)
        } else {
            true
        };
        let rst = desc
            .reset
            .port()
            .map(|p| eval_net(nl, lib, port_net(nl, cell.id, p).unwrap(), env))
            .unwrap_or(false);
        match desc.reset {
            DffReset::None => {
                if ce {
                    d
                } else {
                    q
                }
            }
            DffReset::SyncReset | DffReset::AsyncClear => {
                if rst {
                    false
                } else if ce {
                    d
                } else {
                    q
                }
            }
            DffReset::SyncSet | DffReset::AsyncPreset => {
                if rst {
                    true
                } else if ce {
                    d
                } else {
                    q
                }
            }
        }
    }

    #[test]
    fn verify_dff_factoring_classifies_mismatch_vs_proof_limit() {
        let lib = gowin_like_lib();
        let mut nl = Netlist::new("top");
        let clk = nl.add_net("clk");
        let d = nl.add_net("d");
        let q = nl.add_net("q");
        let f = nl.add_cell("f", "DFF");
        nl.connect(f, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f, "D", PortDir::Input, d).unwrap();
        nl.connect(f, "Q", PortDir::Output, q).unwrap();
        assert_eq!(
            verify_dff_factoring(&nl, &nl.clone(), &lib),
            EquivalenceResult::Verified
        );

        // A disconnected required port is a proven change.
        let mut no_d = nl.clone();
        no_d.cells[f]
            .ports
            .retain(|p| no_d.interner.resolve(p.port) != "D");
        assert!(matches!(
            verify_dff_factoring(&nl, &no_d, &lib),
            EquivalenceResult::Counterexample(_)
        ));

        // A removed flip-flop is a proven change, not an inconclusive check.
        let mut missing = nl.clone();
        missing.remove_cells(|c| c.id == f);
        assert!(matches!(
            verify_dff_factoring(&nl, &missing, &lib),
            EquivalenceResult::Counterexample(_)
        ));
    }

    #[test]
    fn factors_shared_sync_reset_out_of_dffe_word() {
        let lib = gowin_like_lib();
        let mut nl = Netlist::new("top");
        let clk = nl.add_net("clk");
        let ce = nl.add_net("ce");
        let clr_n = nl.add_net("clr_n");
        let mut xs = Vec::new();
        let mut qs = Vec::new();
        for i in 0..4 {
            let x = nl.add_net(format!("x{i}"));
            let d = nl.add_net(format!("d{i}"));
            let q = nl.add_net(format!("q{i}"));
            xs.push(x);
            qs.push(q);
            // D = clr_n & x (LUT2 INIT="1000")
            let l = nl.add_cell(format!("l{i}"), "LUT2");
            nl.cells[l].params.insert("INIT".into(), "1000".into());
            nl.connect(l, "I0", PortDir::Input, clr_n).unwrap();
            nl.connect(l, "I1", PortDir::Input, x).unwrap();
            nl.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl.add_cell(format!("f{i}"), "DFFE");
            nl.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(f, "CE", PortDir::Input, ce).unwrap();
            nl.connect(f, "D", PortDir::Input, d).unwrap();
            nl.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        let orig = nl.clone();
        let n = factor_dff_controls(&mut nl, &lib);
        assert_eq!(n, 4);
        // 4 per-bit LUT2s eliminated, replaced by 1 shared RESET LUT2!
        let lut_cnt = nl
            .cells
            .iter()
            .filter(|c| lib.is_lut_kind(nl.interner.resolve(c.kind)))
            .count();
        assert_eq!(lut_cnt, 1, "expected 4 per-bit LUTs -> 1 shared RESET LUT");
        let dffre_cnt = nl
            .cells
            .iter()
            .filter(|c| nl.interner.resolve(c.kind) == "DFFRE")
            .count();
        assert_eq!(dffre_cnt, 4);

        // Exhaustively check all 16 combinations of (ce, clr_n, x0, q0).
        for mask in 0..16u8 {
            let env = BTreeMap::from([
                (ce, (mask & 1) != 0),
                (clr_n, (mask & 2) != 0),
                (xs[0], (mask & 4) != 0),
                (qs[0], (mask & 8) != 0),
            ]);
            assert_eq!(
                eval_dff_next_state(&orig, &lib, "f0", &env),
                eval_dff_next_state(&nl, &lib, "f0", &env),
                "mismatch at mask={mask:#b}"
            );
        }
    }

    #[test]
    fn factors_shared_nested_ce_out_of_dffr_word() {
        let lib = gowin_like_lib();
        let mut nl = Netlist::new("top");
        let clk = nl.add_net("clk");
        let rst = nl.add_net("rst");
        let en = nl.add_net("en");
        let mut xs = Vec::new();
        let mut qs = Vec::new();
        for i in 0..4 {
            let x = nl.add_net(format!("x{i}"));
            let d = nl.add_net(format!("d{i}"));
            let q = nl.add_net(format!("q{i}"));
            xs.push(x);
            qs.push(q);
            // D = en ? x : q  (I0=en, I1=x, I2=q) -> 0b1101_1000
            let l = nl.add_cell(format!("l{i}"), "LUT3");
            nl.cells[l].params.insert("INIT".into(), "11011000".into());
            nl.connect(l, "I0", PortDir::Input, en).unwrap();
            nl.connect(l, "I1", PortDir::Input, x).unwrap();
            nl.connect(l, "I2", PortDir::Input, q).unwrap();
            nl.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl.add_cell(format!("f{i}"), "DFFR");
            nl.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(f, "RESET", PortDir::Input, rst).unwrap();
            nl.connect(f, "D", PortDir::Input, d).unwrap();
            nl.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        let orig = nl.clone();
        let n = factor_dff_controls(&mut nl, &lib);
        assert_eq!(n, 4);
        let lut_cnt = nl
            .cells
            .iter()
            .filter(|c| lib.is_lut_kind(nl.interner.resolve(c.kind)))
            .count();
        assert_eq!(lut_cnt, 0, "expected all 4 hold-mux LUT3s eliminated");
        let dffre_cnt = nl
            .cells
            .iter()
            .filter(|c| nl.interner.resolve(c.kind) == "DFFRE")
            .count();
        assert_eq!(dffre_cnt, 4);

        for mask in 0..16u8 {
            let env = BTreeMap::from([
                (rst, (mask & 1) != 0),
                (en, (mask & 2) != 0),
                (xs[0], (mask & 4) != 0),
                (qs[0], (mask & 8) != 0),
            ]);
            assert_eq!(
                eval_dff_next_state(&orig, &lib, "f0", &env),
                eval_dff_next_state(&nl, &lib, "f0", &env),
                "mismatch at mask={mask:#b}"
            );
        }
    }

    #[test]
    fn exhaustive_equivalence_for_inverted_hold_async_and_negedge() {
        let lib = gowin_like_lib();
        // Test active-low hold (`en=1` holds Q -> `D = en ? q : x`, INIT=0b1110_0010)
        // on negedge async-clear `DFFNC` with existing `CE` (`DFFNCE`).
        let mut nl = Netlist::new("top");
        let clk = nl.add_net("clk");
        let clr = nl.add_net("clr");
        let ce = nl.add_net("ce");
        let hold = nl.add_net("hold");
        let mut xs = Vec::new();
        let mut qs = Vec::new();
        for i in 0..4 {
            let x = nl.add_net(format!("x{i}"));
            let d = nl.add_net(format!("d{i}"));
            let q = nl.add_net(format!("q{i}"));
            xs.push(x);
            qs.push(q);
            // I0=hold, I1=x, I2=q: hold=0 -> x, hold=1 -> q
            // idx=(q<<2)|(x<<1)|hold: 000->0, 001->0, 010->1, 011->0, 100->0, 101->1, 110->1, 111->1 -> 0b1110_0100
            let l = nl.add_cell(format!("l{i}"), "LUT3");
            nl.cells[l].params.insert("INIT".into(), "11100100".into());
            nl.connect(l, "I0", PortDir::Input, hold).unwrap();
            nl.connect(l, "I1", PortDir::Input, x).unwrap();
            nl.connect(l, "I2", PortDir::Input, q).unwrap();
            nl.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl.add_cell(format!("f{i}"), "DFFNCE");
            nl.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(f, "CLEAR", PortDir::Input, clr).unwrap();
            nl.connect(f, "CE", PortDir::Input, ce).unwrap();
            nl.connect(f, "D", PortDir::Input, d).unwrap();
            nl.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        let orig = nl.clone();
        assert_eq!(factor_dff_controls(&mut nl, &lib), 4);
        for mask in 0..32u8 {
            let env = BTreeMap::from([
                (clr, (mask & 1) != 0),
                (ce, (mask & 2) != 0),
                (hold, (mask & 4) != 0),
                (xs[0], (mask & 8) != 0),
                (qs[0], (mask & 16) != 0),
            ]);
            assert_eq!(
                eval_dff_next_state(&orig, &lib, "f0", &env),
                eval_dff_next_state(&nl, &lib, "f0", &env),
                "mismatch at mask={mask:#b}"
            );
        }
    }

    #[test]
    fn guards_top_ports_constants_init_state_and_target_capability() {
        let gowin = gowin_like_lib();
        let generic = TechLibrary::generic();

        // 1. Generic library (e.g. iCE40) must be a no-op.
        let mut nl = Netlist::new("top");
        let clk = nl.add_net("clk");
        let rst = nl.add_net("rst");
        for i in 0..4 {
            let x = nl.add_net(format!("x{i}"));
            let d = nl.add_net(format!("d{i}"));
            let q = nl.add_net(format!("q{i}"));
            let l = nl.add_cell(format!("l{i}"), "LUT2");
            nl.cells[l].params.insert("INIT".into(), "0100".into()); // !rst & x
            nl.connect(l, "I0", PortDir::Input, rst).unwrap();
            nl.connect(l, "I1", PortDir::Input, x).unwrap();
            nl.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl.add_cell(format!("f{i}"), "DFF");
            nl.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(f, "D", PortDir::Input, d).unwrap();
            nl.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        assert_eq!(factor_dff_controls(&mut nl, &generic), 0);

        // 2. Top-level output sharing D-LUT net must prevent factoring.
        let mut nl_port = nl.clone();
        let d0 = port_net(&nl_port, CellId(1), "D").unwrap();
        nl_port.top_ports.push(siloom_ir::TopPort {
            name: "obs".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(d0)],
            range: Default::default(),
        });
        assert_eq!(factor_dff_controls(&mut nl_port, &gowin), 0);

        // 3. Constant-tied CE=0 must not be mistaken for absent CE.
        let mut nl_const = Netlist::new("const_ce");
        let clk = nl_const.add_net("clk");
        let rst = nl_const.add_net("rst");
        for i in 0..4 {
            let x = nl_const.add_net(format!("x{i}"));
            let d = nl_const.add_net(format!("d{i}"));
            let q = nl_const.add_net(format!("q{i}"));
            let l = nl_const.add_cell(format!("l{i}"), "LUT2");
            nl_const.cells[l]
                .params
                .insert("INIT".into(), "0100".into());
            nl_const.connect(l, "I0", PortDir::Input, rst).unwrap();
            nl_const.connect(l, "I1", PortDir::Input, x).unwrap();
            nl_const.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl_const.add_cell(format!("f{i}"), "DFFE");
            nl_const.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl_const
                .connect_signal(f, "CE", PortDir::Input, Signal::Const(ConstBit::Zero))
                .unwrap();
            nl_const.connect(f, "D", PortDir::Input, d).unwrap();
            nl_const.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        assert_eq!(factor_dff_controls(&mut nl_const, &gowin), 0);

        // 4. Plain DFF with sync SET (`set | x`) must NOT promote to DFFS (init 0 -> 1).
        let mut nl_set = Netlist::new("sync_set");
        let clk = nl_set.add_net("clk");
        let set = nl_set.add_net("set");
        for i in 0..4 {
            let x = nl_set.add_net(format!("x{i}"));
            let d = nl_set.add_net(format!("d{i}"));
            let q = nl_set.add_net(format!("q{i}"));
            let l = nl_set.add_cell(format!("l{i}"), "LUT2");
            nl_set.cells[l].params.insert("INIT".into(), "1110".into()); // set | x
            nl_set.connect(l, "I0", PortDir::Input, set).unwrap();
            nl_set.connect(l, "I1", PortDir::Input, x).unwrap();
            nl_set.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl_set.add_cell(format!("f{i}"), "DFF");
            nl_set.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl_set.connect(f, "D", PortDir::Input, d).unwrap();
            nl_set.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        assert_eq!(factor_dff_controls(&mut nl_set, &gowin), 0);

        // 5. Without `ff_d_direct_from_routing`, bypassing a D-LUT into a
        // non-pairable driver is skipped, while positive control (`ff_d_direct_from_routing = true`)
        // factors all 4, and pairable LUT / declared pairable drivers still factor when `false`.
        let mut gowin_no_sel = gowin.clone();
        gowin_no_sel.ff_d_direct_from_routing = false;
        let mut nl_no_sel = nl.clone();
        assert_eq!(factor_dff_controls(&mut nl_no_sel, &gowin_no_sel), 0);
        let mut nl_with_sel = nl.clone();
        assert_eq!(factor_dff_controls(&mut nl_with_sel, &gowin), 4);

        // Pairable `ALU.SUM` driver (enabled counter `cnt <= en ? sum : q`) must still
        // factor its shared CE even when `has_ff_d_from_sel = false`.
        let mut nl_alu = Netlist::new("alu_ce");
        let clk = nl_alu.add_net("clk");
        let en = nl_alu.add_net("en");
        let a = nl_alu.add_net("a");
        for i in 0..4 {
            let sum = nl_alu.add_net(format!("sum{i}"));
            let d = nl_alu.add_net(format!("d{i}"));
            let q = nl_alu.add_net(format!("q{i}"));
            let alu = nl_alu.add_cell(format!("alu{i}"), "ALU");
            nl_alu.connect(alu, "I0", PortDir::Input, a).unwrap();
            nl_alu.connect(alu, "SUM", PortDir::Output, sum).unwrap();
            let l = nl_alu.add_cell(format!("l{i}"), "LUT3");
            nl_alu.cells[l]
                .params
                .insert("INIT".into(), "11011000".into()); // en ? sum : q
            nl_alu.connect(l, "I0", PortDir::Input, en).unwrap();
            nl_alu.connect(l, "I1", PortDir::Input, sum).unwrap();
            nl_alu.connect(l, "I2", PortDir::Input, q).unwrap();
            nl_alu.connect(l, "F", PortDir::Output, d).unwrap();
            let f = nl_alu.add_cell(format!("f{i}"), "DFF");
            nl_alu.connect(f, "CLK", PortDir::Input, clk).unwrap();
            nl_alu.connect(f, "D", PortDir::Input, d).unwrap();
            nl_alu.connect(f, "Q", PortDir::Output, q).unwrap();
        }
        assert_eq!(factor_dff_controls(&mut nl_alu, &gowin_no_sel), 4);
    }
}
