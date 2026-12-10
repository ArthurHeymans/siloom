//! Sequential flip-flop optimizations on generic `DFF*` cells:
//!
//! 1. **D-input don't-care simplification**: When a flip-flop has an active-high
//!    `CE` or synchronous `RESET`/`SET` pin, its `D` input is only sampled when
//!    `CE == 1` and `RESET/SET == 0`. Single-fanout LUTs driving `D` that also
//!    depend on `CE` or `RESET`/`SET` are cofactored under those conditions.
//! 2. **Constant flip-flop removal**: Removes non-`keep` flip-flops whose `D`
//!    input is a constant matching their `INIT` and reset/set value.
//! 3. **Duplicate flip-flop merging**: Merges structurally identical flip-flops
//!    (same kind, `INIT`, `CLK`, `CE`, `RESET`/`SET`, and `D`) up to a fanout
//!    cap so deliberate fanout replication is preserved.

use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};

use crate::cone::{INPUTS, parse_lut};
use crate::generic::GenericDff;
use crate::mapper::is_keep_attr;
use crate::{TechLibrary, truth_mask};

const MAX_MERGED_FANOUT: usize = 32;

fn top_port_nets(nl: &Netlist) -> FxHashSet<NetId> {
    let mut set = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(nid) = *sig {
                set.insert(nid);
            }
        }
    }
    set
}

fn cell_port_signal(nl: &Netlist, cid: CellId, port: &str) -> Option<Signal> {
    nl.cells[cid]
        .ports
        .iter()
        .find(|p| nl.interner.resolve(p.port) == port)
        .map(|p| p.signal)
}

fn cell_port_net(nl: &Netlist, cid: CellId, port: &str) -> Option<NetId> {
    match cell_port_signal(nl, cid, port)? {
        Signal::Net(n) => Some(n),
        _ => None,
    }
}

fn matches_protected_name(hier_name: &str, protected: &[String]) -> bool {
    protected.iter().any(|inst| {
        let dot_inst = inst.replace('/', ".");
        hier_name == inst
            || hier_name == dot_inst
            || hier_name.ends_with(&format!("/{inst}"))
            || hier_name.ends_with(&format!(".{dot_inst}"))
    })
}

fn is_protected_dff(nl: &Netlist, cid: CellId, protected: &[String]) -> bool {
    let cell = &nl.cells[cid];
    is_keep_attr(cell)
        || cell.attrs.contains_key("LOC")
        || cell.attrs.contains_key("BEL")
        || cell.attrs.contains_key("NEXTPNR_BEL")
        || cell.attrs.contains_key("LATCH")
        || cell.params.contains_key("LATCH")
        || matches_protected_name(&cell.hier_name, protected)
}

/// Whether `net` has any live `PortDir::Inout` user (bidirectional terminals
/// must not be rewired as ordinary inputs).
fn has_inout_user(nl: &Netlist, dead: &FxHashSet<CellId>, net: NetId) -> bool {
    nl.nets[net].users.iter().any(|u| {
        !dead.contains(&u.cell)
            && nl.cells[u.cell].ports.iter().any(|p| {
                p.port == u.port && p.dir == PortDir::Inout && p.signal == Signal::Net(net)
            })
    })
}

/// Parse a flip-flop's hardware power-up value if unambiguous for `lib`.
///
/// On Gowin (`lib.supports_dff_control_factoring`), power-up state is derived
/// from the primitive kind (`DFFS`/`DFFSE`/`DFFP`/`DFFPE` power up at `1`,
/// others at `0`); an explicit `INIT` param that contradicts the primitive's
/// power-up value is rejected as ambiguous. On other targets (e.g. iCE40),
/// all flops power up at `0` regardless of `SET`/`PRESET` kind.
fn dff_init_value(nl: &Netlist, cid: CellId, dff: GenericDff, lib: &TechLibrary) -> Option<bool> {
    let hw_default = if lib.supports_dff_control_factoring {
        dff.reset.value().unwrap_or(false)
    } else {
        false
    };
    match nl.cells[cid].params.get("INIT").map(String::as_str) {
        Some("0" | "1'b0") => {
            if lib.supports_dff_control_factoring && hw_default {
                None
            } else {
                Some(false)
            }
        }
        Some("1" | "1'b1") => {
            if lib.supports_dff_control_factoring && hw_default {
                Some(true)
            } else {
                None
            }
        }
        Some(_) => None,
        None => Some(hw_default),
    }
}

/// Evaluate constant value of a signal (constant bit, an input-less
/// [`TechLibrary::comb_cells`] driver such as `GND`/`VCC`, or a constant LUT).
/// A comb cell counts only as the equivalence oracle models it: no params,
/// driven from its spec output pin.
fn signal_const_value(nl: &Netlist, lib: &TechLibrary, sig: Signal) -> Option<bool> {
    match sig {
        Signal::Const(ConstBit::Zero) => Some(false),
        Signal::Const(ConstBit::One) => Some(true),
        Signal::Const(_) => None,
        Signal::Net(nid) => {
            let drv = nl.nets[nid].driver.as_ref()?;
            let cell = &nl.cells[drv.cell];
            if let Some(spec) = lib.match_comb_cell(nl.interner.resolve(cell.kind))
                && spec.inputs.is_empty()
                && cell.params.is_empty()
                && nl.interner.resolve(drv.port) == spec.output
            {
                return Some(spec.table & 1 != 0);
            }
            if let Ok(Some((_, gate))) = parse_lut(nl, cell, lib) {
                let mask = truth_mask(gate.inputs.len());
                let tt = gate.table & mask;
                if tt == 0 {
                    return Some(false);
                }
                if tt == mask {
                    return Some(true);
                }
            }
            None
        }
    }
}

/// Cofactor an `arity`-variable truth table with variable `var` fixed to `val`.
fn cofactor_tt(tt: u16, arity: usize, var: usize, val: bool) -> u16 {
    let new_arity = arity - 1;
    let mut out = 0u16;
    for new_row in 0..(1usize << new_arity) {
        let low = new_row & ((1 << var) - 1);
        let high = new_row >> var;
        let old_row = low | (usize::from(val) << var) | (high << (var + 1));
        if ((tt >> old_row) & 1) != 0 {
            out |= 1 << new_row;
        }
    }
    out
}

const MAX_SEQ_DC_LEAVES: usize = 10;
type Tt10 = [u64; 16];

const VAR_TT_6_DC: [u64; 6] = [
    0xAAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000,
];

fn seq_var_tt10(v: usize) -> Tt10 {
    let mut t = [0u64; 16];
    match v {
        0..=5 => t.fill(VAR_TT_6_DC[v]),
        6..=9 => {
            let bit = 1usize << (v - 6);
            for (i, slot) in t.iter_mut().enumerate() {
                if (i & bit) != 0 {
                    *slot = u64::MAX;
                }
            }
        }
        _ => unreachable!(),
    }
    t
}

fn seq_eval_lut10(table: u16, arity: usize, in_tts: &[Tt10]) -> Tt10 {
    let mut out = [0u64; 16];
    for row in 0..(1usize << arity) {
        if ((table >> row) & 1) == 0 {
            continue;
        }
        let mut prod = [u64::MAX; 16];
        for (bit, tt) in in_tts.iter().take(arity).enumerate() {
            let pos = ((row >> bit) & 1) != 0;
            for w in 0..16 {
                prod[w] &= if pos { tt[w] } else { !tt[w] };
            }
        }
        for w in 0..16 {
            out[w] |= prod[w];
        }
    }
    out
}

fn seq_fit_under_care(f_tt: &Tt10, care: &Tt10, cand_tts: &[Tt10]) -> Option<u16> {
    let k = cand_tts.len();
    let mut table = 0u16;
    for row in 0..(1usize << k) {
        let mut mask = *care;
        for (bit, tt) in cand_tts.iter().enumerate() {
            let pos = ((row >> bit) & 1) != 0;
            for w in 0..16 {
                mask[w] &= if pos { tt[w] } else { !tt[w] };
            }
        }
        let mut has_one = false;
        let mut has_zero = false;
        for w in 0..16 {
            if (mask[w] & f_tt[w]) != 0 {
                has_one = true;
            }
            if (mask[w] & !f_tt[w]) != 0 {
                has_zero = true;
            }
        }
        if has_one && has_zero {
            return None;
        }
        if has_one {
            table |= 1u16 << row;
        }
    }
    Some(table)
}

/// Windowed `<= 10`-leaf care-set (`CE = 1 ∧ sync_RESET = 0`) pin-removal for a
/// single-fanout D-LUT whose `CE`/`RESET` cone shares upstream support with `D`.
fn try_windowed_seq_dc(
    nl: &Netlist,
    lib: &TechLibrary,
    d_cell: CellId,
    d_inputs: &[Signal],
    d_tt: u16,
    ce_net: Option<NetId>,
    rst_net: Option<NetId>,
) -> Option<(Vec<Signal>, u16)> {
    if d_inputs.is_empty() {
        return None;
    }
    let mut w_leaves: Vec<Signal> = Vec::with_capacity(MAX_SEQ_DC_LEAVES);
    for &s in d_inputs {
        if matches!(s, Signal::Const(ConstBit::Zero | ConstBit::One)) {
            continue;
        }
        if matches!(s, Signal::Const(_)) {
            return None;
        }
        if !w_leaves.contains(&s) {
            if w_leaves.len() >= MAX_SEQ_DC_LEAVES {
                return None;
            }
            w_leaves.push(s);
        }
    }
    for ctrl in [ce_net, rst_net].into_iter().flatten() {
        let cs = Signal::Net(ctrl);
        if !w_leaves.contains(&cs) {
            if w_leaves.len() >= MAX_SEQ_DC_LEAVES {
                return None;
            }
            w_leaves.push(cs);
        }
    }

    // Expand `ce_net` / `rst_net` and up to 6 shared TFI LUTs within the 10-leaf cap.
    let mut expanded_luts: Vec<(NetId, crate::cone::Gate)> = Vec::new();
    let mut expanded_set: FxHashSet<NetId> = FxHashSet::default();
    let priority_nets: [Option<NetId>; 2] = [ce_net, rst_net];
    for step in 0..8 {
        let mut best: Option<(usize, NetId, crate::cone::Gate, isize)> = None;
        for (pos, &sig) in w_leaves.iter().enumerate() {
            let Signal::Net(nid) = sig else { continue };
            if expanded_set.contains(&nid) {
                continue;
            }
            // First 2 steps prioritize expanding `ce_net` and `rst_net` directly.
            if step < 2 && !priority_nets.contains(&Some(nid)) {
                continue;
            }
            let Some(drv) = nl.nets[nid].driver.as_ref() else {
                continue;
            };
            if drv.cell == d_cell {
                continue;
            }
            let Ok(Some((_, g))) = parse_lut(nl, &nl.cells[drv.cell], lib) else {
                continue;
            };
            let mut added = 0usize;
            let mut valid = true;
            for &inp in &g.inputs {
                if matches!(inp, Signal::Const(ConstBit::Zero | ConstBit::One)) {
                    continue;
                }
                if matches!(inp, Signal::Const(_)) {
                    valid = false;
                    break;
                }
                if !w_leaves.contains(&inp) {
                    added += 1;
                }
            }
            if !valid {
                continue;
            }
            if w_leaves.len() - 1 + added <= MAX_SEQ_DC_LEAVES {
                let cost = added as isize - 1;
                if best.as_ref().is_none_or(|b| cost < b.3) {
                    best = Some((pos, nid, g, cost));
                }
            }
        }
        let Some((pos, nid, g, _)) = best else {
            if step < 2 {
                continue;
            }
            break;
        };
        w_leaves.swap_remove(pos);
        expanded_set.insert(nid);
        for &inp in &g.inputs {
            if !matches!(inp, Signal::Const(_)) && !w_leaves.contains(&inp) {
                w_leaves.push(inp);
            }
        }
        expanded_luts.push((nid, g));
    }

    if expanded_luts.is_empty() {
        return None;
    }

    let mut sig_tts: FxHashMap<Signal, Tt10> = FxHashMap::default();
    sig_tts.insert(Signal::Const(ConstBit::Zero), [0u64; 16]);
    sig_tts.insert(Signal::Const(ConstBit::One), [u64::MAX; 16]);
    for (vi, &leaf) in w_leaves.iter().enumerate() {
        sig_tts.insert(leaf, seq_var_tt10(vi));
    }
    for (nid, g) in expanded_luts.iter().rev() {
        let in_tts: Vec<Tt10> = g
            .inputs
            .iter()
            .map(|s| sig_tts.get(s).copied().unwrap_or([0u64; 16]))
            .collect();
        let tt = seq_eval_lut10(g.table, g.inputs.len(), &in_tts);
        sig_tts.insert(Signal::Net(*nid), tt);
    }

    let mut care = [u64::MAX; 16];
    if let Some(ce) = ce_net {
        let ce_tt = sig_tts.get(&Signal::Net(ce)).copied()?;
        for w in 0..16 {
            care[w] &= ce_tt[w];
        }
    }
    if let Some(rst) = rst_net {
        let rst_tt = sig_tts.get(&Signal::Net(rst)).copied()?;
        for w in 0..16 {
            care[w] &= !rst_tt[w];
        }
    }

    let d_in_tts: Vec<Tt10> = d_inputs
        .iter()
        .map(|s| sig_tts.get(s).copied())
        .collect::<Option<Vec<_>>>()?;
    let d_tt10 = seq_eval_lut10(d_tt, d_inputs.len(), &d_in_tts);

    let mut cur_in: Vec<Signal> = d_inputs.to_vec();
    let mut cur_tts: Vec<Tt10> = d_in_tts;
    let mut cur_table = d_tt;
    let mut dropped = false;
    loop {
        let mut found_drop = false;
        for drop_idx in 0..cur_in.len() {
            let sub_tts: Vec<Tt10> = cur_tts
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != drop_idx)
                .map(|(_, &t)| t)
                .collect();
            if let Some(new_tt) = seq_fit_under_care(&d_tt10, &care, &sub_tts) {
                cur_in.remove(drop_idx);
                cur_tts.remove(drop_idx);
                cur_table = new_tt;
                dropped = true;
                found_drop = true;
                break;
            }
        }
        if !found_drop || cur_in.is_empty() {
            break;
        }
    }
    dropped.then_some((cur_in, cur_table))
}

/// Simplify single-fanout `D`-input LUTs using active-high `CE` and synchronous
/// `RESET`/`SET` don't-cares (`CE == 1`, `RESET/SET == 0`).
pub fn simplify_dff_d_dont_cares(nl: &mut Netlist, lib: &TechLibrary) -> usize {
    if !lib.supports_dff_control_factoring {
        return 0;
    }
    let top_nets = top_port_nets(nl);
    let mut simplified = 0usize;

    let cell_count = nl.cells.len();
    for ci in 0..cell_count {
        let cid = CellId(ci as u32);
        let Some(dff) = GenericDff::parse(nl.interner.resolve(nl.cells[cid].kind)) else {
            continue;
        };
        if is_protected_dff(nl, cid, &[]) {
            continue;
        }
        let ce_net = dff.enable_port().and_then(|p| cell_port_net(nl, cid, p));
        let rst_net = if !dff.reset.is_async() {
            dff.reset.port().and_then(|p| cell_port_net(nl, cid, p))
        } else {
            None
        };
        if ce_net.is_none() && rst_net.is_none() {
            continue;
        }
        let Some(d_net) = cell_port_net(nl, cid, "D") else {
            continue;
        };
        if top_nets.contains(&d_net) || nl.nets[d_net].users.len() != 1 {
            continue;
        }
        let Some(drv_cell) = nl.nets[d_net].driver.as_ref().map(|d| d.cell) else {
            continue;
        };
        if is_keep_attr(&nl.cells[drv_cell]) {
            continue;
        }
        let Ok(Some((spec_idx, gate))) = parse_lut(nl, &nl.cells[drv_cell], lib) else {
            continue;
        };

        let mut cur_inputs: Vec<Signal> = gate.inputs.clone();
        let mut cur_tt = gate.table;
        let mut changed = false;

        // Cofactor out `CE = 1` and synchronous `RESET/SET = 0`.
        let mut i = 0;
        while i < cur_inputs.len() {
            let fix_val = match cur_inputs[i] {
                Signal::Net(n) if Some(n) == ce_net => Some(true),
                Signal::Net(n) if Some(n) == rst_net => Some(false),
                _ => None,
            };
            if let Some(val) = fix_val {
                cur_tt = cofactor_tt(cur_tt, cur_inputs.len(), i, val);
                cur_inputs.remove(i);
                changed = true;
            } else {
                i += 1;
            }
        }
        // Also run windowed `<= 10`-leaf `CE=1 ∧ RESET=0` care-set pin removal
        // to catch shared-support CE/RESET cones (e.g. reset register arrays).
        if !cur_inputs.is_empty()
            && let Some((win_in, win_tt)) =
                try_windowed_seq_dc(nl, lib, drv_cell, &cur_inputs, cur_tt, ce_net, rst_net)
        {
            cur_inputs = win_in;
            cur_tt = win_tt;
            changed = true;
        }
        if !changed {
            continue;
        }

        // Remove any variables that became don't-cares after cofactoring.
        let mut j = 0;
        while j < cur_inputs.len() {
            let c0 = cofactor_tt(cur_tt, cur_inputs.len(), j, false);
            let c1 = cofactor_tt(cur_tt, cur_inputs.len(), j, true);
            if c0 == c1 {
                cur_tt = c0;
                cur_inputs.remove(j);
            } else {
                j += 1;
            }
        }

        let family = lib.luts[spec_idx].family;
        let target_arity = cur_inputs.len().max(1);
        let Some(new_spec) = lib
            .luts
            .iter()
            .filter(|s| s.family == family && s.arity >= target_arity)
            .min_by_key(|s| s.arity)
        else {
            continue;
        };

        // Expand truth table if `new_spec.arity > cur_inputs.len()`.
        let mut expanded_tt = cur_tt & truth_mask(cur_inputs.len());
        let mut k = cur_inputs.len();
        while k < new_spec.arity {
            expanded_tt |= expanded_tt << (1 << k);
            k += 1;
        }
        let width = 1usize << new_spec.arity;

        // Detach old input nets from `drv_cell`.
        let old_inputs: Vec<NetId> = nl.cells[drv_cell]
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .filter_map(|p| match p.signal {
                Signal::Net(n) => Some(n),
                _ => None,
            })
            .collect();
        for old_n in old_inputs {
            nl.nets[old_n].users.retain(|u| u.cell != drv_cell);
        }

        let out_port_sym = nl.interner.intern(new_spec.output_port);
        let new_kind_sym = nl.interner.intern(new_spec.kind);
        nl.cells[drv_cell].kind = new_kind_sym;
        nl.cells[drv_cell].params.insert(
            new_spec.init_param.into(),
            format!("{expanded_tt:0width$b}"),
        );
        nl.cells[drv_cell].ports.clear();
        for (idx, &sig) in cur_inputs.iter().enumerate() {
            let psym = nl.interner.intern(INPUTS[idx]);
            nl.cells[drv_cell].ports.push(siloom_ir::PortConn {
                port: psym,
                dir: PortDir::Input,
                signal: sig,
            });
            if let Signal::Net(nid) = sig {
                nl.nets[nid].users.push(siloom_ir::PinRef {
                    cell: drv_cell,
                    port: psym,
                });
            }
        }
        for &pin in INPUTS.iter().take(new_spec.arity).skip(cur_inputs.len()) {
            let psym = nl.interner.intern(pin);
            nl.cells[drv_cell].ports.push(siloom_ir::PortConn {
                port: psym,
                dir: PortDir::Input,
                signal: Signal::Const(ConstBit::Zero),
            });
        }
        nl.cells[drv_cell].ports.push(siloom_ir::PortConn {
            port: out_port_sym,
            dir: PortDir::Output,
            signal: Signal::Net(d_net),
        });
        simplified += 1;
    }

    simplified
}

/// Remove constant-driven flip-flops and merge structurally identical flip-flops,
/// leaving alone any cell whose `hier_name` matches an entry in
/// `protected_instances` (e.g. Gowin `INS_LOC` constraints).
/// Returns `(const_removed, dups_merged)`.
pub fn optimize_dffs_with_protected(
    nl: &mut Netlist,
    lib: &TechLibrary,
    protected_instances: &[String],
) -> (usize, usize) {
    let top_nets = top_port_nets(nl);
    let mut dead: FxHashSet<CellId> = FxHashSet::default();
    let mut const_removed = 0usize;
    let mut dups_merged = 0usize;

    // Fixed-point loop (removing/merging upstream FFs can make downstream FFs constant/duplicate).
    for _round in 0..8 {
        let mut round_changed = false;

        // 1. Constant FF removal.
        let cell_count = nl.cells.len();
        for ci in 0..cell_count {
            let cid = CellId(ci as u32);
            if dead.contains(&cid) || is_protected_dff(nl, cid, protected_instances) {
                continue;
            }
            let Some(dff) = GenericDff::parse(nl.interner.resolve(nl.cells[cid].kind)) else {
                continue;
            };
            let Some(q_net) = cell_port_net(nl, cid, "Q") else {
                continue;
            };
            if top_nets.contains(&q_net) || has_inout_user(nl, &dead, q_net) {
                continue;
            }
            let Some(d_sig) = cell_port_signal(nl, cid, "D") else {
                continue;
            };
            let Some(const_d) = signal_const_value(nl, lib, d_sig) else {
                continue;
            };
            let Some(init_v) = dff_init_value(nl, cid, dff, lib) else {
                continue;
            };
            if init_v != const_d {
                continue;
            }
            if dff.reset.value().is_some_and(|rv| rv != const_d) {
                continue;
            }
            // Only replace `Q` with `Signal::Const` when every sink is a LUT or DFF
            // (not an opaque box/IO/clock pin that requires a `Signal::Net`).
            let all_safe_sinks = nl.nets[q_net].users.iter().all(|u| {
                if dead.contains(&u.cell) {
                    return true;
                }
                let uk = nl.interner.resolve(nl.cells[u.cell].kind);
                let up = nl.interner.resolve(u.port);
                (lib.is_lut_kind(uk) || GenericDff::parse(uk).is_some()) && up != "CLK"
            });
            if !all_safe_sinks {
                continue;
            }

            let const_sig = Signal::Const(if const_d {
                ConstBit::One
            } else {
                ConstBit::Zero
            });
            let users = std::mem::take(&mut nl.nets[q_net].users);
            for u in users {
                if dead.contains(&u.cell) {
                    continue;
                }
                for p in &mut nl.cells[u.cell].ports {
                    if p.dir == PortDir::Input && p.port == u.port && p.signal == Signal::Net(q_net)
                    {
                        p.signal = const_sig;
                    }
                }
            }
            nl.nets[q_net].driver = None;
            for p in &nl.cells[cid].ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_n) = p.signal
                {
                    nl.nets[in_n].users.retain(|u| u.cell != cid);
                }
            }
            dead.insert(cid);
            const_removed += 1;
            round_changed = true;
        }

        // 2. Structural duplicate FF merging.
        type DffKey = (
            GenericDff,
            bool,
            Option<Signal>,
            Option<Signal>,
            Option<Signal>,
            Option<Signal>,
        );
        let mut by_key: FxHashMap<DffKey, usize> = FxHashMap::default();
        let mut groups: Vec<Vec<(CellId, NetId)>> = Vec::new();
        for ci in 0..cell_count {
            let cid = CellId(ci as u32);
            if dead.contains(&cid) || is_protected_dff(nl, cid, protected_instances) {
                continue;
            }
            let Some(dff) = GenericDff::parse(nl.interner.resolve(nl.cells[cid].kind)) else {
                continue;
            };
            let Some(q_net) = cell_port_net(nl, cid, "Q") else {
                continue;
            };
            let clk = cell_port_signal(nl, cid, "CLK");
            let d = cell_port_signal(nl, cid, "D");
            if clk.is_none() || d.is_none() {
                continue;
            }
            let ce = dff.enable_port().and_then(|p| cell_port_signal(nl, cid, p));
            let rst = dff.reset.port().and_then(|p| cell_port_signal(nl, cid, p));
            let Some(init) = dff_init_value(nl, cid, dff, lib) else {
                continue;
            };
            let key = (dff, init, clk, ce, rst, d);
            let g_idx = *by_key.entry(key).or_insert_with(|| {
                let idx = groups.len();
                groups.push(Vec::new());
                idx
            });
            groups[g_idx].push((cid, q_net));
        }

        for group in groups {
            if group.len() < 2 {
                continue;
            }
            // Prefer keeping a top-port-driving FF as the representative if one exists.
            let rep_pos = group
                .iter()
                .position(|&(_, q)| top_nets.contains(&q))
                .unwrap_or(0);
            let (_, rep_q) = group[rep_pos];
            let mut rep_fanout = nl.nets[rep_q].users.len();

            for (idx, &(dup_id, dup_q)) in group.iter().enumerate() {
                if idx == rep_pos || top_nets.contains(&dup_q) || has_inout_user(nl, &dead, dup_q) {
                    continue;
                }
                let dup_fanout = nl.nets[dup_q].users.len();
                if rep_fanout + dup_fanout > MAX_MERGED_FANOUT {
                    continue;
                }
                let users = std::mem::take(&mut nl.nets[dup_q].users);
                for u in users {
                    if dead.contains(&u.cell) {
                        continue;
                    }
                    for p in &mut nl.cells[u.cell].ports {
                        if p.dir == PortDir::Input
                            && p.port == u.port
                            && p.signal == Signal::Net(dup_q)
                        {
                            p.signal = Signal::Net(rep_q);
                        }
                    }
                    nl.nets[rep_q].users.push(u);
                }
                rep_fanout += dup_fanout;
                nl.nets[dup_q].driver = None;
                for p in &nl.cells[dup_id].ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_n) = p.signal
                    {
                        nl.nets[in_n].users.retain(|u| u.cell != dup_id);
                    }
                }
                dead.insert(dup_id);
                dups_merged += 1;
                round_changed = true;
            }
        }

        if !round_changed {
            break;
        }
    }

    if !dead.is_empty() {
        nl.remove_cells(|c| dead.contains(&c.id));
    }

    (const_removed, dups_merged)
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_ir::TopPort;

    #[test]
    fn simplifies_d_lut_using_ce_and_sync_reset_dont_cares() {
        let mut nl = Netlist::new("dc");
        let clk = nl.add_net("clk");
        let ce = nl.add_net("ce");
        let rst = nl.add_net("rst");
        let a = nl.add_net("a");
        let d = nl.add_net("d");
        let q = nl.add_net("q");
        nl.top_ports.push(TopPort {
            name: "q".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(q)],
        });
        // D = a & ce & !rst  -> under CE=1, RST=0 simplifies to `a`!
        let lut = nl.add_cell("d_lut", "LUT3");
        nl.cells[lut]
            .params
            .insert("INIT".into(), "00001000".into()); // I0 & I1 & !I2
        nl.connect(lut, "I0", PortDir::Input, a).unwrap();
        nl.connect(lut, "I1", PortDir::Input, ce).unwrap();
        nl.connect(lut, "I2", PortDir::Input, rst).unwrap();
        nl.connect(lut, "F", PortDir::Output, d).unwrap();

        let ff = nl.add_cell("ff", "DFFRE");
        nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff, "CE", PortDir::Input, ce).unwrap();
        nl.connect(ff, "RESET", PortDir::Input, rst).unwrap();
        nl.connect(ff, "D", PortDir::Input, d).unwrap();
        nl.connect(ff, "Q", PortDir::Output, q).unwrap();

        let mut lib = TechLibrary::generic();
        lib.supports_dff_control_factoring = true;
        let n = simplify_dff_d_dont_cares(&mut nl, &lib);
        assert_eq!(n, 1);
        assert_eq!(nl.interner.resolve(nl.cells[lut].kind), "LUT1");
        assert_eq!(nl.cells[lut].params["INIT"], "10");
    }

    #[test]
    fn merges_duplicate_dffs_and_removes_const_dffs() {
        let mut nl = Netlist::new("dedup");
        let clk = nl.add_net("clk");
        let d = nl.add_net("d");
        let q1 = nl.add_net("q1");
        let q2 = nl.add_net("q2");
        let qc = nl.add_net("qc");
        let out = nl.add_net("out");
        nl.top_ports.push(TopPort {
            name: "out".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(out)],
        });

        for (name, q) in [("ff1", q1), ("ff2", q2)] {
            let ff = nl.add_cell(name, "DFF");
            nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(ff, "D", PortDir::Input, d).unwrap();
            nl.connect(ff, "Q", PortDir::Output, q).unwrap();
        }
        let ffc = nl.add_cell("ffc", "DFFR");
        nl.connect(ffc, "CLK", PortDir::Input, clk).unwrap();
        nl.cells[ffc].ports.push(siloom_ir::PortConn {
            port: nl.interner.intern("D"),
            dir: PortDir::Input,
            signal: Signal::Const(ConstBit::Zero),
        });
        nl.connect(ffc, "Q", PortDir::Output, qc).unwrap();

        let sink = nl.add_cell("sink", "LUT3");
        nl.cells[sink]
            .params
            .insert("INIT".into(), "11111110".into());
        nl.connect(sink, "I0", PortDir::Input, q1).unwrap();
        nl.connect(sink, "I1", PortDir::Input, q2).unwrap();
        nl.connect(sink, "I2", PortDir::Input, qc).unwrap();
        nl.connect(sink, "F", PortDir::Output, out).unwrap();

        let lib = TechLibrary::generic();
        let (const_rem, dups) = optimize_dffs_with_protected(&mut nl, &lib, &[]);
        assert_eq!(const_rem, 1);
        assert_eq!(dups, 1);
        // Only 1 DFF + 1 LUT3 should remain.
        assert_eq!(nl.cells.len(), 2);
    }

    #[test]
    fn skips_latch_contradictory_init_ice40_dffs_inout_and_protected_names() {
        let mut nl = Netlist::new("guards");
        let clk = nl.add_net("clk");
        let d = nl.add_net("d");
        let q_ff = nl.add_net("q_ff");
        let q_latch = nl.add_net("q_latch");
        let q_dffs = nl.add_net("q_dffs");
        let q_bad_init = nl.add_net("q_bad_init");
        let q_prot = nl.add_net("q_prot");
        let q_io = nl.add_net("q_io");
        let out = nl.add_net("out");
        nl.top_ports.push(TopPort {
            name: "out".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(out)],
        });

        // Edge-triggered FF vs LATCH-attributed FF must NOT merge.
        let ff = nl.add_cell("u_ff", "DFF");
        nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff, "D", PortDir::Input, d).unwrap();
        nl.connect(ff, "Q", PortDir::Output, q_ff).unwrap();

        let latch = nl.add_cell("u_latch", "DFF");
        nl.cells[latch].attrs.insert("LATCH".into(), "1".into());
        nl.connect(latch, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(latch, "D", PortDir::Input, d).unwrap();
        nl.connect(latch, "Q", PortDir::Output, q_latch).unwrap();

        // Protected by INS_LOC name (would otherwise merge with u_ff).
        let prot = nl.add_cell("top.sub.u_prot", "DFF");
        nl.connect(prot, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(prot, "D", PortDir::Input, d).unwrap();
        nl.connect(prot, "Q", PortDir::Output, q_prot).unwrap();

        // DFFS with D=1: must NOT be removed when target powers up at 0 (iCE40-like).
        let dffs = nl.add_cell("u_dffs", "DFFS");
        nl.connect(dffs, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(dffs, "D", PortDir::Input, Signal::Const(ConstBit::One))
            .unwrap();
        nl.connect(dffs, "Q", PortDir::Output, q_dffs).unwrap();

        // Contradictory INIT=1 on DFF with D=1 must NOT be folded.
        let bad = nl.add_cell("u_bad_init", "DFF");
        nl.cells[bad].params.insert("INIT".into(), "1".into());
        nl.connect(bad, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(bad, "D", PortDir::Input, Signal::Const(ConstBit::One))
            .unwrap();
        nl.connect(bad, "Q", PortDir::Output, q_bad_init).unwrap();

        // Duplicate FF driving an Inout port must NOT be merged.
        let io_ff = nl.add_cell("u_io_ff", "DFF");
        nl.connect(io_ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(io_ff, "D", PortDir::Input, d).unwrap();
        nl.connect(io_ff, "Q", PortDir::Output, q_io).unwrap();
        let pad = nl.add_cell("u_pad", "IOBUF");
        nl.connect(pad, "IO", PortDir::Inout, q_io).unwrap();

        let sink = nl.add_cell("sink", "LUT4");
        nl.cells[sink]
            .params
            .insert("INIT".into(), "1111111111111110".into());
        nl.connect(sink, "I0", PortDir::Input, q_ff).unwrap();
        nl.connect(sink, "I1", PortDir::Input, q_latch).unwrap();
        nl.connect(sink, "I2", PortDir::Input, q_dffs).unwrap();
        nl.connect(sink, "I3", PortDir::Input, q_bad_init).unwrap();
        nl.connect(sink, "F", PortDir::Output, out).unwrap();

        let mut lib = TechLibrary::generic();
        lib.supports_dff_control_factoring = false;
        let (const_rem, dups) =
            optimize_dffs_with_protected(&mut nl, &lib, &["sub/u_prot".to_string()]);
        assert_eq!(const_rem, 0);
        assert_eq!(dups, 0);

        // On Gowin (supports_dff_control_factoring = true), u_dffs powers up at 1
        // so it folds to constant 1, while u_bad_init, u_latch, u_prot, u_io_ff stay.
        lib.supports_dff_control_factoring = true;
        let (const_rem2, dups2) =
            optimize_dffs_with_protected(&mut nl, &lib, &["sub/u_prot".to_string()]);
        assert_eq!(const_rem2, 1);
        assert_eq!(dups2, 0);
    }
}
