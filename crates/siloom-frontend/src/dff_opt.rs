//! Word-level flip-flop control extraction (`DFFE`/`DFFR`/`DFFS`/`DFFRE`/`DFFSE`
//! and negedge counterparts) and backward liveness analysis on [`svlang::netlist::Netlist`].

use rustc_hash::{FxHashMap, FxHashSet};
use std::collections::VecDeque;

use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, TopPort};
use svlang::CVal;
use svlang::netlist::{NetOp, Netlist as SvNetlist, StateId, ValueId, ValueKind};
use svlang::semantic::elab_ir::{
    ElaboratedDesign, Instance, PortDir as SvPortDir, SymbolId, SymbolKind,
};

use crate::bsram::{InferredBsram, InferredRam16};

/// Extracted synchronous reset/set and clock-enable controls for one [`State`].
#[derive(Debug, Clone)]
pub(crate) struct ExtractedDffCtrl {
    /// Underlying data expression feeding `D` (with reset/CE muxes peeled off).
    pub data: ValueId,
    /// Optional synchronous reset/set `(signal, active_high, reset_value)`.
    pub sync_rst: Option<(ValueId, bool, CVal)>,
    /// Nested outer clock-enable terms `(signal, active_high)` to AND together.
    pub ce_terms: Vec<(ValueId, bool)>,
}

/// Peel standard Verilog `if (rst) q <= CONST; else if (ce1) if (ce2) q <= d;` muxes
/// from `st.next` so Gowin `DFFE`/`DFFR`/`DFFS`/`DFFRE`/`DFFSE` primitives can
/// be emitted directly without feedback LUT3s.
pub(crate) fn extract_dff_ctrl(sv: &SvNetlist, sid: StateId) -> ExtractedDffCtrl {
    let st = &sv.states[sid.0 as usize];
    let mut cur = st.next;
    let mut sync_rst: Option<(ValueId, bool, CVal)> = None;
    let mut ce_terms: Vec<(ValueId, bool)> = Vec::new();

    // 1. Optional outer synchronous reset/set mux (only when no async reset is present,
    //    because Gowin DFFs have a single LSR pin).
    if st.async_reset.is_none()
        && let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &sv.values[cur.0 as usize].kind
        && args.len() == 3
    {
        let (sel, t_val, f_val) = (args[0], args[1], args[2]);
        if let ValueKind::Const(cv) = &sv.values[t_val.0 as usize].kind {
            sync_rst = Some((sel, true, cv.clone()));
            cur = f_val;
        } else if let ValueKind::Const(cv) = &sv.values[f_val.0 as usize].kind {
            sync_rst = Some((sel, false, cv.clone()));
            cur = t_val;
        }
    }

    // 2. Nested clock-enable hold muxes: `Mux(en, next, StateOut(sid))` or `Mux(hold, StateOut(sid), next)`.
    while let ValueKind::Op {
        op: NetOp::Mux,
        args,
    } = &sv.values[cur.0 as usize].kind
        && args.len() == 3
    {
        let (sel, t_val, f_val) = (args[0], args[1], args[2]);
        let t_is_self =
            matches!(sv.values[t_val.0 as usize].kind, ValueKind::StateOut(s) if s == sid);
        let f_is_self =
            matches!(sv.values[f_val.0 as usize].kind, ValueKind::StateOut(s) if s == sid);
        if f_is_self && !t_is_self {
            ce_terms.push((sel, true));
            cur = t_val;
        } else if t_is_self && !f_is_self {
            ce_terms.push((sel, false));
            cur = f_val;
        } else {
            break;
        }
    }

    ExtractedDffCtrl {
        data: cur,
        sync_rst,
        ce_terms,
    }
}

/// Unwrap 1-bit clock inverters (`~clk` / `!clk`) into a negated clock edge when
/// the target supports native falling-edge DFF primitives (`extended_dffs`).
pub(crate) fn unwrap_clock_spec(
    sv: &SvNetlist,
    clk: svlang::netlist::ClockSpec,
    extended_dffs: bool,
) -> (ValueId, bool) {
    let mut sig = clk.signal;
    let mut negedge = clk.edge == svlang::netlist::Edge::Negedge;
    if !extended_dffs {
        return (sig, negedge);
    }
    for _ in 0..8 {
        match &sv.values[sig.0 as usize].kind {
            ValueKind::Op {
                op: NetOp::Not | NetOp::LogNot,
                args,
            } if args.len() == 1 && sv.values[args[0].0 as usize].width == 1 => {
                sig = args[0];
                negedge = !negedge;
            }
            _ => break,
        }
    }
    (sig, negedge)
}

/// Backward reachability from primary outputs, black-box inputs, and BSRAM ports.
/// Returns `(live_values, live_states)` so dead registers and peeled muxes are
/// never bit-blasted into LUTs or DFFs.
#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
pub(crate) fn compute_liveness(
    sv: &SvNetlist,
    elab: Option<&ElaboratedDesign>,
    bb_insts: &[&Instance],
    sym_to_val: &FxHashMap<SymbolId, ValueId>,
    bsram_plans: &[InferredBsram],
    ram16_plans: &[InferredRam16],
    bsram_states: &FxHashSet<StateId>,
    dff_ctrls: &[Option<ExtractedDffCtrl>],
    extended_dffs: bool,
) -> (Vec<bool>, Vec<bool>) {
    let mut live_val = vec![false; sv.values.len()];
    let mut live_state = vec![false; sv.states.len()];
    let mut q = VecDeque::new();

    let enqueue = |vid: ValueId, live_val: &mut [bool], q: &mut VecDeque<ValueId>| {
        let idx = vid.0 as usize;
        if idx < live_val.len() && !live_val[idx] {
            live_val[idx] = true;
            q.push_back(vid);
        }
    };

    for out in &sv.outputs {
        enqueue(out.value, &mut live_val, &mut q);
    }
    if let Some(design) = elab {
        for inst in bb_insts {
            for &sym_id in &inst.ports {
                let sym = design.symbol(sym_id);
                if matches!(
                    sym.kind,
                    SymbolKind::Port {
                        dir: SvPortDir::Input,
                        ..
                    }
                ) && let Some(&vid) = sym_to_val.get(&sym_id)
                {
                    enqueue(vid, &mut live_val, &mut q);
                }
            }
        }
    }
    let bsram_mem_reads: FxHashSet<ValueId> = bsram_plans
        .iter()
        .flat_map(|p| p.reads.iter().map(|r| r.mem_read_vid))
        .collect();
    let bsram_reg_addr_reads: FxHashSet<ValueId> = bsram_plans
        .iter()
        .flat_map(|p| {
            p.reads
                .iter()
                .filter(|r| r.state_id.is_none())
                .map(|r| r.mem_read_vid)
        })
        .collect();
    for plan in bsram_plans {
        if let Some(wp) = plan.write {
            enqueue(wp.wr_clk, &mut live_val, &mut q);
            enqueue(wp.wr_en, &mut live_val, &mut q);
            enqueue(wp.wr_addr, &mut live_val, &mut q);
            enqueue(wp.wr_data, &mut live_val, &mut q);
        }
        for rp in &plan.reads {
            if let Some(sid) = rp.state_id {
                live_state[sid.0 as usize] = true;
            }
            enqueue(rp.rd_clk, &mut live_val, &mut q);
            enqueue(rp.rd_addr, &mut live_val, &mut q);
            if let Some((en_vid, _)) = rp.rd_en {
                enqueue(en_vid, &mut live_val, &mut q);
            }
        }
    }
    for plan in ram16_plans {
        enqueue(plan.write.wr_clk, &mut live_val, &mut q);
        enqueue(plan.write.wr_en, &mut live_val, &mut q);
        enqueue(plan.write.wr_addr, &mut live_val, &mut q);
        enqueue(plan.write.wr_data, &mut live_val, &mut q);
        for rp in &plan.reads {
            enqueue(rp.rd_addr, &mut live_val, &mut q);
            enqueue(rp.mem_read_vid, &mut live_val, &mut q);
        }
    }

    while let Some(vid) = q.pop_front() {
        match &sv.values[vid.0 as usize].kind {
            ValueKind::Op { op, args } => {
                if *op == NetOp::Mux
                    && args.len() == 3
                    && bsram_reg_addr_reads.contains(&args[1])
                    && matches!(
                        &sv.values[args[2].0 as usize].kind,
                        ValueKind::Const(cv) if (0..cv.w).all(|i| cv.bit_state(i) == svlang::BitState::X)
                    )
                {
                    enqueue(args[1], &mut live_val, &mut q);
                } else if args.len() == 2
                    && crate::try_fold_affine_cmp(sv, op, args[0], args[1]).is_some()
                {
                    // Constant-folded comparison needs no operands.
                } else if let Some((idx_vid, _, _)) = crate::effective_shift_affine(sv, op, args) {
                    enqueue(args[0], &mut live_val, &mut q);
                    enqueue(idx_vid, &mut live_val, &mut q);
                } else {
                    for &a in args {
                        enqueue(a, &mut live_val, &mut q);
                    }
                }
            }
            ValueKind::MemRead { addr, .. } => {
                if !bsram_mem_reads.contains(&vid) {
                    enqueue(*addr, &mut live_val, &mut q);
                }
            }
            ValueKind::StateOut(sid) => {
                let si = sid.0 as usize;
                if !live_state[si] && !bsram_states.contains(sid) {
                    live_state[si] = true;
                    let st = &sv.states[si];
                    if let Some(c) = st.clock {
                        let (clk_vid, _) = unwrap_clock_spec(sv, c, extended_dffs);
                        enqueue(clk_vid, &mut live_val, &mut q);
                    }
                    if let Some(ar) = st.async_reset {
                        enqueue(ar.signal, &mut live_val, &mut q);
                        enqueue(ar.value, &mut live_val, &mut q);
                    }
                    if let Some(ctrl) = &dff_ctrls[si] {
                        enqueue(ctrl.data, &mut live_val, &mut q);
                        if let Some((rst_s, _, _)) = &ctrl.sync_rst {
                            enqueue(*rst_s, &mut live_val, &mut q);
                        }
                        for &(ce_s, _) in &ctrl.ce_terms {
                            enqueue(ce_s, &mut live_val, &mut q);
                        }
                    } else {
                        enqueue(st.next, &mut live_val, &mut q);
                    }
                }
            }
            _ => {}
        }
    }

    (live_val, live_state)
}

/// Sweep dead `LUT*`, `ALU`, and `DFF*` cells (and their dead nets) that cannot
/// reach any top-level port or non-sweepable primitive (`IBUF`/`OBUF`/`IOBUF`/
/// `rPLL`/`SDPB`/`SDPX9B`/etc.).
pub(crate) fn sweep_dead_cells(nl: &Netlist) -> Netlist {
    let mut live_cell = vec![false; nl.cells.len()];
    let mut live_net = vec![false; nl.nets.len()];
    let mut q: VecDeque<CellId> = VecDeque::new();

    let is_sweepable =
        |kind: &str| kind.starts_with("LUT") || kind.starts_with("DFF") || kind == "ALU";

    for tp in &nl.top_ports {
        for &sig in &tp.bits {
            if let Signal::Net(nid) = sig {
                live_net[nid.0 as usize] = true;
                if let Some(drv) = &nl.nets[nid].driver
                    && !live_cell[drv.cell.0 as usize]
                {
                    live_cell[drv.cell.0 as usize] = true;
                    q.push_back(drv.cell);
                }
            }
        }
    }
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        if !is_sweepable(kind) && !live_cell[cell.id.0 as usize] {
            live_cell[cell.id.0 as usize] = true;
            q.push_back(cell.id);
        }
    }

    while let Some(cid) = q.pop_front() {
        for p in &nl.cells[cid].ports {
            if let Signal::Net(nid) = p.signal {
                live_net[nid.0 as usize] = true;
                if p.dir != PortDir::Output
                    && let Some(drv) = &nl.nets[nid].driver
                    && !live_cell[drv.cell.0 as usize]
                {
                    live_cell[drv.cell.0 as usize] = true;
                    q.push_back(drv.cell);
                }
            }
        }
    }

    if live_cell.iter().all(|&b| b) {
        return nl.clone();
    }

    let mut out = Netlist::new(&nl.top_module);
    let mut net_map: Vec<Option<NetId>> = vec![None; nl.nets.len()];
    for (ni, net) in nl.nets.iter().enumerate() {
        if live_net[ni] {
            let new_id = out.add_net(net.hier_name.clone());
            out.nets[new_id].is_clock = net.is_clock;
            net_map[ni] = Some(new_id);
        }
    }
    for (ci, cell) in nl.cells.iter().enumerate() {
        if !live_cell[ci] {
            continue;
        }
        let kind = nl.interner.resolve(cell.kind);
        let new_cid = out.add_cell(cell.hier_name.clone(), kind);
        out.cells[new_cid].params = cell.params.clone();
        out.cells[new_cid].attrs = cell.attrs.clone();
        for p in &cell.ports {
            let pname = nl.interner.resolve(p.port);
            let new_sig = match p.signal {
                Signal::Net(nid) => Signal::Net(net_map[nid.0 as usize].expect("live net")),
                Signal::Const(cb) => Signal::Const(cb),
            };
            out.connect_signal(new_cid, pname, p.dir, new_sig)
                .expect("valid netlist connection during sweep");
        }
    }
    for tp in &nl.top_ports {
        let bits = tp
            .bits
            .iter()
            .map(|&s| match s {
                Signal::Net(nid) => Signal::Net(net_map[nid.0 as usize].expect("live top net")),
                Signal::Const(cb) => Signal::Const(cb),
            })
            .collect();
        out.top_ports.push(TopPort {
            name: tp.name.clone(),
            dir: tp.dir,
            bits,
            range: tp.range,
        });
    }
    out
}
