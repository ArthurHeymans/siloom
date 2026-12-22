//! Word-level flip-flop control extraction (`DFFE`/`DFFR`/`DFFS`/`DFFRE`/`DFFSE`
//! and negedge counterparts) on [`svlang::netlist::Netlist`], and the final sweep of dead cells.

use std::collections::VecDeque;

use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, TopPort};
use svlang::CVal;
use svlang::netlist::{NetOp, Netlist as SvNetlist, StateId, ValueId, ValueKind};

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

impl ExtractedDffCtrl {
    /// Leave every control in the data of `sid`.
    pub(crate) fn none(sv: &SvNetlist, sid: StateId) -> Self {
        Self {
            data: sv.states[sid.0 as usize].next,
            sync_rst: None,
            ce_terms: Vec::new(),
        }
    }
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
