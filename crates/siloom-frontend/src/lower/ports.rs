//! Top-level ports and their pad buffers.

use super::{Leaves, Source, ValueBits, top_port_range};
use crate::FrontendError;
use crate::blaster::Blaster;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{NetId, Netlist, PortDir, Signal, TopPort};

/// Add the input ports, with an input buffer each if the target wants them, and
/// return the signals that the fabric sees. Those of a bidirectional pad come
/// from the buffer that [`emit_outputs`] adds.
pub(super) fn emit_inputs(
    b: &mut Blaster<'_>,
    src: Source<'_>,
) -> Result<Vec<Vec<Signal>>, FrontendError> {
    let Source {
        sv,
        design,
        pads,
        opts,
        ..
    } = src;
    let mut input_bits: Vec<Vec<Signal>> = Vec::with_capacity(sv.inputs.len());
    for (index, inp) in sv.inputs.iter().enumerate() {
        let w = inp.width as usize;
        if let Some(pad) = pads.iter().find(|p| p.pin == index) {
            let base = &pad.name;
            let range = top_port_range(design, &sv.top, base)?;
            let mut fab_sigs = Vec::with_capacity(w);
            for i in 0..w {
                let pname = format!("{}$iobuf_o", range.bit_name(base, w, i));
                let n = b.nl.add_net(pname);
                fab_sigs.push(Signal::Net(n));
            }
            input_bits.push(fab_sigs);
            continue;
        }
        let range = top_port_range(design, &sv.top, &inp.name)?;
        let mut pad_bits = Vec::with_capacity(w);
        let mut fab_bits = Vec::with_capacity(w);
        for i in 0..w {
            let pname = range.bit_name(&inp.name, w, i);
            let pad_net = b.nl.add_net(pname.clone());
            pad_bits.push(Signal::Net(pad_net));
            if let Some((ref ibuf_kind, _)) = opts.io_buffers {
                let fab_net = b.nl.add_net(format!("{pname}$ibuf"));
                let cid = b.nl.add_cell(format!("{pname}$ibuf_cell"), ibuf_kind);
                b.connect(cid, "I", PortDir::Input, Signal::Net(pad_net))?;
                b.connect(cid, "O", PortDir::Output, Signal::Net(fab_net))?;
                fab_bits.push(Signal::Net(fab_net));
            } else {
                fab_bits.push(Signal::Net(pad_net));
            }
        }
        b.nl.top_ports.push(TopPort {
            range,
            name: inp.name.clone(),
            dir: PortDir::Input,
            bits: pad_bits,
        });
        input_bits.push(fab_bits);
    }
    Ok(input_bits)
}

/// Add the output ports and the bidirectional pads with their buffers.
pub(super) fn emit_outputs(
    b: &mut Blaster<'_>,
    src: Source<'_>,
    leaves: &Leaves,
    bits: &ValueBits,
) -> Result<(), FrontendError> {
    let Source {
        sv,
        design,
        pads,
        opts,
        ..
    } = src;
    for (index, out) in sv.outputs.iter().enumerate() {
        if pads.iter().any(|p| p.out == index || p.oe == index) {
            continue;
        }
        let w = out.width as usize;
        let range = top_port_range(design, &sv.top, &out.name)?;
        let src_bits = &bits[out.value];
        let mut pad_bits = Vec::with_capacity(w);
        for (i, &src_sig) in src_bits.iter().enumerate().take(w) {
            let pname = range.bit_name(&out.name, w, i);
            if let Some((_, ref obuf_kind)) = opts.io_buffers {
                let pad_net = b.nl.add_net(pname.clone());
                let cid = b.nl.add_cell(format!("{pname}$obuf_cell"), obuf_kind);
                let in_net = b.ensure_net(src_sig)?;
                b.connect(cid, "I", PortDir::Input, Signal::Net(in_net))?;
                b.connect(cid, "O", PortDir::Output, Signal::Net(pad_net))?;
                pad_bits.push(Signal::Net(pad_net));
            } else {
                let out_net = b.ensure_net(src_sig)?;
                pad_bits.push(Signal::Net(out_net));
            }
        }
        b.nl.top_ports.push(TopPort {
            range,
            name: out.name.clone(),
            dir: PortDir::Output,
            bits: pad_bits,
        });
    }

    for pad in pads {
        let base = &pad.name;
        let in_nets = &leaves.inputs[pad.pin];
        let out_sigs = &bits[sv.outputs[pad.out].value];
        let oe_sigs = &bits[sv.outputs[pad.oe].value];
        let w = in_nets.len();
        let iobuf_kind = opts.iobuf_kind.as_deref().unwrap_or("IOBUF");
        let range = top_port_range(design, &sv.top, base)?;
        let mut pad_bits = Vec::with_capacity(w);
        for i in 0..w {
            let pname = range.bit_name(base, w, i);
            let pad_net = b.nl.add_net(pname.clone());
            let cid = b.nl.add_cell(format!("{pname}$iobuf_cell"), iobuf_kind);
            let i_net = b.ensure_net(out_sigs[i])?;
            let oen_sig = b.not1(oe_sigs[i])?;
            let oen_net = b.ensure_net(oen_sig)?;
            b.connect(cid, "I", PortDir::Input, Signal::Net(i_net))?;
            b.connect(cid, "OEN", PortDir::Input, Signal::Net(oen_net))?;
            b.connect(cid, "O", PortDir::Output, in_nets[i])?;
            b.connect(cid, "IO", PortDir::Inout, Signal::Net(pad_net))?;
            pad_bits.push(Signal::Net(pad_net));
        }
        b.nl.top_ports.push(TopPort {
            range,
            name: base.clone(),
            dir: PortDir::Inout,
            bits: pad_bits,
        });
    }

    if let Some((ref ibuf_kind, ref obuf_kind)) = opts.io_buffers
        && !opts.explicit_io_pad_ports.is_empty()
    {
        unwrap_explicit_io_wrappers(&mut b.nl, ibuf_kind, obuf_kind, &opts.explicit_io_pad_ports);
    }
    Ok(())
}

/// Bypass and disconnect redundant frontend-inserted `IBUF`/`OBUF` wrappers on top-level
/// pad ports that connect exclusively to an explicit vendor IO primitive (e.g. `TLVDS_OBUF`).
/// `sweep_dead_cells` subsequently removes the disconnected wrapper cells.
fn unwrap_explicit_io_wrappers(
    nl: &mut Netlist,
    ibuf_kind: &str,
    obuf_kind: &str,
    explicit_io_pad_ports: &[(String, String, bool)],
) {
    let mut top_port_nets: FxHashSet<NetId> = FxHashSet::default();
    for tp in &nl.top_ports {
        for sig in &tp.bits {
            if let Signal::Net(nid) = *sig {
                top_port_nets.insert(nid);
            }
        }
    }
    let mut by_kind: FxHashMap<&str, Vec<(&str, bool)>> = FxHashMap::default();
    for (kind, port, is_input) in explicit_io_pad_ports {
        by_kind
            .entry(kind.as_str())
            .or_default()
            .push((port.as_str(), *is_input));
    }

    let mut rewires: Vec<(siloom_ir::CellId, String, siloom_ir::CellId, NetId, bool)> = Vec::new();
    for ci in 0..nl.cells.len() {
        let cid = siloom_ir::CellId(ci as u32);
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let Some(pad_specs) = by_kind.get(kind) else {
            continue;
        };
        for &(port_name, is_input) in pad_specs {
            let cur_net = nl.port_net(cid, port_name);
            let Some(cur_net) = cur_net else {
                continue;
            };
            if top_port_nets.contains(&cur_net) {
                continue;
            }
            if is_input {
                let Some(drv) = nl.nets[cur_net].driver.as_ref() else {
                    continue;
                };
                if nl.nets[cur_net].users.len() != 1 {
                    continue;
                }
                let w_cid = drv.cell;
                if nl.cell_kind(w_cid) != ibuf_kind || nl.interner.resolve(drv.port) != "O" {
                    continue;
                }
                let pad_net = nl.port_net(w_cid, "I");
                if let Some(pad_net) = pad_net
                    && top_port_nets.contains(&pad_net)
                    && nl.nets[pad_net].driver.is_none()
                    && nl.nets[pad_net].users.len() == 1
                {
                    rewires.push((cid, port_name.to_owned(), w_cid, pad_net, true));
                }
            } else {
                let users = &nl.nets[cur_net].users;
                if users.len() != 1 {
                    continue;
                }
                let w_cid = users[0].cell;
                if nl.cell_kind(w_cid) != obuf_kind || nl.interner.resolve(users[0].port) != "I" {
                    continue;
                }
                let pad_net = nl.port_net(w_cid, "O");
                if let Some(pad_net) = pad_net
                    && top_port_nets.contains(&pad_net)
                    && nl.nets[pad_net].users.is_empty()
                    && nl.nets[pad_net]
                        .driver
                        .as_ref()
                        .is_some_and(|d| d.cell == w_cid)
                {
                    rewires.push((cid, port_name.to_owned(), w_cid, pad_net, false));
                }
            }
        }
    }

    if rewires.is_empty() {
        return;
    }
    let mut removed_wrappers: FxHashSet<siloom_ir::CellId> = FxHashSet::default();
    for (cid, port_name, w_cid, pad_net, is_input) in rewires {
        removed_wrappers.insert(w_cid);
        let p_sym = nl.interner.intern(&port_name);
        let old_net = nl.port_net(cid, &port_name);
        if let Some(old_net) = old_net {
            let net = &mut nl.nets[old_net];
            if net
                .driver
                .as_ref()
                .is_some_and(|d| d.cell == cid || d.cell == w_cid)
            {
                net.driver = None;
            }
            net.users.retain(|u| u.cell != cid && u.cell != w_cid);
        }
        nl.cells[w_cid].ports.clear();
        for p in &mut nl.cells[cid].ports {
            if p.port == p_sym {
                p.signal = Signal::Net(pad_net);
            }
        }
        if is_input {
            nl.nets[pad_net].users.clear();
            nl.nets[pad_net].users.push(siloom_ir::PinRef {
                cell: cid,
                port: p_sym,
            });
        } else {
            nl.nets[pad_net].driver = Some(siloom_ir::PinRef {
                cell: cid,
                port: p_sym,
            });
        }
    }

    // Compact out the bypassed wrapper cells and renumber remaining cell references.
    nl.remove_cells(|c| removed_wrappers.contains(&c.id));
}
