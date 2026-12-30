//! Use what a bidirectional pad buffer already does.
//!
//! `svlang` splits a top-level `inout` port `p` into `p$in`, `p$out` and
//! `p$oe`, and models the pin itself in logic: it drives `oe ? d : 0` and reads
//! `oe ? d : p$in`. An `IOBUF` ignores its input while disabled and always
//! returns the level of the pin, so `d` and `p$in` do the same without a LUT
//! per bit. That is more than a saving for a DDR strobe, whose input cell takes
//! a pin only. Bits with several drivers keep the logic.

use crate::lower::{mux_args, strip_noop_cast};
use svlang::netlist::{NetOp, Netlist as SvNetlist, ValueId, ValueKind};
use svlang::semantic::elab_ir::{ElaboratedDesign, PortDir, SymbolKind};
use svlang::{SyntaxKind, Tree};

/// A top-level `inout` port, or one packed member of it, and the halves into
/// which `svlang` split it.
pub(crate) struct Pad {
    pub(crate) name: String,
    /// Index of the level read from the pin in `inputs`.
    pub(crate) pin: usize,
    /// Index of the driven data in `outputs`.
    pub(crate) out: usize,
    /// Index of the output enable in `outputs`.
    pub(crate) oe: usize,
}

/// The pads of the elaborated top module, sorted by name.
pub(crate) fn find(
    sv: &SvNetlist,
    design: &ElaboratedDesign,
    trees: &[Tree],
) -> Result<Vec<Pad>, String> {
    let top = design.instances.iter().find(|inst| inst.path == sv.top);
    let ports = top.into_iter().flat_map(|inst| &inst.ports);
    let mut pads = Vec::new();
    for port in ports.map(|&id| design.symbol(id)) {
        let is_inout = matches!(port.kind, SymbolKind::Port { dir, .. } if dir == PortDir::Inout);
        if !is_inout {
            continue;
        }
        for input in &sv.inputs {
            // Members of a struct or unpacked array are split one by one.
            let Some(name) = input.name.strip_suffix("$in").filter(|name| {
                let member = name.strip_prefix(port.name.as_str());
                member.is_some_and(|m| m.is_empty() || m.starts_with(['.', '[']))
            }) else {
                continue;
            };
            pads.push(Pad {
                name: name.to_owned(),
                pin: only(sv.inputs.iter().map(|i| &i.name), name, "$in")?,
                out: only(sv.outputs.iter().map(|o| &o.name), name, "$out")?,
                oe: only(sv.outputs.iter().map(|o| &o.name), name, "$oe")?,
            });
        }
    }
    pads.sort_by(|a, b| a.name.cmp(&b.name));
    let has_alias = |tree: &Tree| tree.nodes.iter().any(|n| n.kind == SyntaxKind::NetAlias);
    let pins: u32 = pads.iter().map(|p| sv.inputs[p.pin].width).sum();
    if pins > 1 && trees.iter().any(has_alias) {
        // svlang reads an alias of two pins from the first one only.
        return Err("`alias` is not supported in a design with several inout pins".into());
    }
    Ok(pads)
}

/// Index of the one port called `{pad}{half}`.
fn only<'a>(
    names: impl Iterator<Item = &'a String>,
    pad: &str,
    half: &str,
) -> Result<usize, String> {
    let is_half = |name: &str| name.strip_suffix(half) == Some(pad);
    let mut found = names.enumerate().filter(|(_, name)| is_half(name));
    match (found.next(), found.next()) {
        (Some((index, _)), None) => Ok(index),
        _ => Err(format!(
            "inout port `{pad}` needs the name `{pad}{half}`, which another port uses"
        )),
    }
}

/// `data` that the pins from `lo` up drive while `enable` is high.
struct Drive {
    enable: ValueId,
    data: ValueId,
    lo: u32,
}

/// Replace the pin model in logic by what the pad buffers do anyway.
pub(crate) fn simplify(sv: &mut SvNetlist, pads: &[Pad]) {
    for pad in pads {
        let (out, oe) = (sv.outputs[pad.out].value, sv.outputs[pad.oe].value);
        let pin = sv.inputs[pad.pin].value;
        let mut parts = Vec::new();
        concat_parts(sv, out, &mut parts);
        let mut lo = width(sv, out);
        let mut drives = Vec::new();
        for part in &mut parts {
            lo -= width(sv, *part);
            if let Some(drive) = single_drive(sv, *part, oe, lo) {
                *part = drive.data;
                drives.push(drive);
            }
        }
        if drives.is_empty() {
            continue;
        }
        for v in 0..sv.values.len() {
            let v = ValueId(v as u32);
            if let Some(drive) = drives.iter().find(|drive| reads_pin(sv, v, drive, pin)) {
                let hi = drive.lo + width(sv, v) - 1;
                sv.values[v.0 as usize].kind = ValueKind::Op {
                    op: NetOp::Slice { hi, lo: drive.lo },
                    args: vec![pin],
                };
            }
        }
        sv.outputs[pad.out].value = match parts[..] {
            [part] => part,
            _ => {
                let mut joined = sv.values[out.0 as usize].clone();
                joined.id = ValueId(sv.values.len() as u32);
                joined.kind = ValueKind::Op {
                    op: NetOp::Concat,
                    args: parts,
                };
                sv.values.push(joined);
                ValueId(sv.values.len() as u32 - 1)
            }
        };
    }
}

fn width(sv: &SvNetlist, v: ValueId) -> u32 {
    sv.values[v.0 as usize].width
}

/// The values that `v` concatenates, most significant first.
fn concat_parts(sv: &SvNetlist, v: ValueId, parts: &mut Vec<ValueId>) {
    let v = strip_noop_cast(sv, v);
    match &sv.values[v.0 as usize].kind {
        ValueKind::Op {
            op: NetOp::Concat,
            args,
        } => args.iter().for_each(|&arg| concat_parts(sv, arg, parts)),
        _ => parts.push(v),
    }
}

/// The value and bit that bit `i` of `v` is a copy of.
fn source_bit(sv: &SvNetlist, v: ValueId, mut i: u32) -> (ValueId, u32) {
    let v = strip_noop_cast(sv, v);
    let ValueKind::Op { op, args } = &sv.values[v.0 as usize].kind else {
        return (v, i);
    };
    match op {
        NetOp::Concat => {
            for &arg in args.iter().rev() {
                if i < width(sv, arg) {
                    return source_bit(sv, arg, i);
                }
                i -= width(sv, arg);
            }
            unreachable!("bit past the end of a concatenation")
        }
        NetOp::Slice { lo, .. } => source_bit(sv, args[0], lo + i),
        NetOp::SignExt { .. } => source_bit(sv, args[0], i.min(width(sv, args[0]) - 1)),
        _ => (v, i),
    }
}

/// The driver behind `part = enable ? data : 0`, which is bit `lo` of the port
/// and up, if `oe` is `enable` on each of its bits.
fn single_drive(sv: &SvNetlist, part: ValueId, oe: ValueId, lo: u32) -> Option<Drive> {
    let [enable, data, off] = mux_args(sv, part)?;
    let ValueKind::Const(off) = &sv.values[off.0 as usize].kind else {
        return None;
    };
    let zero = (0..off.w).all(|i| off.bit_state(i) == svlang::BitState::Zero);
    let bits = width(sv, part);
    let enabled = width(sv, enable) == 1
        && (lo..lo + bits).all(|i| source_bit(sv, oe, i) == source_bit(sv, enable, 0));
    (zero && enabled && width(sv, data) == bits).then_some(Drive { enable, data, lo })
}

/// Whether `v` is `enable ? data : pin` for the pins of `drive`.
fn reads_pin(sv: &SvNetlist, v: ValueId, drive: &Drive, pin: ValueId) -> bool {
    mux_args(sv, v).is_some_and(|[enable, data, other]| {
        enable == drive.enable
            && data == drive.data
            && width(sv, v) == width(sv, data)
            && (0..width(sv, v)).all(|i| source_bit(sv, other, i) == (pin, drive.lo + i))
    })
}
