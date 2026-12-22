//! Use what a bidirectional pad buffer already does.
//!
//! `svlang` splits a top-level `inout` port `p` into `p$in`, `p$out` and
//! `p$oe`, and models the pin itself in logic: it drives `oe ? d : 0` and reads
//! `oe ? d : p$in`. An `IOBUF` ignores its input while disabled and always
//! returns the level of the pin, so `d` and `p$in` do the same without a LUT
//! per bit. Ports with several drivers or a per-bit enable mask keep the logic.

use crate::lower::strip_noop_cast;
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

/// Data that a pin drives while `enable` is high.
struct Drive {
    enable: ValueId,
    data: ValueId,
}

/// Replace the pin model in logic by what the pad buffers do anyway.
pub(crate) fn simplify(sv: &mut SvNetlist, pads: &[Pad]) {
    for pad in pads {
        let (out, oe) = (sv.outputs[pad.out].value, sv.outputs[pad.oe].value);
        let Some(drive) = single_drive(sv, out, oe) else {
            continue;
        };
        let pin = sv.inputs[pad.pin].value;
        for v in 0..sv.values.len() {
            if reads_pin(sv, ValueId(v as u32), &drive, pin) {
                let hi = sv.values[v].width - 1;
                sv.values[v].kind = ValueKind::Op {
                    op: NetOp::Slice { hi, lo: 0 },
                    args: vec![pin],
                };
            }
        }
        sv.outputs[pad.out].value = drive.data;
    }
}

/// The driver behind `out = enable ? data : 0`, if `oe` is `enable` on every bit.
fn single_drive(sv: &SvNetlist, out: ValueId, oe: ValueId) -> Option<Drive> {
    let out = strip_noop_cast(sv, out);
    let [enable, data, off] = *mux_args(sv, out)?;
    let ValueKind::Const(off) = &sv.values[off.0 as usize].kind else {
        return None;
    };
    let zero = (0..off.w).all(|i| off.bit_state(i) == svlang::BitState::Zero);
    let oe = strip_noop_cast(sv, oe);
    let replicated = match &sv.values[oe.0 as usize].kind {
        ValueKind::Op {
            op: NetOp::Concat | NetOp::SignExt { .. },
            args,
        } => args
            .iter()
            .all(|&a| strip_noop_cast(sv, a) == strip_noop_cast(sv, enable)),
        _ => oe == strip_noop_cast(sv, enable),
    };
    let same_width = sv.values[data.0 as usize].width == sv.values[out.0 as usize].width;
    (zero && replicated && same_width).then_some(Drive { enable, data })
}

/// Whether `v` is `enable ? data : pin` for the pin's own driver.
fn reads_pin(sv: &SvNetlist, v: ValueId, drive: &Drive, pin: ValueId) -> bool {
    mux_args(sv, v).is_some_and(|&[enable, data, other]| {
        enable == drive.enable
            && data == drive.data
            && strip_noop_cast(sv, other) == pin
            && sv.values[v.0 as usize].width == sv.values[pin.0 as usize].width
    })
}

fn mux_args(sv: &SvNetlist, v: ValueId) -> Option<&[ValueId; 3]> {
    match &sv.values[v.0 as usize].kind {
        ValueKind::Op {
            op: NetOp::Mux,
            args,
        } => args.as_slice().try_into().ok(),
        _ => None,
    }
}
