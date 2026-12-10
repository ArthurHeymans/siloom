use crate::{Aig, AigLit, TechLibrary};
use siloom_ir::param::parse_lut_init;
use siloom_ir::{Cell, ConstBit, NetId, Netlist, PortDir, Signal};
use std::collections::BTreeMap;

/// A single-output combinational cell with its LSB-first truth table.
#[derive(Clone)]
pub struct Gate {
    pub inputs: Vec<Signal>,
    pub output: NetId,
    pub table: u64,
}

/// LUT input port names in truth-table order (`I0` is the LSB address bit).
pub const INPUTS: [&str; 6] = ["I0", "I1", "I2", "I3", "I4", "I5"];

/// Parse `cell` as a LUT of `lib`; returns the matching `lib.luts` index and
/// its gate, `Ok(None)` if `cell` is not a LUT, or an error for a malformed LUT.
pub fn parse_lut(
    nl: &Netlist,
    cell: &Cell,
    lib: &TechLibrary,
) -> Result<Option<(usize, Gate)>, String> {
    let kind = nl.interner.resolve(cell.kind);
    let Some(spec_idx) = lib.match_lut(kind, |port_name| {
        cell.ports
            .iter()
            .any(|p| p.dir == PortDir::Output && nl.interner.resolve(p.port) == port_name)
    }) else {
        return Ok(None);
    };
    let spec = &lib.luts[spec_idx];
    let n = spec.arity;
    let err = |detail: &str| format!("{} `{}`: {detail}", kind, cell.hier_name);
    let init = cell
        .params
        .get(spec.init_param)
        .ok_or_else(|| err(&format!("missing {}", spec.init_param)))?;
    if cell.params.len() != 1 {
        return Err(err("unsupported LUT parameters"));
    }
    let table =
        parse_lut_init(init, n).ok_or_else(|| err(&format!("invalid {}", spec.init_param)))?;
    let gate = parse_gate(nl, cell, &INPUTS[..n], spec.output_port, table)?;
    Ok(Some((spec_idx, gate)))
}

/// A LUT of at most four inputs with its 16-bit truth table, as used by the
/// passes that are written for four-input LUTs.
#[derive(Clone)]
pub(crate) struct Gate4 {
    pub inputs: Vec<Signal>,
    pub output: NetId,
    pub table: u16,
}

/// Mask of the truth-table rows of an `arity`-input [`Gate4`] (`arity <= 4`).
pub(crate) fn truth_mask16(arity: usize) -> u16 {
    if arity >= 4 {
        u16::MAX
    } else {
        (1u16 << (1usize << arity)) - 1
    }
}

/// [`parse_lut`] for passes that only handle LUTs of up to four inputs.
///
/// A wider LUT is reported as `Ok(None)`, so these passes leave it alone like
/// any other cell they do not understand.
pub(crate) fn parse_lut4(
    nl: &Netlist,
    cell: &Cell,
    lib: &TechLibrary,
) -> Result<Option<(usize, Gate4)>, String> {
    Ok(parse_lut(nl, cell, lib)?.and_then(|(spec_idx, gate)| {
        if gate.inputs.len() > 4 {
            return None;
        }
        let table = u16::try_from(gate.table).ok()?;
        Some((
            spec_idx,
            Gate4 {
                inputs: gate.inputs,
                output: gate.output,
                table,
            },
        ))
    }))
}

/// Like [`parse_lut`], but allows unused/disconnected `I0..I{n-1}` inputs
/// (such as Gowin fast-pin-promoted `LUT4` cells where `I0`/`I1` are left
/// unconnected and the truth table is independent of them).
pub fn parse_lut_partial(
    nl: &Netlist,
    cell: &Cell,
    lib: &TechLibrary,
) -> Result<Option<(usize, Gate)>, String> {
    let kind = nl.interner.resolve(cell.kind);
    let Some(spec_idx) = lib.match_lut(kind, |port_name| {
        cell.ports
            .iter()
            .any(|p| p.dir == PortDir::Output && nl.interner.resolve(p.port) == port_name)
    }) else {
        return Ok(None);
    };
    let spec = &lib.luts[spec_idx];
    let n = spec.arity;
    let err = |detail: &str| format!("{} `{}`: {detail}", kind, cell.hier_name);
    let init = cell
        .params
        .get(spec.init_param)
        .ok_or_else(|| err(&format!("missing {}", spec.init_param)))?;
    if cell.params.len() != 1 {
        return Err(err("unsupported LUT parameters"));
    }
    let table =
        parse_lut_init(init, n).ok_or_else(|| err(&format!("invalid {}", spec.init_param)))?;
    let mut inputs = vec![Signal::Const(ConstBit::Zero); n];
    let mut seen = vec![false; n];
    let mut output = None;
    for pin in &cell.ports {
        let name = nl.interner.resolve(pin.port);
        match pin.dir {
            PortDir::Input => {
                let i = INPUTS[..n]
                    .iter()
                    .position(|&p| p == name)
                    .ok_or_else(|| err(&format!("unexpected input `{name}`")))?;
                if seen[i] {
                    return Err(err(&format!("duplicate input `{name}`")));
                }
                seen[i] = true;
                inputs[i] = pin.signal;
            }
            PortDir::Output if name == spec.output_port => {
                let Signal::Net(net) = pin.signal else {
                    return Err(err("output is connected to a literal"));
                };
                if output.replace(net).is_some() {
                    return Err(err("duplicate output"));
                }
            }
            _ => return Err(err(&format!("unexpected port `{name}`"))),
        }
    }
    let gate = Gate {
        inputs,
        output: output.ok_or_else(|| err("missing output"))?,
        table,
    };
    Ok(Some((spec_idx, gate)))
}

pub(crate) fn parse_gate(
    nl: &Netlist,
    cell: &Cell,
    input_names: &[&str],
    output_name: &str,
    table: u64,
) -> Result<Gate, String> {
    let err = |detail: &str| format!("cell `{}`: {detail}", cell.hier_name);
    let mut inputs = vec![None; input_names.len()];
    let mut output = None;
    for pin in &cell.ports {
        let name = nl.interner.resolve(pin.port);
        match pin.dir {
            PortDir::Input => {
                let i = input_names
                    .iter()
                    .position(|&p| p == name)
                    .ok_or_else(|| err(&format!("unexpected input `{name}`")))?;
                if inputs[i].replace(pin.signal).is_some() {
                    return Err(err(&format!("duplicate input `{name}`")));
                }
            }
            PortDir::Output if name == output_name => {
                let Signal::Net(net) = pin.signal else {
                    return Err(err("output is connected to a literal"));
                };
                if output.replace(net).is_some() {
                    return Err(err("duplicate output"));
                }
            }
            _ => return Err(err(&format!("unexpected port `{name}`"))),
        }
    }
    Ok(Gate {
        inputs: inputs
            .into_iter()
            .collect::<Option<_>>()
            .ok_or_else(|| err("missing input"))?,
        output: output.ok_or_else(|| err("missing output"))?,
        table,
    })
}

/// All structural dependencies count, even on don't-care pins. In particular
/// constant propagation must not make a combinational loop appear valid.
pub(crate) fn topological(gates: &[Gate], net_count: usize) -> Result<Vec<usize>, String> {
    let mut drivers = vec![None; net_count];
    for (i, gate) in gates.iter().enumerate() {
        let driver = drivers
            .get_mut(gate.output.0 as usize)
            .ok_or("invalid output net")?;
        if driver.replace(i).is_some() {
            return Err("multiple combinational drivers".into());
        }
    }
    let mut users = vec![Vec::new(); gates.len()];
    let mut indegree = vec![0; gates.len()];
    for (i, gate) in gates.iter().enumerate() {
        for input in &gate.inputs {
            if let Signal::Net(net) = input
                && let Some(driver) = *drivers.get(net.0 as usize).ok_or("invalid input net")?
            {
                indegree[i] += 1;
                users[driver].push(i);
            }
        }
    }
    let mut order: Vec<_> = (0..gates.len()).filter(|&i| indegree[i] == 0).collect();
    let mut cursor = 0;
    while cursor < order.len() {
        for &i in &users[order[cursor]] {
            indegree[i] -= 1;
            if indegree[i] == 0 {
                order.push(i);
            }
        }
        cursor += 1;
    }
    if order.len() != gates.len() {
        return Err("combinational loop".into());
    }
    Ok(order)
}

pub(crate) fn signal_lit(signal: Signal, nets: &BTreeMap<NetId, AigLit>) -> Result<AigLit, String> {
    match signal {
        Signal::Net(net) => nets
            .get(&net)
            .copied()
            .ok_or_else(|| format!("undriven net {}", net.0)),
        Signal::Const(ConstBit::Zero) => Ok(AigLit::FALSE),
        Signal::Const(ConstBit::One) => Ok(AigLit::TRUE),
        Signal::Const(ConstBit::X | ConstBit::Z) => Err("unsupported X/Z constant".into()),
    }
}

pub(crate) fn lower_gate(
    aig: &mut Aig,
    gate: &Gate,
    nets: &mut BTreeMap<NetId, AigLit>,
) -> Result<(), String> {
    let inputs = gate
        .inputs
        .iter()
        .map(|&s| signal_lit(s, nets))
        .collect::<Result<Vec<_>, _>>()?;
    let output = aig.add_lut(&inputs, gate.table);
    nets.insert(gate.output, output);
    Ok(())
}
