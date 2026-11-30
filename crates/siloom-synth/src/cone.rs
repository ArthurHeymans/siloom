use crate::{Aig, AigLit, TechLibrary, truth_mask};
use siloom_ir::{Cell, ConstBit, NetId, Netlist, PortDir, Signal};
use std::collections::BTreeMap;

pub(crate) struct Gate {
    pub(crate) inputs: Vec<Signal>,
    pub(crate) output: NetId,
    pub(crate) table: u16,
}

pub(crate) const INPUTS: [&str; 4] = ["I0", "I1", "I2", "I3"];

pub(crate) fn parse_lut(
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
    let table = parse_init(init, n).ok_or_else(|| err(&format!("invalid {}", spec.init_param)))?;
    let gate = parse_gate(nl, cell, &INPUTS[..n], spec.output_port, table)?;
    Ok(Some((spec_idx, gate)))
}

/// Like [`parse_lut`], but allows unused/disconnected `I0..I{n-1}` inputs
/// (such as Gowin fast-pin-promoted `LUT4` cells where `I0`/`I1` are left
/// unconnected and the truth table is independent of them).
pub(crate) fn parse_lut_partial(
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
    let table = parse_init(init, n).ok_or_else(|| err(&format!("invalid {}", spec.init_param)))?;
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
    table: u16,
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

/// Like Yosys JSON, the rightmost binary digit is INIT[0], indexed when
/// all LUT inputs are zero. I0 is the least significant address bit.
fn parse_init(raw: &str, n: usize) -> Option<u16> {
    let width = 1 << n;
    let raw = raw.trim();
    let (digits, radix) = if let Some(s) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X"))
    {
        (s, 16)
    } else if let Some((w, suffix)) = raw.split_once('\'') {
        if w.parse::<usize>().ok()? != width {
            return None;
        }
        let (radix, s) = suffix.split_at_checked(1)?;
        match radix {
            "h" | "H" => (s, 16),
            "b" | "B" => (s, 2),
            _ => return None,
        }
    } else if raw.bytes().all(|c| matches!(c, b'0' | b'1')) {
        if raw.len() != width {
            return None;
        }
        (raw, 2)
    } else {
        (raw, 16)
    };
    if digits.is_empty() || !digits.chars().all(|c| c.is_digit(radix)) {
        return None;
    }
    let value = u16::from_str_radix(digits, radix).ok()?;
    (value & !truth_mask(n) == 0).then_some(value)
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
