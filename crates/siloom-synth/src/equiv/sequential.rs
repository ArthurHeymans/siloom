//! Sequential equivalence across removed and restructured flip-flops.

use super::{Circuit, FlopSpec, Inputs, Obligation, Pin, discharge};
use crate::cone::signal_lit;
use crate::generic::GenericDff;
use crate::netlist_query::power_up_value;
use crate::register_map::{RegisterClass, RegisterMap};
use crate::{Aig, AigLit, DffControlFactoring, TechLibrary};
use siloom_ir::{NetId, Netlist, Signal};
use std::collections::{BTreeMap, BTreeSet};

/// A flip-flop as a state bit: what it holds at power-up and what it loads.
struct Register {
    negedge: bool,
    init: bool,
    clock: AigLit,
    /// Value and condition of an asynchronous clear or preset.
    async_reset: Option<(bool, AigLit)>,
    next: NextState,
}

/// Value loaded at the active edge. The two differ only for a flip-flop with an
/// enable and a synchronous reset whose priority the library leaves open; a
/// proof must then hold for both orders.
struct NextState {
    reset_first: AigLit,
    enable_first: AigLit,
}

impl From<AigLit> for NextState {
    fn from(next: AigLit) -> Self {
        Self {
            reset_first: next,
            enable_first: next,
        }
    }
}

/// One netlist lowered into the shared graph.
struct Side<'a> {
    circuit: &'a Circuit,
    nets: BTreeMap<NetId, AigLit>,
}

impl Side<'_> {
    fn pin(&self, cell: &str, pin: &str) -> Result<AigLit, String> {
        let key = Pin::Flop(cell.to_owned(), pin.to_owned());
        let signal = self
            .circuit
            .outputs
            .get(&key)
            .copied()
            .or_else(|| self.circuit.inputs.get(&key).map(|&n| Signal::Net(n)))
            .ok_or_else(|| format!("{key} is not connected"))?;
        signal_lit(signal, &self.nets).map_err(|e| format!("{key}: {e}"))
    }

    /// The state-bit model of `name`, or `None` for a cell that is only
    /// compared pin by pin (a box, latch or target-specific flip-flop).
    fn register(
        &self,
        aig: &mut Aig,
        name: &str,
        lib: &TechLibrary,
    ) -> Result<Option<Register>, String> {
        let Some((dff, init)) = state_bit(&self.circuit.flops[name], lib) else {
            return Ok(None);
        };
        let q = self.pin(name, "Q")?;
        let d = self.pin(name, "D")?;
        let enable = dff.enable.then(|| self.pin(name, "CE")).transpose()?;
        let loaded = enable.map_or(d, |ce| aig.add_mux(ce, d, q));
        let reset = match (dff.reset.port(), dff.reset.value()) {
            (Some(port), Some(value)) => Some((value, self.pin(name, port)?)),
            _ => None,
        };
        let (async_reset, next) = match reset {
            Some(r) if dff.reset.is_async() => (Some(r), loaded.into()),
            None => (None, loaded.into()),
            Some((value, asserted)) => {
                let value = constant(value);
                let reset_first = aig.add_mux(asserted, value, loaded);
                let enable_first = match enable {
                    Some(ce) if lib.dff_control_factoring == DffControlFactoring::Unsupported => {
                        let gated = aig.add_mux(asserted, value, d);
                        aig.add_mux(ce, gated, q)
                    }
                    _ => reset_first,
                };
                (
                    None,
                    NextState {
                        reset_first,
                        enable_first,
                    },
                )
            }
        };
        Ok(Some(Register {
            negedge: dff.negedge,
            init,
            clock: self.pin(name, "CLK")?,
            async_reset,
            next,
        }))
    }
}

fn constant(value: bool) -> AigLit {
    if value { AigLit::TRUE } else { AigLit::FALSE }
}

/// Generic flip-flop with a known power-up value and no extra configuration.
fn state_bit(spec: &FlopSpec, lib: &TechLibrary) -> Option<(GenericDff, bool)> {
    let dff = GenericDff::parse(&spec.kind)?;
    let configured = spec.params.keys().any(|k| k != "INIT") || spec.attrs.contains_key("LATCH");
    let init = power_up_value(spec.params.get("INIT").map(String::as_str), dff, lib)?;
    (!configured).then_some((dff, init))
}

/// Require `a == b ^ inverted` as state bits.
fn same_state(
    what: &str,
    a: &Register,
    b: &Register,
    inverted: bool,
    out: &mut Vec<Obligation>,
) -> Result<(), String> {
    let flip = |l: AigLit| if inverted { l.inv() } else { l };
    let mut equal = |part: &str, reference: AigLit, candidate: AigLit| {
        out.push(Obligation {
            what: format!("{what} {part}"),
            reference,
            candidate,
        });
    };
    if a.negedge != b.negedge {
        return Err(format!("{what} clock edge changed"));
    }
    if a.init != b.init ^ inverted {
        return Err(format!("{what} power-up value changed"));
    }
    match (a.async_reset, b.async_reset) {
        (None, None) => {}
        (Some((va, la)), Some((vb, lb))) if va == vb ^ inverted => {
            equal("asynchronous reset", la, lb);
        }
        _ => return Err(format!("{what} asynchronous reset changed")),
    }
    equal("clock", a.clock, b.clock);
    equal("next state", a.next.reset_first, flip(b.next.reset_first));
    equal("next state", a.next.enable_first, flip(b.next.enable_first));
    Ok(())
}

/// Require register `a` to start at `value` and never leave it.
fn stays_at(
    what: &str,
    a: &Register,
    value: bool,
    out: &mut Vec<Obligation>,
) -> Result<(), String> {
    if a.init != value || a.async_reset.is_some_and(|(v, _)| v != value) {
        return Err(format!("`{what}` does not start and reset to {value}"));
    }
    for next in [a.next.reset_first, a.next.enable_first] {
        out.push(Obligation {
            what: format!("{what} next state"),
            reference: next,
            candidate: constant(value),
        });
    }
    Ok(())
}

/// What the members of a [`RegisterClass`] read as during the proof.
enum ClassValue {
    Constant(bool),
    /// A member that the candidate still has; it is never inverted.
    Register(String),
}

struct Class {
    value: ClassValue,
    /// Members, and whether each one is the complement of `value`.
    members: BTreeMap<String, bool>,
}

impl Class {
    fn new(
        class: RegisterClass,
        before: &Circuit,
        after: &Circuit,
        lib: &TechLibrary,
    ) -> Result<Self, String> {
        let RegisterClass { constant, members } = class;
        if let Some(name) = members.keys().find(|n| {
            let spec = before.flops.get(*n);
            spec.is_none_or(|s| state_bit(s, lib).is_none())
        }) {
            return Err(format!("`{name}` is not a plain flip-flop"));
        }
        if let Some(value) = constant {
            return Ok(Self {
                value: ClassValue::Constant(value),
                members,
            });
        }
        let kept = members.iter().find(|(n, _)| after.flops.contains_key(*n));
        let Some((name, &inverted)) = kept else {
            let names: Vec<_> = members.into_keys().collect();
            return Err(format!("all of {names:?} were removed"));
        };
        Ok(Self {
            value: ClassValue::Register(name.clone()),
            members: members
                .into_iter()
                .map(|(n, i)| (n, i ^ inverted))
                .collect(),
        })
    }
}

fn q_pin(name: &str) -> Pin {
    Pin::Flop(name.to_owned(), "Q".to_owned())
}

/// `Ok(None)` when equivalent, `Ok(Some(details))` when proven different, and
/// `Err(reason)` when neither could be established.
pub(super) fn check(
    reference: &Netlist,
    candidate: &Netlist,
    facts: &RegisterMap,
    budget: u64,
    lib: &TechLibrary,
) -> Result<Option<String>, String> {
    let before = Circuit::read(reference, lib).map_err(|e| format!("reference: {e}"))?;
    let after = Circuit::read(candidate, lib).map_err(|e| format!("candidate: {e}"))?;

    // Top ports must match, and every cell of the candidate must be an original one.
    let ports = |nl: &Netlist| -> Vec<_> {
        let port = |p: &siloom_ir::TopPort| (p.name.clone(), p.dir, p.range);
        nl.top_ports.iter().map(port).collect()
    };
    if ports(reference) != ports(candidate) {
        return Err("top ports do not match".into());
    }
    let is_top = |pin: &&Pin| matches!(pin, Pin::Top(..));
    if before
        .inputs
        .keys()
        .filter(is_top)
        .ne(after.inputs.keys().filter(is_top))
        || before
            .outputs
            .keys()
            .filter(is_top)
            .ne(after.outputs.keys().filter(is_top))
    {
        return Err("top ports do not match".into());
    }
    if let Some(name) = after.flops.keys().find(|n| !before.flops.contains_key(*n)) {
        return Err(format!("`{name}` does not exist in the reference"));
    }
    let aliases = before.aliases();
    if after
        .aliases()
        .iter()
        .any(|(pin, first)| aliases.get(pin) != Some(first))
    {
        return Err("primary or sequential boundaries do not match".into());
    }

    // The hypothesis: every register reads as its class value.
    let classes = facts
        .classes()?
        .into_iter()
        .map(|c| Class::new(c, &before, &after, lib))
        .collect::<Result<Vec<_>, String>>()?;
    let claimed: BTreeSet<&String> = classes.iter().flat_map(|c| c.members.keys()).collect();
    if let Some(name) = before
        .flops
        .keys()
        .find(|n| !after.flops.contains_key(*n) && !claimed.contains(n))
    {
        return Err(format!("`{name}` was removed without a recorded reason"));
    }
    let mut aig = Aig::default();
    let mut inputs = Inputs::new(&mut aig, &aliases);
    for class in &classes {
        let value = match &class.value {
            ClassValue::Constant(v) => constant(*v),
            ClassValue::Register(name) => inputs.by_pin[&q_pin(name)],
        };
        for (name, &inverted) in &class.members {
            let (pin, _) = before
                .inputs
                .get_key_value(&q_pin(name))
                .ok_or_else(|| format!("`{name}` has no output"))?;
            let lit = if inverted { value.inv() } else { value };
            inputs.by_pin.insert(pin, lit);
        }
    }

    let before = Side {
        nets: before
            .lower(&mut aig, reference.nets.len(), |pin| inputs.by_pin[pin])
            .map_err(|e| format!("reference: {e}"))?,
        circuit: &before,
    };
    let after = Side {
        nets: after
            .lower(&mut aig, candidate.nets.len(), |pin| inputs.by_pin[pin])
            .map_err(|e| format!("candidate: {e}"))?,
        circuit: &after,
    };

    let mut obligations = Vec::new();
    for (pin, &a) in before.circuit.outputs.iter().filter(|(p, _)| is_top(p)) {
        obligations.push(Obligation {
            what: pin.to_string(),
            reference: signal_lit(a, &before.nets).map_err(|e| format!("reference: {e}"))?,
            candidate: signal_lit(after.circuit.outputs[pin], &after.nets)
                .map_err(|e| format!("candidate: {e}"))?,
        });
    }
    for (name, spec) in &after.circuit.flops {
        let old = &before.circuit.flops[name];
        match (
            before.register(&mut aig, name, lib)?,
            after.register(&mut aig, name, lib)?,
        ) {
            (Some(a), Some(b)) if old.attrs == spec.attrs => {
                same_state(name, &a, &b, false, &mut obligations)?;
            }
            (None, None) if old == spec => pin_by_pin(name, &before, &after, &mut obligations)?,
            _ => return Err(format!("`{name}` changed configuration")),
        }
    }
    for class in &classes {
        for (name, &inverted) in &class.members {
            let register = before
                .register(&mut aig, name, lib)?
                .ok_or_else(|| format!("`{name}` is not a plain flip-flop"))?;
            match &class.value {
                ClassValue::Constant(value) => {
                    stays_at(name, &register, value ^ inverted, &mut obligations)?;
                }
                ClassValue::Register(into) if into == name => {}
                ClassValue::Register(into) => {
                    let kept = before
                        .register(&mut aig, into, lib)?
                        .ok_or_else(|| format!("`{into}` is not a plain flip-flop"))?;
                    same_state(name, &register, &kept, inverted, &mut obligations)?;
                }
            }
        }
    }
    discharge(&aig, &inputs, &obligations, budget)
}

/// Cells that are not state bits keep their configuration and every input.
fn pin_by_pin(
    name: &str,
    before: &Side<'_>,
    after: &Side<'_>,
    out: &mut Vec<Obligation>,
) -> Result<(), String> {
    let first = Pin::Flop(name.to_owned(), String::new());
    let pins = |side: &Side<'_>| -> Vec<Pin> {
        let own = |p: &&Pin| matches!(p, Pin::Flop(cell, _) if cell == name);
        let from_first = side.circuit.outputs.range(first.clone()..);
        from_first
            .map(|(pin, _)| pin)
            .take_while(own)
            .cloned()
            .collect()
    };
    let expected = pins(before);
    if expected != pins(after) {
        return Err(format!("`{name}` has different input pins"));
    }
    for pin in expected {
        let Pin::Flop(cell, port) = &pin else {
            continue;
        };
        out.push(Obligation {
            what: pin.to_string(),
            reference: before.pin(cell, port)?,
            candidate: after.pin(cell, port)?,
        });
    }
    Ok(())
}
