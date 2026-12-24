//! Two versions of a design side by side, fed with the same inputs.
//!
//! The question is whether an output of the new version ever differs from
//! the old one. A register without an initial value holds garbage after
//! power-up, and a version may differ in what garbage it shows. So the old
//! version is copied with a second literal per node that says whether its
//! value is *determined* by the inputs, as an X-propagating simulator would.
//! The new version must match wherever the old one is determined, for every
//! power-up state of its own.

use std::collections::BTreeMap;

use serde::Serialize;
use svlang::aiger::{self, Aig, FALSE, Init, Lit};

use crate::ProveError;
use crate::copy::{Comparison, Copy};
use crate::model::{Model, Role, Signal, Target};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    Input,
    Output,
}

impl std::fmt::Display for Direction {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Input => "input",
            Self::Output => "output",
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Version {
    Old,
    New,
}

/// A port that only one version has.
#[derive(Debug, Clone, Serialize)]
pub struct PortChange {
    pub name: String,
    pub direction: Direction,
    pub only_in: Version,
}

pub(crate) struct Pair {
    pub(crate) model: Model,
    /// Registers of the new version without a namesake in the old one.
    pub(crate) unpaired: Vec<String>,
    /// Ports that only one version has.
    pub(crate) port_changes: Vec<PortChange>,
}

/// Which differences count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Compare {
    /// Every one. Registers with the same name power up alike, which is fair:
    /// if the old version can do whatever the new one does, for some garbage
    /// in its registers, nothing has changed.
    Everything,
    /// Those where the inputs determine what the old version does. Each is a
    /// change, but there can be others.
    Determined,
}

pub(crate) fn pair(old: &Model, new: &Model, compare: Compare) -> Result<Pair, ProveError> {
    // One step of the model is one clock edge, whichever that is.
    if !old.clocks.is_empty() && !new.clocks.is_empty() && old.clocks != new.clocks {
        let list = |model: &Model| {
            let clocks: Vec<String> = model.clocks.iter().map(ToString::to_string).collect();
            clocks.join(" and ")
        };
        return Err(ProveError::Interface(format!(
            "registers worked on {} and now work on {}",
            list(old),
            list(new)
        )));
    }
    if old.clocks.union(&new.clocks).any(|c| c.input.is_none()) {
        return Err(ProveError::Interface(
            "registers work on a clock that the module computes, such as a gated or divided one"
                .into(),
        ));
    }
    let strip = |name: &str| name.split_once('.').map(|(_, rest)| rest.to_owned());
    if let Some(name) = old.between.difference(&new.between) {
        return Err(ProveError::Interface(format!(
            "`{name}` can change between two clock edges, where the model does not look, and does \
             so by another latch or asynchronous reset in each; if only the expression of the \
             reset was rewritten, compare with the old spelling"
        )));
    }
    let mut port_changes = Vec::new();
    for (direction, old, new) in [
        (Direction::Input, &old.inputs, &new.inputs),
        (Direction::Output, &old.outputs, &new.outputs),
    ] {
        for (name, bits) in old {
            match new.get(name) {
                Some(other) if other.len() == bits.len() => {}
                Some(other) => {
                    return Err(ProveError::Interface(format!(
                        "{direction} `{name}` had {} bits and now has {}",
                        bits.len(),
                        other.len()
                    )));
                }
                None => port_changes.push(PortChange {
                    name: name.clone(),
                    direction,
                    only_in: Version::Old,
                }),
            }
        }
        let only_new = new.keys().filter(|name| !old.contains_key(*name));
        port_changes.extend(only_new.map(|name| PortChange {
            name: name.clone(),
            direction,
            only_in: Version::New,
        }));
    }

    let mut aig = Aig::new();
    let mut to_old = BTreeMap::new();
    let mut to_new = BTreeMap::new();
    for (name, bits) in &old.inputs {
        let new_bits = new.inputs.get(name);
        for (i, &bit) in bits.iter().enumerate() {
            let input = aig.input();
            to_old.insert(bit, input);
            if let Some(new_bits) = new_bits {
                to_new.insert(new_bits[i], input);
            }
        }
    }
    let before = Copy::new(&mut aig, &old.aig, &to_old);
    let after = Copy::new(&mut aig, &new.aig, &to_new);
    let ports: Vec<Lit> = old.inputs.values().flatten().copied().collect();
    let both = Comparison::new(&mut aig, &old.aig, before, after, |i| ports.contains(&i));

    let differs = |aig: &mut Aig, a: Lit, b: Lit| match compare {
        Compare::Everything => aig.xor(both.old.lit(a), both.new.lit(b)),
        Compare::Determined => both.differs(aig, a, b),
    };

    let mut targets = Vec::new();
    for (name, bits) in &old.outputs {
        let Some(new_bits) = new.outputs.get(name) else {
            continue;
        };
        let differing = bits
            .iter()
            .zip(new_bits)
            .map(|(&a, &b)| differs(&mut aig, a, b))
            .collect::<Vec<_>>();
        let settled: Vec<Lit> = bits.iter().map(|&bit| both.is_known(bit)).collect();
        let any = aig.or_all(&differing);
        let all = aig.and_all(&settled);
        // Bit by bit, the proof is easier; together they give the promise.
        targets.extend(differing.iter().enumerate().map(|(i, &bad)| Target {
            name: format!("{name}[{i}]"),
            role: Role::Hint,
            source: String::new(),
            event: bad,
            bad,
        }));
        targets.push(Target {
            name: name.clone(),
            role: Role::Promise,
            source: String::new(),
            event: any,
            bad: any,
        });
        if compare == Compare::Determined {
            targets.push(Target {
                name: name.clone(),
                role: Role::Scenario,
                source: String::new(),
                event: all,
                bad: all,
            });
        }
    }

    // Registers with the same name probably do the same job. Every bit is a
    // guess that the engine keeps only if it proves it.
    let old_registers: BTreeMap<String, &Vec<Lit>> = old
        .registers
        .iter()
        .filter_map(|r| Some((strip(&r.name)?, &r.bits)))
        .collect();
    let mut unpaired = Vec::new();
    let mut alike = Vec::new();
    for register in &new.registers {
        let Some(name) = strip(&register.name) else {
            continue;
        };
        let Some(bits) = old_registers.get(&name) else {
            unpaired.push(name);
            continue;
        };
        for (i, (&a, &b)) in bits.iter().zip(&register.bits).enumerate() {
            let bad = differs(&mut aig, a, b);
            alike.push((a, aiger::neg(aig.xor(both.old.lit(a), both.new.lit(b)))));
            targets.push(Target {
                name: format!("{name}[{i}]"),
                role: Role::Hint,
                source: String::new(),
                event: bad,
                bad,
            });
        }
    }

    if compare == Compare::Everything {
        // Only garbage in the old version can be what it needs to be.
        let is_garbage = |lit: Lit| {
            let latch = old.aig.latches.iter().find(|l| l.lit == lit);
            latch.is_some_and(|l| l.init == Init::Free)
        };
        let first = aig.latch(Init::One);
        aig.set_next(first, FALSE);
        let alike: Vec<Lit> = alike
            .into_iter()
            .filter(|&(a, _)| is_garbage(a))
            .map(|(_, same)| same)
            .collect();
        let alike = aig.and_all(&alike);
        let at_first = aig.or(aiger::neg(first), alike);
        aig.constraints.push(at_first);
    }
    for (copy, model) in [(&both.old, old), (&both.new, new)] {
        let constraints = model.aig.constraints.iter().map(|&c| copy.lit(c));
        aig.constraints.extend(constraints);
    }
    let mut signals = Vec::new();
    for (version, copy, model) in [("old", &both.old, old), ("new", &both.new, new)] {
        signals.extend(model.signals.iter().filter_map(|signal| {
            Some(Signal {
                name: format!("{version}.{}", strip(&signal.name)?),
                source: signal.source.clone(),
                of_design: signal.of_design,
                register: signal.register,
                bits: signal.bits.iter().map(|&b| copy.lit(b)).collect(),
            })
        }));
    }
    Ok(Pair {
        model: Model {
            aig,
            targets,
            signals,
            steps_per_cycle: old.steps_per_cycle.max(new.steps_per_cycle),
            ..Model::default()
        },
        unpaired,
        port_changes,
    })
}
