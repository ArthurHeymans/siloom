//! What happens between two clock edges, where the model does not look.

use std::collections::{BTreeMap, BTreeSet};

use sha2::{Digest, Sha256};
use svlang::netlist::{NetOp, Netlist, ValueId, ValueKind};

/// How a register can change without its clock.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Change {
    /// By an asynchronous reset: a hash of how it is made of inputs, and whether
    /// it is active high.
    Reset([u8; 32], bool),
    /// By the input of a latch.
    Latch,
}

/// The changes between two clock edges that a design can see.
#[derive(Debug, Clone, Default)]
pub(crate) struct Between {
    /// Of each register and latch, by its path below the top module.
    pub(crate) registers: BTreeMap<String, Option<Change>>,
    /// Of all registers and latches that an output depends on. Not how many
    /// there are of each: states can be encoded in another way.
    pub(crate) outputs: BTreeMap<String, BTreeSet<Option<Change>>>,
}

impl Between {
    pub(crate) fn of(netlist: &Netlist) -> Self {
        let changes: Vec<Option<Change>> = netlist
            .states
            .iter()
            .map(|state| match (state.latch_enable, state.async_reset) {
                (Some(_), _) => Some(Change::Latch),
                (None, Some(reset)) => {
                    let (made_of, inverted) = Shapes::default().of(netlist, reset.signal);
                    Some(Change::Reset(made_of, reset.active_high != inverted))
                }
                (None, None) => None,
            })
            .collect();
        let outputs = netlist.outputs.iter().map(|port| {
            let states = states_behind(netlist, port.value);
            let changes = states.iter().map(|&s| changes[s].clone());
            (port.name.clone(), changes.collect())
        });
        let registers = netlist.states.iter().zip(&changes).filter_map(|(s, c)| {
            let (_, name) = s.name.split_once('.')?;
            Some((name.to_owned(), c.clone()))
        });
        Self {
            registers: registers.collect(),
            outputs: outputs.collect(),
        }
    }

    /// The register or output that only one of the two versions changes, or
    /// each on its own occasion.
    pub(crate) fn difference(&self, new: &Self) -> Option<&str> {
        let registers = self.registers.iter();
        let registers = registers
            .filter(|(name, change)| new.registers.get(*name).is_some_and(|c| c != *change))
            .map(|(name, _)| name);
        // Those that only follow the clock count next to one that does not.
        let differ = |old: &BTreeSet<Option<Change>>, new: &BTreeSet<Option<Change>>| {
            old != new && old.union(new).any(Option::is_some)
        };
        let outputs = self.outputs.iter();
        let outputs = outputs
            .filter(|(name, changes)| new.outputs.get(*name).is_some_and(|c| differ(c, changes)))
            .map(|(name, _)| name);
        registers.chain(outputs).next().map(String::as_str)
    }
}

/// The hash of each value, and whether it is inverted.
#[derive(Default)]
struct Shapes(BTreeMap<u32, ([u8; 32], bool)>);

impl Shapes {
    /// Values with the same shape are the same function of the inputs. All
    /// registers count as one, as they have no names that last.
    fn of(&mut self, netlist: &Netlist, value: ValueId) -> ([u8; 32], bool) {
        if let Some(&known) = self.0.get(&value.0) {
            return known;
        }
        let node = netlist.value(value);
        let shape = match &node.kind {
            ValueKind::Op { op, args } => {
                let args: Vec<_> = args.iter().map(|&arg| self.of(netlist, arg)).collect();
                match (op, &args[..]) {
                    (NetOp::Not | NetOp::LogNot, &[(inner, inverted)]) if node.width == 1 => {
                        (inner, !inverted)
                    }
                    _ => (hash(&format!("{op:?} {} {args:?}", node.width)), false),
                }
            }
            ValueKind::Input(port) => (
                hash(&format!("input {}", netlist.inputs[*port].name)),
                false,
            ),
            ValueKind::Const(value) => (hash(&format!("{value:?}")), false),
            ValueKind::StateOut(_)
            | ValueKind::MemRead { .. }
            | ValueKind::Sampled(_)
            | ValueKind::Undriven(_) => (hash("register"), false),
        };
        self.0.insert(value.0, shape);
        shape
    }
}

fn hash(text: &str) -> [u8; 32] {
    Sha256::digest(text.as_bytes()).into()
}

/// The registers and latches that `value` depends on, also through others.
fn states_behind(netlist: &Netlist, value: ValueId) -> BTreeSet<usize> {
    let mut states = BTreeSet::new();
    let mut seen = BTreeSet::new();
    let mut open = vec![value];
    while let Some(value) = open.pop() {
        if !seen.insert(value.0) {
            continue;
        }
        match &netlist.value(value).kind {
            ValueKind::StateOut(id) => {
                let state = &netlist.states[id.0 as usize];
                states.insert(id.0 as usize);
                open.push(state.next);
                open.extend(state.latch_enable);
                let reset = state.async_reset.into_iter();
                open.extend(reset.flat_map(|reset| [reset.signal, reset.value]));
            }
            ValueKind::Op { args, .. } => open.extend(args),
            ValueKind::MemRead { addr, .. } => open.push(*addr),
            ValueKind::Sampled(node) => {
                let node = &netlist.sampled[*node];
                open.push(node.expr);
                open.extend(node.gate);
            }
            ValueKind::Input(_) | ValueKind::Const(_) | ValueKind::Undriven(_) => {}
        }
    }
    states
}
