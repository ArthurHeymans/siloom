//! What one step of a model is.

use std::collections::BTreeSet;

use svlang::netlist::{ClockSpec, Edge, Netlist, ValueId, ValueKind};

use crate::FrontendError;

/// Whether a step has to be half a clock cycle: because something works on
/// each edge, or because something reads the clock as if it were data. If a
/// step is a whole cycle, a clock has no value in it.
///
/// It is an error if a register reads its own clock. What it gets is for the
/// wires to decide. Only the first `registers` states are registers, the others
/// belong to checks.
pub(crate) fn needs_half_cycles(nl: &Netlist, registers: usize) -> Result<bool, FrontendError> {
    let clocks = nl.states.iter().filter_map(|state| state.clock);
    let clocks = clocks
        .chain(nl.checks.iter().filter_map(|check| check.clock))
        .chain(nl.sampled.iter().filter_map(|node| node.clock));
    let writes = || {
        nl.memories
            .iter()
            .flat_map(|m| m.writes.iter().map(move |w| (m, w)))
    };
    let clocks = clocks.chain(writes().filter_map(|(_, write)| write.clock));
    let (rising, falling): (Vec<ClockSpec>, Vec<ClockSpec>) =
        clocks.partition(|clock| clock.edge == Edge::Posedge);
    let has_both_edges = !rising.is_empty() && !falling.is_empty();
    let clocks: BTreeSet<u32> = (rising.iter().chain(&falling))
        .map(|clock| clock.signal.0)
        .collect();
    let mut follows = vec![false; nl.values.len()];
    for (i, value) in nl.values.iter().enumerate() {
        let of = |v: &ValueId| clocks.contains(&v.0) || follows[v.0 as usize];
        follows[i] = match &value.kind {
            ValueKind::Op { args, .. } => args.iter().any(of),
            ValueKind::MemRead { addr, .. } => of(addr),
            // What was sampled no longer changes with the clock.
            ValueKind::Sampled(_)
            | ValueKind::Input(_)
            | ValueKind::Const(_)
            | ValueKind::StateOut(_)
            | ValueKind::Undriven(_) => false,
        };
    }
    let of = |v: ValueId| clocks.contains(&v.0) || follows[v.0 as usize];
    let raced = nl.states[..registers].iter().find(|state| {
        let reset = state
            .async_reset
            .is_some_and(|r| of(r.signal) || of(r.value));
        state.clock.is_some() && (of(state.next) || reset)
    });
    let raced = raced.map(|state| &state.name);
    let raced = raced.or_else(|| {
        let mut writes = writes();
        writes
            .find(|(_, w)| w.clock.is_some() && (of(w.addr) || of(w.data) || of(w.enable)))
            .map(|(memory, _)| &memory.name)
    });
    if let Some(name) = raced {
        return Err(FrontendError::Unsupported(format!(
            "the input of register `{name}` changes with its clock"
        )));
    }
    Ok(has_both_edges
        || follows.contains(&true)
        || nl.outputs.iter().any(|port| of(port.value))
        || nl
            .sampled
            .iter()
            .any(|node| of(node.expr) || node.gate.is_some_and(of))
        || nl
            .checks
            .iter()
            .any(|check| of(check.enable) || of(check.expr))
        || nl
            .states
            .iter()
            .any(|state| of(state.next) || state.latch_enable.is_some_and(of)))
}
