//! Replay of a run on the design itself, without a solver.

use std::fmt::Write as _;

use serde::Serialize;
use svlang::aiger::{self, Init, Lit};

use crate::ProveError;
use crate::model::{Model, Signal};
use crate::unroll::{Run, Start};

/// Signal values per clock step.
#[derive(Debug, Clone, Serialize)]
pub struct Trace {
    pub steps: usize,
    pub signals: Vec<TraceSignal>,
}

#[derive(Debug, Clone, Serialize)]
pub struct TraceSignal {
    pub name: String,
    pub width: usize,
    /// Whether it holds state.
    pub register: bool,
    /// Hexadecimal, one per step.
    pub values: Vec<String>,
}

/// Simulate `run` and check that it starts in a legal state, respects every
/// assumption and makes `bad` true in its last step.
pub(crate) fn replay(
    model: &Model,
    run: &Run,
    start: Start,
    bad: Lit,
) -> Result<Trace, ProveError> {
    let aig = &model.aig;
    let mismatch = |what: &str| ProveError::Internal(format!("a run failed its replay: {what}"));
    if start == Start::PowerUp {
        let legal = aig
            .latches
            .iter()
            .zip(&run.state)
            .all(|(latch, &value)| match latch.init {
                Init::Zero => !value,
                Init::One => value,
                _ => true,
            });
        if !legal {
            return Err(mismatch("wrong start state"));
        }
    }
    let mut leaves = vec![false; aig.nodes.len()];
    for (latch, &value) in aig.latches.iter().zip(&run.state) {
        leaves[aiger::var(latch.lit) as usize] = value;
    }
    let mut signals: Vec<TraceSignal> = model
        .signals
        .iter()
        .map(|s| TraceSignal {
            name: s.name.clone(),
            width: s.bits.len(),
            register: s.register,
            values: Vec::with_capacity(run.inputs.len()),
        })
        .collect();
    let mut reached = false;
    for inputs in &run.inputs {
        for (&input, &value) in aig.inputs.iter().zip(inputs) {
            leaves[aiger::var(input) as usize] = value;
        }
        let values = aig.eval(|leaf| leaves[aiger::var(leaf) as usize]);
        if !aig.constraints.iter().all(|&c| aiger::lit_val(&values, c)) {
            return Err(mismatch("an assumption does not hold"));
        }
        for (out, signal) in signals.iter_mut().zip(&model.signals) {
            out.values.push(hex(signal, &values));
        }
        reached = aiger::lit_val(&values, bad);
        for latch in &aig.latches {
            leaves[aiger::var(latch.lit) as usize] = aiger::lit_val(&values, latch.next);
        }
    }
    if !reached {
        return Err(mismatch("the last step does not show the event"));
    }
    Ok(Trace {
        steps: run.inputs.len(),
        signals,
    })
}

fn hex(signal: &Signal, values: &[bool]) -> String {
    signal
        .bits
        .chunks(4)
        .rev()
        .map(|nibble| {
            let digit = nibble
                .iter()
                .enumerate()
                .map(|(i, &bit)| u32::from(aiger::lit_val(values, bit)) << i)
                .sum();
            char::from_digit(digit, 16).expect("four bits")
        })
        .collect()
}

impl Trace {
    /// The trace as a Value Change Dump. One step is 10 time units.
    pub fn to_vcd(&self) -> String {
        let mut out = String::from("$timescale 1ns $end\n");
        let mut scope: Vec<&str> = Vec::new();
        let mut order: Vec<usize> = (0..self.signals.len()).collect();
        order.sort_by_key(|&i| {
            let mut path: Vec<&str> = self.signals[i].name.split('.').collect();
            let leaf = path.pop();
            (path, leaf)
        });
        for i in order {
            let signal = &self.signals[i];
            let mut path: Vec<&str> = signal.name.split('.').collect();
            let leaf = path.pop().unwrap_or_default();
            let shared = scope.iter().zip(&path).take_while(|(a, b)| a == b).count();
            for _ in shared..scope.len() {
                out.push_str("$upscope $end\n");
            }
            for name in &path[shared..] {
                let _ = writeln!(out, "$scope module {name} $end");
            }
            scope = path;
            let _ = writeln!(out, "$var wire {} v{i} {leaf} $end", signal.width);
        }
        for _ in &scope {
            out.push_str("$upscope $end\n");
        }
        out.push_str("$enddefinitions $end\n");
        for step in 0..self.steps {
            let _ = writeln!(out, "#{}", step * 10);
            for (i, signal) in self.signals.iter().enumerate() {
                let value = &signal.values[step];
                if step > 0 && signal.values[step - 1] == *value {
                    continue;
                }
                let bits: String = value
                    .chars()
                    .filter_map(|c| c.to_digit(16))
                    .map(|d| format!("{d:04b}"))
                    .collect();
                let bits = &bits[bits.len() - signal.width..];
                if signal.width == 1 {
                    let _ = writeln!(out, "{bits}v{i}");
                } else {
                    let _ = writeln!(out, "b{bits} v{i}");
                }
            }
        }
        let _ = writeln!(out, "#{}", self.steps * 10);
        out
    }

    /// The signals declared directly in the instance `scope`.
    pub fn in_scope(&self, scope: &str) -> impl Iterator<Item = &TraceSignal> {
        self.signals
            .iter()
            .filter(move |s| is_directly_in(&s.name, scope))
    }
}

/// Whether the signal `name` is declared in the instance `scope` itself.
pub fn is_directly_in(name: &str, scope: &str) -> bool {
    name.strip_prefix(scope)
        .and_then(|rest| rest.strip_prefix('.'))
        .is_some_and(|leaf| !leaf.contains('.'))
}
