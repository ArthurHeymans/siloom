//! The bit-level transition system that the engine works on.

use std::collections::{BTreeMap, BTreeSet};

use rustc_hash::FxHashMap;
use siloom_frontend::{CheckedRtl, Trust};
use svlang::BitState;
use svlang::aiger::{self, Aig, Init, Lit};
use svlang::btor2;
use svlang::netlist::{
    Check, CheckKind, ClockSpec, Edge, FreeKind, Netlist, TraceSignal, ValueKind,
};
use svlang::semantic::Loc;

use crate::between::Between;
use crate::known::determined;
use crate::{PowerUp, ProveError};

/// What it means that a target's `bad` literal can become true.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Role {
    /// The specification asserts it: the literal must never be true.
    Promise,
    /// The drivers of a bus agree. Always checked; nobody has to say it.
    BusAgrees,
    /// The design assumes it about the logic around it, so it must hold.
    CallerDuty,
    /// The design or a hint file asserts it. Used as a lemma once proved.
    Hint,
    /// The specification covers it: the literal must be reachable.
    Scenario,
    /// The trigger of a promise. Must be reachable, or the promise is empty.
    Trigger,
    /// The design or a hint file covers it. Reported, never required.
    Probe,
}

impl Role {
    /// Must hold for the claim to be proved.
    pub fn is_required(self) -> bool {
        matches!(self, Self::Promise | Self::BusAgrees | Self::CallerDuty)
    }

    /// Must be reachable for the claim to mean anything.
    pub fn is_witness(self) -> bool {
        matches!(self, Self::Scenario | Self::Trigger)
    }

    /// Asks whether something can happen, instead of claiming that it cannot.
    pub fn is_cover(self) -> bool {
        self.is_witness() || self == Self::Probe
    }
}

/// One literal whose reachability is the question.
#[derive(Debug, Clone)]
pub(crate) struct Target {
    pub(crate) name: String,
    pub(crate) role: Role,
    pub(crate) source: String,
    /// What the check is about, in the design as written.
    pub(crate) event: Lit,
    /// The event, and whatever else has to be true for it to count.
    pub(crate) bad: Lit,
}

/// A named signal, least significant bit first.
#[derive(Debug, Clone)]
pub(crate) struct Signal {
    pub(crate) name: String,
    pub(crate) source: String,
    /// Declared in the design, not in the specification.
    pub(crate) of_design: bool,
    /// Holds state, as opposed to following from it.
    pub(crate) register: bool,
    pub(crate) bits: Vec<Lit>,
}

/// A register of the design under proof.
#[derive(Debug, Clone)]
pub(crate) struct Register {
    pub(crate) name: String,
    pub(crate) source: String,
    pub(crate) of_design: bool,
    pub(crate) bits: Vec<Lit>,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Clock {
    /// The top-level input that it is, unless the design computes it.
    pub(crate) input: Option<String>,
    pub(crate) rising: bool,
}

impl std::fmt::Display for Clock {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let edge = if self.rising { "posedge" } else { "negedge" };
        match &self.input {
            Some(input) => write!(f, "{edge} {input}"),
            None => write!(f, "{edge} of a computed clock"),
        }
    }
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Model {
    pub(crate) top: String,
    pub(crate) aig: Aig,
    pub(crate) targets: Vec<Target>,
    /// `(name, source)` of every assumption the specification makes.
    pub(crate) assumptions: Vec<(String, String)>,
    pub(crate) signals: Vec<Signal>,
    pub(crate) registers: Vec<Register>,
    pub(crate) between: Between,
    /// Top-level ports by name.
    pub(crate) inputs: BTreeMap<String, Vec<Lit>>,
    pub(crate) outputs: BTreeMap<String, Vec<Lit>>,
    /// The inputs of `aig` that something outside of the design chooses. The
    /// others stand for what is unknown: undriven signals and X.
    pub(crate) chosen: BTreeSet<Lit>,
    pub(crate) steps_per_cycle: u32,
    /// What the registers work on.
    pub(crate) clocks: BTreeSet<Clock>,
}

const TRIGGER: &str = ":precondition";

impl Model {
    /// With `both_edges`, a step is half a clock cycle even if nothing works on
    /// the other edge, and the clock has its real value in each.
    pub(crate) fn new(
        rtl: CheckedRtl,
        power_up: PowerUp,
        both_edges: bool,
    ) -> Result<Self, ProveError> {
        let CheckedRtl {
            mut netlist,
            trust,
            spec,
            ..
        } = rtl;
        name_every_promise(&netlist, &trust)?;

        let promises: Vec<String> = netlist
            .checks
            .iter()
            .zip(&trust)
            .filter(|(c, t)| c.kind == CheckKind::Assert && **t == Trust::Spec)
            .filter_map(|(c, _)| c.label.clone())
            .collect();
        let mut roles = Vec::new();
        let mut assumptions = Vec::new();
        for (check, trust) in netlist.checks.iter_mut().zip(&trust) {
            let name = check.label.take().unwrap_or_default();
            let source = source(&netlist.files, check);
            let role = match (check.kind, trust) {
                (CheckKind::Assume, Trust::Spec) => {
                    assumptions.push((name, source));
                    roles.push(None);
                    continue;
                }
                (CheckKind::Assert, Trust::Spec) => Role::Promise,
                (_, Trust::Bus) => Role::BusAgrees,
                (CheckKind::Assert, Trust::Design) => Role::Hint,
                (CheckKind::Assume, Trust::Design) => {
                    check.kind = CheckKind::Assert;
                    Role::CallerDuty
                }
                (CheckKind::Cover, _) => match name.strip_suffix(TRIGGER) {
                    Some(of) if promises.iter().any(|p| p == of) => Role::Trigger,
                    Some(_) => {
                        // Triggers of hints: a hint that never fires is
                        // useless, not misleading.
                        roles.push(None);
                        check.label = Some("unused".into());
                        continue;
                    }
                    None if *trust == Trust::Spec => Role::Scenario,
                    None => Role::Probe,
                },
            };
            check.label = Some(format!("k{}", roles.len()));
            roles.push(Some((name, role, source)));
        }

        let clock = netlist.states.iter().find_map(|state| state.clock);
        let clock = clock.or_else(|| netlist.checks.iter().find_map(|check| check.clock));
        let clock = clock.or_else(|| netlist.sampled.iter().find_map(|node| node.clock));
        if let Some(clock) = clock.filter(|_| both_edges) {
            // A check on each edge, which nobody asks for.
            netlist
                .checks
                .extend([Edge::Posedge, Edge::Negedge].map(|edge| Check {
                    kind: CheckKind::Cover,
                    label: Some("unused".into()),
                    immediate: false,
                    enable: clock.signal,
                    expr: clock.signal,
                    clock: Some(ClockSpec { edge, ..clock }),
                    loc: Loc::default(),
                }));
        }

        // Named combinational nets are written as outputs; give each a name
        // that survives the trip whatever characters the source uses.
        let ports = netlist.outputs.iter().map(|port| TraceSignal {
            name: port.name.clone(),
            width: port.width,
            signed: port.signed,
            four_state: port.four_state,
            value: port.value,
            loc: port.loc,
        });
        let first_port = netlist.traces.len();
        let ports: Vec<TraceSignal> = ports.collect();
        netlist.traces.extend(ports);
        let at = |loc: &Loc| {
            let file = netlist.files.get(loc.file as usize);
            format!("{}:{}", file.map_or("<unknown>", String::as_str), loc.line)
        };
        let of_design: Vec<bool> = netlist
            .files
            .iter()
            .map(|file| !spec.iter().any(|p| p.display().to_string() == *file))
            .collect();
        let of_design = |loc: &Loc| of_design.get(loc.file as usize).copied().unwrap_or(true);
        let traces: Vec<(String, Loc, u32, ValueKind)> = netlist
            .traces
            .iter()
            .map(|t| {
                let kind = netlist.value(t.value).kind.clone();
                (t.name.clone(), t.loc, t.width, kind)
            })
            .collect();
        for (i, trace) in netlist.traces.iter_mut().enumerate() {
            trace.name = format!("s{i}");
        }

        // Hierarchical names have a dot. One without marks what nobody
        // chooses, here and in the names that the writer makes up.
        for (i, slice) in netlist.undriven.iter_mut().enumerate() {
            let is_free = match slice.free {
                FreeKind::Cut => true,
                // Only an attribute, which hardware does not know.
                FreeKind::AnySeq | FreeKind::AnyConst => {
                    let file = netlist.files.get(slice.loc.file as usize);
                    file.is_some_and(|f| spec.iter().any(|p| p.display().to_string() == *f))
                }
                FreeKind::Undriven => false,
            };
            if !is_free {
                slice.signal = format!("unknown{i}");
                slice.free = FreeKind::Undriven;
            }
        }

        let mut options = btor2::Options::default();
        options.covers = true;
        options.trace_outputs = true;
        options.both_edges = true;
        // Both defaults come from the environment.
        options.zero_init = power_up == PowerUp::Zero;
        options.x_is_zero = false;
        let written =
            btor2::write(&netlist, &options).map_err(|e| ProveError::Unsupported(e.to_string()))?;
        let mut aig = aiger::from_btor2(&written.btor2)
            .map_err(|e| ProveError::Unsupported(e.to_string()))?;
        if !aig.justice.is_empty() || !aig.fairness.is_empty() {
            return Err(ProveError::Unsupported(
                "properties without a deadline are not supported".into(),
            ));
        }

        restore_partial_init(&mut aig, &netlist)?;

        let mut targets = Vec::new();
        for (i, role) in roles.into_iter().enumerate() {
            let Some((name, role, source)) = role else {
                continue;
            };
            let label = format!("k{i}");
            let bad = aig.bad_names.iter().position(|n| *n == label);
            let bad = bad.ok_or_else(|| {
                ProveError::Unsupported(format!("`{name}` was lost while lowering the design"))
            })?;
            targets.push(Target {
                name,
                role,
                source,
                event: aig.bads[bad],
                bad: aig.bads[bad],
            });
        }

        let has_path = |lit: Lit| {
            let name = aig.names.get(&aiger::var(lit));
            name.is_some_and(|name| name.contains('.'))
        };
        let chosen: BTreeSet<Lit> = aig
            .inputs
            .iter()
            .copied()
            .filter(|&i| has_path(i))
            .collect();
        let from = aig.clone();
        require_known(&mut aig, &from, &chosen, |lit| lit, &mut targets);

        let named: FxHashMap<&str, Lit> = aig
            .names
            .iter()
            .map(|(&var, name)| (name.as_str(), var << 1))
            .collect();
        let word = |name: &str, width: u32| -> Option<Vec<Lit>> {
            if width == 1 {
                return named.get(name).map(|&l| vec![l]);
            }
            (0..width)
                .map(|bit| named.get(format!("{name}[{bit}]").as_str()).copied())
                .collect()
        };
        let nets: FxHashMap<&str, &Vec<Lit>> =
            aig.outputs.iter().map(|(n, b)| (n.as_str(), b)).collect();
        let mut signals: Vec<Option<Signal>> = traces
            .into_iter()
            .enumerate()
            .map(|(i, (name, loc, width, kind))| {
                let register = matches!(kind, ValueKind::StateOut(_));
                let bits = match kind {
                    ValueKind::Input(port) => word(
                        &format!("{}.{}", netlist.top, netlist.inputs[port].name),
                        width,
                    ),
                    ValueKind::StateOut(state) => {
                        word(&netlist.states[state.0 as usize].name, width)
                    }
                    _ => None,
                };
                let bits =
                    bits.or_else(|| nets.get(format!("s{i}").as_str()).map(|b| (*b).clone()));
                bits.map(|bits| Signal {
                    name,
                    source: at(&loc),
                    of_design: of_design(&loc),
                    register,
                    bits,
                })
            })
            .collect();
        let mut outputs = BTreeMap::new();
        for (port, signal) in netlist.outputs.iter().zip(signals.split_off(first_port)) {
            let signal = signal.ok_or_else(|| {
                ProveError::Unsupported(format!("output `{}` was lost in lowering", port.name))
            })?;
            outputs.insert(signal.name, signal.bits);
        }
        let inputs = netlist
            .inputs
            .iter()
            .filter_map(|port| {
                let bits = word(&format!("{}.{}", netlist.top, port.name), port.width)?;
                Some((port.name.clone(), bits))
            })
            .collect();
        let registers = netlist
            .states
            .iter()
            .filter(|state| state.name.contains('.'))
            .filter_map(|state| {
                Some(Register {
                    name: state.name.clone(),
                    source: at(&state.loc),
                    of_design: of_design(&state.loc),
                    bits: word(&state.name, state.width)?,
                })
            })
            .collect();
        let clocks = netlist.states.iter().filter_map(|state| state.clock);
        let clocks = clocks
            .chain(netlist.sampled.iter().filter_map(|node| node.clock))
            .map(|clock| Clock {
                input: match netlist.value(clock.signal).kind {
                    ValueKind::Input(port) => Some(netlist.inputs[port].name.clone()),
                    _ => None,
                },
                rising: clock.edge == Edge::Posedge,
            })
            .collect();
        Ok(Self {
            top: netlist.top.clone(),
            aig,
            targets,
            assumptions,
            signals: signals.into_iter().flatten().collect(),
            registers,
            between: Between::of(&netlist),
            inputs,
            outputs,
            chosen,
            steps_per_cycle: written.steps_per_cycle,
            clocks,
        })
    }
}

/// The model leaves out an initial value that has unknown bits. Put the known
/// ones back.
fn restore_partial_init(aig: &mut Aig, netlist: &Netlist) -> Result<(), ProveError> {
    for state in &netlist.states {
        let Some(init) = &state.init else {
            continue;
        };
        let known = |bit| match init.bit_state(bit) {
            BitState::Zero => Some(Init::Zero),
            BitState::One => Some(Init::One),
            BitState::X | BitState::Z => None,
        };
        if (0..state.width).all(|bit| known(bit).is_some()) {
            continue;
        }
        for bit in 0..state.width {
            let Some(value) = known(bit) else {
                continue;
            };
            let name = format!("{}[{bit}]", state.name);
            let latch = aig.latches.iter_mut().find(|latch| {
                let found = aig.names.get(&aiger::var(latch.lit));
                found.is_some_and(|found| *found == name)
            });
            let latch = latch.ok_or_else(|| {
                ProveError::Unsupported(format!("cannot set the initial value of `{name}`"))
            })?;
            latch.init = value;
        }
    }
    Ok(())
}

/// A scenario that only shows because a register powered up with a lucky value
/// says nothing about what the inputs can bring about. So a witness, whose
/// `bad` is still the plain event, also has to be determined by the inputs.
///
/// `copy` maps a literal of `from` to its place in `aig`, and `chosen` are the
/// inputs of `from` that have a known value.
pub(crate) fn require_known(
    aig: &mut Aig,
    from: &Aig,
    chosen: &BTreeSet<Lit>,
    copy: impl Fn(Lit) -> Lit,
    targets: &mut [Target],
) {
    if !targets.iter().any(|t| t.role.is_witness()) {
        return;
    }
    let known = determined(aig, from, copy, |input| chosen.contains(&input));
    for target in targets.iter_mut().filter(|t| t.role.is_witness()) {
        target.bad = aig.and(target.bad, known[aiger::var(target.event) as usize]);
    }
}

/// A report, and the search for empty promises, refer to checks by name.
fn name_every_promise(nl: &Netlist, trust: &[Trust]) -> Result<(), ProveError> {
    for (check, trust) in nl.checks.iter().zip(trust) {
        let label = check.label.as_deref().unwrap_or("");
        let leaf = label.rsplit('.').next().unwrap_or("");
        let generated = ["_assert_", "_assume_", "_cover_", "_restrict_"]
            .iter()
            .filter_map(|prefix| leaf.strip_prefix(prefix))
            .any(|rest| rest.starts_with(|c: char| c.is_ascii_digit()));
        if *trust == Trust::Spec && (leaf.is_empty() || generated) {
            return Err(ProveError::Unsupported(format!(
                "{}: give this check a name, for example `in_order: assert property (...)`",
                source(&nl.files, check)
            )));
        }
    }
    Ok(())
}

fn source(files: &[String], check: &Check) -> String {
    let (file, line) = check
        .loc
        .expansion
        .unwrap_or((check.loc.file, check.loc.line));
    format!(
        "{}:{line}",
        files.get(file as usize).map_or("<unknown>", String::as_str)
    )
}
