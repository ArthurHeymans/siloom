use crate::cone::{Gate, lower_gate, parse_gate, parse_lut, signal_lit, topological};
use crate::{Aig, AigLit, AigNode, EquivalenceOracle, EquivalenceResult};
use siloom_ir::{NetId, Netlist, PortDir, Signal};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

const TABLE_INPUT_LIMIT: usize = 14;

/// An exact combinational oracle. Known flip-flops cut the graph at Q; every
/// input pin (including D, clock, enable and reset) is an observable sink.
/// This does not claim sequential equivalence for changes to state elements.
#[derive(Clone, Copy, Debug)]
pub struct ConeEquivOracle {
    sat_step_budget: u64,
}

impl Default for ConeEquivOracle {
    fn default() -> Self {
        Self::new(10_000_000)
    }
}

impl ConeEquivOracle {
    /// Maximum SAT literal inspections and branching steps per verification,
    /// shared by all large cones. Exact small-cone simulation is not charged.
    pub const fn new(sat_step_budget: u64) -> Self {
        Self { sat_step_budget }
    }
}

impl EquivalenceOracle for ConeEquivOracle {
    fn check_combinational(&self, reference: &Netlist, candidate: &Netlist) -> EquivalenceResult {
        match check(reference, candidate, self.sat_step_budget) {
            Ok(None) => EquivalenceResult::Verified,
            Ok(Some(details)) => EquivalenceResult::Counterexample(details),
            Err(reason) => EquivalenceResult::NotVerified(reason),
        }
    }
}

#[derive(Clone, Debug, PartialOrd, Ord, PartialEq, Eq)]
enum Pin {
    Top(String, usize),
    Flop(String, String),
}

impl fmt::Display for Pin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Top(name, i) => write!(f, "{name}[{i}]"),
            Self::Flop(cell, pin) => write!(f, "{cell}.{pin}"),
        }
    }
}

#[derive(PartialEq, Eq)]
struct FlopSpec {
    kind: String,
    params: BTreeMap<String, String>,
    attrs: BTreeMap<String, String>,
}

#[derive(Default)]
struct Circuit {
    gates: Vec<Gate>,
    inputs: BTreeMap<Pin, NetId>,
    outputs: BTreeMap<Pin, Signal>,
    flops: BTreeMap<String, FlopSpec>,
}

impl Circuit {
    fn read(nl: &Netlist) -> Result<Self, String> {
        let mut model = Self::default();
        let mut names = BTreeSet::new();
        for port in &nl.top_ports {
            if !names.insert(&port.name) || port.bits.is_empty() {
                return Err(format!("duplicate or empty top port `{}`", port.name));
            }
            for (i, &bit) in port.bits.iter().enumerate() {
                let pin = Pin::Top(port.name.clone(), i);
                match (port.dir, bit) {
                    (PortDir::Input, Signal::Net(net)) => {
                        model.inputs.insert(pin, net);
                    }
                    (PortDir::Output, _) => {
                        model.outputs.insert(pin, bit);
                    }
                    _ => return Err(format!("unsupported top port `{pin}`")),
                }
            }
        }
        let mut drivers = vec![false; nl.nets.len()];
        for &net in model.inputs.values() {
            *drivers
                .get_mut(net.0 as usize)
                .ok_or("invalid top input net")? = true;
        }
        let add_driver = |drivers: &mut [bool], net: NetId| -> Result<(), String> {
            let driver = drivers
                .get_mut(net.0 as usize)
                .ok_or("invalid output net")?;
            if std::mem::replace(driver, true) {
                return Err(format!("multiple drivers on net {}", net.0));
            }
            Ok(())
        };
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            let gate = if let Some((_, lut)) = parse_lut(nl, cell)? {
                lut
            } else if is_flop(kind) {
                let spec = FlopSpec {
                    kind: kind.into(),
                    params: cell.params.clone(),
                    attrs: cell.attrs.clone(),
                };
                if model.flops.insert(cell.hier_name.clone(), spec).is_some() {
                    return Err(format!("duplicate flip-flop `{}`", cell.hier_name));
                }
                let mut names = BTreeSet::new();
                let (mut q, mut d, mut clk) = (false, false, false);
                let expected_clk = if kind.starts_with("SB_DFF") { "C" } else { "CLK" };
                for port in &cell.ports {
                    let name = nl.interner.resolve(port.port);
                    let pin = Pin::Flop(cell.hier_name.clone(), name.into());
                    if !names.insert(name) {
                        return Err(format!("duplicate flip-flop pin `{pin}`"));
                    }
                    match (port.dir, name, port.signal) {
                        (PortDir::Output, "Q", Signal::Net(net)) => {
                            add_driver(&mut drivers, net)?;
                            model.inputs.insert(pin, net);
                            q = true;
                        }
                        (PortDir::Input, name, sig) if name != "Q" => {
                            model.outputs.insert(pin, sig);
                            d |= name == "D";
                            clk |= name == expected_clk;
                        }
                        _ => return Err(format!("unsupported flip-flop pin `{pin}`")),
                    }
                }
                if !(d && q && clk) {
                    return Err(format!(
                        "flip-flop `{}` missing required D, Q, or {expected_clk} pin",
                        cell.hier_name
                    ));
                }
                continue;
            } else if cell.params.is_empty() {
                match kind {
                    "IBUF" | "OBUF" => parse_gate(nl, cell, &["I"], "O", 0b10)?,
                    "SB_CARRY" => parse_gate(nl, cell, &["I0", "I1", "CI"], "CO", 0xe8)?,
                    "VCC" => parse_gate(nl, cell, &[], "V", 1)?,
                    "GND" => parse_gate(nl, cell, &[], "G", 0)?,
                    _ => {
                        return Err(format!(
                            "unsupported primitive `{kind}` ({})",
                            cell.hier_name
                        ));
                    }
                }
            } else {
                return Err(format!(
                    "unsupported primitive or parameters `{kind}` ({})",
                    cell.hier_name
                ));
            };
            add_driver(&mut drivers, gate.output)?;
            model.gates.push(gate);
        }
        Ok(model)
    }

    fn lower(&self, aig: &mut Aig, net_count: usize) -> Result<Vec<AigLit>, String> {
        let mut nets = BTreeMap::new();
        for (i, &net) in self.inputs.values().enumerate() {
            nets.entry(net).or_insert_with(|| aig.add_pi(i as u32));
        }
        for i in topological(&self.gates, net_count)? {
            lower_gate(aig, &self.gates[i], &mut nets)?;
        }
        self.outputs
            .values()
            .map(|&sig| signal_lit(sig, &nets))
            .collect()
    }

    /// Maps each pin to the first matching pin's index, independently of IDs.
    fn aliases(&self) -> Vec<usize> {
        let mut seen = BTreeMap::new();
        self.inputs
            .values()
            .enumerate()
            .map(|(i, net)| *seen.entry(net).or_insert(i))
            .collect()
    }
}

fn is_flop(kind: &str) -> bool {
    if let Some(rest) = kind.strip_prefix("SB_DFF") {
        let rest = rest.strip_prefix('N').unwrap_or(rest);
        return matches!(
            rest,
            "" | "E" | "R" | "S" | "SR" | "SS" | "ER" | "ES" | "ESR" | "ESS"
        );
    }
    if let Some(rest) = kind.strip_prefix("DFF") {
        let rest = rest.strip_prefix('N').unwrap_or(rest);
        return matches!(
            rest,
            "" | "E" | "R" | "RE" | "S" | "SE" | "C" | "CE" | "P" | "PE"
        );
    }
    false
}

fn check(
    reference: &Netlist,
    candidate: &Netlist,
    mut budget: u64,
) -> Result<Option<String>, String> {
    let lhs = Circuit::read(reference).map_err(|e| format!("reference: {e}"))?;
    let rhs = Circuit::read(candidate).map_err(|e| format!("candidate: {e}"))?;
    if lhs.inputs.keys().ne(rhs.inputs.keys())
        || lhs.outputs.keys().ne(rhs.outputs.keys())
        || lhs.flops != rhs.flops
        || lhs.aliases() != rhs.aliases()
    {
        return Err("primary or sequential boundaries do not match".into());
    }
    let mut aig = Aig::default();
    let left = lhs
        .lower(&mut aig, reference.nets.len())
        .map_err(|e| format!("reference: {e}"))?;
    let right = rhs
        .lower(&mut aig, candidate.nets.len())
        .map_err(|e| format!("candidate: {e}"))?;
    let pin_names: Vec<_> = lhs.inputs.keys().collect();
    let aliases = lhs.aliases();
    for ((a, b), pin) in left.into_iter().zip(right).zip(lhs.outputs.keys()) {
        if a == b {
            continue;
        }
        let cone = Miter::new(&aig, a, b);
        let model = if cone.pis.len() <= TABLE_INPUT_LIMIT {
            cone.table_model()
        } else {
            cone.sat_model(&mut budget)
                .map_err(|()| format!("SAT budget exhausted at {pin}"))?
        };
        if let Some(model) = model {
            let bits: BTreeMap<_, _> = cone
                .pis
                .keys()
                .copied()
                .zip(model.iter().copied())
                .collect();
            let assignment = pin_names
                .iter()
                .zip(&aliases)
                .map(|(name, canonical)| {
                    let value = bits.get(&(*canonical as u32)).copied().unwrap_or(false);
                    format!("{name}={}", u8::from(value))
                })
                .collect::<Vec<_>>()
                .join(", ");
            let values = cone.eval(&model.into_iter().map(u64::from).collect::<Vec<_>>());
            return Ok(Some(format!(
                "{pin} differs: reference={}, candidate={}; inputs: {assignment}",
                values.0 & 1,
                values.1 & 1
            )));
        }
    }
    Ok(None)
}

// A compact topological union of the two output cones. PI slots are sorted
// by boundary identity, not by graph construction order.
struct Miter {
    nodes: Vec<AigNode>,
    lhs: AigLit,
    rhs: AigLit,
    pis: BTreeMap<u32, usize>,
}

impl Miter {
    fn new(aig: &Aig, a: AigLit, b: AigLit) -> Self {
        let mut reachable = BTreeSet::new();
        let mut stack = vec![a, b];
        while let Some(lit) = stack.pop() {
            let id = lit.node_index();
            if reachable.insert(id)
                && let AigNode::And(a, b) = aig.nodes()[id]
            {
                stack.extend([a, b]);
            }
        }
        let local: BTreeMap<_, _> = reachable
            .iter()
            .enumerate()
            .map(|(i, &id)| (id, i))
            .collect();
        let remap = |lit: AigLit| AigLit(((local[&lit.node_index()] as u32) << 1) | (lit.0 & 1));
        let mut pis = BTreeMap::new();
        let nodes = reachable
            .iter()
            .enumerate()
            .map(|(i, &id)| match aig.nodes()[id] {
                AigNode::And(a, b) => AigNode::And(remap(a), remap(b)),
                AigNode::Pi(pi) => {
                    pis.insert(pi, i);
                    AigNode::Pi(pi)
                }
                AigNode::Const0 => AigNode::Const0,
            })
            .collect();
        Self {
            nodes,
            lhs: remap(a),
            rhs: remap(b),
            pis,
        }
    }

    fn eval(&self, pi_values: &[u64]) -> (u64, u64) {
        let read = |values: &[u64], lit: AigLit| {
            values[lit.node_index()] ^ if lit.is_inverted() { u64::MAX } else { 0 }
        };
        let mut values = vec![0; self.nodes.len()];
        for (&i, &value) in self.pis.values().zip(pi_values) {
            values[i] = value;
        }
        for (i, node) in self.nodes.iter().enumerate() {
            if let AigNode::And(a, b) = *node {
                values[i] = read(&values, a) & read(&values, b);
            }
        }
        (read(&values, self.lhs), read(&values, self.rhs))
    }

    fn table_model(&self) -> Option<Vec<bool>> {
        const PATTERNS: [u64; 6] = [
            0xaaaa_aaaa_aaaa_aaaa,
            0xcccc_cccc_cccc_cccc,
            0xf0f0_f0f0_f0f0_f0f0,
            0xff00_ff00_ff00_ff00,
            0xffff_0000_ffff_0000,
            0xffff_ffff_0000_0000,
        ];
        let n = self.pis.len();
        let mut values = vec![0; n];
        for base in (0..1 << n).step_by(64) {
            for (i, v) in values.iter_mut().enumerate() {
                *v = if i < 6 {
                    PATTERNS[i]
                } else if base & (1 << i) != 0 {
                    u64::MAX
                } else {
                    0
                };
            }
            let (a, b) = self.eval(&values);
            let row = base + (a ^ b).trailing_zeros() as usize;
            if a != b && row < 1 << n {
                return Some((0..n).map(|i| row & (1 << i) != 0).collect());
            }
        }
        None
    }

    fn sat_model(&self, budget: &mut u64) -> Result<Option<Vec<bool>>, ()> {
        // Tseitin encoding of the AIG and a unit assertion that the two
        // outputs differ. Zero is reserved as the short-clause terminator.
        let lit = |lit: AigLit| {
            let var = (lit.node_index() + 1) as i32;
            if lit.is_inverted() { -var } else { var }
        };
        let a = lit(self.lhs);
        let b = lit(self.rhs);
        let mut clauses = vec![[a, b, 0], [-a, -b, 0]];
        for (i, node) in self.nodes.iter().enumerate() {
            let out = (i + 1) as i32;
            match *node {
                AigNode::And(a, b) => {
                    let a = lit(a);
                    let b = lit(b);
                    clauses.extend([[-out, a, 0], [-out, b, 0], [out, -a, -b]]);
                }
                AigNode::Const0 => clauses.push([-out, 0, 0]),
                AigNode::Pi(_) => {}
            }
        }
        dpll(&clauses, self.nodes.len(), budget).map(|model| {
            model.map(|assign| self.pis.values().map(|&i| assign[i + 1] > 0).collect())
        })
    }
}

// Bounded iterative DPLL. Frames record the trail length before a decision;
// conflicts undo exactly that suffix and try the other polarity once.
fn dpll(clauses: &[[i32; 3]], vars: usize, budget: &mut u64) -> Result<Option<Vec<i8>>, ()> {
    let mut values = vec![0; vars + 1];
    let mut trail = Vec::new();
    let mut frames: Vec<(usize, i32, bool)> = Vec::new();
    let assign = |values: &mut [i8], trail: &mut Vec<usize>, lit: i32| {
        let var = lit.unsigned_abs() as usize;
        values[var] = if lit > 0 { 1 } else { -1 };
        trail.push(var);
    };
    loop {
        let mut choice = None;
        let mut changed = false;
        let mut conflict = false;
        for clause in clauses {
            let mut open = 0;
            let mut next = 0;
            let mut satisfied = false;
            for &lit in clause.iter().take_while(|&&lit| lit != 0) {
                *budget = budget.checked_sub(1).ok_or(())?;
                let val = values[lit.unsigned_abs() as usize];
                if (val > 0 && lit > 0) || (val < 0 && lit < 0) {
                    satisfied = true;
                    break;
                }
                if val == 0 {
                    open += 1;
                    next = lit;
                }
            }
            if satisfied {
                continue;
            }
            if open == 0 {
                conflict = true;
                break;
            }
            if open == 1 {
                assign(&mut values, &mut trail, next);
                changed = true;
            } else if choice.is_none_or(|(size, _)| open < size) {
                choice = Some((open, next));
            }
        }
        if conflict {
            loop {
                let Some((len, lit, tried_both)) = frames.pop() else {
                    return Ok(None);
                };
                for var in trail.drain(len..) {
                    values[var] = 0;
                }
                if !tried_both {
                    *budget = budget.checked_sub(1).ok_or(())?;
                    frames.push((len, lit, true));
                    assign(&mut values, &mut trail, -lit);
                    break;
                }
            }
        } else if !changed {
            let Some((_, lit)) = choice else {
                return Ok(Some(values));
            };
            *budget = budget.checked_sub(1).ok_or(())?;
            frames.push((trail.len(), lit, false));
            assign(&mut values, &mut trail, lit);
        }
    }
}
