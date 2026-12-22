use crate::cone::{Gate, parse_gate, parse_lut, signal_lit, topological};
use crate::{Aig, AigLit, AigNode, EquivalenceResult, RegisterMap, TechLibrary};
use siloom_ir::{NetId, Netlist, PortDir, Signal};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

mod sequential;

const TABLE_INPUT_LIMIT: usize = 14;

/// An exact combinational oracle. Known flip-flops cut the graph at Q; every
/// input pin (including D, clock, enable and reset) is an observable sink.
/// Opaque boxes ([`TechLibrary::boxes`]) are cut the same way at every output.
/// This does not claim sequential equivalence for changes to state elements.
///
/// Internally the two netlists are first SAT-swept (simulation-guided merging
/// of proven-equivalent internal nodes), so differently structured adders and
/// re-encoded LUT networks reduce to small proofs; remaining output pairs are
/// decided by exhaustive simulation (up to 14 inputs) or a CDCL SAT solver.
#[derive(Clone, Debug)]
pub struct ConeEquivOracle {
    sat_step_budget: u64,
    library: TechLibrary,
}

impl Default for ConeEquivOracle {
    fn default() -> Self {
        Self::new(10_000_000)
    }
}

impl ConeEquivOracle {
    /// Maximum SAT clause visits and decisions per verification, shared by
    /// the internal-equivalence sweep and all large output cones. Exact
    /// small-cone simulation is not charged.
    pub fn new(sat_step_budget: u64) -> Self {
        Self {
            sat_step_budget,
            library: TechLibrary::generic(),
        }
    }

    pub fn with_library(mut self, library: TechLibrary) -> Self {
        self.library = library;
        self
    }

    pub fn check_combinational(
        &self,
        reference: &Netlist,
        candidate: &Netlist,
    ) -> EquivalenceResult {
        match check(reference, candidate, self.sat_step_budget, &self.library) {
            Ok(None) => EquivalenceResult::Verified,
            Ok(Some(details)) => EquivalenceResult::Counterexample(details),
            Err(reason) => EquivalenceResult::NotVerified(reason),
        }
    }

    /// Prove that `candidate` behaves like `reference` from power-up on, when
    /// passes may have removed registers and restructured their data and
    /// control logic, relying on the claims in `facts`.
    ///
    /// All claims form one induction hypothesis: each must hold at power-up,
    /// and assuming all of them, each register's next state, clock and
    /// asynchronous reset, every output and every box input must agree.
    pub fn check_sequential(
        &self,
        reference: &Netlist,
        candidate: &Netlist,
        facts: &RegisterMap,
    ) -> EquivalenceResult {
        match sequential::check(
            reference,
            candidate,
            facts,
            self.sat_step_budget,
            &self.library,
        ) {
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
    fn read(nl: &Netlist, lib: &TechLibrary) -> Result<Self, String> {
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
            let gate = if let Some((_, lut)) = parse_lut(nl, cell, lib)? {
                lut
            } else if let Some(expected_clk) = lib.match_flop_clk(kind) {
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
            } else if lib.is_box_kind(kind) {
                let spec = FlopSpec {
                    kind: kind.into(),
                    params: cell.params.clone(),
                    attrs: cell.attrs.clone(),
                };
                if model.flops.insert(cell.hier_name.clone(), spec).is_some() {
                    return Err(format!("duplicate boundary cell `{}`", cell.hier_name));
                }
                let mut names = BTreeSet::new();
                for port in &cell.ports {
                    let name = nl.interner.resolve(port.port);
                    let pin = Pin::Flop(cell.hier_name.clone(), name.into());
                    if !names.insert(name) {
                        return Err(format!("duplicate box pin `{pin}`"));
                    }
                    match (port.dir, port.signal) {
                        (PortDir::Output, Signal::Net(net)) => {
                            add_driver(&mut drivers, net)?;
                            model.inputs.insert(pin, net);
                        }
                        (PortDir::Input, sig) => {
                            model.outputs.insert(pin, sig);
                        }
                        _ => return Err(format!("unsupported box pin `{pin}`")),
                    }
                }
                continue;
            } else if cell.params.is_empty() {
                if let Some(comb) = lib.match_comb_cell(kind) {
                    parse_gate(nl, cell, comb.inputs, comb.output, comb.table)?
                } else {
                    return Err(format!(
                        "unsupported primitive `{kind}` ({})",
                        cell.hier_name
                    ));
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

    /// Literal of every net, given the literal of each input pin.
    fn lower(
        &self,
        aig: &mut Aig,
        net_count: usize,
        input_lit: impl Fn(&Pin) -> AigLit,
    ) -> Result<BTreeMap<NetId, AigLit>, String> {
        let mut nets: BTreeMap<NetId, AigLit> = self
            .inputs
            .iter()
            .map(|(pin, &net)| (net, input_lit(pin)))
            .collect();
        for i in topological(&self.gates, net_count)? {
            // Pin swaps change Shannon decomposition order. Sort by shared
            // AIG literal, moving the truth table axes with their pins, so
            // identical LUTs hash together before spending the SAT budget.
            let gate = &self.gates[i];
            let mut pins = gate
                .inputs
                .iter()
                .enumerate()
                .map(|(pin, &signal)| Ok((signal_lit(signal, &nets)?, pin)))
                .collect::<Result<Vec<_>, String>>()?;
            pins.sort_unstable();
            let mut table = 0u64;
            for row in 0..1usize << pins.len() {
                let mut old = 0;
                for (i, &(_, pin)) in pins.iter().enumerate() {
                    old |= ((row >> i) & 1) << pin;
                }
                table |= ((gate.table >> old) & 1) << row;
            }
            let inputs: Vec<_> = pins.into_iter().map(|(lit, _)| lit).collect();
            nets.insert(gate.output, aig.add_lut(&inputs, table));
        }
        Ok(nets)
    }

    /// Maps each input pin to the first pin on the same net, independently of IDs.
    fn aliases(&self) -> BTreeMap<&Pin, &Pin> {
        let mut seen = BTreeMap::new();
        self.inputs
            .iter()
            .map(|(pin, net)| (pin, *seen.entry(net).or_insert(pin)))
            .collect()
    }
}

/// Free variables of a proof: one AIG input per distinct input net, and the
/// pin names that share it.
#[derive(Default)]
struct Inputs<'a> {
    by_pin: BTreeMap<&'a Pin, AigLit>,
}

impl<'a> Inputs<'a> {
    fn new(aig: &mut Aig, aliases: &BTreeMap<&'a Pin, &'a Pin>) -> Self {
        let mut by_pin: BTreeMap<&Pin, AigLit> = BTreeMap::new();
        for (i, (&pin, &first)) in aliases.iter().enumerate() {
            let lit = match by_pin.get(first) {
                Some(&lit) => lit,
                None => aig.add_pi(i as u32),
            };
            by_pin.insert(pin, lit);
        }
        Self { by_pin }
    }

    fn describe(&self, aig: &Aig, model: &BTreeMap<u32, bool>) -> String {
        self.by_pin
            .iter()
            .map(|(pin, lit)| {
                let value = match aig.nodes()[lit.node_index()] {
                    AigNode::Pi(id) => model.get(&id).copied().unwrap_or(false),
                    _ => false,
                };
                format!("{pin}={}", u8::from(value ^ lit.is_inverted()))
            })
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// Two literals that must be equal for every input assignment.
struct Obligation {
    what: String,
    reference: AigLit,
    candidate: AigLit,
}

fn check(
    reference: &Netlist,
    candidate: &Netlist,
    budget: u64,
    lib: &TechLibrary,
) -> Result<Option<String>, String> {
    let lhs = Circuit::read(reference, lib).map_err(|e| format!("reference: {e}"))?;
    let rhs = Circuit::read(candidate, lib).map_err(|e| format!("candidate: {e}"))?;
    if lhs.inputs.keys().ne(rhs.inputs.keys())
        || lhs.outputs.keys().ne(rhs.outputs.keys())
        || lhs.flops != rhs.flops
        || lhs.aliases() != rhs.aliases()
    {
        return Err("primary or sequential boundaries do not match".into());
    }
    let mut aig = Aig::default();
    let inputs = Inputs::new(&mut aig, &lhs.aliases());
    let left = lhs
        .lower(&mut aig, reference.nets.len(), |pin| inputs.by_pin[pin])
        .map_err(|e| format!("reference: {e}"))?;
    let right = rhs
        .lower(&mut aig, candidate.nets.len(), |pin| inputs.by_pin[pin])
        .map_err(|e| format!("candidate: {e}"))?;
    let obligations = lhs
        .outputs
        .iter()
        .zip(rhs.outputs.values())
        .map(|((pin, &a), &b)| {
            Ok(Obligation {
                what: pin.to_string(),
                reference: signal_lit(a, &left).map_err(|e| format!("reference: {e}"))?,
                candidate: signal_lit(b, &right).map_err(|e| format!("candidate: {e}"))?,
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    discharge(&aig, &inputs, &obligations, budget)
}

/// Prove every obligation. Returns a counterexample for the first one that
/// fails, or an error when the SAT budget runs out.
fn discharge(
    raw: &Aig,
    inputs: &Inputs<'_>,
    obligations: &[Obligation],
    mut budget: u64,
) -> Result<Option<String>, String> {
    // Merge provably equivalent internal nodes first, so differently
    // structured but equivalent logic (adders, re-encoded LUTs) collapses
    // into shared nodes and the per-output checks below become trivial.
    // The sweep may spend at most half of the budget, so the per-output
    // checks below can still find counterexamples.
    let mut sweep_budget = budget / 2;
    let sweep_start = sweep_budget;
    let (aig, map) = sat_sweep(raw, &mut sweep_budget);
    budget -= sweep_start - sweep_budget;
    for Obligation {
        what,
        reference,
        candidate,
    } in obligations
    {
        let (a, b) = (map_lit(&map, *reference), map_lit(&map, *candidate));
        if a == b {
            continue;
        }
        let cone = Miter::new(&aig, a, b);
        let model = if cone.pis.len() <= TABLE_INPUT_LIMIT {
            cone.table_model()
        } else {
            cone.sat_model(&mut budget)
                .map_err(|()| format!("SAT budget exhausted at {what}"))?
        };
        if let Some(model) = model {
            let bits: BTreeMap<_, _> = cone
                .pis
                .keys()
                .copied()
                .zip(model.iter().copied())
                .collect();
            let values = cone.eval(&model.into_iter().map(u64::from).collect::<Vec<_>>());
            return Ok(Some(format!(
                "{what} differs: reference={}, candidate={}; inputs: {}",
                values.0 & 1,
                values.1 & 1,
                inputs.describe(raw, &bits)
            )));
        }
    }
    Ok(None)
}

/// Random 64-bit simulation words per node used to find candidate
/// equivalences (512 patterns), before counterexample patterns are added.
const SIM_WORDS: usize = 8;
/// Step budget of a single local equivalence proof in [`sat_sweep`].
const SWEEP_PROOF_BUDGET: u64 = 50_000;
/// Sweep rounds; each round re-simulates with the counterexamples found by
/// the previous one, splitting candidate classes that random patterns missed
/// (e.g. comparators against constants that are almost never true).
const SWEEP_ROUNDS: usize = 8;
/// Counterexample patterns kept per round.
const SWEEP_MAX_CEX: usize = 512;

fn map_lit(map: &[AigLit], lit: AigLit) -> AigLit {
    AigLit(map[lit.node_index()].0 ^ (lit.0 & 1))
}

/// SAT sweeping: rebuild `aig` bottom-up, replacing every node that is
/// *proven* equivalent (or complementary) to an earlier node by that node.
/// Returns the new graph and the old-node -> new-literal map.
///
/// Candidates come from simulation; only proven pairs are merged, so the
/// result is always functionally identical to `aig`. Pairs not proven within
/// [`SWEEP_PROOF_BUDGET`] stay separate.
fn sat_sweep(aig: &Aig, budget: &mut u64) -> (Aig, Vec<AigLit>) {
    let nodes = aig.nodes();
    let mut patterns: Vec<BTreeMap<u32, bool>> = Vec::new();
    let mut seen: BTreeSet<BTreeMap<u32, bool>> = BTreeSet::new();
    for round in 0.. {
        let sims = simulate(nodes, &patterns);
        let (out, map, fresh) = sweep_once(nodes, &sims, budget, &mut seen);
        if fresh.is_empty() || round + 1 == SWEEP_ROUNDS || *budget == 0 {
            return (out, map);
        }
        patterns.extend(fresh);
    }
    unreachable!("the loop returns on its last round")
}

/// One sweep pass over `nodes` with simulation signatures `sims`. Also returns
/// new input patterns (not yet in `seen`) that distinguished candidate pairs
/// which turned out different.
fn sweep_once(
    nodes: &[AigNode],
    sims: &[Vec<u64>],
    budget: &mut u64,
    seen: &mut BTreeSet<BTreeMap<u32, bool>>,
) -> (Aig, Vec<AigLit>, Vec<BTreeMap<u32, bool>>) {
    let mut out = Aig::default();
    let mut map = vec![AigLit::FALSE; nodes.len()];
    let mut cex = Vec::new();
    // Simulation signature (normalized so pattern 0 is 0) -> representative.
    let mut classes: rustc_hash::FxHashMap<Vec<u64>, AigLit> = rustc_hash::FxHashMap::default();
    classes.insert(vec![0; sims[0].len()], AigLit::FALSE);
    for (i, node) in nodes.iter().enumerate() {
        let lit = match *node {
            AigNode::Const0 => AigLit::FALSE,
            AigNode::Pi(id) => out.add_pi(id),
            AigNode::And(a, b) => out.add_and(map_lit(&map, a), map_lit(&map, b)),
        };
        map[i] = lit;
        if lit.node_index() == 0 {
            continue;
        }
        let flip = sims[i][0] & 1 != 0;
        let key: Vec<u64> = sims[i].iter().map(|&w| if flip { !w } else { w }).collect();
        let normalized = AigLit(lit.0 ^ u32::from(flip));
        // Inputs only seed classes, so logic equal to an input can merge into it.
        if matches!(node, AigNode::Pi(_)) {
            classes.entry(key).or_insert(normalized);
            continue;
        }
        match classes.get(&key) {
            Some(&rep) if rep.node_index() == normalized.node_index() => {}
            Some(_) if *budget == 0 => {}
            Some(&rep) => match prove_equal(out.nodes(), normalized, rep, budget) {
                Proof::Equal => map[i] = AigLit(rep.0 ^ u32::from(flip)),
                Proof::Differs(pattern)
                    if cex.len() < SWEEP_MAX_CEX && seen.insert(pattern.clone()) =>
                {
                    cex.push(pattern);
                }
                Proof::Differs(_) | Proof::Unknown => {}
            },
            None => {
                classes.insert(key, normalized);
            }
        }
    }
    (out, map, cex)
}

/// Simulate every node on [`SIM_WORDS`] words of random patterns followed by
/// `patterns` (unassigned inputs read 0).
fn simulate(nodes: &[AigNode], patterns: &[BTreeMap<u32, bool>]) -> Vec<Vec<u64>> {
    let words = SIM_WORDS + patterns.len().div_ceil(64);
    let mut sims: Vec<Vec<u64>> = Vec::with_capacity(nodes.len());
    let read = |sims: &[Vec<u64>], lit: AigLit, w: usize| {
        let v = sims[lit.node_index()][w];
        if lit.is_inverted() { !v } else { v }
    };
    for node in nodes {
        let sim = match *node {
            AigNode::Const0 => vec![0; words],
            AigNode::Pi(id) => {
                // splitmix64 keyed by PI id, so a PI gets the same patterns
                // regardless of where it sits in the graph.
                let mut state = u64::from(id).wrapping_mul(0x9e37_79b9_7f4a_7c15);
                let mut sim: Vec<u64> = (0..SIM_WORDS)
                    .map(|_| {
                        state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
                        let mut z = state;
                        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
                        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
                        z ^ (z >> 31)
                    })
                    .collect();
                sim.resize(words, 0);
                for (k, pattern) in patterns.iter().enumerate() {
                    if pattern.get(&id).copied().unwrap_or(false) {
                        sim[SIM_WORDS + k / 64] |= 1 << (k % 64);
                    }
                }
                sim
            }
            AigNode::And(a, b) => (0..words)
                .map(|w| read(&sims, a, w) & read(&sims, b, w))
                .collect(),
        };
        sims.push(sim);
    }
    sims
}

/// Largest input support decided by exhaustive simulation instead of SAT,
/// like the per-output check ([`TABLE_INPUT_LIMIT`]; not charged to the budget).
const EXHAUSTIVE_INPUT_LIMIT: usize = TABLE_INPUT_LIMIT;

/// Compare `x` and `y` on every assignment of the primary inputs in their
/// cones (`local` maps each cone node to a dense index, in topological order).
fn exhaustive_check(
    nodes: &[AigNode],
    local: &BTreeMap<usize, usize>,
    x: AigLit,
    y: AigLit,
) -> Proof {
    const PATTERNS: [u64; 6] = [
        0xaaaa_aaaa_aaaa_aaaa,
        0xcccc_cccc_cccc_cccc,
        0xf0f0_f0f0_f0f0_f0f0,
        0xff00_ff00_ff00_ff00,
        0xffff_0000_ffff_0000,
        0xffff_ffff_0000_0000,
    ];
    let pis: Vec<(usize, u32)> = local
        .keys()
        .filter_map(|&id| match nodes[id] {
            AigNode::Pi(pi) => Some((id, pi)),
            _ => None,
        })
        .collect();
    let n = pis.len();
    let mut values = vec![0u64; local.len()];
    let read = |values: &[u64], l: AigLit| {
        let v = values[local[&l.node_index()]];
        if l.is_inverted() { !v } else { v }
    };
    for base in (0..1usize << n).step_by(64) {
        for (k, &(id, _)) in pis.iter().enumerate() {
            values[local[&id]] = if k < 6 {
                PATTERNS[k]
            } else if base & (1 << k) != 0 {
                u64::MAX
            } else {
                0
            };
        }
        for (&id, &i) in local {
            match nodes[id] {
                AigNode::And(a, b) => values[i] = read(&values, a) & read(&values, b),
                AigNode::Const0 => values[i] = 0,
                AigNode::Pi(_) => {}
            }
        }
        let diff = read(&values, x) ^ read(&values, y);
        let row = base + diff.trailing_zeros() as usize;
        if diff != 0 && row < 1 << n {
            return Proof::Differs(
                pis.iter()
                    .enumerate()
                    .map(|(k, &(_, pi))| (pi, row & (1 << k) != 0))
                    .collect(),
            );
        }
    }
    Proof::Equal
}

enum Proof {
    Equal,
    /// Input pattern (by PI id) on which the two nodes differ.
    Differs(BTreeMap<u32, bool>),
    Unknown,
}

/// Prove `x == y`: first with every node shared by both cones as a free
/// variable (cheap, but may fail on reconvergent logic), then exactly.
fn prove_equal(nodes: &[AigNode], x: AigLit, y: AigLit, budget: &mut u64) -> Proof {
    match prove_equal_cut(nodes, x, y, true, budget) {
        Proof::Equal => Proof::Equal,
        _ => prove_equal_cut(nodes, x, y, false, budget),
    }
}

/// Check `x == y` on the union of their cones. With `cut_shared`, nodes in
/// both cones are unconstrained: still sound for `Equal` (equal for every
/// value of the shared nodes implies equal for the values they take), but a
/// difference found that way may be spurious and is reported as `Unknown`.
fn prove_equal_cut(
    nodes: &[AigNode],
    x: AigLit,
    y: AigLit,
    cut_shared: bool,
    budget: &mut u64,
) -> Proof {
    let cone = |root: AigLit| {
        let mut seen = BTreeSet::new();
        let mut stack = vec![root.node_index()];
        while let Some(id) = stack.pop() {
            if seen.insert(id)
                && let AigNode::And(a, b) = nodes[id]
            {
                stack.extend([a.node_index(), b.node_index()]);
            }
        }
        seen
    };
    let (cx, cy) = (cone(x), cone(y));
    let is_shared = |id: usize| {
        cut_shared
            && cx.contains(&id)
            && cy.contains(&id)
            && id != x.node_index()
            && id != y.node_index()
    };
    // With the cut, shared nodes are leaves: nothing below them is encoded.
    let mut reach = BTreeSet::new();
    let mut stack = vec![x.node_index(), y.node_index()];
    while let Some(id) = stack.pop() {
        if reach.insert(id)
            && !is_shared(id)
            && let AigNode::And(a, b) = nodes[id]
        {
            stack.extend([a.node_index(), b.node_index()]);
        }
    }
    let local: BTreeMap<usize, usize> = reach.iter().enumerate().map(|(i, &id)| (id, i)).collect();
    let lit = |l: AigLit| {
        let var = (local[&l.node_index()] + 1) as i32;
        if l.is_inverted() { -var } else { var }
    };
    if !cut_shared {
        let support = local
            .keys()
            .filter(|&&id| matches!(nodes[id], AigNode::Pi(_)))
            .count();
        if support <= EXHAUSTIVE_INPUT_LIMIT {
            return exhaustive_check(nodes, &local, x, y);
        }
    }
    let (a, b) = (lit(x), lit(y));
    let mut clauses = vec![[a, b, 0], [-a, -b, 0]];
    for (&id, &i) in &local {
        let out = (i + 1) as i32;
        match nodes[id] {
            AigNode::Const0 => clauses.push([-out, 0, 0]),
            AigNode::And(l, r) if !is_shared(id) => {
                let (l, r) = (lit(l), lit(r));
                clauses.extend([[-out, l, 0], [-out, r, 0], [out, -l, -r]]);
            }
            // Shared nodes and PIs are unconstrained.
            _ => {}
        }
    }
    let refs: Vec<&[i32]> = clauses
        .iter()
        .map(|c| &c[..c.iter().position(|&l| l == 0).unwrap_or(3)])
        .collect();
    // Each proof may use at most SWEEP_PROOF_BUDGET of the caller's budget.
    let allowed = (*budget).min(SWEEP_PROOF_BUDGET);
    let mut left = allowed;
    let result = crate::sat::solve(local.len(), &refs, &mut left);
    *budget -= allowed - left;
    match result {
        Ok(None) => Proof::Equal,
        Ok(Some(model)) if !cut_shared => Proof::Differs(
            local
                .iter()
                .filter_map(|(&id, &i)| match nodes[id] {
                    AigNode::Pi(pi) => Some((pi, model[i + 1] > 0)),
                    _ => None,
                })
                .collect(),
        ),
        Ok(Some(_)) | Err(()) => Proof::Unknown,
    }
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
        let refs: Vec<&[i32]> = clauses
            .iter()
            .map(|c| &c[..c.iter().position(|&l| l == 0).unwrap_or(3)])
            .collect();
        crate::sat::solve(self.nodes.len(), &refs, budget).map(|model| {
            model.map(|assign| self.pis.values().map(|&i| assign[i + 1] > 0).collect())
        })
    }
}
