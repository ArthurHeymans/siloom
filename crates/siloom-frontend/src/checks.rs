//! The design as a property checker sees it: the word-level netlist that
//! synthesis starts from, with its `assert`, `assume` and `cover` checks.
//!
//! The *specification* files state what is claimed; every other file is the
//! design under proof and may be written by somebody who wants the proof to
//! pass. [`elaborate_checks`] therefore records which checks the
//! specification makes ([`Trust`]), and refuses sources that let the design
//! change what the specification says or notice that it is being proved.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::path::{Path, PathBuf};

use svlang::netlist::{
    Check, CheckKind, ClockSpec, Edge, LowerConfig, Netlist, PropertyOptions, PropertyOutcome,
    SampledNode, State, UndrivenSlice, ValueId, ValueKind, ValueNode,
};
use svlang::semantic::elab_ir::SymbolKind;
use svlang::syntax::{Token, outline};
use svlang::{
    BoundExpr, BoundProperty, Compilation, Elaborated, ElaboratedDesign, ExprId, Instance, Loc,
    SampledKind, SvaClock, SvaEdge, SymbolId, SyntaxKind, TokenKind, Tree,
};

use crate::foreign_names::reject_foreign_names;
use crate::half_cycles::needs_half_cycles;
use crate::{
    FrontendError, FrontendOptions, SvArgs, args_driver, black_box_instances, elaborate_checked,
    expand_sv_args, lowered, parse_with_stubs, reject_inout_black_boxes, trivia,
};

/// Who makes a check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trust {
    /// The specification: written in one of its files and, for an
    /// assumption, directly in its top module.
    Spec,
    /// Nobody: every bus has a check that its drivers agree.
    Bus,
    /// The design or a hint. An assumption here is only a claim about the
    /// surrounding logic, so it has to be proved like an assertion.
    Design,
}

/// Word-level RTL with its checks, read exactly as synthesis reads it.
#[derive(Debug)]
pub struct CheckedRtl {
    pub netlist: Netlist,
    /// How many of `netlist.states` are in the source. The others were made to
    /// follow the checks.
    pub registers: usize,
    /// Whether a step has to be half a clock cycle, because something reads the
    /// clock like data or works on each edge.
    pub half_cycles: bool,
    /// The specification files, named as in `netlist.files`.
    pub spec: Vec<PathBuf>,
    /// Origin of each entry of `netlist.checks`.
    pub trust: Vec<Trust>,
    /// Command-line settings that change what is claimed (`param N=4`,
    /// `define FAST`), sorted.
    pub settings: Vec<String>,
    /// Module names kept as black boxes; their outputs can take any value.
    pub black_boxes: Vec<String>,
}

/// Elaborate the specification files `spec` together with the design that
/// `args` names (see [`elaborate_sv_args`](crate::elaborate_sv_args)) and the
/// modules that the files `hints` bind to it.
///
/// The top module is the one the specification defines, unless `opts.top` or
/// `args` name another of its modules. With an empty `spec` the design is
/// read on its own.
pub fn elaborate_checks<I, S>(
    spec: &[PathBuf],
    hints: &[PathBuf],
    args: I,
    opts: &FrontendOptions,
) -> Result<CheckedRtl, FrontendError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let mut args = expand_sv_args(args)?;
    let spec: &[PathBuf] = &spec.iter().map(|p| shown(p)).collect::<Vec<_>>();
    let hints: Vec<PathBuf> = hints.iter().map(|p| shown(p)).collect();
    for source in &mut args.sources {
        *source = shown(source);
    }
    args.sources
        .retain(|source| !spec.contains(source) && !hints.contains(source));
    let mut names = BTreeSet::new();
    if let Some((name, _)) = args.params.iter().find(|(name, _)| !names.insert(name)) {
        return Err(FrontendError::Unsupported(format!(
            "parameter `{name}` is set twice"
        )));
    }
    let mut opts = opts.clone();
    if !spec.is_empty() {
        let requested = opts.top.take().or_else(|| args.tops.first().cloned());
        args.tops.clear();
        opts.top = Some(spec_top(spec, requested, &args, &opts)?);
    }
    let mut settings: Vec<String> = args
        .defines
        .iter()
        .map(|(name, value)| match value {
            Some(value) => format!("define {name}={value}"),
            None => format!("define {name}"),
        })
        .chain(args.params.iter().map(|(n, v)| format!("param {n}={v}")))
        .collect();
    settings.sort();

    // First without the hints, as the design will be built.
    let mut rtl = Rtl::read(spec, args.clone(), &opts)?;
    if !spec.is_empty() {
        let trees = rtl.comp.trees();
        reject_overrides(trees, &opts)?;
        reject_binds(trees, spec)?;
        reject_open_claims(trees, &rtl.elab.design, spec)?;
        reject_reaching_defparams(trees, &rtl.elab.design, spec)?;
        reject_foreign_names(trees, &rtl.elab.design, spec)?;
    }
    let claims = Claims::of(&rtl, spec);
    let before_hints = rtl.elab.design.instances.iter();
    let before_hints: BTreeSet<String> = before_hints.map(|inst| inst.path.clone()).collect();
    let mut had_half_cycles = false;
    if !hints.is_empty() {
        args.sources.extend(hints.iter().cloned());
        let with_hints = Rtl::read(spec, args, &opts)?;
        let trees = with_hints.comp.trees();
        reject_overrides(trees, &opts)?;
        reject_defparams(trees, &hints)?;
        reject_changes(&rtl, &with_hints, spec)?;
        let registers = compile_checks(&mut rtl.netlist)?;
        had_half_cycles = needs_half_cycles(&rtl.netlist, registers)?;
        rtl = with_hints;
    }
    let Rtl {
        elab,
        mut netlist,
        bus_checks,
        black_boxes,
        ..
    } = rtl;
    if spec.is_empty() {
        // Nobody claims anything.
        netlist.checks.clear();
        netlist.properties.clear();
        silence_unused(&mut netlist);
    }
    let registers = compile_checks(&mut netlist)?;
    let half_cycles = needs_half_cycles(&netlist, registers)?;
    // It decides what one step of the model is.
    if half_cycles && !hints.is_empty() && !had_half_cycles {
        return Err(FrontendError::Unsupported(
            "a hint reads the clock like data or uses its other edge, which neither the design nor \
             the specification does"
                .into(),
        ));
    }
    // Nobody relies on a hint, so one that assumes too much is only wrong.
    for check in &mut netlist.checks {
        let label = check.label.as_deref().unwrap_or_default();
        let is_hint =
            innermost(&elab.design, label).is_some_and(|inst| !before_hints.contains(&inst.path));
        if check.kind == CheckKind::Assume && is_hint {
            check.kind = CheckKind::Assert;
        }
    }
    let trust = netlist
        .checks
        .iter()
        .enumerate()
        .map(|(i, check)| claims.trust(check, bus_checks.contains(&i), &elab.design))
        .collect();
    Ok(CheckedRtl {
        netlist,
        registers,
        half_cycles,
        spec: spec.to_vec(),
        trust,
        settings,
        black_boxes,
    })
}

/// A specification with its design, or a design alone, up to the netlist.
struct Rtl {
    comp: Compilation,
    elab: Elaborated,
    netlist: Netlist,
    /// Which of its checks say that the drivers of a bus agree.
    bus_checks: Range<usize>,
    black_boxes: Vec<String>,
}

impl Rtl {
    fn read(spec: &[PathBuf], args: SvArgs, opts: &FrontendOptions) -> Result<Self, FrontendError> {
        let (driver, text) = args_driver(args, spec, opts)?;
        let comp = parse_with_stubs(driver, &text, opts)?;
        let elab = elaborate_checked(&comp)?;
        let stubs = opts.black_box_stubs.iter().map(|(name, _)| name.as_str());
        let boxed = stubs
            .chain(opts.black_box_modules.iter().map(String::as_str))
            .collect();
        reject_inout_black_boxes(&elab.design, &boxed)?;
        let mut black_boxes: Vec<String> = black_box_instances(&elab.design, &boxed)
            .into_iter()
            .map(|inst| inst.definition.clone())
            .collect();
        black_boxes.sort();
        black_boxes.dedup();
        let config = LowerConfig {
            top: opts.top.clone(),
            black_box_modules: black_boxes.clone(),
            ..LowerConfig::default()
        };
        let mut netlist = lowered(svlang::netlist::lower_design(
            comp.trees(),
            &elab.design,
            &config,
        ))?;
        // Two drivers of one bus with different values, which the two-valued
        // model would not show otherwise. svlang leaves out a check whose
        // name is taken, so the others wait outside.
        let own = std::mem::take(&mut netlist.checks);
        netlist.add_tristate_checks(!spec.is_empty(), false, 0);
        let bus_checks = own.len()..own.len() + netlist.checks.len();
        netlist.checks.splice(0..0, own);
        netlist.blast_memories(opts.blast_memories_up_to);
        if let Some(memory) = netlist.memories.first() {
            return Err(FrontendError::Unsupported(format!(
                "memory `{}` has {} words, more than the limit of {}; set a smaller depth \
                 parameter for the proof or raise the limit",
                memory.name, memory.depth, opts.blast_memories_up_to
            )));
        }
        Ok(Self {
            comp,
            elab,
            netlist,
            bus_checks,
            black_boxes,
        })
    }
}

/// `path` relative to the working directory if it is below it, so that one
/// file has one name however it was given.
fn shown(path: &Path) -> PathBuf {
    let Ok(full) = path.canonicalize() else {
        return path.to_owned();
    };
    let below = std::env::current_dir()
        .and_then(|dir| dir.canonicalize())
        .ok()
        .and_then(|dir| full.strip_prefix(dir).ok().map(Path::to_owned));
    below.unwrap_or(full)
}

/// `file:line` of every `assert`, `assume`, `cover` and `restrict` in `trees`.
pub(crate) fn assertion_sites(trees: &[Tree]) -> Vec<String> {
    let sites = trees.iter().flat_map(|tree| {
        let checks = tree
            .tokens
            .iter()
            .filter(|t| matches!(&*t.text, "assert" | "assume" | "cover" | "restrict"));
        checks.map(|t| location(tree, t.origin.file as usize, t.origin.offset))
    });
    sites.collect()
}

pub(crate) fn location(tree: &Tree, file: usize, offset: u32) -> String {
    let line = tree.line_starts(file).partition_point(|&s| s <= offset);
    format!("{}:{line}", file_name(tree, file))
}

fn file_name(tree: &Tree, file: usize) -> String {
    tree.files
        .get(file)
        .map_or_else(|| "<unknown>".into(), |p| p.display().to_string())
}

/// The top module: `requested`, or the only module the specification has.
fn spec_top(
    spec: &[PathBuf],
    requested: Option<String>,
    args: &SvArgs,
    opts: &FrontendOptions,
) -> Result<String, FrontendError> {
    let mut modules = Vec::new();
    for path in spec {
        let text = std::fs::read_to_string(path)
            .map_err(|e| FrontendError::Driver(format!("cannot read `{}`: {e}", path.display())))?;
        let code = without_comments(&text);
        // A macro is visible to every later file. The design could test for
        // one to behave differently under proof, and an included file would
        // escape the review of the specification.
        for directive in ["`define", "`include"] {
            if let Some(line) = code.lines().position(|l| l.contains(directive)) {
                return Err(FrontendError::Unsupported(format!(
                    "{}:{}: a specification may not use {directive}; use a localparam, or pass \
                     the other file as part of the specification",
                    path.display(),
                    line + 1
                )));
            }
        }
        let mut driver = crate::new_driver(&FrontendOptions {
            top: None,
            ..opts.clone()
        });
        for (name, value) in &args.defines {
            driver = driver.define(name, value.clone());
        }
        let comp = driver
            .add_file(path)
            .compile()
            .map_err(|e| FrontendError::Driver(e.to_string()))?;
        for tree in comp.trees() {
            let units = outline(tree).into_iter().filter(|e| e.kind == "module");
            modules.extend(units.map(|e| e.name));
        }
    }
    let known = || modules.join("`, `");
    match requested {
        Some(top) if modules.contains(&top) => Ok(top),
        Some(top) => Err(FrontendError::Unsupported(format!(
            "the specification does not define the top module `{top}` (it defines `{}`)",
            known()
        ))),
        None => match modules.as_slice() {
            [only] => Ok(only.clone()),
            [] => Err(FrontendError::Unsupported(
                "the specification defines no module".into(),
            )),
            _ => Err(FrontendError::Unsupported(format!(
                "the specification defines several modules (`{}`); name the top one",
                known()
            ))),
        },
    }
}

/// `text` without comments and strings, with everything else on the same line.
fn without_comments(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut at = 0;
    while let Some(c) = text[at..].chars().next() {
        if let Some((_, end)) = trivia::skip(text.as_bytes(), at) {
            out.extend(text[at..end].chars().filter(|&c| c == '\n'));
            at = end;
        } else {
            out.push(c);
            at += c.len_utf8();
        }
    }
    out
}

/// Refuse the ways in which a design file could replace part of the
/// specification without touching it.
fn reject_overrides(trees: &[Tree], opts: &FrontendOptions) -> Result<(), FrontendError> {
    let mut defined: BTreeMap<String, String> = BTreeMap::new();
    for tree in trees {
        for unit in outline(tree) {
            if !matches!(unit.kind, "module" | "interface" | "program" | "package") {
                continue;
            }
            let at = tree.token_bounds(unit.node).map_or_else(
                || "<unknown>".into(),
                |(first, _)| {
                    let origin = tree.tokens[first as usize].origin;
                    location(tree, origin.file as usize, origin.offset)
                },
            );
            let is_stub = opts
                .black_box_stubs
                .iter()
                .any(|(name, _)| *name == unit.name);
            if is_stub && at.starts_with(&format!("$stub_{}.v:", unit.name)) {
                continue;
            }
            if let Some(first) = defined.insert(unit.name.clone(), at.clone()) {
                return Err(FrontendError::Unsupported(format!(
                    "`{}` is defined twice, at {first} and at {at}",
                    unit.name
                )));
            }
        }
    }
    Ok(())
}

/// The instance that has the check `label`.
fn innermost<'a>(design: &'a ElaboratedDesign, label: &str) -> Option<&'a Instance> {
    let around = design.instances.iter().filter(|i| is_below(label, &i.path));
    around.max_by_key(|inst| inst.path.len())
}

/// Take the clock from every `$past` and the like that only assertions used, so
/// that they have no say in what a step is.
fn silence_unused(netlist: &mut Netlist) {
    let mut used = vec![false; netlist.values.len()];
    let mut open: Vec<ValueId> = netlist.outputs.iter().map(|port| port.value).collect();
    for state in &netlist.states {
        let reset = state.async_reset.into_iter();
        open.push(state.next);
        open.extend(state.latch_enable);
        open.extend(state.clock.map(|clock| clock.signal));
        open.extend(reset.flat_map(|reset| [reset.signal, reset.value]));
    }
    for write in netlist.memories.iter().flat_map(|memory| &memory.writes) {
        open.extend([write.addr, write.data, write.enable]);
        open.extend(write.clock.map(|clock| clock.signal));
    }
    while let Some(value) = open.pop() {
        if std::mem::replace(&mut used[value.0 as usize], true) {
            continue;
        }
        match &netlist.values[value.0 as usize].kind {
            ValueKind::Op { args, .. } => open.extend(args),
            ValueKind::MemRead { addr, .. } => open.push(*addr),
            ValueKind::Sampled(node) => {
                let node = &netlist.sampled[*node];
                open.push(node.expr);
                open.extend(node.gate);
                open.extend(node.clock.map(|clock| clock.signal));
            }
            ValueKind::Input(_)
            | ValueKind::Const(_)
            | ValueKind::StateOut(_)
            | ValueKind::Undriven(_) => {}
        }
    }
    for node in &mut netlist.sampled {
        if !used[node.out.0 as usize] {
            node.kind = SampledKind::Sampled;
            node.clock = None;
            node.gate = None;
        }
    }
}

/// Turn the assertions of `netlist` into logic, and return how many registers
/// it had before that.
fn compile_checks(netlist: &mut Netlist) -> Result<usize, FrontendError> {
    let registers = netlist.states.len();
    let mut properties = PropertyOptions::default();
    properties.precondition_covers = true;
    let outcomes = netlist.compile_properties(&properties);
    for (outcome, name) in outcomes.iter().zip(&netlist.property_names) {
        match outcome {
            PropertyOutcome::Compiled { .. } => {}
            PropertyOutcome::Liveness { .. } => {
                return Err(FrontendError::Unsupported(format!(
                    "`{name}` has no deadline, so no finite run can break it; bound it, for \
                     example `req |-> ##[1:8] ack`"
                )));
            }
            PropertyOutcome::Unsupported(what) => {
                return Err(FrontendError::Unsupported(format!("`{name}`: {what}")));
            }
        }
    }
    Ok(registers)
}

/// Refuse hints that take part in the design. They can read the expected
/// value, and what they do is missing in the real design.
///
/// There are many ways to do that: an output port, a second driver of a bus,
/// an initial value written by path, a macro. So this does not look for them,
/// but expects to find the same design with the hints as without.
fn reject_changes(without: &Rtl, with: &Rtl, spec: &[PathBuf]) -> Result<(), FrontendError> {
    let mut terms = Terms::default();
    let mut all = |rtl: &Rtl| -> Result<BTreeMap<String, usize>, FrontendError> {
        let of_value = terms.of_values(&rtl.netlist)?;
        let mut all = terms.definitions(&rtl.netlist, &of_value);
        terms.add_claims(rtl, &of_value, spec, &mut all);
        Ok(all)
    };
    let (before, after) = (all(without)?, all(with)?);
    let changed = before
        .iter()
        .find(|(name, term)| after.get(*name) != Some(term));
    if let Some((name, _)) = changed {
        return Err(FrontendError::Unsupported(format!(
            "`{name}` is different with the hints; a hint may only observe"
        )));
    }
    // One step of the model is one edge of the clock, so another edge would
    // make it another model.
    let has_clock = before.keys().any(|name| name.starts_with(CLOCK));
    let new = after
        .keys()
        .find(|name| has_clock && name.starts_with(CLOCK) && !before.contains_key(*name));
    match new {
        Some(clock) => Err(FrontendError::Unsupported(format!(
            "a hint works on {clock}, which neither the design nor the specification does"
        ))),
        None => Ok(()),
    }
}

/// How the name of a clock starts, among the things that [`Terms`] names.
const CLOCK: &str = "the clock ";

/// Whether the hierarchical `name` is below the instance `path`.
fn is_below(name: &str, path: &str) -> bool {
    name.strip_prefix(path)
        .is_some_and(|rest| rest.starts_with('.'))
}

/// The values of `nl`, each after the ones it is made of. svlang has them in
/// this order, but for what `$past` and the like look at.
fn operands_first(nl: &Netlist) -> Result<Vec<usize>, FrontendError> {
    #[derive(Clone, Copy, PartialEq)]
    enum Visit {
        New,
        Open,
        Done,
    }
    let operands = |index: usize| -> Vec<ValueId> {
        match &nl.values[index].kind {
            ValueKind::Op { args, .. } => args.clone(),
            ValueKind::MemRead { addr, .. } => vec![*addr],
            ValueKind::Sampled(sampled) => {
                let node = &nl.sampled[*sampled];
                let clock = node.clock.map(|c| c.signal);
                [Some(node.expr), clock, node.gate]
                    .into_iter()
                    .flatten()
                    .collect()
            }
            ValueKind::Input(_)
            | ValueKind::Const(_)
            | ValueKind::StateOut(_)
            | ValueKind::Undriven(_) => Vec::new(),
        }
    };
    let mut visits = vec![Visit::New; nl.values.len()];
    let mut order = Vec::with_capacity(nl.values.len());
    for start in 0..nl.values.len() {
        let mut todo = vec![start];
        while let Some(&index) = todo.last() {
            if visits[index] != Visit::New {
                todo.pop();
                if visits[index] == Visit::Open {
                    visits[index] = Visit::Done;
                    order.push(index);
                }
                continue;
            }
            visits[index] = Visit::Open;
            for operand in operands(index) {
                match visits[operand.0 as usize] {
                    Visit::New => todo.push(operand.0 as usize),
                    Visit::Done => {}
                    Visit::Open => {
                        return Err(FrontendError::Unsupported(
                            "cannot tell whether the hints change the design, because a sampled \
                             value such as $past depends on itself; prove it without hints"
                                .into(),
                        ));
                    }
                }
            }
        }
    }
    Ok(order)
}

/// Numbers for pieces of logic. Equal numbers mean equal logic, also between
/// netlists.
///
/// The patterns name every field, so that a new one cannot be forgotten.
#[derive(Default)]
struct Terms(BTreeMap<String, usize>);

impl Terms {
    fn number(&mut self, term: String) -> usize {
        let next = self.0.len();
        *self.0.entry(term).or_insert(next)
    }

    /// The number of every value.
    fn of_values(&mut self, nl: &Netlist) -> Result<Vec<usize>, FrontendError> {
        // State is known by its name here, and what drives it is compared in
        // `definitions`.
        let mut of_value = vec![0; nl.values.len()];
        for index in operands_first(nl)? {
            let ValueNode {
                id: _,
                width,
                signed,
                four_state,
                kind,
                name: _,
                loc: _,
            } = &nl.values[index];
            let of = |operand: ValueId| of_value[operand.0 as usize];
            let kind = match kind {
                ValueKind::Input(port) => format!("input {}", nl.inputs[*port].name),
                ValueKind::Const(constant) => format!("constant {constant:?}"),
                ValueKind::StateOut(state) => format!("state {}", nl.states[state.0 as usize].name),
                ValueKind::Op { op, args } => {
                    let args: Vec<usize> = args.iter().map(|&a| of(a)).collect();
                    format!("{op:?} {args:?}")
                }
                ValueKind::MemRead { mem, addr } => {
                    format!("read {} {}", nl.memories[mem.0 as usize].name, of(*addr))
                }
                ValueKind::Sampled(index) => {
                    let SampledNode {
                        kind,
                        expr,
                        depth,
                        clock,
                        gate,
                        out: _,
                        loc: _,
                    } = &nl.sampled[*index];
                    let expr = of(*expr);
                    let clock = clock.map(|c| (of(c.signal), c.edge));
                    let gate = gate.map(of);
                    format!("sampled {kind:?} {expr} {depth} {clock:?} {gate:?}")
                }
                ValueKind::Undriven(index) => {
                    let UndrivenSlice {
                        signal,
                        hi,
                        lo,
                        value: _,
                        loc: _,
                        free,
                    } = &nl.undriven[*index];
                    format!("undriven {signal} {hi} {lo} {free:?}")
                }
            };
            of_value[index] = self.number(format!("{width} {signed} {four_state} {kind}"));
        }
        Ok(of_value)
    }

    /// What every signal and register is made of.
    fn definitions(&mut self, nl: &Netlist, of_value: &[usize]) -> BTreeMap<String, usize> {
        let of = |value: ValueId| of_value[value.0 as usize];
        let mut all = BTreeMap::new();
        for signal in &nl.traces {
            all.insert(signal.name.clone(), of(signal.value));
        }
        for state in &nl.states {
            let State {
                id: _,
                name,
                width,
                signed,
                four_state,
                clock,
                async_reset,
                latch_enable,
                init,
                next,
                out: _,
                loc: _,
            } = state;
            let clock = clock.map(|c| (of(c.signal), c.edge));
            let reset = async_reset.map(|r| (of(r.signal), r.active_high, of(r.value)));
            let latch = latch_enable.map(of);
            let next = of(*next);
            let term = self.number(format!(
                "{width} {signed} {four_state} {next} {clock:?} {reset:?} {latch:?} {init:?}"
            ));
            all.insert(format!("{name} (register)"), term);
        }
        all
    }

    /// `text`, the debug form of a property or expression, with a number that
    /// stands for its meaning in place of every reference to a table.
    fn expression(&mut self, text: &str, rtl: &Rtl, of_value: &[usize]) -> String {
        let mut out = String::with_capacity(text.len());
        let mut rest = text;
        while let Some(at) = rest.find("Id(") {
            let (before, id) = rest.split_at(at + "Id(".len());
            out.push_str(before);
            rest = id;
            let digits = id.find(')').unwrap_or(0);
            let Ok(index) = id[..digits].parse::<u32>() else {
                continue;
            };
            rest = &id[digits..];
            if before.ends_with("ExprId(") {
                let value = rtl.netlist.prop_expr_values.get(index as usize);
                let term = match value.copied().flatten() {
                    Some(value) => of_value[value.0 as usize],
                    None => {
                        let BoundExpr {
                            id: _,
                            kind,
                            ty,
                            cval,
                            loc: _,
                        } = rtl.netlist.sva_arena.get(ExprId(index));
                        let inner = format!("{kind:?} {ty:?} {cval:?}");
                        let inner = self.expression(&inner, rtl, of_value);
                        self.number(inner)
                    }
                };
                out.push_str(&term.to_string());
            } else if before.ends_with("SymbolId(") {
                out.push_str(&rtl.elab.design.symbol(SymbolId(index)).full_path);
            } else {
                out.push_str(&id[..digits]);
            }
        }
        out.push_str(rest);
        out
    }

    /// What the specification claims, the parameters, and the clocks.
    fn add_claims(
        &mut self,
        rtl: &Rtl,
        of_value: &[usize],
        spec: &[PathBuf],
        all: &mut BTreeMap<String, usize>,
    ) {
        let nl = &rtl.netlist;
        let design = &rtl.elab.design;
        let of = |value: ValueId| of_value[value.0 as usize];
        for symbol in &design.symbols {
            if matches!(symbol.kind, SymbolKind::Param { .. } | SymbolKind::Genvar) {
                let term = self.number(format!("{:?}", symbol.cval));
                all.insert(symbol.full_path.clone(), term);
            }
        }
        let in_spec = |loc: &Loc| {
            let file = nl.files.get(loc.file as usize);
            file.is_some_and(|f| spec.iter().any(|p| p.display().to_string() == *f))
        };
        let edge = |clock: ClockSpec| match clock.edge {
            Edge::Posedge => "posedge",
            Edge::Negedge => "negedge",
        };
        let clock_name = |clock: ClockSpec| match nl.value(clock.signal).kind {
            ValueKind::Input(port) => format!("{CLOCK}{} {}", edge(clock), nl.inputs[port].name),
            _ => format!("{CLOCK}{} number {}", edge(clock), of(clock.signal)),
        };
        let mut clocks: Vec<ClockSpec> = nl.states.iter().filter_map(|s| s.clock).collect();
        clocks.extend(nl.sampled.iter().filter_map(|s| s.clock));
        for check in &nl.checks {
            let Check {
                kind,
                label,
                immediate,
                enable,
                expr,
                clock,
                loc,
            } = check;
            clocks.extend(clock);
            if in_spec(loc) {
                let clock = clock.map(|c| (of(c.signal), c.edge));
                let (enable, expr) = (of(*enable), of(*expr));
                let term = format!("{kind:?} {immediate} {enable} {expr} {clock:?} {loc:?}");
                all.insert(
                    format!("{} (check)", label.as_deref().unwrap_or("")),
                    self.number(term),
                );
            }
        }
        for (i, property) in nl.properties.iter().enumerate() {
            let at_root = BoundProperty {
                instance: design.instances[0].id,
                ..property.clone()
            };
            if let Some(SvaClock { signal, edge, .. }) = &property.clock
                && let Some(Some(value)) = nl.prop_expr_values.get(signal.0 as usize)
            {
                let edges: &[Edge] = match edge {
                    SvaEdge::Posedge => &[Edge::Posedge],
                    SvaEdge::Negedge => &[Edge::Negedge],
                    _ => &[Edge::Posedge, Edge::Negedge],
                };
                clocks.extend(edges.iter().map(|&edge| ClockSpec {
                    signal: *value,
                    edge,
                }));
            }
            if in_spec(&property.loc) {
                let enable = nl.property_enables.get(i).copied().flatten().map(of);
                let term = self.expression(&format!("{at_root:?}"), rtl, of_value);
                let term = self.number(format!("{enable:?} {term}"));
                all.insert(format!("{} (check)", nl.property_names[i]), term);
            }
        }
        for clock in clocks {
            all.insert(clock_name(clock), 0);
        }
    }
}

/// Refuse `defparam` in a hint. It could change a parameter that only a check
/// of the specification uses, which [`reject_changes`] does not see.
fn reject_defparams(trees: &[Tree], hints: &[PathBuf]) -> Result<(), FrontendError> {
    for tree in trees {
        for token in &tree.tokens {
            let file = token.origin.file as usize;
            if &*token.text == "defparam" && is_one_of(tree, file, hints) {
                return Err(FrontendError::Unsupported(format!(
                    "{}: `defparam` in a hint; a hint may only observe",
                    location(tree, file, token.origin.offset)
                )));
            }
        }
    }
    Ok(())
}

/// Refuse `bind` in a design file. What it adds to the specification could
/// restrict what is proved.
fn reject_binds(trees: &[Tree], spec: &[PathBuf]) -> Result<(), FrontendError> {
    for tree in trees {
        for node in tree.preorder() {
            if tree.kind(node) != SyntaxKind::BindDirective {
                continue;
            }
            let Some((first, _)) = tree.token_bounds(node) else {
                continue;
            };
            let origin = tree.tokens[first as usize].origin;
            if !is_one_of(tree, origin.file as usize, spec) {
                return Err(FrontendError::Unsupported(format!(
                    "{}: `bind` in a design file; pass a file that observes the design as a hint",
                    location(tree, origin.file as usize, origin.offset)
                )));
            }
        }
    }
    Ok(())
}

pub(crate) fn is_one_of(tree: &Tree, file: usize, paths: &[PathBuf]) -> bool {
    let file = file_name(tree, file);
    paths.iter().any(|p| p.display().to_string() == file)
}

/// Refuse a specification that uses a package, or a declaration outside of any
/// module, of a design file. The design could change what is claimed. And one
/// that declares something there itself: the design could use that.
fn reject_open_claims(
    trees: &[Tree],
    design: &ElaboratedDesign,
    spec: &[PathBuf],
) -> Result<(), FrontendError> {
    let is_name = |token: &Token| {
        matches!(
            token.kind,
            TokenKind::Identifier | TokenKind::EscapedIdentifier
        )
    };
    let mut open: BTreeSet<&str> = BTreeSet::new();
    let mut packages: BTreeSet<String> = BTreeSet::new();
    for tree in trees {
        let in_spec = |token: usize| is_one_of(tree, tree.tokens[token].origin.file as usize, spec);
        for unit in outline(tree).into_iter().filter(|u| u.kind == "package") {
            let first = tree
                .token_bounds(unit.node)
                .map(|(first, _)| first as usize);
            if first.is_some_and(|first| !in_spec(first)) {
                packages.insert(unit.name);
            }
        }
        for item in tree.children(tree.root) {
            let is_unit = matches!(
                tree.kind(item),
                SyntaxKind::ModuleDecl
                    | SyntaxKind::InterfaceDecl
                    | SyntaxKind::PackageDecl
                    | SyntaxKind::ProgramDecl
            );
            let Some((first, last)) = tree.token_bounds(item) else {
                continue;
            };
            let is_silent = matches!(
                tree.kind(item),
                SyntaxKind::ImportDecl
                    | SyntaxKind::BindDirective
                    | SyntaxKind::TimeunitDecl
                    | SyntaxKind::EmptyItem
            );
            // The design could read this without a port.
            let has_variable = tree.kind(item) == SyntaxKind::PackageDecl
                && tree
                    .children(item)
                    .any(|i| tree.kind(i) == SyntaxKind::DataDecl);
            if in_spec(first as usize) && (has_variable || !(is_unit || is_silent)) {
                let origin = tree.tokens[first as usize].origin;
                return Err(FrontendError::Unsupported(format!(
                    "{}: a specification may not declare anything outside of a module, nor a \
                     variable in a package, where the design could use it",
                    location(tree, origin.file as usize, origin.offset)
                )));
            }
            if is_unit || in_spec(first as usize) {
                continue;
            }
            if tree.kind(item) == SyntaxKind::DataDecl {
                let names = tree.tokens[first as usize..=last as usize].iter();
                open.extend(names.filter(|t| is_name(t)).map(|t| plain(&t.text)));
            }
        }
    }
    // Declared outside of any module, or imported there from a package.
    let unit = &design.unit_scope;
    let imported = unit
        .imports
        .iter()
        .filter(|(name, _)| packages.contains(name));
    let imported = imported.filter_map(|(name, _)| design.packages.get(name));
    for scope in imported.chain([unit]) {
        open.extend(scope.params.iter().map(|(name, ..)| name.as_str()));
        open.extend(scope.array_params.iter().map(|(name, ..)| name.as_str()));
        open.extend(scope.enum_consts.iter().map(|(name, ..)| name.as_str()));
        open.extend(scope.typedefs.iter().map(|(name, ..)| name.as_str()));
        open.extend(scope.subroutines.iter().map(|(name, ..)| name.as_str()));
    }
    for tree in trees {
        for (i, token) in tree.tokens.iter().enumerate() {
            let file = token.origin.file as usize;
            let name = plain(&token.text);
            let is_scope = tree.tokens.get(i + 1).is_some_and(|t| &*t.text == "::");
            let is_member = i > 0 && &*tree.tokens[i - 1].text == ".";
            let is_open = is_scope && packages.contains(name) || open.contains(name) && !is_member;
            if is_name(token) && is_open && is_one_of(tree, file, spec) {
                return Err(FrontendError::Unsupported(format!(
                    "{}: the specification uses `{name}`, which a design file declares; pass that \
                     file with the specification",
                    location(tree, file, token.origin.offset)
                )));
            }
        }
    }
    Ok(())
}

/// Refuse a `defparam` of the design that starts at a scope of the
/// specification. svlang looks for its target in another way than for other
/// names, and ignores one without a target.
fn reject_reaching_defparams(
    trees: &[Tree],
    design: &ElaboratedDesign,
    spec: &[PathBuf],
) -> Result<(), FrontendError> {
    // Instances, modules and blocks. Without a name, a block gets one that is
    // written nowhere.
    let mut scopes: BTreeSet<&str> = BTreeSet::from(["$root"]);
    let of_spec = |inst: &&Instance| is_defined_in(inst, trees, spec);
    for inst in design.instances.iter().filter(of_spec) {
        scopes.insert(&inst.definition);
        let symbols = inst.symbols.iter().map(|&s| &design.symbol(s).full_path);
        let blocks = symbols.filter_map(|path| Some(path.rsplit_once('.')?.0));
        let children = design
            .instances
            .iter()
            .filter(|c| c.parent == Some(inst.id));
        let paths = blocks.chain(children.map(|c| c.path.as_str()));
        scopes.extend(paths.flat_map(|path| path.split(['.', '[', ']'])));
    }
    for tree in trees {
        let mut in_defparam = false;
        for (i, token) in tree.tokens.iter().enumerate() {
            let file = token.origin.file as usize;
            let name = plain(&token.text);
            in_defparam = name == "defparam" || in_defparam && name != ";";
            let starts_path = i > 0 && matches!(&*tree.tokens[i - 1].text, "defparam" | ",");
            if in_defparam && starts_path && scopes.contains(name) && !is_one_of(tree, file, spec) {
                return Err(FrontendError::Unsupported(format!(
                    "{}: the target of this `defparam` can be `{name}` of the specification; \
                     rename one of them",
                    location(tree, file, token.origin.offset)
                )));
            }
        }
    }
    Ok(())
}

pub(crate) fn is_defined_in(inst: &Instance, trees: &[Tree], paths: &[PathBuf]) -> bool {
    let (tree, node) = inst.def_node;
    let tree = &trees[tree];
    tree.token_bounds(node).is_some_and(|(first, _)| {
        is_one_of(
            tree,
            tree.tokens[first as usize].origin.file as usize,
            paths,
        )
    })
}

/// An escaped identifier `\a ` is the same name as `a`.
pub(crate) fn plain(token: &str) -> &str {
    token.strip_prefix('\\').unwrap_or(token).trim_end()
}

/// What belongs to the specification, before any hint has a say.
struct Claims {
    top: String,
    /// The instances that the specification makes of its own modules, or
    /// binds to the design. Others may use such a module as well, with
    /// signals of their choice.
    instances: BTreeSet<String>,
    /// The names of the bus checks.
    buses: BTreeSet<String>,
}

impl Claims {
    fn of(rtl: &Rtl, spec: &[PathBuf]) -> Self {
        let design = &rtl.elab.design;
        let is_by_spec = |inst: &&Instance| {
            let mut inst = *inst;
            loop {
                if !is_defined_in(inst, rtl.comp.trees(), spec) {
                    return false;
                }
                // Only the specification can have a `bind` so far.
                match inst.parent {
                    Some(parent) if !inst.is_bound => inst = design.instance(parent),
                    _ => return true,
                }
            }
        };
        let instances = design.instances.iter().filter(is_by_spec);
        let buses = rtl.netlist.checks[rtl.bus_checks.clone()].iter();
        Self {
            top: rtl.netlist.top.clone(),
            instances: instances.map(|inst| inst.path.clone()).collect(),
            buses: buses.filter_map(|check| check.label.clone()).collect(),
        }
    }

    fn trust(&self, check: &Check, is_bus_check: bool, design: &ElaboratedDesign) -> Trust {
        let label = check.label.as_deref().unwrap_or_default();
        if is_bus_check {
            // A bus of a hint is not in the design.
            return if self.buses.contains(label) {
                Trust::Bus
            } else {
                Trust::Design
            };
        }
        match innermost(design, label) {
            // What a part of the specification assumes about its inputs, the
            // specification may not provide.
            Some(inst) if check.kind == CheckKind::Assume && inst.path != self.top => Trust::Design,
            Some(inst) if self.instances.contains(&inst.path) => Trust::Spec,
            _ => Trust::Design,
        }
    }
}
