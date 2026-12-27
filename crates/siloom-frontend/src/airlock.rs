//! A design that cannot see what is around it.

use std::collections::BTreeMap;
use std::path::PathBuf;

use svlang::netlist::Netlist;
use svlang::semantic::elab_ir::RtlType;
use svlang::semantic::expr::resolve_interface_port;
use svlang::{ElaboratedDesign, Instance, InstanceId, Tree};

use crate::checks::is_defined_in;

/// In front of every path, so that no name in a source is one from the top.
const SEAL: &str = "\u{1}";
/// In front of the path of a stand-in.
const STAND_IN: &str = "\u{2}";
/// A block of a stand-in where only the ports of interfaces are looked up.
const LINKS: &str = "\u{3}";

/// `design`, but with nothing above each instance that the specification makes
/// of a module that is not its own. Names that lead out of such an instance
/// then lead nowhere, whatever way svlang looks them up.
///
/// svlang connects the ports from outside, so they stay as they are. Only for
/// the port of an interface it looks from inside. For that there is a stand-in
/// for the instance around, which has nothing but what is connected.
///
/// A function in no module is taken for one of the first top module, so that is
/// a stand-in with nothing in it.
///
/// What a `bind` puts into the design is left out: it belongs to the
/// specification, and looks out of the design to see what is expected.
pub(crate) fn sealed(
    design: &ElaboratedDesign,
    trees: &[Tree],
    spec: &[PathBuf],
) -> ElaboratedDesign {
    let is_spec = |id: InstanceId| is_defined_in(design.instance(id), trees, spec);
    let mut sealed = design.clone();
    let mut bound: Vec<String> = Vec::new();
    let mut roots: Vec<String> = Vec::new();
    let mut stand_ins: BTreeMap<u32, InstanceId> = BTreeMap::new();
    for inst in &design.instances {
        let Some(parent) = inst.parent else {
            continue;
        };
        if inst.is_bound && !is_spec(parent) {
            let siblings = &mut sealed.instances[parent.0 as usize].children;
            siblings.retain(|&child| child != inst.id);
            bound.push(format!("{}.", inst.path));
        } else if is_spec(parent) {
            let mut around = design.instance(parent).path.clone();
            let is_root = !is_spec(inst.id);
            if is_root {
                around.insert_str(0, STAND_IN);
                let stand_in = *stand_ins.entry(parent.0).or_insert_with(|| {
                    let id = InstanceId(sealed.instances.len() as u32);
                    let empty = nothing(design.instance(parent), id, around.clone());
                    sealed.instances.push(empty);
                    id
                });
                let root = &mut sealed.instances[inst.id.0 as usize];
                root.parent = Some(stand_in);
                roots.push(format!("{}.", inst.path));
                SEAL.clone_into(&mut root.name);
            }
            connect(design, trees, &mut sealed, inst, &around, is_root);
        }
    }
    let is_kept = |path: &str| {
        let path = format!("{path}.");
        !bound.iter().any(|bound| path.starts_with(bound))
    };
    // The specification can have a block with the path of the design.
    let is_own = |path: &str, owner: InstanceId| {
        let owner = &design.instance(owner).path;
        let mut roots = roots.iter().filter(|root| path.starts_with(*root));
        roots.all(|root| format!("{owner}.").starts_with(root))
    };
    if let Some(&top) = design.tops.first() {
        let id = InstanceId(sealed.instances.len() as u32);
        let empty = nothing(design.instance(top), id, STAND_IN.to_owned());
        sealed.tops.insert(0, empty.id);
        sealed.instances.push(empty);
    }
    for inst in &mut sealed.instances[..design.instances.len()] {
        inst.path.insert_str(0, SEAL);
    }
    let seal = |path: &str| {
        let is_sealed = path.starts_with(STAND_IN);
        if is_sealed {
            path.to_owned()
        } else {
            format!("{SEAL}{path}")
        }
    };
    sealed.inst_by_path = (sealed.inst_by_path.iter())
        .filter(|(path, _)| is_kept(path))
        .map(|(path, &id)| (seal(path), id))
        .collect();
    sealed.sym_by_path = (sealed.sym_by_path.iter())
        .filter(|(path, id)| is_kept(path) && is_own(path, design.symbol(**id).instance))
        .map(|(path, &id)| (seal(path), id))
        .collect();
    sealed
}

/// An instance `id` with the path `path` that has nothing of `original` but
/// where it is in the source. All fields are here, so that none is forgotten.
fn nothing(original: &Instance, id: InstanceId, path: String) -> Instance {
    Instance {
        id,
        parent: None,
        name: SEAL.to_owned(),
        rel_path: original.rel_path.clone(),
        path,
        definition: SEAL.to_owned(),
        library: original.library.clone(),
        is_cell: false,
        is_interface: false,
        is_checker: false,
        is_bound: false,
        is_blackbox_stub: false,
        checker_events: Vec::new(),
        checker_untyped: Vec::new(),
        def_node: original.def_node,
        timescale: original.timescale,
        params: Vec::new(),
        type_params: Vec::new(),
        typedefs: Vec::new(),
        imports: Vec::new(),
        ports: Vec::new(),
        port_conns: Vec::new(),
        symbols: Vec::new(),
        enum_consts: Vec::new(),
        modports: Vec::new(),
        items: Vec::new(),
        subroutines: Vec::new(),
        children: Vec::new(),
        net_strengths: Default::default(),
        charge_strengths: Default::default(),
        gate_insts: Vec::new(),
        net_aliases: Vec::new(),
        specify_blocks: Vec::new(),
        loc: original.loc,
        sym_by_rel: Default::default(),
    }
}

/// Let the interface ports of `inst` be found in the instance with the path
/// `around`. With `only_links`, only by them.
fn connect(
    design: &ElaboratedDesign,
    trees: &[Tree],
    sealed: &mut ElaboratedDesign,
    inst: &Instance,
    around: &str,
    only_links: bool,
) {
    let block = |scope: &str| match only_links {
        true => below(scope, LINKS),
        false => scope.to_owned(),
    };
    for conn in &mut sealed.instances[inst.id.0 as usize].port_conns {
        conn.scope_prefix = block(&conn.scope_prefix);
    }
    let conns = || inst.port_conns.iter();
    for (index, &id) in inst.ports.iter().enumerate() {
        let port = design.symbol(id);
        if !matches!(port.ty, RtlType::Interface { .. }) {
            continue;
        }
        let conn = conns()
            .find(|conn| conn.port_name.as_deref() == Some(&port.name))
            .or_else(|| {
                conns().find(|c| c.port_name.is_none() && !c.wildcard && c.arg_index == index)
            })
            .or_else(|| conns().find(|conn| conn.wildcard));
        let Some(conn) = conn else {
            continue;
        };
        let name = match conn.expr {
            Some((tree, node)) => trees[tree].bare_text(node).trim().to_owned(),
            None => port.name.clone(),
        };
        let link = resolve_interface_port(trees, design, inst.id, id).or_else(|| {
            // The modport of a port, which svlang does not see through.
            let (link, _) = name.rsplit_once('.')?;
            let parent = inst.parent?;
            let port = design
                .instance(parent)
                .resolve_lexical(&conn.scope_prefix, link)?;
            resolve_interface_port(trees, design, parent, port)
        });
        if let Some((link, _)) = link.filter(|(link, _)| design.instance(*link).is_interface) {
            let path = below(&below(around, &block(&conn.scope_prefix)), &name);
            sealed.inst_by_path.entry(path).or_insert(link);
        }
    }
}

/// `b` below `a`, either of which can be empty.
fn below(a: &str, b: &str) -> String {
    match (a, b) {
        ("", _) => b.to_owned(),
        (_, "") => a.to_owned(),
        _ => format!("{a}.{b}"),
    }
}

/// Give everything in the netlist of a sealed design its usual name.
pub(crate) fn unseal(netlist: &mut Netlist) {
    // All fields are here, so that none with a name is forgotten.
    let Netlist {
        traces,
        states,
        memories,
        checks,
        undriven,
        table_words,
        property_names,
        tristate_buses,
        top: _,
        files: _,
        values: _,
        inputs: _,
        outputs: _,
        sampled: _,
        sva_arena: _,
        properties: _,
        prop_expr_values: _,
        property_enables: _,
        property_checks: _,
        liveness: _,
        property_liveness: _,
        symbol_values: _,
        branch_muxes: _,
        x_sources: _,
        abstractions: _,
    } = netlist;
    let traces = traces.iter_mut().chain(table_words).map(|t| &mut t.name);
    let states = states.iter_mut().map(|state| &mut state.name);
    let memories = memories.iter_mut().map(|memory| &mut memory.name);
    let labels = checks.iter_mut().filter_map(|check| check.label.as_mut());
    let undriven = undriven.iter_mut().map(|slice| &mut slice.signal);
    let buses = tristate_buses.iter_mut().map(|bus| &mut bus.signal);
    let names = traces.chain(states).chain(memories).chain(labels);
    for name in names.chain(undriven).chain(buses).chain(property_names) {
        name.retain(|c| !SEAL.contains(c));
    }
}
