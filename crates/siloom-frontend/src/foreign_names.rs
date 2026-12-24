//! Names in a design that can lead out of it.

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

use svlang::semantic::elab_ir::RtlType;
use svlang::semantic::expr::resolve_interface_port;
use svlang::syntax::Token;
use svlang::{ElaboratedDesign, Instance, InstanceId, NodeId, SyntaxKind, TokenKind, Tree};

use crate::FrontendError;
use crate::checks::{is_defined_in, location, plain};

/// Refuse a design that can name something outside of itself, such as the
/// expected value. Only the ports of an instance that the specification makes
/// lead into it.
///
/// svlang looks up `a.b.c` by its path in the hierarchy, in the module it is in,
/// then in the module around that, and so on. In a design that is not on its
/// own, this can end in the specification, but only if there is a scope `a`
/// there. So a design may not use such a name, whatever svlang makes of it.
pub(crate) fn reject_foreign_names(
    trees: &[Tree],
    design: &ElaboratedDesign,
    spec: &[PathBuf],
) -> Result<(), FrontendError> {
    // An interface of the specification is shared: it belongs to whoever makes it.
    let is_spec = |inst: &Instance| {
        let mut at = inst;
        while let Some(parent) = at.parent.filter(|_| at.is_interface && !at.is_bound) {
            at = design.instance(parent);
        }
        is_defined_in(inst, trees, spec) && is_defined_in(at, trees, spec)
    };
    // Every instance of the design, with the one it is in that the
    // specification makes.
    let mut under_proof: Vec<(&Instance, InstanceId)> = Vec::new();
    for inst in &design.instances {
        let mut root = None;
        let mut at = Some(inst);
        while let Some(here) = at.filter(|here| !is_spec(here)) {
            root = Some(here.id);
            at = here.parent.map(|parent| design.instance(parent));
        }
        // With no specification above it, this is a design on its own.
        if let Some(root) = root.filter(|_| at.is_some()) {
            under_proof.push((inst, root));
        }
    }
    // Such a module could compute the expected value, and the design would be
    // nothing without it.
    let borrowed = design.instances.iter().find(|inst| {
        let is_in_design = |id| under_proof.iter().any(|(parent, _)| parent.id == id);
        is_spec(inst) && !inst.is_bound && inst.parent.is_some_and(is_in_design)
    });
    if let Some(inst) = borrowed {
        return Err(FrontendError::Unsupported(format!(
            "the design uses the module `{}` of the specification; pass its file with the design",
            inst.definition
        )));
    }
    // svlang takes a port with the name of the top module for that module.
    for (inst, _) in &under_proof {
        for port in inst.ports.iter().map(|&port| design.symbol(port)) {
            let link = resolve_interface_port(trees, design, inst.id, port.id);
            if matches!(port.ty, RtlType::Interface { .. })
                && link.is_some_and(|(link, _)| !design.instance(link).is_interface)
            {
                return Err(FrontendError::Unsupported(format!(
                    "the interface port `{}` of `{}` is connected to a port with the name of the \
                     top module; rename one of them",
                    port.name, inst.path
                )));
            }
        }
    }
    let mut outside: BTreeMap<u32, Outside> = BTreeMap::new();
    for &(_, root) in &under_proof {
        let of_root = || Outside::of(design, design.instance(root));
        outside.entry(root.0).or_insert_with(of_root);
    }
    for (tree_index, tree) in trees.iter().enumerate() {
        let bodies = Bodies::of(tree);
        for (i, token) in tree.tokens.iter().enumerate() {
            let file = token.origin.file as usize;
            let body = bodies.around(i);
            if !is_name(token) {
                continue;
            }
            let Some(name) = DottedName::at(&tree.tokens, i) else {
                continue;
            };
            for (inst, root) in &under_proof {
                let is_here = body.is_none_or(|body| inst.def_node == (tree_index, body));
                let is_own =
                    || body.is_some_and(|body| is_member(trees, design, inst, tree, body, &name));
                if is_here && outside[&root.0].has(design, inst, &name) && !is_own() {
                    let name = name.parts[0].0;
                    return Err(FrontendError::Unsupported(format!(
                        "{}: `{name}` is also a name outside of the design, in the specification or \
                         an instance it makes; a design may only use its ports, so if `{name}` is \
                         its own, rename one of them",
                        location(tree, file, token.origin.offset)
                    )));
                }
            }
        }
    }
    Ok(())
}

fn is_name(token: &Token) -> bool {
    matches!(
        token.kind,
        TokenKind::Identifier | TokenKind::EscapedIdentifier
    )
}

/// The modules and interfaces of a file.
struct Bodies {
    /// Each with its first and last token.
    all: Vec<(usize, usize, NodeId)>,
}

impl Bodies {
    fn of(tree: &Tree) -> Self {
        let is_body = |&node: &NodeId| {
            matches!(
                tree.kind(node),
                SyntaxKind::ModuleDecl
                    | SyntaxKind::InterfaceDecl
                    | SyntaxKind::ProgramDecl
                    | SyntaxKind::CheckerDecl
            )
        };
        // One module can be written inside another.
        let all = tree.preorder().into_iter().filter(is_body);
        let all = all.filter_map(|node| {
            let (first, last) = tree.token_bounds(node)?;
            Some((first as usize, last as usize, node))
        });
        Self { all: all.collect() }
    }

    /// The innermost one with the token `at`. A function outside of all of them can be
    /// called from each.
    fn around(&self, at: usize) -> Option<NodeId> {
        let around = self.all.iter().filter(|b| (b.0..=b.1).contains(&at));
        let innermost = around.min_by_key(|b| b.1 - b.0);
        innermost.map(|&(_, _, node)| node)
    }
}

/// `a[1].b.c` in the source.
struct DottedName<'a> {
    /// Each with how many indices it has.
    parts: Vec<(&'a str, usize)>,
    kind: Use,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Use {
    Value,
    /// `next()` and the like, without the name of it.
    EnumMethod,
    Call,
    /// svlang looks up what `foreach` goes through as a path, even without a
    /// dot.
    Foreach,
    /// The start is in parentheses.
    Grouped,
    /// `$root.a`
    FromRoot,
}

impl<'a> DottedName<'a> {
    /// The name that starts at `tokens[at]`, if svlang can take it for a path.
    fn at(tokens: &'a [Token], at: usize) -> Option<Self> {
        let text = |i: usize| tokens.get(i).map_or("", |token| &*token.text);
        let before = |back: usize| at.checked_sub(back).map_or("", text);
        let is_root = before(1) == "." && before(2) == "$root";
        if matches!(before(1), "." | "::") && !is_root {
            return None;
        }
        let mut parts = vec![(plain(text(at)), 0)];
        let mut next = at + 1;
        loop {
            while text(next) == "[" {
                parts.last_mut()?.1 += 1;
                let mut depth = 0;
                loop {
                    match text(next) {
                        "[" => depth += 1,
                        "]" => depth -= 1,
                        "" => return None,
                        _ => {}
                    }
                    next += 1;
                    if depth == 0 {
                        break;
                    }
                }
            }
            if text(next) != "." || !tokens.get(next + 1).is_some_and(is_name) {
                break;
            }
            parts.push((plain(text(next + 1)), 0));
            next += 2;
        }
        let is_dotted = parts.len() > 1;
        let after = (next..).find(|&i| text(i) != ")")?;
        let kind = if before(1) == "(" && before(2) == "foreach" {
            Use::Foreach
        } else if is_root {
            Use::FromRoot
        } else if after > next && text(after) == "." {
            Use::Grouped
        } else if is_dotted && text(next) == ";" && !is_operand(before(1)) {
            // A task without arguments, called as a statement.
            Use::Call
        } else if is_dotted && text(next) == "(" {
            // `state.next()` of an enum is no call.
            let (last, _) = parts[parts.len() - 1];
            let is_method = matches!(last, "first" | "last" | "num" | "next" | "prev");
            if is_method && text(next + 1) == ")" {
                parts.pop();
                Use::EnumMethod
            } else {
                Use::Call
            }
        } else if is_dotted {
            Use::Value
        } else {
            return None;
        };
        Some(Self { parts, kind })
    }
}

/// Whether a value has to follow the token `before`.
fn is_operand(before: &str) -> bool {
    before == "return" || before.starts_with(|c: char| "=<>!&|^~+-*/%?".contains(c))
}

/// What the first part of a path can be, outside of a design.
struct Outside<'a> {
    /// Instances, modules and blocks.
    scopes: BTreeSet<&'a str>,
    signals: BTreeSet<&'a str>,
    /// What a `bind` puts into the design does not belong to it.
    bound: BTreeSet<&'a str>,
}

impl<'a> Outside<'a> {
    fn of(design: &'a ElaboratedDesign, root: &'a Instance) -> Self {
        let mut scopes = BTreeSet::new();
        let mut signals = BTreeSet::new();
        let bound = design.instances.iter().filter(|inst| inst.is_bound);
        let bound = bound.map(|inst| without_index(&inst.name)).collect();
        let mut at = root.parent.map(|parent| design.instance(parent));
        while let Some(here) = at {
            scopes.extend([without_index(&here.name), &here.definition]);
            // Everything in this instance, so some that is not around the
            // design as well.
            let mut blocks: Vec<&str> = Vec::new();
            for symbol in here.symbols.iter().map(|&s| design.symbol(s)) {
                let (around, name) = split_last(&symbol.rel_path);
                // A block with the path of the design, which svlang allows.
                if Some(here.id) == root.parent && around.starts_with(&root.rel_path) {
                    scopes.insert(&root.definition);
                }
                blocks.push(around);
                signals.insert(without_index(name));
            }
            for child in here.children.iter().map(|&c| design.instance(c)) {
                let (around, name) = split_last(&child.rel_path);
                blocks.push(around);
                // Inside the design, the name of its module is its own.
                if child.id != root.id || without_index(name) != root.definition {
                    scopes.insert(without_index(name));
                }
            }
            blocks.extend(here.subroutines.iter().map(|(scope, ..)| scope.as_str()));
            blocks.extend(here.enum_consts.iter().map(|(scope, ..)| scope.as_str()));
            scopes.extend(blocks.iter().flat_map(|b| b.split('.')).map(without_index));
            at = here.parent.map(|parent| design.instance(parent));
        }
        scopes.remove("");
        Self {
            scopes,
            signals,
            bound,
        }
    }

    /// Whether `name` in `inst` can lead there.
    fn has(&self, design: &ElaboratedDesign, inst: &Instance, name: &DottedName) -> bool {
        let first = name.parts[0].0;
        let is_scope = self.scopes.contains(first)
            || name.parts.iter().any(|(part, _)| self.bound.contains(part));
        match name.kind {
            Use::Value | Use::EnumMethod | Use::Call | Use::Grouped => is_scope,
            Use::Foreach => {
                let mut own = inst.symbols.iter().map(|&s| design.symbol(s));
                let is_own = name.parts.len() == 1 && own.any(|s| s.rel_path == first);
                is_scope || self.signals.contains(first) && !is_own
            }
            Use::FromRoot => true,
        }
    }
}

/// `("a.b", "c")` for `a.b.c`.
fn split_last(path: &str) -> (&str, &str) {
    path.rsplit_once('.').unwrap_or(("", path))
}

fn without_index(name: &str) -> &str {
    name.split('[').next().unwrap_or(name)
}

/// Whether `name`, in the module `body` that `inst` is made of, is sure to be a
/// member of a struct or an interface of that module. svlang tries that first,
/// but for a call.
fn is_member(
    trees: &[Tree],
    design: &ElaboratedDesign,
    inst: &Instance,
    tree: &Tree,
    body: NodeId,
    name: &DottedName,
) -> bool {
    let first = name.parts[0].0;
    let count_names = || {
        let mut open = vec![body];
        let mut count = 0;
        while let Some(node) = open.pop() {
            let is_named = match tree.kind(node) {
                SyntaxKind::Name => plain(&tree.bare_text(node)) == first,
                // The variables of a `foreach` have no node of their own.
                SyntaxKind::LoopStmt => tree.own_token_texts(node).any(|t| plain(t) == first),
                _ => false,
            };
            count += usize::from(is_named);
            open.extend(tree.children(node));
        }
        count
    };
    // An argument or a variable in a block can have the same name.
    let is_module_wide = || {
        let mut symbols = inst.symbols.iter().map(|&s| design.symbol(s));
        symbols.any(|s| s.rel_path == first) && count_names() == 1
    };
    // The interface that a port is connected to is looked up as a path.
    let path: Vec<&str> = name.parts.iter().map(|&(part, _)| part).collect();
    let mut links = design.instances.iter().filter(|link| link.is_interface);
    let is_link = links.any(|link| {
        let link: Vec<&str> = link.path.split('.').map(without_index).collect();
        link.ends_with(&path) || path.len() > 2 && link.ends_with(&path[..path.len() - 1])
    });
    let is_right = |ty: &RtlType| match name.kind {
        Use::Value => true,
        Use::EnumMethod => matches!(ty, RtlType::Enum { .. }),
        Use::Call | Use::Foreach | Use::Grouped | Use::FromRoot => false,
    };
    !is_link && has_member(trees, design, inst, &name.parts, &is_right) && is_module_wide()
}

fn has_member(
    trees: &[Tree],
    design: &ElaboratedDesign,
    inst: &Instance,
    parts: &[(&str, usize)],
    is_right: &impl Fn(&RtlType) -> bool,
) -> bool {
    let [(first, indices), rest @ ..] = parts else {
        return false;
    };
    let symbols = inst.symbols.iter().map(|&symbol| design.symbol(symbol));
    let mut named = symbols.filter(|symbol| symbol.rel_path == *first);
    named.any(|symbol| match &symbol.ty {
        RtlType::Interface { .. } => {
            let link = resolve_interface_port(trees, design, inst.id, symbol.id);
            link.is_some_and(|(link, _)| {
                let link = design.instance(link);
                *indices == 0 && has_member(trees, design, link, rest, is_right)
            })
        }
        ty => leads_to_member(ty, *indices, rest, is_right),
    })
}

/// Whether a value of type `ty`, with that many indices, has the member `rest`,
/// and `is_right` for its type.
fn leads_to_member(
    ty: &RtlType,
    indices: usize,
    rest: &[(&str, usize)],
    is_right: &impl Fn(&RtlType) -> bool,
) -> bool {
    let mut dimensions = 0;
    let mut inner = ty;
    loop {
        (inner, dimensions) = match inner {
            RtlType::PackedArray { elem, .. } => (elem, dimensions + 1),
            RtlType::UnpackedArray { elem, dims } => (elem, dimensions + dims.len()),
            _ => break,
        };
    }
    let is_whole = dimensions == indices;
    let [(field, indices), after @ ..] = rest else {
        // Part of an array or a word is no enum.
        return is_right(if is_whole { inner } else { &RtlType::Void });
    };
    let next = |ty: &RtlType| leads_to_member(ty, *indices, after, is_right);
    is_whole
        && match inner {
            RtlType::PackedStruct { fields, .. } | RtlType::PackedUnion { fields, .. } => {
                fields.iter().any(|f| f.name == *field && next(&f.ty))
            }
            RtlType::UnpackedStruct { fields, .. } | RtlType::TaggedUnion { fields, .. } => {
                fields.iter().any(|(name, ty)| name == field && next(ty))
            }
            _ => false,
        }
}
