//! Reject module headers that refer to declarations of the module body.
//!
//! `svlang` evaluates a module's header (its `#(...)` parameter list and its
//! ANSI ports) before it elaborates the module body. A port such as
//! `input [WIDTH-1:0] din` whose `WIDTH` is declared in the body (a
//! parameter, a typedef, an enum member, a function, a class) is therefore
//! sized from a value that is computed early and cached, while the body is
//! elaborated with the real value. The two can disagree without a
//! diagnostic: extra bits are tied off and the design is silently wrong.
//!
//! Which value the header sees depends on overrides, on the order in which
//! instances are elaborated, and on several caches inside `svlang`, so it
//! cannot be predicted reliably from outside. [`check`] therefore refuses
//! every elaborated module or interface whose header refers to a constant or
//! type declared in its own body, whether or not the values happen to agree.
//! The source is easy to fix: declare what the header needs in the header's
//! parameter list or in a package, or declare the ports in the body.

use std::collections::BTreeSet;

use svlang::semantic::elab_ir::ElaboratedDesign;
use svlang::syntax::Child;
use svlang::{NodeId, SyntaxKind, TokenKind, Tree};

/// Fail if the header of an elaborated definition in `design` refers to a
/// constant or type declared in the definition's body.
pub(crate) fn check(trees: &[Tree], design: &ElaboratedDesign) -> Result<(), String> {
    // Each definition once, in a deterministic order. A checker has no
    // parameters, so its header cannot see a stale value.
    let definitions: BTreeSet<(usize, u32)> = design
        .instances
        .iter()
        .filter(|inst| !inst.is_blackbox_stub && !inst.is_checker)
        .map(|inst| (inst.def_node.0, inst.def_node.1.0))
        .collect();
    let mut errors = Vec::new();
    for (tree_idx, node) in definitions {
        let Some(tree) = trees.get(tree_idx) else {
            continue;
        };
        let decl = NodeId(node);
        let names = forward_refs(tree, decl);
        if names.is_empty() {
            continue;
        }
        let name = tree
            .child(decl, SyntaxKind::Name)
            .map_or_else(|| "<unnamed>".to_owned(), |n| tree.bare_text(n));
        let list: Vec<String> = names.iter().map(|n| format!("`{n}`")).collect();
        errors.push(format!(
            "{}: the header of `{name}` refers to {}, declared in its body. svlang evaluates the \
             header before the body, so its ports may not match the logic behind them. Declare \
             {} in the header parameter list (`#(...)`) or in a package, or declare the ports in \
             the body",
            location(tree, decl),
            list.join(", "),
            if list.len() == 1 { "it" } else { "them" },
        ));
    }
    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors.join("\n"))
    }
}

/// Constants and types of the body of `decl` that its header refers to.
fn forward_refs(tree: &Tree, decl: NodeId) -> BTreeSet<String> {
    let Some(header) = tree.child(decl, SyntaxKind::Header) else {
        return BTreeSet::new();
    };
    // The parameter list is always evaluated before the body; the port list
    // only when it is in ANSI style.
    let params = tree.child(header, SyntaxKind::ParamList);
    let ports = tree
        .child(header, SyntaxKind::PortList)
        .filter(|&ports| is_ansi(tree, ports));
    let mut used = BTreeSet::new();
    for part in params.into_iter().chain(ports) {
        used_identifiers(tree, part, &mut used);
    }
    // Header parameters are declared before anything that can use them.
    if let Some(params) = params {
        for param in tree.children(params) {
            if tree.kind(param) == SyntaxKind::ParamDecl {
                for name in own_names(tree, param) {
                    used.remove(&name);
                }
            }
        }
    }
    if used.is_empty() {
        return used;
    }
    let mut body = BodyConstants::default();
    body.collect(tree, decl);
    used.retain(|name| body.declares(name));
    used
}

/// Whether `ports` is an ANSI port list. Like svlang, judge by the first
/// port: a bare name, `.name(expr)` or `{a, b}` makes the list non-ANSI.
fn is_ansi(tree: &Tree, ports: NodeId) -> bool {
    let Some(first) = tree
        .children(ports)
        .find(|&p| tree.kind(p) == SyntaxKind::Port)
    else {
        return false;
    };
    let tokens = tree.token_range(first);
    let lead = tokens.first().map(|&t| &*tree.tokens[t as usize].text);
    let bare = tokens.len() == 1
        && matches!(
            tree.tokens[tokens[0] as usize].kind,
            TokenKind::Identifier | TokenKind::EscapedIdentifier
        );
    !(bare || matches!(lead, Some("." | "{")))
}

/// Identifiers under `node` that may name a constant, a type or a scope.
/// Attribute names, declared names (ports, parameters, struct members) and
/// members selected with `::` or `.` are left out; the scope in front of a
/// `::` is kept, since it can be a class of the body.
fn used_identifiers(tree: &Tree, node: NodeId, out: &mut BTreeSet<String>) {
    let mut stack = vec![node];
    while let Some(n) = stack.pop() {
        if matches!(tree.kind(n), SyntaxKind::Attribute | SyntaxKind::Name) {
            continue;
        }
        let children = &tree.node(n).children;
        for (i, child) in children.iter().enumerate() {
            match *child {
                Child::Node(c) => stack.push(c),
                Child::Token(t) => {
                    let token = &tree.tokens[t as usize];
                    let selected = i.checked_sub(1).is_some_and(|j| {
                        matches!(children[j], Child::Token(p)
                            if matches!(&*tree.tokens[p as usize].text, "::" | "."))
                    });
                    if !selected
                        && matches!(
                            token.kind,
                            TokenKind::Identifier | TokenKind::EscapedIdentifier
                        )
                    {
                        out.insert(token.text.to_string());
                    }
                }
            }
        }
    }
}

/// What a definition declares at its own level that a header could refer
/// to: parameters, typedefs and net types with their enum members,
/// functions and classes, also inside `generate ... endgenerate`. Signals,
/// instances, arguments and declarations in nested scopes cannot be used in
/// a header.
#[derive(Default)]
struct BodyConstants {
    names: BTreeSet<String>,
    /// Enum members: `W[2]` in the source declares `W0` and `W1`.
    enum_members: BTreeSet<String>,
}

impl BodyConstants {
    fn collect(&mut self, tree: &Tree, scope: NodeId) {
        for item in tree.children(scope) {
            match tree.kind(item) {
                SyntaxKind::ParamDecl => self.names.extend(own_names(tree, item)),
                SyntaxKind::TypedefDecl | SyntaxKind::NetTypeDecl => {
                    self.names.extend(direct_name(tree, item));
                    // The members of an enum are names of the enclosing
                    // scope; the members of a struct are not.
                    if let Some(ty) = tree.child(item, SyntaxKind::DataType) {
                        self.enum_members.extend(own_names(tree, ty));
                    }
                }
                SyntaxKind::FunctionDecl | SyntaxKind::ClassDecl => {
                    self.names.extend(direct_name(tree, item));
                }
                SyntaxKind::GenerateRegion => self.collect(tree, item),
                _ => {}
            }
        }
    }

    fn declares(&self, name: &str) -> bool {
        self.names.contains(name)
            || self.enum_members.iter().any(|member| {
                name.strip_prefix(member.as_str())
                    .is_some_and(|rest| rest.bytes().all(|b| b.is_ascii_digit()))
            })
    }
}

/// The `Name` directly under `node`.
fn direct_name(tree: &Tree, node: NodeId) -> Option<String> {
    tree.child(node, SyntaxKind::Name)
        .map(|n| tree.bare_text(n))
}

/// Names declared by `node` itself: its `Name` and those of its declarators.
fn own_names(tree: &Tree, node: NodeId) -> Vec<String> {
    tree.children(node)
        .filter_map(|c| match tree.kind(c) {
            SyntaxKind::Name => Some(c),
            SyntaxKind::Declarator => tree.child(c, SyntaxKind::Name),
            _ => None,
        })
        .map(|n| tree.bare_text(n))
        .collect()
}

/// `file:line` of the first token of `node`.
fn location(tree: &Tree, node: NodeId) -> String {
    let Some((first, _)) = tree.token_bounds(node) else {
        return "<unknown>".to_owned();
    };
    let origin = tree.tokens[first as usize].origin;
    let file = origin.file as usize;
    let line = tree
        .line_starts(file)
        .partition_point(|&start| start <= origin.offset);
    let path = tree
        .files
        .get(file)
        .map_or_else(|| "<unknown>".into(), |p| p.display().to_string());
    format!("{path}:{line}")
}
