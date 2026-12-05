//! Source-level lowering shim for `inout` tri-state ports.
//!
//! `svlang` 0.6.2's RTL netlist lowerer rejects `PortDir::Inout` on module ports.
//! This pass tokenizes SystemVerilog (respecting `//` and `/* ... */` comments,
//! string literals, balanced delimiters, `task`/`function` scopes, and
//! `module ... endmodule` scopes) to split each `inout` port `P` into three
//! directional ports:
//! - `input wire [range] P__siloom_in`
//! - `output wire [range] P__siloom_out`
//! - `output wire [range] P__siloom_oe`
//!
//! `siloom-frontend` then stitches the triple back into `IOBUF` cells and a single
//! `PortDir::Inout` top-level port in [`siloom_ir::Netlist`].

use std::collections::{BTreeMap, BTreeSet};

pub const IN_SUFFIX: &str = "__siloom_in";
pub const OUT_SUFFIX: &str = "__siloom_out";
pub const OE_SUFFIX: &str = "__siloom_oe";

/// Map from module name to the set of `inout` port names declared by that module.
pub type ModuleInoutMap = BTreeMap<String, BTreeSet<String>>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TokKind {
    Ident,
    Symbol(u8),
    Other,
}

#[derive(Debug, Clone, Copy)]
struct Tok {
    kind: TokKind,
    start: usize,
    end: usize,
}

fn is_ident_start(b: u8) -> bool {
    b.is_ascii_alphabetic() || b == b'_' || b == b'$'
}

fn is_ident_cont(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_' || b == b'$'
}

/// Tokenize SystemVerilog into non-trivia tokens (skipping whitespace, `//` line
/// comments, `/* ... */` block comments, and `"..."` string literals).
fn tokenize(src: &str) -> Vec<Tok> {
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut toks = Vec::new();
    let mut i = 0usize;

    while i < len {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if b == b'/' && i + 1 < len && bytes[i + 1] == b'/' {
            i += 2;
            while i < len && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        if b == b'/' && i + 1 < len && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < len && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(len);
            continue;
        }
        if b == b'"' {
            let start = i;
            i += 1;
            while i < len {
                if bytes[i] == b'\\' && i + 1 < len {
                    i += 2;
                } else if bytes[i] == b'"' {
                    i += 1;
                    break;
                } else {
                    i += 1;
                }
            }
            toks.push(Tok {
                kind: TokKind::Other,
                start,
                end: i,
            });
            continue;
        }
        if is_ident_start(b) {
            let start = i;
            i += 1;
            while i < len && is_ident_cont(bytes[i]) {
                i += 1;
            }
            toks.push(Tok {
                kind: TokKind::Ident,
                start,
                end: i,
            });
            continue;
        }
        if b.is_ascii_digit() || (b == b'\'' && i + 1 < len && bytes[i + 1].is_ascii_alphanumeric())
        {
            let start = i;
            i += 1;
            while i < len
                && (bytes[i].is_ascii_alphanumeric() || matches!(bytes[i], b'_' | b'\'' | b'?'))
            {
                i += 1;
            }
            toks.push(Tok {
                kind: TokKind::Other,
                start,
                end: i,
            });
            continue;
        }
        toks.push(Tok {
            kind: TokKind::Symbol(b),
            start: i,
            end: i + 1,
        });
        i += 1;
    }

    toks
}

#[inline]
fn tok_text(src: &str, t: Tok) -> &str {
    &src[t.start..t.end]
}

/// Strictly match a standalone Verilog high-impedance literal (`'z`, `'bz`, `1'bz`,
/// `8'hzz`, `4'sbzzzz`, etc.) — never an expression that merely ends in `'bz`.
fn is_z_literal(expr: &str) -> bool {
    let s = expr.trim().to_ascii_lowercase();
    if s == "'z" || s == "'bz" {
        return true;
    }
    let Some((lhs, rhs_with_base)) = s.split_once('\'') else {
        return false;
    };
    let lhs = lhs.trim();
    if !lhs.is_empty() && !lhs.bytes().all(|b| b.is_ascii_digit() || b == b'_') {
        return false;
    }
    let rhs = rhs_with_base.trim_start();
    let rhs = rhs.strip_prefix('s').unwrap_or(rhs);
    let Some(digits_raw) = rhs.strip_prefix('b').or_else(|| rhs.strip_prefix('h')) else {
        return false;
    };
    let digits: String = digits_raw.chars().filter(|&c| c != '_').collect();
    !digits.is_empty() && digits.chars().all(|c| c == 'z' || c == '?')
}

/// Skip balanced `open`/`close` delimiter pair starting at `toks[pos]` (`open`).
/// Returns the index immediately AFTER the matching `close`, or `None` if unbalanced.
fn skip_balanced(toks: &[Tok], pos: usize, open: u8, close: u8) -> Option<usize> {
    if !matches!(toks.get(pos).map(|t| t.kind), Some(TokKind::Symbol(b)) if b == open) {
        return None;
    }
    let mut depth = 0usize;
    let mut i = pos;
    while i < toks.len() {
        match toks[i].kind {
            TokKind::Symbol(b) if b == open => depth += 1,
            TokKind::Symbol(b) if b == close => {
                depth -= 1;
                if depth == 0 {
                    return Some(i + 1);
                }
            }
            _ => {}
        }
        i += 1;
    }
    None
}

/// Skip a `task ... endtask` or `function ... endfunction` subprogram block.
fn skip_subprogram(src: &str, toks: &[Tok], pos: usize) -> Option<usize> {
    if toks.get(pos)?.kind != TokKind::Ident {
        return None;
    }
    let end_kw = match tok_text(src, toks[pos]) {
        "task" => "endtask",
        "function" => "endfunction",
        _ => return None,
    };
    let mut i = pos + 1;
    while i < toks.len() {
        if toks[i].kind == TokKind::Ident && tok_text(src, toks[i]) == end_kw {
            return Some(i + 1);
        }
        i += 1;
    }
    Some(toks.len())
}

/// Parse module name after `module [automatic|static]`.
/// Returns `(mod_name, body_start_idx)`.
fn parse_module_header_name(src: &str, toks: &[Tok], mod_pos: usize) -> Option<(String, usize)> {
    let mut k = mod_pos + 1;
    if toks.get(k)?.kind == TokKind::Ident
        && matches!(tok_text(src, toks[k]), "automatic" | "static")
    {
        k += 1;
    }
    let name_tok = *toks.get(k)?;
    if name_tok.kind != TokKind::Ident {
        return None;
    }
    Some((tok_text(src, name_tok).to_owned(), k + 1))
}

/// Find the module port-list parentheses `( ... )` right after the module name
/// (skipping an optional `#(...)` parameter list). Returns `(open_idx, close_idx)`
/// where `toks[open_idx]` is `(` and `toks[close_idx]` is `)`.
fn find_module_port_list(toks: &[Tok], after_name: usize) -> Option<(usize, usize)> {
    let mut k = after_name;
    if k < toks.len()
        && toks[k].kind == TokKind::Symbol(b'#')
        && let Some(after_params) = skip_balanced(toks, k + 1, b'(', b')')
    {
        k = after_params;
    }
    if k < toks.len() && toks[k].kind == TokKind::Symbol(b'(') {
        let after = skip_balanced(toks, k, b'(', b')')?;
        return Some((k, after - 1));
    }
    None
}

/// Parse an `inout [wire|tri|logic|reg|signed|unsigned]* [[...]]* <name1> [, <name2> ...]`
/// declaration starting at `pos` (where `toks[pos]` is `"inout"`).
/// When `in_port_header` is true, stops at `,` if the next token starts another port
/// direction (`input`/`output`/`inout`); otherwise collects all comma-separated
/// declarators up to `;` (non-ANSI body) or `)` / next direction (ANSI header).
fn parse_inout_decl(
    src: &str,
    toks: &[Tok],
    pos: usize,
    in_port_header: bool,
) -> Option<(String, Vec<String>, usize)> {
    if toks.get(pos)?.kind != TokKind::Ident || tok_text(src, toks[pos]) != "inout" {
        return None;
    }
    let mut i = pos + 1;
    while i < toks.len() && toks[i].kind == TokKind::Ident {
        if matches!(
            tok_text(src, toks[i]),
            "wire" | "tri" | "logic" | "reg" | "signed" | "unsigned"
        ) {
            i += 1;
        } else {
            break;
        }
    }
    let range_start = i;
    while i < toks.len() && toks[i].kind == TokKind::Symbol(b'[') {
        i = skip_balanced(toks, i, b'[', b']')?;
    }
    let range = if i > range_start {
        src[toks[range_start].start..toks[i - 1].end].to_owned()
    } else {
        String::new()
    };

    let mut names = Vec::new();
    if i >= toks.len() || toks[i].kind != TokKind::Ident {
        return None;
    }
    names.push(tok_text(src, toks[i]).to_owned());
    i += 1;

    // Collect additional comma-separated declarators sharing this `inout` type,
    // e.g. `inout wire [7:0] a, b`.
    while i + 1 < toks.len() && toks[i].kind == TokKind::Symbol(b',') {
        let next = toks[i + 1];
        if next.kind != TokKind::Ident {
            break;
        }
        let next_w = tok_text(src, next);
        if in_port_header
            && matches!(
                next_w,
                "input" | "output" | "inout" | "ref" | "wire" | "logic" | "reg" | "tri"
            )
        {
            break;
        }
        names.push(next_w.to_owned());
        i += 2;
    }

    Some((range, names, i))
}

/// Collect all `(module_name -> set of inout port names)` declared in `src`,
/// ignoring `task`/`function` subprogram arguments.
pub fn collect_module_inout_ports(src: &str) -> ModuleInoutMap {
    let mut out = ModuleInoutMap::new();
    if !src.contains("inout") {
        return out;
    }
    let toks = tokenize(src);
    let mut i = 0usize;

    while i < toks.len() {
        if toks[i].kind != TokKind::Ident || tok_text(src, toks[i]) != "module" {
            i += 1;
            continue;
        }
        let Some((mod_name, after_name)) = parse_module_header_name(src, &toks, i) else {
            i += 1;
            continue;
        };
        let mut mod_end = after_name;
        while mod_end < toks.len()
            && !(toks[mod_end].kind == TokKind::Ident
                && tok_text(src, toks[mod_end]) == "endmodule")
        {
            mod_end += 1;
        }
        let port_list = find_module_port_list(&toks, after_name);
        let mut k = after_name;
        while k < mod_end {
            if let Some(after_sub) = skip_subprogram(src, &toks, k) {
                k = after_sub.min(mod_end);
                continue;
            }
            if toks[k].kind == TokKind::Ident && tok_text(src, toks[k]) == "inout" {
                let in_hdr = port_list.is_some_and(|(po, pc)| k > po && k < pc);
                if let Some((_, names, next_k)) = parse_inout_decl(src, &toks, k, in_hdr) {
                    out.entry(mod_name.clone()).or_default().extend(names);
                    k = next_k;
                    continue;
                }
            }
            k += 1;
        }
        i = (mod_end + 1).min(toks.len());
    }
    out
}

/// Rewrite identifier occurrences of any port in `inout_ports` within `slice`
/// (outside comments, strings, and `.member` selectors) to `<port>__siloom_in`.
fn rewrite_expr_idents(slice: &str, inout_ports: &BTreeSet<String>) -> String {
    let toks = tokenize(slice);
    let mut out = String::with_capacity(slice.len() + 32);
    let mut cursor = 0usize;
    for (idx, &t) in toks.iter().enumerate() {
        let prev_is_dot = idx > 0 && toks[idx - 1].kind == TokKind::Symbol(b'.');
        if !prev_is_dot && t.kind == TokKind::Ident && inout_ports.contains(tok_text(slice, t)) {
            out.push_str(&slice[cursor..t.start]);
            out.push_str(tok_text(slice, t));
            out.push_str(IN_SUFFIX);
            cursor = t.end;
        }
    }
    out.push_str(&slice[cursor..]);
    out
}

/// Strip one layer of outer matching parentheses around `toks`, if they wrap the
/// entire slice.
fn strip_outer_parens(toks: &[Tok]) -> &[Tok] {
    let mut s = toks;
    while s.len() >= 2
        && s[0].kind == TokKind::Symbol(b'(')
        && skip_balanced(s, 0, b'(', b')') == Some(s.len())
    {
        s = &s[1..s.len() - 1];
    }
    s
}

/// Find the top-level `?` and matching `:` in `toks` (ignoring `:` inside
/// `[]`, `()`, `{}` and nested ternaries).
fn split_top_level_ternary(toks: &[Tok]) -> Option<(usize, usize)> {
    let mut paren = 0usize;
    let mut bracket = 0usize;
    let mut brace = 0usize;
    let mut q_idx: Option<usize> = None;
    let mut nested_q = 0usize;

    for (idx, t) in toks.iter().enumerate() {
        match t.kind {
            TokKind::Symbol(b'(') => paren += 1,
            TokKind::Symbol(b')') => paren = paren.saturating_sub(1),
            TokKind::Symbol(b'[') => bracket += 1,
            TokKind::Symbol(b']') => bracket = bracket.saturating_sub(1),
            TokKind::Symbol(b'{') => brace += 1,
            TokKind::Symbol(b'}') => brace = brace.saturating_sub(1),
            TokKind::Symbol(b'?') if paren == 0 && bracket == 0 && brace == 0 => {
                if q_idx.is_none() {
                    q_idx = Some(idx);
                } else {
                    nested_q += 1;
                }
            }
            TokKind::Symbol(b':') if paren == 0 && bracket == 0 && brace == 0 => {
                if let Some(q) = q_idx {
                    if nested_q == 0 {
                        return Some((q, idx));
                    }
                    nested_q -= 1;
                }
            }
            _ => {}
        }
    }
    None
}

/// Recursively lower a tri-state conditional expression (including nested muxes
/// like `a ? x : b ? y : 1'bz`) into `(data_expr, oe_expr)`.
/// Returns `None` if no branch is a Z literal.
fn lower_tristate_rhs(
    src: &str,
    raw_toks: &[Tok],
    inout_ports: &BTreeSet<String>,
) -> Option<(String, String)> {
    let rhs_toks = strip_outer_parens(raw_toks);
    let (q_rel, c_rel) = split_top_level_ternary(rhs_toks)?;
    if q_rel == 0 || c_rel <= q_rel + 1 || c_rel + 1 >= rhs_toks.len() {
        return None;
    }
    let cond_raw = &src[rhs_toks[0].start..rhs_toks[q_rel - 1].end];
    let t_toks = &rhs_toks[q_rel + 1..c_rel];
    let f_toks = &rhs_toks[c_rel + 1..];
    let t_raw = &src[t_toks[0].start..t_toks[t_toks.len() - 1].end];
    let f_raw = &src[f_toks[0].start..f_toks[f_toks.len() - 1].end];
    let cond_s = rewrite_expr_idents(cond_raw, inout_ports);

    if is_z_literal(f_raw) {
        if let Some((td, toe)) = lower_tristate_rhs(src, t_toks, inout_ports) {
            return Some((td, format!("({cond_s}) ? ({toe}) : '0")));
        }
        let t_s = rewrite_expr_idents(t_raw, inout_ports);
        return Some((t_s, format!("({cond_s}) ? '1 : '0")));
    }
    if is_z_literal(t_raw) {
        if let Some((fd, foe)) = lower_tristate_rhs(src, f_toks, inout_ports) {
            return Some((fd, format!("({cond_s}) ? '0 : ({foe})")));
        }
        let f_s = rewrite_expr_idents(f_raw, inout_ports);
        return Some((f_s, format!("({cond_s}) ? '0 : '1")));
    }

    // Check for nested tri-state in either branch (e.g. `a ? x : (b ? y : 1'bz)`).
    let t_nested = lower_tristate_rhs(src, t_toks, inout_ports);
    let f_nested = lower_tristate_rhs(src, f_toks, inout_ports);
    match (t_nested, f_nested) {
        (Some((td, toe)), Some((fd, foe))) => Some((
            format!("({cond_s}) ? ({td}) : ({fd})"),
            format!("({cond_s}) ? ({toe}) : ({foe})"),
        )),
        (Some((td, toe)), None) => {
            let f_s = rewrite_expr_idents(f_raw, inout_ports);
            Some((
                format!("({cond_s}) ? ({td}) : ({f_s})"),
                format!("({cond_s}) ? ({toe}) : '1"),
            ))
        }
        (None, Some((fd, foe))) => {
            let t_s = rewrite_expr_idents(t_raw, inout_ports);
            Some((
                format!("({cond_s}) ? ({t_s}) : ({fd})"),
                format!("({cond_s}) ? '1 : ({foe})"),
            ))
        }
        (None, None) => None,
    }
}

/// Rewrite `inout` ports and their `assign P[...] = cond ? data : 'bz;` drivers in `src`.
/// Returns `None` if `src` has no `inout` ports.
pub fn rewrite_inout_source(src: &str) -> Option<String> {
    let local = collect_module_inout_ports(src);
    rewrite_inout_source_with_children(src, &local)
}

/// Rewrite `inout` ports, tri-state assignments, and hierarchical `.child(parent)`
/// pass-through connections scoped strictly per `module ... endmodule` and by
/// instantiated child module name.
pub fn rewrite_inout_source_with_children(
    src: &str,
    child_module_inouts: &ModuleInoutMap,
) -> Option<String> {
    if !src.contains("inout") {
        return None;
    }
    let local_map = collect_module_inout_ports(src);
    if local_map.is_empty() {
        return None;
    }

    let toks = tokenize(src);
    let mut edits: Vec<(usize, usize, String)> = Vec::new();
    let mut i = 0usize;

    while i < toks.len() {
        if toks[i].kind != TokKind::Ident || tok_text(src, toks[i]) != "module" {
            i += 1;
            continue;
        }
        let Some((mod_name, mod_start)) = parse_module_header_name(src, &toks, i) else {
            i += 1;
            continue;
        };
        let mut mod_end = mod_start;
        while mod_end < toks.len()
            && !(toks[mod_end].kind == TokKind::Ident
                && tok_text(src, toks[mod_end]) == "endmodule")
        {
            mod_end += 1;
        }

        if let Some(inout_ports) = local_map.get(&mod_name)
            && !inout_ports.is_empty()
        {
            let port_list = find_module_port_list(&toks, mod_start)
                .map(|(po, pc)| (po - mod_start, pc - mod_start));
            rewrite_module_tokens(
                src,
                &toks[mod_start..mod_end],
                port_list,
                inout_ports,
                child_module_inouts,
                &mut edits,
            );
        }

        i = (mod_end + 1).min(toks.len());
    }

    if edits.is_empty() {
        return None;
    }
    edits.sort_by_key(|(s, e, _)| (*s, *e));
    let mut out = String::with_capacity(src.len() + 256);
    let mut cursor = 0usize;
    for (s, e, repl) in edits {
        if s < cursor {
            continue;
        }
        out.push_str(&src[cursor..s]);
        out.push_str(&repl);
        cursor = e;
    }
    out.push_str(&src[cursor..]);
    Some(out)
}

fn rewrite_module_tokens(
    src: &str,
    toks: &[Tok],
    port_list: Option<(usize, usize)>,
    inout_ports: &BTreeSet<String>,
    child_module_inouts: &ModuleInoutMap,
    edits: &mut Vec<(usize, usize, String)>,
) {
    let mut i = 0usize;
    while i < toks.len() {
        // Never touch `task ... endtask` or `function ... endfunction` blocks.
        if let Some(after_sub) = skip_subprogram(src, toks, i) {
            i = after_sub;
            continue;
        }

        let t = toks[i];
        let in_port_header = port_list.is_some_and(|(po, pc)| i > po && i < pc);

        // 1. `inout [qualifiers] [range] <name1> [, <name2> ...]` declaration.
        if t.kind == TokKind::Ident
            && tok_text(src, t) == "inout"
            && let Some((range, names, next_i)) = parse_inout_decl(src, toks, i, in_port_header)
        {
            let r = if range.is_empty() {
                String::new()
            } else {
                format!("{range} ")
            };
            let sep = if in_port_header { ", " } else { "; " };
            let mut parts = Vec::with_capacity(names.len() * 3);
            for name in &names {
                parts.push(format!("input wire {r}{name}{IN_SUFFIX}"));
                parts.push(format!("output wire {r}{name}{OUT_SUFFIX}"));
                parts.push(format!("output wire {r}{name}{OE_SUFFIX}"));
            }
            edits.push((t.start, toks[next_i - 1].end, parts.join(sep)));
            i = next_i;
            continue;
        }

        // 1b. Non-ANSI port list entry `module m(p); inout p;`: expand bare `p` in header.
        if in_port_header && t.kind == TokKind::Ident && inout_ports.contains(tok_text(src, t)) {
            let name = tok_text(src, t);
            let repl = format!("{name}{IN_SUFFIX}, {name}{OUT_SUFFIX}, {name}{OE_SUFFIX}");
            edits.push((t.start, t.end, repl));
            i += 1;
            continue;
        }

        // 2. Continuous tri-state assignment `assign <P>[slice] = <tristate_rhs>;`
        if t.kind == TokKind::Ident && tok_text(src, t) == "assign" {
            let mut semi = i + 1;
            let mut depth = 0usize;
            while semi < toks.len() {
                match toks[semi].kind {
                    TokKind::Symbol(b'(' | b'[' | b'{') => depth += 1,
                    TokKind::Symbol(b')' | b']' | b'}') => depth = depth.saturating_sub(1),
                    TokKind::Symbol(b';') if depth == 0 => break,
                    _ => {}
                }
                semi += 1;
            }
            if semi < toks.len()
                && let Some(eq_rel) = (i + 1..semi).find(|&k| {
                    toks[k].kind == TokKind::Symbol(b'=')
                        && !matches!(toks.get(k + 1).map(|x| x.kind), Some(TokKind::Symbol(b'=')))
                        && !matches!(
                            toks.get(k.saturating_sub(1)).map(|x| x.kind),
                            Some(TokKind::Symbol(b'!' | b'<' | b'>' | b'='))
                        )
                })
                && let Some(&lhs_tok) = toks.get(i + 1)
                && lhs_tok.kind == TokKind::Ident
                && inout_ports.contains(tok_text(src, lhs_tok))
            {
                let lhs_name = tok_text(src, lhs_tok);
                let mut k = i + 2;
                let mut lhs_ok = true;
                while k < eq_rel {
                    if let Some(after_br) = skip_balanced(toks, k, b'[', b']') {
                        k = after_br;
                    } else {
                        lhs_ok = false;
                        break;
                    }
                }
                if lhs_ok
                    && eq_rel + 1 < semi
                    && let Some((data_s, oe_s)) =
                        lower_tristate_rhs(src, &toks[eq_rel + 1..semi], inout_ports)
                {
                    let slice_str = if eq_rel > i + 2 {
                        &src[toks[i + 2].start..toks[eq_rel - 1].end]
                    } else {
                        ""
                    };
                    let repl = format!(
                        "assign {lhs_name}{OUT_SUFFIX}{slice_str} = {data_s}; assign {lhs_name}{OE_SUFFIX}{slice_str} = {oe_s};"
                    );
                    edits.push((t.start, toks[semi].end, repl));
                    i = semi + 1;
                    continue;
                }
            }
        }

        // 3. Instantiation of a known child module with `inout` ports:
        //    `<child_mod> [#(...)] <inst1> [range] ( ... ) [, <inst2> ( ... )]* ;`
        if t.kind == TokKind::Ident
            && let Some(child_ports) = child_module_inouts.get(tok_text(src, t))
            && !child_ports.is_empty()
        {
            let mut k = i + 1;
            if k < toks.len()
                && toks[k].kind == TokKind::Symbol(b'#')
                && let Some(after_params) = skip_balanced(toks, k + 1, b'(', b')')
            {
                k = after_params;
            }
            let mut matched_any = false;
            loop {
                if k >= toks.len() || toks[k].kind != TokKind::Ident {
                    break;
                }
                let mut port_pos = k + 1;
                // Optional instance array range `[hi:lo]`.
                while port_pos < toks.len() && toks[port_pos].kind == TokKind::Symbol(b'[') {
                    if let Some(after_br) = skip_balanced(toks, port_pos, b'[', b']') {
                        port_pos = after_br;
                    } else {
                        break;
                    }
                }
                let Some(after_ports) = skip_balanced(toks, port_pos, b'(', b')') else {
                    break;
                };
                rewrite_instance_ports(
                    src,
                    &toks[port_pos + 1..after_ports - 1],
                    inout_ports,
                    child_ports,
                    edits,
                );
                matched_any = true;
                k = after_ports;
                if k < toks.len() && toks[k].kind == TokKind::Symbol(b',') {
                    k += 1;
                } else {
                    break;
                }
            }
            if matched_any {
                i = k;
                continue;
            }
        }

        // 4. Plain identifier reference to one of this module's `inout` ports
        //    (skip `.port_name` member/port selectors).
        let prev_is_dot = i > 0 && toks[i - 1].kind == TokKind::Symbol(b'.');
        if !prev_is_dot && t.kind == TokKind::Ident && inout_ports.contains(tok_text(src, t)) {
            edits.push((t.start, t.end, format!("{}{IN_SUFFIX}", tok_text(src, t))));
        }

        i += 1;
    }
}

fn rewrite_instance_ports(
    src: &str,
    toks: &[Tok],
    parent_inouts: &BTreeSet<String>,
    child_inouts: &BTreeSet<String>,
    edits: &mut Vec<(usize, usize, String)>,
) {
    let mut i = 0usize;
    while i < toks.len() {
        if toks[i].kind == TokKind::Symbol(b'.')
            && i + 2 < toks.len()
            && toks[i + 1].kind == TokKind::Ident
            && let Some(after_arg) = skip_balanced(toks, i + 2, b'(', b')')
        {
            let cp = tok_text(src, toks[i + 1]);
            let arg_toks = &toks[i + 3..after_arg - 1];
            if child_inouts.contains(cp)
                && !arg_toks.is_empty()
                && arg_toks[0].kind == TokKind::Ident
                && parent_inouts.contains(tok_text(src, arg_toks[0]))
            {
                let mut k = 1usize;
                let mut slice_ok = true;
                while k < arg_toks.len() {
                    if let Some(after_br) = skip_balanced(arg_toks, k, b'[', b']') {
                        k = after_br;
                    } else {
                        slice_ok = false;
                        break;
                    }
                }
                if slice_ok {
                    let p = tok_text(src, arg_toks[0]);
                    let slice = if arg_toks.len() > 1 {
                        &src[arg_toks[1].start..arg_toks[arg_toks.len() - 1].end]
                    } else {
                        ""
                    };
                    let repl = format!(
                        ".{cp}{IN_SUFFIX}({p}{IN_SUFFIX}{slice}), .{cp}{OUT_SUFFIX}({p}{OUT_SUFFIX}{slice}), .{cp}{OE_SUFFIX}({p}{OE_SUFFIX}{slice})"
                    );
                    edits.push((toks[i].start, toks[after_arg - 1].end, repl));
                    i = after_arg;
                    continue;
                }
            }
            for (rel_idx, &at) in arg_toks.iter().enumerate() {
                let prev_dot = rel_idx > 0 && arg_toks[rel_idx - 1].kind == TokKind::Symbol(b'.');
                if !prev_dot
                    && at.kind == TokKind::Ident
                    && parent_inouts.contains(tok_text(src, at))
                {
                    edits.push((
                        at.start,
                        at.end,
                        format!("{}{IN_SUFFIX}", tok_text(src, at)),
                    ));
                }
            }
            i = after_arg;
            continue;
        }
        // Positional port argument: still rewrite bare parent inout identifiers to `*_in`.
        let prev_dot = i > 0 && toks[i - 1].kind == TokKind::Symbol(b'.');
        if !prev_dot
            && toks[i].kind == TokKind::Ident
            && parent_inouts.contains(tok_text(src, toks[i]))
        {
            edits.push((
                toks[i].start,
                toks[i].end,
                format!("{}{IN_SUFFIX}", tok_text(src, toks[i])),
            ));
        }
        i += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inout_does_not_leak_across_endmodule() {
        let src = r#"
module a (
    inout wire [7:0] data,
    input wire oe,
    input wire [7:0] tx,
    output wire [7:0] rx
);
    assign data = oe ? tx : 8'bz;
    assign rx = data;
endmodule

module b (
    input wire [7:0] data,
    output wire [7:0] y
);
    assign y = data;
endmodule
"#;
        let out = rewrite_inout_source(src).expect("should rewrite module a");
        assert!(out.contains("data__siloom_in"));
        assert!(out.contains("data__siloom_out"));
        assert!(out.contains("data__siloom_oe"));
        let mod_b = out.split("module b").nth(1).expect("module b present");
        assert!(
            !mod_b.contains("__siloom_"),
            "inout rewrite leaked into module b:\n{mod_b}"
        );
    }

    #[test]
    fn ternary_with_part_select_and_nested_tristate_rewrite_cleanly() {
        let src = r#"
module top (
    inout wire [7:0] dq,
    inout wire       pad,
    input wire       a,
    input wire       b,
    input wire       x,
    input wire       y,
    input wire       oe,
    input wire [15:0] bus
);
    assign dq[7:0] = oe ? bus[7:0] : 8'bz;
    assign pad = a ? x : b ? y : 1'bz;
endmodule
"#;
        let out = rewrite_inout_source(src).expect("should rewrite");
        assert!(
            out.contains("assign dq__siloom_out[7:0] = bus[7:0];"),
            "unexpected output:\n{out}"
        );
        assert!(
            out.contains("assign dq__siloom_oe[7:0] = (oe) ? '1 : '0;"),
            "unexpected output:\n{out}"
        );
        assert!(
            out.contains("assign pad__siloom_out = (a) ? (x) : (y);"),
            "nested tri-state data branch dropped:\n{out}"
        );
        assert!(
            out.contains("assign pad__siloom_oe = (a) ? '1 : ((b) ? '1 : '0);"),
            "nested tri-state oe branch wrong:\n{out}"
        );
    }

    #[test]
    fn ignores_task_inout_and_handles_multi_declarator_and_module_automatic() {
        let src = r#"
module only_task (
    input wire clk,
    output reg y
);
    task automatic bump(inout logic x);
        x = ~x;
    endtask
    always @(posedge clk) y <= clk;
endmodule

module automatic multi (
    inout wire a, b,
    input wire oe,
    input wire d
);
    assign a = oe ? d : 1'bz;
    assign b = oe ? d : 1'bz;
endmodule
"#;
        let map = collect_module_inout_ports(src);
        assert!(!map.contains_key("only_task"));
        assert!(map["multi"].contains("a"));
        assert!(map["multi"].contains("b"));

        let out = rewrite_inout_source(src).expect("should rewrite multi");
        let task_part = out.split("module automatic multi").next().unwrap();
        assert!(
            !task_part.contains("__siloom_"),
            "task inout was mangled:\n{task_part}"
        );
        assert!(out.contains("input wire a__siloom_in"));
        assert!(out.contains("input wire b__siloom_in"));
    }

    #[test]
    fn ignores_block_comments_strings_and_unrelated_submodules() {
        let src = r#"
module child (
    inout wire [1:0] dq
);
    assign dq = 1'b0 ? 2'b00 : 2'bz;
endmodule

module other (
    input wire [1:0] dq,
    output wire [1:0] y
);
    assign y = dq;
endmodule

module top (
    inout wire [1:0] pad,
    output wire [1:0] obs
);
    /* inout wire fake; pad = 0; */
    localparam STR = "pad inout";
    child u_c (
        .dq(pad)
    );
    other u_o (
        .dq(pad),
        .y(obs)
    );
endmodule
"#;
        let out = rewrite_inout_source(src).expect("should rewrite");
        assert!(out.contains("/* inout wire fake; pad = 0; */"));
        assert!(out.contains("\"pad inout\""));
        assert!(out.contains(".dq__siloom_in(pad__siloom_in)"));
        assert!(
            out.contains(".dq(pad__siloom_in)"),
            "unrelated submodule port should not expand to triple:\n{out}"
        );
    }
}
