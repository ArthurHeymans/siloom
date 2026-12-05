//! Source-level lowering shim for `inout` tri-state ports.
//!
//! `svlang` 0.6.2's RTL netlist lowerer rejects `PortDir::Inout` on module ports.
//! This pass tokenizes SystemVerilog (respecting `//` and `/* ... */` comments,
//! string literals, balanced delimiters, and `module ... endmodule` scopes) to
//! split each `inout` port `P` into three directional ports:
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

fn is_z_literal(expr: &str) -> bool {
    let s = expr.trim().to_ascii_lowercase();
    if let Some((_, rhs)) = s.split_once("'b") {
        let digits: String = rhs.chars().filter(|&c| c != '_').collect();
        !digits.is_empty() && digits.chars().all(|c| c == 'z' || c == '?')
    } else if let Some((_, rhs)) = s.split_once("'h") {
        let digits: String = rhs.chars().filter(|&c| c != '_').collect();
        !digits.is_empty() && digits.chars().all(|c| c == 'z' || c == '?')
    } else {
        s == "'bz" || s == "'z"
    }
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

/// Parse an `inout [wire|tri|logic|reg|signed|unsigned]* [[...]]* <name>` starting at `pos`
/// (where `toks[pos]` is `"inout"`). Returns `(range_str, port_name, end_tok_idx)` where
/// `end_tok_idx` is the token index immediately after `<name>`.
fn parse_inout_decl(src: &str, toks: &[Tok], pos: usize) -> Option<(String, String, usize)> {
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
    if i < toks.len() && toks[i].kind == TokKind::Ident {
        let name = tok_text(src, toks[i]).to_owned();
        Some((range, name, i + 1))
    } else {
        None
    }
}

/// Collect all `(module_name -> set of inout port names)` declared in `src`.
pub fn collect_module_inout_ports(src: &str) -> ModuleInoutMap {
    let mut out = ModuleInoutMap::new();
    if !src.contains("inout") {
        return out;
    }
    let toks = tokenize(src);
    let mut i = 0usize;
    let mut cur_mod: Option<String> = None;

    while i < toks.len() {
        if toks[i].kind == TokKind::Ident {
            let w = tok_text(src, toks[i]);
            if w == "module" {
                if let Some(&nt) = toks.get(i + 1)
                    && nt.kind == TokKind::Ident
                {
                    cur_mod = Some(tok_text(src, nt).to_owned());
                    i += 2;
                    continue;
                }
            } else if w == "endmodule" {
                cur_mod = None;
                i += 1;
                continue;
            } else if w == "inout"
                && let Some(ref mname) = cur_mod
                && let Some((_, pname, next_i)) = parse_inout_decl(src, &toks, i)
            {
                out.entry(mname.clone()).or_default().insert(pname);
                i = next_i;
                continue;
            }
        }
        i += 1;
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

/// Find the top-level `?` and matching `:` in `rhs_toks` (ignoring `:` inside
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
        let Some(&mod_tok) = toks.get(i + 1) else {
            break;
        };
        if mod_tok.kind != TokKind::Ident {
            i += 1;
            continue;
        }
        let mod_name = tok_text(src, mod_tok).to_owned();
        // Find matching `endmodule`.
        let mod_start = i + 2;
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
            rewrite_module_tokens(
                src,
                &toks[mod_start..mod_end],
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
    inout_ports: &BTreeSet<String>,
    child_module_inouts: &ModuleInoutMap,
    edits: &mut Vec<(usize, usize, String)>,
) {
    let mut i = 0usize;
    while i < toks.len() {
        let t = toks[i];

        // 1. `inout [qualifiers] [range] <name>` declaration.
        if t.kind == TokKind::Ident
            && tok_text(src, t) == "inout"
            && let Some((range, name, next_i)) = parse_inout_decl(src, toks, i)
        {
            let r = if range.is_empty() {
                String::new()
            } else {
                format!("{range} ")
            };
            let repl = format!(
                "input wire {r}{name}{IN_SUFFIX}, output wire {r}{name}{OUT_SUFFIX}, output wire {r}{name}{OE_SUFFIX}"
            );
            edits.push((t.start, toks[next_i - 1].end, repl));
            i = next_i;
            continue;
        }

        // 2. Continuous tri-state assignment `assign <P>[slice] = <cond> ? <t> : <f>;`
        if t.kind == TokKind::Ident && tok_text(src, t) == "assign" {
            // Find terminating `;` at depth 0.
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
                // Verify remaining LHS tokens (if any) are balanced `[...]` slices.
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
                if lhs_ok && eq_rel + 1 < semi {
                    let rhs_toks = &toks[eq_rel + 1..semi];
                    if let Some((q_rel, c_rel)) = split_top_level_ternary(rhs_toks)
                        && q_rel > 0
                        && c_rel > q_rel + 1
                        && c_rel + 1 < rhs_toks.len()
                    {
                        let slice_str = if eq_rel > i + 2 {
                            &src[toks[i + 2].start..toks[eq_rel - 1].end]
                        } else {
                            ""
                        };
                        let cond_raw = &src[rhs_toks[0].start..rhs_toks[q_rel - 1].end];
                        let t_raw = &src[rhs_toks[q_rel + 1].start..rhs_toks[c_rel - 1].end];
                        let f_raw =
                            &src[rhs_toks[c_rel + 1].start..rhs_toks[rhs_toks.len() - 1].end];

                        let cond_s = rewrite_expr_idents(cond_raw, inout_ports);
                        let t_s = rewrite_expr_idents(t_raw, inout_ports);
                        let f_s = rewrite_expr_idents(f_raw, inout_ports);

                        if is_z_literal(f_raw) {
                            let repl = format!(
                                "assign {lhs_name}{OUT_SUFFIX}{slice_str} = {t_s}; assign {lhs_name}{OE_SUFFIX}{slice_str} = ({cond_s}) ? '1 : '0;"
                            );
                            edits.push((t.start, toks[semi].end, repl));
                            i = semi + 1;
                            continue;
                        } else if is_z_literal(t_raw) {
                            let repl = format!(
                                "assign {lhs_name}{OUT_SUFFIX}{slice_str} = {f_s}; assign {lhs_name}{OE_SUFFIX}{slice_str} = ({cond_s}) ? '0 : '1;"
                            );
                            edits.push((t.start, toks[semi].end, repl));
                            i = semi + 1;
                            continue;
                        }
                    }
                }
            }
        }

        // 3. Instantiation of a known child module with `inout` ports:
        //    `<child_mod> [#(...)] <inst_name> ( .cp(arg), ... );`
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
            if k < toks.len()
                && toks[k].kind == TokKind::Ident
                && let Some(after_ports) = skip_balanced(toks, k + 1, b'(', b')')
            {
                let port_open = k + 1;
                let port_close = after_ports - 1;
                rewrite_instance_ports(
                    src,
                    &toks[port_open + 1..port_close],
                    inout_ports,
                    child_ports,
                    edits,
                );
                i = after_ports;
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
            // Rewrite any non-passthrough references to parent inout ports inside `.p(expr)`.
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
    fn ternary_with_part_select_in_true_branch_rewrites_cleanly() {
        let src = r#"
module top (
    inout wire [7:0] dq,
    input wire oe,
    input wire [15:0] bus
);
    assign dq[7:0] = oe ? bus[7:0] : 8'bz;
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
