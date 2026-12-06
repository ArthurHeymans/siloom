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

/// Per-module port metadata: `inout` ports, `output` ports, and the ordered
/// list of all formal port names declared in the module header.
#[derive(Debug, Default, Clone)]
pub struct ModuleInoutInfo {
    pub inouts: BTreeSet<String>,
    pub outputs: BTreeSet<String>,
    pub ports: Vec<String>,
}

/// Map from module name to its `inout` port metadata.
pub type ModuleInoutMap = BTreeMap<String, ModuleInoutInfo>;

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
            let mut saw_quote = b == b'\'';
            let mut base: Option<u8> = None;
            let mut saw_digit_after_base = false;
            while i < len {
                let c = bytes[i];
                if saw_quote && base.is_none() {
                    if matches!(c, b's' | b'S') {
                        i += 1;
                        continue;
                    }
                    if matches!(c, b'b' | b'B' | b'o' | b'O' | b'd' | b'D' | b'h' | b'H') {
                        base = Some(c.to_ascii_lowercase());
                        i += 1;
                        // SystemVerilog permits whitespace (including newlines) between base and digits
                        // (e.g. `1'b ?`, `1'b\n?`, `1'b z`).
                        let mut ws = i;
                        while ws < len && bytes[ws].is_ascii_whitespace() {
                            ws += 1;
                        }
                        if ws > i && ws < len && matches!(bytes[ws], b'?' | b'z' | b'Z') {
                            let mut j = ws + 1;
                            while j < len && matches!(bytes[j], b'?' | b'z' | b'Z' | b'_') {
                                j += 1;
                            }
                            let followed_by_delim = j >= len
                                || bytes[j].is_ascii_whitespace()
                                || matches!(bytes[j], b':' | b';' | b')' | b',' | b'}' | b']');
                            if followed_by_delim {
                                i = j;
                                break;
                            }
                        }
                        continue;
                    }
                }
                if c.is_ascii_alphanumeric() || c == b'_' {
                    if base.is_some() && c != b'_' {
                        saw_digit_after_base = true;
                    }
                    i += 1;
                } else if c == b'\'' {
                    saw_quote = true;
                    i += 1;
                } else if c == b'?' && saw_quote && (base != Some(b'd') || !saw_digit_after_base) {
                    // Consume `?` as a Verilog based-literal wildcard/Z digit (e.g. `1'b?`, `4'b10??`)
                    // only when followed (after any run of `?`/`_`) by a token delimiter, never when
                    // it is the ternary conditional operator in compact expressions like `1'b1?a:1'bz`.
                    let mut j = i + 1;
                    while j < len && matches!(bytes[j], b'?' | b'_') {
                        j += 1;
                    }
                    let followed_by_delim = j >= len
                        || bytes[j].is_ascii_whitespace()
                        || matches!(bytes[j], b':' | b';' | b')' | b',' | b'}' | b']');
                    if followed_by_delim {
                        i = j;
                    } else {
                        break;
                    }
                } else {
                    break;
                }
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
/// `4'dz`, `4'oz`, `8'hzz`, `1'b z`, `(1'bz)`, etc.) — never an expression that
/// merely ends in `'bz`.
fn is_z_literal(expr: &str) -> bool {
    let mut s = expr.trim();
    // Strip balanced outer parentheses only when the opening `(` matches the final `)`.
    loop {
        let bytes = s.as_bytes();
        if bytes.len() < 2 || bytes[0] != b'(' || bytes[bytes.len() - 1] != b')' {
            break;
        }
        let mut depth = 0usize;
        let mut wraps_all = true;
        for (idx, &b) in bytes.iter().enumerate() {
            match b {
                b'(' => depth += 1,
                b')' => {
                    depth = depth.saturating_sub(1);
                    if depth == 0 && idx + 1 < bytes.len() {
                        wraps_all = false;
                        break;
                    }
                }
                _ => {}
            }
        }
        if wraps_all && depth == 0 {
            s = s[1..s.len() - 1].trim();
        } else {
            break;
        }
    }
    let s = s.to_ascii_lowercase();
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
    let Some(digits_raw) = rhs
        .strip_prefix('b')
        .or_else(|| rhs.strip_prefix('o'))
        .or_else(|| rhs.strip_prefix('d'))
        .or_else(|| rhs.strip_prefix('h'))
    else {
        return false;
    };
    let digits: String = digits_raw
        .chars()
        .filter(|&c| c != '_' && !c.is_ascii_whitespace())
        .collect();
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

/// Locate the end of a `task`/`function` declaration or DPI/extern prototype
/// starting at `pos`. Returns `Some((after_idx, is_prototype))`.
fn find_subprogram_end(src: &str, toks: &[Tok], pos: usize) -> Option<(usize, bool)> {
    if toks.get(pos)?.kind != TokKind::Ident {
        return None;
    }
    let end_kw = match tok_text(src, toks[pos]) {
        "task" => "endtask",
        "function" => "endfunction",
        _ => return None,
    };
    // Check if preceded in the same statement by `import`, `export`, or `extern`
    // (e.g. `import "DPI-C" [pure|context] function void foo();`), which has no `endfunction`.
    let mut is_proto = false;
    let mut back = pos;
    while back > 0 {
        back -= 1;
        if toks[back].kind == TokKind::Symbol(b';') {
            break;
        }
        if toks[back].kind == TokKind::Ident {
            let w = tok_text(src, toks[back]);
            if matches!(w, "import" | "export" | "extern") {
                is_proto = true;
                break;
            }
            if matches!(w, "endmodule" | "endtask" | "endfunction" | "end") {
                break;
            }
        }
    }
    if is_proto {
        let mut i = pos + 1;
        let mut depth = 0usize;
        while i < toks.len() {
            match toks[i].kind {
                TokKind::Symbol(b'(' | b'[' | b'{') => depth += 1,
                TokKind::Symbol(b')' | b']' | b'}') => depth = depth.saturating_sub(1),
                TokKind::Symbol(b';') if depth == 0 => return Some((i + 1, true)),
                _ => {}
            }
            i += 1;
        }
        return Some((toks.len(), true));
    }
    let mut i = pos + 1;
    while i < toks.len() {
        if toks[i].kind == TokKind::Ident && tok_text(src, toks[i]) == end_kw {
            return Some((i + 1, false));
        }
        i += 1;
    }
    Some((toks.len(), false))
}

/// Split `toks` on top-level commas (outside `()`, `[]`, `{}`).
fn split_top_level_commas(toks: &[Tok]) -> Vec<&[Tok]> {
    let mut parts = Vec::new();
    let mut depth = 0usize;
    let mut start = 0usize;
    for (idx, t) in toks.iter().enumerate() {
        match t.kind {
            TokKind::Symbol(b'(' | b'[' | b'{') => depth += 1,
            TokKind::Symbol(b')' | b']' | b'}') => depth = depth.saturating_sub(1),
            TokKind::Symbol(b',') if depth == 0 => {
                parts.push(&toks[start..idx]);
                start = idx + 1;
            }
            _ => {}
        }
    }
    if start < toks.len() || !parts.is_empty() {
        parts.push(&toks[start..]);
    }
    parts
}

/// Extract ordered formal port names from a parenthesized port list slice
/// (works for both ANSI `input wire [7:0] a, inout wire b, c` and non-ANSI `a, b, c`).
fn extract_ordered_ports(src: &str, port_toks: &[Tok]) -> Vec<String> {
    let mut ports = Vec::new();
    for item in split_top_level_commas(port_toks) {
        // Stop before any default value `= ...` at depth 0.
        let mut end = item.len();
        let mut depth = 0usize;
        for (idx, t) in item.iter().enumerate() {
            match t.kind {
                TokKind::Symbol(b'(' | b'[' | b'{') => depth += 1,
                TokKind::Symbol(b')' | b']' | b'}') => depth = depth.saturating_sub(1),
                TokKind::Symbol(b'=') if depth == 0 => {
                    end = idx;
                    break;
                }
                _ => {}
            }
        }
        // Strip trailing unpacked array dimensions `[...]`.
        let mut k = end;
        while k > 0 && item[k - 1].kind == TokKind::Symbol(b']') {
            let mut d = 0usize;
            let mut j = k;
            while j > 0 {
                j -= 1;
                match item[j].kind {
                    TokKind::Symbol(b']') => d += 1,
                    TokKind::Symbol(b'[') => {
                        d -= 1;
                        if d == 0 {
                            k = j;
                            break;
                        }
                    }
                    _ => {}
                }
            }
            if d != 0 {
                break;
            }
        }
        if k > 0 && item[k - 1].kind == TokKind::Ident {
            ports.push(tok_text(src, item[k - 1]).to_owned());
        }
    }
    ports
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

/// Parse a directional port declaration (`inout` or `output`) with optional qualifiers,
/// packed ranges, and comma-separated declarators.
fn parse_dir_port_decl(
    src: &str,
    toks: &[Tok],
    pos: usize,
    dir_kw: &str,
    in_port_header: bool,
) -> Option<(String, Vec<String>, usize)> {
    if toks.get(pos)?.kind != TokKind::Ident || tok_text(src, toks[pos]) != dir_kw {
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

    // Collect additional comma-separated declarators sharing this direction/type,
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

/// Collect port names declared by an `output ...` declaration (supporting any
/// SystemVerilog built-in or user-defined type such as `output bit x` or
/// `output my_t x, y`).
fn parse_output_port_names(
    src: &str,
    toks: &[Tok],
    pos: usize,
    in_port_header: bool,
) -> Option<(Vec<String>, usize)> {
    if toks.get(pos)?.kind != TokKind::Ident || tok_text(src, toks[pos]) != "output" {
        return None;
    }
    let mut end = pos + 1;
    let mut depth = 0usize;
    while end < toks.len() {
        match toks[end].kind {
            TokKind::Symbol(b'(' | b'[' | b'{') => depth += 1,
            TokKind::Symbol(b')' | b']' | b'}') => {
                if depth == 0 {
                    break;
                }
                depth -= 1;
            }
            TokKind::Symbol(b';') if depth == 0 => break,
            TokKind::Symbol(b',') if depth == 0 && in_port_header => {
                let mut peek = end + 1;
                // Skip leading SystemVerilog attribute instances `(* ... *)`.
                while peek + 1 < toks.len()
                    && toks[peek].kind == TokKind::Symbol(b'(')
                    && toks[peek + 1].kind == TokKind::Symbol(b'*')
                {
                    if let Some(after_attr) = skip_balanced(toks, peek, b'(', b')') {
                        peek = after_attr;
                    } else {
                        break;
                    }
                }
                if let Some(&next) = toks.get(peek)
                    && next.kind == TokKind::Ident
                    && matches!(tok_text(src, next), "input" | "output" | "inout" | "ref")
                {
                    break;
                }
            }
            _ => {}
        }
        end += 1;
    }
    if end <= pos + 1 {
        return None;
    }
    let names = extract_ordered_ports(src, &toks[pos + 1..end]);
    if names.is_empty() {
        return None;
    }
    Some((names, end))
}

fn parse_inout_decl(
    src: &str,
    toks: &[Tok],
    pos: usize,
    in_port_header: bool,
) -> Option<(String, Vec<String>, usize)> {
    parse_dir_port_decl(src, toks, pos, "inout", in_port_header)
}

/// Collect `(module_name -> ModuleInoutInfo)` for every module declared in `src`
/// (including modules without their own `inout` ports so implicit `.name`/`.*`
/// connections to ordinary children can be rewritten or validated), ignoring
/// `task`/`function` subprogram arguments.
pub fn collect_module_inout_ports(src: &str) -> ModuleInoutMap {
    let mut out = ModuleInoutMap::new();
    if !src.contains("module") {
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
        let mut inouts = BTreeSet::new();
        let mut outputs = BTreeSet::new();
        let mut k = after_name;
        while k < mod_end {
            if let Some((after_sub, _)) = find_subprogram_end(src, &toks, k) {
                k = after_sub.min(mod_end);
                continue;
            }
            if toks[k].kind == TokKind::Ident {
                let w = tok_text(src, toks[k]);
                let in_hdr = port_list.is_some_and(|(po, pc)| k > po && k < pc);
                if w == "inout"
                    && let Some((_, names, next_k)) = parse_inout_decl(src, &toks, k, in_hdr)
                {
                    inouts.extend(names);
                    k = next_k;
                    continue;
                }
                if w == "output"
                    && let Some((names, next_k)) = parse_output_port_names(src, &toks, k, in_hdr)
                {
                    outputs.extend(names);
                    k = next_k;
                    continue;
                }
            }
            k += 1;
        }
        let ports = port_list
            .map(|(po, pc)| extract_ordered_ports(src, &toks[po + 1..pc]))
            .unwrap_or_default();
        let entry = out.entry(mod_name).or_default();
        entry.inouts.extend(inouts);
        entry.outputs.extend(outputs);
        if entry.ports.is_empty() {
            entry.ports = ports;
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
    let t_toks = strip_outer_parens(&rhs_toks[q_rel + 1..c_rel]);
    let f_toks = strip_outer_parens(&rhs_toks[c_rel + 1..]);
    if t_toks.is_empty() || f_toks.is_empty() {
        return None;
    }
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
/// Returns `Ok(None)` if `src` has no `inout` ports, or `Err` on unsupported inout usage.
pub fn rewrite_inout_source(src: &str) -> Result<Option<String>, String> {
    let local = collect_module_inout_ports(src);
    rewrite_inout_source_with_children(src, &local)
}

/// Rewrite `inout` ports, tri-state assignments, and hierarchical `.child(parent)`
/// / positional pass-through connections scoped strictly per `module ... endmodule`
/// and by instantiated child module name.
pub fn rewrite_inout_source_with_children(
    src: &str,
    child_module_inouts: &ModuleInoutMap,
) -> Result<Option<String>, String> {
    let local_map = if src.contains("inout") {
        collect_module_inout_ports(src)
    } else {
        ModuleInoutMap::new()
    };
    let has_local_inouts = local_map.values().any(|info| !info.inouts.is_empty());
    let has_child_inouts = child_module_inouts
        .values()
        .any(|info| !info.inouts.is_empty());
    if !has_local_inouts && !has_child_inouts {
        return Ok(None);
    }

    let toks = tokenize(src);
    let mut edits: Vec<(usize, usize, String)> = Vec::new();
    let empty_inouts = BTreeSet::new();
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

        let inout_ports = local_map
            .get(&mod_name)
            .map(|info| &info.inouts)
            .unwrap_or(&empty_inouts);
        if !inout_ports.is_empty() || !child_module_inouts.is_empty() {
            let port_list = find_module_port_list(&toks, mod_start)
                .map(|(po, pc)| (po - mod_start, pc - mod_start));
            rewrite_module_tokens(
                src,
                &toks[mod_start..mod_end],
                port_list,
                inout_ports,
                child_module_inouts,
                &mut edits,
            )?;
        }

        i = (mod_end + 1).min(toks.len());
    }

    if edits.is_empty() {
        return Ok(None);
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
    Ok(Some(out))
}

/// Rewrite references to module-level `inout` ports inside a `task ... endtask`
/// or `function ... endfunction` body while respecting shadowed formals, local
/// variable declarations, and the subprogram's own name.
fn rewrite_subprogram(
    src: &str,
    sub_toks: &[Tok],
    inout_ports: &BTreeSet<String>,
    edits: &mut Vec<(usize, usize, String)>,
) {
    // Find the end of the subprogram header (`;` at depth 0).
    let mut hdr_semi = None;
    let mut depth = 0usize;
    let mut hdr_paren: Option<(usize, usize)> = None;
    for (idx, t) in sub_toks.iter().enumerate() {
        match t.kind {
            TokKind::Symbol(b'(') => {
                if depth == 0
                    && hdr_paren.is_none()
                    && let Some(after) = skip_balanced(sub_toks, idx, b'(', b')')
                {
                    hdr_paren = Some((idx, after - 1));
                }
                depth += 1;
            }
            TokKind::Symbol(b'[' | b'{') => depth += 1,
            TokKind::Symbol(b')' | b']' | b'}') => depth = depth.saturating_sub(1),
            TokKind::Symbol(b';') if depth == 0 => {
                hdr_semi = Some(idx);
                break;
            }
            _ => {}
        }
    }
    let Some(hdr_end) = hdr_semi else {
        return;
    };

    let mut shadowed: BTreeSet<String> = BTreeSet::new();
    // Subprogram name is the last identifier before `(` (if present) or `;`.
    let name_before = hdr_paren.map(|(po, _)| po).unwrap_or(hdr_end);
    if name_before > 0 && sub_toks[name_before - 1].kind == TokKind::Ident {
        shadowed.insert(tok_text(src, sub_toks[name_before - 1]).to_owned());
    }
    // ANSI formal arguments in `(...)`.
    if let Some((po, pc)) = hdr_paren {
        for arg in extract_ordered_ports(src, &sub_toks[po + 1..pc]) {
            shadowed.insert(arg);
        }
    }

    // Walk the body after the header `;` with lexical `begin ... end` scope
    // tracking so inner-block declarations never leak shadowing past `end`.
    let mut scopes: Vec<BTreeSet<String>> = vec![shadowed];
    let is_shadowed = |scopes: &[BTreeSet<String>], w: &str| scopes.iter().any(|s| s.contains(w));
    let body_end = sub_toks.len().saturating_sub(1); // exclude `endtask`/`endfunction`
    let mut k = hdr_end + 1;
    while k < body_end {
        if sub_toks[k].kind == TokKind::Ident {
            let kw = tok_text(src, sub_toks[k]);
            if kw == "begin" {
                scopes.push(BTreeSet::new());
                k += 1;
                // Skip optional named block label `: label`.
                if k + 1 < body_end
                    && sub_toks[k].kind == TokKind::Symbol(b':')
                    && sub_toks[k + 1].kind == TokKind::Ident
                {
                    k += 2;
                }
                continue;
            }
            if kw == "end" {
                if scopes.len() > 1 {
                    scopes.pop();
                }
                k += 1;
                // Skip optional closing block label `: label`.
                if k + 1 < body_end
                    && sub_toks[k].kind == TokKind::Symbol(b':')
                    && sub_toks[k + 1].kind == TokKind::Ident
                {
                    k += 2;
                }
                continue;
            }
            if matches!(
                kw,
                "input"
                    | "output"
                    | "inout"
                    | "ref"
                    | "logic"
                    | "reg"
                    | "wire"
                    | "bit"
                    | "int"
                    | "integer"
                    | "byte"
                    | "shortint"
                    | "longint"
                    | "real"
                    | "time"
                    | "localparam"
                    | "parameter"
                    | "genvar"
            ) {
                // Find statement `;` at depth 0.
                let mut semi = k + 1;
                let mut d = 0usize;
                while semi < body_end {
                    match sub_toks[semi].kind {
                        TokKind::Symbol(b'(' | b'[' | b'{') => d += 1,
                        TokKind::Symbol(b')' | b']' | b'}') => d = d.saturating_sub(1),
                        TokKind::Symbol(b';') if d == 0 => break,
                        _ => {}
                    }
                    semi += 1;
                }
                for item in split_top_level_commas(&sub_toks[k..semi]) {
                    // Extract declared variable name and also rewrite any initializer RHS.
                    let mut eq_pos = None;
                    let mut d2 = 0usize;
                    for (idx, t) in item.iter().enumerate() {
                        match t.kind {
                            TokKind::Symbol(b'(' | b'[' | b'{') => d2 += 1,
                            TokKind::Symbol(b')' | b']' | b'}') => d2 = d2.saturating_sub(1),
                            TokKind::Symbol(b'=') if d2 == 0 => {
                                eq_pos = Some(idx);
                                break;
                            }
                            _ => {}
                        }
                    }
                    let lhs_end = eq_pos.unwrap_or(item.len());
                    if let Some(cur) = scopes.last_mut() {
                        for name in extract_ordered_ports(src, &item[..lhs_end]) {
                            cur.insert(name);
                        }
                    }
                    if let Some(ep) = eq_pos {
                        let rhs = &item[ep + 1..];
                        for (rel, &rt) in rhs.iter().enumerate() {
                            let prev_dot = rel > 0 && rhs[rel - 1].kind == TokKind::Symbol(b'.');
                            if !prev_dot && rt.kind == TokKind::Ident {
                                let w = tok_text(src, rt);
                                if inout_ports.contains(w) && !is_shadowed(&scopes, w) {
                                    edits.push((rt.start, rt.end, format!("{w}{IN_SUFFIX}")));
                                }
                            }
                        }
                    }
                }
                k = (semi + 1).min(body_end);
                continue;
            }
        }

        let prev_dot = k > 0 && sub_toks[k - 1].kind == TokKind::Symbol(b'.');
        if !prev_dot && sub_toks[k].kind == TokKind::Ident {
            let w = tok_text(src, sub_toks[k]);
            if inout_ports.contains(w) && !is_shadowed(&scopes, w) {
                edits.push((
                    sub_toks[k].start,
                    sub_toks[k].end,
                    format!("{w}{IN_SUFFIX}"),
                ));
            }
        }
        k += 1;
    }
}

/// Check whether an lvalue expression (outside `[...]` index selectors and `.member`
/// accesses) directly targets any port in `inout_ports`, returning the first match.
fn lvalue_targets_inout<'a>(
    src: &'a str,
    lhs: &[Tok],
    inout_ports: &BTreeSet<String>,
) -> Option<&'a str> {
    let mut br_depth = 0usize;
    for (rel, &lt) in lhs.iter().enumerate() {
        match lt.kind {
            TokKind::Symbol(b'[') => br_depth += 1,
            TokKind::Symbol(b']') => br_depth = br_depth.saturating_sub(1),
            TokKind::Ident if br_depth == 0 => {
                let prev_dot = rel > 0 && lhs[rel - 1].kind == TokKind::Symbol(b'.');
                if !prev_dot && inout_ports.contains(tok_text(src, lt)) {
                    return Some(tok_text(src, lt));
                }
            }
            _ => {}
        }
    }
    None
}

/// Find the top-level `=` (not `==`, `!=`, `<=`, `>=`) in an assignment item.
fn find_top_level_assign_eq(item: &[Tok]) -> Option<usize> {
    let mut d = 0usize;
    item.iter().enumerate().find_map(|(k, tk)| {
        match tk.kind {
            TokKind::Symbol(b'(' | b'[' | b'{') => d += 1,
            TokKind::Symbol(b')' | b']' | b'}') => d = d.saturating_sub(1),
            TokKind::Symbol(b'=')
                if d == 0
                    && !matches!(item.get(k + 1).map(|x| x.kind), Some(TokKind::Symbol(b'=')))
                    && !matches!(
                        item.get(k.saturating_sub(1)).map(|x| x.kind),
                        Some(TokKind::Symbol(b'!' | b'<' | b'>' | b'='))
                    ) =>
            {
                return Some(k);
            }
            _ => {}
        }
        None
    })
}

fn rewrite_module_tokens(
    src: &str,
    toks: &[Tok],
    port_list: Option<(usize, usize)>,
    inout_ports: &BTreeSet<String>,
    child_module_inouts: &ModuleInoutMap,
    edits: &mut Vec<(usize, usize, String)>,
) -> Result<(), String> {
    let mut i = 0usize;
    while i < toks.len() {
        // Handle `task ... endtask`, `function ... endfunction`, and DPI/extern prototypes.
        if let Some((after_sub, is_proto)) = find_subprogram_end(src, toks, i) {
            if !is_proto {
                rewrite_subprogram(src, &toks[i..after_sub], inout_ports, edits);
            }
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

        // 2. Continuous assignment `assign <lhs1> = <rhs1> [, <lhs2> = <rhs2>]*;`
        if !inout_ports.is_empty() && t.kind == TokKind::Ident && tok_text(src, t) == "assign" {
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
            if semi < toks.len() {
                let items = split_top_level_commas(&toks[i + 1..semi]);
                // Single-item tri-state assignment `assign <P>[slice] = <tristate_rhs>;`
                if items.len() == 1 {
                    let item = items[0];
                    if let Some(eq_idx) = find_top_level_assign_eq(item)
                        && let Some(&lhs_tok) = item.first()
                        && lhs_tok.kind == TokKind::Ident
                        && inout_ports.contains(tok_text(src, lhs_tok))
                    {
                        let lhs_name = tok_text(src, lhs_tok);
                        let mut k = 1usize;
                        let mut lhs_ok = true;
                        while k < eq_idx {
                            if let Some(after_br) = skip_balanced(item, k, b'[', b']') {
                                k = after_br;
                            } else {
                                lhs_ok = false;
                                break;
                            }
                        }
                        if lhs_ok && eq_idx + 1 < item.len() {
                            if let Some((data_s, oe_s)) =
                                lower_tristate_rhs(src, &item[eq_idx + 1..], inout_ports)
                            {
                                let slice_str = if eq_idx > 1 {
                                    rewrite_expr_idents(
                                        &src[item[1].start..item[eq_idx - 1].end],
                                        inout_ports,
                                    )
                                } else {
                                    String::new()
                                };
                                let repl = format!(
                                    "assign {lhs_name}{OUT_SUFFIX}{slice_str} = {data_s}; assign {lhs_name}{OE_SUFFIX}{slice_str} = {oe_s};"
                                );
                                edits.push((t.start, toks[semi].end, repl));
                                i = semi + 1;
                                continue;
                            }
                            return Err(format!(
                                "unsupported continuous assignment to inout port `{lhs_name}`: expected tri-state conditional with Z branch"
                            ));
                        }
                    }
                }

                // Reject any other continuous assignment whose lvalue targets an inout port
                // (e.g. concatenated lvalue `assign {p, y} = ...;` or multi-item `assign y = a, p = b;`),
                // while allowing inout reads inside index expressions like `assign y[p] = a;`.
                for item in &items {
                    if let Some(eq_idx) = find_top_level_assign_eq(item)
                        && let Some(target) =
                            lvalue_targets_inout(src, &item[..eq_idx], inout_ports)
                    {
                        return Err(format!(
                            "unsupported continuous assignment targeting inout port `{target}`"
                        ));
                    }
                }
            }
        }

        // 3. Instantiation of a known child module (either the child has `inout` ports
        //    or this parent has `inout` ports that may bind via `.name`/`.*`):
        //    `<child_mod> [#(...)] <inst1> [range] ( ... ) [, <inst2> ( ... )]* ;`
        if t.kind == TokKind::Ident
            && let Some(child_info) = child_module_inouts.get(tok_text(src, t))
            && (!child_info.inouts.is_empty() || !inout_ports.is_empty())
        {
            let child_mod = tok_text(src, t);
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
                    child_mod,
                    &toks[port_pos + 1..after_ports - 1],
                    inout_ports,
                    child_info,
                    edits,
                )?;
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
    Ok(())
}

/// Match `<parent_inout>[slice]*` and return `(parent_port_name, slice_str)`.
fn match_parent_inout_slice<'a>(
    src: &'a str,
    arg_toks: &[Tok],
    parent_inouts: &BTreeSet<String>,
) -> Option<(&'a str, &'a str)> {
    if arg_toks.is_empty()
        || arg_toks[0].kind != TokKind::Ident
        || !parent_inouts.contains(tok_text(src, arg_toks[0]))
    {
        return None;
    }
    let mut k = 1usize;
    while k < arg_toks.len() {
        k = skip_balanced(arg_toks, k, b'[', b']')?;
    }
    let p = tok_text(src, arg_toks[0]);
    let slice = if arg_toks.len() > 1 {
        &src[arg_toks[1].start..arg_toks[arg_toks.len() - 1].end]
    } else {
        ""
    };
    Some((p, slice))
}

fn rewrite_instance_ports(
    src: &str,
    child_mod: &str,
    toks: &[Tok],
    parent_inouts: &BTreeSet<String>,
    child_info: &ModuleInoutInfo,
    edits: &mut Vec<(usize, usize, String)>,
) -> Result<(), String> {
    let items = split_top_level_commas(toks);
    // Track explicitly named child ports so `.*` only expands unbound non-inout ports
    // whose same-named parent signal is a split `inout`.
    let explicit_named: BTreeSet<&str> = items
        .iter()
        .filter_map(|item| {
            if item.len() >= 2
                && item[0].kind == TokKind::Symbol(b'.')
                && item[1].kind == TokKind::Ident
            {
                Some(tok_text(src, item[1]))
            } else {
                None
            }
        })
        .collect();

    for (arg_idx, item) in items.into_iter().enumerate() {
        if item.is_empty() {
            if let Some(cp) = child_info.ports.get(arg_idx)
                && child_info.inouts.contains(cp)
            {
                return Err(format!(
                    "empty positional connection #{arg_idx} to inout port `{cp}` of `{child_mod}` is not supported"
                ));
            }
            continue;
        }
        // Named or implicit-named port connection (`.port(expr)`, `.name`, `.*`).
        if item[0].kind == TokKind::Symbol(b'.') {
            if item.len() >= 3
                && item[1].kind == TokKind::Ident
                && let Some(after_arg) = skip_balanced(item, 2, b'(', b')')
            {
                let cp = tok_text(src, item[1]);
                let arg_toks = &item[3..after_arg - 1];
                if child_info.inouts.contains(cp)
                    && let Some((p, slice)) = match_parent_inout_slice(src, arg_toks, parent_inouts)
                {
                    let repl = format!(
                        ".{cp}{IN_SUFFIX}({p}{IN_SUFFIX}{slice}), .{cp}{OUT_SUFFIX}({p}{OUT_SUFFIX}{slice}), .{cp}{OE_SUFFIX}({p}{OE_SUFFIX}{slice})"
                    );
                    edits.push((item[0].start, item[after_arg - 1].end, repl));
                    continue;
                }
                if child_info.outputs.contains(cp)
                    && let Some(target) = lvalue_targets_inout(src, arg_toks, parent_inouts)
                {
                    return Err(format!(
                        "named connection `.{cp}(...)` connects output port of `{child_mod}` to parent inout port `{target}`"
                    ));
                }
                for (rel_idx, &at) in arg_toks.iter().enumerate() {
                    let prev_dot =
                        rel_idx > 0 && arg_toks[rel_idx - 1].kind == TokKind::Symbol(b'.');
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
                continue;
            }
            // Implicit named `.name` (SystemVerilog 23.3.2.3).
            if item.len() == 2 && item[1].kind == TokKind::Ident {
                let cp = tok_text(src, item[1]);
                if child_info.inouts.contains(cp) {
                    if parent_inouts.contains(cp) {
                        let repl = format!(".{cp}{IN_SUFFIX}, .{cp}{OUT_SUFFIX}, .{cp}{OE_SUFFIX}");
                        edits.push((item[0].start, item[1].end, repl));
                        continue;
                    }
                    return Err(format!(
                        "implicit named connection `.{cp}` to inout port of `{child_mod}` requires a matching parent inout port"
                    ));
                }
                if parent_inouts.contains(cp) {
                    if child_info.outputs.contains(cp) {
                        return Err(format!(
                            "implicit named connection `.{cp}` connects output port of `{child_mod}` to parent inout port `{cp}`"
                        ));
                    }
                    edits.push((
                        item[0].start,
                        item[1].end,
                        format!(".{cp}({cp}{IN_SUFFIX})"),
                    ));
                }
                continue;
            }
            // Wildcard `.*`: explicitly bind any non-inout child input port whose name
            // matches a split parent `inout` port to `<name>__siloom_in`, and reject
            // child output ports implicitly driving a parent `inout` port.
            if item.len() == 2 && item[1].kind == TokKind::Symbol(b'*') {
                let mut extra = Vec::new();
                for cp in &child_info.ports {
                    if !child_info.inouts.contains(cp)
                        && parent_inouts.contains(cp)
                        && !explicit_named.contains(cp.as_str())
                    {
                        if child_info.outputs.contains(cp) {
                            return Err(format!(
                                "wildcard `.*` connects output port `{cp}` of `{child_mod}` to parent inout port `{cp}`"
                            ));
                        }
                        extra.push(format!(".{cp}({cp}{IN_SUFFIX})"));
                    }
                }
                if !extra.is_empty() {
                    edits.push((
                        item[0].start,
                        item[1].end,
                        format!("{}, .*", extra.join(", ")),
                    ));
                }
            }
            continue;
        }

        // Positional port connection: expand inout formals into their 3-port triple
        // matching the child module's rewritten header order.
        if let Some(cp) = child_info.ports.get(arg_idx)
            && child_info.inouts.contains(cp)
        {
            if let Some((p, slice)) = match_parent_inout_slice(src, item, parent_inouts) {
                let repl =
                    format!("{p}{IN_SUFFIX}{slice}, {p}{OUT_SUFFIX}{slice}, {p}{OE_SUFFIX}{slice}");
                edits.push((item[0].start, item[item.len() - 1].end, repl));
                continue;
            }
            return Err(format!(
                "positional connection #{arg_idx} to inout port `{cp}` of `{child_mod}` must connect to a parent inout port"
            ));
        }

        if let Some(cp) = child_info.ports.get(arg_idx)
            && child_info.outputs.contains(cp)
            && let Some(target) = lvalue_targets_inout(src, item, parent_inouts)
        {
            return Err(format!(
                "positional connection #{arg_idx} connects output port `{cp}` of `{child_mod}` to parent inout port `{target}`"
            ));
        }

        for (rel_idx, &at) in item.iter().enumerate() {
            let prev_dot = rel_idx > 0 && item[rel_idx - 1].kind == TokKind::Symbol(b'.');
            if !prev_dot && at.kind == TokKind::Ident && parent_inouts.contains(tok_text(src, at)) {
                edits.push((
                    at.start,
                    at.end,
                    format!("{}{IN_SUFFIX}", tok_text(src, at)),
                ));
            }
        }
    }
    Ok(())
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
        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite module a");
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
        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite");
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
        assert!(map["only_task"].inouts.is_empty());
        assert!(map["multi"].inouts.contains("a"));
        assert!(map["multi"].inouts.contains("b"));

        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite multi");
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
        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite");
        assert!(out.contains("/* inout wire fake; pad = 0; */"));
        assert!(out.contains("\"pad inout\""));
        assert!(out.contains(".dq__siloom_in(pad__siloom_in)"));
        assert!(
            out.contains(".dq(pad__siloom_in)"),
            "unrelated submodule port should not expand to triple:\n{out}"
        );
    }

    #[test]
    fn positional_child_inouts_expand_in_order_and_reject_non_inout() {
        let src = r#"
module child (
    inout wire dq,
    input wire x
);
    assign dq = x ? 1'b1 : 1'bz;
endmodule

module top (
    inout wire [1:0] pad,
    input wire a,
    input wire b
);
    child u0 (pad[0], a), u1 (pad[1], b);
endmodule
"#;
        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite");
        assert!(
            out.contains("child u0 (pad__siloom_in[0], pad__siloom_out[0], pad__siloom_oe[0], a)"),
            "first positional instance not expanded:\n{out}"
        );
        assert!(
            out.contains("u1 (pad__siloom_in[1], pad__siloom_out[1], pad__siloom_oe[1], b)"),
            "second positional instance not expanded:\n{out}"
        );

        let bad = r#"
module child (inout wire dq, input wire x);
    assign dq = x ? 1'b1 : 1'bz;
endmodule
module top (inout wire pad, input wire sig);
    child u0 (sig, pad);
endmodule
"#;
        assert!(
            rewrite_inout_source(bad).is_err(),
            "non-inout positional connection to child inout must fail explicitly"
        );
    }

    #[test]
    fn compact_ternary_parenthesized_z_and_unsupported_assign() {
        let src = r#"
module top (
    inout wire p0,
    inout wire p1,
    inout wire [3:0] p2,
    input wire a,
    input wire [3:0] d
);
    assign p0 = 1'b1?a:1'bz;
    assign p1 = a ? a : (1'bz);
    assign p2 = a ? d : 4'dz;
endmodule
"#;
        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite");
        assert!(
            out.contains("assign p0__siloom_out = a; assign p0__siloom_oe = (1'b1) ? '1 : '0;"),
            "compact ternary without spaces failed:\n{out}"
        );
        assert!(
            out.contains("assign p1__siloom_out = a; assign p1__siloom_oe = (a) ? '1 : '0;"),
            "parenthesized Z branch failed:\n{out}"
        );
        assert!(
            out.contains("assign p2__siloom_out = d; assign p2__siloom_oe = (a) ? '1 : '0;"),
            "decimal Z literal failed:\n{out}"
        );
        assert!(is_z_literal("4'oz"));
        assert!(is_z_literal("1'b z"));

        let unsupported = r#"
module top (inout wire p, input wire a);
    assign p = a;
endmodule
"#;
        assert!(
            rewrite_inout_source(unsupported).is_err(),
            "unsupported non-tristate assign to inout must fail explicitly"
        );
    }

    #[test]
    fn subprograms_rewrite_module_inouts_respect_shadowing_and_dpi_prototypes() {
        let src = r#"
module top (
    inout wire p,
    input wire oe,
    input wire d,
    output wire y0,
    output wire y1,
    output wire y2
);
    import "DPI-C" function void ext_fn();

    function automatic logic sample();
        return p;
    endfunction

    function automatic logic shadowed_arg(input logic p);
        return p;
    endfunction

    function automatic logic shadowed_local();
        logic p;
        p = 1'b0;
        return p;
    endfunction

    assign p = oe ? d : 1'bz;
    assign y0 = sample();
    assign y1 = shadowed_arg(1'b1);
    assign y2 = shadowed_local();
endmodule
"#;
        let out = rewrite_inout_source(src)
            .expect("ok")
            .expect("should rewrite");
        assert!(
            out.contains("function automatic logic sample();\n        return p__siloom_in;"),
            "unshadowed inout read in function was not rewritten:\n{out}"
        );
        assert!(
            out.contains(
                "function automatic logic shadowed_arg(input logic p);\n        return p;"
            ),
            "shadowed formal was wrongly rewritten:\n{out}"
        );
        assert!(
            out.contains("logic p;\n        p = 1'b0;\n        return p;"),
            "shadowed local was wrongly rewritten:\n{out}"
        );
        assert!(
            out.contains("assign p__siloom_out = d;"),
            "DPI prototype broke subsequent rewriting:\n{out}"
        );
    }

    #[test]
    fn round3_edge_cases_parent_no_inouts_empty_slot_dot_star_block_scope_and_assign_lvalues() {
        // 1. Parent with no inouts instantiating a child with inouts (same file & multi-file).
        let child_src = r#"
module child (inout wire dq, input wire x);
    assign dq = x ? 1'b1 : 1'bz;
endmodule
"#;
        let parent_only_src = r#"
module top (input wire w, input wire a);
    child u0 (w, a);
endmodule
"#;
        let same_file = format!("{child_src}\n{parent_only_src}");
        assert!(
            rewrite_inout_source(&same_file).is_err(),
            "parent without inouts passing non-inout positionally to child inout must fail"
        );
        let child_map = collect_module_inout_ports(child_src);
        assert!(
            rewrite_inout_source_with_children(parent_only_src, &child_map).is_err(),
            "multi-file parent without inouts passing non-inout positionally must fail"
        );

        // 2. Empty positional slot for a child inout must fail explicitly.
        let empty_slot = format!(
            "{child_src}\nmodule top (inout wire pad, input wire a);\n    child u0 (, a);\nendmodule\n"
        );
        assert!(
            rewrite_inout_source(&empty_slot).is_err(),
            "empty positional slot for child inout must fail"
        );

        // 3. `.*` and `.name` implicit named connections must not be treated as positional.
        let dot_star = format!(
            "{child_src}\nmodule top (inout wire dq, input wire x);\n    child u0 (.*);\n    child u1 (.x, .dq);\nendmodule\n"
        );
        let ds_out = rewrite_inout_source(&dot_star)
            .expect("dot-star and .name should succeed")
            .expect("should rewrite");
        assert!(ds_out.contains("child u0 (.*);"), "unexpected:\n{ds_out}");
        assert!(
            ds_out.contains("child u1 (.x, .dq__siloom_in, .dq__siloom_out, .dq__siloom_oe);"),
            "implicit .dq not expanded:\n{ds_out}"
        );

        // 4. Based literal `?` digit (`1'b?`) alongside compact ternary (`1'b1?a:1'bz`).
        let z_qmark = r#"
module top (inout wire p0, inout wire p1, input wire oe, input wire data);
    assign p0 = oe ? 1'b? : data;
    assign p1 = 1'b1?data:1'bz;
endmodule
"#;
        let zq_out = rewrite_inout_source(z_qmark)
            .expect("1'b? and compact ternary should both succeed")
            .expect("should rewrite");
        assert!(
            zq_out.contains("assign p0__siloom_out = data; assign p0__siloom_oe = (oe) ? '0 : '1;"),
            "1'b? Z branch failed:\n{zq_out}"
        );
        assert!(
            zq_out
                .contains("assign p1__siloom_out = data; assign p1__siloom_oe = (1'b1) ? '1 : '0;"),
            "compact ternary failed:\n{zq_out}"
        );

        // 5. Subprogram inner `begin : inner logic p; ... end` must not leak shadowing to `return p;`.
        let block_scope = r#"
module top (inout wire p, input wire oe, input wire d, output wire y);
    function automatic logic f();
        begin : inner
            logic p;
            p = 1'b0;
        end
        return p;
    endfunction
    assign p = oe ? d : 1'bz;
    assign y = f();
endmodule
"#;
        let bs_out = rewrite_inout_source(block_scope)
            .expect("block scope ok")
            .expect("should rewrite");
        assert!(
            bs_out.contains(
                "logic p;\n            p = 1'b0;\n        end\n        return p__siloom_in;"
            ),
            "inner block shadowing leaked to outer return:\n{bs_out}"
        );

        // 6. Concatenated and comma-chained continuous assign targeting an inout must fail.
        let concat_assign = r#"
module top (inout wire p, output wire y, input wire a, input wire b);
    assign {p, y} = {a, b};
endmodule
"#;
        assert!(
            rewrite_inout_source(concat_assign).is_err(),
            "concatenated lvalue targeting inout must fail"
        );
        let multi_assign = r#"
module top (inout wire p, output wire y, input wire a, input wire b);
    assign y = a, p = b;
endmodule
"#;
        assert!(
            rewrite_inout_source(multi_assign).is_err(),
            "comma-chained continuous assign targeting inout must fail"
        );
    }

    #[test]
    fn round4_edge_cases_implicit_inout_input_selector_read_spaced_z_and_end_label() {
        // 1. Implicit `.x` and `.*` when parent has `inout x` and child has `input x`.
        let src = r#"
module child (inout wire dq, input wire x);
    assign dq = x ? 1'b1 : 1'bz;
endmodule

module top (
    inout wire dq,
    inout wire x,
    input wire oe,
    input wire d,
    output wire [1:0] y
);
    child u0 (.dq, .x);
    child u1 (.*);
    assign y[x] = d;
    assign x = oe ? 1'b ? : d;
    function automatic logic f();
        begin : x
            logic x;
            x = 1'b0;
        end : x
        return x;
    endfunction
endmodule
"#;
        let out = rewrite_inout_source(src)
            .expect("round4 cases should succeed")
            .expect("should rewrite");
        assert!(
            out.contains(
                "child u0 (.dq__siloom_in, .dq__siloom_out, .dq__siloom_oe, .x(x__siloom_in));"
            ),
            "implicit .x for parent inout not rewritten:\n{out}"
        );
        assert!(
            out.contains("child u1 (.x(x__siloom_in), .*);"),
            "wildcard .* did not bind parent inout x:\n{out}"
        );
        assert!(
            out.contains("assign y[x__siloom_in] = d;"),
            "LHS index selector read should rewrite to x__siloom_in:\n{out}"
        );
        assert!(
            out.contains("assign x__siloom_out = d; assign x__siloom_oe = (oe) ? '0 : '1;"),
            "spaced Z digit `1'b ?` failed:\n{out}"
        );
        assert!(
            out.contains("end : x\n        return x__siloom_in;"),
            "closing block label `end : x` was wrongly rewritten:\n{out}"
        );
    }

    #[test]
    fn round5_edge_cases_ordinary_child_implicit_output_selector_and_multiline_z() {
        // 1. Ordinary child (no inouts) in a separate file instantiated via `.x` and `.*`.
        let child_in = r#"
module sink (input wire x, output wire y);
    assign y = x;
endmodule
"#;
        let parent_src = r#"
module top (inout wire x, input wire oe, input wire d, output wire y0, output wire y1);
    sink u0 (.x, .y(y0));
    sink u1 (.*, .y(y1));
    assign x = oe ? 1'b
        ? : d;
endmodule
"#;
        let mut child_map = collect_module_inout_ports(child_in);
        for (m, info) in collect_module_inout_ports(parent_src) {
            let e = child_map.entry(m).or_default();
            e.inouts.extend(info.inouts);
            e.outputs.extend(info.outputs);
            if e.ports.is_empty() {
                e.ports = info.ports;
            }
        }
        let out = rewrite_inout_source_with_children(parent_src, &child_map)
            .expect("ordinary child + multiline Z should succeed")
            .expect("should rewrite");
        assert!(
            out.contains("sink u0 (.x(x__siloom_in), .y(y0));"),
            "ordinary child `.x` not rewritten:\n{out}"
        );
        assert!(
            out.contains("sink u1 (.x(x__siloom_in), .*, .y(y1));"),
            "ordinary child `.*` not expanded:\n{out}"
        );
        assert!(
            out.contains("assign x__siloom_out = d; assign x__siloom_oe = (oe) ? '0 : '1;"),
            "multiline `1'b\\n?` Z literal failed:\n{out}"
        );

        // 2. Child output implicitly connected to parent inout via `.x` or `.*` must fail.
        let child_out_dot = r#"
module drv (output wire x);
    assign x = 1'b1;
endmodule
module top (inout wire x);
    drv u0 (.x);
endmodule
"#;
        assert!(
            rewrite_inout_source(child_out_dot).is_err(),
            "implicit `.x` connecting child output to parent inout must fail"
        );
        let child_out_star = r#"
module drv (output wire x);
    assign x = 1'b1;
endmodule
module top (inout wire x);
    drv u0 (.*);
endmodule
"#;
        assert!(
            rewrite_inout_source(child_out_star).is_err(),
            "wildcard `.*` connecting child output to parent inout must fail"
        );

        // 3. Selector read on split tri-state lvalue (`assign p[idx] = ...`).
        let sel_src = r#"
module top (inout wire [1:0] p, inout wire idx, input wire oe, input wire d);
    assign p[idx] = oe ? d : 1'bz;
    assign idx = 1'b0 ? 1'b0 : 1'bz;
endmodule
"#;
        let sel_out = rewrite_inout_source(sel_src)
            .expect("tri-state lvalue selector should succeed")
            .expect("should rewrite");
        assert!(
            sel_out.contains("assign p__siloom_out[idx__siloom_in] = d; assign p__siloom_oe[idx__siloom_in] = (oe) ? '1 : '0;"),
            "tri-state lvalue selector not rewritten:\n{sel_out}"
        );
    }

    #[test]
    fn round6_edge_cases_output_bit_explicit_and_positional_child_output_and_index_read() {
        // 1. `output bit x` must be recorded in `outputs` and rejected for `.x`, `.*`, `.x(x)`, `(x)`.
        let drv = "module drv (output bit x); assign x = 1'b1; endmodule\n";
        for inst in ["drv u (.x);", "drv u (.*);", "drv u (.x(x));", "drv u (x);"] {
            let src = format!("{drv}module top (inout wire x);\n    {inst}\nendmodule\n");
            assert!(
                rewrite_inout_source(&src).is_err(),
                "child output connection `{inst}` to parent inout must fail"
            );
        }

        // 2. Selector read `.x(bus[idx])` on a child output is NOT driving `idx` and must succeed.
        let ok_src = format!(
            "{drv}module top (inout wire idx, output wire [1:0] bus);\n    drv u (.x(bus[idx]));\n    assign idx = 1'b0 ? 1'b0 : 1'bz;\nendmodule\n"
        );
        let out = rewrite_inout_source(&ok_src)
            .expect("selector read on child output should succeed")
            .expect("should rewrite");
        assert!(
            out.contains("drv u (.x(bus[idx__siloom_in]));"),
            "selector read inside child output port was not rewritten:\n{out}"
        );

        // 3. Attribute `(* keep = 1 *)` before next ANSI port direction must not
        //    misclassify the following `input` as an `output`.
        let attr_src = r#"
module child (output wire x, (* keep = 1 *) input wire y);
    assign x = y;
endmodule
module top (inout wire y, output wire x);
    child u (.x(x), .y(y));
    assign y = 1'b0 ? 1'b0 : 1'bz;
endmodule
"#;
        let attr_out = rewrite_inout_source(attr_src)
            .expect("attributed input after output should succeed")
            .expect("should rewrite");
        assert!(
            attr_out.contains("child u (.x(x), .y(y__siloom_in));"),
            "attributed input port was misclassified:\n{attr_out}"
        );
    }
}
