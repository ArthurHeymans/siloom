//! Source-level lowering shim for top-level `inout` tri-state ports.
//!
//! `svlang` 0.6.2's RTL netlist lowerer rejects `PortDir::Inout` on module ports.
//! This pass detects top-level `inout` port declarations and continuous tri-state
//! assignments (`assign port[...] = oe ? data : 1'bz;` or `oe ? 1'bz : data`) and
//! splits each `inout` port `P` into three directional ports:
//! - `input wire [range] P__siloom_in`
//! - `output wire [range] P__siloom_out`
//! - `output wire [range] P__siloom_oe`
//!
//! `siloom-frontend` then stitches the triple back into `IOBUF` cells and a single
//! `PortDir::Inout` top-level port in [`siloom_ir::Netlist`].

use std::collections::BTreeSet;

pub const IN_SUFFIX: &str = "__siloom_in";
pub const OUT_SUFFIX: &str = "__siloom_out";
pub const OE_SUFFIX: &str = "__siloom_oe";

fn is_ident_char(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_' || b == b'$'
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

/// Replace whole-word occurrences of `ident` with `replacement` outside line comments.
fn replace_ident(line: &str, ident: &str, replacement: &str) -> String {
    let (code, comment) = match line.find("//") {
        Some(pos) => (&line[..pos], &line[pos..]),
        None => (line, ""),
    };
    let bytes = code.as_bytes();
    let ib = ident.as_bytes();
    let mut out = String::with_capacity(code.len() + comment.len() + 32);
    let mut i = 0usize;
    while i < bytes.len() {
        if i + ib.len() <= bytes.len() && &bytes[i..i + ib.len()] == ib {
            let before_ok = i == 0 || !is_ident_char(bytes[i - 1]);
            let after_ok = i + ib.len() == bytes.len() || !is_ident_char(bytes[i + ib.len()]);
            if before_ok && after_ok {
                out.push_str(replacement);
                i += ib.len();
                continue;
            }
        }
        let ch = code[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out.push_str(comment);
    out
}

/// Parse an `inout [wire|logic|reg] [[hi:lo]] <name>[,]` port line.
/// Returns `(indent, range_opt, port_name, trailing_comma_or_rest)`.
fn parse_inout_port_line(line: &str) -> Option<(&str, String, String, String)> {
    let code = line.split("//").next().unwrap_or(line);
    let trimmed = code.trim();
    if !trimmed.starts_with("inout") {
        return None;
    }
    let after_kw = trimmed.strip_prefix("inout")?;
    if !after_kw.starts_with(char::is_whitespace) {
        return None;
    }
    let indent_len = line.len() - line.trim_start().len();
    let indent = &line[..indent_len];

    let mut rest = after_kw.trim_start();
    // Optional net/var keywords: wire, tri, logic, reg, signed
    loop {
        let next_word = rest
            .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
            .next()
            .unwrap_or("");
        if matches!(next_word, "wire" | "tri" | "logic" | "reg" | "signed") {
            rest = rest[next_word.len()..].trim_start();
        } else {
            break;
        }
    }

    let mut range = String::new();
    if rest.starts_with('[') {
        let close = rest.find(']')?;
        range = rest[..=close].to_owned();
        rest = rest[close + 1..].trim_start();
    }

    let name_len = rest.bytes().take_while(|&b| is_ident_char(b)).count();
    if name_len == 0 {
        return None;
    }
    let name = rest[..name_len].to_owned();
    let trailing = rest[name_len..].trim().to_owned();
    Some((indent, range, name, trailing))
}

/// Collect all `inout` port names declared in `src`.
pub fn collect_inout_ports(src: &str) -> Vec<String> {
    if !src.contains("inout") {
        return Vec::new();
    }
    src.lines()
        .filter_map(|line| parse_inout_port_line(line).map(|(_, _, name, _)| name))
        .collect()
}

/// Parse a named port connection line `.child_port(arg)[,]` where `child_port`
/// is a known rewritten `inout` port and `arg` is `p` or `p[slice]`.
fn rewrite_inout_port_conn(
    line: &str,
    inout_ports: &[String],
    child_inout_ports: &BTreeSet<String>,
) -> Option<String> {
    let code = line.split("//").next().unwrap_or(line).trim();
    let rest = code.strip_prefix('.')?;
    let cp_len = rest.bytes().take_while(|&b| is_ident_char(b)).count();
    if cp_len == 0 {
        return None;
    }
    let child_port = &rest[..cp_len];
    if !child_inout_ports.contains(child_port) {
        return None;
    }
    let after_cp = rest[cp_len..].trim_start();
    let inside = after_cp.strip_prefix('(')?;
    let close = inside.rfind(')')?;
    let arg = inside[..close].trim();
    let trailing = inside[close + 1..].trim();
    let indent_len = line.len() - line.trim_start().len();
    let indent = &line[..indent_len];

    for p in inout_ports {
        let is_target = arg == p.as_str()
            || (arg.starts_with(p.as_str()) && arg[p.len()..].trim_start().starts_with('['));
        if is_target {
            let slice = &arg[p.len()..];
            return Some(format!(
                "{indent}.{child_port}{IN_SUFFIX}({p}{IN_SUFFIX}{slice}),\n\
                 {indent}.{child_port}{OUT_SUFFIX}({p}{OUT_SUFFIX}{slice}),\n\
                 {indent}.{child_port}{OE_SUFFIX}({p}{OE_SUFFIX}{slice}){trailing}"
            ));
        }
    }
    None
}

/// Rewrite `inout` ports and their `assign P[...] = cond ? data : 'bz;` drivers in `src`.
/// Returns `None` if `src` has no `inout` ports.
pub fn rewrite_inout_source(src: &str) -> Option<String> {
    let local: BTreeSet<String> = collect_inout_ports(src).into_iter().collect();
    rewrite_inout_source_with_children(src, &local)
}

/// Rewrite `inout` ports, tri-state assignments, and hierarchical `.child(parent)`
/// pass-through connections to any port in `child_inout_ports`.
pub fn rewrite_inout_source_with_children(
    src: &str,
    child_inout_ports: &BTreeSet<String>,
) -> Option<String> {
    if !src.contains("inout") {
        return None;
    }
    let mut inout_ports: Vec<String> = Vec::new();
    let mut out_lines: Vec<String> = Vec::new();

    for line in src.lines() {
        if let Some((indent, range, name, trailing)) = parse_inout_port_line(line) {
            let r = if range.is_empty() {
                String::new()
            } else {
                format!("{range} ")
            };
            out_lines.push(format!("{indent}input wire {r}{name}{IN_SUFFIX},"));
            out_lines.push(format!("{indent}output wire {r}{name}{OUT_SUFFIX},"));
            out_lines.push(format!(
                "{indent}output wire {r}{name}{OE_SUFFIX}{trailing}"
            ));
            inout_ports.push(name);
            continue;
        }

        if inout_ports.is_empty() {
            out_lines.push(line.to_owned());
            continue;
        }

        if let Some(rw) = rewrite_inout_port_conn(line, &inout_ports, child_inout_ports) {
            out_lines.push(rw);
            continue;
        }

        let code = line.split("//").next().unwrap_or(line).trim();
        let mut rewritten = None;
        if let Some(rest) = code.strip_prefix("assign")
            && rest.starts_with(char::is_whitespace)
            && let Some((lhs_raw, rhs_raw)) = rest.trim().split_once('=')
            && !rhs_raw.starts_with('=')
        {
            let lhs = lhs_raw.trim();
            let rhs = rhs_raw.trim().trim_end_matches(';').trim();
            for p in &inout_ports {
                let is_target = lhs == p.as_str()
                    || (lhs.starts_with(p.as_str())
                        && lhs[p.len()..].trim_start().starts_with('['));
                if is_target
                    && let Some((cond, branches)) = rhs.split_once('?')
                    && let Some((t_expr, f_expr)) = branches.split_once(':')
                {
                    let slice = &lhs[p.len()..];
                    let indent_len = line.len() - line.trim_start().len();
                    let indent = &line[..indent_len];
                    let cond_t = cond.trim();
                    let t_t = t_expr.trim();
                    let f_t = f_expr.trim();
                    if is_z_literal(f_t) {
                        rewritten = Some(format!(
                            "{indent}assign {p}{OUT_SUFFIX}{slice} = {t_t};\n{indent}assign {p}{OE_SUFFIX}{slice} = ({cond_t}) ? '1 : '0;"
                        ));
                    } else if is_z_literal(t_t) {
                        rewritten = Some(format!(
                            "{indent}assign {p}{OUT_SUFFIX}{slice} = {f_t};\n{indent}assign {p}{OE_SUFFIX}{slice} = ({cond_t}) ? '0 : '1;"
                        ));
                    }
                }
            }
        }

        if let Some(rw) = rewritten {
            out_lines.push(rw);
        } else {
            let mut cur = line.to_owned();
            for p in &inout_ports {
                cur = replace_ident(&cur, p, &format!("{p}{IN_SUFFIX}"));
            }
            out_lines.push(cur);
        }
    }

    if inout_ports.is_empty() {
        None
    } else {
        Some(out_lines.join("\n") + "\n")
    }
}
