//! Source-level sanitizer for Verilog escaped identifiers (`\foo `).
//!
//! `svlang` 0.6.2 misparses escaped identifiers starting with `$` (such as
//! `\$111 ` or `\$auto$verilog_backend.cc:2083:dump_module$1 ` emitted by
//! Yosys/Amaranth/LUNA) as system function calls in RTL expressions. This pass
//! rewrites escaped identifiers outside comments and string literals into
//! collision-free plain Verilog identifiers while preserving line numbers.

use std::fmt::Write as _;

/// Rewrite Verilog escaped identifiers (`\<non-ws>+` followed by whitespace)
/// into injective plain identifiers (`__sv_esc_...`). Returns `None` if no
/// escaped identifiers were present.
pub fn rewrite_escaped_identifiers(src: &str) -> Option<String> {
    if !src.contains('\\') {
        return None;
    }

    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut out = String::with_capacity(len + 64);
    let mut changed = false;
    let mut i = 0usize;

    while i < len {
        let b = bytes[i];
        // Line comment: copy verbatim through newline.
        if b == b'/' && i + 1 < len && bytes[i + 1] == b'/' {
            let start = i;
            i += 2;
            while i < len && bytes[i] != b'\n' {
                i += 1;
            }
            out.push_str(&src[start..i]);
            continue;
        }
        // Block comment: copy verbatim through `*/`.
        if b == b'/' && i + 1 < len && bytes[i + 1] == b'*' {
            let start = i;
            i += 2;
            while i + 1 < len && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(len);
            out.push_str(&src[start..i]);
            continue;
        }
        // String literal: copy verbatim, respecting `\"` and `\\`.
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
            out.push_str(&src[start..i]);
            continue;
        }
        // Escaped identifier: `\` followed by printable non-whitespace ASCII up to whitespace.
        // Skip line continuations (`\` followed by `\r` or `\n`).
        if b == b'\\' && i + 1 < len && !bytes[i + 1].is_ascii_whitespace() {
            let start = i + 1;
            let mut end = start;
            while end < len && !bytes[end].is_ascii_whitespace() {
                end += 1;
            }
            let raw = &src[start..end];
            out.push_str("__sv_esc_");
            for &ch in raw.as_bytes() {
                if ch.is_ascii_alphanumeric() {
                    out.push(ch as char);
                } else if ch == b'_' {
                    out.push_str("__");
                } else {
                    let _ = write!(out, "_x{ch:02x}");
                }
            }
            changed = true;
            i = end;
            continue;
        }
        let ch = src[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }

    changed.then_some(out)
}
