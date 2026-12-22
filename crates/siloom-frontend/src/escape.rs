//! Source-level sanitizer for Verilog escaped identifiers (`\foo `).
//!
//! `svlang` 0.10.5 misparses escaped identifiers starting with `$` (such as
//! `\$111 ` or `\$auto$verilog_backend.cc:2083:dump_module$1 ` emitted by
//! Yosys/Amaranth/LUNA) as system function calls in RTL expressions. This pass
//! rewrites escaped identifiers outside comments and string literals into
//! collision-free plain Verilog identifiers while preserving line numbers.

use std::fmt::Write as _;

use crate::trivia;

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
        // Comments and string literals: copy verbatim.
        if let Some((_, end)) = trivia::skip(bytes, i) {
            out.push_str(&src[i..end]);
            i = end;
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
