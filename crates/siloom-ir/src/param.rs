//! Parsing of cell parameter values as stored on [`crate::Cell::params`].
//!
//! Parameters arrive from Yosys JSON and the siloom frontend, which encode
//! integers as MSB-first bit-vector strings (`"00000000000000000000000000000101"`,
//! read with [`parse_int`]), or are written by siloom's own packers as plain
//! decimal or `0b…` (read with [`parse_packed_int`]). Architecture crates,
//! synthesis, and the verifier all share these helpers so a value means the
//! same thing everywhere. LUT truth tables are `u64`, so the LUT helpers
//! support `arity <= 6` ([`MAX_LUT_ARITY`]).

use std::collections::BTreeMap;

/// Parse an integer parameter.
///
/// - Strings made only of `0`/`1` are Yosys bit-vectors (MSB first). Leading
///   zero bits beyond 64 are accepted.
/// - Otherwise accepts `0b…`, `0x…`, Verilog literals (`4'b0101`, `8'hff`,
///   `'d15`, `_` separators allowed), and plain decimal.
///
/// Surrounding whitespace and double quotes are ignored.
pub fn parse_int(raw: &str) -> Option<u64> {
    let t = raw.trim().trim_matches('"');
    if t.is_empty() {
        return None;
    }
    if t.bytes().all(|b| matches!(b, b'0' | b'1')) {
        return parse_wide_binary(t);
    }
    if let Some(bin) = t.strip_prefix("0b").or_else(|| t.strip_prefix("0B")) {
        return u64::from_str_radix(bin, 2).ok();
    }
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        return u64::from_str_radix(hex, 16).ok();
    }
    if let Some((_, lit)) = t.split_once('\'') {
        let (radix, digits) = lit.split_at_checked(1)?;
        let radix = match radix {
            "b" | "B" => 2,
            "h" | "H" => 16,
            "d" | "D" => 10,
            _ => return None,
        };
        let clean: String = digits.chars().filter(|&c| c != '_').collect();
        return u64::from_str_radix(&clean, radix).ok();
    }
    t.parse().ok()
}

/// Parse an integer written by siloom itself: plain decimal or an explicit
/// `0b` prefix. Unlike [`parse_int`], unprefixed digits are never read as
/// binary (`"10"` is ten).
pub fn parse_packed_int(raw: &str) -> Option<u64> {
    let t = raw.trim().trim_matches('"');
    match t.strip_prefix("0b").or_else(|| t.strip_prefix("0B")) {
        Some(bin) => u64::from_str_radix(bin, 2).ok(),
        None => t.parse().ok(),
    }
}

/// Parse an exact binary string of `1..=max_bits` digits (MSB first).
pub fn parse_bin(raw: &str, max_bits: usize) -> Option<u64> {
    let t = raw.trim();
    if t.is_empty() || t.len() > max_bits.min(64) || !t.bytes().all(|b| matches!(b, b'0' | b'1')) {
        return None;
    }
    u64::from_str_radix(t, 2).ok()
}

/// Whether a boolean parameter is set (`1`, `1'b1`, or `0b1`).
pub fn is_one(raw: &str) -> bool {
    matches!(raw.trim(), "1" | "1'b1" | "0b1")
}

/// Largest LUT arity the `u64` truth-table helpers support.
pub const MAX_LUT_ARITY: usize = 6;

/// Parse a LUT truth table for an `arity`-input LUT (`INIT` / `LUT_INIT`).
/// Returns `None` for `arity > MAX_LUT_ARITY`.
///
/// Accepts an exact-width binary string, `0x…`, Verilog `W'h…` / `W'b…` (the
/// width must be `2^arity`), or bare hex. Like Yosys JSON, the rightmost
/// binary digit is `INIT[0]`, selected when all inputs are zero; `I0` is the
/// least significant address bit.
pub fn parse_lut_init(raw: &str, arity: usize) -> Option<u64> {
    if arity > MAX_LUT_ARITY {
        return None;
    }
    let width = 1usize << arity;
    let s = raw.trim();
    let (digits, radix) = if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        (hex, 16)
    } else if let Some((w, rest)) = s.split_once('\'') {
        if w.parse::<usize>().ok()? != width {
            return None;
        }
        let (r, d) = rest.split_at_checked(1)?;
        match r {
            "h" | "H" => (d, 16),
            "b" | "B" => (d, 2),
            _ => return None,
        }
    } else if s.bytes().all(|b| matches!(b, b'0' | b'1')) {
        if s.len() != width {
            return None;
        }
        (s, 2)
    } else {
        (s, 16)
    };
    if digits.is_empty() || !digits.chars().all(|c| c.is_digit(radix)) {
        return None;
    }
    let val = u64::from_str_radix(digits, radix).ok()?;
    (val & !lut_mask(arity) == 0).then_some(val)
}

/// Parse an exact-width binary LUT truth table (`2^arity` digits, rightmost is
/// `INIT[0]`). Returns `None` for `arity > MAX_LUT_ARITY`.
pub fn parse_exact_lut_init(raw: &str, arity: usize) -> Option<u64> {
    if arity > MAX_LUT_ARITY {
        return None;
    }
    let s = raw.trim();
    if s.len() != 1usize << arity {
        return None;
    }
    parse_bin(s, 64)
}

/// Truth table of an `arity`-input LUT that computes the `inputs`-input
/// function `table` of its first `inputs` pins and ignores the others.
///
/// # Panics
/// If `inputs > arity` or `arity > MAX_LUT_ARITY`.
pub fn widen_lut_table(table: u64, inputs: usize, arity: usize) -> u64 {
    assert!(
        inputs <= arity && arity <= MAX_LUT_ARITY,
        "cannot widen a {inputs}-input table to {arity} inputs"
    );
    let rows = 1usize << inputs;
    (0..1usize << arity).fold(0, |wide, row| {
        wide | (((table >> (row & (rows - 1))) & 1) << row)
    })
}

/// Format a truth table as an exact-width binary `INIT` string (rightmost
/// character is `INIT[0]`).
///
/// # Panics
/// If `arity > MAX_LUT_ARITY`.
pub fn format_lut_init(table: u64, arity: usize) -> String {
    assert!(
        arity <= MAX_LUT_ARITY,
        "u64 truth tables support arity <= 6, got {arity}"
    );
    let width = 1usize << arity;
    (0..width)
        .rev()
        .map(|bit| if (table >> bit) & 1 != 0 { '1' } else { '0' })
        .collect()
}

/// Mask of the valid truth-table bits of an `arity`-input LUT.
///
/// # Panics
/// If `arity > MAX_LUT_ARITY`.
#[inline]
pub fn lut_mask(arity: usize) -> u64 {
    assert!(
        arity <= MAX_LUT_ARITY,
        "u64 truth tables support arity <= 6, got {arity}"
    );
    if arity >= 6 {
        u64::MAX
    } else {
        (1u64 << (1usize << arity)) - 1
    }
}

/// Look up `key` in a parameter map and parse it with [`parse_int`].
pub fn get_int(params: &BTreeMap<String, String>, key: &str) -> Option<u64> {
    params.get(key).and_then(|v| parse_int(v))
}

/// Look up `key` in a parameter map and parse it with [`parse_packed_int`].
pub fn get_packed_int(params: &BTreeMap<String, String>, key: &str) -> Option<u64> {
    params.get(key).and_then(|v| parse_packed_int(v))
}

/// Whether boolean parameter `key` is present and set (see [`is_one`]).
pub fn get_flag(params: &BTreeMap<String, String>, key: &str) -> bool {
    params.get(key).is_some_and(|v| is_one(v))
}

fn parse_wide_binary(t: &str) -> Option<u64> {
    let (hi, lo) = t.split_at(t.len().saturating_sub(64));
    if !hi.bytes().all(|b| b == b'0') {
        return None;
    }
    u64::from_str_radix(lo, 2).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integers_follow_yosys_and_verilog_encodings() {
        assert_eq!(parse_int("00000000000000000000000000000101"), Some(5));
        assert_eq!(parse_int("10"), Some(2));
        assert_eq!(parse_int("15"), Some(15));
        assert_eq!(parse_int("\"0x1f\""), Some(31));
        assert_eq!(parse_int("0b110"), Some(6));
        assert_eq!(parse_int("4'b01_01"), Some(5));
        assert_eq!(parse_int("8'hff"), Some(255));
        assert_eq!(parse_int("'d12"), Some(12));
        assert_eq!(parse_int(&format!("{}1", "0".repeat(80))), Some(1));
        assert_eq!(parse_int(&format!("1{}", "0".repeat(64))), None);
        assert_eq!(parse_int(""), None);
        assert_eq!(parse_packed_int("10"), Some(10));
        assert_eq!(parse_packed_int("0b10"), Some(2));
        assert_eq!(parse_bin("101", 3), Some(5));
        assert_eq!(parse_bin("1010", 3), None);
        assert!(is_one(" 1'b1 ") && !is_one("0"));
    }

    #[test]
    fn lut_init_round_trips() {
        assert_eq!(parse_lut_init("1000", 2), Some(0b1000));
        assert_eq!(parse_lut_init("0x8", 2), Some(8));
        assert_eq!(parse_lut_init("4'h8", 2), Some(8));
        assert_eq!(parse_lut_init("8'h8", 2), None);
        assert_eq!(parse_lut_init("0x18", 2), None);
        assert_eq!(parse_exact_lut_init("100", 2), None);
        assert_eq!(format_lut_init(0b1000, 2), "1000");
        assert_eq!(
            parse_exact_lut_init(&format_lut_init(0xcafe, 4), 4),
            Some(0xcafe)
        );
        assert_eq!(parse_lut_init("32'hffff", 5), Some(0xffff));
        assert_eq!(
            parse_exact_lut_init(&"1".repeat(32), 5),
            Some(u64::from(u32::MAX))
        );
        assert_eq!(
            parse_lut_init("64'hdeadbeefcafebabe", 6),
            Some(0xdead_beef_cafe_babe)
        );
        assert_eq!(
            parse_exact_lut_init(&format_lut_init(0xdead_beef_cafe_babe, 6), 6),
            Some(0xdead_beef_cafe_babe)
        );
        assert_eq!(parse_lut_init("0x100000000", 5), None);
        assert_eq!(parse_lut_init("0x10000000000000000", 6), None);
        assert_eq!(parse_lut_init("128'h1", 7), None);
        assert_eq!(parse_exact_lut_init(&"1".repeat(128), 7), None);
    }

    #[test]
    fn lut_masks_and_widened_tables() {
        assert_eq!(lut_mask(0), 1);
        assert_eq!(lut_mask(4), 0xffff);
        assert_eq!(lut_mask(5), 0xffff_ffff);
        assert_eq!(lut_mask(6), u64::MAX);
        // XOR of the first two pins, on two, four and six pins.
        assert_eq!(widen_lut_table(0b0110, 2, 2), 0b0110);
        assert_eq!(widen_lut_table(0b0110, 2, 4), 0x6666);
        assert_eq!(widen_lut_table(0b0110, 2, 6), 0x6666_6666_6666_6666);
        // A constant, and a full-width table.
        assert_eq!(widen_lut_table(1, 0, 6), u64::MAX);
        assert_eq!(
            widen_lut_table(0xdead_beef_cafe_babe, 6, 6),
            0xdead_beef_cafe_babe
        );
    }
}
