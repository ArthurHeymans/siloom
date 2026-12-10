//! Parameter parsing, LUT constant folding, and iCE40 cell classifiers.

use siloom_ir::param;
use siloom_pack::PackError;

/// Parse an exact binary parameter of `1..=max_bits` digits.
pub(crate) fn parse_exact_bin_param(
    s: &str,
    max_bits: usize,
    name: &str,
) -> Result<u32, PackError> {
    param::parse_bin(s, max_bits)
        .and_then(|v| u32::try_from(v).ok())
        .ok_or_else(|| {
            PackError::Failed(format!(
                "parameter `{name}` = `{}` is not a 1..={max_bits}-bit binary value",
                s.trim()
            ))
        })
}

/// Parse a parameter siloom writes itself (decimal or explicit `0b`); see
/// [`param::parse_packed_int`].
pub(crate) fn parse_packed_u32(s: &str, name: &str) -> Result<u32, PackError> {
    param::parse_packed_int(s)
        .and_then(|v| u32::try_from(v).ok())
        .ok_or_else(|| PackError::Failed(format!("invalid integer parameter `{name}` = `{s}`")))
}

/// Parse a Yosys/Verilog integer parameter; see [`param::parse_int`].
pub(crate) fn parse_u32_param(s: &str, name: &str) -> Result<u32, PackError> {
    param::parse_int(s)
        .and_then(|v| u32::try_from(v).ok())
        .ok_or_else(|| PackError::Failed(format!("invalid integer parameter `{name}` = `{s}`")))
}

/// Normalize a 256-bit BRAM `INIT_0`..`INIT_F` parameter into an exact
/// 64-character lowercase hex string (MSB-first).
///
/// Accepts either:
/// - Yosys JSON 256-bit binary strings (with `'x'`/`'X'`/`'z'`/`'Z'` explicitly mapped to `'0'`),
/// - `"0x..."` / `"256'h..."` hex strings, or
/// - plain 64-character (or shorter hex-containing) hex strings.
pub(crate) fn normalize_ram_init_hex(raw: &str, name: &str) -> Result<String, PackError> {
    let t = raw.trim().trim_matches('"');
    if t.is_empty() {
        return Ok("0".repeat(64));
    }
    if let Some(hex) = t
        .strip_prefix("0x")
        .or_else(|| t.strip_prefix("0X"))
        .or_else(|| t.strip_prefix("256'h"))
        .or_else(|| t.strip_prefix("256'H"))
    {
        return pad_hex_64(hex, name);
    }
    if let Some(bin) = t
        .strip_prefix("0b")
        .or_else(|| t.strip_prefix("0B"))
        .or_else(|| t.strip_prefix("256'b"))
        .or_else(|| t.strip_prefix("256'B"))
    {
        return bin_to_hex_64(bin, name);
    }
    // 64-char hex string containing a..f/A..F or digits > '1', or exact 64 hex chars.
    if t.len() <= 64
        && t.chars().all(|c| c.is_ascii_hexdigit() || c == '_')
        && (t.len() == 64 || t.chars().any(|c| !matches!(c, '0' | '1' | '_')))
    {
        return pad_hex_64(t, name);
    }
    // Otherwise expect a 1..=256 bit binary string (Yosys JSON format).
    bin_to_hex_64(t, name)
}

fn pad_hex_64(hex: &str, name: &str) -> Result<String, PackError> {
    let clean: String = hex
        .chars()
        .filter(|&c| c != '_')
        .map(|c| c.to_ascii_lowercase())
        .collect();
    if clean.len() > 64 || !clean.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(PackError::Failed(format!(
            "invalid hex BRAM init parameter `{name}`: `{hex}`"
        )));
    }
    Ok(format!("{clean:0>64}"))
}

fn bin_to_hex_64(bin: &str, name: &str) -> Result<String, PackError> {
    let mut bits = Vec::with_capacity(256);
    for ch in bin.chars() {
        match ch {
            '_' => {}
            '0' | 'x' | 'X' | 'z' | 'Z' => bits.push(0u8),
            '1' => bits.push(1u8),
            other => {
                return Err(PackError::Failed(format!(
                    "invalid bit `{other}` in BRAM init parameter `{name}`"
                )));
            }
        }
    }
    if bits.len() > 256 {
        return Err(PackError::Failed(format!(
            "BRAM init parameter `{name}` has {} bits (>256)",
            bits.len()
        )));
    }
    let mut padded = vec![0u8; 256 - bits.len()];
    padded.extend_from_slice(&bits);
    let mut out = String::with_capacity(64);
    for chunk in padded.as_chunks::<4>().0 {
        let nib = (chunk[0] << 3) | (chunk[1] << 2) | (chunk[2] << 1) | chunk[3];
        out.push(char::from_digit(nib as u32, 16).unwrap());
    }
    Ok(out)
}

/// Convert indexed port syntax `NAME[i]` to IceStorm chipdb form `NAME_i`.
pub(super) fn normalize_indexed_port(port: &str) -> String {
    if let Some((base, rest)) = port.split_once('[')
        && let Some(idx) = rest.strip_suffix(']')
    {
        return format!("{base}_{idx}");
    }
    port.to_owned()
}

/// Fold a known constant bit (`0` or `1`) on LUT4 input `input_idx` (`0..=3`)
/// directly into the 16-bit `lut_init` truth table.
pub fn fold_lut4_const(mut lut_init: u16, input_idx: usize, val: bool) -> u16 {
    let mask = 1usize << input_idx;
    for idx in 0..16usize {
        let bit_set = (idx & mask) != 0;
        if bit_set != val {
            let src_idx = if val { idx | mask } else { idx & !mask };
            let src_bit = (lut_init >> src_idx) & 1;
            if src_bit != 0 {
                lut_init |= 1u16 << idx;
            } else {
                lut_init &= !(1u16 << idx);
            }
        }
    }
    lut_init
}

pub(super) struct DffSpec {
    pub(super) has_en: bool,
    pub(super) has_sr: bool,
    pub(super) set_noreset: bool,
    pub(super) async_sr: bool,
    pub(super) neg_clk: bool,
}

pub(super) fn classify_sb_dff(kind: &str) -> Option<DffSpec> {
    let (base, neg_clk) = if let Some(rest) = kind.strip_prefix("SB_DFFN") {
        (rest, true)
    } else {
        let rest = kind.strip_prefix("SB_DFF")?;
        (rest, false)
    };
    let spec = match base {
        "" => (false, false, false, false),
        "E" => (true, false, false, false),
        "R" => (false, true, false, true),
        "S" => (false, true, true, true),
        "SR" => (false, true, false, false),
        "SS" => (false, true, true, false),
        "ER" => (true, true, false, true),
        "ES" => (true, true, true, true),
        "ESR" => (true, true, false, false),
        "ESS" => (true, true, true, false),
        _ => return None,
    };
    Some(DffSpec {
        has_en: spec.0,
        has_sr: spec.1,
        set_noreset: spec.2,
        async_sr: spec.3,
        neg_clk,
    })
}

pub(super) fn classify_ram40(kind: &str) -> Option<(bool, bool)> {
    match kind {
        "SB_RAM40_4K" => Some((false, false)),
        "SB_RAM40_4KNR" => Some((true, false)),
        "SB_RAM40_4KNW" => Some((false, true)),
        "SB_RAM40_4KNRNW" => Some((true, true)),
        _ => None,
    }
}

pub(super) fn classify_pll40(kind: &str) -> Option<(u8, bool)> {
    // Returns (PLLTYPE, is_pad_variant)
    match kind {
        "SB_PLL40_PAD" => Some((2, true)),
        "SB_PLL40_CORE" => Some((3, false)),
        "SB_PLL40_2_PAD" => Some((4, true)),
        "SB_PLL40_2F_PAD" => Some((6, true)),
        "SB_PLL40_2F_CORE" => Some((7, false)),
        _ => None,
    }
}

pub(super) fn encode_pll_feedback(raw: &str) -> Result<u32, PackError> {
    match raw.trim().trim_matches('"') {
        "DELAY" => Ok(0),
        "SIMPLE" => Ok(1),
        "PHASE_AND_DELAY" => Ok(2),
        "EXTERNAL" => Ok(6),
        other => parse_u32_param(other, "FEEDBACK_PATH"),
    }
}

pub(super) fn encode_pllout_select(raw: &str, name: &str) -> Result<u32, PackError> {
    match raw.trim().trim_matches('"') {
        "GENCLK" => Ok(0),
        "GENCLK_HALF" => Ok(1),
        "SHIFTREG_90deg" => Ok(2),
        "SHIFTREG_0deg" => Ok(3),
        other => parse_u32_param(other, name),
    }
}

#[cfg(test)]
mod tests {
    use super::classify_sb_dff;
    use siloom_verify::ice40::{decode::LUT_PERM as VERIFY_LUT_PERM, prims};

    /// `siloom-verify` keeps its own LC LUT permutation and `SB_DFF*` table so
    /// it stays independent of this crate; both copies must agree.
    #[test]
    fn verifier_copies_of_lut_perm_and_sb_dff_table_agree() {
        assert_eq!(crate::emit::LUT_PERM, VERIFY_LUT_PERM);

        // Every `SB_DFF[N]` name with a suffix of up to three of `E`, `R`, `S`.
        let mut suffixes = vec![String::new()];
        for len in 1..=3 {
            let prev: Vec<String> = suffixes
                .iter()
                .filter(|s| s.len() == len - 1)
                .cloned()
                .collect();
            for s in prev {
                suffixes.extend(['E', 'R', 'S'].map(|c| format!("{s}{c}")));
            }
        }
        let mut accepted = 0;
        for prefix in ["SB_DFF", "SB_DFFN"] {
            for suffix in &suffixes {
                let kind = format!("{prefix}{suffix}");
                let packer = classify_sb_dff(&kind)
                    .map(|d| (d.neg_clk, d.has_en, d.has_sr, d.set_noreset, d.async_sr));
                let verifier = prims::classify_sb_dff(&kind)
                    .map(|d| (d.neg_clk, d.has_en, d.has_sr, d.sr_val, d.async_sr));
                assert_eq!(packer, verifier, "{kind}");
                accepted += usize::from(packer.is_some());
            }
        }
        assert_eq!(accepted, 20);
    }
}
