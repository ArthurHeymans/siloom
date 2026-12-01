//! Lattice iCE40 packer (`SB_LUT4`, `SB_DFF*`, `SB_CARRY`, `SB_IO`, `SB_GB`,
//! `SB_GB_IO`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_HFOSC`,
//! `SB_LFOSC`, `SB_PLL40_*`).

use crate::device::Ice40Device;
use crate::pcf::Ice40Pcf;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{BelId, DeviceView, PackedDesign, RelativeCluster};
use std::collections::BTreeMap;

pub(crate) fn parse_exact_bin_param(
    s: &str,
    max_bits: usize,
    name: &str,
) -> Result<u32, PackError> {
    let trimmed = s.trim();
    if trimmed.is_empty() || trimmed.len() > max_bits {
        return Err(PackError::Failed(format!(
            "parameter `{name}` value `{trimmed}` has invalid width (expected 1..={max_bits} bits)"
        )));
    }
    let mut val = 0u32;
    for ch in trimmed.chars() {
        val <<= 1;
        match ch {
            '0' => {}
            '1' => val |= 1,
            other => {
                return Err(PackError::Failed(format!(
                    "parameter `{name}` contains non-binary char `{other}` in `{trimmed}`"
                )));
            }
        }
    }
    Ok(val)
}

/// Parse a canonical packed integer parameter (plain decimal, or explicit `0b`
/// prefix such as `CLKHF_DIV="0b10"`). Never guesses binary on unprefixed digits.
pub(crate) fn parse_packed_u32(s: &str, name: &str) -> Result<u32, PackError> {
    let t = s.trim().trim_matches('"');
    if let Some(bin) = t.strip_prefix("0b").or_else(|| t.strip_prefix("0B")) {
        u32::from_str_radix(bin, 2)
            .map_err(|_| PackError::Failed(format!("invalid binary parameter `{name}` = `{t}`")))
    } else {
        t.parse::<u32>()
            .map_err(|_| PackError::Failed(format!("invalid integer parameter `{name}` = `{t}`")))
    }
}

/// Parse an integer or binary/hex parameter from Yosys JSON or Verilog syntax
/// (`"000101"`, `"0b10"`, `"0x1f"`, `"4'b0101"`, `"15"`).
pub(crate) fn parse_u32_param(s: &str, name: &str) -> Result<u32, PackError> {
    let t = s.trim().trim_matches('"');
    if t.is_empty() {
        return Err(PackError::Failed(format!("empty parameter `{name}`")));
    }
    if let Some(bin) = t.strip_prefix("0b").or_else(|| t.strip_prefix("0B")) {
        return u32::from_str_radix(bin, 2)
            .map_err(|_| PackError::Failed(format!("invalid binary parameter `{name}` = `{t}`")));
    }
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        return u32::from_str_radix(hex, 16)
            .map_err(|_| PackError::Failed(format!("invalid hex parameter `{name}` = `{t}`")));
    }
    if let Some((_, lit)) = t.split_once('\'') {
        if let Some(bin) = lit.strip_prefix('b').or_else(|| lit.strip_prefix('B')) {
            let clean: String = bin.chars().filter(|&c| c != '_').collect();
            return u32::from_str_radix(&clean, 2).map_err(|_| {
                PackError::Failed(format!("invalid Verilog binary `{name}` = `{t}`"))
            });
        }
        if let Some(hex) = lit.strip_prefix('h').or_else(|| lit.strip_prefix('H')) {
            let clean: String = hex.chars().filter(|&c| c != '_').collect();
            return u32::from_str_radix(&clean, 16)
                .map_err(|_| PackError::Failed(format!("invalid Verilog hex `{name}` = `{t}`")));
        }
        if let Some(dec) = lit.strip_prefix('d').or_else(|| lit.strip_prefix('D')) {
            let clean: String = dec.chars().filter(|&c| c != '_').collect();
            return clean.parse::<u32>().map_err(|_| {
                PackError::Failed(format!("invalid Verilog decimal `{name}` = `{t}`"))
            });
        }
    }
    // Yosys JSON encodes bitvectors as strings of `'0'` and `'1'`.
    if t.len() > 1 && t.chars().all(|c| c == '0' || c == '1') {
        if t.len() <= 32 {
            return u32::from_str_radix(t, 2).map_err(|_| {
                PackError::Failed(format!("invalid binary parameter `{name}` = `{t}`"))
            });
        }
        // Longer binary strings (e.g. 64-bit) with leading zeros: take low 32 bits if high bits are 0.
        let (hi, lo) = t.split_at(t.len() - 32);
        if hi.chars().all(|c| c == '0') {
            return u32::from_str_radix(lo, 2).map_err(|_| {
                PackError::Failed(format!("invalid binary parameter `{name}` = `{t}`"))
            });
        }
        return Err(PackError::Failed(format!(
            "parameter `{name}` overflows u32: `{t}`"
        )));
    }
    t.parse::<u32>()
        .map_err(|_| PackError::Failed(format!("invalid integer parameter `{name}` = `{t}`")))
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
fn normalize_indexed_port(port: &str) -> String {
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

struct DffSpec {
    has_en: bool,
    has_sr: bool,
    set_noreset: bool,
    async_sr: bool,
    neg_clk: bool,
}

fn classify_sb_dff(kind: &str) -> Option<DffSpec> {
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

fn classify_ram40(kind: &str) -> Option<(bool, bool)> {
    match kind {
        "SB_RAM40_4K" => Some((false, false)),
        "SB_RAM40_4KNR" => Some((true, false)),
        "SB_RAM40_4KNW" => Some((false, true)),
        "SB_RAM40_4KNRNW" => Some((true, true)),
        _ => None,
    }
}

fn classify_pll40(kind: &str) -> Option<(u8, bool)> {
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

fn encode_pll_feedback(raw: &str) -> Result<u32, PackError> {
    match raw.trim().trim_matches('"') {
        "DELAY" => Ok(0),
        "SIMPLE" => Ok(1),
        "PHASE_AND_DELAY" => Ok(2),
        "EXTERNAL" => Ok(6),
        other => parse_u32_param(other, "FEEDBACK_PATH"),
    }
}

fn encode_pllout_select(raw: &str, name: &str) -> Result<u32, PackError> {
    match raw.trim().trim_matches('"') {
        "GENCLK" => Ok(0),
        "GENCLK_HALF" => Ok(1),
        "SHIFTREG_90deg" => Ok(2),
        "SHIFTREG_0deg" => Ok(3),
        other => parse_u32_param(other, name),
    }
}

fn cell_port_signal(netlist: &Netlist, cell: &siloom_ir::Cell, port_name: &str) -> Option<Signal> {
    cell.ports
        .iter()
        .find(|p| netlist.interner.resolve(p.port) == port_name)
        .map(|p| p.signal)
}

/// Lattice iCE40 packer:
/// - Packs `SB_CARRY` chains (+ fused `SB_LUT4`s) into vertical `RelativeCluster`s.
/// - Folds constant inputs into `SB_LUT4` `LUT_INIT` and lowers to `ICESTORM_LC`.
/// - Lowers `SB_DFF*` variants to `ICESTORM_LC` with `DFF_ENABLE=1`.
/// - Packs `SB_GB`, `SB_GB_IO`, `SB_IO`, `SB_RAM40_4K*`, `SB_SPRAM256KA`,
///   `SB_MAC16`, `SB_HFOSC`, `SB_LFOSC`, and `SB_PLL40_*` primitives.
/// - Inserts locked `SB_IO` cells for bare top-level ports and rejects surplus/typo `.pcf` bindings.
pub struct Ice40Packer<'a> {
    pub device: &'a Ice40Device,
    pub pcf: &'a Ice40Pcf,
}

impl Ice40Packer<'_> {
    fn has_bel_kind(&self, bel_kind: &str) -> bool {
        self.device.bels.iter().any(|b| b.kind == bel_kind)
    }
}

fn map_generic_dff_kind(kind: &str) -> Option<&'static str> {
    match kind {
        "DFF" => Some("SB_DFF"),
        "DFFN" => Some("SB_DFFN"),
        "DFFE" => Some("SB_DFFE"),
        "DFFNE" => Some("SB_DFFNE"),
        "DFFC" => Some("SB_DFFR"),
        "DFFP" => Some("SB_DFFS"),
        "DFFNC" => Some("SB_DFFNR"),
        "DFFNP" => Some("SB_DFFNS"),
        "DFFR" => Some("SB_DFFSR"),
        "DFFS" => Some("SB_DFFSS"),
        "DFFNR" => Some("SB_DFFNSR"),
        "DFFNS" => Some("SB_DFFNSS"),
        _ => None,
    }
}

fn generic_lut_arity(kind: &str) -> Option<usize> {
    match kind {
        "LUT1" => Some(1),
        "LUT2" => Some(2),
        "LUT3" => Some(3),
        "LUT4" => Some(4),
        _ => None,
    }
}

/// Normalize generic SV-frontend `LUT1..4`, `DFF*`, and `ALU` (ADD/SUB) cells
/// into `SB_LUT4`, `SB_DFF*`, and `SB_CARRY` equivalents. Returns `Ok(None)`
/// when the netlist already uses native iCE40 primitives (zero-copy fast path
/// for Yosys `synth_ice40` JSON).
fn normalize_generic_sv_cells(netlist: &Netlist) -> Result<Option<Netlist>, PackError> {
    let needs_norm = netlist.cells.iter().any(|c| {
        let k = netlist.interner.resolve(c.kind);
        generic_lut_arity(k).is_some() || map_generic_dff_kind(k).is_some() || k == "ALU"
    });
    if !needs_norm {
        return Ok(None);
    }

    let mut norm = netlist.clone();
    let sym_sb_lut4 = norm.interner.intern("SB_LUT4");
    let sym_o = norm.interner.intern("O");
    let sym_c = norm.interner.intern("C");
    let sym_e = norm.interner.intern("E");
    let sym_r = norm.interner.intern("R");
    let sym_s = norm.interner.intern("S");

    let orig_cell_count = norm.cells.len();
    for c_idx in 0..orig_cell_count {
        let old_kind = norm.interner.resolve(norm.cells[c_idx].kind).to_owned();
        if old_kind == "ALU" {
            let mode = norm.cells[c_idx]
                .params
                .get("ALU_MODE")
                .map(String::as_str)
                .unwrap_or("0")
                .to_owned();
            if mode != "0" && mode != "1" {
                return Err(PackError::Failed(format!(
                    "unsupported generic ALU_MODE `{mode}` on `{}` for iCE40",
                    norm.cells[c_idx].hier_name
                )));
            }
            let is_sub = mode == "1";
            let hier = norm.cells[c_idx].hier_name.clone();
            let i0_sig = cell_port_signal(&norm, &norm.cells[c_idx], "I0")
                .unwrap_or(Signal::Const(ConstBit::Zero));
            let mut i1_sig = cell_port_signal(&norm, &norm.cells[c_idx], "I1")
                .unwrap_or(Signal::Const(ConstBit::Zero));
            let cin_sig = cell_port_signal(&norm, &norm.cells[c_idx], "CIN")
                .unwrap_or(Signal::Const(ConstBit::Zero));
            let sum_sig = cell_port_signal(&norm, &norm.cells[c_idx], "SUM");
            let cout_sig = cell_port_signal(&norm, &norm.cells[c_idx], "COUT");

            // For SUB (`a + ~b + cin`), invert `I1` so both SB_CARRY and SB_LUT4
            // share the exact same `(I0=a, I1=~b, CI=cin)` inputs and fuse into 1 LC.
            if is_sub {
                i1_sig = match i1_sig {
                    Signal::Const(ConstBit::Zero) => Signal::Const(ConstBit::One),
                    Signal::Const(ConstBit::One) => Signal::Const(ConstBit::Zero),
                    Signal::Net(b_net) => {
                        let inv_net = norm.add_net(format!("{hier}$inv_b"));
                        let inv_cid = norm.add_cell(format!("{hier}$inv"), "SB_LUT4");
                        norm.cells[inv_cid.0 as usize]
                            .params
                            .insert("LUT_INIT".into(), "0101010101010101".into());
                        norm.connect(inv_cid, "I0", PortDir::Input, b_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        norm.connect(inv_cid, "O", PortDir::Output, inv_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        Signal::Net(inv_net)
                    }
                    other => other,
                };
            }

            // Detach original ALU cell from all nets (convert to inert $scopeinfo).
            let alu_cid = norm.cells[c_idx].id;
            for p in std::mem::take(&mut norm.cells[c_idx].ports) {
                if let Signal::Net(nid) = p.signal {
                    let net = &mut norm.nets[nid.0 as usize];
                    if p.dir == PortDir::Output {
                        if net.driver.as_ref().is_some_and(|d| d.cell == alu_cid) {
                            net.driver = None;
                        }
                    } else {
                        net.users.retain(|u| u.cell != alu_cid);
                    }
                }
            }
            norm.cells[c_idx].kind = norm.interner.intern("$scopeinfo");
            norm.cells[c_idx].params.clear();

            // Emit SB_CARRY + SB_LUT4 pair that Ice40Packer fuses into 1 ICESTORM_LC.
            if let Some(Signal::Net(co_net)) = cout_sig {
                let carry_cid = norm.add_cell(format!("{hier}$carry"), "SB_CARRY");
                norm.connect_signal(carry_cid, "I0", PortDir::Input, i0_sig)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect_signal(carry_cid, "I1", PortDir::Input, i1_sig)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect_signal(carry_cid, "CI", PortDir::Input, cin_sig)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect(carry_cid, "CO", PortDir::Output, co_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
            if let Some(Signal::Net(s_net)) = sum_sig {
                let lut_cid = norm.add_cell(format!("{hier}$sum"), "SB_LUT4");
                // I1 ^ I2 ^ I3 = 0xC33C = 1100_0011_0011_1100
                norm.cells[lut_cid.0 as usize]
                    .params
                    .insert("LUT_INIT".into(), "1100001100111100".into());
                norm.connect_signal(lut_cid, "I0", PortDir::Input, Signal::Const(ConstBit::Zero))
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect_signal(lut_cid, "I1", PortDir::Input, i0_sig)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect_signal(lut_cid, "I2", PortDir::Input, i1_sig)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect_signal(lut_cid, "I3", PortDir::Input, cin_sig)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                norm.connect(lut_cid, "O", PortDir::Output, s_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
        } else if let Some(arity) = generic_lut_arity(&old_kind) {
            let expected_bits = 1usize << arity;
            let raw_init = norm.cells[c_idx]
                .params
                .get("INIT")
                .or_else(|| norm.cells[c_idx].params.get("LUT_INIT"))
                .cloned()
                .ok_or_else(|| {
                    PackError::Failed(format!(
                        "{old_kind} `{}` missing INIT",
                        norm.cells[c_idx].hier_name
                    ))
                })?;
            let mask = parse_exact_bin_param(&raw_init, expected_bits, "INIT")? as u16;
            // Replicate the 2^arity truth table across unused upper inputs so the
            // resulting 16-bit SB_LUT4 truth table is independent of I{arity}..I3.
            let mut full_mask = 0u16;
            let mut shift = 0usize;
            while shift < 16 {
                full_mask |= mask << shift;
                shift += expected_bits;
            }
            norm.cells[c_idx].kind = sym_sb_lut4;
            norm.cells[c_idx]
                .params
                .insert("LUT_INIT".into(), format!("{full_mask:016b}"));

            let cell_id = norm.cells[c_idx].id;
            for p_idx in 0..norm.cells[c_idx].ports.len() {
                if norm.interner.resolve(norm.cells[c_idx].ports[p_idx].port) == "F" {
                    let sig = norm.cells[c_idx].ports[p_idx].signal;
                    norm.cells[c_idx].ports[p_idx].port = sym_o;
                    if let Signal::Net(nid) = sig
                        && let Some(drv) = &mut norm.nets[nid.0 as usize].driver
                        && drv.cell == cell_id
                    {
                        drv.port = sym_o;
                    }
                }
            }
        } else if let Some(sb_dff) = map_generic_dff_kind(&old_kind) {
            let sym_kind = norm.interner.intern(sb_dff);
            norm.cells[c_idx].kind = sym_kind;
            let cell_id = norm.cells[c_idx].id;
            for p_idx in 0..norm.cells[c_idx].ports.len() {
                let pname = norm
                    .interner
                    .resolve(norm.cells[c_idx].ports[p_idx].port)
                    .to_owned();
                let new_sym = match pname.as_str() {
                    "CLK" => Some(sym_c),
                    "CE" => Some(sym_e),
                    "CLEAR" | "RESET" => Some(sym_r),
                    "PRESET" | "SET" => Some(sym_s),
                    _ => None,
                };
                if let Some(ns) = new_sym {
                    let old_sym = norm.cells[c_idx].ports[p_idx].port;
                    let sig = norm.cells[c_idx].ports[p_idx].signal;
                    norm.cells[c_idx].ports[p_idx].port = ns;
                    if let Signal::Net(nid) = sig {
                        for u in &mut norm.nets[nid.0 as usize].users {
                            if u.cell == cell_id && u.port == old_sym {
                                u.port = ns;
                            }
                        }
                    }
                }
            }
        }
    }

    Ok(Some(norm))
}

/// Automatically promote high-fanout clock, reset, and clock-enable nets onto
/// dedicated iCE40 `SB_GB` global buffers (`glb_netwk_0..7`), mirroring
/// `nextpnr-ice40`'s `promote_globals`.
///
/// Respects iCE40's hardware parity constraints:
/// - `CLK`/`RCLK`/`WCLK` can use any `glb_netwk_0..7`.
/// - `SR` (`lutff_global/s_r`) can only use even `glb_netwk_{0,2,4,6}`.
/// - `CEN` (`lutff_global/cen`) can only use odd `glb_netwk_{1,3,5,7}`.
///
/// Only the matching global control sinks are rewired onto `$glb`; any regular
/// fabric/LUT sinks remain on the original net.
fn promote_ice40_globals(
    out: &mut Netlist,
    device: &Ice40Device,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
    reserved_globals: &mut FxHashSet<u8>,
) -> Result<(), PackError> {
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum PromoKind {
        Clk,
        Sr,
        Cen,
    }

    let total_gb_bels = device.gb_bel_by_net.iter().filter(|b| b.is_some()).count();
    if total_gb_bels == 0 {
        return Ok(());
    }
    let existing_gbs = out
        .cells
        .iter()
        .filter(|c| out.interner.resolve(c.kind) == "SB_GB")
        .count();
    let used_gbs = existing_gbs.max(reserved_globals.len());
    let budget = total_gb_bels.saturating_sub(used_gbs).min(4);
    if budget == 0 {
        return Ok(());
    }

    // Score candidate nets: clocks (tier 0) first, then high-fanout SR/CEN (tier 1).
    let mut candidates: Vec<(u8, usize, PromoKind, NetId)> = Vec::new();
    for net in &out.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        let drv_kind = out.interner.resolve(out.cells[drv.cell.0 as usize].kind);
        if drv_kind == "SB_GB" {
            continue;
        }
        let mut clk_sinks = 0usize;
        let mut sr_sinks = 0usize;
        let mut ce_sinks = 0usize;
        for u in &net.users {
            match out.interner.resolve(u.port) {
                "CLK" | "RCLK" | "WCLK" => clk_sinks += 1,
                "SR" => sr_sinks += 1,
                "CEN" => ce_sinks += 1,
                _ => {}
            }
        }
        if clk_sinks >= 4 {
            candidates.push((0, clk_sinks, PromoKind::Clk, net.id));
        } else if sr_sinks >= 16 && sr_sinks >= ce_sinks {
            candidates.push((1, sr_sinks, PromoKind::Sr, net.id));
        } else if ce_sinks >= 16 {
            candidates.push((1, ce_sinks, PromoKind::Cen, net.id));
        }
    }
    if candidates.is_empty() {
        return Ok(());
    }
    candidates.sort_by(|a, b| {
        a.0.cmp(&b.0)
            .then_with(|| b.1.cmp(&a.1))
            .then_with(|| a.3.0.cmp(&b.3.0))
    });

    let mut promoted = 0usize;
    for &(_, _, pkind, orig_net) in &candidates {
        if promoted >= budget {
            break;
        }
        let allowed_glbs: &[u8] = match pkind {
            PromoKind::Clk => &[0, 1, 2, 3, 4, 5, 6, 7],
            PromoKind::Sr => &[0, 2, 4, 6],
            PromoKind::Cen => &[1, 3, 5, 7],
        };
        // If `orig_net` is driven by a bare `SB_IO` sitting on a dedicated
        // `.gbufpin` pad, prefer its hardwired global buffer (`FOR_PAD_IN=1`)
        // when no non-global fabric sinks remain on `orig_net`.
        let drv_info = out.nets[orig_net.0 as usize].driver.as_ref().map(|d| {
            (
                d.cell,
                out.interner.resolve(out.cells[d.cell.0 as usize].kind) == "SB_IO",
                out.interner.resolve(d.port) == "D_IN_0",
            )
        });
        let pad_gbuf = drv_info.and_then(|(drv_cid, is_io, is_din0)| {
            if !is_io || !is_din0 {
                return None;
            }
            let &io_bel = fixed_bels.get(&drv_cid)?;
            let coord = device.bel_coord(io_bel)?;
            let z = u8::try_from(device.bel_z(io_bel)?).ok()?;
            let &g = device.gbufpin.get(&(coord.x, coord.y, z))?;
            if !allowed_glbs.contains(&g) || reserved_globals.contains(&g) {
                return None;
            }
            let gb_bel = device.gb_bel_by_net[g as usize]?;
            Some((drv_cid, g, gb_bel))
        });

        let is_target_port = |pname: &str| match pkind {
            PromoKind::Clk => matches!(pname, "CLK" | "RCLK" | "WCLK"),
            PromoKind::Sr => pname == "SR",
            PromoKind::Cen => pname == "CEN",
        };

        let orig_name = out.nets[orig_net.0 as usize].hier_name.clone();
        let all_users = std::mem::take(&mut out.nets[orig_net.0 as usize].users);
        let mut kept_users = Vec::new();
        let mut moved_users = Vec::new();
        for u in all_users {
            if is_target_port(out.interner.resolve(u.port)) {
                moved_users.push(u);
            } else {
                kept_users.push(u);
            }
        }
        if moved_users.is_empty() {
            out.nets[orig_net.0 as usize].users = kept_users;
            continue;
        }
        out.nets[orig_net.0 as usize].users = kept_users;

        let use_pad_in = out.nets[orig_net.0 as usize].users.is_empty() && pad_gbuf.is_some();
        let (glb, gb_bel) = if use_pad_in {
            let (_, g, bel) = pad_gbuf.unwrap();
            (g, bel)
        } else {
            let Some(found) = allowed_glbs.iter().copied().find_map(|g| {
                if reserved_globals.contains(&g) {
                    return None;
                }
                device.gb_bel_by_net[g as usize].map(|bel| (g, bel))
            }) else {
                out.nets[orig_net.0 as usize].users.extend(moved_users);
                continue;
            };
            found
        };

        let glb_net = out.add_net(format!("{orig_name}$glb"));
        out.nets[glb_net.0 as usize].is_clock = true;

        for u in &moved_users {
            let cell = &mut out.cells[u.cell.0 as usize];
            for p in &mut cell.ports {
                if p.dir == PortDir::Input && p.port == u.port && p.signal == Signal::Net(orig_net)
                {
                    p.signal = Signal::Net(glb_net);
                }
            }
        }
        out.nets[glb_net.0 as usize].users = moved_users;

        let gb_cid = out.add_cell(format!("$auto_gb_{}", orig_net.0), "SB_GB");
        if use_pad_in {
            let (drv_cid, _, _) = pad_gbuf.unwrap();
            out.cells[drv_cid.0 as usize]
                .ports
                .retain(|p| p.signal != Signal::Net(orig_net));
            out.cells[drv_cid.0 as usize]
                .params
                .insert("FORCE_IE".into(), "1".into());
            out.nets[orig_net.0 as usize].driver = None;
            out.cells[gb_cid.0 as usize]
                .params
                .insert("FOR_PAD_IN".into(), "1".into());
            out.connect(gb_cid, "PACKAGE_PIN", PortDir::Output, orig_net)
                .map_err(|e| PackError::Failed(e.to_string()))?;
        } else {
            out.connect(
                gb_cid,
                "USER_SIGNAL_TO_GLOBAL_BUFFER",
                PortDir::Input,
                orig_net,
            )
            .map_err(|e| PackError::Failed(e.to_string()))?;
        }
        out.connect(gb_cid, "GLOBAL_BUFFER_OUTPUT", PortDir::Output, glb_net)
            .map_err(|e| PackError::Failed(e.to_string()))?;
        fixed_bels.insert(gb_cid, gb_bel);
        reserved_globals.insert(glb);
        promoted += 1;
    }

    Ok(())
}

impl Packer for Ice40Packer<'_> {
    fn family(&self) -> &str {
        "ice40"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let normalized = normalize_generic_sv_cells(netlist)?;
        let netlist = normalized.as_ref().unwrap_or(netlist);
        let mut out = Netlist::new(netlist.top_module.clone());
        out.revision = netlist.revision;
        out.provenance = netlist.provenance.clone();
        out.top_ports = netlist.top_ports.clone();

        for n in &netlist.nets {
            let nid = out.add_net(n.hier_name.clone());
            out.nets[nid.0 as usize].is_clock = n.is_clock;
        }

        let mut const0_net: Option<NetId> = None;
        let mut const1_net: Option<NetId> = None;
        let mut get_const_net = |out: &mut Netlist, val: bool| -> Result<NetId, PackError> {
            let slot = if val {
                &mut const1_net
            } else {
                &mut const0_net
            };
            if let Some(nid) = *slot {
                return Ok(nid);
            }
            let nid = out.add_net(if val { "$const_1" } else { "$const_0" });
            let cid = out.add_cell(
                if val { "$const_lc_1" } else { "$const_lc_0" },
                "ICESTORM_LC",
            );
            out.cells[cid.0 as usize].params.insert(
                "LUT_INIT".into(),
                if val {
                    "1111111111111111".into()
                } else {
                    "0000000000000000".into()
                },
            );
            out.connect(cid, "O", PortDir::Output, nid)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            *slot = Some(nid);
            Ok(nid)
        };

        // Map every top-port net to its PCF port key so user-instantiated
        // `SB_IO`, `SB_GB_IO`, and `SB_PLL40_*PAD` cells consume their pads once.
        let mut top_port_net_to_key: FxHashMap<NetId, String> = FxHashMap::default();
        for tp in &netlist.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    let port_key = if tp.bits.len() == 1 {
                        tp.name.clone()
                    } else {
                        format!("{}[{bit_idx}]", tp.name)
                    };
                    top_port_net_to_key.insert(nid, port_key);
                }
            }
        }

        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut consumed_cells: FxHashSet<CellId> = FxHashSet::default();
        let mut matched_pcf_ports: FxHashSet<String> = FxHashSet::default();
        let mut handled_top_ports: FxHashSet<String> = FxHashSet::default();
        let mut used_pad_bels: FxHashSet<BelId> = FxHashSet::default();
        let mut reserved_globals: FxHashSet<u8> = FxHashSet::default();

        // 1. Identify and pack `SB_CARRY` chains (+ fused `SB_LUT4`s consuming CO on I3).
        let carry_cells: Vec<CellId> = netlist
            .cells
            .iter()
            .filter(|c| netlist.interner.resolve(c.kind) == "SB_CARRY")
            .map(|c| c.id)
            .collect();

        if !carry_cells.is_empty() {
            let mut co_driver: FxHashMap<NetId, CellId> = FxHashMap::default();
            let mut ci_consumers: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid.0 as usize];
                if let Some(Signal::Net(co)) = cell_port_signal(netlist, c, "CO") {
                    co_driver.insert(co, cid);
                }
                if let Some(Signal::Net(ci)) = cell_port_signal(netlist, c, "CI") {
                    ci_consumers.entry(ci).or_default().push(cid);
                }
            }
            for v in ci_consumers.values_mut() {
                v.sort();
            }

            let mut lut_by_i3: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for c in &netlist.cells {
                if netlist.interner.resolve(c.kind) == "SB_LUT4"
                    && let Some(Signal::Net(i3)) = cell_port_signal(netlist, c, "I3")
                {
                    lut_by_i3.entry(i3).or_default().push(c.id);
                }
            }

            let mut needs_passout: FxHashSet<CellId> = FxHashSet::default();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid.0 as usize];
                let Some(Signal::Net(co_net)) = cell_port_signal(netlist, c, "CO") else {
                    continue;
                };
                let top_uses_co = netlist
                    .top_ports
                    .iter()
                    .any(|tp| tp.dir == PortDir::Output && tp.bits.contains(&Signal::Net(co_net)));
                let carry_users = ci_consumers.get(&co_net).map_or(&[][..], Vec::as_slice);
                if top_uses_co || carry_users.len() > 1 {
                    needs_passout.insert(cid);
                    continue;
                }
                let next_carry = carry_users.first().copied();
                let mut dedicated_lut_count = 0usize;
                for u in &netlist.nets[co_net.0 as usize].users {
                    let uc = &netlist.cells[u.cell.0 as usize];
                    let ukind = netlist.interner.resolve(uc.kind);
                    let uport = netlist.interner.resolve(u.port);
                    if Some(u.cell) == next_carry && uport == "CI" {
                        continue;
                    }
                    if ukind == "SB_LUT4" && uport == "I3" && dedicated_lut_count == 0 {
                        if let Some(nc) = next_carry {
                            let ncell = &netlist.cells[nc.0 as usize];
                            let ni0 = cell_port_signal(netlist, ncell, "I0")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            let ni1 = cell_port_signal(netlist, ncell, "I1")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            if cell_port_signal(netlist, uc, "I1") == Some(ni0)
                                && cell_port_signal(netlist, uc, "I2") == Some(ni1)
                            {
                                dedicated_lut_count += 1;
                                continue;
                            }
                        } else {
                            dedicated_lut_count += 1;
                            continue;
                        }
                    }
                    needs_passout.insert(cid);
                    break;
                }
            }

            let mut primary_next: FxHashMap<CellId, CellId> = FxHashMap::default();
            let mut split_heads: FxHashSet<CellId> = FxHashSet::default();
            for (&co_net, &drv_cid) in &co_driver {
                if let Some(consumers) = ci_consumers.get(&co_net) {
                    if needs_passout.contains(&drv_cid) {
                        for &branch in consumers {
                            split_heads.insert(branch);
                        }
                    } else if let Some(&first) = consumers.first() {
                        primary_next.insert(drv_cid, first);
                    }
                }
            }

            let mut heads: Vec<CellId> = carry_cells
                .iter()
                .copied()
                .filter(|&cid| {
                    if split_heads.contains(&cid) {
                        return true;
                    }
                    let c = &netlist.cells[cid.0 as usize];
                    match cell_port_signal(netlist, c, "CI") {
                        Some(Signal::Net(ci)) => !co_driver.contains_key(&ci),
                        _ => true,
                    }
                })
                .collect();
            heads.sort();

            for head in heads {
                let mut chain = Vec::new();
                let mut cur = Some(head);
                while let Some(cid) = cur {
                    if !consumed_cells.insert(cid) {
                        return Err(PackError::Failed("cyclic SB_CARRY chain detected".into()));
                    }
                    chain.push(cid);
                    cur = primary_next.get(&cid).copied();
                }

                let mut chain_lcs: Vec<CellId> = Vec::new();
                let head_ci = cell_port_signal(netlist, &netlist.cells[head.0 as usize], "CI")
                    .ok_or_else(|| PackError::Failed("SB_CARRY missing CI port".into()))?;

                let mut initial_const_ci: Option<bool> = None;
                let mut prev_ded_cout: Option<NetId> = None;

                match head_ci {
                    Signal::Const(ConstBit::Zero) => initial_const_ci = Some(false),
                    Signal::Const(ConstBit::One) => initial_const_ci = Some(true),
                    Signal::Const(ConstBit::X | ConstBit::Z) => {
                        return Err(PackError::Failed("SB_CARRY CI cannot be X/Z".into()));
                    }
                    Signal::Net(ci_net) => {
                        let entry_lc =
                            out.add_cell(format!("$carry_entry_{}", head.0), "ICESTORM_LC");
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("LUT_INIT".into(), "0000000000000000".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CARRY_ENABLE".into(), "1".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CIN_SET".into(), "0".into());
                        out.connect(entry_lc, "I1", PortDir::Input, ci_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        out.connect(entry_lc, "I2", PortDir::Input, ci_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        let entry_co = out.add_net(format!("$carry_entry_co_{}", head.0));
                        out.connect(entry_lc, "COUT", PortDir::Output, entry_co)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        prev_ded_cout = Some(entry_co);
                        chain_lcs.push(entry_lc);
                    }
                }

                type ChainDffCtrl = (Option<Signal>, Option<Signal>, Option<Signal>, bool);
                let mut last_co_net: Option<NetId> = None;
                let mut chain_dff_ctrl: Option<ChainDffCtrl> = None;
                for (step_idx, &carry_cid) in chain.iter().enumerate() {
                    let c = &netlist.cells[carry_cid.0 as usize];
                    let ci_sig = cell_port_signal(netlist, c, "CI");
                    let i0_sig =
                        cell_port_signal(netlist, c, "I0").unwrap_or(Signal::Const(ConstBit::Zero));
                    let i1_sig =
                        cell_port_signal(netlist, c, "I1").unwrap_or(Signal::Const(ConstBit::Zero));
                    let co_net = match cell_port_signal(netlist, c, "CO") {
                        Some(Signal::Net(n)) => Some(n),
                        _ => None,
                    };
                    last_co_net = co_net;

                    let fused_lut: Option<CellId> = match ci_sig {
                        Some(Signal::Net(ci_n)) => lut_by_i3.get(&ci_n).and_then(|cands| {
                            cands.iter().copied().find(|&lcid| {
                                if consumed_cells.contains(&lcid) {
                                    return false;
                                }
                                let lc = &netlist.cells[lcid.0 as usize];
                                cell_port_signal(netlist, lc, "I1") == Some(i0_sig)
                                    && cell_port_signal(netlist, lc, "I2") == Some(i1_sig)
                            })
                        }),
                        Some(Signal::Const(cb)) if step_idx == 0 => {
                            netlist.cells.iter().find_map(|lc| {
                                if consumed_cells.contains(&lc.id)
                                    || netlist.interner.resolve(lc.kind) != "SB_LUT4"
                                {
                                    return None;
                                }
                                let i3_ok = cell_port_signal(netlist, lc, "I3")
                                    .unwrap_or(Signal::Const(ConstBit::Zero))
                                    == Signal::Const(cb);
                                (i3_ok
                                    && cell_port_signal(netlist, lc, "I1") == Some(i0_sig)
                                    && cell_port_signal(netlist, lc, "I2") == Some(i1_sig))
                                .then_some(lc.id)
                            })
                        }
                        _ => None,
                    };

                    let lc_cid = out.add_cell(c.hier_name.clone(), "ICESTORM_LC");
                    out.cells[lc_cid.0 as usize]
                        .params
                        .insert("CARRY_ENABLE".into(), "1".into());
                    if step_idx == 0
                        && let Some(set_val) = initial_const_ci
                    {
                        out.cells[lc_cid.0 as usize]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        out.cells[lc_cid.0 as usize]
                            .params
                            .insert("CIN_SET".into(), if set_val { "1" } else { "0" }.into());
                    }

                    let mut lut_init: u16 = 0;
                    if let Some(lcid) = fused_lut {
                        consumed_cells.insert(lcid);
                        let lcell = &netlist.cells[lcid.0 as usize];
                        let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                            PackError::Failed(format!(
                                "SB_LUT4 `{}` missing LUT_INIT",
                                lcell.hier_name
                            ))
                        })?;
                        lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                        if let Some(sig_i0) = cell_port_signal(netlist, lcell, "I0") {
                            match sig_i0 {
                                Signal::Net(n) => out
                                    .connect(lc_cid, "I0", PortDir::Input, n)
                                    .map_err(|e| PackError::Failed(e.to_string()))?,
                                Signal::Const(ConstBit::Zero) => {
                                    lut_init = fold_lut4_const(lut_init, 0, false);
                                }
                                Signal::Const(ConstBit::One) => {
                                    lut_init = fold_lut4_const(lut_init, 0, true);
                                }
                                Signal::Const(ConstBit::X | ConstBit::Z) => {
                                    return Err(PackError::Failed("X/Z on fused LUT I0".into()));
                                }
                            }
                        }
                        if let Some(Signal::Net(o_net)) = cell_port_signal(netlist, lcell, "O") {
                            let fused_dff = if !top_port_net_to_key.contains_key(&o_net)
                                && netlist.nets[o_net.0 as usize].users.len() == 1
                            {
                                let u = &netlist.nets[o_net.0 as usize].users[0];
                                if !consumed_cells.contains(&u.cell)
                                    && netlist.interner.resolve(u.port) == "D"
                                {
                                    let dcell = &netlist.cells[u.cell.0 as usize];
                                    let dkind = netlist.interner.resolve(dcell.kind);
                                    classify_sb_dff(dkind).and_then(|dff| {
                                        let ctrl = (
                                            cell_port_signal(netlist, dcell, "C"),
                                            if dff.has_en {
                                                cell_port_signal(netlist, dcell, "E")
                                            } else {
                                                None
                                            },
                                            if dff.has_sr {
                                                cell_port_signal(netlist, dcell, "R").or_else(
                                                    || cell_port_signal(netlist, dcell, "S"),
                                                )
                                            } else {
                                                None
                                            },
                                            dff.neg_clk,
                                        );
                                        if chain_dff_ctrl.is_none() || chain_dff_ctrl == Some(ctrl)
                                        {
                                            chain_dff_ctrl = Some(ctrl);
                                            Some((u.cell, dff))
                                        } else {
                                            None
                                        }
                                    })
                                } else {
                                    None
                                }
                            } else {
                                None
                            };

                            if let Some((dff_cid, dff)) = fused_dff {
                                consumed_cells.insert(dff_cid);
                                let dcell = &netlist.cells[dff_cid.0 as usize];
                                let dkind = netlist.interner.resolve(dcell.kind);
                                out.cells[lc_cid.0 as usize]
                                    .params
                                    .insert("DFF_ENABLE".into(), "1".into());
                                if dff.set_noreset {
                                    out.cells[lc_cid.0 as usize]
                                        .params
                                        .insert("SET_NORESET".into(), "1".into());
                                }
                                if dff.async_sr {
                                    out.cells[lc_cid.0 as usize]
                                        .params
                                        .insert("ASYNC_SR".into(), "1".into());
                                }
                                if dff.neg_clk {
                                    out.cells[lc_cid.0 as usize]
                                        .params
                                        .insert("NEG_CLK".into(), "1".into());
                                }
                                for dp in &dcell.ports {
                                    let dpname = netlist.interner.resolve(dp.port);
                                    if dpname == "D" {
                                        continue;
                                    }
                                    let mapped = match dpname {
                                        "C" => ("CLK", PortDir::Input),
                                        "Q" => ("O", PortDir::Output),
                                        "E" if dff.has_en => ("CEN", PortDir::Input),
                                        "R" | "S" if dff.has_sr => ("SR", PortDir::Input),
                                        other => {
                                            return Err(PackError::Failed(format!(
                                                "unexpected port `{other}` on {dkind} `{}`",
                                                dcell.hier_name
                                            )));
                                        }
                                    };
                                    let nid = match dp.signal {
                                        Signal::Net(n) => n,
                                        Signal::Const(ConstBit::Zero) => {
                                            get_const_net(&mut out, false)?
                                        }
                                        Signal::Const(ConstBit::One) => {
                                            get_const_net(&mut out, true)?
                                        }
                                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                                            return Err(PackError::Failed(format!(
                                                "unsupported X/Z constant on {dkind} `{}` port `{dpname}`",
                                                dcell.hier_name
                                            )));
                                        }
                                    };
                                    out.connect(lc_cid, mapped.0, mapped.1, nid)
                                        .map_err(|e| PackError::Failed(e.to_string()))?;
                                }
                            } else {
                                out.connect(lc_cid, "O", PortDir::Output, o_net)
                                    .map_err(|e| PackError::Failed(e.to_string()))?;
                            }
                        }
                        if let Some(ded_in) = prev_ded_cout {
                            out.connect(lc_cid, "I3", PortDir::Input, ded_in)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        } else if let Some(Signal::Net(ci_n)) = ci_sig {
                            out.connect(lc_cid, "I3", PortDir::Input, ci_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        } else if let Some(Signal::Const(ConstBit::One)) = ci_sig {
                            lut_init = fold_lut4_const(lut_init, 3, true);
                        } else if let Some(Signal::Const(ConstBit::Zero)) = ci_sig {
                            lut_init = fold_lut4_const(lut_init, 3, false);
                        }
                    } else if let Some(ded_in) = prev_ded_cout {
                        out.connect(lc_cid, "I3", PortDir::Input, ded_in)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    for (port_name, sig) in [("I1", i0_sig), ("I2", i1_sig)] {
                        let nid = match sig {
                            Signal::Net(n) => n,
                            Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                            Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                            Signal::Const(ConstBit::X | ConstBit::Z) => {
                                return Err(PackError::Failed(format!(
                                    "X/Z constant on SB_CARRY `{}` {port_name}",
                                    c.hier_name
                                )));
                            }
                        };
                        out.connect(lc_cid, port_name, PortDir::Input, nid)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    out.cells[lc_cid.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));

                    if let Some(co_n) = co_net {
                        if needs_passout.contains(&carry_cid) {
                            let ded_co = out.add_net(format!("$carry_ded_co_{}", carry_cid.0));
                            out.connect(lc_cid, "COUT", PortDir::Output, ded_co)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(ded_co);
                            chain_lcs.push(lc_cid);

                            let passout = out
                                .add_cell(format!("$carry_passout_{}", carry_cid.0), "ICESTORM_LC");
                            out.cells[passout.0 as usize]
                                .params
                                .insert("LUT_INIT".into(), "1111111100000000".into());
                            out.connect(passout, "I3", PortDir::Input, ded_co)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            out.connect(passout, "O", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            chain_lcs.push(passout);
                            last_co_net = None;
                            continue;
                        } else {
                            out.connect(lc_cid, "COUT", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(co_n);
                        }
                    } else {
                        prev_ded_cout = None;
                    }
                    chain_lcs.push(lc_cid);
                }

                if let Some(co_n) = last_co_net
                    && let Some(cands) = lut_by_i3.get(&co_n)
                    && let Some(&tail_lcid) =
                        cands.iter().find(|&&lcid| !consumed_cells.contains(&lcid))
                {
                    consumed_cells.insert(tail_lcid);
                    let lcell = &netlist.cells[tail_lcid.0 as usize];
                    let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                        PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", lcell.hier_name))
                    })?;
                    let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                    let tail_lc = out.add_cell(lcell.hier_name.clone(), "ICESTORM_LC");
                    for p in &lcell.ports {
                        let pname = netlist.interner.resolve(p.port);
                        match p.signal {
                            Signal::Net(nid) => out
                                .connect(tail_lc, pname, p.dir, nid)
                                .map_err(|e| PackError::Failed(e.to_string()))?,
                            Signal::Const(ConstBit::Zero) => {
                                let idx = match pname {
                                    "I0" => 0,
                                    "I1" => 1,
                                    "I2" => 2,
                                    "I3" => 3,
                                    _ => continue,
                                };
                                lut_init = fold_lut4_const(lut_init, idx, false);
                            }
                            Signal::Const(ConstBit::One) => {
                                let idx = match pname {
                                    "I0" => 0,
                                    "I1" => 1,
                                    "I2" => 2,
                                    "I3" => 3,
                                    _ => continue,
                                };
                                lut_init = fold_lut4_const(lut_init, idx, true);
                            }
                            Signal::Const(ConstBit::X | ConstBit::Z) => {
                                return Err(PackError::Failed("X/Z on tail LUT".into()));
                            }
                        }
                    }
                    out.cells[tail_lc.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                    chain_lcs.push(tail_lc);
                }

                if !chain_lcs.is_empty() {
                    let root = chain_lcs[0];
                    let members = chain_lcs[1..]
                        .iter()
                        .enumerate()
                        .map(|(i, &cid)| {
                            let slot = i + 1;
                            (cid, 0i16, (slot / 8) as i16, (slot % 8) as i16)
                        })
                        .collect();
                    clusters.push(RelativeCluster {
                        root,
                        require_root_z: Some(0),
                        members,
                    });
                }
            }

            for &cid in &carry_cells {
                if !consumed_cells.contains(&cid) {
                    return Err(PackError::Failed(format!(
                        "pure cyclic SB_CARRY loop involving cell {cid:?}"
                    )));
                }
            }
        }

        // 2. Lower remaining unconsumed logical cells fail-closed.
        // Pre-plan single-fanout `SB_LUT4 -> SB_DFF*.D` fusion into one `ICESTORM_LC`
        // (halving LC usage and eliminating the extra routing hop on every registered LUT).
        let mut dff_fused_lut: BTreeMap<CellId, CellId> = BTreeMap::new();
        for cell in &netlist.cells {
            if consumed_cells.contains(&cell.id) {
                continue;
            }
            if classify_sb_dff(netlist.interner.resolve(cell.kind)).is_none() {
                continue;
            }
            let Some(Signal::Net(d_net)) = cell_port_signal(netlist, cell, "D") else {
                continue;
            };
            if top_port_net_to_key.contains_key(&d_net) {
                continue;
            }
            let net_obj = &netlist.nets[d_net.0 as usize];
            if net_obj.users.len() != 1 {
                continue;
            }
            let Some(drv) = &net_obj.driver else {
                continue;
            };
            if consumed_cells.contains(&drv.cell) {
                continue;
            }
            let drv_cell = &netlist.cells[drv.cell.0 as usize];
            if netlist.interner.resolve(drv_cell.kind) == "SB_LUT4"
                && netlist.interner.resolve(drv.port) == "O"
            {
                consumed_cells.insert(drv.cell);
                dff_fused_lut.insert(cell.id, drv.cell);
            }
        }

        for cell in &netlist.cells {
            if consumed_cells.contains(&cell.id) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            if kind == "$scopeinfo" {
                continue;
            }
            if kind == "SB_LUT4" {
                let raw_init = cell.params.get("LUT_INIT").ok_or_else(|| {
                    PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", cell.hier_name))
                })?;
                let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                let mut net_conns: Vec<(&str, PortDir, NetId)> = Vec::new();

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match p.signal {
                        Signal::Net(nid) => net_conns.push((pname, p.dir, nid)),
                        Signal::Const(cb) => {
                            let input_idx = match pname {
                                "I0" => 0,
                                "I1" => 1,
                                "I2" => 2,
                                "I3" => 3,
                                other => {
                                    return Err(PackError::Failed(format!(
                                        "constant connected to non-input port `{other}` on SB_LUT4 `{}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            let val = match cb {
                                ConstBit::Zero => false,
                                ConstBit::One => true,
                                ConstBit::X | ConstBit::Z => {
                                    return Err(PackError::Failed(format!(
                                        "unsupported X/Z constant on SB_LUT4 `{}` port `{pname}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            lut_init = fold_lut4_const(lut_init, input_idx, val);
                        }
                    }
                }

                let cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                out.cells[cid.0 as usize]
                    .params
                    .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                for (pname, dir, nid) in net_conns {
                    out.connect(cid, pname, dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if let Some(dff) = classify_sb_dff(kind) {
                let cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                let fused = dff_fused_lut.get(&cell.id).copied();
                if let Some(lcid) = fused {
                    let lcell = &netlist.cells[lcid.0 as usize];
                    let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                        PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", lcell.hier_name))
                    })?;
                    let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                    let mut lut_in_conns: Vec<(&str, NetId)> = Vec::new();
                    for lp in &lcell.ports {
                        let lpname = netlist.interner.resolve(lp.port);
                        if lpname == "O" {
                            continue;
                        }
                        match lp.signal {
                            Signal::Net(nid) => lut_in_conns.push((lpname, nid)),
                            Signal::Const(cb) => {
                                let input_idx = match lpname {
                                    "I0" => 0,
                                    "I1" => 1,
                                    "I2" => 2,
                                    "I3" => 3,
                                    other => {
                                        return Err(PackError::Failed(format!(
                                            "constant connected to non-input port `{other}` on SB_LUT4 `{}`",
                                            lcell.hier_name
                                        )));
                                    }
                                };
                                let val = match cb {
                                    ConstBit::Zero => false,
                                    ConstBit::One => true,
                                    ConstBit::X | ConstBit::Z => {
                                        return Err(PackError::Failed(format!(
                                            "unsupported X/Z constant on SB_LUT4 `{}` port `{lpname}`",
                                            lcell.hier_name
                                        )));
                                    }
                                };
                                lut_init = fold_lut4_const(lut_init, input_idx, val);
                            }
                        }
                    }
                    out.cells[cid.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                    for (lpname, nid) in lut_in_conns {
                        out.connect(cid, lpname, PortDir::Input, nid)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                } else {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), "1010101010101010".into());
                }
                out.cells[cid.0 as usize]
                    .params
                    .insert("DFF_ENABLE".into(), "1".into());
                if dff.set_noreset {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("SET_NORESET".into(), "1".into());
                }
                if dff.async_sr {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("ASYNC_SR".into(), "1".into());
                }
                if dff.neg_clk {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("NEG_CLK".into(), "1".into());
                }

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    if pname == "D" && fused.is_some() {
                        continue;
                    }
                    let mapped = match pname {
                        "D" => ("I0", PortDir::Input),
                        "C" => ("CLK", PortDir::Input),
                        "Q" => ("O", PortDir::Output),
                        "E" if dff.has_en => ("CEN", PortDir::Input),
                        "R" | "S" if dff.has_sr => ("SR", PortDir::Input),
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on {kind} `{}`",
                                cell.hier_name
                            )));
                        }
                    };
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                        Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                            return Err(PackError::Failed(format!(
                                "unsupported X/Z constant on {kind} `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    };
                    out.connect(cid, mapped.0, mapped.1, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if kind == "SB_IO" {
                let Some(Signal::Net(pad_net)) = cell_port_signal(netlist, cell, "PACKAGE_PIN")
                else {
                    return Err(PackError::Failed(format!(
                        "SB_IO `{}` missing PACKAGE_PIN top-port connection",
                        cell.hier_name
                    )));
                };
                let port_key = top_port_net_to_key
                    .get(&pad_net)
                    .ok_or_else(|| {
                        PackError::Failed(format!(
                            "SB_IO `{}` PACKAGE_PIN is not connected to a top-level port",
                            cell.hier_name
                        ))
                    })?
                    .clone();
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!("missing PCF `set_io` for SB_IO port `{port_key}`"))
                })?;
                let bel_id = self
                    .device
                    .pin_bel(pin_name)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                if !used_pad_bels.insert(bel_id) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {bel_id:?} (pin `{pin_name}`) already occupied"
                    )));
                }
                matched_pcf_ports.insert(port_key.clone());
                handled_top_ports.insert(port_key.clone());

                let io_cid = out.add_cell(cell.hier_name.clone(), "SB_IO");
                let pin_type = cell
                    .params
                    .get("PIN_TYPE")
                    .map(|s| parse_u32_param(s, "PIN_TYPE"))
                    .transpose()?
                    .unwrap_or(0);
                out.cells[io_cid.0 as usize]
                    .params
                    .insert("PIN_TYPE".into(), format!("{:06b}", pin_type & 0x3f));
                if let Some(pu) = cell.params.get("PULLUP") {
                    let v = parse_u32_param(pu, "PULLUP")?;
                    out.cells[io_cid.0 as usize]
                        .params
                        .insert("PULLUP".into(), (v & 1).to_string());
                }
                if let Some(nt) = cell.params.get("NEG_TRIGGER") {
                    let v = parse_u32_param(nt, "NEG_TRIGGER")?;
                    out.cells[io_cid.0 as usize]
                        .params
                        .insert("NEG_TRIGGER".into(), (v & 1).to_string());
                }
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    if pname == "PACKAGE_PIN" {
                        continue;
                    }
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, true)?
                        }
                        _ => continue,
                    };
                    out.connect(io_cid, pname, p.dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
                fixed_bels.insert(io_cid, bel_id);
            } else if kind == "SB_GB" {
                if !self.has_bel_kind("SB_GB") {
                    return Err(PackError::Failed(
                        "device chipdb has no SB_GB global buffer BELs".into(),
                    ));
                }
                let gb_cid = out.add_cell(cell.hier_name.clone(), "SB_GB");
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match pname {
                        "USER_SIGNAL_TO_GLOBAL_BUFFER" | "GLOBAL_BUFFER_OUTPUT" => {
                            let nid = match p.signal {
                                Signal::Net(n) => n,
                                Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                                    get_const_net(&mut out, false)?
                                }
                                Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                                    get_const_net(&mut out, true)?
                                }
                                _ => {
                                    return Err(PackError::Failed(format!(
                                        "unsupported constant on SB_GB `{}` port `{pname}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            out.connect(gb_cid, pname, p.dir, nid)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on SB_GB `{}`",
                                cell.hier_name
                            )));
                        }
                    }
                }
            } else if kind == "SB_GB_IO" {
                let Some(Signal::Net(pad_net)) = cell_port_signal(netlist, cell, "PACKAGE_PIN")
                else {
                    return Err(PackError::Failed(format!(
                        "SB_GB_IO `{}` missing PACKAGE_PIN top-port connection",
                        cell.hier_name
                    )));
                };
                let port_key = top_port_net_to_key
                    .get(&pad_net)
                    .ok_or_else(|| {
                        PackError::Failed(format!(
                            "SB_GB_IO `{}` PACKAGE_PIN is not connected to a top-level port",
                            cell.hier_name
                        ))
                    })?
                    .clone();
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!(
                        "missing PCF `set_io` for SB_GB_IO port `{port_key}`"
                    ))
                })?;
                let loc = self
                    .device
                    .pin_loc(pin_name)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                let io_bel = self
                    .device
                    .pin_bel(pin_name)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                let &glb = self.device.gbufpin.get(&loc).ok_or_else(|| {
                    PackError::Failed(format!(
                        "SB_GB_IO `{}` pin `{pin_name}` at {loc:?} is not a global-buffer pad (.gbufpin)",
                        cell.hier_name
                    ))
                })?;
                let gb_bel = self.device.gb_bel_by_net[glb as usize].ok_or_else(|| {
                    PackError::Failed(format!(
                        "device chipdb has no SB_GB BEL for global network {glb}"
                    ))
                })?;
                if !used_pad_bels.insert(io_bel) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {io_bel:?} (pin `{pin_name}`) already occupied"
                    )));
                }
                if !reserved_globals.insert(glb) {
                    return Err(PackError::Failed(format!(
                        "global network {glb} already driven by another dedicated buffer"
                    )));
                }
                matched_pcf_ports.insert(port_key.clone());
                handled_top_ports.insert(port_key.clone());

                // 1) Companion SB_IO locked to the pad with IE forced on.
                let io_cid = out.add_cell(format!("{}$io", cell.hier_name), "SB_IO");
                let pin_type = cell
                    .params
                    .get("PIN_TYPE")
                    .map(|s| parse_u32_param(s, "PIN_TYPE"))
                    .transpose()?
                    .unwrap_or(0b000001);
                out.cells[io_cid.0 as usize]
                    .params
                    .insert("PIN_TYPE".into(), format!("{:06b}", pin_type & 0x3f));
                out.cells[io_cid.0 as usize]
                    .params
                    .insert("FORCE_IE".into(), "1".into());
                if let Some(pu) = cell.params.get("PULLUP") {
                    let v = parse_u32_param(pu, "PULLUP")?;
                    out.cells[io_cid.0 as usize]
                        .params
                        .insert("PULLUP".into(), (v & 1).to_string());
                }
                if let Some(nt) = cell.params.get("NEG_TRIGGER") {
                    let v = parse_u32_param(nt, "NEG_TRIGGER")?;
                    out.cells[io_cid.0 as usize]
                        .params
                        .insert("NEG_TRIGGER".into(), (v & 1).to_string());
                }
                let has_other_pad_users = netlist.nets[pad_net.0 as usize].users.iter().any(|u| {
                    !(u.cell == cell.id && netlist.interner.resolve(u.port) == "PACKAGE_PIN")
                });
                if has_other_pad_users {
                    return Err(PackError::Failed(format!(
                        "SB_GB_IO `{}` PACKAGE_PIN net `{port_key}` cannot also drive fabric sinks directly; use D_IN_0 or GLOBAL_BUFFER_OUTPUT",
                        cell.hier_name
                    )));
                }
                // 2) Companion SB_GB locked to the pad's dedicated global buffer.
                let gb_cid = out.add_cell(format!("{}$gb", cell.hier_name), "SB_GB");
                out.cells[gb_cid.0 as usize]
                    .params
                    .insert("FOR_PAD_IN".into(), "1".into());
                // Preserve PACKAGE_PIN on pad_net (0 sinks) so STA propagates `create_clock`
                // from the top-level port through SB_GB_IO to GLOBAL_BUFFER_OUTPUT.
                out.connect(gb_cid, "PACKAGE_PIN", PortDir::Output, pad_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match pname {
                        "PACKAGE_PIN" => {}
                        "GLOBAL_BUFFER_OUTPUT" => {
                            if let Signal::Net(nid) = p.signal {
                                out.connect(gb_cid, "GLOBAL_BUFFER_OUTPUT", PortDir::Output, nid)
                                    .map_err(|e| PackError::Failed(e.to_string()))?;
                            }
                        }
                        other => {
                            let nid = match p.signal {
                                Signal::Net(n) => n,
                                Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                                    get_const_net(&mut out, false)?
                                }
                                Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                                    get_const_net(&mut out, true)?
                                }
                                _ => continue,
                            };
                            out.connect(io_cid, other, p.dir, nid)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                    }
                }
                fixed_bels.insert(io_cid, io_bel);
                fixed_bels.insert(gb_cid, gb_bel);
            } else if let Some((neg_r, neg_w)) = classify_ram40(kind) {
                if !self.has_bel_kind("ICESTORM_RAM") {
                    return Err(PackError::Failed(format!(
                        "device chipdb has no ICESTORM_RAM BELs for {kind} `{}`",
                        cell.hier_name
                    )));
                }
                let ram_cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_RAM");
                if neg_r {
                    out.cells[ram_cid.0 as usize]
                        .params
                        .insert("NEG_CLK_R".into(), "1".into());
                }
                if neg_w {
                    out.cells[ram_cid.0 as usize]
                        .params
                        .insert("NEG_CLK_W".into(), "1".into());
                }
                let read_mode = cell
                    .params
                    .get("READ_MODE")
                    .map(|s| parse_u32_param(s, "READ_MODE"))
                    .transpose()?
                    .unwrap_or(0);
                let write_mode = cell
                    .params
                    .get("WRITE_MODE")
                    .map(|s| parse_u32_param(s, "WRITE_MODE"))
                    .transpose()?
                    .unwrap_or(0);
                if read_mode > 3 || write_mode > 3 {
                    return Err(PackError::Failed(format!(
                        "{kind} `{}` has out-of-range READ_MODE={read_mode}/WRITE_MODE={write_mode}",
                        cell.hier_name
                    )));
                }
                out.cells[ram_cid.0 as usize]
                    .params
                    .insert("READ_MODE".into(), read_mode.to_string());
                out.cells[ram_cid.0 as usize]
                    .params
                    .insert("WRITE_MODE".into(), write_mode.to_string());

                for row in 0..16u8 {
                    let key = format!("INIT_{row:X}");
                    if let Some(raw) = cell.params.get(&key) {
                        let norm = normalize_ram_init_hex(raw, &key)?;
                        out.cells[ram_cid.0 as usize].params.insert(key, norm);
                    }
                }

                for p in &cell.ports {
                    let raw_name = netlist.interner.resolve(p.port);
                    let norm_name = match raw_name {
                        "RCLKN" => "RCLK".to_owned(),
                        "WCLKN" => "WCLK".to_owned(),
                        other => normalize_indexed_port(other),
                    };
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, true)?
                        }
                        Signal::Const(ConstBit::X | ConstBit::Z) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        _ => continue,
                    };
                    out.connect(ram_cid, &norm_name, p.dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if kind == "SB_SPRAM256KA" {
                if !self.has_bel_kind("SB_SPRAM256KA") {
                    return Err(PackError::Failed(format!(
                        "device chipdb has no SB_SPRAM256KA BELs for `{}`",
                        cell.hier_name
                    )));
                }
                let sp_cid = out.add_cell(cell.hier_name.clone(), "SB_SPRAM256KA");
                for p in &cell.ports {
                    let norm_name = normalize_indexed_port(netlist.interner.resolve(p.port));
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, true)?
                        }
                        Signal::Const(ConstBit::X | ConstBit::Z) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        _ => continue,
                    };
                    out.connect(sp_cid, &norm_name, p.dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if kind == "SB_MAC16" {
                if !self.has_bel_kind("SB_MAC16") {
                    return Err(PackError::Failed(format!(
                        "device chipdb has no SB_MAC16 BELs for `{}`",
                        cell.hier_name
                    )));
                }
                let mac_cid = out.add_cell(cell.hier_name.clone(), "SB_MAC16");
                for (k, v) in &cell.params {
                    let parsed = parse_u32_param(v, k)?;
                    out.cells[mac_cid.0 as usize]
                        .params
                        .insert(k.clone(), parsed.to_string());
                }
                for p in &cell.ports {
                    let raw_name = netlist.interner.resolve(p.port);
                    if matches!(raw_name, "ACCUMCI" | "ACCUMCO" | "SIGNEXTIN" | "SIGNEXTOUT")
                        && matches!(p.signal, Signal::Net(_))
                    {
                        return Err(PackError::Failed(format!(
                            "SB_MAC16 `{}` cascade port `{raw_name}` is not supported in chipdb fabric routing",
                            cell.hier_name
                        )));
                    }
                    let norm_name = normalize_indexed_port(raw_name);
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, true)?
                        }
                        Signal::Const(ConstBit::X | ConstBit::Z) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        _ => continue,
                    };
                    out.connect(mac_cid, &norm_name, p.dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if matches!(kind, "SB_HFOSC" | "SB_LFOSC") {
                if !self.has_bel_kind(kind) {
                    return Err(PackError::Failed(format!(
                        "device chipdb has no {kind} BELs for `{}`",
                        cell.hier_name
                    )));
                }
                let osc_cid = out.add_cell(cell.hier_name.clone(), kind);
                if kind == "SB_HFOSC" {
                    let div = cell
                        .params
                        .get("CLKHF_DIV")
                        .map(|s| parse_u32_param(s, "CLKHF_DIV"))
                        .transpose()?
                        .unwrap_or(0);
                    if div > 3 {
                        return Err(PackError::Failed(format!(
                            "SB_HFOSC `{}` CLKHF_DIV={div} out of range (0..=3)",
                            cell.hier_name
                        )));
                    }
                    out.cells[osc_cid.0 as usize]
                        .params
                        .insert("CLKHF_DIV".into(), format!("0b{div:02b}"));
                    if let Some(trim) = cell.params.get("TRIM_EN") {
                        let tv = parse_u32_param(trim, "TRIM_EN")?;
                        out.cells[osc_cid.0 as usize]
                            .params
                            .insert("TRIM_EN".into(), format!("0b{}", tv & 1));
                    }
                }
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, true)?
                        }
                        _ => continue,
                    };
                    out.connect(osc_cid, pname, p.dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if let Some((plltype, is_pad)) = classify_pll40(kind) {
                if !self.has_bel_kind("ICESTORM_PLL") {
                    return Err(PackError::Failed(format!(
                        "device chipdb has no unlocked ICESTORM_PLL BELs for {kind} `{}` (may be LOCKED in package `{}`)",
                        cell.hier_name, self.device.meta.package
                    )));
                }
                let pll_cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_PLL");
                let params = &mut out.cells[pll_cid.0 as usize].params;
                params.insert("PLLTYPE".into(), plltype.to_string());

                let fb = cell
                    .params
                    .get("FEEDBACK_PATH")
                    .map(|s| encode_pll_feedback(s))
                    .transpose()?
                    .unwrap_or(1);
                params.insert("FEEDBACK_PATH".into(), fb.to_string());

                let sel_a = cell
                    .params
                    .get("PLLOUT_SELECT_PORTA")
                    .or_else(|| cell.params.get("PLLOUT_SELECT"))
                    .map(|s| encode_pllout_select(s, "PLLOUT_SELECT_A"))
                    .transpose()?
                    .unwrap_or(0);
                params.insert("PLLOUT_SELECT_A".into(), sel_a.to_string());

                let sel_b = cell
                    .params
                    .get("PLLOUT_SELECT_PORTB")
                    .map(|s| encode_pllout_select(s, "PLLOUT_SELECT_B"))
                    .transpose()?
                    .unwrap_or(0);
                params.insert("PLLOUT_SELECT_B".into(), sel_b.to_string());

                let dyn_fb = cell
                    .params
                    .get("DELAY_ADJUSTMENT_MODE_FEEDBACK")
                    .is_some_and(|v| v.trim().trim_matches('"') == "DYNAMIC");
                let dyn_rel = cell
                    .params
                    .get("DELAY_ADJUSTMENT_MODE_RELATIVE")
                    .is_some_and(|v| v.trim().trim_matches('"') == "DYNAMIC");
                params.insert(
                    "DELAY_ADJMODE_FB".into(),
                    if dyn_fb { "1" } else { "0" }.into(),
                );
                params.insert(
                    "DELAY_ADJMODE_REL".into(),
                    if dyn_rel { "1" } else { "0" }.into(),
                );

                let fda_fb = if dyn_fb {
                    15
                } else {
                    cell.params
                        .get("FDA_FEEDBACK")
                        .map(|s| parse_u32_param(s, "FDA_FEEDBACK"))
                        .transpose()?
                        .unwrap_or(0)
                };
                let fda_rel = if dyn_rel {
                    15
                } else {
                    cell.params
                        .get("FDA_RELATIVE")
                        .map(|s| parse_u32_param(s, "FDA_RELATIVE"))
                        .transpose()?
                        .unwrap_or(0)
                };
                params.insert("FDA_FEEDBACK".into(), fda_fb.to_string());
                params.insert("FDA_RELATIVE".into(), fda_rel.to_string());

                for (dst_key, src_keys) in [
                    ("DIVR", &["DIVR"][..]),
                    ("DIVF", &["DIVF"][..]),
                    ("DIVQ", &["DIVQ"][..]),
                    ("FILTER_RANGE", &["FILTER_RANGE"][..]),
                    ("SHIFTREG_DIV_MODE", &["SHIFTREG_DIV_MODE"][..]),
                    (
                        "ENABLE_ICEGATE_PORTA",
                        &["ENABLE_ICEGATE_PORTA", "ENABLE_ICEGATE"][..],
                    ),
                    ("ENABLE_ICEGATE_PORTB", &["ENABLE_ICEGATE_PORTB"][..]),
                    ("TEST_MODE", &["TEST_MODE"][..]),
                ] {
                    if let Some(raw) = src_keys.iter().find_map(|k| cell.params.get(*k)) {
                        let v = parse_u32_param(raw, dst_key)?;
                        params.insert(dst_key.into(), v.to_string());
                    }
                }

                if is_pad {
                    let Some(Signal::Net(pad_net)) = cell_port_signal(netlist, cell, "PACKAGEPIN")
                    else {
                        return Err(PackError::Failed(format!(
                            "{kind} `{}` missing PACKAGEPIN top-port connection",
                            cell.hier_name
                        )));
                    };
                    let port_key = top_port_net_to_key
                        .get(&pad_net)
                        .ok_or_else(|| {
                            PackError::Failed(format!(
                                "{kind} `{}` PACKAGEPIN is not connected to a top-level port",
                                cell.hier_name
                            ))
                        })?
                        .clone();
                    let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                        PackError::Failed(format!(
                            "missing PCF `set_io` for {kind} PACKAGEPIN `{port_key}`"
                        ))
                    })?;
                    let loc = self
                        .device
                        .pin_loc(pin_name)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                    let io_bel = self
                        .device
                        .pin_bel(pin_name)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                    let pll_bel = self.device.find_pll_bel_for_pad(loc).ok_or_else(|| {
                        PackError::Failed(format!(
                            "{kind} `{}` pin `{pin_name}` at {loc:?} does not match any unlocked PLL PAD site",
                            cell.hier_name
                        ))
                    })?;
                    if !used_pad_bels.insert(io_bel) {
                        return Err(PackError::Failed(format!(
                            "pad BEL {io_bel:?} (pin `{pin_name}`) already occupied"
                        )));
                    }
                    if matches!(plltype, 4 | 6)
                        && let Some(meta) = self.device.extra_cell_meta.get(&pll_bel)
                        && let Some(b_loc) = meta.pllout_b
                        && let Some(&b_io_bel) = self.device.io_bel_at.get(&b_loc)
                        && !used_pad_bels.insert(b_io_bel)
                    {
                        return Err(PackError::Failed(format!(
                            "PLLOUT_B pad BEL {b_io_bel:?} already occupied"
                        )));
                    }
                    let has_other_pad_users =
                        netlist.nets[pad_net.0 as usize].users.iter().any(|u| {
                            !(u.cell == cell.id && netlist.interner.resolve(u.port) == "PACKAGEPIN")
                        });
                    if has_other_pad_users {
                        return Err(PackError::Failed(format!(
                            "{kind} `{}` PACKAGEPIN net `{port_key}` cannot also drive fabric sinks; use SB_PLL40_2_PAD Port A or SB_PLL40_CORE",
                            cell.hier_name
                        )));
                    }
                    matched_pcf_ports.insert(port_key.clone());
                    handled_top_ports.insert(port_key);
                    fixed_bels.insert(pll_cid, pll_bel);
                    // Preserve PACKAGEPIN on pad_net (zero sinks, verified above) so STA can
                    // propagate top-level `create_clock` constraints through PAD PLLs.
                    out.connect(pll_cid, "PACKAGEPIN", PortDir::Output, pad_net)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }

                for p in &cell.ports {
                    let raw_name = netlist.interner.resolve(p.port);
                    if raw_name == "PACKAGEPIN" {
                        continue;
                    }
                    let mapped_name = match raw_name {
                        "PLLOUTCORE" | "PLLOUTCOREA" => "PLLOUT_A".to_owned(),
                        "PLLOUTGLOBAL" | "PLLOUTGLOBALA" => "PLLOUT_A_GLOBAL".to_owned(),
                        "PLLOUTCOREB" => "PLLOUT_B".to_owned(),
                        "PLLOUTGLOBALB" => "PLLOUT_B_GLOBAL".to_owned(),
                        other => normalize_indexed_port(other),
                    };
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            get_const_net(&mut out, true)?
                        }
                        _ => continue,
                    };
                    out.connect(pll_cid, &mapped_name, p.dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    "ice40".into(),
                ));
            }
        }

        // 3. Insert SB_IO cells for remaining bare top-level ports and reject surplus/typo PCF entries.
        let top_ports = out.top_ports.clone();
        for tp in &top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                let port_key = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                if handled_top_ports.contains(&port_key) {
                    continue;
                }
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!("missing PCF `set_io` for top port `{port_key}`"))
                })?;
                matched_pcf_ports.insert(port_key.clone());
                let bel_id = self
                    .device
                    .pin_bel(pin_name)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                if !used_pad_bels.insert(bel_id) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {bel_id:?} (pin `{pin_name}`) already occupied"
                    )));
                }

                let net_id = match *sig {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, false)?
                    }
                    Signal::Const(ConstBit::One) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, true)?
                    }
                    other => {
                        return Err(PackError::Failed(format!(
                            "unsupported constant signal {other:?} on top port `{port_key}`"
                        )));
                    }
                };

                let io_cid = out.add_cell(format!("$io_{port_key}"), "SB_IO");
                match tp.dir {
                    PortDir::Input => {
                        out.cells[io_cid.0 as usize]
                            .params
                            .insert("PIN_TYPE".into(), "000001".into());
                        out.connect(io_cid, "D_IN_0", PortDir::Output, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Output => {
                        out.cells[io_cid.0 as usize]
                            .params
                            .insert("PIN_TYPE".into(), "011000".into());
                        out.connect(io_cid, "D_OUT_0", PortDir::Input, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Inout => {
                        return Err(PackError::Failed(format!(
                            "bare inout port `{port_key}` requires an explicit SB_IO instantiation"
                        )));
                    }
                }
                fixed_bels.insert(io_cid, bel_id);
            }
        }

        for pcf_port in self.pcf.port_to_pin.keys() {
            if !matched_pcf_ports.contains(pcf_port) && !self.pcf.warn_no_port.contains(pcf_port) {
                return Err(PackError::Failed(format!(
                    "PCF binds unknown port `{pcf_port}` (not in top module; pass `--warn-no-port` if intentional)"
                )));
            }
        }

        promote_ice40_globals(
            &mut out,
            self.device,
            &mut fixed_bels,
            &mut reserved_globals,
        )?;

        let mut pd = PackedDesign::from_netlist(out);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
        Ok(pd)
    }
}
