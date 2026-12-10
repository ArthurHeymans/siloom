//! Gowin BSRAM (`SP`/`SDP`/`DP`) and distributed RAM (`RAM16SDP4`) packing.

use super::{ConstNets, copy_cell_port, rewire_port, strip_port_brackets};
use crate::device::{GowinDb, GowinFamily};
use siloom_ir::{CellId, Netlist, PortDir};
use siloom_pack::PackError;

/// modes skip every 9th pin on `DI` / `DO`.
fn bsram_rename_ports(nl: &mut Netlist, cell: CellId, bit_width: u64, prefix: &str, offset: usize) {
    let num = if matches!(bit_width, 9 | 18 | 36) {
        36
    } else {
        32
    };
    let mut j = offset;
    for i in 0..num {
        if i > 0 && i % 8 == 0 && matches!(bit_width, 16 | 32) {
            j += 1;
        }
        let dst = if offset != 0 { j % 36 } else { j };
        nl.rename_port(cell, &format!("{prefix}[{i}]"), &format!("{prefix}{dst}"));
        j += 1;
    }
}

/// Ensure a BSRAM integer parameter is stored as a fixed-width binary string (as required by
/// `gowin_pack`), rejecting malformed or out-of-range values instead of silently defaulting.
fn ensure_bsram_bin_param(
    nl: &mut Netlist,
    cell: CellId,
    key: &str,
    default: u64,
    width: usize,
) -> Result<u64, PackError> {
    let cell_name = nl.cells[cell].hier_name.clone();
    let params = &mut nl.cells[cell].params;
    let val = if let Some(cur) = params.get(key) {
        siloom_ir::param::parse_int(cur).ok_or_else(|| {
            PackError::Failed(format!(
                "BSRAM `{cell_name}` has malformed parameter `{key}={cur}`"
            ))
        })?
    } else {
        default
    };
    if width < 64 && val >= (1u64 << width) {
        return Err(PackError::Failed(format!(
            "BSRAM `{cell_name}` parameter `{key}={val}` exceeds {width}-bit width"
        )));
    }
    params.insert(key.into(), format!("{val:0width$b}"));
    Ok(val)
}

/// Fail closed if any `BLKSEL*` pin on `cell` is driven by a non-GND net (`NEED_BLKSEL_FIX`).
fn reject_nonzero_blksel_pins(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    prefixes: &[&str],
) -> Result<(), PackError> {
    let cell_name = &nl.cells[cell].hier_name;
    for prefix in prefixes {
        for i in 0..3 {
            let p_bracket = format!("{prefix}[{i}]");
            let p_flat = format!("{prefix}{i}");
            for pname in [&p_bracket, &p_flat] {
                if let Some(net) = nl.port_net(cell, pname)
                    && !consts.is_gnd(Some(net))
                {
                    return Err(PackError::Failed(format!(
                        "BSRAM `{cell_name}` uses dynamic/non-zero `{pname}` (NEED_BLKSEL_FIX not yet implemented)"
                    )));
                }
            }
        }
    }
    Ok(())
}

/// Chip-specific BSRAM workarounds siloom does not implement yet.
#[derive(Debug, Clone, Copy)]
struct BsramQuirks {
    /// `NEED_SP_FIX`: no BSRAM support at all.
    needs_sp_fix: bool,
    /// `NEED_BSRAM_OUTREG_FIX`: `READ_MODE=1` below 16 bits.
    needs_outreg_fix: bool,
    /// 32/36-bit single-port needs two-BSRAM splitting.
    lacks_single_sp32: bool,
}

impl BsramQuirks {
    /// One row per Apycula chip code; unlisted chips have no quirks.
    fn for_chip(family_code: &str) -> Self {
        let (needs_sp_fix, needs_outreg_fix, lacks_single_sp32) = match family_code {
            "GW1N-1" | "GW1N-4" | "GW1N-9" | "GW2A-18" => (true, false, false),
            "GW1N-9C" => (false, true, true),
            "GW2A-18C" => (false, true, false),
            "GW1NS-4" | "GW1NS-4C" => (false, false, true),
            _ => (false, false, false),
        };
        Self {
            needs_sp_fix,
            needs_outreg_fix,
            lacks_single_sp32,
        }
    }
}

/// Pack a Gowin `SP` / `SPX9` / `SDP` / `SDPB` / `SDPX9B` / `DP` / `DPB` / `DPX9B` cell onto the `BSRAM` BEL pinout.
pub(super) fn pack_bsram_cell(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    cell: CellId,
    device: &dyn GowinDb,
) -> Result<(), PackError> {
    let family_code = device.family_code();
    let BsramQuirks {
        needs_sp_fix,
        needs_outreg_fix,
        lacks_single_sp32,
    } = BsramQuirks::for_chip(family_code);
    let is_gw5a = device.family() == GowinFamily::Gw5a;
    let kind = nl.cell_kind(cell).to_owned();
    let cell_name = nl.cells[cell].hier_name.clone();
    // Fail closed on families requiring chip-specific BSRAM logic workarounds not yet implemented.
    if needs_sp_fix {
        return Err(PackError::Failed(format!(
            "BSRAM `{cell_name}` ({kind}) is not yet supported on {family_code} (NEED_SP_FIX)"
        )));
    }

    match kind.as_str() {
        "SP" | "SPX9" => {
            let is_x9 = kind == "SPX9";
            let default_bw = if is_x9 { 36 } else { 32 };
            nl.cells[cell]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            let bw = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH", default_bw, 32)?;
            let blk_sel = ensure_bsram_bin_param(nl, cell, "BLK_SEL", 0, 3)?;
            let read_mode = ensure_bsram_bin_param(nl, cell, "READ_MODE", 0, 1)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE", 0, 2)?;
            nl.cells[cell]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            let wide = bw == 32 || bw == 36;
            if wide && lacks_single_sp32 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BIT_WIDTH={bw}) requires two-BSRAM splitting on {family_code}"
                )));
            }
            if needs_outreg_fix && read_mode == 1 && bw < 16 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} READ_MODE=1 BIT_WIDTH={bw}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk_sel != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL={blk_sel}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSEL"])?;

            for i in 0..3 {
                nl.rename_port(cell, &format!("BLKSEL[{i}]"), &format!("BLKSEL{i}"));
                if wide {
                    copy_cell_port(nl, cell, &format!("BLKSEL{i}"), &format!("BLKSELB{i}"))?;
                }
            }
            for i in 0..14 {
                nl.rename_port(cell, &format!("AD[{i}]"), &format!("AD{i}"));
                if wide {
                    if i < 4 {
                        if i > 1 {
                            let gnd = consts.get_or_create(nl, false)?;
                            if let Some(n) = nl.port_net(cell, &format!("AD{i}")) {
                                rewire_port(nl, cell, &format!("ADB{}", i - 2), PortDir::Input, n)?;
                            }
                            rewire_port(nl, cell, &format!("AD{i}"), PortDir::Input, gnd)?;
                            rewire_port(nl, cell, &format!("ADB{i}"), PortDir::Input, gnd)?;
                        }
                    } else {
                        copy_cell_port(nl, cell, &format!("AD{i}"), &format!("ADB{i}"))?;
                    }
                }
            }
            if wide {
                for (a, b) in [
                    ("CLK", "CLKB"),
                    ("OCE", "OCEB"),
                    ("CE", "CEB"),
                    ("RESET", "RESETB"),
                    ("WRE", "WREB"),
                ] {
                    copy_cell_port(nl, cell, a, b)?;
                }
                let gnd = consts.get_or_create(nl, false)?;
                let vcc = consts.get_or_create(nl, true)?;
                rewire_port(nl, cell, "AD4", PortDir::Input, gnd)?;
                rewire_port(nl, cell, "ADB4", PortDir::Input, vcc)?;
            }
            bsram_rename_ports(nl, cell, bw, "DI", 0);
            bsram_rename_ports(nl, cell, bw, "DO", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell].kind = nl.interner.intern("SP");
            Ok(())
        }
        "SDP" | "SDPB" | "SDPX9B" => {
            let is_x9 = kind == "SDPX9B";
            let default_bw = if is_x9 { 36 } else { 32 };
            nl.cells[cell]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            // Legacy `SDP` uses a single `BLK_SEL` parameter; translate it to `BLK_SEL_0`/`BLK_SEL_1`.
            if kind == "SDP"
                && let Some(legacy_blk) = nl.cells[cell].params.remove("BLK_SEL")
            {
                let p = &mut nl.cells[cell].params;
                p.entry("BLK_SEL_0".into())
                    .or_insert_with(|| legacy_blk.clone());
                p.entry("BLK_SEL_1".into()).or_insert(legacy_blk);
            }
            let bw0 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_0", default_bw, 32)?;
            let bw1 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_1", default_bw, 32)?;
            let blk0 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_0", 0, 3)?;
            let blk1 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_1", 0, 3)?;
            let read_mode = ensure_bsram_bin_param(nl, cell, "READ_MODE", 0, 1)?;
            nl.cells[cell]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            if bw0 != bw1 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) asymmetric widths BIT_WIDTH_0={bw0} != BIT_WIDTH_1={bw1} are not yet supported"
                )));
            }
            if needs_outreg_fix && read_mode == 1 && bw1 < 16 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} READ_MODE=1 BIT_WIDTH_1={bw1}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk0 != 0 || blk1 != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL_0={blk0} BLK_SEL_1={blk1}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSELA", "BLKSELB", "BLKSEL"])?;

            // Tie unconnected SDPB/SDPX9B inputs to GND explicitly instead of
            // relying on unrouted BSRAM pins reading as 0 (and so post-emit
            // verification sees every input).
            if kind != "SDP" {
                let gnd = consts.get_or_create(nl, false)?;
                let fixed = ["CLKA", "CEA", "RESETA", "CLKB", "CEB", "RESETB", "OCE"];
                let indexed = [("ADA", 14), ("ADB", 14), ("BLKSELA", 3), ("BLKSELB", 3)]
                    .into_iter()
                    .chain(std::iter::once(("DI", bw0)))
                    .flat_map(|(base, n)| (0..n).map(move |i| format!("{base}[{i}]")));
                let pins: Vec<String> = fixed
                    .map(str::to_owned)
                    .into_iter()
                    .chain(indexed)
                    .collect();
                // A single `RESET` pin becomes `RESETB` below.
                let has_reset = nl.port_signal(cell, "RESET").is_some();
                for pin in pins {
                    if nl.port_signal(cell, &pin).is_none() && !(pin == "RESETB" && has_reset) {
                        rewire_port(nl, cell, &pin, PortDir::Input, gnd)?;
                    }
                }
            }

            if nl.port_net(cell, "OCEB").is_none() {
                copy_cell_port(nl, cell, "OCE", "OCEB")?;
            }
            if nl.port_net(cell, "RESETB").is_none() {
                nl.rename_port(cell, "RESET", "RESETB");
            }
            let vcc = consts.get_or_create(nl, true)?;
            let gnd = consts.get_or_create(nl, false)?;
            if nl.port_net(cell, "WREA").is_none() {
                rewire_port(nl, cell, "WREA", PortDir::Input, vcc)?;
            }
            let wide_b = bw1 == 32 || bw1 == 36;
            if is_gw5a && wide_b {
                // GW5A `NEED_SDP_FIX`: split 32/36-bit SDP into two 16/18-bit SDPs (`<name>` + `<name>_AUX`).
                let half_bw = bw1 / 2;
                let half_bw_bin = format!("{half_bw:032b}");
                nl.cells[cell]
                    .params
                    .insert("BIT_WIDTH_0".into(), half_bw_bin.clone());
                nl.cells[cell]
                    .params
                    .insert("BIT_WIDTH_1".into(), half_bw_bin);

                let aux = nl.add_cell(format!("{cell_name}_AUX"), "SDP");
                let main_params = nl.cells[cell].params.clone();
                let main_subtype = nl.cells[cell]
                    .attrs
                    .get("BSRAM_SUBTYPE")
                    .cloned()
                    .unwrap_or_default();
                nl.cells[aux]
                    .attrs
                    .insert("BSRAM_SUBTYPE".into(), main_subtype);
                nl.cells[aux]
                    .attrs
                    .insert("AUX".into(), "00000000000000000000000000000001".into());
                for (k, v) in &main_params {
                    if !k.starts_with("INIT_RAM_") {
                        nl.cells[aux].params.insert(k.clone(), v.clone());
                    }
                }
                // Handle INIT_RAM_* if any non-zero bits exist (fail closed if non-zero init needs interleaving,
                // or drop all-zero INIT_RAM_* rows which are redundant).
                let init_keys: Vec<String> = nl.cells[cell]
                    .params
                    .keys()
                    .filter(|k| k.starts_with("INIT_RAM_"))
                    .cloned()
                    .collect();
                for k in init_keys {
                    let v = nl.cells[cell].params.remove(&k).unwrap_or_default();
                    if v.bytes().any(|b| b == b'1') {
                        return Err(PackError::Failed(format!(
                            "BSRAM `{cell_name}` ({kind} BIT_WIDTH={bw1}) non-zero `{k}` splitting not yet implemented on {family_code}"
                        )));
                    }
                }

                // Shared control signals for aux.
                for pname in [
                    "CLKA",
                    "CLKB",
                    "CEA",
                    "CEB",
                    "OCE",
                    "OCEB",
                    "RESETB",
                    "BLKSELA[0]",
                    "BLKSELA[1]",
                    "BLKSELA[2]",
                    "BLKSELB[0]",
                    "BLKSELB[1]",
                    "BLKSELB[2]",
                ] {
                    if let Some(n) = nl.port_net(cell, pname) {
                        rewire_port(nl, aux, pname, PortDir::Input, n)?;
                    }
                }
                rewire_port(nl, cell, "WREB", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "WREA", PortDir::Input, vcc)?;
                rewire_port(nl, aux, "WREB", PortDir::Input, gnd)?;

                // Byte enables & address lines:
                // Main: ADA0..1 = orig ADA[0..1], ADA2..4 = GND, ADB0..4 = GND, ADA5..13/ADB5..13 unchanged.
                // Aux:  ADA0..1 = orig ADA[2..3], ADA2..3 = GND, ADA4 = VCC, ADB0..3 = GND, ADB4 = VCC, ADA5..13/ADB5..13 copied.
                let ada2 = nl.port_net(cell, "ADA[2]").unwrap_or(gnd);
                let ada3 = nl.port_net(cell, "ADA[3]").unwrap_or(gnd);
                rewire_port(nl, aux, "ADA0", PortDir::Input, ada2)?;
                rewire_port(nl, aux, "ADA1", PortDir::Input, ada3)?;
                for i in 2..=4 {
                    rewire_port(nl, cell, &format!("ADA[{i}]"), PortDir::Input, gnd)?;
                }
                rewire_port(nl, aux, "ADA2", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "ADA3", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "ADA4", PortDir::Input, vcc)?;
                for i in 0..=4 {
                    rewire_port(nl, cell, &format!("ADB[{i}]"), PortDir::Input, gnd)?;
                }
                for i in 0..=3 {
                    rewire_port(nl, aux, &format!("ADB{i}"), PortDir::Input, gnd)?;
                }
                rewire_port(nl, aux, "ADB4", PortDir::Input, vcc)?;
                for i in 5..14 {
                    if let Some(n) = nl.port_net(cell, &format!("ADA[{i}]")) {
                        rewire_port(nl, aux, &format!("ADA{i}"), PortDir::Input, n)?;
                    }
                    if let Some(n) = nl.port_net(cell, &format!("ADB[{i}]")) {
                        rewire_port(nl, aux, &format!("ADB{i}"), PortDir::Input, n)?;
                    }
                }

                // Move upper half of DI/DO to aux, then rename both halves for 16/18-bit mode.
                let half = half_bw as usize;
                for i in 0..half {
                    let src_di = format!("DI[{}]", i + half);
                    if let Some(n) = nl.port_net(cell, &src_di) {
                        nl.disconnect_port(cell, &src_di);
                        rewire_port(nl, aux, &format!("DI[{i}]"), PortDir::Input, n)?;
                    }
                    let src_do = format!("DO[{}]", i + half);
                    if let Some(n) = nl.port_net(cell, &src_do) {
                        nl.disconnect_port(cell, &src_do);
                        rewire_port(nl, aux, &format!("DO[{i}]"), PortDir::Output, n)?;
                    }
                }
                bsram_rename_ports(nl, cell, half_bw, "DI", 0);
                bsram_rename_ports(nl, cell, half_bw, "DO", 18);
                bsram_rename_ports(nl, aux, half_bw, "DI", 0);
                bsram_rename_ports(nl, aux, half_bw, "DO", 18);
                strip_port_brackets(nl, cell);
                strip_port_brackets(nl, aux);
                nl.cells[cell].kind = nl.interner.intern("SDP");
                return Ok(());
            }

            if nl.port_net(cell, "WREB").is_none() {
                rewire_port(
                    nl,
                    cell,
                    "WREB",
                    PortDir::Input,
                    if wide_b { vcc } else { gnd },
                )?;
            }
            bsram_rename_ports(nl, cell, bw1, "DO", if wide_b { 0 } else { 18 });
            bsram_rename_ports(nl, cell, bw1, "DI", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell].kind = nl.interner.intern("SDP");
            Ok(())
        }
        "DP" | "DPB" | "DPX9B" => {
            let is_x9 = kind == "DPX9B";
            let default_bw = if is_x9 { 18 } else { 16 };
            nl.cells[cell]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            let bw0 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_0", default_bw, 32)?;
            let bw1 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_1", default_bw, 32)?;
            let blk0 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_0", 0, 3)?;
            let blk1 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_1", 0, 3)?;
            let rm0 = ensure_bsram_bin_param(nl, cell, "READ_MODE0", 0, 1)?;
            let rm1 = ensure_bsram_bin_param(nl, cell, "READ_MODE1", 0, 1)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE0", 0, 32)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE1", 0, 32)?;
            nl.cells[cell]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            if bw0 >= 32 || bw1 >= 32 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) unsupported DP width BIT_WIDTH_0={bw0} BIT_WIDTH_1={bw1}"
                )));
            }
            if needs_outreg_fix && ((rm0 == 1 && bw0 < 16) || (rm1 == 1 && bw1 < 16)) {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk0 != 0 || blk1 != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL_0={blk0} BLK_SEL_1={blk1}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSELA", "BLKSELB"])?;

            bsram_rename_ports(nl, cell, bw0, "DIA", 0);
            bsram_rename_ports(nl, cell, bw0, "DOA", 0);
            bsram_rename_ports(nl, cell, bw1, "DIB", 0);
            bsram_rename_ports(nl, cell, bw1, "DOB", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell].kind = nl.interner.intern("DP");
            Ok(())
        }
        other => Err(PackError::UnsupportedPrimitive(
            other.to_owned(),
            "gowin".into(),
        )),
    }
}

/// Pack a Gowin `RAM16SDP4` distributed SSRAM cell onto its Apycula BEL pinout:
/// strips brackets on `DI`/`WAD`/`DO`, fans each `RAD[k]` bit onto `RAD{k}_0..3`
/// (broadcasting read address bit `k` to all 4 LUTs), and defaults `INIT_0..3`.
pub(super) fn pack_ram16_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    for k in 0..4 {
        let pname = format!("RAD{k}");
        if let Some(net) = nl.port_net(cell, &pname) {
            nl.disconnect_port(cell, &pname);
            for lut in 0..4 {
                nl.connect(cell, &format!("RAD{k}_{lut}"), PortDir::Input, net)?;
            }
        }
    }
    let params = &mut nl.cells[cell].params;
    for i in 0..4 {
        params
            .entry(format!("INIT_{i}"))
            .or_insert_with(|| "0000000000000000".to_owned());
    }
    Ok(())
}
