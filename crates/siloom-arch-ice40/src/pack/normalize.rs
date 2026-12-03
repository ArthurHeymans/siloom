//! Generic SV-frontend cell normalization to iCE40 `SB_*` primitives.

use super::params::parse_exact_bin_param;
use siloom_ir::{CellId, ConstBit, Netlist, PortDir, Signal};
use siloom_pack::PackError;

fn ice40_dff_kind(kind: &str) -> Option<&'static str> {
    use siloom_synth::generic::DffReset::{AsyncClear, AsyncPreset, None, SyncReset, SyncSet};
    let dff = siloom_synth::generic::GenericDff::parse(kind)?;
    Some(match (dff.negedge, dff.enable, dff.reset) {
        (false, false, None) => "SB_DFF",
        (true, false, None) => "SB_DFFN",
        (false, true, None) => "SB_DFFE",
        (true, true, None) => "SB_DFFNE",
        (false, false, AsyncClear) => "SB_DFFR",
        (true, false, AsyncClear) => "SB_DFFNR",
        (false, false, AsyncPreset) => "SB_DFFS",
        (true, false, AsyncPreset) => "SB_DFFNS",
        (false, false, SyncReset) => "SB_DFFSR",
        (true, false, SyncReset) => "SB_DFFNSR",
        (false, false, SyncSet) => "SB_DFFSS",
        (true, false, SyncSet) => "SB_DFFNSS",
        (_, true, _) => return Option::None,
    })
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
pub(super) fn normalize_generic_sv_cells(netlist: &Netlist) -> Result<Option<Netlist>, PackError> {
    let needs_norm = netlist.cells.iter().any(|c| {
        let k = netlist.interner.resolve(c.kind);
        generic_lut_arity(k).is_some() || ice40_dff_kind(k).is_some() || k == "ALU"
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
            let i0_sig = norm
                .port_signal(CellId(c_idx as u32), "I0")
                .unwrap_or(Signal::Const(ConstBit::Zero));
            let mut i1_sig = norm
                .port_signal(CellId(c_idx as u32), "I1")
                .unwrap_or(Signal::Const(ConstBit::Zero));
            let cin_sig = norm
                .port_signal(CellId(c_idx as u32), "CIN")
                .unwrap_or(Signal::Const(ConstBit::Zero));
            let sum_sig = norm.port_signal(CellId(c_idx as u32), "SUM");
            let cout_sig = norm.port_signal(CellId(c_idx as u32), "COUT");

            // For SUB (`a + ~b + cin`), invert `I1` so both SB_CARRY and SB_LUT4
            // share the exact same `(I0=a, I1=~b, CI=cin)` inputs and fuse into 1 LC.
            if is_sub {
                i1_sig = match i1_sig {
                    Signal::Const(ConstBit::Zero) => Signal::Const(ConstBit::One),
                    Signal::Const(ConstBit::One) => Signal::Const(ConstBit::Zero),
                    Signal::Net(b_net) => {
                        let inv_net = norm.add_net(format!("{hier}$inv_b"));
                        let inv_cid = norm.add_cell(format!("{hier}$inv"), "SB_LUT4");
                        norm.cells[inv_cid]
                            .params
                            .insert("LUT_INIT".into(), "0101010101010101".into());
                        norm.connect(inv_cid, "I0", PortDir::Input, b_net)?;
                        norm.connect(inv_cid, "O", PortDir::Output, inv_net)?;
                        Signal::Net(inv_net)
                    }
                    other => other,
                };
            }

            // Detach original ALU cell from all nets (convert to inert $scopeinfo).
            let alu_cid = norm.cells[c_idx].id;
            for p in std::mem::take(&mut norm.cells[c_idx].ports) {
                if let Signal::Net(nid) = p.signal {
                    let net = &mut norm.nets[nid];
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
                norm.connect_signal(carry_cid, "I0", PortDir::Input, i0_sig)?;
                norm.connect_signal(carry_cid, "I1", PortDir::Input, i1_sig)?;
                norm.connect_signal(carry_cid, "CI", PortDir::Input, cin_sig)?;
                norm.connect(carry_cid, "CO", PortDir::Output, co_net)?;
            }
            if let Some(Signal::Net(s_net)) = sum_sig {
                let lut_cid = norm.add_cell(format!("{hier}$sum"), "SB_LUT4");
                // I1 ^ I2 ^ I3 = 0xC33C = 1100_0011_0011_1100
                norm.cells[lut_cid]
                    .params
                    .insert("LUT_INIT".into(), "1100001100111100".into());
                norm.connect_signal(lut_cid, "I0", PortDir::Input, Signal::Const(ConstBit::Zero))?;
                norm.connect_signal(lut_cid, "I1", PortDir::Input, i0_sig)?;
                norm.connect_signal(lut_cid, "I2", PortDir::Input, i1_sig)?;
                norm.connect_signal(lut_cid, "I3", PortDir::Input, cin_sig)?;
                norm.connect(lut_cid, "O", PortDir::Output, s_net)?;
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
                        && let Some(drv) = &mut norm.nets[nid].driver
                        && drv.cell == cell_id
                    {
                        drv.port = sym_o;
                    }
                }
            }
        } else if let Some(sb_dff) = ice40_dff_kind(&old_kind) {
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
                        for u in &mut norm.nets[nid].users {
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
