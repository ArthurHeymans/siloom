//! Gowin primitive semantics and pre-PnR reference netlist lowering
//! (`LUT1..4`, `DFF*`, `ALU`, `MUX2_LUT5..8`, `IBUF`, `OBUF`, `VCC`, `GND`, `GSR`,
//! and `SDPB`/`SDPX9B` block RAM as an opaque `CANON_BOX`).

use super::bsram::{PinConn, is_sdp_kind, sdp_box_params, sdp_box_pins};
use crate::canon::{
    CanonDffSpec, CanonicalBuilder, Reset, SyncPriority, VerifyError, const_sig, lut_depends_on,
};
use rustc_hash::FxHashMap;
use siloom_ir::param::{parse_exact_lut_init, parse_lut_init};
use siloom_ir::{Cell, ConstBit, NetId, Netlist, PortDir, Signal};
use std::collections::BTreeMap;

/// Exact metadata for a Gowin flip-flop primitive (`DFF[N][E|R|RE|S|SE|C|CE|P|PE]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GowinDffInfo {
    pub neg_clk: bool,
    pub has_ce: bool,
    pub sr_pin: Option<&'static str>,
    pub sr_val: bool,
    pub async_sr: bool,
    pub default_init: bool,
}

/// Strictly whitelist all 20 Gowin DFF primitive kinds.
pub fn classify_gowin_dff(kind: &str) -> Option<GowinDffInfo> {
    let (neg_clk, suffix) = if let Some(rest) = kind.strip_prefix("DFFN") {
        (true, rest)
    } else {
        let rest = kind.strip_prefix("DFF")?;
        (false, rest)
    };
    let (has_ce, sr_pin, sr_val, async_sr, default_init) = match suffix {
        "" => (false, None, false, false, false),
        "E" => (true, None, false, false, false),
        "R" => (false, Some("RESET"), false, false, false),
        "RE" => (true, Some("RESET"), false, false, false),
        "S" => (false, Some("SET"), true, false, true),
        "SE" => (true, Some("SET"), true, false, true),
        "C" => (false, Some("CLEAR"), false, true, false),
        "CE" => (true, Some("CLEAR"), false, true, false),
        "P" => (false, Some("PRESET"), true, true, true),
        "PE" => (true, Some("PRESET"), true, true, true),
        _ => return None,
    };
    Some(GowinDffInfo {
        neg_clk,
        has_ce,
        sr_pin,
        sr_val,
        async_sr,
        default_init,
    })
}

/// Arity of a Gowin `LUT1..4` primitive.
pub fn gowin_lut_arity(kind: &str) -> Option<usize> {
    match kind {
        "LUT1" => Some(1),
        "LUT2" => Some(2),
        "LUT3" => Some(3),
        "LUT4" => Some(4),
        _ => None,
    }
}

/// Whether `kind` is one of `MUX2_LUT5..8`.
pub fn is_gowin_mux2(kind: &str) -> bool {
    matches!(kind, "MUX2_LUT5" | "MUX2_LUT6" | "MUX2_LUT7" | "MUX2_LUT8")
}

/// Validate Gowin DFF parameters and attributes (`INIT`, `LATCH`).
///
/// Fails closed if `LATCH` is enabled (in either parameters or attributes) or
/// if `INIT` contradicts the variant's hardware default (since `gowin_pack`
/// derives set/reset/init fuses from the variant).
pub fn validate_gowin_dff_config(
    params: &BTreeMap<String, String>,
    attrs: &BTreeMap<String, String>,
    default_init: bool,
    cell_name: &str,
) -> Result<bool, VerifyError> {
    for (key, val) in params {
        match key.as_str() {
            "INIT" => {
                let parsed = match val.trim() {
                    "0" | "1'b0" | "1'B0" => false,
                    "1" | "1'b1" | "1'B1" => true,
                    other => {
                        return Err(VerifyError::Decode(format!(
                            "DFF `{cell_name}` has invalid INIT parameter `{other}`"
                        )));
                    }
                };
                if parsed != default_init {
                    return Err(VerifyError::Unsupported(format!(
                        "DFF `{cell_name}` INIT={parsed} disagrees with variant default {default_init}"
                    )));
                }
            }
            "LATCH" => {
                if !matches!(
                    val.trim(),
                    "0" | "1'b0" | "00000000000000000000000000000000"
                ) {
                    return Err(VerifyError::Unsupported(format!(
                        "DFF `{cell_name}` latch mode (`LATCH={val}`) is not supported"
                    )));
                }
            }
            other => {
                return Err(VerifyError::Unsupported(format!(
                    "DFF `{cell_name}` has unsupported parameter `{other}`"
                )));
            }
        }
    }
    if let Some(latch_attr) = attrs.get("LATCH")
        && !matches!(
            latch_attr.trim(),
            "0" | "1'b0" | "00000000000000000000000000000000"
        )
    {
        return Err(VerifyError::Unsupported(format!(
            "DFF `{cell_name}` latch attribute (`LATCH={latch_attr}`) is not supported"
        )));
    }
    Ok(default_init)
}

/// Lower a Gowin `ALU` cell into canonical `LUT1..4` gates.
#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
pub fn lower_gowin_alu(
    builder: &mut CanonicalBuilder,
    cell_name: &str,
    params: &BTreeMap<String, String>,
    attrs: &BTreeMap<String, String>,
    i0: Option<Signal>,
    i1: Option<Signal>,
    i3: Option<Signal>,
    cin: Option<Signal>,
    sum_out: Option<NetId>,
    cout_out: Option<NetId>,
) -> Result<(), VerifyError> {
    for k in params.keys() {
        if !matches!(k.as_str(), "ALU_MODE" | "RAW_ALU_LUT" | "CIN_NETTYPE") {
            return Err(VerifyError::Unsupported(format!(
                "ALU `{cell_name}` has unsupported parameter `{k}`"
            )));
        }
    }
    let mode = params
        .get("ALU_MODE")
        .map(String::as_str)
        .unwrap_or("0")
        .trim();

    let parse_mode_num =
        |s: &str| siloom_ir::param::parse_int(s).and_then(|v| u32::try_from(v).ok());

    // `gowin_pack` gives `RAW_ALU_LUT` in attributes precedence over parameters.
    let raw_lut_opt = attrs
        .get("RAW_ALU_LUT")
        .or_else(|| params.get("RAW_ALU_LUT"));
    let cin_nettype = params.get("CIN_NETTYPE").map(String::as_str);

    if let Some(raw_lut) = raw_lut_opt {
        let valid_bin = (raw_lut.len() == 16 || raw_lut.len() == 32)
            && raw_lut.bytes().all(|b| matches!(b, b'0' | b'1'));
        let val = if valid_bin {
            u32::from_str_radix(raw_lut, 2).ok()
        } else {
            None
        };
        if mode == "C2L"
            && val == Some(0x000a)
            && sum_out.is_none()
            && matches!(cin_nettype, None | Some("LOGIC"))
        {
            if let Some(co) = cout_out {
                let sig = i0.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` C2L(0x000a) missing I0"))
                })?;
                builder.add_buf_to(format!("{cell_name}_cout"), sig, co)?;
            }
            return Ok(());
        }
        // ADDSUB with constant select and one constant operand. Decode
        // only the reduced tables with exactly the remaining data pin.
        if parse_mode_num(mode) == Some(2)
            && cin_nettype.is_none()
            && i3.is_none()
            && let Some(c) = cin
            && let Some((a, b)) = match (val, i0, i1) {
                (Some(0xc0c0), None, Some(b)) => Some((const_sig(false), b)),
                (Some(0x303f), None, Some(b)) => Some((const_sig(true), b)),
                (Some(0x3030), None, Some(b)) => {
                    Some((const_sig(false), builder.add_inv("alu_b", b)?))
                }
                (Some(0xc0cf), None, Some(b)) => {
                    Some((const_sig(true), builder.add_inv("alu_b", b)?))
                }
                (Some(0xa0aa), Some(a), None) => Some((a, const_sig(false))),
                (Some(0x505a), Some(a), None) => Some((a, const_sig(true))),
                _ => None,
            }
        {
            if let Some(sum) = sum_out {
                builder.add_xor3_to(format!("{cell_name}_sum"), a, b, c, sum)?;
            }
            if let Some(co) = cout_out {
                builder.add_maj3_to(format!("{cell_name}_cout"), a, b, c, co)?;
            }
            return Ok(());
        }
        return Err(VerifyError::Unsupported(format!(
            "ALU `{cell_name}` has unsupported RAW_ALU_LUT `{raw_lut}` in mode `{mode}`"
        )));
    }

    if let Some(cnt) = cin_nettype {
        return Err(VerifyError::Unsupported(format!(
            "ALU `{cell_name}` has unsupported CIN_NETTYPE `{cnt}` without modeled RAW_ALU_LUT"
        )));
    }

    match mode {
        "C2L" => {
            if let Some(co) = cout_out {
                builder.add_buf_to(format!("{cell_name}_cout"), const_sig(false), co)?;
            }
            if let Some(sum) = sum_out {
                let c = cin.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` C2L exit missing CIN"))
                })?;
                builder.add_buf_to(format!("{cell_name}_sum"), c, sum)?;
            }
            Ok(())
        }
        "ONE2C" => {
            if sum_out.is_some() {
                return Err(VerifyError::Unsupported(format!(
                    "ALU `{cell_name}` ONE2C with active SUM is not supported"
                )));
            }
            if let Some(co) = cout_out {
                builder.add_buf_to(format!("{cell_name}_cout"), const_sig(true), co)?;
            }
            Ok(())
        }
        _ => match parse_mode_num(mode) {
            Some(0) => {
                // ADD: SUM = I0 ^ I1 ^ CIN, COUT = maj(I0, I1, CIN)
                let a = i0.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` ADD missing required I0"))
                })?;
                let b = i1.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` ADD missing required I1"))
                })?;
                let c = cin.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` ADD missing required CIN"))
                })?;
                if let Some(sum) = sum_out {
                    builder.add_xor3_to(format!("{cell_name}_sum"), a, b, c, sum)?;
                }
                if let Some(co) = cout_out {
                    builder.add_maj3_to(format!("{cell_name}_cout"), a, b, c, co)?;
                }
                Ok(())
            }
            Some(1) => {
                // SUB: SUM = I0 ^ !I1 ^ CIN, COUT = maj(I0, !I1, CIN)
                let a = i0.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` SUB missing required I0"))
                })?;
                let b_raw = i1.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` SUB missing required I1"))
                })?;
                let c = cin.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` SUB missing required CIN"))
                })?;
                let nb = builder.add_inv("alu_sub_nb", b_raw)?;
                if let Some(sum) = sum_out {
                    builder.add_xor3_to(format!("{cell_name}_sum"), a, nb, c, sum)?;
                }
                if let Some(co) = cout_out {
                    builder.add_maj3_to(format!("{cell_name}_cout"), a, nb, c, co)?;
                }
                Ok(())
            }
            Some(2) => {
                // ADDSUB: I3=1 => ADD, I3=0 => SUB
                let a = i0.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` ADDSUB missing required I0"))
                })?;
                let b = i1.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` ADDSUB missing required I1"))
                })?;
                let c = cin.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` ADDSUB missing required CIN"))
                })?;
                let sel = i3.ok_or_else(|| {
                    VerifyError::Decode(format!("ALU `{cell_name}` mode 2 (ADDSUB) missing I3"))
                })?;
                let nb = builder.add_inv("alu_addsub_nb", b)?;
                let b_eff = builder.add_mux2("alu_addsub_b", sel, nb, b)?;
                if let Some(sum) = sum_out {
                    builder.add_xor3_to(format!("{cell_name}_sum"), a, b_eff, c, sum)?;
                }
                if let Some(co) = cout_out {
                    builder.add_maj3_to(format!("{cell_name}_cout"), a, b_eff, c, co)?;
                }
                Ok(())
            }
            _ => Err(VerifyError::Unsupported(format!(
                "ALU `{cell_name}` has unsupported ALU_MODE `{mode}`"
            ))),
        },
    }
}

/// Emit a canonical LUT1..4 cell, safely completing omitted inputs (e.g.
/// fast-pin-promoted LUT4s) ONLY when the truth table is provably independent
/// of the omitted input.
pub fn emit_gowin_lut(
    builder: &mut CanonicalBuilder,
    cell_name: &str,
    arity: usize,
    raw_init: &str,
    strict_binary_init: bool,
    inputs_opt: [Option<Signal>; 4],
    out_net: NetId,
) -> Result<(), VerifyError> {
    if !(1..=inputs_opt.len()).contains(&arity) {
        return Err(VerifyError::Decode(format!(
            "LUT `{cell_name}` has unsupported arity {arity}"
        )));
    }
    let table = if strict_binary_init {
        parse_exact_lut_init(raw_init, arity)
    } else {
        parse_lut_init(raw_init, arity)
    }
    .ok_or_else(|| {
        VerifyError::Decode(format!(
            "LUT{arity} `{cell_name}` has invalid INIT `{raw_init}`"
        ))
    })?;

    let mut inputs = Vec::with_capacity(arity);
    for (idx, opt) in inputs_opt.iter().take(arity).enumerate() {
        match *opt {
            Some(sig) => inputs.push(sig),
            None => {
                if lut_depends_on(table, arity, idx) {
                    return Err(VerifyError::Decode(format!(
                        "LUT{arity} `{cell_name}` omits input I{idx} but INIT depends on it"
                    )));
                }
                inputs.push(const_sig(false));
            }
        }
    }
    builder.add_lut_to(cell_name, &inputs, table, out_net)
}

fn find_ref_port(nl: &Netlist, cell: &Cell, name: &str, dir: PortDir) -> Option<Signal> {
    cell.ports
        .iter()
        .find(|p| p.dir == dir && nl.interner.resolve(p.port) == name)
        .map(|p| p.signal)
}

/// Lower a pre-PnR Gowin [`Netlist`] into canonical form (`LUT1..4` + `CANON_DFF`).
pub fn lower_gowin_reference(reference: &Netlist) -> Result<Netlist, VerifyError> {
    let mut builder = CanonicalBuilder::new(reference.top_module.clone());
    let mut net_map: FxHashMap<NetId, NetId> = FxHashMap::default();
    let mut const_nets: FxHashMap<NetId, Signal> = FxHashMap::default();

    for cell in &reference.cells {
        let kind = reference.interner.resolve(cell.kind);
        match kind {
            "VCC" => {
                if let Some(Signal::Net(n)) = find_ref_port(reference, cell, "V", PortDir::Output)
                    && let Some(prev) = const_nets.insert(n, Signal::Const(ConstBit::One))
                    && prev != Signal::Const(ConstBit::One)
                {
                    return Err(VerifyError::Decode(format!(
                        "conflicting constant drivers on net {n:?}"
                    )));
                }
            }
            "GND" => {
                if let Some(Signal::Net(n)) = find_ref_port(reference, cell, "G", PortDir::Output)
                    && let Some(prev) = const_nets.insert(n, Signal::Const(ConstBit::Zero))
                    && prev != Signal::Const(ConstBit::Zero)
                {
                    return Err(VerifyError::Decode(format!(
                        "conflicting constant drivers on net {n:?}"
                    )));
                }
            }
            _ => {}
        }
    }

    for net in &reference.nets {
        if !const_nets.contains_key(&net.id) {
            let new_id = builder.add_net(net.hier_name.clone());
            net_map.insert(net.id, new_id);
        }
    }

    let map_sig = |sig: Signal| -> Result<Signal, VerifyError> {
        match sig {
            Signal::Net(n) => Ok(const_nets
                .get(&n)
                .copied()
                .unwrap_or_else(|| Signal::Net(net_map[&n]))),
            Signal::Const(ConstBit::Zero) => Ok(Signal::Const(ConstBit::Zero)),
            Signal::Const(ConstBit::One) => Ok(Signal::Const(ConstBit::One)),
            Signal::Const(c) => Err(VerifyError::Unsupported(format!(
                "unsupported constant `{c:?}` in Gowin reference netlist"
            ))),
        }
    };

    let map_out = |sig: Signal, ctx: &str| -> Result<NetId, VerifyError> {
        match sig {
            Signal::Net(n) => net_map
                .get(&n)
                .copied()
                .ok_or_else(|| VerifyError::Decode(format!("{ctx}: output drives constant net"))),
            Signal::Const(_) => Err(VerifyError::Decode(format!(
                "{ctx}: output connected to constant literal"
            ))),
        }
    };

    for tp in &reference.top_ports {
        if tp.dir == PortDir::Inout {
            return Err(VerifyError::Unsupported(format!(
                "inout top port `{}` is not supported",
                tp.name
            )));
        }
        let mut bits = Vec::with_capacity(tp.bits.len());
        for &b in &tp.bits {
            bits.push(map_sig(b)?);
        }
        builder.add_top_port(tp.name.clone(), tp.dir, bits);
    }

    for cell in &reference.cells {
        let kind = reference.interner.resolve(cell.kind);
        if matches!(kind, "VCC" | "GND") {
            continue;
        }
        if kind == "GSR" {
            let gsri = find_ref_port(reference, cell, "GSRI", PortDir::Input).ok_or_else(|| {
                VerifyError::Decode(format!(
                    "GSR `{}` missing required GSRI input",
                    cell.hier_name
                ))
            })?;
            if map_sig(gsri)? != Signal::Const(ConstBit::One) {
                return Err(VerifyError::Unsupported(format!(
                    "active GSR `{}` is not supported",
                    cell.hier_name
                )));
            }
            continue;
        }
        if let Some(arity) = gowin_lut_arity(kind) {
            if cell.params.len() != 1 || !cell.params.contains_key("INIT") {
                return Err(VerifyError::Unsupported(format!(
                    "{kind} `{}` has unsupported parameters",
                    cell.hier_name
                )));
            }
            let out_sig =
                find_ref_port(reference, cell, "F", PortDir::Output).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing F output", cell.hier_name))
                })?;
            let out_net = map_out(out_sig, &cell.hier_name)?;
            const PINS: [&str; 4] = ["I0", "I1", "I2", "I3"];
            let mut inputs = [None; 4];
            for (i, &pin) in PINS.iter().take(arity).enumerate() {
                if let Some(sig) = find_ref_port(reference, cell, pin, PortDir::Input) {
                    inputs[i] = Some(map_sig(sig)?);
                }
            }
            emit_gowin_lut(
                &mut builder,
                &cell.hier_name,
                arity,
                &cell.params["INIT"],
                false,
                inputs,
                out_net,
            )?;
            continue;
        }
        if matches!(kind, "IBUF" | "OBUF" | "BUFG") {
            let inp = find_ref_port(reference, cell, "I", PortDir::Input).ok_or_else(|| {
                VerifyError::Decode(format!("{kind} `{}` missing I input", cell.hier_name))
            })?;
            let out = find_ref_port(reference, cell, "O", PortDir::Output).ok_or_else(|| {
                VerifyError::Decode(format!("{kind} `{}` missing O output", cell.hier_name))
            })?;
            builder.add_buf_to(
                cell.hier_name.clone(),
                map_sig(inp)?,
                map_out(out, &cell.hier_name)?,
            )?;
            continue;
        }
        if is_gowin_mux2(kind) {
            let i0 = map_sig(
                find_ref_port(reference, cell, "I0", PortDir::Input).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing I0", cell.hier_name))
                })?,
            )?;
            let i1 = map_sig(
                find_ref_port(reference, cell, "I1", PortDir::Input).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing I1", cell.hier_name))
                })?,
            )?;
            let s0 = map_sig(
                find_ref_port(reference, cell, "S0", PortDir::Input).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing S0", cell.hier_name))
                })?,
            )?;
            let out = map_out(
                find_ref_port(reference, cell, "O", PortDir::Output).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing O", cell.hier_name))
                })?,
                &cell.hier_name,
            )?;
            builder.add_lut_to(cell.hier_name.clone(), &[s0, i0, i1], 0x00E4, out)?;
            continue;
        }
        if kind == "ALU" {
            let i0 = find_ref_port(reference, cell, "I0", PortDir::Input)
                .map(map_sig)
                .transpose()?;
            let i1 = find_ref_port(reference, cell, "I1", PortDir::Input)
                .map(map_sig)
                .transpose()?;
            let i3 = find_ref_port(reference, cell, "I3", PortDir::Input)
                .map(map_sig)
                .transpose()?;
            let cin = find_ref_port(reference, cell, "CIN", PortDir::Input)
                .map(map_sig)
                .transpose()?;
            let sum_out = find_ref_port(reference, cell, "SUM", PortDir::Output)
                .map(|s| map_out(s, &cell.hier_name))
                .transpose()?;
            let cout_out = find_ref_port(reference, cell, "COUT", PortDir::Output)
                .map(|s| map_out(s, &cell.hier_name))
                .transpose()?;
            lower_gowin_alu(
                &mut builder,
                &cell.hier_name,
                &cell.params,
                &cell.attrs,
                i0,
                i1,
                i3,
                cin,
                sum_out,
                cout_out,
            )?;
            continue;
        }
        if let Some(info) = classify_gowin_dff(kind) {
            let init_val = validate_gowin_dff_config(
                &cell.params,
                &cell.attrs,
                info.default_init,
                &cell.hier_name,
            )?;
            let d = map_sig(
                find_ref_port(reference, cell, "D", PortDir::Input).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing D", cell.hier_name))
                })?,
            )?;
            let clk = map_sig(
                find_ref_port(reference, cell, "CLK", PortDir::Input).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing CLK", cell.hier_name))
                })?,
            )?;
            let q_net = map_out(
                find_ref_port(reference, cell, "Q", PortDir::Output).ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing Q", cell.hier_name))
                })?,
                &cell.hier_name,
            )?;
            let ce = if info.has_ce {
                Some(map_sig(
                    find_ref_port(reference, cell, "CE", PortDir::Input).ok_or_else(|| {
                        VerifyError::Decode(format!("{kind} `{}` missing CE", cell.hier_name))
                    })?,
                )?)
            } else {
                None
            };
            let sr = if let Some(sr_pin) = info.sr_pin {
                Some(map_sig(
                    find_ref_port(reference, cell, sr_pin, PortDir::Input).ok_or_else(|| {
                        VerifyError::Decode(format!("{kind} `{}` missing {sr_pin}", cell.hier_name))
                    })?,
                )?)
            } else {
                None
            };
            let ce = match ce {
                Some(Signal::Const(ConstBit::One)) => None,
                other => other,
            };
            let sr = match sr {
                Some(Signal::Const(ConstBit::Zero)) => None,
                other => other,
            };
            builder.add_canon_dff(CanonDffSpec {
                hier_name: cell.hier_name.clone(),
                q_net,
                d,
                clk,
                neg_clk: info.neg_clk,
                ce,
                reset: Reset::new(sr, info.sr_val, info.async_sr, SyncPriority::SrOverridesCe),
                init_val,
            })?;
            continue;
        }
        let ram16 = matches!(kind, "RAM16SDP4" | siloom_synth::generic::GENERIC_DIST_RAM);
        if ram16 || is_sdp_kind(kind) || kind == siloom_synth::generic::GENERIC_SDP_RAM {
            let (is_x9, eff_kind, norm_params) = if kind == siloom_synth::generic::GENERIC_SDP_RAM {
                let mut p = cell.params.clone();
                let is_x9 = p.remove("IS_X9").is_some_and(|v| v == "1");
                let bw = p.remove("BIT_WIDTH").unwrap_or_else(|| "1".into());
                p.insert("BIT_WIDTH_0".into(), bw.clone());
                p.insert("BIT_WIDTH_1".into(), bw);
                p.entry("READ_MODE".into()).or_insert_with(|| "0".into());
                p.entry("BLK_SEL_0".into()).or_insert_with(|| "000".into());
                p.entry("BLK_SEL_1".into()).or_insert_with(|| "000".into());
                p.entry("RESET_MODE".into())
                    .or_insert_with(|| "SYNC".into());
                (is_x9, if is_x9 { "SDPX9B" } else { "SDPB" }, p)
            } else {
                (kind == "SDPX9B", kind, cell.params.clone())
            };
            let params = if ram16 {
                super::bsram::ram16_params(&cell.hier_name, &norm_params, None)?
            } else {
                sdp_box_params(&cell.hier_name, eff_kind, is_x9, false, &norm_params)?
            };
            let mut pins = Vec::with_capacity(cell.ports.len());
            for p in &cell.ports {
                let conn = match p.dir {
                    PortDir::Output => PinConn::Out(map_out(p.signal, &cell.hier_name)?),
                    PortDir::Input => PinConn::In(map_sig(p.signal)?),
                    PortDir::Inout => {
                        return Err(VerifyError::Unsupported(format!(
                            "{kind} `{}` has inout pin `{}`",
                            cell.hier_name,
                            reference.interner.resolve(p.port)
                        )));
                    }
                };
                pins.push((reference.interner.resolve(p.port).to_owned(), conn));
            }
            let (inputs, outputs) = if ram16 {
                super::bsram::ram16_pins(&cell.hier_name, false, pins)?
            } else {
                let width = params["BIT_WIDTH_1"]
                    .parse()
                    .map_err(|_| VerifyError::Decode("non-numeric BIT_WIDTH_1".into()))?;
                sdp_box_pins(&cell.hier_name, width, false, pins)?
            };
            builder.add_box(cell.hier_name.clone(), params, &inputs, &outputs)?;
            continue;
        }
        return Err(VerifyError::Unsupported(format!(
            "unsupported Gowin reference primitive `{kind}` ({})",
            cell.hier_name
        )));
    }

    Ok(builder.into_netlist())
}
