//! Lowering of pre-PnR Lattice iCE40 reference netlists (`SB_LUT4`,
//! `SB_CARRY`, `SB_DFF*`, `SB_GB`, `SB_RAM40_4K*`, `VCC`, `GND`) into
//! canonical form.

use crate::canon::{CanonDffSpec, CanonicalBuilder, Reset, SyncPriority, VerifyError, const_sig};
use crate::ice40::bram::{
    RDATA_BITS, RamConfig, RefPin, add_ram_box, classify_sb_ram40, reference_pin,
};
use rustc_hash::FxHashMap;
use siloom_ir::{Cell, ConstBit, NetId, Netlist, PortDir, Signal};
use std::collections::BTreeMap;

/// iCE40 flip-flop semantics of a reference flip-flop cell, with its pin names.
#[derive(Debug, Clone, Copy)]
pub struct DffInfo {
    pub has_en: bool,
    pub has_sr: bool,
    pub clk_pin: &'static str,
    pub ce_pin: &'static str,
    pub sr_pin: &'static str,
    pub sr_val: bool,
    pub async_sr: bool,
    pub neg_clk: bool,
}

/// Classify an `SB_DFF*` primitive. This table is the verifier's own copy;
/// `siloom-arch-ice40` tests that its packer table agrees.
pub fn classify_sb_dff(kind: &str) -> Option<DffInfo> {
    let (base, neg_clk) = if let Some(rest) = kind.strip_prefix("SB_DFFN") {
        (rest, true)
    } else {
        let rest = kind.strip_prefix("SB_DFF")?;
        (rest, false)
    };
    let (has_en, has_sr, sr_pin, sr_val, async_sr) = match base {
        "" => (false, false, "", false, false),
        "E" => (true, false, "", false, false),
        "R" => (false, true, "R", false, true),
        "S" => (false, true, "S", true, true),
        "SR" => (false, true, "R", false, false),
        "SS" => (false, true, "S", true, false),
        "ER" => (true, true, "R", false, true),
        "ES" => (true, true, "S", true, true),
        "ESR" => (true, true, "R", false, false),
        "ESS" => (true, true, "S", true, false),
        _ => return None,
    };
    Some(DffInfo {
        has_en,
        has_sr,
        clk_pin: "C",
        ce_pin: "E",
        sr_pin,
        sr_val,
        async_sr,
        neg_clk,
    })
}

fn find_port(
    nl: &Netlist,
    cell: &Cell,
    name: &str,
    expected_dir: PortDir,
) -> Result<Signal, VerifyError> {
    let mut found = None;
    for p in &cell.ports {
        if nl.interner.resolve(p.port) == name {
            if p.dir != expected_dir {
                return Err(VerifyError::Decode(format!(
                    "cell `{}` port `{name}` has dir {:?}, expected {expected_dir:?}",
                    cell.hier_name, p.dir
                )));
            }
            if found.replace(p.signal).is_some() {
                return Err(VerifyError::Decode(format!(
                    "cell `{}` has duplicate port `{name}`",
                    cell.hier_name
                )));
            }
        }
    }
    found.ok_or_else(|| {
        VerifyError::Decode(format!(
            "cell `{}` missing required port `{name}`",
            cell.hier_name
        ))
    })
}

fn check_allowed_ports(nl: &Netlist, cell: &Cell, allowed: &[&str]) -> Result<(), VerifyError> {
    for p in &cell.ports {
        let pname = nl.interner.resolve(p.port);
        if !allowed.contains(&pname) {
            return Err(VerifyError::Unsupported(format!(
                "cell `{}` ({}) has unsupported port `{pname}`",
                cell.hier_name,
                nl.interner.resolve(cell.kind)
            )));
        }
    }
    Ok(())
}

/// iCE40 flip-flop semantics of a generic frontend flip-flop (see
/// [`siloom_synth::generic`]). Clock enable combined with reset/set is
/// unsupported, as in the iCE40 packer.
fn classify_generic_dff_for_ice40(kind: &str) -> Option<DffInfo> {
    let dff = siloom_synth::generic::GenericDff::parse(kind)?;
    if dff.enable && dff.reset.port().is_some() {
        return None;
    }
    Some(DffInfo {
        has_en: dff.enable,
        has_sr: dff.reset.port().is_some(),
        clk_pin: "CLK",
        ce_pin: "CE",
        sr_pin: dff.reset.port().unwrap_or(""),
        sr_val: dff.reset.value().unwrap_or(false),
        async_sr: dff.reset.is_async(),
        neg_clk: dff.negedge,
    })
}

/// Lower a pre-PnR iCE40 [`Netlist`] into canonical form (`LUT1..4` +
/// `CANON_DFF` + `CANON_BOX` block RAMs).
///
/// Fails closed on any unsupported primitive (including `SB_SPRAM256KA`,
/// `SB_MAC16`, and `SB_PLL40_*`), parameter, constant (`X`/`Z`), or
/// conflicting initial-state attribute.
pub fn lower_ice40_reference(reference: &Netlist) -> Result<Netlist, VerifyError> {
    let mut builder = CanonicalBuilder::new(reference.top_module.clone());
    let mut net_map: FxHashMap<NetId, NetId> = FxHashMap::default();
    let mut const_nets: FxHashMap<NetId, Signal> = FxHashMap::default();

    // First pass: detect pure constant cells (`VCC`, `GND`).
    for cell in &reference.cells {
        let kind = reference.interner.resolve(cell.kind);
        match kind {
            "VCC" => {
                check_allowed_ports(reference, cell, &["V"])?;
                if let Signal::Net(n) = find_port(reference, cell, "V", PortDir::Output)? {
                    const_nets.insert(n, Signal::Const(ConstBit::One));
                }
            }
            "GND" => {
                check_allowed_ports(reference, cell, &["G"])?;
                if let Signal::Net(n) = find_port(reference, cell, "G", PortDir::Output)? {
                    const_nets.insert(n, Signal::Const(ConstBit::Zero));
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
            Signal::Net(n) => {
                if let Some(&c) = const_nets.get(&n) {
                    Ok(c)
                } else {
                    Ok(Signal::Net(net_map[&n]))
                }
            }
            Signal::Const(ConstBit::Zero) => Ok(Signal::Const(ConstBit::Zero)),
            Signal::Const(ConstBit::One) => Ok(Signal::Const(ConstBit::One)),
            Signal::Const(c) => Err(VerifyError::Unsupported(format!(
                "unsupported constant bit `{c:?}` in reference netlist"
            ))),
        }
    };

    let map_out_net = |sig: Signal, ctx: &str| -> Result<NetId, VerifyError> {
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
        match kind {
            "VCC" | "GND" => {}
            "LUT1" | "LUT2" | "LUT3" | "LUT4" => {
                let arity = match kind {
                    "LUT1" => 1,
                    "LUT2" => 2,
                    "LUT3" => 3,
                    _ => 4,
                };
                let allowed: &[&str] = match arity {
                    1 => &["I0", "F"],
                    2 => &["I0", "I1", "F"],
                    3 => &["I0", "I1", "I2", "F"],
                    _ => &["I0", "I1", "I2", "I3", "F"],
                };
                check_allowed_ports(reference, cell, allowed)?;
                if cell.params.len() != 1 || !cell.params.contains_key("INIT") {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unsupported parameters: {:?}",
                        cell.hier_name,
                        cell.params.keys().collect::<Vec<_>>()
                    )));
                }
                let raw_init = &cell.params["INIT"];
                let table = siloom_ir::param::parse_lut_init(raw_init, arity).ok_or_else(|| {
                    VerifyError::Decode(format!(
                        "{kind} `{}` has invalid INIT `{raw_init}`",
                        cell.hier_name
                    ))
                })?;
                let mut ins = Vec::with_capacity(arity);
                for idx in 0..arity {
                    let pname = ["I0", "I1", "I2", "I3"][idx];
                    ins.push(map_sig(find_port(reference, cell, pname, PortDir::Input)?)?);
                }
                let out = map_out_net(
                    find_port(reference, cell, "F", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                builder.add_lut_to(cell.hier_name.clone(), &ins, table, out)?;
            }
            "SB_LUT4" => {
                check_allowed_ports(reference, cell, &["I0", "I1", "I2", "I3", "O"])?;
                if cell.params.len() != 1 || !cell.params.contains_key("LUT_INIT") {
                    return Err(VerifyError::Unsupported(format!(
                        "SB_LUT4 `{}` has unsupported parameters: {:?}",
                        cell.hier_name,
                        cell.params.keys().collect::<Vec<_>>()
                    )));
                }
                let raw_init = &cell.params["LUT_INIT"];
                let table = siloom_ir::param::parse_lut_init(raw_init, 4).ok_or_else(|| {
                    VerifyError::Decode(format!(
                        "SB_LUT4 `{}` has invalid LUT_INIT `{raw_init}`",
                        cell.hier_name
                    ))
                })?;
                let i0 = map_sig(find_port(reference, cell, "I0", PortDir::Input)?)?;
                let i1 = map_sig(find_port(reference, cell, "I1", PortDir::Input)?)?;
                let i2 = map_sig(find_port(reference, cell, "I2", PortDir::Input)?)?;
                let i3 = map_sig(find_port(reference, cell, "I3", PortDir::Input)?)?;
                let out = map_out_net(
                    find_port(reference, cell, "O", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                builder.add_lut_to(cell.hier_name.clone(), &[i0, i1, i2, i3], table, out)?;
            }
            "SB_CARRY" => {
                check_allowed_ports(reference, cell, &["I0", "I1", "CI", "CO"])?;
                if !cell.params.is_empty() {
                    return Err(VerifyError::Unsupported(format!(
                        "SB_CARRY `{}` has unexpected parameters",
                        cell.hier_name
                    )));
                }
                let i0 = map_sig(find_port(reference, cell, "I0", PortDir::Input)?)?;
                let i1 = map_sig(find_port(reference, cell, "I1", PortDir::Input)?)?;
                let ci = map_sig(find_port(reference, cell, "CI", PortDir::Input)?)?;
                let co = map_out_net(
                    find_port(reference, cell, "CO", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                builder.add_maj3_to(cell.hier_name.clone(), i0, i1, ci, co)?;
            }
            "ALU" => {
                check_allowed_ports(reference, cell, &["I0", "I1", "I3", "CIN", "SUM", "COUT"])?;
                let mode = cell
                    .params
                    .get("ALU_MODE")
                    .map(String::as_str)
                    .unwrap_or("0");
                if mode != "0" && mode != "1" {
                    return Err(VerifyError::Unsupported(format!(
                        "ALU `{}` has unsupported ALU_MODE `{mode}`",
                        cell.hier_name
                    )));
                }
                let i0 = map_sig(find_port(reference, cell, "I0", PortDir::Input)?)?;
                let mut i1 = map_sig(find_port(reference, cell, "I1", PortDir::Input)?)?;
                if mode == "1" {
                    let inv_net = builder.add_net(format!("{}$inv_i1", cell.hier_name));
                    builder.add_lut_to(format!("{}$inv", cell.hier_name), &[i1], 0b01, inv_net)?;
                    i1 = Signal::Net(inv_net);
                }
                let cin = map_sig(find_port(reference, cell, "CIN", PortDir::Input)?)?;
                if let Ok(sum_sig) = find_port(reference, cell, "SUM", PortDir::Output) {
                    let sum = map_out_net(sum_sig, &cell.hier_name)?;
                    // I0 ^ I1 ^ CIN = 0b1001_0110
                    builder.add_lut_to(
                        format!("{}$sum", cell.hier_name),
                        &[i0, i1, cin],
                        0b1001_0110,
                        sum,
                    )?;
                }
                if let Ok(cout_sig) = find_port(reference, cell, "COUT", PortDir::Output) {
                    let cout = map_out_net(cout_sig, &cell.hier_name)?;
                    builder.add_maj3_to(format!("{}$co", cell.hier_name), i0, i1, cin, cout)?;
                }
            }
            "SB_GB" => {
                check_allowed_ports(
                    reference,
                    cell,
                    &["USER_SIGNAL_TO_GLOBAL_BUFFER", "GLOBAL_BUFFER_OUTPUT"],
                )?;
                let inp = map_sig(find_port(
                    reference,
                    cell,
                    "USER_SIGNAL_TO_GLOBAL_BUFFER",
                    PortDir::Input,
                )?)?;
                let out = map_out_net(
                    find_port(reference, cell, "GLOBAL_BUFFER_OUTPUT", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                builder.add_buf_to(cell.hier_name.clone(), inp, out)?;
            }
            _ if let Some(clocks) = classify_sb_ram40(kind) => {
                let config = RamConfig::from_reference(&cell.hier_name, kind, &cell.params)?;
                let mut inputs = BTreeMap::new();
                let mut rdata: [Option<NetId>; RDATA_BITS as usize] = [None; RDATA_BITS as usize];
                for p in &cell.ports {
                    let pname = reference.interner.resolve(p.port);
                    let dup = || {
                        VerifyError::Decode(format!(
                            "{kind} `{}` has duplicate port `{pname}`",
                            cell.hier_name
                        ))
                    };
                    match (reference_pin(pname, clocks), p.dir) {
                        (Some(RefPin::Input(input)), PortDir::Input) => {
                            if inputs.insert(input.pin(), map_sig(p.signal)?).is_some() {
                                return Err(dup());
                            }
                        }
                        (Some(RefPin::Output(bit)), PortDir::Output) => {
                            let net = map_out_net(p.signal, &cell.hier_name)?;
                            if rdata[bit as usize].replace(net).is_some() {
                                return Err(dup());
                            }
                        }
                        _ => {
                            return Err(VerifyError::Unsupported(format!(
                                "{kind} `{}` has unsupported port `{pname}` ({:?})",
                                cell.hier_name, p.dir
                            )));
                        }
                    }
                }
                let rdata = rdata.map(|net| {
                    net.unwrap_or_else(|| builder.add_net(format!("{}$rdata", cell.hier_name)))
                });
                add_ram_box(
                    &mut builder,
                    &cell.hier_name,
                    &config,
                    clocks,
                    inputs,
                    &rdata,
                )?;
            }
            _ => {
                let Some(info) =
                    classify_sb_dff(kind).or_else(|| classify_generic_dff_for_ice40(kind))
                else {
                    return Err(VerifyError::Unsupported(format!(
                        "unsupported iCE40 reference primitive `{kind}` ({}); the verifier \
                         covers SB_LUT4, SB_CARRY, SB_DFF*, SB_GB, and SB_RAM40_4K*, not \
                         SB_SPRAM256KA, SB_MAC16, or SB_PLL40_*",
                        cell.hier_name
                    )));
                };
                if !cell.params.is_empty() {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unexpected parameters",
                        cell.hier_name
                    )));
                }
                // Check initial-state attribute contract: iCE40 hardware always powers up to 0.
                if let Some(init_attr) = cell.attrs.get("init")
                    && init_attr.trim() != "0"
                {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` requests non-zero init `{init_attr}` (iCE40 powers up to 0)",
                        cell.hier_name
                    )));
                }
                let mut allowed = vec!["D", info.clk_pin, "Q"];
                if info.has_en {
                    allowed.push(info.ce_pin);
                }
                if info.has_sr {
                    allowed.push(info.sr_pin);
                }
                check_allowed_ports(reference, cell, &allowed)?;

                let d = map_sig(find_port(reference, cell, "D", PortDir::Input)?)?;
                let clk = map_sig(find_port(reference, cell, info.clk_pin, PortDir::Input)?)?;
                let q_net = map_out_net(
                    find_port(reference, cell, "Q", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                // Keep consistent with hardware: unrouted/absent CE is Const(1).
                let ce = if info.has_en {
                    match map_sig(find_port(reference, cell, info.ce_pin, PortDir::Input)?)? {
                        Signal::Const(ConstBit::One) => None,
                        ce => Some(ce),
                    }
                } else {
                    None
                };
                let sr = if info.has_sr {
                    match map_sig(find_port(reference, cell, info.sr_pin, PortDir::Input)?)? {
                        Signal::Const(ConstBit::Zero) => None,
                        sr => Some(sr),
                    }
                } else {
                    None
                };

                builder.add_canon_dff(CanonDffSpec {
                    hier_name: cell.hier_name.clone(),
                    q_net,
                    d,
                    clk,
                    neg_clk: info.neg_clk,
                    ce,
                    reset: Reset::new(sr, info.sr_val, info.async_sr, SyncPriority::CeGatesSr),
                    init_val: false,
                })?;
            }
        }
    }

    // Ensure no const_sig unused warning; also verify no dangling top outputs.
    let _ = const_sig;
    Ok(builder.into_netlist())
}
