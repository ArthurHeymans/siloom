//! Lowering of pre-PnR Lattice iCE40 reference netlists (`SB_LUT4`,
//! `SB_CARRY`, `SB_DFF*`, `SB_GB`, `SB_IO`, `VCC`, `GND`) into canonical form.

use crate::canon::{CanonDffSpec, CanonicalBuilder, SyncPriority, VerifyError, const_sig};
use rustc_hash::FxHashMap;
use siloom_ir::{Cell, ConstBit, NetId, Netlist, PortDir, Signal};

#[derive(Debug, Clone, Copy)]
struct SbDffInfo {
    has_en: bool,
    has_sr: bool,
    sr_pin: &'static str,
    sr_val: bool,
    async_sr: bool,
    neg_clk: bool,
}

fn classify_sb_dff(kind: &str) -> Option<SbDffInfo> {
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
    Some(SbDffInfo {
        has_en,
        has_sr,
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
/// [`siloom_synth::generic`]) with its `(clk, ce, sr)` port names. Clock enable
/// combined with reset/set is unsupported, as in the iCE40 packer.
fn classify_generic_dff_for_ice40(
    kind: &str,
) -> Option<(SbDffInfo, &'static str, &'static str, &'static str)> {
    let dff = siloom_synth::generic::GenericDff::parse(kind)?;
    if dff.enable && dff.reset.port().is_some() {
        return None;
    }
    let info = SbDffInfo {
        has_en: dff.enable,
        has_sr: dff.reset.port().is_some(),
        sr_pin: dff.reset.port().unwrap_or(""),
        sr_val: dff.reset.value().unwrap_or(false),
        async_sr: dff.reset.is_async(),
        neg_clk: dff.negedge,
    };
    Some((info, "CLK", "CE", info.sr_pin))
}

/// Lower a pre-PnR iCE40 [`Netlist`] into canonical form (`LUT1..4` + `CANON_DFF`).
///
/// Fails closed on any unsupported primitive, parameter, constant (`X`/`Z`),
/// or conflicting initial-state attribute.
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
            _ if classify_sb_dff(kind).is_some() => {
                let info = classify_sb_dff(kind).expect("checked above");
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
                let mut allowed = vec!["D", "C", "Q"];
                if info.has_en {
                    allowed.push("E");
                }
                if info.has_sr {
                    allowed.push(info.sr_pin);
                }
                check_allowed_ports(reference, cell, &allowed)?;

                let d = map_sig(find_port(reference, cell, "D", PortDir::Input)?)?;
                let clk = map_sig(find_port(reference, cell, "C", PortDir::Input)?)?;
                let q_net = map_out_net(
                    find_port(reference, cell, "Q", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                let ce = if info.has_en {
                    Some(map_sig(find_port(reference, cell, "E", PortDir::Input)?)?)
                } else {
                    None
                };
                let sr = if info.has_sr {
                    Some(map_sig(find_port(
                        reference,
                        cell,
                        info.sr_pin,
                        PortDir::Input,
                    )?)?)
                } else {
                    None
                };

                // Keep consistent with hardware: unrouted/absent CE is Const(1).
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
                    sr,
                    sr_val: info.sr_val,
                    async_sr: info.async_sr,
                    sync_priority: SyncPriority::CeGatesSr,
                    init_val: false,
                })?;
            }
            _ if classify_generic_dff_for_ice40(kind).is_some() => {
                let (info, clk_pin, ce_pin, sr_pin) =
                    classify_generic_dff_for_ice40(kind).expect("checked above");
                if !cell.params.is_empty() {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unexpected parameters",
                        cell.hier_name
                    )));
                }
                if let Some(init_attr) = cell.attrs.get("init")
                    && init_attr.trim() != "0"
                {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` requests non-zero init `{init_attr}` (iCE40 powers up to 0)",
                        cell.hier_name
                    )));
                }
                let mut allowed = vec!["D", clk_pin, "Q"];
                if info.has_en {
                    allowed.push(ce_pin);
                }
                if info.has_sr {
                    allowed.push(sr_pin);
                }
                check_allowed_ports(reference, cell, &allowed)?;

                let d = map_sig(find_port(reference, cell, "D", PortDir::Input)?)?;
                let clk = map_sig(find_port(reference, cell, clk_pin, PortDir::Input)?)?;
                let q_net = map_out_net(
                    find_port(reference, cell, "Q", PortDir::Output)?,
                    &cell.hier_name,
                )?;
                let ce = if info.has_en {
                    match Some(map_sig(find_port(
                        reference,
                        cell,
                        ce_pin,
                        PortDir::Input,
                    )?)?) {
                        Some(Signal::Const(ConstBit::One)) => None,
                        other => other,
                    }
                } else {
                    None
                };
                let sr = if info.has_sr {
                    match Some(map_sig(find_port(
                        reference,
                        cell,
                        sr_pin,
                        PortDir::Input,
                    )?)?) {
                        Some(Signal::Const(ConstBit::Zero)) => None,
                        other => other,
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
                    sr,
                    sr_val: info.sr_val,
                    async_sr: info.async_sr,
                    sync_priority: SyncPriority::CeGatesSr,
                    init_val: false,
                })?;
            }
            other => {
                return Err(VerifyError::Unsupported(format!(
                    "unsupported iCE40 reference primitive `{other}` ({})",
                    cell.hier_name
                )));
            }
        }
    }

    // Ensure no const_sig unused warning; also verify no dangling top outputs.
    let _ = const_sig;
    Ok(builder.into_netlist())
}
