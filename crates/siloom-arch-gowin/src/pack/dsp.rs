//! Gowin DSP (`MULT9X9`, `MULT18X18`, `MULTALU18X18`) packing.

use super::{ConstNets, copy_cell_port, parse_int_param, rewire_port, strip_port_brackets};
use siloom_ir::{CellId, Netlist, PortDir, Signal};
use siloom_pack::PackError;

/// Record `NET_{port}` (`VCC`/`GND`/`NET`/empty) on a DSP cell, matching nextpnr
/// `GowinPacker::pass_net_type` for `gowin_pack`.
fn set_dsp_net_type_attr(nl: &mut Netlist, consts: &ConstNets, cell: CellId, port: &str) {
    let tag = match nl.port_net(cell, port) {
        Some(n) if consts.is_vcc(Some(n)) => "VCC",
        Some(n) if consts.is_gnd(Some(n)) => "GND",
        Some(_) => "NET",
        None => "",
    };
    nl.cells[cell]
        .attrs
        .insert(format!("NET_{port}"), tag.into());
}

/// Disconnect all ports on `cell` whose name starts with any prefix in `prefixes`.
fn disconnect_port_prefixes(nl: &mut Netlist, cell: CellId, prefixes: &[&str]) {
    let to_drop: Vec<String> = nl.cells[cell]
        .ports
        .iter()
        .filter_map(|p| {
            let name = nl.interner.resolve(p.port);
            prefixes
                .iter()
                .any(|pfx| name.starts_with(pfx))
                .then(|| name.to_owned())
        })
        .collect();
    for name in to_drop {
        nl.disconnect_port(cell, &name);
    }
}

/// Map `CLK`/`CE`/`RESET` onto DSP BEL channel 0 (`CLK0`/`CE0`/`RESET0`) and record
/// the channel index attributes required by `gowin_pack`.
fn bind_dsp_control_channel0(nl: &mut Netlist, cell: CellId) {
    let zero_32 = format!("{:032b}", 0u32);
    for (src, dst) in [("CLK", "CLK0"), ("CE", "CE0"), ("RESET", "RESET0")] {
        if nl.rename_port(cell, src, dst) || nl.port_net(cell, dst).is_some() {
            nl.cells[cell].attrs.insert(src.into(), zero_32.clone());
        }
    }
}

/// Fail closed if any DSP cascade/shift bus port is actively connected to a non-constant
/// fabric/cascade signal (instead of silently disconnecting it and altering the circuit).
fn reject_connected_dsp_cascade_ports(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    prefixes: &[&str],
) -> Result<(), PackError> {
    let c = &nl.cells[cell];
    for p in &c.ports {
        let pname = nl.interner.resolve(p.port);
        if !prefixes.iter().any(|pfx| pname.starts_with(pfx)) {
            continue;
        }
        let Signal::Net(n) = p.signal else {
            continue;
        };
        if consts.is_const(Some(n)) {
            continue;
        }
        let net = &nl.nets[n];
        let has_other_endpoint = net.driver.as_ref().is_some_and(|d| d.cell != cell)
            || net.users.iter().any(|u| u.cell != cell);
        if has_other_endpoint {
            return Err(PackError::Failed(format!(
                "DSP `{}` has active cascade port `{pname}` on net `{}` (DSP cascades are not yet supported)",
                c.hier_name, net.hier_name
            )));
        }
    }
    Ok(())
}

/// Pack a Gowin DSP cell (`MULT9X9`, `MULT18X18`, `MULTALU18X18`) onto its Apycula
/// BEL pinout and set the attributes/parameters required by `gowin_pack`.
pub(super) fn pack_dsp_cell(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    cell: CellId,
) -> Result<(), PackError> {
    let kind = nl.interner.resolve(nl.cells[cell].kind).to_owned();
    let cell_name = nl.cells[cell].hier_name.clone();
    match kind.as_str() {
        "MULT9X9" | "MULT18X18" => {
            set_dsp_net_type_attr(nl, consts, cell, "ASEL");
            set_dsp_net_type_attr(nl, consts, cell, "BSEL");
            strip_port_brackets(nl, cell);
            bind_dsp_control_channel0(nl, cell);
            reject_connected_dsp_cascade_ports(nl, consts, cell, &["SIA", "SIB", "SOA", "SOB"])?;
            disconnect_port_prefixes(nl, cell, &["SIA", "SIB", "SOA", "SOB"]);
            Ok(())
        }
        "MULTALU18X18" => {
            let mode = {
                let params = &mut nl.cells[cell].params;
                let val = if let Some(raw) = params.get("MULTALU18X18_MODE") {
                    parse_int_param(raw).ok_or_else(|| {
                        PackError::Failed(format!(
                            "MULTALU18X18 `{cell_name}` has malformed MULTALU18X18_MODE `{raw}`"
                        ))
                    })?
                } else {
                    0
                };
                if val > 2 {
                    return Err(PackError::Failed(format!(
                        "MULTALU18X18 `{cell_name}` MULTALU18X18_MODE={val} must be 0, 1, or 2"
                    )));
                }
                params.insert("MULTALU18X18_MODE".into(), format!("{val:032b}"));
                val
            };
            let ab_sfx = if mode == 2 { '0' } else { '1' };
            for i in 0..18 {
                if !nl.rename_port(cell, &format!("A[{i}]"), &format!("A{i}{ab_sfx}")) {
                    nl.rename_port(cell, &format!("A{i}"), &format!("A{i}{ab_sfx}"));
                }
                if !nl.rename_port(cell, &format!("B[{i}]"), &format!("B{i}{ab_sfx}")) {
                    nl.rename_port(cell, &format!("B{i}"), &format!("B{i}{ab_sfx}"));
                }
            }
            strip_port_brackets(nl, cell);
            match mode {
                0 => {
                    for i in 0..54 {
                        nl.disconnect_port(cell, &format!("D{i}"));
                    }
                }
                1 => {
                    for i in 0..54 {
                        nl.disconnect_port(cell, &format!("C{i}"));
                        nl.disconnect_port(cell, &format!("D{i}"));
                    }
                }
                _ => {
                    for i in 0..54 {
                        nl.disconnect_port(cell, &format!("C{i}"));
                    }
                }
            }
            let gnd = consts.get_or_create(nl, false)?;
            if mode != 2 {
                nl.rename_port(cell, "ASIGN", "ASIGN1");
                nl.rename_port(cell, "BSIGN", "BSIGN1");
                rewire_port(nl, cell, "ASIGN0", PortDir::Input, gnd)?;
                rewire_port(nl, cell, "BSIGN0", PortDir::Input, gnd)?;
                nl.disconnect_port(cell, "DSIGN");
            } else {
                nl.rename_port(cell, "ASIGN", "ASIGN0");
                nl.rename_port(cell, "BSIGN", "BSIGN0");
                rewire_port(nl, cell, "ASIGN1", PortDir::Input, gnd)?;
            }
            set_dsp_net_type_attr(nl, consts, cell, "ACCLOAD");
            if nl.rename_port(cell, "ACCLOAD", "ACCLOAD0") {
                copy_cell_port(nl, cell, "ACCLOAD0", "ACCLOAD1")?;
            }
            bind_dsp_control_channel0(nl, cell);
            reject_connected_dsp_cascade_ports(nl, consts, cell, &["CASI", "CASO"])?;
            disconnect_port_prefixes(nl, cell, &["CASI", "CASO"]);
            Ok(())
        }
        other => Err(PackError::UnsupportedPrimitive(
            other.to_owned(),
            "gowin".into(),
        )),
    }
}
