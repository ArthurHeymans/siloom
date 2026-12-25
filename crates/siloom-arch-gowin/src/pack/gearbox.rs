//! GW5A input and output registers and serializers in the I/O tiles.
use super::ddr::{check_shared_wires, disconnect_iob_port};
use super::{strip_port_brackets, tile_bel};
use crate::device::GowinDb;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use siloom_physdb::BelId;
use std::collections::BTreeMap;

struct Gear {
    kind: &'static str,
    input: bool,
    /// `INMODE` or `OUTMODE`.
    mode: &'static str,
    /// Block pin of the first received bit.
    first_bit: usize,
    /// Uses the logic of the other pad as well.
    pair: bool,
}
const fn receive(kind: &'static str, mode: &'static str, first_bit: usize, pair: bool) -> Gear {
    Gear {
        kind,
        input: true,
        mode,
        first_bit,
        pair,
    }
}
const fn send(kind: &'static str, mode: &'static str, pair: bool) -> Gear {
    Gear {
        kind,
        input: false,
        mode,
        first_bit: 0,
        pair,
    }
}
/// Received words end at pin `Q15`, except that IDES4 and IVIDEO leave the
/// upper pins free.
const GEARS: [Gear; 12] = [
    receive("IDDR", "IDDRX1", 14, false),
    receive("IDDRC", "IDDRX1", 14, false),
    receive("IDES4", "IDDRX2", 8, false),
    receive("IVIDEO", "VIDEORX", 8, true),
    receive("IDES8", "IDDRX4", 8, true),
    receive("IDES10", "IDDRX5", 6, true),
    send("ODDR", "ODDRX1", false),
    send("ODDRC", "ODDRX1", false),
    send("OSER4", "ODDRX2", false),
    send("OVIDEO", "VIDEOTX", true),
    send("OSER8", "ODDRX4", true),
    send("OSER10", "ODDRX5", true),
];

/// Whether `kind` is GW5A I/O logic, and then whether it receives.
pub(crate) fn is_input(kind: &str) -> Option<bool> {
    match kind {
        "IOLOGICI_EMPTY" => Some(true),
        "IOLOGICO_EMPTY" => Some(false),
        _ => GEARS.iter().find(|g| g.kind == kind).map(|g| g.input),
    }
}

/// Bind an I/O logic cell to the tile of its pad, and detach the wires between
/// the two, which are not part of the routing fabric.
pub(super) fn pack(
    nl: &mut Netlist,
    cell: CellId,
    device: &dyn GowinDb,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    let kind = nl.cell_kind(cell).to_owned();
    let name = nl.cells[cell].hier_name.clone();
    let fail = |why: &str| PackError::Failed(format!("{kind} `{name}`: {why}"));
    let gear = GEARS
        .iter()
        .find(|g| g.kind == kind)
        .ok_or_else(|| PackError::UnsupportedPrimitive(kind.clone(), "GW5A".into()))?;
    if !gear.mode.ends_with("DRX1") && nl.port_net(cell, "FCLK").is_none() {
        return Err(fail("it needs a fast clock on FCLK"));
    }
    let pad = if gear.input {
        detach_input(nl, cell, gear)
    } else {
        detach_output(nl, cell)
    }
    .map_err(fail)?;

    let pad_bel = *fixed_bels
        .get(&pad)
        .ok_or_else(|| fail("its pad has no IO_LOC"))?;
    let tile = device
        .bel_coord(pad_bel)
        .ok_or_else(|| fail("its pad has no tile"))?;
    let (own, other) = match device.bel_name(pad_bel) {
        "IOBA" => ('A', 'B'),
        _ => ('B', 'A'),
    };
    let at = |bel_name: String| {
        tile_bel(device, tile, &bel_name).ok_or_else(|| fail(&format!("the pad has no {bel_name}")))
    };
    let occupant = |fixed: &BTreeMap<CellId, BelId>, bel| {
        fixed.iter().find(|&(_, &b)| b == bel).map(|(&c, _)| c)
    };
    let (side, opposite) = if gear.input { ('I', 'O') } else { ('O', 'I') };
    let bel = at(format!("IOLOGIC{own}{side}"))?;
    if occupant(fixed_bels, bel).is_some() {
        return Err(fail("the pad's I/O logic is already used"));
    }
    // Input and output logic of a pad share clock and reset wires.
    let mate = at(format!("IOLOGIC{own}{opposite}"))?;
    if let Some(mate_cell) = occupant(fixed_bels, mate) {
        check_shared_wires(nl, device, (cell, bel), (mate_cell, mate))?;
    }
    fixed_bels.insert(cell, bel);
    let mode_key = if gear.input { "INMODE" } else { "OUTMODE" };
    nl.cells[cell]
        .params
        .insert(mode_key.into(), gear.mode.into());

    if gear.pair {
        let neighbour = at(format!("IOB{other}"))?;
        if let Some(user) = occupant(fixed_bels, neighbour)
            && !nl.cells[user].params.contains_key("DIFF")
        {
            return Err(fail(&format!(
                "it needs the I/O logic of the pad that `{}` uses",
                nl.cells[user].hier_name
            )));
        }
        let bel = at(format!("IOLOGIC{other}{side}"))?;
        if occupant(fixed_bels, bel).is_some() {
            return Err(fail("the other pad's I/O logic is already used"));
        }
        let half = nl.add_cell(format!("{name}$aux"), "IOLOGIC_DUMMY");
        let half_cell = &mut nl.cells[half];
        half_cell.params.insert(mode_key.into(), "DDRENABLE".into());
        half_cell
            .attrs
            .insert("IOLOGIC_TYPE".into(), "DUMMY".into());
        half_cell.attrs.insert("MAIN_CELL".into(), name.clone());
        for pin in ["PCLK", "RESET"] {
            if let Some(net) = nl.port_net(cell, pin) {
                nl.connect(half, pin, PortDir::Input, net)?;
            }
        }
        fixed_bels.insert(half, bel);
    }
    Ok(())
}

/// The only user of a net, as `(cell, port)`.
fn only_user(nl: &Netlist, net: NetId) -> Option<(CellId, &str)> {
    match nl.nets[net].users.as_slice() {
        [user] => Some((user.cell, nl.interner.resolve(user.port))),
        _ => None,
    }
}

fn detach_output(nl: &mut Netlist, cell: CellId) -> Result<CellId, &'static str> {
    let output = ["Q0", "Q"]
        .into_iter()
        .find(|pin| nl.port_net(cell, pin).is_some())
        .ok_or("its output is not connected")?;
    let pad = nl
        .port_net(cell, output)
        .and_then(|net| only_user(nl, net))
        .filter(|&(user, port)| {
            port == "I" && matches!(nl.cell_kind(user), "OBUF" | "TBUF" | "IOBUF")
        })
        .ok_or("its output must drive one output buffer and nothing else")?
        .0;
    nl.disconnect_port(cell, output);
    disconnect_iob_port(nl, pad, "I");
    let enable = nl
        .port_net(cell, "Q1")
        .filter(|&net| !nl.nets[net].users.is_empty());
    if let Some(net) = enable {
        if only_user(nl, net) != Some((pad, "OEN")) {
            return Err("Q1 can only drive the OEN pin of its own pad");
        }
        disconnect_iob_port(nl, pad, "OEN");
    } else {
        // Connected TX inputs mean that the pad takes its enable from here.
        for pin in ["TX", "TX0", "TX1", "TX2", "TX3"] {
            nl.disconnect_port(cell, pin);
        }
    }
    nl.disconnect_port(cell, "Q1");
    Ok(pad)
}

fn detach_input(nl: &mut Netlist, cell: CellId, gear: &Gear) -> Result<CellId, &'static str> {
    let net = nl.port_net(cell, "D").ok_or("its input is not connected")?;
    let pad = nl.nets[net]
        .driver
        .as_ref()
        .filter(|d| {
            nl.interner.resolve(d.port) == "O" && matches!(nl.cell_kind(d.cell), "IBUF" | "IOBUF")
        })
        .map(|d| d.cell)
        .ok_or("its input must come from an input buffer")?;
    if only_user(nl, net) != Some((cell, "D")) {
        return Err("no other logic can read the pad of an input register");
    }
    nl.disconnect_port(cell, "D");
    disconnect_iob_port(nl, pad, "O");
    // Rename from the top, since the old and new names overlap.
    for bit in (0..10).rev() {
        nl.rename_port(
            cell,
            &format!("Q{bit}"),
            &format!("Q{}", bit + gear.first_bit),
        );
    }
    Ok(pad)
}

/// Some synthesis tools put a plain buffer between a differential buffer and
/// each of its pads. Connect the pads directly.
pub(super) fn unwrap_differential_pads(nl: &mut Netlist) -> Result<(), PackError> {
    let mut redundant = Vec::new();
    for ci in 0..nl.cells.len() {
        let cell = CellId(ci as u32);
        let (pads, buffer, from, to): (_, _, _, _) = match nl.cell_kind(cell) {
            "TLVDS_OBUF" | "TLVDS_TBUF" | "ELVDS_OBUF" | "ELVDS_TBUF" => {
                (["O", "OB"], "OBUF", "I", "O")
            }
            "TLVDS_IBUF" | "ELVDS_IBUF" | "TLVDS_IBUF_ADC" => (["I", "IB"], "IBUF", "O", "I"),
            _ => continue,
        };
        for pin in pads {
            let Some(net) = nl.port_net(cell, pin) else {
                continue;
            };
            let neighbour = if buffer == "OBUF" {
                only_user(nl, net).map(|(c, p)| (c, p.to_owned()))
            } else {
                only_user(nl, net)
                    .and(nl.nets[net].driver.as_ref())
                    .map(|d| (d.cell, nl.interner.resolve(d.port).to_owned()))
            };
            let Some((plain, port)) = neighbour else {
                continue;
            };
            if nl.cell_kind(plain) != buffer || port != from {
                continue;
            }
            let Some(Signal::Net(pad)) = nl.port_signal(plain, to) else {
                continue;
            };
            let dir = if buffer == "OBUF" {
                PortDir::Output
            } else {
                PortDir::Input
            };
            nl.disconnect_port(plain, from);
            nl.disconnect_port(plain, to);
            nl.disconnect_port(cell, pin);
            nl.connect(cell, pin, dir, pad)?;
            redundant.push(plain);
        }
    }
    if !redundant.is_empty() {
        nl.remove_cells(|c| redundant.contains(&c.id));
    }
    Ok(())
}
