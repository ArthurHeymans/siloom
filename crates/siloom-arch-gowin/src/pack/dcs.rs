//! GW5A dynamic clock selectors. A hardware selector drives a clock spine in
//! one quarter of the chip. The device model joins the outputs of the four
//! that make up one chip-wide clock, so each `DCS` of a design becomes four
//! cells with the same inputs.
use super::strip_port_brackets;
use crate::arch::dcs_sources;
use crate::device::GowinDb;
use siloom_ir::{CellId, Netlist, PortDir};
use siloom_pack::PackError;
use siloom_physdb::{BelId, WireId};
use std::collections::BTreeMap;

pub(super) fn pack(
    nl: &mut Netlist,
    device: &dyn GowinDb,
    cells: Vec<CellId>,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
) -> Result<(), PackError> {
    if cells.is_empty() {
        return Ok(());
    }
    let mut clocks = BTreeMap::<WireId, Vec<BelId>>::new();
    for bel in (0..device.num_bels()).map(|i| BelId(i as u32)) {
        if device.bel_kind(bel) == Some("DCS")
            && let Some(output) = device.bel_pin_wire(bel, "CLKOUT")
        {
            clocks.entry(output).or_default().push(bel);
        }
    }
    let available = clocks.len();
    if cells.len() > available {
        return Err(PackError::Failed(format!(
            "the design has {} DCS cells, the device has {available}",
            cells.len()
        )));
    }
    for (cell, bels) in cells.into_iter().zip(clocks.into_values()) {
        strip_port_brackets(nl, cell);
        let name = nl.cells[cell].hier_name.clone();
        let own = &mut nl.cells[cell];
        let mode = own
            .attrs
            .get("DCS_MODE")
            .or(own.params.get("DCS_MODE"))
            .map_or("RISING", String::as_str)
            .to_ascii_uppercase();
        if dcs_sources(&mode).is_none() {
            return Err(PackError::Failed(format!(
                "DCS `{name}` has unsupported DCS_MODE `{mode}`"
            )));
        }
        // Timing analysis reads parameters, image writers read the attribute.
        own.params.insert("DCS_MODE".into(), mode.clone());
        own.attrs.insert("DCS_MODE".into(), mode.clone());
        let inputs: Vec<_> = nl.cells[cell]
            .ports
            .iter()
            .filter(|p| p.dir == PortDir::Input)
            .map(|p| (nl.interner.resolve(p.port).to_owned(), p.signal))
            .collect();
        for (i, bel) in bels.into_iter().enumerate() {
            let part = if i == 0 {
                cell
            } else {
                let part = nl.add_cell(format!("{name}$quarter{i}"), "DCS");
                let own = &mut nl.cells[part];
                own.params.insert("DCS_MODE".into(), mode.clone());
                own.attrs.insert("DCS_MODE".into(), mode.clone());
                for (pin, signal) in &inputs {
                    nl.connect_signal(part, pin, PortDir::Input, *signal)?;
                }
                part
            };
            fixed_bels.insert(part, bel);
        }
    }
    Ok(())
}
