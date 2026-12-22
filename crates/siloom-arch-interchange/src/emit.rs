//! Siloom FPGA Interchange `PhysicalNetlist` JSON emitter (`InterchangeEmitter`).

use crate::device::InterchangeDevice;
use serde_json::{Value, json};
use siloom_pack::{BitstreamEmitter, EmitError};
use siloom_physdb::DeviceView;

/// Emits Siloom's FPGA Interchange `PhysicalNetlist` JSON document containing
/// `cell -> tile/site/bel` placements (with cell parameters/attributes) and routed PIP trees.
pub struct InterchangeEmitter<'a> {
    device: &'a InterchangeDevice,
}

impl<'a> InterchangeEmitter<'a> {
    pub fn new(device: &'a InterchangeDevice) -> Self {
        Self { device }
    }
}

impl BitstreamEmitter for InterchangeEmitter<'_> {
    fn emit_config(
        &self,
        db: &dyn DeviceView,
        design: &siloom_physdb::LegalDesign,
    ) -> Result<String, EmitError> {
        if design.device_meta() != db.meta() || design.device_meta() != &self.device.meta {
            return Err(EmitError::Failed(format!(
                "LegalDesign was validated for {}/{} but emitting for {}/{}",
                design.device_meta().family,
                design.device_meta().part,
                self.device.meta.family,
                self.device.meta.part,
            )));
        }
        let packed = design.packed();
        let pr = design.pr();
        let nl = &packed.netlist;

        let mut placements: Vec<Value> = Vec::with_capacity(nl.cells.len());
        for cell in &nl.cells {
            let &bel_id = pr.cell_to_bel.get(&cell.id).ok_or_else(|| {
                EmitError::Failed(format!(
                    "cell `{}` ({:?}) is unplaced",
                    cell.hier_name, cell.id
                ))
            })?;
            let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
            })?;
            let cell_kind = nl.interner.resolve(cell.kind);
            placements.push(json!({
                "cell": cell.hier_name,
                "type": cell_kind,
                "tile": bel.tile_name,
                "site": bel.site_name,
                "siteType": bel.site_type,
                "bel": bel.bel_name,
                "belKind": bel.kind,
                "coord": {
                    "x": bel.coord.x,
                    "y": bel.coord.y,
                    "z": bel.z,
                },
                "fixed": packed.fixed_bels.contains_key(&cell.id),
                "params": cell.params,
                "attrs": cell.attrs,
            }));
        }

        let mut phys_nets: Vec<Value> = Vec::with_capacity(nl.nets.len());
        for net in &nl.nets {
            let driver_val = if let Some(drv) = &net.driver {
                let drv_cell = &nl.cells[drv.cell.0 as usize];
                let drv_port = packed.netlist.interner.resolve(drv.port);
                let bel_id = pr.cell_to_bel.get(&drv.cell).copied().ok_or_else(|| {
                    EmitError::Failed(format!(
                        "driver cell `{}` of net `{}` is unplaced",
                        drv_cell.hier_name, net.hier_name
                    ))
                })?;
                let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                    EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
                })?;
                let wire_name = bel
                    .pins
                    .get(drv_port)
                    .and_then(|&w| self.device.node_info(w))
                    .map(|n| n.name.as_str())
                    .ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing BEL pin `{drv_port}` on `{}` ({bel_id:?}) for net `{}`",
                            bel.bel_name, net.hier_name
                        ))
                    })?;
                json!({
                    "cell": drv_cell.hier_name,
                    "port": drv_port,
                    "site": bel.site_name,
                    "bel": bel.bel_name,
                    "wire": wire_name,
                })
            } else {
                Value::Null
            };

            let mut sinks_val = Vec::with_capacity(net.users.len());
            for u in &net.users {
                let u_cell = &nl.cells[u.cell.0 as usize];
                let u_port = packed.netlist.interner.resolve(u.port);
                let bel_id = pr.cell_to_bel.get(&u.cell).copied().ok_or_else(|| {
                    EmitError::Failed(format!(
                        "sink cell `{}` of net `{}` is unplaced",
                        u_cell.hier_name, net.hier_name
                    ))
                })?;
                let bel = self.device.bel_info(bel_id).ok_or_else(|| {
                    EmitError::Failed(format!("BEL {bel_id:?} not found in InterchangeDevice"))
                })?;
                let wire_name = bel
                    .pins
                    .get(u_port)
                    .and_then(|&w| self.device.node_info(w))
                    .map(|n| n.name.as_str())
                    .ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing BEL pin `{u_port}` on `{}` ({bel_id:?}) for net `{}`",
                            bel.bel_name, net.hier_name
                        ))
                    })?;
                sinks_val.push(json!({
                    "cell": u_cell.hier_name,
                    "port": u_port,
                    "site": bel.site_name,
                    "bel": bel.bel_name,
                    "wire": wire_name,
                }));
            }

            let mut pips_val = Vec::new();
            if let Some(pips) = pr.net_pips.get(&net.id) {
                pips_val.reserve(pips.len());
                for &pid in pips {
                    let pip = self.device.pip_info(pid).ok_or_else(|| {
                        EmitError::Failed(format!("PIP {pid:?} not found in InterchangeDevice"))
                    })?;
                    pips_val.push(json!({
                        "tile": pip.tile_name,
                        "wire0": pip.src_wire_name,
                        "wire1": pip.dst_wire_name,
                        "directional": pip.directional,
                        "delayMinPs": pip.delay.min.0,
                        "delayMaxPs": pip.delay.max.0,
                    }));
                }
            }

            phys_nets.push(json!({
                "name": net.hier_name,
                "isClock": net.is_clock,
                "driver": driver_val,
                "sinks": sinks_val,
                "pips": pips_val,
            }));
        }

        let doc = json!({
            "format": "fpga-interchange-physical-netlist-json",
            "schemaVersion": 1,
            "part": self.device.meta.part,
            "family": self.device.meta.family,
            "package": self.device.meta.package,
            "speedGrade": self.device.meta.speed_grade,
            "topModule": nl.top_module,
            "placements": placements,
            "physNets": phys_nets,
        });

        serde_json::to_string_pretty(&doc).map_err(|e| EmitError::Failed(e.to_string()))
    }
}
