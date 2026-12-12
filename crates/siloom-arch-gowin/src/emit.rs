//! Gowin `gowin_pack`-compatible PNR JSON configuration emitter.

use crate::device::GowinDb;
use crate::legality::check_gowin_placement_legality;
use crate::pack::iob_net_class;
use serde_json::{Map, Value, json};
use siloom_ir::{PortDir, Signal};
use siloom_pack::{BitstreamEmitter, EmitError};
use siloom_physdb::DeviceView;

/// Emits `gowin_pack`-compatible PNR JSON (`NEXTPNR_BEL` + `ROUTING`).
pub struct GowinEmitter<'a> {
    pub device: &'a dyn GowinDb,
}

impl GowinEmitter<'_> {
    pub(crate) fn validate(
        &self,
        db: &dyn DeviceView,
        design: &siloom_physdb::LegalDesign,
    ) -> Result<(), EmitError> {
        if design.device_meta() != db.meta() || design.device_meta() != self.device.meta() {
            return Err(EmitError::Failed(format!(
                "LegalDesign was validated for {}/{} but emitting for {}/{}",
                design.device_meta().family,
                design.device_meta().part,
                self.device.meta().family,
                self.device.meta().part,
            )));
        }
        check_gowin_placement_legality(
            self.device,
            self.device.family(),
            &design.packed().netlist,
            &design.pr().cell_to_bel,
        )
        .map_err(EmitError::Failed)
    }
}

impl BitstreamEmitter for GowinEmitter<'_> {
    fn emit_config(
        &self,
        db: &dyn DeviceView,
        design: &siloom_physdb::LegalDesign,
    ) -> Result<String, EmitError> {
        self.validate(db, design)?;
        let packed = design.packed();
        let pr = design.pr();
        let nl = &packed.netlist;

        let mut ports_obj = Map::new();
        for tp in &nl.top_ports {
            let dir = match tp.dir {
                PortDir::Input => "input",
                PortDir::Output => "output",
                PortDir::Inout => "inout",
            };
            let bits: Vec<Value> = tp
                .bits
                .iter()
                .map(|s| match s {
                    Signal::Net(n) => json!(n.0 + 2),
                    Signal::Const(c) => json!(match c {
                        siloom_ir::ConstBit::Zero => "0",
                        siloom_ir::ConstBit::One => "1",
                        siloom_ir::ConstBit::X => "x",
                        siloom_ir::ConstBit::Z => "z",
                    }),
                })
                .collect();
            ports_obj.insert(tp.name.clone(), json!({ "direction": dir, "bits": bits }));
        }

        let mut cells_obj = Map::new();
        for cell in &nl.cells {
            // Constant drivers are implicit in gowin_pack (`$PACKER_VCC`/`$PACKER_GND`
            // nets carry their own ROUTING from the chip-wide VCC/VSS wires).
            if matches!(nl.interner.resolve(cell.kind), "VCC" | "GND") {
                continue;
            }
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let coord = self
                .device
                .bel_coord(bel_id)
                .ok_or_else(|| EmitError::Failed(format!("unknown BEL {bel_id:?}")))?;
            let kind = nl.interner.resolve(cell.kind);
            let bel_str = format!("X{}Y{}/{}", coord.x, coord.y, self.device.bel_name(bel_id));

            let mut attrs = Map::new();
            for (k, v) in &cell.attrs {
                attrs.insert(k.clone(), json!(v));
            }
            attrs.insert("NEXTPNR_BEL".into(), json!(bel_str));
            attrs.insert(
                "BEL_STRENGTH".into(),
                json!("00000000000000000000000000000001"),
            );
            if crate::is_gowin_iologic(kind) {
                // Find the exact HCLK PIP feeding this BEL's FCLK pin wire.
                let fclk_wire = self.device.bel_pin_wire(bel_id, "FCLK").ok_or_else(|| {
                    EmitError::Failed(format!(
                        "IOLOGIC cell `{}` at {bel_str} has no physical FCLK pin wire",
                        cell.hier_name
                    ))
                })?;
                let fclk_net = nl.port_net(cell.id, "FCLK").ok_or_else(|| {
                    EmitError::Failed(format!(
                        "IOLOGIC cell `{}` at {bel_str} has unconnected FCLK port",
                        cell.hier_name
                    ))
                })?;
                let pips = pr.net_pips.get(&fclk_net).ok_or_else(|| {
                    EmitError::Failed(format!(
                        "IOLOGIC cell `{}` at {bel_str} has unrouted FCLK net",
                        cell.hier_name
                    ))
                })?;
                let fclk_src = pips
                    .iter()
                    .find_map(|&pid| {
                        if self.device.pip_dst(pid) == Some(fclk_wire) {
                            let pname = self.device.pip_name(pid);
                            pname.rsplit('/').next().map(str::to_owned)
                        } else {
                            None
                        }
                    })
                    .ok_or_else(|| {
                        EmitError::Failed(format!(
                            "IOLOGIC cell `{}` at {bel_str} has no routed PIP driving its FCLK pin",
                            cell.hier_name
                        ))
                    })?;
                let valid_fclk = matches!(
                    fclk_src.as_str(),
                    "HCLK_OUT0" | "HCLK_OUT1" | "HCLK_OUT2" | "HCLK_OUT3"
                );
                if !valid_fclk {
                    return Err(EmitError::Failed(format!(
                        "IOLOGIC cell `{}` at {bel_str} has unsupported FCLK source `{fclk_src}`",
                        cell.hier_name
                    )));
                }
                if let Some(existing) = attrs.get("IOLOGIC_FCLK").and_then(|v| v.as_str())
                    && existing != fclk_src
                {
                    return Err(EmitError::Failed(format!(
                        "IOLOGIC cell `{}` at {bel_str} attribute IOLOGIC_FCLK=`{existing}` contradicts routed source `{fclk_src}`",
                        cell.hier_name
                    )));
                }
                attrs.insert("IOLOGIC_FCLK".into(), json!(fclk_src));
            }
            if kind == "DHCEN" {
                attrs.insert("DHCEN_USED".into(), json!("1"));
            }
            if kind == "DLL" {
                let clksel = attrs
                    .get("DLL_CLKSEL")
                    .and_then(|v| v.as_str())
                    .unwrap_or("SYSCLK")
                    .to_owned();
                if clksel != "SYSCLK" {
                    return Err(EmitError::Failed(format!(
                        "DLL cell `{}` at {bel_str} has unsupported DLL_CLKSEL=`{clksel}` (only `SYSCLK` is modeled)",
                        cell.hier_name
                    )));
                }
                attrs.insert("DLL_CLKSEL".into(), json!(clksel));
            }
            let mut params = Map::new();
            for (k, v) in &cell.params {
                params.insert(k.clone(), json!(v));
            }
            if matches!(kind, "IBUF" | "OBUF" | "IOBUF" | "TBUF") {
                // Ports the packer disconnected for IOLOGIC keep their `NET_<port>` param.
                for port in ["I", "O", "OEN"] {
                    if let Some(sig) = nl.port_signal(cell.id, port) {
                        params.insert(format!("NET_{port}"), json!(iob_net_class(nl, sig)));
                    }
                }
            }

            let mut pdirs = Map::new();
            let mut conns = Map::new();
            for p in &cell.ports {
                let pname = nl.interner.resolve(p.port);
                let dir = match p.dir {
                    PortDir::Input => "input",
                    PortDir::Output => "output",
                    PortDir::Inout => "inout",
                };
                let bval = match p.signal {
                    Signal::Net(n) => json!(n.0 + 2),
                    Signal::Const(siloom_ir::ConstBit::Zero) => json!("0"),
                    Signal::Const(siloom_ir::ConstBit::One) => json!("1"),
                    Signal::Const(siloom_ir::ConstBit::X) => json!("x"),
                    Signal::Const(siloom_ir::ConstBit::Z) => json!("z"),
                };
                pdirs.insert(pname.to_owned(), json!(dir));
                conns.insert(pname.to_owned(), json!([bval]));
            }

            cells_obj.insert(
                cell.hier_name.clone(),
                json!({
                    "type": kind,
                    "parameters": params,
                    "attributes": attrs,
                    "port_directions": pdirs,
                    "connections": conns,
                }),
            );
        }

        let mut netnames_obj = Map::new();
        for net in &nl.nets {
            let mut attrs = Map::new();
            if let Some(pips) = pr.net_pips.get(&net.id) {
                let mut parts: Vec<String> = Vec::new();
                if let Some(drv) = &net.driver
                    && let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell)
                {
                    let drv_port = nl.interner.resolve(drv.port);
                    if let Some(drv_wire) = self.device.bel_pin_wire(drv_bel, drv_port) {
                        parts.push(format!("{};;1", self.device.wire_name(drv_wire)));
                    }
                }
                for &pip_id in pips {
                    let dst = self
                        .device
                        .pip_dst(pip_id)
                        .ok_or_else(|| EmitError::Failed(format!("unknown PIP {pip_id:?}")))?;
                    let dst_name = self.device.wire_name(dst);
                    let pip_name = self.device.pip_name(pip_id);
                    // `DI{i} -> XD{i}` is an internal pin-bridge PIP for GW1N/GW2A
                    // `OF{i} -> DI{i}` direct mux-to-DFF routing; `gowin_pack` only skips
                    // `XD*/F*` and fails with `KeyError: 'XD*'` if `XD*/DI*` is emitted.
                    let is_di_to_xd = pip_name
                        .rsplit_once('/')
                        .and_then(|(prefix, src)| {
                            prefix
                                .rsplit_once('/')
                                .map(|(_, d)| d.starts_with("XD") && src.starts_with("DI"))
                        })
                        .unwrap_or(false);
                    if is_di_to_xd {
                        continue;
                    }
                    parts.push(format!("{dst_name};{pip_name};1"));
                }
                attrs.insert("ROUTING".into(), json!(parts.join(";")));
            } else {
                attrs.insert("ROUTING".into(), json!(""));
            }
            netnames_obj.insert(
                net.hier_name.clone(),
                json!({
                    "bits": [net.id.0 + 2],
                    "attributes": attrs,
                }),
            );
        }

        // gowin_pack requires $PACKER_GND and $PACKER_VCC netnames to exist.
        netnames_obj
            .entry("$PACKER_GND")
            .or_insert_with(|| json!({ "bits": [0], "attributes": { "ROUTING": "" } }));
        netnames_obj
            .entry("$PACKER_VCC")
            .or_insert_with(|| json!({ "bits": [1], "attributes": { "ROUTING": "" } }));

        let doc = json!({
            "creator": "siloom",
            "modules": {
                nl.top_module.clone(): {
                    "attributes": { "top": "00000000000000000000000000000001" },
                    "settings": {
                        "packer.arch": "himbaechel/gowin",
                        "packer.chipdb": self.device.family_code(),
                        "packer.partno": self.device.meta().part,
                    },
                    "ports": ports_obj,
                    "cells": cells_obj,
                    "netnames": netnames_obj,
                }
            }
        });

        serde_json::to_string_pretty(&doc).map_err(|e| EmitError::Failed(e.to_string()))
    }
}
