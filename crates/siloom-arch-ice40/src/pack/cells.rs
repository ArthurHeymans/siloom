//! Phase 2 & 3: LUT/DFF/IO/GB cell lowering and bare top-level port packing.

use super::PackCtx;
use super::params::{classify_sb_dff, fold_lut4_const, parse_exact_bin_param, parse_u32_param};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::PackError;
use std::collections::BTreeMap;

impl PackCtx<'_> {
    pub(super) fn pack_remaining_cells(&mut self, netlist: &Netlist) -> Result<(), PackError> {
        // 2. Lower remaining unconsumed logical cells fail-closed.
        // Pre-plan single-fanout `SB_LUT4 -> SB_DFF*.D` fusion into one `ICESTORM_LC`
        // (halving LC usage and eliminating the extra routing hop on every registered LUT).
        let mut dff_fused_lut: BTreeMap<CellId, CellId> = BTreeMap::new();
        for cell in &netlist.cells {
            if self.consumed_cells.contains(&cell.id) {
                continue;
            }
            if classify_sb_dff(netlist.interner.resolve(cell.kind)).is_none() {
                continue;
            }
            let Some(Signal::Net(d_net)) = netlist.port_signal(cell.id, "D") else {
                continue;
            };
            if self.top_port_net_to_key.contains_key(&d_net) {
                continue;
            }
            let net_obj = &netlist.nets[d_net];
            if net_obj.users.len() != 1 {
                continue;
            }
            let Some(drv) = &net_obj.driver else {
                continue;
            };
            if self.consumed_cells.contains(&drv.cell) {
                continue;
            }
            let drv_cell = &netlist.cells[drv.cell];
            if netlist.interner.resolve(drv_cell.kind) == "SB_LUT4"
                && netlist.interner.resolve(drv.port) == "O"
            {
                self.consumed_cells.insert(drv.cell);
                dff_fused_lut.insert(cell.id, drv.cell);
            }
        }

        for cell in &netlist.cells {
            if self.consumed_cells.contains(&cell.id) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            if kind == "$scopeinfo" {
                continue;
            }
            if kind == "SB_LUT4" {
                let raw_init = cell.params.get("LUT_INIT").ok_or_else(|| {
                    PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", cell.hier_name))
                })?;
                let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                let mut net_conns: Vec<(&str, PortDir, NetId)> = Vec::new();

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match p.signal {
                        Signal::Net(nid) => net_conns.push((pname, p.dir, nid)),
                        Signal::Const(cb) => {
                            let input_idx = match pname {
                                "I0" => 0,
                                "I1" => 1,
                                "I2" => 2,
                                "I3" => 3,
                                other => {
                                    return Err(PackError::Failed(format!(
                                        "constant connected to non-input port `{other}` on SB_LUT4 `{}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            let val = match cb {
                                ConstBit::Zero => false,
                                ConstBit::One => true,
                                ConstBit::X | ConstBit::Z => {
                                    return Err(PackError::Failed(format!(
                                        "unsupported X/Z constant on SB_LUT4 `{}` port `{pname}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            lut_init = fold_lut4_const(lut_init, input_idx, val);
                        }
                    }
                }

                let cid = self.out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                self.out.cells[cid]
                    .params
                    .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                for (pname, dir, nid) in net_conns {
                    self.out.connect(cid, pname, dir, nid)?;
                }
            } else if let Some(dff) = classify_sb_dff(kind) {
                let cid = self.out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                let fused = dff_fused_lut.get(&cell.id).copied();
                if let Some(lcid) = fused {
                    let lcell = &netlist.cells[lcid];
                    let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                        PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", lcell.hier_name))
                    })?;
                    let mut lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                    let mut lut_in_conns: Vec<(&str, NetId)> = Vec::new();
                    for lp in &lcell.ports {
                        let lpname = netlist.interner.resolve(lp.port);
                        if lpname == "O" {
                            continue;
                        }
                        match lp.signal {
                            Signal::Net(nid) => lut_in_conns.push((lpname, nid)),
                            Signal::Const(cb) => {
                                let input_idx = match lpname {
                                    "I0" => 0,
                                    "I1" => 1,
                                    "I2" => 2,
                                    "I3" => 3,
                                    other => {
                                        return Err(PackError::Failed(format!(
                                            "constant connected to non-input port `{other}` on SB_LUT4 `{}`",
                                            lcell.hier_name
                                        )));
                                    }
                                };
                                let val = match cb {
                                    ConstBit::Zero => false,
                                    ConstBit::One => true,
                                    ConstBit::X | ConstBit::Z => {
                                        return Err(PackError::Failed(format!(
                                            "unsupported X/Z constant on SB_LUT4 `{}` port `{lpname}`",
                                            lcell.hier_name
                                        )));
                                    }
                                };
                                lut_init = fold_lut4_const(lut_init, input_idx, val);
                            }
                        }
                    }
                    self.out.cells[cid]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                    for (lpname, nid) in lut_in_conns {
                        self.out.connect(cid, lpname, PortDir::Input, nid)?;
                    }
                } else {
                    self.out.cells[cid]
                        .params
                        .insert("LUT_INIT".into(), "1010101010101010".into());
                }
                self.out.cells[cid]
                    .params
                    .insert("DFF_ENABLE".into(), "1".into());
                if dff.set_noreset {
                    self.out.cells[cid]
                        .params
                        .insert("SET_NORESET".into(), "1".into());
                }
                if dff.async_sr {
                    self.out.cells[cid]
                        .params
                        .insert("ASYNC_SR".into(), "1".into());
                }
                if dff.neg_clk {
                    self.out.cells[cid]
                        .params
                        .insert("NEG_CLK".into(), "1".into());
                }

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    if pname == "D" && fused.is_some() {
                        continue;
                    }
                    let mapped = match pname {
                        "D" => ("I0", PortDir::Input),
                        "C" => ("CLK", PortDir::Input),
                        "Q" => ("O", PortDir::Output),
                        "E" if dff.has_en => ("CEN", PortDir::Input),
                        "R" | "S" if dff.has_sr => ("SR", PortDir::Input),
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on {kind} `{}`",
                                cell.hier_name
                            )));
                        }
                    };
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) => self.const_net(false)?,
                        Signal::Const(ConstBit::One) => self.const_net(true)?,
                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                            return Err(PackError::Failed(format!(
                                "unsupported X/Z constant on {kind} `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    };
                    self.out.connect(cid, mapped.0, mapped.1, nid)?;
                }
            } else if kind == "SB_IO" {
                let Some(Signal::Net(pad_net)) = netlist.port_signal(cell.id, "PACKAGE_PIN") else {
                    return Err(PackError::Failed(format!(
                        "SB_IO `{}` missing PACKAGE_PIN top-port connection",
                        cell.hier_name
                    )));
                };
                let port_key = self
                    .top_port_net_to_key
                    .get(&pad_net)
                    .ok_or_else(|| {
                        PackError::Failed(format!(
                            "SB_IO `{}` PACKAGE_PIN is not connected to a top-level port",
                            cell.hier_name
                        ))
                    })?
                    .clone();
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!("missing PCF `set_io` for SB_IO port `{port_key}`"))
                })?;
                let bel_id = self.device.pin_bel(pin_name)?;
                if !self.used_pad_bels.insert(bel_id) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {bel_id:?} (pin `{pin_name}`) already occupied"
                    )));
                }
                self.matched_pcf_ports.insert(port_key.clone());
                self.handled_top_ports.insert(port_key.clone());

                let io_cid = self.out.add_cell(cell.hier_name.clone(), "SB_IO");
                let pin_type = cell
                    .params
                    .get("PIN_TYPE")
                    .map(|s| parse_u32_param(s, "PIN_TYPE"))
                    .transpose()?
                    .unwrap_or(0);
                self.out.cells[io_cid]
                    .params
                    .insert("PIN_TYPE".into(), format!("{:06b}", pin_type & 0x3f));
                if let Some(pu) = cell.params.get("PULLUP") {
                    let v = parse_u32_param(pu, "PULLUP")?;
                    self.out.cells[io_cid]
                        .params
                        .insert("PULLUP".into(), (v & 1).to_string());
                }
                if let Some(nt) = cell.params.get("NEG_TRIGGER") {
                    let v = parse_u32_param(nt, "NEG_TRIGGER")?;
                    self.out.cells[io_cid]
                        .params
                        .insert("NEG_TRIGGER".into(), (v & 1).to_string());
                }
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    if pname == "PACKAGE_PIN" {
                        continue;
                    }
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                            self.const_net(false)?
                        }
                        Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                            self.const_net(true)?
                        }
                        _ => continue,
                    };
                    self.out.connect(io_cid, pname, p.dir, nid)?;
                }
                self.fixed_bels.insert(io_cid, bel_id);
            } else if kind == "SB_GB" {
                if !self.has_bel_kind("SB_GB") {
                    return Err(PackError::Failed(
                        "device chipdb has no SB_GB global buffer BELs".into(),
                    ));
                }
                let gb_cid = self.out.add_cell(cell.hier_name.clone(), "SB_GB");
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match pname {
                        "USER_SIGNAL_TO_GLOBAL_BUFFER" | "GLOBAL_BUFFER_OUTPUT" => {
                            let nid = match p.signal {
                                Signal::Net(n) => n,
                                Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                                    self.const_net(false)?
                                }
                                Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                                    self.const_net(true)?
                                }
                                _ => {
                                    return Err(PackError::Failed(format!(
                                        "unsupported constant on SB_GB `{}` port `{pname}`",
                                        cell.hier_name
                                    )));
                                }
                            };
                            self.out.connect(gb_cid, pname, p.dir, nid)?;
                        }
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on SB_GB `{}`",
                                cell.hier_name
                            )));
                        }
                    }
                }
            } else if kind == "SB_GB_IO" {
                let Some(Signal::Net(pad_net)) = netlist.port_signal(cell.id, "PACKAGE_PIN") else {
                    return Err(PackError::Failed(format!(
                        "SB_GB_IO `{}` missing PACKAGE_PIN top-port connection",
                        cell.hier_name
                    )));
                };
                let port_key = self
                    .top_port_net_to_key
                    .get(&pad_net)
                    .ok_or_else(|| {
                        PackError::Failed(format!(
                            "SB_GB_IO `{}` PACKAGE_PIN is not connected to a top-level port",
                            cell.hier_name
                        ))
                    })?
                    .clone();
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!(
                        "missing PCF `set_io` for SB_GB_IO port `{port_key}`"
                    ))
                })?;
                let loc = self.device.pin_loc(pin_name)?;
                let io_bel = self.device.pin_bel(pin_name)?;
                let &glb = self.device.gbufpin.get(&loc).ok_or_else(|| {
                    PackError::Failed(format!(
                        "SB_GB_IO `{}` pin `{pin_name}` at {loc:?} is not a global-buffer pad (.gbufpin)",
                        cell.hier_name
                    ))
                })?;
                let gb_bel = self.device.gb_bel_by_net[glb as usize].ok_or_else(|| {
                    PackError::Failed(format!(
                        "device chipdb has no SB_GB BEL for global network {glb}"
                    ))
                })?;
                if !self.used_pad_bels.insert(io_bel) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {io_bel:?} (pin `{pin_name}`) already occupied"
                    )));
                }
                if !self.reserved_globals.insert(glb) {
                    return Err(PackError::Failed(format!(
                        "global network {glb} already driven by another dedicated buffer"
                    )));
                }
                self.matched_pcf_ports.insert(port_key.clone());
                self.handled_top_ports.insert(port_key.clone());

                // 1) Companion SB_IO locked to the pad with IE forced on.
                let io_cid = self.out.add_cell(format!("{}$io", cell.hier_name), "SB_IO");
                let pin_type = cell
                    .params
                    .get("PIN_TYPE")
                    .map(|s| parse_u32_param(s, "PIN_TYPE"))
                    .transpose()?
                    .unwrap_or(0b000001);
                self.out.cells[io_cid]
                    .params
                    .insert("PIN_TYPE".into(), format!("{:06b}", pin_type & 0x3f));
                self.out.cells[io_cid]
                    .params
                    .insert("FORCE_IE".into(), "1".into());
                if let Some(pu) = cell.params.get("PULLUP") {
                    let v = parse_u32_param(pu, "PULLUP")?;
                    self.out.cells[io_cid]
                        .params
                        .insert("PULLUP".into(), (v & 1).to_string());
                }
                if let Some(nt) = cell.params.get("NEG_TRIGGER") {
                    let v = parse_u32_param(nt, "NEG_TRIGGER")?;
                    self.out.cells[io_cid]
                        .params
                        .insert("NEG_TRIGGER".into(), (v & 1).to_string());
                }
                let has_other_pad_users = netlist.nets[pad_net].users.iter().any(|u| {
                    !(u.cell == cell.id && netlist.interner.resolve(u.port) == "PACKAGE_PIN")
                });
                if has_other_pad_users {
                    return Err(PackError::Failed(format!(
                        "SB_GB_IO `{}` PACKAGE_PIN net `{port_key}` cannot also drive fabric sinks directly; use D_IN_0 or GLOBAL_BUFFER_OUTPUT",
                        cell.hier_name
                    )));
                }
                // 2) Companion SB_GB locked to the pad's dedicated global buffer.
                let gb_cid = self.out.add_cell(format!("{}$gb", cell.hier_name), "SB_GB");
                self.out.cells[gb_cid]
                    .params
                    .insert("FOR_PAD_IN".into(), "1".into());
                // Preserve PACKAGE_PIN on pad_net (0 sinks) so STA propagates `create_clock`
                // from the top-level port through SB_GB_IO to GLOBAL_BUFFER_OUTPUT.
                self.out
                    .connect(gb_cid, "PACKAGE_PIN", PortDir::Output, pad_net)?;

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    match pname {
                        "PACKAGE_PIN" => {}
                        "GLOBAL_BUFFER_OUTPUT" => {
                            if let Signal::Net(nid) = p.signal {
                                self.out.connect(
                                    gb_cid,
                                    "GLOBAL_BUFFER_OUTPUT",
                                    PortDir::Output,
                                    nid,
                                )?;
                            }
                        }
                        other => {
                            let nid = match p.signal {
                                Signal::Net(n) => n,
                                Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                                    self.const_net(false)?
                                }
                                Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                                    self.const_net(true)?
                                }
                                _ => continue,
                            };
                            self.out.connect(io_cid, other, p.dir, nid)?;
                        }
                    }
                }
                self.fixed_bels.insert(io_cid, io_bel);
                self.fixed_bels.insert(gb_cid, gb_bel);
            } else if !self.pack_hard_block(netlist, cell, kind)? {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    "ice40".into(),
                ));
            }
        }
        Ok(())
    }

    pub(super) fn pack_bare_top_ports(&mut self) -> Result<(), PackError> {
        // 3. Insert SB_IO cells for remaining bare top-level ports and reject surplus/typo PCF entries.
        let top_ports = self.out.top_ports.clone();
        for tp in &top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                let port_key = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                if self.handled_top_ports.contains(&port_key) {
                    continue;
                }
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!("missing PCF `set_io` for top port `{port_key}`"))
                })?;
                self.matched_pcf_ports.insert(port_key.clone());
                let bel_id = self.device.pin_bel(pin_name)?;
                if !self.used_pad_bels.insert(bel_id) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {bel_id:?} (pin `{pin_name}`) already occupied"
                    )));
                }

                let net_id = match *sig {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if tp.dir == PortDir::Output => {
                        self.const_net(false)?
                    }
                    Signal::Const(ConstBit::One) if tp.dir == PortDir::Output => {
                        self.const_net(true)?
                    }
                    other => {
                        return Err(PackError::Failed(format!(
                            "unsupported constant signal {other:?} on top port `{port_key}`"
                        )));
                    }
                };

                let io_cid = self.out.add_cell(format!("$io_{port_key}"), "SB_IO");
                match tp.dir {
                    PortDir::Input => {
                        self.out.cells[io_cid]
                            .params
                            .insert("PIN_TYPE".into(), "000001".into());
                        self.out
                            .connect(io_cid, "D_IN_0", PortDir::Output, net_id)?;
                    }
                    PortDir::Output => {
                        self.out.cells[io_cid]
                            .params
                            .insert("PIN_TYPE".into(), "011000".into());
                        self.out
                            .connect(io_cid, "D_OUT_0", PortDir::Input, net_id)?;
                    }
                    PortDir::Inout => {
                        return Err(PackError::Failed(format!(
                            "bare inout port `{port_key}` requires an explicit SB_IO instantiation"
                        )));
                    }
                }
                self.fixed_bels.insert(io_cid, bel_id);
            }
        }

        for pcf_port in self.pcf.port_to_pin.keys() {
            if !self.matched_pcf_ports.contains(pcf_port)
                && !self.pcf.warn_no_port.contains(pcf_port)
            {
                return Err(PackError::Failed(format!(
                    "PCF binds unknown port `{pcf_port}` (not in top module; pass `--warn-no-port` if intentional)"
                )));
            }
        }
        Ok(())
    }
}
