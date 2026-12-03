//! Hard-block packing: `SB_RAM40_4K*`, `SB_MAC16`, and `SB_PLL40_*`.

use super::PackCtx;
use super::params::{
    classify_pll40, classify_ram40, encode_pll_feedback, encode_pllout_select,
    normalize_indexed_port, normalize_ram_init_hex, parse_u32_param,
};
use siloom_ir::{Cell, ConstBit, Netlist, PortDir, Signal};
use siloom_pack::PackError;

impl PackCtx<'_> {
    /// Pack an iCE40 hard block (`SB_RAM40_4K*`, `SB_MAC16`, or `SB_PLL40_*`).
    /// Returns `Ok(true)` if `kind` was handled, `Ok(false)` otherwise.
    pub(super) fn pack_hard_block(
        &mut self,
        netlist: &Netlist,
        cell: &Cell,
        kind: &str,
    ) -> Result<bool, PackError> {
        if let Some((neg_r, neg_w)) = classify_ram40(kind) {
            if !self.has_bel_kind("ICESTORM_RAM") {
                return Err(PackError::Failed(format!(
                    "device chipdb has no ICESTORM_RAM BELs for {kind} `{}`",
                    cell.hier_name
                )));
            }
            let ram_cid = self.out.add_cell(cell.hier_name.clone(), "ICESTORM_RAM");
            if neg_r {
                self.out.cells[ram_cid]
                    .params
                    .insert("NEG_CLK_R".into(), "1".into());
            }
            if neg_w {
                self.out.cells[ram_cid]
                    .params
                    .insert("NEG_CLK_W".into(), "1".into());
            }
            let read_mode = cell
                .params
                .get("READ_MODE")
                .map(|s| parse_u32_param(s, "READ_MODE"))
                .transpose()?
                .unwrap_or(0);
            let write_mode = cell
                .params
                .get("WRITE_MODE")
                .map(|s| parse_u32_param(s, "WRITE_MODE"))
                .transpose()?
                .unwrap_or(0);
            if read_mode > 3 || write_mode > 3 {
                return Err(PackError::Failed(format!(
                    "{kind} `{}` has self.out-of-range READ_MODE={read_mode}/WRITE_MODE={write_mode}",
                    cell.hier_name
                )));
            }
            self.out.cells[ram_cid]
                .params
                .insert("READ_MODE".into(), read_mode.to_string());
            self.out.cells[ram_cid]
                .params
                .insert("WRITE_MODE".into(), write_mode.to_string());

            for row in 0..16u8 {
                let key = format!("INIT_{row:X}");
                if let Some(raw) = cell.params.get(&key) {
                    let norm = normalize_ram_init_hex(raw, &key)?;
                    self.out.cells[ram_cid].params.insert(key, norm);
                }
            }

            for p in &cell.ports {
                let raw_name = netlist.interner.resolve(p.port);
                let norm_name = match raw_name {
                    "RCLKN" => "RCLK".to_owned(),
                    "WCLKN" => "WCLK".to_owned(),
                    other => normalize_indexed_port(other),
                };
                let nid = match p.signal {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                        self.const_net(false)?
                    }
                    Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                        self.const_net(true)?
                    }
                    Signal::Const(ConstBit::X | ConstBit::Z) if p.dir == PortDir::Input => {
                        self.const_net(false)?
                    }
                    _ => continue,
                };
                self.out.connect(ram_cid, &norm_name, p.dir, nid)?;
            }
        } else if kind == "SB_SPRAM256KA" {
            if !self.has_bel_kind("SB_SPRAM256KA") {
                return Err(PackError::Failed(format!(
                    "device chipdb has no SB_SPRAM256KA BELs for `{}`",
                    cell.hier_name
                )));
            }
            let sp_cid = self.out.add_cell(cell.hier_name.clone(), "SB_SPRAM256KA");
            for p in &cell.ports {
                let norm_name = normalize_indexed_port(netlist.interner.resolve(p.port));
                let nid = match p.signal {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                        self.const_net(false)?
                    }
                    Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                        self.const_net(true)?
                    }
                    Signal::Const(ConstBit::X | ConstBit::Z) if p.dir == PortDir::Input => {
                        self.const_net(false)?
                    }
                    _ => continue,
                };
                self.out.connect(sp_cid, &norm_name, p.dir, nid)?;
            }
        } else if kind == "SB_MAC16" {
            if !self.has_bel_kind("SB_MAC16") {
                return Err(PackError::Failed(format!(
                    "device chipdb has no SB_MAC16 BELs for `{}`",
                    cell.hier_name
                )));
            }
            let mac_cid = self.out.add_cell(cell.hier_name.clone(), "SB_MAC16");
            for (k, v) in &cell.params {
                let parsed = parse_u32_param(v, k)?;
                self.out.cells[mac_cid]
                    .params
                    .insert(k.clone(), parsed.to_string());
            }
            for p in &cell.ports {
                let raw_name = netlist.interner.resolve(p.port);
                if matches!(raw_name, "ACCUMCI" | "ACCUMCO" | "SIGNEXTIN" | "SIGNEXTOUT")
                    && matches!(p.signal, Signal::Net(_))
                {
                    return Err(PackError::Failed(format!(
                        "SB_MAC16 `{}` cascade port `{raw_name}` is not supported in chipdb fabric routing",
                        cell.hier_name
                    )));
                }
                let norm_name = normalize_indexed_port(raw_name);
                let nid = match p.signal {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                        self.const_net(false)?
                    }
                    Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                        self.const_net(true)?
                    }
                    Signal::Const(ConstBit::X | ConstBit::Z) if p.dir == PortDir::Input => {
                        self.const_net(false)?
                    }
                    _ => continue,
                };
                self.out.connect(mac_cid, &norm_name, p.dir, nid)?;
            }
        } else if matches!(kind, "SB_HFOSC" | "SB_LFOSC") {
            if !self.has_bel_kind(kind) {
                return Err(PackError::Failed(format!(
                    "device chipdb has no {kind} BELs for `{}`",
                    cell.hier_name
                )));
            }
            let osc_cid = self.out.add_cell(cell.hier_name.clone(), kind);
            if kind == "SB_HFOSC" {
                let div = cell
                    .params
                    .get("CLKHF_DIV")
                    .map(|s| parse_u32_param(s, "CLKHF_DIV"))
                    .transpose()?
                    .unwrap_or(0);
                if div > 3 {
                    return Err(PackError::Failed(format!(
                        "SB_HFOSC `{}` CLKHF_DIV={div} self.out of range (0..=3)",
                        cell.hier_name
                    )));
                }
                self.out.cells[osc_cid]
                    .params
                    .insert("CLKHF_DIV".into(), format!("0b{div:02b}"));
                if let Some(trim) = cell.params.get("TRIM_EN") {
                    let tv = parse_u32_param(trim, "TRIM_EN")?;
                    self.out.cells[osc_cid]
                        .params
                        .insert("TRIM_EN".into(), format!("0b{}", tv & 1));
                }
            }
            for p in &cell.ports {
                let pname = netlist.interner.resolve(p.port);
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
                self.out.connect(osc_cid, pname, p.dir, nid)?;
            }
        } else if let Some((plltype, is_pad)) = classify_pll40(kind) {
            if !self.has_bel_kind("ICESTORM_PLL") {
                return Err(PackError::Failed(format!(
                    "device chipdb has no unlocked ICESTORM_PLL BELs for {kind} `{}` (may be LOCKED in package `{}`)",
                    cell.hier_name, self.device.meta.package
                )));
            }
            let pll_cid = self.out.add_cell(cell.hier_name.clone(), "ICESTORM_PLL");
            let params = &mut self.out.cells[pll_cid].params;
            params.insert("PLLTYPE".into(), plltype.to_string());

            let fb = cell
                .params
                .get("FEEDBACK_PATH")
                .map(|s| encode_pll_feedback(s))
                .transpose()?
                .unwrap_or(1);
            params.insert("FEEDBACK_PATH".into(), fb.to_string());

            let sel_a = cell
                .params
                .get("PLLOUT_SELECT_PORTA")
                .or_else(|| cell.params.get("PLLOUT_SELECT"))
                .map(|s| encode_pllout_select(s, "PLLOUT_SELECT_A"))
                .transpose()?
                .unwrap_or(0);
            params.insert("PLLOUT_SELECT_A".into(), sel_a.to_string());

            let sel_b = cell
                .params
                .get("PLLOUT_SELECT_PORTB")
                .map(|s| encode_pllout_select(s, "PLLOUT_SELECT_B"))
                .transpose()?
                .unwrap_or(0);
            params.insert("PLLOUT_SELECT_B".into(), sel_b.to_string());

            let dyn_fb = cell
                .params
                .get("DELAY_ADJUSTMENT_MODE_FEEDBACK")
                .is_some_and(|v| v.trim().trim_matches('"') == "DYNAMIC");
            let dyn_rel = cell
                .params
                .get("DELAY_ADJUSTMENT_MODE_RELATIVE")
                .is_some_and(|v| v.trim().trim_matches('"') == "DYNAMIC");
            params.insert(
                "DELAY_ADJMODE_FB".into(),
                if dyn_fb { "1" } else { "0" }.into(),
            );
            params.insert(
                "DELAY_ADJMODE_REL".into(),
                if dyn_rel { "1" } else { "0" }.into(),
            );

            let fda_fb = if dyn_fb {
                15
            } else {
                cell.params
                    .get("FDA_FEEDBACK")
                    .map(|s| parse_u32_param(s, "FDA_FEEDBACK"))
                    .transpose()?
                    .unwrap_or(0)
            };
            let fda_rel = if dyn_rel {
                15
            } else {
                cell.params
                    .get("FDA_RELATIVE")
                    .map(|s| parse_u32_param(s, "FDA_RELATIVE"))
                    .transpose()?
                    .unwrap_or(0)
            };
            params.insert("FDA_FEEDBACK".into(), fda_fb.to_string());
            params.insert("FDA_RELATIVE".into(), fda_rel.to_string());

            for (dst_key, src_keys) in [
                ("DIVR", &["DIVR"][..]),
                ("DIVF", &["DIVF"][..]),
                ("DIVQ", &["DIVQ"][..]),
                ("FILTER_RANGE", &["FILTER_RANGE"][..]),
                ("SHIFTREG_DIV_MODE", &["SHIFTREG_DIV_MODE"][..]),
                (
                    "ENABLE_ICEGATE_PORTA",
                    &["ENABLE_ICEGATE_PORTA", "ENABLE_ICEGATE"][..],
                ),
                ("ENABLE_ICEGATE_PORTB", &["ENABLE_ICEGATE_PORTB"][..]),
                ("TEST_MODE", &["TEST_MODE"][..]),
            ] {
                if let Some(raw) = src_keys.iter().find_map(|k| cell.params.get(*k)) {
                    let v = parse_u32_param(raw, dst_key)?;
                    params.insert(dst_key.into(), v.to_string());
                }
            }

            if is_pad {
                let Some(Signal::Net(pad_net)) = netlist.port_signal(cell.id, "PACKAGEPIN") else {
                    return Err(PackError::Failed(format!(
                        "{kind} `{}` missing PACKAGEPIN top-port connection",
                        cell.hier_name
                    )));
                };
                let port_key = self
                    .top_port_net_to_key
                    .get(&pad_net)
                    .ok_or_else(|| {
                        PackError::Failed(format!(
                            "{kind} `{}` PACKAGEPIN is not connected to a top-level port",
                            cell.hier_name
                        ))
                    })?
                    .clone();
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!(
                        "missing PCF `set_io` for {kind} PACKAGEPIN `{port_key}`"
                    ))
                })?;
                let loc = self.device.pin_loc(pin_name)?;
                let io_bel = self.device.pin_bel(pin_name)?;
                let pll_bel = self.device.find_pll_bel_for_pad(loc).ok_or_else(|| {
                        PackError::Failed(format!(
                            "{kind} `{}` pin `{pin_name}` at {loc:?} does not match any unlocked PLL PAD site",
                            cell.hier_name
                        ))
                    })?;
                if !self.used_pad_bels.insert(io_bel) {
                    return Err(PackError::Failed(format!(
                        "pad BEL {io_bel:?} (pin `{pin_name}`) already occupied"
                    )));
                }
                if matches!(plltype, 4 | 6)
                    && let Some(meta) = self.device.extra_cell_meta.get(&pll_bel)
                    && let Some(b_loc) = meta.pllout_b
                    && let Some(&b_io_bel) = self.device.io_bel_at.get(&b_loc)
                    && !self.used_pad_bels.insert(b_io_bel)
                {
                    return Err(PackError::Failed(format!(
                        "PLLOUT_B pad BEL {b_io_bel:?} already occupied"
                    )));
                }
                let has_other_pad_users = netlist.nets[pad_net].users.iter().any(|u| {
                    !(u.cell == cell.id && netlist.interner.resolve(u.port) == "PACKAGEPIN")
                });
                if has_other_pad_users {
                    return Err(PackError::Failed(format!(
                        "{kind} `{}` PACKAGEPIN net `{port_key}` cannot also drive fabric sinks; use SB_PLL40_2_PAD Port A or SB_PLL40_CORE",
                        cell.hier_name
                    )));
                }
                self.matched_pcf_ports.insert(port_key.clone());
                self.handled_top_ports.insert(port_key);
                self.fixed_bels.insert(pll_cid, pll_bel);
                // Preserve PACKAGEPIN on pad_net (zero sinks, verified above) so STA can
                // propagate top-level `create_clock` constraints through PAD PLLs.
                self.out
                    .connect(pll_cid, "PACKAGEPIN", PortDir::Output, pad_net)?;
            }

            for p in &cell.ports {
                let raw_name = netlist.interner.resolve(p.port);
                if raw_name == "PACKAGEPIN" {
                    continue;
                }
                let mapped_name = match raw_name {
                    "PLLOUTCORE" | "PLLOUTCOREA" => "PLLOUT_A".to_owned(),
                    "PLLOUTGLOBAL" | "PLLOUTGLOBALA" => "PLLOUT_A_GLOBAL".to_owned(),
                    "PLLOUTCOREB" => "PLLOUT_B".to_owned(),
                    "PLLOUTGLOBALB" => "PLLOUT_B_GLOBAL".to_owned(),
                    other => normalize_indexed_port(other),
                };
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
                self.out.connect(pll_cid, &mapped_name, p.dir, nid)?;
            }
        } else {
            return Ok(false);
        }
        Ok(true)
    }
}
