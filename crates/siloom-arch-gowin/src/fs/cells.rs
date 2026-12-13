//! Gowin feature selections. Numbers index the pinned database's logicinfo
//! tables, not fuse coordinates. The tile tables resolve them to physical bits.
use super::{
    ConfigPin, Grid, Image, Layout, Result, Site, array, err, lookup, map, number, pads::Bank,
};
use crate::GowinDb;
use siloom_ir::Cell;
use siloom_physdb::LegalDesign;
use std::collections::BTreeMap;

#[derive(Default)]
struct Slice {
    alu: [bool; 2],
    carry: Option<i64>,
    regs: [Option<Vec<i64>>; 2],
}
impl Slice {
    fn features(self, layout: Layout, idx: usize) -> Vec<i64> {
        let mut ids = Vec::new();
        if self.regs.iter().all(Option::is_none) {
            ids.push(11);
        } // clock tied high
        for (i, reg) in self.regs.into_iter().enumerate() {
            if let Some(fields) = reg {
                ids.extend(fields);
            } else {
                ids.push(20 + i as i64);
            }
        }
        if layout.is_5a() {
            // GW5A removes the shared MODE=ALU field and assigns a mode per lane.
            for id in &mut ids {
                *id -= 1;
            }
            for (i, alu) in self.alu.iter().enumerate() {
                if *alu {
                    ids.push(25 + i as i64);
                }
            }
            if idx == 0 {
                ids.push(self.carry.unwrap_or(24));
            }
        } else if self.alu.contains(&true) {
            ids.push(1);
        }
        ids
    }
}

fn index(bel: &str) -> Result<usize> {
    bel.chars()
        .last()
        .and_then(|c| c.to_digit(10))
        .map(|n| n as usize)
        .ok_or_else(|| err(format!("bad BEL {bel}")))
}
fn param<'a>(cell: &'a Cell, key: &str, default: &'a str) -> &'a str {
    cell.params.get(key).map_or(default, String::as_str)
}

impl Grid<'_> {
    fn lut(&self, image: &mut Image, site: Site, i: usize, init: &str) -> Result<()> {
        if init.is_empty()
            || !init.bytes().all(|b| matches!(b, b'0' | b'1'))
            || (init.len() < 16 && !16usize.is_multiple_of(init.len()))
        {
            return Err(err("invalid LUT INIT"));
        }
        let flags = &self.tile(site)?.data["bels"][format!("LUT{i}").as_str()]["flags"];
        for (bit, b) in init.bytes().rev().cycle().take(16).enumerate() {
            if b == b'0' {
                self.set(
                    image,
                    site,
                    lookup(flags, bit).ok_or_else(|| err("missing LUT fuse"))?,
                )?;
            }
        }
        Ok(())
    }

    pub(super) fn place(
        &self,
        image: &mut Image,
        dev: &dyn GowinDb,
        design: &LegalDesign,
        pins: &[ConfigPin],
    ) -> Result<()> {
        let nl = &design.packed().netlist;
        let mut slices = BTreeMap::<(Site, usize), Slice>::new();
        let mut ios = BTreeMap::new();
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            if matches!(
                kind,
                "VCC" | "GND" | "BUFG" | "MUX2_LUT5" | "MUX2_LUT6" | "MUX2_LUT7" | "MUX2_LUT8"
            ) {
                continue;
            }
            let id = *design
                .pr()
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| err("unplaced cell"))?;
            let coord = dev
                .bel_coord(id)
                .ok_or_else(|| err("missing BEL coordinates"))?;
            let site = (usize::from(coord.x), usize::from(coord.y));
            let name = dev.bel_name(id);
            let tile = self.tile(site)?.data;
            match kind {
                "LUT1" | "LUT2" | "LUT3" | "LUT4" | "ALU" => {
                    let i = index(name)?;
                    if i < 6 || self.layout.is_5a() {
                        let slice = slices.entry((site, i / 2)).or_default();
                        slice.alu[i % 2] = kind == "ALU";
                        if i == 0 && kind == "ALU" {
                            slice.carry = Some(match param(cell, "CIN_NETTYPE", "") {
                                "VCC" => 21,
                                "GND" => 22,
                                _ => 24,
                            });
                        }
                    }
                    let raw = cell
                        .attrs
                        .get("RAW_ALU_LUT")
                        .or_else(|| cell.params.get("RAW_ALU_LUT"));
                    if kind == "ALU" && raw.is_none() {
                        let mode = param(cell, "ALU_MODE", "").to_ascii_uppercase();
                        let mode = mode.as_str();
                        let modes = &tile["bels"][name]["modes"];
                        let bits = if modes[mode].is_nil() {
                            let n = u16::from_str_radix(mode, 2).map_err(err)?;
                            &modes[n.to_string().as_str()]
                        } else {
                            &modes[mode]
                        };
                        self.set(image, site, bits)
                            .map_err(|_| err(format!("unknown {name} mode {mode}")))?;
                    } else {
                        let init = if kind == "ALU" {
                            raw.map(String::as_str).unwrap_or_default()
                        } else {
                            param(cell, "INIT", "")
                        };
                        self.lut(image, site, i, init)?;
                    }
                }
                "RAM16SDP4" if !self.layout.is_5a() => {
                    for i in 0..4 {
                        self.lut(image, site, i, param(cell, &format!("INIT_{i}"), "0"))?;
                        // CLS2 controls the shared write clock and active-low enable.
                        let features: &[i64] = if i == 2 { &[2, 7, 15, 12] } else { &[2] };
                        self.apply(image, site, &format!("CLS{i}"), features, None)?;
                    }
                }
                "DFF" | "DFFE" | "DFFN" | "DFFNE" | "DFFR" | "DFFRE" | "DFFNR" | "DFFNRE"
                | "DFFS" | "DFFSE" | "DFFNS" | "DFFNSE" | "DFFC" | "DFFCE" | "DFFNC" | "DFFNCE"
                | "DFFP" | "DFFPE" | "DFFNP" | "DFFNPE" => {
                    let i = index(name)?;
                    let mut fields = vec![
                        if siloom_ir::param::parse_int(
                            cell.attrs.get("LATCH").map_or("0", String::as_str),
                        )
                        .ok_or_else(|| err("invalid LATCH attribute"))?
                            != 0
                        {
                            4
                        } else {
                            3
                        },
                        if kind.contains('N') { 13 } else { 12 },
                    ];
                    if !kind.contains(['S', 'P']) {
                        fields.push(20 + (i % 2) as i64);
                    }
                    if kind.contains(['R', 'S', 'C', 'P']) {
                        fields.push(7);
                    }
                    if kind.contains(['C', 'P']) {
                        fields.push(5);
                    }
                    slices.entry((site, i / 2)).or_default().regs[i % 2] = Some(fields);
                }
                "GSR" => {
                    for (y, row) in self.tiles.iter().enumerate() {
                        for (x, t) in row.iter().enumerate() {
                            let Some(tables) = lookup(&self.db["shortval"], t.kind) else {
                                continue;
                            };
                            if !tables["GSR"].is_nil() {
                                self.apply(image, (x, y), "GSR", &[1], None)?;
                            }
                            if !tables["CFG"].is_nil() {
                                if self.layout.is_5a() {
                                    self.apply(image, (x, y), "CFG", &[3, 6, 8, 10, 15], None)?;
                                    let mut cfg = vec![21];
                                    if nl
                                        .cells_of_kind("PINCFG")
                                        .any(|c| c.params.contains_key("I2C"))
                                    {
                                        cfg.push(24);
                                    }
                                    self.apply(image, (x, y), "CFG", &cfg, None)?;
                                } else {
                                    self.apply(image, (x, y), "CFG", &[2, 5, 8, 9, 12], None)?;
                                }
                            }
                        }
                    }
                }
                "IBUF" | "OBUF" | "IOBUF" => {
                    ios.insert((site, name), (kind, cell));
                }
                "DHCEN" if self.layout == Layout::Gw2a18c => self.dhcen(image, site, name)?,
                "DLL" if self.layout == Layout::Gw2a18c => self.dll(image, site, cell)?,
                "DQS" if self.layout == Layout::Gw2a18c => self.dqs(image, site, cell)?,
                "OSER8" | "OSER8_MEM" | "IDES8_MEM" | "IOLOGIC_DUMMY"
                    if self.layout == Layout::Gw2a18c => {}
                "rPLL" => self.pll(image, site, cell)?,
                "PINCFG" if self.layout.is_5a() => {}
                "SDP" if !self.layout.is_5a() => self.sdp(image, site, cell, nl)?,
                _ => {
                    return Err(err(format!(
                        "unsupported {kind} at {site:?}; use --pnr-json"
                    )));
                }
            }
        }
        for &(site, lane) in &image.direct {
            let reg = slices
                .get_mut(&(site, lane / 2))
                .and_then(|s| s.regs[lane % 2].as_mut())
                .ok_or_else(|| err(format!("direct input without DFF{lane} at {site:?}")))?;
            reg.push(if lane.is_multiple_of(2) { 16 } else { 18 }); // REG0_SD / REG1_SD = 0
        }
        for ((site, idx), slice) in slices {
            self.apply(
                image,
                site,
                &format!("CLS{idx}"),
                &slice.features(self.layout, idx),
                None,
            )?;
        }
        if self.layout == Layout::Gw2a18c {
            self.serializers(image, dev, design)?;
        }
        self.io(image, ios, nl, pins)
    }

    fn dhcen(&self, image: &mut Image, (x, y): Site, name: &str) -> Result<()> {
        let idx = index(name)?;
        let meta = map(&self.db["extra_func"])?
            .iter()
            .find(|(k, _)| k[0].as_u64() == Some(y as u64) && k[1].as_u64() == Some(x as u64))
            .ok_or_else(|| err("missing DHCEN metadata"))?;
        let pip = &meta.1["dhcen"][idx]["pip"];
        let field = match pip[1].as_str() {
            Some("HCLK_IN0") => 25,
            Some("HCLK_IN1") => 27,
            Some("HCLK_IN2") => 26,
            Some("HCLK_IN3") => 28,
            Some("HCLK_BANK_OUT0") => 13,
            Some("HCLK_BANK_OUT1") => 14,
            _ => return Err(err("unknown DHCEN wire")),
        };
        for (r, row) in self.tiles.iter().enumerate() {
            for (c, tile) in row.iter().enumerate() {
                let edge = match pip[3].as_str() {
                    Some("T") => r == 0,
                    Some("B") => r + 1 == self.tiles.len(),
                    Some("L") => c == 0,
                    Some("R") => c + 1 == row.len(),
                    _ => return Err(err("invalid DHCEN edge")),
                };
                if edge
                    && lookup(&self.db["shortval"], tile.kind)
                        .is_some_and(|tables| !tables["HCLK"].is_nil())
                {
                    self.apply(image, (c, r), "HCLK", &[field], None)?;
                }
            }
        }
        Ok(())
    }

    fn sdp(
        &self,
        image: &mut Image,
        (x, y): Site,
        cell: &Cell,
        nl: &siloom_ir::Netlist,
    ) -> Result<()> {
        // Both ports share the byte-enable selection. The packer only
        // models symmetric SDP; reject any other layout at emission too.
        let width = |key| usize::from_str_radix(param(cell, key, ""), 2).map_err(err);
        let width_a = width("BIT_WIDTH_0")?;
        if width_a != width("BIT_WIDTH_1")? {
            return Err(err("asymmetric SDP port widths are unsupported"));
        }
        let mut features = vec![15, 16]; // GSR disabled, block enabled
        for port in 0..2 {
            let sel = param(cell, &format!("BLK_SEL_{port}"), "000");
            if sel.len() != 3 || !sel.bytes().all(|c| matches!(c, b'0' | b'1')) {
                return Err(err("bad BLK_SEL"));
            }
            for (i, b) in sel.bytes().rev().enumerate() {
                if b == b'0' {
                    features.push(6 + 4 * port + i as i64);
                }
            }
            let width = width_a;
            let field = match width {
                1 => 47,
                2 => 48,
                4 => 49,
                8 | 9 => 50,
                16 | 18 | 32 | 36 => {
                    if width >= 32 {
                        features.push(13 + port);
                    }
                    // Wide ports repurpose low address bits as byte enables.
                    if port == 0
                        && (0..width / 8).all(|i| {
                            nl.port_net(cell.id, &format!("ADA{i}")).is_some_and(|net| {
                                matches!(
                                    nl.nets[net].hier_name.as_str(),
                                    "$PACKER_GND" | "$PACKER_VCC"
                                )
                            })
                        })
                    {
                        features.extend([56, 58, 62, 64]);
                    }
                    continue;
                }
                _ => return Err(err(format!("unsupported SDP width {width}"))),
            };
            features.push(field + 4 * port);
        }
        match param(cell, "RESET_MODE", "SYNC")
            .to_ascii_uppercase()
            .as_str()
        {
            "SYNC" => {}
            "ASYNC" => features.push(17),
            _ => return Err(err("unsupported RESET_MODE")),
        }
        if siloom_ir::param::parse_int(param(cell, "READ_MODE", "0")) != Some(0) {
            return Err(err("registered SDP not supported"));
        }
        if cell.params.keys().any(|k| k.starts_with("INIT_RAM_")) {
            self.ram_init(image, (x, y), cell)?;
        }
        for col in x..x + 3 {
            self.apply(image, (col, y), "BSRAM_SDP", &features, None)?;
        }
        Ok(())
    }

    fn io(
        &self,
        image: &mut Image,
        mut used: BTreeMap<(Site, &str), (&str, &Cell)>,
        nl: &siloom_ir::Netlist,
        pins: &[ConfigPin],
    ) -> Result<()> {
        let mut banks = BTreeMap::<usize, Bank>::new();
        let mut sites = BTreeMap::new();
        for (y, row) in self.tiles.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                for (bel, _) in map(&tile.data["bels"])? {
                    if let Some(bank) = bel
                        .as_str()
                        .and_then(|s| s.strip_prefix("BANK"))
                        .and_then(|s| s.parse::<usize>().ok())
                    {
                        sites.insert(bank, (x, y));
                        banks.insert(bank, Bank::default());
                    }
                }
            }
        }
        let mut pads = Vec::new();
        for (key, cfg) in map(&self.db["io_cfg"])? {
            let loc = key.as_str().ok_or_else(|| err("bad IO name"))?;
            let pos = loc[3..loc.len() - 1].parse::<usize>().map_err(err)? - 1;
            let site = match &loc[2..3] {
                "T" => (pos, 0),
                "B" => (pos, self.tiles.len() - 1),
                "L" => (0, pos),
                "R" => (self.tiles[0].len() - 1, pos),
                _ => return Err(err(loc)),
            };
            let name = match loc.as_bytes().last() {
                Some(b'A') => "IOBA",
                Some(b'B') => "IOBB",
                _ => return Err(err(loc)),
            };
            let pin = &self.db["pin_bank"][loc];
            if pin.is_nil() && self.layout.is_5a() {
                continue;
            }
            let bank = number(pin)?;
            let pad = used.remove(&(site, name));
            if let Some((kind, cell)) = pad {
                if self.layout == Layout::Gw2a18c {
                    for function in array(cfg)? {
                        let function = function
                            .as_str()
                            .ok_or_else(|| err("bad configuration pin function"))?;
                        let required = match function {
                            "MCLK" | "MCS_N" | "MI" | "MO" => ConfigPin::Mspi,
                            "SSPI_CS_N" | "SI" | "SO" | "SCLK" => ConfigPin::Sspi,
                            "READY" => ConfigPin::Ready,
                            "DONE" => ConfigPin::Done,
                            "RECONFIG_N" | "TCK" | "TMS" | "TDO" | "TDI" => {
                                return Err(err(format!("{loc} is reserved for {function}")));
                            }
                            _ => continue,
                        };
                        if !pins.contains(&required) {
                            return Err(err(format!(
                                "{loc} ({function}) requires --config-gpio {}",
                                format!("{required:?}").to_ascii_lowercase()
                            )));
                        }
                    }
                }
                if let Some(side) = cell.params.get("DIFF") {
                    let bel = &self.tile(site)?.data["bels"][name];
                    let true_lvds = cell
                        .params
                        .get("DIFF_TYPE")
                        .is_some_and(|t| t.starts_with("TLVDS_"));
                    if bel["is_diff"].as_bool() != Some(true)
                        || bel["is_true_lvds"].as_bool() != Some(true_lvds)
                        || bel["is_diff_p"].as_bool() != Some(side == "P")
                    {
                        return Err(err(format!("invalid differential pad location {loc}")));
                    }
                }
                banks
                    .get_mut(&bank)
                    .ok_or_else(|| err("missing IO bank"))?
                    .add(self.layout, kind, cell)?;
            }
            pads.push((site, name, bank, pad, cfg));
        }
        if !used.is_empty() {
            return Err(err("unmapped IO site"));
        }
        for (bank, site) in sites {
            let ids = banks[&bank].features(self.layout);
            self.apply(image, site, "BANK", &ids, Some(bank))?;
            if self.layout.is_5a()
                && let Some(tables) = lookup(&self.db["longval"], self.tile(site)?.kind)
                && let Some(name) = ["IOBA", "IOBB"].into_iter().find(|&n| !tables[n].is_nil())
            {
                self.apply(image, site, name, &ids, None)?;
            }
        }
        for (site, name, bank, pad, cfg) in pads {
            let state = banks.get(&bank).ok_or_else(|| err("missing bank"))?;
            if let Layout::Gw5a25a(defaults) = self.layout {
                let ids = state.gw5_pad(defaults, pad, cfg)?;
                let offset = &self.tile(site)?.data["bels"][name]["fuse_cell_offset"];
                let site = if offset.is_nil() {
                    site
                } else {
                    (site.0 + number(&offset[1])?, site.1 + number(&offset[0])?)
                };
                let name = if site == (91, 2) && name == "IOBB" {
                    "IOBA"
                } else {
                    name
                };
                self.apply(image, site, name, &ids, None)?;
                continue;
            }
            let ids = match pad {
                Some((kind, cell)) => {
                    let oen = cell.params.contains_key("NET_OEN")
                        || cell
                            .ports
                            .iter()
                            .any(|p| nl.interner.resolve(p.port) == "OEN");
                    state.pad(self.layout, kind, name, cell, oen)?
                }
                None => state.base().to_vec(),
            };
            self.apply(image, site, name, &ids, None)?;
        }
        Ok(())
    }
}
