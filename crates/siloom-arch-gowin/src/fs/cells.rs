//! Gowin feature selections. Numbers index the pinned database's logicinfo
//! tables, not fuse coordinates. The tile tables resolve them to physical bits.
use super::adc::Bus;
use super::attrs::{self, Features};
use super::{
    ConfigPin, Grid, Image, Layout, Result, Site, array, err, lookup, map, number, pads::Bank,
    pads5a::Pad,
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
/// Decode an ADC input as the packer writes it, `<bus>/X<x>Y<y>`.
fn adc_source(source: &str) -> Result<(Site, Bus)> {
    let parse = || {
        let (bus, site) = source.split_once("/X")?;
        let (x, y) = site.split_once('Y')?;
        let bus = match bus {
            "0" => Bus::Left,
            "1" => Bus::Right,
            "2" => Bus::Dynamic,
            _ => return None,
        };
        Some(((x.parse().ok()?, y.parse().ok()?), bus))
    };
    parse().ok_or_else(|| err(format!("bad ADC input {source}")))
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
        let mut adc_pads: Vec<(Site, Bus)> = Vec::new();
        // The route from this input goes through the HCLK-to-global mux.
        let hclk = |cell: &Cell| {
            nl.port_net(cell.id, "O")
                .and_then(|net| design.pr().net_pips.get(&net))
                .is_some_and(|pips| pips.iter().any(|&p| dev.pip_name(p).contains("HCLK_GCLK")))
        };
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
                "RAM16SDP4" => {
                    for i in 0..4 {
                        self.lut(image, site, i, param(cell, &format!("INIT_{i}"), "0"))?;
                        // CLS2 controls the shared write clock and active-low enable.
                        let mut features = match i {
                            2 => vec![2, 7, 15, 12],
                            _ => vec![2],
                        };
                        if self.layout.is_5a() {
                            features.iter_mut().for_each(|id| *id -= 1);
                            if i == 0 {
                                features.push(24);
                            }
                        }
                        self.apply(image, site, &format!("CLS{i}"), &features, None)?;
                    }
                }
                "OSCA" => {
                    let mut f = Features::new(self.db, &attrs::OSC)?;
                    let divider =
                        u64::from_str_radix(param(cell, "FREQ_DIV", "1100100"), 2).map_err(err)?;
                    f.require("MCLKCIB", divider, u64::MAX)?;
                    f.set("MCLKCIB_EN", "ENABLE")?;
                    self.apply(image, site, "OSC", &f.ids, None)?;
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
                "IBUF" if param(cell, "DIFF_TYPE", "") == "TLVDS_IBUF_ADC" => {
                    if param(cell, "DIFF", "") == "P" {
                        adc_pads.push((site, Bus::Dynamic));
                    }
                }
                "IBUF" | "OBUF" | "IOBUF" | "TBUF" => {
                    ios.insert(
                        (site, name),
                        Pad {
                            kind,
                            cell,
                            enable: cell.params.contains_key("NET_OEN")
                                || nl.port_signal(cell.id, "OEN").is_some(),
                            enable_from_logic: false,
                            hclk: hclk(cell),
                        },
                    );
                }
                "DHCEN" if self.layout == Layout::Gw2a18c => self.dhcen(image, site, name)?,
                "DLL" if self.layout == Layout::Gw2a18c => self.dll(image, site, cell)?,
                "DQS" if self.layout == Layout::Gw2a18c => self.dqs(image, site, cell)?,
                "OSER8" | "OSER8_MEM" | "IDES8_MEM" | "IOLOGIC_DUMMY"
                    if self.layout == Layout::Gw2a18c => {}
                "rPLL" => self.pll(image, site, cell)?,
                "PLLA" if self.layout.is_5a() => self.plla(image, site, cell)?,
                "MULT12X12" | "MULTADDALU12X12" | "MULTALU27X18" => {
                    self.dsp5a(image, site, kind, index(name)?, cell)?;
                }
                k if self.layout.is_5a()
                    && (k == "IOLOGIC_DUMMY" || crate::arch::is_gowin_iologic(k)) => {}
                "DCS" if self.layout.is_5a() => self.dcs(image, site, index(name)?, cell)?,
                "ADC" => {
                    self.adc(image, site, cell)?;
                    for (key, source) in &cell.attrs {
                        if key.starts_with("ADC_IO_") {
                            adc_pads.push(adc_source(source)?);
                        }
                    }
                }
                "CLKDIV" if self.layout.is_5a() => {
                    let divider = match crate::arch::clkdiv_ratio(&cell.params) {
                        Some((1, n)) => n.to_string(),
                        Some(_) => "3.5".to_owned(),
                        None => return Err(err("bad CLKDIV DIV_MODE")),
                    };
                    let mut f = Features::new(self.db, &attrs::HCLK)?;
                    f.set(&format!("HCLKDIV{}_DIV", index(name)?), &divider)?;
                    self.apply(image, site, "HCLK", &f.ids, None)?;
                }
                "PINCFG" if self.layout.is_5a() => {}
                "SP" | "SDP" | "DP" | "ROM" => self.bsram(image, site, kind, cell, nl)?,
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
        if let Layout::Gw5a25a(defaults) = self.layout {
            self.gearboxes(image, dev, design)?;
            for (site, letter) in super::gearbox::enables_from_logic(dev, design)? {
                for (name, pad) in ios
                    .iter_mut()
                    .filter_map(|((s, n), p)| (*s == site).then_some((*n, p)))
                {
                    // A differential pair takes the enable from its first pad.
                    let differential = pad.cell.params.contains_key("DIFF");
                    pad.enable_from_logic |=
                        name.ends_with(letter) || (differential && letter == 'A');
                }
            }
            return self.pads5a(image, defaults, ios, adc_pads);
        }
        self.io(image, ios, pins)
    }

    fn dcs(&self, image: &mut Image, (x, y): Site, index: usize, cell: &Cell) -> Result<()> {
        let (_, functions) = map(&self.db["extra_func"])?
            .iter()
            .find(|(k, _)| k[0].as_u64() == Some(y as u64) && k[1].as_u64() == Some(x as u64))
            .ok_or_else(|| err("missing DCS metadata"))?;
        let spine: usize = lookup(&functions["dcs"], index)
            .and_then(|dcs| dcs["clkout"].as_str()?.strip_prefix("SPINE")?.parse().ok())
            .ok_or_else(|| err("missing DCS spine"))?;
        let quarter = spine / 8;
        let mode = cell.attrs.get("DCS_MODE").map_or("RISING", String::as_str);
        let mut f = Features::new(self.db, &attrs::DCS)?;
        f.set(&(quarter + 1).to_string(), mode)?;
        let table = format!("DCS{}", spine % 8);
        for (y, row) in self.tiles.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                if lookup(&self.db["longfuses"], tile.kind)
                    .is_some_and(|tables| !tables[table.as_str()].is_nil())
                {
                    self.apply(image, (x, y), &table, &f.ids, None)?;
                }
            }
        }
        Ok(())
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

    fn io(
        &self,
        image: &mut Image,
        mut used: BTreeMap<(Site, &str), Pad>,
        pins: &[ConfigPin],
    ) -> Result<()> {
        let sites = self.bank_sites()?;
        let mut banks: BTreeMap<usize, Bank> =
            sites.keys().map(|&b| (b, Bank::default())).collect();
        let mut pads = Vec::new();
        for (loc, site, name, cfg) in self.io_sites()? {
            let bank = number(&self.db["pin_bank"][loc])?;
            let pad = used.remove(&(site, name));
            if let Some(Pad { kind, cell, .. }) = pad {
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
                self.check_pair(loc, site, name, cell)?;
                banks
                    .get_mut(&bank)
                    .ok_or_else(|| err("missing IO bank"))?
                    .add(self.layout, kind, cell)?;
            }
            pads.push((site, name, bank, pad));
        }
        if !used.is_empty() {
            return Err(err("unmapped IO site"));
        }
        for (bank, site) in sites {
            let ids = banks[&bank].features();
            self.apply(image, site, "BANK", &ids, Some(bank))?;
        }
        for (site, name, bank, pad) in pads {
            let state = banks.get(&bank).ok_or_else(|| err("missing bank"))?;
            let ids = match pad {
                Some(p) => state.pad(self.layout, p.kind, name, p.cell, p.enable)?,
                None => state.base().to_vec(),
            };
            self.apply(image, site, name, &ids, None)?;
        }
        Ok(())
    }
}
