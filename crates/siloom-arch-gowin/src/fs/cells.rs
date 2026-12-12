//! GW1N-9C feature selections. Numbers index the pinned database's logicinfo
//! tables, not fuse coordinates. The tile tables resolve them to physical bits.
use super::{Grid, Image, Result, Site, err, lookup, map, number};
use crate::GowinDb;
use siloom_ir::Cell;
use siloom_physdb::LegalDesign;
use std::collections::BTreeMap;

#[derive(Default)]
struct Slice {
    alu: bool,
    regs: [Option<Vec<i64>>; 2],
}
impl Slice {
    fn features(self) -> Vec<i64> {
        let mut ids = Vec::new();
        if self.alu {
            ids.push(1);
        }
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
                    if i < 6 {
                        slices.entry((site, i / 2)).or_default().alu |= kind == "ALU";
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
                            if matches!(t.kind, 50 | 83) {
                                self.apply(image, (x, y), "GSR", &[1], None)?;
                            }
                            if matches!(t.kind, 50 | 51) {
                                self.apply(image, (x, y), "CFG", &[2, 5, 8, 9, 12], None)?;
                            }
                        }
                    }
                }
                "IBUF" | "OBUF" => {
                    if !cell.params.is_empty() {
                        return Err(err(format!(
                            "unsupported {kind} mode at {site:?}: {:?}",
                            cell.params.keys()
                        )));
                    }
                    ios.insert((site, name), (kind, cell));
                }
                "rPLL" => self.pll(image, site, cell)?,
                "SDP" => self.sdp(image, site, cell)?,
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
            self.apply(image, site, &format!("CLS{idx}"), &slice.features(), None)?;
        }
        self.io(image, ios)
    }

    fn sdp(&self, image: &mut Image, (x, y): Site, cell: &Cell) -> Result<()> {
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
            let width = usize::from_str_radix(param(cell, &format!("BIT_WIDTH_{port}"), ""), 2)
                .map_err(err)?;
            let field = match width {
                1 => 47,
                2 => 48,
                4 => 49,
                8 | 9 => 50,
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
        if param(cell, "READ_MODE", "0") != "0" {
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

    fn io(&self, image: &mut Image, mut used: BTreeMap<(Site, &str), (&str, &Cell)>) -> Result<()> {
        let mut banks = [None; 4];
        let mut pads = Vec::new();
        for (key, _) in map(&self.db["io_cfg"])? {
            let loc = key.as_str().ok_or_else(|| err("bad IO name"))?;
            let pos = loc[3..loc.len() - 1].parse::<usize>().map_err(err)? - 1;
            let site = match &loc[2..3] {
                "T" => (pos, 0),
                "B" => (pos, 28),
                "L" => (0, pos),
                "R" => (46, pos),
                _ => return Err(err(loc)),
            };
            let name = match loc.as_bytes().last() {
                Some(b'A') => "IOBA",
                Some(b'B') => "IOBB",
                _ => return Err(err(loc)),
            };
            let bank = number(&self.db["pin_bank"][loc])?;
            let pad = used.remove(&(site, name));
            if let Some((kind, cell)) = pad {
                let voltage = match cell.attrs.get("IO_TYPE").map(String::as_str) {
                    None => None,
                    Some("LVCMOS12") => Some(7),
                    Some("LVCMOS15") => Some(8),
                    Some("LVCMOS18") => Some(9),
                    Some("LVCMOS25") => Some(10),
                    Some("LVCMOS33") => Some(11),
                    Some(other) => return Err(err(other)),
                };
                let (v, outputs) = banks[bank].get_or_insert((None, false));
                if voltage.is_some() && v.is_some() && voltage != *v {
                    return Err(err("conflicting IO_TYPE"));
                }
                *v = voltage.or(*v);
                *outputs |= kind == "OBUF";
            }
            pads.push((site, name, bank, pad));
        }
        if !used.is_empty() {
            return Err(err("unmapped IO site"));
        }
        let features = banks.map(|bank| {
            let (standard, outputs) = bank.unwrap_or((Some(9), true));
            let standard = standard.unwrap_or(7);
            [standard, if outputs { standard + 57 } else { 64 }]
        });
        for (bank, site) in [(0, 0), (46, 0), (46, 28), (0, 28)].into_iter().enumerate() {
            self.apply(image, site, "BANK", &features[bank], Some(bank))?;
        }
        for (site, name, bank, pad) in pads {
            let mut ids = features[bank].to_vec();
            if let Some((kind, cell)) = pad {
                if kind == "IBUF" {
                    ids.extend([46, 56, 60, 63, 88]);
                } else {
                    ids.extend([42, 56, 73, 87]);
                }
                for (key, value) in &cell.attrs {
                    match (key.as_str(), value.as_str()) {
                        (
                            "IO_TYPE" | "BEL" | "LOC" | "src" | "module_not_derived" | "hdlname"
                            | "keep",
                            _,
                        )
                        | ("PULL_MODE", "UP") => {}
                        ("PULL_MODE", "NONE") => ids.push(45),
                        ("PULL_MODE", "DOWN") => ids.push(43),
                        ("PULL_MODE", "KEEPER") => ids.push(44),
                        ("DRIVE", "8") if kind == "OBUF" => ids.push(50),
                        _ => return Err(err(format!("unsupported {kind} {key}={value}"))),
                    }
                }
            }
            self.apply(image, site, name, &ids, None)?;
        }
        Ok(())
    }
}
