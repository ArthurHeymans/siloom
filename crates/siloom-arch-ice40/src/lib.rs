//! Lattice iCE40 architecture support (`iCE40UP5K-SG48` / MCH2022 badge):
//! - Strict line-numbered IceStorm `chipdb-5k.txt` parser implementing [`DeviceView`].
//! - Strict `.pcf` constraint parser (`set_io`).
//! - `Ice40Arch` (with shared tile `CLK`/`CEN`/`SR`/`NegClk` legality),
//!   `Ice40Packer` (`SB_LUT4` constant folding, `SB_DFF*` lowering, constant
//!   materialization, top-level `SB_IO`), and `Ice40Emitter` (UP5K defaults +
//!   full `0/1` mux-bit conflict checking).

use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, EmitError, PackError, Packer};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PackedDesign, PipId, PlacedRouted,
    TileCoord, WireId,
};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;
use thiserror::Error;

/// Exact iCE40 LUT4 truth-table bit permutation (matches IceStorm & nextpnr).
const LUT_PERM: [usize; 16] = [4, 14, 15, 5, 6, 16, 17, 7, 3, 13, 12, 2, 1, 11, 10, 0];

#[derive(Debug, Error)]
pub enum Ice40Error {
    #[error("malformed chipdb line {line}: {msg}")]
    ChipDbParse { line: usize, msg: String },
    #[error("package `{0}` not found in chipdb")]
    UnknownPackage(String),
    #[error("PCF parse error on line {line}: {msg}")]
    PcfParse { line: usize, msg: String },
    #[error("pin `{pin}` in PCF not found in package `{pkg}`")]
    UnknownPin { pin: String, pkg: String },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TileKind {
    Empty,
    Logic,
    Io,
    RamB,
    RamT,
    Dsp0,
    Dsp1,
    Dsp2,
    Dsp3,
    IpCon,
}

impl TileKind {
    fn asc_header(self) -> Option<&'static str> {
        match self {
            Self::Empty => None,
            Self::Logic => Some(".logic_tile"),
            Self::Io => Some(".io_tile"),
            Self::RamB => Some(".ramb_tile"),
            Self::RamT => Some(".ramt_tile"),
            Self::Dsp0 => Some(".dsp0_tile"),
            Self::Dsp1 => Some(".dsp1_tile"),
            Self::Dsp2 => Some(".dsp2_tile"),
            Self::Dsp3 => Some(".dsp3_tile"),
            Self::IpCon => Some(".ipcon_tile"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CBit {
    pub row: u8,
    pub col: u8,
}

#[derive(Debug, Clone)]
pub struct TileBitsDesc {
    pub cols: usize,
    pub rows: usize,
    pub entries: HashMap<String, Vec<CBit>>,
}

#[derive(Debug, Clone)]
pub struct Ice40Bel {
    pub id: BelId,
    pub kind: String,
    pub coord: TileCoord,
    pub z: u8,
    pub pins: BTreeMap<String, WireId>,
}

#[derive(Debug, Clone)]
pub struct Ice40Pip {
    pub src: WireId,
    pub dst: WireId,
    pub delay: DelayPair,
    pub tile: TileCoord,
    pub switch_id: u32,
    pub cbits: Vec<CBit>,
    /// Full bit pattern (`bit k` = required `0`/`1` value of `cbits[k]`).
    pub pattern: u32,
}

#[derive(Debug, Clone)]
pub struct ExtraBit {
    pub name: String,
    pub bank: u8,
    pub addr_x: u16,
    pub addr_y: u16,
}

#[derive(Debug, Clone)]
pub struct Ice40Device {
    pub meta: DeviceMeta,
    pub device_code: String,
    pub tiles: Vec<TileKind>, // [y * width + x]
    pub tile_bits: HashMap<TileKind, TileBitsDesc>,
    pub bels: Vec<Ice40Bel>,
    /// `(x, y, z)` -> `SB_IO` BEL ID.
    pub io_bel_at: HashMap<(u16, u16, u8), BelId>,
    /// Package name -> pin name -> `(x, y, z)`.
    pub packages: HashMap<String, HashMap<String, (u16, u16, u8)>>,
    /// `(iox, ioy, ioz)` -> `(ierx, iery, ierz)`.
    pub ieren: HashMap<(u16, u16, u8), (u16, u16, u8)>,
    /// `.gbufin`: `(x, y)` -> global network index `0..7`.
    pub gbufin: HashMap<(u16, u16), u8>,
    /// `.gbufpin`: `(x, y, z)` -> global network index `0..7`.
    pub gbufpin: HashMap<(u16, u16, u8), u8>,
    /// `.colbuf`: `(tile_x, tile_y)` -> `(colbuf_x, colbuf_y)`.
    pub colbuf: HashMap<(u16, u16), (u16, u16)>,
    /// `.extra_bits` entries.
    pub extra_bits: Vec<ExtraBit>,
    pub wire_coords: Vec<TileCoord>,
    pub wire_downhill: Vec<Vec<PipId>>,
    pub pips: Vec<Ice40Pip>,
}

fn parse_u8(tok: &str, line: usize, ctx: &str) -> Result<u8, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid u8 for {ctx}: `{tok}`"),
    })
}

fn parse_u16(tok: &str, line: usize, ctx: &str) -> Result<u16, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid u16 for {ctx}: `{tok}`"),
    })
}

fn parse_u32(tok: &str, line: usize, ctx: &str) -> Result<u32, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid u32 for {ctx}: `{tok}`"),
    })
}

fn parse_usize(tok: &str, line: usize, ctx: &str) -> Result<usize, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid usize for {ctx}: `{tok}`"),
    })
}

fn parse_cbit(tok: &str, line: usize) -> Result<CBit, Ice40Error> {
    let rest = tok.strip_prefix('B').ok_or_else(|| Ice40Error::ChipDbParse {
        line,
        msg: format!("expected B<row>[<col>], got `{tok}`"),
    })?;
    let (row_s, col_rest) = rest.split_once('[').ok_or_else(|| Ice40Error::ChipDbParse {
        line,
        msg: format!("missing `[` in cbit `{tok}`"),
    })?;
    let col_s = col_rest
        .strip_suffix(']')
        .ok_or_else(|| Ice40Error::ChipDbParse {
            line,
            msg: format!("missing `]` in cbit `{tok}`"),
        })?;
    Ok(CBit {
        row: parse_u8(row_s, line, "cbit row")?,
        col: parse_u8(col_s, line, "cbit col")?,
    })
}

impl Ice40Device {
    /// Strictly parse an IceStorm `chipdb-*.txt` file (e.g. `chipdb-5k.txt`).
    pub fn from_icestorm_chipdb(src: &str, package: &str) -> Result<Self, Ice40Error> {
        let mut device_code = String::new();
        let mut width: u16 = 0;
        let mut height: u16 = 0;
        let mut tiles: Vec<TileKind> = Vec::new();
        let mut tile_bits: HashMap<TileKind, TileBitsDesc> = HashMap::new();
        let mut packages: HashMap<String, HashMap<String, (u16, u16, u8)>> = HashMap::new();
        let mut ieren: HashMap<(u16, u16, u8), (u16, u16, u8)> = HashMap::new();
        let mut gbufin: HashMap<(u16, u16), u8> = HashMap::new();
        let mut gbufpin: HashMap<(u16, u16, u8), u8> = HashMap::new();
        let mut colbuf: HashMap<(u16, u16), (u16, u16)> = HashMap::new();
        let mut extra_bits: Vec<ExtraBit> = Vec::new();
        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_coord_set: Vec<bool> = Vec::new();
        let mut wire_downhill: Vec<Vec<PipId>> = Vec::new();
        let mut pips: Vec<Ice40Pip> = Vec::new();
        let mut next_switch_id: u32 = 0;

        let mut named_tile_wires: HashMap<(u16, u16, String), WireId> = HashMap::new();

        enum Section {
            None,
            Pins(String),
            TileBits(TileKind),
            Ieren,
            Gbufin,
            Gbufpin,
            Colbuf,
            ExtraBits,
            Net(WireId),
            Switch {
                tile: TileCoord,
                dst: WireId,
                switch_id: u32,
                cbits: Vec<CBit>,
                is_buffer: bool,
            },
        }
        let mut sec = Section::None;

        for (idx, raw_line) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            if line.starts_with('.') {
                let toks: Vec<&str> = line.split_whitespace().collect();
                sec = Section::None;
                match toks[0] {
                    ".device" => {
                        if toks.len() < 5 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: "expected .device <name> <w> <h> <num_wires>".into(),
                            });
                        }
                        device_code = toks[1].to_owned();
                        width = parse_u16(toks[2], line_no, "width")?;
                        height = parse_u16(toks[3], line_no, "height")?;
                        let num_wires = parse_usize(toks[4], line_no, "num_wires")?;
                        tiles = vec![TileKind::Empty; width as usize * height as usize];
                        wire_coords = vec![TileCoord { x: 0, y: 0 }; num_wires];
                        wire_coord_set = vec![false; num_wires];
                        wire_downhill = vec![Vec::new(); num_wires];
                    }
                    ".pins" => {
                        if toks.len() < 2 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: "expected .pins <package>".into(),
                            });
                        }
                        let pkg = toks[1].to_owned();
                        packages.entry(pkg.clone()).or_default();
                        sec = Section::Pins(pkg);
                    }
                    ".logic_tile" | ".io_tile" | ".ramb_tile" | ".ramt_tile" | ".dsp0_tile"
                    | ".dsp1_tile" | ".dsp2_tile" | ".dsp3_tile" | ".ipcon_tile" => {
                        if toks.len() < 3 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("expected {} <x> <y>", toks[0]),
                            });
                        }
                        let x = parse_u16(toks[1], line_no, "tile x")?;
                        let y = parse_u16(toks[2], line_no, "tile y")?;
                        if x >= width || y >= height {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("tile ({x}, {y}) out of bounds ({width}x{height})"),
                            });
                        }
                        let kind = match toks[0] {
                            ".logic_tile" => TileKind::Logic,
                            ".io_tile" => TileKind::Io,
                            ".ramb_tile" => TileKind::RamB,
                            ".ramt_tile" => TileKind::RamT,
                            ".dsp0_tile" => TileKind::Dsp0,
                            ".dsp1_tile" => TileKind::Dsp1,
                            ".dsp2_tile" => TileKind::Dsp2,
                            ".dsp3_tile" => TileKind::Dsp3,
                            ".ipcon_tile" => TileKind::IpCon,
                            _ => TileKind::Empty,
                        };
                        tiles[y as usize * width as usize + x as usize] = kind;
                    }
                    ".logic_tile_bits" | ".io_tile_bits" | ".ramb_tile_bits"
                    | ".ramt_tile_bits" | ".dsp0_tile_bits" | ".dsp1_tile_bits"
                    | ".dsp2_tile_bits" | ".dsp3_tile_bits" | ".ipcon_tile_bits" => {
                        if toks.len() < 3 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("expected {} <cols> <rows>", toks[0]),
                            });
                        }
                        let cols = parse_usize(toks[1], line_no, "tile cols")?;
                        let rows = parse_usize(toks[2], line_no, "tile rows")?;
                        let kind = match toks[0] {
                            ".logic_tile_bits" => TileKind::Logic,
                            ".io_tile_bits" => TileKind::Io,
                            ".ramb_tile_bits" => TileKind::RamB,
                            ".ramt_tile_bits" => TileKind::RamT,
                            ".dsp0_tile_bits" => TileKind::Dsp0,
                            ".dsp1_tile_bits" => TileKind::Dsp1,
                            ".dsp2_tile_bits" => TileKind::Dsp2,
                            ".dsp3_tile_bits" => TileKind::Dsp3,
                            ".ipcon_tile_bits" => TileKind::IpCon,
                            _ => TileKind::Empty,
                        };
                        tile_bits.insert(
                            kind,
                            TileBitsDesc {
                                cols,
                                rows,
                                entries: HashMap::new(),
                            },
                        );
                        sec = Section::TileBits(kind);
                    }
                    ".ieren" => sec = Section::Ieren,
                    ".gbufin" => sec = Section::Gbufin,
                    ".gbufpin" => sec = Section::Gbufpin,
                    ".colbuf" => sec = Section::Colbuf,
                    ".extra_bits" => sec = Section::ExtraBits,
                    ".net" => {
                        if toks.len() < 2 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: "expected .net <wire_id>".into(),
                            });
                        }
                        let wid = parse_u32(toks[1], line_no, "net wire_id")?;
                        if (wid as usize) >= wire_coords.len() {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("wire_id {wid} >= {}", wire_coords.len()),
                            });
                        }
                        sec = Section::Net(WireId(wid));
                    }
                    ".buffer" | ".routing" => {
                        if toks.len() < 4 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("expected {} <x> <y> <dst> [cbits...]", toks[0]),
                            });
                        }
                        let x = parse_u16(toks[1], line_no, "switch x")?;
                        let y = parse_u16(toks[2], line_no, "switch y")?;
                        let dst = parse_u32(toks[3], line_no, "switch dst")?;
                        if x >= width || y >= height {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("switch tile ({x}, {y}) out of bounds"),
                            });
                        }
                        if (dst as usize) >= wire_coords.len() {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("switch dst wire {dst} out of bounds"),
                            });
                        }
                        let mut cbits = Vec::with_capacity(toks.len() - 4);
                        for &ct in &toks[4..] {
                            cbits.push(parse_cbit(ct, line_no)?);
                        }
                        if cbits.len() > 32 {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!("switch has {} cbits (>32)", cbits.len()),
                            });
                        }
                        let switch_id = next_switch_id;
                        next_switch_id += 1;
                        sec = Section::Switch {
                            tile: TileCoord { x, y },
                            dst: WireId(dst),
                            switch_id,
                            cbits,
                            is_buffer: toks[0] == ".buffer",
                        };
                    }
                    _ => {}
                }
                continue;
            }

            match &mut sec {
                Section::None => {}
                Section::Pins(pkg) => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() < 4 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected <pin> <x> <y> <z>".into(),
                        });
                    }
                    let pin = toks[0].to_owned();
                    let x = parse_u16(toks[1], line_no, "pin x")?;
                    let y = parse_u16(toks[2], line_no, "pin y")?;
                    let z = parse_u8(toks[3], line_no, "pin z")?;
                    packages.get_mut(pkg).unwrap().insert(pin, (x, y, z));
                }
                Section::TileBits(kind) => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() < 2 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected <entry> <cbit...>".into(),
                        });
                    }
                    let name = toks[0].to_owned();
                    let mut cbits = Vec::with_capacity(toks.len() - 1);
                    for &ct in &toks[1..] {
                        cbits.push(parse_cbit(ct, line_no)?);
                    }
                    tile_bits
                        .get_mut(kind)
                        .unwrap()
                        .entries
                        .insert(name, cbits);
                }
                Section::Ieren => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() < 6 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected 6 fields in .ieren".into(),
                        });
                    }
                    let iox = parse_u16(toks[0], line_no, "iox")?;
                    let ioy = parse_u16(toks[1], line_no, "ioy")?;
                    let ioz = parse_u8(toks[2], line_no, "ioz")?;
                    let ierx = parse_u16(toks[3], line_no, "ierx")?;
                    let iery = parse_u16(toks[4], line_no, "iery")?;
                    let ierz = parse_u8(toks[5], line_no, "ierz")?;
                    ieren.insert((iox, ioy, ioz), (ierx, iery, ierz));
                }
                Section::Gbufin => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() >= 3 {
                        let x = parse_u16(toks[0], line_no, "gbufin x")?;
                        let y = parse_u16(toks[1], line_no, "gbufin y")?;
                        let glb = parse_u8(toks[2], line_no, "gbufin glb")?;
                        gbufin.insert((x, y), glb);
                    }
                }
                Section::Gbufpin => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() >= 4 {
                        let x = parse_u16(toks[0], line_no, "gbufpin x")?;
                        let y = parse_u16(toks[1], line_no, "gbufpin y")?;
                        let z = parse_u8(toks[2], line_no, "gbufpin z")?;
                        let glb = parse_u8(toks[3], line_no, "gbufpin glb")?;
                        gbufpin.insert((x, y, z), glb);
                    }
                }
                Section::Colbuf => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() >= 4 {
                        let cx = parse_u16(toks[0], line_no, "colbuf cx")?;
                        let cy = parse_u16(toks[1], line_no, "colbuf cy")?;
                        let tx = parse_u16(toks[2], line_no, "colbuf tx")?;
                        let ty = parse_u16(toks[3], line_no, "colbuf ty")?;
                        colbuf.insert((tx, ty), (cx, cy));
                    }
                }
                Section::ExtraBits => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() >= 4 {
                        extra_bits.push(ExtraBit {
                            name: toks[0].to_owned(),
                            bank: parse_u8(toks[1], line_no, "extra_bit bank")?,
                            addr_x: parse_u16(toks[2], line_no, "extra_bit x")?,
                            addr_y: parse_u16(toks[3], line_no, "extra_bit y")?,
                        });
                    }
                }
                Section::Net(wid) => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() >= 3 {
                        let x = parse_u16(toks[0], line_no, "net seg x")?;
                        let y = parse_u16(toks[1], line_no, "net seg y")?;
                        let wname = toks[2];
                        let widx = wid.0 as usize;
                        if !wire_coord_set[widx] {
                            wire_coords[widx] = TileCoord { x, y };
                            wire_coord_set[widx] = true;
                        }
                        if wname.starts_with("lutff_") || wname.starts_with("io_") {
                            named_tile_wires.insert((x, y, wname.to_owned()), *wid);
                        }
                    }
                }
                Section::Switch {
                    tile,
                    dst,
                    switch_id,
                    cbits,
                    is_buffer,
                } => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() < 2 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected <pattern> <src_wire> in switch".into(),
                        });
                    }
                    if toks[0].len() != cbits.len() {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!(
                                "switch pattern len {} != cbits len {}",
                                toks[0].len(),
                                cbits.len()
                            ),
                        });
                    }
                    let mut pattern: u32 = 0;
                    for (bit_i, ch) in toks[0].chars().enumerate() {
                        match ch {
                            '1' => pattern |= 1u32 << bit_i,
                            '0' => {}
                            other => {
                                return Err(Ice40Error::ChipDbParse {
                                    line: line_no,
                                    msg: format!("invalid pattern char `{other}`"),
                                });
                            }
                        }
                    }
                    let src_w = WireId(parse_u32(toks[1], line_no, "switch src_wire")?);
                    if (src_w.0 as usize) >= wire_downhill.len() {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!("switch src_wire {} out of bounds", src_w.0),
                        });
                    }
                    let delay_ps = if *is_buffer { 220 } else { 320 };
                    let pid = PipId(pips.len() as u32);
                    pips.push(Ice40Pip {
                        src: src_w,
                        dst: *dst,
                        delay: DelayPair {
                            min: DelayPs((delay_ps * 7) / 10),
                            max: DelayPs(delay_ps),
                        },
                        tile: *tile,
                        switch_id: *switch_id,
                        cbits: cbits.clone(),
                        pattern,
                    });
                    wire_downhill[src_w.0 as usize].push(pid);
                }
            }
        }

        if !packages.contains_key(package) {
            return Err(Ice40Error::UnknownPackage(package.to_owned()));
        }

        // Build BELs for every logic tile (8 ICESTORM_LCs) and IO tile (2 SB_IOs).
        let mut bels: Vec<Ice40Bel> = Vec::new();
        let mut io_bel_at: HashMap<(u16, u16, u8), BelId> = HashMap::new();

        for y in 0..height {
            for x in 0..width {
                let kind = tiles[y as usize * width as usize + x as usize];
                let coord = TileCoord { x, y };
                match kind {
                    TileKind::Logic => {
                        for z in 0..8u8 {
                            let mut pins = BTreeMap::new();
                            for (p_logical, w_suffix) in [
                                ("I0", format!("lutff_{z}/in_0")),
                                ("I1", format!("lutff_{z}/in_1")),
                                ("I2", format!("lutff_{z}/in_2")),
                                ("I3", format!("lutff_{z}/in_3")),
                                ("O", format!("lutff_{z}/out")),
                                ("LO", format!("lutff_{z}/lout")),
                                ("COUT", format!("lutff_{z}/cout")),
                                ("CLK", "lutff_global/clk".to_owned()),
                                ("CEN", "lutff_global/cen".to_owned()),
                                ("SR", "lutff_global/s_r".to_owned()),
                            ] {
                                if let Some(&w) = named_tile_wires.get(&(x, y, w_suffix)) {
                                    pins.insert(p_logical.to_owned(), w);
                                }
                            }
                            let id = BelId(bels.len() as u32);
                            bels.push(Ice40Bel {
                                id,
                                kind: "ICESTORM_LC".into(),
                                coord,
                                z,
                                pins,
                            });
                        }
                    }
                    TileKind::Io => {
                        for z in 0..2u8 {
                            let mut pins = BTreeMap::new();
                            for (p_logical, w_suffix) in [
                                ("D_IN_0", format!("io_{z}/D_IN_0")),
                                ("D_IN_1", format!("io_{z}/D_IN_1")),
                                ("D_OUT_0", format!("io_{z}/D_OUT_0")),
                                ("D_OUT_1", format!("io_{z}/D_OUT_1")),
                                ("OUTPUT_ENABLE", format!("io_{z}/OUT_ENB")),
                            ] {
                                if let Some(&w) = named_tile_wires.get(&(x, y, w_suffix)) {
                                    pins.insert(p_logical.to_owned(), w);
                                }
                            }
                            let id = BelId(bels.len() as u32);
                            bels.push(Ice40Bel {
                                id,
                                kind: "SB_IO".into(),
                                coord,
                                z,
                                pins,
                            });
                            io_bel_at.insert((x, y, z), id);
                        }
                    }
                    _ => {}
                }
            }
        }

        Ok(Self {
            meta: DeviceMeta {
                family: "ice40".into(),
                part: format!("iCE40UP{}", device_code.to_uppercase()),
                package: package.to_owned(),
                speed_grade: "default".into(),
                source_version: "icestorm-chipdb".into(),
                width,
                height,
            },
            device_code,
            tiles,
            tile_bits,
            bels,
            io_bel_at,
            packages,
            ieren,
            gbufin,
            gbufpin,
            colbuf,
            extra_bits,
            wire_coords,
            wire_downhill,
            pips,
        })
    }

    pub fn pin_bel(&self, pin: &str) -> Result<BelId, Ice40Error> {
        let pkg = &self.meta.package;
        let loc = self
            .packages
            .get(pkg)
            .and_then(|m| m.get(pin))
            .copied()
            .ok_or_else(|| Ice40Error::UnknownPin {
                pin: pin.to_owned(),
                pkg: pkg.clone(),
            })?;
        self.io_bel_at
            .get(&loc)
            .copied()
            .ok_or_else(|| Ice40Error::UnknownPin {
                pin: pin.to_owned(),
                pkg: pkg.clone(),
            })
    }
}

impl DeviceView for Ice40Device {
    fn meta(&self) -> &DeviceMeta {
        &self.meta
    }
    fn num_bels(&self) -> usize {
        self.bels.len()
    }
    fn num_wires(&self) -> usize {
        self.wire_coords.len()
    }
    fn num_pips(&self) -> usize {
        self.pips.len()
    }
    fn bel_kind(&self, bel: BelId) -> Option<&str> {
        self.bels.get(bel.0 as usize).map(|b| b.kind.as_str())
    }
    fn bel_coord(&self, bel: BelId) -> Option<TileCoord> {
        self.bels.get(bel.0 as usize).map(|b| b.coord)
    }
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId> {
        self.bels
            .get(bel.0 as usize)
            .and_then(|b| b.pins.get(pin).copied())
    }
    fn wire_coord(&self, wire: WireId) -> Option<TileCoord> {
        self.wire_coords.get(wire.0 as usize).copied()
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        self.wire_downhill.get(wire.0 as usize).map(Vec::as_slice)
    }
    fn pip_src(&self, pip: PipId) -> Option<WireId> {
        self.pips.get(pip.0 as usize).map(|p| p.src)
    }
    fn pip_dst(&self, pip: PipId) -> Option<WireId> {
        self.pips.get(pip.0 as usize).map(|p| p.dst)
    }
    fn pip_delay(&self, pip: PipId) -> Option<DelayPair> {
        self.pips.get(pip.0 as usize).map(|p| p.delay)
    }
}

/// Strict `.pcf` pin constraint parser (`set_io <signal> <pin>`).
/// Rejects unknown flags, duplicate signal bindings, and duplicate pin bindings.
#[derive(Debug, Default, Clone)]
pub struct Ice40Pcf {
    pub port_to_pin: BTreeMap<String, String>,
}

impl Ice40Pcf {
    pub fn parse(src: &str) -> Result<Self, Ice40Error> {
        let mut out = Self::default();
        let mut used_pins: HashMap<String, String> = HashMap::new();
        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            if toks[0] != "set_io" {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: format!("unsupported PCF command `{}`", toks[0]),
                });
            }
            let mut positional = Vec::new();
            for &t in &toks[1..] {
                if t.starts_with('-') {
                    if t == "--warn-no-port" {
                        continue;
                    }
                    return Err(Ice40Error::PcfParse {
                        line: line_no,
                        msg: format!("unsupported PCF flag `{t}`"),
                    });
                }
                positional.push(t);
            }
            if positional.len() != 2 {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: "expected `set_io [--warn-no-port] <signal> <pin>`".into(),
                });
            }
            let sig = positional[0].to_owned();
            let pin = positional[1].to_owned();
            if out.port_to_pin.contains_key(&sig) {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: format!("duplicate PCF binding for signal `{sig}`"),
                });
            }
            if let Some(prev_sig) = used_pins.get(&pin) {
                return Err(Ice40Error::PcfParse {
                    line: line_no,
                    msg: format!("duplicate PCF binding for pin `{pin}` (already bound to `{prev_sig}`)"),
                });
            }
            used_pins.insert(pin.clone(), sig.clone());
            out.port_to_pin.insert(sig, pin);
        }
        Ok(out)
    }
}

/// Shared logic-tile control set on iCE40 (all 8 LCs in a tile share CLK/CEN/SR/NegClk).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TileControlSet {
    clk: Option<NetId>,
    cen: Option<NetId>,
    sr: Option<NetId>,
    neg_clk: bool,
}

#[derive(Debug, Default)]
pub struct Ice40Arch;

impl Arch for Ice40Arch {
    fn name(&self) -> &str {
        "ice40"
    }
    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        kind == "SB_IO"
            || (kind == "ICESTORM_LC" && cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1"))
    }
    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(port, "CLK" | "C")
    }
    fn cell_delay(&self, cell_kind: &str, _in_port: &str, _out_port: &str) -> DelayPair {
        match cell_kind {
            "ICESTORM_LC" => DelayPair {
                min: DelayPs(350),
                max: DelayPs(450),
            },
            "SB_IO" => DelayPair {
                min: DelayPs(800),
                max: DelayPs(1100),
            },
            _ => DelayPair::uniform(400),
        }
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        bel_kind == cell_kind
    }

    /// Enforce iCE40 logic-tile shared `CLK`/`CEN`/`SR`/`NegClk` control-set legality.
    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let netlist = &packed.netlist;
        let mut tile_ctrl: HashMap<TileCoord, TileControlSet> = HashMap::new();

        for (&cid, &bid) in cell_to_bel {
            let cell = &netlist.cells[cid.0 as usize];
            if netlist.interner.resolve(cell.kind) != "ICESTORM_LC" {
                continue;
            }
            let dff_en = cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1");
            if !dff_en {
                continue;
            }
            let coord = db
                .bel_coord(bid)
                .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
            let mut clk = None;
            let mut cen = None;
            let mut sr = None;
            for p in &cell.ports {
                if let Signal::Net(nid) = p.signal {
                    match netlist.interner.resolve(p.port) {
                        "CLK" => clk = Some(nid),
                        "CEN" => cen = Some(nid),
                        "SR" => sr = Some(nid),
                        _ => {}
                    }
                }
            }
            let neg_clk = cell.params.get("NEG_CLK").is_some_and(|v| v == "1");
            let ctrl = TileControlSet {
                clk,
                cen,
                sr,
                neg_clk,
            };
            if let Some(&prev) = tile_ctrl.get(&coord) {
                if prev != ctrl {
                    return Err(format!(
                        "logic tile ({}, {}) has incompatible DFF control sets: {:?} vs {:?}",
                        coord.x, coord.y, prev, ctrl
                    ));
                }
            } else {
                tile_ctrl.insert(coord, ctrl);
            }
        }
        Ok(())
    }
}

/// Strictly parse an exact-width binary string (e.g. 16-bit `LUT_INIT` or 6-bit `PIN_TYPE`).
fn parse_exact_bin_param(s: &str, max_bits: usize, name: &str) -> Result<u32, PackError> {
    let trimmed = s.trim();
    if trimmed.is_empty() || trimmed.len() > max_bits {
        return Err(PackError::Failed(format!(
            "parameter `{name}` value `{trimmed}` has invalid width (expected 1..={max_bits} bits)"
        )));
    }
    let mut val = 0u32;
    for ch in trimmed.chars() {
        val <<= 1;
        match ch {
            '0' => {}
            '1' => val |= 1,
            other => {
                return Err(PackError::Failed(format!(
                    "parameter `{name}` contains non-binary char `{other}` in `{trimmed}`"
                )));
            }
        }
    }
    Ok(val)
}

/// Fold a known constant bit (`0` or `1`) on LUT4 input `input_idx` (`0..=3`)
/// directly into the 16-bit `lut_init` truth table.
pub fn fold_lut4_const(mut lut_init: u16, input_idx: usize, val: bool) -> u16 {
    let mask = 1usize << input_idx;
    for idx in 0..16usize {
        let bit_set = (idx & mask) != 0;
        if bit_set != val {
            let src_idx = if val { idx | mask } else { idx & !mask };
            let src_bit = (lut_init >> src_idx) & 1;
            if src_bit != 0 {
                lut_init |= 1u16 << idx;
            } else {
                lut_init &= !(1u16 << idx);
            }
        }
    }
    lut_init
}

struct DffSpec {
    has_en: bool,
    has_sr: bool,
    set_noreset: bool,
    async_sr: bool,
    neg_clk: bool,
}

fn classify_sb_dff(kind: &str) -> Option<DffSpec> {
    let (base, neg_clk) = if let Some(rest) = kind.strip_prefix("SB_DFFN") {
        (rest, true)
    } else if let Some(rest) = kind.strip_prefix("SB_DFF") {
        (rest, false)
    } else {
        return None;
    };
    let spec = match base {
        "" => (false, false, false, false),
        "E" => (true, false, false, false),
        "R" => (false, true, false, true),
        "S" => (false, true, true, true),
        "SR" => (false, true, false, false),
        "SS" => (false, true, true, false),
        "ER" => (true, true, false, true),
        "ES" => (true, true, true, true),
        "ESR" => (true, true, false, false),
        "ESS" => (true, true, true, false),
        _ => return None,
    };
    Some(DffSpec {
        has_en: spec.0,
        has_sr: spec.1,
        set_noreset: spec.2,
        async_sr: spec.3,
        neg_clk,
    })
}

/// Gate-1 iCE40 packer:
/// - Folds constant inputs into `SB_LUT4` `LUT_INIT` and lowers to `ICESTORM_LC`.
/// - Lowers `SB_DFF*` variants to `ICESTORM_LC` with `DFF_ENABLE=1` and pass-through LUT.
/// - Materializes constant drivers for literal outputs / DFF inputs.
/// - Inserts locked `SB_IO` cells for top-level module ports via `.pcf`.
/// - Fails closed on unsupported primitives, modes, or malformed parameters.
pub struct Ice40Packer<'a> {
    pub device: &'a Ice40Device,
    pub pcf: &'a Ice40Pcf,
}

impl Packer for Ice40Packer<'_> {
    fn family(&self) -> &str {
        "ice40"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut out = Netlist::new(netlist.top_module.clone());
        out.revision = netlist.revision;
        out.provenance = netlist.provenance.clone();
        out.top_ports = netlist.top_ports.clone();

        // Copy nets 1:1 (preserving NetIds), clearing driver/users so we rebuild cleanly.
        for n in &netlist.nets {
            let nid = out.add_net(n.hier_name.clone());
            out.nets[nid.0 as usize].is_clock = n.is_clock;
        }

        let mut const0_net: Option<NetId> = None;
        let mut const1_net: Option<NetId> = None;
        let mut get_const_net = |out: &mut Netlist, val: bool| -> Result<NetId, PackError> {
            let slot = if val { &mut const1_net } else { &mut const0_net };
            if let Some(nid) = *slot {
                return Ok(nid);
            }
            let nid = out.add_net(if val { "$const_1" } else { "$const_0" });
            let cid = out.add_cell(
                if val { "$const_lc_1" } else { "$const_lc_0" },
                "ICESTORM_LC",
            );
            out.cells[cid.0 as usize].params.insert(
                "LUT_INIT".into(),
                if val {
                    "1111111111111111".into()
                } else {
                    "0000000000000000".into()
                },
            );
            out.connect(cid, "O", PortDir::Output, nid)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            *slot = Some(nid);
            Ok(nid)
        };

        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();

        // 1. Lower every logical cell fail-closed.
        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if kind == "SB_LUT4" {
                let raw_init = cell
                    .params
                    .get("LUT_INIT")
                    .ok_or_else(|| PackError::Failed(format!("SB_LUT4 `{}` missing LUT_INIT", cell.hier_name)))?;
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

                let cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                out.cells[cid.0 as usize]
                    .params
                    .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                for (pname, dir, nid) in net_conns {
                    out.connect(cid, pname, dir, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else if let Some(dff) = classify_sb_dff(kind) {
                let cid = out.add_cell(cell.hier_name.clone(), "ICESTORM_LC");
                // Pass-through LUT4 on I0: F = I0 -> 0xAAAA.
                out.cells[cid.0 as usize]
                    .params
                    .insert("LUT_INIT".into(), "1010101010101010".into());
                out.cells[cid.0 as usize]
                    .params
                    .insert("DFF_ENABLE".into(), "1".into());
                if dff.set_noreset {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("SET_NORESET".into(), "1".into());
                }
                if dff.async_sr {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("ASYNC_SR".into(), "1".into());
                }
                if dff.neg_clk {
                    out.cells[cid.0 as usize]
                        .params
                        .insert("NEG_CLK".into(), "1".into());
                }

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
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
                        Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                        Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                            return Err(PackError::Failed(format!(
                                "unsupported X/Z constant on {kind} `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    };
                    out.connect(cid, mapped.0, mapped.1, nid)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            } else {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    "ice40".into(),
                ));
            }
        }

        // 2. Insert SB_IO cells for all top-level ports (materializing constant outputs).
        let top_ports = out.top_ports.clone();
        for tp in &top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                let port_key = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                let pin_name = self.pcf.port_to_pin.get(&port_key).ok_or_else(|| {
                    PackError::Failed(format!("missing PCF `set_io` for top port `{port_key}`"))
                })?;
                let bel_id = self
                    .device
                    .pin_bel(pin_name)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                let net_id = match *sig {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, false)?
                    }
                    Signal::Const(ConstBit::One) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, true)?
                    }
                    other => {
                        return Err(PackError::Failed(format!(
                            "unsupported constant signal {other:?} on top port `{port_key}`"
                        )));
                    }
                };

                let io_cid = out.add_cell(format!("$io_{port_key}"), "SB_IO");
                match tp.dir {
                    PortDir::Input => {
                        out.cells[io_cid.0 as usize]
                            .params
                            .insert("PIN_TYPE".into(), "000001".into());
                        out.connect(io_cid, "D_IN_0", PortDir::Output, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Output => {
                        out.cells[io_cid.0 as usize]
                            .params
                            .insert("PIN_TYPE".into(), "011000".into());
                        out.connect(io_cid, "D_OUT_0", PortDir::Input, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Inout => {
                        return Err(PackError::Failed(format!(
                            "inout port `{port_key}` not yet supported in Gate-1 packer"
                        )));
                    }
                }
                fixed_bels.insert(io_cid, bel_id);
            }
        }

        let mut pd = PackedDesign::from_netlist(out);
        pd.fixed_bels = fixed_bels;
        Ok(pd)
    }
}

/// Emits an IceStorm `.asc` file with UP5K defaults and full `0/1` mux-bit
/// conflict detection.
pub struct Ice40Emitter<'a> {
    pub device: &'a Ice40Device,
}

impl BitstreamEmitter for Ice40Emitter<'_> {
    fn emit_config(
        &self,
        _db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<String, EmitError> {
        let w = self.device.meta.width as usize;
        let h = self.device.meta.height as usize;

        // Track `Option<bool>` per config bit so any conflicting 0 vs 1 write fails closed!
        let mut grid: Vec<Vec<Vec<Vec<Option<bool>>>>> = vec![vec![Vec::new(); w]; h];
        for y in 0..h {
            for x in 0..w {
                let tk = self.device.tiles[y * w + x];
                if let Some(desc) = self.device.tile_bits.get(&tk) {
                    grid[y][x] = vec![vec![None; desc.cols]; desc.rows];
                }
            }
        }

        let write_bit = |grid: &mut [Vec<Vec<Vec<Option<bool>>>>],
                         x: usize,
                         y: usize,
                         cb: CBit,
                         val: bool,
                         ctx: &str|
         -> Result<(), EmitError> {
            let slot = grid
                .get_mut(y)
                .and_then(|r| r.get_mut(x))
                .and_then(|t| t.get_mut(cb.row as usize))
                .and_then(|row| row.get_mut(cb.col as usize))
                .ok_or_else(|| {
                    EmitError::Failed(format!(
                        "cbit B{}[{}] out of bounds in tile ({x},{y}) for {ctx}",
                        cb.row, cb.col
                    ))
                })?;
            if let Some(prev) = *slot {
                if prev != val {
                    return Err(EmitError::Failed(format!(
                        "config bit conflict at tile ({x},{y}) B{}[{}]: existing={prev}, new={val} ({ctx})",
                        cb.row, cb.col
                    )));
                }
            }
            *slot = Some(val);
            Ok(())
        };

        let set_entry = |grid: &mut [Vec<Vec<Vec<Option<bool>>>>],
                         x: usize,
                         y: usize,
                         tk: TileKind,
                         entry_name: &str,
                         bit_idx: Option<usize>,
                         val: bool|
         -> Result<(), EmitError> {
            let desc = self.device.tile_bits.get(&tk).ok_or_else(|| {
                EmitError::Failed(format!("missing tile_bits for {tk:?}"))
            })?;
            let cbits = desc.entries.get(entry_name).ok_or_else(|| {
                EmitError::Failed(format!("missing config entry `{entry_name}` in {tk:?}"))
            })?;
            if let Some(idx) = bit_idx {
                let cb = cbits[idx];
                write_bit(grid, x, y, cb, val, entry_name)?;
            } else {
                for &cb in cbits {
                    write_bit(grid, x, y, cb, val, entry_name)?;
                }
            }
            Ok(())
        };

        // 1. UP5K column-buffer defaults & IPCON/DSP defaults (matches nextpnr bitstream.cc).
        if self.device.device_code == "5k" {
            for y in 0..h {
                for x in 0..w {
                    let tk = self.device.tiles[y * w + x];
                    if tk == TileKind::Empty {
                        continue;
                    }
                    if matches!(y, 4 | 5 | 14 | 15 | 26 | 27) {
                        for g in 0..8 {
                            let name = format!("ColBufCtrl.glb_netwk_{g}");
                            if self
                                .device
                                .tile_bits
                                .get(&tk)
                                .is_some_and(|d| d.entries.contains_key(&name))
                            {
                                set_entry(&mut grid, x, y, tk, &name, None, true)?;
                            }
                        }
                    }
                    if matches!(
                        tk,
                        TileKind::Dsp0
                            | TileKind::Dsp1
                            | TileKind::Dsp2
                            | TileKind::Dsp3
                            | TileKind::IpCon
                    ) {
                        // UP5K exception: tile (25, 14) leaves IPCON defaults unset unless DSP carry out used.
                        if !(x == 25 && y == 14) {
                            for lc_idx in 0..8 {
                                let lc_name = format!("LC_{lc_idx}");
                                for i in 0..16 {
                                    let bit_val = (i % 8) >= 4;
                                    if bit_val {
                                        set_entry(
                                            &mut grid,
                                            x,
                                            y,
                                            tk,
                                            &lc_name,
                                            Some(LUT_PERM[i]),
                                            true,
                                        )?;
                                    }
                                }
                                let casc = match tk {
                                    TileKind::IpCon => {
                                        format!("Cascade.IPCON_LC0{lc_idx}_inmux02_5")
                                    }
                                    TileKind::Dsp0 => {
                                        format!("Cascade.MULT0_LC0{lc_idx}_inmux02_5")
                                    }
                                    TileKind::Dsp1 => {
                                        format!("Cascade.MULT1_LC0{lc_idx}_inmux02_5")
                                    }
                                    TileKind::Dsp2 => {
                                        format!("Cascade.MULT2_LC0{lc_idx}_inmux02_5")
                                    }
                                    TileKind::Dsp3 => {
                                        format!("Cascade.MULT3_LC0{lc_idx}_inmux02_5")
                                    }
                                    _ => unreachable!(),
                                };
                                set_entry(&mut grid, x, y, tk, &casc, None, true)?;
                            }
                        }
                    }
                }
            }
        }

        // 2. Configure all placed cells.
        let mut used_io_locs: HashSet<(u16, u16, u8)> = HashSet::new();
        for cell in &packed.netlist.cells {
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let bel = &self.device.bels[bel_id.0 as usize];
            let x = bel.coord.x as usize;
            let y = bel.coord.y as usize;
            let z = bel.z as usize;
            let kind = packed.netlist.interner.resolve(cell.kind);

            match kind {
                "ICESTORM_LC" => {
                    let lut_init = cell
                        .params
                        .get("LUT_INIT")
                        .map(|s| parse_exact_bin_param(s, 16, "LUT_INIT"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    let dff_en = cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1");
                    let set_noreset = cell.params.get("SET_NORESET").is_some_and(|v| v == "1");
                    let async_sr = cell.params.get("ASYNC_SR").is_some_and(|v| v == "1");
                    let neg_clk = cell.params.get("NEG_CLK").is_some_and(|v| v == "1");

                    let mut lc = [false; 20];
                    for i in 0..16 {
                        if ((lut_init >> i) & 1) != 0 {
                            lc[LUT_PERM[i]] = true;
                        }
                    }
                    lc[9] = dff_en;
                    lc[18] = set_noreset;
                    lc[19] = async_sr;

                    let entry = format!("LC_{z}");
                    for (i, &val) in lc.iter().enumerate() {
                        set_entry(&mut grid, x, y, TileKind::Logic, &entry, Some(i), val)?;
                    }
                    if dff_en {
                        set_entry(&mut grid, x, y, TileKind::Logic, "NegClk", None, neg_clk)?;
                    }
                }
                "SB_IO" => {
                    used_io_locs.insert((bel.coord.x, bel.coord.y, bel.z));
                    let pin_type = cell
                        .params
                        .get("PIN_TYPE")
                        .map(|s| parse_exact_bin_param(s, 6, "PIN_TYPE"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0b000001);
                    for i in 0..6 {
                        let val = ((pin_type >> i) & 1) != 0;
                        let entry = format!("IOB_{z}.PINTYPE_{i}");
                        set_entry(&mut grid, x, y, TileKind::Io, &entry, None, val)?;
                    }
                    // Derive input_en from actual D_IN_0 / D_IN_1 connectivity.
                    let input_en = cell.ports.iter().any(|p| {
                        matches!(
                            packed.netlist.interner.resolve(p.port),
                            "D_IN_0" | "D_IN_1"
                        )
                    });
                    if let Some(&(ierx, iery, ierz)) =
                        self.device.ieren.get(&(bel.coord.x, bel.coord.y, bel.z))
                    {
                        set_entry(
                            &mut grid,
                            ierx as usize,
                            iery as usize,
                            TileKind::Io,
                            &format!("IoCtrl.IE_{ierz}"),
                            None,
                            input_en,
                        )?;
                        // Pullup disabled by default (REN=true on used UP5K pads).
                        set_entry(
                            &mut grid,
                            ierx as usize,
                            iery as usize,
                            TileKind::Io,
                            &format!("IoCtrl.REN_{ierz}"),
                            None,
                            true,
                        )?;
                        if self.device.device_code == "5k" {
                            let cf_bit = if ierz == 0 {
                                "IoCtrl.cf_bit_39"
                            } else {
                                "IoCtrl.cf_bit_35"
                            };
                            set_entry(
                                &mut grid,
                                ierx as usize,
                                iery as usize,
                                TileKind::Io,
                                cf_bit,
                                None,
                                true,
                            )?;
                        }
                    }
                }
                other => {
                    return Err(EmitError::Failed(format!(
                        "unsupported cell kind `{other}` in Ice40Emitter"
                    )));
                }
            }
        }

        // Unused pads: match nextpnr's UP5K default (IE=false, REN=false, cf_bit=true).
        for (&(iox, ioy, ioz), &(ierx, iery, ierz)) in &self.device.ieren {
            if !used_io_locs.contains(&(iox, ioy, ioz)) {
                set_entry(
                    &mut grid,
                    ierx as usize,
                    iery as usize,
                    TileKind::Io,
                    &format!("IoCtrl.IE_{ierz}"),
                    None,
                    false,
                )?;
                set_entry(
                    &mut grid,
                    ierx as usize,
                    iery as usize,
                    TileKind::Io,
                    &format!("IoCtrl.REN_{ierz}"),
                    None,
                    false,
                )?;
            }
        }

        // 3. Emit all routed PIP config bits, checking BOTH 0 and 1 bits of every mux pattern!
        for (&net_id, pips) in &pr.net_pips {
            for &pip_id in pips {
                let pip = self.device.pips.get(pip_id.0 as usize).ok_or_else(|| {
                    EmitError::Failed(format!("invalid PIP {pip_id:?} on net {net_id:?}"))
                })?;
                let x = pip.tile.x as usize;
                let y = pip.tile.y as usize;
                let ctx = format!("net {net_id:?} pip {pip_id:?} switch {}", pip.switch_id);
                for (bit_i, &cb) in pip.cbits.iter().enumerate() {
                    let val = ((pip.pattern >> bit_i) & 1) != 0;
                    write_bit(&mut grid, x, y, cb, val, &ctx)?;
                }
            }
        }

        // 4. Serialize to IceStorm `.asc` format.
        let mut out = String::with_capacity(256 * 1024);
        writeln!(out, ".comment generated by siloom").unwrap();
        writeln!(out, ".device {}", self.device.device_code).unwrap();
        for y in 0..h {
            for x in 0..w {
                let tk = self.device.tiles[y * w + x];
                if let Some(hdr) = tk.asc_header() {
                    writeln!(out, "{hdr} {x} {y}").unwrap();
                    for row in &grid[y][x] {
                        for &b in row {
                            out.push(if b.unwrap_or(false) { '1' } else { '0' });
                        }
                        out.push('\n');
                    }
                }
            }
        }

        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_physdb::archcheck;

    #[test]
    fn folds_lut4_constants_accurately() {
        // NAND(I0, I1): only 0 when I0=1 & I1=1 (bits 3, 7, 11, 15 are 0 -> 0x7777).
        let nand_i0_i1: u16 = 0b0111_0111_0111_0111;
        // Fix I0 = 1 -> becomes !I1 (bit 1 = 0 -> 1, bit 1 = 1 -> 0 -> 0x3333).
        assert_eq!(fold_lut4_const(nand_i0_i1, 0, true), 0b0011_0011_0011_0011);
        // Fix I0 = 0 -> becomes constant 1 (0xFFFF).
        assert_eq!(fold_lut4_const(nand_i0_i1, 0, false), 0xFFFF);
    }

    #[test]
    fn pcf_rejects_duplicate_and_unknown_flags() {
        assert!(Ice40Pcf::parse("set_io -foo a 6").is_err());
        assert!(Ice40Pcf::parse("set_io a 6\nset_io a 9").is_err());
        assert!(Ice40Pcf::parse("set_io a 6\nset_io b 6").is_err());
        let ok = Ice40Pcf::parse("set_io --warn-no-port a 6\nset_io b 9").unwrap();
        assert_eq!(ok.port_to_pin["a"], "6");
        assert_eq!(ok.port_to_pin["b"], "9");
    }

    #[test]
    fn emitter_rejects_conflicting_mux_selections() {
        let chipdb = "\
.device test 2 2 4
.pins p1
a 0 0 0
.logic_tile 1 1
.logic_tile_bits 4 2
LC_0 B0[0] B0[1]
.net 0
1 1 lutff_0/in_0
.net 1
1 1 lutff_0/out
.net 2
1 1 sp0
.net 3
1 1 sp1
.routing 1 1 0 B0[0] B0[1]
01 2
10 3
";
        let dev = Ice40Device::from_icestorm_chipdb(chipdb, "p1").unwrap();
        let nl = Netlist::new("conflict");
        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        // Select BOTH PIPs (pattern 01 and pattern 10) on the same mux!
        pr.net_pips.insert(NetId(0), vec![PipId(0), PipId(1)]);

        let emitter = Ice40Emitter { device: &dev };
        let err = emitter.emit_config(&dev, &packed, &pr).unwrap_err();
        assert!(err.to_string().contains("config bit conflict"));
    }

    #[test]
    fn archcheck_rejects_incompatible_tile_clocks() {
        let chipdb = "\
.device test 2 2 6
.pins p1
a 0 0 0
.logic_tile 1 1
.logic_tile_bits 4 2
LC_0 B0[0]
.net 0
1 1 lutff_0/in_0
.net 1
1 1 lutff_0/out
.net 2
1 1 lutff_1/in_0
.net 3
1 1 lutff_1/out
.net 4
1 1 lutff_global/clk
";
        let dev = Ice40Device::from_icestorm_chipdb(chipdb, "p1").unwrap();
        let arch = Ice40Arch;
        let mut nl = Netlist::new("clk_conflict");
        let clk_a = nl.add_net("clk_a");
        let clk_b = nl.add_net("clk_b");
        let c0 = nl.add_cell("ff0", "ICESTORM_LC");
        nl.cells[0].params.insert("DFF_ENABLE".into(), "1".into());
        nl.connect(c0, "CLK", PortDir::Input, clk_a).unwrap();
        let c1 = nl.add_cell("ff1", "ICESTORM_LC");
        nl.cells[1].params.insert("DFF_ENABLE".into(), "1".into());
        nl.connect(c1, "CLK", PortDir::Input, clk_b).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        // Place both FFs in the SAME logic tile (1,1) at z=0 and z=1.
        pr.cell_to_bel.insert(c0, BelId(0));
        pr.cell_to_bel.insert(c1, BelId(1));

        let err = archcheck(&dev, &arch, &packed, &pr).unwrap_err();
        assert!(err.to_string().contains("incompatible DFF control sets"));
    }
}
