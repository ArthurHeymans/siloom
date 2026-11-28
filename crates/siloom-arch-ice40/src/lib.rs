//! Lattice iCE40 architecture support (`iCE40UP5K-SG48` / MCH2022 badge):
//! - Strict line-numbered IceStorm `chipdb-5k.txt` parser implementing [`DeviceView`].
//! - Strict `.pcf` constraint parser (`set_io`) rejecting duplicates, unknown flags, and typos.
//! - `Ice40Arch` (shared tile `CLK`/`CEN`/`SR`/`NegClk` legality),
//!   `Ice40Packer` (`SB_LUT4` constant folding, `SB_DFF*` lowering, `SB_CARRY`
//!   carry-chain fusion & `RelativeCluster` emission, top-level `SB_IO`), and
//!   `Ice40Emitter` (UP5K defaults + full `0/1` mux-bit conflict checking).

use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, EmitError, PackError, Packer};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PackedDesign, PipId, PlacedRouted,
    RelativeCluster, TileCoord, WireId,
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
    pub io_bel_at: HashMap<(u16, u16, u8), BelId>,
    pub packages: HashMap<String, HashMap<String, (u16, u16, u8)>>,
    pub ieren: HashMap<(u16, u16, u8), (u16, u16, u8)>,
    pub gbufin: HashMap<(u16, u16), u8>,
    pub gbufpin: HashMap<(u16, u16, u8), u8>,
    pub colbuf: HashMap<(u16, u16), (u16, u16)>,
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
            Ignored,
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

        fn check_xy(
            x: u16,
            y: u16,
            width: u16,
            height: u16,
            line: usize,
            ctx: &str,
        ) -> Result<(), Ice40Error> {
            if x >= width || y >= height {
                return Err(Ice40Error::ChipDbParse {
                    line,
                    msg: format!("{ctx} coord ({x}, {y}) out of bounds ({width}x{height})"),
                });
            }
            Ok(())
        }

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
                        check_xy(x, y, width, height, line_no, toks[0])?;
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
                    // Explicitly allowlisted sections not yet consumed in Gate 1.
                    ".extra_cell" | ".iolatch" => sec = Section::Ignored,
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
                        check_xy(x, y, width, height, line_no, toks[0])?;
                        let dst = parse_u32(toks[3], line_no, "switch dst")?;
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
                    other => {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!("unexpected chipdb section `{other}`"),
                        });
                    }
                }
                continue;
            }

            match &mut sec {
                Section::None => {
                    return Err(Ice40Error::ChipDbParse {
                        line: line_no,
                        msg: format!("stray data outside section: `{line}`"),
                    });
                }
                Section::Ignored => {}
                Section::Pins(pkg) => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 4 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected `<pin> <x> <y> <z>`".into(),
                        });
                    }
                    let pin = toks[0].to_owned();
                    let x = parse_u16(toks[1], line_no, "pin x")?;
                    let y = parse_u16(toks[2], line_no, "pin y")?;
                    let z = parse_u8(toks[3], line_no, "pin z")?;
                    check_xy(x, y, width, height, line_no, ".pins")?;
                    if z >= 2 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!("pin z={z} out of range (expected 0..2)"),
                        });
                    }
                    let pkg_map = packages.get_mut(pkg).unwrap();
                    if let Some(&prev) = pkg_map.get(&pin) {
                        if prev != (x, y, z) {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!(
                                    "conflicting duplicate pin `{pin}` in package `{pkg}`: {:?} vs ({x},{y},{z})",
                                    prev
                                ),
                            });
                        }
                    }
                    pkg_map.insert(pin, (x, y, z));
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
                    let desc = tile_bits.get_mut(kind).unwrap();
                    let mut cbits = Vec::with_capacity(toks.len() - 1);
                    for &ct in &toks[1..] {
                        let cb = parse_cbit(ct, line_no)?;
                        if (cb.row as usize) >= desc.rows || (cb.col as usize) >= desc.cols {
                            return Err(Ice40Error::ChipDbParse {
                                line: line_no,
                                msg: format!(
                                    "cbit B{}[{}] out of bounds for {kind:?} ({}x{})",
                                    cb.row, cb.col, desc.rows, desc.cols
                                ),
                            });
                        }
                        cbits.push(cb);
                    }
                    if *kind == TileKind::Logic && name.starts_with("LC_") && cbits.len() != 20 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!("expected 20 cbits for `{name}`, got {}", cbits.len()),
                        });
                    }
                    desc.entries.insert(name, cbits);
                }
                Section::Ieren => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 6 {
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
                    check_xy(iox, ioy, width, height, line_no, ".ieren io")?;
                    check_xy(ierx, iery, width, height, line_no, ".ieren ier")?;
                    ieren.insert((iox, ioy, ioz), (ierx, iery, ierz));
                }
                Section::Gbufin => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 3 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected 3 fields in .gbufin".into(),
                        });
                    }
                    let x = parse_u16(toks[0], line_no, "gbufin x")?;
                    let y = parse_u16(toks[1], line_no, "gbufin y")?;
                    let glb = parse_u8(toks[2], line_no, "gbufin glb")?;
                    check_xy(x, y, width, height, line_no, ".gbufin")?;
                    if glb >= 8 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!(".gbufin global index {glb} >= 8"),
                        });
                    }
                    gbufin.insert((x, y), glb);
                }
                Section::Gbufpin => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 4 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected 4 fields in .gbufpin".into(),
                        });
                    }
                    let x = parse_u16(toks[0], line_no, "gbufpin x")?;
                    let y = parse_u16(toks[1], line_no, "gbufpin y")?;
                    let z = parse_u8(toks[2], line_no, "gbufpin z")?;
                    let glb = parse_u8(toks[3], line_no, "gbufpin glb")?;
                    check_xy(x, y, width, height, line_no, ".gbufpin")?;
                    if z >= 2 || glb >= 8 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!(".gbufpin invalid z={z} glb={glb}"),
                        });
                    }
                    gbufpin.insert((x, y, z), glb);
                }
                Section::Colbuf => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 4 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected 4 fields in .colbuf".into(),
                        });
                    }
                    let cx = parse_u16(toks[0], line_no, "colbuf cx")?;
                    let cy = parse_u16(toks[1], line_no, "colbuf cy")?;
                    let tx = parse_u16(toks[2], line_no, "colbuf tx")?;
                    let ty = parse_u16(toks[3], line_no, "colbuf ty")?;
                    check_xy(cx, cy, width, height, line_no, ".colbuf src")?;
                    check_xy(tx, ty, width, height, line_no, ".colbuf dst")?;
                    colbuf.insert((tx, ty), (cx, cy));
                }
                Section::ExtraBits => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 4 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected 4 fields in .extra_bits".into(),
                        });
                    }
                    extra_bits.push(ExtraBit {
                        name: toks[0].to_owned(),
                        bank: parse_u8(toks[1], line_no, "extra_bit bank")?,
                        addr_x: parse_u16(toks[2], line_no, "extra_bit x")?,
                        addr_y: parse_u16(toks[3], line_no, "extra_bit y")?,
                    });
                }
                Section::Net(wid) => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 3 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected 3 fields in .net segment".into(),
                        });
                    }
                    let x = parse_u16(toks[0], line_no, "net seg x")?;
                    let y = parse_u16(toks[1], line_no, "net seg y")?;
                    check_xy(x, y, width, height, line_no, ".net")?;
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
                Section::Switch {
                    tile,
                    dst,
                    switch_id,
                    cbits,
                    is_buffer,
                } => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    if toks.len() != 2 {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: "expected `<pattern> <src_wire>` in switch".into(),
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
    fn bel_z(&self, bel: BelId) -> Option<u16> {
        self.bels.get(bel.0 as usize).map(|b| b.z as u16)
    }
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId> {
        self.bels
            .get(bel.0 as usize)
            .and_then(|b| b.pins.get(pin).copied())
    }
    fn bel_pins(&self, bel: BelId) -> Vec<(&str, WireId)> {
        self.bels
            .get(bel.0 as usize)
            .map(|b| b.pins.iter().map(|(k, &v)| (k.as_str(), v)).collect())
            .unwrap_or_default()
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

/// Strict `.pcf` pin constraint parser (`set_io [--warn-no-port] <signal> <pin>`).
#[derive(Debug, Default, Clone)]
pub struct Ice40Pcf {
    pub port_to_pin: BTreeMap<String, String>,
    pub warn_no_port: HashSet<String>,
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
            let mut warn_flag = false;
            let mut positional = Vec::new();
            for &t in &toks[1..] {
                if t.starts_with('-') {
                    if t == "--warn-no-port" {
                        warn_flag = true;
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
                    msg: format!(
                        "duplicate PCF binding for pin `{pin}` (already bound to `{prev_sig}`)"
                    ),
                });
            }
            used_pins.insert(pin.clone(), sig.clone());
            if warn_flag {
                out.warn_no_port.insert(sig.clone());
            }
            out.port_to_pin.insert(sig, pin);
        }
        Ok(out)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TileControlSet {
    clk: Option<NetId>,
    cen: Option<NetId>,
    sr: Option<NetId>,
    neg_clk: bool,
}

/// Technology library descriptor for Lattice iCE40 primitives (`SB_LUT4`,
/// `SB_DFF*`, `SB_CARRY`) so `siloom-synth` stays architecture-agnostic.
pub fn ice40_tech_library() -> siloom_synth::TechLibrary {
    let mut lib = siloom_synth::TechLibrary::generic();
    lib.luts.push(siloom_synth::LutSpec {
        kind: "SB_LUT4",
        arity: 4,
        output_port: "O",
        init_param: "LUT_INIT",
        family: "sb_lut4",
    });
    lib.flops.push(siloom_synth::FlopSchema {
        kind_prefix: "SB_DFF",
        suffixes: &["", "E", "R", "S", "SR", "SS", "ER", "ES", "ESR", "ESS"],
        allow_neg_prefix: true,
        clk_port: "C",
    });
    lib.comb_cells.push(siloom_synth::CombCellSpec {
        kind: "SB_CARRY",
        inputs: &["I0", "I1", "CI"],
        output: "CO",
        table: 0xe8,
    });
    lib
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
    fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "SB_IO"
    }
    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(port, "CLK" | "C")
    }
    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        match cell_kind {
            "SB_GB" => Some(("USER_SIGNAL_TO_GLOBAL_BUFFER", "GLOBAL_BUFFER_OUTPUT")),
            "SB_GB_IO" => Some(("PACKAGE_PIN", "GLOBAL_BUFFER_OUTPUT")),
            _ => None,
        }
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
            if cell.params.get("CIN_CONST").is_some_and(|v| v == "1") {
                let z = db
                    .bel_z(bid)
                    .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
                if z != 0 {
                    return Err(format!(
                        "cell {cid:?} has CIN_CONST=1 but is placed at z={z} (must be z=0)"
                    ));
                }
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

fn cell_port_signal(netlist: &Netlist, cell: &siloom_ir::Cell, port_name: &str) -> Option<Signal> {
    cell.ports
        .iter()
        .find(|p| netlist.interner.resolve(p.port) == port_name)
        .map(|p| p.signal)
}

/// Gate-1 iCE40 packer:
/// - Packs `SB_CARRY` chains (+ fused `SB_LUT4`s) into vertical `RelativeCluster`s.
/// - Folds constant inputs into `SB_LUT4` `LUT_INIT` and lowers to `ICESTORM_LC`.
/// - Lowers `SB_DFF*` variants to `ICESTORM_LC` with `DFF_ENABLE=1`.
/// - Inserts locked `SB_IO` cells and rejects surplus/typo `.pcf` bindings.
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
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut consumed_cells: HashSet<CellId> = HashSet::new();

        // 1. Identify and pack `SB_CARRY` chains (+ fused `SB_LUT4`s consuming CO on I3).
        let carry_cells: Vec<CellId> = netlist
            .cells
            .iter()
            .filter(|c| netlist.interner.resolve(c.kind) == "SB_CARRY")
            .map(|c| c.id)
            .collect();

        if !carry_cells.is_empty() {
            // Map `CO net -> SB_CARRY CellId` and `CI net -> Vec<SB_CARRY CellId>` (handles forks!).
            let mut co_driver: HashMap<NetId, CellId> = HashMap::new();
            let mut ci_consumers: HashMap<NetId, Vec<CellId>> = HashMap::new();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid.0 as usize];
                if let Some(Signal::Net(co)) = cell_port_signal(netlist, c, "CO") {
                    co_driver.insert(co, cid);
                }
                if let Some(Signal::Net(ci)) = cell_port_signal(netlist, c, "CI") {
                    ci_consumers.entry(ci).or_default().push(cid);
                }
            }
            for v in ci_consumers.values_mut() {
                v.sort();
            }

            // Map `I3 net -> SB_LUT4 CellId` for carry-sum LUT fusion.
            let mut lut_by_i3: HashMap<NetId, Vec<CellId>> = HashMap::new();
            for c in &netlist.cells {
                if netlist.interner.resolve(c.kind) == "SB_LUT4" {
                    if let Some(Signal::Net(i3)) = cell_port_signal(netlist, c, "I3") {
                        lut_by_i3.entry(i3).or_default().push(c.id);
                    }
                }
            }

            // Classify every SB_CARRY CO net: does it have any fabric (non-dedicated) sink?
            // A sink is dedicated ONLY if it is:
            //   (a) the single primary next SB_CARRY.CI (when no fork exists), OR
            //   (b) a single fusable SB_LUT4 whose I3 == co_net and I1/I2 match that next SB_CARRY
            //       (or a single tail SB_LUT4 on I3 when co_net has no SB_CARRY consumer).
            // Any other consumer (top-level output, DFF, forked SB_CARRY, non-I3 LUT pin, multiple LUTs)
            // forces a carry-to-fabric pass-out LC right after this carry stage, splitting the chain.
            let mut needs_passout: HashSet<CellId> = HashSet::new();
            for &cid in &carry_cells {
                let c = &netlist.cells[cid.0 as usize];
                let Some(Signal::Net(co_net)) = cell_port_signal(netlist, c, "CO") else {
                    continue;
                };
                let top_uses_co = netlist
                    .top_ports
                    .iter()
                    .any(|tp| tp.dir == PortDir::Output && tp.bits.contains(&Signal::Net(co_net)));
                let carry_users = ci_consumers.get(&co_net).map_or(&[][..], Vec::as_slice);
                if top_uses_co || carry_users.len() > 1 {
                    needs_passout.insert(cid);
                    continue;
                }
                let next_carry = carry_users.first().copied();
                let mut dedicated_lut_count = 0usize;
                for u in &netlist.nets[co_net.0 as usize].users {
                    let uc = &netlist.cells[u.cell.0 as usize];
                    let ukind = netlist.interner.resolve(uc.kind);
                    let uport = netlist.interner.resolve(u.port);
                    if Some(u.cell) == next_carry && uport == "CI" {
                        continue;
                    }
                    if ukind == "SB_LUT4" && uport == "I3" && dedicated_lut_count == 0 {
                        if let Some(nc) = next_carry {
                            let ncell = &netlist.cells[nc.0 as usize];
                            let ni0 = cell_port_signal(netlist, ncell, "I0")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            let ni1 = cell_port_signal(netlist, ncell, "I1")
                                .unwrap_or(Signal::Const(ConstBit::Zero));
                            if cell_port_signal(netlist, uc, "I1") == Some(ni0)
                                && cell_port_signal(netlist, uc, "I2") == Some(ni1)
                            {
                                dedicated_lut_count += 1;
                                continue;
                            }
                        } else {
                            // Tail LUT consuming CO on I3 can sit right above the last carry LC.
                            dedicated_lut_count += 1;
                            continue;
                        }
                    }
                    // Anything else (DFF, non-I3 LUT pin, second LUT, non-matching LUT) needs fabric!
                    needs_passout.insert(cid);
                    break;
                }
            }

            // Build primary chain edges: stop chaining whenever a stage needs a fabric pass-out,
            // so all downstream SB_CARRY stages re-enter cleanly via carry-entry LCs!
            let mut primary_next: HashMap<CellId, CellId> = HashMap::new();
            let mut split_heads: HashSet<CellId> = HashSet::new();
            for (&co_net, &drv_cid) in &co_driver {
                if let Some(consumers) = ci_consumers.get(&co_net) {
                    if needs_passout.contains(&drv_cid) {
                        for &branch in consumers {
                            split_heads.insert(branch);
                        }
                    } else if let Some(&first) = consumers.first() {
                        primary_next.insert(drv_cid, first);
                    }
                }
            }

            let mut heads: Vec<CellId> = carry_cells
                .iter()
                .copied()
                .filter(|&cid| {
                    if split_heads.contains(&cid) {
                        return true;
                    }
                    let c = &netlist.cells[cid.0 as usize];
                    match cell_port_signal(netlist, c, "CI") {
                        Some(Signal::Net(ci)) => !co_driver.contains_key(&ci),
                        _ => true,
                    }
                })
                .collect();
            heads.sort();

            for head in heads {
                let mut chain = Vec::new();
                let mut cur = Some(head);
                while let Some(cid) = cur {
                    if !consumed_cells.insert(cid) {
                        return Err(PackError::Failed("cyclic SB_CARRY chain detected".into()));
                    }
                    chain.push(cid);
                    cur = primary_next.get(&cid).copied();
                }

                let mut chain_lcs: Vec<CellId> = Vec::new();
                let head_ci = cell_port_signal(netlist, &netlist.cells[head.0 as usize], "CI")
                    .ok_or_else(|| PackError::Failed("SB_CARRY missing CI port".into()))?;

                let mut initial_const_ci: Option<bool> = None;
                // Track the dedicated COUT net from the previous LC in the chain so
                // STA & archcheck see every inter-stage dedicated COUT -> I3 link.
                let mut prev_ded_cout: Option<NetId> = None;

                match head_ci {
                    Signal::Const(ConstBit::Zero) => initial_const_ci = Some(false),
                    Signal::Const(ConstBit::One) => initial_const_ci = Some(true),
                    Signal::Const(ConstBit::X | ConstBit::Z) => {
                        return Err(PackError::Failed("SB_CARRY CI cannot be X/Z".into()));
                    }
                    Signal::Net(ci_net) => {
                        let entry_lc = out.add_cell(
                            format!("$carry_entry_{}", head.0),
                            "ICESTORM_LC",
                        );
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("LUT_INIT".into(), "0000000000000000".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CARRY_ENABLE".into(), "1".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CIN_CONST".into(), "1".into());
                        out.cells[entry_lc.0 as usize]
                            .params
                            .insert("CIN_SET".into(), "0".into());
                        out.connect(entry_lc, "I1", PortDir::Input, ci_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        out.connect(entry_lc, "I2", PortDir::Input, ci_net)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        let entry_co = out.add_net(format!("$carry_entry_co_{}", head.0));
                        out.connect(entry_lc, "COUT", PortDir::Output, entry_co)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        prev_ded_cout = Some(entry_co);
                        chain_lcs.push(entry_lc);
                    }
                }

                let mut last_co_net: Option<NetId> = None;
                for (step_idx, &carry_cid) in chain.iter().enumerate() {
                    let c = &netlist.cells[carry_cid.0 as usize];
                    let ci_sig = cell_port_signal(netlist, c, "CI");
                    let i0_sig = cell_port_signal(netlist, c, "I0")
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let i1_sig = cell_port_signal(netlist, c, "I1")
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    let co_net = match cell_port_signal(netlist, c, "CO") {
                        Some(Signal::Net(n)) => Some(n),
                        _ => None,
                    };
                    last_co_net = co_net;

                    let fused_lut: Option<CellId> = match ci_sig {
                        Some(Signal::Net(ci_n)) => lut_by_i3.get(&ci_n).and_then(|cands| {
                            cands.iter().copied().find(|&lcid| {
                                if consumed_cells.contains(&lcid) {
                                    return false;
                                }
                                let lc = &netlist.cells[lcid.0 as usize];
                                cell_port_signal(netlist, lc, "I1") == Some(i0_sig)
                                    && cell_port_signal(netlist, lc, "I2") == Some(i1_sig)
                            })
                        }),
                        _ => None,
                    };

                    let lc_cid = out.add_cell(c.hier_name.clone(), "ICESTORM_LC");
                    out.cells[lc_cid.0 as usize]
                        .params
                        .insert("CARRY_ENABLE".into(), "1".into());
                    if step_idx == 0 {
                        if let Some(set_val) = initial_const_ci {
                            out.cells[lc_cid.0 as usize]
                                .params
                                .insert("CIN_CONST".into(), "1".into());
                            out.cells[lc_cid.0 as usize]
                                .params
                                .insert("CIN_SET".into(), if set_val { "1" } else { "0" }.into());
                        }
                    }

                    let mut lut_init: u16 = 0;
                    if let Some(lcid) = fused_lut {
                        consumed_cells.insert(lcid);
                        let lcell = &netlist.cells[lcid.0 as usize];
                        let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                            PackError::Failed(format!(
                                "SB_LUT4 `{}` missing LUT_INIT",
                                lcell.hier_name
                            ))
                        })?;
                        lut_init = parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                        if let Some(sig_i0) = cell_port_signal(netlist, lcell, "I0") {
                            match sig_i0 {
                                Signal::Net(n) => out
                                    .connect(lc_cid, "I0", PortDir::Input, n)
                                    .map_err(|e| PackError::Failed(e.to_string()))?,
                                Signal::Const(ConstBit::Zero) => {
                                    lut_init = fold_lut4_const(lut_init, 0, false);
                                }
                                Signal::Const(ConstBit::One) => {
                                    lut_init = fold_lut4_const(lut_init, 0, true);
                                }
                                Signal::Const(ConstBit::X | ConstBit::Z) => {
                                    return Err(PackError::Failed("X/Z on fused LUT I0".into()));
                                }
                            }
                        }
                        if let Some(Signal::Net(o_net)) = cell_port_signal(netlist, lcell, "O") {
                            out.connect(lc_cid, "O", PortDir::Output, o_net)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        if let Some(ded_in) = prev_ded_cout {
                            out.connect(lc_cid, "I3", PortDir::Input, ded_in)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        } else if let Some(Signal::Net(ci_n)) = ci_sig {
                            out.connect(lc_cid, "I3", PortDir::Input, ci_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                    } else if let Some(ded_in) = prev_ded_cout {
                        // Even without a fused sum LUT, connect dedicated COUT -> I3 so
                        // STA & archcheck observe the carry-chain timing arc explicitly!
                        out.connect(lc_cid, "I3", PortDir::Input, ded_in)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    for (port_name, sig) in [("I1", i0_sig), ("I2", i1_sig)] {
                        let nid = match sig {
                            Signal::Net(n) => n,
                            Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                            Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                            Signal::Const(ConstBit::X | ConstBit::Z) => {
                                return Err(PackError::Failed(format!(
                                    "X/Z constant on SB_CARRY `{}` {port_name}",
                                    c.hier_name
                                )));
                            }
                        };
                        out.connect(lc_cid, port_name, PortDir::Input, nid)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    out.cells[lc_cid.0 as usize]
                        .params
                        .insert("LUT_INIT".into(), format!("{lut_init:016b}"));

                    if let Some(co_n) = co_net {
                        if needs_passout.contains(&carry_cid) {
                            // Drive an internal dedicated COUT net into a pass-out LC at slot+1
                            // whose fabric output `O` drives `co_n`.
                            let ded_co = out.add_net(format!("$carry_ded_co_{}", carry_cid.0));
                            out.connect(lc_cid, "COUT", PortDir::Output, ded_co)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(ded_co);
                            chain_lcs.push(lc_cid);

                            let passout = out.add_cell(
                                format!("$carry_passout_{}", carry_cid.0),
                                "ICESTORM_LC",
                            );
                            // O = I3 -> 0xFF00
                            out.cells[passout.0 as usize]
                                .params
                                .insert("LUT_INIT".into(), "1111111100000000".into());
                            out.connect(passout, "I3", PortDir::Input, ded_co)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            out.connect(passout, "O", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            chain_lcs.push(passout);
                            last_co_net = None;
                            continue;
                        } else {
                            out.connect(lc_cid, "COUT", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(co_n);
                        }
                    } else {
                        prev_ded_cout = None;
                    }
                    chain_lcs.push(lc_cid);
                }

                // Append final carry-sum SB_LUT4 consuming `last_co_net` on I3 (if any).
                if let Some(co_n) = last_co_net {
                    if let Some(cands) = lut_by_i3.get(&co_n) {
                        if let Some(&tail_lcid) =
                            cands.iter().find(|&&lcid| !consumed_cells.contains(&lcid))
                        {
                            consumed_cells.insert(tail_lcid);
                            let lcell = &netlist.cells[tail_lcid.0 as usize];
                            let raw_init = lcell.params.get("LUT_INIT").ok_or_else(|| {
                                PackError::Failed(format!(
                                    "SB_LUT4 `{}` missing LUT_INIT",
                                    lcell.hier_name
                                ))
                            })?;
                            let mut lut_init =
                                parse_exact_bin_param(raw_init, 16, "LUT_INIT")? as u16;
                            let tail_lc = out.add_cell(lcell.hier_name.clone(), "ICESTORM_LC");
                            for p in &lcell.ports {
                                let pname = netlist.interner.resolve(p.port);
                                match p.signal {
                                    Signal::Net(nid) => out
                                        .connect(tail_lc, pname, p.dir, nid)
                                        .map_err(|e| PackError::Failed(e.to_string()))?,
                                    Signal::Const(ConstBit::Zero) => {
                                        let idx = match pname {
                                            "I0" => 0,
                                            "I1" => 1,
                                            "I2" => 2,
                                            "I3" => 3,
                                            _ => continue,
                                        };
                                        lut_init = fold_lut4_const(lut_init, idx, false);
                                    }
                                    Signal::Const(ConstBit::One) => {
                                        let idx = match pname {
                                            "I0" => 0,
                                            "I1" => 1,
                                            "I2" => 2,
                                            "I3" => 3,
                                            _ => continue,
                                        };
                                        lut_init = fold_lut4_const(lut_init, idx, true);
                                    }
                                    Signal::Const(ConstBit::X | ConstBit::Z) => {
                                        return Err(PackError::Failed("X/Z on tail LUT".into()));
                                    }
                                }
                            }
                            out.cells[tail_lc.0 as usize]
                                .params
                                .insert("LUT_INIT".into(), format!("{lut_init:016b}"));
                            chain_lcs.push(tail_lc);
                        }
                    }
                }

                if !chain_lcs.is_empty() {
                    let root = chain_lcs[0];
                    let members = chain_lcs[1..]
                        .iter()
                        .enumerate()
                        .map(|(i, &cid)| {
                            let slot = i + 1;
                            (cid, 0i16, (slot / 8) as i16, (slot % 8) as i16)
                        })
                        .collect();
                    clusters.push(RelativeCluster {
                        root,
                        require_root_z: Some(0),
                        members,
                    });
                }
            }

            // Fail closed on pure carry cycles (no head, so never visited above).
            for &cid in &carry_cells {
                if !consumed_cells.contains(&cid) {
                    return Err(PackError::Failed(format!(
                        "pure cyclic SB_CARRY loop involving cell {cid:?}"
                    )));
                }
            }
        }

        // 2. Lower remaining unconsumed logical cells fail-closed.
        for cell in &netlist.cells {
            if consumed_cells.contains(&cell.id) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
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

        // 3. Insert SB_IO cells for top-level ports and reject surplus/typo PCF entries.
        let mut matched_pcf_ports: HashSet<String> = HashSet::new();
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
                matched_pcf_ports.insert(port_key.clone());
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

        for pcf_port in self.pcf.port_to_pin.keys() {
            if !matched_pcf_ports.contains(pcf_port) && !self.pcf.warn_no_port.contains(pcf_port) {
                return Err(PackError::Failed(format!(
                    "PCF binds unknown port `{pcf_port}` (not in top module; pass `--warn-no-port` if intentional)"
                )));
            }
        }

        let mut pd = PackedDesign::from_netlist(out);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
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
            let desc = self
                .device
                .tile_bits
                .get(&tk)
                .ok_or_else(|| EmitError::Failed(format!("missing tile_bits for {tk:?}")))?;
            let cbits = desc.entries.get(entry_name).ok_or_else(|| {
                EmitError::Failed(format!("missing config entry `{entry_name}` in {tk:?}"))
            })?;
            if let Some(idx) = bit_idx {
                let cb = *cbits.get(idx).ok_or_else(|| {
                    EmitError::Failed(format!("cbit index {idx} out of range for `{entry_name}`"))
                })?;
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
                    ) && !(x == 25 && y == 14)
                    {
                        for lc_idx in 0..8 {
                            let lc_name = format!("LC_{lc_idx}");
                            for i in 0..16 {
                                if (i % 8) >= 4 {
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
                                TileKind::IpCon => format!("Cascade.IPCON_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp0 => format!("Cascade.MULT0_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp1 => format!("Cascade.MULT1_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp2 => format!("Cascade.MULT2_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp3 => format!("Cascade.MULT3_LC0{lc_idx}_inmux02_5"),
                                _ => unreachable!(),
                            };
                            set_entry(&mut grid, x, y, tk, &casc, None, true)?;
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
                    let carry_en = cell.params.get("CARRY_ENABLE").is_some_and(|v| v == "1");
                    let dff_en = cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1");
                    let set_noreset = cell.params.get("SET_NORESET").is_some_and(|v| v == "1");
                    let async_sr = cell.params.get("ASYNC_SR").is_some_and(|v| v == "1");
                    let neg_clk = cell.params.get("NEG_CLK").is_some_and(|v| v == "1");
                    let cin_const = cell.params.get("CIN_CONST").is_some_and(|v| v == "1");
                    let cin_set = cell.params.get("CIN_SET").is_some_and(|v| v == "1");

                    let mut lc = [false; 20];
                    for i in 0..16 {
                        if ((lut_init >> i) & 1) != 0 {
                            lc[LUT_PERM[i]] = true;
                        }
                    }
                    lc[8] = carry_en;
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
                    if cin_const {
                        set_entry(&mut grid, x, y, TileKind::Logic, "CarryInSet", None, cin_set)?;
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

        // Unused pads: IE=false, REN=false, cf_bit_35/39 left unset (matches nextpnr UP5K).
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

        // 3. Emit all routed PIP config bits, checking BOTH 0 and 1 bits of every mux pattern.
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

    fn minimal_logic_chipdb() -> &'static str {
        "\
.device test 2 2 6
.pins p1
a 0 0 0
.logic_tile 1 1
.logic_tile_bits 20 2
LC_0 B0[0] B0[1] B0[2] B0[3] B0[4] B0[5] B0[6] B0[7] B0[8] B0[9] B1[0] B1[1] B1[2] B1[3] B1[4] B1[5] B1[6] B1[7] B1[8] B1[9]
.net 0
1 1 lutff_0/in_0
.net 1
1 1 lutff_0/out
.net 2
1 1 sp0
.net 3
1 1 sp1
.net 4
1 1 lutff_global/clk
.routing 1 1 0 B0[0] B0[1]
01 2
10 3
"
    }

    #[test]
    fn folds_lut4_constants_accurately() {
        let nand_i0_i1: u16 = 0b0111_0111_0111_0111;
        assert_eq!(fold_lut4_const(nand_i0_i1, 0, true), 0b0011_0011_0011_0011);
        assert_eq!(fold_lut4_const(nand_i0_i1, 0, false), 0xFFFF);
    }

    #[test]
    fn pcf_rejects_duplicate_and_unknown_flags() {
        assert!(Ice40Pcf::parse("set_io -foo a 6").is_err());
        assert!(Ice40Pcf::parse("set_io a 6\nset_io a 9").is_err());
        assert!(Ice40Pcf::parse("set_io a 6\nset_io b 6").is_err());
        let ok = Ice40Pcf::parse("set_io --warn-no-port a 6\nset_io b 9").unwrap();
        assert!(ok.warn_no_port.contains("a"));
        assert!(!ok.warn_no_port.contains("b"));
    }

    #[test]
    fn emitter_rejects_conflicting_mux_selections() {
        let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
        let nl = Netlist::new("conflict");
        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        pr.net_pips.insert(NetId(0), vec![PipId(0), PipId(1)]);

        let emitter = Ice40Emitter { device: &dev };
        let err = emitter.emit_config(&dev, &packed, &pr).unwrap_err();
        assert!(err.to_string().contains("config bit conflict"));
    }

    #[test]
    fn archcheck_rejects_incompatible_tile_clocks() {
        let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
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
        pr.cell_to_bel.insert(c0, BelId(0));
        pr.cell_to_bel.insert(c1, BelId(1));

        let err = archcheck(&dev, &arch, &packed, &pr).unwrap_err();
        assert!(err.to_string().contains("incompatible DFF control sets"));
    }

    #[test]
    fn packer_rejects_pure_carry_cycle_and_splits_forks_and_taps() {
        let dev = Ice40Device::from_icestorm_chipdb(minimal_logic_chipdb(), "p1").unwrap();
        let pcf = Ice40Pcf::default();
        let packer = Ice40Packer {
            device: &dev,
            pcf: &pcf,
        };

        // 1. Pure carry cycle (c0.CO -> c1.CI, c1.CO -> c0.CI) has no head and must fail closed.
        let mut cyc = Netlist::new("cyc");
        let n0 = cyc.add_net("n0");
        let n1 = cyc.add_net("n1");
        let c0 = cyc.add_cell("c0", "SB_CARRY");
        let c1 = cyc.add_cell("c1", "SB_CARRY");
        cyc.connect(c0, "CI", PortDir::Input, n1).unwrap();
        cyc.connect(c0, "CO", PortDir::Output, n0).unwrap();
        cyc.connect(c1, "CI", PortDir::Input, n0).unwrap();
        cyc.connect(c1, "CO", PortDir::Output, n1).unwrap();
        let err = packer.pack(&cyc, &dev).unwrap_err();
        assert!(err.to_string().contains("pure cyclic SB_CARRY"));

        // 2. Carry fork (head.CO feeds TWO SB_CARRY.CI branches) + tail-to-DFF:
        //    must emit a pass-out LC at the fork and 3 independent RelativeClusters!
        let mut fork = Netlist::new("fork");
        let a = fork.add_net("a");
        let b = fork.add_net("b");
        let co_fork = fork.add_net("co_fork");
        let co_left = fork.add_net("co_left");
        let co_right = fork.add_net("co_right");
        let clk = fork.add_net("clk");
        let q = fork.add_net("q");

        let c_head = fork.add_cell("c_head", "SB_CARRY");
        fork.connect_signal(c_head, "CI", PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
        fork.connect(c_head, "I0", PortDir::Input, a).unwrap();
        fork.connect(c_head, "I1", PortDir::Input, b).unwrap();
        fork.connect(c_head, "CO", PortDir::Output, co_fork)
            .unwrap();

        let c_l = fork.add_cell("c_l", "SB_CARRY");
        fork.connect(c_l, "CI", PortDir::Input, co_fork).unwrap();
        fork.connect(c_l, "I0", PortDir::Input, a).unwrap();
        fork.connect(c_l, "I1", PortDir::Input, b).unwrap();
        fork.connect(c_l, "CO", PortDir::Output, co_left).unwrap();

        let c_r = fork.add_cell("c_r", "SB_CARRY");
        fork.connect(c_r, "CI", PortDir::Input, co_fork).unwrap();
        fork.connect(c_r, "I0", PortDir::Input, a).unwrap();
        fork.connect(c_r, "I1", PortDir::Input, b).unwrap();
        fork.connect(c_r, "CO", PortDir::Output, co_right).unwrap();

        // Tail-to-DFF on co_left!
        let dff = fork.add_cell("dff", "SB_DFF");
        fork.connect(dff, "C", PortDir::Input, clk).unwrap();
        fork.connect(dff, "D", PortDir::Input, co_left).unwrap();
        fork.connect(dff, "Q", PortDir::Output, q).unwrap();

        let packed = packer.pack(&fork, &dev).unwrap();
        // 3 clusters: c_head(+passout), c_l(entry+c_l+passout), c_r(entry+c_r).
        assert_eq!(packed.clusters.len(), 3);
        let passouts = packed
            .netlist
            .cells
            .iter()
            .filter(|c| c.hier_name.starts_with("$carry_passout_"))
            .count();
        assert_eq!(passouts, 2, "expected pass-out LCs for fork AND tail-to-DFF");
    }
}
