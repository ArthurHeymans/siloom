//! Lattice iCE40 IceStorm `chipdb-*.txt` device graph implementing [`DeviceView`].

use rustc_hash::FxHashMap;
use siloom_physdb::{BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PipId, TileCoord, WireId};
use std::collections::BTreeMap;
use thiserror::Error;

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
    pub(crate) fn asc_header(self) -> Option<&'static str> {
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
    pub entries: FxHashMap<String, Vec<CBit>>,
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
    pub tile_bits: FxHashMap<TileKind, TileBitsDesc>,
    pub bels: Vec<Ice40Bel>,
    pub io_bel_at: FxHashMap<(u16, u16, u8), BelId>,
    pub packages: FxHashMap<String, FxHashMap<String, (u16, u16, u8)>>,
    pub ieren: FxHashMap<(u16, u16, u8), (u16, u16, u8)>,
    pub gbufin: FxHashMap<(u16, u16), u8>,
    pub gbufpin: FxHashMap<(u16, u16, u8), u8>,
    pub colbuf: FxHashMap<(u16, u16), (u16, u16)>,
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
    let rest = tok
        .strip_prefix('B')
        .ok_or_else(|| Ice40Error::ChipDbParse {
            line,
            msg: format!("expected B<row>[<col>], got `{tok}`"),
        })?;
    let (row_s, col_rest) = rest
        .split_once('[')
        .ok_or_else(|| Ice40Error::ChipDbParse {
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
        let mut tile_bits: FxHashMap<TileKind, TileBitsDesc> = FxHashMap::default();
        let mut packages: FxHashMap<String, FxHashMap<String, (u16, u16, u8)>> =
            FxHashMap::default();
        let mut ieren: FxHashMap<(u16, u16, u8), (u16, u16, u8)> = FxHashMap::default();
        let mut gbufin: FxHashMap<(u16, u16), u8> = FxHashMap::default();
        let mut gbufpin: FxHashMap<(u16, u16, u8), u8> = FxHashMap::default();
        let mut colbuf: FxHashMap<(u16, u16), (u16, u16)> = FxHashMap::default();
        let mut extra_bits: Vec<ExtraBit> = Vec::new();
        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_coord_set: Vec<bool> = Vec::new();
        let mut wire_downhill: Vec<Vec<PipId>> = Vec::new();
        let mut pips: Vec<Ice40Pip> = Vec::new();
        let mut next_switch_id: u32 = 0;

        let mut named_tile_wires: FxHashMap<(u16, u16, String), WireId> = FxHashMap::default();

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
                                entries: FxHashMap::default(),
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
                    if let Some(&prev) = pkg_map.get(&pin)
                        && prev != (x, y, z)
                    {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!(
                                "conflicting duplicate pin `{pin}` in package `{pkg}`: {:?} vs ({x},{y},{z})",
                                prev
                            ),
                        });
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
        let mut io_bel_at: FxHashMap<(u16, u16, u8), BelId> = FxHashMap::default();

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
