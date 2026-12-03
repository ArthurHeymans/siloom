//! Lattice iCE40 IceStorm `chipdb-*.txt` device graph implementing [`DeviceView`].

use crate::timing::Ice40SpeedGrade;
use rustc_hash::FxHashMap;
use siloom_physdb::{BelId, DelayPair, DeviceMeta, DeviceView, PipId, TileCoord, WireId};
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

impl From<Ice40Error> for siloom_pack::PackError {
    fn from(e: Ice40Error) -> Self {
        Self::Failed(e.to_string())
    }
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
    pub is_clock: bool,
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

/// Configuration metadata resolved from an IceStorm `.extra_cell` section
/// (`PLL`, `MAC16`, `SPRAM`, `HFOSC`, `LFOSC`, `WARMBOOT`, etc.).
#[derive(Debug, Clone, Default)]
pub struct ExtraCellMeta {
    /// Named config bit references (`param_bit_name -> (tile_x, tile_y, cbit_name)`).
    pub config_bits: BTreeMap<String, (u16, u16, String)>,
    /// PLL Port A IO pad site `(x, y, z)` if present.
    pub pllout_a: Option<(u16, u16, u8)>,
    /// PLL Port B IO pad site `(x, y, z)` if present.
    pub pllout_b: Option<(u16, u16, u8)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WireClass {
    Other,
    Global,
    Glb2Local,
    Fabout,
    Span4H,
    Span4V,
    Span12,
    Local,
    LcIn,
    CarryOut,
    CarryInMux,
    Clk,
    IpClk,
    Cen,
    Sr,
    IoOut,
}

impl WireClass {
    fn from_segment(name: &str) -> Self {
        if name.starts_with("glb_netwk_") {
            Self::Global
        } else if name.starts_with("glb2local_") {
            Self::Glb2Local
        } else if name == "fabout" {
            Self::Fabout
        } else if name.starts_with("sp12_")
            || name.starts_with("span12_horz_")
            || name.starts_with("span12_vert_")
        {
            Self::Span12
        } else if name.starts_with("sp4_h_") || name.starts_with("span4_horz_") {
            Self::Span4H
        } else if name.starts_with("sp4_v_")
            || name.starts_with("sp4_r_v_")
            || name.starts_with("span4_vert_")
        {
            Self::Span4V
        } else if name.starts_with("local_") {
            Self::Local
        } else if name == "clk" {
            Self::IpClk
        } else if name == "lutff_global/clk"
            || name == "io_global/inclk"
            || name == "io_global/outclk"
            || name == "ram/RCLK"
            || name == "ram/WCLK"
        {
            Self::Clk
        } else if name == "lutff_global/cen"
            || name == "io_global/cen"
            || name == "ram/RCLKE"
            || name == "ram/WCLKE"
        {
            Self::Cen
        } else if name == "lutff_global/s_r"
            || name == "io_global/latch"
            || name == "ram/RE"
            || name == "ram/WE"
        {
            Self::Sr
        } else if name == "carry_in_mux" {
            Self::CarryInMux
        } else if name == "carry_in" || (name.starts_with("lutff_") && name.ends_with("/cout")) {
            Self::CarryOut
        } else if (name.starts_with("lutff_") && name.contains("/in_"))
            || name.starts_with("ram/MASK_")
            || name.starts_with("ram/RADDR_")
            || name.starts_with("ram/WADDR_")
            || name.starts_with("ram/WDATA_")
        {
            Self::LcIn
        } else if name.starts_with("io_")
            && (name.contains("/D_OUT_") || name.ends_with("/OUT_ENB"))
        {
            Self::IoOut
        } else {
            Self::Other
        }
    }

    fn priority(self) -> u8 {
        match self {
            Self::Other => 0,
            Self::Local => 1,
            Self::Span4H | Self::Span4V => 2,
            Self::Span12 => 3,
            Self::LcIn | Self::IoOut => 4,
            Self::CarryOut | Self::CarryInMux => 5,
            Self::Cen | Self::Sr => 6,
            Self::IpClk => 7,
            Self::Clk => 8,
            Self::Fabout => 9,
            Self::Glb2Local => 10,
            Self::Global => 11,
        }
    }
}

fn should_index_wire_name(wname: &str) -> bool {
    !(wname.starts_with("sp4_")
        || wname.starts_with("sp12_")
        || wname.starts_with("span4_")
        || wname.starts_with("span12_")
        || wname.starts_with("local_")
        || wname.starts_with("logic_op_"))
}

struct RawExtraCell {
    x: u16,
    y: u16,
    z: u8,
    cell_type: String,
    locked_packages: Vec<String>,
    pllout_a: Option<(u16, u16, u8)>,
    pllout_b: Option<(u16, u16, u8)>,
    entries: Vec<(String, u16, u16, String)>,
}

#[derive(Debug, Clone)]
pub struct Ice40Device {
    pub meta: DeviceMeta,
    pub device_code: String,
    pub tiles: Vec<TileKind>, // [y * width + x]
    pub tile_bits: FxHashMap<TileKind, TileBitsDesc>,
    pub bels: Vec<Ice40Bel>,
    pub io_bel_at: FxHashMap<(u16, u16, u8), BelId>,
    pub gb_bel_by_net: [Option<BelId>; 8],
    pub gb_net_by_bel: FxHashMap<BelId, u8>,
    pub glb_wire_to_net: FxHashMap<WireId, u8>,
    pub ram_write_in_ramb: FxHashMap<BelId, bool>,
    pub extra_cell_meta: FxHashMap<BelId, ExtraCellMeta>,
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

fn format_part_name(device_code: &str) -> String {
    match device_code {
        "5k" => "iCE40UP5K".into(),
        "3k" => "iCE40UP3K".into(),
        "u4k" => "iCE40U4K".into(),
        "384" => "iCE40LP384".into(),
        "lm4k" => "iCE40LM4K".into(),
        other => format!("iCE40{}", other.to_uppercase()),
    }
}

fn is_config_bit_target(target: &str) -> bool {
    target.starts_with("CBIT_")
        || target.starts_with("PLLCONFIG_")
        || target.starts_with("cbit2usealt_in_")
        || target.starts_with("SDA_")
}

fn extra_cell_bel_kind(cell_type: &str) -> String {
    match cell_type {
        "PLL" => "ICESTORM_PLL".into(),
        "SPRAM" => "SB_SPRAM256KA".into(),
        "MAC16" => "SB_MAC16".into(),
        "HFOSC" => "SB_HFOSC".into(),
        "LFOSC" => "SB_LFOSC".into(),
        "WARMBOOT" => "SB_WARMBOOT".into(),
        "RGBA_DRV" => "SB_RGBA_DRV".into(),
        other => other.to_owned(),
    }
}

impl Ice40Device {
    /// Strictly parse an IceStorm `chipdb-*.txt` file (e.g. `chipdb-5k.txt`),
    /// inferring the default speed grade from `.device`.
    pub fn from_icestorm_chipdb(src: &str, package: &str) -> Result<Self, Ice40Error> {
        Self::parse_icestorm_chipdb(src, package, None)
    }

    /// Strictly parse an IceStorm `chipdb-*.txt` file with an explicit silicon
    /// speed grade (e.g. [`Ice40SpeedGrade::Hx`] vs [`Ice40SpeedGrade::Lp`]
    /// on `1k`/`8k` devices) for interconnect PIP timing.
    pub fn from_icestorm_chipdb_with_speed(
        src: &str,
        package: &str,
        speed: Ice40SpeedGrade,
    ) -> Result<Self, Ice40Error> {
        Self::parse_icestorm_chipdb(src, package, Some(speed))
    }

    fn parse_icestorm_chipdb(
        src: &str,
        package: &str,
        speed_override: Option<Ice40SpeedGrade>,
    ) -> Result<Self, Ice40Error> {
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
        let mut raw_extra_cells: Vec<RawExtraCell> = Vec::new();
        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_coord_set: Vec<bool> = Vec::new();
        let mut wire_classes: Vec<WireClass> = Vec::new();
        let mut wire_downhill: Vec<Vec<PipId>> = Vec::new();
        let mut pips: Vec<Ice40Pip> = Vec::new();
        let mut next_switch_id: u32 = 0;

        let mut named_tile_wires: FxHashMap<(u16, u16, String), WireId> = FxHashMap::default();
        let mut tile_ram_wires: FxHashMap<(u16, u16), Vec<(String, WireId)>> = FxHashMap::default();
        let mut glb_wires: [Option<WireId>; 8] = [None; 8];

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
            ExtraCell(usize),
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
                        wire_classes = vec![WireClass::Other; num_wires];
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
                    ".extra_cell" => {
                        // Two forms exist in IceStorm chipdb:
                        //   .extra_cell <x> <y> <TYPE>       (e.g. PLL -> z=3, WARMBOOT -> z=0)
                        //   .extra_cell <x> <y> <z> <TYPE>   (e.g. MAC16, SPRAM, HFOSC, LFOSC)
                        let (x, y, z, cell_type) = match toks.len() {
                            4 => {
                                let x = parse_u16(toks[1], line_no, "extra_cell x")?;
                                let y = parse_u16(toks[2], line_no, "extra_cell y")?;
                                let cell_type = toks[3].to_owned();
                                let z = if cell_type == "PLL" { 3 } else { 0 };
                                (x, y, z, cell_type)
                            }
                            5 => {
                                let x = parse_u16(toks[1], line_no, "extra_cell x")?;
                                let y = parse_u16(toks[2], line_no, "extra_cell y")?;
                                let z = parse_u8(toks[3], line_no, "extra_cell z")?;
                                let cell_type = toks[4].to_owned();
                                (x, y, z, cell_type)
                            }
                            _ => {
                                return Err(Ice40Error::ChipDbParse {
                                    line: line_no,
                                    msg: "expected `.extra_cell <x> <y> [z] <TYPE>`".into(),
                                });
                            }
                        };
                        check_xy(x, y, width, height, line_no, ".extra_cell")?;
                        let ec_idx = raw_extra_cells.len();
                        raw_extra_cells.push(RawExtraCell {
                            x,
                            y,
                            z,
                            cell_type,
                            locked_packages: Vec::new(),
                            pllout_a: None,
                            pllout_b: None,
                            entries: Vec::new(),
                        });
                        sec = Section::ExtraCell(ec_idx);
                    }
                    ".iolatch" => sec = Section::Ignored,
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
                Section::ExtraCell(ec_idx) => {
                    let toks: Vec<&str> = line.split_whitespace().collect();
                    let ec = &mut raw_extra_cells[*ec_idx];
                    if toks[0] == "LOCKED" {
                        for &pkg_name in &toks[1..] {
                            ec.locked_packages.push(pkg_name.to_owned());
                        }
                    } else if toks.len() == 4 && matches!(toks[0], "PLLOUT_A" | "PLLOUT_B") {
                        let px = parse_u16(toks[1], line_no, "pllout x")?;
                        let py = parse_u16(toks[2], line_no, "pllout y")?;
                        let pz = parse_u8(toks[3], line_no, "pllout z")?;
                        check_xy(px, py, width, height, line_no, toks[0])?;
                        if toks[0] == "PLLOUT_A" {
                            ec.pllout_a = Some((px, py, pz));
                        } else {
                            ec.pllout_b = Some((px, py, pz));
                        }
                    } else if toks.len() == 4 {
                        let ex = parse_u16(toks[1], line_no, "extra_cell entry x")?;
                        let ey = parse_u16(toks[2], line_no, "extra_cell entry y")?;
                        check_xy(ex, ey, width, height, line_no, ".extra_cell entry")?;
                        ec.entries
                            .push((toks[0].to_owned(), ex, ey, toks[3].to_owned()));
                    } else {
                        return Err(Ice40Error::ChipDbParse {
                            line: line_no,
                            msg: format!("malformed .extra_cell line: `{line}`"),
                        });
                    }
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
                    let wclass = WireClass::from_segment(wname);
                    if wclass.priority() > wire_classes[widx].priority() {
                        wire_classes[widx] = wclass;
                    }
                    if let Some(rest) = wname.strip_prefix("glb_netwk_")
                        && let Ok(g) = rest.parse::<usize>()
                        && g < 8
                    {
                        glb_wires[g] = Some(*wid);
                    }
                    if let Some(ram_pin) = wname.strip_prefix("ram/") {
                        tile_ram_wires
                            .entry((x, y))
                            .or_default()
                            .push((ram_pin.to_owned(), *wid));
                    }
                    if should_index_wire_name(wname) {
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
                    let speed = speed_override
                        .unwrap_or_else(|| Ice40SpeedGrade::from_device_code(&device_code));
                    let timing = speed.timing();
                    let src_cls = wire_classes[src_w.0 as usize];
                    let dst_cls = wire_classes[dst.0 as usize];
                    let tile_kind = tiles[tile.y as usize * width as usize + tile.x as usize];
                    let is_clock = matches!(src_cls, WireClass::Global)
                        || matches!(
                            dst_cls,
                            WireClass::Global
                                | WireClass::Glb2Local
                                | WireClass::Clk
                                | WireClass::IpClk
                        );
                    let delay_ps = match (src_cls, dst_cls) {
                        (_, WireClass::Fabout | WireClass::IpClk) => 0,
                        (WireClass::Global, WireClass::Glb2Local) => 0,
                        (WireClass::CarryOut, WireClass::LcIn | WireClass::CarryOut) => 0,
                        (WireClass::CarryInMux, WireClass::LcIn) => 0,
                        (WireClass::CarryOut, WireClass::CarryInMux) => timing.pip_carry_in_mux,
                        (WireClass::Span12, WireClass::Span4H | WireClass::Span4V) => {
                            timing.pip_sp12_to_4
                        }
                        (_, WireClass::Span4H) => {
                            if tile_kind == TileKind::Io {
                                timing.pip_io_span4
                            } else {
                                timing.pip_span4_h
                            }
                        }
                        (_, WireClass::Span4V) => {
                            if tile_kind == TileKind::Io {
                                timing.pip_io_span4
                            } else {
                                timing.pip_span4_v
                            }
                        }
                        (_, WireClass::Span12) => timing.pip_span12,
                        (_, WireClass::Local | WireClass::Glb2Local) => timing.pip_local_mux,
                        (_, WireClass::LcIn) => timing.pip_in_mux,
                        (_, WireClass::Clk) => timing.pip_clk_mux,
                        (_, WireClass::Cen) => timing.pip_ce_mux,
                        (_, WireClass::Sr) => timing.pip_sr_mux,
                        (_, WireClass::IoOut) => timing.pip_io_in,
                        _ => {
                            if *is_buffer {
                                timing.pip_in_mux
                            } else {
                                timing.pip_local_mux
                            }
                        }
                    };
                    let pid = PipId(pips.len() as u32);
                    pips.push(Ice40Pip {
                        src: src_w,
                        dst: *dst,
                        delay: crate::timing::Ice40Timing::pip_pair(delay_ps),
                        is_clock,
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
        let mut gb_bel_by_net: [Option<BelId>; 8] = [None; 8];
        let mut gb_net_by_bel: FxHashMap<BelId, u8> = FxHashMap::default();
        let mut ram_write_in_ramb: FxHashMap<BelId, bool> = FxHashMap::default();
        let mut extra_cell_meta: FxHashMap<BelId, ExtraCellMeta> = FxHashMap::default();

        // 1. Tile-resident BELs: ICESTORM_LC, SB_IO, ICESTORM_RAM.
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
                                ("CLOCK_ENABLE", "io_global/cen".to_owned()),
                                ("INPUT_CLK", "io_global/inclk".to_owned()),
                                ("OUTPUT_CLK", "io_global/outclk".to_owned()),
                                ("LATCH_INPUT_VALUE", "io_global/latch".to_owned()),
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
                    TileKind::RamB
                        if y + 1 < height
                            && tiles[(y as usize + 1) * width as usize + x as usize]
                                == TileKind::RamT =>
                    {
                        let mut pins = BTreeMap::new();
                        let mut write_in_ramb = false;
                        if let Some(bot_wires) = tile_ram_wires.get(&(x, y)) {
                            for (pname, wid) in bot_wires {
                                if matches!(pname.as_str(), "WE" | "WCLK") {
                                    write_in_ramb = true;
                                }
                                pins.insert(pname.clone(), *wid);
                            }
                        }
                        if let Some(top_wires) = tile_ram_wires.get(&(x, y + 1)) {
                            for (pname, wid) in top_wires {
                                pins.insert(pname.clone(), *wid);
                            }
                        }
                        let id = BelId(bels.len() as u32);
                        bels.push(Ice40Bel {
                            id,
                            kind: "ICESTORM_RAM".into(),
                            coord,
                            z: 0,
                            pins,
                        });
                        ram_write_in_ramb.insert(id, write_in_ramb);
                    }
                    _ => {}
                }
            }
        }

        // 2. Global buffer BELs (`SB_GB`) from `.gbufin` (deterministic order by glb index).
        let mut gbufin_sorted: Vec<(u8, u16, u16)> =
            gbufin.iter().map(|(&(x, y), &g)| (g, x, y)).collect();
        gbufin_sorted.sort();
        for (glb, x, y) in gbufin_sorted {
            let mut pins = BTreeMap::new();
            if let Some(&w) = named_tile_wires.get(&(x, y, "fabout".to_owned())) {
                pins.insert("USER_SIGNAL_TO_GLOBAL_BUFFER".to_owned(), w);
            }
            if let Some(w) = glb_wires[glb as usize] {
                pins.insert("GLOBAL_BUFFER_OUTPUT".to_owned(), w);
                pins.insert("PACKAGE_PIN".to_owned(), w);
            }
            let id = BelId(bels.len() as u32);
            bels.push(Ice40Bel {
                id,
                kind: "SB_GB".into(),
                coord: TileCoord { x, y },
                z: 2,
                pins,
            });
            gb_bel_by_net[glb as usize] = Some(id);
            gb_net_by_bel.insert(id, glb);
        }

        // 3. Hard IP BELs from `.extra_cell` (`ICESTORM_PLL`, `SB_SPRAM256KA`, `SB_MAC16`, `SB_HFOSC`, ...).
        for ec in raw_extra_cells {
            if ec.locked_packages.iter().any(|p| p == package) {
                continue;
            }
            let bel_kind = extra_cell_bel_kind(&ec.cell_type);
            let mut pins = BTreeMap::new();
            let mut meta = ExtraCellMeta {
                config_bits: BTreeMap::new(),
                pllout_a: ec.pllout_a,
                pllout_b: ec.pllout_b,
            };

            for (name, ex, ey, target) in ec.entries {
                if let Some(&w) = named_tile_wires.get(&(ex, ey, target.clone())) {
                    pins.insert(name, w);
                } else if is_config_bit_target(&target) {
                    meta.config_bits.insert(name, (ex, ey, target));
                }
            }

            if bel_kind == "ICESTORM_PLL" {
                if let Some((ax, ay, az)) = ec.pllout_a {
                    if let Some(&w) = named_tile_wires.get(&(ax, ay, format!("io_{az}/D_IN_0"))) {
                        pins.insert("PLLOUT_A".to_owned(), w);
                        pins.insert("PACKAGEPIN".to_owned(), w);
                    }
                    if let Some(&g) = gbufpin.get(&(ax, ay, az))
                        && let Some(gw) = glb_wires[g as usize]
                    {
                        pins.insert("PLLOUT_A_GLOBAL".to_owned(), gw);
                    }
                }
                if let Some((bx, by, bz)) = ec.pllout_b {
                    if let Some(&w) = named_tile_wires.get(&(bx, by, format!("io_{bz}/D_IN_0"))) {
                        pins.insert("PLLOUT_B".to_owned(), w);
                    }
                    if let Some(&g) = gbufpin.get(&(bx, by, bz))
                        && let Some(gw) = glb_wires[g as usize]
                    {
                        pins.insert("PLLOUT_B_GLOBAL".to_owned(), gw);
                    }
                }
            }

            let id = BelId(bels.len() as u32);
            bels.push(Ice40Bel {
                id,
                kind: bel_kind,
                coord: TileCoord { x: ec.x, y: ec.y },
                z: ec.z,
                pins,
            });
            extra_cell_meta.insert(id, meta);
        }

        let glb_wire_to_net: FxHashMap<WireId, u8> = glb_wires
            .iter()
            .enumerate()
            .filter_map(|(g, w)| w.map(|wid| (wid, g as u8)))
            .collect();
        let resolved_speed =
            speed_override.unwrap_or_else(|| Ice40SpeedGrade::from_device_code(&device_code));
        let speed_grade_str = match resolved_speed {
            Ice40SpeedGrade::Hx => "hx",
            Ice40SpeedGrade::Lp => "lp",
            Ice40SpeedGrade::Up5k => "up5k",
        };

        Ok(Self {
            meta: DeviceMeta {
                family: "ice40".into(),
                part: format_part_name(&device_code),
                package: package.to_owned(),
                speed_grade: speed_grade_str.into(),
                source_version: "icestorm-chipdb".into(),
                width,
                height,
            },
            device_code,
            tiles,
            tile_bits,
            bels,
            io_bel_at,
            gb_bel_by_net,
            gb_net_by_bel,
            glb_wire_to_net,
            ram_write_in_ramb,
            extra_cell_meta,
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

    /// Resolve a package pin name to its `(x, y, z)` IO site coordinates.
    pub fn pin_loc(&self, pin: &str) -> Result<(u16, u16, u8), Ice40Error> {
        let pkg = &self.meta.package;
        self.packages
            .get(pkg)
            .and_then(|m| m.get(pin))
            .copied()
            .ok_or_else(|| Ice40Error::UnknownPin {
                pin: pin.to_owned(),
                pkg: pkg.clone(),
            })
    }

    pub fn pin_bel(&self, pin: &str) -> Result<BelId, Ice40Error> {
        let pkg = &self.meta.package;
        let loc = self.pin_loc(pin)?;
        self.io_bel_at
            .get(&loc)
            .copied()
            .ok_or_else(|| Ice40Error::UnknownPin {
                pin: pin.to_owned(),
                pkg: pkg.clone(),
            })
    }

    /// Find an unlocked `ICESTORM_PLL` BEL whose `PLLOUT_A` pad site matches `loc`.
    pub fn find_pll_bel_for_pad(&self, loc: (u16, u16, u8)) -> Option<BelId> {
        self.bels.iter().find_map(|b| {
            if b.kind == "ICESTORM_PLL"
                && self
                    .extra_cell_meta
                    .get(&b.id)
                    .and_then(|m| m.pllout_a)
                    .is_some_and(|a| a == loc)
            {
                Some(b.id)
            } else {
                None
            }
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
    fn pip_is_clock(&self, pip: PipId) -> bool {
        self.pips.get(pip.0 as usize).is_some_and(|p| p.is_clock)
    }
}
