//! Independent strict parser for IceStorm `chipdb-*.txt` files.
//!
//! This parser shares zero code with `siloom-arch-ice40` so that the verifier
//! decodes `.asc` configuration bits and routing switches independently.

use crate::canon::VerifyError;
use std::collections::BTreeMap;

/// iCE40 tile types present in IceStorm chipdb and `.asc` files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum TileKind {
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
    pub fn from_asc_header(s: &str) -> Option<Self> {
        match s {
            ".logic_tile" => Some(Self::Logic),
            ".io_tile" => Some(Self::Io),
            ".ramb_tile" => Some(Self::RamB),
            ".ramt_tile" => Some(Self::RamT),
            ".dsp0_tile" => Some(Self::Dsp0),
            ".dsp1_tile" => Some(Self::Dsp1),
            ".dsp2_tile" => Some(Self::Dsp2),
            ".dsp3_tile" => Some(Self::Dsp3),
            ".ipcon_tile" => Some(Self::IpCon),
            _ => None,
        }
    }

    pub fn from_tile_bits_header(s: &str) -> Option<Self> {
        match s {
            ".logic_tile_bits" => Some(Self::Logic),
            ".io_tile_bits" => Some(Self::Io),
            ".ramb_tile_bits" => Some(Self::RamB),
            ".ramt_tile_bits" => Some(Self::RamT),
            ".dsp0_tile_bits" => Some(Self::Dsp0),
            ".dsp1_tile_bits" => Some(Self::Dsp1),
            ".dsp2_tile_bits" => Some(Self::Dsp2),
            ".dsp3_tile_bits" => Some(Self::Dsp3),
            ".ipcon_tile_bits" => Some(Self::IpCon),
            _ => None,
        }
    }
}

/// Configuration bit coordinate `B<row>[<col>]` inside a tile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CBit {
    pub row: u8,
    pub col: u8,
}

/// Named configuration bit table for a tile kind (`.*_tile_bits`).
#[derive(Debug, Clone)]
pub struct TileBitsTable {
    pub cols: usize,
    pub rows: usize,
    pub entries: BTreeMap<String, Vec<CBit>>,
}

/// Whether a switch is a directed `.buffer` or bidirectional `.routing` switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwitchKind {
    Buffer,
    Routing,
}

/// A single mux/pass-transistor switch in a tile.
#[derive(Debug, Clone)]
pub struct Switch {
    pub kind: SwitchKind,
    pub tile: (u16, u16),
    pub dst_net: u32,
    pub cbits: Vec<CBit>,
    /// `(pattern_bits_lsb_first_by_cbit_index, src_net_id)`
    pub rows: Vec<(u32, u32)>,
}

/// A wire segment `(x, y, wire_name)` belonging to a chipdb `.net`.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct NetSegment {
    pub x: u16,
    pub y: u16,
    pub name: String,
}

/// Independently parsed IceStorm `chipdb-*.txt` database.
#[derive(Debug, Clone)]
pub struct Ice40BitDb {
    pub device_code: String,
    pub width: u16,
    pub height: u16,
    pub num_nets: u32,
    pub tiles: BTreeMap<(u16, u16), TileKind>,
    pub tile_bits: BTreeMap<TileKind, TileBitsTable>,
    /// `package_name -> (pin_name -> (x, y, z))`
    pub packages: BTreeMap<String, BTreeMap<String, (u16, u16, u8)>>,
    /// `(io_x, io_y, io_z) -> (ieren_x, ieren_y, ieren_z)`
    pub ieren: BTreeMap<(u16, u16, u8), (u16, u16, u8)>,
    /// `(x, y) -> global_net_idx` for fabric-to-global buffers (`fabout`).
    pub gbufin: BTreeMap<(u16, u16), u8>,
    /// `(x, y, z) -> global_net_idx` for global pin buffers.
    pub gbufpin: BTreeMap<(u16, u16, u8), u8>,
    /// `(tile_x, tile_y) -> (colbuf_x, colbuf_y)`
    pub colbuf: BTreeMap<(u16, u16), (u16, u16)>,
    /// IO latch coordinates from `.iolatch`.
    pub iolatch: Vec<(u16, u16)>,
    /// `net_id -> segments`
    pub net_segments: BTreeMap<u32, Vec<NetSegment>>,
    /// `(x, y, wire_name) -> net_id`
    pub wire_to_net: BTreeMap<(u16, u16, String), u32>,
    /// All `.buffer` and `.routing` switches.
    pub switches: Vec<Switch>,
    /// `(bank, addr_x, addr_y) -> name` from `.extra_bits`.
    pub extra_bits: BTreeMap<(u8, u16, u16), String>,
}

fn parse_cbit(tok: &str, line: usize) -> Result<CBit, VerifyError> {
    let rest = tok.strip_prefix('B').ok_or_else(|| {
        VerifyError::Decode(format!(
            "chipdb line {line}: expected B<r>[<c>], got `{tok}`"
        ))
    })?;
    let (r_s, c_rest) = rest.split_once('[').ok_or_else(|| {
        VerifyError::Decode(format!("chipdb line {line}: missing `[` in `{tok}`"))
    })?;
    let c_s = c_rest.strip_suffix(']').ok_or_else(|| {
        VerifyError::Decode(format!("chipdb line {line}: missing `]` in `{tok}`"))
    })?;
    let row: u8 = r_s
        .parse()
        .map_err(|_| VerifyError::Decode(format!("chipdb line {line}: invalid row `{r_s}`")))?;
    let col: u8 = c_s
        .parse()
        .map_err(|_| VerifyError::Decode(format!("chipdb line {line}: invalid col `{c_s}`")))?;
    Ok(CBit { row, col })
}

fn parse_u16(tok: &str, line: usize, what: &str) -> Result<u16, VerifyError> {
    tok.parse()
        .map_err(|_| VerifyError::Decode(format!("chipdb line {line}: invalid {what} `{tok}`")))
}

fn parse_u8(tok: &str, line: usize, what: &str) -> Result<u8, VerifyError> {
    tok.parse()
        .map_err(|_| VerifyError::Decode(format!("chipdb line {line}: invalid {what} `{tok}`")))
}

fn parse_u32(tok: &str, line: usize, what: &str) -> Result<u32, VerifyError> {
    tok.parse()
        .map_err(|_| VerifyError::Decode(format!("chipdb line {line}: invalid {what} `{tok}`")))
}

enum Section {
    /// After a header without a body (`.device`, `.<kind>_tile X Y`).
    None,
    /// Body of a section the verifier does not decode (`.extra_cell`, `.sym`).
    Ignored,
    Pins(String),
    TileBits(TileKind),
    Net(u32),
    Switch(usize),
    Ieren,
    GbufIn,
    GbufPin,
    ColBuf,
    IoLatch,
    ExtraBits,
}

impl Ice40BitDb {
    /// Parse an IceStorm `chipdb-*.txt` file strictly.
    pub fn parse(text: &str) -> Result<Self, VerifyError> {
        let mut device_code: Option<String> = None;
        let mut width: u16 = 0;
        let mut height: u16 = 0;
        let mut num_nets: u32 = 0;
        let mut tiles: BTreeMap<(u16, u16), TileKind> = BTreeMap::new();
        let mut tile_bits: BTreeMap<TileKind, TileBitsTable> = BTreeMap::new();
        let mut packages: BTreeMap<String, BTreeMap<String, (u16, u16, u8)>> = BTreeMap::new();
        let mut ieren: BTreeMap<(u16, u16, u8), (u16, u16, u8)> = BTreeMap::new();
        let mut gbufin: BTreeMap<(u16, u16), u8> = BTreeMap::new();
        let mut gbufpin: BTreeMap<(u16, u16, u8), u8> = BTreeMap::new();
        let mut colbuf: BTreeMap<(u16, u16), (u16, u16)> = BTreeMap::new();
        let mut iolatch: Vec<(u16, u16)> = Vec::new();
        let mut net_segments: BTreeMap<u32, Vec<NetSegment>> = BTreeMap::new();
        let mut wire_to_net: BTreeMap<(u16, u16, String), u32> = BTreeMap::new();
        let mut switches: Vec<Switch> = Vec::new();
        let mut extra_bits: BTreeMap<(u8, u16, u16), String> = BTreeMap::new();

        let mut section = Section::None;

        for (idx, raw_line) in text.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            if line.starts_with('.') {
                let toks: Vec<&str> = line.split_whitespace().collect();
                match toks[0] {
                    ".device" => {
                        if toks.len() < 5 {
                            return Err(VerifyError::Decode(format!(
                                "chipdb line {line_no}: expected `.device <code> <w> <h> <nets>`"
                            )));
                        }
                        device_code = Some(toks[1].to_owned());
                        width = parse_u16(toks[2], line_no, "width")?;
                        height = parse_u16(toks[3], line_no, "height")?;
                        num_nets = parse_u32(toks[4], line_no, "num_nets")?;
                        section = Section::None;
                    }
                    ".pins" => {
                        if toks.len() < 2 {
                            return Err(VerifyError::Decode(format!(
                                "chipdb line {line_no}: missing package name"
                            )));
                        }
                        let pkg = toks[1].to_owned();
                        packages.entry(pkg.clone()).or_default();
                        section = Section::Pins(pkg);
                    }
                    ".ieren" => section = Section::Ieren,
                    ".gbufin" => section = Section::GbufIn,
                    ".gbufpin" => section = Section::GbufPin,
                    ".colbuf" => section = Section::ColBuf,
                    ".iolatch" => section = Section::IoLatch,
                    ".extra_bits" => section = Section::ExtraBits,
                    ".extra_cell" | ".sym" => section = Section::Ignored,
                    ".net" => {
                        if toks.len() < 2 {
                            return Err(VerifyError::Decode(format!(
                                "chipdb line {line_no}: missing net id"
                            )));
                        }
                        let nid = parse_u32(toks[1], line_no, "net_id")?;
                        net_segments.entry(nid).or_default();
                        section = Section::Net(nid);
                    }
                    ".buffer" | ".routing" => {
                        if toks.len() < 5 {
                            return Err(VerifyError::Decode(format!(
                                "chipdb line {line_no}: malformed switch header `{line}`"
                            )));
                        }
                        let kind = if toks[0] == ".buffer" {
                            SwitchKind::Buffer
                        } else {
                            SwitchKind::Routing
                        };
                        let x = parse_u16(toks[1], line_no, "tile x")?;
                        let y = parse_u16(toks[2], line_no, "tile y")?;
                        let dst_net = parse_u32(toks[3], line_no, "dst_net")?;
                        let mut cbits = Vec::with_capacity(toks.len() - 4);
                        for &t in &toks[4..] {
                            cbits.push(parse_cbit(t, line_no)?);
                        }
                        if cbits.len() > 32 {
                            return Err(VerifyError::Decode(format!(
                                "chipdb line {line_no}: switch has {} cbits (max 32)",
                                cbits.len()
                            )));
                        }
                        let sw_idx = switches.len();
                        switches.push(Switch {
                            kind,
                            tile: (x, y),
                            dst_net,
                            cbits,
                            rows: Vec::new(),
                        });
                        section = Section::Switch(sw_idx);
                    }
                    hdr => {
                        if let Some(tk) = TileKind::from_asc_header(hdr) {
                            if toks.len() < 3 {
                                return Err(VerifyError::Decode(format!(
                                    "chipdb line {line_no}: missing tile coords"
                                )));
                            }
                            let x = parse_u16(toks[1], line_no, "tile x")?;
                            let y = parse_u16(toks[2], line_no, "tile y")?;
                            tiles.insert((x, y), tk);
                            section = Section::None;
                        } else if let Some(tk) = TileKind::from_tile_bits_header(hdr) {
                            if toks.len() < 3 {
                                return Err(VerifyError::Decode(format!(
                                    "chipdb line {line_no}: missing tile_bits dimensions"
                                )));
                            }
                            let cols = toks[1].parse::<usize>().map_err(|_| {
                                VerifyError::Decode(format!(
                                    "chipdb line {line_no}: invalid cols `{}`",
                                    toks[1]
                                ))
                            })?;
                            let rows = toks[2].parse::<usize>().map_err(|_| {
                                VerifyError::Decode(format!(
                                    "chipdb line {line_no}: invalid rows `{}`",
                                    toks[2]
                                ))
                            })?;
                            tile_bits.insert(
                                tk,
                                TileBitsTable {
                                    cols,
                                    rows,
                                    entries: BTreeMap::new(),
                                },
                            );
                            section = Section::TileBits(tk);
                        } else {
                            return Err(VerifyError::Unsupported(format!(
                                "chipdb line {line_no}: unknown section `{hdr}`"
                            )));
                        }
                    }
                }
                continue;
            }

            let toks: Vec<&str> = line.split_whitespace().collect();
            match &section {
                Section::None => {
                    return Err(VerifyError::Decode(format!(
                        "chipdb line {line_no}: data line `{line}` outside a section"
                    )));
                }
                Section::Ignored => {}
                Section::ExtraBits => {
                    let &[name, bank, ax, ay] = toks.as_slice() else {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<function> <bank> <x> <y>` in .extra_bits"
                        )));
                    };
                    let bank = parse_u8(bank, line_no, "extra_bit bank")?;
                    let ax = parse_u16(ax, line_no, "extra_bit x")?;
                    let ay = parse_u16(ay, line_no, "extra_bit y")?;
                    extra_bits.insert((bank, ax, ay), name.to_owned());
                }
                Section::Pins(pkg) => {
                    if toks.len() < 4 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<pin> <x> <y> <z>`"
                        )));
                    }
                    let pin = toks[0].to_owned();
                    let x = parse_u16(toks[1], line_no, "pin x")?;
                    let y = parse_u16(toks[2], line_no, "pin y")?;
                    let z = parse_u8(toks[3], line_no, "pin z")?;
                    packages
                        .get_mut(pkg)
                        .expect("package inserted")
                        .insert(pin, (x, y, z));
                }
                Section::TileBits(tk) => {
                    if toks.len() < 2 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<name> B<r>[<c>]...`"
                        )));
                    }
                    let name = toks[0].to_owned();
                    let mut cbits = Vec::with_capacity(toks.len() - 1);
                    for &t in &toks[1..] {
                        cbits.push(parse_cbit(t, line_no)?);
                    }
                    tile_bits
                        .get_mut(tk)
                        .expect("tile_bits inserted")
                        .entries
                        .insert(name, cbits);
                }
                Section::Net(nid) => {
                    if toks.len() < 3 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<x> <y> <wire_name>`"
                        )));
                    }
                    let x = parse_u16(toks[0], line_no, "seg x")?;
                    let y = parse_u16(toks[1], line_no, "seg y")?;
                    let name = toks[2].to_owned();
                    wire_to_net.insert((x, y, name.clone()), *nid);
                    net_segments
                        .get_mut(nid)
                        .expect("net inserted")
                        .push(NetSegment { x, y, name });
                }
                Section::Switch(sw_idx) => {
                    if toks.len() < 2 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<pattern> <src_net>`"
                        )));
                    }
                    let sw = &mut switches[*sw_idx];
                    let pat_str = toks[0];
                    if pat_str.len() != sw.cbits.len() {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: pattern `{pat_str}` width != {} cbits",
                            sw.cbits.len()
                        )));
                    }
                    // In IceStorm chipdb, bit `i` of the pattern string (left-to-right)
                    // corresponds to `cbits[i]`.
                    let mut pattern: u32 = 0;
                    for (bit_i, ch) in pat_str.bytes().enumerate() {
                        match ch {
                            b'0' => {}
                            b'1' => pattern |= 1u32 << bit_i,
                            _ => {
                                return Err(VerifyError::Decode(format!(
                                    "chipdb line {line_no}: invalid pattern bit `{}`",
                                    ch as char
                                )));
                            }
                        }
                    }
                    let src_net = parse_u32(toks[1], line_no, "src_net")?;
                    sw.rows.push((pattern, src_net));
                }
                Section::Ieren => {
                    if toks.len() < 6 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected 6 coords in .ieren"
                        )));
                    }
                    let iox = parse_u16(toks[0], line_no, "iox")?;
                    let ioy = parse_u16(toks[1], line_no, "ioy")?;
                    let ioz = parse_u8(toks[2], line_no, "ioz")?;
                    let erx = parse_u16(toks[3], line_no, "erx")?;
                    let ery = parse_u16(toks[4], line_no, "ery")?;
                    let erz = parse_u8(toks[5], line_no, "erz")?;
                    ieren.insert((iox, ioy, ioz), (erx, ery, erz));
                }
                Section::GbufIn => {
                    if toks.len() < 3 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<x> <y> <glb>`"
                        )));
                    }
                    let x = parse_u16(toks[0], line_no, "gbufin x")?;
                    let y = parse_u16(toks[1], line_no, "gbufin y")?;
                    let g = parse_u8(toks[2], line_no, "gbufin glb")?;
                    gbufin.insert((x, y), g);
                }
                Section::GbufPin => {
                    if toks.len() < 4 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<x> <y> <z> <glb>`"
                        )));
                    }
                    let x = parse_u16(toks[0], line_no, "gbufpin x")?;
                    let y = parse_u16(toks[1], line_no, "gbufpin y")?;
                    let z = parse_u8(toks[2], line_no, "gbufpin z")?;
                    let g = parse_u8(toks[3], line_no, "gbufpin glb")?;
                    gbufpin.insert((x, y, z), g);
                }
                Section::ColBuf => {
                    if toks.len() < 4 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<sx> <sy> <dx> <dy>`"
                        )));
                    }
                    let sx = parse_u16(toks[0], line_no, "colbuf sx")?;
                    let sy = parse_u16(toks[1], line_no, "colbuf sy")?;
                    let dx = parse_u16(toks[2], line_no, "colbuf dx")?;
                    let dy = parse_u16(toks[3], line_no, "colbuf dy")?;
                    colbuf.insert((dx, dy), (sx, sy));
                }
                Section::IoLatch => {
                    if toks.len() < 2 {
                        return Err(VerifyError::Decode(format!(
                            "chipdb line {line_no}: expected `<x> <y>` in .iolatch"
                        )));
                    }
                    let x = parse_u16(toks[0], line_no, "iolatch x")?;
                    let y = parse_u16(toks[1], line_no, "iolatch y")?;
                    iolatch.push((x, y));
                }
            }
        }

        let device_code = device_code
            .ok_or_else(|| VerifyError::Decode("chipdb missing .device header".into()))?;

        // Bounds-check all net IDs strictly against declared `num_nets`.
        for &nid in net_segments.keys() {
            if nid >= num_nets {
                return Err(VerifyError::Decode(format!(
                    "chipdb .net {nid} out of bounds (declared num_nets={num_nets})"
                )));
            }
        }
        for sw in &switches {
            if sw.dst_net >= num_nets {
                return Err(VerifyError::Decode(format!(
                    "chipdb switch dst_net {} out of bounds (declared num_nets={num_nets})",
                    sw.dst_net
                )));
            }
            for &(_, src_net) in &sw.rows {
                if src_net >= num_nets {
                    return Err(VerifyError::Decode(format!(
                        "chipdb switch src_net {src_net} out of bounds (declared num_nets={num_nets})"
                    )));
                }
            }
        }

        Ok(Self {
            device_code,
            width,
            height,
            num_nets,
            tiles,
            tile_bits,
            packages,
            ieren,
            gbufin,
            gbufpin,
            colbuf,
            iolatch,
            net_segments,
            wire_to_net,
            switches,
            extra_bits,
        })
    }
}
