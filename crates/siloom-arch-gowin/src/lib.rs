//! Gowin FPGA architecture support (Track B smoke: `GW1N-9C` / Tang Nano 9K):
//! - Strict `.gwdb` device graph parser (exported from Apycula) implementing [`DeviceView`].
//! - Strict `.cst` constraint parser (`IO_LOC "port" pin;`).
//! - `GowinArch`, `GowinPacker` (`LUT1..4`, `DFF*`, `ALU` carry chains,
//!   `MUX2_LUT5..8` wide-LUT trees, `VCC`/`GND`, `IBUF`, `OBUF`), and `GowinEmitter` emitting
//!   `gowin_pack`-compatible PNR JSON (`NEXTPNR_BEL` + `ROUTING`).
//! - [`GowinDb`]: device + vendor naming, implemented by the text-parsed
//!   [`GowinDevice`] and the zero-copy `rkyv` [`GowinArchivedDevice`].
#![allow(unsafe_code)]

mod apycula;
mod cst;
mod legality;
mod timing;

pub use cst::GowinCst;
use legality::{DffSig, check_gowin_move_legality, dff_sig, is_registered_dsp};
pub use legality::{
    check_gowin_cls_legality, check_gowin_dsp_legality, check_gowin_placement_legality,
    check_gowin_slice_legality,
};
pub use timing::GowinTiming;

use serde_json::{Map, Value, json};
use siloom_archive::LoadedArchive;
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_pack::{BitstreamEmitter, EmitError, PackError, Packer};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PackedDesign, PipId, PlacedRouted,
    RelativeCluster, TileBelIndex, TileCoord, WireId,
};
use std::collections::{BTreeMap, HashMap, HashSet};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum GowinError {
    #[error("malformed gwdb line {line}: {msg}")]
    DbParse { line: usize, msg: String },
    #[error("CST parse error on line {line}: {msg}")]
    CstParse { line: usize, msg: String },
    #[error("pin `{pin}` not found in package `{pkg}`")]
    UnknownPin { pin: String, pkg: String },
    #[error("Gowin archive error: {0}")]
    Archive(String),
}

#[derive(Debug, Clone)]
pub struct GowinBel {
    pub id: BelId,
    pub kind: String,
    pub name: String, // e.g. "LUT0", "IOBA"
    pub coord: TileCoord,
    pub z: u16,
    pub pins: BTreeMap<String, WireId>,
}

#[derive(Debug, Clone)]
pub struct GowinPip {
    pub src: WireId,
    pub dst: WireId,
    pub tile: TileCoord,
    pub dst_local: String,
    pub src_local: String,
    pub delay: DelayPair,
    pub is_clock: bool,
}

#[derive(Debug, Clone)]
pub struct GowinDevice {
    pub meta: DeviceMeta,
    pub family_code: String,
    pub bels: Vec<GowinBel>,
    pub bel_by_loc_name: HashMap<(u16, u16, String), BelId>,
    pub pin_to_bel: HashMap<String, BelId>,
    pub wire_coords: Vec<TileCoord>,
    pub wire_names: Vec<String>,
    pub wire_downhill: Vec<Vec<PipId>>,
    pub pips: Vec<GowinPip>,
    pub timing: GowinTiming,
}

impl GowinDevice {
    pub fn from_gwdb(src: &str) -> Result<Self, GowinError> {
        let mut family_code = String::new();
        let mut part = String::new();
        let mut package = String::new();
        let mut speed_grade = String::new();
        let mut width: u16 = 0;
        let mut height: u16 = 0;
        let mut expected_nw: Option<usize> = None;
        let mut expected_nb: Option<usize> = None;
        let mut expected_np: Option<usize> = None;

        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_names: Vec<String> = Vec::new();
        let mut wire_downhill: Vec<Vec<PipId>> = Vec::new();
        let mut bels: Vec<GowinBel> = Vec::new();
        let mut bel_by_loc_name: HashMap<(u16, u16, String), BelId> = HashMap::new();
        let mut pin_to_bel: HashMap<String, BelId> = HashMap::new();
        let mut pips: Vec<GowinPip> = Vec::new();

        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            match toks[0] {
                "DEVICE" => {
                    if expected_nw.is_some() {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "duplicate DEVICE header".into(),
                        });
                    }
                    if toks.len() != 10 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg:
                                "expected DEVICE <fam> <part> <pkg> <speed> <w> <h> <nw> <nb> <np>"
                                    .into(),
                        });
                    }
                    family_code = toks[1].to_owned();
                    part = toks[2].to_owned();
                    package = toks[3].to_owned();
                    speed_grade = toks[4].to_owned();
                    width = toks[5].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad width".into(),
                    })?;
                    height = toks[6].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad height".into(),
                    })?;
                    let nw: usize = toks[7].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad num_wires".into(),
                    })?;
                    let nb: usize = toks[8].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad num_bels".into(),
                    })?;
                    let np: usize = toks[9].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad num_pips".into(),
                    })?;
                    expected_nw = Some(nw);
                    expected_nb = Some(nb);
                    expected_np = Some(np);
                    // Cap preallocation to avoid capacity-overflow panics on untrusted headers.
                    let cap_nw = nw.min(1 << 20);
                    let cap_nb = nb.min(1 << 18);
                    let cap_np = np.min(1 << 22);
                    wire_coords.reserve(cap_nw);
                    wire_names.reserve(cap_nw);
                    wire_downhill.reserve(cap_nw);
                    bels.reserve(cap_nb);
                    pips.reserve(cap_np);
                }
                "W" => {
                    if toks.len() != 4 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected W <x> <y> <name>".into(),
                        });
                    }
                    let x: u16 = toks[1].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad wire x".into(),
                    })?;
                    let y: u16 = toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad wire y".into(),
                    })?;
                    if x >= width || y >= height {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("wire coord ({x},{y}) out of bounds ({width}x{height})"),
                        });
                    }
                    wire_coords.push(TileCoord { x, y });
                    wire_names.push(toks[3].to_owned());
                    wire_downhill.push(Vec::new());
                }
                "B" => {
                    if toks.len() < 6 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected B <x> <y> <z> <kind> <name> [pin=wid...]".into(),
                        });
                    }
                    let x: u16 = toks[1].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad bel x".into(),
                    })?;
                    let y: u16 = toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad bel y".into(),
                    })?;
                    let z: u16 = toks[3].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad bel z".into(),
                    })?;
                    if x >= width || y >= height {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("bel coord ({x},{y}) out of bounds ({width}x{height})"),
                        });
                    }
                    let kind = toks[4].to_owned();
                    let name = toks[5].to_owned();
                    let mut pins = BTreeMap::new();
                    for &pt in &toks[6..] {
                        let (pn, ws) = pt.split_once('=').ok_or_else(|| GowinError::DbParse {
                            line: line_no,
                            msg: format!("bad pin spec `{pt}`"),
                        })?;
                        let wid: u32 = ws.parse().map_err(|_| GowinError::DbParse {
                            line: line_no,
                            msg: format!("bad wire id `{ws}`"),
                        })?;
                        if (wid as usize) >= wire_coords.len() {
                            return Err(GowinError::DbParse {
                                line: line_no,
                                msg: format!("bel pin `{pn}` wire id {wid} out of bounds"),
                            });
                        }
                        if pins.insert(pn.to_owned(), WireId(wid)).is_some() {
                            return Err(GowinError::DbParse {
                                line: line_no,
                                msg: format!("duplicate BEL pin `{pn}` on X{x}Y{y}/{name}"),
                            });
                        }
                    }
                    let id = BelId(bels.len() as u32);
                    if bel_by_loc_name.insert((x, y, name.clone()), id).is_some() {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("duplicate BEL X{x}Y{y}/{name}"),
                        });
                    }
                    bels.push(GowinBel {
                        id,
                        kind,
                        name,
                        coord: TileCoord { x, y },
                        z,
                        pins,
                    });
                }
                "PIN" => {
                    if toks.len() != 5 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected PIN <num> <x> <y> <bel_name>".into(),
                        });
                    }
                    let pin = toks[1].to_owned();
                    let x: u16 = toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pin x".into(),
                    })?;
                    let y: u16 = toks[3].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pin y".into(),
                    })?;
                    let bname = toks[4].to_owned();
                    let &bid = bel_by_loc_name.get(&(x, y, bname.clone())).ok_or_else(|| {
                        GowinError::DbParse {
                            line: line_no,
                            msg: format!("PIN `{pin}` references unknown BEL X{x}Y{y}/{bname}"),
                        }
                    })?;
                    if pin_to_bel.insert(pin.clone(), bid).is_some() {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("duplicate PIN `{pin}`"),
                        });
                    }
                }
                "P" => {
                    if toks.len() != 7 {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: "expected P <src> <dst> <x> <y> <dst_local> <src_local>".into(),
                        });
                    }
                    let src = WireId(toks[1].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip src".into(),
                    })?);
                    let dst = WireId(toks[2].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip dst".into(),
                    })?);
                    let x: u16 = toks[3].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip x".into(),
                    })?;
                    let y: u16 = toks[4].parse().map_err(|_| GowinError::DbParse {
                        line: line_no,
                        msg: "bad pip y".into(),
                    })?;
                    if (src.0 as usize) >= wire_coords.len()
                        || (dst.0 as usize) >= wire_coords.len()
                    {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("pip wire id out of bounds ({src:?} -> {dst:?})"),
                        });
                    }
                    if x >= width || y >= height {
                        return Err(GowinError::DbParse {
                            line: line_no,
                            msg: format!("pip coord ({x},{y}) out of bounds ({width}x{height})"),
                        });
                    }
                    let pid = PipId(pips.len() as u32);
                    pips.push(GowinPip {
                        src,
                        dst,
                        tile: TileCoord { x, y },
                        dst_local: toks[5].to_owned(),
                        src_local: toks[6].to_owned(),
                        delay: DelayPair {
                            min: DelayPs(200),
                            max: DelayPs(300),
                        },
                        is_clock: false,
                    });
                    wire_downhill[src.0 as usize].push(pid);
                }
                other => {
                    return Err(GowinError::DbParse {
                        line: line_no,
                        msg: format!("unexpected gwdb record `{other}`"),
                    });
                }
            }
        }

        let nw = expected_nw.ok_or_else(|| GowinError::DbParse {
            line: 1,
            msg: "missing DEVICE header".into(),
        })?;
        let nb = expected_nb.unwrap();
        let np = expected_np.unwrap();
        if wire_coords.len() != nw || bels.len() != nb || pips.len() != np {
            return Err(GowinError::DbParse {
                line: 1,
                msg: format!(
                    "header count mismatch: got ({},{},{}) expected ({nw},{nb},{np})",
                    wire_coords.len(),
                    bels.len(),
                    pips.len()
                ),
            });
        }

        Ok(Self {
            meta: DeviceMeta {
                family: "gowin".into(),
                part,
                package,
                speed_grade,
                source_version: format!("apycula-{family_code}"),
                width,
                height,
            },
            family_code,
            bels,
            bel_by_loc_name,
            pin_to_bel,
            wire_coords,
            wire_names,
            wire_downhill,
            pips,
            timing: GowinTiming::gw1n9c_c6i5(),
        })
    }

    pub fn pin_bel(&self, pin: &str) -> Result<BelId, GowinError> {
        self.pin_to_bel
            .get(pin)
            .copied()
            .ok_or_else(|| GowinError::UnknownPin {
                pin: pin.to_owned(),
                pkg: self.meta.package.clone(),
            })
    }
}

impl DeviceView for GowinDevice {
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
        self.bels.get(bel.0 as usize).map(|b| b.z)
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

/// Gowin device graph plus the vendor naming needed by [`GowinPacker`] and
/// [`GowinEmitter`] (package pins, BEL names, `gowin_pack` wire/PIP names).
///
/// Implemented by the text-parsed [`GowinDevice`] and by the zero-copy
/// [`GowinArchivedDevice`] (`rkyv` [`LoadedArchive`] + [`GowinNamesArchive`]).
pub trait GowinDb: DeviceView {
    /// Apycula chipdb name (e.g. `GW1N-9C`).
    fn family_code(&self) -> &str;
    fn pin_bel(&self, pin: &str) -> Result<BelId, GowinError>;
    /// Tile-local BEL name (e.g. `LUT0`, `ALU3`, `IOBA`).
    fn bel_name(&self, bel: BelId) -> &str;
    /// Canonical wire name (`X{x}Y{y}/{local}`).
    fn wire_name(&self, wire: WireId) -> String;
    /// `gowin_pack` PIP name (`X{x}Y{y}/{dst_local}/{src_local}`).
    fn pip_name(&self, pip: PipId) -> String;
    /// Per-speed-grade silicon cell and setup/hold timing table.
    fn timing(&self) -> &GowinTiming;
}

impl GowinDb for GowinDevice {
    fn family_code(&self) -> &str {
        &self.family_code
    }
    fn pin_bel(&self, pin: &str) -> Result<BelId, GowinError> {
        GowinDevice::pin_bel(self, pin)
    }
    fn bel_name(&self, bel: BelId) -> &str {
        self.bels
            .get(bel.0 as usize)
            .map_or("", |b| b.name.as_str())
    }
    fn wire_name(&self, wire: WireId) -> String {
        self.wire_names
            .get(wire.0 as usize)
            .cloned()
            .unwrap_or_default()
    }
    fn pip_name(&self, pip: PipId) -> String {
        self.pips.get(pip.0 as usize).map_or_else(String::new, |p| {
            format!("X{}Y{}/{}/{}", p.tile.x, p.tile.y, p.dst_local, p.src_local)
        })
    }
    fn timing(&self) -> &GowinTiming {
        &self.timing
    }
}

pub const GOWIN_NAMES_SCHEMA_VERSION: u32 = 2;

/// Compact `rkyv` side-archive of Gowin vendor names (interned tile-local
/// strings) and speed-grade timing, paired with a
/// [`ChipArchive`](siloom_archive::ChipArchive) of the same upstream digest.
#[derive(Debug, Clone, rkyv::Archive, rkyv::Serialize, rkyv::Deserialize)]
pub struct GowinNamesArchive {
    pub schema_version: u32,
    pub upstream_digest: u64,
    pub family_code: String,
    pub strings: Vec<String>,
    pub bel_name_sym: Vec<u32>,
    pub pin_names: Vec<String>,
    pub pin_bels: Vec<u32>,
    /// Tile-local wire name; full name is `X{wire_x}Y{wire_y}/{local}`.
    pub wire_local_sym: Vec<u32>,
    pub pip_x: Vec<u16>,
    pub pip_y: Vec<u16>,
    pub pip_dst_sym: Vec<u32>,
    pub pip_src_sym: Vec<u32>,
    pub timing: GowinTiming,
}

impl GowinNamesArchive {
    pub fn from_device(dev: &GowinDevice, upstream_digest: u64) -> Result<Self, GowinError> {
        let mut strings: Vec<String> = Vec::new();
        let mut sym: HashMap<String, u32> = HashMap::new();
        let mut intern = |s: &str| -> u32 {
            if let Some(&id) = sym.get(s) {
                return id;
            }
            let id = strings.len() as u32;
            strings.push(s.to_owned());
            sym.insert(s.to_owned(), id);
            id
        };
        let bel_name_sym = dev.bels.iter().map(|b| intern(&b.name)).collect();
        let mut wire_local_sym = Vec::with_capacity(dev.wire_names.len());
        for (i, name) in dev.wire_names.iter().enumerate() {
            let c = dev.wire_coords[i];
            let prefix = format!("X{}Y{}/", c.x, c.y);
            let local = name.strip_prefix(&prefix).ok_or_else(|| {
                GowinError::Archive(format!(
                    "wire {i} name `{name}` does not match its coordinate prefix `{prefix}`"
                ))
            })?;
            wire_local_sym.push(intern(local));
        }
        let mut pip_x = Vec::with_capacity(dev.pips.len());
        let mut pip_y = Vec::with_capacity(dev.pips.len());
        let mut pip_dst_sym = Vec::with_capacity(dev.pips.len());
        let mut pip_src_sym = Vec::with_capacity(dev.pips.len());
        for p in &dev.pips {
            pip_x.push(p.tile.x);
            pip_y.push(p.tile.y);
            pip_dst_sym.push(intern(&p.dst_local));
            pip_src_sym.push(intern(&p.src_local));
        }
        let pins: BTreeMap<&String, &BelId> = dev.pin_to_bel.iter().collect();
        Ok(Self {
            schema_version: GOWIN_NAMES_SCHEMA_VERSION,
            upstream_digest,
            family_code: dev.family_code.clone(),
            strings,
            bel_name_sym,
            pin_names: pins.keys().map(|s| (*s).clone()).collect(),
            pin_bels: pins.values().map(|b| b.0).collect(),
            wire_local_sym,
            pip_x,
            pip_y,
            pip_dst_sym,
            pip_src_sym,
            timing: dev.timing.clone(),
        })
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, GowinError> {
        rkyv::to_bytes::<rkyv::rancor::Error>(self)
            .map(|v| v.into_vec())
            .map_err(|e| GowinError::Archive(e.to_string()))
    }

    /// Validate (`bytecheck`) and deserialize a names archive.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, GowinError> {
        let mut bytes = rkyv::util::AlignedVec::<16>::with_capacity(raw.len());
        bytes.extend_from_slice(raw);
        let out = rkyv::from_bytes::<Self, rkyv::rancor::Error>(&bytes)
            .map_err(|e| GowinError::Archive(e.to_string()))?;
        if out.schema_version != GOWIN_NAMES_SCHEMA_VERSION {
            return Err(GowinError::Archive(format!(
                "unsupported names schema version {} (expected {GOWIN_NAMES_SCHEMA_VERSION})",
                out.schema_version
            )));
        }
        Ok(out)
    }
}

enum NamesBacking {
    Owned(rkyv::util::AlignedVec<16>),
    Mmap(memmap2::Mmap),
}

impl NamesBacking {
    #[inline]
    fn as_bytes(&self) -> &[u8] {
        match self {
            Self::Owned(v) => v.as_slice(),
            Self::Mmap(m) => m.as_ref(),
        }
    }
}

/// Zero-copy validated view over a serialized [`GowinNamesArchive`].
///
/// [`LoadedGowinNames::from_file`] memory-maps the `.gwnames` file with O(1)
/// startup cost instead of allocating and deserializing millions of PIP symbols.
pub struct LoadedGowinNames {
    backing: NamesBacking,
    timing: GowinTiming,
}

impl LoadedGowinNames {
    /// Validate (`bytecheck`) and wrap raw `.gwnames` bytes without heap-deserializing
    /// the symbol tables.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, GowinError> {
        let mut bytes = rkyv::util::AlignedVec::<16>::with_capacity(raw.len());
        bytes.extend_from_slice(raw);
        let root = rkyv::access::<ArchivedGowinNamesArchive, rkyv::rancor::Error>(&bytes)
            .map_err(|e| GowinError::Archive(e.to_string()))?;
        let ver = root.schema_version.to_native();
        if ver != GOWIN_NAMES_SCHEMA_VERSION {
            return Err(GowinError::Archive(format!(
                "unsupported names schema version {ver} (expected {GOWIN_NAMES_SCHEMA_VERSION})"
            )));
        }
        let timing: GowinTiming =
            rkyv::deserialize::<GowinTiming, rkyv::rancor::Error>(&root.timing)
                .map_err(|e| GowinError::Archive(e.to_string()))?;
        Ok(Self {
            backing: NamesBacking::Owned(bytes),
            timing,
        })
    }

    /// Memory-map a trusted `.gwnames` cache file with O(1) startup cost.
    pub fn from_file(path: impl AsRef<std::path::Path>) -> Result<Self, GowinError> {
        let file = std::fs::File::open(path.as_ref())
            .map_err(|e| GowinError::Archive(format!("cannot open names archive: {e}")))?;
        // SAFETY: Read-only mapping of a local cache file; caller owns the file handle.
        let mmap = unsafe {
            memmap2::Mmap::map(&file)
                .map_err(|e| GowinError::Archive(format!("cannot mmap names archive: {e}")))?
        };
        let bytes = mmap.as_ref();
        if bytes.len() < core::mem::size_of::<ArchivedGowinNamesArchive>()
            || !(bytes.as_ptr() as usize)
                .is_multiple_of(core::mem::align_of::<ArchivedGowinNamesArchive>())
        {
            return Self::from_bytes(bytes);
        }
        // SAFETY: Size and alignment were checked above on a trusted cache file.
        let root = unsafe { rkyv::access_unchecked::<ArchivedGowinNamesArchive>(bytes) };
        let ver = root.schema_version.to_native();
        if ver != GOWIN_NAMES_SCHEMA_VERSION {
            return Err(GowinError::Archive(format!(
                "unsupported names schema version {ver} (expected {GOWIN_NAMES_SCHEMA_VERSION})"
            )));
        }
        let timing: GowinTiming =
            rkyv::deserialize::<GowinTiming, rkyv::rancor::Error>(&root.timing)
                .map_err(|e| GowinError::Archive(e.to_string()))?;
        Ok(Self {
            backing: NamesBacking::Mmap(mmap),
            timing,
        })
    }

    #[inline]
    fn root(&self) -> &ArchivedGowinNamesArchive {
        // SAFETY: `self.backing` was validated in `from_bytes` or `from_file` and is never mutated.
        unsafe { rkyv::access_unchecked::<ArchivedGowinNamesArchive>(self.backing.as_bytes()) }
    }
}

/// Zero-copy Gowin device: `rkyv` [`LoadedArchive`] for the routing graph plus
/// a zero-copy [`LoadedGowinNames`] for vendor naming.
pub struct GowinArchivedDevice {
    pub view: LoadedArchive,
    pub names: LoadedGowinNames,
    pin_to_bel: HashMap<String, BelId>,
}

impl GowinArchivedDevice {
    pub fn new(view: LoadedArchive, names: LoadedGowinNames) -> Result<Self, GowinError> {
        let bad = |m: String| Err(GowinError::Archive(m));
        let root = names.root();
        let names_digest = root.upstream_digest.to_native();
        if view.upstream_digest() != names_digest {
            return bad(format!(
                "names digest {:016x} != archive digest {:016x}",
                names_digest,
                view.upstream_digest()
            ));
        }
        let (nb, nw, np) = (view.num_bels(), view.num_wires(), view.num_pips());
        if root.bel_name_sym.len() != nb
            || root.wire_local_sym.len() != nw
            || root.pip_x.len() != np
            || root.pip_y.len() != np
            || root.pip_dst_sym.len() != np
            || root.pip_src_sym.len() != np
            || root.pin_names.len() != root.pin_bels.len()
        {
            return bad("names archive sizes do not match the chip archive".into());
        }
        let mut pin_to_bel = HashMap::with_capacity(root.pin_names.len());
        for (p, b) in root.pin_names.iter().zip(root.pin_bels.iter()) {
            let bid = b.to_native();
            if bid as usize >= nb
                || pin_to_bel
                    .insert(p.as_str().to_owned(), BelId(bid))
                    .is_some()
            {
                return bad(format!("bad or duplicate package pin `{}`", p.as_str()));
            }
        }
        Ok(Self {
            view,
            names,
            pin_to_bel,
        })
    }
}

impl DeviceView for GowinArchivedDevice {
    fn meta(&self) -> &DeviceMeta {
        self.view.meta()
    }
    fn num_bels(&self) -> usize {
        self.view.num_bels()
    }
    fn num_wires(&self) -> usize {
        self.view.num_wires()
    }
    fn num_pips(&self) -> usize {
        self.view.num_pips()
    }
    fn bel_kind(&self, bel: BelId) -> Option<&str> {
        self.view.bel_kind(bel)
    }
    fn bel_coord(&self, bel: BelId) -> Option<TileCoord> {
        self.view.bel_coord(bel)
    }
    fn bel_z(&self, bel: BelId) -> Option<u16> {
        self.view.bel_z(bel)
    }
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId> {
        self.view.bel_pin_wire(bel, pin)
    }
    fn bel_pins(&self, bel: BelId) -> Vec<(&str, WireId)> {
        self.view.bel_pins(bel)
    }
    fn wire_coord(&self, wire: WireId) -> Option<TileCoord> {
        self.view.wire_coord(wire)
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        self.view.wire_downhill_pips(wire)
    }
    fn pip_src(&self, pip: PipId) -> Option<WireId> {
        self.view.pip_src(pip)
    }
    fn pip_dst(&self, pip: PipId) -> Option<WireId> {
        self.view.pip_dst(pip)
    }
    fn pip_delay(&self, pip: PipId) -> Option<DelayPair> {
        self.view.pip_delay(pip)
    }
    fn pip_is_clock(&self, pip: PipId) -> bool {
        self.view.pip_is_clock(pip)
    }
    fn fast_router_graph(&self) -> Option<siloom_physdb::FastRouterGraph<'_>> {
        self.view.fast_router_graph()
    }
}

impl GowinDb for GowinArchivedDevice {
    fn family_code(&self) -> &str {
        self.names.root().family_code.as_str()
    }
    fn pin_bel(&self, pin: &str) -> Result<BelId, GowinError> {
        self.pin_to_bel
            .get(pin)
            .copied()
            .ok_or_else(|| GowinError::UnknownPin {
                pin: pin.to_owned(),
                pkg: self.meta().package.clone(),
            })
    }
    fn bel_name(&self, bel: BelId) -> &str {
        let root = self.names.root();
        root.bel_name_sym
            .get(bel.0 as usize)
            .and_then(|s| root.strings.get(s.to_native() as usize))
            .map_or("", |s| s.as_str())
    }
    fn wire_name(&self, wire: WireId) -> String {
        let root = self.names.root();
        match (
            self.view.wire_coord(wire),
            root.wire_local_sym
                .get(wire.0 as usize)
                .and_then(|s| root.strings.get(s.to_native() as usize)),
        ) {
            (Some(c), Some(local)) => format!("X{}Y{}/{}", c.x, c.y, local.as_str()),
            _ => String::new(),
        }
    }
    fn pip_name(&self, pip: PipId) -> String {
        let root = self.names.root();
        let i = pip.0 as usize;
        let (Some(dst), Some(src)) = (
            root.pip_dst_sym
                .get(i)
                .and_then(|s| root.strings.get(s.to_native() as usize)),
            root.pip_src_sym
                .get(i)
                .and_then(|s| root.strings.get(s.to_native() as usize)),
        ) else {
            return String::new();
        };
        format!(
            "X{}Y{}/{}/{}",
            root.pip_x[i].to_native(),
            root.pip_y[i].to_native(),
            dst.as_str(),
            src.as_str()
        )
    }
    fn timing(&self) -> &GowinTiming {
        &self.names.timing
    }
}

pub fn is_gowin_dff(kind: &str) -> bool {
    matches!(
        kind,
        "DFF"
            | "DFFE"
            | "DFFR"
            | "DFFRE"
            | "DFFS"
            | "DFFSE"
            | "DFFC"
            | "DFFCE"
            | "DFFP"
            | "DFFPE"
            | "DFFN"
            | "DFFNE"
            | "DFFNR"
            | "DFFNRE"
            | "DFFNS"
            | "DFFNSE"
            | "DFFNC"
            | "DFFNCE"
            | "DFFNP"
            | "DFFNPE"
    )
}

/// `z` of `ALU0` (ALUs occupy `z = 30..=35`, one per slice `0..6`).
pub const ALU0_Z: u16 = 30;
/// Number of ALU-capable slices per CLU tile.
pub const ALUS_PER_TILE: usize = 6;
/// `z` of `BUFG0` (matches nextpnr `gowin_arch_gen.py` `BUFG_Z = 76`).
pub const BUFG_Z: u16 = 76;
/// `z` of `BSRAM` BELs (matches nextpnr `gowin_arch_gen.py` `BSRAM_Z = 100`).
pub const BSRAM_Z: u16 = 100;
/// `z` of `OSC*` BELs (matches nextpnr `gowin_arch_gen.py` `OSC_Z = 274`).
pub const OSC_Z: u16 = 274;
/// `z` of `PLL` (`rPLL`/`PLLVR`/`PLLA`) BELs (matches nextpnr `gowin_arch_gen.py` `PLL_Z = 275`).
pub const PLL_Z: u16 = 275;
/// `z` of GW5A `PINCFG` BEL.
pub const PINCFG_Z: u16 = 903;
/// Base `z` of DSP multiplier BELs (`MULT18X18_0_0_Z = 520` in nextpnr `gowin_arch_gen.py`).
pub const DSP_BASE_Z: u16 = 520;

pub fn is_gowin_osc(kind: &str) -> bool {
    matches!(
        kind,
        "OSC" | "OSCZ" | "OSCH" | "OSCF" | "OSCW" | "OSCO" | "OSCA"
    )
}

pub fn is_gowin_dsp(kind: &str) -> bool {
    matches!(kind, "MULT9X9" | "MULT18X18" | "MULTALU18X18")
}

fn is_gowin_lut(kind: &str) -> bool {
    matches!(kind, "LUT1" | "LUT2" | "LUT3" | "LUT4")
}

/// Wide-LUT level of a `MUX2_LUT5..8` cell kind.
pub fn gowin_mux_level(kind: &str) -> Option<u8> {
    match kind {
        "MUX2_LUT5" => Some(5),
        "MUX2_LUT6" => Some(6),
        "MUX2_LUT7" => Some(7),
        "MUX2_LUT8" => Some(8),
        _ => None,
    }
}

/// Lowest legal BEL `z` of each wide-LUT level (`MUX20_Z`, `MUX21_Z`, `MUX23_Z`, `MUX27_Z`).
fn mux_canonical_z(level: u8) -> i16 {
    match level {
        5 => 16,
        6 => 18,
        7 => 22,
        _ => 29,
    }
}

/// `(port, dx, dz)` of the two children of a wide-LUT mux, mirroring nextpnr
/// `GowinPacker::pack_wideluts` (`MUX2_LUT8.I0` comes from the next tile).
fn mux_children(level: u8) -> [(&'static str, i16, i16); 2] {
    match level {
        8 => [("I0", 1, -7), ("I1", 0, -7)],
        7 => [("I0", 0, 4), ("I1", 0, -4)],
        6 => [("I0", 0, 2), ("I1", 0, -2)],
        _ => [("I0", 0, -16), ("I1", 0, 2 - 16)],
    }
}

/// Position of a LUT leaf inside a wide-LUT cluster.
#[derive(Debug, Clone, Copy)]
struct WideLutPos {
    cluster: usize,
    dx: i16,
    /// `z` offset from the cluster root.
    dz: i16,
    /// `z` of the LUT when the root sits at its canonical (lowest) `z`.
    canon_z: i16,
}

/// Match result for a 2:1 mux LUT: `(d0_port, d1_port, sel_port, inv_d0, inv_d1)`.
struct Mux2Match {
    d0_port: &'static str,
    d1_port: &'static str,
    sel_port: &'static str,
    inv_d0: bool,
    inv_d1: bool,
}

/// If `lut_kind`/`init` implements a 2:1 mux `sel ? (d1 ^ inv_d1) : (d0 ^ inv_d0)`
/// over `I0..I2`, return its pin mapping and input polarities.
fn match_mux2_lut(kind: &str, init: &str) -> Option<Mux2Match> {
    let tt: u16 = match kind {
        "LUT3" if init.len() == 8 && init.bytes().all(|b| b == b'0' || b == b'1') => {
            u16::from_str_radix(init, 2).ok()?
        }
        "LUT4" if init.len() == 16 && init.bytes().all(|b| b == b'0' || b == b'1') => {
            let full = u16::from_str_radix(init, 2).ok()?;
            // Must be independent of I3 (upper and lower 8 bits identical).
            if (full >> 8) != (full & 0xff) {
                return None;
            }
            full & 0xff
        }
        _ => return None,
    };
    const PORTS: [&str; 3] = ["I0", "I1", "I2"];
    // Try non-inverted polarities first so we avoid unnecessary child INIT flips.
    for &(inv0, inv1) in &[(false, false), (true, false), (false, true), (true, true)] {
        for (sel, &sel_port) in PORTS.iter().enumerate() {
            let others: [usize; 2] = match sel {
                0 => [1, 2],
                1 => [0, 2],
                _ => [0, 1],
            };
            for &(d0, d1) in &[(others[0], others[1]), (others[1], others[0])] {
                let mut expected = 0u16;
                for r in 0..8u16 {
                    let s = (r >> sel) & 1;
                    let bit = if s != 0 {
                        ((r >> d1) & 1) ^ u16::from(inv1)
                    } else {
                        ((r >> d0) & 1) ^ u16::from(inv0)
                    };
                    expected |= bit << r;
                }
                if tt == expected {
                    return Some(Mux2Match {
                        d0_port: PORTS[d0],
                        d1_port: PORTS[d1],
                        sel_port,
                        inv_d0: inv0,
                        inv_d1: inv1,
                    });
                }
            }
        }
    }
    None
}

/// Whether a single-fanout `LUT1..4` or `MUX2_LUT*` subtree can have its output
/// polarity inverted by flipping its leaf LUT `INIT` bits.
fn can_invert_mux_subtree(nl: &Netlist, cid: CellId) -> bool {
    let cell = &nl.cells[cid.0 as usize];
    let kind = nl.interner.resolve(cell.kind);
    if is_gowin_lut(kind) {
        return cell
            .params
            .get("INIT")
            .is_some_and(|s| !s.is_empty() && s.bytes().all(|b| b == b'0' || b == b'1'));
    }
    if gowin_mux_level(kind).is_some() {
        let (Some(n0), Some(n1)) = (port_net(nl, cid, "I0"), port_net(nl, cid, "I1")) else {
            return false;
        };
        if nl.nets[n0.0 as usize].users.len() != 1 || nl.nets[n1.0 as usize].users.len() != 1 {
            return false;
        }
        let (Some(d0), Some(d1)) = (
            nl.nets[n0.0 as usize].driver.as_ref().map(|d| d.cell),
            nl.nets[n1.0 as usize].driver.as_ref().map(|d| d.cell),
        ) else {
            return false;
        };
        return can_invert_mux_subtree(nl, d0) && can_invert_mux_subtree(nl, d1);
    }
    false
}

/// Invert the output of a single-fanout `LUT1..4` or `MUX2_LUT*` subtree by
/// flipping all leaf LUT `INIT` bits.
fn invert_mux_subtree(nl: &mut Netlist, cid: CellId) {
    let kind = nl
        .interner
        .resolve(nl.cells[cid.0 as usize].kind)
        .to_owned();
    if is_gowin_lut(&kind) {
        if let Some(init) = nl.cells[cid.0 as usize].params.get_mut("INIT") {
            let flipped: String = init
                .bytes()
                .map(|b| if b == b'0' { '1' } else { '0' })
                .collect();
            *init = flipped;
        }
        return;
    }
    if gowin_mux_level(&kind).is_some() {
        let d0 = port_net(nl, cid, "I0")
            .and_then(|n| nl.nets[n.0 as usize].driver.as_ref().map(|d| d.cell));
        let d1 = port_net(nl, cid, "I1")
            .and_then(|n| nl.nets[n.0 as usize].driver.as_ref().map(|d| d.cell));
        if let Some(c0) = d0 {
            invert_mux_subtree(nl, c0);
        }
        if let Some(c1) = d1 {
            invert_mux_subtree(nl, c1);
        }
    }
}

/// Infer Gowin hardwired wide-LUT muxes (`MUX2_LUT5`, `MUX2_LUT6`, `MUX2_LUT7`)
/// from 2:1 mux `LUT3`/`LUT4` cells (in any input permutation or input polarity)
/// whose two data inputs are distinct single-fanout `LUT1..4` (or lower-level
/// `MUX2_LUT*`) cells.
fn infer_gowin_wide_muxes(nl: &mut Netlist) -> Result<(), PackError> {
    let mut claimed: HashSet<CellId> = HashSet::new();
    for (target_kind, child_lvl) in [
        ("MUX2_LUT5", None),
        ("MUX2_LUT6", Some(5u8)),
        ("MUX2_LUT7", Some(6u8)),
    ] {
        let mut upgrades: Vec<(CellId, Mux2Match, CellId, CellId)> = Vec::new();
        let mut promoted_this_pass: HashSet<CellId> = HashSet::new();
        for ci in 0..nl.cells.len() {
            let cid = CellId(ci as u32);
            if claimed.contains(&cid) {
                continue;
            }
            let cell = &nl.cells[ci];
            let kind = nl.interner.resolve(cell.kind);
            let Some(init) = cell.params.get("INIT").map(String::as_str) else {
                continue;
            };
            let Some(m) = match_mux2_lut(kind, init) else {
                continue;
            };
            let (Some(n0), Some(n1), Some(_ns), Some(_nf)) = (
                port_net(nl, cid, m.d0_port),
                port_net(nl, cid, m.d1_port),
                port_net(nl, cid, m.sel_port),
                port_net(nl, cid, "F"),
            ) else {
                continue;
            };
            if nl.nets[n0.0 as usize].users.len() != 1 || nl.nets[n1.0 as usize].users.len() != 1 {
                continue;
            }
            let (Some(d0), Some(d1)) = (
                nl.nets[n0.0 as usize].driver.as_ref().map(|d| d.cell),
                nl.nets[n1.0 as usize].driver.as_ref().map(|d| d.cell),
            ) else {
                continue;
            };
            if d0 == d1
                || claimed.contains(&d0)
                || claimed.contains(&d1)
                || promoted_this_pass.contains(&d0)
                || promoted_this_pass.contains(&d1)
            {
                continue;
            }
            let child_ok = |c: CellId| {
                let k = nl.interner.resolve(nl.cells[c.0 as usize].kind);
                match child_lvl {
                    None => is_gowin_lut(k),
                    Some(lvl) => gowin_mux_level(k) == Some(lvl),
                }
            };
            if child_ok(d0)
                && child_ok(d1)
                && (!m.inv_d0 || can_invert_mux_subtree(nl, d0))
                && (!m.inv_d1 || can_invert_mux_subtree(nl, d1))
            {
                claimed.insert(d0);
                claimed.insert(d1);
                promoted_this_pass.insert(cid);
                upgrades.push((cid, m, d0, d1));
            }
        }
        for (cid, m, d0, d1) in upgrades {
            if m.inv_d0 {
                invert_mux_subtree(nl, d0);
            }
            if m.inv_d1 {
                invert_mux_subtree(nl, d1);
            }
            let i0 = port_net(nl, cid, m.d0_port).unwrap();
            let i1 = port_net(nl, cid, m.d1_port).unwrap();
            let ns = port_net(nl, cid, m.sel_port).unwrap();
            let nf = port_net(nl, cid, "F").unwrap();
            for p in ["I0", "I1", "I2", "I3", "F"] {
                disconnect_port(nl, cid, p);
            }
            nl.cells[cid.0 as usize].kind = nl.interner.intern(target_kind);
            nl.cells[cid.0 as usize].params.remove("INIT");
            nl.connect(cid, "I0", PortDir::Input, i0)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(cid, "I1", PortDir::Input, i1)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(cid, "S0", PortDir::Input, ns)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            nl.connect(cid, "O", PortDir::Output, nf)
                .map_err(|e| PackError::Failed(e.to_string()))?;
        }
    }
    Ok(())
}

/// Promote `LUT1`/`LUT2`/`LUT3` cells to `LUT4` using the fastest input pins
/// (`I3`, `I2..I3`, `I1..I3`) instead of the slowest `I0..I2` pins.
///
/// On Gowin silicon, `I3 -> F` (`d_f`) is ~180–400 ps faster than `I0 -> F`
/// (`a_f`), so shifting small LUTs to the upper pins saves ~100–200 ps per LUT
/// stage at zero area or routing cost.
fn promote_small_luts_to_fast_pins(nl: &mut Netlist) -> Result<(), PackError> {
    let lut4_sym = nl.interner.intern("LUT4");
    for ci in 0..nl.cells.len() {
        let cid = CellId(ci as u32);
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let (shift, expected_len, pin_map): (u8, usize, &[(&str, &str)]) = match kind {
            "LUT1" => (3, 2, &[("I0", "I3")]),
            "LUT2" => (2, 4, &[("I0", "I2"), ("I1", "I3")]),
            "LUT3" => (1, 8, &[("I0", "I1"), ("I1", "I2"), ("I2", "I3")]),
            _ => continue,
        };
        let Some(init) = nl.cells[ci].params.get("INIT").cloned() else {
            continue;
        };
        if init.len() != expected_len || !init.bytes().all(|b| b == b'0' || b == b'1') {
            continue;
        }
        // Only promote when all connected input ports are in `pin_map` and driven by nets.
        let mut remapped_nets: Vec<(&str, &str, NetId)> = Vec::with_capacity(pin_map.len());
        let mut can_promote = true;
        for &(old_p, new_p) in pin_map {
            if let Some(p) = nl.cells[ci]
                .ports
                .iter()
                .find(|p| p.dir == PortDir::Input && nl.interner.resolve(p.port) == old_p)
            {
                match p.signal {
                    Signal::Net(nid) => remapped_nets.push((old_p, new_p, nid)),
                    _ => {
                        can_promote = false;
                        break;
                    }
                }
            }
        }
        if !can_promote || remapped_nets.is_empty() {
            continue;
        }
        let old_bytes = init.as_bytes();
        let mask = expected_len - 1;
        let mut new_init = String::with_capacity(16);
        for idx in (0..16usize).rev() {
            let old_idx = (idx >> shift) & mask;
            let ch = old_bytes[mask - old_idx] as char;
            new_init.push(ch);
        }
        for &(old_p, _, _) in &remapped_nets {
            disconnect_port(nl, cid, old_p);
        }
        nl.cells[ci].kind = lut4_sym;
        nl.cells[ci].params.insert("INIT".into(), new_init);
        for &(_, new_p, nid) in &remapped_nets {
            nl.connect(cid, new_p, PortDir::Input, nid)
                .map_err(|e| PackError::Failed(e.to_string()))?;
        }
    }
    Ok(())
}

/// Pack `MUX2_LUT5..8` trees into `RelativeCluster`s rooted at the widest mux
/// (`LUT4`s -> `MUX2_LUT5` -> `MUX2_LUT6` -> `MUX2_LUT7` -> `MUX2_LUT8`).
fn pack_wide_luts(
    nl: &Netlist,
    clusters: &mut Vec<RelativeCluster>,
) -> Result<HashMap<CellId, WideLutPos>, PackError> {
    let mut leaves: HashMap<CellId, WideLutPos> = HashMap::new();
    let mut clustered: HashSet<CellId> = HashSet::new();
    let mut roots: Vec<(std::cmp::Reverse<u8>, CellId)> = Vec::new();
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        let Some(level) = gowin_mux_level(kind) else {
            continue;
        };
        for p in &cell.ports {
            let pn = nl.interner.resolve(p.port);
            let ok = match pn {
                "I0" | "I1" | "S0" => p.dir == PortDir::Input,
                "O" => p.dir == PortDir::Output,
                _ => false,
            };
            if !ok {
                return Err(PackError::Failed(format!(
                    "{kind} `{}` has unsupported port `{pn}` ({:?})",
                    cell.hier_name, p.dir
                )));
            }
        }
        roots.push((std::cmp::Reverse(level), cell.id));
    }
    // Widest muxes first, then CellId order (deterministic).
    roots.sort();
    for (std::cmp::Reverse(level), root) in roots {
        if clustered.contains(&root) {
            continue;
        }
        let cluster_idx = clusters.len();
        clustered.insert(root);
        let mut members = Vec::new();
        // DFS stack of (cell, level, dx, dz).
        let mut stack = vec![(root, level, 0i16, 0i16)];
        while let Some((cur, lvl, dx, dz)) = stack.pop() {
            for (port, cdx, cdz) in mux_children(lvl) {
                let cur_name = &nl.cells[cur.0 as usize].hier_name;
                let net = port_net(nl, cur, port).ok_or_else(|| {
                    PackError::Failed(format!("MUX2_LUT{lvl} `{cur_name}` has no net on `{port}`"))
                })?;
                let (want_kind, want_port) = if lvl == 5 {
                    (None, "F")
                } else {
                    (Some(format!("MUX2_LUT{}", lvl - 1)), "O")
                };
                let drv = nl.nets[net.0 as usize].driver.as_ref().filter(|d| {
                    let dk = nl.interner.resolve(nl.cells[d.cell.0 as usize].kind);
                    nl.interner.resolve(d.port) == want_port
                        && want_kind.as_deref().map_or(is_gowin_lut(dk), |w| w == dk)
                });
                let Some(drv) = drv else {
                    return Err(PackError::Failed(format!(
                        "MUX2_LUT{lvl} `{cur_name}`.{port} must be driven by {}.{want_port}",
                        want_kind.as_deref().unwrap_or("LUT1..4")
                    )));
                };
                let child = drv.cell;
                if !clustered.insert(child) {
                    return Err(PackError::Failed(format!(
                        "wide-LUT child `{}` of `{cur_name}` is shared by another MUX2 tree",
                        nl.cells[child.0 as usize].hier_name
                    )));
                }
                let (ndx, ndz) = (dx + cdx, dz + cdz);
                members.push((child, ndx, 0, ndz));
                if lvl == 5 {
                    leaves.insert(
                        child,
                        WideLutPos {
                            cluster: cluster_idx,
                            dx: ndx,
                            dz: ndz,
                            canon_z: mux_canonical_z(level) + ndz,
                        },
                    );
                } else {
                    stack.push((child, lvl - 1, ndx, ndz));
                }
            }
        }
        // Deterministic member order: by (dx, dz).
        members.sort_by_key(|&(c, dx, _, dz)| (dx, dz, c));
        clusters.push(RelativeCluster {
            root,
            require_root_z: None,
            members,
        });
    }
    Ok(leaves)
}

fn port_sig(nl: &Netlist, cell: CellId, port: &str) -> Option<Signal> {
    let sym = nl.interner.get(port)?;
    nl.cells[cell.0 as usize]
        .ports
        .iter()
        .find(|p| p.port == sym)
        .map(|p| p.signal)
}

fn port_net(nl: &Netlist, cell: CellId, port: &str) -> Option<NetId> {
    match port_sig(nl, cell, port) {
        Some(Signal::Net(n)) => Some(n),
        _ => None,
    }
}

/// Is `net` driven by `kind.port`?
fn net_driven_by(nl: &Netlist, net: NetId, kind: &str, port: &str) -> Option<CellId> {
    let drv = nl.nets[net.0 as usize].driver.as_ref()?;
    let dk = nl.interner.resolve(nl.cells[drv.cell.0 as usize].kind);
    (dk == kind && nl.interner.resolve(drv.port) == port).then_some(drv.cell)
}

/// Remove `cell.port` and detach it from its net (driver or user).
fn disconnect_port(nl: &mut Netlist, cell: CellId, port: &str) {
    let Some(sym) = nl.interner.get(port) else {
        return;
    };
    let c = &mut nl.cells[cell.0 as usize];
    let Some(pos) = c.ports.iter().position(|p| p.port == sym) else {
        return;
    };
    let pc = c.ports.remove(pos);
    if let Signal::Net(n) = pc.signal {
        let net = &mut nl.nets[n.0 as usize];
        if net
            .driver
            .as_ref()
            .is_some_and(|d| d.cell == cell && d.port == sym)
        {
            net.driver = None;
        }
        net.users.retain(|u| !(u.cell == cell && u.port == sym));
    }
}

fn rewire_port(
    nl: &mut Netlist,
    cell: CellId,
    port: &str,
    dir: PortDir,
    net: NetId,
) -> Result<(), PackError> {
    disconnect_port(nl, cell, port);
    nl.connect(cell, port, dir, net)
        .map_err(|e| PackError::Failed(e.to_string()))
}

/// Rename `cell.old_port` to `cell.new_port`, updating net driver/user `PinRef`s.
fn rename_cell_port(nl: &mut Netlist, cell: CellId, old_port: &str, new_port: &str) -> bool {
    let Some(old_sym) = nl.interner.get(old_port) else {
        return false;
    };
    let new_sym = nl.interner.intern(new_port);
    if old_sym == new_sym {
        return nl.cells[cell.0 as usize]
            .ports
            .iter()
            .any(|p| p.port == old_sym);
    }
    let Some(pos) = nl.cells[cell.0 as usize]
        .ports
        .iter()
        .position(|p| p.port == old_sym)
    else {
        return false;
    };
    let sig = nl.cells[cell.0 as usize].ports[pos].signal;
    nl.cells[cell.0 as usize].ports[pos].port = new_sym;
    if let Signal::Net(n) = sig {
        let net = &mut nl.nets[n.0 as usize];
        if let Some(d) = net.driver.as_mut()
            && d.cell == cell
            && d.port == old_sym
        {
            d.port = new_sym;
        }
        for u in &mut net.users {
            if u.cell == cell && u.port == old_sym {
                u.port = new_sym;
            }
        }
    }
    true
}

/// Copy an input port's net on `cell` to a second port name `dst_port`.
fn copy_cell_port(
    nl: &mut Netlist,
    cell: CellId,
    src_port: &str,
    dst_port: &str,
) -> Result<(), PackError> {
    if let Some(n) = port_net(nl, cell, src_port) {
        rewire_port(nl, cell, dst_port, PortDir::Input, n)?;
    }
    Ok(())
}

/// Remove `[` and `]` from all port names on `cell` (mirrors nextpnr `remove_brackets`).
fn strip_port_brackets(nl: &mut Netlist, cell: CellId) {
    let renames: Vec<(String, String)> = nl.cells[cell.0 as usize]
        .ports
        .iter()
        .filter_map(|p| {
            let name = nl.interner.resolve(p.port);
            if name.contains('[') || name.contains(']') {
                Some((name.to_owned(), name.replace(['[', ']'], "")))
            } else {
                None
            }
        })
        .collect();
    for (old, new) in renames {
        rename_cell_port(nl, cell, &old, &new);
    }
}

/// Canonical `$PACKER_VCC` / `$PACKER_GND` nets (each driven by exactly one `VCC`/`GND` cell).
#[derive(Debug, Default, Clone, Copy)]
struct ConstNets {
    vcc: Option<NetId>,
    gnd: Option<NetId>,
}

impl ConstNets {
    fn is_vcc(&self, n: Option<NetId>) -> bool {
        n.is_some() && n == self.vcc
    }
    fn is_gnd(&self, n: Option<NetId>) -> bool {
        n.is_some() && n == self.gnd
    }
    fn is_const(&self, n: Option<NetId>) -> bool {
        self.is_vcc(n) || self.is_gnd(n)
    }

    fn get_or_create(&mut self, nl: &mut Netlist, one: bool) -> Result<NetId, PackError> {
        let slot = if one { &mut self.vcc } else { &mut self.gnd };
        if let Some(n) = *slot {
            return Ok(n);
        }
        let (kind, port, name) = if one {
            ("VCC", "V", "$PACKER_VCC")
        } else {
            ("GND", "G", "$PACKER_GND")
        };
        if nl.nets.iter().any(|n| n.hier_name == name) {
            return Err(PackError::Failed(format!(
                "netlist already contains a non-constant net named `{name}`"
            )));
        }
        let n = nl.add_net(name);
        let c = nl.add_cell(format!("{name}$drv"), kind);
        nl.connect(c, port, PortDir::Output, n)
            .map_err(|e| PackError::Failed(e.to_string()))?;
        *slot = Some(n);
        Ok(n)
    }
}

/// Remove `remove` cells, densely renumbering the rest (and their provenance).
fn compact_remove_cells(nl: &mut Netlist, remove: &HashSet<CellId>) {
    let old_cells = std::mem::take(&mut nl.cells);
    let mut map: Vec<Option<CellId>> = vec![None; old_cells.len()];
    let old_prov = std::mem::take(&mut nl.provenance);
    let mut prov = siloom_ir::ProvenanceTable::default();
    let copy_spans = |prov: &mut siloom_ir::ProvenanceTable, spans: &[siloom_ir::SpanId]| {
        spans
            .iter()
            .map(|&sid| {
                let sp = old_prov.span(sid).clone();
                let file = prov.intern_file(old_prov.file_path(sp.file));
                prov.add_span(siloom_ir::SourceSpan { file, ..sp })
            })
            .collect::<Vec<_>>()
    };
    for mut c in old_cells {
        if remove.contains(&c.id) {
            continue;
        }
        let new_id = CellId(nl.cells.len() as u32);
        map[c.id.0 as usize] = Some(new_id);
        for sid in copy_spans(&mut prov, old_prov.cell_spans(c.id)) {
            prov.attach_cell_span(new_id, sid);
        }
        c.id = new_id;
        nl.cells.push(c);
    }
    for net in &mut nl.nets {
        net.driver = net.driver.take().and_then(|mut d| {
            d.cell = map[d.cell.0 as usize]?;
            Some(d)
        });
        net.users.retain_mut(|u| match map[u.cell.0 as usize] {
            Some(nc) => {
                u.cell = nc;
                true
            }
            None => false,
        });
        for sid in copy_spans(&mut prov, old_prov.net_spans(net.id)) {
            prov.attach_net_span(net.id, sid);
        }
    }
    nl.provenance = prov;
}

/// Merge all Yosys `VCC`/`GND` cells into single `$PACKER_VCC`/`$PACKER_GND`
/// nets, and lower literal `0`/`1` bits on `ALU` inputs onto those nets.
/// Literal constants on every other primitive still fail closed (in `pack`).
fn normalize_constants(nl: &mut Netlist) -> Result<ConstNets, PackError> {
    let mut consts = ConstNets::default();
    let mut remove: HashSet<CellId> = HashSet::new();
    for ci in 0..nl.cells.len() {
        let kind = nl.interner.resolve(nl.cells[ci].kind);
        let (one, pname, canon_name) = match kind {
            "VCC" => (true, "V", "$PACKER_VCC"),
            "GND" => (false, "G", "$PACKER_GND"),
            _ => continue,
        };
        let cell = &nl.cells[ci];
        if cell.ports.len() != 1
            || nl.interner.resolve(cell.ports[0].port) != pname
            || cell.ports[0].dir != PortDir::Output
        {
            return Err(PackError::Failed(format!(
                "{kind} cell `{}` must have exactly one output port `{pname}`",
                cell.hier_name
            )));
        }
        let cid = cell.id;
        let Signal::Net(n) = cell.ports[0].signal else {
            remove.insert(cid);
            continue;
        };
        let slot = if one {
            &mut consts.vcc
        } else {
            &mut consts.gnd
        };
        match *slot {
            None => {
                if nl
                    .nets
                    .iter()
                    .any(|other| other.id != n && other.hier_name == canon_name)
                {
                    return Err(PackError::Failed(format!(
                        "netlist already contains a non-constant net named `{canon_name}`"
                    )));
                }
                *slot = Some(n);
                nl.nets[n.0 as usize].hier_name = canon_name.into();
            }
            Some(canon) => {
                let users = std::mem::take(&mut nl.nets[n.0 as usize].users);
                for u in users {
                    for p in &mut nl.cells[u.cell.0 as usize].ports {
                        if p.port == u.port && p.signal == Signal::Net(n) {
                            p.signal = Signal::Net(canon);
                        }
                    }
                    nl.nets[canon.0 as usize].users.push(u);
                }
                for tp in &mut nl.top_ports {
                    for b in &mut tp.bits {
                        if *b == Signal::Net(n) {
                            *b = Signal::Net(canon);
                        }
                    }
                }
                nl.nets[n.0 as usize].driver = None;
                remove.insert(cid);
            }
        }
    }
    if !remove.is_empty() {
        compact_remove_cells(nl, &remove);
    }

    // Lower literal 0/1 constants on supported primitive inputs onto the canonical constant nets.
    for ci in 0..nl.cells.len() {
        let kind = nl.interner.resolve(nl.cells[ci].kind).to_owned();
        if !matches!(
            kind.as_str(),
            "ALU"
                | "LUT1"
                | "LUT2"
                | "LUT3"
                | "LUT4"
                | "IBUF"
                | "OBUF"
                | "IOBUF"
                | "TBUF"
                | "BUFG"
                | "SP"
                | "SPX9"
                | "SDP"
                | "SDPB"
                | "SDPX9B"
                | "DP"
                | "DPB"
                | "DPX9B"
                | "rPLL"
                | "PLLVR"
                | "PLLA"
                | "PINCFG"
                | "GSR"
        ) && !is_gowin_osc(kind.as_str())
            && !is_gowin_dsp(kind.as_str())
        {
            continue;
        }
        let is_bsram = matches!(
            kind.as_str(),
            "SP" | "SPX9" | "SDP" | "SDPB" | "SDPX9B" | "DP" | "DPB" | "DPX9B"
        );
        for pi in 0..nl.cells[ci].ports.len() {
            let p = nl.cells[ci].ports[pi].clone();
            let Signal::Const(cb) = p.signal else {
                continue;
            };
            let pname = nl.interner.resolve(p.port).to_owned();
            let one = match (p.dir, cb) {
                (PortDir::Input, siloom_ir::ConstBit::Zero) => false,
                (PortDir::Input, siloom_ir::ConstBit::One) => true,
                (PortDir::Input, siloom_ir::ConstBit::X) if is_bsram => false,
                _ => {
                    return Err(PackError::Failed(format!(
                        "unsupported constant {cb:?} on {kind} `{}` port `{pname}`",
                        nl.cells[ci].hier_name
                    )));
                }
            };
            let n = consts.get_or_create(nl, one)?;
            nl.cells[ci].ports[pi].signal = Signal::Net(n);
            nl.nets[n.0 as usize].users.push(siloom_ir::PinRef {
                cell: CellId(ci as u32),
                port: p.port,
            });
        }
    }
    Ok(consts)
}

/// Parse a Yosys/nextpnr integer parameter (`"0000...010"` binary or decimal).
fn parse_int_param(v: &str) -> Option<u64> {
    if !v.is_empty() && v.chars().all(|c| c == '0' || c == '1') {
        u64::from_str_radix(v, 2).ok()
    } else {
        v.parse().ok()
    }
}

/// Technology library descriptor for Gowin primitives (`LUT1..4`, `DFF*`,
/// `IBUF`/`OBUF`, `VCC`/`GND`) so `siloom-synth` stays architecture-agnostic.
pub fn gowin_tech_library() -> siloom_synth::TechLibrary {
    siloom_synth::TechLibrary::generic()
}

#[derive(Debug, Clone, Default)]
pub struct GowinArch {
    pub timing: GowinTiming,
}

impl GowinArch {
    /// Construct a `GowinArch` loaded with the device's speed-grade timing table.
    pub fn from_device(db: &dyn GowinDb) -> Self {
        Self {
            timing: db.timing().clone(),
        }
    }
}

impl Arch for GowinArch {
    fn name(&self) -> &str {
        "gowin"
    }
    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        matches!(
            kind,
            "IBUF"
                | "OBUF"
                | "IOBUF"
                | "TBUF"
                | "SP"
                | "SPX9"
                | "SDP"
                | "SDPB"
                | "SDPX9B"
                | "DP"
                | "DPB"
                | "DPX9B"
                | "rPLL"
                | "PLLVR"
                | "PLLA"
        ) || is_gowin_dff(kind)
            || is_gowin_osc(kind)
            || (is_gowin_dsp(kind) && is_registered_dsp(cell))
    }
    fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        matches!(
            netlist.interner.resolve(cell.kind),
            "IBUF" | "OBUF" | "IOBUF" | "TBUF"
        )
    }
    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(
            port,
            "CLK" | "CLKA" | "CLKB" | "CLKIN" | "CLKFB" | "CLK0" | "CLK1" | "CLK2" | "CLK3"
        )
    }
    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        if cell_kind == "PLLA" {
            if let Some(fb) = params.get("CLKFB_SEL")
                && !fb.eq_ignore_ascii_case("internal")
            {
                return Vec::new();
            }
            let parse_or_default = |k: &str, def: u64| -> Option<u64> {
                match params.get(k) {
                    Some(v) => parse_int_param(v),
                    None => Some(def),
                }
            };
            if parse_or_default("MDIV_FRAC_SEL", 0) != Some(0)
                || parse_or_default("ODIV0_FRAC_SEL", 0) != Some(0)
            {
                return Vec::new();
            }
            let (Some(idiv), Some(mdiv)) = (
                parse_or_default("IDIV_SEL", 1),
                parse_or_default("MDIV_SEL", 1),
            ) else {
                return Vec::new();
            };
            if idiv == 0 || mdiv == 0 {
                return Vec::new();
            }
            const OUT_PORTS: [&str; 7] = [
                "CLKOUT0", "CLKOUT1", "CLKOUT2", "CLKOUT3", "CLKOUT4", "CLKOUT5", "CLKOUT6",
            ];
            let mut out = Vec::new();
            for (i, &port) in OUT_PORTS.iter().enumerate() {
                let en_key = format!("CLKOUT{i}_EN");
                let enabled = match params.get(&en_key) {
                    Some(v) => v.eq_ignore_ascii_case("true"),
                    None => i == 0,
                };
                if !enabled {
                    continue;
                }
                let odiv_key = format!("ODIV{i}_SEL");
                let Some(odiv) = parse_or_default(&odiv_key, 8) else {
                    continue;
                };
                if odiv == 0 {
                    continue;
                }
                out.push(("CLKIN", port, mdiv, idiv.saturating_mul(odiv)));
            }
            return out;
        }
        if !matches!(cell_kind, "rPLL" | "PLLVR") {
            return Vec::new();
        }
        let is_true = |k: &str| {
            params
                .get(k)
                .is_some_and(|v| v.eq_ignore_ascii_case("true"))
        };
        // Dynamic dividers or external feedback cannot be derived statically; leave unconstrained
        // rather than deriving a potentially optimistic period.
        if is_true("DYN_IDIV_SEL") || is_true("DYN_FBDIV_SEL") || is_true("DYN_ODIV_SEL") {
            return Vec::new();
        }
        if let Some(fb) = params.get("CLKFB_SEL")
            && !fb.eq_ignore_ascii_case("internal")
        {
            return Vec::new();
        }
        let parse_or_default = |k: &str, def: u64| -> Option<u64> {
            match params.get(k) {
                Some(v) => parse_int_param(v),
                None => Some(def),
            }
        };
        let (Some(idiv_sel), Some(fbdiv_sel), Some(sdiv_raw)) = (
            parse_or_default("IDIV_SEL", 0),
            parse_or_default("FBDIV_SEL", 0),
            parse_or_default("DYN_SDIV_SEL", 2),
        ) else {
            return Vec::new();
        };
        let idiv = idiv_sel + 1;
        let fbdiv = fbdiv_sel + 1;
        if sdiv_raw == 0 {
            return Vec::new();
        }
        let (clkout_m, clkout_d) = if is_true("CLKOUT_BYPASS") {
            (1, 1)
        } else {
            (fbdiv, idiv)
        };
        let (clkoutp_m, clkoutp_d) = if is_true("CLKOUTP_BYPASS") {
            (1, 1)
        } else {
            (fbdiv, idiv)
        };
        let (clkoutd_m, clkoutd_d) = if is_true("CLKOUTD_BYPASS") {
            (1, 1)
        } else {
            let (src_m, src_d) = if params
                .get("CLKOUTD_SRC")
                .is_some_and(|v| v.eq_ignore_ascii_case("CLKOUTP"))
            {
                (clkoutp_m, clkoutp_d)
            } else {
                (clkout_m, clkout_d)
            };
            (src_m, src_d.saturating_mul(sdiv_raw))
        };
        let (d3_src_m, d3_src_d) = if params
            .get("CLKOUTD3_SRC")
            .is_some_and(|v| v.eq_ignore_ascii_case("CLKOUTP"))
        {
            (clkoutp_m, clkoutp_d)
        } else {
            (clkout_m, clkout_d)
        };
        vec![
            ("CLKIN", "CLKOUT", clkout_m, clkout_d),
            ("CLKIN", "CLKOUTP", clkoutp_m, clkoutp_d),
            ("CLKIN", "CLKOUTD", clkoutd_m, clkoutd_d),
            ("CLKIN", "CLKOUTD3", d3_src_m, d3_src_d.saturating_mul(3)),
        ]
    }
    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        matches!(cell_kind, "IBUF" | "BUFG" | "BUF").then_some(("I", "O"))
    }
    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        if is_gowin_dff(cell_kind) && matches!(port, "D" | "CE" | "RESET" | "SET") {
            DelayPs(self.timing.dff_setup_ps)
        } else {
            DelayPs(0)
        }
    }
    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        let t = &self.timing;
        match cell_kind {
            "LUT1" | "LUT2" | "LUT3" | "LUT4" => match in_port {
                "I0" => GowinTiming::pair(t.lut_i[0]),
                "I1" => GowinTiming::pair(t.lut_i[1]),
                "I2" => GowinTiming::pair(t.lut_i[2]),
                "I3" => GowinTiming::pair(t.lut_i[3]),
                _ => GowinTiming::pair(t.lut_i[0]),
            },
            "ALU" => match (in_port, out_port) {
                ("CIN", "COUT") => GowinTiming::pair(t.alu_cin_cout),
                ("CIN", "SUM") => GowinTiming::pair(t.alu_cin_sum),
                ("I0", "COUT") => GowinTiming::pair(t.alu_i_cout[0]),
                ("I1", "COUT") => GowinTiming::pair(t.alu_i_cout[1]),
                ("I3", "COUT") => GowinTiming::pair(t.alu_i_cout[2]),
                ("I0", "SUM") => GowinTiming::pair(t.alu_i_sum[0]),
                ("I1", "SUM") => GowinTiming::pair(t.alu_i_sum[1]),
                ("I3", "SUM") => GowinTiming::pair(t.alu_i_sum[2]),
                _ => GowinTiming::pair(t.alu_i_sum[1]),
            },
            "VCC" | "GND" => DelayPair::uniform(0),
            k if gowin_mux_level(k).is_some() && in_port == "S0" => GowinTiming::pair(t.mux_sel),
            k if gowin_mux_level(k).is_some() => GowinTiming::pair(t.mux_in),
            k if is_gowin_dff(k) => GowinTiming::pair(t.dff_clk_q),
            "IBUF" | "OBUF" | "IOBUF" | "TBUF" => DelayPair {
                min: DelayPs(700),
                max: DelayPs(1000),
            },
            "SP" | "SPX9" | "SDP" | "SDPB" | "SDPX9B" | "DP" | "DPB" | "DPX9B" => {
                GowinTiming::pair(t.bram_clk_q)
            }
            k if is_gowin_dsp(k) => DelayPair {
                min: DelayPs(1200),
                max: DelayPs(1800),
            },
            "rPLL" | "PLLVR" | "PLLA" | "PINCFG" | "GSR" | "BUFG" => DelayPair::uniform(0),
            k if is_gowin_osc(k) => DelayPair::uniform(0),
            _ => DelayPair::uniform(350),
        }
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        match (bel_kind, cell_kind) {
            ("LUT4", "LUT1" | "LUT2" | "LUT3" | "LUT4") => true,
            ("DFF", k) if is_gowin_dff(k) => true,
            ("IOB", "IBUF" | "OBUF" | "IOBUF" | "TBUF") => true,
            ("ALU", "ALU")
            | ("VCC", "VCC")
            | ("GND", "GND")
            | ("GSR", "GSR")
            | ("BUFG", "BUFG")
            | ("PINCFG", "PINCFG") => true,
            ("BSRAM", "SP" | "SDP" | "DP") => true,
            ("rPLL", "rPLL") | ("PLLVR", "PLLVR") | ("PLLA", "PLLA") => true,
            ("MULT9X9", "MULT9X9")
            | ("MULT18X18", "MULT18X18")
            | ("MULTALU18X18", "MULTALU18X18") => true,
            (b, c) if is_gowin_osc(b) => b == c,
            (b, c) if gowin_mux_level(b).is_some() => b == c,
            _ => false,
        }
    }
    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        check_gowin_placement_legality(db, &packed.netlist, cell_to_bel)
    }
    fn check_move_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &[Option<BelId>],
        bel_to_cell: &[Option<CellId>],
        tile_bels: &TileBelIndex,
        moved: &[CellId],
    ) -> Result<(), String> {
        check_gowin_move_legality(db, packed, cell_to_bel, bel_to_cell, tile_bels, moved)
    }
}

/// Position of a packed ALU inside its carry-chain cluster.
#[derive(Debug, Clone, Copy)]
struct AluPos {
    cluster: usize,
    /// Chain index (`0` = carry-in block at `ALU0`).
    k: usize,
}

/// Gowin packer (`LUT1..4`, `MUX2_LUT5..8` wide-LUT clusters, `ALU` carry
/// chains, `DFF*` with `LUT+DFF` / `ALU+DFF` slice pairing, `IBUF`, `OBUF`,
/// `VCC`/`GND`).
pub struct GowinPacker<'a> {
    pub device: &'a dyn GowinDb,
    pub cst: &'a GowinCst,
}

impl GowinPacker<'_> {
    fn const_bel(&self, kind: &str) -> Result<BelId, PackError> {
        (0..self.device.num_bels())
            .map(|i| BelId(i as u32))
            .find(|&b| self.device.bel_kind(b) == Some(kind))
            .ok_or_else(|| {
                PackError::Failed(format!(
                    "device DB has no `{kind}` constant-driver BEL (re-export the .gwdb)"
                ))
            })
    }
}

/// Mirror of nextpnr `GowinPacker::optimize_alu_lut` for `ALU_MODE=2` (ADDSUB):
/// when `I3` (add/sub select) and `I0` or `I1` are constant, fold them into
/// `RAW_ALU_LUT` and disconnect those pins.
fn optimize_alu_mode2(nl: &mut Netlist, consts: &ConstNets, alu: CellId) {
    let i3 = port_net(nl, alu, "I3");
    if !consts.is_const(i3) {
        return;
    }
    let addition = consts.is_vcc(i3);
    for i in 0..2 {
        let pin = if i == 0 { "I0" } else { "I1" };
        let n = port_net(nl, alu, pin);
        if !consts.is_const(n) {
            continue;
        }
        let vcc = consts.is_vcc(n);
        let lut: u32 = match (i, vcc, addition) {
            (0, true, true) => 0x303f,
            (0, true, false) => 0xc0cf,
            (0, false, true) => 0xc0c0,
            (0, false, false) => 0x3030,
            (_, true, true) => 0x505a,
            (_, true, false) => 0xa0aa,
            (_, false, true) => 0xa0aa,
            (_, false, false) => 0x505a,
        };
        disconnect_port(nl, alu, pin);
        disconnect_port(nl, alu, "I3");
        nl.cells[alu.0 as usize]
            .params
            .insert("RAW_ALU_LUT".into(), format!("{lut:032b}"));
        return;
    }
}

/// Pack `ALU` carry chains into `RelativeCluster`s rooted at a carry-in block
/// on `ALU0` (mirrors nextpnr `GowinPacker::pack_alus` for chips without
/// `CIN_MUX`, e.g. GW1N-9C). Returns the per-ALU chain positions.
fn pack_alu_chains(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    alu_cells: &[CellId],
    clusters: &mut Vec<RelativeCluster>,
) -> Result<HashMap<CellId, AluPos>, PackError> {
    let mut pos: HashMap<CellId, AluPos> = HashMap::new();
    if alu_cells.is_empty() {
        return Ok(pos);
    }
    // Validate pins and find chain heads up front (before any rewiring).
    let mut heads = Vec::new();
    for &a in alu_cells {
        let cell = &nl.cells[a.0 as usize];
        for p in &cell.ports {
            let pn = nl.interner.resolve(p.port);
            let ok = match pn {
                "I0" | "I1" | "I2" | "I3" | "CIN" => p.dir == PortDir::Input,
                "SUM" | "COUT" => p.dir == PortDir::Output,
                _ => false,
            };
            if !ok {
                return Err(PackError::Failed(format!(
                    "ALU `{}` has unsupported port `{pn}` ({:?})",
                    cell.hier_name, p.dir
                )));
            }
        }
        let cin = port_net(nl, a, "CIN").ok_or_else(|| {
            PackError::Failed(format!("CIN disconnected at ALU `{}`", cell.hier_name))
        })?;
        let chained = nl.nets[cin.0 as usize].users.len() == 1
            && net_driven_by(nl, cin, "ALU", "COUT").is_some();
        if !chained {
            heads.push(a);
        }
    }

    for head in heads {
        let cluster_idx = clusters.len();
        let head_name = nl.cells[head.0 as usize].hier_name.clone();
        let cin_net = port_net(nl, head, "CIN").expect("validated above");
        let vcc = consts.get_or_create(nl, true)?;

        // Carry-in block on ALU0: CIN == 0 (C2L), CIN == 1 (ONE2C), or CIN from logic.
        let blk_name = format!("{head_name}_HEAD_ALULC");
        let blk = nl.add_cell(blk_name.clone(), "ALU");
        let blk_net = nl.add_net(blk_name);
        rewire_port(nl, head, "CIN", PortDir::Input, blk_net)?;
        let connect = |nl: &mut Netlist, c, p, d, n| {
            nl.connect(c, p, d, n)
                .map_err(|e| PackError::Failed(e.to_string()))
        };
        connect(nl, blk, "COUT", PortDir::Output, blk_net)?;
        connect(nl, blk, "I2", PortDir::Input, vcc)?;
        let blk_params = &mut nl.cells[blk.0 as usize].params;
        if consts.is_gnd(Some(cin_net)) {
            blk_params.insert("ALU_MODE".into(), "C2L".into());
        } else if consts.is_vcc(Some(cin_net)) {
            blk_params.insert("ALU_MODE".into(), "ONE2C".into());
        } else {
            // 0000_0000_0000_1010: ignore I1, I3 and CIN, carry out = I0.
            blk_params.insert("ALU_MODE".into(), "C2L".into());
            blk_params.insert("RAW_ALU_LUT".into(), format!("{:032b}", 0x000a_u32));
            blk_params.insert("CIN_NETTYPE".into(), "LOGIC".into());
            connect(nl, blk, "I0", PortDir::Input, cin_net)?;
        }

        let mut chain = vec![blk];
        let mut cur = head;
        loop {
            if pos.contains_key(&cur) || chain.contains(&cur) {
                return Err(PackError::Failed(format!(
                    "cyclic ALU carry chain at `{}`",
                    nl.cells[cur.0 as usize].hier_name
                )));
            }
            pos.insert(
                cur,
                AluPos {
                    cluster: cluster_idx,
                    k: chain.len(),
                },
            );
            chain.push(cur);
            let params = &nl.cells[cur.0 as usize].params;
            let mode = params
                .get("ALU_MODE")
                .map(String::as_str)
                .unwrap_or("0")
                .to_owned();
            let raw_lut = params
                .get("RAW_ALU_LUT")
                .or_else(|| nl.cells[cur.0 as usize].attrs.get("RAW_ALU_LUT"));
            if let Some(raw_val) = raw_lut {
                let valid = matches!(raw_val.len(), 16 | 32)
                    && raw_val.bytes().all(|b| b == b'0' || b == b'1');
                if !valid {
                    return Err(PackError::Failed(format!(
                        "invalid RAW_ALU_LUT `{raw_val}` on ALU `{}` (expected 16- or 32-bit binary string)",
                        nl.cells[cur.0 as usize].hier_name
                    )));
                }
            }
            let has_raw = raw_lut.is_some();
            if !params.contains_key("ALU_MODE") {
                nl.cells[cur.0 as usize]
                    .params
                    .insert("ALU_MODE".into(), "0".into());
            }
            if !has_raw && parse_int_param(&mode) == Some(2) {
                optimize_alu_mode2(nl, consts, cur);
            }
            // I2 (pin C) must be 1 for all non-MUL ALU modes.
            match port_sig(nl, cur, "I2") {
                None => connect(nl, cur, "I2", PortDir::Input, vcc)?,
                Some(Signal::Net(n)) if n == vcc => {}
                Some(other) => {
                    return Err(PackError::Failed(format!(
                        "ALU `{}` I2 must be VCC, got {other:?}",
                        nl.cells[cur.0 as usize].hier_name
                    )));
                }
            }

            let Some(cout) = port_net(nl, cur, "COUT") else {
                break;
            };
            let users = &nl.nets[cout.0 as usize].users;
            if users.is_empty() {
                break;
            }
            let next = (users.len() == 1).then(|| users[0].clone()).filter(|u| {
                nl.interner.resolve(nl.cells[u.cell.0 as usize].kind) == "ALU"
                    && nl.interner.resolve(u.port) == "CIN"
            });
            if let Some(u) = next {
                cur = u.cell;
                continue;
            }
            // Carry leaves the chain into fabric: add a carry-out block (CIN -> SUM).
            let cur_name = nl.cells[cur.0 as usize].hier_name.clone();
            let tail_name = format!("{cur_name}_TAIL_ALULC");
            let tail = nl.add_cell(tail_name.clone(), "ALU");
            let tail_net = nl.add_net(tail_name);
            disconnect_port(nl, cur, "COUT");
            connect(nl, cur, "COUT", PortDir::Output, tail_net)?;
            connect(nl, tail, "CIN", PortDir::Input, tail_net)?;
            connect(nl, tail, "SUM", PortDir::Output, cout)?;
            connect(nl, tail, "I2", PortDir::Input, vcc)?;
            nl.cells[tail.0 as usize]
                .params
                .insert("ALU_MODE".into(), "C2L".into());
            chain.push(tail);
            break;
        }
        // ALUs are always paired within a CLS.
        if chain.len() % 2 == 1 {
            let last_name = nl.cells[chain[chain.len() - 1].0 as usize]
                .hier_name
                .clone();
            let dummy = nl.add_cell(format!("{last_name}_DUMMY_ALULC"), "ALU");
            nl.cells[dummy.0 as usize]
                .params
                .insert("ALU_MODE".into(), "C2L".into());
            chain.push(dummy);
        }
        let members = chain
            .iter()
            .enumerate()
            .skip(1)
            .map(|(k, &c)| (c, (k / ALUS_PER_TILE) as i16, 0, (k % ALUS_PER_TILE) as i16))
            .collect();
        clusters.push(RelativeCluster {
            root: blk,
            require_root_z: Some(ALU0_Z),
            members,
        });
    }

    for &a in alu_cells {
        if !pos.contains_key(&a) {
            return Err(PackError::Failed(format!(
                "pure cyclic ALU carry loop involving `{}`",
                nl.cells[a.0 as usize].hier_name
            )));
        }
    }
    Ok(pos)
}

/// Mirror of nextpnr `GowinPacker::bsram_rename_ports`:
/// Gowin BSRAMs are physically 36-bit (four 9-bit bytes); 16-bit and 32-bit
/// modes skip every 9th pin on `DI` / `DO`.
fn bsram_rename_ports(nl: &mut Netlist, cell: CellId, bit_width: u64, prefix: &str, offset: usize) {
    let num = if matches!(bit_width, 9 | 18 | 36) {
        36
    } else {
        32
    };
    let mut j = offset;
    for i in 0..num {
        if i > 0 && i % 8 == 0 && matches!(bit_width, 16 | 32) {
            j += 1;
        }
        let dst = if offset != 0 { j % 36 } else { j };
        rename_cell_port(
            nl,
            cell,
            &format!("{prefix}[{i}]"),
            &format!("{prefix}{dst}"),
        );
        j += 1;
    }
}

/// Ensure a BSRAM integer parameter is stored as a fixed-width binary string (as required by
/// `gowin_pack`), rejecting malformed or out-of-range values instead of silently defaulting.
fn ensure_bsram_bin_param(
    nl: &mut Netlist,
    cell: CellId,
    key: &str,
    default: u64,
    width: usize,
) -> Result<u64, PackError> {
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    let params = &mut nl.cells[cell.0 as usize].params;
    let val = if let Some(cur) = params.get(key) {
        parse_int_param(cur).ok_or_else(|| {
            PackError::Failed(format!(
                "BSRAM `{cell_name}` has malformed parameter `{key}={cur}`"
            ))
        })?
    } else {
        default
    };
    if width < 64 && val >= (1u64 << width) {
        return Err(PackError::Failed(format!(
            "BSRAM `{cell_name}` parameter `{key}={val}` exceeds {width}-bit width"
        )));
    }
    params.insert(key.into(), format!("{val:0width$b}"));
    Ok(val)
}

/// Fail closed if any `BLKSEL*` pin on `cell` is driven by a non-GND net (`NEED_BLKSEL_FIX`).
fn reject_nonzero_blksel_pins(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    prefixes: &[&str],
) -> Result<(), PackError> {
    let cell_name = &nl.cells[cell.0 as usize].hier_name;
    for prefix in prefixes {
        for i in 0..3 {
            let p_bracket = format!("{prefix}[{i}]");
            let p_flat = format!("{prefix}{i}");
            for pname in [&p_bracket, &p_flat] {
                if let Some(net) = port_net(nl, cell, pname)
                    && !consts.is_gnd(Some(net))
                {
                    return Err(PackError::Failed(format!(
                        "BSRAM `{cell_name}` uses dynamic/non-zero `{pname}` (NEED_BLKSEL_FIX not yet implemented)"
                    )));
                }
            }
        }
    }
    Ok(())
}

/// Pack a Gowin `SP` / `SPX9` / `SDP` / `SDPB` / `SDPX9B` / `DP` / `DPB` / `DPX9B` cell onto the `BSRAM` BEL pinout.
fn pack_bsram_cell(
    nl: &mut Netlist,
    consts: &mut ConstNets,
    cell: CellId,
    family_code: &str,
) -> Result<(), PackError> {
    let kind = nl
        .interner
        .resolve(nl.cells[cell.0 as usize].kind)
        .to_owned();
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    // Fail closed on families requiring chip-specific BSRAM logic workarounds not yet implemented.
    if matches!(family_code, "GW1N-1" | "GW1N-4" | "GW1N-9" | "GW2A-18") {
        return Err(PackError::Failed(format!(
            "BSRAM `{cell_name}` ({kind}) is not yet supported on {family_code} (NEED_SP_FIX)"
        )));
    }
    let needs_outreg_fix = matches!(family_code, "GW1N-9C" | "GW2A-18C");
    let lacks_single_sp32 = matches!(family_code, "GW1N-9C" | "GW1NS-4" | "GW1NS-4C");
    let is_gw5a = family_code.starts_with("GW5A");

    match kind.as_str() {
        "SP" | "SPX9" => {
            let is_x9 = kind == "SPX9";
            let default_bw = if is_x9 { 36 } else { 32 };
            nl.cells[cell.0 as usize]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            let bw = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH", default_bw, 32)?;
            let blk_sel = ensure_bsram_bin_param(nl, cell, "BLK_SEL", 0, 3)?;
            let read_mode = ensure_bsram_bin_param(nl, cell, "READ_MODE", 0, 1)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE", 0, 2)?;
            nl.cells[cell.0 as usize]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            let wide = bw == 32 || bw == 36;
            if wide && lacks_single_sp32 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BIT_WIDTH={bw}) requires two-BSRAM splitting on {family_code}"
                )));
            }
            if needs_outreg_fix && read_mode == 1 && bw < 16 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} READ_MODE=1 BIT_WIDTH={bw}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk_sel != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL={blk_sel}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSEL"])?;

            for i in 0..3 {
                rename_cell_port(nl, cell, &format!("BLKSEL[{i}]"), &format!("BLKSEL{i}"));
                if wide {
                    copy_cell_port(nl, cell, &format!("BLKSEL{i}"), &format!("BLKSELB{i}"))?;
                }
            }
            for i in 0..14 {
                rename_cell_port(nl, cell, &format!("AD[{i}]"), &format!("AD{i}"));
                if wide {
                    if i < 4 {
                        if i > 1 {
                            let gnd = consts.get_or_create(nl, false)?;
                            if let Some(n) = port_net(nl, cell, &format!("AD{i}")) {
                                rewire_port(nl, cell, &format!("ADB{}", i - 2), PortDir::Input, n)?;
                            }
                            rewire_port(nl, cell, &format!("AD{i}"), PortDir::Input, gnd)?;
                            rewire_port(nl, cell, &format!("ADB{i}"), PortDir::Input, gnd)?;
                        }
                    } else {
                        copy_cell_port(nl, cell, &format!("AD{i}"), &format!("ADB{i}"))?;
                    }
                }
            }
            if wide {
                for (a, b) in [
                    ("CLK", "CLKB"),
                    ("OCE", "OCEB"),
                    ("CE", "CEB"),
                    ("RESET", "RESETB"),
                    ("WRE", "WREB"),
                ] {
                    copy_cell_port(nl, cell, a, b)?;
                }
                let gnd = consts.get_or_create(nl, false)?;
                let vcc = consts.get_or_create(nl, true)?;
                rewire_port(nl, cell, "AD4", PortDir::Input, gnd)?;
                rewire_port(nl, cell, "ADB4", PortDir::Input, vcc)?;
            }
            bsram_rename_ports(nl, cell, bw, "DI", 0);
            bsram_rename_ports(nl, cell, bw, "DO", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell.0 as usize].kind = nl.interner.intern("SP");
            Ok(())
        }
        "SDP" | "SDPB" | "SDPX9B" => {
            let is_x9 = kind == "SDPX9B";
            let default_bw = if is_x9 { 36 } else { 32 };
            nl.cells[cell.0 as usize]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            // Legacy `SDP` uses a single `BLK_SEL` parameter; translate it to `BLK_SEL_0`/`BLK_SEL_1`.
            if kind == "SDP"
                && let Some(legacy_blk) = nl.cells[cell.0 as usize].params.remove("BLK_SEL")
            {
                let p = &mut nl.cells[cell.0 as usize].params;
                p.entry("BLK_SEL_0".into())
                    .or_insert_with(|| legacy_blk.clone());
                p.entry("BLK_SEL_1".into()).or_insert(legacy_blk);
            }
            let bw0 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_0", default_bw, 32)?;
            let bw1 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_1", default_bw, 32)?;
            let blk0 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_0", 0, 3)?;
            let blk1 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_1", 0, 3)?;
            let read_mode = ensure_bsram_bin_param(nl, cell, "READ_MODE", 0, 1)?;
            nl.cells[cell.0 as usize]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            if bw0 != bw1 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) asymmetric widths BIT_WIDTH_0={bw0} != BIT_WIDTH_1={bw1} are not yet supported"
                )));
            }
            if needs_outreg_fix && read_mode == 1 && bw1 < 16 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} READ_MODE=1 BIT_WIDTH_1={bw1}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk0 != 0 || blk1 != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL_0={blk0} BLK_SEL_1={blk1}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSELA", "BLKSELB", "BLKSEL"])?;

            if port_net(nl, cell, "OCEB").is_none() {
                copy_cell_port(nl, cell, "OCE", "OCEB")?;
            }
            if port_net(nl, cell, "RESETB").is_none() {
                rename_cell_port(nl, cell, "RESET", "RESETB");
            }
            let vcc = consts.get_or_create(nl, true)?;
            let gnd = consts.get_or_create(nl, false)?;
            if port_net(nl, cell, "WREA").is_none() {
                rewire_port(nl, cell, "WREA", PortDir::Input, vcc)?;
            }
            let wide_b = bw1 == 32 || bw1 == 36;
            if is_gw5a && wide_b {
                // GW5A `NEED_SDP_FIX`: split 32/36-bit SDP into two 16/18-bit SDPs (`<name>` + `<name>_AUX`).
                let half_bw = bw1 / 2;
                let half_bw_bin = format!("{half_bw:032b}");
                nl.cells[cell.0 as usize]
                    .params
                    .insert("BIT_WIDTH_0".into(), half_bw_bin.clone());
                nl.cells[cell.0 as usize]
                    .params
                    .insert("BIT_WIDTH_1".into(), half_bw_bin);

                let aux = nl.add_cell(format!("{cell_name}_AUX"), "SDP");
                let main_params = nl.cells[cell.0 as usize].params.clone();
                let main_subtype = nl.cells[cell.0 as usize]
                    .attrs
                    .get("BSRAM_SUBTYPE")
                    .cloned()
                    .unwrap_or_default();
                nl.cells[aux.0 as usize]
                    .attrs
                    .insert("BSRAM_SUBTYPE".into(), main_subtype);
                nl.cells[aux.0 as usize]
                    .attrs
                    .insert("AUX".into(), "00000000000000000000000000000001".into());
                for (k, v) in &main_params {
                    if !k.starts_with("INIT_RAM_") {
                        nl.cells[aux.0 as usize].params.insert(k.clone(), v.clone());
                    }
                }
                // Handle INIT_RAM_* if any non-zero bits exist (fail closed if non-zero init needs interleaving,
                // or drop all-zero INIT_RAM_* rows which are redundant).
                let init_keys: Vec<String> = nl.cells[cell.0 as usize]
                    .params
                    .keys()
                    .filter(|k| k.starts_with("INIT_RAM_"))
                    .cloned()
                    .collect();
                for k in init_keys {
                    let v = nl.cells[cell.0 as usize]
                        .params
                        .remove(&k)
                        .unwrap_or_default();
                    if v.bytes().any(|b| b == b'1') {
                        return Err(PackError::Failed(format!(
                            "BSRAM `{cell_name}` ({kind} BIT_WIDTH={bw1}) non-zero `{k}` splitting not yet implemented on {family_code}"
                        )));
                    }
                }

                // Shared control signals for aux.
                for pname in [
                    "CLKA",
                    "CLKB",
                    "CEA",
                    "CEB",
                    "OCE",
                    "OCEB",
                    "RESETB",
                    "BLKSELA[0]",
                    "BLKSELA[1]",
                    "BLKSELA[2]",
                    "BLKSELB[0]",
                    "BLKSELB[1]",
                    "BLKSELB[2]",
                ] {
                    if let Some(n) = port_net(nl, cell, pname) {
                        rewire_port(nl, aux, pname, PortDir::Input, n)?;
                    }
                }
                rewire_port(nl, cell, "WREB", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "WREA", PortDir::Input, vcc)?;
                rewire_port(nl, aux, "WREB", PortDir::Input, gnd)?;

                // Byte enables & address lines:
                // Main: ADA0..1 = orig ADA[0..1], ADA2..4 = GND, ADB0..4 = GND, ADA5..13/ADB5..13 unchanged.
                // Aux:  ADA0..1 = orig ADA[2..3], ADA2..3 = GND, ADA4 = VCC, ADB0..3 = GND, ADB4 = VCC, ADA5..13/ADB5..13 copied.
                let ada2 = port_net(nl, cell, "ADA[2]").unwrap_or(gnd);
                let ada3 = port_net(nl, cell, "ADA[3]").unwrap_or(gnd);
                rewire_port(nl, aux, "ADA0", PortDir::Input, ada2)?;
                rewire_port(nl, aux, "ADA1", PortDir::Input, ada3)?;
                for i in 2..=4 {
                    rewire_port(nl, cell, &format!("ADA[{i}]"), PortDir::Input, gnd)?;
                }
                rewire_port(nl, aux, "ADA2", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "ADA3", PortDir::Input, gnd)?;
                rewire_port(nl, aux, "ADA4", PortDir::Input, vcc)?;
                for i in 0..=4 {
                    rewire_port(nl, cell, &format!("ADB[{i}]"), PortDir::Input, gnd)?;
                }
                for i in 0..=3 {
                    rewire_port(nl, aux, &format!("ADB{i}"), PortDir::Input, gnd)?;
                }
                rewire_port(nl, aux, "ADB4", PortDir::Input, vcc)?;
                for i in 5..14 {
                    if let Some(n) = port_net(nl, cell, &format!("ADA[{i}]")) {
                        rewire_port(nl, aux, &format!("ADA{i}"), PortDir::Input, n)?;
                    }
                    if let Some(n) = port_net(nl, cell, &format!("ADB[{i}]")) {
                        rewire_port(nl, aux, &format!("ADB{i}"), PortDir::Input, n)?;
                    }
                }

                // Move upper half of DI/DO to aux, then rename both halves for 16/18-bit mode.
                let half = half_bw as usize;
                for i in 0..half {
                    let src_di = format!("DI[{}]", i + half);
                    if let Some(n) = port_net(nl, cell, &src_di) {
                        disconnect_port(nl, cell, &src_di);
                        rewire_port(nl, aux, &format!("DI[{i}]"), PortDir::Input, n)?;
                    }
                    let src_do = format!("DO[{}]", i + half);
                    if let Some(n) = port_net(nl, cell, &src_do) {
                        disconnect_port(nl, cell, &src_do);
                        rewire_port(nl, aux, &format!("DO[{i}]"), PortDir::Output, n)?;
                    }
                }
                bsram_rename_ports(nl, cell, half_bw, "DI", 0);
                bsram_rename_ports(nl, cell, half_bw, "DO", 18);
                bsram_rename_ports(nl, aux, half_bw, "DI", 0);
                bsram_rename_ports(nl, aux, half_bw, "DO", 18);
                strip_port_brackets(nl, cell);
                strip_port_brackets(nl, aux);
                nl.cells[cell.0 as usize].kind = nl.interner.intern("SDP");
                return Ok(());
            }

            if port_net(nl, cell, "WREB").is_none() {
                rewire_port(
                    nl,
                    cell,
                    "WREB",
                    PortDir::Input,
                    if wide_b { vcc } else { gnd },
                )?;
            }
            bsram_rename_ports(nl, cell, bw1, "DO", if wide_b { 0 } else { 18 });
            bsram_rename_ports(nl, cell, bw1, "DI", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell.0 as usize].kind = nl.interner.intern("SDP");
            Ok(())
        }
        "DP" | "DPB" | "DPX9B" => {
            let is_x9 = kind == "DPX9B";
            let default_bw = if is_x9 { 18 } else { 16 };
            nl.cells[cell.0 as usize]
                .attrs
                .insert("BSRAM_SUBTYPE".into(), if is_x9 { "X9" } else { "" }.into());
            let bw0 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_0", default_bw, 32)?;
            let bw1 = ensure_bsram_bin_param(nl, cell, "BIT_WIDTH_1", default_bw, 32)?;
            let blk0 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_0", 0, 3)?;
            let blk1 = ensure_bsram_bin_param(nl, cell, "BLK_SEL_1", 0, 3)?;
            let rm0 = ensure_bsram_bin_param(nl, cell, "READ_MODE0", 0, 1)?;
            let rm1 = ensure_bsram_bin_param(nl, cell, "READ_MODE1", 0, 1)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE0", 0, 32)?;
            ensure_bsram_bin_param(nl, cell, "WRITE_MODE1", 0, 32)?;
            nl.cells[cell.0 as usize]
                .params
                .entry("RESET_MODE".into())
                .or_insert_with(|| "SYNC".into());

            if bw0 >= 32 || bw1 >= 32 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) unsupported DP width BIT_WIDTH_0={bw0} BIT_WIDTH_1={bw1}"
                )));
            }
            if needs_outreg_fix && ((rm0 == 1 && bw0 < 16) || (rm1 == 1 && bw1 < 16)) {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind}) requires NEED_BSRAM_OUTREG_FIX on {family_code}"
                )));
            }
            if blk0 != 0 || blk1 != 0 {
                return Err(PackError::Failed(format!(
                    "BSRAM `{cell_name}` ({kind} BLK_SEL_0={blk0} BLK_SEL_1={blk1}) requires NEED_BLKSEL_FIX"
                )));
            }
            reject_nonzero_blksel_pins(nl, consts, cell, &["BLKSELA", "BLKSELB"])?;

            bsram_rename_ports(nl, cell, bw0, "DIA", 0);
            bsram_rename_ports(nl, cell, bw0, "DOA", 0);
            bsram_rename_ports(nl, cell, bw1, "DIB", 0);
            bsram_rename_ports(nl, cell, bw1, "DOB", 0);
            strip_port_brackets(nl, cell);
            nl.cells[cell.0 as usize].kind = nl.interner.intern("DP");
            Ok(())
        }
        other => Err(PackError::UnsupportedPrimitive(
            other.to_owned(),
            "gowin".into(),
        )),
    }
}

/// Pack a Gowin `rPLL` / `PLLVR` cell: strip bus brackets so ports match the Apycula BEL pins.
fn pack_pll_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    strip_port_brackets(nl, cell);
    Ok(())
}

/// Pack a Gowin internal oscillator (`OSC`/`OSCZ`/`OSCH`/`OSCF`/`OSCW`/`OSCO`/`OSCA`):
/// normalize `FREQ_DIV` to a binary string and reject odd divisors (required by `gowin_pack`).
fn pack_osc_cell(nl: &mut Netlist, cell: CellId) -> Result<(), PackError> {
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    let kind = nl
        .interner
        .resolve(nl.cells[cell.0 as usize].kind)
        .to_owned();
    if let Some(raw) = nl.cells[cell.0 as usize].params.get("FREQ_DIV").cloned() {
        let is_bin = !raw.is_empty() && raw.bytes().all(|b| b == b'0' || b == b'1');
        let val = if is_bin {
            u64::from_str_radix(&raw, 2).ok()
        } else {
            raw.parse::<u64>().ok()
        }
        .ok_or_else(|| {
            PackError::Failed(format!(
                "{kind} `{cell_name}` has malformed FREQ_DIV `{raw}`"
            ))
        })?;
        if val == 0 || val % 2 != 0 {
            return Err(PackError::Failed(format!(
                "{kind} `{cell_name}` FREQ_DIV={val} must be a positive even integer"
            )));
        }
        if !is_bin {
            nl.cells[cell.0 as usize]
                .params
                .insert("FREQ_DIV".into(), format!("{val:032b}"));
        }
    }
    Ok(())
}

/// Record `NET_{port}` (`VCC`/`GND`/`NET`/empty) on a DSP cell, matching nextpnr
/// `GowinPacker::pass_net_type` for `gowin_pack`.
fn set_dsp_net_type_attr(nl: &mut Netlist, consts: &ConstNets, cell: CellId, port: &str) {
    let tag = match port_net(nl, cell, port) {
        Some(n) if consts.is_vcc(Some(n)) => "VCC",
        Some(n) if consts.is_gnd(Some(n)) => "GND",
        Some(_) => "NET",
        None => "",
    };
    nl.cells[cell.0 as usize]
        .attrs
        .insert(format!("NET_{port}"), tag.into());
}

/// Disconnect all ports on `cell` whose name starts with any prefix in `prefixes`.
fn disconnect_port_prefixes(nl: &mut Netlist, cell: CellId, prefixes: &[&str]) {
    let to_drop: Vec<String> = nl.cells[cell.0 as usize]
        .ports
        .iter()
        .filter_map(|p| {
            let name = nl.interner.resolve(p.port);
            prefixes
                .iter()
                .any(|pfx| name.starts_with(pfx))
                .then(|| name.to_owned())
        })
        .collect();
    for name in to_drop {
        disconnect_port(nl, cell, &name);
    }
}

/// Map `CLK`/`CE`/`RESET` onto DSP BEL channel 0 (`CLK0`/`CE0`/`RESET0`) and record
/// the channel index attributes required by `gowin_pack`.
fn bind_dsp_control_channel0(nl: &mut Netlist, cell: CellId) {
    let zero_32 = format!("{:032b}", 0u32);
    for (src, dst) in [("CLK", "CLK0"), ("CE", "CE0"), ("RESET", "RESET0")] {
        if rename_cell_port(nl, cell, src, dst) || port_net(nl, cell, dst).is_some() {
            nl.cells[cell.0 as usize]
                .attrs
                .insert(src.into(), zero_32.clone());
        }
    }
}

/// Fail closed if any DSP cascade/shift bus port is actively connected to a non-constant
/// fabric/cascade signal (instead of silently disconnecting it and altering the circuit).
fn reject_connected_dsp_cascade_ports(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    prefixes: &[&str],
) -> Result<(), PackError> {
    let c = &nl.cells[cell.0 as usize];
    for p in &c.ports {
        let pname = nl.interner.resolve(p.port);
        if !prefixes.iter().any(|pfx| pname.starts_with(pfx)) {
            continue;
        }
        let Signal::Net(n) = p.signal else {
            continue;
        };
        if consts.is_const(Some(n)) {
            continue;
        }
        let net = &nl.nets[n.0 as usize];
        let has_other_endpoint = net.driver.as_ref().is_some_and(|d| d.cell != cell)
            || net.users.iter().any(|u| u.cell != cell);
        if has_other_endpoint {
            return Err(PackError::Failed(format!(
                "DSP `{}` has active cascade port `{pname}` on net `{}` (DSP cascades are not yet supported)",
                c.hier_name, net.hier_name
            )));
        }
    }
    Ok(())
}

/// Pack a Gowin DSP cell (`MULT9X9`, `MULT18X18`, `MULTALU18X18`) onto its Apycula
/// BEL pinout and set the attributes/parameters required by `gowin_pack`.
fn pack_dsp_cell(nl: &mut Netlist, consts: &mut ConstNets, cell: CellId) -> Result<(), PackError> {
    let kind = nl
        .interner
        .resolve(nl.cells[cell.0 as usize].kind)
        .to_owned();
    let cell_name = nl.cells[cell.0 as usize].hier_name.clone();
    match kind.as_str() {
        "MULT9X9" | "MULT18X18" => {
            set_dsp_net_type_attr(nl, consts, cell, "ASEL");
            set_dsp_net_type_attr(nl, consts, cell, "BSEL");
            strip_port_brackets(nl, cell);
            bind_dsp_control_channel0(nl, cell);
            reject_connected_dsp_cascade_ports(nl, consts, cell, &["SIA", "SIB", "SOA", "SOB"])?;
            disconnect_port_prefixes(nl, cell, &["SIA", "SIB", "SOA", "SOB"]);
            Ok(())
        }
        "MULTALU18X18" => {
            let mode = {
                let params = &mut nl.cells[cell.0 as usize].params;
                let val = if let Some(raw) = params.get("MULTALU18X18_MODE") {
                    parse_int_param(raw).ok_or_else(|| {
                        PackError::Failed(format!(
                            "MULTALU18X18 `{cell_name}` has malformed MULTALU18X18_MODE `{raw}`"
                        ))
                    })?
                } else {
                    0
                };
                if val > 2 {
                    return Err(PackError::Failed(format!(
                        "MULTALU18X18 `{cell_name}` MULTALU18X18_MODE={val} must be 0, 1, or 2"
                    )));
                }
                params.insert("MULTALU18X18_MODE".into(), format!("{val:032b}"));
                val
            };
            let ab_sfx = if mode == 2 { '0' } else { '1' };
            for i in 0..18 {
                if !rename_cell_port(nl, cell, &format!("A[{i}]"), &format!("A{i}{ab_sfx}")) {
                    rename_cell_port(nl, cell, &format!("A{i}"), &format!("A{i}{ab_sfx}"));
                }
                if !rename_cell_port(nl, cell, &format!("B[{i}]"), &format!("B{i}{ab_sfx}")) {
                    rename_cell_port(nl, cell, &format!("B{i}"), &format!("B{i}{ab_sfx}"));
                }
            }
            strip_port_brackets(nl, cell);
            match mode {
                0 => {
                    for i in 0..54 {
                        disconnect_port(nl, cell, &format!("D{i}"));
                    }
                }
                1 => {
                    for i in 0..54 {
                        disconnect_port(nl, cell, &format!("C{i}"));
                        disconnect_port(nl, cell, &format!("D{i}"));
                    }
                }
                _ => {
                    for i in 0..54 {
                        disconnect_port(nl, cell, &format!("C{i}"));
                    }
                }
            }
            let gnd = consts.get_or_create(nl, false)?;
            if mode != 2 {
                rename_cell_port(nl, cell, "ASIGN", "ASIGN1");
                rename_cell_port(nl, cell, "BSIGN", "BSIGN1");
                rewire_port(nl, cell, "ASIGN0", PortDir::Input, gnd)?;
                rewire_port(nl, cell, "BSIGN0", PortDir::Input, gnd)?;
                disconnect_port(nl, cell, "DSIGN");
            } else {
                rename_cell_port(nl, cell, "ASIGN", "ASIGN0");
                rename_cell_port(nl, cell, "BSIGN", "BSIGN0");
                rewire_port(nl, cell, "ASIGN1", PortDir::Input, gnd)?;
            }
            set_dsp_net_type_attr(nl, consts, cell, "ACCLOAD");
            if rename_cell_port(nl, cell, "ACCLOAD", "ACCLOAD0") {
                copy_cell_port(nl, cell, "ACCLOAD0", "ACCLOAD1")?;
            }
            bind_dsp_control_channel0(nl, cell);
            reject_connected_dsp_cascade_ports(nl, consts, cell, &["CASI", "CASO"])?;
            disconnect_port_prefixes(nl, cell, &["CASI", "CASO"]);
            Ok(())
        }
        other => Err(PackError::UnsupportedPrimitive(
            other.to_owned(),
            "gowin".into(),
        )),
    }
}

impl Packer for GowinPacker<'_> {
    fn family(&self) -> &str {
        "gowin"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut packed_nl = netlist.clone();
        let mut consts = normalize_constants(&mut packed_nl)?;
        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut matched_cst: HashSet<String> = HashSet::new();

        // Map top-port net -> (top-port name, direction) for matching IBUF/OBUF to CST IO_LOC.
        let mut port_net_to_info: HashMap<NetId, (String, PortDir)> = HashMap::new();
        for tp in &packed_nl.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    let pname = if tp.bits.len() == 1 {
                        tp.name.clone()
                    } else {
                        format!("{}[{bit_idx}]", tp.name)
                    };
                    port_net_to_info.insert(nid, (pname, tp.dir));
                }
            }
        }

        let mut dff_cells: Vec<CellId> = Vec::new();
        let mut alu_cells: Vec<CellId> = Vec::new();
        let mut bsram_cells: Vec<CellId> = Vec::new();
        let mut pll_cells: Vec<CellId> = Vec::new();
        let mut osc_cells: Vec<CellId> = Vec::new();
        let mut dsp_cells: Vec<CellId> = Vec::new();
        let mut has_gsr = false;
        let mut has_pincfg = false;

        for ci in 0..packed_nl.cells.len() {
            let cell = &packed_nl.cells[ci];
            let cell_id = cell.id;
            let kind = packed_nl.interner.resolve(cell.kind).to_owned();
            // Fail closed on literal constants outside supported primitives (lowered in `normalize_constants`).
            for p in &cell.ports {
                if let Signal::Const(cb) = p.signal {
                    return Err(PackError::Failed(format!(
                        "unsupported constant {cb:?} on {kind} `{}` port `{}`",
                        cell.hier_name,
                        packed_nl.interner.resolve(p.port)
                    )));
                }
            }
            match kind.as_str() {
                "LUT1" | "LUT2" | "LUT3" | "LUT4" => {}
                "BUFG" => {}
                k if gowin_mux_level(k).is_some() => {}
                "ALU" => alu_cells.push(cell_id),
                "SP" | "SPX9" | "SDP" | "SDPB" | "SDPX9B" | "DP" | "DPB" | "DPX9B" => {
                    bsram_cells.push(cell_id)
                }
                "rPLL" | "PLLVR" | "PLLA" => pll_cells.push(cell_id),
                k if is_gowin_osc(k) => osc_cells.push(cell_id),
                k if is_gowin_dsp(k) => dsp_cells.push(cell_id),
                "PINCFG" => {
                    has_pincfg = true;
                    if let Some(bel) = (0..self.device.num_bels())
                        .map(|i| BelId(i as u32))
                        .find(|&b| self.device.bel_kind(b) == Some("PINCFG"))
                    {
                        fixed_bels.insert(cell_id, bel);
                    }
                }
                "GSR" => {
                    has_gsr = true;
                    if let Some(bel) = (0..self.device.num_bels())
                        .map(|i| BelId(i as u32))
                        .find(|&b| self.device.bel_kind(b) == Some("GSR"))
                    {
                        fixed_bels.insert(cell_id, bel);
                    }
                }
                "VCC" | "GND" => {
                    let bel = self.const_bel(&kind)?;
                    fixed_bels.insert(cell_id, bel);
                }
                k if is_gowin_dff(k) => {
                    dff_cells.push(cell_id);
                }
                "IBUF" | "OBUF" | "IOBUF" | "TBUF" => {
                    let (pad_port, expected_dir, pad_is_user) = match kind.as_str() {
                        "IBUF" => ("I", PortDir::Input, true),
                        "OBUF" => ("O", PortDir::Output, false),
                        "TBUF" => ("O", PortDir::Output, false),
                        "IOBUF" => ("IO", PortDir::Inout, true),
                        _ => unreachable!(),
                    };
                    let pad_net = cell
                        .ports
                        .iter()
                        .find(|p| packed_nl.interner.resolve(p.port) == pad_port)
                        .and_then(|p| match p.signal {
                            Signal::Net(n) => Some(n),
                            _ => None,
                        })
                        .ok_or_else(|| {
                            PackError::Failed(format!(
                                "{kind} `{}` missing pad net on port `{pad_port}`",
                                cell.hier_name
                            ))
                        })?;
                    // Validate that the pad net has ONLY this buffer terminal before excluding it.
                    let ninfo = &packed_nl.nets[pad_net.0 as usize];
                    let valid_pad_net = if pad_is_user {
                        ninfo.driver.is_none()
                            && ninfo.users.len() == 1
                            && ninfo.users[0].cell == cell_id
                    } else {
                        ninfo.users.is_empty()
                            && ninfo.driver.as_ref().is_some_and(|d| d.cell == cell_id)
                    };
                    if !valid_pad_net {
                        return Err(PackError::Failed(format!(
                            "pad net `{}` on {kind} `{}` has unexpected extra fabric connections",
                            ninfo.hier_name, cell.hier_name
                        )));
                    }

                    let (port_name, port_dir) =
                        port_net_to_info.get(&pad_net).ok_or_else(|| {
                            PackError::Failed(format!(
                                "{kind} `{}` pad net {:?} is not a top-level port",
                                cell.hier_name, pad_net
                            ))
                        })?;
                    if *port_dir != expected_dir {
                        return Err(PackError::Failed(format!(
                            "{kind} `{}` connected to top port `{port_name}` with direction {:?} (expected {:?})",
                            cell.hier_name, port_dir, expected_dir
                        )));
                    }
                    let port_name = port_name.clone();
                    let pin = self.cst.port_to_pin.get(&port_name).ok_or_else(|| {
                        PackError::Failed(format!("missing CST IO_LOC for port `{port_name}`"))
                    })?;
                    matched_cst.insert(port_name.clone());
                    let bel = self
                        .device
                        .pin_bel(pin)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                    fixed_bels.insert(cell_id, bel);

                    if let Some(io_attrs) = self.cst.port_attrs.get(&port_name) {
                        let cell_attrs = &mut packed_nl.cells[ci].attrs;
                        for (k, v) in io_attrs {
                            cell_attrs.insert(k.clone(), v.clone());
                        }
                    }

                    packed_nl.nets[pad_net.0 as usize].driver = None;
                    packed_nl.nets[pad_net.0 as usize].users.clear();
                }
                other => {
                    return Err(PackError::UnsupportedPrimitive(
                        other.to_owned(),
                        "gowin".into(),
                    ));
                }
            }
        }

        // Pack BSRAM (`SP`/`SDP`), `rPLL`, `OSC*`, and DSP cells (may create `$PACKER_VCC`/`$PACKER_GND`).
        for bsram in bsram_cells {
            pack_bsram_cell(
                &mut packed_nl,
                &mut consts,
                bsram,
                self.device.family_code(),
            )?;
        }
        for pll in pll_cells {
            pack_pll_cell(&mut packed_nl, pll)?;
        }
        for osc in osc_cells {
            pack_osc_cell(&mut packed_nl, osc)?;
        }
        for dsp in dsp_cells {
            pack_dsp_cell(&mut packed_nl, &mut consts, dsp)?;
        }

        // Infer hardwired `MUX2_LUT5..7` from 2:1 mux LUTs before wide-LUT packing.
        infer_gowin_wide_muxes(&mut packed_nl)?;
        promote_small_luts_to_fast_pins(&mut packed_nl)?;
        // Wide-LUT `MUX2_LUT5..8` trees (rooted at the widest mux, LUT4 leaves).
        let wide_pos = pack_wide_luts(&packed_nl, &mut clusters)?;

        // ALU carry chains (may create `$PACKER_VCC` and carry-in/out/dummy ALUs).
        let alu_pos = pack_alu_chains(&mut packed_nl, &mut consts, &alu_cells, &mut clusters)?;

        // Gowin requires a placed & routed GSR cell (`GSRMODE = ACTIVE_LOW`): without GSR,
        // `gowin_pack` leaves GOE disabled; without routing `$PACKER_VCC` to `GSR.GSRI`, the
        // chip stays held in active-low global reset on real silicon.
        if !has_gsr
            && let Some(gsr_bel) = (0..self.device.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| self.device.bel_kind(b) == Some("GSR"))
        {
            let vcc = consts.get_or_create(&mut packed_nl, true)?;
            let gsr_name = if packed_nl.cells.iter().any(|c| c.hier_name == "GSR") {
                "$PACKER_GSR"
            } else {
                "GSR"
            };
            let gsr_cell = packed_nl.add_cell(gsr_name, "GSR");
            packed_nl
                .connect(gsr_cell, "GSRI", PortDir::Input, vcc)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            fixed_bels.insert(gsr_cell, gsr_bel);
        }

        // GW5A requires a placed & routed PINCFG cell: all UNK*_VCC pins must be
        // tied to VCC, and I2C/SSPI are tied to VCC + marked in params when released as GPIO.
        if !has_pincfg
            && let Some(pincfg_bel) = (0..self.device.num_bels())
                .map(|i| BelId(i as u32))
                .find(|&b| self.device.bel_kind(b) == Some("PINCFG"))
        {
            let vcc = consts.get_or_create(&mut packed_nl, true)?;
            let pincfg_cell = packed_nl.add_cell("PINCFG", "PINCFG");
            for unk in ["UNK0_VCC", "UNK1_VCC", "UNK2_VCC", "UNK3_VCC", "UNK4_VCC"] {
                if self.device.bel_pin_wire(pincfg_bel, unk).is_some() {
                    packed_nl
                        .connect(pincfg_cell, unk, PortDir::Input, vcc)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
            }
            if self.cst.i2c_as_gpio && self.device.bel_pin_wire(pincfg_bel, "I2C").is_some() {
                packed_nl
                    .connect(pincfg_cell, "I2C", PortDir::Input, vcc)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                packed_nl.cells[pincfg_cell.0 as usize]
                    .params
                    .insert("I2C".into(), "00000000000000000000000000000001".into());
            }
            if self.cst.sspi_as_gpio && self.device.bel_pin_wire(pincfg_bel, "SSPI").is_some() {
                packed_nl
                    .connect(pincfg_cell, "SSPI", PortDir::Input, vcc)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                packed_nl.cells[pincfg_cell.0 as usize]
                    .params
                    .insert("SSPI".into(), "00000000000000000000000000000001".into());
            }
            fixed_bels.insert(pincfg_cell, pincfg_bel);
        }

        for (kind, net) in [("VCC", consts.vcc), ("GND", consts.gnd)] {
            let drv = net.and_then(|n| packed_nl.nets[n.0 as usize].driver.as_ref());
            if let Some(drv) = drv
                && let std::collections::btree_map::Entry::Vacant(e) = fixed_bels.entry(drv.cell)
            {
                e.insert(self.const_bel(kind)?);
            }
        }

        // Pair DFFs fed by a chained `ALU.SUM` into that ALU's slice (`SUM=F{i} -> XD{i}`),
        // as long as both DFFs of the CLS share kind/CLK/CE/LSR.
        let mut alu_paired: HashSet<CellId> = HashSet::new();
        let mut cls_sigs: HashMap<(usize, usize, usize), DffSig> = HashMap::new();
        let mut remaining_dffs = Vec::with_capacity(dff_cells.len());
        for dff_id in dff_cells {
            let alu = port_net(&packed_nl, dff_id, "D")
                .and_then(|d| net_driven_by(&packed_nl, d, "ALU", "SUM"))
                .filter(|a| !alu_paired.contains(a));
            let Some((alu, p)) = alu.and_then(|a| alu_pos.get(&a).map(|p| (a, *p))) else {
                remaining_dffs.push(dff_id);
                continue;
            };
            let slice = p.k % ALUS_PER_TILE;
            let dx = p.k / ALUS_PER_TILE;
            let sig = dff_sig(&packed_nl, &packed_nl.cells[dff_id.0 as usize]);
            let key = (p.cluster, dx, slice / 2);
            if cls_sigs.get(&key).is_some_and(|prev| prev != &sig) {
                remaining_dffs.push(dff_id);
                continue;
            }
            cls_sigs.insert(key, sig);
            alu_paired.insert(alu);
            clusters[p.cluster].members.push((
                dff_id,
                dx as i16,
                0,
                (2 * slice + 1) as i16 - ALU0_Z as i16,
            ));
        }

        // Pair every remaining DFF with its driving LUT at (dx=0, dy=0, dz=+1) so `F{i} -> XD{i}`
        // connects directly in silicon. Insert a pass-through LUT1 (`INIT="10"`) when
        // `DFF.D` is not driven by an unpaired LUT1..4.
        // A DFF fed by a wide-LUT leaf joins that leaf's cluster (`dz + 1`) when its
        // slice has a DFF and the CLS shares kind/CLK/CE/LSR; otherwise it falls back
        // to a pass-through LUT1 (as does a DFF fed by a mux `O`, which has no `XD` path).
        let mut paired_luts: HashSet<CellId> = HashSet::new();
        let mut wide_cls_sigs: HashMap<(usize, i16, i16), DffSig> = HashMap::new();
        for dff_id in remaining_dffs {
            let wide = port_net(&packed_nl, dff_id, "D")
                .and_then(|d| packed_nl.nets[d.0 as usize].driver.as_ref())
                .filter(|drv| packed_nl.interner.resolve(drv.port) == "F")
                .and_then(|drv| wide_pos.get(&drv.cell).map(|p| (drv.cell, *p)))
                .filter(|(lut, p)| !paired_luts.contains(lut) && p.canon_z / 2 < 6);
            if let Some((lut, p)) = wide {
                let sig = dff_sig(&packed_nl, &packed_nl.cells[dff_id.0 as usize]);
                let key = (p.cluster, p.dx, p.canon_z / 4);
                if wide_cls_sigs.get(&key).is_none_or(|prev| prev == &sig) {
                    wide_cls_sigs.insert(key, sig);
                    paired_luts.insert(lut);
                    clusters[p.cluster]
                        .members
                        .push((dff_id, p.dx, 0, p.dz + 1));
                    continue;
                }
            }
            let (dff_name, d_net) = {
                let dff = &packed_nl.cells[dff_id.0 as usize];
                let d_net = port_net(&packed_nl, dff_id, "D").ok_or_else(|| {
                    PackError::Failed(format!("DFF `{}` missing net on port `D`", dff.hier_name))
                })?;
                (dff.hier_name.clone(), d_net)
            };

            let direct_lut = packed_nl.nets[d_net.0 as usize]
                .driver
                .as_ref()
                .and_then(|drv| {
                    let drv_cell = &packed_nl.cells[drv.cell.0 as usize];
                    let dk = packed_nl.interner.resolve(drv_cell.kind);
                    let dp = packed_nl.interner.resolve(drv.port);
                    if is_gowin_lut(dk)
                        && dp == "F"
                        && !paired_luts.contains(&drv.cell)
                        && !wide_pos.contains_key(&drv.cell)
                    {
                        Some(drv.cell)
                    } else {
                        None
                    }
                });

            let root_lut = if let Some(lut_id) = direct_lut {
                paired_luts.insert(lut_id);
                lut_id
            } else if self.cst.ff_d_from_sel {
                // Leave DFF unpaired so the router uses the tile-local `SEL{i} -> XD{i}` bypass.
                continue;
            } else {
                // Insert pass-through LUT4 on the fastest input pin (`F = I3`, INIT = 0xFF00)
                // instead of `I0` (`a_f` is ~400 ps slower than `d_f`).
                let pass_lut = packed_nl.add_cell(format!("{dff_name}$pass_lut"), "LUT4");
                packed_nl.cells[pass_lut.0 as usize]
                    .params
                    .insert("INIT".into(), "1111111100000000".into());
                let pass_net = packed_nl.add_net(format!("{dff_name}$pass_d"));
                rewire_port(&mut packed_nl, dff_id, "D", PortDir::Input, pass_net)?;
                packed_nl
                    .connect(pass_lut, "I3", PortDir::Input, d_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
                packed_nl
                    .connect(pass_lut, "F", PortDir::Output, pass_net)
                    .map_err(|e| PackError::Failed(e.to_string()))?;

                paired_luts.insert(pass_lut);
                pass_lut
            };

            clusters.push(RelativeCluster {
                root: root_lut,
                members: vec![(dff_id, 0, 0, 1)],
                require_root_z: None,
            });
        }

        for cst_port in self.cst.port_to_pin.keys() {
            if !matched_cst.contains(cst_port) {
                return Err(PackError::Failed(format!(
                    "CST IO_LOC references unknown port `{cst_port}`"
                )));
            }
        }
        for cst_port in self.cst.port_attrs.keys() {
            if !matched_cst.contains(cst_port) {
                return Err(PackError::Failed(format!(
                    "CST IO_PORT references unknown port `{cst_port}`"
                )));
            }
        }

        // Auto-BUFG promotion stays opt-in (`--auto-bufg` / `promote_global_clocks`)
        // because Gowin clock-capable IOBs already drive global clock spines directly
        // and forcing a quadrant BUFG can detour clock routing.
        let mut pd = PackedDesign::from_netlist(packed_nl);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
        Ok(pd)
    }
}

/// Opt-in automatic insertion of `BUFG` cells on high-fanout clock nets
/// (`>= 4` clock-pin users) when spare `BUFG` BELs exist on the device, skipping
/// nets already driven by or feeding a `BUFG` (matching `nextpnr-himbaechel`).
pub fn promote_global_clocks(device: &dyn GowinDb, nl: &mut Netlist) -> Result<usize, PackError> {
    const MIN_CLOCK_FANOUT: usize = 4;
    let total_bufg_bels = (0..device.num_bels())
        .filter(|&i| device.bel_kind(BelId(i as u32)) == Some("BUFG"))
        .count();
    let existing_bufgs = nl
        .cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == "BUFG")
        .count();
    let mut spare_bufgs = total_bufg_bels.saturating_sub(existing_bufgs);
    if spare_bufgs == 0 {
        return Ok(0);
    }

    let arch = GowinArch::default();
    let mut candidates: Vec<(usize, NetId)> = Vec::new();
    for net in &nl.nets {
        let Some(drv) = &net.driver else {
            continue;
        };
        let drv_kind = nl.interner.resolve(nl.cells[drv.cell.0 as usize].kind);
        if matches!(drv_kind, "BUFG" | "GSR" | "VCC" | "GND") {
            continue;
        }
        // Never double-buffer a net that already feeds an explicit `BUFG`.
        if net
            .users
            .iter()
            .any(|u| nl.interner.resolve(nl.cells[u.cell.0 as usize].kind) == "BUFG")
        {
            continue;
        }
        let clk_users = net
            .users
            .iter()
            .filter(|u| {
                let uk = nl.interner.resolve(nl.cells[u.cell.0 as usize].kind);
                let up = nl.interner.resolve(u.port);
                arch.is_clock_port(uk, up)
            })
            .count();
        if clk_users >= MIN_CLOCK_FANOUT {
            candidates.push((clk_users, net.id));
        }
    }
    candidates.sort_by_key(|&(cnt, nid)| (std::cmp::Reverse(cnt), nid));

    let mut promoted = 0usize;
    for (idx, (_, clk_net)) in candidates.into_iter().enumerate() {
        if spare_bufgs == 0 {
            break;
        }
        let orig_name = nl.nets[clk_net.0 as usize].hier_name.clone();
        let bufg_name = format!("$PACKER_BUFG_{idx}_{orig_name}");
        let gclk_name = format!("{bufg_name}_O");
        let bufg_cell = nl.add_cell(bufg_name, "BUFG");
        let gclk_net = nl.add_net(gclk_name);
        nl.nets[gclk_net.0 as usize].is_clock = true;
        nl.connect(bufg_cell, "I", PortDir::Input, clk_net)
            .map_err(|e| PackError::Failed(e.to_string()))?;
        nl.connect(bufg_cell, "O", PortDir::Output, gclk_net)
            .map_err(|e| PackError::Failed(e.to_string()))?;

        // Rewire all clock-pin users of `clk_net` onto `gclk_net`.
        let clk_pins: Vec<(CellId, String)> = nl.nets[clk_net.0 as usize]
            .users
            .iter()
            .filter_map(|u| {
                let uk = nl.interner.resolve(nl.cells[u.cell.0 as usize].kind);
                let up = nl.interner.resolve(u.port);
                arch.is_clock_port(uk, up).then(|| (u.cell, up.to_owned()))
            })
            .collect();
        for (cid, pname) in clk_pins {
            rewire_port(nl, cid, &pname, PortDir::Input, gclk_net)?;
        }
        spare_bufgs -= 1;
        promoted += 1;
    }
    Ok(promoted)
}

/// Emits `gowin_pack`-compatible PNR JSON (`NEXTPNR_BEL` + `ROUTING`).
pub struct GowinEmitter<'a> {
    pub device: &'a dyn GowinDb,
}

impl BitstreamEmitter for GowinEmitter<'_> {
    fn emit_config(
        &self,
        _db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<String, EmitError> {
        let nl = &packed.netlist;

        let mut ports_obj = Map::new();
        for tp in &nl.top_ports {
            let dir = match tp.dir {
                PortDir::Input => "input",
                PortDir::Output => "output",
                PortDir::Inout => "inout",
            };
            let bits: Vec<Value> = tp
                .bits
                .iter()
                .map(|s| match s {
                    Signal::Net(n) => json!(n.0 + 2),
                    Signal::Const(c) => json!(format!("{c:?}")),
                })
                .collect();
            ports_obj.insert(tp.name.clone(), json!({ "direction": dir, "bits": bits }));
        }

        // Defense-in-depth: verify CLS, slice, and DSP legality before emitting JSON.
        let view: &dyn DeviceView = self.device;
        check_gowin_placement_legality(view, nl, &pr.cell_to_bel).map_err(EmitError::Failed)?;

        let mut cells_obj = Map::new();
        for cell in &nl.cells {
            // Constant drivers are implicit in gowin_pack (`$PACKER_VCC`/`$PACKER_GND`
            // nets carry their own ROUTING from the chip-wide VCC/VSS wires).
            if matches!(nl.interner.resolve(cell.kind), "VCC" | "GND") {
                continue;
            }
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let coord = self
                .device
                .bel_coord(bel_id)
                .ok_or_else(|| EmitError::Failed(format!("unknown BEL {bel_id:?}")))?;
            let kind = nl.interner.resolve(cell.kind);
            let bel_str = format!("X{}Y{}/{}", coord.x, coord.y, self.device.bel_name(bel_id));

            let mut attrs = Map::new();
            for (k, v) in &cell.attrs {
                attrs.insert(k.clone(), json!(v));
            }
            attrs.insert("NEXTPNR_BEL".into(), json!(bel_str));
            attrs.insert(
                "BEL_STRENGTH".into(),
                json!("00000000000000000000000000000001"),
            );
            let mut params = Map::new();
            for (k, v) in &cell.params {
                params.insert(k.clone(), json!(v));
            }
            if matches!(kind, "IBUF" | "OBUF" | "IOBUF" | "TBUF") {
                for port in ["I", "O", "OEN"] {
                    if let Some(sig) = port_sig(nl, cell.id, port) {
                        let net_kind = match sig {
                            Signal::Net(n) if nl.nets[n.0 as usize].hier_name == "$PACKER_VCC" => {
                                "VCC"
                            }
                            Signal::Net(n) if nl.nets[n.0 as usize].hier_name == "$PACKER_GND" => {
                                "GND"
                            }
                            _ => "NET",
                        };
                        params.insert(format!("NET_{port}"), json!(net_kind));
                    }
                }
            }

            let mut pdirs = Map::new();
            let mut conns = Map::new();
            for p in &cell.ports {
                let pname = nl.interner.resolve(p.port);
                let dir = match p.dir {
                    PortDir::Input => "input",
                    PortDir::Output => "output",
                    PortDir::Inout => "inout",
                };
                let bval = match p.signal {
                    Signal::Net(n) => json!(n.0 + 2),
                    Signal::Const(siloom_ir::ConstBit::Zero) => json!("0"),
                    Signal::Const(siloom_ir::ConstBit::One) => json!("1"),
                    Signal::Const(siloom_ir::ConstBit::X) => json!("x"),
                    Signal::Const(siloom_ir::ConstBit::Z) => json!("z"),
                };
                pdirs.insert(pname.to_owned(), json!(dir));
                conns.insert(pname.to_owned(), json!([bval]));
            }

            cells_obj.insert(
                cell.hier_name.clone(),
                json!({
                    "type": kind,
                    "parameters": params,
                    "attributes": attrs,
                    "port_directions": pdirs,
                    "connections": conns,
                }),
            );
        }

        let mut netnames_obj = Map::new();
        for net in &nl.nets {
            let mut attrs = Map::new();
            if let Some(pips) = pr.net_pips.get(&net.id) {
                let mut parts: Vec<String> = Vec::new();
                if let Some(drv) = &net.driver
                    && let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell)
                {
                    let drv_port = nl.interner.resolve(drv.port);
                    if let Some(drv_wire) = self.device.bel_pin_wire(drv_bel, drv_port) {
                        parts.push(format!("{};;1", self.device.wire_name(drv_wire)));
                    }
                }
                for &pip_id in pips {
                    let dst = self
                        .device
                        .pip_dst(pip_id)
                        .ok_or_else(|| EmitError::Failed(format!("unknown PIP {pip_id:?}")))?;
                    let dst_name = self.device.wire_name(dst);
                    let pip_name = self.device.pip_name(pip_id);
                    parts.push(format!("{dst_name};{pip_name};1"));
                }
                attrs.insert("ROUTING".into(), json!(parts.join(";")));
            } else {
                attrs.insert("ROUTING".into(), json!(""));
            }
            netnames_obj.insert(
                net.hier_name.clone(),
                json!({
                    "bits": [net.id.0 + 2],
                    "attributes": attrs,
                }),
            );
        }

        // gowin_pack requires $PACKER_GND and $PACKER_VCC netnames to exist.
        netnames_obj
            .entry("$PACKER_GND")
            .or_insert_with(|| json!({ "bits": [0], "attributes": { "ROUTING": "" } }));
        netnames_obj
            .entry("$PACKER_VCC")
            .or_insert_with(|| json!({ "bits": [1], "attributes": { "ROUTING": "" } }));

        let doc = json!({
            "creator": "siloom",
            "modules": {
                nl.top_module.clone(): {
                    "attributes": { "top": "00000000000000000000000000000001" },
                    "settings": {
                        "packer.arch": "himbaechel/gowin",
                        "packer.chipdb": self.device.family_code(),
                        "packer.partno": self.device.meta().part,
                    },
                    "ports": ports_obj,
                    "cells": cells_obj,
                    "netnames": netnames_obj,
                }
            }
        });

        serde_json::to_string_pretty(&doc).map_err(|e| EmitError::Failed(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cst_parser_accepts_io_loc_and_rejects_duplicates() {
        let cst = GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"y\" 10; // comment").unwrap();
        assert_eq!(cst.port_to_pin["a"], "3");
        assert_eq!(cst.port_to_pin["y"], "10");
        assert!(GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"b\" 3;").is_err());
    }

    #[test]
    fn gwdb_parser_rejects_bad_counts_oob_wires_overflow_and_dup_pins() {
        let bad_count = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 1 0 0\n";
        assert!(GowinDevice::from_gwdb(bad_count).is_err());
        let oob_pip = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 1 0 1\nW 0 0 X0Y0/A\nP 0 99 0 0 B A\n";
        assert!(GowinDevice::from_gwdb(oob_pip).is_err());
        let huge_header = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 9223372036854775807 0 0\n";
        assert!(GowinDevice::from_gwdb(huge_header).is_err());
        let dup_pin = "DEVICE GW1N-9C P QFN88P C6/I5 2 2 2 1 0\nW 0 0 X0Y0/A\nW 0 0 X0Y0/B\nB 0 0 0 IOB IOBA I=0 I=1\n";
        assert!(GowinDevice::from_gwdb(dup_pin).is_err());
    }

    #[test]
    fn packer_rejects_mismatched_top_port_direction() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 2 1 0\nW 0 0 X0Y0/I\nW 0 0 X0Y0/O\nB 0 0 0 IOB IOBA I=0 O=1\nPIN 3 0 0 IOBA\n",
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"a\" 3;").unwrap();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = Netlist::new("bad_dir");
        let n_pad = nl.add_net("a");
        let n_fab = nl.add_net("a_fab");
        // Declare `a` as Output while attaching an IBUF!
        nl.top_ports.push(siloom_ir::TopPort {
            name: "a".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_pad)],
        });
        let ibuf = nl.add_cell("u_ibuf", "IBUF");
        nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
        nl.connect(ibuf, "O", PortDir::Output, n_fab).unwrap();
        let err = packer.pack(&nl, &db).unwrap_err();
        assert!(err.to_string().contains("expected Input"));
    }

    #[test]
    fn packer_pairs_lut_dff_and_inserts_passthrough_for_unpaired_dff() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 3 1\n\
             W 0 0 X0Y0/I\nW 0 0 X0Y0/O\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             B 0 0 0 IOB IOBA I=0 O=1\n\
             B 1 1 0 LUT4 LUT0 F=2\n\
             B 1 1 1 DFF DFF0 D=3 Q=4 CLK=5\n\
             PIN 52 0 0 IOBA\n\
             P 2 3 1 1 XD0 F0\n",
        )
        .unwrap();
        let cst = GowinCst::parse("IO_LOC \"clk\" 52;").unwrap();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = Netlist::new("dff_pack_test");
        let n_clk_pad = nl.add_net("clk");
        let n_clk = nl.add_net("clk_i");
        let n_f = nl.add_net("f");
        let n_q0 = nl.add_net("q0");
        let n_q1 = nl.add_net("q1");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_clk_pad)],
        });
        let ibuf = nl.add_cell("u_clk", "IBUF");
        nl.connect(ibuf, "I", PortDir::Input, n_clk_pad).unwrap();
        nl.connect(ibuf, "O", PortDir::Output, n_clk).unwrap();

        let lut = nl.add_cell("u_lut", "LUT1");
        nl.connect(lut, "I0", PortDir::Input, n_q0).unwrap();
        nl.connect(lut, "F", PortDir::Output, n_f).unwrap();

        // dff0 pairs directly with u_lut; dff1 also reads n_f so it must get a pass-through LUT1.
        let dff0 = nl.add_cell("u_dff0", "DFF");
        nl.connect(dff0, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(dff0, "D", PortDir::Input, n_f).unwrap();
        nl.connect(dff0, "Q", PortDir::Output, n_q0).unwrap();

        let dff1 = nl.add_cell("u_dff1", "DFF");
        nl.connect(dff1, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(dff1, "D", PortDir::Input, n_f).unwrap();
        nl.connect(dff1, "Q", PortDir::Output, n_q1).unwrap();

        let packed = packer.pack(&nl, &db).unwrap();
        assert_eq!(packed.clusters.len(), 2);
        assert_eq!(packed.clusters[0].root, lut);
        assert_eq!(packed.clusters[0].members, vec![(dff0, 0, 0, 1)]);
        // Second cluster has a newly synthesized LUT4 root on fastest pin I3 with INIT=0xFF00.
        let pass_root = packed.clusters[1].root;
        assert_ne!(pass_root, lut);
        assert_eq!(
            packed
                .netlist
                .interner
                .resolve(packed.netlist.cells[pass_root.0 as usize].kind),
            "LUT4"
        );
        assert_eq!(
            packed.netlist.cells[pass_root.0 as usize]
                .params
                .get("INIT")
                .map(String::as_str),
            Some("1111111100000000")
        );
        assert_eq!(packed.clusters[1].members, vec![(dff1, 0, 0, 1)]);
    }

    #[test]
    fn emitter_rejects_incompatible_dffs_in_same_cls() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 2 0\n\
             W 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             W 1 1 X1Y1/XD1\nW 1 1 X1Y1/Q1\nW 1 1 X1Y1/LSR0\n\
             B 1 1 1 DFF DFF0 D=0 Q=1 CLK=2\n\
             B 1 1 3 DFF DFF1 D=3 Q=4 CLK=2 RESET=5\n",
        )
        .unwrap();
        let mut nl = Netlist::new("bad_cls");
        let clk = nl.add_net("clk");
        let d0 = nl.add_net("d0");
        let q0 = nl.add_net("q0");
        let d1 = nl.add_net("d1");
        let q1 = nl.add_net("q1");
        let rst = nl.add_net("rst");
        let c0 = nl.add_cell("u0", "DFF");
        nl.connect(c0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(c0, "D", PortDir::Input, d0).unwrap();
        nl.connect(c0, "Q", PortDir::Output, q0).unwrap();
        let c1 = nl.add_cell("u1", "DFFR");
        nl.connect(c1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(c1, "RESET", PortDir::Input, rst).unwrap();
        nl.connect(c1, "D", PortDir::Input, d1).unwrap();
        nl.connect(c1, "Q", PortDir::Output, q1).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(c0, BelId(0));
        pr.cell_to_bel.insert(c1, BelId(1));

        let emitter = GowinEmitter { device: &db };
        let err = emitter.emit_config(&db, &packed, &pr).unwrap_err();
        assert!(err.to_string().contains("incompatible DFFs"));

        // GowinArch::check_placement_legality must also reject this placement during PnR.
        let arch = GowinArch::default();
        let arch_err = arch
            .check_placement_legality(&db, &packed, &pr.cell_to_bel)
            .unwrap_err();
        assert!(arch_err.contains("incompatible DFFs"));
    }

    /// Synthetic `.gwdb` with `ntiles` CLU tiles at `y = 0`, `x = 1..=ntiles`
    /// (LUT0..5 / DFF0..5 / ALU0..5, merged carry nodes), two IOBs at `x = 0`
    /// (pins `1`/`2`), global `VCC`/`GND` drivers, and `F{i} -> XD{i}` PIPs.
    fn logic_gwdb(ntiles: u16) -> String {
        let mut wires: Vec<String> = Vec::new();
        let mut bels: Vec<String> = Vec::new();
        let mut pips: Vec<String> = Vec::new();
        let w = |x: u16, name: &str, wires: &mut Vec<String>| -> usize {
            wires.push(format!("W {x} 0 X{x}Y0/{name}"));
            wires.len() - 1
        };
        let vcc = w(0, "VCC", &mut wires);
        let gnd = w(0, "VSS", &mut wires);
        for (z, n) in [(0, "IOBA"), (1, "IOBB")] {
            let i = w(0, &format!("I{n}"), &mut wires);
            let o = w(0, &format!("O{n}"), &mut wires);
            bels.push(format!("B 0 0 {z} IOB {n} I={i} O={o}"));
        }
        let mut prev_cout5: Option<usize> = None;
        for x in 1..=ntiles {
            let clk = w(x, "CLK0", &mut wires);
            let mut cin = prev_cout5.unwrap_or_else(|| w(x, "CIN0", &mut wires));
            for i in 0..6 {
                let f = w(x, &format!("F{i}"), &mut wires);
                let xd = w(x, &format!("XD{i}"), &mut wires);
                let q = w(x, &format!("Q{i}"), &mut wires);
                let abcd: Vec<usize> = ["A", "B", "C", "D"]
                    .iter()
                    .map(|p| w(x, &format!("{p}{i}"), &mut wires))
                    .collect();
                let cout = w(x, &format!("COUT{i}"), &mut wires);
                bels.push(format!(
                    "B {x} 0 {} LUT4 LUT{i} F={f} I0={} I1={} I2={} I3={}",
                    2 * i,
                    abcd[0],
                    abcd[1],
                    abcd[2],
                    abcd[3]
                ));
                bels.push(format!(
                    "B {x} 0 {} DFF DFF{i} CLK={clk} D={xd} Q={q}",
                    2 * i + 1
                ));
                bels.push(format!(
                    "B {x} 0 {} ALU ALU{i} CIN={cin} COUT={cout} I0={} I1={} I2={} I3={} SUM={f}",
                    30 + i,
                    abcd[0],
                    abcd[1],
                    abcd[2],
                    abcd[3]
                ));
                pips.push(format!("P {f} {xd} {x} 0 XD{i} F{i}"));
                cin = cout;
            }
            prev_cout5 = Some(cin);
        }
        bels.push(format!("B 0 0 900 VCC VCC V={vcc}"));
        bels.push(format!("B 0 0 901 GND GND G={gnd}"));
        let mut s = format!(
            "DEVICE GW1N-9C P QFN88P C6/I5 {} 1 {} {} {}\n",
            ntiles + 1,
            wires.len(),
            bels.len(),
            pips.len()
        );
        for l in wires.iter().chain(&bels) {
            s.push_str(l);
            s.push('\n');
        }
        s.push_str("PIN 1 0 0 IOBA\nPIN 2 0 0 IOBB\n");
        for l in &pips {
            s.push_str(l);
            s.push('\n');
        }
        s
    }

    fn cell_named(nl: &Netlist, name: &str) -> CellId {
        nl.cells
            .iter()
            .find(|c| c.hier_name == name)
            .unwrap_or_else(|| panic!("no cell `{name}`"))
            .id
    }

    fn net_of(nl: &Netlist, cell: CellId, port: &str) -> Option<NetId> {
        port_net(nl, cell, port)
    }

    /// Yosys-style 3-bit `cnt + 1` ALU chain: CIN=GND, I0=GND, I1=q[i], I3=VCC,
    /// with DFFs on every SUM (one with a different CE to test CLS fallback).
    fn alu_counter_netlist(nbits: usize, odd_ce_bit: Option<usize>) -> Netlist {
        let mut nl = Netlist::new("alu_counter");
        let gnd = nl.add_net("gnd_net");
        let vcc = nl.add_net("vcc_net");
        let g = nl.add_cell("u_gnd", "GND");
        nl.connect(g, "G", PortDir::Output, gnd).unwrap();
        let v = nl.add_cell("u_vcc", "VCC");
        nl.connect(v, "V", PortDir::Output, vcc).unwrap();
        let clk = nl.add_net("clk");
        let ce = nl.add_net("ce");
        let mut cin = gnd;
        for i in 0..nbits {
            let q = nl.add_net(format!("q{i}"));
            let sum = nl.add_net(format!("sum{i}"));
            let cout = nl.add_net(format!("cout{i}"));
            let a = nl.add_cell(format!("u_alu{i}"), "ALU");
            nl.cells[a.0 as usize]
                .params
                .insert("ALU_MODE".into(), "00000000000000000000000000000010".into());
            nl.connect(a, "CIN", PortDir::Input, cin).unwrap();
            nl.connect(a, "I0", PortDir::Input, gnd).unwrap();
            nl.connect(a, "I1", PortDir::Input, q).unwrap();
            nl.connect(a, "I3", PortDir::Input, vcc).unwrap();
            nl.connect(a, "SUM", PortDir::Output, sum).unwrap();
            nl.connect(a, "COUT", PortDir::Output, cout).unwrap();
            let kind = if odd_ce_bit == Some(i) { "DFFE" } else { "DFF" };
            let d = nl.add_cell(format!("u_dff{i}"), kind);
            nl.connect(d, "CLK", PortDir::Input, clk).unwrap();
            if odd_ce_bit == Some(i) {
                nl.connect(d, "CE", PortDir::Input, ce).unwrap();
            }
            nl.connect(d, "D", PortDir::Input, sum).unwrap();
            nl.connect(d, "Q", PortDir::Output, q).unwrap();
            cin = cout;
        }
        nl
    }

    #[test]
    fn alu_chain_packs_into_relative_cluster_with_alu_dff_pairing() {
        let db = GowinDevice::from_gwdb(&logic_gwdb(2)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let packed = packer.pack(&alu_counter_netlist(2, None), &db).unwrap();
        let nl = &packed.netlist;

        // One chain cluster: HEAD(k=0) + 2 ALUs + DUMMY (pairing) + 2 DFFs.
        assert_eq!(packed.clusters.len(), 1);
        let cl = &packed.clusters[0];
        let head = cell_named(nl, "u_alu0_HEAD_ALULC");
        let dummy = cell_named(nl, "u_alu1_DUMMY_ALULC");
        let (a0, a1) = (cell_named(nl, "u_alu0"), cell_named(nl, "u_alu1"));
        let (d0, d1) = (cell_named(nl, "u_dff0"), cell_named(nl, "u_dff1"));
        assert_eq!(cl.root, head);
        assert_eq!(cl.require_root_z, Some(ALU0_Z));
        assert_eq!(
            cl.members,
            vec![
                (a0, 0, 0, 1),
                (a1, 0, 0, 2),
                (dummy, 0, 0, 3),
                (d0, 0, 0, 3 - 30),
                (d1, 0, 0, 5 - 30),
            ]
        );

        // CIN == GND -> C2L carry-in block feeding u_alu0.CIN; I2 tied to $PACKER_VCC.
        let vcc = nl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        assert_eq!(nl.cells[head.0 as usize].params["ALU_MODE"], "C2L");
        assert_eq!(net_of(nl, head, "COUT"), net_of(nl, a0, "CIN"));
        assert_eq!(net_of(nl, head, "I2"), Some(vcc));
        // ADDSUB with I0 = GND, I3 = VCC folds into RAW_ALU_LUT 0xc0c0 (as nextpnr).
        for a in [a0, a1] {
            let c = &nl.cells[a.0 as usize];
            assert_eq!(c.params["RAW_ALU_LUT"], format!("{:032b}", 0xc0c0_u32));
            assert_eq!(net_of(nl, a, "I0"), None);
            assert_eq!(net_of(nl, a, "I3"), None);
            assert_eq!(net_of(nl, a, "I2"), Some(vcc));
        }
        // Constant drivers are locked to the device VCC/GND BELs.
        let v = cell_named(nl, "u_vcc");
        assert_eq!(db.bel_kind(packed.fixed_bels[&v]), Some("VCC"));
        assert_eq!(packed.netlist.nets[vcc.0 as usize].hier_name, "$PACKER_VCC");
    }

    #[test]
    fn alu_dff_with_incompatible_cls_falls_back_to_passthrough_lut() {
        let db = GowinDevice::from_gwdb(&logic_gwdb(2)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        // bit 2 (slice 3) is a DFFE sharing CLS1 with bit 1's DFF (slice 2) -> not ALU-paired.
        let packed = packer.pack(&alu_counter_netlist(3, Some(2)), &db).unwrap();
        let nl = &packed.netlist;
        let d2 = cell_named(nl, "u_dff2");
        assert_eq!(packed.clusters.len(), 2);
        assert!(packed.clusters[0].members.iter().all(|m| m.0 != d2));
        assert_eq!(packed.clusters[0].members.len(), 3 + 2);
        let pass = cell_named(nl, "u_dff2$pass_lut");
        assert_eq!(packed.clusters[1].root, pass);
        assert_eq!(packed.clusters[1].members, vec![(d2, 0, 0, 1)]);
    }

    #[test]
    fn alu_chain_spans_tiles_and_places_through_cin0_cout5_node() {
        let db = GowinDevice::from_gwdb(&logic_gwdb(2)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let packed = packer.pack(&alu_counter_netlist(7, None), &db).unwrap();
        let cl = &packed.clusters[0];
        // HEAD + 7 ALUs = 8 (even, no dummy); k=6,7 land in the next tile.
        let a5 = cell_named(&packed.netlist, "u_alu5");
        let a6 = cell_named(&packed.netlist, "u_alu6");
        assert!(cl.members.contains(&(a5, 1, 0, 0)));
        assert!(cl.members.contains(&(a6, 1, 0, 1)));
        let d5 = cell_named(&packed.netlist, "u_dff5");
        assert!(cl.members.contains(&(d5, 1, 0, 1 - 30)));

        // Hand-place the cluster at X1/ALU0 and check slice + carry legality.
        let mut map = BTreeMap::new();
        let bel_at = |x: u16, name: &str| db.bel_by_loc_name[&(x, 0, name.to_owned())];
        map.insert(cl.root, bel_at(1, "ALU0"));
        for &(c, dx, _, dz) in &cl.members {
            let z = (ALU0_Z as i16 + dz) as u16;
            let name = if z >= ALU0_Z {
                format!("ALU{}", z - ALU0_Z)
            } else {
                format!("DFF{}", z / 2)
            };
            map.insert(c, bel_at(1 + dx as u16, &name));
        }
        let arch = GowinArch::default();
        arch.check_placement_legality(&db, &packed, &map).unwrap();

        // Breaking carry continuity (u_alu6 + its DFF moved off the COUT0 -> CIN1 node) is illegal.
        let d6 = cell_named(&packed.netlist, "u_dff6");
        let mut bad = map.clone();
        bad.insert(a6, bel_at(2, "ALU2"));
        bad.insert(d6, bel_at(2, "DFF2"));
        let err = check_gowin_slice_legality(&db, &packed.netlist, &bad).unwrap_err();
        assert!(err.contains("dedicated carry"), "{err}");
    }

    #[test]
    fn alu_constant_and_fabric_carry_handling() {
        let db = GowinDevice::from_gwdb(&logic_gwdb(1)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        // Literal `1` on I3, CIN from logic net, COUT consumed by a LUT (fabric).
        let mut nl = Netlist::new("alu_consts");
        let (a, b, ci, s, co, y) = (
            nl.add_net("a"),
            nl.add_net("b"),
            nl.add_net("ci"),
            nl.add_net("s"),
            nl.add_net("co"),
            nl.add_net("y"),
        );
        let alu = nl.add_cell("u_alu", "ALU");
        nl.cells[alu.0 as usize]
            .params
            .insert("ALU_MODE".into(), "2".into());
        nl.connect(alu, "CIN", PortDir::Input, ci).unwrap();
        nl.connect(alu, "I0", PortDir::Input, a).unwrap();
        nl.connect(alu, "I1", PortDir::Input, b).unwrap();
        nl.connect_signal(
            alu,
            "I3",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();
        nl.connect(alu, "SUM", PortDir::Output, s).unwrap();
        nl.connect(alu, "COUT", PortDir::Output, co).unwrap();
        let lut = nl.add_cell("u_lut", "LUT1");
        nl.connect(lut, "I0", PortDir::Input, co).unwrap();
        nl.connect(lut, "F", PortDir::Output, y).unwrap();

        let packed = packer.pack(&nl, &db).unwrap();
        let pnl = &packed.netlist;
        let vcc = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        let alu = cell_named(pnl, "u_alu");
        // Literal 1 lowered onto a synthesized $PACKER_VCC (driver locked to the VCC BEL).
        assert_eq!(net_of(pnl, alu, "I3"), Some(vcc));
        let drv = pnl.nets[vcc.0 as usize].driver.as_ref().unwrap().cell;
        assert_eq!(db.bel_kind(packed.fixed_bels[&drv]), Some("VCC"));
        // Non-constant I0/I1 => no LUT folding.
        assert!(!pnl.cells[alu.0 as usize].params.contains_key("RAW_ALU_LUT"));
        // CIN from logic -> carry-in block passes I0 through to COUT.
        let head = cell_named(pnl, "u_alu_HEAD_ALULC");
        let hp = &pnl.cells[head.0 as usize].params;
        assert_eq!(hp["RAW_ALU_LUT"], format!("{:032b}", 0x000a_u32));
        assert_eq!(hp["CIN_NETTYPE"], "LOGIC");
        assert_eq!(net_of(pnl, head, "I0"), Some(ci));
        // COUT into fabric -> carry-out block re-drives the original `co` net from SUM.
        let tail = cell_named(pnl, "u_alu_TAIL_ALULC");
        assert_eq!(net_of(pnl, tail, "SUM"), Some(co));
        assert_eq!(net_of(pnl, tail, "CIN"), net_of(pnl, alu, "COUT"));
        assert_ne!(net_of(pnl, alu, "COUT"), Some(co));
        // HEAD + ALU + TAIL = 3 -> padded with a dummy to keep ALUs paired.
        assert_eq!(packed.clusters[0].members.len(), 3);

        // Literal 0/1 on LUT1..4 inputs lowers cleanly onto $PACKER_GND/$PACKER_VCC
        // (matching AigLutMapper constant-output LUTs), while X/Z and non-ALU/LUT constants fail closed.
        let mut const_lut = nl.clone();
        let bl = const_lut.add_cell("u_lut_c", "LUT1");
        const_lut
            .connect_signal(
                bl,
                "I0",
                PortDir::Input,
                Signal::Const(siloom_ir::ConstBit::Zero),
            )
            .unwrap();
        assert!(packer.pack(&const_lut, &db).is_ok());

        let mut bad_x = nl.clone();
        let bx = bad_x.add_cell("u_alu_x", "ALU");
        bad_x
            .connect_signal(
                bx,
                "CIN",
                PortDir::Input,
                Signal::Const(siloom_ir::ConstBit::X),
            )
            .unwrap();
        assert!(
            packer
                .pack(&bad_x, &db)
                .unwrap_err()
                .to_string()
                .contains("unsupported constant")
        );

        let mut bad_dff = nl.clone();
        let bd = bad_dff.add_cell("u_dff_c", "DFF");
        bad_dff
            .connect_signal(
                bd,
                "D",
                PortDir::Input,
                Signal::Const(siloom_ir::ConstBit::Zero),
            )
            .unwrap();
        let err = packer.pack(&bad_dff, &db).unwrap_err().to_string();
        assert!(
            err.contains("unsupported constant") && err.contains("DFF"),
            "{err}"
        );

        let mut bad_raw = nl.clone();
        let alu_id = cell_named(&bad_raw, "u_alu");
        bad_raw.cells[alu_id.0 as usize]
            .params
            .insert("RAW_ALU_LUT".into(), "zzzz".into());
        let err = packer.pack(&bad_raw, &db).unwrap_err().to_string();
        assert!(err.contains("invalid RAW_ALU_LUT"), "{err}");
    }

    #[test]
    fn duplicate_const_cells_merge_and_alu_cycles_fail_closed() {
        let db = GowinDevice::from_gwdb(&logic_gwdb(1)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = alu_counter_netlist(1, None);
        let vcc2 = nl.add_net("vcc2");
        let v2 = nl.add_cell("u_vcc2", "VCC");
        nl.connect(v2, "V", PortDir::Output, vcc2).unwrap();
        let alu = cell_named(&nl, "u_alu0");
        rewire_port(&mut nl, alu, "I3", PortDir::Input, vcc2).unwrap();
        let packed = packer.pack(&nl, &db).unwrap();
        let kinds: Vec<&str> = packed
            .netlist
            .cells
            .iter()
            .map(|c| packed.netlist.interner.resolve(c.kind))
            .filter(|k| *k == "VCC")
            .collect();
        assert_eq!(kinds.len(), 1, "duplicate VCC drivers must merge");
        for (i, c) in packed.netlist.cells.iter().enumerate() {
            assert_eq!(c.id.0 as usize, i);
        }

        // Pure ALU loop: a.COUT -> b.CIN, b.COUT -> a.CIN.
        let mut cyc = Netlist::new("alu_loop");
        let (n0, n1) = (cyc.add_net("n0"), cyc.add_net("n1"));
        let a = cyc.add_cell("a", "ALU");
        let b = cyc.add_cell("b", "ALU");
        cyc.connect(a, "CIN", PortDir::Input, n1).unwrap();
        cyc.connect(a, "COUT", PortDir::Output, n0).unwrap();
        cyc.connect(b, "CIN", PortDir::Input, n0).unwrap();
        cyc.connect(b, "COUT", PortDir::Output, n1).unwrap();
        let err = packer.pack(&cyc, &db).unwrap_err().to_string();
        assert!(err.contains("cyclic ALU"), "{err}");
    }

    #[test]
    fn slice_legality_rejects_alu_lut_mixing() {
        let db = GowinDevice::from_gwdb(&logic_gwdb(1)).unwrap();
        let bel_at = |name: &str| db.bel_by_loc_name[&(1, 0, name.to_owned())];
        let mut nl = Netlist::new("mix");
        let alu = nl.add_cell("alu", "ALU");
        let lut = nl.add_cell("lut", "LUT4");
        let mut map = BTreeMap::new();
        map.insert(alu, bel_at("ALU0"));
        map.insert(lut, bel_at("LUT0"));
        let e = check_gowin_slice_legality(&db, &nl, &map).unwrap_err();
        assert!(e.contains("share Gowin slice"), "{e}");
        map.insert(lut, bel_at("LUT1"));
        let e = check_gowin_slice_legality(&db, &nl, &map).unwrap_err();
        assert!(e.contains("ALU-mode CLS"), "{e}");
        map.insert(lut, bel_at("LUT2"));
        check_gowin_slice_legality(&db, &nl, &map).unwrap();
        assert!(GowinArch::default().bel_accepts_cell("ALU", "ALU"));
        assert!(!GowinArch::default().bel_accepts_cell("LUT4", "ALU"));
    }

    #[test]
    fn names_archive_round_trips_and_archived_device_emits_identical_json() {
        let txt = logic_gwdb(2);
        let db = GowinDevice::from_gwdb(&txt).unwrap();
        let digest = siloom_archive::fnv1a_bytes(txt.as_bytes());
        let chip = siloom_archive::ChipArchive::from_device_view(&db, digest)
            .to_bytes()
            .unwrap();
        let names = GowinNamesArchive::from_device(&db, digest)
            .unwrap()
            .to_bytes()
            .unwrap();
        let arch_dev = GowinArchivedDevice::new(
            LoadedArchive::from_bytes(&chip).unwrap(),
            LoadedGowinNames::from_bytes(&names).unwrap(),
        )
        .unwrap();
        for w in 0..db.num_wires() {
            let w = WireId(w as u32);
            assert_eq!(GowinDb::wire_name(&db, w), arch_dev.wire_name(w));
        }
        for p in 0..db.num_pips() {
            let p = PipId(p as u32);
            assert_eq!(GowinDb::pip_name(&db, p), arch_dev.pip_name(p));
        }
        for b in 0..db.num_bels() {
            let b = BelId(b as u32);
            assert_eq!(GowinDb::bel_name(&db, b), arch_dev.bel_name(b));
        }
        assert_eq!(
            arch_dev.pin_bel("2").unwrap(),
            GowinDb::pin_bel(&db, "2").unwrap()
        );
        assert!(arch_dev.pin_bel("99").is_err());

        // Mismatched digest between chip and names archives is rejected.
        let other_bytes = GowinNamesArchive::from_device(&db, digest ^ 1)
            .unwrap()
            .to_bytes()
            .unwrap();
        let other = LoadedGowinNames::from_bytes(&other_bytes).unwrap();
        assert!(
            GowinArchivedDevice::new(LoadedArchive::from_bytes(&chip).unwrap(), other).is_err()
        );
        // Truncated names archive fails bytecheck.
        assert!(LoadedGowinNames::from_bytes(&names[..names.len() / 2]).is_err());

        // Pack + hand-place + emit through both devices: byte-identical JSON.
        let cst = GowinCst::default();
        let emit = |dev: &dyn GowinDb| -> String {
            let packer = GowinPacker {
                device: dev,
                cst: &cst,
            };
            let packed = packer.pack(&alu_counter_netlist(2, None), dev).unwrap();
            let cl = &packed.clusters[0];
            let mut pr = PlacedRouted::default();
            let find = |name: &str| {
                (0..dev.num_bels())
                    .map(|i| BelId(i as u32))
                    .find(|&b| dev.bel_coord(b).unwrap().x == 1 && dev.bel_name(b) == name)
                    .unwrap()
            };
            pr.cell_to_bel.insert(cl.root, find("ALU0"));
            for &(c, _, _, dz) in &cl.members {
                let z = (ALU0_Z as i16 + dz) as u16;
                let name = if z >= ALU0_Z {
                    format!("ALU{}", z - ALU0_Z)
                } else {
                    format!("DFF{}", z / 2)
                };
                pr.cell_to_bel.insert(c, find(&name));
            }
            for (&c, &b) in &packed.fixed_bels {
                pr.cell_to_bel.insert(c, b);
            }
            // Route each DFF.D through its F -> XD PIP.
            for &(c, _, _, _) in &cl.members {
                let Some(d) = port_net(&packed.netlist, c, "D") else {
                    continue;
                };
                let xd = dev.bel_pin_wire(pr.cell_to_bel[&c], "D").unwrap();
                let pip = (0..dev.num_pips())
                    .map(|p| PipId(p as u32))
                    .find(|&p| dev.pip_dst(p) == Some(xd))
                    .unwrap();
                pr.net_pips.insert(d, vec![pip]);
            }
            GowinEmitter { device: dev }
                .emit_config(dev, &packed, &pr)
                .unwrap()
        };
        let a = emit(&db);
        let b = emit(&arch_dev);
        assert_eq!(a, b);
        assert!(a.contains("\"X1Y0/ALU0\"") && a.contains("X1Y0/XD1/F1"));
        assert!(
            !a.contains("\"type\": \"VCC\""),
            "VCC/GND cells are implicit"
        );
    }

    /// Synthetic `.gwdb` with `ntiles` 8-LUT logic tiles at `y = 0`, `x = 1..=ntiles`
    /// (LUT0..7, DFF0..5, `F{i} -> XD{i}` PIPs) plus the wide-LUT muxes of
    /// [`apycula::WIDE_LUT_BELS`], with `X{x}/OF30` merged into `X{x+1}/OF3`.
    fn wide_gwdb(ntiles: u16) -> String {
        let mut wires: Vec<String> = Vec::new();
        let mut bels: Vec<String> = Vec::new();
        let mut pips: Vec<String> = Vec::new();
        let w = |x: u16, name: &str, wires: &mut Vec<String>| -> usize {
            wires.push(format!("W {x} 0 X{x}Y0/{name}"));
            wires.len() - 1
        };
        let vcc = w(0, "VCC", &mut wires);
        let gnd = w(0, "VSS", &mut wires);
        let of3: Vec<usize> = (1..=ntiles).map(|x| w(x, "OF3", &mut wires)).collect();
        for x in 1..=ntiles {
            let xi = (x - 1) as usize;
            let mut tw: HashMap<String, usize> = HashMap::new();
            tw.insert("OF3".into(), of3[xi]);
            let of30 = of3
                .get(xi + 1)
                .copied()
                .unwrap_or_else(|| w(x, "OF30", &mut wires));
            tw.insert("OF30".into(), of30);
            for i in 0..8 {
                for p in ["F", "OF", "SEL"] {
                    let n = format!("{p}{i}");
                    tw.entry(n.clone()).or_insert_with(|| w(x, &n, &mut wires));
                }
            }
            let clk = w(x, "CLK0", &mut wires);
            for i in 0..8 {
                let abcd: Vec<usize> = ["A", "B", "C", "D"]
                    .iter()
                    .map(|p| w(x, &format!("{p}{i}"), &mut wires))
                    .collect();
                let f = tw[&format!("F{i}")];
                bels.push(format!(
                    "B {x} 0 {} LUT4 LUT{i} F={f} I0={} I1={} I2={} I3={}",
                    2 * i,
                    abcd[0],
                    abcd[1],
                    abcd[2],
                    abcd[3]
                ));
                if i < 6 {
                    let xd = w(x, &format!("XD{i}"), &mut wires);
                    let q = w(x, &format!("Q{i}"), &mut wires);
                    bels.push(format!(
                        "B {x} 0 {} DFF DFF{i} CLK={clk} D={xd} Q={q}",
                        2 * i + 1
                    ));
                    pips.push(format!("P {f} {xd} {x} 0 XD{i} F{i}"));
                }
            }
            for wb in &apycula::WIDE_LUT_BELS {
                bels.push(format!(
                    "B {x} 0 {} {} {} I0={} I1={} O={} S0={}",
                    wb.z, wb.kind, wb.name, tw[wb.i0], tw[wb.i1], tw[wb.o], tw[wb.s0]
                ));
            }
        }
        bels.push(format!("B 0 0 900 VCC VCC V={vcc}"));
        bels.push(format!("B 0 0 901 GND GND G={gnd}"));
        let mut s = format!(
            "DEVICE GW1N-9C P QFN88P C6/I5 {} 1 {} {} {}\n",
            ntiles + 1,
            wires.len(),
            bels.len(),
            pips.len()
        );
        for l in wires.iter().chain(&bels).chain(&pips) {
            s.push_str(l);
            s.push('\n');
        }
        s
    }

    /// Yosys-style `MUX2_LUT{level}` tree (`level = 4` is a single LUT4 leaf).
    /// Returns the output net.
    fn wide_tree(nl: &mut Netlist, level: u8, prefix: &str, ins: &[NetId; 4]) -> NetId {
        let out = nl.add_net(format!("{prefix}_o"));
        if level == 4 {
            let lut = nl.add_cell(format!("{prefix}_lut"), "LUT4");
            nl.cells[lut.0 as usize]
                .params
                .insert("INIT".into(), "1000000000000110".into());
            for (i, &n) in ins.iter().enumerate() {
                nl.connect(lut, &format!("I{i}"), PortDir::Input, n)
                    .unwrap();
            }
            nl.connect(lut, "F", PortDir::Output, out).unwrap();
            return out;
        }
        let a = wide_tree(nl, level - 1, &format!("{prefix}a"), ins);
        let b = wide_tree(nl, level - 1, &format!("{prefix}b"), ins);
        let sel = nl.add_net(format!("{prefix}_sel"));
        let mux = nl.add_cell(format!("{prefix}_mux"), &format!("MUX2_LUT{level}"));
        nl.connect(mux, "I0", PortDir::Input, a).unwrap();
        nl.connect(mux, "I1", PortDir::Input, b).unwrap();
        nl.connect(mux, "S0", PortDir::Input, sel).unwrap();
        nl.connect(mux, "O", PortDir::Output, out).unwrap();
        out
    }

    /// Leaf LUT of a [`wide_tree`] reached through only `I1` (`b`) or only `I0` (`a`) inputs.
    fn wide_leaf(nl: &Netlist, level: u8, path: &str) -> CellId {
        cell_named(nl, &format!("t{}_lut", path.repeat(usize::from(level - 4))))
    }

    /// Wide-LUT tree of `level` plus DFFs on the all-`I1` leaf (`u_dff_leaf`),
    /// the all-`I0` leaf (`u_dff_hi`), and the root `O` (`u_dff_out`).
    fn wide_netlist(level: u8) -> Netlist {
        let mut nl = Netlist::new("wide");
        let ins = [0, 1, 2, 3].map(|i| nl.add_net(format!("in{i}")));
        let out = wide_tree(&mut nl, level, "t", &ins);
        let clk = nl.add_net("clk");
        let leaf_b = net_of(&nl, wide_leaf(&nl, level, "b"), "F").unwrap();
        let leaf_a = net_of(&nl, wide_leaf(&nl, level, "a"), "F").unwrap();
        for (name, d) in [
            ("u_dff_leaf", leaf_b),
            ("u_dff_hi", leaf_a),
            ("u_dff_out", out),
        ] {
            let q = nl.add_net(format!("{name}_q"));
            let ff = nl.add_cell(name, "DFF");
            nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
            nl.connect(ff, "D", PortDir::Input, d).unwrap();
            nl.connect(ff, "Q", PortDir::Output, q).unwrap();
        }
        nl
    }

    fn bel_at_z(db: &GowinDevice, x: i16, z: i16) -> BelId {
        db.bels
            .iter()
            .find(|b| i16::try_from(b.coord.x) == Ok(x) && i16::try_from(b.z) == Ok(z))
            .unwrap_or_else(|| panic!("no BEL at X{x}/z={z}"))
            .id
    }

    /// Every mux input must sit on its child's output wire, and every DFF on
    /// its LUT's `F -> XD` slice (in silicon these connections are hard-wired).
    fn assert_wide_wiring(db: &GowinDevice, nl: &Netlist, map: &BTreeMap<CellId, BelId>) {
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            if gowin_mux_level(kind).is_some() {
                for port in ["I0", "I1"] {
                    let n = net_of(nl, cell.id, port).unwrap();
                    let drv = nl.nets[n.0 as usize].driver.as_ref().unwrap();
                    let dport = nl.interner.resolve(drv.port);
                    assert_eq!(
                        db.bel_pin_wire(map[&cell.id], port),
                        db.bel_pin_wire(map[&drv.cell], dport),
                        "{}.{port} vs {}.{dport}",
                        cell.hier_name,
                        nl.cells[drv.cell.0 as usize].hier_name
                    );
                }
            }
        }
        check_gowin_slice_legality(db, nl, map).unwrap();
    }

    #[test]
    fn wide_lut_mux5_to_mux7_pack_into_hardwired_relative_clusters() {
        let db = GowinDevice::from_gwdb(&wide_gwdb(1)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        for level in 5..=7u8 {
            let packed = packer.pack(&wide_netlist(level), &db).unwrap();
            let nl = &packed.netlist;
            let root = cell_named(nl, "t_mux");
            let cl = packed.clusters.iter().find(|c| c.root == root).unwrap();
            assert_eq!(cl.require_root_z, None);
            // 2^(L-4) LUTs + (2^(L-4) - 2) inner muxes + the leaf DFFs.
            let leaves = 1usize << (level - 4);
            // The all-`I0` leaf of a MUX2_LUT7 is LUT6, whose slice has no DFF.
            let merged_dffs = if level == 7 { 1 } else { 2 };
            assert_eq!(
                cl.members.len(),
                2 * leaves - 2 + merged_dffs,
                "level {level}"
            );
            let leaf_dz = |leaf: CellId| cl.members.iter().find(|m| m.0 == leaf).unwrap().3;
            let dff_leaf = cell_named(nl, "u_dff_leaf");
            let dz = leaf_dz(wide_leaf(nl, level, "b"));
            assert!(cl.members.contains(&(dff_leaf, 0, 0, dz + 1)));
            let dff_hi = cell_named(nl, "u_dff_hi");
            if level == 7 {
                assert_eq!(leaf_dz(wide_leaf(nl, level, "a")), 12 - 22);
                assert!(cl.members.iter().all(|m| m.0 != dff_hi));
            } else {
                let dz = leaf_dz(wide_leaf(nl, level, "a"));
                assert!(cl.members.contains(&(dff_hi, 0, 0, dz + 1)));
            }
            // The DFF on the mux output has no `OF -> XD` path: pass-through LUT1
            // (as is the DFF on the DFF-less LUT6 slice).
            let mut passed = vec![("u_dff_out$pass_lut", "u_dff_out")];
            if level == 7 {
                passed.push(("u_dff_hi$pass_lut", "u_dff_hi"));
            }
            for (pass, ff) in passed {
                let (pass, ff) = (cell_named(nl, pass), cell_named(nl, ff));
                assert!(
                    packed
                        .clusters
                        .iter()
                        .any(|c| c.root == pass && c.members == vec![(ff, 0, 0, 1)])
                );
            }

            // Every legal root `z` of this level yields hard-wired, legal slices.
            let root_zs: &[i16] = match level {
                5 => &[16, 20, 24],
                6 => &[18],
                _ => &[22],
            };
            for &rz in root_zs {
                let mut map = BTreeMap::new();
                map.insert(root, bel_at_z(&db, 1, rz));
                for &(c, dx, _, dz) in &cl.members {
                    map.insert(c, bel_at_z(&db, 1 + dx, rz + dz));
                }
                assert_wide_wiring(&db, nl, &map);
                GowinArch::default()
                    .check_placement_legality(&db, &packed, &map)
                    .unwrap();
            }
        }
    }

    #[test]
    fn wide_lut_mux8_spans_two_tiles_through_of30_node() {
        let db = GowinDevice::from_gwdb(&wide_gwdb(2)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let packed = packer.pack(&wide_netlist(8), &db).unwrap();
        let nl = &packed.netlist;
        let root = cell_named(nl, "t_mux");
        let cl = packed.clusters.iter().find(|c| c.root == root).unwrap();
        assert_eq!(cl.members.iter().filter(|m| m.1 == 1).count(), 15);
        let mut map = BTreeMap::new();
        map.insert(root, bel_at_z(&db, 1, 29));
        for &(c, dx, _, dz) in &cl.members {
            map.insert(c, bel_at_z(&db, 1 + dx, 29 + dz));
        }
        assert_wide_wiring(&db, nl, &map);
        // The I0 subtree lives in the next tile: X1/OF30 == X2/OF3.
        let i0_child = nl.nets[net_of(nl, root, "I0").unwrap().0 as usize]
            .driver
            .as_ref()
            .unwrap()
            .cell;
        assert_eq!(db.bel_coord(map[&i0_child]).unwrap().x, 2);
    }

    #[test]
    fn wide_lut_clusters_place_legally_and_emit_mux_bels() {
        use siloom_place::{AnalyticalPlacer, Placer};
        let db = GowinDevice::from_gwdb(&wide_gwdb(4)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        // A MUX2_LUT7 tree and an independent MUX2_LUT5 tree share the device.
        let mut nl = wide_netlist(7);
        let ins = [0, 1, 2, 3].map(|i| nl.add_net(format!("x{i}")));
        wide_tree(&mut nl, 5, "s", &ins);
        let packed = packer.pack(&nl, &db).unwrap();
        let state = AnalyticalPlacer::default()
            .place(&db, &GowinArch::default(), &packed, 1)
            .unwrap();
        let pr = state.to_placed_routed();
        assert_wide_wiring(&db, &packed.netlist, &pr.cell_to_bel);
        GowinArch::default()
            .check_placement_legality(&db, &packed, &pr.cell_to_bel)
            .unwrap();

        let json = GowinEmitter { device: &db }
            .emit_config(&db, &packed, &pr)
            .unwrap();
        let doc: Value = serde_json::from_str(&json).unwrap();
        let cells = &doc["modules"]["wide"]["cells"];
        let bel = cells["t_mux"]["attributes"]["NEXTPNR_BEL"]
            .as_str()
            .unwrap();
        assert!(bel.ends_with("/MUX3"), "{bel}");
        assert_eq!(cells["t_mux"]["type"], "MUX2_LUT7");
        let s_bel = cells["s_mux"]["attributes"]["NEXTPNR_BEL"]
            .as_str()
            .unwrap();
        assert!(
            ["/MUX0", "/MUX2", "/MUX4", "/MUX6"]
                .iter()
                .any(|m| s_bel.ends_with(m)),
            "{s_bel}"
        );
    }

    #[test]
    fn wide_lut_rejects_shared_or_mistyped_children() {
        let db = GowinDevice::from_gwdb(&wide_gwdb(1)).unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        // Two MUX2_LUT5s reading the same LUT output cannot both own it.
        let mut nl = wide_netlist(5);
        let leaf = cell_named(&nl, "ta_lut");
        let f = net_of(&nl, leaf, "F").unwrap();
        let o = nl.add_net("o2");
        let m2 = nl.add_cell("m2", "MUX2_LUT5");
        nl.connect(m2, "I0", PortDir::Input, f).unwrap();
        nl.connect(m2, "I1", PortDir::Input, f).unwrap();
        nl.connect(m2, "O", PortDir::Output, o).unwrap();
        let err = packer.pack(&nl, &db).unwrap_err().to_string();
        assert!(err.contains("shared by another MUX2 tree"), "{err}");

        // MUX2_LUT6 fed directly by a LUT (not a MUX2_LUT5) is not a legal tree.
        let mut nl = wide_netlist(5);
        let leaf = cell_named(&nl, "ta_lut");
        let f = net_of(&nl, leaf, "F").unwrap();
        let root_o = net_of(&nl, cell_named(&nl, "t_mux"), "O").unwrap();
        let o = nl.add_net("o6");
        let m6 = nl.add_cell("m6", "MUX2_LUT6");
        nl.connect(m6, "I0", PortDir::Input, root_o).unwrap();
        nl.connect(m6, "I1", PortDir::Input, f).unwrap();
        nl.connect(m6, "O", PortDir::Output, o).unwrap();
        let err = packer.pack(&nl, &db).unwrap_err().to_string();
        assert!(err.contains("must be driven by MUX2_LUT5.O"), "{err}");
    }

    #[test]
    fn cst_parser_parses_io_port_and_rejects_bad_or_duplicate_keys() {
        let cst = GowinCst::parse(
            "IO_LOC \"a\" 3;\n\
             IO_PORT \"a\" IO_TYPE=LVCMOS33 PULL_MODE=UP DRIVE=8;\n\
             IO_PORT \"a\" slew_rate=fast; // second line with distinct key\n",
        )
        .unwrap();
        assert_eq!(cst.port_to_pin["a"], "3");
        let attrs = &cst.port_attrs["a"];
        assert_eq!(attrs["IO_TYPE"], "LVCMOS33");
        assert_eq!(attrs["PULL_MODE"], "UP");
        assert_eq!(attrs["DRIVE"], "8");
        assert_eq!(attrs["SLEW_RATE"], "FAST");

        // Duplicate key on same port fails closed.
        let err =
            GowinCst::parse("IO_PORT \"a\" IO_TYPE=LVCMOS33;\nIO_PORT \"a\" io_type=LVCMOS18;")
                .unwrap_err()
                .to_string();
        assert!(err.contains("duplicate IO_PORT key"), "{err}");

        // CLOCK_LOC is accepted (with or without trailing semicolon).
        let clk_cst =
            GowinCst::parse("CLOCK_LOC \"clk\" BUFG\nCLOCK_LOC \"spi_clk\" LOCAL_CLOCK;").unwrap();
        assert_eq!(clk_cst.clock_locs["clk"], "BUFG");
        assert_eq!(clk_cst.clock_locs["spi_clk"], "LOCAL_CLOCK");

        // Unknown statement or malformed KV fails closed.
        assert!(GowinCst::parse("INS_LOC \"u0\" R1C1;").is_err());
        assert!(GowinCst::parse("IO_PORT \"a\" BADTOKEN;").is_err());
        assert!(GowinCst::parse("IO_PORT \"a\" KEY=;").is_err());
    }

    #[test]
    fn iobuf_tbuf_and_io_port_pack_and_emit_with_default_gsr() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW2A-18C P QFN88 C8/I7 2 2 9 5 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 0 0 X0Y0/IA\nW 0 0 X0Y0/OA\nW 0 0 X0Y0/OEA\n\
             W 0 0 X0Y0/IB\nW 0 0 X0Y0/OB\nW 0 0 X0Y0/OEB\n\
             W 1 1 X1Y1/C4\n\
             B 0 0 0 IOB IOBA I=2 O=3 OEN=4\n\
             B 0 0 1 IOB IOBB I=5 O=6 OEN=7\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 902 GSR GSR GSRI=8\n\
             PIN 10 0 0 IOBA\n\
             PIN 11 0 0 IOBB\n",
        )
        .unwrap();
        let cst = GowinCst::parse(
            "IO_LOC \"bidir\" 10;\n\
             IO_PORT \"bidir\" IO_TYPE=LVCMOS33 PULL_MODE=UP DRIVE=8;\n\
             IO_LOC \"tri_o\" 11;\n\
             IO_PORT \"tri_o\" IO_TYPE=LVCMOS33;\n",
        )
        .unwrap();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = Netlist::new("io_tri");
        let n_bidir_pad = nl.add_net("bidir");
        let n_tri_pad = nl.add_net("tri_o");
        let n_i = nl.add_net("d_in");
        let n_o = nl.add_net("d_out");
        let n_oen = nl.add_net("oen_sig");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "bidir".into(),
            dir: PortDir::Inout,
            bits: vec![Signal::Net(n_bidir_pad)],
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "tri_o".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_tri_pad)],
        });
        let iobuf = nl.add_cell("u_iobuf", "IOBUF");
        nl.connect(iobuf, "I", PortDir::Input, n_i).unwrap();
        nl.connect(iobuf, "O", PortDir::Output, n_o).unwrap();
        nl.connect(iobuf, "OEN", PortDir::Input, n_oen).unwrap();
        nl.connect(iobuf, "IO", PortDir::Inout, n_bidir_pad)
            .unwrap();

        let tbuf = nl.add_cell("u_tbuf", "TBUF");
        nl.connect(tbuf, "I", PortDir::Input, n_o).unwrap();
        nl.connect_signal(
            tbuf,
            "OEN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect(tbuf, "O", PortDir::Output, n_tri_pad).unwrap();

        assert!(GowinArch::default().bel_accepts_cell("IOB", "IOBUF"));
        assert!(GowinArch::default().bel_accepts_cell("IOB", "TBUF"));

        let packed = packer.pack(&nl, &db).unwrap();
        let mut pr = PlacedRouted::default();
        for (&c, &b) in &packed.fixed_bels {
            pr.cell_to_bel.insert(c, b);
        }
        let json = GowinEmitter { device: &db }
            .emit_config(&db, &packed, &pr)
            .unwrap();
        let doc: Value = serde_json::from_str(&json).unwrap();
        let cells = &doc["modules"]["io_tri"]["cells"];

        // IO_PORT attributes emitted onto IOBUF + NET_OEN=NET.
        assert_eq!(cells["u_iobuf"]["type"], "IOBUF");
        assert_eq!(cells["u_iobuf"]["attributes"]["IO_TYPE"], "LVCMOS33");
        assert_eq!(cells["u_iobuf"]["attributes"]["PULL_MODE"], "UP");
        assert_eq!(cells["u_iobuf"]["attributes"]["DRIVE"], "8");
        assert_eq!(cells["u_iobuf"]["parameters"]["NET_OEN"], "NET");

        // TBUF literal 0 on OEN lowered to $PACKER_GND -> NET_OEN=GND.
        assert_eq!(cells["u_tbuf"]["type"], "TBUF");
        assert_eq!(cells["u_tbuf"]["attributes"]["IO_TYPE"], "LVCMOS33");
        assert_eq!(cells["u_tbuf"]["parameters"]["NET_OEN"], "GND");

        // Default GSR cell placed on the device's real GSR BEL (X1Y1/GSR) and tied to $PACKER_VCC.
        assert_eq!(cells["GSR"]["type"], "GSR");
        assert_eq!(cells["GSR"]["attributes"]["NEXTPNR_BEL"], "X1Y1/GSR");
        let vcc_bits = &doc["modules"]["io_tri"]["netnames"]["$PACKER_VCC"]["bits"];
        assert_eq!(&cells["GSR"]["connections"]["GSRI"], vcc_bits);

        // Unknown IO_PORT port fails closed.
        let bad_cst = GowinCst::parse(
            "IO_LOC \"bidir\" 10;\nIO_LOC \"tri_o\" 11;\nIO_PORT \"ghost\" IO_TYPE=LVCMOS33;",
        )
        .unwrap();
        let bad_packer = GowinPacker {
            device: &db,
            cst: &bad_cst,
        };
        let err = bad_packer.pack(&nl, &db).unwrap_err().to_string();
        assert!(err.contains("CST IO_PORT references unknown port"), "{err}");
    }

    #[test]
    fn sp_bram_and_rpll_pack_place_and_emit() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW2A-18C P QFN88 C8/I7 3 3 23 5 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 1 1 X1Y1/CLK0\nW 1 1 X1Y1/CE1\nW 1 1 X1Y1/CE0\nW 1 1 X1Y1/LSR0\nW 1 1 X1Y1/LSR1\n\
             W 1 1 X1Y1/AD0\nW 1 1 X1Y1/DI0\nW 1 1 X1Y1/DI8\nW 1 1 X1Y1/DI9\n\
             W 1 1 X1Y1/DO0\nW 1 1 X1Y1/DO8\nW 1 1 X1Y1/DO9\nW 1 1 X1Y1/BLK0\n\
             W 2 2 X2Y2/CLKIN\nW 2 2 X2Y2/CLKOUT\nW 2 2 X2Y2/LOCK\n\
             W 2 2 X2Y2/RESET\nW 2 2 X2Y2/RESET_P\nW 2 2 X2Y2/FBDSEL0\nW 2 2 X2Y2/IDSEL0\n\
             W 0 0 X0Y0/C4\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 100 BSRAM BSRAM CLK=2 CE=3 OCE=4 RESET=5 WRE=6 AD0=7 DI0=8 DI8=9 DI9=10 DO0=11 DO8=12 DO9=13 BLKSEL0=14\n\
             B 2 2 275 rPLL PLL CLKIN=15 CLKOUT=16 LOCK=17 RESET=18 RESET_P=19 FBDSEL0=20 IDSEL0=21\n\
             B 0 0 902 GSR GSR GSRI=22\n",
        )
        .unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };
        let mut nl = Netlist::new("bram_pll");
        let n_clkin = nl.add_net("clkin");
        let n_clkout = nl.add_net("clkout");
        let n_lock = nl.add_net("lock");
        let n_ad0 = nl.add_net("ad0");
        let n_di0 = nl.add_net("di0");
        let n_di8 = nl.add_net("di8");
        let n_do0 = nl.add_net("do0");
        let n_do8 = nl.add_net("do8");

        // rPLL with bracketed bus ports and literal 0 on RESET_P / IDSEL[0].
        let pll = nl.add_cell("u_pll", "rPLL");
        nl.cells[pll.0 as usize]
            .params
            .insert("FCLKIN".into(), "27".into());
        nl.connect(pll, "CLKIN", PortDir::Input, n_clkin).unwrap();
        nl.connect(pll, "CLKOUT", PortDir::Output, n_clkout)
            .unwrap();
        nl.connect(pll, "LOCK", PortDir::Output, n_lock).unwrap();
        nl.connect_signal(
            pll,
            "RESET",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            pll,
            "RESET_P",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            pll,
            "FBDSEL[0]",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            pll,
            "IDSEL[0]",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();

        // 16-bit SP BRAM: DI[8]/DO[8] must skip bit 8 and map to DI9/DO9.
        let sp = nl.add_cell("u_sp", "SP");
        nl.cells[sp.0 as usize]
            .params
            .insert("BIT_WIDTH".into(), "16".into());
        nl.connect(sp, "CLK", PortDir::Input, n_clkout).unwrap();
        nl.connect_signal(
            sp,
            "CE",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();
        nl.connect_signal(
            sp,
            "OCE",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();
        nl.connect_signal(
            sp,
            "RESET",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            sp,
            "WRE",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            sp,
            "BLKSEL[0]",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect(sp, "AD[0]", PortDir::Input, n_ad0).unwrap();
        nl.connect(sp, "DI[0]", PortDir::Input, n_di0).unwrap();
        nl.connect(sp, "DI[8]", PortDir::Input, n_di8).unwrap();
        nl.connect(sp, "DO[0]", PortDir::Output, n_do0).unwrap();
        nl.connect(sp, "DO[8]", PortDir::Output, n_do8).unwrap();

        assert!(GowinArch::default().bel_accepts_cell("BSRAM", "SP"));
        assert!(GowinArch::default().bel_accepts_cell("BSRAM", "SDP"));
        assert!(GowinArch::default().bel_accepts_cell("rPLL", "rPLL"));

        let packed = packer.pack(&nl, &db).unwrap();
        let pnl = &packed.netlist;
        let sp_id = cell_named(pnl, "u_sp");
        let pll_id = cell_named(pnl, "u_pll");
        let vcc = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        let gnd = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_GND")
            .unwrap()
            .id;

        // Verify port renames and constant lowering.
        assert_eq!(net_of(pnl, pll_id, "FBDSEL0"), Some(gnd));
        assert_eq!(net_of(pnl, pll_id, "IDSEL0"), Some(vcc));
        assert_eq!(net_of(pnl, sp_id, "AD0"), Some(n_ad0));
        assert_eq!(net_of(pnl, sp_id, "DI0"), Some(n_di0));
        assert_eq!(net_of(pnl, sp_id, "DI9"), Some(n_di8));
        assert_eq!(net_of(pnl, sp_id, "DO9"), Some(n_do8));
        assert_eq!(net_of(pnl, sp_id, "CE"), Some(vcc));
        assert_eq!(pnl.cells[sp_id.0 as usize].attrs["BSRAM_SUBTYPE"], "");
        assert_eq!(
            pnl.cells[sp_id.0 as usize].params["BIT_WIDTH"],
            format!("{:032b}", 16)
        );

        let mut pr = PlacedRouted::default();
        for (&c, &b) in &packed.fixed_bels {
            pr.cell_to_bel.insert(c, b);
        }
        pr.cell_to_bel.insert(sp_id, BelId(2));
        pr.cell_to_bel.insert(pll_id, BelId(3));

        let json = GowinEmitter { device: &db }
            .emit_config(&db, &packed, &pr)
            .unwrap();
        let doc: Value = serde_json::from_str(&json).unwrap();
        let cells = &doc["modules"]["bram_pll"]["cells"];
        assert_eq!(cells["u_sp"]["type"], "SP");
        assert_eq!(cells["u_sp"]["attributes"]["NEXTPNR_BEL"], "X1Y1/BSRAM");
        assert_eq!(cells["u_sp"]["attributes"]["BSRAM_SUBTYPE"], "");
        assert!(cells["u_sp"]["connections"].get("DI9").is_some());
        assert_eq!(cells["u_pll"]["type"], "rPLL");
        assert_eq!(cells["u_pll"]["attributes"]["NEXTPNR_BEL"], "X2Y2/PLL");
        assert!(cells["u_pll"]["connections"].get("FBDSEL0").is_some());
        assert_eq!(cells["GSR"]["type"], "GSR");
    }

    #[test]
    fn bsram_fail_closed_checks_param_padding_and_explicit_gsr_literal() {
        let make_db = |family: &str| {
            GowinDevice::from_gwdb(&format!(
                "DEVICE {family} P QFN88 C8/I7 2 2 5 4 0\n\
                 W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\nW 0 0 X0Y0/C4\nW 1 1 X1Y1/CLK0\nW 1 1 X1Y1/DO0\n\
                 B 0 0 900 VCC VCC V=0\n\
                 B 0 0 901 GND GND G=1\n\
                 B 0 0 902 GSR GSR GSRI=2\n\
                 B 1 1 100 BSRAM BSRAM CLK=3 DO0=4\n"
            ))
            .unwrap()
        };
        let cst = GowinCst::default();

        // 1. Explicit GSR(GSRI=1) lowers literal 1 to $PACKER_VCC and unpadded BLK_SEL="0" pads to "000".
        let db_2a = make_db("GW2A-18C");
        let packer_2a = GowinPacker {
            device: &db_2a,
            cst: &cst,
        };
        let mut nl = Netlist::new("gsr_and_pad");
        let clk = nl.add_net("clk");
        let gsr = nl.add_cell("u_gsr", "GSR");
        nl.connect_signal(
            gsr,
            "GSRI",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();
        let sp = nl.add_cell("u_sp", "SP");
        nl.cells[sp.0 as usize]
            .params
            .insert("BIT_WIDTH".into(), "8".into());
        nl.cells[sp.0 as usize]
            .params
            .insert("BLK_SEL".into(), "0".into());
        nl.connect(sp, "CLK", PortDir::Input, clk).unwrap();
        let packed = packer_2a.pack(&nl, &db_2a).unwrap();
        let pnl = &packed.netlist;
        let vcc = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        assert_eq!(net_of(pnl, cell_named(pnl, "u_gsr"), "GSRI"), Some(vcc));
        assert_eq!(
            pnl.cells[cell_named(pnl, "u_sp").0 as usize].params["BLK_SEL"],
            "000"
        );

        // 2. Malformed BSRAM param fails closed.
        let mut bad_param = nl.clone();
        bad_param.cells[sp.0 as usize]
            .params
            .insert("BLK_SEL".into(), "bogus".into());
        assert!(packer_2a.pack(&bad_param, &db_2a).is_err());

        // 3. GW2A-18C READ_MODE=1 with BIT_WIDTH=8 fails closed (NEED_BSRAM_OUTREG_FIX).
        let mut outreg = nl.clone();
        outreg.cells[sp.0 as usize]
            .params
            .insert("READ_MODE".into(), "1".into());
        assert!(
            packer_2a
                .pack(&outreg, &db_2a)
                .unwrap_err()
                .to_string()
                .contains("NEED_BSRAM_OUTREG_FIX")
        );

        // 4. GW1N-9C 32-bit SP fails closed (two-BSRAM splitting required).
        let db_9c = make_db("GW1N-9C");
        let packer_9c = GowinPacker {
            device: &db_9c,
            cst: &cst,
        };
        let mut sp32 = nl.clone();
        sp32.cells[sp.0 as usize]
            .params
            .insert("BIT_WIDTH".into(), "32".into());
        assert!(
            packer_9c
                .pack(&sp32, &db_9c)
                .unwrap_err()
                .to_string()
                .contains("two-BSRAM")
        );

        // 5. GW1N-1 fails closed (NEED_SP_FIX).
        let db_1 = make_db("GW1N-1");
        let packer_1 = GowinPacker {
            device: &db_1,
            cst: &cst,
        };
        assert!(
            packer_1
                .pack(&nl, &db_1)
                .unwrap_err()
                .to_string()
                .contains("NEED_SP_FIX")
        );

        // 6. Legacy SDP with BLK_SEL="011" fails closed (instead of silently zeroing) and asymmetric SDP fails closed.
        let mut sdp_nl = Netlist::new("sdp_checks");
        let sdp = sdp_nl.add_cell("u_sdp", "SDP");
        sdp_nl.cells[sdp.0 as usize]
            .params
            .insert("BIT_WIDTH_0".into(), "8".into());
        sdp_nl.cells[sdp.0 as usize]
            .params
            .insert("BIT_WIDTH_1".into(), "8".into());
        sdp_nl.cells[sdp.0 as usize]
            .params
            .insert("BLK_SEL".into(), "011".into());
        assert!(
            packer_2a
                .pack(&sdp_nl, &db_2a)
                .unwrap_err()
                .to_string()
                .contains("NEED_BLKSEL_FIX")
        );
        sdp_nl.cells[sdp.0 as usize]
            .params
            .insert("BLK_SEL".into(), "000".into());
        sdp_nl.cells[sdp.0 as usize]
            .params
            .insert("BIT_WIDTH_1".into(), "16".into());
        assert!(
            packer_2a
                .pack(&sdp_nl, &db_2a)
                .unwrap_err()
                .to_string()
                .contains("asymmetric widths")
        );
    }

    #[test]
    fn bufg_and_osc_pack_place_and_emit() {
        use siloom_place::{AnalyticalPlacer, Placer};
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1NS-4 P QFN48 C7/I6 2 2 9 6 1\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 0 1 X0Y1/Q4\nW 0 1 X0Y1/D6\n\
             W 1 0 X1Y0/BUFG0_I\nW 1 0 X1Y0/CLK0\n\
             W 1 1 X1Y1/CLK0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 0 1 274 OSCZ OSCZ OSCOUT=2 OSCEN=3\n\
             B 1 0 76 BUFG BUFG0 I=4 O=5\n\
             B 1 1 0 LUT4 LUT0 F=7 I0=8\n\
             B 1 1 1 DFF DFF0 CLK=6 D=7 Q=8\n\
             P 5 6 1 0 SPINE0 CLK0\n",
        )
        .unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };

        assert_eq!(
            GowinArch::default().clock_buffer_ports("BUFG"),
            Some(("I", "O"))
        );
        assert!(GowinArch::default().bel_accepts_cell("BUFG", "BUFG"));
        assert!(GowinArch::default().bel_accepts_cell("OSCZ", "OSCZ"));
        assert!(!GowinArch::default().bel_accepts_cell("OSC", "OSCZ"));
        assert_eq!(
            GowinArch::default().cell_delay("BUFG", "I", "O"),
            DelayPair::uniform(0)
        );
        assert_eq!(
            GowinArch::default().cell_delay("OSCZ", "", "OSCOUT"),
            DelayPair::uniform(0)
        );

        let mut nl = Netlist::new("osc_bufg");
        let n_osc = nl.add_net("osc_raw");
        let n_clk = nl.add_net("clk_g");
        let n_q = nl.add_net("q");
        let n_f = nl.add_net("f");

        let osc = nl.add_cell("u_osc", "OSCZ");
        nl.cells[osc.0 as usize]
            .params
            .insert("FREQ_DIV".into(), "96".into());
        nl.connect(osc, "OSCOUT", PortDir::Output, n_osc).unwrap();
        nl.connect_signal(
            osc,
            "OSCEN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();

        let bufg = nl.add_cell("u_bufg", "BUFG");
        nl.connect(bufg, "I", PortDir::Input, n_osc).unwrap();
        nl.connect(bufg, "O", PortDir::Output, n_clk).unwrap();

        let lut = nl.add_cell("u_lut", "LUT1");
        nl.cells[lut.0 as usize]
            .params
            .insert("INIT".into(), "01".into());
        nl.connect(lut, "I0", PortDir::Input, n_q).unwrap();
        nl.connect(lut, "F", PortDir::Output, n_f).unwrap();

        let dff = nl.add_cell("u_dff", "DFF");
        nl.connect(dff, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(dff, "D", PortDir::Input, n_f).unwrap();
        nl.connect(dff, "Q", PortDir::Output, n_q).unwrap();

        let packed = packer.pack(&nl, &db).unwrap();
        let pnl = &packed.netlist;
        let osc_id = cell_named(pnl, "u_osc");
        let vcc = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        assert_eq!(net_of(pnl, osc_id, "OSCEN"), Some(vcc));
        assert_eq!(
            pnl.cells[osc_id.0 as usize].params["FREQ_DIV"],
            format!("{:032b}", 96u32)
        );

        let state = AnalyticalPlacer::default()
            .place(&db, &GowinArch::default(), &packed, 1)
            .unwrap();
        let pr = state.to_placed_routed();
        let json = GowinEmitter { device: &db }
            .emit_config(&db, &packed, &pr)
            .unwrap();
        let doc: Value = serde_json::from_str(&json).unwrap();
        let cells = &doc["modules"]["osc_bufg"]["cells"];
        assert_eq!(cells["u_osc"]["type"], "OSCZ");
        assert_eq!(cells["u_osc"]["attributes"]["NEXTPNR_BEL"], "X0Y1/OSCZ");
        assert_eq!(cells["u_bufg"]["type"], "BUFG");
        assert_eq!(cells["u_bufg"]["attributes"]["NEXTPNR_BEL"], "X1Y0/BUFG0");

        // Odd FREQ_DIV fails closed.
        let mut bad_osc = nl.clone();
        bad_osc.cells[osc.0 as usize]
            .params
            .insert("FREQ_DIV".into(), "15".into());
        let err = packer.pack(&bad_osc, &db).unwrap_err().to_string();
        assert!(err.contains("positive even integer"), "{err}");
    }

    #[test]
    fn dsp_mult18x18_and_multalu18x18_pack_place_legality_and_emit() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW2A-18C P QFN88 C8/I7 2 2 28 7 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 1 1 X1Y1/A0\nW 1 1 X1Y1/B0\nW 1 1 X1Y1/DOUT0\n\
             W 1 1 X1Y1/ASEL\nW 1 1 X1Y1/BSEL\nW 1 1 X1Y1/ASIGN\nW 1 1 X1Y1/BSIGN\n\
             W 1 1 X1Y1/CLK0\nW 1 1 X1Y1/CE0\nW 1 1 X1Y1/RESET0\n\
             W 1 1 X1Y1/M9A0\nW 1 1 X1Y1/M9B0\nW 1 1 X1Y1/M9D0\n\
             W 1 1 X1Y1/MA_A01\nW 1 1 X1Y1/MA_B01\nW 1 1 X1Y1/MA_C0\nW 1 1 X1Y1/MA_DOUT0\n\
             W 1 1 X1Y1/MA_AS0\nW 1 1 X1Y1/MA_AS1\nW 1 1 X1Y1/MA_BS0\nW 1 1 X1Y1/MA_BS1\n\
             W 1 1 X1Y1/MA_ACC0\nW 1 1 X1Y1/MA_ACC1\nW 1 1 X1Y1/MA_CLK0\nW 1 1 X1Y1/MA_CE0\nW 1 1 X1Y1/MA_RST0\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 520 MULT18X18 MULT18X1800 A0=2 B0=3 DOUT0=4 ASEL=5 BSEL=6 ASIGN=7 BSIGN=8 CLK0=9 CE0=10 RESET0=11\n\
             B 1 1 521 MULT9X9 MULT9X900 A0=12 B0=13 DOUT0=14\n\
             B 1 1 525 MULT9X9 MULT9X902 A0=12 B0=13 DOUT0=14\n\
             B 1 1 528 MULTALU18X18 MULTALU18X180 A01=15 B01=16 C0=17 DOUT0=18 ASIGN0=19 ASIGN1=20 BSIGN0=21 BSIGN1=22 ACCLOAD0=23 ACCLOAD1=24 CLK0=25 CE0=26 RESET0=27\n\
             B 1 1 560 MULTALU18X18 MULTALU18X181 A01=15 B01=16 C0=17 DOUT0=18 ASIGN0=19 ASIGN1=20 BSIGN0=21 BSIGN1=22 ACCLOAD0=23 ACCLOAD1=24 CLK0=25 CE0=26 RESET0=27\n",
        )
        .unwrap();
        let cst = GowinCst::default();
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };

        assert!(GowinArch::default().bel_accepts_cell("MULT18X18", "MULT18X18"));
        assert!(GowinArch::default().bel_accepts_cell("MULT9X9", "MULT9X9"));
        assert!(GowinArch::default().bel_accepts_cell("MULTALU18X18", "MULTALU18X18"));
        assert!(GowinArch::default().is_clock_port("MULT18X18", "CLK0"));

        let mut nl = Netlist::new("dsp_test");
        let (a0, b0, d0, clk) = (
            nl.add_net("a0"),
            nl.add_net("b0"),
            nl.add_net("d0"),
            nl.add_net("clk"),
        );
        let (ma_c0, ma_d0) = (nl.add_net("ma_c0"), nl.add_net("ma_d0"));

        let mult = nl.add_cell("u_mult", "MULT18X18");
        nl.connect(mult, "A[0]", PortDir::Input, a0).unwrap();
        nl.connect(mult, "B[0]", PortDir::Input, b0).unwrap();
        nl.connect(mult, "DOUT[0]", PortDir::Output, d0).unwrap();
        nl.connect(mult, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(
            mult,
            "CE",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();
        nl.connect_signal(
            mult,
            "RESET",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            mult,
            "ASEL",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            mult,
            "BSEL",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::One),
        )
        .unwrap();
        nl.connect_signal(
            mult,
            "ASIGN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            mult,
            "BSIGN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            mult,
            "SIA[0]",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();

        let malu = nl.add_cell("u_malu", "MULTALU18X18");
        nl.cells[malu.0 as usize]
            .params
            .insert("MULTALU18X18_MODE".into(), "0".into());
        nl.connect(malu, "A[0]", PortDir::Input, a0).unwrap();
        nl.connect(malu, "B[0]", PortDir::Input, b0).unwrap();
        nl.connect(malu, "C[0]", PortDir::Input, ma_c0).unwrap();
        nl.connect_signal(
            malu,
            "D[0]",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect(malu, "DOUT[0]", PortDir::Output, ma_d0).unwrap();
        nl.connect(malu, "CLK", PortDir::Input, clk).unwrap();
        nl.connect_signal(
            malu,
            "ACCLOAD",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            malu,
            "ASIGN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();
        nl.connect_signal(
            malu,
            "BSIGN",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();

        let packed = packer.pack(&nl, &db).unwrap();
        let pnl = &packed.netlist;
        let vcc = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        let gnd = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_GND")
            .unwrap()
            .id;
        let mult_id = cell_named(pnl, "u_mult");
        let malu_id = cell_named(pnl, "u_malu");

        assert_eq!(net_of(pnl, mult_id, "A0"), Some(a0));
        assert_eq!(net_of(pnl, mult_id, "CLK0"), Some(clk));
        assert_eq!(net_of(pnl, mult_id, "CE0"), Some(vcc));
        assert_eq!(net_of(pnl, mult_id, "SIA0"), None);
        assert_eq!(pnl.cells[mult_id.0 as usize].attrs["NET_ASEL"], "GND");
        assert_eq!(pnl.cells[mult_id.0 as usize].attrs["NET_BSEL"], "VCC");
        assert_eq!(
            pnl.cells[mult_id.0 as usize].attrs["CLK"],
            format!("{:032b}", 0u32)
        );

        assert_eq!(net_of(pnl, malu_id, "A01"), Some(a0));
        assert_eq!(net_of(pnl, malu_id, "B01"), Some(b0));
        assert_eq!(net_of(pnl, malu_id, "C0"), Some(ma_c0));
        assert_eq!(net_of(pnl, malu_id, "D0"), None);
        assert_eq!(net_of(pnl, malu_id, "ASIGN0"), Some(gnd));
        assert_eq!(net_of(pnl, malu_id, "ACCLOAD0"), Some(gnd));
        assert_eq!(net_of(pnl, malu_id, "ACCLOAD1"), Some(gnd));
        assert_eq!(pnl.cells[malu_id.0 as usize].attrs["NET_ACCLOAD"], "GND");

        // Overlapping DSP placement (MULT18X1800 + MULTALU18X180 in macro 0) is rejected.
        let mut bad_pr = PlacedRouted::default();
        for (&c, &b) in &packed.fixed_bels {
            bad_pr.cell_to_bel.insert(c, b);
        }
        bad_pr.cell_to_bel.insert(mult_id, BelId(2)); // MULT18X1800 (macro 0)
        bad_pr.cell_to_bel.insert(malu_id, BelId(5)); // MULTALU18X180 (macro 0)
        let err = GowinArch::default()
            .check_placement_legality(&db, &packed, &bad_pr.cell_to_bel)
            .unwrap_err();
        assert!(err.contains("overlapping DSP"), "{err}");

        // Non-overlapping placement (macro 0 MULT18X1800 + macro 1 MULTALU18X181) is legal and emits cleanly.
        let mut pr = PlacedRouted::default();
        for (&c, &b) in &packed.fixed_bels {
            pr.cell_to_bel.insert(c, b);
        }
        pr.cell_to_bel.insert(mult_id, BelId(2)); // MULT18X1800
        pr.cell_to_bel.insert(malu_id, BelId(6)); // MULTALU18X181
        GowinArch::default()
            .check_placement_legality(&db, &packed, &pr.cell_to_bel)
            .unwrap();

        let json = GowinEmitter { device: &db }
            .emit_config(&db, &packed, &pr)
            .unwrap();
        let doc: Value = serde_json::from_str(&json).unwrap();
        let cells = &doc["modules"]["dsp_test"]["cells"];
        assert_eq!(cells["u_mult"]["type"], "MULT18X18");
        assert_eq!(
            cells["u_mult"]["attributes"]["NEXTPNR_BEL"],
            "X1Y1/MULT18X1800"
        );
        assert_eq!(cells["u_malu"]["type"], "MULTALU18X18");
        assert_eq!(
            cells["u_malu"]["attributes"]["NEXTPNR_BEL"],
            "X1Y1/MULTALU18X181"
        );
    }

    #[test]
    fn gw5a_plla_pincfg_dp_and_sdp36_split_pack_and_emit() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW5A-25A GW5A-LV25MG121NC1/I0 MBGA121N C1/I0 4 4 20 7 0\n\
             W 0 0 X0Y0/VCC\nW 0 0 X0Y0/VSS\n\
             W 1 1 X1Y1/CLKIN\nW 1 1 X1Y1/CLKOUT0\nW 1 1 X1Y1/LOCK\nW 1 1 X1Y1/PSSEL0\n\
             W 2 2 X2Y2/UNK0\nW 2 2 X2Y2/I2C\nW 2 2 X2Y2/SSPI\n\
             W 3 1 X3Y1/CLKA\nW 3 1 X3Y1/CLKB\nW 3 1 X3Y1/ADA0\nW 3 1 X3Y1/ADB0\nW 3 1 X3Y1/DI0\nW 3 1 X3Y1/DO18\nW 3 1 X3Y1/DIA0\nW 3 1 X3Y1/DOA0\nW 3 1 X3Y1/DIB0\nW 3 1 X3Y1/DOB0\nW 3 1 X3Y1/RESETB\n\
             B 0 0 900 VCC VCC V=0\n\
             B 0 0 901 GND GND G=1\n\
             B 1 1 275 PLLA PLL CLKIN=2 CLKOUT0=3 LOCK=4 PSSEL0=5\n\
             B 2 2 903 PINCFG PINCFG UNK0_VCC=6 I2C=7 SSPI=8\n\
             B 3 1 100 BSRAM BSRAM CLKA=9 CLKB=10 ADA0=11 ADB0=12 DI0=13 DO18=14 DIA0=15 DOA0=16 DIB0=17 DOB0=18 RESETB=19\n\
             B 3 2 100 BSRAM BSRAM CLKA=9 CLKB=10 ADA0=11 ADB0=12 DI0=13 DO18=14 DIA0=15 DOA0=16 DIB0=17 DOB0=18 RESETB=19\n\
             B 3 3 100 BSRAM BSRAM CLKA=9 CLKB=10 ADA0=11 ADB0=12 DI0=13 DO18=14 DIA0=15 DOA0=16 DIB0=17 DOB0=18 RESETB=19\n",
        )
        .unwrap();
        let cst = GowinCst {
            i2c_as_gpio: true,
            sspi_as_gpio: true,
            ..Default::default()
        };
        let packer = GowinPacker {
            device: &db,
            cst: &cst,
        };

        let mut nl = Netlist::new("gw5a_top");
        let clkin = nl.add_net("clkin");
        let clkout = nl.add_net("clkout");
        let lock = nl.add_net("lock");
        let pll = nl.add_cell("u_pll", "PLLA");
        nl.cells[pll.0 as usize]
            .params
            .insert("IDIV_SEL".into(), format!("{:032b}", 1u32));
        nl.cells[pll.0 as usize]
            .params
            .insert("MDIV_SEL".into(), format!("{:032b}", 24u32));
        nl.cells[pll.0 as usize]
            .params
            .insert("ODIV0_SEL".into(), format!("{:032b}", 10u32));
        nl.cells[pll.0 as usize]
            .params
            .insert("CLKOUT0_EN".into(), "TRUE".into());
        nl.connect(pll, "CLKIN", PortDir::Input, clkin).unwrap();
        nl.connect(pll, "CLKOUT0", PortDir::Output, clkout).unwrap();
        nl.connect(pll, "LOCK", PortDir::Output, lock).unwrap();
        nl.connect_signal(
            pll,
            "PSSEL[0]",
            PortDir::Input,
            Signal::Const(siloom_ir::ConstBit::Zero),
        )
        .unwrap();

        // Derived clock ratio for PLLA: 50 * 24 / (1 * 10) = 120 MHz -> (24, 10).
        let derived =
            GowinArch::default().generated_clocks("PLLA", &nl.cells[pll.0 as usize].params);
        assert_eq!(derived, vec![("CLKIN", "CLKOUT0", 24, 10)]);

        // DPX9B (9-bit dual-port BSRAM).
        let dp = nl.add_cell("u_dp", "DPX9B");
        nl.cells[dp.0 as usize]
            .params
            .insert("BIT_WIDTH_0".into(), "9".into());
        nl.cells[dp.0 as usize]
            .params
            .insert("BIT_WIDTH_1".into(), "9".into());
        nl.connect(dp, "CLKA", PortDir::Input, clkout).unwrap();
        nl.connect(dp, "CLKB", PortDir::Input, clkout).unwrap();
        let dia0 = nl.add_net("dia0");
        let doa0 = nl.add_net("doa0");
        nl.connect(dp, "DIA[0]", PortDir::Input, dia0).unwrap();
        nl.connect(dp, "DOA[0]", PortDir::Output, doa0).unwrap();

        // 36-bit SDPX9B on GW5A must split into two 18-bit SDPs (`u_sdp` + `u_sdp_AUX`).
        let sdp = nl.add_cell("u_sdp", "SDPX9B");
        nl.cells[sdp.0 as usize]
            .params
            .insert("BIT_WIDTH_0".into(), "36".into());
        nl.cells[sdp.0 as usize]
            .params
            .insert("BIT_WIDTH_1".into(), "36".into());
        let rst = nl.add_net("rst");
        let di0 = nl.add_net("di0");
        let di18 = nl.add_net("di18");
        let do0 = nl.add_net("do0");
        let do18 = nl.add_net("do18");
        nl.connect(sdp, "CLKA", PortDir::Input, clkout).unwrap();
        nl.connect(sdp, "CLKB", PortDir::Input, clkout).unwrap();
        nl.connect(sdp, "RESET", PortDir::Input, rst).unwrap();
        nl.connect(sdp, "DI[0]", PortDir::Input, di0).unwrap();
        nl.connect(sdp, "DI[18]", PortDir::Input, di18).unwrap();
        nl.connect(sdp, "DO[0]", PortDir::Output, do0).unwrap();
        nl.connect(sdp, "DO[18]", PortDir::Output, do18).unwrap();

        let packed = packer.pack(&nl, &db).unwrap();
        let pnl = &packed.netlist;
        let vcc = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_VCC")
            .unwrap()
            .id;
        let gnd = pnl
            .nets
            .iter()
            .find(|n| n.hier_name == "$PACKER_GND")
            .unwrap()
            .id;

        let pincfg_id = cell_named(pnl, "PINCFG");
        assert_eq!(net_of(pnl, pincfg_id, "UNK0_VCC"), Some(vcc));
        assert_eq!(net_of(pnl, pincfg_id, "I2C"), Some(vcc));
        assert_eq!(net_of(pnl, pincfg_id, "SSPI"), Some(vcc));
        assert_eq!(
            pnl.cells[pincfg_id.0 as usize].params["I2C"],
            "00000000000000000000000000000001"
        );
        assert_eq!(
            pnl.cells[pincfg_id.0 as usize].params["SSPI"],
            "00000000000000000000000000000001"
        );

        let dp_id = cell_named(pnl, "u_dp");
        assert_eq!(pnl.interner.resolve(pnl.cells[dp_id.0 as usize].kind), "DP");
        assert_eq!(pnl.cells[dp_id.0 as usize].attrs["BSRAM_SUBTYPE"], "X9");

        let sdp_id = cell_named(pnl, "u_sdp");
        let aux_id = cell_named(pnl, "u_sdp_AUX");
        assert_eq!(
            pnl.interner.resolve(pnl.cells[sdp_id.0 as usize].kind),
            "SDP"
        );
        assert_eq!(
            pnl.interner.resolve(pnl.cells[aux_id.0 as usize].kind),
            "SDP"
        );
        assert_eq!(
            pnl.cells[sdp_id.0 as usize].params["BIT_WIDTH_0"],
            format!("{:032b}", 18u32)
        );
        assert_eq!(
            pnl.cells[aux_id.0 as usize].params["BIT_WIDTH_0"],
            format!("{:032b}", 18u32)
        );
        assert_eq!(
            pnl.cells[aux_id.0 as usize].attrs["AUX"],
            "00000000000000000000000000000001"
        );
        assert_eq!(net_of(pnl, sdp_id, "RESETB"), Some(rst));
        assert_eq!(net_of(pnl, aux_id, "RESETB"), Some(rst));
        assert_eq!(net_of(pnl, sdp_id, "ADA4"), Some(gnd));
        assert_eq!(net_of(pnl, aux_id, "ADA4"), Some(vcc));
        assert_eq!(net_of(pnl, sdp_id, "DI0"), Some(di0));
        assert_eq!(net_of(pnl, aux_id, "DI0"), Some(di18));
        assert_eq!(net_of(pnl, sdp_id, "DO18"), Some(do0));
        assert_eq!(net_of(pnl, aux_id, "DO18"), Some(do18));

        let mut pr = PlacedRouted::default();
        for (&c, &b) in &packed.fixed_bels {
            pr.cell_to_bel.insert(c, b);
        }
        pr.cell_to_bel.insert(cell_named(pnl, "u_pll"), BelId(2));
        pr.cell_to_bel.insert(dp_id, BelId(4));
        pr.cell_to_bel.insert(sdp_id, BelId(5));
        pr.cell_to_bel.insert(aux_id, BelId(6));
        let json = GowinEmitter { device: &db }
            .emit_config(&db, &packed, &pr)
            .unwrap();
        let doc: Value = serde_json::from_str(&json).unwrap();
        let cells = &doc["modules"]["gw5a_top"]["cells"];
        assert_eq!(cells["u_pll"]["type"], "PLLA");
        assert_eq!(cells["u_pll"]["attributes"]["NEXTPNR_BEL"], "X1Y1/PLL");
        assert_eq!(cells["PINCFG"]["attributes"]["NEXTPNR_BEL"], "X2Y2/PINCFG");
        assert_eq!(cells["u_dp"]["type"], "DP");
        assert_eq!(cells["u_sdp_AUX"]["type"], "SDP");
    }

    #[test]
    fn ff_d_from_sel_leaves_unpaired_dff_standalone_without_pass_lut() {
        let db = GowinDevice::from_gwdb(
            "DEVICE GW1N-9C P QFN88P C6/I5 2 2 6 3 1\n\
             W 0 0 X0Y0/I\nW 0 0 X0Y0/O\nW 1 1 X1Y1/F0\nW 1 1 X1Y1/XD0\nW 1 1 X1Y1/Q0\nW 1 1 X1Y1/CLK0\n\
             B 0 0 0 IOB IOBA I=0 O=1\n\
             B 1 1 0 LUT4 LUT0 F=2\n\
             B 1 1 1 DFF DFF0 D=3 Q=4 CLK=5\n\
             PIN 52 0 0 IOBA\n\
             P 2 3 1 1 XD0 F0\n",
        )
        .unwrap();
        let mut nl = Netlist::new("sel_test");
        let clk = nl.add_net("clk");
        let d_in = nl.add_net("d_in");
        let q1 = nl.add_net("q1");
        let q2 = nl.add_net("q2");

        let ff1 = nl.add_cell("ff1", "DFF");
        let ff2 = nl.add_cell("ff2", "DFF");
        nl.connect(ff1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff1, "D", PortDir::Input, d_in).unwrap();
        nl.connect(ff1, "Q", PortDir::Output, q1).unwrap();
        nl.connect(ff2, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ff2, "D", PortDir::Input, q1).unwrap();
        nl.connect(ff2, "Q", PortDir::Output, q2).unwrap();

        let default_cst = GowinCst::default();
        let default_packed = GowinPacker {
            device: &db,
            cst: &default_cst,
        }
        .pack(&nl, &db)
        .unwrap();
        let default_pass_luts = default_packed
            .netlist
            .cells
            .iter()
            .filter(|c| c.hier_name.contains("$pass_lut"))
            .count();
        assert_eq!(default_pass_luts, 2);

        let sel_cst = GowinCst {
            ff_d_from_sel: true,
            ..GowinCst::default()
        };
        let sel_packed = GowinPacker {
            device: &db,
            cst: &sel_cst,
        }
        .pack(&nl, &db)
        .unwrap();
        let sel_pass_luts = sel_packed
            .netlist
            .cells
            .iter()
            .filter(|c| c.hier_name.contains("$pass_lut"))
            .count();
        assert_eq!(sel_pass_luts, 0);
        assert!(sel_packed.clusters.is_empty());
    }

    #[test]
    fn small_luts_promote_to_fast_upper_lut4_pins_preserving_truth_tables() {
        let mut nl = Netlist::new("fast_pins");
        let a = nl.add_net("a");
        let b = nl.add_net("b");
        let c = nl.add_net("c");
        let y1 = nl.add_net("y1");
        let y2 = nl.add_net("y2");
        let y3 = nl.add_net("y3");

        let l1 = nl.add_cell("l1", "LUT1");
        nl.cells[l1.0 as usize]
            .params
            .insert("INIT".into(), "01".into()); // !I0
        nl.connect(l1, "I0", PortDir::Input, a).unwrap();
        nl.connect(l1, "F", PortDir::Output, y1).unwrap();

        let l2 = nl.add_cell("l2", "LUT2");
        nl.cells[l2.0 as usize]
            .params
            .insert("INIT".into(), "1000".into()); // I0 & I1
        nl.connect(l2, "I0", PortDir::Input, a).unwrap();
        nl.connect(l2, "I1", PortDir::Input, b).unwrap();
        nl.connect(l2, "F", PortDir::Output, y2).unwrap();

        let l3 = nl.add_cell("l3", "LUT3");
        nl.cells[l3.0 as usize]
            .params
            .insert("INIT".into(), "10000000".into()); // I0 & I1 & I2
        nl.connect(l3, "I0", PortDir::Input, a).unwrap();
        nl.connect(l3, "I1", PortDir::Input, b).unwrap();
        nl.connect(l3, "I2", PortDir::Input, c).unwrap();
        nl.connect(l3, "F", PortDir::Output, y3).unwrap();

        promote_small_luts_to_fast_pins(&mut nl).unwrap();

        assert_eq!(nl.interner.resolve(nl.cells[l1.0 as usize].kind), "LUT4");
        assert_eq!(nl.cells[l1.0 as usize].params["INIT"], "0000000011111111");
        assert_eq!(port_net(&nl, l1, "I3"), Some(a));
        assert_eq!(port_net(&nl, l1, "I0"), None);

        assert_eq!(nl.interner.resolve(nl.cells[l2.0 as usize].kind), "LUT4");
        assert_eq!(nl.cells[l2.0 as usize].params["INIT"], "1111000000000000");
        assert_eq!(port_net(&nl, l2, "I2"), Some(a));
        assert_eq!(port_net(&nl, l2, "I3"), Some(b));

        assert_eq!(nl.interner.resolve(nl.cells[l3.0 as usize].kind), "LUT4");
        assert_eq!(nl.cells[l3.0 as usize].params["INIT"], "1100000000000000");
        assert_eq!(port_net(&nl, l3, "I1"), Some(a));
        assert_eq!(port_net(&nl, l3, "I2"), Some(b));
        assert_eq!(port_net(&nl, l3, "I3"), Some(c));
    }
}
