//! Gowin device graph (`GowinDevice`), zero-copy archived view (`GowinArchivedDevice`),
//! and vendor naming trait (`GowinDb`).

use crate::timing::GowinTiming;
use rustc_hash::FxHashMap;
use siloom_archive::LoadedArchive;
use siloom_physdb::{BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PipId, TileCoord, WireId};
use std::collections::{BTreeMap, BTreeSet};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum GowinError {
    #[error("malformed gwdb line {line}: {msg}")]
    DbParse { line: usize, msg: String },
    #[error("CST parse error on line {line}: {msg}")]
    CstParse { line: usize, msg: String },
    #[error("pin `{pin}` not found in package `{pkg}`")]
    UnknownPin { pin: String, pkg: String },
    #[error("unknown Gowin chip code `{0}` (expected GW1N*, GW2A* or GW5A*)")]
    UnknownFamily(String),
    #[error("Gowin archive error: {0}")]
    Archive(String),
    /// Reading or writing a `.slmar` device cache failed.
    #[error(transparent)]
    Cache(#[from] siloom_archive::ArchiveError),
}

/// Gowin device series, parsed once from the Apycula chip code (e.g. `GW1N-9C`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GowinFamily {
    /// LittleBee `GW1N*` (the reference `GW1N-9C`).
    #[default]
    Gw1n,
    /// Arora `GW2A*`.
    Gw2a,
    /// Arora V `GW5A*`.
    Gw5a,
}

impl GowinFamily {
    pub fn from_chip_code(code: &str) -> Result<Self, GowinError> {
        match code.get(..4) {
            Some("GW1N") => Ok(Self::Gw1n),
            Some("GW2A") => Ok(Self::Gw2a),
            Some("GW5A") => Ok(Self::Gw5a),
            _ => Err(GowinError::UnknownFamily(code.to_owned())),
        }
    }
}

impl From<GowinError> for siloom_pack::PackError {
    fn from(e: GowinError) -> Self {
        Self::Failed(e.to_string())
    }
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
    pub family: GowinFamily,
    pub bels: Vec<GowinBel>,
    pub bel_by_loc_name: FxHashMap<(u16, u16, String), BelId>,
    pub pin_to_bel: FxHashMap<String, BelId>,
    pub wire_coords: Vec<TileCoord>,
    pub wire_names: Vec<String>,
    pub wire_downhill: Vec<Vec<PipId>>,
    pub pips: Vec<GowinPip>,
    pub timing: GowinTiming,
    /// DQS byte-lane group id -> `(x, y)` of the exact `DQS` BEL tile serving that lane.
    pub dqs_groups: BTreeMap<u32, TileCoord>,
    /// `IOB` `BelId` -> `(dqs_group_id, is_strobe_pad)`.
    pub dqs_pads: FxHashMap<BelId, (u32, bool)>,
    /// Bottom-edge tiles with GW1N `bottom_io` DDR strap metadata.
    pub bottom_io_tiles: BTreeSet<TileCoord>,
    /// Differential `IOB` `BelId` -> `is_true_lvds` (`true` = `TLVDS_*`, `false` = `ELVDS_*`).
    pub diff_iob_true_lvds: FxHashMap<BelId, bool>,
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
        let mut bel_by_loc_name: FxHashMap<(u16, u16, String), BelId> = FxHashMap::default();
        let mut pin_to_bel: FxHashMap<String, BelId> = FxHashMap::default();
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
        let family = GowinFamily::from_chip_code(&family_code)?;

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
            family,
            bels,
            bel_by_loc_name,
            pin_to_bel,
            wire_coords,
            wire_names,
            wire_downhill,
            pips,
            timing: GowinTiming::gw1n9c_c6i5(),
            dqs_groups: BTreeMap::new(),
            dqs_pads: FxHashMap::default(),
            bottom_io_tiles: BTreeSet::new(),
            diff_iob_true_lvds: FxHashMap::default(),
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
    fn wire_tile_classes(&self) -> Option<Vec<u32>> {
        if self.wire_names.len() != self.wire_coords.len() {
            return None;
        }
        let mut sym_of: BTreeMap<&str, u32> = BTreeMap::new();
        let classes = self
            .wire_names
            .iter()
            .map(|name| {
                let local = name.split_once('/').map_or(name.as_str(), |(_, l)| l);
                let next = sym_of.len() as u32;
                *sym_of.entry(local).or_insert(next)
            })
            .collect();
        Some(classes)
    }
}

/// Gowin device graph plus the vendor naming needed by [`crate::GowinPacker`] and
/// [`crate::GowinEmitter`] (package pins, BEL names, `gowin_pack` wire/PIP names).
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
    fn pip_name(&self, pip: PipId) -> String {
        self.pip_parts(pip)
            .map_or_else(String::new, |(tile, dst, src)| {
                format!("X{}Y{}/{dst}/{src}", tile.x, tile.y)
            })
    }
    /// Tile and local destination/source without formatting a name per PIP.
    fn pip_parts(&self, pip: PipId) -> Option<(TileCoord, &str, &str)>;
    /// Per-speed-grade silicon cell and setup/hold timing table.
    fn timing(&self) -> &GowinTiming;
    /// Exact `(x, y)` tile of the `DQS` BEL serving `group`.
    fn dqs_group_tile(&self, group: u32) -> Option<TileCoord>;
    /// `(dqs_group_id, is_strobe_pad)` for an `IOB` BEL.
    fn dqs_pad_info(&self, iob_bel: BelId) -> Option<(u32, bool)>;
    /// True if the chipdb provides DQS byte-lane group & strobe metadata.
    fn has_dqs_metadata(&self) -> bool;
    /// True if this bottom-edge tile requires GW1N `bottom_io` DDR straps.
    fn has_bottom_io_strap(&self, coord: TileCoord) -> bool;
    /// `Some(true)` if `iob_bel` is a True LVDS (`TLVDS_*`) differential pad,
    /// `Some(false)` if Emulated LVDS (`ELVDS_*`), or `None` if non-differential / no metadata.
    fn iob_diff_is_true_lvds(&self, iob_bel: BelId) -> Option<bool>;
    /// True if the chipdb provides per-IOB differential (`is_diff`/`is_true_lvds`) metadata.
    fn has_diff_iob_metadata(&self) -> bool;
    /// Device series parsed from [`Self::family_code`].
    fn family(&self) -> GowinFamily;
    /// True if the device supports direct `OF{i} -> DI{i} -> XD{i}` wide-mux-to-DFF
    /// routing (GW1N / GW2A silicon).
    fn has_of_to_di(&self) -> bool;
}

/// True if `family` is not GW5A and the `(dst_local, src_local)` PIPs include
/// `OF0 -> DI0`; the single rule behind [`GowinDb::has_of_to_di`].
fn derive_has_of_to_di<'a>(
    family: GowinFamily,
    mut pips: impl Iterator<Item = (&'a str, &'a str)>,
) -> bool {
    family != GowinFamily::Gw5a && pips.any(|(dst, src)| dst == "DI0" && src == "OF0")
}

impl GowinDb for GowinDevice {
    fn family_code(&self) -> &str {
        &self.family_code
    }
    fn family(&self) -> GowinFamily {
        self.family
    }
    fn has_of_to_di(&self) -> bool {
        derive_has_of_to_di(
            self.family,
            self.pips
                .iter()
                .map(|p| (p.dst_local.as_str(), p.src_local.as_str())),
        )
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
    fn pip_parts(&self, pip: PipId) -> Option<(TileCoord, &str, &str)> {
        let p = self.pips.get(pip.0 as usize)?;
        Some((p.tile, &p.dst_local, &p.src_local))
    }
    fn timing(&self) -> &GowinTiming {
        &self.timing
    }
    fn dqs_group_tile(&self, group: u32) -> Option<TileCoord> {
        self.dqs_groups.get(&group).copied()
    }
    fn dqs_pad_info(&self, iob_bel: BelId) -> Option<(u32, bool)> {
        self.dqs_pads.get(&iob_bel).copied()
    }
    fn has_dqs_metadata(&self) -> bool {
        !self.dqs_groups.is_empty() && !self.dqs_pads.is_empty()
    }
    fn has_bottom_io_strap(&self, coord: TileCoord) -> bool {
        self.bottom_io_tiles.contains(&coord)
    }
    fn iob_diff_is_true_lvds(&self, iob_bel: BelId) -> Option<bool> {
        self.diff_iob_true_lvds.get(&iob_bel).copied()
    }
    fn has_diff_iob_metadata(&self) -> bool {
        !self.diff_iob_true_lvds.is_empty()
    }
}

pub(crate) const GOWIN_NAMES_SCHEMA_VERSION: u32 = 5;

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
    /// `(group_id, x, y)` entries for `DQS` byte lanes.
    pub dqs_groups: Vec<(u32, u16, u16)>,
    /// `(iob_bel_id, group_id, is_strobe)` entries for `DQS`/`DQ` pads.
    pub dqs_pads: Vec<(u32, u32, bool)>,
    /// `(x, y)` coordinates of GW1N `bottom_io` strap tiles.
    pub bottom_io_tiles: Vec<(u16, u16)>,
    /// `(iob_bel_id, is_true_lvds)` entries for differential IOB pads.
    pub diff_iob_true_lvds: Vec<(u32, bool)>,
}

impl GowinNamesArchive {
    pub fn from_device(dev: &GowinDevice, upstream_digest: u64) -> Result<Self, GowinError> {
        let mut strings: Vec<String> = Vec::new();
        let mut sym: FxHashMap<String, u32> = FxHashMap::default();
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
            dqs_groups: dev.dqs_groups.iter().map(|(&g, c)| (g, c.x, c.y)).collect(),
            dqs_pads: dev
                .dqs_pads
                .iter()
                .map(|(&b, &(g, s))| (b.0, g, s))
                .collect(),
            bottom_io_tiles: dev.bottom_io_tiles.iter().map(|c| (c.x, c.y)).collect(),
            diff_iob_true_lvds: dev
                .diff_iob_true_lvds
                .iter()
                .map(|(&b, &t)| (b.0, t))
                .collect(),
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

/// Zero-copy validated view over a serialized [`GowinNamesArchive`].
///
/// [`LoadedGowinNames::from_file`] reads and `bytecheck`-validates an owned
/// aligned snapshot of the `.gwnames` file without heap-deserializing millions
/// of PIP symbols.
pub struct LoadedGowinNames {
    backing: siloom_archive::MappedRkyv<ArchivedGowinNamesArchive>,
    timing: GowinTiming,
}

impl LoadedGowinNames {
    fn from_mapped(
        backing: siloom_archive::MappedRkyv<ArchivedGowinNamesArchive>,
    ) -> Result<Self, GowinError> {
        let root = backing.root();
        let ver = root.schema_version.to_native();
        if ver != GOWIN_NAMES_SCHEMA_VERSION {
            return Err(GowinError::Archive(format!(
                "unsupported names schema version {ver} (expected {GOWIN_NAMES_SCHEMA_VERSION})"
            )));
        }
        let timing: GowinTiming =
            rkyv::deserialize::<GowinTiming, rkyv::rancor::Error>(&root.timing)
                .map_err(|e| GowinError::Archive(e.to_string()))?;
        Ok(Self { backing, timing })
    }

    /// Validate (`bytecheck`) and wrap raw `.gwnames` bytes without heap-deserializing
    /// the symbol tables.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, GowinError> {
        let backing = siloom_archive::MappedRkyv::from_bytes(raw)
            .map_err(|e| GowinError::Archive(e.to_string()))?;
        Self::from_mapped(backing)
    }

    /// Read and `bytecheck`-validate a `.gwnames` cache file from disk.
    pub fn from_file(path: impl AsRef<std::path::Path>) -> Result<Self, GowinError> {
        let backing = siloom_archive::MappedRkyv::from_file(path)
            .map_err(|e| GowinError::Archive(e.to_string()))?;
        Self::from_mapped(backing)
    }

    #[inline]
    fn root(&self) -> &ArchivedGowinNamesArchive {
        self.backing.root()
    }
}

/// Zero-copy Gowin device: `rkyv` [`LoadedArchive`] for the routing graph plus
/// a zero-copy [`LoadedGowinNames`] for vendor naming.
pub struct GowinArchivedDevice {
    pub view: LoadedArchive,
    pub names: LoadedGowinNames,
    family: GowinFamily,
    has_of_to_di: bool,
    pin_to_bel: FxHashMap<String, BelId>,
    dqs_groups: BTreeMap<u32, TileCoord>,
    dqs_pads: FxHashMap<BelId, (u32, bool)>,
    bottom_io_tiles: BTreeSet<TileCoord>,
    diff_iob_true_lvds: FxHashMap<BelId, bool>,
}

/// Bump when the Apycula importer changes what it produces, so `.slmar`
/// caches built by an older importer are rebuilt.
const APYCULA_IMPORTER_REV: &[u8] = b"gowin-apycula-v14-signed-hold";

/// Upstream digest for a cache built from an Apycula `.msgpack.xz` DB: covers
/// the importer revision, the raw DB bytes, and the selected family and part.
pub fn apycula_archive_digest(raw_db: &[u8], family: &str, part: &str) -> u64 {
    let mut key = Vec::with_capacity(
        raw_db.len() + APYCULA_IMPORTER_REV.len() + family.len() + part.len() + 3,
    );
    for chunk in [APYCULA_IMPORTER_REV, raw_db, family.as_bytes()] {
        key.extend_from_slice(chunk);
        key.push(0);
    }
    key.extend_from_slice(part.as_bytes());
    siloom_archive::fnv1a_bytes(&key)
}

impl GowinArchivedDevice {
    /// Path of the vendor-name sidecar (`<archive>.gwnames`) next to a `.slmar` cache.
    pub fn names_path(archive_path: &str) -> String {
        format!("{archive_path}.gwnames")
    }

    /// Open a cached device (`archive_path` plus its `.gwnames` sidecar) built
    /// from the device database whose digest is `upstream_digest`.
    pub fn open(archive_path: &str, upstream_digest: u64) -> Result<Self, GowinError> {
        let view = LoadedArchive::from_file_with_digest(archive_path, upstream_digest)?;
        let names = LoadedGowinNames::from_file(Self::names_path(archive_path))?;
        Self::new(view, names)
    }

    /// Write `device` as a cache (`archive_path` plus `.gwnames` sidecar) and
    /// open it.
    pub fn write_cache(
        device: &GowinDevice,
        upstream_digest: u64,
        archive_path: &str,
    ) -> Result<Self, GowinError> {
        let arch = crate::GowinArch::from_device(device);
        let view = LoadedArchive::write_cache(device, &arch, upstream_digest, archive_path)?;
        let names_bytes = GowinNamesArchive::from_device(device, upstream_digest)?.to_bytes()?;
        siloom_archive::write_file_atomic(Self::names_path(archive_path), &names_bytes)
            .map_err(siloom_archive::ArchiveError::from)?;
        Self::new(view, LoadedGowinNames::from_bytes(&names_bytes)?)
    }

    pub fn new(view: LoadedArchive, names: LoadedGowinNames) -> Result<Self, GowinError> {
        let bad = |m: String| Err(GowinError::Archive(m));
        let root = names.root();
        let family = GowinFamily::from_chip_code(root.family_code.as_str())?;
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
        let sym_str = |s: &rkyv::Archived<u32>| {
            root.strings
                .get(s.to_native() as usize)
                .map_or("", |s| s.as_str())
        };
        let has_of_to_di = derive_has_of_to_di(
            family,
            root.pip_dst_sym
                .iter()
                .zip(root.pip_src_sym.iter())
                .map(|(d, s)| (sym_str(d), sym_str(s))),
        );
        let mut pin_to_bel =
            FxHashMap::with_capacity_and_hasher(root.pin_names.len(), Default::default());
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
        let meta = view.meta();
        let mut dqs_groups = BTreeMap::new();
        for entry in root.dqs_groups.iter() {
            let gid = entry.0.to_native();
            let x = entry.1.to_native();
            let y = entry.2.to_native();
            if x >= meta.width || y >= meta.height {
                return bad(format!(
                    "dqs_group {gid} coord ({x},{y}) out of grid ({}x{})",
                    meta.width, meta.height
                ));
            }
            if dqs_groups.insert(gid, TileCoord { x, y }).is_some() {
                return bad(format!("duplicate dqs_group id {gid}"));
            }
        }
        let mut dqs_pads =
            FxHashMap::with_capacity_and_hasher(root.dqs_pads.len(), Default::default());
        for entry in root.dqs_pads.iter() {
            let bid = entry.0.to_native();
            let gid = entry.1.to_native();
            if (bid as usize) >= view.num_bels() {
                return bad(format!("dqs_pad BelId({bid}) out of range"));
            }
            if !dqs_groups.contains_key(&gid) {
                return bad(format!(
                    "dqs_pad BelId({bid}) references unknown dqs_group {gid}"
                ));
            }
            if dqs_pads.insert(BelId(bid), (gid, entry.2)).is_some() {
                return bad(format!("duplicate dqs_pad BelId({bid})"));
            }
        }
        let mut bottom_io_tiles = BTreeSet::new();
        for entry in root.bottom_io_tiles.iter() {
            let x = entry.0.to_native();
            let y = entry.1.to_native();
            if x >= meta.width || y >= meta.height {
                return bad(format!(
                    "bottom_io_tile ({x},{y}) out of grid ({}x{})",
                    meta.width, meta.height
                ));
            }
            if !bottom_io_tiles.insert(TileCoord { x, y }) {
                return bad(format!("duplicate bottom_io_tile ({x},{y})"));
            }
        }
        let mut diff_iob_true_lvds =
            FxHashMap::with_capacity_and_hasher(root.diff_iob_true_lvds.len(), Default::default());
        for entry in root.diff_iob_true_lvds.iter() {
            let bid = entry.0.to_native();
            if (bid as usize) >= view.num_bels() {
                return bad(format!("diff_iob_true_lvds BelId({bid}) out of range"));
            }
            if diff_iob_true_lvds.insert(BelId(bid), entry.1).is_some() {
                return bad(format!("duplicate diff_iob_true_lvds BelId({bid})"));
            }
        }
        Ok(Self {
            view,
            names,
            family,
            has_of_to_di,
            pin_to_bel,
            dqs_groups,
            dqs_pads,
            bottom_io_tiles,
            diff_iob_true_lvds,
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
    fn wire_tile_classes(&self) -> Option<Vec<u32>> {
        Some(
            self.names
                .root()
                .wire_local_sym
                .iter()
                .map(|s| s.to_native())
                .collect(),
        )
    }
}

impl GowinDb for GowinArchivedDevice {
    fn family_code(&self) -> &str {
        self.names.root().family_code.as_str()
    }
    fn family(&self) -> GowinFamily {
        self.family
    }
    fn has_of_to_di(&self) -> bool {
        self.has_of_to_di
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
    fn pip_parts(&self, pip: PipId) -> Option<(TileCoord, &str, &str)> {
        let root = self.names.root();
        let i = pip.0 as usize;
        let dst = root
            .strings
            .get(root.pip_dst_sym.get(i)?.to_native() as usize)?;
        let src = root
            .strings
            .get(root.pip_src_sym.get(i)?.to_native() as usize)?;
        Some((
            TileCoord {
                x: root.pip_x[i].to_native(),
                y: root.pip_y[i].to_native(),
            },
            dst.as_str(),
            src.as_str(),
        ))
    }
    fn timing(&self) -> &GowinTiming {
        &self.names.timing
    }
    fn dqs_group_tile(&self, group: u32) -> Option<TileCoord> {
        self.dqs_groups.get(&group).copied()
    }
    fn dqs_pad_info(&self, iob_bel: BelId) -> Option<(u32, bool)> {
        self.dqs_pads.get(&iob_bel).copied()
    }
    fn has_dqs_metadata(&self) -> bool {
        !self.dqs_groups.is_empty() && !self.dqs_pads.is_empty()
    }
    fn has_bottom_io_strap(&self, coord: TileCoord) -> bool {
        self.bottom_io_tiles.contains(&coord)
    }
    fn iob_diff_is_true_lvds(&self, iob_bel: BelId) -> Option<bool> {
        self.diff_iob_true_lvds.get(&iob_bel).copied()
    }
    fn has_diff_iob_metadata(&self) -> bool {
        !self.diff_iob_true_lvds.is_empty()
    }
}
