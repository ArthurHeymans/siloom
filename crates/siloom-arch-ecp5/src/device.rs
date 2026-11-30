//! Lattice ECP5 device database (`Ecp5Device`), Project Trellis JSON ingestion,
//! zero-copy `rkyv` archive round-trip (`Ecp5ArchivedDevice`), and synthetic
//! mini-ECP5 fixture (`Ecp5Device::synthetic_mini`).

use crate::arch::Ecp5Timing;
use rkyv::{Archive, Deserialize as RkyvDeserialize, Serialize as RkyvSerialize};
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use siloom_archive::{ChipArchive, LoadedArchive, MappedRkyv, fnv1a_bytes};
use siloom_physdb::{
    BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, FastRouterGraph, PipId, TileCoord, WireId,
};
use std::collections::BTreeMap;
use thiserror::Error;

/// Schema version for [`Ecp5NamesArchive`].
pub const ECP5_NAMES_SCHEMA_VERSION: u32 = 1;
/// Schema version for Siloom's ECP5 chipdb JSON export.
pub const ECP5_CHIPDB_JSON_SCHEMA: u32 = 1;

/// ECP5 speed grade (`-6`, `-7`, `-8`).
#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Serialize,
    Deserialize,
    Archive,
    RkyvSerialize,
    RkyvDeserialize,
)]
#[repr(u8)]
pub enum SpeedGrade {
    Grade6 = 6,
    Grade7 = 7,
    Grade8 = 8,
}

impl SpeedGrade {
    pub fn from_u8(v: u8) -> Result<Self, Ecp5Error> {
        match v {
            6 => Ok(Self::Grade6),
            7 => Ok(Self::Grade7),
            8 => Ok(Self::Grade8),
            other => Err(Ecp5Error::DbParse {
                file: "speed_grade",
                msg: format!("unsupported ECP5 speed grade `{other}` (expected 6, 7, or 8)"),
            }),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Grade6 => "6",
            Self::Grade7 => "7",
            Self::Grade8 => "8",
        }
    }
}

#[derive(Debug, Error)]
pub enum Ecp5Error {
    #[error("ECP5 database parse error in `{file}`: {msg}")]
    DbParse { file: &'static str, msg: String },
    #[error("unknown ECP5 device part `{0}`")]
    UnknownDevice(String),
    #[error("unknown ECP5 package `{package}` for device `{part}`")]
    UnknownPackage { part: String, package: String },
    #[error("unknown package pin `{pin}` for package `{package}`")]
    UnknownPin { pin: String, package: String },
    #[error("LPF parse error at line {line}: {msg}")]
    LpfParse { line: usize, msg: String },
    #[error("ECP5 archive error: {0}")]
    Archive(String),
}

/// Physical configuration tile entry from Trellis `tilegrid.json`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ecp5Tile {
    /// Exact tilegrid key, e.g. `"R5C5:PLC2"` or `"CIB_R1C5:CIB"`.
    pub name: String,
    /// Tile type suffix, e.g. `"PLC2"`, `"PICL0"`, `"MIB_EBR0"`.
    pub tile_type: String,
    /// Routing grid coordinate `(x = col, y = row)`.
    pub coord: TileCoord,
}

/// Physical BEL on an ECP5 device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ecp5Bel {
    pub id: BelId,
    pub kind: String,
    pub name: String,
    pub coord: TileCoord,
    pub z: u16,
    pub pins: BTreeMap<String, WireId>,
    /// Indices into `Ecp5Device::tiles` that receive config settings for this BEL.
    pub cfg_tiles: Vec<u32>,
    /// I/O bank index for `TRELLIS_IO` BELs.
    pub bank: Option<u8>,
}

/// Directed routing PIP (or fixed connection) on an ECP5 device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ecp5Pip {
    pub id: PipId,
    pub src: WireId,
    pub dst: WireId,
    /// Index into `Ecp5Device::tiles` owning this PIP.
    pub tile: u32,
    /// Local source wire name for Trellis `arc: <dst_local> <src_local>`.
    pub src_local: String,
    /// Local sink wire name for Trellis `arc: <dst_local> <src_local>`.
    pub dst_local: String,
    pub delay: DelayPair,
    /// Fixed hardwired connection (never emitted as a configurable `arc:` line).
    pub fixed: bool,
    /// Dedicated global clock-network PIP.
    pub is_clock: bool,
}

/// Check whether a Trellis tilegrid key is the `BANKREF<bank>` (or `BANKREF<bank>A`)
/// tile that owns `BANK.VCCIO` for `bank`.
pub(crate) fn is_bank_ref_tile(tile_name: &str, bank: u8) -> bool {
    let Some((_, ty)) = tile_name.rsplit_once(':') else {
        return false;
    };
    let Some(rest) = ty.strip_prefix("BANKREF") else {
        return false;
    };
    let digit_len = rest.bytes().take_while(u8::is_ascii_digit).count();
    let digits = &rest[..digit_len];
    let suffix = &rest[digit_len..];
    digits.parse::<u8>().ok() == Some(bank) && (suffix.is_empty() || suffix == "A")
}

/// Storage-neutral ECP5 query trait implemented by both [`Ecp5Device`] and
/// [`Ecp5ArchivedDevice`].
pub trait Ecp5Db: DeviceView {
    fn part(&self) -> &str;
    fn package(&self) -> &str;
    fn speed_grade(&self) -> SpeedGrade;
    fn pin_bel(&self, pin: &str) -> Result<BelId, Ecp5Error>;
    fn site_bel(&self, site: &str) -> Option<BelId>;
    fn bel_name(&self, bel: BelId) -> Option<&str>;
    fn bel_cfg_tiles(&self, bel: BelId) -> Vec<&str>;
    fn bel_bank(&self, bel: BelId) -> Option<u8>;
    /// Exact tilegrid key for `BANKREF<bank>` (where Trellis stores `BANK.VCCIO`).
    fn bank_ref_tile(&self, bank: u8) -> Option<&str>;
    /// Exact tilegrid key for the CIB tile at `coord` (where Trellis stores CIB tie-offs).
    fn cib_tile_at(&self, coord: TileCoord) -> Option<&str>;
    fn pip_tile_name(&self, pip: PipId) -> Option<&str>;
    /// Return `(dst_local, src_local)` for Trellis `arc: <sink> <source>`.
    fn pip_arc(&self, pip: PipId) -> Option<(&str, &str)>;
    fn pip_is_fixed(&self, pip: PipId) -> bool;
    fn wire_local_name(&self, wire: WireId) -> Option<&str>;
    fn carry_next(&self, bel: BelId) -> Option<BelId>;
    fn carry_step(&self) -> (i16, i16);
    fn timing(&self) -> &Ecp5Timing;
}

/// Owned in-memory Lattice ECP5 physical device database.
#[derive(Debug, Clone)]
pub struct Ecp5Device {
    pub meta: DeviceMeta,
    pub speed_grade: SpeedGrade,
    pub idcode: u32,
    pub tiles: Vec<Ecp5Tile>,
    pub bels: Vec<Ecp5Bel>,
    pub pin_to_bel: BTreeMap<String, BelId>,
    pub site_to_bel: BTreeMap<String, BelId>,
    pub wire_coords: Vec<TileCoord>,
    pub wire_names: Vec<String>,
    pub wire_downhill: Vec<Vec<PipId>>,
    pub pips: Vec<Ecp5Pip>,
    pub carry_next: FxHashMap<BelId, BelId>,
    pub carry_step: (i16, i16),
    pub timing: Ecp5Timing,
}

// ---------- Trellis & Chipdb JSON deserialization schemas ----------

#[derive(Debug, Deserialize, Serialize)]
struct DevicesJson {
    families: BTreeMap<String, FamilyEntry>,
}

#[derive(Debug, Deserialize, Serialize)]
struct FamilyEntry {
    devices: BTreeMap<String, DeviceEntry>,
}

fn deserialize_idcode<'de, D>(deserializer: D) -> Result<u32, D::Error>
where
    D: serde::Deserializer<'de>,
{
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum IdcodeVal {
        Num(u32),
        Str(String),
    }
    match IdcodeVal::deserialize(deserializer)? {
        IdcodeVal::Num(v) => Ok(v),
        IdcodeVal::Str(s) => {
            let trimmed = s.trim();
            if let Some(hex) = trimmed
                .strip_prefix("0x")
                .or_else(|| trimmed.strip_prefix("0X"))
            {
                u32::from_str_radix(hex, 16).map_err(serde::de::Error::custom)
            } else {
                trimmed.parse::<u32>().map_err(serde::de::Error::custom)
            }
        }
    }
}

fn serialize_idcode<S>(val: &u32, serializer: S) -> Result<S::Ok, S::Error>
where
    S: serde::Serializer,
{
    serializer.serialize_str(&format!("0x{val:08x}"))
}

#[derive(Debug, Deserialize, Serialize)]
struct DeviceEntry {
    max_row: u16,
    max_col: u16,
    #[serde(
        default,
        deserialize_with = "deserialize_idcode",
        serialize_with = "serialize_idcode"
    )]
    idcode: u32,
    #[serde(default)]
    packages: Vec<String>,
}

#[derive(Debug, Deserialize, Serialize)]
struct TilegridEntry {
    #[serde(default)]
    rows: u16,
    #[serde(default)]
    cols: u16,
}

#[derive(Debug, Deserialize, Serialize)]
struct IodbJson {
    packages: BTreeMap<String, BTreeMap<String, IodbPinLoc>>,
    #[serde(default)]
    pio_metadata: Vec<IodbPioMeta>,
}

#[derive(Debug, Deserialize, Serialize)]
struct IodbPinLoc {
    row: u16,
    col: u16,
    pio: String,
}

#[derive(Debug, Deserialize, Serialize)]
struct IodbPioMeta {
    bank: u8,
    row: u16,
    col: u16,
    pio: String,
}

type ChipdbPipRow = (u32, u32, u32, u32, u32, i32, i32, u8);

#[derive(Debug, Deserialize, Serialize)]
struct ChipdbJson {
    schema: u32,
    part: String,
    #[serde(default)]
    trellis_rev: String,
    strings: Vec<String>,
    tiles: Vec<String>,
    /// `[x, y, name_sym]`
    wires: Vec<(u16, u16, u32)>,
    /// `[src_wire, dst_wire, tile_idx, src_local_sym, dst_local_sym, delay_min, delay_max, flags]`
    /// flags: bit 0 = fixed, bit 1 = is_clock.
    pips: Vec<ChipdbPipRow>,
    /// `[x, y, z, kind_sym, name_sym, [[pin_sym, wire_id]], [cfg_tile_idx]]`
    bels: Vec<ChipdbBelEntry>,
}

#[derive(Debug, Deserialize, Serialize)]
struct ChipdbBelEntry {
    x: u16,
    y: u16,
    z: u16,
    kind_sym: u32,
    name_sym: u32,
    pins: Vec<(u32, u32)>,
    cfg_tiles: Vec<u32>,
}

/// Parse `R<row>C<col>` from a Trellis tile name (e.g. `"R5C5:PLC2"` or `"CIB_R1C5:CIB"`).
fn parse_tile_coord_and_type(tile_key: &str) -> Result<(TileCoord, String), Ecp5Error> {
    let (prefix, tile_type) = tile_key.split_once(':').ok_or_else(|| Ecp5Error::DbParse {
        file: "tilegrid.json",
        msg: format!("tile key `{tile_key}` missing `:TYPE` suffix"),
    })?;
    // Find `R<digits>C<digits>` segment in prefix.
    let bytes = prefix.as_bytes();
    let mut found: Option<TileCoord> = None;
    for i in 0..bytes.len() {
        if bytes[i] == b'R' {
            let mut j = i + 1;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                j += 1;
            }
            if j > i + 1 && j < bytes.len() && bytes[j] == b'C' {
                let mut k = j + 1;
                while k < bytes.len() && bytes[k].is_ascii_digit() {
                    k += 1;
                }
                if k > j + 1 {
                    let row: u16 = prefix[i + 1..j].parse().map_err(|_| Ecp5Error::DbParse {
                        file: "tilegrid.json",
                        msg: format!("invalid row in tile `{tile_key}`"),
                    })?;
                    let col: u16 = prefix[j + 1..k].parse().map_err(|_| Ecp5Error::DbParse {
                        file: "tilegrid.json",
                        msg: format!("invalid col in tile `{tile_key}`"),
                    })?;
                    found = Some(TileCoord { x: col, y: row });
                    break;
                }
            }
        }
    }
    let coord = found.ok_or_else(|| Ecp5Error::DbParse {
        file: "tilegrid.json",
        msg: format!("cannot parse R<row>C<col> coordinate from tile `{tile_key}`"),
    })?;
    Ok((coord, tile_type.to_owned()))
}

fn compute_carry_links(
    bels: &[Ecp5Bel],
    wire_downhill: &[Vec<PipId>],
    pips: &[Ecp5Pip],
) -> (FxHashMap<BelId, BelId>, (i16, i16)) {
    let mut cin_wire_to_ccu: FxHashMap<WireId, BelId> = FxHashMap::default();
    for b in bels {
        if b.kind == "CCU2C"
            && let Some(&w) = b.pins.get("CIN")
        {
            cin_wire_to_ccu.insert(w, b.id);
        }
    }
    let mut carry_next: FxHashMap<BelId, BelId> = FxHashMap::default();
    let mut carry_step: (i16, i16) = (1, 0);
    let mut found_step = false;

    for b in bels {
        if b.kind != "CCU2C" {
            continue;
        }
        let Some(&cout_w) = b.pins.get("COUT") else {
            continue;
        };
        if let Some(down) = wire_downhill.get(cout_w.0 as usize) {
            for &pid in down {
                let p = &pips[pid.0 as usize];
                if !p.fixed {
                    continue;
                }
                if let Some(&next_bel) = cin_wire_to_ccu.get(&p.dst) {
                    carry_next.insert(b.id, next_bel);
                    let nb = &bels[next_bel.0 as usize];
                    if !found_step && nb.coord != b.coord {
                        carry_step = (
                            nb.coord.x as i16 - b.coord.x as i16,
                            nb.coord.y as i16 - b.coord.y as i16,
                        );
                        found_step = true;
                    }
                    break;
                }
            }
        }
    }
    (carry_next, carry_step)
}

impl Ecp5Device {
    /// Load an ECP5 device from Project Trellis `devices.json`, `tilegrid.json`,
    /// `iodb.json`, and Siloom's versioned ECP5 chipdb JSON.
    pub fn from_trellis_json(
        devices_json: &str,
        tilegrid_json: &str,
        iodb_json: &str,
        chipdb_json: &str,
        part: &str,
        package: &str,
        speed: SpeedGrade,
    ) -> Result<Self, Ecp5Error> {
        let devices: DevicesJson =
            serde_json::from_str(devices_json).map_err(|e| Ecp5Error::DbParse {
                file: "devices.json",
                msg: e.to_string(),
            })?;
        let ecp5_fam = devices
            .families
            .get("ECP5")
            .ok_or_else(|| Ecp5Error::DbParse {
                file: "devices.json",
                msg: "missing `families.ECP5`".into(),
            })?;
        let dev_entry = ecp5_fam
            .devices
            .get(part)
            .ok_or_else(|| Ecp5Error::UnknownDevice(part.to_owned()))?;
        if !dev_entry.packages.is_empty()
            && !dev_entry
                .packages
                .iter()
                .any(|p| p.eq_ignore_ascii_case(package))
        {
            return Err(Ecp5Error::UnknownPackage {
                part: part.to_owned(),
                package: package.to_owned(),
            });
        }
        let width = dev_entry
            .max_col
            .checked_add(1)
            .ok_or_else(|| Ecp5Error::DbParse {
                file: "devices.json",
                msg: "max_col overflow".into(),
            })?;
        let height = dev_entry
            .max_row
            .checked_add(1)
            .ok_or_else(|| Ecp5Error::DbParse {
                file: "devices.json",
                msg: "max_row overflow".into(),
            })?;

        let tilegrid: BTreeMap<String, TilegridEntry> = serde_json::from_str(tilegrid_json)
            .map_err(|e| Ecp5Error::DbParse {
                file: "tilegrid.json",
                msg: e.to_string(),
            })?;
        for tile_key in tilegrid.keys() {
            let (coord, _) = parse_tile_coord_and_type(tile_key)?;
            if coord.x >= width || coord.y >= height {
                return Err(Ecp5Error::DbParse {
                    file: "tilegrid.json",
                    msg: format!(
                        "tile `{tile_key}` coord ({},{}) outside {width}x{height}",
                        coord.x, coord.y
                    ),
                });
            }
        }

        let iodb: IodbJson = serde_json::from_str(iodb_json).map_err(|e| Ecp5Error::DbParse {
            file: "iodb.json",
            msg: e.to_string(),
        })?;
        let pkg_pins = iodb
            .packages
            .get(package)
            .or_else(|| {
                iodb.packages
                    .iter()
                    .find(|(k, _)| k.eq_ignore_ascii_case(package))
                    .map(|(_, v)| v)
            })
            .ok_or_else(|| Ecp5Error::UnknownPackage {
                part: part.to_owned(),
                package: package.to_owned(),
            })?;

        let mut pio_bank: FxHashMap<(u16, u16, String), u8> = FxHashMap::default();
        for pm in &iodb.pio_metadata {
            pio_bank.insert((pm.col, pm.row, pm.pio.clone()), pm.bank);
        }

        let chipdb: ChipdbJson =
            serde_json::from_str(chipdb_json).map_err(|e| Ecp5Error::DbParse {
                file: "chipdb.json",
                msg: e.to_string(),
            })?;
        if chipdb.schema != ECP5_CHIPDB_JSON_SCHEMA {
            return Err(Ecp5Error::DbParse {
                file: "chipdb.json",
                msg: format!(
                    "unsupported chipdb schema {} (expected {ECP5_CHIPDB_JSON_SCHEMA})",
                    chipdb.schema
                ),
            });
        }
        if chipdb.part != part {
            return Err(Ecp5Error::DbParse {
                file: "chipdb.json",
                msg: format!(
                    "chipdb part `{}` does not match requested part `{part}`",
                    chipdb.part
                ),
            });
        }

        let get_str = |sym: u32| -> Result<&str, Ecp5Error> {
            chipdb
                .strings
                .get(sym as usize)
                .map(String::as_str)
                .ok_or_else(|| Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("string symbol {sym} out of bounds"),
                })
        };

        let mut tiles = Vec::with_capacity(chipdb.tiles.len());
        for tname in &chipdb.tiles {
            if !tilegrid.contains_key(tname) {
                return Err(Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("chipdb tile `{tname}` missing from tilegrid.json"),
                });
            }
            let (coord, tile_type) = parse_tile_coord_and_type(tname)?;
            tiles.push(Ecp5Tile {
                name: tname.clone(),
                tile_type,
                coord,
            });
        }

        let mut wire_coords = Vec::with_capacity(chipdb.wires.len());
        let mut wire_names = Vec::with_capacity(chipdb.wires.len());
        for &(x, y, name_sym) in &chipdb.wires {
            if x >= width || y >= height {
                return Err(Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("wire coord ({x},{y}) outside {width}x{height}"),
                });
            }
            wire_coords.push(TileCoord { x, y });
            wire_names.push(get_str(name_sym)?.to_owned());
        }

        let num_wires = wire_coords.len();
        let mut wire_downhill: Vec<Vec<PipId>> = vec![Vec::new(); num_wires];
        let mut pips = Vec::with_capacity(chipdb.pips.len());
        for (idx, &(src, dst, tile_idx, src_sym, dst_sym, dmin, dmax, flags)) in
            chipdb.pips.iter().enumerate()
        {
            if (src as usize) >= num_wires || (dst as usize) >= num_wires {
                return Err(Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("PIP {idx} wire out of bounds ({src} -> {dst})"),
                });
            }
            if (tile_idx as usize) >= tiles.len() {
                return Err(Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("PIP {idx} tile index {tile_idx} out of bounds"),
                });
            }
            let pid = PipId(idx as u32);
            wire_downhill[src as usize].push(pid);
            pips.push(Ecp5Pip {
                id: pid,
                src: WireId(src),
                dst: WireId(dst),
                tile: tile_idx,
                src_local: get_str(src_sym)?.to_owned(),
                dst_local: get_str(dst_sym)?.to_owned(),
                delay: DelayPair {
                    min: DelayPs(dmin),
                    max: DelayPs(dmax),
                },
                fixed: (flags & 1) != 0,
                is_clock: (flags & 2) != 0,
            });
        }

        let mut bels = Vec::with_capacity(chipdb.bels.len());
        let mut bel_by_loc_name: FxHashMap<(u16, u16, String), BelId> = FxHashMap::default();
        let mut site_to_bel: BTreeMap<String, BelId> = BTreeMap::new();

        for (idx, b) in chipdb.bels.iter().enumerate() {
            if b.x >= width || b.y >= height {
                return Err(Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("BEL {idx} coord ({},{}) outside {width}x{height}", b.x, b.y),
                });
            }
            let kind = get_str(b.kind_sym)?.to_owned();
            let name = get_str(b.name_sym)?.to_owned();
            let mut pins = BTreeMap::new();
            for &(psym, wid) in &b.pins {
                if (wid as usize) >= num_wires {
                    return Err(Ecp5Error::DbParse {
                        file: "chipdb.json",
                        msg: format!("BEL `{name}` pin wire {wid} out of bounds"),
                    });
                }
                pins.insert(get_str(psym)?.to_owned(), WireId(wid));
            }
            for &tidx in &b.cfg_tiles {
                if (tidx as usize) >= tiles.len() {
                    return Err(Ecp5Error::DbParse {
                        file: "chipdb.json",
                        msg: format!("BEL `{name}` cfg_tile {tidx} out of bounds"),
                    });
                }
            }
            let bid = BelId(idx as u32);
            if bel_by_loc_name
                .insert((b.x, b.y, name.clone()), bid)
                .is_some()
            {
                return Err(Ecp5Error::DbParse {
                    file: "chipdb.json",
                    msg: format!("duplicate BEL `{name}` at ({},{})", b.x, b.y),
                });
            }
            let bank = if kind == "TRELLIS_IO" {
                let pio_letter = name.strip_prefix("PIO").unwrap_or(&name).to_owned();
                pio_bank.get(&(b.x, b.y, pio_letter)).copied()
            } else {
                None
            };
            site_to_bel.insert(format!("R{}C{}_{name}", b.y, b.x), bid);
            if matches!(kind.as_str(), "DCCA" | "DP16KD" | "MULT18X18D" | "EHXPLLL") {
                site_to_bel.entry(name.clone()).or_insert(bid);
            }
            bels.push(Ecp5Bel {
                id: bid,
                kind,
                name,
                coord: TileCoord { x: b.x, y: b.y },
                z: b.z,
                pins,
                cfg_tiles: b.cfg_tiles.clone(),
                bank,
            });
        }

        let mut pin_to_bel: BTreeMap<String, BelId> = BTreeMap::new();
        for (pin_name, loc) in pkg_pins {
            let pio_bel_name = if loc.pio.starts_with("PIO") {
                loc.pio.clone()
            } else {
                format!("PIO{}", loc.pio)
            };
            let &bel_id = bel_by_loc_name
                .get(&(loc.col, loc.row, pio_bel_name.clone()))
                .ok_or_else(|| Ecp5Error::DbParse {
                    file: "iodb.json",
                    msg: format!(
                        "package pin `{pin_name}` maps to ({},{},{pio_bel_name}) which has no PIO BEL",
                        loc.col, loc.row
                    ),
                })?;
            pin_to_bel.insert(pin_name.clone(), bel_id);
        }

        let (carry_next, carry_step) = compute_carry_links(&bels, &wire_downhill, &pips);

        Ok(Self {
            meta: DeviceMeta {
                family: "ecp5".into(),
                part: part.to_owned(),
                package: package.to_owned(),
                speed_grade: speed.as_str().to_owned(),
                source_version: if chipdb.trellis_rev.is_empty() {
                    "trellis-json".into()
                } else {
                    chipdb.trellis_rev
                },
                width,
                height,
            },
            speed_grade: speed,
            idcode: dev_entry.idcode,
            tiles,
            bels,
            pin_to_bel,
            site_to_bel,
            wire_coords,
            wire_names,
            wire_downhill,
            pips,
            carry_next,
            carry_step,
            timing: Ecp5Timing::for_speed_grade(speed),
        })
    }

    /// Export this device as a `(devices_json, tilegrid_json, iodb_json, chipdb_json)`
    /// tuple matching [`Self::from_trellis_json`] for round-trip verification.
    pub fn to_trellis_bundle(&self) -> (String, String, String, String) {
        let mut dev_map = BTreeMap::new();
        dev_map.insert(
            self.meta.part.clone(),
            DeviceEntry {
                max_row: self.meta.height.saturating_sub(1),
                max_col: self.meta.width.saturating_sub(1),
                idcode: self.idcode,
                packages: vec![self.meta.package.clone()],
            },
        );
        let mut families = BTreeMap::new();
        families.insert("ECP5".into(), FamilyEntry { devices: dev_map });
        let devices_json = serde_json::to_string_pretty(&DevicesJson { families })
            .expect("DevicesJson serialization cannot fail");

        let mut tg = BTreeMap::new();
        for t in &self.tiles {
            tg.insert(t.name.clone(), TilegridEntry { rows: 16, cols: 16 });
        }
        let tilegrid_json =
            serde_json::to_string_pretty(&tg).expect("tilegrid serialization cannot fail");

        let mut pkg_map = BTreeMap::new();
        for (pin, &bid) in &self.pin_to_bel {
            let b = &self.bels[bid.0 as usize];
            let pio = b.name.strip_prefix("PIO").unwrap_or(&b.name).to_owned();
            pkg_map.insert(
                pin.clone(),
                IodbPinLoc {
                    row: b.coord.y,
                    col: b.coord.x,
                    pio,
                },
            );
        }
        let mut packages = BTreeMap::new();
        packages.insert(self.meta.package.clone(), pkg_map);
        let mut pio_metadata = Vec::new();
        for b in &self.bels {
            if b.kind == "TRELLIS_IO"
                && let Some(bank) = b.bank
            {
                let pio = b.name.strip_prefix("PIO").unwrap_or(&b.name).to_owned();
                pio_metadata.push(IodbPioMeta {
                    bank,
                    row: b.coord.y,
                    col: b.coord.x,
                    pio,
                });
            }
        }
        let iodb_json = serde_json::to_string_pretty(&IodbJson {
            packages,
            pio_metadata,
        })
        .expect("iodb serialization cannot fail");

        let chipdb_json = self.to_chipdb_json();
        (devices_json, tilegrid_json, iodb_json, chipdb_json)
    }

    /// Serialize the routing/BEL graph into Siloom's versioned ECP5 chipdb JSON.
    pub fn to_chipdb_json(&self) -> String {
        let mut strings: Vec<String> = Vec::new();
        let mut sym_map: FxHashMap<String, u32> = FxHashMap::default();
        let mut intern = |s: &str| -> u32 {
            if let Some(&id) = sym_map.get(s) {
                return id;
            }
            let id = strings.len() as u32;
            strings.push(s.to_owned());
            sym_map.insert(s.to_owned(), id);
            id
        };

        let wires: Vec<(u16, u16, u32)> = self
            .wire_coords
            .iter()
            .zip(self.wire_names.iter())
            .map(|(c, n)| (c.x, c.y, intern(n)))
            .collect();

        let pips: Vec<ChipdbPipRow> = self
            .pips
            .iter()
            .map(|p| {
                let flags = u8::from(p.fixed) | (u8::from(p.is_clock) << 1);
                (
                    p.src.0,
                    p.dst.0,
                    p.tile,
                    intern(&p.src_local),
                    intern(&p.dst_local),
                    p.delay.min.0,
                    p.delay.max.0,
                    flags,
                )
            })
            .collect();

        let bels: Vec<ChipdbBelEntry> = self
            .bels
            .iter()
            .map(|b| ChipdbBelEntry {
                x: b.coord.x,
                y: b.coord.y,
                z: b.z,
                kind_sym: intern(&b.kind),
                name_sym: intern(&b.name),
                pins: b.pins.iter().map(|(k, &w)| (intern(k), w.0)).collect(),
                cfg_tiles: b.cfg_tiles.clone(),
            })
            .collect();

        let doc = ChipdbJson {
            schema: ECP5_CHIPDB_JSON_SCHEMA,
            part: self.meta.part.clone(),
            trellis_rev: self.meta.source_version.clone(),
            strings,
            tiles: self.tiles.iter().map(|t| t.name.clone()).collect(),
            wires,
            pips,
            bels,
        };
        serde_json::to_string(&doc).expect("ChipdbJson serialization cannot fail")
    }

    /// Serialize this device into a `(graph_archive_bytes, names_archive_bytes)` pair
    /// backed by [`siloom_archive::ChipArchive`] and [`Ecp5NamesArchive`].
    pub fn to_archive_bundle(&self) -> Result<(Vec<u8>, Vec<u8>), Ecp5Error> {
        let chipdb_digest = fnv1a_bytes(self.to_chipdb_json().as_bytes());
        let graph = ChipArchive::from_device_view(self, chipdb_digest);
        let graph_bytes = graph
            .to_bytes()
            .map_err(|e| Ecp5Error::Archive(e.to_string()))?;

        let names = Ecp5NamesArchive::from_device(self, chipdb_digest);
        let names_bytes = names.to_bytes()?;
        Ok((graph_bytes, names_bytes))
    }

    /// Build a realistic synthetic 6×5 mini-ECP5 device (`LFE5U-MINI` / `TEST16`)
    /// with 12 PLC2 tiles (96 LUT4 + 96 FF + 48 CCU2C), 12 bonded PIOs (`L1..L6`,
    /// `R1..R6`), a `DCCA` global clock spine, `DP16KD`, `MULT18X18D`, and `EHXPLLL`.
    pub fn synthetic_mini() -> Self {
        const W: u16 = 6;
        const H: u16 = 5;
        const TRACKS: usize = 12;

        let mut tiles: Vec<Ecp5Tile> = Vec::new();
        let mut tile_idx_by_name: FxHashMap<String, u32> = FxHashMap::default();
        let mut add_tile = |name: String, tile_type: &str, x: u16, y: u16| -> u32 {
            if let Some(&id) = tile_idx_by_name.get(&name) {
                return id;
            }
            let id = tiles.len() as u32;
            tile_idx_by_name.insert(name.clone(), id);
            tiles.push(Ecp5Tile {
                name,
                tile_type: tile_type.to_owned(),
                coord: TileCoord { x, y },
            });
            id
        };

        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_names: Vec<String> = Vec::new();
        let mut add_wire = |name: String, x: u16, y: u16| -> WireId {
            let id = WireId(wire_coords.len() as u32);
            wire_coords.push(TileCoord { x, y });
            wire_names.push(name);
            id
        };

        let mut pips: Vec<Ecp5Pip> = Vec::new();
        let mut add_pip = |src: WireId,
                           dst: WireId,
                           tile: u32,
                           src_local: String,
                           dst_local: String,
                           min_ps: i32,
                           max_ps: i32,
                           fixed: bool,
                           is_clock: bool| {
            let id = PipId(pips.len() as u32);
            pips.push(Ecp5Pip {
                id,
                src,
                dst,
                tile,
                src_local,
                dst_local,
                delay: DelayPair {
                    min: DelayPs(min_ps),
                    max: DelayPs(max_ps),
                },
                fixed,
                is_clock,
            });
        };

        // 1. Create per-tile routing tracks & tile entries across the 6×5 grid.
        let mut tile_tracks: FxHashMap<(u16, u16), [WireId; TRACKS]> = FxHashMap::default();
        let mut cib_tile: FxHashMap<(u16, u16), u32> = FxHashMap::default();
        for y in 0..H {
            for x in 0..W {
                let ctid = add_tile(format!("CIB_R{y}C{x}:CIB"), "CIB", x, y);
                cib_tile.insert((x, y), ctid);
                let mut tr = [WireId(0); TRACKS];
                for (t, slot) in tr.iter_mut().enumerate() {
                    *slot = add_wire(format!("H02E{t:04}"), x, y);
                }
                tile_tracks.insert((x, y), tr);
            }
        }

        // Connect neighboring tile tracks (N/S/E/W) with realistic ECP5 span-2 delays.
        for y in 0..H {
            for x in 0..W {
                let src_tr = tile_tracks[&(x, y)];
                let tid = cib_tile[&(x, y)];
                for (dir_i, (dx, dy, tag)) in [
                    (1i32, 0i32, "E1"),
                    (-1, 0, "W1"),
                    (0, 1, "S1"),
                    (0, -1, "N1"),
                ]
                .into_iter()
                .enumerate()
                {
                    let nx = x as i32 + dx;
                    let ny = y as i32 + dy;
                    if nx >= 0 && ny >= 0 && nx < W as i32 && ny < H as i32 {
                        let dst_tr = tile_tracks[&(nx as u16, ny as u16)];
                        let dtid = cib_tile[&(nx as u16, ny as u16)];
                        for (t, &sw) in src_tr.iter().enumerate() {
                            let dt = (t + dir_i) % TRACKS;
                            add_pip(
                                sw,
                                dst_tr[dt],
                                dtid,
                                format!("{tag}_H02E{t:04}"),
                                format!("H02E{dt:04}"),
                                180,
                                220,
                                false,
                                false,
                            );
                            // Also allow straight track hop for low-congestion routing.
                            if dt != t {
                                add_pip(
                                    sw,
                                    dst_tr[t],
                                    tid,
                                    format!("H02E{t:04}"),
                                    format!("{tag}_H02E{t:04}"),
                                    180,
                                    220,
                                    false,
                                    false,
                                );
                            }
                        }
                    }
                }
            }
        }

        let mut bels: Vec<Ecp5Bel> = Vec::new();
        let mut pin_to_bel: BTreeMap<String, BelId> = BTreeMap::new();
        let mut site_to_bel: BTreeMap<String, BelId> = BTreeMap::new();

        // 2. Global clock spine driven by DCCA at (2, 0).
        let dcca_tile = add_tile("R0C2:TMID_0".into(), "TMID_0", 2, 0);
        let dcca_clki = add_wire("JCLKI_DCCA0".into(), 2, 0);
        let dcca_ce = add_wire("JCE_DCCA0".into(), 2, 0);
        let dcca_clko = add_wire("G_HPBX0000".into(), 2, 0);
        for (t, &tr_w) in tile_tracks[&(2, 0)].iter().enumerate() {
            add_pip(
                tr_w,
                dcca_clki,
                dcca_tile,
                format!("H02E{t:04}"),
                "JCLKI_DCCA0".into(),
                110,
                140,
                false,
                false,
            );
            add_pip(
                tr_w,
                dcca_ce,
                dcca_tile,
                format!("H02E{t:04}"),
                "JCE_DCCA0".into(),
                110,
                140,
                false,
                false,
            );
        }
        let dcca_bel_id = BelId(bels.len() as u32);
        let mut dcca_pins = BTreeMap::new();
        dcca_pins.insert("CLKI".into(), dcca_clki);
        dcca_pins.insert("CE".into(), dcca_ce);
        dcca_pins.insert("CLKO".into(), dcca_clko);
        bels.push(Ecp5Bel {
            id: dcca_bel_id,
            kind: "DCCA".into(),
            name: "TDCC0".into(),
            coord: TileCoord { x: 2, y: 0 },
            z: 0,
            pins: dcca_pins,
            cfg_tiles: vec![dcca_tile],
            bank: None,
        });
        site_to_bel.insert("R0C2_TDCC0".into(), dcca_bel_id);
        site_to_bel.insert("TDCC0".into(), dcca_bel_id);

        // Bank reference tiles for BANK.VCCIO (left bank 6, right bank 2 using `BANKREF2A` variant).
        add_tile("R0C0:BANKREF6".into(), "BANKREF6", 0, 0);
        add_tile("MIB_R0C5:BANKREF2A".into(), "BANKREF2A", 5, 0);

        // 3. PLC2 logic tiles in columns 1..=4, rows 1..=3.
        let mut plc_fci0: FxHashMap<(u16, u16), WireId> = FxHashMap::default();
        let mut plc_fco3: FxHashMap<(u16, u16), (WireId, u32)> = FxHashMap::default();

        for y in 1..=3u16 {
            for x in 1..=4u16 {
                let plc_tid = add_tile(format!("R{y}C{x}:PLC2"), "PLC2", x, y);
                let tracks = tile_tracks[&(x, y)];

                // Tile-level CLK0/CLK1 and LSR0/LSR1.
                let clk_lines = [add_wire("CLK0".into(), x, y), add_wire("CLK1".into(), x, y)];
                let lsr_lines = [add_wire("LSR0".into(), x, y), add_wire("LSR1".into(), x, y)];
                for (ci, &cw) in clk_lines.iter().enumerate() {
                    // Dedicated global clock PIP from DCCA spine.
                    add_pip(
                        dcca_clko,
                        cw,
                        plc_tid,
                        "G_HPBX0000".into(),
                        format!("CLK{ci}"),
                        60,
                        80,
                        false,
                        true,
                    );
                    // Fabric fallback PIPs so non-DCCA clocks can still route.
                    for (t, &tw) in tracks.iter().enumerate() {
                        add_pip(
                            tw,
                            cw,
                            plc_tid,
                            format!("H02E{t:04}"),
                            format!("CLK{ci}"),
                            120,
                            150,
                            false,
                            false,
                        );
                    }
                }
                for (li, &lw) in lsr_lines.iter().enumerate() {
                    for (t, &tw) in tracks.iter().enumerate() {
                        add_pip(
                            tw,
                            lw,
                            plc_tid,
                            format!("H02E{t:04}"),
                            format!("LSR{li}"),
                            120,
                            150,
                            false,
                            false,
                        );
                    }
                }

                let mut prev_fco: Option<WireId> = None;
                for s in 0..4u16 {
                    let muxclk = add_wire(format!("MUXCLK{s}"), x, y);
                    let clk_slice = add_wire(format!("CLK{s}_SLICE"), x, y);
                    for (ci, &cw) in clk_lines.iter().enumerate() {
                        add_pip(
                            cw,
                            muxclk,
                            plc_tid,
                            format!("CLK{ci}"),
                            format!("MUXCLK{s}"),
                            30,
                            40,
                            false,
                            true,
                        );
                    }
                    add_pip(
                        muxclk,
                        clk_slice,
                        plc_tid,
                        format!("MUXCLK{s}"),
                        format!("CLK{s}_SLICE"),
                        0,
                        0,
                        true,
                        true,
                    );

                    let muxlsr = add_wire(format!("MUXLSR{s}"), x, y);
                    let lsr_slice = add_wire(format!("LSR{s}_SLICE"), x, y);
                    for (li, &lw) in lsr_lines.iter().enumerate() {
                        add_pip(
                            lw,
                            muxlsr,
                            plc_tid,
                            format!("LSR{li}"),
                            format!("MUXLSR{s}"),
                            30,
                            40,
                            false,
                            false,
                        );
                    }
                    add_pip(
                        muxlsr,
                        lsr_slice,
                        plc_tid,
                        format!("MUXLSR{s}"),
                        format!("LSR{s}_SLICE"),
                        0,
                        0,
                        true,
                        false,
                    );

                    let ce_slice = add_wire(format!("CE{s}_SLICE"), x, y);
                    for (t, &tw) in tracks.iter().enumerate() {
                        add_pip(
                            tw,
                            ce_slice,
                            plc_tid,
                            format!("H02E{t:04}"),
                            format!("CE{s}_SLICE"),
                            110,
                            140,
                            false,
                            false,
                        );
                    }

                    let slice_letter = (b'A' + s as u8) as char;
                    let mut ccu_pins: BTreeMap<String, WireId> = BTreeMap::new();

                    for l in 0..2u16 {
                        let lc = s * 2 + l;
                        let mut comb_pins = BTreeMap::new();
                        for pin in ["A", "B", "C", "D"] {
                            let w = add_wire(format!("{pin}{lc}_SLICE"), x, y);
                            for (t, &tw) in tracks.iter().enumerate() {
                                add_pip(
                                    tw,
                                    w,
                                    plc_tid,
                                    format!("H02E{t:04}"),
                                    format!("{pin}{lc}"),
                                    110,
                                    140,
                                    false,
                                    false,
                                );
                            }
                            comb_pins.insert(pin.to_owned(), w);
                            ccu_pins.insert(format!("{pin}{l}"), w);
                        }
                        let m_w = add_wire(format!("M{lc}_SLICE"), x, y);
                        for (t, &tw) in tracks.iter().enumerate() {
                            add_pip(
                                tw,
                                m_w,
                                plc_tid,
                                format!("H02E{t:04}"),
                                format!("M{lc}"),
                                110,
                                140,
                                false,
                                false,
                            );
                        }
                        let f_w = add_wire(format!("F{lc}"), x, y);
                        for (t, &tw) in tracks.iter().enumerate() {
                            add_pip(
                                f_w,
                                tw,
                                plc_tid,
                                format!("F{lc}"),
                                format!("H02E{t:04}"),
                                90,
                                120,
                                false,
                                false,
                            );
                        }
                        comb_pins.insert("M".into(), m_w);
                        comb_pins.insert("F".into(), f_w);
                        ccu_pins.insert(format!("S{l}"), f_w);

                        // TRELLIS_COMB BEL at z = lc * 4
                        let comb_id = BelId(bels.len() as u32);
                        let comb_name = format!("SLICE{slice_letter}.K{l}");
                        site_to_bel.insert(format!("R{y}C{x}_{comb_name}"), comb_id);
                        bels.push(Ecp5Bel {
                            id: comb_id,
                            kind: "TRELLIS_COMB".into(),
                            name: comb_name,
                            coord: TileCoord { x, y },
                            z: lc * 4,
                            pins: comb_pins,
                            cfg_tiles: vec![plc_tid],
                            bank: None,
                        });

                        // Fixed F{lc} -> DI{lc}_SLICE connection for LUT+FF packing.
                        let di_w = add_wire(format!("DI{lc}_SLICE"), x, y);
                        add_pip(
                            f_w,
                            di_w,
                            plc_tid,
                            format!("F{lc}"),
                            format!("DI{lc}_SLICE"),
                            0,
                            0,
                            true,
                            false,
                        );
                        let q_w = add_wire(format!("Q{lc}"), x, y);
                        for (t, &tw) in tracks.iter().enumerate() {
                            add_pip(
                                q_w,
                                tw,
                                plc_tid,
                                format!("Q{lc}"),
                                format!("H02E{t:04}"),
                                90,
                                120,
                                false,
                                false,
                            );
                        }
                        let mut ff_pins = BTreeMap::new();
                        ff_pins.insert("DI".into(), di_w);
                        ff_pins.insert("M".into(), m_w);
                        ff_pins.insert("CLK".into(), clk_slice);
                        ff_pins.insert("LSR".into(), lsr_slice);
                        ff_pins.insert("CE".into(), ce_slice);
                        ff_pins.insert("Q".into(), q_w);

                        // TRELLIS_FF BEL at z = lc * 4 + 1
                        let ff_id = BelId(bels.len() as u32);
                        let ff_name = format!("SLICE{slice_letter}.REG{l}");
                        site_to_bel.insert(format!("R{y}C{x}_{ff_name}"), ff_id);
                        bels.push(Ecp5Bel {
                            id: ff_id,
                            kind: "TRELLIS_FF".into(),
                            name: ff_name,
                            coord: TileCoord { x, y },
                            z: lc * 4 + 1,
                            pins: ff_pins,
                            cfg_tiles: vec![plc_tid],
                            bank: None,
                        });
                    }

                    // Dedicated carry wires for CCU2C at slice `s` (z = s * 8 + 3).
                    let fci = add_wire(format!("FCI{slice_letter}_SLICE"), x, y);
                    let fco = add_wire(format!("FCO{slice_letter}_SLICE"), x, y);
                    if s == 0 {
                        plc_fci0.insert((x, y), fci);
                    }
                    if let Some(pfco) = prev_fco {
                        add_pip(
                            pfco,
                            fci,
                            plc_tid,
                            format!("FCO{}_SLICE", (b'A' + (s - 1) as u8) as char),
                            format!("FCI{slice_letter}_SLICE"),
                            0,
                            0,
                            true,
                            false,
                        );
                    }
                    prev_fco = Some(fco);
                    if s == 3 {
                        plc_fco3.insert((x, y), (fco, plc_tid));
                    }

                    ccu_pins.insert("CIN".into(), fci);
                    ccu_pins.insert("COUT".into(), fco);

                    let ccu_id = BelId(bels.len() as u32);
                    let ccu_name = format!("SLICE{slice_letter}.CCU2");
                    site_to_bel.insert(format!("R{y}C{x}_{ccu_name}"), ccu_id);
                    bels.push(Ecp5Bel {
                        id: ccu_id,
                        kind: "CCU2C".into(),
                        name: ccu_name,
                        coord: TileCoord { x, y },
                        z: s * 8 + 3,
                        pins: ccu_pins,
                        cfg_tiles: vec![plc_tid],
                        bank: None,
                    });
                }
            }
        }

        // Connect inter-tile eastbound carry chains: (x, y) slice D FCO -> (x+1, y) slice A FCI.
        for y in 1..=3u16 {
            for x in 1..=3u16 {
                let (fco3, plc_tid) = plc_fco3[&(x, y)];
                let fci0_east = plc_fci0[&(x + 1, y)];
                add_pip(
                    fco3,
                    fci0_east,
                    plc_tid,
                    "FCOD_SLICE".into(),
                    "E1_FCIA_SLICE".into(),
                    0,
                    0,
                    true,
                    false,
                );
            }
        }

        // 4. Edge PIO tiles: Left column x=0 (L1..L6, bank 6) and Right column x=5 (R1..R6, bank 2).
        for (col_idx, (x, side, pic_ty, pio_ty, bank)) in [
            (0u16, "L", "PICL0", "PIOL0", 6u8),
            (5u16, "R", "PICR0", "PIOR0", 2u8),
        ]
        .into_iter()
        .enumerate()
        {
            let _ = col_idx;
            let mut pin_num = 1u16;
            for y in 1..=3u16 {
                let pic_tid = add_tile(format!("R{y}C{x}:{pic_ty}"), pic_ty, x, y);
                let pio_tid = add_tile(format!("R{y}C{x}:{pio_ty}"), pio_ty, x, y);
                let tracks = tile_tracks[&(x, y)];

                for z in 0..2u16 {
                    let letter = (b'A' + z as u8) as char;
                    let pad_do = add_wire(format!("PADDO{letter}"), x, y);
                    let pad_dt = add_wire(format!("PADDT{letter}_PIO"), x, y);
                    let jpad_dt = add_wire(format!("JPADDT{letter}"), x, y);
                    let adj_x = if x == 0 { 1 } else { W - 2 };
                    let cib_jb = add_wire(format!("JB{z}"), adj_x, y);
                    let pad_di = add_wire(format!("PADDI{letter}"), x, y);

                    // Real ECP5 tristate path: CIB JB{z} (at adjacent CIB col) -> JPADDT{letter} -> PADDT{letter}_PIO.
                    add_pip(
                        cib_jb,
                        jpad_dt,
                        pic_tid,
                        format!("JB{z}"),
                        format!("JPADDT{letter}"),
                        0,
                        0,
                        true,
                        false,
                    );
                    add_pip(
                        jpad_dt,
                        pad_dt,
                        pic_tid,
                        format!("JPADDT{letter}"),
                        format!("PADDT{letter}_PIO"),
                        0,
                        0,
                        true,
                        false,
                    );

                    for (t, &tw) in tracks.iter().enumerate() {
                        add_pip(
                            tw,
                            pad_do,
                            pic_tid,
                            format!("H02E{t:04}"),
                            format!("PADDO{letter}"),
                            120,
                            160,
                            false,
                            false,
                        );
                        add_pip(
                            tw,
                            cib_jb,
                            cib_tile[&(adj_x, y)],
                            format!("H02E{t:04}"),
                            format!("JB{z}"),
                            120,
                            160,
                            false,
                            false,
                        );
                        add_pip(
                            pad_di,
                            tw,
                            pic_tid,
                            format!("PADDI{letter}"),
                            format!("H02E{t:04}"),
                            120,
                            160,
                            false,
                            false,
                        );
                    }

                    let mut io_pins = BTreeMap::new();
                    io_pins.insert("I".into(), pad_do);
                    io_pins.insert("T".into(), pad_dt);
                    io_pins.insert("O".into(), pad_di);

                    let bel_id = BelId(bels.len() as u32);
                    let bel_name = format!("PIO{letter}");
                    let pkg_pin = format!("{side}{pin_num}");
                    pin_num += 1;

                    pin_to_bel.insert(pkg_pin, bel_id);
                    site_to_bel.insert(format!("R{y}C{x}_{bel_name}"), bel_id);
                    bels.push(Ecp5Bel {
                        id: bel_id,
                        kind: "TRELLIS_IO".into(),
                        name: bel_name,
                        coord: TileCoord { x, y },
                        z,
                        pins: io_pins,
                        cfg_tiles: vec![pio_tid, pic_tid],
                        bank: Some(bank),
                    });
                }
            }
        }

        // 5. Hard blocks in row y = 4: DP16KD at (1,4), MULT18X18D at (3,4), EHXPLLL at (4,4).
        {
            // DP16KD (BRAM) with multi-tile cfg_tiles.
            let ebr0_tid = add_tile("MIB_R4C1:MIB_EBR0".into(), "MIB_EBR0", 1, 4);
            let ebr1_tid = add_tile("MIB_R4C2:MIB_EBR1".into(), "MIB_EBR1", 2, 4);
            let tracks = tile_tracks[&(1, 4)];
            let mut ebr_pins = BTreeMap::new();
            for p in [
                "CLKA", "CLKB", "CEA", "CEB", "OCEA", "OCEB", "WEA", "WEB", "RSTA", "RSTB", "DIA0",
                "DIA1", "ADA0", "ADA1", "DIB0", "DIB1", "ADB0", "ADB1",
            ] {
                let w = add_wire(format!("J{p}_EBR0"), 1, 4);
                if matches!(p, "CLKA" | "CLKB") {
                    add_pip(
                        dcca_clko,
                        w,
                        ebr0_tid,
                        "G_HPBX0000".into(),
                        format!("J{p}_EBR0"),
                        70,
                        95,
                        false,
                        true,
                    );
                }
                for (t, &tw) in tracks.iter().enumerate() {
                    add_pip(
                        tw,
                        w,
                        ebr0_tid,
                        format!("H02E{t:04}"),
                        format!("J{p}_EBR0"),
                        130,
                        170,
                        false,
                        false,
                    );
                }
                ebr_pins.insert(p.to_owned(), w);
            }
            for p in ["DOA0", "DOA1", "DOB0", "DOB1"] {
                let w = add_wire(format!("J{p}_EBR0"), 1, 4);
                for (t, &tw) in tracks.iter().enumerate() {
                    add_pip(
                        w,
                        tw,
                        ebr0_tid,
                        format!("J{p}_EBR0"),
                        format!("H02E{t:04}"),
                        130,
                        170,
                        false,
                        false,
                    );
                }
                ebr_pins.insert(p.to_owned(), w);
            }
            let ebr_id = BelId(bels.len() as u32);
            site_to_bel.insert("R4C1_EBR0".into(), ebr_id);
            site_to_bel.insert("EBR0".into(), ebr_id);
            bels.push(Ecp5Bel {
                id: ebr_id,
                kind: "DP16KD".into(),
                name: "EBR0".into(),
                coord: TileCoord { x: 1, y: 4 },
                z: 0,
                pins: ebr_pins,
                cfg_tiles: vec![ebr0_tid, ebr1_tid],
                bank: None,
            });
        }

        {
            // MULT18X18D (DSP) at (3, 4).
            let dsp_tid = add_tile("MIB_R4C3:DSP0".into(), "DSP0", 3, 4);
            let tracks = tile_tracks[&(3, 4)];
            let mut dsp_pins = BTreeMap::new();
            for p in ["CLK0", "CE0", "RST0", "A0", "A1", "B0", "B1"] {
                let w = add_wire(format!("J{p}_MULT0"), 3, 4);
                if p == "CLK0" {
                    add_pip(
                        dcca_clko,
                        w,
                        dsp_tid,
                        "G_HPBX0000".into(),
                        format!("J{p}_MULT0"),
                        70,
                        95,
                        false,
                        true,
                    );
                }
                for (t, &tw) in tracks.iter().enumerate() {
                    add_pip(
                        tw,
                        w,
                        dsp_tid,
                        format!("H02E{t:04}"),
                        format!("J{p}_MULT0"),
                        130,
                        170,
                        false,
                        false,
                    );
                }
                dsp_pins.insert(p.to_owned(), w);
            }
            for p in ["P0", "P1"] {
                let w = add_wire(format!("J{p}_MULT0"), 3, 4);
                for (t, &tw) in tracks.iter().enumerate() {
                    add_pip(
                        w,
                        tw,
                        dsp_tid,
                        format!("J{p}_MULT0"),
                        format!("H02E{t:04}"),
                        130,
                        170,
                        false,
                        false,
                    );
                }
                dsp_pins.insert(p.to_owned(), w);
            }
            let dsp_id = BelId(bels.len() as u32);
            site_to_bel.insert("R4C3_MULT0".into(), dsp_id);
            site_to_bel.insert("MULT0".into(), dsp_id);
            bels.push(Ecp5Bel {
                id: dsp_id,
                kind: "MULT18X18D".into(),
                name: "MULT0".into(),
                coord: TileCoord { x: 3, y: 4 },
                z: 0,
                pins: dsp_pins,
                cfg_tiles: vec![dsp_tid],
                bank: None,
            });
        }

        {
            // EHXPLLL (PLL) at (4, 4).
            let pll_tid = add_tile("R4C4:PLL0_LR".into(), "PLL0_LR", 4, 4);
            let tracks = tile_tracks[&(4, 4)];
            let mut pll_pins = BTreeMap::new();
            for p in ["CLKI", "CLKFB", "RST"] {
                let w = add_wire(format!("J{p}_PLL0"), 4, 4);
                for (t, &tw) in tracks.iter().enumerate() {
                    add_pip(
                        tw,
                        w,
                        pll_tid,
                        format!("H02E{t:04}"),
                        format!("J{p}_PLL0"),
                        120,
                        160,
                        false,
                        false,
                    );
                }
                pll_pins.insert(p.to_owned(), w);
            }
            for p in ["CLKOP", "CLKOS", "LOCK"] {
                let w = add_wire(format!("J{p}_PLL0"), 4, 4);
                for (t, &tw) in tracks.iter().enumerate() {
                    add_pip(
                        w,
                        tw,
                        pll_tid,
                        format!("J{p}_PLL0"),
                        format!("H02E{t:04}"),
                        120,
                        160,
                        false,
                        p != "LOCK",
                    );
                }
                pll_pins.insert(p.to_owned(), w);
            }
            let pll_id = BelId(bels.len() as u32);
            site_to_bel.insert("R4C4_PLL0".into(), pll_id);
            site_to_bel.insert("PLL0".into(), pll_id);
            bels.push(Ecp5Bel {
                id: pll_id,
                kind: "EHXPLLL".into(),
                name: "PLL0".into(),
                coord: TileCoord { x: 4, y: 4 },
                z: 0,
                pins: pll_pins,
                cfg_tiles: vec![pll_tid],
                bank: None,
            });
        }

        let mut wire_downhill: Vec<Vec<PipId>> = vec![Vec::new(); wire_coords.len()];
        for p in &pips {
            wire_downhill[p.src.0 as usize].push(p.id);
        }

        let (carry_next, carry_step) = compute_carry_links(&bels, &wire_downhill, &pips);

        Self {
            meta: DeviceMeta {
                family: "ecp5".into(),
                part: "LFE5U-MINI".into(),
                package: "TEST16".into(),
                speed_grade: SpeedGrade::Grade6.as_str().to_owned(),
                source_version: "synthetic-mini-ecp5".into(),
                width: W,
                height: H,
            },
            speed_grade: SpeedGrade::Grade6,
            idcode: 0x4111_1043,
            tiles,
            bels,
            pin_to_bel,
            site_to_bel,
            wire_coords,
            wire_names,
            wire_downhill,
            pips,
            carry_next,
            carry_step,
            timing: Ecp5Timing::for_speed_grade(SpeedGrade::Grade6),
        }
    }
}

impl DeviceView for Ecp5Device {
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

impl Ecp5Db for Ecp5Device {
    fn part(&self) -> &str {
        &self.meta.part
    }
    fn package(&self) -> &str {
        &self.meta.package
    }
    fn speed_grade(&self) -> SpeedGrade {
        self.speed_grade
    }
    fn pin_bel(&self, pin: &str) -> Result<BelId, Ecp5Error> {
        self.pin_to_bel
            .get(pin)
            .copied()
            .ok_or_else(|| Ecp5Error::UnknownPin {
                pin: pin.to_owned(),
                package: self.meta.package.clone(),
            })
    }
    fn site_bel(&self, site: &str) -> Option<BelId> {
        self.site_to_bel.get(site).copied()
    }
    fn bel_name(&self, bel: BelId) -> Option<&str> {
        self.bels.get(bel.0 as usize).map(|b| b.name.as_str())
    }
    fn bel_cfg_tiles(&self, bel: BelId) -> Vec<&str> {
        self.bels
            .get(bel.0 as usize)
            .map(|b| {
                b.cfg_tiles
                    .iter()
                    .map(|&ti| self.tiles[ti as usize].name.as_str())
                    .collect()
            })
            .unwrap_or_default()
    }
    fn bel_bank(&self, bel: BelId) -> Option<u8> {
        self.bels.get(bel.0 as usize).and_then(|b| b.bank)
    }
    fn bank_ref_tile(&self, bank: u8) -> Option<&str> {
        self.tiles
            .iter()
            .find(|t| is_bank_ref_tile(&t.name, bank))
            .map(|t| t.name.as_str())
    }
    fn cib_tile_at(&self, coord: TileCoord) -> Option<&str> {
        let prefix = format!("CIB_R{}C{}:", coord.y, coord.x);
        self.tiles
            .iter()
            .find(|t| t.name.starts_with(&prefix))
            .map(|t| t.name.as_str())
    }
    fn pip_tile_name(&self, pip: PipId) -> Option<&str> {
        self.pips
            .get(pip.0 as usize)
            .map(|p| self.tiles[p.tile as usize].name.as_str())
    }
    fn pip_arc(&self, pip: PipId) -> Option<(&str, &str)> {
        self.pips
            .get(pip.0 as usize)
            .map(|p| (p.dst_local.as_str(), p.src_local.as_str()))
    }
    fn pip_is_fixed(&self, pip: PipId) -> bool {
        self.pips.get(pip.0 as usize).is_some_and(|p| p.fixed)
    }
    fn wire_local_name(&self, wire: WireId) -> Option<&str> {
        self.wire_names.get(wire.0 as usize).map(String::as_str)
    }
    fn carry_next(&self, bel: BelId) -> Option<BelId> {
        self.carry_next.get(&bel).copied()
    }
    fn carry_step(&self) -> (i16, i16) {
        self.carry_step
    }
    fn timing(&self) -> &Ecp5Timing {
        &self.timing
    }
}

// ---------- Zero-copy rkyv sidecar archive ----------

/// Zero-copy `rkyv` sidecar storing ECP5-specific names, tile mappings, pins,
/// carry links, and timing paired with a [`siloom_archive::ChipArchive`].
#[derive(Debug, Clone, Archive, RkyvSerialize, RkyvDeserialize)]
pub struct Ecp5NamesArchive {
    pub schema_version: u32,
    pub upstream_digest: u64,
    pub part: String,
    pub package: String,
    pub speed_grade: u8,
    pub carry_step_x: i16,
    pub carry_step_y: i16,
    pub timing: Ecp5Timing,
    pub tile_names: Vec<String>,
    pub bel_names: Vec<String>,
    pub bel_banks: Vec<u8>, // u8::MAX = None
    pub bel_cfg_tile_offsets: Vec<u32>,
    pub bel_cfg_tiles: Vec<u32>,
    pub wire_names: Vec<String>,
    pub pip_tiles: Vec<u32>,
    pub pip_src_locals: Vec<String>,
    pub pip_dst_locals: Vec<String>,
    pub pip_fixed: Vec<u8>,
    pub pin_names: Vec<String>,
    pub pin_bels: Vec<u32>,
    pub site_names: Vec<String>,
    pub site_bels: Vec<u32>,
    pub carry_src_bels: Vec<u32>,
    pub carry_dst_bels: Vec<u32>,
}

impl Ecp5NamesArchive {
    pub fn from_device(dev: &Ecp5Device, upstream_digest: u64) -> Self {
        let mut bel_cfg_tile_offsets = Vec::with_capacity(dev.bels.len() + 1);
        let mut bel_cfg_tiles = Vec::new();
        bel_cfg_tile_offsets.push(0);
        for b in &dev.bels {
            bel_cfg_tiles.extend_from_slice(&b.cfg_tiles);
            bel_cfg_tile_offsets.push(bel_cfg_tiles.len() as u32);
        }

        let mut carry_pairs: Vec<(u32, u32)> =
            dev.carry_next.iter().map(|(&s, &d)| (s.0, d.0)).collect();
        carry_pairs.sort_unstable();

        Self {
            schema_version: ECP5_NAMES_SCHEMA_VERSION,
            upstream_digest,
            part: dev.meta.part.clone(),
            package: dev.meta.package.clone(),
            speed_grade: dev.speed_grade as u8,
            carry_step_x: dev.carry_step.0,
            carry_step_y: dev.carry_step.1,
            timing: dev.timing.clone(),
            tile_names: dev.tiles.iter().map(|t| t.name.clone()).collect(),
            bel_names: dev.bels.iter().map(|b| b.name.clone()).collect(),
            bel_banks: dev.bels.iter().map(|b| b.bank.unwrap_or(u8::MAX)).collect(),
            bel_cfg_tile_offsets,
            bel_cfg_tiles,
            wire_names: dev.wire_names.clone(),
            pip_tiles: dev.pips.iter().map(|p| p.tile).collect(),
            pip_src_locals: dev.pips.iter().map(|p| p.src_local.clone()).collect(),
            pip_dst_locals: dev.pips.iter().map(|p| p.dst_local.clone()).collect(),
            pip_fixed: dev.pips.iter().map(|p| u8::from(p.fixed)).collect(),
            pin_names: dev.pin_to_bel.keys().cloned().collect(),
            pin_bels: dev.pin_to_bel.values().map(|b| b.0).collect(),
            site_names: dev.site_to_bel.keys().cloned().collect(),
            site_bels: dev.site_to_bel.values().map(|b| b.0).collect(),
            carry_src_bels: carry_pairs.iter().map(|&(s, _)| s).collect(),
            carry_dst_bels: carry_pairs.iter().map(|&(_, d)| d).collect(),
        }
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, Ecp5Error> {
        rkyv::to_bytes::<rkyv::rancor::Error>(self)
            .map(|v| v.into_vec())
            .map_err(|e| Ecp5Error::Archive(e.to_string()))
    }
}

/// Validated zero-copy wrapper around an archived [`Ecp5NamesArchive`].
pub struct LoadedEcp5Names {
    mapped: MappedRkyv<ArchivedEcp5NamesArchive>,
    timing: Ecp5Timing,
    speed_grade: SpeedGrade,
    pin_to_bel: BTreeMap<String, BelId>,
    site_to_bel: BTreeMap<String, BelId>,
    carry_next: FxHashMap<BelId, BelId>,
}

impl LoadedEcp5Names {
    pub fn from_bytes(raw: &[u8]) -> Result<Self, Ecp5Error> {
        let mapped = MappedRkyv::<ArchivedEcp5NamesArchive>::from_bytes(raw)
            .map_err(|e| Ecp5Error::Archive(e.to_string()))?;
        let r = mapped.root();
        let ver: u32 = r.schema_version.into();
        if ver != ECP5_NAMES_SCHEMA_VERSION {
            return Err(Ecp5Error::Archive(format!(
                "unsupported ECP5 names schema version {ver} (expected {ECP5_NAMES_SCHEMA_VERSION})"
            )));
        }
        let speed_grade = SpeedGrade::from_u8(r.speed_grade)?;
        let num_bels = r.bel_names.len();
        let num_tiles = r.tile_names.len();
        let num_pips = r.pip_tiles.len();

        if r.bel_banks.len() != num_bels
            || r.bel_cfg_tile_offsets.len() != num_bels + 1
            || r.pip_src_locals.len() != num_pips
            || r.pip_dst_locals.len() != num_pips
            || r.pip_fixed.len() != num_pips
            || r.pin_names.len() != r.pin_bels.len()
            || r.site_names.len() != r.site_bels.len()
            || r.carry_src_bels.len() != r.carry_dst_bels.len()
        {
            return Err(Ecp5Error::Archive(
                "mismatched table lengths in Ecp5NamesArchive".into(),
            ));
        }

        if u32::from(r.bel_cfg_tile_offsets[0]) != 0
            || u32::from(r.bel_cfg_tile_offsets[num_bels]) as usize != r.bel_cfg_tiles.len()
        {
            return Err(Ecp5Error::Archive(
                "corrupt bel_cfg_tile_offsets boundary in Ecp5NamesArchive".into(),
            ));
        }
        let mut prev_off = 0usize;
        for o in r.bel_cfg_tile_offsets.iter() {
            let cur = u32::from(*o) as usize;
            if cur < prev_off || cur > r.bel_cfg_tiles.len() {
                return Err(Ecp5Error::Archive(
                    "non-monotonic or out-of-bounds bel_cfg_tile_offsets in Ecp5NamesArchive"
                        .into(),
                ));
            }
            prev_off = cur;
        }
        for &ti in r.bel_cfg_tiles.iter() {
            if (u32::from(ti) as usize) >= num_tiles {
                return Err(Ecp5Error::Archive("bel_cfg_tile out of bounds".into()));
            }
        }
        for &ti in r.pip_tiles.iter() {
            if (u32::from(ti) as usize) >= num_tiles {
                return Err(Ecp5Error::Archive("pip_tile out of bounds".into()));
            }
        }

        let mut pin_to_bel = BTreeMap::new();
        for (name, &bid) in r.pin_names.iter().zip(r.pin_bels.iter()) {
            let b = u32::from(bid);
            if (b as usize) >= num_bels {
                return Err(Ecp5Error::Archive("pin BEL out of bounds".into()));
            }
            pin_to_bel.insert(name.as_str().to_owned(), BelId(b));
        }
        let mut site_to_bel = BTreeMap::new();
        for (name, &bid) in r.site_names.iter().zip(r.site_bels.iter()) {
            let b = u32::from(bid);
            if (b as usize) >= num_bels {
                return Err(Ecp5Error::Archive("site BEL out of bounds".into()));
            }
            site_to_bel.insert(name.as_str().to_owned(), BelId(b));
        }
        let mut carry_next = FxHashMap::default();
        for (&s, &d) in r.carry_src_bels.iter().zip(r.carry_dst_bels.iter()) {
            let su = u32::from(s);
            let du = u32::from(d);
            if (su as usize) >= num_bels || (du as usize) >= num_bels {
                return Err(Ecp5Error::Archive("carry link BEL out of bounds".into()));
            }
            if su == du {
                return Err(Ecp5Error::Archive(format!(
                    "carry link self-loop on BEL {su}"
                )));
            }
            if carry_next.insert(BelId(su), BelId(du)).is_some() {
                return Err(Ecp5Error::Archive(format!(
                    "duplicate carry link source BEL {su}"
                )));
            }
        }
        // Verify carry graph is acyclic (3-color DFS: 0=unvisited, 1=visiting, 2=done).
        let mut state = vec![0u8; num_bels];
        for &start in carry_next.keys() {
            if state[start.0 as usize] != 0 {
                continue;
            }
            let mut path = Vec::new();
            let mut cur = Some(start);
            while let Some(b) = cur {
                let idx = b.0 as usize;
                if state[idx] == 1 {
                    return Err(Ecp5Error::Archive(format!(
                        "cyclic carry_next chain detected involving BEL {}",
                        b.0
                    )));
                }
                if state[idx] == 2 {
                    break;
                }
                state[idx] = 1;
                path.push(idx);
                cur = carry_next.get(&b).copied();
            }
            for idx in path {
                state[idx] = 2;
            }
        }

        let timing: Ecp5Timing = rkyv::deserialize::<Ecp5Timing, rkyv::rancor::Error>(&r.timing)
            .map_err(|e| Ecp5Error::Archive(e.to_string()))?;

        Ok(Self {
            mapped,
            timing,
            speed_grade,
            pin_to_bel,
            site_to_bel,
            carry_next,
        })
    }

    #[inline]
    fn root(&self) -> &ArchivedEcp5NamesArchive {
        self.mapped.root()
    }
}

/// Zero-copy archived ECP5 device combining [`LoadedArchive`] (fast router CSR graph)
/// with [`LoadedEcp5Names`] (Trellis tile/wire/pin/carry/timing metadata).
pub struct Ecp5ArchivedDevice {
    view: LoadedArchive,
    names: LoadedEcp5Names,
}

impl Ecp5ArchivedDevice {
    pub fn new(view: LoadedArchive, names: LoadedEcp5Names) -> Result<Self, Ecp5Error> {
        let r = names.root();
        let names_digest: u64 = r.upstream_digest.into();
        if view.upstream_digest() != names_digest {
            return Err(Ecp5Error::Archive(format!(
                "archive digest mismatch: graph={:#x}, names={names_digest:#x}",
                view.upstream_digest()
            )));
        }
        if view.num_bels() != r.bel_names.len()
            || view.num_wires() != r.wire_names.len()
            || view.num_pips() != r.pip_tiles.len()
        {
            return Err(Ecp5Error::Archive(
                "graph archive and names archive entity counts do not match".into(),
            ));
        }
        if view.meta().part != r.part.as_str()
            || view.meta().package != r.package.as_str()
            || view.meta().speed_grade != names.speed_grade.as_str()
        {
            return Err(Ecp5Error::Archive(
                "graph archive and names archive part/package/speed_grade mismatch".into(),
            ));
        }
        Ok(Self { view, names })
    }

    pub fn from_bytes(graph_bytes: &[u8], names_bytes: &[u8]) -> Result<Self, Ecp5Error> {
        let view = LoadedArchive::from_bytes(graph_bytes)
            .map_err(|e| Ecp5Error::Archive(e.to_string()))?;
        let names = LoadedEcp5Names::from_bytes(names_bytes)?;
        Self::new(view, names)
    }
}

impl DeviceView for Ecp5ArchivedDevice {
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
    fn fast_router_graph(&self) -> Option<FastRouterGraph<'_>> {
        self.view.fast_router_graph()
    }
}

impl Ecp5Db for Ecp5ArchivedDevice {
    fn part(&self) -> &str {
        self.names.root().part.as_str()
    }
    fn package(&self) -> &str {
        self.names.root().package.as_str()
    }
    fn speed_grade(&self) -> SpeedGrade {
        self.names.speed_grade
    }
    fn pin_bel(&self, pin: &str) -> Result<BelId, Ecp5Error> {
        self.names
            .pin_to_bel
            .get(pin)
            .copied()
            .ok_or_else(|| Ecp5Error::UnknownPin {
                pin: pin.to_owned(),
                package: self.package().to_owned(),
            })
    }
    fn site_bel(&self, site: &str) -> Option<BelId> {
        self.names.site_to_bel.get(site).copied()
    }
    fn bel_name(&self, bel: BelId) -> Option<&str> {
        self.names
            .root()
            .bel_names
            .get(bel.0 as usize)
            .map(|s| s.as_str())
    }
    fn bel_cfg_tiles(&self, bel: BelId) -> Vec<&str> {
        let r = self.names.root();
        let idx = bel.0 as usize;
        if idx >= r.bel_names.len() {
            return Vec::new();
        }
        let start = u32::from(r.bel_cfg_tile_offsets[idx]) as usize;
        let end = u32::from(r.bel_cfg_tile_offsets[idx + 1]) as usize;
        (start..end)
            .map(|k| {
                let ti = u32::from(r.bel_cfg_tiles[k]) as usize;
                r.tile_names[ti].as_str()
            })
            .collect()
    }
    fn bel_bank(&self, bel: BelId) -> Option<u8> {
        let v = *self.names.root().bel_banks.get(bel.0 as usize)?;
        (v != u8::MAX).then_some(v)
    }
    fn bank_ref_tile(&self, bank: u8) -> Option<&str> {
        self.names
            .root()
            .tile_names
            .iter()
            .find(|t| is_bank_ref_tile(t.as_str(), bank))
            .map(|t| t.as_str())
    }
    fn cib_tile_at(&self, coord: TileCoord) -> Option<&str> {
        let prefix = format!("CIB_R{}C{}:", coord.y, coord.x);
        self.names
            .root()
            .tile_names
            .iter()
            .find(|t| t.as_str().starts_with(&prefix))
            .map(|t| t.as_str())
    }
    fn pip_tile_name(&self, pip: PipId) -> Option<&str> {
        let r = self.names.root();
        let ti = u32::from(*r.pip_tiles.get(pip.0 as usize)?) as usize;
        Some(r.tile_names[ti].as_str())
    }
    fn pip_arc(&self, pip: PipId) -> Option<(&str, &str)> {
        let r = self.names.root();
        let idx = pip.0 as usize;
        Some((
            r.pip_dst_locals.get(idx)?.as_str(),
            r.pip_src_locals.get(idx)?.as_str(),
        ))
    }
    fn pip_is_fixed(&self, pip: PipId) -> bool {
        self.names
            .root()
            .pip_fixed
            .get(pip.0 as usize)
            .is_some_and(|&f| f != 0)
    }
    fn wire_local_name(&self, wire: WireId) -> Option<&str> {
        self.names
            .root()
            .wire_names
            .get(wire.0 as usize)
            .map(|s| s.as_str())
    }
    fn carry_next(&self, bel: BelId) -> Option<BelId> {
        self.names.carry_next.get(&bel).copied()
    }
    fn carry_step(&self) -> (i16, i16) {
        let r = self.names.root();
        (r.carry_step_x.into(), r.carry_step_y.into())
    }
    fn timing(&self) -> &Ecp5Timing {
        &self.names.timing
    }
}
