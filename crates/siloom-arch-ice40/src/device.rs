//! Lattice iCE40 IceStorm `chipdb-*.txt` device graph implementing [`DeviceView`].

mod build;
mod chipdb_parse;
mod wire_class;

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

#[derive(Debug, Clone)]
pub struct Ice40Device {
    pub meta: DeviceMeta,
    pub(crate) device_code: String,
    pub(crate) tiles: Vec<TileKind>, // [y * width + x]
    pub(crate) tile_bits: FxHashMap<TileKind, TileBitsDesc>,
    pub(crate) bels: Vec<Ice40Bel>,
    pub(crate) io_bel_at: FxHashMap<(u16, u16, u8), BelId>,
    pub(crate) gb_bel_by_net: [Option<BelId>; 8],
    pub(crate) gb_net_by_bel: FxHashMap<BelId, u8>,
    pub(crate) glb_wire_to_net: FxHashMap<WireId, u8>,
    pub(crate) ram_write_in_ramb: FxHashMap<BelId, bool>,
    pub(crate) extra_cell_meta: FxHashMap<BelId, ExtraCellMeta>,
    pub(crate) packages: FxHashMap<String, FxHashMap<String, (u16, u16, u8)>>,
    pub(crate) ieren: FxHashMap<(u16, u16, u8), (u16, u16, u8)>,
    pub(crate) gbufpin: FxHashMap<(u16, u16, u8), u8>,
    pub(crate) colbuf: FxHashMap<(u16, u16), (u16, u16)>,
    pub(crate) extra_bits: Vec<ExtraBit>,
    pub(crate) wire_coords: Vec<TileCoord>,
    pub(crate) wire_downhill: Vec<Vec<PipId>>,
    pub(crate) pips: Vec<Ice40Pip>,
}

impl Ice40Device {
    /// Parse an IceStorm `chipdb-*.txt` file and bind the requested package (e.g. `tq144`, `sg48`).
    pub fn from_icestorm_chipdb(src: &str, package: &str) -> Result<Self, Ice40Error> {
        Self::parse_icestorm_chipdb(src, package, None)
    }

    /// Parse an IceStorm `chipdb-*.txt` file with an explicit speed grade override.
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
        let parsed = chipdb_parse::parse_chipdb_sections(src, speed_override)?;
        build::build_device(parsed, package, speed_override)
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
