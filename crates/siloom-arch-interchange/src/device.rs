//! FPGA Interchange Format (`InterchangeDevice`) physical device model,
//! Cap'n Proto `DeviceResources` / `LogicalNetlist` decoders, JSON serialization,
//! `siloom_archive::ChipArchive` / `LoadedArchive` conversion, and a synthetic
//! Versal-like (`xcvc1902`-inspired) grid builder.

use crate::capnp_wire::{CapnpError, MessageReader};
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use siloom_archive::{ArchiveError, ChipArchive, LoadedArchive};
use siloom_physdb::{BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PipId, TileCoord, WireId};
use std::collections::BTreeMap;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum InterchangeError {
    #[error("Cap'n Proto decode error: {0}")]
    Capnp(#[from] CapnpError),
    #[error("JSON serialization/deserialization error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("archive error: {0}")]
    Archive(#[from] ArchiveError),
    #[error("XDC error: {0}")]
    Xdc(#[from] crate::xdc::XdcError),
    #[error("invalid Interchange device structure: {0}")]
    InvalidDevice(String),
    #[error("package pin `{pin}` not found in package `{package}`")]
    UnknownPin { pin: String, package: String },
}

/// Interchange tile record.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangeTile {
    pub name: String,
    pub tile_type: String,
    pub coord: TileCoord,
    pub sites: Vec<InterchangeSite>,
}

/// Interchange site instance inside a tile (e.g. `SLICE_X0Y0`, `IOB_X0Y0`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangeSite {
    pub name: String,
    pub site_type: String,
    pub bels: Vec<BelId>,
}

/// Interchange BEL record mapped to a dense [`BelId`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangeBel {
    pub id: BelId,
    pub tile_name: String,
    pub site_name: String,
    pub site_type: String,
    pub bel_name: String,
    pub kind: String,
    pub coord: TileCoord,
    pub z: u16,
    pub pins: BTreeMap<String, WireId>,
}

/// A tile-local wire belonging to a routing [`InterchangeNode`] equivalence class.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TileWire {
    pub tile_name: String,
    pub wire_name: String,
    pub coord: TileCoord,
}

/// Interchange routing node (equivalence class of electrically shorted [`TileWire`]s),
/// corresponding 1-to-1 with a [`WireId`] in [`DeviceView`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangeNode {
    pub id: WireId,
    pub name: String,
    pub coord: TileCoord,
    pub tile_wires: Vec<TileWire>,
    pub downhill: Vec<PipId>,
}

/// Interchange Programmable Interconnect Point (PIP) with min/max timing.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangePip {
    pub id: PipId,
    pub tile_name: String,
    pub src: WireId,
    pub dst: WireId,
    pub src_wire_name: String,
    pub dst_wire_name: String,
    pub directional: bool,
    pub delay: DelayPair,
}

/// Mapping from a physical package pin name (e.g. `A1`) to its `IOB` BEL.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PackagePin {
    pub pin_name: String,
    pub site_name: String,
    pub bel_id: BelId,
}

/// Decoded summary of a Cap'n Proto `LogicalNetlist` message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogicalNetlistRecord {
    pub name: String,
    pub cells: Vec<(String, String)>, // (cell_name, cell_type)
    pub nets: Vec<String>,
}

/// Pure-Rust FPGA Interchange Format device implementing [`DeviceView`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangeDevice {
    pub meta: DeviceMeta,
    pub tiles: Vec<InterchangeTile>,
    pub bels: Vec<InterchangeBel>,
    pub nodes: Vec<InterchangeNode>,
    pub pips: Vec<InterchangePip>,
    pub package_pins: Vec<PackagePin>,
    #[serde(skip)]
    pin_to_bel: FxHashMap<String, BelId>,
}

impl InterchangeDevice {
    fn rebuild_indices(&mut self) -> Result<(), InterchangeError> {
        self.pin_to_bel.clear();
        for pp in &self.package_pins {
            if (pp.bel_id.0 as usize) >= self.bels.len() {
                return Err(InterchangeError::InvalidDevice(format!(
                    "package pin `{}` references out-of-range BEL {:?}",
                    pp.pin_name, pp.bel_id
                )));
            }
            if self
                .pin_to_bel
                .insert(pp.pin_name.clone(), pp.bel_id)
                .is_some()
            {
                return Err(InterchangeError::InvalidDevice(format!(
                    "duplicate package pin `{}`",
                    pp.pin_name
                )));
            }
        }
        Ok(())
    }

    /// Look up the `IOB` BEL bound to package pin `pin`.
    pub fn pin_bel(&self, pin: &str) -> Result<BelId, InterchangeError> {
        self.pin_to_bel
            .get(pin)
            .copied()
            .ok_or_else(|| InterchangeError::UnknownPin {
                pin: pin.to_owned(),
                package: self.meta.package.clone(),
            })
    }

    /// Look up BEL metadata by [`BelId`].
    pub fn bel_info(&self, bel: BelId) -> Option<&InterchangeBel> {
        self.bels.get(bel.0 as usize)
    }

    /// Look up routing node metadata by [`WireId`].
    pub fn node_info(&self, wire: WireId) -> Option<&InterchangeNode> {
        self.nodes.get(wire.0 as usize)
    }

    /// Look up PIP metadata by [`PipId`].
    pub fn pip_info(&self, pip: PipId) -> Option<&InterchangePip> {
        self.pips.get(pip.0 as usize)
    }

    /// Serialize this device to JSON.
    pub fn to_json(&self) -> Result<String, InterchangeError> {
        Ok(serde_json::to_string_pretty(self)?)
    }

    /// Deserialize a device from JSON and rebuild internal lookup tables.
    pub fn from_json(src: &str) -> Result<Self, InterchangeError> {
        let mut dev: Self = serde_json::from_str(src)?;
        dev.rebuild_indices()?;
        Ok(dev)
    }

    /// Convert this device into a compact zero-copy `rkyv` [`ChipArchive`].
    pub fn to_chip_archive(&self, upstream_digest: u64) -> ChipArchive {
        ChipArchive::from_device_view(self, &crate::InterchangeArch, upstream_digest)
    }

    /// Serialize this device to validated `rkyv` archive bytes.
    pub fn to_archive_bytes(&self, upstream_digest: u64) -> Result<Vec<u8>, InterchangeError> {
        Ok(self.to_chip_archive(upstream_digest).to_bytes()?)
    }

    /// Reconstruct an [`InterchangeDevice`] from a validated zero-copy [`LoadedArchive`].
    ///
    /// Preserves exact [`DeviceView`] topology (BELs, coordinates, pins, wires,
    /// downhill PIPs, and timing delays).
    pub fn from_loaded_archive(archive: &LoadedArchive) -> Self {
        let meta = archive.meta().clone();
        let num_bels = archive.num_bels();
        let num_wires = archive.num_wires();
        let num_pips = archive.num_pips();

        let mut nodes = Vec::with_capacity(num_wires);
        for i in 0..num_wires {
            let id = WireId(i as u32);
            let coord = archive.wire_coord(id).unwrap_or(TileCoord { x: 0, y: 0 });
            let tile_name = format!("TILE_X{}Y{}", coord.x, coord.y);
            let wire_name = format!("N{i}");
            let downhill = archive
                .wire_downhill_pips(id)
                .map_or_else(Vec::new, |s| s.to_vec());
            nodes.push(InterchangeNode {
                id,
                name: format!("{tile_name}/{wire_name}"),
                coord,
                tile_wires: vec![TileWire {
                    tile_name,
                    wire_name,
                    coord,
                }],
                downhill,
            });
        }

        let mut pips = Vec::with_capacity(num_pips);
        for i in 0..num_pips {
            let id = PipId(i as u32);
            let src = archive.pip_src(id).unwrap_or(WireId(0));
            let dst = archive.pip_dst(id).unwrap_or(WireId(0));
            let delay = archive.pip_delay(id).unwrap_or_default();
            let coord = archive.wire_coord(dst).unwrap_or(TileCoord { x: 0, y: 0 });
            let tile_name = format!("TILE_X{}Y{}", coord.x, coord.y);
            pips.push(InterchangePip {
                id,
                tile_name,
                src,
                dst,
                src_wire_name: format!("N{}", src.0),
                dst_wire_name: format!("N{}", dst.0),
                directional: true,
                delay,
            });
        }

        let mut bels = Vec::with_capacity(num_bels);
        let mut tile_map: BTreeMap<(u16, u16), Vec<BelId>> = BTreeMap::new();
        for i in 0..num_bels {
            let id = BelId(i as u32);
            let kind = archive.bel_kind(id).unwrap_or("UNKNOWN").to_owned();
            let coord = archive.bel_coord(id).unwrap_or(TileCoord { x: 0, y: 0 });
            let z = archive.bel_z(id).unwrap_or(0);
            let tile_name = format!("TILE_X{}Y{}", coord.x, coord.y);
            let site_name = format!("SITE_X{}Y{}", coord.x, coord.y);
            let pins: BTreeMap<String, WireId> = archive
                .bel_pins(id)
                .into_iter()
                .map(|(k, w)| (k.to_owned(), w))
                .collect();
            tile_map.entry((coord.x, coord.y)).or_default().push(id);
            bels.push(InterchangeBel {
                id,
                tile_name,
                site_name,
                site_type: "GENERIC".into(),
                bel_name: format!("{kind}_{z}"),
                kind,
                coord,
                z,
                pins,
            });
        }

        let tiles = tile_map
            .into_iter()
            .map(|((x, y), site_bels)| InterchangeTile {
                name: format!("TILE_X{x}Y{y}"),
                tile_type: "GENERIC".into(),
                coord: TileCoord { x, y },
                sites: vec![InterchangeSite {
                    name: format!("SITE_X{x}Y{y}"),
                    site_type: "GENERIC".into(),
                    bels: site_bels,
                }],
            })
            .collect();

        Self {
            meta,
            tiles,
            bels,
            nodes,
            pips,
            package_pins: Vec::new(),
            pin_to_bel: FxHashMap::default(),
        }
    }

    /// Decode Siloom's compact Cap'n Proto interchange device message
    /// (either standard unpacked or packed).
    ///
    /// Note: this uses Siloom's compact Cap'n Proto wire layout (distinct from the
    /// full upstream RapidWright `DeviceResources.capnp` schema):
    /// - Root `Device`:
    ///   - data: `width: u16 @0`, `height: u16 @1`
    ///   - ptrs: `name: Text @0`, `strList: List(Text) @1`, `tiles: List(Tile) @2`,
    ///     `bels: List(Bel) @3`, `nodes: List(Node) @4`, `pips: List(Pip) @5`,
    ///     `packagePins: List(PackagePin) @6`, `packageName: Text @7`
    pub fn from_capnp_bytes(bytes: &[u8], packed: bool) -> Result<Self, InterchangeError> {
        let msg = if packed {
            MessageReader::from_packed(bytes)?
        } else {
            MessageReader::from_unpacked(bytes)?
        };
        let root = msg.root_struct()?;

        let part = root.get_text(0)?;
        if part.is_empty() {
            return Err(InterchangeError::InvalidDevice(
                "Cap'n Proto Device has empty part name".into(),
            ));
        }
        let package = {
            let p = root.get_text(7)?;
            if p.is_empty() { "VSVA2197".into() } else { p }
        };

        let mut str_list: Vec<String> = Vec::new();
        if let Some(sl) = root.get_list(1)? {
            str_list.reserve(sl.len());
            for i in 0..sl.len() {
                str_list.push(sl.get_text(i)?);
            }
        }
        let resolve_str = |idx: u32, ctx: &str| -> Result<String, InterchangeError> {
            str_list.get(idx as usize).cloned().ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "{ctx}: string index {idx} out of bounds (len {})",
                    str_list.len()
                ))
            })
        };

        let mut width = root.get_u16(0);
        let mut height = root.get_u16(1);

        // Tiles: data (name: u32 @0, type: u32 @1, x: u16 @4, y: u16 @5)
        let mut tiles = Vec::new();
        if let Some(tl) = root.get_list(2)? {
            tiles.reserve(tl.len());
            for i in 0..tl.len() {
                let t = tl.get_struct(i)?;
                let name = resolve_str(t.get_u32(0), "tile.name")?;
                let tile_type = resolve_str(t.get_u32(1), "tile.type")?;
                let x = t.get_u16(4);
                let y = t.get_u16(5);
                width = width.max(x.saturating_add(1));
                height = height.max(y.saturating_add(1));
                tiles.push(InterchangeTile {
                    name,
                    tile_type,
                    coord: TileCoord { x, y },
                    sites: Vec::new(),
                });
            }
        }

        // Nodes: data (name: u32 @0, tile_name: u32 @1, x: u16 @4, y: u16 @5)
        let mut nodes = Vec::new();
        if let Some(nl) = root.get_list(4)? {
            nodes.reserve(nl.len());
            for i in 0..nl.len() {
                let n = nl.get_struct(i)?;
                let wire_name = resolve_str(n.get_u32(0), "node.wire_name")?;
                let tile_name = resolve_str(n.get_u32(1), "node.tile_name")?;
                let x = n.get_u16(4);
                let y = n.get_u16(5);
                let id = WireId(i as u32);
                nodes.push(InterchangeNode {
                    id,
                    name: format!("{tile_name}/{wire_name}"),
                    coord: TileCoord { x, y },
                    tile_wires: vec![TileWire {
                        tile_name,
                        wire_name,
                        coord: TileCoord { x, y },
                    }],
                    downhill: Vec::new(),
                });
            }
        }

        // BELs:
        // data: tile_name: u32 @0, site_name: u32 @1, site_type: u32 @2, bel_name: u32 @3,
        //       kind: u32 @4, x: u16 @10, y: u16 @11, z: u16 @12
        // ptrs: pin_names: List(UInt32) @0, pin_wires: List(UInt32) @1
        let mut bels = Vec::new();
        if let Some(bl) = root.get_list(3)? {
            bels.reserve(bl.len());
            for i in 0..bl.len() {
                let b = bl.get_struct(i)?;
                let tile_name = resolve_str(b.get_u32(0), "bel.tile_name")?;
                let site_name = resolve_str(b.get_u32(1), "bel.site_name")?;
                let site_type = resolve_str(b.get_u32(2), "bel.site_type")?;
                let bel_name = resolve_str(b.get_u32(3), "bel.bel_name")?;
                let kind = resolve_str(b.get_u32(4), "bel.kind")?;
                let x = b.get_u16(10);
                let y = b.get_u16(11);
                let z = b.get_u16(12);
                let mut pins = BTreeMap::new();
                if let (Some(pnames), Some(pwires)) = (b.get_list(0)?, b.get_list(1)?) {
                    if pnames.len() != pwires.len() {
                        return Err(InterchangeError::InvalidDevice(
                            "BEL pin_names and pin_wires length mismatch".into(),
                        ));
                    }
                    for k in 0..pnames.len() {
                        let pn = resolve_str(pnames.get_u32(k)?, "bel.pin_name")?;
                        let wid = pwires.get_u32(k)?;
                        if (wid as usize) >= nodes.len() {
                            return Err(InterchangeError::InvalidDevice(format!(
                                "BEL pin `{pn}` wire {wid} out of bounds (num_nodes={})",
                                nodes.len()
                            )));
                        }
                        pins.insert(pn, WireId(wid));
                    }
                }
                bels.push(InterchangeBel {
                    id: BelId(i as u32),
                    tile_name,
                    site_name,
                    site_type,
                    bel_name,
                    kind,
                    coord: TileCoord { x, y },
                    z,
                    pins,
                });
            }
        }

        // PIPs:
        // data: tile_name: u32 @0, src: u32 @1, dst: u32 @2, src_name: u32 @3,
        //       dst_name: u32 @4, delay_min: i32 @5, delay_max: i32 @6, directional: bool @224
        let mut pips = Vec::new();
        if let Some(pl) = root.get_list(5)? {
            pips.reserve(pl.len());
            for i in 0..pl.len() {
                let p = pl.get_struct(i)?;
                let tile_name = resolve_str(p.get_u32(0), "pip.tile_name")?;
                let src = WireId(p.get_u32(1));
                let dst = WireId(p.get_u32(2));
                if (src.0 as usize) >= nodes.len() || (dst.0 as usize) >= nodes.len() {
                    return Err(InterchangeError::InvalidDevice(format!(
                        "PIP {i} wire endpoint ({src:?} -> {dst:?}) out of bounds"
                    )));
                }
                let src_wire_name = resolve_str(p.get_u32(3), "pip.src_wire_name")?;
                let dst_wire_name = resolve_str(p.get_u32(4), "pip.dst_wire_name")?;
                let delay_min = p.get_i32(5);
                let delay_max = p.get_i32(6);
                let directional = p.get_bool(224);
                let id = PipId(i as u32);
                nodes[src.0 as usize].downhill.push(id);
                pips.push(InterchangePip {
                    id,
                    tile_name,
                    src,
                    dst,
                    src_wire_name,
                    dst_wire_name,
                    directional,
                    delay: DelayPair {
                        min: DelayPs(delay_min),
                        max: DelayPs(delay_max),
                    },
                });
            }
        }

        // PackagePins: data (pin_name: u32 @0, site_name: u32 @1, bel_id: u32 @2)
        let mut package_pins = Vec::new();
        if let Some(ppl) = root.get_list(6)? {
            package_pins.reserve(ppl.len());
            for i in 0..ppl.len() {
                let pp = ppl.get_struct(i)?;
                let pin_name = resolve_str(pp.get_u32(0), "package_pin.name")?;
                let site_name = resolve_str(pp.get_u32(1), "package_pin.site")?;
                let bel_id = BelId(pp.get_u32(2));
                package_pins.push(PackagePin {
                    pin_name,
                    site_name,
                    bel_id,
                });
            }
        }

        let mut dev = Self {
            meta: DeviceMeta {
                family: "interchange".into(),
                part,
                package,
                speed_grade: "-2MP".into(),
                source_version: "fpga-interchange-capnp-v1".into(),
                width,
                height,
            },
            tiles,
            bels,
            nodes,
            pips,
            package_pins,
            pin_to_bel: FxHashMap::default(),
        };
        dev.rebuild_indices()?;
        Ok(dev)
    }

    /// Decode a Cap'n Proto `LogicalNetlist` record (unpacked or packed).
    pub fn decode_logical_netlist_capnp(
        bytes: &[u8],
        packed: bool,
    ) -> Result<LogicalNetlistRecord, InterchangeError> {
        let msg = if packed {
            MessageReader::from_packed(bytes)?
        } else {
            MessageReader::from_unpacked(bytes)?
        };
        let root = msg.root_struct()?;
        let name = root.get_text(0)?;

        let mut str_list = Vec::new();
        if let Some(sl) = root.get_list(1)? {
            for i in 0..sl.len() {
                str_list.push(sl.get_text(i)?);
            }
        }
        let get_s = |idx: u32| -> Result<String, InterchangeError> {
            str_list.get(idx as usize).cloned().ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "LogicalNetlist string index {idx} out of bounds"
                ))
            })
        };

        let mut cells = Vec::new();
        if let Some(cl) = root.get_list(2)? {
            for i in 0..cl.len() {
                let c = cl.get_struct(i)?;
                cells.push((get_s(c.get_u32(0))?, get_s(c.get_u32(1))?));
            }
        }

        let mut nets = Vec::new();
        if let Some(nl) = root.get_list(3)? {
            for i in 0..nl.len() {
                nets.push(get_s(nl.get_u32(i)?)?);
            }
        }

        Ok(LogicalNetlistRecord { name, cells, nets })
    }

    /// Build a synthetic Versal-like (`xcvc1902`-inspired) FPGA Interchange device
    /// of dimensions `width x height` (minimum `3 x 3`).
    ///
    /// Includes:
    /// - Perimeter `IOB` tiles with package pins `P0`, `P1`, ... and `A1`, `A2`, ...
    /// - Dedicated `BUFGCE` global clock buffers on tile `(0, 0)`
    /// - Interior `CLE` (`SLICEL`) tiles with 4× `LUT6` (`z = 0, 2, 4, 6`),
    ///   4× `FDRE` (`z = 1, 3, 5, 7`), direct fast `LUT6.O -> FDRE.D` intra-slice PIPs,
    ///   and 1× `CARRY8` (`z = 8`)
    /// - `RAMB36E2` (`z = 9`) and `URAM288` (`z = 10`) on the rightmost interior column
    /// - 8-track Manhattan routing mesh with realistic Versal picosecond PIP delays
    pub fn synthetic_versal_grid(width: u16, height: u16) -> Self {
        let width = width.max(3);
        let height = height.max(3);

        let mut tiles = Vec::with_capacity((width as usize) * (height as usize));
        let mut bels: Vec<InterchangeBel> = Vec::new();
        let mut nodes: Vec<InterchangeNode> = Vec::new();
        let mut pips: Vec<InterchangePip> = Vec::new();
        let mut package_pins: Vec<PackagePin> = Vec::new();

        const TRACKS: usize = 8;
        let mut tile_tracks: FxHashMap<(u16, u16), [WireId; TRACKS]> = FxHashMap::default();

        let add_node = |nodes: &mut Vec<InterchangeNode>,
                        tile_name: &str,
                        wire_name: String,
                        coord: TileCoord|
         -> WireId {
            let id = WireId(nodes.len() as u32);
            let full = format!("{tile_name}/{wire_name}");
            nodes.push(InterchangeNode {
                id,
                name: full,
                coord,
                tile_wires: vec![TileWire {
                    tile_name: tile_name.to_owned(),
                    wire_name,
                    coord,
                }],
                downhill: Vec::new(),
            });
            id
        };

        let add_pip = |nodes: &mut Vec<InterchangeNode>,
                       pips: &mut Vec<InterchangePip>,
                       tile_name: &str,
                       src: WireId,
                       dst: WireId,
                       min_ps: i32,
                       max_ps: i32|
         -> PipId {
            let id = PipId(pips.len() as u32);
            let src_wire_name = nodes[src.0 as usize]
                .tile_wires
                .first()
                .map_or_else(String::new, |w| w.wire_name.clone());
            let dst_wire_name = nodes[dst.0 as usize]
                .tile_wires
                .first()
                .map_or_else(String::new, |w| w.wire_name.clone());
            pips.push(InterchangePip {
                id,
                tile_name: tile_name.to_owned(),
                src,
                dst,
                src_wire_name,
                dst_wire_name,
                directional: true,
                delay: DelayPair {
                    min: DelayPs(min_ps),
                    max: DelayPs(max_ps),
                },
            });
            nodes[src.0 as usize].downhill.push(id);
            id
        };

        let mut pin_counter = 0usize;
        for y in 0..height {
            for x in 0..width {
                let coord = TileCoord { x, y };
                let is_border = x == 0 || y == 0 || x + 1 == width || y + 1 == height;
                let tile_type = if is_border { "IO_TILE" } else { "CLE_BC_CORE" };
                let tile_name = format!("{tile_type}_X{x}Y{y}");

                let mut tracks = [WireId(0); TRACKS];
                for (t, slot) in tracks.iter_mut().enumerate() {
                    *slot = add_node(&mut nodes, &tile_name, format!("INT_T{t}"), coord);
                }
                tile_tracks.insert((x, y), tracks);

                let mut sites = Vec::new();

                if is_border {
                    let site_name = format!("IOB_X{x}Y{y}");
                    let mut pins = BTreeMap::new();
                    let w_i = add_node(&mut nodes, &tile_name, "IOB_I".into(), coord);
                    let w_o = add_node(&mut nodes, &tile_name, "IOB_O".into(), coord);
                    let w_t = add_node(&mut nodes, &tile_name, "IOB_T".into(), coord);
                    for &t in &tracks {
                        add_pip(&mut nodes, &mut pips, &tile_name, t, w_i, 70, 95);
                        add_pip(&mut nodes, &mut pips, &tile_name, t, w_t, 70, 95);
                        add_pip(&mut nodes, &mut pips, &tile_name, w_o, t, 70, 95);
                    }
                    pins.insert("I".into(), w_i);
                    pins.insert("O".into(), w_o);
                    pins.insert("T".into(), w_t);
                    let bel_id = BelId(bels.len() as u32);
                    bels.push(InterchangeBel {
                        id: bel_id,
                        tile_name: tile_name.clone(),
                        site_name: site_name.clone(),
                        site_type: "IOB".into(),
                        bel_name: "IOB".into(),
                        kind: "IOB".into(),
                        coord,
                        z: 0,
                        pins,
                    });
                    sites.push(InterchangeSite {
                        name: site_name.clone(),
                        site_type: "IOB".into(),
                        bels: vec![bel_id],
                    });

                    let col_ch = (b'A' + (pin_counter / 16) as u8) as char;
                    let row_num = (pin_counter % 16) + 1;
                    package_pins.push(PackagePin {
                        pin_name: format!("{col_ch}{row_num}"),
                        site_name,
                        bel_id,
                    });
                    pin_counter += 1;

                    // Dedicated BUFGCE on tile (0, 0).
                    if x == 0 && y == 0 {
                        let bufg_site = "BUFGCE_X0Y0".to_owned();
                        let mut bpins = BTreeMap::new();
                        let bi = add_node(&mut nodes, &tile_name, "BUFGCE_I".into(), coord);
                        let bce = add_node(&mut nodes, &tile_name, "BUFGCE_CE".into(), coord);
                        let bo = add_node(&mut nodes, &tile_name, "BUFGCE_O".into(), coord);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, t, bi, 40, 55);
                            add_pip(&mut nodes, &mut pips, &tile_name, t, bce, 40, 55);
                            add_pip(&mut nodes, &mut pips, &tile_name, bo, t, 35, 50);
                        }
                        bpins.insert("I".into(), bi);
                        bpins.insert("CE".into(), bce);
                        bpins.insert("O".into(), bo);
                        let bufg_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: bufg_id,
                            tile_name: tile_name.clone(),
                            site_name: bufg_site.clone(),
                            site_type: "BUFGCE".into(),
                            bel_name: "BUFCE".into(),
                            kind: "BUFGCE".into(),
                            coord,
                            z: 1,
                            pins: bpins,
                        });
                        sites.push(InterchangeSite {
                            name: bufg_site,
                            site_type: "BUFGCE".into(),
                            bels: vec![bufg_id],
                        });
                    }
                } else {
                    // Interior CLE tile with 4x (LUT6 + FDRE) slice slots + 1x CARRY8.
                    let site_name = format!("SLICE_X{x}Y{y}");
                    let mut site_bels = Vec::new();
                    let letters = ['A', 'B', 'C', 'D'];

                    for (slot_idx, letter) in letters.into_iter().enumerate() {
                        let lut_z = (slot_idx as u16) * 2;
                        let ff_z = lut_z + 1;

                        let mut lut_pins = BTreeMap::new();
                        for i in 0..6 {
                            let pn = format!("I{i}");
                            let w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("{letter}6LUT_{pn}"),
                                coord,
                            );
                            for &t in &tracks {
                                add_pip(&mut nodes, &mut pips, &tile_name, t, w, 55, 80);
                            }
                            lut_pins.insert(pn, w);
                        }
                        let lut_o =
                            add_node(&mut nodes, &tile_name, format!("{letter}6LUT_O"), coord);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, lut_o, t, 50, 75);
                        }
                        lut_pins.insert("O".into(), lut_o);

                        let lut_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: lut_id,
                            tile_name: tile_name.clone(),
                            site_name: site_name.clone(),
                            site_type: "SLICEL".into(),
                            bel_name: format!("{letter}6LUT"),
                            kind: "LUT6".into(),
                            coord,
                            z: lut_z,
                            pins: lut_pins,
                        });
                        site_bels.push(lut_id);

                        let mut ff_pins = BTreeMap::new();
                        let ff_d = add_node(&mut nodes, &tile_name, format!("{letter}FF_D"), coord);
                        // Fast direct intra-slice bypass from paired LUT6.O -> FDRE.D.
                        add_pip(&mut nodes, &mut pips, &tile_name, lut_o, ff_d, 25, 40);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, t, ff_d, 55, 80);
                        }
                        ff_pins.insert("D".into(), ff_d);

                        for ctrl in ["C", "CE", "R", "S", "CLR", "PRE"] {
                            let w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("{letter}FF_{ctrl}"),
                                coord,
                            );
                            for &t in &tracks {
                                add_pip(&mut nodes, &mut pips, &tile_name, t, w, 45, 65);
                            }
                            ff_pins.insert(ctrl.into(), w);
                        }
                        let ff_q = add_node(&mut nodes, &tile_name, format!("{letter}FF_Q"), coord);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, ff_q, t, 50, 70);
                        }
                        ff_pins.insert("Q".into(), ff_q);

                        let ff_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: ff_id,
                            tile_name: tile_name.clone(),
                            site_name: site_name.clone(),
                            site_type: "SLICEL".into(),
                            bel_name: format!("{letter}FF"),
                            kind: "FDRE".into(),
                            coord,
                            z: ff_z,
                            pins: ff_pins,
                        });
                        site_bels.push(ff_id);
                    }

                    // CARRY8 BEL at z = 8.
                    let mut carry_pins = BTreeMap::new();
                    for p in ["CI", "S0", "DI0"] {
                        let w = add_node(&mut nodes, &tile_name, format!("CARRY8_{p}"), coord);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, t, w, 50, 70);
                        }
                        carry_pins.insert(p.into(), w);
                    }
                    for p in ["CO", "O0"] {
                        let w = add_node(&mut nodes, &tile_name, format!("CARRY8_{p}"), coord);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, w, t, 50, 70);
                        }
                        carry_pins.insert(p.into(), w);
                    }
                    let carry_id = BelId(bels.len() as u32);
                    bels.push(InterchangeBel {
                        id: carry_id,
                        tile_name: tile_name.clone(),
                        site_name: site_name.clone(),
                        site_type: "SLICEL".into(),
                        bel_name: "CARRY8".into(),
                        kind: "CARRY8".into(),
                        coord,
                        z: 8,
                        pins: carry_pins,
                    });
                    site_bels.push(carry_id);

                    sites.push(InterchangeSite {
                        name: site_name,
                        site_type: "SLICEL".into(),
                        bels: site_bels,
                    });

                    // Add a RAMB36E2 site on the last interior column for memory primitives.
                    if x + 2 == width {
                        let bram_site = format!("RAMB36_X{x}Y{y}");
                        let mut rpins = BTreeMap::new();
                        for p in ["CLKARDCLK", "ADDRARDADDR0", "DINADIN0", "ENARDEN"] {
                            let w = add_node(&mut nodes, &tile_name, format!("RAMB_{p}"), coord);
                            for &t in &tracks {
                                add_pip(&mut nodes, &mut pips, &tile_name, t, w, 75, 110);
                            }
                            rpins.insert(p.into(), w);
                        }
                        let dout =
                            add_node(&mut nodes, &tile_name, "RAMB_DOUTADOUT0".into(), coord);
                        for &t in &tracks {
                            add_pip(&mut nodes, &mut pips, &tile_name, dout, t, 75, 110);
                        }
                        rpins.insert("DOUTADOUT0".into(), dout);
                        let bram_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: bram_id,
                            tile_name: tile_name.clone(),
                            site_name: bram_site.clone(),
                            site_type: "RAMB36".into(),
                            bel_name: "RAMB36E2".into(),
                            kind: "RAMB36E2".into(),
                            coord,
                            z: 9,
                            pins: rpins,
                        });
                        sites.push(InterchangeSite {
                            name: bram_site,
                            site_type: "RAMB36".into(),
                            bels: vec![bram_id],
                        });
                    }
                }

                tiles.push(InterchangeTile {
                    name: tile_name,
                    tile_type: tile_type.into(),
                    coord,
                    sites,
                });
            }
        }

        // Inter-tile Manhattan routing PIPs between neighboring tiles.
        for y in 0..height {
            for x in 0..width {
                let src_tracks = tile_tracks[&(x, y)];
                let tile_name = format!("INT_X{x}Y{y}");
                for (dir_idx, (dx, dy)) in [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)]
                    .into_iter()
                    .enumerate()
                {
                    let nx = x as i32 + dx;
                    let ny = y as i32 + dy;
                    if nx >= 0 && ny >= 0 && nx < width as i32 && ny < height as i32 {
                        let dst_tracks = tile_tracks[&(nx as u16, ny as u16)];
                        for (t, &src_w) in src_tracks.iter().enumerate() {
                            let dt = (t + dir_idx) % TRACKS;
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                src_w,
                                dst_tracks[dt],
                                90,
                                135,
                            );
                        }
                    }
                }
            }
        }

        let mut dev = Self {
            meta: DeviceMeta {
                family: "interchange".into(),
                part: format!("xcvc1902-synth-{width}x{height}"),
                package: "VSVA2197".into(),
                speed_grade: "-2MP".into(),
                source_version: "siloom-interchange-synthetic-v1".into(),
                width,
                height,
            },
            tiles,
            bels,
            nodes,
            pips,
            package_pins,
            pin_to_bel: FxHashMap::default(),
        };
        dev.rebuild_indices()
            .expect("synthetic grid has valid pins");
        dev
    }
}

impl DeviceView for InterchangeDevice {
    fn meta(&self) -> &DeviceMeta {
        &self.meta
    }
    fn num_bels(&self) -> usize {
        self.bels.len()
    }
    fn num_wires(&self) -> usize {
        self.nodes.len()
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
        self.nodes.get(wire.0 as usize).map(|n| n.coord)
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        self.nodes
            .get(wire.0 as usize)
            .map(|n| n.downhill.as_slice())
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
