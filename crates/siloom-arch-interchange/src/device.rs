//! FPGA Interchange Format (`InterchangeDevice`) physical device model,
//! Cap'n Proto `DeviceResources` / `LogicalNetlist` decoders, JSON serialization,
//! `siloom_archive::ChipArchive` / `LoadedArchive` conversion, and a synthetic
//! Versal-like (`xcvc1902`-inspired) grid builder.

use crate::capnp_wire::{CapnpError, MessageReader, ReaderOptions, StructReader};
use crate::schema::{device_resources as dr, logical_netlist as ln};
use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use siloom_archive::{ArchiveError, ChipArchive, LoadedArchive};
use siloom_ir::{ConstBit, Netlist, PortDir, Signal};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PipId, TileCoord, WireId,
};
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

/// Provenance of a routing edge in [`InterchangeDevice`] so [`crate::emit::InterchangeEmitter`]
/// can emit exact upstream `PhysicalNetlist.capnp` `RouteSegment` variants.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum PipKind {
    /// Standard inter-tile or intra-tile PIP (`PhysPIP`).
    /// `forward = true` traverses `wire0 -> wire1`; `forward = false` traverses `wire1 -> wire0`.
    TilePip { forward: bool },
    /// Transition between a tile wire and a site wire through a site pin (`PhysSitePin`).
    SitePin { site_name: String, pin_name: String },
    /// Intra-site routing BEL mux (`PhysSitePIP`).
    SitePip {
        site_name: String,
        bel_name: String,
        pin_name: String,
        is_inverting: bool,
    },
}

impl Default for PipKind {
    fn default() -> Self {
        Self::TilePip { forward: true }
    }
}

/// Interchange Programmable Interconnect Point (PIP) with min/max timing and segment provenance.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InterchangePip {
    pub id: PipId,
    pub tile_name: String,
    pub src: WireId,
    pub dst: WireId,
    /// Canonical `wire0` name in the tile (for `TilePip`, even when `forward == false`).
    pub src_wire_name: String,
    /// Canonical `wire1` name in the tile (for `TilePip`, even when `forward == false`).
    pub dst_wire_name: String,
    pub directional: bool,
    pub delay: DelayPair,
    #[serde(default)]
    pub kind: PipKind,
}

/// Mapping from a physical package pin name (e.g. `A1`) to its `IOB` BEL.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PackagePin {
    pub pin_name: String,
    pub site_name: String,
    pub bel_id: BelId,
}

/// Logical-cell-to-BEL pin mapping entry decoded from `DeviceResources.cellBelMap`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CellBelPinMap {
    pub site_type: String,
    pub bels: Vec<String>,
    /// Optional `(param_key, param_val)` qualifier for `parameterPins` entries.
    #[serde(default)]
    pub parameter: Option<(String, String)>,
    /// Logical cell pin name -> one or more physical BEL pin names.
    pub pin_map: BTreeMap<String, Vec<String>>,
}

/// Constant net / tie-off metadata decoded from `DeviceResources.constants`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceConstants {
    pub gnd_cell_type: String,
    pub gnd_cell_pin: String,
    pub vcc_cell_type: String,
    pub vcc_cell_pin: String,
    pub gnd_net_name: Option<String>,
    pub vcc_net_name: Option<String>,
    /// `(site_type, bel, bel_pin, is_vcc)` constant sources inside sites.
    pub site_sources: Vec<(String, String, String, bool)>,
    /// `(tile, wire, is_vcc)` constant sources on routing nodes.
    pub node_sources: Vec<(String, String, bool)>,
}

/// Decoded summary of Siloom's compact Cap'n Proto `LogicalNetlist` message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogicalNetlistRecord {
    pub name: String,
    pub cells: Vec<(String, String)>, // (cell_name, cell_type)
    pub nets: Vec<String>,
}

/// Property value in an upstream CHIPS Alliance `LogicalNetlist.capnp` `PropertyMap`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UpstreamPropValue {
    Text(String),
    Int(i32),
    Bool(bool),
    Bitstring { width: u32, data: Vec<u8> },
}

/// Port declaration in an upstream CHIPS Alliance `LogicalNetlist.capnp`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamPort {
    pub name: String,
    pub dir: PortDir,
    /// `Some((bus_start, bus_end))` for a bus port, `None` for a single-bit port.
    pub bus: Option<(u32, u32)>,
    pub props: BTreeMap<String, UpstreamPropValue>,
}

/// Cell declaration in an upstream CHIPS Alliance `LogicalNetlist.capnp`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamCellDecl {
    pub name: String,
    pub view: String,
    pub lib: String,
    pub ports: Vec<u32>,
    pub props: BTreeMap<String, UpstreamPropValue>,
}

/// Cell instance in an upstream CHIPS Alliance `LogicalNetlist.capnp`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamCellInst {
    pub name: String,
    pub view: String,
    /// Index into `UpstreamLogicalNetlist::cell_decls`.
    pub cell_decl: u32,
    pub props: BTreeMap<String, UpstreamPropValue>,
}

/// Port-instance endpoint on an upstream `LogicalNetlist.Net`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamPortInst {
    /// Index into `UpstreamLogicalNetlist::ports`.
    pub port: u32,
    /// `Some(idx)` for a bus bit index, `None` for a single-bit port.
    pub bus_idx: Option<u32>,
    /// `Some(inst_idx)` for an internal cell instance pin, `None` for an external port of the cell.
    pub inst: Option<u32>,
}

/// Net inside an upstream `LogicalNetlist.Cell`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamNet {
    pub name: String,
    pub port_insts: Vec<UpstreamPortInst>,
    pub props: BTreeMap<String, UpstreamPropValue>,
}

/// Cell body (implementation) in an upstream CHIPS Alliance `LogicalNetlist.capnp`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamCell {
    /// Index into `UpstreamLogicalNetlist::cell_decls`.
    pub decl_index: u32,
    /// Indices into `UpstreamLogicalNetlist::insts`.
    pub insts: Vec<u32>,
    pub nets: Vec<UpstreamNet>,
}

/// Fully decoded upstream CHIPS Alliance `LogicalNetlist.capnp` message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UpstreamLogicalNetlist {
    pub name: String,
    pub props: BTreeMap<String, UpstreamPropValue>,
    pub ports: Vec<UpstreamPort>,
    pub cell_decls: Vec<UpstreamCellDecl>,
    pub top_inst: Option<UpstreamCellInst>,
    pub insts: Vec<UpstreamCellInst>,
    pub cells: Vec<UpstreamCell>,
}

impl UpstreamLogicalNetlist {
    /// Convert a flat top-level upstream `LogicalNetlist` into a Siloom [`Netlist`].
    pub fn to_siloom_netlist(&self) -> Result<Netlist, InterchangeError> {
        const MAX_BUS_WIDTH: usize = 65_536;
        const MAX_TOTAL_TOP_BITS: usize = 1_048_576;

        let top_decl_idx = self
            .top_inst
            .as_ref()
            .map(|ti| ti.cell_decl)
            .or_else(|| self.cells.first().map(|c| c.decl_index))
            .ok_or_else(|| {
                InterchangeError::InvalidDevice("LogicalNetlist has no top cell".into())
            })?;
        let top_cell = self
            .cells
            .iter()
            .find(|c| c.decl_index == top_decl_idx)
            .ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "LogicalNetlist missing Cell body for top decl {top_decl_idx}"
                ))
            })?;
        let top_decl = self.cell_decls.get(top_decl_idx as usize).ok_or_else(|| {
            InterchangeError::InvalidDevice(format!(
                "LogicalNetlist top decl index {top_decl_idx} out of bounds"
            ))
        })?;
        let top_name = if top_decl.name.is_empty() {
            self.name.as_str()
        } else {
            top_decl.name.as_str()
        };

        let mut nl = Netlist::new(top_name);
        let mut inst_to_cell: FxHashMap<u32, (siloom_ir::CellId, u32)> = FxHashMap::default();
        for &inst_idx in &top_cell.insts {
            let inst = self.insts.get(inst_idx as usize).ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "LogicalNetlist cell references out-of-bounds inst {inst_idx}"
                ))
            })?;
            let decl = self
                .cell_decls
                .get(inst.cell_decl as usize)
                .ok_or_else(|| {
                    InterchangeError::InvalidDevice(format!(
                        "LogicalNetlist inst `{}` references out-of-bounds decl {}",
                        inst.name, inst.cell_decl
                    ))
                })?;
            let cid = nl.add_cell(&inst.name, &decl.name);
            for (k, v) in &inst.props {
                nl.cells[cid.0 as usize]
                    .params
                    .insert(k.clone(), prop_value_to_string(v));
            }
            inst_to_cell.insert(inst_idx, (cid, inst.cell_decl));
        }

        // Track top-level port net connections: (port_idx, bus_bit_pos) -> NetId
        let mut top_port_nets: BTreeMap<(u32, usize), siloom_ir::NetId> = BTreeMap::new();
        let mut bound_inst_pins: rustc_hash::FxHashSet<(siloom_ir::CellId, String)> =
            rustc_hash::FxHashSet::default();

        for unet in &top_cell.nets {
            let nid = nl.add_net(&unet.name);
            for pi in &unet.port_insts {
                let port = self.ports.get(pi.port as usize).ok_or_else(|| {
                    InterchangeError::InvalidDevice(format!(
                        "LogicalNetlist net `{}` references out-of-bounds port {}",
                        unet.name, pi.port
                    ))
                })?;

                // Validate declaration ownership of `pi.port`.
                if let Some(inst_idx) = pi.inst {
                    let &(_, decl_idx) = inst_to_cell.get(&inst_idx).ok_or_else(|| {
                        InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist net `{}` references inst {inst_idx} not in top cell",
                            unet.name
                        ))
                    })?;
                    let decl = &self.cell_decls[decl_idx as usize];
                    if !decl.ports.contains(&pi.port) {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist net `{}` binds port {} (`{}`) not owned by cell decl `{}`",
                            unet.name, pi.port, port.name, decl.name
                        )));
                    }
                } else if !top_decl.ports.contains(&pi.port) {
                    return Err(InterchangeError::InvalidDevice(format!(
                        "LogicalNetlist net `{}` binds extPort {} (`{}`) not owned by top decl `{}`",
                        unet.name, pi.port, port.name, top_decl.name
                    )));
                }

                // Validate scalar vs bus tag consistency and bounds.
                let port_name = match (pi.bus_idx, port.bus) {
                    (Some(idx), Some((start, end))) => {
                        let span = start.abs_diff(end);
                        if idx > span {
                            return Err(InterchangeError::InvalidDevice(format!(
                                "LogicalNetlist net `{}` bus index {idx} out of range for port `{}` [{start}:{end}]",
                                unet.name, port.name
                            )));
                        }
                        let logical_bit = if start >= end {
                            start - idx
                        } else {
                            start + idx
                        };
                        format!("{}[{logical_bit}]", port.name)
                    }
                    (None, None) => port.name.clone(),
                    (Some(idx), None) => {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist net `{}` uses bus index {idx} on scalar port `{}`",
                            unet.name, port.name
                        )));
                    }
                    (None, Some((start, end))) => {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist net `{}` uses singleBit on bus port `{}` [{start}:{end}]",
                            unet.name, port.name
                        )));
                    }
                };

                if let Some(inst_idx) = pi.inst {
                    let &(cid, _) = inst_to_cell.get(&inst_idx).ok_or_else(|| {
                        InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist net `{}` references inst {inst_idx} not in top cell",
                            unet.name
                        ))
                    })?;
                    if !bound_inst_pins.insert((cid, port_name.clone())) {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist duplicate binding on inst {inst_idx} port `{port_name}`"
                        )));
                    }
                    nl.connect(cid, &port_name, port.dir, nid).map_err(|e| {
                        InterchangeError::InvalidDevice(format!(
                            "failed to connect net `{}`: {e}",
                            unet.name
                        ))
                    })?;
                } else {
                    // `bits[i]` of a top port is its bit `min(start, end) + i`;
                    // `bus_idx` counts from `start`, the MSB of a descending bus.
                    let bit_pos = match (pi.bus_idx, port.bus) {
                        (Some(idx), Some((start, end))) if start >= end => {
                            start.abs_diff(end) - idx
                        }
                        (Some(idx), _) => idx,
                        (None, _) => 0,
                    } as usize;
                    if top_port_nets.insert((pi.port, bit_pos), nid).is_some() {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "LogicalNetlist duplicate binding on top port `{}` bit {bit_pos}",
                            port.name
                        )));
                    }
                }
            }
        }

        let mut total_top_bits = 0usize;
        for &port_idx in &top_decl.ports {
            let port = self.ports.get(port_idx as usize).ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "LogicalNetlist top decl references out-of-bounds port {port_idx}"
                ))
            })?;
            let width = match port.bus {
                Some((s, e)) => (s.abs_diff(e) as usize).checked_add(1).ok_or_else(|| {
                    InterchangeError::InvalidDevice(format!(
                        "bus width overflow on port `{}`",
                        port.name
                    ))
                })?,
                None => 1,
            };
            if width > MAX_BUS_WIDTH {
                return Err(InterchangeError::InvalidDevice(format!(
                    "port `{}` bus width {width} exceeds limit {MAX_BUS_WIDTH}",
                    port.name
                )));
            }
            total_top_bits = total_top_bits.saturating_add(width);
            if total_top_bits > MAX_TOTAL_TOP_BITS {
                return Err(InterchangeError::InvalidDevice(format!(
                    "total top-port bit count exceeds limit {MAX_TOTAL_TOP_BITS}"
                )));
            }
            let mut bits = Vec::with_capacity(width);
            for bit_pos in 0..width {
                if let Some(&nid) = top_port_nets.get(&(port_idx, bit_pos)) {
                    bits.push(Signal::Net(nid));
                } else {
                    bits.push(Signal::Const(ConstBit::Zero));
                }
            }
            nl.top_ports.push(siloom_ir::TopPort {
                name: port.name.clone(),
                dir: port.dir,
                bits,
            });
        }

        Ok(nl)
    }
}

fn prop_value_to_string(v: &UpstreamPropValue) -> String {
    match v {
        UpstreamPropValue::Text(t) => t.clone(),
        UpstreamPropValue::Int(i) => i.to_string(),
        UpstreamPropValue::Bool(b) => {
            if *b {
                "1".to_owned()
            } else {
                "0".to_owned()
            }
        }
        UpstreamPropValue::Bitstring { width, data } => {
            let mut hex = String::with_capacity(data.len() * 2 + 8);
            hex.push_str(&format!("{width}'h"));
            for &b in data.iter().rev() {
                hex.push_str(&format!("{b:02X}"));
            }
            hex
        }
    }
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
    /// Logical cell type -> candidate `(site_type, bels, pin_map)` entries from `DeviceResources.cellBelMap`.
    #[serde(default)]
    pub cell_bel_maps: BTreeMap<String, Vec<CellBelPinMap>>,
    /// Constant/tie-off metadata decoded from `DeviceResources.constants`.
    #[serde(default)]
    pub constants: DeviceConstants,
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

    /// Look up the placeable BEL bound to package pin `pin` that is compatible with `cell_kind`.
    ///
    /// If the package pin references a `PAD` site-port BEL (or a site containing multiple I/O
    /// buffer BELs such as `INBUF_EN` and `OUTBUF`), this selects the compatible placeable BEL
    /// in that site independently of BEL declaration order.
    pub fn pin_bel_for_cell(&self, pin: &str, cell_kind: &str) -> Result<BelId, InterchangeError> {
        let primary = self.pin_bel(pin)?;
        let Some(binfo) = self.bel_info(primary) else {
            return Ok(primary);
        };
        if crate::arch::InterchangeArch.bel_accepts_cell(&binfo.kind, cell_kind) {
            return Ok(primary);
        }
        // Search all BELs in the same site for a placeable BEL accepting `cell_kind`.
        if let Some(compat) = self.bels.iter().find(|b| {
            b.site_name == binfo.site_name
                && crate::arch::InterchangeArch.bel_accepts_cell(&b.kind, cell_kind)
        }) {
            return Ok(compat.id);
        }
        Ok(primary)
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
        ChipArchive::from_device_view(self, upstream_digest)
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
                kind: PipKind::default(),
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
            cell_bel_maps: BTreeMap::new(),
            constants: DeviceConstants::default(),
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
            str_list.reserve(sl.len().min(65_536));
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
            tiles.reserve(tl.len().min(65_536));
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
            nodes.reserve(nl.len().min(65_536));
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
            bels.reserve(bl.len().min(65_536));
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
            pips.reserve(pl.len().min(65_536));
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
                    kind: PipKind::TilePip { forward: true },
                });
            }
        }

        // PackagePins: data (pin_name: u32 @0, site_name: u32 @1, bel_id: u32 @2)
        let mut package_pins = Vec::new();
        if let Some(ppl) = root.get_list(6)? {
            package_pins.reserve(ppl.len().min(65_536));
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
            cell_bel_maps: BTreeMap::new(),
            constants: DeviceConstants::default(),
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

    /// Decode an upstream CHIPS Alliance `DeviceResources.capnp` binary stream
    /// (gzipped or raw, unpacked or packed).
    ///
    /// Follows the exact CHIPS Alliance `DeviceResources.capnp` schema layout
    /// (`strList`, `siteTypeList`, `tileTypeList`, `tileList`, `wires`, `nodes`,
    /// `cellBelMap`, `packages`, `constants`, `pipTimings`, `nodeTimings`).
    pub fn from_device_resources_bytes(
        bytes: &[u8],
        packed: bool,
    ) -> Result<Self, InterchangeError> {
        let msg = MessageReader::from_bytes_auto(bytes, packed, ReaderOptions::for_device())?;
        let root = msg.root_struct()?;

        let part = root.get_text(dr::DEVICE_PTR_NAME)?;
        if part.is_empty() {
            return Err(InterchangeError::InvalidDevice(
                "DeviceResources has empty part name".into(),
            ));
        }

        let mut str_list: Vec<String> = Vec::new();
        if let Some(sl) = root.get_list(dr::DEVICE_PTR_STR_LIST)? {
            str_list.reserve(sl.len().min(65_536));
            for i in 0..sl.len() {
                str_list.push(sl.get_text(i)?);
            }
        }
        let get_str = |idx: u32, ctx: &str| -> Result<&str, InterchangeError> {
            str_list
                .get(idx as usize)
                .map(String::as_str)
                .ok_or_else(|| {
                    InterchangeError::InvalidDevice(format!(
                        "{ctx}: string index {idx} out of bounds (len {})",
                        str_list.len()
                    ))
                })
        };

        // 1. Decode PIPTiming table (internalDelay CornerModel -> DelayPair in ps).
        let mut pip_timings: Vec<DelayPair> = Vec::new();
        if let Some(ptl) = root.get_list(dr::DEVICE_PTR_PIP_TIMINGS)? {
            pip_timings.reserve(ptl.len().min(65_536));
            for i in 0..ptl.len() {
                let pt = ptl.get_struct(i)?;
                let delay = if let Some(cm) = pt.get_struct(dr::PIP_TIMING_PTR_INTERNAL_DELAY)? {
                    decode_corner_model_delay_ps(cm)?.unwrap_or(DelayPair {
                        min: DelayPs(35),
                        max: DelayPs(55),
                    })
                } else {
                    DelayPair {
                        min: DelayPs(35),
                        max: DelayPs(55),
                    }
                };
                pip_timings.push(delay);
            }
        }

        // 2. Decode SiteType templates.
        struct ParsedBelPin {
            name_idx: u32,
            bel_name_idx: u32,
        }
        struct ParsedSitePin {
            dir: u16,
            belpin_idx: u32,
            name_idx: u32,
            delay: DelayPair,
        }
        struct ParsedBel {
            name_idx: u32,
            type_idx: u32,
            category: u16,
            pins: Vec<u32>,
        }
        struct ParsedSitePip {
            inpin_idx: u32,
            outpin_idx: u32,
            delay: DelayPair,
        }
        struct ParsedSiteWire {
            name_idx: u32,
            pins: Vec<u32>,
        }
        struct ParsedSiteType {
            name_idx: u32,
            bel_pins: Vec<ParsedBelPin>,
            site_pins: Vec<ParsedSitePin>,
            bels: Vec<ParsedBel>,
            site_pips: Vec<ParsedSitePip>,
            site_wires: Vec<ParsedSiteWire>,
        }

        let mut site_types: Vec<ParsedSiteType> = Vec::new();
        if let Some(stl) = root.get_list(dr::DEVICE_PTR_SITE_TYPE_LIST)? {
            site_types.reserve(stl.len().min(65_536));
            for i in 0..stl.len() {
                let st = stl.get_struct(i)?;
                let name_idx = st.get_u32(dr::SITE_TYPE_U32_NAME);
                let _ = get_str(name_idx, "siteType.name")?;

                let mut bel_pins = Vec::new();
                if let Some(bpl) = st.get_list(dr::SITE_TYPE_PTR_BEL_PINS)? {
                    bel_pins.reserve(bpl.len().min(65_536));
                    for k in 0..bpl.len() {
                        let bp = bpl.get_struct(k)?;
                        let bp_name = bp.get_u32(dr::BEL_PIN_U32_NAME);
                        let bp_bel = bp.get_u32(dr::BEL_PIN_U32_BEL);
                        let _ = get_str(bp_name, "belPin.name")?;
                        let _ = get_str(bp_bel, "belPin.bel")?;
                        bel_pins.push(ParsedBelPin {
                            name_idx: bp_name,
                            bel_name_idx: bp_bel,
                        });
                    }
                }

                let mut site_pins = Vec::new();
                if let Some(spl) = st.get_list(dr::SITE_TYPE_PTR_PINS)? {
                    site_pins.reserve(spl.len().min(65_536));
                    for k in 0..spl.len() {
                        let sp = spl.get_struct(k)?;
                        let sp_name = sp.get_u32(dr::SITE_PIN_U32_NAME);
                        let _ = get_str(sp_name, "sitePin.name")?;
                        let delay = if let Some(cm) = sp.get_struct(dr::SITE_PIN_PTR_DELAY)? {
                            decode_corner_model_delay_ps(cm)?.unwrap_or(DelayPair {
                                min: DelayPs(10),
                                max: DelayPs(20),
                            })
                        } else {
                            DelayPair {
                                min: DelayPs(10),
                                max: DelayPs(20),
                            }
                        };
                        site_pins.push(ParsedSitePin {
                            dir: sp.get_u16(dr::SITE_PIN_U16_DIR),
                            belpin_idx: sp.get_u32(dr::SITE_PIN_U32_BELPIN),
                            name_idx: sp_name,
                            delay,
                        });
                    }
                }

                let mut bels_t = Vec::new();
                if let Some(bl) = st.get_list(dr::SITE_TYPE_PTR_BELS)? {
                    bels_t.reserve(bl.len().min(65_536));
                    for k in 0..bl.len() {
                        let b = bl.get_struct(k)?;
                        let b_name = b.get_u32(dr::BEL_U32_NAME);
                        let b_type = b.get_u32(dr::BEL_U32_TYPE);
                        let _ = get_str(b_name, "bel.name")?;
                        let _ = get_str(b_type, "bel.type")?;
                        let category = b.get_u16(dr::BEL_U16_CATEGORY);
                        let mut pins = Vec::new();
                        if let Some(pl) = b.get_list(dr::BEL_PTR_PINS)? {
                            pins.reserve(pl.len().min(65_536));
                            for p in 0..pl.len() {
                                pins.push(pl.get_u32(p)?);
                            }
                        }
                        bels_t.push(ParsedBel {
                            name_idx: b_name,
                            type_idx: b_type,
                            category,
                            pins,
                        });
                    }
                }

                let mut site_pips = Vec::new();
                if let Some(sppl) = st.get_list(dr::SITE_TYPE_PTR_SITE_PIPS)? {
                    site_pips.reserve(sppl.len().min(65_536));
                    for k in 0..sppl.len() {
                        let sp = sppl.get_struct(k)?;
                        let delay = if let Some(cm) = sp.get_struct(dr::SITE_PIP_PTR_DELAY)? {
                            decode_corner_model_delay_ps(cm)?.unwrap_or(DelayPair {
                                min: DelayPs(15),
                                max: DelayPs(25),
                            })
                        } else {
                            DelayPair {
                                min: DelayPs(15),
                                max: DelayPs(25),
                            }
                        };
                        site_pips.push(ParsedSitePip {
                            inpin_idx: sp.get_u32(dr::SITE_PIP_U32_INPIN),
                            outpin_idx: sp.get_u32(dr::SITE_PIP_U32_OUTPIN),
                            delay,
                        });
                    }
                }

                let mut site_wires = Vec::new();
                if let Some(swl) = st.get_list(dr::SITE_TYPE_PTR_SITE_WIRES)? {
                    site_wires.reserve(swl.len().min(65_536));
                    for k in 0..swl.len() {
                        let sw = swl.get_struct(k)?;
                        let sw_name = sw.get_u32(dr::SITE_WIRE_U32_NAME);
                        let _ = get_str(sw_name, "siteWire.name")?;
                        let mut pins = Vec::new();
                        if let Some(pl) = sw.get_list(dr::SITE_WIRE_PTR_PINS)? {
                            pins.reserve(pl.len().min(65_536));
                            for p in 0..pl.len() {
                                pins.push(pl.get_u32(p)?);
                            }
                        }
                        site_wires.push(ParsedSiteWire {
                            name_idx: sw_name,
                            pins,
                        });
                    }
                }

                site_types.push(ParsedSiteType {
                    name_idx,
                    bel_pins,
                    site_pins,
                    bels: bels_t,
                    site_pips,
                    site_wires,
                });
            }
        }

        // 3. Decode TileType templates.
        struct ParsedSiteInTile {
            primary_type: u32,
            primary_pins_to_tile_wires: Vec<u32>,
        }
        struct ParsedTilePip {
            wire0: u32,
            wire1: u32,
            directional: bool,
            is_pseudo: bool,
            timing_idx: u32,
        }
        struct ParsedTileType {
            name_idx: u32,
            site_types: Vec<ParsedSiteInTile>,
            wires: Vec<u32>,
            pips: Vec<ParsedTilePip>,
        }

        let mut tile_types: Vec<ParsedTileType> = Vec::new();
        if let Some(ttl) = root.get_list(dr::DEVICE_PTR_TILE_TYPE_LIST)? {
            tile_types.reserve(ttl.len().min(65_536));
            for i in 0..ttl.len() {
                let tt = ttl.get_struct(i)?;
                let name_idx = tt.get_u32(dr::TILE_TYPE_U32_NAME);
                let _ = get_str(name_idx, "tileType.name")?;

                let mut st_in_tile = Vec::new();
                if let Some(stl) = tt.get_list(dr::TILE_TYPE_PTR_SITE_TYPES)? {
                    st_in_tile.reserve(stl.len().min(65_536));
                    for k in 0..stl.len() {
                        let sit = stl.get_struct(k)?;
                        let primary_type = sit.get_u32(dr::SITE_IN_TILE_U32_PRIMARY_TYPE);
                        let mut pin_wires = Vec::new();
                        if let Some(pwl) =
                            sit.get_list(dr::SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES)?
                        {
                            pin_wires.reserve(pwl.len().min(65_536));
                            for p in 0..pwl.len() {
                                pin_wires.push(pwl.get_u32(p)?);
                            }
                        }
                        st_in_tile.push(ParsedSiteInTile {
                            primary_type,
                            primary_pins_to_tile_wires: pin_wires,
                        });
                    }
                }

                let mut tt_wires = Vec::new();
                if let Some(wl) = tt.get_list(dr::TILE_TYPE_PTR_WIRES)? {
                    tt_wires.reserve(wl.len().min(65_536));
                    for k in 0..wl.len() {
                        let w_str = wl.get_u32(k)?;
                        let _ = get_str(w_str, "tileType.wires")?;
                        tt_wires.push(w_str);
                    }
                }

                let mut tt_pips = Vec::new();
                if let Some(pl) = tt.get_list(dr::TILE_TYPE_PTR_PIPS)? {
                    tt_pips.reserve(pl.len().min(65_536));
                    for k in 0..pl.len() {
                        let p = pl.get_struct(k)?;
                        let wire0 = p.get_u32(dr::PIP_U32_WIRE0);
                        let wire1 = p.get_u32(dr::PIP_U32_WIRE1);
                        let directional = p.get_bool(dr::PIP_BIT_DIRECTIONAL);
                        let pseudo_tag = p.get_u16(dr::PIP_U16_PSEUDO_TAG);
                        let timing_idx = p.get_u32(dr::PIP_U32_TIMING);
                        tt_pips.push(ParsedTilePip {
                            wire0,
                            wire1,
                            directional,
                            is_pseudo: pseudo_tag == dr::PIP_TAG_PSEUDO_CELLS,
                            timing_idx,
                        });
                    }
                }

                tile_types.push(ParsedTileType {
                    name_idx,
                    site_types: st_in_tile,
                    wires: tt_wires,
                    pips: tt_pips,
                });
            }
        }

        // 4. First pass over tileList to gather tile coordinates for node construction.
        struct ParsedTileSite {
            name_idx: u32,
            type_in_tile_idx: u32,
        }
        struct ParsedTile {
            name_idx: u32,
            tile_type_idx: u32,
            coord: TileCoord,
            sites: Vec<ParsedTileSite>,
        }
        let mut parsed_tiles: Vec<ParsedTile> = Vec::new();
        let mut tile_name_to_coord: FxHashMap<u32, TileCoord> = FxHashMap::default();
        let mut width = 0u16;
        let mut height = 0u16;
        if let Some(tl) = root.get_list(dr::DEVICE_PTR_TILE_LIST)? {
            parsed_tiles.reserve(tl.len().min(65_536));
            for i in 0..tl.len() {
                let t = tl.get_struct(i)?;
                let name_idx = t.get_u32(dr::TILE_U32_NAME);
                let _ = get_str(name_idx, "tile.name")?;
                let tile_type_idx = t.get_u32(dr::TILE_U32_TYPE);
                let row = t.get_u16(dr::TILE_U16_ROW);
                let col = t.get_u16(dr::TILE_U16_COL);
                let coord = TileCoord { x: col, y: row };
                width = width.max(col.saturating_add(1));
                height = height.max(row.saturating_add(1));
                tile_name_to_coord.insert(name_idx, coord);

                let mut sites = Vec::new();
                if let Some(sl) = t.get_list(dr::TILE_PTR_SITES)? {
                    sites.reserve(sl.len().min(65_536));
                    for k in 0..sl.len() {
                        let s = sl.get_struct(k)?;
                        let s_name = s.get_u32(dr::SITE_U32_NAME);
                        let _ = get_str(s_name, "site.name")?;
                        sites.push(ParsedTileSite {
                            name_idx: s_name,
                            type_in_tile_idx: s.get_u32(dr::SITE_U32_TYPE),
                        });
                    }
                }
                parsed_tiles.push(ParsedTile {
                    name_idx,
                    tile_type_idx,
                    coord,
                    sites,
                });
            }
        }

        // 5. Decode global wires and nodes; build (tile_str_idx, wire_str_idx) -> WireId map.
        let mut global_wires: Vec<(u32, u32)> = Vec::new();
        if let Some(wl) = root.get_list(dr::DEVICE_PTR_WIRES)? {
            global_wires.reserve(wl.len().min(65_536));
            for i in 0..wl.len() {
                let w = wl.get_struct(i)?;
                let tile_str = w.get_u32(dr::WIRE_U32_TILE);
                let wire_str = w.get_u32(dr::WIRE_U32_WIRE);
                let _ = get_str(tile_str, "wire.tile")?;
                let _ = get_str(wire_str, "wire.wire")?;
                global_wires.push((tile_str, wire_str));
            }
        }

        // Materialization caps to prevent template-expansion amplification and checked u32 IDs.
        const MAX_DEVICE_NODES: usize = 16_000_000;
        const MAX_DEVICE_BELS: usize = 8_000_000;
        const MAX_DEVICE_PIPS: usize = 64_000_000;

        let check_next_wire = |len: usize| -> Result<WireId, InterchangeError> {
            if len >= MAX_DEVICE_NODES {
                return Err(InterchangeError::InvalidDevice(format!(
                    "device node count exceeds limit {MAX_DEVICE_NODES}"
                )));
            }
            u32::try_from(len)
                .map(WireId)
                .map_err(|_| InterchangeError::InvalidDevice("node ID overflow".into()))
        };
        let check_next_bel = |len: usize| -> Result<BelId, InterchangeError> {
            if len >= MAX_DEVICE_BELS {
                return Err(InterchangeError::InvalidDevice(format!(
                    "device BEL count exceeds limit {MAX_DEVICE_BELS}"
                )));
            }
            u32::try_from(len)
                .map(BelId)
                .map_err(|_| InterchangeError::InvalidDevice("BEL ID overflow".into()))
        };
        let check_next_pip = |len: usize| -> Result<PipId, InterchangeError> {
            if len >= MAX_DEVICE_PIPS {
                return Err(InterchangeError::InvalidDevice(format!(
                    "device PIP count exceeds limit {MAX_DEVICE_PIPS}"
                )));
            }
            u32::try_from(len)
                .map(PipId)
                .map_err(|_| InterchangeError::InvalidDevice("PIP ID overflow".into()))
        };

        let mut nodes: Vec<InterchangeNode> = Vec::new();
        let mut tile_wire_to_node: FxHashMap<(u32, u32), WireId> = FxHashMap::default();
        if let Some(nl) = root.get_list(dr::DEVICE_PTR_NODES)? {
            nl.expect_composite()?;
            if nl.len() > MAX_DEVICE_NODES {
                return Err(InterchangeError::InvalidDevice(format!(
                    "device global node count {} exceeds limit {MAX_DEVICE_NODES}",
                    nl.len()
                )));
            }
            nodes.reserve(nl.len().min(65_536));
            for i in 0..nl.len() {
                let n = nl.get_struct(i)?;
                let id = check_next_wire(nodes.len())?;
                let mut tws = Vec::new();
                if let Some(nwl) = n.get_list(dr::NODE_PTR_WIRES)? {
                    tws.reserve(nwl.len().min(65_536));
                    for k in 0..nwl.len() {
                        let gw_idx = nwl.get_u32(k)? as usize;
                        let &(tile_str, wire_str) = global_wires.get(gw_idx).ok_or_else(|| {
                            InterchangeError::InvalidDevice(format!(
                                "node {i} references out-of-bounds global wire {gw_idx}"
                            ))
                        })?;
                        let coord = tile_name_to_coord
                            .get(&tile_str)
                            .copied()
                            .unwrap_or(TileCoord { x: 0, y: 0 });
                        tile_wire_to_node.insert((tile_str, wire_str), id);
                        tws.push(TileWire {
                            tile_name: str_list[tile_str as usize].clone(),
                            wire_name: str_list[wire_str as usize].clone(),
                            coord,
                        });
                    }
                }
                let (name, coord) = if let Some(first) = tws.first() {
                    (
                        format!("{}/{}", first.tile_name, first.wire_name),
                        first.coord,
                    )
                } else {
                    (format!("NODE_{i}"), TileCoord { x: 0, y: 0 })
                };
                nodes.push(InterchangeNode {
                    id,
                    name,
                    coord,
                    tile_wires: tws,
                    downhill: Vec::new(),
                });
            }
        }

        // 6. Instantiate tiles, sites, site wires, site pins, site PIPs, BELs, and tile PIPs.
        let mut tiles: Vec<InterchangeTile> = Vec::with_capacity(parsed_tiles.len().min(65_536));
        let mut bels: Vec<InterchangeBel> = Vec::new();
        let mut pips: Vec<InterchangePip> = Vec::new();
        let mut site_bel_to_id: FxHashMap<(String, String), BelId> = FxHashMap::default();
        let mut site_first_bel: FxHashMap<String, BelId> = FxHashMap::default();

        for pt in &parsed_tiles {
            let tile_name = str_list[pt.name_idx as usize].clone();
            let tt = tile_types.get(pt.tile_type_idx as usize).ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "tile `{tile_name}` references out-of-bounds tileType {}",
                    pt.tile_type_idx
                ))
            })?;
            let tile_type_name = str_list[tt.name_idx as usize].clone();
            let mut tile_sites = Vec::with_capacity(pt.sites.len());
            let mut z_cursor = 0u16;

            for ps in &pt.sites {
                let site_name = str_list[ps.name_idx as usize].clone();
                let sit = tt
                    .site_types
                    .get(ps.type_in_tile_idx as usize)
                    .ok_or_else(|| {
                        InterchangeError::InvalidDevice(format!(
                            "site `{site_name}` references out-of-bounds siteTypeInTileType {}",
                            ps.type_in_tile_idx
                        ))
                    })?;
                let st = site_types.get(sit.primary_type as usize).ok_or_else(|| {
                    InterchangeError::InvalidDevice(format!(
                        "site `{site_name}` references out-of-bounds primary SiteType {}",
                        sit.primary_type
                    ))
                })?;
                let site_type_name = str_list[st.name_idx as usize].clone();

                // Create one InterchangeNode per SiteWire and map belPin index -> WireId.
                let mut belpin_to_wire: Vec<Option<WireId>> = vec![None; st.bel_pins.len()];
                for sw in &st.site_wires {
                    let sw_name = &str_list[sw.name_idx as usize];
                    let wid = check_next_wire(nodes.len())?;
                    nodes.push(InterchangeNode {
                        id: wid,
                        name: format!("{site_name}/{sw_name}"),
                        coord: pt.coord,
                        tile_wires: vec![TileWire {
                            tile_name: tile_name.clone(),
                            wire_name: format!("{site_name}.{sw_name}"),
                            coord: pt.coord,
                        }],
                        downhill: Vec::new(),
                    });
                    for &bp_idx in &sw.pins {
                        if let Some(slot) = belpin_to_wire.get_mut(bp_idx as usize) {
                            *slot = Some(wid);
                        }
                    }
                }

                // Connect SitePins to tile wires via SiteTypeInTileType.primaryPinsToTileWires.
                for (pin_idx, sp) in st.site_pins.iter().enumerate() {
                    let Some(&tile_wire_str_idx) = sit.primary_pins_to_tile_wires.get(pin_idx)
                    else {
                        continue;
                    };
                    let Some(&tile_node) = tile_wire_to_node.get(&(pt.name_idx, tile_wire_str_idx))
                    else {
                        continue;
                    };
                    let Some(site_wire) =
                        belpin_to_wire.get(sp.belpin_idx as usize).and_then(|w| *w)
                    else {
                        continue;
                    };
                    let pin_name = str_list[sp.name_idx as usize].clone();
                    let tile_wire_name = str_list
                        .get(tile_wire_str_idx as usize)
                        .cloned()
                        .unwrap_or_default();
                    let mut push_site_pin_edge =
                        |src: WireId, dst: WireId| -> Result<(), InterchangeError> {
                            let pid = check_next_pip(pips.len())?;
                            pips.push(InterchangePip {
                                id: pid,
                                tile_name: tile_name.clone(),
                                src,
                                dst,
                                src_wire_name: tile_wire_name.clone(),
                                dst_wire_name: pin_name.clone(),
                                directional: true,
                                delay: sp.delay,
                                kind: PipKind::SitePin {
                                    site_name: site_name.clone(),
                                    pin_name: pin_name.clone(),
                                },
                            });
                            nodes[src.0 as usize].downhill.push(pid);
                            Ok(())
                        };
                    match sp.dir {
                        dr::DIR_INPUT => push_site_pin_edge(tile_node, site_wire)?,
                        dr::DIR_OUTPUT => push_site_pin_edge(site_wire, tile_node)?,
                        dr::DIR_INOUT => {
                            push_site_pin_edge(tile_node, site_wire)?;
                            push_site_pin_edge(site_wire, tile_node)?;
                        }
                        _ => {}
                    }
                }

                // Instantiate intra-site SitePIPs.
                for spip in &st.site_pips {
                    let Some(in_wire) =
                        belpin_to_wire.get(spip.inpin_idx as usize).and_then(|w| *w)
                    else {
                        continue;
                    };
                    let Some(out_wire) = belpin_to_wire
                        .get(spip.outpin_idx as usize)
                        .and_then(|w| *w)
                    else {
                        continue;
                    };
                    if in_wire == out_wire {
                        continue;
                    }
                    let Some(in_bp) = st.bel_pins.get(spip.inpin_idx as usize) else {
                        continue;
                    };
                    let routing_bel = str_list[in_bp.bel_name_idx as usize].clone();
                    let in_pin_name = str_list[in_bp.name_idx as usize].clone();
                    let out_pin_name = st
                        .bel_pins
                        .get(spip.outpin_idx as usize)
                        .map(|bp| str_list[bp.name_idx as usize].clone())
                        .unwrap_or_default();
                    let pid = check_next_pip(pips.len())?;
                    pips.push(InterchangePip {
                        id: pid,
                        tile_name: tile_name.clone(),
                        src: in_wire,
                        dst: out_wire,
                        src_wire_name: in_pin_name.clone(),
                        dst_wire_name: out_pin_name,
                        directional: true,
                        delay: spip.delay,
                        kind: PipKind::SitePip {
                            site_name: site_name.clone(),
                            bel_name: routing_bel,
                            pin_name: in_pin_name,
                            is_inverting: false,
                        },
                    });
                    nodes[in_wire.0 as usize].downhill.push(pid);
                }

                // Instantiate logic BELs (and PAD site-port BELs for package pin binding).
                let mut site_bels = Vec::new();
                for bel in &st.bels {
                    let bel_name = str_list[bel.name_idx as usize].clone();
                    let bel_type = str_list[bel.type_idx as usize].clone();
                    let is_placeable = bel.category == dr::BEL_CAT_LOGIC
                        || (bel.category == dr::BEL_CAT_SITE_PORT && bel_type == "PAD");
                    if !is_placeable {
                        continue;
                    }
                    let mut pins = BTreeMap::new();
                    for &bp_idx in &bel.pins {
                        if let (Some(bp), Some(Some(wid))) = (
                            st.bel_pins.get(bp_idx as usize),
                            belpin_to_wire.get(bp_idx as usize),
                        ) {
                            pins.insert(str_list[bp.name_idx as usize].clone(), *wid);
                        }
                    }
                    let bel_id = check_next_bel(bels.len())?;
                    site_bel_to_id.insert((site_name.clone(), bel_name.clone()), bel_id);
                    site_first_bel.entry(site_name.clone()).or_insert(bel_id);
                    bels.push(InterchangeBel {
                        id: bel_id,
                        tile_name: tile_name.clone(),
                        site_name: site_name.clone(),
                        site_type: site_type_name.clone(),
                        bel_name,
                        kind: bel_type,
                        coord: pt.coord,
                        z: z_cursor,
                        pins,
                    });
                    z_cursor = z_cursor.saturating_add(1);
                    site_bels.push(bel_id);
                }

                tile_sites.push(InterchangeSite {
                    name: site_name,
                    site_type: site_type_name,
                    bels: site_bels,
                });
            }

            // Instantiate tile-level PIPs.
            for tpip in &tt.pips {
                if tpip.is_pseudo {
                    continue;
                }
                let Some(&w0_str) = tt.wires.get(tpip.wire0 as usize) else {
                    continue;
                };
                let Some(&w1_str) = tt.wires.get(tpip.wire1 as usize) else {
                    continue;
                };
                let Some(&src_node) = tile_wire_to_node.get(&(pt.name_idx, w0_str)) else {
                    continue;
                };
                let Some(&dst_node) = tile_wire_to_node.get(&(pt.name_idx, w1_str)) else {
                    continue;
                };
                let w0_name = str_list[w0_str as usize].clone();
                let w1_name = str_list[w1_str as usize].clone();
                let delay = pip_timings
                    .get(tpip.timing_idx as usize)
                    .copied()
                    .unwrap_or(DelayPair {
                        min: DelayPs(35),
                        max: DelayPs(55),
                    });

                let fwd_id = check_next_pip(pips.len())?;
                pips.push(InterchangePip {
                    id: fwd_id,
                    tile_name: tile_name.clone(),
                    src: src_node,
                    dst: dst_node,
                    src_wire_name: w0_name.clone(),
                    dst_wire_name: w1_name.clone(),
                    directional: tpip.directional,
                    delay,
                    kind: PipKind::TilePip { forward: true },
                });
                nodes[src_node.0 as usize].downhill.push(fwd_id);

                if !tpip.directional {
                    let rev_id = check_next_pip(pips.len())?;
                    pips.push(InterchangePip {
                        id: rev_id,
                        tile_name: tile_name.clone(),
                        src: dst_node,
                        dst: src_node,
                        src_wire_name: w0_name,
                        dst_wire_name: w1_name,
                        directional: false,
                        delay,
                        kind: PipKind::TilePip { forward: false },
                    });
                    nodes[dst_node.0 as usize].downhill.push(rev_id);
                }
            }

            tiles.push(InterchangeTile {
                name: tile_name,
                tile_type: tile_type_name,
                coord: pt.coord,
                sites: tile_sites,
            });
        }

        // 7. Decode CellBelMapping table (both commonPins and parameterPins, preserving 1-to-many).
        let mut cell_bel_maps: BTreeMap<String, Vec<CellBelPinMap>> = BTreeMap::new();
        if let Some(cbml) = root.get_list(dr::DEVICE_PTR_CELL_BEL_MAP)? {
            for i in 0..cbml.len() {
                let cbm = cbml.get_struct(i)?;
                let cell_name =
                    get_str(cbm.get_u32(dr::CELL_BEL_MAP_U32_CELL), "cellBelMap.cell")?.to_owned();
                if let Some(cpl) = cbm.get_list(dr::CELL_BEL_MAP_PTR_COMMON_PINS)? {
                    for k in 0..cpl.len() {
                        let cp = cpl.get_struct(k)?;
                        let mut pin_map: BTreeMap<String, Vec<String>> = BTreeMap::new();
                        if let Some(pl) = cp.get_list(dr::COMMON_PIN_MAPS_PTR_PINS)? {
                            for p in 0..pl.len() {
                                let pe = pl.get_struct(p)?;
                                let cpin = get_str(
                                    pe.get_u32(dr::CELL_BEL_PIN_ENTRY_U32_CELL_PIN),
                                    "cellBelPin.cellPin",
                                )?
                                .to_owned();
                                let bpin = get_str(
                                    pe.get_u32(dr::CELL_BEL_PIN_ENTRY_U32_BEL_PIN),
                                    "cellBelPin.belPin",
                                )?
                                .to_owned();
                                let entry = pin_map.entry(cpin).or_default();
                                if !entry.contains(&bpin) {
                                    entry.push(bpin);
                                }
                            }
                        }
                        if let Some(stl) = cp.get_list(dr::COMMON_PIN_MAPS_PTR_SITE_TYPES)? {
                            for s in 0..stl.len() {
                                let ste = stl.get_struct(s)?;
                                let st_name = get_str(
                                    ste.get_u32(dr::SITE_TYPE_BEL_ENTRY_U32_SITE_TYPE),
                                    "siteTypeBelEntry.siteType",
                                )?
                                .to_owned();
                                let mut bel_names = Vec::new();
                                if let Some(bl) = ste.get_list(dr::SITE_TYPE_BEL_ENTRY_PTR_BELS)? {
                                    for b in 0..bl.len() {
                                        bel_names.push(
                                            get_str(bl.get_u32(b)?, "siteTypeBelEntry.bels")?
                                                .to_owned(),
                                        );
                                    }
                                }
                                cell_bel_maps.entry(cell_name.clone()).or_default().push(
                                    CellBelPinMap {
                                        site_type: st_name,
                                        bels: bel_names,
                                        parameter: None,
                                        pin_map: pin_map.clone(),
                                    },
                                );
                            }
                        }
                    }
                }
                if let Some(ppl) = cbm.get_list(dr::CELL_BEL_MAP_PTR_PARAMETER_PINS)? {
                    for k in 0..ppl.len() {
                        let pp = ppl.get_struct(k)?;
                        let mut pin_map: BTreeMap<String, Vec<String>> = BTreeMap::new();
                        if let Some(pl) = pp.get_list(dr::PARAM_PIN_MAPS_PTR_PINS)? {
                            for p in 0..pl.len() {
                                let pe = pl.get_struct(p)?;
                                let cpin = get_str(
                                    pe.get_u32(dr::CELL_BEL_PIN_ENTRY_U32_CELL_PIN),
                                    "paramPin.cellPin",
                                )?
                                .to_owned();
                                let bpin = get_str(
                                    pe.get_u32(dr::CELL_BEL_PIN_ENTRY_U32_BEL_PIN),
                                    "paramPin.belPin",
                                )?
                                .to_owned();
                                let entry = pin_map.entry(cpin).or_default();
                                if !entry.contains(&bpin) {
                                    entry.push(bpin);
                                }
                            }
                        }
                        if let Some(pstl) = pp.get_list(dr::PARAM_PIN_MAPS_PTR_PARAM_SITE_TYPES)? {
                            for s in 0..pstl.len() {
                                let pste = pstl.get_struct(s)?;
                                let bel_name = get_str(
                                    pste.get_u32(dr::PARAM_SITE_TYPE_BEL_U32_BEL),
                                    "paramSiteTypeBel.bel",
                                )?
                                .to_owned();
                                let st_name = get_str(
                                    pste.get_u32(dr::PARAM_SITE_TYPE_BEL_U32_SITE_TYPE),
                                    "paramSiteTypeBel.siteType",
                                )?
                                .to_owned();
                                let param = if let Some(pe) =
                                    pste.get_struct(dr::PARAM_SITE_TYPE_BEL_PTR_PARAMETER)?
                                {
                                    let (pk, pv) = decode_property_entry(pe, &str_list)?;
                                    Some((pk, prop_value_to_string(&pv)))
                                } else {
                                    None
                                };
                                cell_bel_maps.entry(cell_name.clone()).or_default().push(
                                    CellBelPinMap {
                                        site_type: st_name,
                                        bels: vec![bel_name],
                                        parameter: param,
                                        pin_map: pin_map.clone(),
                                    },
                                );
                            }
                        }
                    }
                }
            }
        }

        // 8. Decode Packages & PackagePins (select first package if present).
        let mut package = String::new();
        let mut speed_grade = String::new();
        let mut package_pins = Vec::new();
        if let Some(pkgs) = root.get_list(dr::DEVICE_PTR_PACKAGES)?
            && !pkgs.is_empty()
        {
            let pkg = pkgs.get_struct(0)?;
            package = get_str(pkg.get_u32(dr::PACKAGE_U32_NAME), "package.name")?.to_owned();
            if let Some(grades) = pkg.get_list(dr::PACKAGE_PTR_GRADES)?
                && !grades.is_empty()
            {
                let g = grades.get_struct(0)?;
                speed_grade =
                    get_str(g.get_u32(dr::GRADE_U32_SPEED_GRADE), "grade.speedGrade")?.to_owned();
            }
            if let Some(ppl) = pkg.get_list(dr::PACKAGE_PTR_PINS)? {
                package_pins.reserve(ppl.len().min(65_536));
                for i in 0..ppl.len() {
                    let pp = ppl.get_struct(i)?;
                    let pin_name =
                        get_str(pp.get_u32(dr::PACKAGE_PIN_U32_NAME), "packagePin.name")?
                            .to_owned();
                    let has_site = pp.get_u16(dr::PACKAGE_PIN_U16_SITE_TAG) == 1;
                    let has_bel = pp.get_u16(dr::PACKAGE_PIN_U16_BEL_TAG) == 1;
                    if !has_site {
                        continue;
                    }
                    let site_name =
                        get_str(pp.get_u32(dr::PACKAGE_PIN_U32_SITE), "packagePin.site")?
                            .to_owned();
                    let resolved_bel = if has_bel {
                        let bel_name =
                            get_str(pp.get_u32(dr::PACKAGE_PIN_U32_BEL), "packagePin.bel")?
                                .to_owned();
                        // Strict lookup: do NOT silently fall back to an unrelated BEL if named BEL is missing.
                        // Keep the exact referenced BEL (including PAD); `pin_bel_for_cell` selects
                        // the compatible placeable I/O buffer BEL in `site_name` at pack time.
                        site_bel_to_id.get(&(site_name.clone(), bel_name)).copied()
                    } else {
                        site_first_bel.get(&site_name).copied()
                    };
                    if let Some(bel_id) = resolved_bel {
                        package_pins.push(PackagePin {
                            pin_name,
                            site_name,
                            bel_id,
                        });
                    }
                }
            }
        }

        // 9. Decode Constants metadata.
        let mut constants = DeviceConstants::default();
        if let Some(c) = root.get_struct(dr::DEVICE_PTR_CONSTANTS)? {
            if let Ok(s) = get_str(c.get_u32(dr::CONSTANTS_U32_GND_CELL_TYPE), "gndCellType") {
                constants.gnd_cell_type = s.to_owned();
            }
            if let Ok(s) = get_str(c.get_u32(dr::CONSTANTS_U32_GND_CELL_PIN), "gndCellPin") {
                constants.gnd_cell_pin = s.to_owned();
            }
            if let Ok(s) = get_str(c.get_u32(dr::CONSTANTS_U32_VCC_CELL_TYPE), "vccCellType") {
                constants.vcc_cell_type = s.to_owned();
            }
            if let Ok(s) = get_str(c.get_u32(dr::CONSTANTS_U32_VCC_CELL_PIN), "vccCellPin") {
                constants.vcc_cell_pin = s.to_owned();
            }
            if c.get_u16(dr::CONSTANTS_U16_GND_NET_NAME_TAG) == 1 {
                constants.gnd_net_name = Some(
                    get_str(c.get_u32(dr::CONSTANTS_U32_GND_NET_NAME), "gndNetName")?.to_owned(),
                );
            }
            if c.get_u16(dr::CONSTANTS_U16_VCC_NET_NAME_TAG) == 1 {
                constants.vcc_net_name = Some(
                    get_str(c.get_u32(dr::CONSTANTS_U32_VCC_NET_NAME), "vccNetName")?.to_owned(),
                );
            }
            if let Some(ssl) = c.get_list(dr::CONSTANTS_PTR_SITE_SOURCES)? {
                for i in 0..ssl.len() {
                    let ss = ssl.get_struct(i)?;
                    let st = get_str(
                        ss.get_u32(dr::SITE_CONST_SRC_U32_SITE_TYPE),
                        "siteConst.siteType",
                    )?
                    .to_owned();
                    let bel = get_str(ss.get_u32(dr::SITE_CONST_SRC_U32_BEL), "siteConst.bel")?
                        .to_owned();
                    let bp = get_str(
                        ss.get_u32(dr::SITE_CONST_SRC_U32_BEL_PIN),
                        "siteConst.belPin",
                    )?
                    .to_owned();
                    let is_vcc = ss.get_u16(dr::SITE_CONST_SRC_U16_CONSTANT) == dr::CONST_VCC;
                    constants.site_sources.push((st, bel, bp, is_vcc));
                }
            }
            if let Some(nsl) = c.get_list(dr::CONSTANTS_PTR_NODE_SOURCES)? {
                for i in 0..nsl.len() {
                    let ns = nsl.get_struct(i)?;
                    let tile = get_str(ns.get_u32(dr::NODE_CONST_SRC_U32_TILE), "nodeConst.tile")?
                        .to_owned();
                    let wire = get_str(ns.get_u32(dr::NODE_CONST_SRC_U32_WIRE), "nodeConst.wire")?
                        .to_owned();
                    let is_vcc = ns.get_u16(dr::NODE_CONST_SRC_U16_CONSTANT) == dr::CONST_VCC;
                    constants.node_sources.push((tile, wire, is_vcc));
                }
            }
        }

        let mut dev = Self {
            meta: DeviceMeta {
                family: "interchange".into(),
                part,
                package,
                speed_grade,
                source_version: "chips-alliance-fpga-interchange-v1".into(),
                width,
                height,
            },
            tiles,
            bels,
            nodes,
            pips,
            package_pins,
            cell_bel_maps,
            constants,
            pin_to_bel: FxHashMap::default(),
        };
        dev.rebuild_indices()?;
        Ok(dev)
    }

    /// Decode an upstream CHIPS Alliance `LogicalNetlist.capnp` binary stream
    /// (gzipped or raw, unpacked or packed).
    pub fn decode_upstream_logical_netlist(
        bytes: &[u8],
        packed: bool,
    ) -> Result<UpstreamLogicalNetlist, InterchangeError> {
        let msg = MessageReader::from_bytes_auto(bytes, packed, ReaderOptions::default())?;
        let root = msg.root_struct()?;

        let name = root.get_text(ln::NETLIST_PTR_NAME)?;
        let mut str_list: Vec<String> = Vec::new();
        if let Some(sl) = root.get_list(ln::NETLIST_PTR_STR_LIST)? {
            str_list.reserve(sl.len().min(65_536));
            for i in 0..sl.len() {
                str_list.push(sl.get_text(i)?);
            }
        }
        let get_str = |idx: u32, ctx: &str| -> Result<String, InterchangeError> {
            str_list.get(idx as usize).cloned().ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "{ctx}: LogicalNetlist string index {idx} out of bounds (len {})",
                    str_list.len()
                ))
            })
        };

        let props = decode_property_map(root.get_struct(ln::NETLIST_PTR_PROP_MAP)?, &str_list)?;

        let mut ports = Vec::new();
        if let Some(pl) = root.get_list(ln::NETLIST_PTR_PORT_LIST)? {
            ports.reserve(pl.len().min(65_536));
            for i in 0..pl.len() {
                let p = pl.get_struct(i)?;
                let pname = get_str(p.get_u32(ln::PORT_U32_NAME), "port.name")?;
                let dir = match p.get_u16(ln::PORT_U16_DIR) {
                    dr::DIR_INPUT => PortDir::Input,
                    dr::DIR_OUTPUT => PortDir::Output,
                    dr::DIR_INOUT => PortDir::Inout,
                    other => {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "unknown LogicalNetlist Port.dir enum value {other}"
                        )));
                    }
                };
                let pprops = decode_property_map(p.get_struct(ln::PORT_PTR_PROP_MAP)?, &str_list)?;
                let bus = match p.get_u16(ln::PORT_U16_BUS_TAG) {
                    ln::PORT_TAG_BIT => None,
                    ln::PORT_TAG_BUS => {
                        let b = p.get_struct(ln::PORT_PTR_BUS)?.ok_or_else(|| {
                            InterchangeError::InvalidDevice("Port.bus variant has null Bus".into())
                        })?;
                        Some((b.get_u32(ln::BUS_U32_START), b.get_u32(ln::BUS_U32_END)))
                    }
                    other => {
                        return Err(InterchangeError::InvalidDevice(format!(
                            "unknown Port union tag {other}"
                        )));
                    }
                };
                ports.push(UpstreamPort {
                    name: pname,
                    dir,
                    bus,
                    props: pprops,
                });
            }
        }

        let mut cell_decls = Vec::new();
        if let Some(cdl) = root.get_list(ln::NETLIST_PTR_CELL_DECLS)? {
            cell_decls.reserve(cdl.len().min(65_536));
            for i in 0..cdl.len() {
                let cd = cdl.get_struct(i)?;
                let dname = get_str(cd.get_u32(ln::CELL_DECL_U32_NAME), "cellDecl.name")?;
                let view = get_str(cd.get_u32(ln::CELL_DECL_U32_VIEW), "cellDecl.view")?;
                let lib = get_str(cd.get_u32(ln::CELL_DECL_U32_LIB), "cellDecl.lib")?;
                let dprops =
                    decode_property_map(cd.get_struct(ln::CELL_DECL_PTR_PROP_MAP)?, &str_list)?;
                let mut dports = Vec::new();
                if let Some(dpl) = cd.get_list(ln::CELL_DECL_PTR_PORTS)? {
                    dports.reserve(dpl.len().min(65_536));
                    for k in 0..dpl.len() {
                        dports.push(dpl.get_u32(k)?);
                    }
                }
                cell_decls.push(UpstreamCellDecl {
                    name: dname,
                    view,
                    lib,
                    ports: dports,
                    props: dprops,
                });
            }
        }

        let decode_inst = |ci: StructReader<'_>| -> Result<UpstreamCellInst, InterchangeError> {
            Ok(UpstreamCellInst {
                name: get_str(ci.get_u32(ln::CELL_INST_U32_NAME), "cellInst.name")?,
                view: get_str(ci.get_u32(ln::CELL_INST_U32_VIEW), "cellInst.view")?,
                cell_decl: ci.get_u32(ln::CELL_INST_U32_CELL),
                props: decode_property_map(ci.get_struct(ln::CELL_INST_PTR_PROP_MAP)?, &str_list)?,
            })
        };

        let top_inst = root
            .get_struct(ln::NETLIST_PTR_TOP_INST)?
            .map(decode_inst)
            .transpose()?;

        let mut insts = Vec::new();
        if let Some(il) = root.get_list(ln::NETLIST_PTR_INST_LIST)? {
            insts.reserve(il.len().min(65_536));
            for i in 0..il.len() {
                insts.push(decode_inst(il.get_struct(i)?)?);
            }
        }

        let mut cells = Vec::new();
        if let Some(cl) = root.get_list(ln::NETLIST_PTR_CELL_LIST)? {
            cells.reserve(cl.len().min(65_536));
            for i in 0..cl.len() {
                let c = cl.get_struct(i)?;
                let decl_index = c.get_u32(ln::CELL_U32_INDEX);
                let mut cinsts = Vec::new();
                if let Some(cil) = c.get_list(ln::CELL_PTR_INSTS)? {
                    cinsts.reserve(cil.len().min(65_536));
                    for k in 0..cil.len() {
                        cinsts.push(cil.get_u32(k)?);
                    }
                }
                let mut cnets = Vec::new();
                if let Some(cnl) = c.get_list(ln::CELL_PTR_NETS)? {
                    cnets.reserve(cnl.len().min(65_536));
                    for k in 0..cnl.len() {
                        let n = cnl.get_struct(k)?;
                        let nname = get_str(n.get_u32(ln::NET_U32_NAME), "net.name")?;
                        let nprops =
                            decode_property_map(n.get_struct(ln::NET_PTR_PROP_MAP)?, &str_list)?;
                        let mut port_insts = Vec::new();
                        if let Some(pil) = n.get_list(ln::NET_PTR_PORT_INSTS)? {
                            port_insts.reserve(pil.len().min(65_536));
                            for p in 0..pil.len() {
                                let pi = pil.get_struct(p)?;
                                let port = pi.get_u32(ln::PORT_INST_U32_PORT);
                                let bus_idx = match pi.get_u16(ln::PORT_INST_U16_BUS_IDX_TAG) {
                                    ln::PORT_INST_TAG_SINGLE_BIT => None,
                                    ln::PORT_INST_TAG_IDX => {
                                        Some(pi.get_u32(ln::PORT_INST_U32_IDX))
                                    }
                                    other => {
                                        return Err(InterchangeError::InvalidDevice(format!(
                                            "unknown PortInstance.busIdx tag {other}"
                                        )));
                                    }
                                };
                                let inst = match pi.get_u16(ln::PORT_INST_U16_OWNER_TAG) {
                                    ln::PORT_INST_TAG_EXT_PORT => None,
                                    ln::PORT_INST_TAG_INST => {
                                        Some(pi.get_u32(ln::PORT_INST_U32_INST))
                                    }
                                    other => {
                                        return Err(InterchangeError::InvalidDevice(format!(
                                            "unknown PortInstance owner tag {other}"
                                        )));
                                    }
                                };
                                port_insts.push(UpstreamPortInst {
                                    port,
                                    bus_idx,
                                    inst,
                                });
                            }
                        }
                        cnets.push(UpstreamNet {
                            name: nname,
                            port_insts,
                            props: nprops,
                        });
                    }
                }
                cells.push(UpstreamCell {
                    decl_index,
                    insts: cinsts,
                    nets: cnets,
                });
            }
        }

        Ok(UpstreamLogicalNetlist {
            name,
            props,
            ports,
            cell_decls,
            top_inst,
            insts,
            cells,
        })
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
                kind: PipKind::TilePip { forward: true },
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
            cell_bel_maps: BTreeMap::new(),
            constants: DeviceConstants::default(),
            pin_to_bel: FxHashMap::default(),
        };
        dev.rebuild_indices()
            .expect("synthetic grid has valid pins");
        dev
    }

    /// Build a synthetic Xilinx 7-series (`xc7a35t`-inspired) FPGA Interchange device
    /// of dimensions `width x height` (minimum `4 x 4`) exercising realistic Xilinx
    /// primitives:
    /// - Perimeter `IOB33` sites with `IOB` BELs and package pins `A1`, `A2`, ...
    /// - `BUFGCTRL` site on `(0, 0)` + `VCC` / `GND` tie-off sites
    /// - `MMCME2_ADV` and `PLLE2_ADV` sites on `(0, 1)`
    /// - Interior `CLBLL_L` tiles with **two** independent `SLICEL` sites per tile
    ///   (`SLICE_X{2*x}Y{y}`, `SLICE_X{2*x+1}Y{y}`), each with 4× `LUT6` (`A6LUT..D6LUT`),
    ///   4× `FDRE` (`AFF..DFF`), and 1× `CARRY4` with vertical `CO3 -> CIN` dedicated carry PIPs
    /// - `RAMB36E1` + two overlapping `RAMB18E1` sites on column `width - 2`
    /// - `DSP48E1` sites on column `1`
    pub fn synthetic_7series_grid(width: u16, height: u16) -> Self {
        let width = width.max(4);
        let height = height.max(4);

        let mut tiles = Vec::with_capacity((width as usize) * (height as usize));
        let mut bels: Vec<InterchangeBel> = Vec::new();
        let mut nodes: Vec<InterchangeNode> = Vec::new();
        let mut pips: Vec<InterchangePip> = Vec::new();
        let mut package_pins: Vec<PackagePin> = Vec::new();

        const TRACKS: usize = 8;
        let mut tile_tracks: FxHashMap<(u16, u16), [WireId; TRACKS]> = FxHashMap::default();
        // Track CARRY4 (x, y, slice_idx) -> (ci_wire, co3_wire) for vertical carry chain PIPs.
        let mut carry_wires: FxHashMap<(u16, u16, u16), (WireId, WireId)> = FxHashMap::default();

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
                       max_ps: i32,
                       kind: PipKind|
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
                kind,
            });
            nodes[src.0 as usize].downhill.push(id);
            id
        };

        let mut pin_counter = 0usize;
        for y in 0..height {
            for x in 0..width {
                let coord = TileCoord { x, y };
                let is_border = x == 0 || y == 0 || x + 1 == width || y + 1 == height;
                let tile_type = if is_border { "LIOB33" } else { "CLBLL_L" };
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
                        add_pip(
                            &mut nodes,
                            &mut pips,
                            &tile_name,
                            t,
                            w_i,
                            70,
                            95,
                            PipKind::TilePip { forward: true },
                        );
                        add_pip(
                            &mut nodes,
                            &mut pips,
                            &tile_name,
                            t,
                            w_t,
                            70,
                            95,
                            PipKind::TilePip { forward: true },
                        );
                        add_pip(
                            &mut nodes,
                            &mut pips,
                            &tile_name,
                            w_o,
                            t,
                            70,
                            95,
                            PipKind::TilePip { forward: true },
                        );
                    }
                    pins.insert("I".into(), w_i);
                    pins.insert("O".into(), w_o);
                    pins.insert("T".into(), w_t);
                    let bel_id = BelId(bels.len() as u32);
                    bels.push(InterchangeBel {
                        id: bel_id,
                        tile_name: tile_name.clone(),
                        site_name: site_name.clone(),
                        site_type: "IOB33".into(),
                        bel_name: "IOB".into(),
                        kind: "IOB".into(),
                        coord,
                        z: 0,
                        pins,
                    });
                    sites.push(InterchangeSite {
                        name: site_name.clone(),
                        site_type: "IOB33".into(),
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

                    if x == 0 && y == 0 {
                        // BUFGCTRL
                        let bufg_site = "BUFGCTRL_X0Y0".to_owned();
                        let mut bpins = BTreeMap::new();
                        for p in ["I0", "CE0"] {
                            let w = add_node(&mut nodes, &tile_name, format!("BUFG_{p}"), coord);
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    t,
                                    w,
                                    40,
                                    55,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            bpins.insert(p.into(), w);
                        }
                        let bo = add_node(&mut nodes, &tile_name, "BUFG_O".into(), coord);
                        for &t in &tracks {
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                bo,
                                t,
                                35,
                                50,
                                PipKind::TilePip { forward: true },
                            );
                        }
                        bpins.insert("O".into(), bo);
                        let bufg_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: bufg_id,
                            tile_name: tile_name.clone(),
                            site_name: bufg_site.clone(),
                            site_type: "BUFGCTRL".into(),
                            bel_name: "BUFGCTRL".into(),
                            kind: "BUFGCTRL".into(),
                            coord,
                            z: 1,
                            pins: bpins,
                        });
                        sites.push(InterchangeSite {
                            name: bufg_site,
                            site_type: "BUFGCTRL".into(),
                            bels: vec![bufg_id],
                        });

                        // VCC and GND tie-off BELs
                        for (idx, (tie_kind, tie_pin)) in
                            [("VCC", "P"), ("GND", "G")].into_iter().enumerate()
                        {
                            let tie_site = format!("TIEOFF_X0Y{idx}");
                            let w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("{tie_kind}_{tie_pin}"),
                                coord,
                            );
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    w,
                                    t,
                                    5,
                                    10,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            let mut tpins = BTreeMap::new();
                            tpins.insert(tie_pin.into(), w);
                            let tid = BelId(bels.len() as u32);
                            bels.push(InterchangeBel {
                                id: tid,
                                tile_name: tile_name.clone(),
                                site_name: tie_site.clone(),
                                site_type: "TIEOFF".into(),
                                bel_name: tie_kind.into(),
                                kind: tie_kind.into(),
                                coord,
                                z: (2 + idx) as u16,
                                pins: tpins,
                            });
                            sites.push(InterchangeSite {
                                name: tie_site,
                                site_type: "TIEOFF".into(),
                                bels: vec![tid],
                            });
                        }
                    } else if x == 0 && y == 1 {
                        // MMCME2_ADV and PLLE2_ADV
                        for (idx, cmt_kind) in ["MMCME2_ADV", "PLLE2_ADV"].into_iter().enumerate() {
                            let cmt_site = format!("{cmt_kind}_X0Y0");
                            let mut cpins = BTreeMap::new();
                            for p in ["CLKIN1", "CLKFBIN", "RST"] {
                                let w = add_node(
                                    &mut nodes,
                                    &tile_name,
                                    format!("{cmt_kind}_{p}"),
                                    coord,
                                );
                                for &t in &tracks {
                                    add_pip(
                                        &mut nodes,
                                        &mut pips,
                                        &tile_name,
                                        t,
                                        w,
                                        50,
                                        70,
                                        PipKind::TilePip { forward: true },
                                    );
                                }
                                cpins.insert(p.into(), w);
                            }
                            for p in ["CLKOUT0", "CLKOUT1", "CLKFBOUT", "LOCKED"] {
                                let w = add_node(
                                    &mut nodes,
                                    &tile_name,
                                    format!("{cmt_kind}_{p}"),
                                    coord,
                                );
                                for &t in &tracks {
                                    add_pip(
                                        &mut nodes,
                                        &mut pips,
                                        &tile_name,
                                        w,
                                        t,
                                        50,
                                        70,
                                        PipKind::TilePip { forward: true },
                                    );
                                }
                                cpins.insert(p.into(), w);
                            }
                            let cid = BelId(bels.len() as u32);
                            bels.push(InterchangeBel {
                                id: cid,
                                tile_name: tile_name.clone(),
                                site_name: cmt_site.clone(),
                                site_type: cmt_kind.into(),
                                bel_name: cmt_kind.into(),
                                kind: cmt_kind.into(),
                                coord,
                                z: (1 + idx) as u16,
                                pins: cpins,
                            });
                            sites.push(InterchangeSite {
                                name: cmt_site,
                                site_type: cmt_kind.into(),
                                bels: vec![cid],
                            });
                        }
                    }
                } else {
                    // Two SLICEL sites per CLB tile (7-series layout).
                    const SLICE_STRIDE: u16 = 16;
                    for slice_idx in 0..2u16 {
                        let site_name = format!("SLICE_X{}Y{y}", x * 2 + slice_idx);
                        let z_base = slice_idx * SLICE_STRIDE;
                        let mut site_bels = Vec::new();
                        let letters = ['A', 'B', 'C', 'D'];
                        let mut lut_o6_wires = [WireId(0); 4];

                        for (slot_idx, letter) in letters.into_iter().enumerate() {
                            let lut_z = z_base + (slot_idx as u16) * 2;
                            let ff_z = lut_z + 1;

                            let mut lut_pins = BTreeMap::new();
                            for i in 1..=6 {
                                let pn = format!("A{i}");
                                let w = add_node(
                                    &mut nodes,
                                    &tile_name,
                                    format!("S{slice_idx}_{letter}6LUT_{pn}"),
                                    coord,
                                );
                                for &t in &tracks {
                                    add_pip(
                                        &mut nodes,
                                        &mut pips,
                                        &tile_name,
                                        t,
                                        w,
                                        55,
                                        80,
                                        PipKind::TilePip { forward: true },
                                    );
                                }
                                lut_pins.insert(pn, w);
                            }
                            let lut_o6 = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_{letter}6LUT_O6"),
                                coord,
                            );
                            lut_o6_wires[slot_idx] = lut_o6;
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    lut_o6,
                                    t,
                                    50,
                                    75,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            lut_pins.insert("O6".into(), lut_o6);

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
                            let ff_d = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_{letter}FF_D"),
                                coord,
                            );
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                lut_o6,
                                ff_d,
                                20,
                                32,
                                PipKind::SitePip {
                                    site_name: site_name.clone(),
                                    bel_name: format!("{letter}FFMUX"),
                                    pin_name: "O6".into(),
                                    is_inverting: false,
                                },
                            );
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    t,
                                    ff_d,
                                    55,
                                    80,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            ff_pins.insert("D".into(), ff_d);

                            for ctrl in ["CK", "CE", "SR"] {
                                let w = add_node(
                                    &mut nodes,
                                    &tile_name,
                                    format!("S{slice_idx}_{letter}FF_{ctrl}"),
                                    coord,
                                );
                                for &t in &tracks {
                                    add_pip(
                                        &mut nodes,
                                        &mut pips,
                                        &tile_name,
                                        t,
                                        w,
                                        45,
                                        65,
                                        PipKind::TilePip { forward: true },
                                    );
                                }
                                ff_pins.insert(ctrl.into(), w);
                            }
                            let ff_q = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_{letter}FF_Q"),
                                coord,
                            );
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    ff_q,
                                    t,
                                    50,
                                    70,
                                    PipKind::TilePip { forward: true },
                                );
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

                        // CARRY4 at z = z_base + 8.
                        let mut carry_pins = BTreeMap::new();
                        let ci_w = add_node(
                            &mut nodes,
                            &tile_name,
                            format!("S{slice_idx}_CARRY4_CIN"),
                            coord,
                        );
                        let cyinit_w = add_node(
                            &mut nodes,
                            &tile_name,
                            format!("S{slice_idx}_CARRY4_CYINIT"),
                            coord,
                        );
                        for &t in &tracks {
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                t,
                                ci_w,
                                40,
                                60,
                                PipKind::TilePip { forward: true },
                            );
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                t,
                                cyinit_w,
                                40,
                                60,
                                PipKind::TilePip { forward: true },
                            );
                        }
                        carry_pins.insert("CIN".into(), ci_w);
                        carry_pins.insert("CYINIT".into(), cyinit_w);
                        let mut co3_w = WireId(0);
                        for (bit, &lut_o6_w) in lut_o6_wires.iter().enumerate() {
                            let s_w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_CARRY4_S{bit}"),
                                coord,
                            );
                            // Fast direct intra-slice LUT O6 -> CARRY4.S[bit].
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                lut_o6_w,
                                s_w,
                                15,
                                25,
                                PipKind::SitePip {
                                    site_name: site_name.clone(),
                                    bel_name: "CARRY4".into(),
                                    pin_name: format!("S{bit}"),
                                    is_inverting: false,
                                },
                            );
                            let di_w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_CARRY4_DI{bit}"),
                                coord,
                            );
                            let o_w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_CARRY4_O{bit}"),
                                coord,
                            );
                            let co_w = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("S{slice_idx}_CARRY4_CO{bit}"),
                                coord,
                            );
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    t,
                                    s_w,
                                    45,
                                    65,
                                    PipKind::TilePip { forward: true },
                                );
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    t,
                                    di_w,
                                    45,
                                    65,
                                    PipKind::TilePip { forward: true },
                                );
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    o_w,
                                    t,
                                    45,
                                    65,
                                    PipKind::TilePip { forward: true },
                                );
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    co_w,
                                    t,
                                    45,
                                    65,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            carry_pins.insert(format!("S{bit}"), s_w);
                            carry_pins.insert(format!("DI{bit}"), di_w);
                            carry_pins.insert(format!("O{bit}"), o_w);
                            carry_pins.insert(format!("CO{bit}"), co_w);
                            if bit == 3 {
                                co3_w = co_w;
                            }
                        }
                        carry_wires.insert((x, y, slice_idx), (ci_w, co3_w));
                        let carry_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: carry_id,
                            tile_name: tile_name.clone(),
                            site_name: site_name.clone(),
                            site_type: "SLICEL".into(),
                            bel_name: "CARRY4".into(),
                            kind: "CARRY4".into(),
                            coord,
                            z: z_base + 8,
                            pins: carry_pins,
                        });
                        site_bels.push(carry_id);

                        sites.push(InterchangeSite {
                            name: site_name,
                            site_type: "SLICEL".into(),
                            bels: site_bels,
                        });
                    }

                    // DSP48E1 on column 1.
                    if x == 1 {
                        let dsp_site = format!("DSP48_X0Y{y}");
                        let mut dpins = BTreeMap::new();
                        for p in [
                            "CLK", "A0", "B0", "C0", "CEA1", "CEB1", "CEP", "RSTA", "RSTP",
                        ] {
                            let w = add_node(&mut nodes, &tile_name, format!("DSP_{p}"), coord);
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    t,
                                    w,
                                    65,
                                    95,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            dpins.insert(p.into(), w);
                        }
                        let po = add_node(&mut nodes, &tile_name, "DSP_P0".into(), coord);
                        for &t in &tracks {
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                po,
                                t,
                                65,
                                95,
                                PipKind::TilePip { forward: true },
                            );
                        }
                        dpins.insert("P0".into(), po);
                        let dsp_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: dsp_id,
                            tile_name: tile_name.clone(),
                            site_name: dsp_site.clone(),
                            site_type: "DSP48E1".into(),
                            bel_name: "DSP48E1".into(),
                            kind: "DSP48E1".into(),
                            coord,
                            z: 32,
                            pins: dpins,
                        });
                        sites.push(InterchangeSite {
                            name: dsp_site,
                            site_type: "DSP48E1".into(),
                            bels: vec![dsp_id],
                        });
                    }

                    // RAMB36E1 + two overlapping RAMB18E1 BELs on column width - 2.
                    if x + 2 == width {
                        let bram36_site = format!("RAMB36_X0Y{y}");
                        let mut r36_pins = BTreeMap::new();
                        for p in [
                            "CLKARDCLK",
                            "CLKBWRCLK",
                            "ADDRARDADDR0",
                            "DIADI0",
                            "ENARDEN",
                        ] {
                            let w = add_node(&mut nodes, &tile_name, format!("RAMB36_{p}"), coord);
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    t,
                                    w,
                                    75,
                                    110,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            r36_pins.insert(p.into(), w);
                        }
                        let do36 = add_node(&mut nodes, &tile_name, "RAMB36_DOADO0".into(), coord);
                        for &t in &tracks {
                            add_pip(
                                &mut nodes,
                                &mut pips,
                                &tile_name,
                                do36,
                                t,
                                75,
                                110,
                                PipKind::TilePip { forward: true },
                            );
                        }
                        r36_pins.insert("DOADO0".into(), do36);
                        let r36_id = BelId(bels.len() as u32);
                        bels.push(InterchangeBel {
                            id: r36_id,
                            tile_name: tile_name.clone(),
                            site_name: bram36_site.clone(),
                            site_type: "RAMBFIFO36E1".into(),
                            bel_name: "RAMB36E1".into(),
                            kind: "RAMB36E1".into(),
                            coord,
                            z: 33,
                            pins: r36_pins,
                        });
                        sites.push(InterchangeSite {
                            name: bram36_site,
                            site_type: "RAMBFIFO36E1".into(),
                            bels: vec![r36_id],
                        });

                        for half in 0..2u16 {
                            let bram18_site = format!("RAMB18_X0Y{}", y * 2 + half);
                            let mut r18_pins = BTreeMap::new();
                            for p in [
                                "CLKARDCLK",
                                "CLKBWRCLK",
                                "ADDRARDADDR0",
                                "DIADI0",
                                "ENARDEN",
                            ] {
                                let w = add_node(
                                    &mut nodes,
                                    &tile_name,
                                    format!("RAMB18_{half}_{p}"),
                                    coord,
                                );
                                for &t in &tracks {
                                    add_pip(
                                        &mut nodes,
                                        &mut pips,
                                        &tile_name,
                                        t,
                                        w,
                                        70,
                                        105,
                                        PipKind::TilePip { forward: true },
                                    );
                                }
                                r18_pins.insert(p.into(), w);
                            }
                            let do18 = add_node(
                                &mut nodes,
                                &tile_name,
                                format!("RAMB18_{half}_DOADO0"),
                                coord,
                            );
                            for &t in &tracks {
                                add_pip(
                                    &mut nodes,
                                    &mut pips,
                                    &tile_name,
                                    do18,
                                    t,
                                    70,
                                    105,
                                    PipKind::TilePip { forward: true },
                                );
                            }
                            r18_pins.insert("DOADO0".into(), do18);
                            let r18_id = BelId(bels.len() as u32);
                            bels.push(InterchangeBel {
                                id: r18_id,
                                tile_name: tile_name.clone(),
                                site_name: bram18_site.clone(),
                                site_type: "RAMB18E1".into(),
                                bel_name: "RAMB18E1".into(),
                                kind: "RAMB18E1".into(),
                                coord,
                                z: 34 + half,
                                pins: r18_pins,
                            });
                            sites.push(InterchangeSite {
                                name: bram18_site,
                                site_type: "RAMB18E1".into(),
                                bels: vec![r18_id],
                            });
                        }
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

        // Dedicated vertical carry-chain CO3 -> CIN PIPs between vertically adjacent slices.
        for (&(x, y, slice_idx), &(_, co3)) in &carry_wires {
            if let Some(&(next_ci, _)) = carry_wires.get(&(x, y + 1, slice_idx)) {
                let tile_name = format!("CLBLL_L_X{x}Y{y}");
                add_pip(
                    &mut nodes,
                    &mut pips,
                    &tile_name,
                    co3,
                    next_ci,
                    18,
                    28,
                    PipKind::TilePip { forward: true },
                );
            }
        }

        // Inter-tile Manhattan routing PIPs.
        for y in 0..height {
            for x in 0..width {
                let src_tracks = tile_tracks[&(x, y)];
                let tile_name = format!("INT_L_X{x}Y{y}");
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
                                85,
                                125,
                                PipKind::TilePip { forward: true },
                            );
                        }
                    }
                }
            }
        }

        let mut dev = Self {
            meta: DeviceMeta {
                family: "interchange".into(),
                part: format!("xc7a35tcpg236-1-synth-{width}x{height}"),
                package: "cpg236".into(),
                speed_grade: "-1".into(),
                source_version: "siloom-interchange-7series-v1".into(),
                width,
                height,
            },
            tiles,
            bels,
            nodes,
            pips,
            package_pins,
            cell_bel_maps: BTreeMap::new(),
            constants: DeviceConstants {
                gnd_cell_type: "GND".into(),
                gnd_cell_pin: "G".into(),
                vcc_cell_type: "VCC".into(),
                vcc_cell_pin: "P".into(),
                gnd_net_name: Some("GLOBAL_LOGIC0".into()),
                vcc_net_name: Some("GLOBAL_LOGIC1".into()),
                site_sources: Vec::new(),
                node_sources: Vec::new(),
            },
            pin_to_bel: FxHashMap::default(),
        };
        dev.rebuild_indices()
            .expect("synthetic 7-series grid has valid pins");
        dev
    }
}

/// Decode a `CornerModel` struct into a `(min, max)` [`DelayPair`] in picoseconds.
///
/// Upstream FPGA Interchange timing values are in SI seconds (e.g. `4.5e-11` s = 45 ps).
fn decode_corner_model_delay_ps(
    cm: StructReader<'_>,
) -> Result<Option<DelayPair>, InterchangeError> {
    let extract_vals = |cv: StructReader<'_>| -> (Option<f32>, Option<f32>, Option<f32>) {
        let min = (cv.get_u16(dr::CORNER_VALUES_U16_MIN_TAG) == 1)
            .then(|| cv.get_f32(dr::CORNER_VALUES_F32_MIN));
        let typ = (cv.get_u16(dr::CORNER_VALUES_U16_TYP_TAG) == 1)
            .then(|| cv.get_f32(dr::CORNER_VALUES_F32_TYP));
        let max = (cv.get_u16(dr::CORNER_VALUES_U16_MAX_TAG) == 1)
            .then(|| cv.get_f32(dr::CORNER_VALUES_F32_MAX));
        (min, typ, max)
    };

    let fast = if cm.get_u16(dr::CORNER_MODEL_U16_FAST_TAG) == 1 {
        cm.get_struct(dr::CORNER_MODEL_PTR_FAST)?.map(extract_vals)
    } else {
        None
    };
    let slow = if cm.get_u16(dr::CORNER_MODEL_U16_SLOW_TAG) == 1 {
        cm.get_struct(dr::CORNER_MODEL_PTR_SLOW)?.map(extract_vals)
    } else {
        None
    };

    let min_s = fast
        .and_then(|(mn, ty, mx)| mn.or(ty).or(mx))
        .or_else(|| slow.and_then(|(mn, ty, mx)| mn.or(ty).or(mx)));
    let max_s = slow
        .and_then(|(mn, ty, mx)| mx.or(ty).or(mn))
        .or_else(|| fast.and_then(|(mn, ty, mx)| mx.or(ty).or(mn)));

    let (Some(lo), Some(hi)) = (min_s, max_s) else {
        return Ok(None);
    };
    let to_ps = |v: f32| -> i32 {
        if !v.is_finite() {
            return 0;
        }
        // SI seconds (< 1e-3) -> picoseconds.
        let ps = (v as f64) * 1e12;
        ps.round().clamp(i32::MIN as f64, i32::MAX as f64) as i32
    };
    let lo_ps = to_ps(lo);
    let hi_ps = to_ps(hi).max(lo_ps);
    Ok(Some(DelayPair {
        min: DelayPs(lo_ps),
        max: DelayPs(hi_ps),
    }))
}

fn decode_property_entry(
    e: StructReader<'_>,
    str_list: &[String],
) -> Result<(String, UpstreamPropValue), InterchangeError> {
    let key_idx = e.get_u32(ln::PROP_ENTRY_U32_KEY);
    let key = str_list.get(key_idx as usize).cloned().ok_or_else(|| {
        InterchangeError::InvalidDevice(format!(
            "PropertyMap key string index {key_idx} out of bounds"
        ))
    })?;
    let val = match e.get_u16(ln::PROP_ENTRY_U16_TAG) {
        ln::PROP_ENTRY_TAG_TEXT => {
            let v_idx = e.get_u32(ln::PROP_ENTRY_U32_TEXT_OR_INT);
            let s = str_list.get(v_idx as usize).cloned().ok_or_else(|| {
                InterchangeError::InvalidDevice(format!(
                    "PropertyMap textValue string index {v_idx} out of bounds"
                ))
            })?;
            UpstreamPropValue::Text(s)
        }
        ln::PROP_ENTRY_TAG_INT => UpstreamPropValue::Int(e.get_i32(ln::PROP_ENTRY_U32_TEXT_OR_INT)),
        ln::PROP_ENTRY_TAG_BOOL => UpstreamPropValue::Bool(e.get_bool(ln::PROP_ENTRY_BIT_BOOL)),
        ln::PROP_ENTRY_TAG_BITSTRING => {
            let bs = e.get_struct(ln::PROP_ENTRY_PTR_BITSTRING)?.ok_or_else(|| {
                InterchangeError::InvalidDevice(
                    "PropertyMap bitstringValue has null Bitstring".into(),
                )
            })?;
            let width = bs.get_u32(ln::BITSTRING_U32_WIDTH);
            let data = bs
                .get_list(ln::BITSTRING_PTR_DATA)?
                .map(|l| l.as_bytes())
                .transpose()?
                .unwrap_or_default();
            UpstreamPropValue::Bitstring { width, data }
        }
        other => {
            return Err(InterchangeError::InvalidDevice(format!(
                "unknown PropertyMap.Entry union tag {other}"
            )));
        }
    };
    Ok((key, val))
}

fn decode_property_map(
    pm: Option<StructReader<'_>>,
    str_list: &[String],
) -> Result<BTreeMap<String, UpstreamPropValue>, InterchangeError> {
    let mut out = BTreeMap::new();
    let Some(pm) = pm else {
        return Ok(out);
    };
    let Some(entries) = pm.get_list(ln::PROP_MAP_PTR_ENTRIES)? else {
        return Ok(out);
    };
    for i in 0..entries.len() {
        let (key, val) = decode_property_entry(entries.get_struct(i)?, str_list)?;
        out.insert(key, val);
    }
    Ok(out)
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
