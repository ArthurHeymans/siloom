//! Storage-neutral physical device query API (`DeviceView`), `Arch` trait,
//! independent `archcheck` legality validator, and a synthetic grid fixture.

use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId, Netlist};
use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use thiserror::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct BelId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct WireId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct PipId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(C)]
pub struct TileCoord {
    pub x: u16,
    pub y: u16,
}

/// Delay in picoseconds.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[repr(transparent)]
pub struct DelayPs(pub i32);

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[repr(C)]
pub struct DelayPair {
    pub min: DelayPs,
    pub max: DelayPs,
}

impl DelayPair {
    pub const fn uniform(ps: i32) -> Self {
        Self {
            min: DelayPs(ps),
            max: DelayPs(ps),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceMeta {
    pub family: String,
    pub part: String,
    pub package: String,
    pub speed_grade: String,
    pub source_version: String,
    pub width: u16,
    pub height: u16,
}

/// Pre-baked downhill edge for zero-copy router CSR access.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(C)]
pub struct FastEdge {
    pub dst: WireId,
    pub pip: PipId,
    pub delay_max: i32,
}

/// Borrowed zero-copy routing graph slices exposed by binary chip archives so
/// the router can bypass `PreparedGraph` reconstruction on startup.
#[derive(Clone, Copy)]
pub struct FastRouterGraph<'a> {
    pub width: u16,
    pub height: u16,
    pub wire_coords: &'a [TileCoord],
    pub downhill_offsets: &'a [u32],
    pub downhill_edges: &'a [FastEdge],
    pub pip_src: &'a [WireId],
    pub pip_dst: &'a [WireId],
    pub pip_delay_max: &'a [i32],
    pub fabric_h_per_tile: i64,
    pub global_h_per_tile: i64,
}

/// Storage-neutral device query API.
///
/// Both the flat Gate-0 [`ChipDb`] and future tile-deduplicated `rkyv` archives
/// implement this trait without leaking owned `Vec` layouts downstream.
pub trait DeviceView: Send + Sync {
    fn meta(&self) -> &DeviceMeta;
    fn num_bels(&self) -> usize;
    fn num_wires(&self) -> usize;
    fn num_pips(&self) -> usize;

    fn bel_kind(&self, bel: BelId) -> Option<&str>;
    fn bel_coord(&self, bel: BelId) -> Option<TileCoord>;
    fn bel_z(&self, bel: BelId) -> Option<u16>;
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId>;
    /// Enumerate all `(pin_name, wire_id)` pairs on `bel` (deterministic order).
    fn bel_pins(&self, bel: BelId) -> Vec<(&str, WireId)>;

    fn wire_coord(&self, wire: WireId) -> Option<TileCoord>;
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]>;

    fn pip_src(&self, pip: PipId) -> Option<WireId>;
    fn pip_dst(&self, pip: PipId) -> Option<WireId>;
    fn pip_delay(&self, pip: PipId) -> Option<DelayPair>;

    /// Optional pre-baked zero-copy CSR routing graph.
    fn fast_router_graph(&self) -> Option<FastRouterGraph<'_>> {
        None
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BelInfo {
    pub id: BelId,
    pub name: String,
    pub kind: String,
    pub coord: TileCoord,
    pub z: u16,
    pub pins: BTreeMap<String, WireId>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WireInfo {
    pub id: WireId,
    pub name: String,
    pub coord: TileCoord,
    pub uphill: Vec<PipId>,
    pub downhill: Vec<PipId>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PipInfo {
    pub id: PipId,
    pub src: WireId,
    pub dst: WireId,
    pub delay: DelayPair,
}

/// Reference in-memory physical device graph implementing [`DeviceView`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChipDb {
    pub meta: DeviceMeta,
    pub bels: Vec<BelInfo>,
    pub wires: Vec<WireInfo>,
    pub pips: Vec<PipInfo>,
}

impl DeviceView for ChipDb {
    fn meta(&self) -> &DeviceMeta {
        &self.meta
    }
    fn num_bels(&self) -> usize {
        self.bels.len()
    }
    fn num_wires(&self) -> usize {
        self.wires.len()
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
        self.wires.get(wire.0 as usize).map(|w| w.coord)
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        self.wires
            .get(wire.0 as usize)
            .map(|w| w.downhill.as_slice())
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

impl ChipDb {
    /// Build a deterministic `width x height` synthetic FPGA grid with 8
    /// routing tracks per tile for Gate-0 tests & parallel crate development.
    pub fn mock_grid(width: u16, height: u16) -> Self {
        let mut db = ChipDb {
            meta: DeviceMeta {
                family: "mock".into(),
                part: format!("MOCK_{width}x{height}"),
                package: "VIRTUAL".into(),
                speed_grade: "C1".into(),
                source_version: "gate0-fixture".into(),
                width,
                height,
            },
            bels: Vec::new(),
            wires: Vec::new(),
            pips: Vec::new(),
        };

        const TRACKS: usize = 8;
        let mut tile_tracks: HashMap<(u16, u16), [WireId; TRACKS]> = HashMap::new();

        let add_wire = |db: &mut ChipDb, name: String, coord: TileCoord| -> WireId {
            let id = WireId(db.wires.len() as u32);
            db.wires.push(WireInfo {
                id,
                name,
                coord,
                uphill: Vec::new(),
                downhill: Vec::new(),
            });
            id
        };

        let add_pip = |db: &mut ChipDb, src: WireId, dst: WireId, delay_ps: i32| -> PipId {
            let id = PipId(db.pips.len() as u32);
            db.pips.push(PipInfo {
                id,
                src,
                dst,
                delay: DelayPair {
                    min: DelayPs((delay_ps * 8) / 10),
                    max: DelayPs(delay_ps),
                },
            });
            db.wires[src.0 as usize].downhill.push(id);
            db.wires[dst.0 as usize].uphill.push(id);
            id
        };

        for y in 0..height {
            for x in 0..width {
                let coord = TileCoord { x, y };
                let mut tracks = [WireId(0); TRACKS];
                for (t, slot) in tracks.iter_mut().enumerate() {
                    *slot = add_wire(&mut db, format!("X{x}Y{y}_T{t}"), coord);
                }
                tile_tracks.insert((x, y), tracks);

                for z in 0..2u16 {
                    let mut pins = BTreeMap::new();
                    for p in ["I0", "I1", "I2", "I3"] {
                        let w = add_wire(&mut db, format!("X{x}Y{y}_LUT{z}_{p}"), coord);
                        for &t in &tracks {
                            add_pip(&mut db, t, w, 120);
                        }
                        pins.insert(p.to_owned(), w);
                    }
                    let out_w = add_wire(&mut db, format!("X{x}Y{y}_LUT{z}_F"), coord);
                    for &t in &tracks {
                        add_pip(&mut db, out_w, t, 100);
                    }
                    pins.insert("F".to_owned(), out_w);

                    let id = BelId(db.bels.len() as u32);
                    db.bels.push(BelInfo {
                        id,
                        name: format!("X{x}Y{y}_LUT{z}"),
                        kind: "LUT4".into(),
                        coord,
                        z,
                        pins,
                    });
                }

                {
                    let mut pins = BTreeMap::new();
                    for p in ["D", "CLK"] {
                        let w = add_wire(&mut db, format!("X{x}Y{y}_DFF_{p}"), coord);
                        for &t in &tracks {
                            add_pip(&mut db, t, w, 110);
                        }
                        pins.insert(p.to_owned(), w);
                    }
                    let q_w = add_wire(&mut db, format!("X{x}Y{y}_DFF_Q"), coord);
                    for &t in &tracks {
                        add_pip(&mut db, q_w, t, 100);
                    }
                    pins.insert("Q".to_owned(), q_w);

                    let id = BelId(db.bels.len() as u32);
                    db.bels.push(BelInfo {
                        id,
                        name: format!("X{x}Y{y}_DFF"),
                        kind: "DFF".into(),
                        coord,
                        z: 2,
                        pins,
                    });
                }

                if x == 0 || y == 0 || x + 1 == width || y + 1 == height {
                    let mut pins = BTreeMap::new();
                    let i_w = add_wire(&mut db, format!("X{x}Y{y}_IOB_I"), coord);
                    let o_w = add_wire(&mut db, format!("X{x}Y{y}_IOB_O"), coord);
                    for &t in &tracks {
                        add_pip(&mut db, t, i_w, 150);
                        add_pip(&mut db, o_w, t, 150);
                    }
                    pins.insert("I".to_owned(), i_w);
                    pins.insert("O".to_owned(), o_w);

                    let id = BelId(db.bels.len() as u32);
                    db.bels.push(BelInfo {
                        id,
                        name: format!("X{x}Y{y}_IOB"),
                        kind: "IOB".into(),
                        coord,
                        z: 3,
                        pins,
                    });
                }
            }
        }

        for y in 0..height {
            for x in 0..width {
                let src_tracks = tile_tracks[&(x, y)];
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
                            add_pip(&mut db, src_w, dst_tracks[dt], 250);
                        }
                    }
                }
            }
        }

        db
    }
}

/// Compact CSR spatial index mapping each tile `(x, y)` to the slice of `BelId`s
/// located on that tile, enabling O(1) affected-tile legality checks during placement.
#[derive(Debug, Clone)]
pub struct TileBelIndex {
    width: usize,
    height: usize,
    offsets: Vec<u32>,
    bels: Vec<BelId>,
}

impl TileBelIndex {
    pub fn build(db: &dyn DeviceView) -> Self {
        let width = db.meta().width as usize;
        let height = db.meta().height as usize;
        let ntiles = width.saturating_mul(height);
        let mut counts = vec![0u32; ntiles];
        for idx in 0..db.num_bels() {
            if let Some(c) = db.bel_coord(BelId(idx as u32)) {
                let ti = (c.y as usize) * width + (c.x as usize);
                if ti < ntiles {
                    counts[ti] += 1;
                }
            }
        }
        let mut offsets = Vec::with_capacity(ntiles + 1);
        let mut acc = 0u32;
        offsets.push(0);
        for &cnt in &counts {
            acc += cnt;
            offsets.push(acc);
        }
        let mut bels = vec![BelId(0); acc as usize];
        let mut cursors = offsets[..ntiles].to_vec();
        for idx in 0..db.num_bels() {
            let bid = BelId(idx as u32);
            if let Some(c) = db.bel_coord(bid) {
                let ti = (c.y as usize) * width + (c.x as usize);
                if ti < ntiles {
                    let pos = cursors[ti] as usize;
                    bels[pos] = bid;
                    cursors[ti] += 1;
                }
            }
        }
        Self {
            width,
            height,
            offsets,
            bels,
        }
    }

    #[inline]
    pub fn tile_bels(&self, x: u16, y: u16) -> &[BelId] {
        let (xu, yu) = (x as usize, y as usize);
        if xu >= self.width || yu >= self.height {
            return &[];
        }
        let ti = yu * self.width + xu;
        let start = self.offsets[ti] as usize;
        let end = self.offsets[ti + 1] as usize;
        &self.bels[start..end]
    }
}

/// Architecture-specific timing & legality hooks implemented per FPGA family.
pub trait Arch: Send + Sync {
    fn name(&self) -> &str;
    /// Whether `cell` is a sequential/endpoint boundary (launch/capture).
    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool;
    /// Whether `cell` is a primary I/O pad endpoint (separated from reg-to-reg clock Fmax).
    fn is_io_endpoint(&self, _netlist: &Netlist, _cell: &siloom_ir::Cell) -> bool {
        false
    }
    /// Whether `port` on `cell_kind` is a clock pin (not a data capture endpoint).
    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool;
    /// Optional `(input_port, output_port)` pair if `cell_kind` is a pure
    /// input/clock buffer through which SDC clock constraints propagate.
    fn clock_buffer_ports(&self, _cell_kind: &str) -> Option<(&'static str, &'static str)> {
        None
    }
    /// If `cell_kind` derives a generated clock on an output port from an input clock port,
    /// return `(in_port, out_port, mul, den)` pairs where `out_freq = in_freq * mul / den`
    /// (so `out_period_ps = in_period_ps * den / mul`).
    fn generated_clocks(
        &self,
        _cell_kind: &str,
        _params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        Vec::new()
    }
    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair;
    /// Setup time required at capture pin `port` of `cell_kind` (default 0 ps).
    fn setup_time(&self, _cell_kind: &str, _port: &str) -> DelayPs {
        DelayPs(0)
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool;
    /// Optional architecture-specific placement legality check (e.g. shared
    /// tile clock/CEN/SR control sets). Checked by independent [`archcheck`].
    fn check_placement_legality(
        &self,
        _db: &dyn DeviceView,
        _packed: &PackedDesign,
        _cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        Ok(())
    }
    /// O(1) incremental legality check for a set of newly placed or moved cells.
    /// Defaults to building a map and calling [`Self::check_placement_legality`];
    /// architecture implementations should override this to inspect only the
    /// tiles touched by `moved`.
    fn check_move_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &[Option<BelId>],
        _bel_to_cell: &[Option<CellId>],
        _tile_bels: &TileBelIndex,
        _moved: &[CellId],
    ) -> Result<(), String> {
        let map: BTreeMap<CellId, BelId> = cell_to_bel
            .iter()
            .enumerate()
            .filter_map(|(i, b)| b.map(|bid| (CellId(i as u32), bid)))
            .collect();
        self.check_placement_legality(db, packed, &map)
    }
}

/// Default `Arch` implementation for the synthetic mock grid.
#[derive(Debug, Default)]
pub struct MockArch;

impl Arch for MockArch {
    fn name(&self) -> &str {
        "mock"
    }

    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        matches!(netlist.interner.resolve(cell.kind), "DFF" | "IOB")
    }

    fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "IOB"
    }

    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        cell_kind == "DFF" && port == "CLK"
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        matches!(cell_kind, "IBUF" | "BUFG" | "BUF").then_some(("I", "O"))
    }

    fn cell_delay(&self, cell_kind: &str, _in_port: &str, _out_port: &str) -> DelayPair {
        match cell_kind {
            "LUT4" => DelayPair {
                min: DelayPs(280),
                max: DelayPs(350),
            },
            "DFF" => DelayPair {
                min: DelayPs(160),
                max: DelayPs(200),
            },
            "IOB" => DelayPair {
                min: DelayPs(400),
                max: DelayPs(500),
            },
            _ => DelayPair::uniform(300),
        }
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        bel_kind == cell_kind
    }
}

/// Relative placement constraint (e.g. carry chain or DSP cascade).
/// Each member specifies `(cell, dx, dy, dz)` relative to `root`'s `(x, y, z)`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RelativeCluster {
    pub root: CellId,
    /// Optional required `z` index for `root` (e.g. `Some(0)` for iCE40 carry chains).
    pub require_root_z: Option<u16>,
    pub members: Vec<(CellId, i16, i16, i16)>,
}

/// Typed output of packing, carrying fixed BEL locks, relative clusters, and
/// logical-to-physical pin bindings alongside the packed netlist.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PackedDesign {
    pub netlist: Netlist,
    pub fixed_bels: BTreeMap<CellId, BelId>,
    pub clusters: Vec<RelativeCluster>,
    /// Optional logical-port -> physical-BEL-pin overrides per cell.
    pub pin_map: BTreeMap<(CellId, String), String>,
}

impl PackedDesign {
    pub fn from_netlist(netlist: Netlist) -> Self {
        Self {
            netlist,
            fixed_bels: BTreeMap::new(),
            clusters: Vec::new(),
            pin_map: BTreeMap::new(),
        }
    }

    pub fn physical_pin<'a>(&'a self, cell: CellId, logical_port: &'a str) -> &'a str {
        if self.pin_map.is_empty() {
            return logical_port;
        }
        self.pin_map
            .get(&(cell, logical_port.to_owned()))
            .map_or(logical_port, String::as_str)
    }
}

/// Placed & routed snapshot validated independently by [`archcheck`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PlacedRouted {
    pub cell_to_bel: BTreeMap<CellId, BelId>,
    pub net_pips: BTreeMap<NetId, Vec<PipId>>,
}

#[derive(Debug, Error)]
pub enum ArchCheckError {
    #[error("cell {0:?} is unplaced")]
    UnplacedCell(CellId),
    #[error("placement contains unknown cell ID {0:?}")]
    UnknownCell(CellId),
    #[error("placement references out-of-range BEL ID {0:?}")]
    InvalidBel(BelId),
    #[error("routing contains unknown net ID {0:?}")]
    UnknownNet(NetId),
    #[error("routing references out-of-range PIP ID {0:?}")]
    InvalidPip(PipId),
    #[error("BEL {0:?} occupied by multiple cells ({1:?} and {2:?})")]
    BelConflict(BelId, CellId, CellId),
    #[error("fixed cell {cell:?} placed on {actual:?}, expected {expected:?}")]
    FixedBelViolation {
        cell: CellId,
        expected: BelId,
        actual: BelId,
    },
    #[error("cell {cell:?} (`{cell_kind}`) placed on incompatible BEL {bel:?} (`{bel_kind}`)")]
    IncompatibleBel {
        cell: CellId,
        cell_kind: String,
        bel: BelId,
        bel_kind: String,
    },
    #[error("architecture placement legality violation: {0}")]
    ArchLegality(String),
    #[error("cluster placement violation: {0}")]
    ClusterViolation(String),
    #[error("net {0:?} has sinks but no driver")]
    UndrivenNetWithSinks(NetId),
    #[error("wire {0:?} used by multiple nets ({1:?} and {2:?})")]
    WireOverlap(WireId, NetId, NetId),
    #[error("net {net:?} contains disconnected PIP {pip:?} not reachable from driver")]
    DisconnectedPip { net: NetId, pip: PipId },
    #[error("net {net:?} sink {cell:?}.{port} is not reachable from driver")]
    UnroutedSink {
        net: NetId,
        cell: CellId,
        port: String,
    },
    #[error("BEL {bel:?} missing pin `{pin}` for cell {cell:?}")]
    MissingBelPin {
        bel: BelId,
        pin: String,
        cell: CellId,
    },
}

/// Independent physical legality verifier. Never panics on malformed IDs and
/// does not replay the packer or router.
pub fn archcheck(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &PlacedRouted,
) -> Result<(), ArchCheckError> {
    let netlist = &packed.netlist;

    // Reject extra/unknown cell or net entries.
    for &cid in pr.cell_to_bel.keys() {
        if (cid.0 as usize) >= netlist.cells.len() {
            return Err(ArchCheckError::UnknownCell(cid));
        }
    }
    for &nid in pr.net_pips.keys() {
        if (nid.0 as usize) >= netlist.nets.len() {
            return Err(ArchCheckError::UnknownNet(nid));
        }
    }

    // 1. Placement completeness, uniqueness, fixed-BEL locks, and BEL compatibility.
    let mut bel_owner: HashMap<BelId, CellId> = HashMap::new();
    for cell in &netlist.cells {
        let &bel_id = pr
            .cell_to_bel
            .get(&cell.id)
            .ok_or(ArchCheckError::UnplacedCell(cell.id))?;
        let bel_kind = db
            .bel_kind(bel_id)
            .ok_or(ArchCheckError::InvalidBel(bel_id))?;
        if let Some(&expected) = packed.fixed_bels.get(&cell.id)
            && expected != bel_id
        {
            return Err(ArchCheckError::FixedBelViolation {
                cell: cell.id,
                expected,
                actual: bel_id,
            });
        }
        if let Some(&prev) = bel_owner.get(&bel_id) {
            return Err(ArchCheckError::BelConflict(bel_id, prev, cell.id));
        }
        bel_owner.insert(bel_id, cell.id);
        let cell_kind = netlist.interner.resolve(cell.kind);
        if !arch.bel_accepts_cell(bel_kind, cell_kind) {
            return Err(ArchCheckError::IncompatibleBel {
                cell: cell.id,
                cell_kind: cell_kind.to_owned(),
                bel: bel_id,
                bel_kind: bel_kind.to_owned(),
            });
        }
    }

    arch.check_placement_legality(db, packed, &pr.cell_to_bel)
        .map_err(ArchCheckError::ArchLegality)?;

    // Enforce relative placement clusters (e.g., carry chains).
    for cluster in &packed.clusters {
        let root_bel = pr
            .cell_to_bel
            .get(&cluster.root)
            .copied()
            .ok_or(ArchCheckError::UnplacedCell(cluster.root))?;
        let rc = db
            .bel_coord(root_bel)
            .ok_or(ArchCheckError::InvalidBel(root_bel))?;
        let rz = db
            .bel_z(root_bel)
            .ok_or(ArchCheckError::InvalidBel(root_bel))?;
        if let Some(req_z) = cluster.require_root_z
            && rz != req_z
        {
            return Err(ArchCheckError::ClusterViolation(format!(
                "cluster root {:?} at z={rz}, expected z={req_z}",
                cluster.root
            )));
        }
        for &(m_cell, dx, dy, dz) in &cluster.members {
            let m_bel = pr
                .cell_to_bel
                .get(&m_cell)
                .copied()
                .ok_or(ArchCheckError::UnplacedCell(m_cell))?;
            let mc = db
                .bel_coord(m_bel)
                .ok_or(ArchCheckError::InvalidBel(m_bel))?;
            let mz = db
                .bel_z(m_bel)
                .ok_or(ArchCheckError::InvalidBel(m_bel))?;
            let exp_x = rc.x as i32 + dx as i32;
            let exp_y = rc.y as i32 + dy as i32;
            let exp_z = rz as i32 + dz as i32;
            if mc.x as i32 != exp_x || mc.y as i32 != exp_y || mz as i32 != exp_z {
                return Err(ArchCheckError::ClusterViolation(format!(
                    "cluster member {:?} at ({},{},{}) != expected ({exp_x},{exp_y},{exp_z})",
                    m_cell, mc.x, mc.y, mz
                )));
            }
        }
    }

    // 2. Wire disjointness, PIP connectivity, and driver-to-sink reachability.
    let mut wire_owner: HashMap<WireId, NetId> = HashMap::new();
    for net in &netlist.nets {
        let Some(driver) = &net.driver else {
            if !net.users.is_empty() {
                return Err(ArchCheckError::UndrivenNetWithSinks(net.id));
            }
            continue;
        };
        if net.users.is_empty() {
            continue;
        }
        let drv_bel = pr.cell_to_bel[&driver.cell];
        let drv_port = packed.physical_pin(driver.cell, netlist.interner.resolve(driver.port));
        let drv_wire = db.bel_pin_wire(drv_bel, drv_port).ok_or_else(|| {
            ArchCheckError::MissingBelPin {
                bel: drv_bel,
                pin: drv_port.to_owned(),
                cell: driver.cell,
            }
        })?;

        let pips = pr.net_pips.get(&net.id).map_or(&[][..], Vec::as_slice);
        let mut adj: HashMap<WireId, Vec<(WireId, PipId)>> = HashMap::new();
        let mut used_wires: BTreeSet<WireId> = BTreeSet::new();
        used_wires.insert(drv_wire);

        for &pip_id in pips {
            let src = db.pip_src(pip_id).ok_or(ArchCheckError::InvalidPip(pip_id))?;
            let dst = db.pip_dst(pip_id).ok_or(ArchCheckError::InvalidPip(pip_id))?;
            adj.entry(src).or_default().push((dst, pip_id));
            used_wires.insert(src);
            used_wires.insert(dst);
        }

        for w in &used_wires {
            if let Some(&other) = wire_owner.get(w)
                && other != net.id
            {
                return Err(ArchCheckError::WireOverlap(*w, other, net.id));
            }
            wire_owner.insert(*w, net.id);
        }

        // BFS from driver wire; ensure every listed PIP is reachable from driver.
        let mut reachable: BTreeSet<WireId> = BTreeSet::new();
        let mut reachable_pips: BTreeSet<PipId> = BTreeSet::new();
        let mut q = VecDeque::new();
        reachable.insert(drv_wire);
        q.push_back(drv_wire);
        while let Some(w) = q.pop_front() {
            if let Some(nexts) = adj.get(&w) {
                for &(nw, pid) in nexts {
                    reachable_pips.insert(pid);
                    if reachable.insert(nw) {
                        q.push_back(nw);
                    }
                }
            }
        }

        for &pip_id in pips {
            if !reachable_pips.contains(&pip_id) {
                return Err(ArchCheckError::DisconnectedPip {
                    net: net.id,
                    pip: pip_id,
                });
            }
        }

        for user in &net.users {
            let u_bel = pr.cell_to_bel[&user.cell];
            let u_port = packed.physical_pin(user.cell, netlist.interner.resolve(user.port));
            let u_wire = db.bel_pin_wire(u_bel, u_port).ok_or_else(|| {
                ArchCheckError::MissingBelPin {
                    bel: u_bel,
                    pin: u_port.to_owned(),
                    cell: user.cell,
                }
            })?;
            if !reachable.contains(&u_wire) {
                return Err(ArchCheckError::UnroutedSink {
                    net: net.id,
                    cell: user.cell,
                    port: u_port.to_owned(),
                });
            }
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mock_grid_implements_device_view() {
        let db = ChipDb::mock_grid(4, 4);
        let view: &dyn DeviceView = &db;
        assert_eq!(view.meta().width, 4);
        assert!(view.num_bels() >= 4 * 4 * 3);
        assert!(view.num_pips() > 0);
    }

    #[test]
    fn archcheck_rejects_invalid_ids_without_panicking() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("bad");
        nl.add_cell("c0", "LUT4");
        let packed = PackedDesign::from_netlist(nl);
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(CellId(0), BelId(999_999));
        let err = archcheck(&db, &arch, &packed, &pr).unwrap_err();
        assert!(matches!(err, ArchCheckError::InvalidBel(_)));
    }
}
