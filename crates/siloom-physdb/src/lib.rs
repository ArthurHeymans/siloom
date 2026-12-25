//! Storage-neutral physical device query API (`DeviceView`), `Arch` trait,
//! independent `archcheck` legality validator, and a synthetic grid fixture.

use rustc_hash::{FxHashMap, FxHashSet};
use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use thiserror::Error;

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
    bytemuck::Pod,
    bytemuck::Zeroable,
)]
#[repr(transparent)]
pub struct BelId(pub u32);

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
    bytemuck::Pod,
    bytemuck::Zeroable,
)]
#[repr(transparent)]
pub struct WireId(pub u32);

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
    bytemuck::Pod,
    bytemuck::Zeroable,
)]
#[repr(transparent)]
pub struct PipId(pub u32);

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
    bytemuck::Pod,
    bytemuck::Zeroable,
)]
#[repr(C)]
pub struct TileCoord {
    pub x: u16,
    pub y: u16,
}

/// Delay in picoseconds.
#[derive(
    Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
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

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DeviceMeta {
    pub family: String,
    pub part: String,
    pub package: String,
    pub speed_grade: String,
    pub source_version: String,
    pub width: u16,
    pub height: u16,
}

/// Bitflag on [`FastEdge::flags`] marking dedicated global clock-network PIPs.
pub const FAST_EDGE_CLOCK: u32 = 1 << 0;

/// Pre-baked downhill edge for zero-copy router CSR access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct FastEdge {
    pub dst: WireId,
    pub pip: PipId,
    pub delay_max: i32,
    pub flags: u32,
}

impl FastEdge {
    #[inline]
    pub const fn is_clock(self) -> bool {
        (self.flags & FAST_EDGE_CLOCK) != 0
    }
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
/// Implemented by the in-memory [`ChipDb`], the zero-copy `rkyv` archive in
/// `siloom-archive`, and the architecture crates' device databases, so
/// placement, routing and STA never see a concrete storage layout.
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
    /// Whether `pip` belongs to a dedicated global/clock routing network.
    fn pip_is_clock(&self, _pip: PipId) -> bool {
        false
    }

    /// Optional pre-baked zero-copy CSR routing graph.
    fn fast_router_graph(&self) -> Option<FastRouterGraph<'_>> {
        None
    }

    /// Optional per-wire opaque role hint (indexed by [`WireId`]) for building
    /// an approximate, translation-invariant fabric lookahead heuristic.
    /// Wires sharing a class are treated as having similar tile-local roles
    /// (not a strict distance or admissibility guarantee). Returns `None` when
    /// the device does not provide tile-role classes.
    fn wire_tile_classes(&self) -> Option<Vec<u32>> {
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
    #[serde(default)]
    pub is_clock: bool,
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
    fn pip_is_clock(&self, pip: PipId) -> bool {
        self.pips.get(pip.0 as usize).is_some_and(|p| p.is_clock)
    }
}

impl ChipDb {
    /// Build a deterministic `width x height` synthetic FPGA grid with 8
    /// routing tracks per tile, for tests, benches and `siloom mock`.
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
        let mut tile_tracks: FxHashMap<(u16, u16), [WireId; TRACKS]> = FxHashMap::default();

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
                is_clock: false,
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

/// A broadcast to the same capture pin across a bank of sequential cells.
/// Mixed logic/control nets, clocks and asynchronous read ports are not banks.
pub fn drives_register_bank(arch: &dyn Arch, nl: &Netlist, net: &siloom_ir::Net) -> bool {
    let Some(first) = net.users.first() else {
        return false;
    };
    let pin = nl.interner.resolve(first.port);
    !net.is_clock
        && net.users.iter().all(|u| {
            let cell = &nl.cells[u.cell];
            let kind = nl.cell_kind(u.cell);
            u.port == first.port
                && arch.cell_role(nl, cell).is_endpoint()
                && !arch.cell_role(nl, cell).is_io()
                && !arch.is_clock_port(kind, pin)
                && !arch.is_comb_input_on_endpoint(kind, pin)
        })
}

/// Active clock edge polarity for a sequential cell pin.
#[derive(
    Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub enum ClockEdge {
    #[default]
    Rising,
    Falling,
}

/// What a cell does in the timing graph.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellRole {
    /// Signals pass through combinationally (LUT, mux, buffer).
    Logic,
    /// A physical tie-off, not an unconstrained input or a free-running oscillator.
    Constant,
    /// A discrete register, as selected by SDC `get_regs`.
    Register,
    /// Any other hard block that launches or captures data (RAM, DSP, PLL, oscillator).
    Block,
    /// A primary I/O pad, kept apart from register-to-register Fmax.
    Io,
}

impl CellRole {
    /// Whether paths start and end here. Single outputs or arcs can still be
    /// combinational; see [`Arch::is_comb_arc_on_endpoint`].
    pub const fn is_endpoint(self) -> bool {
        matches!(self, Self::Register | Self::Block | Self::Io)
    }

    pub const fn is_io(self) -> bool {
        matches!(self, Self::Io)
    }
}

/// Where a timing arc through a cell starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArcStart<'a> {
    /// The active clock edge, whatever the clock pin is called.
    Clock,
    Pin(&'a str),
}

impl<'a> ArcStart<'a> {
    /// Pin name in timing tables, which list clock-to-output arcs under `CLK`.
    pub const fn table_pin(self) -> &'a str {
        match self {
            Self::Clock => "CLK",
            Self::Pin(name) => name,
        }
    }
}

/// Delay of a timing arc and how far it can be trusted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arc {
    /// From the device's timing data.
    Characterized(DelayPair),
    /// A deliberate estimate for an arc without timing data.
    Estimated(DelayPair),
    /// The model does not list this arc: an unknown cell kind or unexpected pin.
    Unlisted(DelayPair),
}

impl Arc {
    pub const fn delay(self) -> DelayPair {
        match self {
            Self::Characterized(d) | Self::Estimated(d) | Self::Unlisted(d) => d,
        }
    }

    pub const fn is_characterized(self) -> bool {
        matches!(self, Self::Characterized(_))
    }
}

/// When the inputs of a LUT may be permuted, with its truth table, for timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinSwaps {
    Never,
    /// Only with rollback on real routes, because the local switchbox reaches
    /// the pins unequally.
    AfterRouting,
    Always,
}

/// Architecture-specific timing & legality hooks implemented per FPGA family.
pub trait Arch: Send + Sync {
    fn name(&self) -> &str;
    fn cell_role(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> CellRole;
    /// Timing arc from `start` to `out_port` through a `cell_kind` cell.
    ///
    /// Tests run designs through `siloom_testkit::arch::StrictTimingArch`,
    /// which fails on [`Arc::Unlisted`].
    fn arc(&self, cell_kind: &str, start: ArcStart<'_>, out_port: &str) -> Arc;
    /// Whether LUT `cell`, on its own, may have its inputs permuted. Clusters are
    /// judged by [`Self::cluster_lut_inputs_permutable`].
    fn pin_swaps(&self, cell: &siloom_ir::Cell, cell_kind: &str) -> PinSwaps;

    /// Pad-side port of I/O buffer `cell_kind` (e.g. iCE40 `SB_IO`'s
    /// `PACKAGE_PIN`). STA times a `set_output_delay` on the buffer's fabric-side
    /// net through the arc to this port. `None` (the default) leaves such a
    /// constraint on the net itself, without the buffer delay.
    fn io_pad_port(&self, _cell_kind: &str) -> Option<&'static str> {
        None
    }
    /// Whether `port` on `cell_kind` is wired to the package pad, outside fabric
    /// routing. Such a port may stay connected to its top-port net after packing.
    fn is_pad_pin(&self, _cell_kind: &str, _port: &str) -> bool {
        false
    }
    /// Whether `port` on `cell_kind` is a clock pin (not a data capture endpoint).
    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool;
    /// Clock pins that time data/control `pin_name` on a multi-clock endpoint
    /// `cell_kind`: dual-port RAM `CLKA`/`CLKB` or `RCLK`/`WCLK`, or a DSP whose
    /// parameters pick a clock for each register. A pin that serves registers on
    /// several clocks is checked against each. Empty means the cell's first
    /// clock pin.
    fn pin_clock_ports(
        &self,
        _cell: &siloom_ir::Cell,
        _cell_kind: &str,
        _pin_name: &str,
    ) -> &'static [&'static str] {
        &[]
    }
    /// Whether input `port` on a timing-endpoint `cell_kind` (such as `RAM16SDP4`'s
    /// asynchronous read address `RAD*`) propagates combinationally to its outputs
    /// rather than acting as a synchronous capture pin.
    fn is_comb_input_on_endpoint(&self, _cell_kind: &str, _port: &str) -> bool {
        false
    }
    /// Whether `(in_port -> out_port)` on a timing-endpoint `cell_kind` is a
    /// purely combinational arc (such as `ICESTORM_LC`'s `I1`/`I2`/`CIN -> COUT`
    /// when `DFF_ENABLE=1`, or `RAM16SDP4`'s `RAD* -> DO*`).
    fn is_comb_arc_on_endpoint(&self, cell_kind: &str, in_port: &str, _out_port: &str) -> bool {
        self.is_comb_input_on_endpoint(cell_kind, in_port)
    }
    /// Whether output `out_port` on a timing-endpoint `cell_kind` is purely
    /// combinational (not launched from the cell's clock pin, e.g. `ICESTORM_LC`
    /// `COUT` and `LO` when `DFF_ENABLE=1`).
    fn is_comb_output_on_endpoint(&self, _cell_kind: &str, _out_port: &str) -> bool {
        false
    }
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
    /// Setup time required at capture pin `port` of `cell_kind` (default 0 ps).
    fn setup_time(&self, _cell_kind: &str, _port: &str) -> DelayPs {
        DelayPs(0)
    }
    /// Hold time required at capture pin `port` of `cell_kind` (default 0 ps).
    fn hold_time(&self, _cell_kind: &str, _port: &str) -> DelayPs {
        DelayPs(0)
    }
    /// Active clock edge polarity of `clock_port` on `cell` (default [`ClockEdge::Rising`]).
    fn clock_edge(
        &self,
        _netlist: &Netlist,
        _cell: &siloom_ir::Cell,
        _clock_port: &str,
    ) -> ClockEdge {
        ClockEdge::Rising
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool;
    /// Maximum Manhattan span (tiles) of a general-purpose fabric routing PIP
    /// (excluding chip-spanning clock spines). Defaults to 8; architectures with
    /// longer fabric wires (e.g. iCE40/ECP5 span-12, Xilinx span-18) override this.
    fn max_fabric_pip_span(&self) -> u16 {
        8
    }
    /// Whether the connection `(drv_kind.drv_port -> sink_kind.sink_port)` traverses a
    /// dedicated zero-fabric-hop intra-slice/carry wire for placement timing estimation.
    /// The default treats the generic `ALU` carry input (`CIN`) as dedicated.
    fn is_dedicated_wire(
        &self,
        _drv_kind: Option<&str>,
        _drv_port: Option<&str>,
        _sink_kind: &str,
        sink_port: &str,
    ) -> bool {
        sink_port == "CIN"
    }
    /// Tile-delta reach `(max_dx, max_dy)` within which a dedicated wire
    /// ([`Self::is_dedicated_wire`]) has zero inter-tile fabric routing delay.
    /// Defaults to `(0, 0)` (same tile only).
    fn dedicated_wire_zero_delay_reach(&self) -> (u16, u16) {
        (0, 0)
    }
    /// Whether LUT input pins (`I0..I3`) of cells belonging to `cluster` can be
    /// freely permuted during physical pin swapping. Defaults to `false`
    /// (conservative: preserves all clustered LUT pin assignments).
    fn cluster_lut_inputs_permutable(
        &self,
        _nl: &siloom_ir::Netlist,
        _cluster: &RelativeCluster,
    ) -> bool {
        false
    }
    /// If `bel_kind` is a representative interior logic BEL suitable for calibrating
    /// [`DelayTable`], return the output pin name whose wire enters the fabric switchbox.
    /// The default accepts generic `LUT*` BELs with output `F` (as on [`ChipDb::mock_grid`]).
    fn delay_seed_pin(&self, bel_kind: &str) -> Option<&'static str> {
        matches!(bel_kind, "LUT4" | "LUT" | "LUT1" | "LUT2" | "LUT3").then_some("F")
    }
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
    fn cell_role(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> CellRole {
        match netlist.interner.resolve(cell.kind) {
            "DFF" => CellRole::Register,
            "IOB" => CellRole::Io,
            _ => CellRole::Logic,
        }
    }

    fn pin_swaps(&self, _cell: &siloom_ir::Cell, _cell_kind: &str) -> PinSwaps {
        PinSwaps::Always
    }

    fn arc(&self, cell_kind: &str, _start: ArcStart<'_>, _out_port: &str) -> Arc {
        let delay = |min, max| DelayPair {
            min: DelayPs(min),
            max: DelayPs(max),
        };
        Arc::Characterized(match cell_kind {
            "LUT4" => delay(280, 350),
            "DFF" => delay(160, 200),
            "IOB" => delay(400, 500),
            _ => DelayPair::uniform(300),
        })
    }

    fn name(&self) -> &str {
        "mock"
    }

    fn io_pad_port(&self, cell_kind: &str) -> Option<&'static str> {
        (cell_kind == "IOB").then_some("O")
    }

    fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
        cell_kind == "DFF" && port == "CLK"
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        matches!(cell_kind, "IBUF" | "BUFG" | "BUF").then_some(("I", "O"))
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        bel_kind == cell_kind
    }
}

/// Relative placement constraint (e.g. carry chain or DSP cascade).
/// Each member specifies `(cell, dx, dy, dz)` relative to `root`'s `(x, y, z)`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RelativeCluster {
    pub root: CellId,
    /// Optional required `z` index for `root` (e.g. `Some(0)` for iCE40 carry chains).
    pub require_root_z: Option<u16>,
    pub members: Vec<(CellId, i16, i16, i16)>,
}

/// Rectangular inclusive tile floorplan region (pblock) constraint `[x0..=x1] x [y0..=y1]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct RegionConstraint {
    pub x0: u16,
    pub y0: u16,
    pub x1: u16,
    pub y1: u16,
}

impl RegionConstraint {
    pub const fn new(x0: u16, y0: u16, x1: u16, y1: u16) -> Self {
        Self { x0, y0, x1, y1 }
    }

    pub const fn contains(self, coord: TileCoord) -> bool {
        coord.x >= self.x0 && coord.x <= self.x1 && coord.y >= self.y0 && coord.y <= self.y1
    }

    pub const fn clamp(self, coord: TileCoord) -> TileCoord {
        let x = if coord.x < self.x0 {
            self.x0
        } else if coord.x > self.x1 {
            self.x1
        } else {
            coord.x
        };
        let y = if coord.y < self.y0 {
            self.y0
        } else if coord.y > self.y1 {
            self.y1
        } else {
            coord.y
        };
        TileCoord { x, y }
    }
}

/// Typed output of packing, carrying fixed BEL locks, floorplan regions,
/// and relative clusters alongside the packed netlist. Cell ports carry BEL pin names.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PackedDesign {
    pub netlist: Netlist,
    pub fixed_bels: BTreeMap<CellId, BelId>,
    /// Optional rectangular tile region (pblock) constraints per cell.
    #[serde(default)]
    pub cell_regions: BTreeMap<CellId, RegionConstraint>,
    pub clusters: Vec<RelativeCluster>,
}

impl PackedDesign {
    pub fn from_netlist(netlist: Netlist) -> Self {
        Self {
            netlist,
            fixed_bels: BTreeMap::new(),
            cell_regions: BTreeMap::new(),
            clusters: Vec::new(),
        }
    }
}

/// Placed & routed snapshot validated independently by [`archcheck`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PlacedRouted {
    pub cell_to_bel: BTreeMap<CellId, BelId>,
    pub net_pips: BTreeMap<NetId, Vec<PipId>>,
}

/// Driver-to-wire delay of every wire reachable from `drv_wire` through `pips`.
///
/// [`archcheck`] only accepts routes that are trees, so each wire has one path.
pub fn route_delays(
    db: &dyn DeviceView,
    drv_wire: WireId,
    pips: &[PipId],
) -> FxHashMap<WireId, DelayPair> {
    let mut adj: FxHashMap<WireId, Vec<(WireId, DelayPair)>> = FxHashMap::default();
    for &pip in pips {
        if let (Some(src), Some(dst)) = (db.pip_src(pip), db.pip_dst(pip)) {
            let delay = db.pip_delay(pip).unwrap_or_default();
            adj.entry(src).or_default().push((dst, delay));
        }
    }
    let mut delays = FxHashMap::from_iter([(drv_wire, DelayPair::default())]);
    let mut queue = VecDeque::from([drv_wire]);
    while let Some(src) = queue.pop_front() {
        let base = delays[&src];
        for &(dst, delay) in adj.get(&src).into_iter().flatten() {
            if let Entry::Vacant(entry) = delays.entry(dst) {
                entry.insert(DelayPair {
                    min: DelayPs(base.min.0.saturating_add(delay.min.0)),
                    max: DelayPs(base.max.0.saturating_add(delay.max.0)),
                });
                queue.push_back(dst);
            }
        }
    }
    delays
}

/// Owned proof token witnessing that `(packed, pr)` passed [`archcheck`] for a
/// device matching `device_meta`.
///
/// Intentionally does not implement `Deserialize` and keeps its fields private
/// so callers cannot forge or mutate a design before bitstream emission.
#[derive(Debug, Clone)]
pub struct LegalDesign {
    packed: PackedDesign,
    pr: PlacedRouted,
    device_meta: DeviceMeta,
}

impl LegalDesign {
    pub fn packed(&self) -> &PackedDesign {
        &self.packed
    }

    pub fn pr(&self) -> &PlacedRouted {
        &self.pr
    }

    pub fn device_meta(&self) -> &DeviceMeta {
        &self.device_meta
    }

    /// Consume the proof token and recover the underlying `PackedDesign` and
    /// `PlacedRouted` for further mutation (requiring re-validation via
    /// [`archcheck_into`] before emission).
    pub fn into_parts(self) -> (PackedDesign, PlacedRouted) {
        (self.packed, self.pr)
    }

    /// Construct a `LegalDesign` without running [`archcheck`].
    ///
    /// Available only in tests (gated behind `#[cfg(any(test, feature = "testing"))]`)
    /// for synthetic emitter unit tests that do not construct full routing.
    #[cfg(any(test, feature = "testing"))]
    pub fn unchecked(packed: PackedDesign, pr: PlacedRouted, device_meta: DeviceMeta) -> Self {
        Self {
            packed,
            pr,
            device_meta,
        }
    }
}

/// Validate `(packed, pr)` via [`archcheck`] and mint an owned [`LegalDesign`]
/// proof token bound to `db.meta()`.
pub fn archcheck_into(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: PackedDesign,
    pr: PlacedRouted,
) -> Result<LegalDesign, ArchCheckError> {
    archcheck(db, arch, &packed, &pr)?;
    Ok(LegalDesign {
        packed,
        pr,
        device_meta: db.meta().clone(),
    })
}

impl PlacedRouted {
    /// Total number of routing PIPs used by all nets.
    pub fn total_pips(&self) -> usize {
        self.net_pips.values().map(Vec::len).sum()
    }

    /// Half-perimeter wirelength of the current placement (see [`hpwl`]).
    pub fn hpwl(&self, db: &dyn DeviceView, netlist: &Netlist) -> u64 {
        hpwl(db, netlist, |cell| self.cell_to_bel.get(&cell).copied())
    }
}

/// Total half-perimeter wirelength (HPWL) over all nets with at least two
/// placed pins, using `bel_of` to look up each cell's BEL.
pub fn hpwl(
    db: &dyn DeviceView,
    netlist: &Netlist,
    bel_of: impl Fn(CellId) -> Option<BelId>,
) -> u64 {
    netlist
        .nets
        .iter()
        .map(|net| {
            let mut min_x = u16::MAX;
            let mut max_x = 0u16;
            let mut min_y = u16::MAX;
            let mut max_y = 0u16;
            let mut count = 0usize;
            let pins = net.driver.iter().chain(&net.users);
            for c in pins.filter_map(|p| bel_of(p.cell).and_then(|b| db.bel_coord(b))) {
                min_x = min_x.min(c.x);
                max_x = max_x.max(c.x);
                min_y = min_y.min(c.y);
                max_y = max_y.max(c.y);
                count += 1;
            }
            if count >= 2 {
                u64::from(max_x - min_x) + u64::from(max_y - min_y)
            } else {
                0
            }
        })
        .sum()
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
    #[error(
        "cell {cell:?} placed at ({}, {}) outside region ({}, {})..=({}, {})",
        actual.x,
        actual.y,
        region.x0,
        region.y0,
        region.x1,
        region.y1
    )]
    RegionViolation {
        cell: CellId,
        region: RegionConstraint,
        actual: TileCoord,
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
    #[error("net {net:?} drives wire {wire:?} more than once")]
    MultipleDrivers { net: NetId, wire: WireId },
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
    let mut bel_owner: FxHashMap<BelId, CellId> = FxHashMap::default();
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
        if let Some(&region) = packed.cell_regions.get(&cell.id) {
            let coord = db
                .bel_coord(bel_id)
                .ok_or(ArchCheckError::InvalidBel(bel_id))?;
            if !region.contains(coord) {
                return Err(ArchCheckError::RegionViolation {
                    cell: cell.id,
                    region,
                    actual: coord,
                });
            }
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
            let mz = db.bel_z(m_bel).ok_or(ArchCheckError::InvalidBel(m_bel))?;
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
    // Input/inout top-port nets are driven off-chip. Their only sinks may be pad pins.
    let pad_driven: FxHashSet<NetId> = netlist
        .top_ports
        .iter()
        .filter(|tp| tp.dir != PortDir::Output)
        .flat_map(|tp| &tp.bits)
        .filter_map(|s| match *s {
            Signal::Net(n) => Some(n),
            Signal::Const(_) => None,
        })
        .collect();
    let mut wire_owner: FxHashMap<WireId, NetId> = FxHashMap::default();
    for net in &netlist.nets {
        let Some(driver) = &net.driver else {
            let off_chip = pad_driven.contains(&net.id)
                && net.users.iter().all(|u| {
                    arch.is_pad_pin(netlist.cell_kind(u.cell), netlist.interner.resolve(u.port))
                });
            if !net.users.is_empty() && !off_chip {
                return Err(ArchCheckError::UndrivenNetWithSinks(net.id));
            }
            continue;
        };
        if net.users.is_empty() {
            continue;
        }
        let drv_bel = pr.cell_to_bel[&driver.cell];
        let drv_port = packed.netlist.interner.resolve(driver.port);
        let drv_wire =
            db.bel_pin_wire(drv_bel, drv_port)
                .ok_or_else(|| ArchCheckError::MissingBelPin {
                    bel: drv_bel,
                    pin: drv_port.to_owned(),
                    cell: driver.cell,
                })?;

        let pips = pr.net_pips.get(&net.id).map_or(&[][..], Vec::as_slice);
        let mut adj: FxHashMap<WireId, Vec<(WireId, PipId)>> = FxHashMap::default();
        let mut used_wires: BTreeSet<WireId> = BTreeSet::new();
        used_wires.insert(drv_wire);
        // Each wire has one mux, so a net's route is a tree rooted at its driver.
        let mut driven = FxHashSet::from_iter([drv_wire]);

        for &pip_id in pips {
            let src = db
                .pip_src(pip_id)
                .ok_or(ArchCheckError::InvalidPip(pip_id))?;
            let dst = db
                .pip_dst(pip_id)
                .ok_or(ArchCheckError::InvalidPip(pip_id))?;
            if !driven.insert(dst) {
                return Err(ArchCheckError::MultipleDrivers {
                    net: net.id,
                    wire: dst,
                });
            }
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
            let u_port = packed.netlist.interner.resolve(user.port);
            let u_wire =
                db.bel_pin_wire(u_bel, u_port)
                    .ok_or_else(|| ArchCheckError::MissingBelPin {
                        bel: u_bel,
                        pin: u_port.to_owned(),
                        cell: user.cell,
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

/// Per-device `(dx, dy)` fabric interconnect delay & A* lookahead table
/// calibrated by a single uncongested Dijkstra from a representative interior
/// logic tile.
#[derive(Debug, Clone)]
pub struct DelayTable {
    max_dx: usize,
    max_dy: usize,
    /// Estimated BEL-to-BEL wire delay (ps) indexed by `dy * (max_dx + 1) + dx`.
    est_ps: Vec<i32>,
    /// Monotonic lower-bound fabric routing delay (ps) for A* heuristic.
    lookahead_ps: Vec<i32>,
    /// Extrapolated per-tile delay (ps) beyond `max_dx` / `max_dy`.
    slope_x_ps: i32,
    slope_y_ps: i32,
    /// True when calibrated from real device PIPs (false on synthetic fallback).
    calibrated: bool,
}

impl DelayTable {
    /// Fallback heuristic table when no device graph is available.
    pub fn fallback() -> Self {
        Self {
            max_dx: 0,
            max_dy: 0,
            est_ps: vec![150],
            lookahead_ps: vec![0],
            slope_x_ps: 280,
            slope_y_ps: 280,
            calibrated: false,
        }
    }

    /// Calibrate a `(dx, dy)` delay table from `db` via one bounded Dijkstra
    /// from an interior logic BEL output pin (~5–15 ms on a 25k-LUT FPGA),
    /// using `arch`'s [`Arch::delay_seed_pin`] and maximum fabric PIP span.
    pub fn build(db: &dyn DeviceView, arch: &dyn Arch) -> Self {
        let fabric_max_hop = u32::from(arch.max_fabric_pip_span().max(1));
        const MAX_SPAN: usize = 48;
        const MAX_DIST_PS: i32 = 20_000;

        let meta = db.meta();
        let (cx_target, cy_target) = (i32::from(meta.width / 2), i32::from(meta.height / 2));

        // Pick an interior logic BEL output pin with fabric downhill PIPs.
        let mut best_seed: Option<(i32, WireId, TileCoord)> = None;
        for bi in 0..db.num_bels() {
            let bel = BelId(bi as u32);
            let Some(kind) = db.bel_kind(bel) else {
                continue;
            };
            let Some(w) = arch
                .delay_seed_pin(kind)
                .and_then(|pin| db.bel_pin_wire(bel, pin))
            else {
                continue;
            };
            let Some(coord) = db.bel_coord(bel) else {
                continue;
            };
            let has_downhill = if let Some(fg) = db.fast_router_graph() {
                let s = fg.downhill_offsets[w.0 as usize];
                let e = fg.downhill_offsets[w.0 as usize + 1];
                e > s
            } else {
                db.wire_downhill_pips(w).is_some_and(|p| !p.is_empty())
            };
            if !has_downhill {
                continue;
            }
            let dist =
                (i32::from(coord.x) - cx_target).abs() + (i32::from(coord.y) - cy_target).abs();
            if best_seed.is_none_or(|(bd, _, _)| dist < bd) {
                best_seed = Some((dist, w, coord));
                if dist == 0 {
                    break;
                }
            }
        }

        let Some((_, seed_w, seed_coord)) = best_seed else {
            return Self::fallback();
        };

        let max_dx = usize::from(meta.width.saturating_sub(1)).min(MAX_SPAN);
        let max_dy = usize::from(meta.height.saturating_sub(1)).min(MAX_SPAN);
        let stride = max_dx + 1;
        let grid_len = stride * (max_dy + 1);
        let mut raw_min = vec![i32::MAX; grid_len];
        let mut sink_min = vec![i32::MAX; grid_len];
        let mut first_hop = i32::MAX;

        let num_wires = db.num_wires();
        let mut is_sink_pin = vec![false; num_wires];
        for bi in 0..db.num_bels() {
            let bel = BelId(bi as u32);
            let Some(kind) = db.bel_kind(bel) else {
                continue;
            };
            let is_logic = arch.delay_seed_pin(kind).is_some();
            if !is_logic {
                continue;
            }
            for pin in ["I0", "I1", "I2", "I3", "A", "B", "C", "D"] {
                if let Some(w) = db.bel_pin_wire(bel, pin)
                    && (w.0 as usize) < num_wires
                {
                    is_sink_pin[w.0 as usize] = true;
                }
            }
        }
        let mut dist = vec![i32::MAX; num_wires];
        let mut heap: std::collections::BinaryHeap<(std::cmp::Reverse<i32>, WireId)> =
            std::collections::BinaryHeap::new();
        dist[seed_w.0 as usize] = 0;
        heap.push((std::cmp::Reverse(0), seed_w));

        if let Some(fg) = db.fast_router_graph() {
            while let Some((std::cmp::Reverse(d), u)) = heap.pop() {
                if d > dist[u.0 as usize] || d > MAX_DIST_PS {
                    continue;
                }
                let uc = fg.wire_coords[u.0 as usize];
                if u != seed_w {
                    let dx = usize::from(uc.x.abs_diff(seed_coord.x));
                    let dy = usize::from(uc.y.abs_diff(seed_coord.y));
                    if dx <= max_dx && dy <= max_dy {
                        let idx = dy * stride + dx;
                        if d < raw_min[idx] {
                            raw_min[idx] = d;
                        }
                        if is_sink_pin[u.0 as usize] && d < sink_min[idx] {
                            sink_min[idx] = d;
                        }
                    }
                }
                let start = fg.downhill_offsets[u.0 as usize] as usize;
                let end = fg.downhill_offsets[u.0 as usize + 1] as usize;
                for &edge in &fg.downhill_edges[start..end] {
                    let v = edge.dst;
                    let vc = fg.wire_coords[v.0 as usize];
                    let hop = u32::from(uc.x.abs_diff(vc.x)) + u32::from(uc.y.abs_diff(vc.y));
                    if hop > fabric_max_hop {
                        continue;
                    }
                    let dx = usize::from(vc.x.abs_diff(seed_coord.x));
                    let dy = usize::from(vc.y.abs_diff(seed_coord.y));
                    if dx > max_dx || dy > max_dy {
                        continue;
                    }
                    let step = edge.delay_max.max(1);
                    if u == seed_w && step < first_hop {
                        first_hop = step;
                    }
                    let nd = d.saturating_add(step);
                    if nd < dist[v.0 as usize] && nd <= MAX_DIST_PS {
                        dist[v.0 as usize] = nd;
                        heap.push((std::cmp::Reverse(nd), v));
                    }
                }
            }
        } else {
            while let Some((std::cmp::Reverse(d), u)) = heap.pop() {
                if d > dist[u.0 as usize] || d > MAX_DIST_PS {
                    continue;
                }
                let Some(uc) = db.wire_coord(u) else {
                    continue;
                };
                if u != seed_w {
                    let dx = usize::from(uc.x.abs_diff(seed_coord.x));
                    let dy = usize::from(uc.y.abs_diff(seed_coord.y));
                    if dx <= max_dx && dy <= max_dy {
                        let idx = dy * stride + dx;
                        if d < raw_min[idx] {
                            raw_min[idx] = d;
                        }
                        if is_sink_pin[u.0 as usize] && d < sink_min[idx] {
                            sink_min[idx] = d;
                        }
                    }
                }
                let Some(pips) = db.wire_downhill_pips(u) else {
                    continue;
                };
                for &pid in pips {
                    let Some(v) = db.pip_dst(pid) else {
                        continue;
                    };
                    let Some(vc) = db.wire_coord(v) else {
                        continue;
                    };
                    let hop = u32::from(uc.x.abs_diff(vc.x)) + u32::from(uc.y.abs_diff(vc.y));
                    if hop > fabric_max_hop {
                        continue;
                    }
                    let dx = usize::from(vc.x.abs_diff(seed_coord.x));
                    let dy = usize::from(vc.y.abs_diff(seed_coord.y));
                    if dx > max_dx || dy > max_dy {
                        continue;
                    }
                    let step = db.pip_delay(pid).map_or(1, |dp| dp.max.0.max(1));
                    if u == seed_w && step < first_hop {
                        first_hop = step;
                    }
                    let nd = d.saturating_add(step);
                    if nd < dist[v.0 as usize] && nd <= MAX_DIST_PS {
                        dist[v.0 as usize] = nd;
                        heap.push((std::cmp::Reverse(nd), v));
                    }
                }
            }
        }

        if first_hop == i32::MAX {
            return Self::fallback();
        }

        // Fill unreached (dx, dy) cells (e.g. BRAM/DSP columns) from neighbors.
        let mut filled = raw_min.clone();
        if filled[0] == i32::MAX {
            filled[0] = first_hop;
        }
        // Estimate average per-tile slope along X and Y from reached entries.
        let mut slope_x_ps = 120i32;
        for dx in (1..=max_dx).rev() {
            if filled[dx] < i32::MAX {
                slope_x_ps = ((filled[dx] - first_hop).max(0) / dx as i32).max(20);
                break;
            }
        }
        let mut slope_y_ps = 120i32;
        for dy in (1..=max_dy).rev() {
            if filled[dy * stride] < i32::MAX {
                slope_y_ps = ((filled[dy * stride] - first_hop).max(0) / dy as i32).max(20);
                break;
            }
        }
        for dy in 0..=max_dy {
            for dx in 0..=max_dx {
                let idx = dy * stride + dx;
                if filled[idx] == i32::MAX {
                    let from_x = if dx > 0 {
                        filled[idx - 1].saturating_add(slope_x_ps)
                    } else {
                        i32::MAX
                    };
                    let from_y = if dy > 0 {
                        filled[idx - stride].saturating_add(slope_y_ps)
                    } else {
                        i32::MAX
                    };
                    filled[idx] = from_x.min(from_y);
                }
            }
        }

        // Build `est_ps` (BEL-output-to-BEL-input when available, capturing real
        // local-vs-span4 step delays) and strictly monotonic `lookahead_ps`
        // (admissible lower bound from `raw_min`).
        let mut est_ps = vec![0i32; grid_len];
        let mut lookahead_ps = vec![0i32; grid_len];
        for dy in 0..=max_dy {
            for dx in 0..=max_dx {
                let idx = dy * stride + dx;
                est_ps[idx] = if sink_min[idx] < i32::MAX {
                    sink_min[idx]
                } else if dx == 0 && dy == 0 {
                    filled[0]
                } else {
                    filled[idx].saturating_add(first_hop)
                };
                lookahead_ps[idx] = if dx == 0 && dy == 0 {
                    0
                } else {
                    (filled[idx] - first_hop).max(0)
                };
            }
        }
        // Reverse sweep ensures `lookahead_ps[dx][dy] <= lookahead_ps[dx'][dy']` for all `dx' >= dx, dy' >= dy`.
        for dy in (0..=max_dy).rev() {
            for dx in (0..=max_dx).rev() {
                let idx = dy * stride + dx;
                if dx < max_dx {
                    lookahead_ps[idx] = lookahead_ps[idx].min(lookahead_ps[idx + 1]);
                }
                if dy < max_dy {
                    lookahead_ps[idx] = lookahead_ps[idx].min(lookahead_ps[idx + stride]);
                }
            }
        }
        lookahead_ps[0] = 0;

        Self {
            max_dx,
            max_dy,
            est_ps,
            lookahead_ps,
            slope_x_ps,
            slope_y_ps,
            calibrated: true,
        }
    }

    /// Estimated BEL-to-BEL fabric wire delay (ps) between two tiles.
    #[inline]
    pub fn est_delay_ps(&self, a: TileCoord, b: TileCoord) -> i32 {
        let dx = usize::from(a.x.abs_diff(b.x));
        let dy = usize::from(a.y.abs_diff(b.y));
        if !self.calibrated {
            let d = (dx + dy) as i32;
            return if d == 0 { 150 } else { 250 + 280 * d };
        }
        let cx = dx.min(self.max_dx);
        let cy = dy.min(self.max_dy);
        let base = self.est_ps[cy * (self.max_dx + 1) + cx];
        let ex = (dx - cx) as i32;
        let ey = (dy - cy) as i32;
        base.saturating_add(ex.saturating_mul(self.slope_x_ps))
            .saturating_add(ey.saturating_mul(self.slope_y_ps))
    }

    /// Lower-bound fabric routing delay (ps) for A* heuristic between `(dx, dy)`.
    #[inline]
    pub fn lookahead_delay_ps(&self, dx: u32, dy: u32) -> i64 {
        if !self.calibrated || (dx == 0 && dy == 0) {
            return 0;
        }
        let dx = dx as usize;
        let dy = dy as usize;
        let cx = dx.min(self.max_dx);
        let cy = dy.min(self.max_dy);
        let base = i64::from(self.lookahead_ps[cy * (self.max_dx + 1) + cx]);
        let ex = (dx - cx) as i64;
        let ey = (dy - cy) as i64;
        base.saturating_add(ex.saturating_mul(i64::from(self.slope_x_ps)))
            .saturating_add(ey.saturating_mul(i64::from(self.slope_y_ps)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn archcheck_rejects_a_wire_driven_twice_by_one_net() {
        let db = ChipDb::mock_grid(1, 1);
        let mut nl = Netlist::new("double_driver");
        let net = nl.add_net("n");
        let driver = nl.add_cell("driver", "LUT4");
        let sink = nl.add_cell("sink", "LUT4");
        nl.connect(driver, "F", PortDir::Output, net).unwrap();
        nl.connect(sink, "I0", PortDir::Input, net).unwrap();
        let packed = PackedDesign::from_netlist(nl);

        let (from, to) = (BelId(0), BelId(1));
        let start = db.bel_pin_wire(from, "F").unwrap();
        let end = db.bel_pin_wire(to, "I0").unwrap();
        let pip = |src: WireId, dst: WireId| {
            let pip = db.pips.iter().find(|p| p.src == src && p.dst == dst);
            pip.unwrap().id
        };
        let via = |track: &str| {
            let track = db.wires.iter().find(|w| w.name == track).unwrap().id;
            [pip(start, track), pip(track, end)]
        };
        let mut pr = PlacedRouted {
            cell_to_bel: BTreeMap::from([(driver, from), (sink, to)]),
            net_pips: BTreeMap::from([(net, via("X0Y0_T0").to_vec())]),
        };
        archcheck(&db, &MockArch, &packed, &pr).unwrap();

        pr.net_pips.get_mut(&net).unwrap().extend(via("X0Y0_T1"));
        let err = archcheck(&db, &MockArch, &packed, &pr).unwrap_err();
        assert!(matches!(err, ArchCheckError::MultipleDrivers { wire, .. } if wire == end));
    }
}
