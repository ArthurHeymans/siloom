//! Shared incremental Static Timing Analysis (STA) engine:
//! - Sink-specific driver-to-sink delays along each net's routed tree.
//! - Real clock-target-to-net binding (separating clock `name` from `target`).
//! - Expanded fail-closed SDC subset (`create_clock`, `create_generated_clock`,
//!   `set_input_delay`, `set_output_delay`, `set_clock_groups -asynchronous`,
//!   `set_false_path`, `set_multicycle_path`).
//! - Setup and hold timing analysis with exact `incremental_sta == full_sta` parity.
//! - HDL source provenance (`file:line:col` / `SpanId`) on critical & hold paths.
//! - Fail-closed combinational loop detection.

mod analyze;
mod clocks;
mod filters;
pub mod paths;
mod reconstruct;
pub mod sdc;

pub use clocks::resolve_clock_periods;

pub use paths::{CheckKind, DetailedTimingReport, PathStage, SourceLoc, TimingDetails, TimingPath};
pub use sdc::{
    ClockConstraint, ExceptionKind, GeneratedClockConstraint, IoDelayEntry, PathException,
    PathFilter, SdcConstraints, SdcError, TargetKind,
};

use rustc_hash::FxHashMap;
use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId, Netlist, PinKey, PortDir, Signal};
use siloom_physdb::{Arch, DelayPair, DelayPs, DeviceView, PackedDesign, PlacedRouted, WireId};
use std::collections::{BTreeMap, VecDeque};
use thiserror::Error;

/// Default intrinsic register hold time in picoseconds.
/// `siloom-physdb::Arch` currently exposes `setup_time` but not `hold_time`;
/// once `Arch::hold_time` is added, STA can query it directly.
pub const DEFAULT_HOLD_TIME_PS: i32 = 0;

#[derive(Debug, Error)]
pub enum StaError {
    #[error("combinational loop detected involving net {0:?}")]
    CombinationalLoop(NetId),
    #[error("missing placement for cell {0:?}")]
    UnplacedCell(CellId),
    #[error("missing BEL pin `{pin}` on cell {cell:?}")]
    MissingBelPin { cell: CellId, pin: String },
    #[error("unmatched SDC constraint target: {0}")]
    UnmatchedConstraint(String),
    #[error("invalid SDC clock definition: {0}")]
    InvalidClock(String),
    #[error("incremental STA called before full_analyze initialized the engine")]
    NotInitialized,
}

/// Sink pin key: `(cell, interned logical port)`; see [`siloom_ir::PinKey`].
pub type SinkPinKey = PinKey;

/// Timing endpoint key used in [`TimingDetails`] and worst-path reports:
/// `(cell, port name)`, or `(CellId(u32::MAX), net name)` for a constrained
/// top-level output without a capturing cell.
pub type EndpointKey = (CellId, String);

/// Per-clock same-domain timing summary (`launch_clock == capture_clock`).
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
pub struct ClockDomainTiming {
    /// Target clock period in picoseconds.
    pub target_period_ps: i32,
    /// Worst same-clock reg-to-reg path delay in picoseconds (divided by `n_setup` for multicycle).
    pub worst_period_ps: i32,
    /// Achieved Fmax in MHz (`1_000_000 / worst_period_ps`, or 0 if no reg-to-reg paths).
    pub fmax_mhz: u32,
    /// Worst setup slack (ps) across constrained same-clock endpoints in this domain.
    pub wns_ps: i32,
    /// Total negative setup slack (ps, `<= 0`) across constrained same-clock endpoints.
    pub tns_ps: i64,
    /// Number of constrained same-clock endpoints in this domain.
    pub endpoints: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct TimingReport {
    /// Worst Negative Slack (setup) across constrained endpoints, in picoseconds.
    pub wns_ps: i32,
    /// Worst Negative Slack (setup) across constrained endpoints whose launch/capture
    /// clocks are either identical or commensurable (`setup_edge >= 10%` of the faster
    /// clock period), excluding unfixable near-zero asynchronous LCM edge alignments.
    #[serde(default)]
    pub fixable_wns_ps: i32,
    /// Worst Negative Slack (setup) across constrained same-clock endpoints
    /// (`launch_clock == capture_clock`), or `wns_ps` when none exist.
    #[serde(default)]
    pub same_clock_wns_ps: i32,
    /// Total Negative Slack (setup, `<= 0`) across constrained same-clock endpoints, in ps.
    #[serde(default)]
    pub same_clock_tns_ps: i64,
    /// Worst Hold Slack (signed) across constrained endpoints, in picoseconds
    /// (0 if no eligible hold checks exist).
    pub whs_ps: i32,
    /// Estimated Fmax in MHz (reg-to-reg worst clock domain when sequential
    /// paths exist, otherwise overall worst path).
    pub fmax_mhz: u32,
    /// Reg-to-reg Fmax in MHz excluding primary I/O endpoints (0 if no reg-to-reg paths).
    pub reg_to_reg_fmax_mhz: u32,
    /// Worst reg-to-reg path delay in picoseconds (0 if no reg-to-reg paths).
    pub worst_reg_period_ps: i32,
    /// Per-clock same-domain timing summary (`clock_name -> ClockDomainTiming`).
    #[serde(default)]
    pub clock_domains: BTreeMap<String, ClockDomainTiming>,
    /// Number of data capture endpoints lacking a matching clock constraint.
    pub unconstrained_endpoints: usize,
    /// SDC clock targets that matched no net in the netlist.
    pub unmatched_clocks: Vec<String>,
    /// Derived / generated clocks propagated through clock-generating cells (`name -> period_ps`).
    #[serde(default)]
    pub derived_clocks: BTreeMap<String, i32>,
    /// Raw physical arrival time at each net's driver pin (max corner, ps,
    /// SDC-independent). For SDC-aware arrivals (including I/O delays and
    /// exceptions), inspect [`TimingDetails`] via `full_analyze_detailed` / `timing_details`.
    pub driver_arrival_max: BTreeMap<NetId, DelayPs>,
    /// Raw physical arrival time at each sink pin (max corner, ps, SDC-independent)
    /// including sink-specific route delay.
    ///
    /// All `sink_*` maps are keyed by [`SinkPinKey`], whose port [`SymId`] is
    /// only meaningful with the interner of the netlist that was analyzed, or
    /// of a clone made from it after the analysis (interners only grow): look
    /// keys up with that netlist's `Netlist::pin_key`, never with a sibling
    /// clone or a re-packed or re-synthesized netlist.
    ///
    /// [`SymId`]: siloom_ir::SymId
    pub sink_arrival_max: BTreeMap<SinkPinKey, DelayPs>,
    /// Raw physical arrival time at each sink pin (min corner, ps, SDC-independent).
    pub sink_arrival_min: BTreeMap<SinkPinKey, DelayPs>,
    /// SDC-aware setup slack at each sink pin (ps), computed via backward required-time propagation.
    pub sink_slack_ps: BTreeMap<SinkPinKey, i32>,
    /// Fixed-point timing criticality (`0..=1000`, 1000 = most critical) per sink pin.
    pub sink_criticality: BTreeMap<SinkPinKey, u32>,
    /// Fixed-point timing criticality (`0..=1000`) per net (max over its sinks and bare outputs).
    pub net_criticality: BTreeMap<NetId, u32>,
}

/// Shared timing engine interface queried by mapping, placement, and routing.
pub trait TimingEngine {
    fn full_analyze(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
    ) -> Result<TimingReport, StaError>;

    /// Incrementally update arrival times starting from `dirty_nets`.
    fn incremental_update(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
        dirty_nets: &[NetId],
    ) -> Result<TimingReport, StaError>;
}

/// Internal alias kept for the STA's interned per-pin maps.
type SymPinKey = PinKey;

/// Reference STA engine computing sink-specific routed-tree delays and
/// supporting incremental dirty-cone updates (both delay increases & decreases).
#[derive(Debug, Default)]
pub struct StaEngine {
    driver_arrival_max: BTreeMap<NetId, DelayPs>,
    driver_arrival_min: BTreeMap<NetId, DelayPs>,
    sink_arrival_max: BTreeMap<SinkPinKey, DelayPs>,
    sink_arrival_min: BTreeMap<SinkPinKey, DelayPs>,
    /// Internal zero-allocation arrival & route-delay maps keyed by `(CellId, Sym)`.
    sink_arrival_max_sym: FxHashMap<SymPinKey, DelayPs>,
    sink_arrival_min_sym: FxHashMap<SymPinKey, DelayPs>,
    /// Exact physical driver-to-sink route delay per sink pin, maintained
    /// incrementally so min & max wire delays are always exact.
    sink_route_delay_sym: FxHashMap<SymPinKey, DelayPair>,
    /// Cached topology, resolved clocks, SDC IO delays, and capture endpoints
    /// reused across incremental updates on the same netlist and SDC.
    cached_prep: Option<analyze::PreparedSta>,
    /// Set to `true` only after a successful `full_analyze` / `full_analyze_detailed`.
    primed: bool,
}

impl StaEngine {
    /// Run a full analysis and return both the summary [`TimingReport`] and
    /// [`TimingDetails`] (hold WNS/TNS, per-sink hold slack, and up to
    /// `max_paths` worst setup & hold paths with HDL provenance).
    pub fn full_analyze_detailed(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
        max_paths: usize,
    ) -> Result<DetailedTimingReport, StaError> {
        self.clear_state();
        let all_nets: Vec<NetId> = packed.netlist.nets.iter().map(|n| n.id).collect();
        self.update_physical_cone(db, arch, packed, pr, &all_nets)?;
        let (report, details) =
            self.analyze_with_cache(arch, &packed.netlist, sdc, max_paths, true)?;
        self.primed = true;
        Ok(DetailedTimingReport { report, details })
    }

    /// Incrementally update from `dirty_nets` and return both summary and
    /// detailed timing reports (guaranteed identical to `full_analyze_detailed`).
    #[allow(clippy::too_many_arguments)]
    pub fn incremental_update_detailed(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
        dirty_nets: &[NetId],
        max_paths: usize,
    ) -> Result<DetailedTimingReport, StaError> {
        if !self.primed {
            return Err(StaError::NotInitialized);
        }
        self.update_physical_cone(db, arch, packed, pr, dirty_nets)?;
        let (report, details) =
            self.analyze_with_cache(arch, &packed.netlist, sdc, max_paths, true)?;
        Ok(DetailedTimingReport { report, details })
    }

    /// Extract [`TimingDetails`] (hold WNS/TNS and worst setup/hold paths with
    /// resolved HDL provenance) using the physical delays cached by a prior
    /// `full_analyze` or `incremental_update`.
    pub fn timing_details(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
        max_paths: usize,
    ) -> Result<TimingDetails, StaError> {
        let (_, details) = self.analyze_core(arch, netlist, sdc, max_paths, true)?;
        Ok(details)
    }

    fn clear_state(&mut self) {
        self.driver_arrival_max.clear();
        self.driver_arrival_min.clear();
        self.sink_arrival_max.clear();
        self.sink_arrival_min.clear();
        self.sink_arrival_max_sym.clear();
        self.sink_arrival_min_sym.clear();
        self.sink_route_delay_sym.clear();
        self.cached_prep = None;
        self.primed = false;
    }

    fn routed_wire_delays(
        db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        net_id: NetId,
    ) -> Result<FxHashMap<WireId, DelayPair>, StaError> {
        let netlist = &packed.netlist;
        let net = &netlist.nets[net_id];
        let Some(drv) = &net.driver else {
            return Ok(FxHashMap::default());
        };
        if net.users.is_empty() {
            return Ok(FxHashMap::default());
        }
        let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) else {
            return Ok(FxHashMap::default());
        };
        let drv_port = packed.physical_pin(drv.cell, drv.port);
        let drv_wire =
            db.bel_pin_wire(drv_bel, drv_port)
                .ok_or_else(|| StaError::MissingBelPin {
                    cell: drv.cell,
                    pin: drv_port.to_owned(),
                })?;

        let mut adj: FxHashMap<WireId, Vec<(WireId, DelayPair)>> = FxHashMap::default();
        if let Some(pips) = pr.net_pips.get(&net_id) {
            for &pip_id in pips {
                if let (Some(src), Some(dst), Some(delay)) =
                    (db.pip_src(pip_id), db.pip_dst(pip_id), db.pip_delay(pip_id))
                {
                    adj.entry(src).or_default().push((dst, delay));
                }
            }
        }

        let mut delays: FxHashMap<WireId, DelayPair> = FxHashMap::default();
        let mut q = VecDeque::new();
        delays.insert(drv_wire, DelayPair::default());
        q.push_back(drv_wire);

        while let Some(w) = q.pop_front() {
            let cur = delays[&w];
            if let Some(nexts) = adj.get(&w) {
                for &(nw, pd) in nexts {
                    let cand = DelayPair {
                        min: DelayPs(cur.min.0.saturating_add(pd.min.0)),
                        max: DelayPs(cur.max.0.saturating_add(pd.max.0)),
                    };
                    if let Some(prev) = delays.get_mut(&nw) {
                        let mut changed = false;
                        if cand.max.0 > prev.max.0 {
                            prev.max = cand.max;
                            changed = true;
                        }
                        if cand.min.0 < prev.min.0 {
                            prev.min = cand.min;
                            changed = true;
                        }
                        if changed {
                            q.push_back(nw);
                        }
                    } else {
                        delays.insert(nw, cand);
                        q.push_back(nw);
                    }
                }
            }
        }

        Ok(delays)
    }

    fn compute_driver_arrival(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        net_id: NetId,
    ) -> DelayPair {
        let net = &netlist.nets[net_id];
        let Some(drv) = &net.driver else {
            return DelayPair::default();
        };
        let cell = &netlist.cells[drv.cell];
        let kind = netlist.interner.resolve(cell.kind);
        let out_port = netlist.interner.resolve(drv.port);

        let is_endpoint = arch.is_timing_endpoint(netlist, cell);
        let is_seq_launch = is_endpoint && !arch.is_comb_output_on_endpoint(kind, out_port);
        let mut best_max = 0i32;
        let mut best_min = i32::MAX;
        let mut has_input = false;
        if is_seq_launch {
            let clk_cd = arch.cell_delay(kind, "CLK", out_port);
            best_max = clk_cd.max.0;
            best_min = clk_cd.min.0;
            has_input = true;
        }
        for p in &cell.ports {
            if p.dir == PortDir::Input
                && let Signal::Net(_) = p.signal
            {
                let in_port = netlist.interner.resolve(p.port);
                if is_endpoint && !arch.is_comb_arc_on_endpoint(kind, in_port, out_port) {
                    continue;
                }
                has_input = true;
                let sym_key = (cell.id, p.port);
                let in_max = self.sink_arrival_max_sym.get(&sym_key).map_or(0, |d| d.0);
                let in_min = self.sink_arrival_min_sym.get(&sym_key).map_or(0, |d| d.0);
                let cd = arch.cell_delay(kind, in_port, out_port);
                best_max = best_max.max(in_max.saturating_add(cd.max.0));
                best_min = best_min.min(in_min.saturating_add(cd.min.0));
            }
        }
        if !has_input {
            best_min = 0;
        }
        DelayPair {
            min: DelayPs(best_min),
            max: DelayPs(best_max),
        }
    }

    fn update_physical_cone(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        dirty_nets: &[NetId],
    ) -> Result<(), StaError> {
        let netlist = &packed.netlist;
        let n_nets = netlist.nets.len();

        let mut in_cone = vec![false; n_nets];
        let mut cone_list: Vec<NetId> = Vec::with_capacity(dirty_nets.len());
        let mut bfs = VecDeque::new();
        for &n in dirty_nets {
            let idx = n.0 as usize;
            if idx < n_nets && !in_cone[idx] {
                in_cone[idx] = true;
                cone_list.push(n);
                bfs.push_back(n);
            }
        }
        while let Some(nid) = bfs.pop_front() {
            for user in &netlist.nets[nid].users {
                let cell = &netlist.cells[user.cell];
                let kind = netlist.interner.resolve(cell.kind);
                let uport = netlist.interner.resolve(user.port);
                let is_ep = arch.is_timing_endpoint(netlist, cell);
                for p in &cell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(out_net) = p.signal
                    {
                        if is_ep
                            && !arch.is_comb_arc_on_endpoint(
                                kind,
                                uport,
                                netlist.interner.resolve(p.port),
                            )
                        {
                            continue;
                        }
                        let oi = out_net.0 as usize;
                        if !in_cone[oi] {
                            in_cone[oi] = true;
                            cone_list.push(out_net);
                            bfs.push_back(out_net);
                        }
                    }
                }
            }
        }

        let mut indegree = vec![0u32; n_nets];
        let mut edges: FxHashMap<NetId, Vec<NetId>> =
            FxHashMap::with_capacity_and_hasher(cone_list.len(), Default::default());
        for &nid in &cone_list {
            for user in &netlist.nets[nid].users {
                let cell = &netlist.cells[user.cell];
                let kind = netlist.interner.resolve(cell.kind);
                let uport = netlist.interner.resolve(user.port);
                let is_ep = arch.is_timing_endpoint(netlist, cell);
                for p in &cell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(out_net) = p.signal
                        && in_cone[out_net.0 as usize]
                    {
                        if is_ep
                            && !arch.is_comb_arc_on_endpoint(
                                kind,
                                uport,
                                netlist.interner.resolve(p.port),
                            )
                        {
                            continue;
                        }
                        edges.entry(nid).or_default().push(out_net);
                        indegree[out_net.0 as usize] += 1;
                    }
                }
            }
        }

        let mut ready: VecDeque<NetId> = cone_list
            .iter()
            .copied()
            .filter(|&n| indegree[n.0 as usize] == 0)
            .collect();
        let mut topo = Vec::with_capacity(cone_list.len());
        while let Some(n) = ready.pop_front() {
            topo.push(n);
            if let Some(outs) = edges.get(&n) {
                for &o in outs {
                    let deg = &mut indegree[o.0 as usize];
                    *deg -= 1;
                    if *deg == 0 {
                        ready.push_back(o);
                    }
                }
            }
        }
        if topo.len() != cone_list.len() {
            let loop_net = (0..n_nets)
                .find_map(|i| (in_cone[i] && indegree[i] > 0).then_some(NetId(i as u32)))
                .unwrap();
            return Err(StaError::CombinationalLoop(loop_net));
        }

        for nid in topo {
            let drv_d = self.compute_driver_arrival(arch, netlist, nid);
            self.driver_arrival_max.insert(nid, drv_d.max);
            self.driver_arrival_min.insert(nid, drv_d.min);

            let wire_delays = Self::routed_wire_delays(db, packed, pr, nid)?;
            // A driverless net (an off-chip pad net) has no routing to sink pins.
            let routed = netlist.nets[nid].driver.is_some();
            for user in &netlist.nets[nid].users {
                let pport = packed.physical_pin(user.cell, user.port);
                let route_d = if routed && let Some(&u_bel) = pr.cell_to_bel.get(&user.cell) {
                    let u_wire =
                        db.bel_pin_wire(u_bel, pport)
                            .ok_or_else(|| StaError::MissingBelPin {
                                cell: user.cell,
                                pin: pport.to_owned(),
                            })?;
                    wire_delays.get(&u_wire).copied().unwrap_or_default()
                } else {
                    DelayPair::default()
                };
                let arr_max = DelayPs(drv_d.max.0.saturating_add(route_d.max.0));
                let arr_min = DelayPs(drv_d.min.0.saturating_add(route_d.min.0));
                let sym_key = (user.cell, user.port);
                self.sink_route_delay_sym.insert(sym_key, route_d);
                self.sink_arrival_max_sym.insert(sym_key, arr_max);
                self.sink_arrival_min_sym.insert(sym_key, arr_min);
                self.sink_arrival_max.insert(sym_key, arr_max);
                self.sink_arrival_min.insert(sym_key, arr_min);
            }
        }

        Ok(())
    }
}

impl TimingEngine for StaEngine {
    fn full_analyze(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
    ) -> Result<TimingReport, StaError> {
        self.clear_state();
        let all_nets: Vec<NetId> = packed.netlist.nets.iter().map(|n| n.id).collect();
        self.update_physical_cone(db, arch, packed, pr, &all_nets)?;
        let (report, _) = self.analyze_with_cache(arch, &packed.netlist, sdc, 0, false)?;
        self.primed = true;
        Ok(report)
    }

    fn incremental_update(
        &mut self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        sdc: &SdcConstraints,
        dirty_nets: &[NetId],
    ) -> Result<TimingReport, StaError> {
        if !self.primed {
            return Err(StaError::NotInitialized);
        }
        self.update_physical_cone(db, arch, packed, pr, dirty_nets)?;
        let (report, _) = self.analyze_with_cache(arch, &packed.netlist, sdc, 0, false)?;
        Ok(report)
    }
}

#[cfg(test)]
mod tests;
