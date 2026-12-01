//! Shared incremental Static Timing Analysis (STA) engine:
//! - Sink-specific driver-to-sink delays along each net's routed tree.
//! - Real clock-target-to-net binding (separating clock `name` from `target`).
//! - Expanded fail-closed SDC subset (`create_clock`, `create_generated_clock`,
//!   `set_input_delay`, `set_output_delay`, `set_clock_groups -asynchronous`,
//!   `set_false_path`, `set_multicycle_path`).
//! - Setup and hold timing analysis with exact `incremental_sta == full_sta` parity.
//! - HDL source provenance (`file:line:col` / `SpanId`) on critical & hold paths.
//! - Fail-closed combinational loop detection.

pub mod paths;
pub mod sdc;

pub use paths::{CheckKind, DetailedTimingReport, PathStage, SourceLoc, TimingDetails, TimingPath};
pub use sdc::{
    ClockConstraint, ExceptionKind, GeneratedClockConstraint, IoDelayEntry, PathException,
    PathFilter, SdcConstraints, SdcError, TargetKind,
};

use paths::resolve_stage_sources;
use rustc_hash::{FxHashMap, FxHashSet};
use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, SymId};
use siloom_physdb::{Arch, DelayPair, DelayPs, DeviceView, PackedDesign, PlacedRouted, WireId};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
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
}

/// Sink pin key: `(cell, logical_port_name)`.
pub type SinkPinKey = (CellId, String);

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

/// Internal zero-allocation sink pin key using interned port [`Sym`].
type SymPinKey = (CellId, SymId);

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
        let (report, details) = self.analyze_core(arch, &packed.netlist, sdc, max_paths, true)?;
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
        self.update_physical_cone(db, arch, packed, pr, dirty_nets)?;
        let (report, details) = self.analyze_core(arch, &packed.netlist, sdc, max_paths, true)?;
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
    }

    fn routed_wire_delays(
        db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        net_id: NetId,
    ) -> Result<FxHashMap<WireId, DelayPair>, StaError> {
        let netlist = &packed.netlist;
        let net = &netlist.nets[net_id.0 as usize];
        let Some(drv) = &net.driver else {
            return Ok(FxHashMap::default());
        };
        let Some(&drv_bel) = pr.cell_to_bel.get(&drv.cell) else {
            return Ok(FxHashMap::default());
        };
        let drv_port = packed.physical_pin(drv.cell, netlist.interner.resolve(drv.port));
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
        let net = &netlist.nets[net_id.0 as usize];
        let Some(drv) = &net.driver else {
            return DelayPair::default();
        };
        let cell = &netlist.cells[drv.cell.0 as usize];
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
            for user in &netlist.nets[nid.0 as usize].users {
                let cell = &netlist.cells[user.cell.0 as usize];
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
            for user in &netlist.nets[nid.0 as usize].users {
                let cell = &netlist.cells[user.cell.0 as usize];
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
            for user in &netlist.nets[nid.0 as usize].users {
                let lport = netlist.interner.resolve(user.port);
                let pport = packed.physical_pin(user.cell, lport);
                let route_d = if let Some(&u_bel) = pr.cell_to_bel.get(&user.cell) {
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
                let key = (user.cell, lport.to_owned());
                self.sink_arrival_max.insert(key.clone(), arr_max);
                self.sink_arrival_min.insert(key, arr_min);
            }
        }

        Ok(())
    }
}

struct NameIndex<'a> {
    /// Exact net `hier_name -> NetId` (only from `netlist.nets`).
    raw_net_name_to_id: FxHashMap<&'a str, NetId>,
    /// Union of net names and top-level port names (top ports take precedence).
    net_name_to_id: FxHashMap<Cow<'a, str>, NetId>,
    /// Exact top-level port name -> `(NetId, PortDir)`.
    top_port_to_net: FxHashMap<Cow<'a, str>, (NetId, PortDir)>,
    cell_name_to_id: FxHashMap<&'a str, CellId>,
}

impl<'a> NameIndex<'a> {
    fn build(netlist: &'a Netlist) -> Self {
        let mut raw_net_name_to_id: FxHashMap<&'a str, NetId> =
            FxHashMap::with_capacity_and_hasher(netlist.nets.len(), Default::default());
        let mut net_name_to_id: FxHashMap<Cow<'a, str>, NetId> =
            FxHashMap::with_capacity_and_hasher(
                netlist.nets.len() + netlist.top_ports.len(),
                Default::default(),
            );
        for n in &netlist.nets {
            let name = n.hier_name.as_str();
            raw_net_name_to_id.insert(name, n.id);
            net_name_to_id.insert(Cow::Borrowed(name), n.id);
        }
        let mut top_port_to_net: FxHashMap<Cow<'a, str>, (NetId, PortDir)> = FxHashMap::default();
        for tp in &netlist.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    let pname: Cow<'a, str> = if tp.bits.len() == 1 {
                        Cow::Borrowed(tp.name.as_str())
                    } else {
                        Cow::Owned(format!("{}[{bit_idx}]", tp.name))
                    };
                    net_name_to_id.insert(pname.clone(), nid);
                    top_port_to_net.insert(pname, (nid, tp.dir));
                }
            }
        }
        let mut cell_name_to_id: FxHashMap<&'a str, CellId> =
            FxHashMap::with_capacity_and_hasher(netlist.cells.len(), Default::default());
        for c in &netlist.cells {
            cell_name_to_id.insert(c.hier_name.as_str(), c.id);
        }
        Self {
            raw_net_name_to_id,
            net_name_to_id,
            top_port_to_net,
            cell_name_to_id,
        }
    }

    fn resolve_pin_net(&self, netlist: &Netlist, target: &str) -> Option<NetId> {
        let (cell_name, pin_name) = target.rsplit_once('/')?;
        let &cid = self.cell_name_to_id.get(cell_name)?;
        for p in &netlist.cells[cid.0 as usize].ports {
            if netlist.interner.resolve(p.port) == pin_name
                && let Signal::Net(nid) = p.signal
            {
                return Some(nid);
            }
        }
        None
    }

    fn resolve_typed_net(
        &self,
        netlist: &Netlist,
        target: &str,
        kind: TargetKind,
    ) -> Option<NetId> {
        match kind {
            TargetKind::Port => self.top_port_to_net.get(target).map(|&(n, _)| n),
            TargetKind::Net => self.raw_net_name_to_id.get(target).copied(),
            TargetKind::Pin => self.resolve_pin_net(netlist, target),
            TargetKind::Any => self
                .net_name_to_id
                .get(target)
                .copied()
                .or_else(|| self.resolve_pin_net(netlist, target)),
            TargetKind::Clock => None,
        }
    }
}

fn gcd_u128(mut a: u128, mut b: u128) -> u128 {
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a.max(1)
}

fn lcm_u128(a: u128, b: u128) -> Option<u128> {
    let g = gcd_u128(a, b);
    (a / g).checked_mul(b)
}

fn div_ceil_i128(num: i128, den: i128) -> i128 {
    debug_assert!(den > 0);
    let q = num / den;
    let r = num % den;
    if r > 0 { q + 1 } else { q }
}

fn clamp_i64_to_i32(v: i64) -> i32 {
    v.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

#[derive(Debug, Clone)]
struct ClockInfo {
    name: String,
    /// Exact period in picoseconds as a reduced rational `period_num / period_den`.
    period_num: u128,
    period_den: u128,
    /// Rounded/clamped integer period in picoseconds (for reporting & `derived_clocks`).
    period_ps: i32,
    /// Clock name used for async-group matching (arch-derived clocks inherit
    /// their master's group name; explicit SDC clocks use their own name).
    group_name: String,
}

impl ClockInfo {
    fn from_primary(name: String, period_ps: i32) -> Self {
        Self {
            group_name: name.clone(),
            name,
            period_num: period_ps as u128,
            period_den: 1,
            period_ps,
        }
    }

    fn scaled(&self, mul: u64, den: u64, name: String, group_name: String) -> Option<Self> {
        if mul == 0 || den == 0 {
            return None;
        }
        let raw_num = self.period_num.checked_mul(u128::from(den))?;
        let raw_den = self.period_den.checked_mul(u128::from(mul))?;
        let g = gcd_u128(raw_num, raw_den);
        let period_num = raw_num / g;
        let period_den = raw_den / g;
        let period_ps = (period_num / period_den).clamp(1, i32::MAX as u128) as i32;
        Some(Self {
            name,
            period_num,
            period_den,
            period_ps,
            group_name,
        })
    }

    /// Compare two rational periods (`self < other`).
    fn is_faster_than(&self, other: &Self) -> bool {
        match (
            self.period_num.checked_mul(other.period_den),
            other.period_num.checked_mul(self.period_den),
        ) {
            (Some(lhs), Some(rhs)) => lhs < rhs,
            _ => self.period_ps < other.period_ps,
        }
    }
}

/// Exact conservative setup edge (floor to ps) between ideal rising zero-phase clocks.
/// Fails closed if exact rational edge arithmetic overflows `u128`/`i64`.
fn setup_edge_ps(launch: &ClockInfo, capture: &ClockInfo, n_setup: u32) -> Result<i64, StaError> {
    let overflow = || {
        StaError::InvalidClock(format!(
            "clock edge arithmetic overflow between `{}` and `{}`",
            launch.name, capture.name
        ))
    };
    let d = lcm_u128(launch.period_den, capture.period_den).ok_or_else(overflow)?;
    let l_num = launch
        .period_num
        .checked_mul(d / launch.period_den)
        .ok_or_else(overflow)?;
    let c_num = capture
        .period_num
        .checked_mul(d / capture.period_den)
        .ok_or_else(overflow)?;
    let base_num = gcd_u128(l_num, c_num);
    let extra = u128::from(n_setup.saturating_sub(1))
        .checked_mul(c_num)
        .ok_or_else(overflow)?;
    let edge_num = base_num.checked_add(extra).ok_or_else(overflow)?;
    i64::try_from(edge_num / d).map_err(|_| overflow())
}

/// Exact conservative hold edge (ceil to ps) between ideal rising zero-phase clocks.
/// Fails closed if exact rational edge arithmetic overflows `i128`/`i64`.
fn hold_edge_ps(
    launch: &ClockInfo,
    capture: &ClockInfo,
    n_setup: u32,
    m_hold: u32,
) -> Result<i64, StaError> {
    let overflow = || {
        StaError::InvalidClock(format!(
            "clock edge arithmetic overflow between `{}` and `{}`",
            launch.name, capture.name
        ))
    };
    let d = lcm_u128(launch.period_den, capture.period_den).ok_or_else(overflow)?;
    let l_num = launch
        .period_num
        .checked_mul(d / launch.period_den)
        .ok_or_else(overflow)?;
    let c_num = capture
        .period_num
        .checked_mul(d / capture.period_den)
        .ok_or_else(overflow)?;
    let d_i = i128::try_from(d).map_err(|_| overflow())?;
    let l_i = i128::try_from(l_num).map_err(|_| overflow())?;
    let c_i = i128::try_from(c_num).map_err(|_| overflow())?;
    let term_c = i128::from(n_setup.saturating_sub(1))
        .checked_mul(c_i)
        .ok_or_else(overflow)?;
    let term_l = i128::from(m_hold).checked_mul(l_i).ok_or_else(overflow)?;
    let num = term_c.checked_sub(term_l).ok_or_else(overflow)?;
    i64::try_from(div_ceil_i128(num, d_i)).map_err(|_| overflow())
}

struct ClockResolution {
    net_to_clock: FxHashMap<NetId, ClockInfo>,
    clock_name_to_info: FxHashMap<String, ClockInfo>,
    unmatched_clocks: Vec<String>,
    derived_clocks: BTreeMap<String, i32>,
    error: Option<StaError>,
}

/// Resolve all SDC `create_clock` and `create_generated_clock` targets and
/// propagate them through architecture-declared clock buffers and PLLs.
fn resolve_clocks_internal(
    arch: &dyn Arch,
    netlist: &Netlist,
    sdc: &SdcConstraints,
    idx: &NameIndex<'_>,
) -> ClockResolution {
    let mut net_to_clock: FxHashMap<NetId, ClockInfo> = FxHashMap::default();
    let mut clock_name_to_info: FxHashMap<String, ClockInfo> = FxHashMap::default();
    let mut unmatched_clocks = Vec::new();
    let mut first_error: Option<StaError> = None;

    for clk in sdc.clocks.values() {
        if clk.period_ps <= 0 {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "clock `{}` has non-positive period {} ps",
                    clk.name, clk.period_ps
                )));
            }
            continue;
        }
        let info = ClockInfo::from_primary(clk.name.clone(), clk.period_ps);
        clock_name_to_info.insert(clk.name.clone(), info.clone());
        let kind = sdc
            .clock_target_kinds
            .get(&clk.name)
            .copied()
            .unwrap_or(TargetKind::Any);
        if let Some(nid) = idx.resolve_typed_net(netlist, clk.target.as_str(), kind) {
            if let Some(existing) = net_to_clock.get(&nid) {
                if first_error.is_none() {
                    first_error = Some(StaError::InvalidClock(format!(
                        "multiple primary clocks (`{}` and `{}`) target net `{}`",
                        existing.name, clk.name, netlist.nets[nid.0 as usize].hier_name
                    )));
                }
            } else {
                net_to_clock.insert(nid, info);
            }
        } else {
            unmatched_clocks.push(clk.target.clone());
        }
    }

    let sdc_clock_nets: FxHashSet<NetId> = net_to_clock.keys().copied().collect();
    let mut derived_clocks: BTreeMap<String, i32> = BTreeMap::new();

    // `(out_net, mul, den, explicit_name_opt, is_arch_generated)`
    type ClkEdge = (NetId, u64, u64, Option<String>, bool);
    let mut clk_edges: FxHashMap<NetId, Vec<ClkEdge>> = FxHashMap::default();
    let mut explicit_gen_targets: FxHashSet<NetId> = FxHashSet::default();
    let mut resolved_gen_clocks: Vec<(String, NetId)> = Vec::new();

    for gen_clk in sdc.generated_clocks.values() {
        if gen_clk.divide_by == 0 || gen_clk.multiply_by == 0 {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "create_generated_clock `{}` has zero divide_by or multiply_by ratio",
                    gen_clk.name
                )));
            }
            continue;
        }
        let Some(src_n) =
            idx.resolve_typed_net(netlist, gen_clk.source.as_str(), gen_clk.source_kind)
        else {
            if first_error.is_none() {
                first_error = Some(StaError::UnmatchedConstraint(format!(
                    "create_generated_clock `{}` source `{}` not found",
                    gen_clk.name, gen_clk.source
                )));
            }
            continue;
        };
        let Some(tgt_n) =
            idx.resolve_typed_net(netlist, gen_clk.target.as_str(), gen_clk.target_kind)
        else {
            if first_error.is_none() {
                first_error = Some(StaError::UnmatchedConstraint(format!(
                    "create_generated_clock `{}` target `{}` not found",
                    gen_clk.name, gen_clk.target
                )));
            }
            continue;
        };
        if src_n == tgt_n {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "create_generated_clock `{}` source and target resolve to the same net",
                    gen_clk.name
                )));
            }
            continue;
        }
        if sdc_clock_nets.contains(&tgt_n) {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "create_generated_clock `{}` targets net `{}` which already has a primary clock",
                    gen_clk.name, netlist.nets[tgt_n.0 as usize].hier_name
                )));
            }
            continue;
        }
        if !explicit_gen_targets.insert(tgt_n) && first_error.is_none() {
            first_error = Some(StaError::InvalidClock(format!(
                "multiple generated clocks target net `{}`",
                netlist.nets[tgt_n.0 as usize].hier_name
            )));
        }
        clk_edges.entry(src_n).or_default().push((
            tgt_n,
            u64::from(gen_clk.multiply_by),
            u64::from(gen_clk.divide_by),
            Some(gen_clk.name.clone()),
            false,
        ));
        resolved_gen_clocks.push((gen_clk.name.clone(), tgt_n));
    }

    let find_port_net = |cell: &siloom_ir::Cell, port_name: &str| -> Option<NetId> {
        cell.ports.iter().find_map(|p| {
            if netlist.interner.resolve(p.port) == port_name {
                match p.signal {
                    Signal::Net(n) => Some(n),
                    _ => None,
                }
            } else {
                None
            }
        })
    };

    for cell in &netlist.cells {
        let kind = netlist.interner.resolve(cell.kind);
        if let Some((in_name, out_name)) = arch.clock_buffer_ports(kind)
            && let (Some(in_n), Some(out_n)) =
                (find_port_net(cell, in_name), find_port_net(cell, out_name))
            && !explicit_gen_targets.contains(&out_n)
        {
            clk_edges
                .entry(in_n)
                .or_default()
                .push((out_n, 1, 1, None, false));
        }
        for (in_name, out_name, mul, den) in arch.generated_clocks(kind, &cell.params) {
            if mul == 0 || den == 0 {
                continue;
            }
            if let (Some(in_n), Some(out_n)) =
                (find_port_net(cell, in_name), find_port_net(cell, out_name))
                && !explicit_gen_targets.contains(&out_n)
            {
                clk_edges
                    .entry(in_n)
                    .or_default()
                    .push((out_n, mul, den, None, true));
            }
        }
    }

    let mut worklist: VecDeque<NetId> = {
        let mut seeds: Vec<NetId> = net_to_clock.keys().copied().collect();
        seeds.sort_by_key(|n| n.0);
        seeds.into()
    };
    let mut expanded: FxHashSet<NetId> = FxHashSet::default();
    while let Some(in_n) = worklist.pop_front() {
        if !expanded.insert(in_n) {
            continue;
        }
        let Some(base_info) = net_to_clock.get(&in_n).cloned() else {
            continue;
        };
        if base_info.period_ps <= 0 {
            continue;
        }
        let Some(edges) = clk_edges.get(&in_n) else {
            continue;
        };
        for (out_n, mul, den, explicit_name, is_arch_gen) in edges {
            let out_n = *out_n;
            if sdc_clock_nets.contains(&out_n) || expanded.contains(&out_n) {
                continue;
            }
            let cand_info = if let Some(gen_name) = explicit_name {
                let Some(scaled) = base_info.scaled(*mul, *den, gen_name.clone(), gen_name.clone())
                else {
                    if first_error.is_none() {
                        first_error = Some(StaError::InvalidClock(format!(
                            "generated clock `{gen_name}` period arithmetic overflow"
                        )));
                    }
                    continue;
                };
                scaled
            } else if *is_arch_gen {
                let out_net_name = &netlist.nets[out_n.0 as usize].hier_name;
                let derived_name = format!("{}->{out_net_name}", base_info.name);
                let Some(scaled) =
                    base_info.scaled(*mul, *den, derived_name, base_info.group_name.clone())
                else {
                    continue;
                };
                scaled
            } else {
                base_info.clone()
            };

            let improves = net_to_clock
                .get(&out_n)
                .is_none_or(|cur| cand_info.is_faster_than(cur));
            if improves {
                if explicit_name.is_some() {
                    derived_clocks.insert(cand_info.name.clone(), cand_info.period_ps);
                    clock_name_to_info.insert(cand_info.name.clone(), cand_info.clone());
                } else if *is_arch_gen {
                    derived_clocks
                        .entry(cand_info.name.clone())
                        .and_modify(|p| *p = (*p).min(cand_info.period_ps))
                        .or_insert(cand_info.period_ps);
                    clock_name_to_info
                        .entry(cand_info.name.clone())
                        .and_modify(|cur| {
                            if cand_info.is_faster_than(cur) {
                                *cur = cand_info.clone();
                            }
                        })
                        .or_insert_with(|| cand_info.clone());
                }
                net_to_clock.insert(out_n, cand_info);
                worklist.push_back(out_n);
            }
        }
    }

    // Verify all explicit generated clocks were reached (catches disconnected sources & cycles).
    for (gen_name, tgt_n) in resolved_gen_clocks {
        if net_to_clock
            .get(&tgt_n)
            .is_none_or(|info| info.name != gen_name)
            && first_error.is_none()
        {
            first_error = Some(StaError::InvalidClock(format!(
                "create_generated_clock `{gen_name}` could not derive from a valid clock source (missing master clock or cycle)"
            )));
        }
    }

    ClockResolution {
        net_to_clock,
        clock_name_to_info,
        unmatched_clocks,
        derived_clocks,
        error: first_error,
    }
}

/// Resolve per-clock-net periods (ps) from SDC constraints and architecture
/// clock buffers / generated clocks (e.g. PLLs), for multi-clock placement.
pub fn resolve_clock_periods(
    arch: &dyn Arch,
    netlist: &Netlist,
    sdc: &SdcConstraints,
) -> BTreeMap<NetId, i32> {
    let idx = NameIndex::build(netlist);
    let resolved = resolve_clocks_internal(arch, netlist, sdc, &idx);
    resolved
        .net_to_clock
        .into_iter()
        .map(|(nid, info)| (nid, info.period_ps))
        .collect()
}

fn clock_in_group(group: &BTreeSet<String>, info: &ClockInfo) -> bool {
    group.contains(&info.name) || group.contains(&info.group_name)
}

fn are_clocks_async(sdc: &SdcConstraints, clk_a: &ClockInfo, clk_b: &ClockInfo) -> bool {
    if clk_a.name == clk_b.name {
        return false;
    }
    for groups in &sdc.async_clock_groups {
        if groups.len() == 1 {
            let g = &groups[0];
            if clock_in_group(g, clk_a) != clock_in_group(g, clk_b) {
                return true;
            }
        } else {
            let a_in: Vec<usize> = groups
                .iter()
                .enumerate()
                .filter_map(|(i, g)| clock_in_group(g, clk_a).then_some(i))
                .collect();
            let b_in: Vec<usize> = groups
                .iter()
                .enumerate()
                .filter_map(|(i, g)| clock_in_group(g, clk_b).then_some(i))
                .collect();
            for &ga in &a_in {
                for &gb in &b_in {
                    if ga != gb {
                        return true;
                    }
                }
            }
        }
    }
    false
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum LaunchKind {
    Reg,
    IoConstrained,
    IoUnconstrained,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct ClassKey {
    kind: LaunchKind,
    clock: Option<String>,
    /// Sorted `(exception_idx, matched_from_specificity)` pairs for this launch.
    from_matches: Vec<(u32, u8)>,
}

#[derive(Debug, Clone)]
enum PredArc {
    Startpoint {
        cell: Option<CellId>,
        out_port: Option<String>,
        io_net: Option<NetId>,
        delay_ps: i64,
    },
    CombStep {
        cell: CellId,
        in_port: String,
        out_port: String,
        in_net: NetId,
        cell_delay_ps: i64,
        wire_delay_ps: i64,
    },
}

#[derive(Debug, Clone, Default)]
struct ClassNetArrival {
    max: Option<i64>,
    min: Option<i64>,
    pred_max: Option<PredArc>,
    pred_min: Option<PredArc>,
}

struct ResolvedIoDelay {
    net: NetId,
    clock_info: ClockInfo,
    delay: DelayPair,
    has_min: bool,
    has_max: bool,
}

#[derive(Debug, Clone)]
struct CaptureEndpoint {
    sink_key: SinkPinKey,
    sym_key: Option<SymPinKey>,
    cell: Option<CellId>,
    in_port: Option<String>,
    io_out_port: Option<String>,
    net: NetId,
    /// Optional pad/port net when `set_output_delay` targeted an `IOB`'s pad net.
    io_net: Option<NetId>,
    capture_clock: Option<ClockInfo>,
    is_io: bool,
    /// `Some((max_offset, min_offset, has_max, has_min))` for constrained outputs;
    /// `None` for registers or unconstrained I/O.
    output_delay: Option<(i64, i64, bool, bool)>,
    /// Output buffer cell delay (`D_OUT_0 -> PACKAGE_PIN` or `I -> O`) for constrained I/O.
    io_cell_delay: DelayPair,
    setup_time_ps: i64,
}

struct PathCandidate {
    check: CheckKind,
    slack_ps: i64,
    arrival_ps: i64,
    required_ps: i64,
    sink_key: SinkPinKey,
    endpoint_cell: Option<CellId>,
    endpoint_port: Option<String>,
    endpoint_out_port: Option<String>,
    endpoint_net: NetId,
    endpoint_io_net: Option<NetId>,
    endpoint_cell_delay_ps: i64,
    wire_delay_ps: i64,
    class_id: usize,
    capture_clock: Option<String>,
}

fn validate_path_filter(
    filter: &PathFilter,
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    clock_infos: &FxHashMap<String, ClockInfo>,
    net_to_clock: &FxHashMap<NetId, ClockInfo>,
) -> Result<(), StaError> {
    match filter {
        PathFilter::Clock(c) => {
            if !clock_infos.contains_key(c) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_clocks {c}` matched no clock"
                )));
            }
        }
        PathFilter::Port(p) => {
            if !idx.top_port_to_net.contains_key(p.as_str()) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_ports {p}` matched no top-level port"
                )));
            }
        }
        PathFilter::Net(n) => {
            if !idx.raw_net_name_to_id.contains_key(n.as_str()) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_nets {n}` matched no net"
                )));
            }
        }
        PathFilter::Cell(c) => {
            if !idx.cell_name_to_id.contains_key(c.as_str()) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_cells {c}` matched no cell"
                )));
            }
        }
        PathFilter::Pin { cell, pin } => {
            let ok = idx.cell_name_to_id.get(cell.as_str()).is_some_and(|&cid| {
                netlist.cells[cid.0 as usize]
                    .ports
                    .iter()
                    .any(|p| netlist.interner.resolve(p.port) == pin)
            });
            if !ok {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `get_pins {cell}/{pin}` matched no pin"
                )));
            }
        }
        PathFilter::Any(name) => {
            let is_clk = clock_infos.contains_key(name);
            let port_nid = idx.top_port_to_net.get(name.as_str()).map(|&(n, _)| n);
            let raw_nid = idx.raw_net_name_to_id.get(name.as_str()).copied();
            let is_cell = idx.cell_name_to_id.contains_key(name.as_str());
            let is_pin = idx.resolve_pin_net(netlist, name).is_some();

            if let (Some(pn), Some(rn)) = (port_nid, raw_nid)
                && pn != rn
            {
                return Err(StaError::UnmatchedConstraint(format!(
                    "ambiguous bare selector `{name}` matches distinct top port and internal net; use get_ports or get_nets"
                )));
            }
            let matched_net = port_nid.or(raw_nid);
            let clk_distinct_from_net = is_clk
                && matched_net.is_some_and(|nid| {
                    net_to_clock.get(&nid).map(|c| c.name.as_str()) != Some(name.as_str())
                });
            if clk_distinct_from_net {
                return Err(StaError::UnmatchedConstraint(format!(
                    "ambiguous bare selector `{name}` matches both a clock and an unrelated net/port; use get_clocks/get_ports/get_nets"
                )));
            }
            let categories = usize::from(is_clk || matched_net.is_some())
                + usize::from(is_cell)
                + usize::from(is_pin);
            if categories == 0 {
                return Err(StaError::UnmatchedConstraint(format!(
                    "exception filter `{name}` matched no clock, port, net, cell, or pin"
                )));
            }
            if categories > 1 {
                return Err(StaError::UnmatchedConstraint(format!(
                    "ambiguous bare selector `{name}`; use explicit get_clocks/get_ports/get_nets/get_cells/get_pins"
                )));
            }
        }
    }
    Ok(())
}

struct PointRef<'a> {
    clock_name: Option<&'a str>,
    cell: Option<CellId>,
    port: Option<&'a str>,
    net: NetId,
    io_net: Option<NetId>,
}

fn filter_matches_point(
    filter: &PathFilter,
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    pt: &PointRef<'_>,
) -> bool {
    let raw_net_matches = |target: &str| -> bool {
        idx.raw_net_name_to_id
            .get(target)
            .is_some_and(|&nid| nid == pt.net || pt.io_net == Some(nid))
    };
    let port_matches = |target: &str| -> bool {
        idx.top_port_to_net
            .get(target)
            .is_some_and(|&(nid, _)| nid == pt.net || pt.io_net == Some(nid))
    };
    match filter {
        PathFilter::Clock(c) => pt.clock_name == Some(c.as_str()),
        PathFilter::Port(p) => port_matches(p),
        PathFilter::Net(n) => raw_net_matches(n),
        PathFilter::Cell(c) => pt
            .cell
            .is_some_and(|cid| netlist.cells[cid.0 as usize].hier_name == *c),
        PathFilter::Pin {
            cell: cname,
            pin: pname,
        } => {
            pt.cell
                .is_some_and(|cid| netlist.cells[cid.0 as usize].hier_name == *cname)
                && pt.port == Some(pname.as_str())
        }
        PathFilter::Any(name) => {
            pt.clock_name == Some(name.as_str())
                || port_matches(name)
                || raw_net_matches(name)
                || pt
                    .cell
                    .is_some_and(|cid| netlist.cells[cid.0 as usize].hier_name == *name)
                || name.rsplit_once('/').is_some_and(|(cname, pname)| {
                    pt.cell
                        .is_some_and(|cid| netlist.cells[cid.0 as usize].hier_name == cname)
                        && pt.port == Some(pname)
                })
        }
    }
}

fn filter_list_matches(
    filters: &[PathFilter],
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    pt: &PointRef<'_>,
) -> Option<u8> {
    if filters.is_empty() {
        return Some(0);
    }
    let mut best: Option<u8> = None;
    for f in filters {
        if filter_matches_point(f, netlist, idx, pt) {
            let spec = f.specificity();
            best = Some(best.map_or(spec, |b| b.max(spec)));
        }
    }
    best
}

fn resolve_io_delays(
    delays: &BTreeMap<String, DelayPair>,
    entries: &[IoDelayEntry],
    sdc: &SdcConstraints,
    idx: &NameIndex<'_>,
    clock_infos: &FxHashMap<String, ClockInfo>,
    is_input: bool,
) -> Result<Vec<ResolvedIoDelay>, StaError> {
    let kind_label = if is_input {
        "set_input_delay"
    } else {
        "set_output_delay"
    };

    // Use preserved parsed entries when present; fall back to the legacy
    // `input_delays_ps`/`output_delays_ps` map only when populated directly.
    let owned_fallback: Vec<IoDelayEntry>;
    let source_entries: &[IoDelayEntry] = if !entries.is_empty() {
        entries
    } else if !delays.is_empty() {
        if sdc.clocks.len() != 1 {
            return Err(StaError::UnmatchedConstraint(format!(
                "{kind_label} populated without clock binding requires exactly one primary clock"
            )));
        }
        let only_clk = sdc.clocks.keys().next().unwrap().clone();
        owned_fallback = delays
            .iter()
            .map(|(target, &pair)| IoDelayEntry {
                target: target.clone(),
                target_kind: TargetKind::Any,
                clock: only_clk.clone(),
                delay: pair,
                has_min: true,
                has_max: true,
            })
            .collect();
        &owned_fallback
    } else {
        &[]
    };

    let mut out = Vec::with_capacity(source_entries.len());
    for entry in source_entries {
        let target = entry.target.as_str();
        let Some(clock_info) = clock_infos.get(&entry.clock).cloned() else {
            return Err(StaError::UnmatchedConstraint(format!(
                "{kind_label} for `{target}` references unknown clock `{}`",
                entry.clock
            )));
        };

        let check_port_dir = |dir: PortDir| -> Result<(), StaError> {
            let ok = if is_input {
                matches!(dir, PortDir::Input | PortDir::Inout)
            } else {
                matches!(dir, PortDir::Output | PortDir::Inout)
            };
            if !ok {
                return Err(StaError::UnmatchedConstraint(format!(
                    "{kind_label} target `{target}` has incompatible port direction {dir:?}"
                )));
            }
            Ok(())
        };

        let net = match entry.target_kind {
            TargetKind::Port => {
                let Some(&(nid, dir)) = idx.top_port_to_net.get(target) else {
                    return Err(StaError::UnmatchedConstraint(format!(
                        "{kind_label} target `get_ports {target}` not found in top_ports"
                    )));
                };
                check_port_dir(dir)?;
                nid
            }
            TargetKind::Net => {
                let Some(&nid) = idx.raw_net_name_to_id.get(target) else {
                    return Err(StaError::UnmatchedConstraint(format!(
                        "{kind_label} target `get_nets {target}` not found in netlist"
                    )));
                };
                nid
            }
            TargetKind::Any => {
                if let Some(&(nid, dir)) = idx.top_port_to_net.get(target) {
                    check_port_dir(dir)?;
                    nid
                } else if let Some(&nid) = idx.raw_net_name_to_id.get(target) {
                    nid
                } else {
                    return Err(StaError::UnmatchedConstraint(format!(
                        "{kind_label} target `{target}` not found in netlist"
                    )));
                }
            }
            other => {
                return Err(StaError::UnmatchedConstraint(format!(
                    "{kind_label} does not support selector kind {other:?} for `{target}`"
                )));
            }
        };

        out.push(ResolvedIoDelay {
            net,
            clock_info,
            delay: entry.delay,
            has_min: entry.has_min,
            has_max: entry.has_max,
        });
    }
    // Merge aliased targets that resolve to the same `NetId` (e.g. `[get_ports led]`
    // and `[get_nets core_led]`), failing closed if they disagree on clock or duplicate a corner.
    let mut by_net: BTreeMap<NetId, ResolvedIoDelay> = BTreeMap::new();
    for item in out {
        if let Some(existing) = by_net.get_mut(&item.net) {
            if existing.clock_info.name != item.clock_info.name {
                return Err(StaError::UnmatchedConstraint(format!(
                    "aliased {kind_label} constraints on net {:?} specify conflicting clocks `{}` and `{}`",
                    item.net, existing.clock_info.name, item.clock_info.name
                )));
            }
            if (existing.has_min && item.has_min) || (existing.has_max && item.has_max) {
                return Err(StaError::UnmatchedConstraint(format!(
                    "aliased {kind_label} constraints on net {:?} specify the same min/max corner twice",
                    item.net
                )));
            }
            if item.has_min {
                existing.delay.min = item.delay.min;
                existing.has_min = true;
            }
            if item.has_max {
                existing.delay.max = item.delay.max;
                existing.has_max = true;
            }
        } else {
            by_net.insert(item.net, item);
        }
    }
    Ok(by_net.into_values().collect())
}

#[inline]
fn class_arrival_get(entries: &[(usize, ClassNetArrival)], cid: usize) -> Option<&ClassNetArrival> {
    entries
        .iter()
        .find_map(|(id, arr)| (*id == cid).then_some(arr))
}

#[inline]
fn class_arrival_entry_mut(
    entries: &mut Vec<(usize, ClassNetArrival)>,
    cid: usize,
) -> &mut ClassNetArrival {
    if let Some(pos) = entries.iter().position(|(id, _)| *id == cid) {
        return &mut entries[pos].1;
    }
    let pos = entries.partition_point(|(id, _)| *id < cid);
    entries.insert(pos, (cid, ClassNetArrival::default()));
    &mut entries[pos].1
}

impl StaEngine {
    fn analyze_core(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
        max_paths: usize,
        need_details: bool,
    ) -> Result<(TimingReport, TimingDetails), StaError> {
        let track_paths = max_paths > 0;
        let idx = NameIndex::build(netlist);
        let clk_res = resolve_clocks_internal(arch, netlist, sdc, &idx);
        if let Some(err) = clk_res.error {
            return Err(err);
        }
        let net_to_clock = clk_res.net_to_clock;
        let clock_infos = clk_res.clock_name_to_info;
        let unmatched_clocks = clk_res.unmatched_clocks;
        let derived_clocks = clk_res.derived_clocks;

        // Validate `set_clock_groups -asynchronous` clock names.
        for groups in &sdc.async_clock_groups {
            for g in groups {
                for clk_name in g {
                    if !clock_infos.contains_key(clk_name) {
                        return Err(StaError::UnmatchedConstraint(format!(
                            "set_clock_groups references unknown clock `{clk_name}`"
                        )));
                    }
                }
            }
        }

        // Validate `set_false_path` / `set_multicycle_path` filters & multipliers.
        for exc in &sdc.exceptions {
            if let ExceptionKind::MulticycleSetup(0) = exc.kind {
                return Err(StaError::UnmatchedConstraint(
                    "set_multicycle_path -setup requires multiplier >= 1".to_owned(),
                ));
            }
            for f in &exc.from {
                validate_path_filter(f, netlist, &idx, &clock_infos, &net_to_clock)?;
            }
            for f in &exc.to {
                validate_path_filter(f, netlist, &idx, &clock_infos, &net_to_clock)?;
            }
        }

        // Resolve `set_input_delay` and `set_output_delay`.
        let input_delays = resolve_io_delays(
            &sdc.input_delays_ps,
            &sdc.input_delay_entries,
            sdc,
            &idx,
            &clock_infos,
            true,
        )?;
        let output_delays = resolve_io_delays(
            &sdc.output_delays_ps,
            &sdc.output_delay_entries,
            sdc,
            &idx,
            &clock_infos,
            false,
        )?;

        // Compute topological net order (combinational DAG).
        let n_nets = netlist.nets.len();
        let mut indeg = vec![0u32; n_nets];
        let mut net_succs: Vec<Vec<NetId>> = vec![Vec::new(); n_nets];
        for net in &netlist.nets {
            for u in &net.users {
                let ucell = &netlist.cells[u.cell.0 as usize];
                let ukind = netlist.interner.resolve(ucell.kind);
                let uport = netlist.interner.resolve(u.port);
                let is_ep = arch.is_timing_endpoint(netlist, ucell);
                for p in &ucell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(on) = p.signal
                    {
                        if is_ep
                            && !arch.is_comb_arc_on_endpoint(
                                ukind,
                                uport,
                                netlist.interner.resolve(p.port),
                            )
                        {
                            continue;
                        }
                        net_succs[net.id.0 as usize].push(on);
                        indeg[on.0 as usize] += 1;
                    }
                }
            }
        }
        let mut q = VecDeque::new();
        for (i, &deg) in indeg.iter().enumerate() {
            if deg == 0 {
                q.push_back(NetId(i as u32));
            }
        }
        let mut topo_nets = Vec::with_capacity(n_nets);
        while let Some(nid) = q.pop_front() {
            topo_nets.push(nid);
            for &succ in &net_succs[nid.0 as usize] {
                indeg[succ.0 as usize] -= 1;
                if indeg[succ.0 as usize] == 0 {
                    q.push_back(succ);
                }
            }
        }
        if topo_nets.len() != n_nets {
            let loop_net = indeg
                .iter()
                .enumerate()
                .find_map(|(i, &deg)| (deg > 0).then_some(NetId(i as u32)))
                .unwrap();
            return Err(StaError::CombinationalLoop(loop_net));
        }

        let cell_pin_clock_info = |cell: &siloom_ir::Cell, pin_name: &str| -> Option<ClockInfo> {
            let kind = netlist.interner.resolve(cell.kind);
            let preferred_clk: Option<&str> = if pin_name.starts_with("ADB")
                || pin_name.starts_with("DOB")
                || pin_name.starts_with("DO[")
                || pin_name == "DO"
                || pin_name.starts_with("BLKSELB")
                || matches!(pin_name, "CEB" | "WREB" | "RESETB" | "OCE" | "OCEB")
            {
                Some("CLKB")
            } else if pin_name.starts_with("ADA")
                || pin_name.starts_with("DI")
                || pin_name.starts_with("DOA")
                || pin_name.starts_with("BLKSELA")
                || matches!(pin_name, "CEA" | "WREA" | "RESETA" | "OCEA")
            {
                Some("CLKA")
            } else if pin_name.starts_with("RADDR")
                || pin_name.starts_with("RDATA")
                || matches!(pin_name, "RCLKE" | "RE")
            {
                Some("RCLK")
            } else if pin_name.starts_with("WADDR")
                || pin_name.starts_with("WDATA")
                || pin_name.starts_with("MASK")
                || matches!(pin_name, "WCLKE" | "WE")
            {
                Some("WCLK")
            } else {
                None
            };
            let mut first_clk: Option<ClockInfo> = None;
            for p in &cell.ports {
                if p.dir == PortDir::Input {
                    let pname = netlist.interner.resolve(p.port);
                    if arch.is_clock_port(kind, pname)
                        && let Signal::Net(nid) = p.signal
                    {
                        if preferred_clk == Some(pname) {
                            return net_to_clock.get(&nid).cloned();
                        }
                        if first_clk.is_none() {
                            first_clk = net_to_clock.get(&nid).cloned();
                        }
                    }
                }
            }
            first_clk
        };

        // Intern launch classes.
        let mut class_keys: Vec<ClassKey> = Vec::new();
        let mut class_map: BTreeMap<ClassKey, usize> = BTreeMap::new();
        let mut intern_class = |key: ClassKey| -> usize {
            if let Some(&id) = class_map.get(&key) {
                return id;
            }
            let id = class_keys.len();
            class_keys.push(key.clone());
            class_map.insert(key, id);
            id
        };

        let compute_from_matches = |clk: Option<&str>,
                                    cell: Option<CellId>,
                                    port: Option<&str>,
                                    nid: NetId,
                                    io_nid: Option<NetId>|
         -> Vec<(u32, u8)> {
            let pt = PointRef {
                clock_name: clk,
                cell,
                port,
                net: nid,
                io_net: io_nid,
            };
            let mut m = Vec::new();
            for (ei, exc) in sdc.exceptions.iter().enumerate() {
                if let Some(spec) = filter_list_matches(&exc.from, netlist, &idx, &pt) {
                    m.push((ei as u32, spec));
                }
            }
            m
        };

        let mut net_arrivals: Vec<Vec<(usize, ClassNetArrival)>> = vec![Vec::new(); n_nets];
        let mut constrained_io_nets: FxHashSet<NetId> = FxHashSet::default();

        let seed_net = |net_arrivals: &mut [Vec<(usize, ClassNetArrival)>],
                        nid: NetId,
                        cid: usize,
                        max_val: Option<i64>,
                        min_val: Option<i64>,
                        pred_max: Option<PredArc>,
                        pred_min: Option<PredArc>| {
            let entry = class_arrival_entry_mut(&mut net_arrivals[nid.0 as usize], cid);
            if let Some(v) = max_val
                && entry.max.is_none_or(|cur| v > cur)
            {
                entry.max = Some(v);
                entry.pred_max = pred_max;
            }
            if let Some(v) = min_val
                && entry.min.is_none_or(|cur| v < cur)
            {
                entry.min = Some(v);
                entry.pred_min = pred_min;
            }
        };

        // 1. Seed constrained primary inputs (`set_input_delay`).
        for idelay in &input_delays {
            let pad_net = idelay.net;
            let io_users: Vec<(CellId, String)> = netlist.nets[pad_net.0 as usize]
                .users
                .iter()
                .filter_map(|u| {
                    let ucell = &netlist.cells[u.cell.0 as usize];
                    arch.is_io_endpoint(netlist, ucell)
                        .then(|| (u.cell, netlist.interner.resolve(u.port).to_owned()))
                })
                .collect();

            if !io_users.is_empty() {
                for (iob_id, in_port) in io_users {
                    let iob = &netlist.cells[iob_id.0 as usize];
                    let iob_kind = netlist.interner.resolve(iob.kind);
                    for p in &iob.ports {
                        if p.dir == PortDir::Output
                            && let Signal::Net(core_net) = p.signal
                        {
                            let out_port = netlist.interner.resolve(p.port);
                            let cd = arch.cell_delay(iob_kind, &in_port, out_port);
                            let from_matches = compute_from_matches(
                                Some(&idelay.clock_info.name),
                                Some(iob_id),
                                Some(out_port),
                                core_net,
                                Some(pad_net),
                            );
                            let cid = intern_class(ClassKey {
                                kind: LaunchKind::IoConstrained,
                                clock: Some(idelay.clock_info.name.clone()),
                                from_matches,
                            });
                            let max_v = idelay
                                .has_max
                                .then_some(i64::from(idelay.delay.max.0) + i64::from(cd.max.0));
                            let min_v = idelay
                                .has_min
                                .then_some(i64::from(idelay.delay.min.0) + i64::from(cd.min.0));
                            seed_net(
                                &mut net_arrivals,
                                core_net,
                                cid,
                                max_v,
                                min_v,
                                max_v.map(|d| PredArc::Startpoint {
                                    cell: Some(iob_id),
                                    out_port: Some(out_port.to_owned()),
                                    io_net: Some(pad_net),
                                    delay_ps: d,
                                }),
                                min_v.map(|d| PredArc::Startpoint {
                                    cell: Some(iob_id),
                                    out_port: Some(out_port.to_owned()),
                                    io_net: Some(pad_net),
                                    delay_ps: d,
                                }),
                            );
                            constrained_io_nets.insert(core_net);
                        }
                    }
                }
            } else if let Some(drv) = &netlist.nets[pad_net.0 as usize].driver
                && arch.is_io_endpoint(netlist, &netlist.cells[drv.cell.0 as usize])
            {
                let iob = &netlist.cells[drv.cell.0 as usize];
                let iob_kind = netlist.interner.resolve(iob.kind);
                let out_port = netlist.interner.resolve(drv.port);
                let cd = arch.cell_delay(iob_kind, "CLK", out_port);
                let from_matches = compute_from_matches(
                    Some(&idelay.clock_info.name),
                    Some(iob.id),
                    Some(out_port),
                    pad_net,
                    Some(pad_net),
                );
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoConstrained,
                    clock: Some(idelay.clock_info.name.clone()),
                    from_matches,
                });
                let max_v = idelay
                    .has_max
                    .then_some(i64::from(idelay.delay.max.0) + i64::from(cd.max.0));
                let min_v = idelay
                    .has_min
                    .then_some(i64::from(idelay.delay.min.0) + i64::from(cd.min.0));
                seed_net(
                    &mut net_arrivals,
                    pad_net,
                    cid,
                    max_v,
                    min_v,
                    max_v.map(|d| PredArc::Startpoint {
                        cell: Some(iob.id),
                        out_port: Some(out_port.to_owned()),
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                    min_v.map(|d| PredArc::Startpoint {
                        cell: Some(iob.id),
                        out_port: Some(out_port.to_owned()),
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                );
                constrained_io_nets.insert(pad_net);
            } else {
                // Bare top-level input port net (no IOB cell).
                let from_matches = compute_from_matches(
                    Some(&idelay.clock_info.name),
                    None,
                    None,
                    pad_net,
                    Some(pad_net),
                );
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoConstrained,
                    clock: Some(idelay.clock_info.name.clone()),
                    from_matches,
                });
                let max_v = idelay.has_max.then_some(i64::from(idelay.delay.max.0));
                let min_v = idelay.has_min.then_some(i64::from(idelay.delay.min.0));
                seed_net(
                    &mut net_arrivals,
                    pad_net,
                    cid,
                    max_v,
                    min_v,
                    max_v.map(|d| PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                    min_v.map(|d| PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                );
                constrained_io_nets.insert(pad_net);
            }
        }

        // 2. Seed registers, unconstrained I/O endpoints, and 0-input sources,
        // and propagate forward along `topo_nets`.
        let mut updates: Vec<(usize, ClassNetArrival)> = Vec::new();
        for &nid in &topo_nets {
            let net = &netlist.nets[nid.0 as usize];
            if let Some(drv) = &net.driver {
                let dcell = &netlist.cells[drv.cell.0 as usize];
                let dkind = netlist.interner.resolve(dcell.kind);
                let out_port = netlist.interner.resolve(drv.port);
                let is_endpoint = arch.is_timing_endpoint(netlist, dcell);
                if is_endpoint && !arch.is_comb_output_on_endpoint(dkind, out_port) {
                    if !arch.is_io_endpoint(netlist, dcell) {
                        let clk_info = cell_pin_clock_info(dcell, out_port);
                        let cd = arch.cell_delay(dkind, "CLK", out_port);
                        let from_matches = compute_from_matches(
                            clk_info.as_ref().map(|c| c.name.as_str()),
                            Some(dcell.id),
                            Some(out_port),
                            nid,
                            None,
                        );
                        let cid = intern_class(ClassKey {
                            kind: LaunchKind::Reg,
                            clock: clk_info.as_ref().map(|c| c.name.clone()),
                            from_matches,
                        });
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            Some(i64::from(cd.max.0)),
                            Some(i64::from(cd.min.0)),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.max.0),
                            }),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.min.0),
                            }),
                        );
                    } else if !constrained_io_nets.contains(&nid) {
                        let cd = arch.cell_delay(dkind, "CLK", out_port);
                        let from_matches =
                            compute_from_matches(None, Some(dcell.id), Some(out_port), nid, None);
                        let cid = intern_class(ClassKey {
                            kind: LaunchKind::IoUnconstrained,
                            clock: None,
                            from_matches,
                        });
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            Some(i64::from(cd.max.0)),
                            Some(i64::from(cd.min.0)),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.max.0),
                            }),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.min.0),
                            }),
                        );
                    }
                }

                // Combinational cell (or combinational-through-endpoint inputs such as
                // `RAM16SDP4`'s async read address `RAD*`): propagate all active classes from inputs.
                let mut has_net_input = false;
                updates.clear();
                for p in &dcell.ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_nid) = p.signal
                    {
                        let in_port = netlist.interner.resolve(p.port);
                        if is_endpoint && !arch.is_comb_arc_on_endpoint(dkind, in_port, out_port) {
                            continue;
                        }
                        has_net_input = true;
                        let route_d = self
                            .sink_route_delay_sym
                            .get(&(dcell.id, p.port))
                            .copied()
                            .unwrap_or_default();
                        let cd = arch.cell_delay(dkind, in_port, out_port);
                        for &(cid, ref in_arr) in &net_arrivals[in_nid.0 as usize] {
                            let entry = class_arrival_entry_mut(&mut updates, cid);
                            if let Some(in_max) = in_arr.max {
                                let cand = in_max
                                    .saturating_add(i64::from(route_d.max.0))
                                    .saturating_add(i64::from(cd.max.0));
                                if entry.max.is_none_or(|cur| cand > cur) {
                                    entry.max = Some(cand);
                                    if track_paths {
                                        entry.pred_max = Some(PredArc::CombStep {
                                            cell: dcell.id,
                                            in_port: in_port.to_owned(),
                                            out_port: out_port.to_owned(),
                                            in_net: in_nid,
                                            cell_delay_ps: i64::from(cd.max.0),
                                            wire_delay_ps: i64::from(route_d.max.0),
                                        });
                                    }
                                }
                            }
                            if let Some(in_min) = in_arr.min {
                                let cand = in_min
                                    .saturating_add(i64::from(route_d.min.0))
                                    .saturating_add(i64::from(cd.min.0));
                                if entry.min.is_none_or(|cur| cand < cur) {
                                    entry.min = Some(cand);
                                    if track_paths {
                                        entry.pred_min = Some(PredArc::CombStep {
                                            cell: dcell.id,
                                            in_port: in_port.to_owned(),
                                            out_port: out_port.to_owned(),
                                            in_net: in_nid,
                                            cell_delay_ps: i64::from(cd.min.0),
                                            wire_delay_ps: i64::from(route_d.min.0),
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
                if !is_endpoint && !has_net_input && !constrained_io_nets.contains(&nid) {
                    let from_matches =
                        compute_from_matches(None, Some(dcell.id), Some(out_port), nid, None);
                    let cid = intern_class(ClassKey {
                        kind: LaunchKind::IoUnconstrained,
                        clock: None,
                        from_matches,
                    });
                    seed_net(
                        &mut net_arrivals,
                        nid,
                        cid,
                        Some(0),
                        Some(0),
                        track_paths.then(|| PredArc::Startpoint {
                            cell: Some(dcell.id),
                            out_port: Some(out_port.to_owned()),
                            io_net: None,
                            delay_ps: 0,
                        }),
                        track_paths.then(|| PredArc::Startpoint {
                            cell: Some(dcell.id),
                            out_port: Some(out_port.to_owned()),
                            io_net: None,
                            delay_ps: 0,
                        }),
                    );
                } else {
                    for (cid, arr) in updates.drain(..) {
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            arr.max,
                            arr.min,
                            arr.pred_max,
                            arr.pred_min,
                        );
                    }
                }
            } else if !constrained_io_nets.contains(&nid) && !net.users.is_empty() {
                // Undriven net feeding fabric (e.g., unconstrained primary input).
                let from_matches = compute_from_matches(None, None, None, nid, None);
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoUnconstrained,
                    clock: None,
                    from_matches,
                });
                seed_net(
                    &mut net_arrivals,
                    nid,
                    cid,
                    Some(0),
                    Some(0),
                    track_paths.then_some(PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: None,
                        delay_ps: 0,
                    }),
                    track_paths.then_some(PredArc::Startpoint {
                        cell: None,
                        out_port: None,
                        io_net: None,
                        delay_ps: 0,
                    }),
                );
            }
        }

        // 3. Collect capture endpoints (registers + constrained/unconstrained outputs).
        let input_delay_nets: FxHashSet<NetId> = input_delays.iter().map(|id| id.net).collect();
        let output_delay_by_net: FxHashMap<NetId, &ResolvedIoDelay> =
            output_delays.iter().map(|od| (od.net, od)).collect();
        let mut matched_output_delay_nets: FxHashSet<NetId> = FxHashSet::default();
        let mut captures: Vec<CaptureEndpoint> = Vec::new();

        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !arch.is_timing_endpoint(netlist, cell) {
                continue;
            }
            let is_io = arch.is_io_endpoint(netlist, cell);

            // Check if an I/O output cell's output/pad net has a `set_output_delay`.
            let pad_output_delay = if is_io {
                cell.ports.iter().find_map(|p| {
                    if p.dir != PortDir::Input
                        && let Signal::Net(out_nid) = p.signal
                    {
                        output_delay_by_net
                            .get(&out_nid)
                            .copied()
                            .map(|od| (od, netlist.interner.resolve(p.port).to_owned()))
                    } else {
                        None
                    }
                })
            } else {
                None
            };

            for p in &cell.ports {
                if p.dir == PortDir::Input {
                    let pname = netlist.interner.resolve(p.port);
                    if arch.is_clock_port(kind, pname)
                        || arch.is_comb_input_on_endpoint(kind, pname)
                    {
                        continue;
                    }
                    if let Signal::Net(nid) = p.signal {
                        // An input pad net feeding an input IOB is a launch point, not a capture endpoint.
                        if is_io && input_delay_nets.contains(&nid) {
                            continue;
                        }
                        let key = (cell.id, pname.to_owned());
                        let io_od = if is_io {
                            pad_output_delay.clone().or_else(|| {
                                output_delay_by_net
                                    .get(&nid)
                                    .copied()
                                    .map(|od| (od, "PACKAGE_PIN".to_owned()))
                            })
                        } else {
                            None
                        };
                        if let Some((od, out_port_name)) = io_od {
                            matched_output_delay_nets.insert(od.net);
                            let io_cell_delay = arch.cell_delay(kind, pname, &out_port_name);
                            captures.push(CaptureEndpoint {
                                sink_key: key,
                                sym_key: Some((cell.id, p.port)),
                                cell: Some(cell.id),
                                in_port: Some(pname.to_owned()),
                                io_out_port: Some(out_port_name),
                                net: nid,
                                io_net: Some(od.net),
                                capture_clock: Some(od.clock_info.clone()),
                                is_io: true,
                                output_delay: Some((
                                    i64::from(od.delay.max.0),
                                    i64::from(od.delay.min.0),
                                    od.has_max,
                                    od.has_min,
                                )),
                                io_cell_delay,
                                setup_time_ps: 0,
                            });
                        } else {
                            let setup = i64::from(arch.setup_time(kind, pname).0);
                            captures.push(CaptureEndpoint {
                                sink_key: key,
                                sym_key: Some((cell.id, p.port)),
                                cell: Some(cell.id),
                                in_port: Some(pname.to_owned()),
                                io_out_port: None,
                                net: nid,
                                io_net: None,
                                capture_clock: cell_pin_clock_info(cell, pname),
                                is_io,
                                output_delay: None,
                                io_cell_delay: DelayPair::default(),
                                setup_time_ps: setup,
                            });
                        }
                    }
                }
            }
        }

        // Bare top-level output ports with `set_output_delay` and no `IOB` cell.
        for od in &output_delays {
            if !matched_output_delay_nets.contains(&od.net) {
                let port_name = netlist.nets[od.net.0 as usize].hier_name.clone();
                captures.push(CaptureEndpoint {
                    sink_key: (CellId(u32::MAX), port_name),
                    sym_key: None,
                    cell: None,
                    in_port: None,
                    io_out_port: None,
                    net: od.net,
                    io_net: Some(od.net),
                    capture_clock: Some(od.clock_info.clone()),
                    is_io: true,
                    output_delay: Some((
                        i64::from(od.delay.max.0),
                        i64::from(od.delay.min.0),
                        od.has_max,
                        od.has_min,
                    )),
                    io_cell_delay: DelayPair::default(),
                    setup_time_ps: 0,
                });
            }
        }

        // Helper: evaluate SDC exceptions for `(class_id, capture)`.
        // Returns `None` if cut (async clock group or false path),
        // else `Some((n_setup, m_hold))`.
        let eval_exceptions = |cid: usize, cap: &CaptureEndpoint| -> Option<(u32, u32)> {
            let ck = &class_keys[cid];
            if let (Some(l_clk_name), Some(c_info)) = (&ck.clock, &cap.capture_clock)
                && let Some(l_info) = clock_infos.get(l_clk_name)
                && are_clocks_async(sdc, l_info, c_info)
            {
                return None;
            }
            let cap_clk_name = cap.capture_clock.as_ref().map(|c| c.name.as_str());
            let mut n_setup: u32 = 1;
            let mut setup_spec: u8 = 0;
            let mut has_setup_mc = false;
            let mut m_hold: u32 = 0;
            let mut hold_spec: u8 = 0;
            let mut has_hold_mc = false;

            for &(ei, from_spec) in &ck.from_matches {
                let exc = &sdc.exceptions[ei as usize];
                let pt = PointRef {
                    clock_name: cap_clk_name,
                    cell: cap.cell,
                    port: cap.in_port.as_deref(),
                    net: cap.net,
                    io_net: cap.io_net,
                };
                let Some(to_spec) = filter_list_matches(&exc.to, netlist, &idx, &pt) else {
                    continue;
                };
                let combined_spec = from_spec.saturating_add(to_spec);
                match exc.kind {
                    ExceptionKind::FalsePath => return None,
                    ExceptionKind::MulticycleSetup(n) => {
                        if !has_setup_mc || combined_spec >= setup_spec {
                            n_setup = n;
                            setup_spec = combined_spec;
                            has_setup_mc = true;
                        }
                    }
                    ExceptionKind::MulticycleHold(m) => {
                        if !has_hold_mc || combined_spec >= hold_spec {
                            m_hold = m;
                            hold_spec = combined_spec;
                            has_hold_mc = true;
                        }
                    }
                }
            }
            Some((n_setup, m_hold))
        };

        // 4. First pass over captures: determine whether physical reg paths or
        // constrained clocked setup paths exist.
        let mut has_reg_paths = false;
        let mut has_constrained_setup_paths = false;
        for cap in &captures {
            let check_max = cap.output_delay.is_none_or(|(_, _, hmax, _)| hmax);
            for &(cid, ref arr) in &net_arrivals[cap.net.0 as usize] {
                if eval_exceptions(cid, cap).is_none() {
                    continue;
                }
                let ck = &class_keys[cid];
                if !cap.is_io && ck.kind == LaunchKind::Reg {
                    has_reg_paths = true;
                }
                if check_max
                    && arr.max.is_some()
                    && ck.kind != LaunchKind::IoUnconstrained
                    && ck
                        .clock
                        .as_ref()
                        .is_some_and(|ln| clock_infos.contains_key(ln))
                    && cap.capture_clock.is_some()
                {
                    has_constrained_setup_paths = true;
                }
            }
        }

        let mut worst_path_max = 0i64;
        let mut worst_reg_max = 0i64;
        let mut worst_constrained_setup_slack: Option<i64> = None;
        let mut worst_fixable_setup_slack: Option<i64> = None;
        let mut worst_all_setup_slack: Option<i64> = None;
        let mut worst_hold_slack: Option<i64> = None;
        let mut unconstrained = 0usize;

        let mut ep_hold_slack_i64: BTreeMap<SinkPinKey, i64> = BTreeMap::new();
        let mut setup_candidates: Vec<PathCandidate> = Vec::new();
        let mut hold_candidates: Vec<PathCandidate> = Vec::new();
        struct DomainAcc {
            target_period_ps: i64,
            worst_period_ps: i64,
            wns_ps: Option<i64>,
            tns_ps: i64,
            endpoints: usize,
        }
        let mut domain_acc: BTreeMap<String, DomainAcc> = BTreeMap::new();

        struct EndpointReqSeed {
            class_id: usize,
            sym_key: Option<SymPinKey>,
            bare_net: Option<NetId>,
            has_clock: bool,
            /// Required time at the sink pin (for IOB outputs, already minus `io_cell_delay.max`).
            req_at_sink: i64,
            setup_offset_at_sink: i64,
            is_constrained: bool,
            is_same_clock: bool,
        }
        let mut endpoint_seeds: Vec<EndpointReqSeed> = Vec::with_capacity(captures.len());

        for cap in &captures {
            let route_d = if let Some(skey) = cap.sym_key {
                self.sink_route_delay_sym
                    .get(&skey)
                    .copied()
                    .unwrap_or_default()
            } else {
                DelayPair::default()
            };

            let mut any_arriving = false;
            let mut any_non_cut = false;
            let mut best_ep_hold_slack: Option<i64> = None;
            let mut ep_same_clk_worst: Option<(&str, i64, i64, i64)> = None;

            for &(cid, ref arr) in &net_arrivals[cap.net.0 as usize] {
                any_arriving = true;
                let Some((n_setup, m_hold)) = eval_exceptions(cid, cap) else {
                    continue;
                };
                any_non_cut = true;

                let ck = &class_keys[cid];
                let is_physical_reg_to_reg = !cap.is_io && ck.kind == LaunchKind::Reg;
                let launch_clk_info = ck.clock.as_ref().and_then(|ln| clock_infos.get(ln));
                let is_constrained_launch =
                    ck.kind != LaunchKind::IoUnconstrained && launch_clk_info.is_some();
                let (setup_off, hold_off, check_max, check_min) = match cap.output_delay {
                    Some((omax, omin, hmax, hmin)) => (omax, omin, hmax, hmin),
                    None => (
                        cap.setup_time_ps,
                        i64::from(DEFAULT_HOLD_TIME_PS),
                        true,
                        true,
                    ),
                };
                let io_cd_max = i64::from(cap.io_cell_delay.max.0);
                let io_cd_min = i64::from(cap.io_cell_delay.min.0);

                if let Some(drv_max) = arr.max
                    && check_max
                {
                    let pin_max = drv_max.saturating_add(i64::from(route_d.max.0));
                    let arr_max = pin_max.saturating_add(io_cd_max);
                    let eff_max = arr_max.saturating_add(setup_off);
                    worst_path_max = worst_path_max.max(eff_max);
                    let mut eff_reg_for_domain = 0i64;
                    if is_physical_reg_to_reg {
                        let raw_reg = pin_max.saturating_add(cap.setup_time_ps);
                        let eff_reg = if n_setup > 1 && raw_reg > 0 {
                            div_ceil_i128(i128::from(raw_reg), i128::from(n_setup))
                                .min(i128::from(i64::MAX)) as i64
                        } else {
                            raw_reg
                        };
                        eff_reg_for_domain = eff_reg;
                        worst_reg_max = worst_reg_max.max(eff_reg);
                    }
                    if let Some(c_info) = &cap.capture_clock {
                        if let Some(l_info) = launch_clk_info
                            && is_constrained_launch
                        {
                            let setup_edge = setup_edge_ps(l_info, c_info, n_setup)?;
                            let req_setup = setup_edge.saturating_sub(setup_off);
                            let slack = req_setup.saturating_sub(arr_max);

                            worst_all_setup_slack =
                                Some(worst_all_setup_slack.map_or(slack, |cur| cur.min(slack)));
                            worst_constrained_setup_slack = Some(
                                worst_constrained_setup_slack.map_or(slack, |cur| cur.min(slack)),
                            );
                            let min_clk_period = i64::from(l_info.period_ps.min(c_info.period_ps));
                            let is_fixable_clock_pair =
                                l_info.name == c_info.name || setup_edge >= min_clk_period / 10;
                            if is_fixable_clock_pair {
                                worst_fixable_setup_slack = Some(
                                    worst_fixable_setup_slack.map_or(slack, |cur| cur.min(slack)),
                                );
                            }
                            if l_info.name == c_info.name {
                                match &mut ep_same_clk_worst {
                                    Some((_, _, cur_slack, cur_reg)) => {
                                        *cur_slack = (*cur_slack).min(slack);
                                        *cur_reg = (*cur_reg).max(eff_reg_for_domain);
                                    }
                                    None => {
                                        ep_same_clk_worst = Some((
                                            c_info.name.as_str(),
                                            i64::from(c_info.period_ps),
                                            slack,
                                            eff_reg_for_domain,
                                        ));
                                    }
                                }
                            }
                            if max_paths > 0 {
                                setup_candidates.push(PathCandidate {
                                    check: CheckKind::Setup,
                                    slack_ps: slack,
                                    arrival_ps: arr_max,
                                    required_ps: req_setup,
                                    sink_key: cap.sink_key.clone(),
                                    endpoint_cell: cap.cell,
                                    endpoint_port: cap.in_port.clone(),
                                    endpoint_out_port: cap.io_out_port.clone(),
                                    endpoint_net: cap.net,
                                    endpoint_io_net: cap.io_net,
                                    endpoint_cell_delay_ps: io_cd_max,
                                    wire_delay_ps: i64::from(route_d.max.0),
                                    class_id: cid,
                                    capture_clock: Some(c_info.name.clone()),
                                });
                            }
                            endpoint_seeds.push(EndpointReqSeed {
                                class_id: cid,
                                sym_key: cap.sym_key,
                                bare_net: cap.cell.is_none().then_some(cap.net),
                                has_clock: true,
                                req_at_sink: req_setup.saturating_sub(io_cd_max),
                                setup_offset_at_sink: setup_off.saturating_add(io_cd_max),
                                is_constrained: true,
                                is_same_clock: l_info.name == c_info.name,
                            });
                        } else {
                            // Unclocked launch (unconstrained I/O or unclocked register)
                            // arriving at a clocked capture: only used if no constrained setup paths exist.
                            let setup_edge = setup_edge_ps(c_info, c_info, n_setup)?;
                            let req_setup = setup_edge.saturating_sub(setup_off);
                            let slack = req_setup.saturating_sub(arr_max);
                            worst_all_setup_slack =
                                Some(worst_all_setup_slack.map_or(slack, |cur| cur.min(slack)));
                            if !has_constrained_setup_paths && max_paths > 0 {
                                setup_candidates.push(PathCandidate {
                                    check: CheckKind::Setup,
                                    slack_ps: slack,
                                    arrival_ps: arr_max,
                                    required_ps: req_setup,
                                    sink_key: cap.sink_key.clone(),
                                    endpoint_cell: cap.cell,
                                    endpoint_port: cap.in_port.clone(),
                                    endpoint_out_port: cap.io_out_port.clone(),
                                    endpoint_net: cap.net,
                                    endpoint_io_net: cap.io_net,
                                    endpoint_cell_delay_ps: io_cd_max,
                                    wire_delay_ps: i64::from(route_d.max.0),
                                    class_id: cid,
                                    capture_clock: Some(c_info.name.clone()),
                                });
                            }
                            endpoint_seeds.push(EndpointReqSeed {
                                class_id: cid,
                                sym_key: cap.sym_key,
                                bare_net: cap.cell.is_none().then_some(cap.net),
                                has_clock: true,
                                req_at_sink: req_setup.saturating_sub(io_cd_max),
                                setup_offset_at_sink: setup_off.saturating_add(io_cd_max),
                                is_constrained: false,
                                is_same_clock: false,
                            });
                        }
                    } else {
                        endpoint_seeds.push(EndpointReqSeed {
                            class_id: cid,
                            sym_key: cap.sym_key,
                            bare_net: cap.cell.is_none().then_some(cap.net),
                            has_clock: false,
                            req_at_sink: 0,
                            setup_offset_at_sink: setup_off.saturating_add(io_cd_max),
                            is_constrained: false,
                            is_same_clock: false,
                        });
                    }
                }

                // Hold check: only on constrained clocked launch -> clocked capture.
                if let (Some(drv_min), Some(l_info), Some(c_info)) =
                    (arr.min, launch_clk_info, &cap.capture_clock)
                    && check_min
                    && is_constrained_launch
                {
                    let pin_min = drv_min.saturating_add(i64::from(route_d.min.0));
                    let arr_min = pin_min.saturating_add(io_cd_min);
                    let hold_edge = hold_edge_ps(l_info, c_info, n_setup, m_hold)?;
                    let req_hold = if cap.output_delay.is_some() {
                        hold_edge.saturating_sub(hold_off)
                    } else {
                        hold_edge.saturating_add(hold_off)
                    };
                    let hold_slack = arr_min.saturating_sub(req_hold);
                    best_ep_hold_slack =
                        Some(best_ep_hold_slack.map_or(hold_slack, |b| b.min(hold_slack)));
                    if max_paths > 0 {
                        hold_candidates.push(PathCandidate {
                            check: CheckKind::Hold,
                            slack_ps: hold_slack,
                            arrival_ps: arr_min,
                            required_ps: req_hold,
                            sink_key: cap.sink_key.clone(),
                            endpoint_cell: cap.cell,
                            endpoint_port: cap.in_port.clone(),
                            endpoint_out_port: cap.io_out_port.clone(),
                            endpoint_net: cap.net,
                            endpoint_io_net: cap.io_net,
                            endpoint_cell_delay_ps: io_cd_min,
                            wire_delay_ps: i64::from(route_d.min.0),
                            class_id: cid,
                            capture_clock: Some(c_info.name.clone()),
                        });
                    }
                }
            }

            if cap.capture_clock.is_none() && (!any_arriving || any_non_cut) {
                unconstrained += 1;
            }
            if let Some((clk_name, period_ps, ep_slack, ep_reg)) = ep_same_clk_worst {
                let entry = domain_acc
                    .entry(clk_name.to_owned())
                    .or_insert_with(|| DomainAcc {
                        target_period_ps: period_ps,
                        worst_period_ps: 0,
                        wns_ps: None,
                        tns_ps: 0,
                        endpoints: 0,
                    });
                entry.worst_period_ps = entry.worst_period_ps.max(ep_reg);
                entry.wns_ps = Some(entry.wns_ps.map_or(ep_slack, |cur| cur.min(ep_slack)));
                if ep_slack < 0 {
                    entry.tns_ps = entry.tns_ps.saturating_add(ep_slack);
                }
                entry.endpoints += 1;
            }
            if let Some(hs) = best_ep_hold_slack {
                worst_hold_slack = Some(worst_hold_slack.map_or(hs, |cur| cur.min(hs)));
                if need_details {
                    ep_hold_slack_i64
                        .entry(cap.sink_key.clone())
                        .and_modify(|cur| *cur = (*cur).min(hs))
                        .or_insert(hs);
                }
            }
        }

        let worst_slack = worst_constrained_setup_slack.or(worst_all_setup_slack);
        let wns_ps = worst_slack.map_or(0, clamp_i64_to_i32);
        let fixable_wns_ps = worst_fixable_setup_slack
            .or(worst_slack)
            .map_or(0, clamp_i64_to_i32);
        let clock_domains: BTreeMap<String, ClockDomainTiming> = domain_acc
            .into_iter()
            .map(|(name, acc)| {
                let fmax_mhz = if acc.worst_period_ps > 0 {
                    (1_000_000i64 / acc.worst_period_ps).clamp(0, i64::from(u32::MAX)) as u32
                } else {
                    0
                };
                (
                    name,
                    ClockDomainTiming {
                        target_period_ps: clamp_i64_to_i32(acc.target_period_ps),
                        worst_period_ps: clamp_i64_to_i32(acc.worst_period_ps),
                        fmax_mhz,
                        wns_ps: acc.wns_ps.map_or(0, clamp_i64_to_i32),
                        tns_ps: acc.tns_ps,
                        endpoints: acc.endpoints,
                    },
                )
            })
            .collect();
        let same_clock_wns_ps = clock_domains
            .values()
            .map(|d| d.wns_ps)
            .min()
            .unwrap_or(wns_ps);
        let same_clock_tns_ps: i64 = clock_domains
            .values()
            .fold(0i64, |acc, d| acc.saturating_add(d.tns_ps));

        let hold_wns_ps = clamp_i64_to_i32(worst_hold_slack.unwrap_or(0));
        let hold_tns_ps: i64 = if need_details {
            ep_hold_slack_i64
                .values()
                .filter(|&&s| s < 0)
                .fold(0i64, |acc, &s| acc.saturating_add(s))
        } else {
            0
        };
        let sink_hold_slack_ps: BTreeMap<SinkPinKey, i32> = if need_details {
            ep_hold_slack_i64
                .into_iter()
                .map(|(k, s)| (k, clamp_i64_to_i32(s)))
                .collect()
        } else {
            BTreeMap::new()
        };
        let whs_ps = hold_wns_ps;

        let reg_to_reg_fmax_mhz = if worst_reg_max > 0 {
            (1_000_000i64 / worst_reg_max).clamp(0, i64::from(u32::MAX)) as u32
        } else {
            0
        };
        let fmax_mhz = if reg_to_reg_fmax_mhz > 0 {
            reg_to_reg_fmax_mhz
        } else if worst_path_max > 0 {
            (1_000_000i64 / worst_path_max).clamp(0, i64::from(u32::MAX)) as u32
        } else {
            0
        };

        // 5. Exact reverse-topological backward setup required-time propagation
        // per launch class so cut/unclocked paths never pollute valid paths' criticality.
        let ref_period = if has_reg_paths {
            worst_reg_max.max(1)
        } else {
            worst_path_max.max(1)
        };
        let mut class_sink_req: FxHashMap<(usize, SymPinKey), i64> = FxHashMap::default();
        let mut bare_net_req: FxHashMap<(usize, NetId), i64> = FxHashMap::default();
        let mut constrained_endpoint_keys: FxHashSet<(usize, SymPinKey)> = FxHashSet::default();
        let mut constrained_bare_keys: FxHashSet<(usize, NetId)> = FxHashSet::default();

        let has_fallback_clocked_setup =
            !has_constrained_setup_paths && worst_all_setup_slack.is_some();
        let has_mixed_clock_domains = has_constrained_setup_paths
            && endpoint_seeds
                .iter()
                .any(|s| s.is_constrained && s.is_same_clock)
            && endpoint_seeds
                .iter()
                .any(|s| s.is_constrained && !s.is_same_clock);
        let mut same_clock_sink_req: FxHashMap<(usize, SymPinKey), i64> = FxHashMap::default();
        let mut same_clock_ep_keys: FxHashSet<(usize, SymPinKey)> = FxHashSet::default();

        for seed in &endpoint_seeds {
            if has_constrained_setup_paths {
                if !seed.is_constrained {
                    continue;
                }
            } else if has_fallback_clocked_setup {
                if !seed.has_clock {
                    continue;
                }
            } else if has_reg_paths && class_keys[seed.class_id].kind != LaunchKind::Reg {
                continue;
            }
            let req = if seed.has_clock {
                seed.req_at_sink
            } else {
                ref_period.saturating_sub(seed.setup_offset_at_sink)
            };
            if let Some(skey) = seed.sym_key {
                let k = (seed.class_id, skey);
                class_sink_req
                    .entry(k)
                    .and_modify(|r| *r = (*r).min(req))
                    .or_insert(req);
                if seed.has_clock && seed.is_constrained {
                    constrained_endpoint_keys.insert(k);
                    if has_mixed_clock_domains && seed.is_same_clock {
                        same_clock_sink_req
                            .entry(k)
                            .and_modify(|r| *r = (*r).min(req))
                            .or_insert(req);
                        same_clock_ep_keys.insert(k);
                    }
                }
            } else if let Some(bn) = seed.bare_net {
                let k = (seed.class_id, bn);
                bare_net_req
                    .entry(k)
                    .and_modify(|r| *r = (*r).min(req))
                    .or_insert(req);
                if seed.has_clock && seed.is_constrained {
                    constrained_bare_keys.insert(k);
                }
            }
        }

        // Propagate backward per class.
        for &nid in topo_nets.iter().rev() {
            let net = &netlist.nets[nid.0 as usize];
            let arrivals = &net_arrivals[nid.0 as usize];
            if arrivals.is_empty() {
                continue;
            }
            for &(cid, _) in arrivals {
                let mut best_req: Option<i64> = None;
                let mut best_same_req: Option<i64> = None;
                for u in &net.users {
                    let skey = (u.cell, u.port);
                    let wire_d = if class_sink_req.contains_key(&(cid, skey))
                        || (has_mixed_clock_domains
                            && same_clock_sink_req.contains_key(&(cid, skey)))
                    {
                        self.sink_route_delay_sym
                            .get(&skey)
                            .map_or(0i64, |d| i64::from(d.max.0))
                    } else {
                        continue;
                    };
                    if let Some(&sreq) = class_sink_req.get(&(cid, skey)) {
                        let cand = sreq.saturating_sub(wire_d);
                        best_req = Some(best_req.map_or(cand, |cur| cur.min(cand)));
                    }
                    if has_mixed_clock_domains
                        && let Some(&sreq) = same_clock_sink_req.get(&(cid, skey))
                    {
                        let cand = sreq.saturating_sub(wire_d);
                        best_same_req = Some(best_same_req.map_or(cand, |cur| cur.min(cand)));
                    }
                }
                if !bare_net_req.is_empty()
                    && let Some(&sreq) = bare_net_req.get(&(cid, nid))
                {
                    best_req = Some(best_req.map_or(sreq, |cur| cur.min(sreq)));
                }

                if (best_req.is_some() || best_same_req.is_some())
                    && let Some(drv) = &net.driver
                {
                    let dcell = &netlist.cells[drv.cell.0 as usize];
                    let d_is_endpoint = arch.is_timing_endpoint(netlist, dcell);
                    let dkind = netlist.interner.resolve(dcell.kind);
                    let out_port = netlist.interner.resolve(drv.port);
                    for p in &dcell.ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_nid) = p.signal
                            && (!d_is_endpoint
                                || arch.is_comb_arc_on_endpoint(
                                    dkind,
                                    netlist.interner.resolve(p.port),
                                    out_port,
                                ))
                            && class_arrival_get(&net_arrivals[in_nid.0 as usize], cid)
                                .is_some_and(|a| a.max.is_some())
                        {
                            let in_port = netlist.interner.resolve(p.port);
                            let cd = i64::from(arch.cell_delay(dkind, in_port, out_port).max.0);
                            let ikey = (cid, (dcell.id, p.port));
                            if let Some(br) = best_req {
                                let ireq = br.saturating_sub(cd);
                                class_sink_req
                                    .entry(ikey)
                                    .and_modify(|r| *r = (*r).min(ireq))
                                    .or_insert(ireq);
                            }
                            if let Some(bsr) = best_same_req {
                                let ireq = bsr.saturating_sub(cd);
                                same_clock_sink_req
                                    .entry(ikey)
                                    .and_modify(|r| *r = (*r).min(ireq))
                                    .or_insert(ireq);
                            }
                        }
                    }
                }
            }
        }

        let mut sink_to_net: FxHashMap<SymPinKey, NetId> =
            FxHashMap::with_capacity_and_hasher(class_sink_req.len(), Default::default());
        for net in &netlist.nets {
            for u in &net.users {
                sink_to_net.insert((u.cell, u.port), net.id);
            }
        }

        let mut sink_slack_sym: FxHashMap<SymPinKey, i64> =
            FxHashMap::with_capacity_and_hasher(class_sink_req.len(), Default::default());
        let mut same_clock_slack_sym: FxHashMap<SymPinKey, i64> = FxHashMap::default();
        let mut bare_out_slack: FxHashMap<NetId, i64> = FxHashMap::default();
        let mut min_all_slack: Option<i64> = None;
        let mut min_constrained_slack: Option<i64> = None;
        let mut min_same_clock_slack: Option<i64> = None;

        for (&(cid, bare_nid), &req) in &bare_net_req {
            let Some(drv_max) =
                class_arrival_get(&net_arrivals[bare_nid.0 as usize], cid).and_then(|a| a.max)
            else {
                continue;
            };
            let slack = req.saturating_sub(drv_max);
            min_all_slack = Some(min_all_slack.map_or(slack, |cur| cur.min(slack)));
            if constrained_bare_keys.contains(&(cid, bare_nid)) {
                min_constrained_slack =
                    Some(min_constrained_slack.map_or(slack, |cur| cur.min(slack)));
            }
            bare_out_slack
                .entry(bare_nid)
                .and_modify(|cur| *cur = (*cur).min(slack))
                .or_insert(slack);
        }

        for (&(cid, skey), &req) in &class_sink_req {
            let Some(&in_nid) = sink_to_net.get(&skey) else {
                continue;
            };
            let Some(drv_max) =
                class_arrival_get(&net_arrivals[in_nid.0 as usize], cid).and_then(|a| a.max)
            else {
                continue;
            };
            let wire_d = self
                .sink_route_delay_sym
                .get(&skey)
                .map_or(0i64, |d| i64::from(d.max.0));
            let arr = drv_max.saturating_add(wire_d);
            let slack = req.saturating_sub(arr);
            min_all_slack = Some(min_all_slack.map_or(slack, |cur| cur.min(slack)));
            if constrained_endpoint_keys.contains(&(cid, skey)) {
                min_constrained_slack =
                    Some(min_constrained_slack.map_or(slack, |cur| cur.min(slack)));
            }
            sink_slack_sym
                .entry(skey)
                .and_modify(|cur| *cur = (*cur).min(slack))
                .or_insert(slack);
        }

        if has_mixed_clock_domains {
            for (&(cid, skey), &req) in &same_clock_sink_req {
                let Some(&in_nid) = sink_to_net.get(&skey) else {
                    continue;
                };
                let Some(drv_max) =
                    class_arrival_get(&net_arrivals[in_nid.0 as usize], cid).and_then(|a| a.max)
                else {
                    continue;
                };
                let wire_d = self
                    .sink_route_delay_sym
                    .get(&skey)
                    .map_or(0i64, |d| i64::from(d.max.0));
                let arr = drv_max.saturating_add(wire_d);
                let slack = req.saturating_sub(arr);
                if same_clock_ep_keys.contains(&(cid, skey)) {
                    min_same_clock_slack =
                        Some(min_same_clock_slack.map_or(slack, |cur| cur.min(slack)));
                }
                same_clock_slack_sym
                    .entry(skey)
                    .and_modify(|cur| *cur = (*cur).min(slack))
                    .or_insert(slack);
            }
        }

        let slack_floor = min_constrained_slack.or(min_all_slack).unwrap_or(0);
        let norm_span = worst_reg_max.max(ref_period).max(1);
        let compute_crit_for = |slack: i64, floor: i64| -> u32 {
            let rel_slack = slack.saturating_sub(floor);
            if rel_slack <= 0 {
                1000
            } else if rel_slack >= norm_span {
                0
            } else {
                (((i128::from(norm_span) - i128::from(rel_slack)) * 1000) / i128::from(norm_span))
                    .clamp(0, 1000) as u32
            }
        };
        let compute_crit = |slack: i64| -> u32 { compute_crit_for(slack, slack_floor) };

        let mut sink_crit_sym: FxHashMap<SymPinKey, u32> =
            FxHashMap::with_capacity_and_hasher(sink_slack_sym.len(), Default::default());
        let mut sink_criticality: BTreeMap<SinkPinKey, u32> = BTreeMap::new();
        let mut sink_slack_ps: BTreeMap<SinkPinKey, i32> = BTreeMap::new();
        for (skey, slack) in sink_slack_sym {
            let mut crit = compute_crit(slack);
            if let (Some(same_floor), Some(&same_slack)) =
                (min_same_clock_slack, same_clock_slack_sym.get(&skey))
            {
                crit = crit.max(compute_crit_for(same_slack, same_floor));
            }
            sink_crit_sym.insert(skey, crit);
            let str_key = (skey.0, netlist.interner.resolve(skey.1).to_owned());
            sink_criticality.insert(str_key.clone(), crit);
            sink_slack_ps.insert(str_key, clamp_i64_to_i32(slack));
        }

        let mut net_criticality: BTreeMap<NetId, u32> = BTreeMap::new();
        for net in &netlist.nets {
            let mut max_c = 0u32;
            for u in &net.users {
                if let Some(&c) = sink_crit_sym.get(&(u.cell, u.port)) {
                    max_c = max_c.max(c);
                }
            }
            if let Some(&bslack) = bare_out_slack.get(&net.id) {
                max_c = max_c.max(compute_crit(bslack));
            }
            if max_c > 0 {
                net_criticality.insert(net.id, max_c);
            }
        }

        // 6. Reconstruct worst setup & hold paths with HDL provenance.
        let build_paths = |mut cands: Vec<PathCandidate>| -> Vec<TimingPath> {
            if max_paths == 0 || cands.is_empty() {
                return Vec::new();
            }
            cands.sort_by(|a, b| {
                a.slack_ps
                    .cmp(&b.slack_ps)
                    .then_with(|| a.sink_key.cmp(&b.sink_key))
                    .then_with(|| a.class_id.cmp(&b.class_id))
            });
            let mut seen_ep: FxHashSet<SinkPinKey> = FxHashSet::default();
            let mut out = Vec::new();
            for cand in cands {
                if !seen_ep.insert(cand.sink_key.clone()) {
                    continue;
                }
                let path = reconstruct_path(netlist, &class_keys, &net_arrivals, &cand);
                out.push(path);
                if out.len() >= max_paths {
                    break;
                }
            }
            out
        };

        let setup_paths = build_paths(setup_candidates);
        let hold_paths = build_paths(hold_candidates);

        let report = TimingReport {
            wns_ps,
            fixable_wns_ps,
            same_clock_wns_ps,
            same_clock_tns_ps,
            whs_ps,
            fmax_mhz,
            reg_to_reg_fmax_mhz,
            worst_reg_period_ps: clamp_i64_to_i32(worst_reg_max),
            clock_domains,
            unconstrained_endpoints: unconstrained,
            unmatched_clocks,
            derived_clocks,
            driver_arrival_max: self.driver_arrival_max.clone(),
            sink_arrival_max: self.sink_arrival_max.clone(),
            sink_arrival_min: self.sink_arrival_min.clone(),
            sink_slack_ps,
            sink_criticality,
            net_criticality,
        };
        let details = TimingDetails {
            hold_wns_ps,
            hold_tns_ps,
            sink_hold_slack_ps,
            setup_paths,
            hold_paths,
        };
        Ok((report, details))
    }
}

fn reconstruct_path(
    netlist: &Netlist,
    class_keys: &[ClassKey],
    net_arrivals: &[Vec<(usize, ClassNetArrival)>],
    cand: &PathCandidate,
) -> TimingPath {
    let mut rev_stages: Vec<PathStage> = Vec::new();

    let (ep_name, ep_cell_name, ep_cell_kind) = match (cand.endpoint_cell, &cand.endpoint_port) {
        (Some(cid), Some(pin)) => {
            let c = &netlist.cells[cid.0 as usize];
            let kind = netlist.interner.resolve(c.kind).to_owned();
            (format!("{}/{pin}", c.hier_name), c.hier_name.clone(), kind)
        }
        _ => {
            let nname = netlist.nets[cand.endpoint_net.0 as usize].hier_name.clone();
            (nname.clone(), nname, "PORT".to_owned())
        }
    };
    let endpoint_sources = resolve_stage_sources(
        netlist,
        cand.endpoint_cell,
        Some(cand.endpoint_net),
        cand.endpoint_io_net,
    );
    rev_stages.push(PathStage {
        cell: cand.endpoint_cell,
        cell_name: ep_cell_name,
        cell_kind: ep_cell_kind,
        in_port: cand.endpoint_port.clone(),
        out_port: cand.endpoint_out_port.clone(),
        net: Some(cand.endpoint_net),
        net_name: Some(netlist.nets[cand.endpoint_net.0 as usize].hier_name.clone()),
        cell_delay_ps: clamp_i64_to_i32(cand.endpoint_cell_delay_ps),
        wire_delay_ps: clamp_i64_to_i32(cand.wire_delay_ps),
        arrival_ps: clamp_i64_to_i32(cand.arrival_ps),
        sources: endpoint_sources.clone(),
    });

    let mut cur_net = cand.endpoint_net;
    let mut guard = 0usize;
    let max_hops = netlist.nets.len().saturating_add(1);
    while guard < max_hops {
        guard += 1;
        let Some(arr) = class_arrival_get(&net_arrivals[cur_net.0 as usize], cand.class_id) else {
            break;
        };
        let (pred_opt, drv_arr) = match cand.check {
            CheckKind::Setup => (&arr.pred_max, arr.max.unwrap_or(0)),
            CheckKind::Hold => (&arr.pred_min, arr.min.unwrap_or(0)),
        };
        let Some(pred) = pred_opt else {
            break;
        };
        let cur_net_name = netlist.nets[cur_net.0 as usize].hier_name.clone();
        match pred {
            PredArc::Startpoint {
                cell,
                out_port,
                io_net,
                delay_ps,
            } => {
                let (cname, ckind) = match *cell {
                    Some(cid) => {
                        let c = &netlist.cells[cid.0 as usize];
                        (
                            c.hier_name.clone(),
                            netlist.interner.resolve(c.kind).to_owned(),
                        )
                    }
                    None => (cur_net_name.clone(), "PORT".to_owned()),
                };
                rev_stages.push(PathStage {
                    cell: *cell,
                    cell_name: cname,
                    cell_kind: ckind,
                    in_port: None,
                    out_port: out_port.clone(),
                    net: Some(cur_net),
                    net_name: Some(cur_net_name),
                    cell_delay_ps: clamp_i64_to_i32(*delay_ps),
                    wire_delay_ps: 0,
                    arrival_ps: clamp_i64_to_i32(drv_arr),
                    sources: resolve_stage_sources(netlist, *cell, Some(cur_net), *io_net),
                });
                break;
            }
            PredArc::CombStep {
                cell,
                in_port,
                out_port,
                in_net,
                cell_delay_ps,
                wire_delay_ps,
            } => {
                let c = &netlist.cells[cell.0 as usize];
                rev_stages.push(PathStage {
                    cell: Some(*cell),
                    cell_name: c.hier_name.clone(),
                    cell_kind: netlist.interner.resolve(c.kind).to_owned(),
                    in_port: Some(in_port.clone()),
                    out_port: Some(out_port.clone()),
                    net: Some(cur_net),
                    net_name: Some(cur_net_name),
                    cell_delay_ps: clamp_i64_to_i32(*cell_delay_ps),
                    wire_delay_ps: clamp_i64_to_i32(*wire_delay_ps),
                    arrival_ps: clamp_i64_to_i32(drv_arr),
                    sources: resolve_stage_sources(netlist, Some(*cell), Some(cur_net), None),
                });
                cur_net = *in_net;
            }
        }
    }

    rev_stages.reverse();
    TimingPath {
        check: cand.check,
        launch_clock: class_keys[cand.class_id].clock.clone(),
        capture_clock: cand.capture_clock.clone(),
        endpoint_name: ep_name,
        endpoint_sources,
        arrival_ps: clamp_i64_to_i32(cand.arrival_ps),
        required_ps: clamp_i64_to_i32(cand.required_ps),
        slack_ps: clamp_i64_to_i32(cand.slack_ps),
        stages: rev_stages,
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
        self.incremental_update(db, arch, packed, pr, sdc, &all_nets)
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
        self.update_physical_cone(db, arch, packed, pr, dirty_nets)?;
        let (report, _) = self.analyze_core(arch, &packed.netlist, sdc, 0, false)?;
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_physdb::{ChipDb, MockArch};

    #[test]
    fn sdc_fails_loudly_on_unsupported_or_invalid_period() {
        assert!(matches!(
            SdcConstraints::parse_subset("set_max_delay 5.0 -from a -to b"),
            Err(SdcError::UnsupportedCommand(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset("create_clock -period 0.0 clk"),
            Err(SdcError::InvalidPeriod(_))
        ));
        // Unsupported flags on supported commands must fail closed.
        assert!(matches!(
            SdcConstraints::parse_subset("set_input_delay -clock clk -add_delay 1.0 din"),
            Err(SdcError::UnsupportedCommand(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset(
                "create_generated_clock -source clk -divide_by 2 -invert clk_div"
            ),
            Err(SdcError::UnsupportedCommand(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset("set_clock_groups -logically_exclusive -group clk"),
            Err(SdcError::UnsupportedCommand(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset("set_false_path -through [get_nets n0]"),
            Err(SdcError::UnsupportedCommand(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset("set_multicycle_path 2 -start -from a -to b"),
            Err(SdcError::UnsupportedCommand(_))
        ));
        // Wildcards and nested Tcl fail closed.
        assert!(matches!(
            SdcConstraints::parse_subset("set_false_path -from [get_cells u_*]"),
            Err(SdcError::UnsupportedWildcard(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset(
                "set_input_delay -clock clk 1.0 [get_ports [get_nets foo]]"
            ),
            Err(SdcError::Malformed(_))
        ));
    }

    #[test]
    fn combinational_loop_fails_closed() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("loop");
        let n0 = nl.add_net("n0");
        let n1 = nl.add_net("n1");
        let l0 = nl.add_cell("l0", "LUT4");
        let l1 = nl.add_cell("l1", "LUT4");
        nl.connect(l0, "I0", PortDir::Input, n1).unwrap();
        nl.connect(l0, "F", PortDir::Output, n0).unwrap();
        nl.connect(l1, "I0", PortDir::Input, n0).unwrap();
        nl.connect(l1, "F", PortDir::Output, n1).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let err = sta
            .full_analyze(&db, &arch, &packed, &pr, &sdc)
            .unwrap_err();
        assert!(matches!(err, StaError::CombinationalLoop(_)));
    }

    #[test]
    fn top_port_clock_resolves_even_when_net_has_internal_alias() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("alias_clk");
        let clk_net = nl.add_net("$clock_alias");
        let d = nl.add_net("d");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(clk_net)],
        });
        let f0 = nl.add_cell("f0", "DFF");
        let f1 = nl.add_cell("f1", "DFF");
        nl.connect(f0, "CLK", PortDir::Input, clk_net).unwrap();
        nl.connect(f0, "Q", PortDir::Output, d).unwrap();
        nl.connect(f1, "CLK", PortDir::Input, clk_net).unwrap();
        nl.connect(f1, "D", PortDir::Input, d).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert!(rep.unmatched_clocks.is_empty());
        assert_eq!(rep.unconstrained_endpoints, 0);
        assert_eq!(rep.wns_ps, 9800);
        assert_eq!(rep.whs_ps, 160);
    }

    #[test]
    fn wrong_clock_target_reports_unmatched_and_unconstrained() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("clk_mismatch");
        let clk = nl.add_net("clk");
        let d = nl.add_net("d");
        let f0 = nl.add_cell("f0", "DFF");
        let f1 = nl.add_cell("f1", "DFF");
        nl.connect(f0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f0, "Q", PortDir::Output, d).unwrap();
        nl.connect(f1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(f1, "D", PortDir::Input, d).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc =
            SdcConstraints::parse_subset("create_clock -period 10.0 definitely_not_clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert_eq!(rep.unmatched_clocks, vec!["definitely_not_clk"]);
        assert_eq!(rep.unconstrained_endpoints, 1);
    }

    #[test]
    fn two_clocks_apply_independent_periods_per_endpoint() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("two_clk");
        let clk_fast = nl.add_net("clk_fast");
        let clk_slow = nl.add_net("clk_slow");
        let d_fast = nl.add_net("d_fast");
        let d_slow = nl.add_net("d_slow");

        let f0 = nl.add_cell("f0", "DFF");
        let f1 = nl.add_cell("f1", "DFF");
        nl.connect(f0, "CLK", PortDir::Input, clk_fast).unwrap();
        nl.connect(f0, "Q", PortDir::Output, d_fast).unwrap();
        nl.connect(f1, "CLK", PortDir::Input, clk_fast).unwrap();
        nl.connect(f1, "D", PortDir::Input, d_fast).unwrap();

        let s0 = nl.add_cell("s0", "DFF");
        let s1 = nl.add_cell("s1", "DFF");
        nl.connect(s0, "CLK", PortDir::Input, clk_slow).unwrap();
        nl.connect(s0, "Q", PortDir::Output, d_slow).unwrap();
        nl.connect(s1, "CLK", PortDir::Input, clk_slow).unwrap();
        nl.connect(s1, "D", PortDir::Input, d_slow).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 1.0 -name fast clk_fast\ncreate_clock -period 20.0 -name slow clk_slow",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert!(rep.unmatched_clocks.is_empty());
        assert_eq!(rep.unconstrained_endpoints, 0);
        assert_eq!(rep.wns_ps, 800);
    }

    #[test]
    fn branched_route_gives_sink_specific_delays_and_inc_matches_full_on_inc_and_dec() {
        let db = ChipDb::mock_grid(4, 4);
        let arch = MockArch;
        let mut nl = Netlist::new("branch");
        let clk = nl.add_net("clk");
        let n0 = nl.add_net("n0");
        let dff_src = nl.add_cell("dff_src", "DFF");
        let dff_near = nl.add_cell("dff_near", "DFF");
        let dff_far = nl.add_cell("dff_far", "DFF");
        nl.connect(dff_src, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(dff_src, "Q", PortDir::Output, n0).unwrap();
        nl.connect(dff_near, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(dff_near, "D", PortDir::Input, n0).unwrap();
        nl.connect(dff_far, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(dff_far, "D", PortDir::Input, n0).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let dffs: Vec<_> = db
            .bels
            .iter()
            .filter(|b| b.kind == "DFF")
            .map(|b| b.id)
            .collect();
        let mut pr = PlacedRouted::default();
        pr.cell_to_bel.insert(dff_src, dffs[0]);
        pr.cell_to_bel.insert(dff_near, dffs[1]);
        pr.cell_to_bel.insert(dff_far, dffs[2]);

        let src_w = db.bel_pin_wire(dffs[0], "Q").unwrap();
        let near_w = db.bel_pin_wire(dffs[1], "D").unwrap();
        let far_w = db.bel_pin_wire(dffs[2], "D").unwrap();

        let find_path = |from: WireId, to: WireId| -> Vec<siloom_physdb::PipId> {
            let mut prev: FxHashMap<WireId, (WireId, siloom_physdb::PipId)> = FxHashMap::default();
            let mut q = VecDeque::new();
            q.push_back(from);
            while let Some(u) = q.pop_front() {
                if u == to {
                    break;
                }
                for &pid in db.wire_downhill_pips(u).unwrap() {
                    let v = db.pip_dst(pid).unwrap();
                    if v != from && !prev.contains_key(&v) {
                        prev.insert(v, (u, pid));
                        q.push_back(v);
                    }
                }
            }
            let mut out = Vec::new();
            let mut cur = to;
            while cur != from {
                let (p, pid) = prev[&cur];
                out.push(pid);
                cur = p;
            }
            out.reverse();
            out
        };

        let p_near = find_path(src_w, near_w);
        let p_far = find_path(src_w, far_w);
        let mut all_pips = p_near.clone();
        for pid in &p_far {
            if !all_pips.contains(pid) {
                all_pips.push(*pid);
            }
        }
        pr.net_pips.insert(n0, all_pips);

        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();

        let arr_near = rep.report.sink_arrival_max[&(dff_near, "D".into())].0;
        let arr_far = rep.report.sink_arrival_max[&(dff_far, "D".into())].0;
        assert!(arr_far > arr_near);

        pr.net_pips.insert(n0, p_near);
        let inc_dec = sta
            .incremental_update_detailed(&db, &arch, &packed, &pr, &sdc, &[n0], 4)
            .unwrap();
        let mut fresh = StaEngine::default();
        let full_dec = fresh
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        assert_eq!(inc_dec, full_dec);

        pr.net_pips.insert(n0, p_far);
        let inc_inc = sta
            .incremental_update_detailed(&db, &arch, &packed, &pr, &sdc, &[n0], 4)
            .unwrap();
        let mut fresh2 = StaEngine::default();
        let full_inc = fresh2
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        assert_eq!(inc_inc, full_inc);
    }

    #[test]
    fn clock_propagates_through_ibuf_to_dff_endpoints() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("ibuf_clk");
        let n_pad = nl.add_net("clk");
        let n_clk = nl.add_net("clk_buf");
        let n_q = nl.add_net("q");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_pad)],
        });
        let ibuf = nl.add_cell("u_ibuf", "IBUF");
        nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
        nl.connect(ibuf, "O", PortDir::Output, n_clk).unwrap();

        let d0 = nl.add_cell("u_d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, n_q).unwrap();

        let d1 = nl.add_cell("u_d1", "DFF");
        nl.connect(d1, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, n_q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert!(rep.unmatched_clocks.is_empty());
        assert_eq!(rep.unconstrained_endpoints, 0);
        assert!(rep.wns_ps > 0 && rep.wns_ps < 10_000);
        assert!(rep.reg_to_reg_fmax_mhz > 0);
        assert!(rep.sink_slack_ps.contains_key(&(d1, "D".into())));
        assert!(rep.net_criticality.contains_key(&n_q));
    }

    #[test]
    fn generated_clock_propagates_through_buffers_to_dff_endpoints() {
        struct MockPllArch;

        impl Arch for MockPllArch {
            fn name(&self) -> &str {
                "mock-pll"
            }
            fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                MockArch.is_timing_endpoint(netlist, cell)
                    || netlist.interner.resolve(cell.kind) == "CYCLE_PLL"
            }
            fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                MockArch.is_io_endpoint(netlist, cell)
            }
            fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
                MockArch.is_clock_port(cell_kind, port)
            }
            fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
                MockArch.clock_buffer_ports(cell_kind)
            }
            fn generated_clocks(
                &self,
                cell_kind: &str,
                params: &BTreeMap<String, String>,
            ) -> Vec<(&'static str, &'static str, u64, u64)> {
                if cell_kind == "PLL" {
                    let mul = params
                        .get("MUL")
                        .and_then(|s| s.parse::<u64>().ok())
                        .unwrap_or(1);
                    let den = params
                        .get("DIV")
                        .and_then(|s| s.parse::<u64>().ok())
                        .unwrap_or(1);
                    vec![("CLKIN", "CLKOUT", mul, den)]
                } else {
                    Vec::new()
                }
            }
            fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
                MockArch.cell_delay(cell_kind, in_port, out_port)
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                MockArch.bel_accepts_cell(bel_kind, cell_kind)
            }
        }

        let db = ChipDb::mock_grid(2, 2);
        let arch = MockPllArch;
        let mut nl = Netlist::new("pll_clk");
        let n_pad = nl.add_net("clk_in");
        let n_ibuf = nl.add_net("clk_ibuf");
        let n_pll = nl.add_net("pll_out");
        let n_clk = nl.add_net("clk_fast");
        let n_q = nl.add_net("q");
        let n_lut = nl.add_net("lut_f");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk_in".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_pad)],
        });

        let ibuf = nl.add_cell("u_ibuf", "IBUF");
        nl.connect(ibuf, "I", PortDir::Input, n_pad).unwrap();
        nl.connect(ibuf, "O", PortDir::Output, n_ibuf).unwrap();

        let pll = nl.add_cell("u_pll", "PLL");
        nl.cells[pll.0 as usize]
            .params
            .insert("MUL".into(), "2".into());
        nl.cells[pll.0 as usize]
            .params
            .insert("DIV".into(), "1".into());
        nl.connect(pll, "CLKIN", PortDir::Input, n_ibuf).unwrap();
        nl.connect(pll, "CLKOUT", PortDir::Output, n_pll).unwrap();

        let bufg = nl.add_cell("u_bufg", "BUFG");
        nl.connect(bufg, "I", PortDir::Input, n_pll).unwrap();
        nl.connect(bufg, "O", PortDir::Output, n_clk).unwrap();

        let d0 = nl.add_cell("u_d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, n_q).unwrap();

        let lut = nl.add_cell("u_lut", "LUT4");
        nl.connect(lut, "I0", PortDir::Input, n_q).unwrap();
        nl.connect(lut, "F", PortDir::Output, n_lut).unwrap();

        let d1 = nl.add_cell("u_d1", "DFF");
        nl.connect(d1, "CLK", PortDir::Input, n_clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, n_lut).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc =
            SdcConstraints::parse_subset("create_clock -period 20.0 -name sys clk_in").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

        assert!(rep.unmatched_clocks.is_empty());
        assert_eq!(rep.unconstrained_endpoints, 0);
        assert_eq!(rep.derived_clocks.get("sys->pll_out"), Some(&10_000));
        assert_eq!(rep.worst_reg_period_ps, 550);
        assert_eq!(rep.wns_ps, 9_450);
        assert_eq!(rep.reg_to_reg_fmax_mhz, (1_000_000 / 550) as u32);
    }

    #[test]
    fn generated_clock_guards_against_cycles_and_zero_ratios() {
        struct BadPllArch;

        impl Arch for BadPllArch {
            fn name(&self) -> &str {
                "bad-pll"
            }
            fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                MockArch.is_timing_endpoint(netlist, cell)
                    || netlist.interner.resolve(cell.kind) == "CYCLE_PLL"
            }
            fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
                MockArch.is_clock_port(cell_kind, port)
            }
            fn generated_clocks(
                &self,
                cell_kind: &str,
                _params: &BTreeMap<String, String>,
            ) -> Vec<(&'static str, &'static str, u64, u64)> {
                match cell_kind {
                    "ZERO_PLL" => vec![("IN", "OUT0", 0, 1), ("IN", "OUT1", 1, 0)],
                    "CYCLE_PLL" => vec![("IN", "OUT", 2, 1)],
                    _ => Vec::new(),
                }
            }
            fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
                MockArch.cell_delay(cell_kind, in_port, out_port)
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                MockArch.bel_accepts_cell(bel_kind, cell_kind)
            }
        }

        let db = ChipDb::mock_grid(2, 2);
        let arch = BadPllArch;
        let mut nl = Netlist::new("guard_clk");
        let clk = nl.add_net("clk");
        let z0 = nl.add_net("z0");
        let z1 = nl.add_net("z1");
        let c_a = nl.add_net("c_a");
        let c_b = nl.add_net("c_b");

        let zero_pll = nl.add_cell("u_zero", "ZERO_PLL");
        nl.connect(zero_pll, "IN", PortDir::Input, clk).unwrap();
        nl.connect(zero_pll, "OUT0", PortDir::Output, z0).unwrap();
        nl.connect(zero_pll, "OUT1", PortDir::Output, z1).unwrap();

        let d0 = nl.add_cell("u_d0", "DFF");
        let d1 = nl.add_cell("u_d1", "DFF");
        let q = nl.add_net("q");
        nl.connect(d0, "CLK", PortDir::Input, z0).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, z1).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        let p0 = nl.add_cell("u_cyc0", "CYCLE_PLL");
        let p1 = nl.add_cell("u_cyc1", "CYCLE_PLL");
        nl.connect(p0, "IN", PortDir::Input, clk).unwrap();
        nl.connect(p0, "OUT", PortDir::Output, c_a).unwrap();
        nl.connect(p1, "IN", PortDir::Input, c_a).unwrap();
        nl.connect(p1, "OUT", PortDir::Output, c_b).unwrap();
        let p2 = nl.add_cell("u_cyc2", "CYCLE_PLL");
        nl.connect(p2, "IN", PortDir::Input, c_b).unwrap();
        nl.connect(p2, "OUT", PortDir::Output, clk).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert!(
            !rep.derived_clocks
                .keys()
                .any(|k| k.ends_with("->z0") || k.ends_with("->z1"))
        );
        assert!(rep.unconstrained_endpoints >= 1);
    }

    #[test]
    fn loose_clock_criticality_not_masked_by_unconstrained_io() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("loose_clk");
        let clk = nl.add_net("clk");
        let q = nl.add_net("q");
        let io_mid = nl.add_net("io_mid");
        let io_out = nl.add_net("io_out");

        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        let l0 = nl.add_cell("l0", "LUT4");
        let l1 = nl.add_cell("l1", "LUT4");
        let iob = nl.add_cell("obuf", "IOB");

        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        nl.connect(l0, "I0", PortDir::Input, q).unwrap();
        nl.connect(l0, "F", PortDir::Output, io_mid).unwrap();
        nl.connect(l1, "I0", PortDir::Input, io_mid).unwrap();
        nl.connect(l1, "F", PortDir::Output, io_out).unwrap();
        nl.connect(iob, "I", PortDir::Input, io_out).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 50.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert_eq!(rep.sink_criticality[&(d1, "D".into())], 1000);
    }

    #[test]
    fn sdc_parses_tcl_get_nets_and_get_ports_targets() {
        let sdc = SdcConstraints::parse_subset(
            "create_clock -name clk -period 8.333 [get_nets {clk}]\n\
             create_clock -name spi_clk -period 14.286 [get_ports {spi_clk_pin}]\n",
        )
        .unwrap();
        assert_eq!(sdc.clocks["clk"].target, "clk");
        assert_eq!(sdc.clocks["clk"].period_ps, 8333);
        assert_eq!(sdc.clock_target_kinds["clk"], TargetKind::Net);
        assert_eq!(sdc.clocks["spi_clk"].target, "spi_clk_pin");
        assert_eq!(sdc.clocks["spi_clk"].period_ps, 14286);
        assert_eq!(sdc.clock_target_kinds["spi_clk"], TargetKind::Port);
    }

    #[test]
    fn negative_slack_criticality_ranks_worst_path_above_less_negative_paths() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("neg_slack_rank");
        let clk = nl.add_net("clk");
        let q0 = nl.add_net("q0");
        let l1_out = nl.add_net("l1_out");
        let l2_out = nl.add_net("l2_out");

        let d0 = nl.add_cell("d0", "DFF");
        let d_short = nl.add_cell("d_short", "DFF");
        let d_long = nl.add_cell("d_long", "DFF");
        let l1 = nl.add_cell("l1", "LUT4");
        let l2 = nl.add_cell("l2", "LUT4");

        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
        nl.connect(l1, "I0", PortDir::Input, q0).unwrap();
        nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
        nl.connect(d_short, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_short, "D", PortDir::Input, l1_out).unwrap();
        nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
        nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();
        nl.connect(d_long, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_long, "D", PortDir::Input, l2_out).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 0.1 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

        assert!(rep.wns_ps < 0);
        let c_long = rep.sink_criticality[&(d_long, "D".into())];
        let c_short = rep.sink_criticality[&(d_short, "D".into())];
        assert_eq!(c_long, 1000);
        assert!(
            c_short < c_long,
            "less-negative path ({c_short}) must rank strictly below worst path ({c_long})"
        );
    }

    #[test]
    fn unconstrained_io_launch_does_not_pollute_reg_wns_or_criticality() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("io_launch_excl");
        let clk = nl.add_net("clk");
        let io_q = nl.add_net("io_q");
        let l1_out = nl.add_net("l1_out");
        let l2_out = nl.add_net("l2_out");
        let l3_out = nl.add_net("l3_out");
        let reg_q = nl.add_net("reg_q");

        let ibuf = nl.add_cell("ibuf", "IBUF");
        let l1 = nl.add_cell("l1", "LUT4");
        let l2 = nl.add_cell("l2", "LUT4");
        let l3 = nl.add_cell("l3", "LUT4");
        let d_io = nl.add_cell("d_io", "DFF");
        nl.connect(ibuf, "O", PortDir::Output, io_q).unwrap();
        nl.connect(l1, "I0", PortDir::Input, io_q).unwrap();
        nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
        nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
        nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();
        nl.connect(l3, "I0", PortDir::Input, l2_out).unwrap();
        nl.connect(l3, "F", PortDir::Output, l3_out).unwrap();
        nl.connect(d_io, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_io, "D", PortDir::Input, l3_out).unwrap();

        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, reg_q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, reg_q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

        assert!(
            rep.wns_ps >= 0,
            "unconstrained I/O-launched path must not make reg-to-reg wns_ps negative: {}",
            rep.wns_ps
        );
        assert_eq!(rep.sink_criticality[&(d1, "D".into())], 1000);
        assert!(!rep.sink_criticality.contains_key(&(d_io, "D".into())));
    }

    #[test]
    fn input_and_output_delays_include_iob_delay_for_setup_and_hold() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("io_delays");
        let clk = nl.add_net("clk");
        let din = nl.add_net("din");
        let q = nl.add_net("q");
        let dout = nl.add_net("dout");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(clk)],
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "din".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(din)],
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dout".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(dout)],
        });

        let iob_in = nl.add_cell("u_in", "IOB");
        let din_core = nl.add_net("din_core");
        nl.connect(iob_in, "I", PortDir::Input, din).unwrap();
        nl.connect(iob_in, "O", PortDir::Output, din_core).unwrap();

        let d0 = nl.add_cell("u_d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "D", PortDir::Input, din_core).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();

        let iob_out = nl.add_cell("u_out", "IOB");
        nl.connect(iob_out, "I", PortDir::Input, q).unwrap();
        nl.connect(iob_out, "O", PortDir::Output, dout).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        // Period = 2.0 ns (2000 ps).
        // Input:
        //   max = 1700 + IOB max (500) = 2200 -> setup slack = 2000 - 2200 = -200 ps.
        //   min = -600 + IOB min (400) = -200 -> hold slack = -200 - 0 = -200 ps.
        // Output (includes IOB cell delay: max=500, min=400):
        //   max arrival = DFF (200) + IOB (500) = 700, req = 2000 - 1500 = 500 -> setup slack = -200 ps.
        //   min arrival = DFF (160) + IOB (400) = 560, req_hold = 0 - (-900) = 900 -> hold slack = -340 ps.
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 2.0 clk\n\
             set_input_delay -clock clk -max 1.7 [get_ports din]\n\
             set_input_delay -clock clk -min -0.6 [get_ports din]\n\
             set_output_delay -clock clk -max 1.5 [get_ports dout]\n\
             set_output_delay -clock clk -min -0.9 [get_ports dout]\n",
        )
        .unwrap();
        assert_eq!(sdc.input_delays_ps["din"].max.0, 1700);
        assert_eq!(sdc.input_delays_ps["din"].min.0, -600);
        assert_eq!(sdc.output_delays_ps["dout"].max.0, 1500);
        assert_eq!(sdc.output_delays_ps["dout"].min.0, -900);

        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        assert_eq!(det.report.unconstrained_endpoints, 0);
        assert_eq!(det.report.wns_ps, -200);
        assert_eq!(det.report.whs_ps, -340);
        assert_eq!(det.details.hold_wns_ps, -340);
        assert_eq!(det.details.hold_tns_ps, -540);
        // Output IOB stage must include its 500 ps / 400 ps cell delay.
        assert_eq!(det.report.sink_slack_ps[&(iob_out, "I".into())], -200);
        assert_eq!(
            det.details.hold_paths[0]
                .stages
                .last()
                .unwrap()
                .cell_delay_ps,
            400
        );
        // Constrained I/O must not pollute reg-to-reg Fmax.
        assert_eq!(det.report.worst_reg_period_ps, 0);
        assert_eq!(det.report.reg_to_reg_fmax_mhz, 0);
    }

    #[test]
    fn packed_sb_io_output_includes_output_buffer_delay() {
        struct SbIoArch;
        impl Arch for SbIoArch {
            fn name(&self) -> &str {
                "sb-io-test"
            }
            fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                matches!(netlist.interner.resolve(cell.kind), "DFF" | "SB_IO")
            }
            fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                netlist.interner.resolve(cell.kind) == "SB_IO"
            }
            fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
                cell_kind == "DFF" && port == "CLK"
            }
            fn cell_delay(&self, cell_kind: &str, _in_port: &str, _out_port: &str) -> DelayPair {
                match cell_kind {
                    "SB_IO" => DelayPair {
                        min: DelayPs(800),
                        max: DelayPs(1100),
                    },
                    _ => MockArch.cell_delay(cell_kind, _in_port, _out_port),
                }
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                bel_kind == cell_kind
            }
        }

        let db = ChipDb::mock_grid(2, 2);
        let arch = SbIoArch;
        let mut nl = Netlist::new("sb_io_out");
        let clk = nl.add_net("clk");
        let out_net = nl.add_net("led");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "led".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(out_net)],
        });
        let d0 = nl.add_cell("u_d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, out_net).unwrap();
        // Packed iCE40 shape: SB_IO has only D_OUT_0 input connected to `led`.
        let sb_io = nl.add_cell("$io_led", "SB_IO");
        nl.connect(sb_io, "D_OUT_0", PortDir::Input, out_net)
            .unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 2.0 clk\n\
             set_output_delay -clock clk -max 1.0 [get_ports led]\n\
             set_output_delay -clock clk -min -0.5 [get_ports led]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
            .unwrap();
        // Setup: DFF (200) + SB_IO (1100) = 1300; req = 2000 - 1000 = 1000 -> slack = -300.
        assert_eq!(det.report.wns_ps, -300);
        // Hold: DFF (160) + SB_IO (800) = 960; req_hold = 500 -> hold slack = +460.
        assert_eq!(det.details.hold_wns_ps, 460);
        assert_eq!(
            det.details.setup_paths[0]
                .stages
                .last()
                .unwrap()
                .cell_delay_ps,
            1100
        );
    }

    #[test]
    fn create_generated_clock_overrides_arch_pll_chains_and_preserves_exact_ratio() {
        struct OverridePllArch;
        impl Arch for OverridePllArch {
            fn name(&self) -> &str {
                "override-pll"
            }
            fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                MockArch.is_timing_endpoint(netlist, cell)
            }
            fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                MockArch.is_io_endpoint(netlist, cell)
            }
            fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
                MockArch.is_clock_port(cell_kind, port)
            }
            fn generated_clocks(
                &self,
                cell_kind: &str,
                _params: &BTreeMap<String, String>,
            ) -> Vec<(&'static str, &'static str, u64, u64)> {
                if cell_kind == "PLL" {
                    vec![("CLKIN", "CLKOUT", 4, 1)]
                } else {
                    Vec::new()
                }
            }
            fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
                MockArch.cell_delay(cell_kind, in_port, out_port)
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                MockArch.bel_accepts_cell(bel_kind, cell_kind)
            }
        }

        let db = ChipDb::mock_grid(2, 2);
        let arch = OverridePllArch;
        let mut nl = Netlist::new("gen_clk");
        let clk_in = nl.add_net("clk_in");
        let clk_3x = nl.add_net("clk_3x");
        let q = nl.add_net("q");

        let pll = nl.add_cell("u_pll", "PLL");
        nl.connect(pll, "CLKIN", PortDir::Input, clk_in).unwrap();
        nl.connect(pll, "CLKOUT", PortDir::Output, clk_3x).unwrap();

        // Cross-domain path from 10ns master to 3x generated clock (3333.33... ps).
        // Exact rational GCD must give 3333 ps setup window, NOT 1 ps!
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk_in).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk_3x).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 -name sys clk_in\n\
             create_generated_clock -name clk_fast -source clk_in -multiply_by 3 clk_3x\n",
        )
        .unwrap();

        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert_eq!(rep.derived_clocks.get("clk_fast"), Some(&3333));
        // 3333 ps window - 200 ps DFF clk->q = 3133 ps (not 1 - 200 = -199!).
        assert_eq!(rep.wns_ps, 3133);

        // Generated clock cycle fails closed.
        let sdc_cyc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 -name sys clk_in\n\
             create_generated_clock -name g1 -source clk_3x -divide_by 2 clk_3x\n",
        )
        .unwrap();
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc_cyc),
            Err(StaError::InvalidClock(_))
        ));
    }

    #[test]
    fn unclocked_register_reconverging_with_clocked_register_does_not_pollute_wns() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("unclocked_reconv");
        let clk = nl.add_net("clk");
        let unclk = nl.add_net("unclk");
        let q_bad = nl.add_net("q_bad");
        let q_good = nl.add_net("q_good");
        let l1_out = nl.add_net("l1_out");
        let l2_out = nl.add_net("l2_out");
        let merged = nl.add_net("merged");

        let d_unclk = nl.add_cell("d_unclk", "DFF");
        let l1 = nl.add_cell("l1", "LUT4");
        let l2 = nl.add_cell("l2", "LUT4");
        let d_good = nl.add_cell("d_good", "DFF");
        let l_m = nl.add_cell("l_m", "LUT4");
        let d_cap = nl.add_cell("d_cap", "DFF");

        // Long path from unclocked DFF (200 + 350 + 350 + 350 = 1250 ps > 1000 ps period).
        nl.connect(d_unclk, "CLK", PortDir::Input, unclk).unwrap();
        nl.connect(d_unclk, "Q", PortDir::Output, q_bad).unwrap();
        nl.connect(l1, "I0", PortDir::Input, q_bad).unwrap();
        nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
        nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
        nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();

        // Short valid clocked path (200 + 350 = 550 ps -> slack 450 ps).
        nl.connect(d_good, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_good, "Q", PortDir::Output, q_good).unwrap();

        nl.connect(l_m, "I0", PortDir::Input, l2_out).unwrap();
        nl.connect(l_m, "I1", PortDir::Input, q_good).unwrap();
        nl.connect(l_m, "F", PortDir::Output, merged).unwrap();
        nl.connect(d_cap, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_cap, "D", PortDir::Input, merged).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
            .unwrap();
        assert_eq!(det.report.wns_ps, 450);
        assert_eq!(det.details.hold_wns_ps, 160 + 280);
    }

    #[test]
    fn typed_selectors_and_io_directions_fail_closed() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("typed_sel");
        let clk = nl.add_net("clk");
        let internal = nl.add_net("internal_net");
        let dout = nl.add_net("dout");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dout".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(dout)],
        });
        let d0 = nl.add_cell("d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, internal).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let mut sta = StaEngine::default();

        // get_ports must NOT match an internal net.
        let sdc_bad_port = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_input_delay -clock clk 1.0 [get_ports internal_net]\n",
        )
        .unwrap();
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc_bad_port),
            Err(StaError::UnmatchedConstraint(_))
        ));

        // set_input_delay on an Output top port must fail closed.
        let sdc_bad_dir = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_input_delay -clock clk 1.0 [get_ports dout]\n",
        )
        .unwrap();
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc_bad_dir),
            Err(StaError::UnmatchedConstraint(_))
        ));

        // get_ports in set_false_path must NOT match an internal net.
        let sdc_fp_port = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_false_path -from [get_ports internal_net]\n",
        )
        .unwrap();
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc_fp_port),
            Err(StaError::UnmatchedConstraint(_))
        ));
    }

    #[test]
    fn async_clock_groups_and_false_path_cut_cdc_and_preserve_setup_and_hold_runner_up() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("cdc_reconv");
        let clk_a = nl.add_net("clk_a");
        let clk_b = nl.add_net("clk_b");
        let qa = nl.add_net("qa");
        let qb = nl.add_net("qb");
        let l_slow = nl.add_net("l_slow");
        let l_merge = nl.add_net("l_merge");

        let d_a = nl.add_cell("d_a", "DFF");
        let l0 = nl.add_cell("l0", "LUT4");
        let l_m = nl.add_cell("l_m", "LUT4");
        let d_b = nl.add_cell("d_b", "DFF");
        let d_cap = nl.add_cell("d_cap", "DFF");

        nl.connect(d_a, "CLK", PortDir::Input, clk_a).unwrap();
        nl.connect(d_a, "Q", PortDir::Output, qa).unwrap();
        nl.connect(l0, "I0", PortDir::Input, qa).unwrap();
        nl.connect(l0, "F", PortDir::Output, l_slow).unwrap();

        nl.connect(d_b, "CLK", PortDir::Input, clk_b).unwrap();
        nl.connect(d_b, "Q", PortDir::Output, qb).unwrap();

        nl.connect(l_m, "I0", PortDir::Input, l_slow).unwrap();
        nl.connect(l_m, "I1", PortDir::Input, qb).unwrap();
        nl.connect(l_m, "F", PortDir::Output, l_merge).unwrap();

        nl.connect(d_cap, "CLK", PortDir::Input, clk_b).unwrap();
        nl.connect(d_cap, "D", PortDir::Input, l_merge).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let mut sta = StaEngine::default();

        // Setup reconvergence: cut slow d_a path -> valid d_b path (550 ps) survives.
        let sdc_async = SdcConstraints::parse_subset(
            "create_clock -period 0.7 clk_a\n\
             create_clock -period 1.0 clk_b\n\
             set_clock_groups -asynchronous -group [get_clocks clk_a] -group [get_clocks clk_b]\n",
        )
        .unwrap();
        let rep_async = sta
            .full_analyze(&db, &arch, &packed, &pr, &sdc_async)
            .unwrap();
        assert_eq!(rep_async.wns_ps, 450);

        // Hold reconvergence: cut SHORT d_b path -> longer d_a -> l0 -> l_m -> d_cap
        // (min: 160 + 280 + 280 = 720 ps) becomes the surviving hold path!
        let sdc_cut_short = SdcConstraints::parse_subset(
            "create_clock -period 1.0 clk_a\n\
             create_clock -period 1.0 clk_b\n\
             set_false_path -from [get_cells d_b] -to [get_cells d_cap]\n",
        )
        .unwrap();
        let det_hold = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_cut_short, 2)
            .unwrap();
        assert_eq!(det_hold.details.hold_wns_ps, 160 + 280 + 280);
        assert_eq!(det_hold.details.hold_paths[0].stages[0].cell_name, "d_a");
    }

    #[test]
    fn multicycle_path_setup_and_hold_edges_and_mixed_selector_specificity() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("multicycle");
        let clk = nl.add_net("clk");
        let q0 = nl.add_net("q0");
        let q_other = nl.add_net("q_other");
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        let d_other = nl.add_cell("d_other", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, q0).unwrap();
        nl.connect(d_other, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_other, "Q", PortDir::Output, q_other).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let mut sta = StaEngine::default();

        // Setup 3 without -hold: setup edge = 30ns, hold edge = 20ns -> hold violation.
        let sdc_no_hold = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_multicycle_path -setup 3 -from [get_cells d0] -to [get_cells d1]\n",
        )
        .unwrap();
        let det1 = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_no_hold, 2)
            .unwrap();
        assert_eq!(det1.report.wns_ps, 30_000 - 200);
        assert_eq!(det1.details.hold_wns_ps, 160 - 20_000);
        assert_eq!(det1.details.hold_tns_ps, i64::from(160 - 20_000));

        // Adding -hold 2 pulls hold edge back to 0ns.
        let sdc_with_hold = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_multicycle_path -setup 3 -from [get_cells d0] -to [get_cells d1]\n\
             set_multicycle_path -hold 2 -from [get_cells d0] -to [get_cells d1]\n",
        )
        .unwrap();
        let det2 = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_with_hold, 2)
            .unwrap();
        assert_eq!(det2.report.wns_ps, 30_000 - 200);
        assert_eq!(det2.details.hold_wns_ps, 160);
        assert_eq!(det2.details.hold_tns_ps, 0);

        // Mixed-selector specificity: rule 1 has a high-specificity pin `d_other/Q`
        // that does NOT match `d0`, plus clock `clk` that DOES match `d0`.
        // Rule 2 (later clock rule) has equal matched specificity (Clock == Clock),
        // so Rule 2 MUST win over Rule 1 for `d0 -> d1`!
        let mut sdc_mixed = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        sdc_mixed.exceptions.push(PathException {
            from: vec![
                PathFilter::Pin {
                    cell: "d_other".into(),
                    pin: "Q".into(),
                },
                PathFilter::Clock("clk".into()),
            ],
            to: vec![PathFilter::Clock("clk".into())],
            kind: ExceptionKind::MulticycleSetup(4),
        });
        sdc_mixed.exceptions.push(PathException {
            from: vec![PathFilter::Clock("clk".into())],
            to: vec![PathFilter::Clock("clk".into())],
            kind: ExceptionKind::MulticycleSetup(2),
        });
        let det_mixed = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc_mixed, 2)
            .unwrap();
        assert_eq!(det_mixed.report.wns_ps, 20_000 - 200);
    }

    #[test]
    fn extreme_io_delay_and_zero_deserialized_ratios_do_not_panic() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("overflow_guard");
        let clk = nl.add_net("clk");
        let din = nl.add_net("din");
        let din_core = nl.add_net("din_core");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "din".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(din)],
        });
        let iob = nl.add_cell("u_in", "IOB");
        nl.connect(iob, "I", PortDir::Input, din).unwrap();
        nl.connect(iob, "O", PortDir::Output, din_core).unwrap();
        let d0 = nl.add_cell("u_d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "D", PortDir::Input, din_core).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let mut sta = StaEngine::default();

        // Near i32::MAX input delay + IOB delay must not panic on addition/subtraction.
        let sdc_big = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_input_delay -clock clk -max 2147483.647 [get_ports din]\n",
        )
        .unwrap();
        let rep = sta
            .full_analyze(&db, &arch, &packed, &pr, &sdc_big)
            .unwrap();
        assert!(rep.wns_ps < 0);

        // Manually constructed / deserialized zero ratio must return InvalidClock, not panic.
        let mut sdc_zero = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        sdc_zero.generated_clocks.insert(
            "bad".into(),
            GeneratedClockConstraint {
                name: "bad".into(),
                source: "clk".into(),
                source_kind: TargetKind::Any,
                target: "din_core".into(),
                target_kind: TargetKind::Any,
                divide_by: 0,
                multiply_by: 1,
            },
        );
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc_zero),
            Err(StaError::InvalidClock(_))
        ));
    }

    #[test]
    fn bare_output_endpoint_receives_net_criticality() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("bare_out_crit");
        let clk = nl.add_net("clk");
        let out_net = nl.add_net("dout");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dout".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(out_net)],
        });
        let d0 = nl.add_cell("d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, out_net).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        // Period = 1.0ns (1000ps), output_delay = 0.9ns (900ps), DFF clk->q = 200ps -> slack = -100ps.
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 1.0 clk\n\
             set_output_delay -clock clk -max 0.9 [get_ports dout]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert_eq!(rep.wns_ps, -100);
        assert_eq!(rep.net_criticality.get(&out_net), Some(&1000));
    }

    #[test]
    fn critical_and_hold_paths_attach_hdl_provenance_including_pad_fallback() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("prov");
        let clk = nl.add_net("clk");
        let din = nl.add_net("din");
        let din_core = nl.add_net("din_core");
        let lut_f = nl.add_net("lut_f");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "din".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(din)],
        });

        let iob = nl.add_cell("u_in", "IOB");
        let lut = nl.add_cell("u_alu", "LUT4");
        let d1 = nl.add_cell("u_dst", "DFF");
        nl.connect(iob, "I", PortDir::Input, din).unwrap();
        nl.connect(iob, "O", PortDir::Output, din_core).unwrap();
        nl.connect(lut, "I0", PortDir::Input, din_core).unwrap();
        nl.connect(lut, "F", PortDir::Output, lut_f).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, lut_f).unwrap();

        // Pad-only span on `din` (neither `u_in` nor `din_core` has spans),
        // net span fallback on `lut_f`, and cell span on `u_dst`.
        let s_pad = nl.provenance.parse_yosys_src("src/top.v:5.1-5.12")[0];
        let s_net = nl.provenance.parse_yosys_src("src/alu.v:42.5-42.30")[0];
        let s_dst = nl.provenance.parse_yosys_src("src/reg.v:25.1-25.20")[0];
        nl.provenance.attach_net_span(din, s_pad);
        nl.provenance.attach_net_span(lut_f, s_net);
        nl.provenance.attach_cell_span(d1, s_dst);

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_input_delay -clock clk -max 1.0 [get_ports din]\n\
             set_input_delay -clock clk -min -1.0 [get_ports din]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();

        for path in [&det.details.setup_paths[0], &det.details.hold_paths[0]] {
            assert_eq!(path.stages.len(), 3);
            assert_eq!(path.stages[0].cell_name, "u_in");
            assert_eq!(path.stages[0].sources[0].to_string(), "src/top.v:5:1");
            assert_eq!(path.stages[1].cell_name, "u_alu");
            assert_eq!(path.stages[1].sources[0].to_string(), "src/alu.v:42:5");
            assert_eq!(path.stages[2].cell_name, "u_dst");
            assert_eq!(path.stages[2].sources[0].to_string(), "src/reg.v:25:1");
            assert_eq!(path.endpoint_sources[0].span_id, s_dst);
        }
    }

    #[test]
    fn single_corner_io_delay_does_not_fabricate_missing_corner() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("single_corner");
        let clk = nl.add_net("clk");
        let din = nl.add_net("din");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "din".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(din)],
        });
        let d0 = nl.add_cell("u_d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "D", PortDir::Input, din).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_input_delay -clock clk -max 2.0 [get_ports din]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        assert_eq!(det.report.wns_ps, 8_000);
        assert!(det.details.sink_hold_slack_ps.is_empty());
        assert!(det.details.hold_paths.is_empty());
        assert_eq!(det.details.hold_wns_ps, 0);
    }

    #[test]
    fn incremental_constraint_only_edit_matches_full_detailed() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("inc_sdc");
        let clk = nl.add_net("clk");
        let q = nl.add_net("q");
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc1 = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let sdc2 = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_multicycle_path -setup 2 -from [get_cells d0] -to [get_cells d1]\n",
        )
        .unwrap();

        let mut sta = StaEngine::default();
        let _ = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc1, 4)
            .unwrap();
        let inc = sta
            .incremental_update_detailed(&db, &arch, &packed, &pr, &sdc2, &[], 4)
            .unwrap();
        let mut fresh = StaEngine::default();
        let full = fresh
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc2, 4)
            .unwrap();
        assert_eq!(inc, full);
        assert_eq!(inc.report.wns_ps, 19_800);
        assert_eq!(inc.details.hold_wns_ps, 160 - 10_000);
    }

    #[test]
    fn rational_edge_overflow_fails_closed() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("rat_ovf");
        let c0 = nl.add_net("c0");
        let _c1 = nl.add_net("c1");
        let _c2 = nl.add_net("c2");
        let _c3 = nl.add_net("c3");
        let c4 = nl.add_net("c4");
        let q = nl.add_net("q");
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, c0).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, c4).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 -name c0 c0\n\
             create_generated_clock -name c1 -source c0 -multiply_by 4294967291 c1\n\
             create_generated_clock -name c2 -source c1 -multiply_by 4294967291 c2\n\
             create_generated_clock -name c3 -source c2 -multiply_by 4294967291 c3\n\
             create_generated_clock -name c4 -source c3 -multiply_by 4294967291 c4\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc),
            Err(StaError::InvalidClock(_))
        ));
    }

    #[test]
    fn hold_only_input_does_not_suppress_fallback_setup_path_or_criticality() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("hold_only_reconv");
        let clk = nl.add_net("clk");
        let unclk = nl.add_net("unclk");
        let din = nl.add_net("din");
        let q_unclk = nl.add_net("q_unclk");
        let merged = nl.add_net("merged");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "din".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(din)],
        });
        let d_unclk = nl.add_cell("d_unclk", "DFF");
        let lut = nl.add_cell("lut", "LUT4");
        let d_cap = nl.add_cell("d_cap", "DFF");
        nl.connect(d_unclk, "CLK", PortDir::Input, unclk).unwrap();
        nl.connect(d_unclk, "Q", PortDir::Output, q_unclk).unwrap();
        nl.connect(lut, "I0", PortDir::Input, din).unwrap();
        nl.connect(lut, "I1", PortDir::Input, q_unclk).unwrap();
        nl.connect(lut, "F", PortDir::Output, merged).unwrap();
        nl.connect(d_cap, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_cap, "D", PortDir::Input, merged).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 1.0 clk\n\
             set_input_delay -clock clk -min -0.5 [get_ports din]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        // Fallback setup path from unclocked register must stay consistent across WNS, paths, and criticality.
        assert_eq!(det.report.wns_ps, 1000 - (200 + 350));
        assert_eq!(det.details.setup_paths.len(), 1);
        assert_eq!(
            det.report.sink_criticality.get(&(d_cap, "D".into())),
            Some(&1000)
        );
        // Hold check from `-min` input still fires independently.
        assert_eq!(det.details.hold_wns_ps, -500 + 280);
    }

    #[test]
    fn ambiguous_bare_exception_selector_between_distinct_port_and_net_fails_closed() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("ambig_bare");
        let clk = nl.add_net("clk");
        let alias_net = nl.add_net("$port_foo");
        let other_net = nl.add_net("foo");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "foo".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(alias_net)],
        });
        let d0 = nl.add_cell("d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "D", PortDir::Input, other_net).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_false_path -from foo\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        assert!(matches!(
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc),
            Err(StaError::UnmatchedConstraint(_))
        ));
    }

    #[test]
    fn aliased_output_delay_corners_merge_without_dropping() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("aliased_out");
        let clk = nl.add_net("clk");
        let core_led = nl.add_net("core_led");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "led".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(core_led)],
        });
        let d0 = nl.add_cell("d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, core_led).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 1.0 clk\n\
             set_output_delay -clock clk -max 0.9 [get_ports led]\n\
             set_output_delay -clock clk -min -0.5 [get_nets core_led]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
            .unwrap();
        // Both setup (-100 ps) and hold (160 - 500 = -340 ps) must be present.
        assert_eq!(det.report.wns_ps, -100);
        assert_eq!(det.details.hold_wns_ps, -340);
        assert_eq!(det.details.hold_tns_ps, -340);
    }

    #[test]
    fn wide_i64_hold_tns_is_not_prematurely_clamped_to_i32() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("wide_tns");
        let clk = nl.add_net("clk");
        let q = nl.add_net("q");
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_multicycle_path -setup 300001 -from [get_cells d0] -to [get_cells d1]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
            .unwrap();
        // 160 - 300_000 * 10_000 = -2_999_999_840 ps (exceeds i32::MIN).
        assert_eq!(det.details.hold_tns_ps, 160 - 3_000_000_000i64);
    }

    #[test]
    fn fallback_clocked_io_path_keeps_criticality_despite_unrelated_unclocked_regs() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("fallback_crit");
        let clk = nl.add_net("clk");
        let unclk = nl.add_net("unclk");
        let din = nl.add_net("din");
        let q_unclk = nl.add_net("q_unclk");

        // Unrelated unclocked reg-to-reg path (sets `has_reg_paths = true`).
        let u0 = nl.add_cell("u0", "DFF");
        let u1 = nl.add_cell("u1", "DFF");
        nl.connect(u0, "CLK", PortDir::Input, unclk).unwrap();
        nl.connect(u0, "Q", PortDir::Output, q_unclk).unwrap();
        nl.connect(u1, "CLK", PortDir::Input, unclk).unwrap();
        nl.connect(u1, "D", PortDir::Input, q_unclk).unwrap();

        // Unconstrained input feeding a clocked register (the only clocked setup path).
        let d_cap = nl.add_cell("d_cap", "DFF");
        nl.connect(d_cap, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_cap, "D", PortDir::Input, din).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        assert_eq!(det.report.wns_ps, 1000);
        assert_eq!(det.details.setup_paths.len(), 1);
        assert_eq!(
            det.report.sink_criticality.get(&(d_cap, "D".into())),
            Some(&1000)
        );
    }

    #[test]
    fn same_name_get_ports_and_get_nets_io_delay_corners_merge_cleanly() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("same_name_alias");
        let clk = nl.add_net("clk");
        let led = nl.add_net("led");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "led".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(led)],
        });
        let d0 = nl.add_cell("d0", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, led).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 1.0 clk\n\
             set_output_delay -clock clk -max 0.9 [get_ports led]\n\
             set_output_delay -clock clk -min -0.5 [get_nets led]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
            .unwrap();
        assert_eq!(det.report.wns_ps, -100);
        assert_eq!(det.details.hold_wns_ps, -340);
        assert_eq!(det.details.hold_tns_ps, -340);
    }

    #[test]
    fn same_name_port_and_net_on_distinct_nets_keep_independent_io_delays() {
        let db = ChipDb::mock_grid(2, 2);
        let arch = MockArch;
        let mut nl = Netlist::new("distinct_same_name");
        let clk_a = nl.add_net("clk_a");
        let clk_b = nl.add_net("clk_b");
        let port_alias_net = nl.add_net("$port_led");
        let raw_led_net = nl.add_net("led");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "led".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(port_alias_net)],
        });
        let d_a = nl.add_cell("d_a", "DFF");
        let d_b = nl.add_cell("d_b", "DFF");
        nl.connect(d_a, "CLK", PortDir::Input, clk_a).unwrap();
        nl.connect(d_a, "Q", PortDir::Output, port_alias_net)
            .unwrap();
        nl.connect(d_b, "CLK", PortDir::Input, clk_b).unwrap();
        nl.connect(d_b, "Q", PortDir::Output, raw_led_net).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        // Both use the bare spelling `led` with different clocks and both `-max`,
        // but `[get_ports led]` resolves to `$port_led` while `[get_nets led]` resolves to `led`.
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 1.0 clk_a\n\
             create_clock -period 2.0 clk_b\n\
             set_output_delay -clock clk_a -max 0.9 [get_ports led]\n\
             set_output_delay -clock clk_b -max 1.95 [get_nets led]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 4)
            .unwrap();
        // port `$port_led`: 1000 - 900 - 200 = -100 ps
        // net `led`:        2000 - 1950 - 200 = -150 ps
        assert_eq!(det.report.wns_ps, -150);
        assert_eq!(det.details.setup_paths.len(), 2);
    }

    #[test]
    fn i64_max_required_time_propagates_backward_criticality() {
        struct ZeroCombArch;
        impl Arch for ZeroCombArch {
            fn name(&self) -> &str {
                "zero-comb"
            }
            fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                MockArch.is_timing_endpoint(netlist, cell)
            }
            fn is_clock_port(&self, cell_kind: &str, port: &str) -> bool {
                MockArch.is_clock_port(cell_kind, port)
            }
            fn cell_delay(&self, cell_kind: &str, _in_port: &str, _out_port: &str) -> DelayPair {
                if cell_kind == "LUT4" {
                    DelayPair::default()
                } else {
                    MockArch.cell_delay(cell_kind, _in_port, _out_port)
                }
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                MockArch.bel_accepts_cell(bel_kind, cell_kind)
            }
        }

        let db = ChipDb::mock_grid(2, 2);
        let arch = ZeroCombArch;
        let mut nl = Netlist::new("i64_max_req");
        let _clk_in = nl.add_net("clk_in");
        let clk_gen = nl.add_net("clk_gen");
        let q = nl.add_net("q");
        let dout = nl.add_net("dout");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "dout".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(dout)],
        });
        let d0 = nl.add_cell("d0", "DFF");
        let lut = nl.add_cell("lut", "LUT4");
        nl.connect(d0, "CLK", PortDir::Input, clk_gen).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(lut, "I0", PortDir::Input, q).unwrap();
        nl.connect(lut, "F", PortDir::Output, dout).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        // 2_147_483_647 ps * 2 = 4_294_967_294 ps generated clock.
        // Setup multiplier 2_147_483_649 -> setup edge = i64::MAX - 1.
        // Output delay -0.001 ns (-1 ps) -> req_setup = i64::MAX!
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 2147483.647 -name base clk_in\n\
             create_generated_clock -name slow -source clk_in -divide_by 2 clk_gen\n\
             set_output_delay -clock slow -max -0.001 [get_ports dout]\n\
             set_multicycle_path -setup 2147483649 -from [get_clocks slow] -to [get_ports dout]\n",
        )
        .unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 2)
            .unwrap();
        assert_eq!(det.details.setup_paths.len(), 1);
        assert_eq!(
            det.report.sink_criticality.get(&(lut, "I0".into())),
            Some(&1000)
        );
    }

    #[test]
    fn async_read_ram_times_rad_to_do_and_write_captures_without_rad_capture() {
        struct AsyncRamArch;
        impl Arch for AsyncRamArch {
            fn name(&self) -> &str {
                "async_ram"
            }
            fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
                matches!(netlist.interner.resolve(cell.kind), "DFF" | "RAM16SDP4")
            }
            fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
                port == "CLK"
            }
            fn is_comb_input_on_endpoint(&self, cell_kind: &str, port: &str) -> bool {
                cell_kind == "RAM16SDP4" && port.starts_with("RAD")
            }
            fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
                if cell_kind == "DFF" && port == "D"
                    || cell_kind == "RAM16SDP4" && matches!(port, "DI0" | "WAD0" | "WRE")
                {
                    DelayPs(150)
                } else {
                    DelayPs(0)
                }
            }
            fn cell_delay(&self, cell_kind: &str, in_port: &str, _out_port: &str) -> DelayPair {
                match (cell_kind, in_port) {
                    ("DFF", _) => DelayPair::uniform(300),
                    ("RAM16SDP4", "CLK") => DelayPair::uniform(500),
                    ("RAM16SDP4", p) if p.starts_with("RAD") => DelayPair::uniform(400),
                    _ => DelayPair::uniform(100),
                }
            }
            fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
                MockArch.bel_accepts_cell(bel_kind, cell_kind)
            }
        }

        let db = ChipDb::mock_grid(2, 2);
        let arch = AsyncRamArch;
        let mut nl = Netlist::new("ram16_sta");
        let clk = nl.add_net("clk");
        let addr_q = nl.add_net("addr_q");
        let ram_do = nl.add_net("ram_do");
        let data_q = nl.add_net("data_q");

        let addr_ff = nl.add_cell("addr_ff", "DFF");
        let ram = nl.add_cell("u_ram", "RAM16SDP4");
        let data_ff = nl.add_cell("data_ff", "DFF");

        nl.connect(addr_ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(addr_ff, "Q", PortDir::Output, addr_q).unwrap();

        nl.connect(ram, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(ram, "RAD0_0", PortDir::Input, addr_q).unwrap();
        nl.connect(ram, "DI0", PortDir::Input, data_q).unwrap();
        nl.connect(ram, "DO0", PortDir::Output, ram_do).unwrap();

        nl.connect(data_ff, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(data_ff, "D", PortDir::Input, ram_do).unwrap();
        nl.connect(data_ff, "Q", PortDir::Output, data_q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk\n").unwrap();
        let mut sta = StaEngine::default();
        let det = sta
            .full_analyze_detailed(&db, &arch, &packed, &pr, &sdc, 8)
            .unwrap();

        // RAD0_0 must NOT be a capture endpoint (neither setup nor hold).
        assert!(
            det.details
                .setup_paths
                .iter()
                .chain(&det.details.hold_paths)
                .all(|p| !p.endpoint_name.contains("RAD")),
            "RAM16SDP4 RAD must not be a capture endpoint: setup={:?}, hold={:?}",
            det.details.setup_paths,
            det.details.hold_paths
        );
        // Full path addr_ff.Q (300) -> u_ram.RAD0_0->DO0 (400) -> data_ff.D (setup 150) = 850 ps.
        // Slack = 10000 - 850 = 9150 ps (beats CLK->DO0 = 500 + 150 = 650 ps).
        let read_path = det
            .details
            .setup_paths
            .iter()
            .find(|p| p.endpoint_name == "data_ff/D")
            .expect("data_ff/D capture path");
        assert!(
            read_path
                .stages
                .first()
                .is_some_and(|s| s.cell_name == "addr_ff"),
            "expected addr_ff startpoint, got {:?}",
            read_path.stages
        );
        assert_eq!(read_path.arrival_ps, 700);
        assert_eq!(read_path.slack_ps, 9150);

        // Write-side DI0 IS a capture endpoint with 150 ps setup (300 + 150 = 450 -> slack 9550).
        let write_path = det
            .details
            .setup_paths
            .iter()
            .find(|p| p.endpoint_name == "u_ram/DI0")
            .expect("u_ram/DI0 write capture path");
        assert!(
            write_path
                .stages
                .first()
                .is_some_and(|s| s.cell_name == "data_ff"),
            "expected data_ff startpoint, got {:?}",
            write_path.stages
        );
        assert_eq!(write_path.slack_ps, 9550);
    }

    #[test]
    fn deterministic_fuzz_incremental_sta_matches_full_analyze() {
        let db = ChipDb::mock_grid(8, 8);
        let arch = MockArch;
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();

        let mut rng: u64 = 0x51a0_0f00_d123_4567;
        let next_u64 = |s: &mut u64| -> u64 {
            *s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            *s
        };

        for seed in 0..25u32 {
            let mut nl = Netlist::new(format!("sta_fuzz_{seed}"));
            let clk = nl.add_net("clk");
            let n_launch = 2 + (next_u64(&mut rng) as usize % 3);
            let layers = 2 + (next_u64(&mut rng) as usize % 4);
            let width = 3 + (next_u64(&mut rng) as usize % 4);

            let mut avail_nets = Vec::new();
            for i in 0..n_launch {
                let ff = nl.add_cell(format!("src_{i}"), "DFF");
                let q = nl.add_net(format!("q_{i}"));
                nl.connect(ff, "CLK", PortDir::Input, clk).unwrap();
                nl.connect(ff, "Q", PortDir::Output, q).unwrap();
                avail_nets.push(q);
            }

            let mut lut_idx = 0usize;
            for _layer in 0..layers {
                let mut next_layer = Vec::new();
                for _w in 0..width {
                    let lut = nl.add_cell(format!("l_{lut_idx}"), "LUT4");
                    let out = nl.add_net(format!("n_{lut_idx}"));
                    lut_idx += 1;
                    let arity = 1 + (next_u64(&mut rng) as usize % 4);
                    let mut used = Vec::new();
                    for p in 0..arity {
                        let pick = avail_nets[next_u64(&mut rng) as usize % avail_nets.len()];
                        if !used.contains(&pick) {
                            used.push(pick);
                            nl.connect(lut, &format!("I{p}"), PortDir::Input, pick)
                                .unwrap();
                        }
                    }
                    nl.connect(lut, "F", PortDir::Output, out).unwrap();
                    next_layer.push(out);
                }
                avail_nets.extend(next_layer);
            }

            for i in 0..n_launch {
                let dst = nl.add_cell(format!("dst_{i}"), "DFF");
                let pick = avail_nets[next_u64(&mut rng) as usize % avail_nets.len()];
                nl.connect(dst, "CLK", PortDir::Input, clk).unwrap();
                nl.connect(dst, "D", PortDir::Input, pick).unwrap();
            }

            let packed = PackedDesign::from_netlist(nl);
            let mut pr = PlacedRouted::default();
            let all_pips: Vec<siloom_physdb::PipId> = (0..db.pips.len().min(64))
                .map(|i| siloom_physdb::PipId(i as u32))
                .collect();
            for net in &packed.netlist.nets {
                if net.id == clk {
                    continue;
                }
                let k = (next_u64(&mut rng) as usize) % 4;
                if k > 0 {
                    let mut pips = Vec::with_capacity(k);
                    for _ in 0..k {
                        pips.push(all_pips[next_u64(&mut rng) as usize % all_pips.len()]);
                    }
                    pr.net_pips.insert(net.id, pips);
                }
            }

            let mut sta = StaEngine::default();
            let _base = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

            // Apply 8 random single/multi-net route mutations and verify incremental == fresh full.
            let data_nets: Vec<NetId> = packed
                .netlist
                .nets
                .iter()
                .map(|n| n.id)
                .filter(|&id| id != clk)
                .collect();
            for m in 0..8usize {
                let mut dirty = Vec::new();
                let count = 1 + (next_u64(&mut rng) as usize % 3).min(data_nets.len());
                for _ in 0..count {
                    let nid = data_nets[next_u64(&mut rng) as usize % data_nets.len()];
                    let k = (next_u64(&mut rng) as usize) % 5;
                    if k == 0 {
                        pr.net_pips.remove(&nid);
                    } else {
                        let pips: Vec<siloom_physdb::PipId> = (0..k)
                            .map(|_| all_pips[next_u64(&mut rng) as usize % all_pips.len()])
                            .collect();
                        pr.net_pips.insert(nid, pips);
                    }
                    dirty.push(nid);
                }
                let inc = sta
                    .incremental_update(&db, &arch, &packed, &pr, &sdc, &dirty)
                    .unwrap();
                let mut fresh = StaEngine::default();
                let full = fresh.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
                assert_eq!(
                    inc, full,
                    "incremental STA diverged from fresh full_analyze on seed={seed} mut={m}"
                );
            }
        }
    }
}
