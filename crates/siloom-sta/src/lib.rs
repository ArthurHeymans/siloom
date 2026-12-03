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
        let net = &netlist.nets[net_id];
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
            for user in &netlist.nets[nid].users {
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
        for p in &netlist.cells[cid].ports {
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
                        existing.name, clk.name, netlist.nets[nid].hier_name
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
                    gen_clk.name, netlist.nets[tgt_n].hier_name
                )));
            }
            continue;
        }
        if !explicit_gen_targets.insert(tgt_n) && first_error.is_none() {
            first_error = Some(StaError::InvalidClock(format!(
                "multiple generated clocks target net `{}`",
                netlist.nets[tgt_n].hier_name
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
                let out_net_name = &netlist.nets[out_n].hier_name;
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
                netlist.cells[cid]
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
            .is_some_and(|cid| netlist.cells[cid].hier_name == *c),
        PathFilter::Pin {
            cell: cname,
            pin: pname,
        } => {
            pt.cell
                .is_some_and(|cid| netlist.cells[cid].hier_name == *cname)
                && pt.port == Some(pname.as_str())
        }
        PathFilter::Any(name) => {
            pt.clock_name == Some(name.as_str())
                || port_matches(name)
                || raw_net_matches(name)
                || pt
                    .cell
                    .is_some_and(|cid| netlist.cells[cid].hier_name == *name)
                || name.rsplit_once('/').is_some_and(|(cname, pname)| {
                    pt.cell
                        .is_some_and(|cid| netlist.cells[cid].hier_name == cname)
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
    source_entries: &[IoDelayEntry],
    idx: &NameIndex<'_>,
    clock_infos: &FxHashMap<String, ClockInfo>,
    is_input: bool,
) -> Result<Vec<ResolvedIoDelay>, StaError> {
    let kind_label = if is_input {
        "set_input_delay"
    } else {
        "set_output_delay"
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
        let input_delays = resolve_io_delays(&sdc.input_delay_entries, &idx, &clock_infos, true)?;
        let output_delays =
            resolve_io_delays(&sdc.output_delay_entries, &idx, &clock_infos, false)?;

        // Compute topological net order (combinational DAG).
        let n_nets = netlist.nets.len();
        let mut indeg = vec![0u32; n_nets];
        let mut net_succs: Vec<Vec<NetId>> = vec![Vec::new(); n_nets];
        for net in &netlist.nets {
            for u in &net.users {
                let ucell = &netlist.cells[u.cell];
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
            let io_users: Vec<(CellId, String)> = netlist.nets[pad_net]
                .users
                .iter()
                .filter_map(|u| {
                    let ucell = &netlist.cells[u.cell];
                    arch.is_io_endpoint(netlist, ucell)
                        .then(|| (u.cell, netlist.interner.resolve(u.port).to_owned()))
                })
                .collect();

            if !io_users.is_empty() {
                for (iob_id, in_port) in io_users {
                    let iob = &netlist.cells[iob_id];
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
            } else if let Some(drv) = &netlist.nets[pad_net].driver
                && arch.is_io_endpoint(netlist, &netlist.cells[drv.cell])
            {
                let iob = &netlist.cells[drv.cell];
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
            let net = &netlist.nets[nid];
            if let Some(drv) = &net.driver {
                let dcell = &netlist.cells[drv.cell];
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
                let port_name = netlist.nets[od.net].hier_name.clone();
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
            let net = &netlist.nets[nid];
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
                    let dcell = &netlist.cells[drv.cell];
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
            let c = &netlist.cells[cid];
            let kind = netlist.interner.resolve(c.kind).to_owned();
            (format!("{}/{pin}", c.hier_name), c.hier_name.clone(), kind)
        }
        _ => {
            let nname = netlist.nets[cand.endpoint_net].hier_name.clone();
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
        net_name: Some(netlist.nets[cand.endpoint_net].hier_name.clone()),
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
        let cur_net_name = netlist.nets[cur_net].hier_name.clone();
        match pred {
            PredArc::Startpoint {
                cell,
                out_port,
                io_net,
                delay_ps,
            } => {
                let (cname, ckind) = match *cell {
                    Some(cid) => {
                        let c = &netlist.cells[cid];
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
                let c = &netlist.cells[*cell];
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
mod tests;
