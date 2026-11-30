//! Shared incremental Static Timing Analysis (STA) engine:
//! - Sink-specific driver-to-sink delays along each net's routed tree.
//! - Real clock-target-to-net binding (separating clock `name` from `target`).
//! - Architecture-driven endpoint & clock-port semantics.
//! - Fail-closed combinational loop detection & explicit SDC subset.

use rustc_hash::{FxHashMap, FxHashSet};
use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_physdb::{Arch, DelayPair, DelayPs, DeviceView, PackedDesign, PlacedRouted, WireId};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use thiserror::Error;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClockConstraint {
    pub name: String,
    pub target: String,
    pub period_ps: i32,
}

/// Explicitly supported Gate-0/Gate-1 SDC subset.
#[derive(Debug, Default, Clone, Serialize, Deserialize)]
pub struct SdcConstraints {
    pub clocks: BTreeMap<String, ClockConstraint>,
    pub input_delays_ps: BTreeMap<String, DelayPair>,
    pub output_delays_ps: BTreeMap<String, DelayPair>,
}

#[derive(Debug, Error)]
pub enum SdcError {
    #[error("unsupported SDC command `{0}` (failing loudly per contract)")]
    UnsupportedCommand(String),
    #[error("malformed SDC line: `{0}`")]
    Malformed(String),
    #[error("invalid clock period `{0}` ns (must be finite and > 0)")]
    InvalidPeriod(f64),
}

#[derive(Debug, Error)]
pub enum StaError {
    #[error("combinational loop detected involving net {0:?}")]
    CombinationalLoop(NetId),
    #[error("missing placement for cell {0:?}")]
    UnplacedCell(CellId),
    #[error("missing BEL pin `{pin}` on cell {cell:?}")]
    MissingBelPin { cell: CellId, pin: String },
}

impl SdcConstraints {
    /// Parse the supported SDC subset (`create_clock -period <ns> [-name <n>] <target>`).
    /// Fails loudly on any unsupported command or invalid period.
    pub fn parse_subset(src: &str) -> Result<Self, SdcError> {
        let mut out = Self::default();
        for raw in src.lines() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            match toks[0] {
                "create_clock" => {
                    let mut period_ns: Option<f64> = None;
                    let mut name: Option<String> = None;
                    let mut target: Option<String> = None;
                    let mut i = 1;
                    while i < toks.len() {
                        match toks[i] {
                            "-period" => {
                                i += 1;
                                let v = toks
                                    .get(i)
                                    .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                                let parsed: f64 = v
                                    .parse()
                                    .map_err(|_| SdcError::Malformed(line.to_owned()))?;
                                if !parsed.is_finite() || parsed <= 0.0 {
                                    return Err(SdcError::InvalidPeriod(parsed));
                                }
                                period_ns = Some(parsed);
                            }
                            "-name" => {
                                i += 1;
                                let v = toks
                                    .get(i)
                                    .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                                name = Some((*v).to_owned());
                            }
                            other if other.starts_with('-') => {
                                return Err(SdcError::UnsupportedCommand(format!(
                                    "create_clock {other}"
                                )));
                            }
                            other if other.starts_with('[') => {
                                if target.is_some() {
                                    return Err(SdcError::Malformed(line.to_owned()));
                                }
                                let mut expr = other.to_owned();
                                while !expr.ends_with(']') {
                                    i += 1;
                                    let next = toks
                                        .get(i)
                                        .ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                                    expr.push(' ');
                                    expr.push_str(next);
                                }
                                let inner = expr
                                    .strip_prefix('[')
                                    .and_then(|s| s.strip_suffix(']'))
                                    .unwrap_or("")
                                    .trim();
                                let parts: Vec<&str> = inner.split_whitespace().collect();
                                if parts.len() != 2
                                    || !matches!(parts[0], "get_nets" | "get_ports" | "get_pins")
                                {
                                    return Err(SdcError::Malformed(line.to_owned()));
                                }
                                let clean = parts[1].trim_matches(|c| matches!(c, '{' | '}' | '"'));
                                if clean.is_empty() {
                                    return Err(SdcError::Malformed(line.to_owned()));
                                }
                                target = Some(clean.to_owned());
                            }
                            other => {
                                if target.is_some() {
                                    return Err(SdcError::Malformed(line.to_owned()));
                                }
                                let clean = other.trim_matches(|c| matches!(c, '{' | '}' | '"'));
                                if clean.is_empty() {
                                    return Err(SdcError::Malformed(line.to_owned()));
                                }
                                target = Some(clean.to_owned());
                            }
                        }
                        i += 1;
                    }
                    let period_ps =
                        (period_ns.ok_or_else(|| SdcError::Malformed(line.to_owned()))? * 1000.0)
                            .round() as i32;
                    let tgt = target.ok_or_else(|| SdcError::Malformed(line.to_owned()))?;
                    let clk_name = name.unwrap_or_else(|| tgt.clone());
                    out.clocks.insert(
                        clk_name.clone(),
                        ClockConstraint {
                            name: clk_name,
                            target: tgt,
                            period_ps,
                        },
                    );
                }
                other => return Err(SdcError::UnsupportedCommand(other.to_owned())),
            }
        }
        Ok(out)
    }
}

/// Sink pin key: `(cell, logical_port_name)`.
pub type SinkPinKey = (CellId, String);

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct TimingReport {
    /// Worst Negative Slack (setup) across constrained endpoints, in picoseconds.
    pub wns_ps: i32,
    /// Worst Hold Slack, in picoseconds.
    pub whs_ps: i32,
    /// Estimated Fmax in MHz (reg-to-reg worst clock domain when sequential
    /// paths exist, otherwise overall worst path).
    pub fmax_mhz: u32,
    /// Reg-to-reg Fmax in MHz excluding primary I/O endpoints (0 if no reg-to-reg paths).
    pub reg_to_reg_fmax_mhz: u32,
    /// Worst reg-to-reg path delay in picoseconds (0 if no reg-to-reg paths).
    pub worst_reg_period_ps: i32,
    /// Number of data capture endpoints lacking a matching clock constraint.
    pub unconstrained_endpoints: usize,
    /// SDC clock targets that matched no net in the netlist.
    pub unmatched_clocks: Vec<String>,
    /// Derived / generated clocks propagated through clock-generating cells (`name -> period_ps`).
    #[serde(default)]
    pub derived_clocks: BTreeMap<String, i32>,
    /// Arrival time at each net's driver pin (max corner, ps).
    pub driver_arrival_max: BTreeMap<NetId, DelayPs>,
    /// Arrival time at each sink pin (max corner, ps) including sink-specific route delay.
    pub sink_arrival_max: BTreeMap<SinkPinKey, DelayPs>,
    /// Arrival time at each sink pin (min corner, ps).
    pub sink_arrival_min: BTreeMap<SinkPinKey, DelayPs>,
    /// Setup slack at each sink pin (ps), computed via backward required-time propagation.
    pub sink_slack_ps: BTreeMap<SinkPinKey, i32>,
    /// Fixed-point timing criticality (`0..=1000`, 1000 = most critical) per sink pin.
    pub sink_criticality: BTreeMap<SinkPinKey, u32>,
    /// Fixed-point timing criticality (`0..=1000`) per net (max over its sinks).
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

/// Reference STA engine computing sink-specific routed-tree delays and
/// supporting incremental dirty-cone updates (both delay increases & decreases).
#[derive(Debug, Default)]
pub struct StaEngine {
    driver_arrival_max: BTreeMap<NetId, DelayPs>,
    driver_arrival_min: BTreeMap<NetId, DelayPs>,
    sink_arrival_max: BTreeMap<SinkPinKey, DelayPs>,
    sink_arrival_min: BTreeMap<SinkPinKey, DelayPs>,
}

impl StaEngine {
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
                        min: DelayPs(cur.min.0 + pd.min.0),
                        max: DelayPs(cur.max.0 + pd.max.0),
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

        if arch.is_timing_endpoint(netlist, cell) {
            return arch.cell_delay(kind, "CLK", out_port);
        }

        let mut best_max = 0i32;
        let mut best_min = i32::MAX;
        let mut has_input = false;
        for p in &cell.ports {
            if p.dir == PortDir::Input
                && let Signal::Net(_) = p.signal
            {
                has_input = true;
                let in_port = netlist.interner.resolve(p.port);
                let key = (cell.id, in_port.to_owned());
                let in_max = self.sink_arrival_max.get(&key).map_or(0, |d| d.0);
                let in_min = self.sink_arrival_min.get(&key).map_or(0, |d| d.0);
                let cd = arch.cell_delay(kind, in_port, out_port);
                best_max = best_max.max(in_max + cd.max.0);
                best_min = best_min.min(in_min + cd.min.0);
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
}

type ResolvedClocks = (
    FxHashMap<NetId, (String, i32)>,
    Vec<String>,
    BTreeMap<String, i32>,
);

/// Resolve all SDC `create_clock` targets and propagate them through
/// architecture-declared clock buffers and generated-clock primitives (PLLs).
fn resolve_clocks_internal(
    arch: &dyn Arch,
    netlist: &Netlist,
    sdc: &SdcConstraints,
) -> ResolvedClocks {
    // Resolve each SDC clock target to its net in the netlist:
    // check top-level port names first (handles Yosys net aliases), then net hier_names.
    let mut net_name_to_id: FxHashMap<String, NetId> = FxHashMap::default();
    for n in &netlist.nets {
        net_name_to_id.insert(n.hier_name.clone(), n.id);
    }
    for tp in &netlist.top_ports {
        for (bit_idx, sig) in tp.bits.iter().enumerate() {
            if let Signal::Net(nid) = *sig {
                let pname = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                net_name_to_id.insert(pname, nid);
            }
        }
    }
    let mut net_to_clock: FxHashMap<NetId, (String, i32)> = FxHashMap::default();
    let mut unmatched_clocks = Vec::new();
    for clk in sdc.clocks.values() {
        if let Some(&nid) = net_name_to_id.get(clk.target.as_str()) {
            net_to_clock
                .entry(nid)
                .and_modify(|(name, p)| {
                    if clk.period_ps < *p {
                        *name = clk.name.clone();
                        *p = clk.period_ps;
                    }
                })
                .or_insert_with(|| (clk.name.clone(), clk.period_ps));
        } else {
            unmatched_clocks.push(clk.target.clone());
        }
    }

    // Propagate clock constraints through architecture-declared input/clock buffers
    // and clock-generating cells (e.g. PLLs / dividers) via BFS worklist:
    // - User SDC `create_clock` nets are never overwritten.
    // - Each non-SDC net is visited at most once, so chains of any length propagate
    //   completely regardless of cell order and cycles cannot shrink periods.
    let sdc_clock_nets: FxHashSet<NetId> = net_to_clock.keys().copied().collect();
    let mut derived_clocks: BTreeMap<String, i32> = BTreeMap::new();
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
    // Pre-index clock-propagating edges: input_net -> Vec<(out_net, mul, den, is_generated)>.
    let mut clk_edges: FxHashMap<NetId, Vec<(NetId, u64, u64, bool)>> = FxHashMap::default();
    for cell in &netlist.cells {
        let kind = netlist.interner.resolve(cell.kind);
        if let Some((in_name, out_name)) = arch.clock_buffer_ports(kind)
            && let (Some(in_n), Some(out_n)) =
                (find_port_net(cell, in_name), find_port_net(cell, out_name))
        {
            clk_edges
                .entry(in_n)
                .or_default()
                .push((out_n, 1, 1, false));
        }
        for (in_name, out_name, mul, den) in arch.generated_clocks(kind, &cell.params) {
            if mul == 0 || den == 0 {
                continue;
            }
            if let (Some(in_n), Some(out_n)) =
                (find_port_net(cell, in_name), find_port_net(cell, out_name))
            {
                clk_edges
                    .entry(in_n)
                    .or_default()
                    .push((out_n, mul, den, true));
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
        let Some((base_clk, per)) = net_to_clock.get(&in_n).cloned() else {
            continue;
        };
        if per <= 0 {
            continue;
        }
        let Some(edges) = clk_edges.get(&in_n) else {
            continue;
        };
        for &(out_n, mul, den, is_gen) in edges {
            // Never overwrite an explicit SDC clock root or revisit an already-expanded net.
            if sdc_clock_nets.contains(&out_n) || expanded.contains(&out_n) {
                continue;
            }
            let out_per = if is_gen {
                ((per as u128).saturating_mul(den as u128) / (mul as u128))
                    .clamp(1, i32::MAX as u128) as i32
            } else {
                per
            };
            let improves = net_to_clock
                .get(&out_n)
                .is_none_or(|(_, cur)| out_per < *cur);
            if improves {
                if is_gen {
                    let out_net_name = &netlist.nets[out_n.0 as usize].hier_name;
                    let derived_name = format!("{base_clk}->{out_net_name}");
                    net_to_clock.insert(out_n, (derived_name.clone(), out_per));
                    derived_clocks
                        .entry(derived_name)
                        .and_modify(|p| *p = (*p).min(out_per))
                        .or_insert(out_per);
                } else {
                    net_to_clock.insert(out_n, (base_clk.clone(), out_per));
                }
                worklist.push_back(out_n);
            }
        }
    }
    (net_to_clock, unmatched_clocks, derived_clocks)
}

/// Resolve per-clock-net periods (ps) from SDC constraints and architecture
/// clock buffers / generated clocks (e.g. PLLs), for multi-clock placement.
pub fn resolve_clock_periods(
    arch: &dyn Arch,
    netlist: &Netlist,
    sdc: &SdcConstraints,
) -> BTreeMap<NetId, i32> {
    let (net_to_clock, _, _) = resolve_clocks_internal(arch, netlist, sdc);
    net_to_clock
        .into_iter()
        .map(|(nid, (_, per))| (nid, per))
        .collect()
}

impl StaEngine {
    fn build_report(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
    ) -> TimingReport {
        let (net_to_clock, unmatched_clocks, derived_clocks) =
            resolve_clocks_internal(arch, netlist, sdc);

        // Compute topological net order (combinational DAG) and propagate whether
        // each net is launched from a register (non-I/O timing endpoint).
        let n_nets = netlist.nets.len();
        let mut indeg = vec![0u32; n_nets];
        let mut net_succs: Vec<Vec<NetId>> = vec![Vec::new(); n_nets];
        for net in &netlist.nets {
            for u in &net.users {
                let ucell = &netlist.cells[u.cell.0 as usize];
                if arch.is_timing_endpoint(netlist, ucell) {
                    continue;
                }
                for p in &ucell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(on) = p.signal
                    {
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

        // Propagate register-only maximum arrival forward along `topo_nets` so mixed
        // reg+IO combinational cones never pollute `worst_reg_period_ps` with I/O delay.
        let mut reg_drv_arr: Vec<Option<i32>> = vec![None; n_nets];
        for &nid in &topo_nets {
            let net = &netlist.nets[nid.0 as usize];
            let Some(drv) = &net.driver else {
                continue;
            };
            let dcell = &netlist.cells[drv.cell.0 as usize];
            let dkind = netlist.interner.resolve(dcell.kind);
            let out_port = netlist.interner.resolve(drv.port);
            if arch.is_timing_endpoint(netlist, dcell) {
                if !arch.is_io_endpoint(netlist, dcell) {
                    reg_drv_arr[nid.0 as usize] =
                        Some(arch.cell_delay(dkind, "CLK", out_port).max.0);
                }
                continue;
            }
            let mut best: Option<i32> = None;
            for p in &dcell.ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_nid) = p.signal
                    && let Some(in_reg_drv) = reg_drv_arr[in_nid.0 as usize]
                {
                    let in_port = netlist.interner.resolve(p.port);
                    let key = (dcell.id, in_port.to_owned());
                    let full_drv = self.driver_arrival_max.get(&in_nid).map_or(0, |d| d.0);
                    let full_sink = self.sink_arrival_max.get(&key).map_or(full_drv, |d| d.0);
                    let wire_d = (full_sink - full_drv).max(0);
                    let cd = arch.cell_delay(dkind, in_port, out_port).max.0;
                    let cand = in_reg_drv + wire_d + cd;
                    best = Some(best.map_or(cand, |b| b.max(cand)));
                }
            }
            reg_drv_arr[nid.0 as usize] = best;
        }

        let mut worst_path_max = 0i32;
        let mut worst_reg_max = 0i32;
        let mut worst_path_min = i32::MAX;
        let mut worst_reg_slack = i32::MAX;
        let mut worst_all_slack = i32::MAX;
        let mut unconstrained = 0usize;

        // Track endpoint required times for backward slack & criticality propagation.
        // `(key, cell_period, setup, is_reg_to_reg)`
        let mut endpoint_sinks: Vec<(SinkPinKey, Option<i32>, i32, bool)> = Vec::new();

        for cell in &netlist.cells {
            let kind = netlist.interner.resolve(cell.kind);
            if !arch.is_timing_endpoint(netlist, cell) {
                continue;
            }
            let is_io = arch.is_io_endpoint(netlist, cell);
            // Find the clock net connected to this endpoint cell (if any).
            let mut cell_clk_net: Option<NetId> = None;
            for p in &cell.ports {
                if p.dir == PortDir::Input {
                    let pname = netlist.interner.resolve(p.port);
                    if arch.is_clock_port(kind, pname)
                        && let Signal::Net(nid) = p.signal
                    {
                        cell_clk_net = Some(nid);
                        break;
                    }
                }
            }
            let cell_period = cell_clk_net.and_then(|nid| net_to_clock.get(&nid).map(|(_, p)| *p));

            for p in &cell.ports {
                if p.dir == PortDir::Input {
                    let pname = netlist.interner.resolve(p.port);
                    if arch.is_clock_port(kind, pname) {
                        continue;
                    }
                    if let Signal::Net(nid) = p.signal {
                        let key = (cell.id, pname.to_owned());
                        let arr_max = self.sink_arrival_max.get(&key).map_or(0, |d| d.0);
                        let arr_min = self.sink_arrival_min.get(&key).map_or(0, |d| d.0);
                        let setup = arch.setup_time(kind, pname).0;
                        let eff_max = arr_max + setup;
                        worst_path_max = worst_path_max.max(eff_max);
                        let mut is_reg_to_reg = false;
                        if !is_io && let Some(reg_drv) = reg_drv_arr[nid.0 as usize] {
                            let full_drv = self.driver_arrival_max.get(&nid).map_or(0, |d| d.0);
                            let wire_d = (arr_max - full_drv).max(0);
                            let reg_eff_max = reg_drv + wire_d + setup;
                            worst_reg_max = worst_reg_max.max(reg_eff_max);
                            is_reg_to_reg = true;
                            if let Some(period) = cell_period {
                                worst_reg_slack = worst_reg_slack.min(period - reg_eff_max);
                            }
                        }
                        worst_path_min = worst_path_min.min(arr_min);
                        if let Some(period) = cell_period {
                            worst_all_slack = worst_all_slack.min(period - eff_max);
                        } else {
                            unconstrained += 1;
                        }
                        endpoint_sinks.push((key, cell_period, setup, is_reg_to_reg));
                    }
                }
            }
        }

        if worst_path_min == i32::MAX {
            worst_path_min = 0;
        }
        let has_reg_paths = worst_reg_max > 0;
        let worst_slack = if worst_reg_slack != i32::MAX {
            worst_reg_slack
        } else {
            worst_all_slack
        };
        let wns_ps = if worst_slack == i32::MAX {
            0
        } else {
            worst_slack
        };
        let whs_ps = worst_path_min;
        let reg_to_reg_fmax_mhz = if worst_reg_max > 0 {
            (1_000_000i64 / worst_reg_max as i64) as u32
        } else {
            0
        };
        let fmax_mhz = if reg_to_reg_fmax_mhz > 0 {
            reg_to_reg_fmax_mhz
        } else if worst_path_max > 0 {
            (1_000_000i64 / worst_path_max as i64) as u32
        } else {
            0
        };

        // Single-pass exact reverse topological backward required-time propagation
        // (no sweep cap; handles arbitrarily deep combinational cones in O(V+E)).
        // When register-to-register paths exist, exclude unconstrained I/O-launched
        // paths from required-time seeding and slack calculation so `IOBUF -> DFF`
        // paths without `set_input_delay` never steal criticality from reg-to-reg paths.
        let ref_period = if has_reg_paths {
            worst_reg_max
        } else {
            worst_path_max.max(1)
        };
        let mut sink_req: BTreeMap<SinkPinKey, i32> = BTreeMap::new();
        for (key, cell_period, setup, is_reg_to_reg) in &endpoint_sinks {
            if has_reg_paths && !*is_reg_to_reg {
                continue;
            }
            let target = cell_period.unwrap_or(ref_period);
            let req = target - *setup;
            sink_req
                .entry(key.clone())
                .and_modify(|r| *r = (*r).min(req))
                .or_insert(req);
        }

        let mut reg_sink_arr: BTreeMap<SinkPinKey, i32> = BTreeMap::new();
        if has_reg_paths {
            for &nid in &topo_nets {
                let Some(reg_drv) = reg_drv_arr[nid.0 as usize] else {
                    continue;
                };
                let full_drv = self.driver_arrival_max.get(&nid).map_or(0, |d| d.0);
                for u in &netlist.nets[nid.0 as usize].users {
                    let pname = netlist.interner.resolve(u.port);
                    let key = (u.cell, pname.to_owned());
                    let full_sink = self.sink_arrival_max.get(&key).map_or(full_drv, |d| d.0);
                    let wire_d = (full_sink - full_drv).max(0);
                    reg_sink_arr.insert(key, reg_drv + wire_d);
                }
            }
        }

        for &nid in topo_nets.iter().rev() {
            let net = &netlist.nets[nid.0 as usize];
            let drv_arr = self.driver_arrival_max.get(&nid).map_or(0, |d| d.0);
            let mut best_req = i32::MAX;
            for u in &net.users {
                let pname = netlist.interner.resolve(u.port);
                let key = (u.cell, pname.to_owned());
                if let Some(&sreq) = sink_req.get(&key) {
                    let sarr = self.sink_arrival_max.get(&key).map_or(drv_arr, |d| d.0);
                    let wire_d = (sarr - drv_arr).max(0);
                    best_req = best_req.min(sreq - wire_d);
                }
            }
            if best_req < i32::MAX
                && let Some(drv) = &net.driver
            {
                let dcell = &netlist.cells[drv.cell.0 as usize];
                if !arch.is_timing_endpoint(netlist, dcell) {
                    let dkind = netlist.interner.resolve(dcell.kind);
                    let out_port = netlist.interner.resolve(drv.port);
                    for p in &dcell.ports {
                        if p.dir == PortDir::Input
                            && let Signal::Net(in_nid) = p.signal
                        {
                            if has_reg_paths && reg_drv_arr[in_nid.0 as usize].is_none() {
                                continue;
                            }
                            let in_port = netlist.interner.resolve(p.port);
                            let cd = arch.cell_delay(dkind, in_port, out_port).max.0;
                            let ireq = best_req - cd;
                            let ikey = (dcell.id, in_port.to_owned());
                            sink_req
                                .entry(ikey)
                                .and_modify(|r| *r = (*r).min(ireq))
                                .or_insert(ireq);
                        }
                    }
                }
            }
        }

        let mut sink_slack_ps: BTreeMap<SinkPinKey, i32> = BTreeMap::new();
        let mut sink_criticality: BTreeMap<SinkPinKey, u32> = BTreeMap::new();
        let mut min_all_slack = i32::MAX;
        for (key, &req) in &sink_req {
            let arr = if has_reg_paths {
                let Some(&ra) = reg_sink_arr.get(key) else {
                    continue;
                };
                ra
            } else {
                self.sink_arrival_max.get(key).map_or(0, |d| d.0)
            };
            let slack = req - arr;
            min_all_slack = min_all_slack.min(slack);
            sink_slack_ps.insert(key.clone(), slack);
        }
        // Compute slack floor across constrained endpoints only so unconstrained I/O
        // paths using synthetic `ref_period` never mask loosely constrained register paths.
        let min_constrained_slack = endpoint_sinks
            .iter()
            .filter_map(|(k, per, _, is_reg)| {
                if has_reg_paths && !*is_reg {
                    return None;
                }
                per.and_then(|_| sink_slack_ps.get(k).copied())
            })
            .min()
            .unwrap_or(min_all_slack);
        let slack_floor = if min_constrained_slack == i32::MAX {
            0i64
        } else {
            i64::from(min_constrained_slack)
        };
        let norm_span = i64::from(worst_reg_max.max(ref_period).max(1));
        for (key, &slack) in &sink_slack_ps {
            let rel_slack = i64::from(slack) - slack_floor;
            let crit = if rel_slack <= 0 {
                1000
            } else if rel_slack >= norm_span {
                0
            } else {
                (((norm_span - rel_slack) * 1000) / norm_span).clamp(0, 1000) as u32
            };
            sink_criticality.insert(key.clone(), crit);
        }

        let mut net_criticality: BTreeMap<NetId, u32> = BTreeMap::new();
        for net in &netlist.nets {
            let mut max_c = 0u32;
            for u in &net.users {
                let key = (u.cell, netlist.interner.resolve(u.port).to_owned());
                if let Some(&c) = sink_criticality.get(&key) {
                    max_c = max_c.max(c);
                }
            }
            if max_c > 0 {
                net_criticality.insert(net.id, max_c);
            }
        }

        TimingReport {
            wns_ps,
            whs_ps,
            fmax_mhz,
            reg_to_reg_fmax_mhz,
            worst_reg_period_ps: worst_reg_max,
            unconstrained_endpoints: unconstrained,
            unmatched_clocks,
            derived_clocks,
            driver_arrival_max: self.driver_arrival_max.clone(),
            sink_arrival_max: self.sink_arrival_max.clone(),
            sink_arrival_min: self.sink_arrival_min.clone(),
            sink_slack_ps,
            sink_criticality,
            net_criticality,
        }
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
        self.driver_arrival_max.clear();
        self.driver_arrival_min.clear();
        self.sink_arrival_max.clear();
        self.sink_arrival_min.clear();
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
        let netlist = &packed.netlist;

        let mut cone: BTreeSet<NetId> = BTreeSet::new();
        let mut bfs = VecDeque::new();
        for &n in dirty_nets {
            if cone.insert(n) {
                bfs.push_back(n);
            }
        }
        while let Some(nid) = bfs.pop_front() {
            for user in &netlist.nets[nid.0 as usize].users {
                let cell = &netlist.cells[user.cell.0 as usize];
                if arch.is_timing_endpoint(netlist, cell) {
                    continue;
                }
                for p in &cell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(out_net) = p.signal
                        && cone.insert(out_net)
                    {
                        bfs.push_back(out_net);
                    }
                }
            }
        }

        let mut indegree: BTreeMap<NetId, usize> = cone.iter().map(|&n| (n, 0)).collect();
        let mut edges: BTreeMap<NetId, Vec<NetId>> = BTreeMap::new();
        for &nid in &cone {
            for user in &netlist.nets[nid.0 as usize].users {
                let cell = &netlist.cells[user.cell.0 as usize];
                if arch.is_timing_endpoint(netlist, cell) {
                    continue;
                }
                for p in &cell.ports {
                    if p.dir == PortDir::Output
                        && let Signal::Net(out_net) = p.signal
                        && cone.contains(&out_net)
                    {
                        edges.entry(nid).or_default().push(out_net);
                        *indegree.get_mut(&out_net).unwrap() += 1;
                    }
                }
            }
        }

        let mut ready: VecDeque<NetId> = indegree
            .iter()
            .filter_map(|(&n, &deg)| (deg == 0).then_some(n))
            .collect();
        let mut topo = Vec::with_capacity(cone.len());
        while let Some(n) = ready.pop_front() {
            topo.push(n);
            if let Some(outs) = edges.get(&n) {
                for &o in outs {
                    let deg = indegree.get_mut(&o).unwrap();
                    *deg -= 1;
                    if *deg == 0 {
                        ready.push_back(o);
                    }
                }
            }
        }
        if topo.len() != cone.len() {
            let loop_net = indegree
                .into_iter()
                .find_map(|(n, deg)| (deg > 0).then_some(n))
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
                let key = (user.cell, lport.to_owned());
                self.sink_arrival_max
                    .insert(key.clone(), DelayPs(drv_d.max.0 + route_d.max.0));
                self.sink_arrival_min
                    .insert(key, DelayPs(drv_d.min.0 + route_d.min.0));
            }
        }

        Ok(self.build_report(arch, netlist, sdc))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_physdb::{ChipDb, MockArch};

    #[test]
    fn sdc_fails_loudly_on_unsupported_or_invalid_period() {
        assert!(matches!(
            SdcConstraints::parse_subset("set_multicycle_path 2 -from a -to b"),
            Err(SdcError::UnsupportedCommand(_))
        ));
        assert!(matches!(
            SdcConstraints::parse_subset("create_clock -period 0.0 clk"),
            Err(SdcError::InvalidPeriod(_))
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
        // Fast clock is 1000ps, DFF clk->q is 200ps -> slack on fast endpoint is 800ps.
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
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

        let arr_near = rep.sink_arrival_max[&(dff_near, "D".into())].0;
        let arr_far = rep.sink_arrival_max[&(dff_far, "D".into())].0;
        assert!(arr_far > arr_near);

        pr.net_pips.insert(n0, p_near);
        let inc_dec = sta
            .incremental_update(&db, &arch, &packed, &pr, &sdc, &[n0])
            .unwrap();
        let mut fresh = StaEngine::default();
        let full_dec = fresh.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        assert_eq!(inc_dec, full_dec);

        pr.net_pips.insert(n0, p_far);
        let inc_inc = sta
            .incremental_update(&db, &arch, &packed, &pr, &sdc, &[n0])
            .unwrap();
        let mut fresh2 = StaEngine::default();
        let full_inc = fresh2.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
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
        // 20ns input clock -> 2x PLL -> 10ns (10_000 ps) derived clock.
        let sdc =
            SdcConstraints::parse_subset("create_clock -period 20.0 -name sys clk_in").unwrap();
        let mut sta = StaEngine::default();
        let rep = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();

        assert!(rep.unmatched_clocks.is_empty());
        assert_eq!(rep.unconstrained_endpoints, 0);
        assert_eq!(rep.derived_clocks.get("sys->pll_out"), Some(&10_000));
        // DFF clk->q (200ps) + LUT4 (350ps) = 550ps; WNS = 10_000 - 550 = 9450ps.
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

        // Mark cycle cells as timing endpoints? No, keep them unconnected to combinational
        // data paths by only having them as non-endpoint? Wait: combinational loop detector
        // checks non-endpoint cells! Make them clock-only cycle via DFF? No, test zero_pll
        // and a self-feeding clock generator marked as timing endpoint so STA doesn't flag
        // combinational loop before clock propagation runs.
        let d0 = nl.add_cell("u_d0", "DFF");
        let d1 = nl.add_cell("u_d1", "DFF");
        let q = nl.add_net("q");
        nl.connect(d0, "CLK", PortDir::Input, z0).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, z1).unwrap();
        nl.connect(d1, "D", PortDir::Input, q).unwrap();

        // Cycle of two 2x clock generators: must terminate cleanly via pass/visited guard.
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
        // Zero mul/den must be ignored, leaving downstream DFF on z0/z1 unconstrained.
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
        assert_eq!(sdc.clocks["spi_clk"].target, "spi_clk_pin");
        assert_eq!(sdc.clocks["spi_clk"].period_ps, 14286);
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
        // Short failing path: 1 LUT
        nl.connect(l1, "I0", PortDir::Input, q0).unwrap();
        nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();
        nl.connect(d_short, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_short, "D", PortDir::Input, l1_out).unwrap();
        // Longer failing path: 2 LUTs
        nl.connect(l2, "I0", PortDir::Input, l1_out).unwrap();
        nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();
        nl.connect(d_long, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d_long, "D", PortDir::Input, l2_out).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        // Tight period (0.1 ns = 100 ps) so both paths have negative slack.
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

        // Long unconstrained I/O-launched path: IBUF -> 3 LUTs -> d_io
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

        // Short reg-to-reg path: d0 -> d1 (direct, 0 LUTs)
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, reg_q).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, reg_q).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        let pr = PlacedRouted::default();
        // Period 1.0 ns (1000 ps): reg-to-reg passes, 3-LUT I/O-launched path would fail if included.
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
}
