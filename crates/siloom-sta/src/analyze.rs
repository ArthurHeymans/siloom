//! Core multi-clock setup/hold static timing analysis engine.

use crate::clocks::{
    ClockInfo, NameIndex, are_clocks_async, clamp_i64_to_i32, div_ceil_i128, hold_edge_ps,
    resolve_clocks_internal, setup_edge_ps,
};
use crate::filters::{
    CaptureEndpoint, ClassKey, ClassNetArrival, LaunchKind, PathCandidate, PointRef, PredArc,
    ResolvedIoDelay, class_arrival_entry_mut, class_arrival_get, filter_list_matches,
    resolve_io_delays, validate_path_filter,
};
use crate::paths::{CheckKind, TimingCoverage, TimingDetails};
use crate::reconstruct::build_worst_paths;
use crate::sdc::{ExceptionKind, SdcConstraints};
use crate::{
    ClockDomainTiming, EndpointKey, PhysicalCache, Refresh, SinkPinKey, StaError, SymPinKey,
    TimingReport,
};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal, SymId};
use siloom_physdb::{Arch, ClockEdge, DelayPair};
use std::collections::{BTreeMap, VecDeque};

/// Cached topology, resolved clocks, SDC IO delays, and capture endpoints reused
/// across incremental timing updates on the same netlist and SDC.
#[derive(Debug)]
pub(crate) struct PreparedSta {
    topology_sig: u64,
    sdc: SdcConstraints,
    net_to_clock: FxHashMap<NetId, ClockInfo>,
    clock_infos: FxHashMap<String, ClockInfo>,
    unmatched_clocks: Vec<String>,
    derived_clocks: BTreeMap<String, i32>,
    input_delays: Vec<ResolvedIoDelay>,
    output_delays: Vec<ResolvedIoDelay>,
    pub(super) topology: Topology,
    captures: Vec<CaptureEndpoint>,
    sink_to_net: FxHashMap<SymPinKey, NetId>,
    propagation: Option<Propagation>,
}

/// Zero-allocation 64-bit FNV-1a fingerprint covering netlist connectivity,
/// hierarchical names, cell kinds, architecture timing/clock metadata,
/// endpoint parameters, and top-level ports so `PreparedSta` is never reused
/// across any same-size topological, rename, or architecture edit.
fn compute_topology_sig(arch: &dyn Arch, netlist: &Netlist) -> u64 {
    const FNV_OFFSET: u64 = 0xcbf29ce484222325;
    const FNV_PRIME: u64 = 0x100000001b3;
    let mut h = FNV_OFFSET;
    let mix_u64 = |h: &mut u64, v: u64| {
        *h ^= v;
        *h = h.wrapping_mul(FNV_PRIME);
    };
    let mix_bytes = |h: &mut u64, bytes: &[u8]| {
        for &b in bytes {
            *h ^= u64::from(b);
            *h = h.wrapping_mul(FNV_PRIME);
        }
    };

    mix_bytes(&mut h, arch.name().as_bytes());
    mix_u64(&mut h, 0xff);
    mix_u64(&mut h, netlist.cells.len() as u64);
    mix_u64(&mut h, netlist.nets.len() as u64);
    mix_u64(&mut h, netlist.top_ports.len() as u64);

    for cell in &netlist.cells {
        let kind = netlist.interner.resolve(cell.kind);
        let is_ep = arch.is_timing_endpoint(netlist, cell);
        let is_io = arch.is_io_endpoint(netlist, cell);
        mix_bytes(&mut h, cell.hier_name.as_bytes());
        mix_u64(&mut h, 0xff);
        mix_u64(&mut h, u64::from(cell.kind.0));
        mix_bytes(&mut h, kind.as_bytes());
        mix_u64(&mut h, 0xff);
        mix_u64(&mut h, (u64::from(is_ep) << 1) | u64::from(is_io));
        mix_u64(&mut h, u64::from(arch.is_constant_source(netlist, cell)));
        mix_u64(&mut h, u64::from(arch.is_register(netlist, cell)));
        if let Some((in_p, out_p)) = arch.clock_buffer_ports(kind) {
            mix_u64(&mut h, 1);
            mix_bytes(&mut h, in_p.as_bytes());
            mix_u64(&mut h, 0xff);
            mix_bytes(&mut h, out_p.as_bytes());
            mix_u64(&mut h, 0xff);
        } else {
            mix_u64(&mut h, 0);
        }
        let gen_clks = arch.generated_clocks(kind, &cell.params);
        mix_u64(&mut h, gen_clks.len() as u64);
        for (in_p, out_p, mul, den) in &gen_clks {
            mix_bytes(&mut h, in_p.as_bytes());
            mix_u64(&mut h, 0xff);
            mix_bytes(&mut h, out_p.as_bytes());
            mix_u64(&mut h, 0xff);
            mix_u64(&mut h, *mul);
            mix_u64(&mut h, *den);
        }
        mix_u64(&mut h, cell.ports.len() as u64);
        for p in &cell.ports {
            let pname = netlist.interner.resolve(p.port);
            mix_u64(&mut h, u64::from(p.port.0));
            mix_bytes(&mut h, pname.as_bytes());
            mix_u64(&mut h, 0xff);
            mix_u64(&mut h, p.dir as u64);
            match p.signal {
                Signal::Net(n) => mix_u64(&mut h, (u64::from(n.0) << 1) | 1),
                Signal::Const(c) => mix_u64(&mut h, (c as u64) << 1),
            }
            if is_ep {
                if p.dir == PortDir::Output {
                    mix_u64(
                        &mut h,
                        u64::from(arch.is_comb_output_on_endpoint(kind, pname)),
                    );
                }
                mix_u64(&mut h, u64::from(arch.setup_time(kind, pname).0 as u32));
                mix_u64(&mut h, u64::from(arch.hold_time(kind, pname).0 as u32));
                let is_clk = arch.is_clock_port(kind, pname);
                mix_u64(
                    &mut h,
                    (u64::from(is_clk) << 2)
                        | (u64::from(
                            is_clk && arch.clock_edge(netlist, cell, pname) == ClockEdge::Falling,
                        ) << 1)
                        | u64::from(arch.is_comb_input_on_endpoint(kind, pname)),
                );
                if let Some(cp) = arch.pin_clock_port(kind, pname) {
                    mix_u64(&mut h, 1);
                    mix_bytes(&mut h, cp.as_bytes());
                    mix_u64(&mut h, 0xff);
                } else {
                    mix_u64(&mut h, 0);
                }
                if p.dir != PortDir::Output {
                    for op in &cell.ports {
                        if op.dir == PortDir::Output {
                            let opname = netlist.interner.resolve(op.port);
                            mix_u64(
                                &mut h,
                                u64::from(arch.is_comb_arc_on_endpoint(kind, pname, opname)),
                            );
                        }
                    }
                }
                if is_io && p.dir == PortDir::Input {
                    for op in &cell.ports {
                        if op.dir != PortDir::Input {
                            let opname = netlist.interner.resolve(op.port);
                            let cd = arch.cell_delay(kind, pname, opname);
                            if let Some(arc) = arch.characterized_arc(kind, pname, opname) {
                                mix_u64(&mut h, 1);
                                mix_u64(
                                    &mut h,
                                    (u64::from(arc.min.0 as u32) << 32)
                                        | u64::from(arc.max.0 as u32),
                                );
                            } else {
                                mix_u64(&mut h, 0);
                            }
                            mix_u64(
                                &mut h,
                                (u64::from(cd.min.0 as u32) << 32) | u64::from(cd.max.0 as u32),
                            );
                        }
                    }
                    if let Some(pad) = arch.io_pad_port(kind) {
                        mix_bytes(&mut h, pad.as_bytes());
                        let pkg_cd = arch.cell_delay(kind, pname, pad);
                        mix_u64(
                            &mut h,
                            (u64::from(pkg_cd.min.0 as u32) << 32) | u64::from(pkg_cd.max.0 as u32),
                        );
                    }
                }
            }
        }
        // Hash params for endpoints and clock generators (e.g., PLL dividers, DFF_ENABLE).
        if is_ep || !gen_clks.is_empty() {
            mix_u64(&mut h, cell.params.len() as u64);
            for (k, v) in &cell.params {
                mix_bytes(&mut h, k.as_bytes());
                mix_u64(&mut h, 0xff);
                mix_bytes(&mut h, v.as_bytes());
                mix_u64(&mut h, 0xff);
            }
        }
    }

    for net in &netlist.nets {
        mix_bytes(&mut h, net.hier_name.as_bytes());
        mix_u64(&mut h, 0xff);
        mix_u64(&mut h, net.aliases.len() as u64);
        for alias in &net.aliases {
            mix_bytes(&mut h, alias.as_bytes());
            mix_u64(&mut h, 0xff);
        }
        mix_u64(&mut h, u64::from(net.is_clock));
        if let Some(ref drv) = net.driver {
            mix_u64(
                &mut h,
                (u64::from(drv.cell.0) << 32) | u64::from(drv.port.0),
            );
        } else {
            mix_u64(&mut h, u64::MAX);
        }
        mix_u64(&mut h, net.users.len() as u64);
    }

    for tp in &netlist.top_ports {
        mix_bytes(&mut h, tp.name.as_bytes());
        mix_u64(&mut h, 0xff);
        mix_u64(&mut h, tp.dir as u64);
        mix_u64(&mut h, tp.bits.len() as u64);
        // `get_ports` names bits by the HDL range.
        mix_u64(&mut h, tp.range.offset as u64);
        mix_u64(&mut h, u64::from(tp.range.upto));
        for &sig in &tp.bits {
            match sig {
                Signal::Net(n) => mix_u64(&mut h, (u64::from(n.0) << 1) | 1),
                Signal::Const(c) => mix_u64(&mut h, (c as u64) << 1),
            }
        }
    }
    h
}

impl PreparedSta {
    pub(super) fn matches(&self, arch: &dyn Arch, netlist: &Netlist, sdc: &SdcConstraints) -> bool {
        self.sdc == *sdc
            && self.topology_sig == compute_topology_sig(arch, netlist)
            && self
                .topology
                .arcs
                .iter()
                .all(|(arc, delays)| arc.delays(arch, netlist) == *delays)
    }

    pub(super) fn build(
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
    ) -> Result<Self, StaError> {
        let topology_sig = compute_topology_sig(arch, netlist);
        let idx = NameIndex::build(netlist, arch);
        let clk_res = resolve_clocks_internal(arch, netlist, sdc, &idx);
        if let Some(err) = clk_res.error {
            return Err(err);
        }
        let net_to_clock = clk_res.net_to_clock;
        let clock_infos = clk_res.clock_name_to_info;
        let unmatched_clocks = clk_res.unmatched_clocks;
        let derived_clocks = clk_res.derived_clocks;

        validate_sdc(netlist, sdc, &idx, &clock_infos, &net_to_clock)?;

        let input_delays = resolve_io_delays(&sdc.input_delay_entries, &idx, &clock_infos, true)?;
        let output_delays =
            resolve_io_delays(&sdc.output_delay_entries, &idx, &clock_infos, false)?;

        let topology = build_topology(arch, netlist)?;
        let captures =
            collect_capture_endpoints(arch, netlist, &input_delays, &output_delays, &net_to_clock);

        let mut sink_to_net = FxHashMap::default();
        for net in &netlist.nets {
            for u in &net.users {
                sink_to_net.insert((u.cell, u.port), net.id);
            }
        }

        Ok(Self {
            topology_sig,
            sdc: sdc.clone(),
            net_to_clock,
            clock_infos,
            unmatched_clocks,
            derived_clocks,
            input_delays,
            output_delays,
            topology,
            captures,
            sink_to_net,
            propagation: None,
        })
    }
}

fn validate_sdc(
    netlist: &Netlist,
    sdc: &SdcConstraints,
    idx: &NameIndex<'_>,
    clock_infos: &FxHashMap<String, ClockInfo>,
    net_to_clock: &FxHashMap<NetId, ClockInfo>,
) -> Result<(), StaError> {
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
    for clk_target in sdc.clock_latencies.keys() {
        let matched = clock_infos.contains_key(clk_target)
            || sdc.clocks.values().any(|c| &c.target == clk_target)
            || idx
                .resolve_typed_net(netlist, clk_target, crate::sdc::TargetKind::Any)
                .is_some_and(|nid| net_to_clock.contains_key(&nid));
        if !matched {
            return Err(StaError::UnmatchedConstraint(format!(
                "set_clock_latency references unknown clock `{clk_target}`"
            )));
        }
    }
    for clk_target in sdc.clock_uncertainties.keys() {
        if !clock_infos.contains_key(clk_target) {
            return Err(StaError::UnmatchedConstraint(format!(
                "set_clock_uncertainty references unknown clock `{clk_target}`"
            )));
        }
    }
    for exc in &sdc.exceptions {
        if let ExceptionKind::MulticycleSetup(0) = exc.kind {
            return Err(StaError::UnmatchedConstraint(
                "set_multicycle_path -setup requires multiplier >= 1".to_owned(),
            ));
        }
        for f in &exc.from {
            validate_path_filter(f, netlist, idx, clock_infos, net_to_clock)?;
        }
        for f in &exc.to {
            validate_path_filter(f, netlist, idx, clock_infos, net_to_clock)?;
        }
    }
    Ok(())
}

/// Two speed grades can share an architecture name and netlist. Check each
/// distinct arc once before reusing its delays. None means clock-to-output.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct CellArc {
    kind: SymId,
    input: Option<SymId>,
    output: SymId,
}

impl CellArc {
    fn delays(self, arch: &dyn Arch, nl: &Netlist) -> (DelayPair, Option<DelayPair>) {
        let kind = nl.interner.resolve(self.kind);
        let input = self.input.map_or("CLK", |p| nl.interner.resolve(p));
        let output = nl.interner.resolve(self.output);
        (
            arch.cell_delay(kind, input, output),
            arch.characterized_arc(kind, input, output),
        )
    }
}

#[derive(Debug)]
pub(super) struct Topology {
    pub(super) order: Vec<NetId>,
    pub(super) successors: Vec<Vec<NetId>>,
    arcs: FxHashMap<CellArc, (DelayPair, Option<DelayPair>)>,
    clock_inputs: Vec<bool>,
}

fn build_topology(arch: &dyn Arch, netlist: &Netlist) -> Result<Topology, StaError> {
    let n_nets = netlist.nets.len();
    let mut indeg = vec![0u32; n_nets];
    let mut net_succs: Vec<Vec<NetId>> = vec![Vec::new(); n_nets];
    let mut arcs = FxHashMap::default();
    let mut remember = |arc: CellArc| {
        arcs.entry(arc).or_insert_with(|| arc.delays(arch, netlist));
    };
    let mut clock_inputs = vec![false; n_nets];
    for net in &netlist.nets {
        if let Some(driver) = &net.driver {
            let cell = &netlist.cells[driver.cell];
            if arch.is_timing_endpoint(netlist, cell)
                && !arch.is_comb_output_on_endpoint(
                    netlist.interner.resolve(cell.kind),
                    netlist.interner.resolve(driver.port),
                )
            {
                remember(CellArc {
                    kind: cell.kind,
                    input: None,
                    output: driver.port,
                });
            }
        }
        for u in &net.users {
            let ucell = &netlist.cells[u.cell];
            let ukind = netlist.interner.resolve(ucell.kind);
            let uport = netlist.interner.resolve(u.port);
            let is_ep = arch.is_timing_endpoint(netlist, ucell);
            clock_inputs[net.id.0 as usize] |= arch.is_clock_port(ukind, uport);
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
                    remember(CellArc {
                        kind: ucell.kind,
                        input: Some(u.port),
                        output: p.port,
                    });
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
    Ok(Topology {
        order: topo_nets,
        successors: net_succs,
        arcs,
        clock_inputs,
    })
}

#[derive(Debug, Clone)]
struct PinClockBinding {
    info: Option<ClockInfo>,
    edge: ClockEdge,
    clock_pin_key: SymPinKey,
}

fn cell_pin_clock_binding(
    arch: &dyn Arch,
    netlist: &Netlist,
    net_to_clock: &FxHashMap<NetId, ClockInfo>,
    cell: &siloom_ir::Cell,
    pin_name: &str,
) -> Option<PinClockBinding> {
    let kind = netlist.interner.resolve(cell.kind);
    let preferred_clk = arch.pin_clock_port(kind, pin_name);
    let mut first_clk: Option<PinClockBinding> = None;
    for p in &cell.ports {
        if p.dir == PortDir::Input {
            let pname = netlist.interner.resolve(p.port);
            if arch.is_clock_port(kind, pname)
                && let Signal::Net(nid) = p.signal
            {
                let binding = PinClockBinding {
                    info: net_to_clock.get(&nid).cloned(),
                    edge: arch.clock_edge(netlist, cell, pname),
                    clock_pin_key: (cell.id, p.port),
                };
                if preferred_clk == Some(pname) {
                    return Some(binding);
                }
                if first_clk.is_none() {
                    first_clk = Some(binding);
                }
            }
        }
    }
    first_clk
}

#[derive(Debug)]
struct ForwardResult {
    track_paths: bool,
    class_keys: Vec<ClassKey>,
    net_arrivals: Vec<Vec<(usize, ClassNetArrival)>>,
    // A missing input denotes the implicit CLK used for clock-to-Q.
    estimated_timing_arcs: Vec<(CellId, Option<SymId>, SymId)>,
}

#[derive(Debug, PartialEq, Eq)]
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

#[derive(Clone, Copy)]
enum CheckEdge {
    Cycles(u32),
    Delay(i64),
}

impl CheckEdge {
    fn crossing(self) -> crate::CrossingCheck {
        match self {
            Self::Cycles(_) => crate::CrossingCheck::Timed,
            Self::Delay(_) => crate::CrossingCheck::AbsoluteDelay,
        }
    }
}

struct PathChecks {
    setup: CheckEdge,
    hold: Option<CheckEdge>,
    setup_rule: Option<usize>,
    hold_rule: Option<usize>,
}

struct CaptureEval {
    coverage: TimingCoverage,
    bus_skew: BTreeMap<usize, crate::BusSkew>,
    has_reg_paths: bool,
    has_constrained_setup_paths: bool,
    worst_path_max: i64,
    worst_reg_max: i64,
    worst_all_setup_slack: Option<i64>,
    wns_ps: i32,
    setup_tns_ps: i64,
    fixable_wns_ps: i32,
    same_clock_wns_ps: i32,
    same_clock_tns_ps: i64,
    clock_domains: BTreeMap<String, ClockDomainTiming>,
    hold_wns_ps: i32,
    hold_tns_ps: i64,
    sink_hold_slack_ps: BTreeMap<EndpointKey, i32>,
    unconstrained: usize,
    setup_candidates: Vec<PathCandidate>,
    hold_candidates: Vec<PathCandidate>,
    endpoint_seeds: Vec<EndpointReqSeed>,
}

/// The requirement keys include the launch class IDs from this forward pass.
#[derive(Debug)]
struct Propagation {
    forward: ForwardResult,
    required: RequiredTimes,
}

#[derive(Debug, Default)]
struct RequiredTimes {
    seeds: Vec<EndpointReqSeed>,
    implicit_period: Option<i64>,
    all: FxHashMap<(usize, SymPinKey), i64>,
    same_clock: FxHashMap<(usize, SymPinKey), i64>,
}

/// A driver input takes the minimum over *all* combinational outputs. Revisit
/// the whole cell, including siblings of the changed output, so that a looser
/// requirement can reveal a different limiting path.
fn upstream_cells(arch: &dyn Arch, netlist: &Netlist, cone: &[Refresh]) -> Vec<bool> {
    let mut dirty = vec![false; netlist.cells.len()];
    let mut stack = Vec::new();
    for (net, &work) in netlist.nets.iter().zip(cone) {
        if work == Refresh::Route
            && let Some(driver) = &net.driver
        {
            stack.push(driver.cell);
        }
    }
    while let Some(id) = stack.pop() {
        if std::mem::replace(&mut dirty[id.0 as usize], true) {
            continue;
        }
        let cell = &netlist.cells[id];
        let endpoint = arch.is_timing_endpoint(netlist, cell);
        for p in &cell.ports {
            if p.dir == PortDir::Input
                && let Signal::Net(net) = p.signal
                && let Some(driver) = &netlist.nets[net].driver
                && (!endpoint
                    || cell.ports.iter().any(|out| {
                        out.dir == PortDir::Output
                            && arch.is_comb_arc_on_endpoint(
                                netlist.interner.resolve(cell.kind),
                                netlist.interner.resolve(p.port),
                                netlist.interner.resolve(out.port),
                            )
                    }))
            {
                stack.push(driver.cell);
            }
        }
    }
    dirty
}

struct BackwardResult {
    required: RequiredTimes,
    sink_slack_ps: BTreeMap<SinkPinKey, i32>,
    sink_criticality: BTreeMap<SinkPinKey, u32>,
    net_criticality: BTreeMap<NetId, u32>,
}

impl PhysicalCache {
    pub(super) fn analyze_with_prep(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
        prep: &mut PreparedSta,
        cone: &[Refresh],
        detail_paths: Option<usize>,
    ) -> Result<(TimingReport, TimingDetails), StaError> {
        let max_paths = detail_paths.unwrap_or(0);
        let need_details = detail_paths.is_some();
        let track_paths = max_paths > 0;
        let exc_idx =
            (need_details || !sdc.exceptions.is_empty()).then(|| NameIndex::build(netlist, arch));

        // Clock routes affect launch and capture even across sequential cuts.
        let clock_changed = cone
            .iter()
            .zip(&prep.topology.clock_inputs)
            .any(|(&work, &clock)| clock && work == Refresh::Route);
        let previous = prep
            .propagation
            .take()
            .filter(|prev| !clock_changed && prev.forward.track_paths == track_paths);
        let (arrivals, requirements) = previous.map(|prev| (prev.forward, prev.required)).unzip();
        let fwd = self.forward_propagate(
            arch,
            netlist,
            sdc,
            prep,
            exc_idx.as_ref(),
            track_paths,
            arrivals.map(|prev| (prev, cone)),
        );
        let mut cap_eval = self.evaluate_captures(
            netlist,
            sdc,
            prep,
            exc_idx.as_ref(),
            &fwd,
            max_paths,
            need_details,
        )?;
        let bwd = self.propagate_backward_required(
            arch,
            netlist,
            prep,
            &fwd,
            &mut cap_eval,
            requirements.map(|prev| (prev, cone)),
        );

        let reg_to_reg_fmax_mhz = if cap_eval.worst_reg_max > 0 {
            (1_000_000i64 / cap_eval.worst_reg_max).clamp(0, i64::from(u32::MAX)) as u32
        } else {
            0
        };
        let fmax_mhz = if reg_to_reg_fmax_mhz > 0 {
            reg_to_reg_fmax_mhz
        } else if cap_eval.worst_path_max > 0 {
            (1_000_000i64 / cap_eval.worst_path_max).clamp(0, i64::from(u32::MAX)) as u32
        } else {
            0
        };

        let setup_paths = build_worst_paths(
            netlist,
            &fwd.class_keys,
            &fwd.net_arrivals,
            cap_eval.setup_candidates,
            max_paths,
        );
        let hold_paths = build_worst_paths(
            netlist,
            &fwd.class_keys,
            &fwd.net_arrivals,
            cap_eval.hold_candidates,
            max_paths,
        );

        let io_estimated_arcs = prep.captures.iter().filter(|c| c.io_arc_estimated).count();
        let mut arrivals: Vec<_> = self
            .sinks
            .iter()
            .map(|(&key, s)| (key, s.arrival))
            .collect();
        arrivals.sort_unstable_by_key(|&(key, _)| key);
        let report = TimingReport {
            wns_ps: cap_eval.wns_ps,
            fixable_wns_ps: cap_eval.fixable_wns_ps,
            same_clock_wns_ps: cap_eval.same_clock_wns_ps,
            same_clock_tns_ps: cap_eval.same_clock_tns_ps,
            whs_ps: cap_eval.hold_wns_ps,
            fmax_mhz,
            reg_to_reg_fmax_mhz,
            worst_reg_period_ps: clamp_i64_to_i32(cap_eval.worst_reg_max),
            clock_domains: cap_eval.clock_domains,
            unconstrained_endpoints: cap_eval.unconstrained,
            unmatched_clocks: prep.unmatched_clocks.clone(),
            derived_clocks: prep.derived_clocks.clone(),
            estimated_timing_arcs: fwd.estimated_timing_arcs.len() + io_estimated_arcs,
            bus_skew: cap_eval.bus_skew,
            driver_arrival_max: netlist
                .nets
                .iter()
                .map(|net| (net.id, self.driver_arrival_max[net.id]))
                .collect(),
            sink_arrival_max: arrivals.iter().map(|&(key, d)| (key, d.max)).collect(),
            sink_arrival_min: arrivals.into_iter().map(|(key, d)| (key, d.min)).collect(),
            sink_slack_ps: bwd.sink_slack_ps,
            sink_criticality: bwd.sink_criticality,
            net_criticality: bwd.net_criticality,
        };
        if need_details {
            let coverage = &mut cap_eval.coverage;
            coverage
                .estimated_arcs
                .extend(
                    fwd.estimated_timing_arcs
                        .iter()
                        .map(|&(id, input, output)| {
                            let input = input.map_or("CLK", |p| netlist.interner.resolve(p));
                            format!(
                                "{}/{input} -> {}",
                                netlist.cells[id].hier_name,
                                netlist.interner.resolve(output)
                            )
                        }),
                );
            for cap in prep.captures.iter().filter(|c| c.io_arc_estimated) {
                coverage.estimated_arcs.push(format!(
                    "{} -> {}",
                    cap.pin_name(netlist),
                    cap.io_out_port.as_deref().unwrap_or("pad")
                ));
            }
            for port in &netlist.top_ports {
                for (i, signal) in port.bits.iter().enumerate() {
                    let Signal::Net(net) = *signal else { continue };
                    for (dir, delays) in [
                        (PortDir::Input, &prep.input_delays),
                        (PortDir::Output, &prep.output_delays),
                    ] {
                        if (port.dir != dir && port.dir != PortDir::Inout)
                            || prep.net_to_clock.contains_key(&net)
                        {
                            continue;
                        }
                        let bound = delays.iter().find(|d| d.net == net);
                        let missing = match bound.map(|d| (d.min, d.max)) {
                            Some((Some(_), Some(_))) => continue,
                            Some((Some(_), None)) => "max",
                            Some((None, Some(_))) => "min",
                            _ => "min,max",
                        };
                        coverage
                            .incomplete_io
                            .insert(format!("{} {dir:?} missing {missing}", port.bit_name(i)));
                    }
                }
            }
        }
        let details = TimingDetails {
            coverage: cap_eval.coverage,
            setup_tns_ps: cap_eval.setup_tns_ps,
            hold_wns_ps: cap_eval.hold_wns_ps,
            hold_tns_ps: cap_eval.hold_tns_ps,
            sink_hold_slack_ps: cap_eval.sink_hold_slack_ps,
            setup_paths,
            hold_paths,
        };
        prep.propagation = Some(Propagation {
            forward: fwd,
            required: bwd.required,
        });
        Ok((report, details))
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    fn forward_propagate(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        sdc: &SdcConstraints,
        prep: &PreparedSta,
        exc_idx: Option<&NameIndex<'_>>,
        track_paths: bool,
        previous: Option<(ForwardResult, &[Refresh])>,
    ) -> ForwardResult {
        // A data-route edit changes arrival values but cannot create or remove
        // a launch class. Clear affected entries before seeding so shorter paths
        // and different predecessors can replace the previous worst path.
        let (mut class_keys, mut net_arrivals, work, previous_estimates) = match previous {
            Some((mut prev, work)) => {
                for (entries, &refresh) in prev.net_arrivals.iter_mut().zip(work) {
                    if refresh != Refresh::Clean {
                        entries.clear();
                    }
                }
                (
                    prev.class_keys,
                    prev.net_arrivals,
                    Some(work),
                    Some(prev.estimated_timing_arcs),
                )
            }
            None => (Vec::new(), vec![Vec::new(); netlist.nets.len()], None, None),
        };
        let mut class_map: BTreeMap<ClassKey, usize> = class_keys
            .iter()
            .cloned()
            .enumerate()
            .map(|(i, k)| (k, i))
            .collect();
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
            let Some(idx) = exc_idx else {
                return Vec::new();
            };
            let pt = PointRef {
                clock_name: clk,
                cell,
                port,
                net: nid,
                io_net: io_nid,
            };
            let mut m = Vec::new();
            for (ei, exc) in sdc.exceptions.iter().enumerate() {
                if let Some(spec) = filter_list_matches(&exc.from, netlist, idx, &pt) {
                    m.push((ei as u32, spec));
                }
            }
            m
        };

        let mut constrained_io_nets: FxHashSet<NetId> = FxHashSet::default();
        let mut estimated_timing_arcs = Vec::new();
        let mut lookup_cell_delay = |cell: &siloom_ir::Cell, from: Option<SymId>, to: SymId| {
            let kind = netlist.interner.resolve(cell.kind);
            let input = from.map_or("CLK", |p| netlist.interner.resolve(p));
            let output = netlist.interner.resolve(to);
            arch.characterized_arc(kind, input, output)
                .unwrap_or_else(|| {
                    if previous_estimates.is_none() {
                        estimated_timing_arcs.push((cell.id, from, to));
                    }
                    arch.cell_delay(kind, input, output)
                })
        };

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
        for idelay in &prep.input_delays {
            let pad_net = idelay.net;
            let io_users: Vec<SymPinKey> = netlist.nets[pad_net]
                .users
                .iter()
                .filter_map(|u| {
                    let ucell = &netlist.cells[u.cell];
                    arch.is_io_endpoint(netlist, ucell)
                        .then_some((u.cell, u.port))
                })
                .collect();

            if !io_users.is_empty() {
                for (iob_id, input) in io_users {
                    let in_port = netlist.interner.resolve(input).to_owned();
                    let iob = &netlist.cells[iob_id];
                    for p in &iob.ports {
                        if p.dir == PortDir::Output
                            && let Signal::Net(core_net) = p.signal
                        {
                            let out_port = netlist.interner.resolve(p.port);
                            let cd = lookup_cell_delay(iob, Some(input), p.port);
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
                                launch_edge: ClockEdge::Rising,
                                from_matches,
                            });
                            let max_v = idelay.max.map(|d| {
                                i64::from(d.0)
                                    + i64::from(cd.max.0)
                                    + idelay.clock_info.late_latency_ps
                            });
                            let min_v = idelay.min.map(|d| {
                                i64::from(d.0)
                                    + i64::from(cd.min.0)
                                    + idelay.clock_info.early_latency_ps
                            });
                            seed_net(
                                &mut net_arrivals,
                                core_net,
                                cid,
                                max_v,
                                min_v,
                                max_v.map(|d| PredArc::Startpoint {
                                    cell: Some(iob_id),
                                    clock_port: Some(in_port.clone()),
                                    out_port: Some(out_port.to_owned()),
                                    io_net: Some(pad_net),
                                    delay_ps: d,
                                }),
                                min_v.map(|d| PredArc::Startpoint {
                                    cell: Some(iob_id),
                                    clock_port: Some(in_port.clone()),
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
                let out_port = netlist.interner.resolve(drv.port);
                let cd = lookup_cell_delay(iob, None, drv.port);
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
                    launch_edge: ClockEdge::Rising,
                    from_matches,
                });
                let max_v = idelay.max.map(|d| {
                    i64::from(d.0) + i64::from(cd.max.0) + idelay.clock_info.late_latency_ps
                });
                let min_v = idelay.min.map(|d| {
                    i64::from(d.0) + i64::from(cd.min.0) + idelay.clock_info.early_latency_ps
                });
                seed_net(
                    &mut net_arrivals,
                    pad_net,
                    cid,
                    max_v,
                    min_v,
                    max_v.map(|d| PredArc::Startpoint {
                        cell: Some(iob.id),
                        clock_port: None,
                        out_port: Some(out_port.to_owned()),
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                    min_v.map(|d| PredArc::Startpoint {
                        cell: Some(iob.id),
                        clock_port: None,
                        out_port: Some(out_port.to_owned()),
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                );
                constrained_io_nets.insert(pad_net);
            } else {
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
                    launch_edge: ClockEdge::Rising,
                    from_matches,
                });
                let max_v = idelay
                    .max
                    .map(|d| i64::from(d.0) + idelay.clock_info.late_latency_ps);
                let min_v = idelay
                    .min
                    .map(|d| i64::from(d.0) + idelay.clock_info.early_latency_ps);
                seed_net(
                    &mut net_arrivals,
                    pad_net,
                    cid,
                    max_v,
                    min_v,
                    max_v.map(|d| PredArc::Startpoint {
                        cell: None,
                        clock_port: None,
                        out_port: None,
                        io_net: Some(pad_net),
                        delay_ps: d,
                    }),
                    min_v.map(|d| PredArc::Startpoint {
                        cell: None,
                        clock_port: None,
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
        for &nid in &prep.topology.order {
            if work.is_some_and(|mask| mask[nid.0 as usize] == Refresh::Clean) {
                continue;
            }
            let net = &netlist.nets[nid];
            if let Some(drv) = &net.driver {
                let dcell = &netlist.cells[drv.cell];
                let dkind = netlist.interner.resolve(dcell.kind);
                let out_port = netlist.interner.resolve(drv.port);
                let is_endpoint = arch.is_timing_endpoint(netlist, dcell);
                if is_endpoint && !arch.is_comb_output_on_endpoint(dkind, out_port) {
                    if !arch.is_io_endpoint(netlist, dcell) {
                        let clk_binding = cell_pin_clock_binding(
                            arch,
                            netlist,
                            &prep.net_to_clock,
                            dcell,
                            out_port,
                        );
                        let clk_info = clk_binding.as_ref().and_then(|b| b.info.as_ref());
                        let launch_edge =
                            clk_binding.as_ref().map_or(ClockEdge::Rising, |b| b.edge);
                        let clk_wire = clk_binding
                            .as_ref()
                            .map(|b| self.route_delay(b.clock_pin_key))
                            .unwrap_or_default();
                        let launch_clk_max = clk_info
                            .map_or(0i64, |c| c.late_latency_ps)
                            .saturating_add(i64::from(clk_wire.max.0));
                        let launch_clk_min = clk_info
                            .map_or(0i64, |c| c.early_latency_ps)
                            .saturating_add(i64::from(clk_wire.min.0));
                        let cd = lookup_cell_delay(dcell, None, drv.port);
                        let from_matches = compute_from_matches(
                            clk_info.map(|c| c.name.as_str()),
                            Some(dcell.id),
                            Some(out_port),
                            nid,
                            None,
                        );
                        let cid = intern_class(ClassKey {
                            kind: LaunchKind::Reg,
                            clock: clk_info.map(|c| c.name.clone()),
                            launch_edge,
                            from_matches,
                        });
                        let seed_max = launch_clk_max.saturating_add(i64::from(cd.max.0));
                        let seed_min = launch_clk_min.saturating_add(i64::from(cd.min.0));
                        let clock_port_name = clk_binding
                            .as_ref()
                            .map(|b| netlist.interner.resolve(b.clock_pin_key.1).to_owned());
                        seed_net(
                            &mut net_arrivals,
                            nid,
                            cid,
                            Some(seed_max),
                            Some(seed_min),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                clock_port: clock_port_name.clone(),
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: seed_max,
                            }),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                clock_port: clock_port_name,
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: seed_min,
                            }),
                        );
                    } else if !constrained_io_nets.contains(&nid) {
                        let cd = lookup_cell_delay(dcell, None, drv.port);
                        let from_matches =
                            compute_from_matches(None, Some(dcell.id), Some(out_port), nid, None);
                        let cid = intern_class(ClassKey {
                            kind: LaunchKind::IoUnconstrained,
                            clock: None,
                            launch_edge: ClockEdge::Rising,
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
                                clock_port: None,
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.max.0),
                            }),
                            track_paths.then(|| PredArc::Startpoint {
                                cell: Some(dcell.id),
                                clock_port: None,
                                out_port: Some(out_port.to_owned()),
                                io_net: None,
                                delay_ps: i64::from(cd.min.0),
                            }),
                        );
                    }
                }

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
                        let route_d = self.route_delay((dcell.id, p.port));
                        let cd = lookup_cell_delay(dcell, Some(p.port), drv.port);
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
                        kind: if arch.is_constant_source(netlist, dcell) {
                            LaunchKind::Constant
                        } else {
                            LaunchKind::IoUnconstrained
                        },
                        clock: None,
                        launch_edge: ClockEdge::Rising,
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
                            clock_port: None,
                            out_port: Some(out_port.to_owned()),
                            io_net: None,
                            delay_ps: 0,
                        }),
                        track_paths.then(|| PredArc::Startpoint {
                            cell: Some(dcell.id),
                            clock_port: None,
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
                let from_matches = compute_from_matches(None, None, None, nid, None);
                let cid = intern_class(ClassKey {
                    kind: LaunchKind::IoUnconstrained,
                    clock: None,
                    launch_edge: ClockEdge::Rising,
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
                        clock_port: None,
                        out_port: None,
                        io_net: None,
                        delay_ps: 0,
                    }),
                    track_paths.then_some(PredArc::Startpoint {
                        cell: None,
                        clock_port: None,
                        out_port: None,
                        io_net: None,
                        delay_ps: 0,
                    }),
                );
            }
        }

        ForwardResult {
            track_paths,
            class_keys,
            net_arrivals,
            // The arc model and the set of connected pins are unchanged.
            estimated_timing_arcs: previous_estimates.unwrap_or(estimated_timing_arcs),
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    fn evaluate_captures(
        &self,
        netlist: &Netlist,
        sdc: &SdcConstraints,
        prep: &PreparedSta,
        exc_idx: Option<&NameIndex<'_>>,
        fwd: &ForwardResult,
        max_paths: usize,
        need_details: bool,
    ) -> Result<CaptureEval, StaError> {
        let mut coverage = TimingCoverage::default();
        let mut used = vec![false; sdc.exceptions.len()];
        let mut bundles = crate::crossing::bundles(sdc);
        let capture_index: BTreeMap<_, _> = prep
            .captures
            .iter()
            .filter(|_| need_details)
            .filter_map(|cap| Some((cap.sym_key?, cap)))
            .collect();
        let eval_exceptions =
            |cid: usize, cap: &CaptureEndpoint, audit: Option<&mut [bool]>| -> Option<PathChecks> {
                let ck = &fwd.class_keys[cid];
                if let (Some(l_clk_name), Some(c_info)) = (&ck.clock, &cap.capture_clock)
                    && let Some(l_info) = prep.clock_infos.get(l_clk_name)
                    && are_clocks_async(sdc, l_info, c_info)
                {
                    return None;
                }
                let mut checks = PathChecks {
                    setup: CheckEdge::Cycles(1),
                    hold: Some(CheckEdge::Cycles(0)),
                    setup_rule: None,
                    hold_rule: None,
                };
                let Some(idx) = exc_idx else {
                    return Some(checks);
                };
                let mut setup_spec = (false, 0);
                let mut hold_spec = (false, 0);

                for &(ei, from_spec) in &ck.from_matches {
                    let exc = &sdc.exceptions[ei as usize];
                    let Some(to_spec) = cap.to_specificity(exc, netlist, idx) else {
                        continue;
                    };
                    let combined_spec = from_spec.saturating_add(to_spec);
                    // A cut wins over an absolute bound, which wins over a
                    // multicycle. Within each kind prefer specific then later rules.
                    let (edge, winner, spec, candidate) = match exc.kind {
                        ExceptionKind::BusSkew(_) => continue,
                        ExceptionKind::FalsePath => {
                            if let Some(used) = audit {
                                used[ei as usize] = true;
                            }
                            return None;
                        }
                        ExceptionKind::FalseHold => {
                            checks.hold_rule = Some(ei as usize);
                            checks.hold = None;
                            continue;
                        }
                        ExceptionKind::MinDelay(_) | ExceptionKind::MaxDelay(_)
                            if ck.clock.is_none() || cap.capture_clock.is_none() =>
                        {
                            continue;
                        }
                        ExceptionKind::MulticycleSetup(n) => (
                            Some(&mut checks.setup),
                            &mut checks.setup_rule,
                            &mut setup_spec,
                            CheckEdge::Cycles(n),
                        ),
                        ExceptionKind::MaxDelay(d) => (
                            Some(&mut checks.setup),
                            &mut checks.setup_rule,
                            &mut setup_spec,
                            CheckEdge::Delay(i64::from(d.0)),
                        ),
                        ExceptionKind::MulticycleHold(m) => (
                            checks.hold.as_mut(),
                            &mut checks.hold_rule,
                            &mut hold_spec,
                            CheckEdge::Cycles(m),
                        ),
                        ExceptionKind::MinDelay(d) => (
                            checks.hold.as_mut(),
                            &mut checks.hold_rule,
                            &mut hold_spec,
                            CheckEdge::Delay(i64::from(d.0)),
                        ),
                    };
                    let priority = (matches!(candidate, CheckEdge::Delay(_)), combined_spec);
                    if let Some(edge) = edge
                        && priority >= *spec
                    {
                        *edge = candidate;
                        *spec = priority;
                        *winner = Some(ei as usize);
                    }
                }
                Some(checks)
            };

        // Pass 1: determine whether physical reg paths or constrained clocked setup paths exist.
        let mut has_reg_paths = false;
        let mut has_constrained_setup_paths = false;
        for cap in &prep.captures {
            let check_max = cap.output_delay.is_none_or(|(omax, _)| omax.is_some());
            for &(cid, ref arr) in &fwd.net_arrivals[cap.net.0 as usize] {
                if eval_exceptions(cid, cap, None).is_none() {
                    continue;
                }
                let ck = &fwd.class_keys[cid];
                if !cap.is_io && ck.kind == LaunchKind::Reg {
                    has_reg_paths = true;
                }
                if check_max
                    && arr.max.is_some()
                    && ck.kind != LaunchKind::IoUnconstrained
                    && ck
                        .clock
                        .as_ref()
                        .is_some_and(|ln| prep.clock_infos.contains_key(ln))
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

        let mut ep_setup_slack_i64: BTreeMap<EndpointKey, i64> = BTreeMap::new();
        let mut ep_hold_slack_i64: BTreeMap<EndpointKey, i64> = BTreeMap::new();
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
        let mut endpoint_seeds: Vec<EndpointReqSeed> = Vec::with_capacity(prep.captures.len());

        for cap in &prep.captures {
            let route_d = if let Some(skey) = cap.sym_key {
                self.route_delay(skey)
            } else {
                DelayPair::default()
            };

            let endpoint = || cap.pin_name(netlist);
            let mut any_arriving = false;
            let mut any_non_cut = false;
            let mut best_ep_setup_slack: Option<i64> = None;
            let mut best_ep_hold_slack: Option<i64> = None;
            let mut ep_same_clk_worst: Option<(&str, i64, i64, i64)> = None;

            for &(cid, ref arr) in &fwd.net_arrivals[cap.net.0 as usize] {
                any_arriving = true;
                let ck = &fwd.class_keys[cid];
                let checks = eval_exceptions(cid, cap, need_details.then_some(used.as_mut_slice()));
                if let Some(idx) = exc_idx {
                    if !bundles.is_empty() {
                        for &(ei, _) in &ck.from_matches {
                            let i = ei as usize;
                            if let Some(bundle) = bundles.get_mut(&i)
                                && cap
                                    .to_specificity(&sdc.exceptions[i], netlist, idx)
                                    .is_some()
                            {
                                bundle.observe(ck, cap, arr, route_d, netlist)?;
                                used[i] = true;
                            }
                        }
                    }
                    if need_details
                        && !cap.is_io
                        && ck.kind == LaunchKind::Reg
                        && let Some(src) = ck.clock.as_ref().and_then(|c| prep.clock_infos.get(c))
                        && let Some(dst) = &cap.capture_clock
                        && src.name != dst.name
                    {
                        use crate::CrossingCheck;
                        let (setup, hold) = match &checks {
                            None if are_clocks_async(sdc, src, dst) => (
                                CrossingCheck::AsynchronousGroup,
                                CrossingCheck::AsynchronousGroup,
                            ),
                            None => (CrossingCheck::FalsePath, CrossingCheck::FalsePath),
                            Some(p) => (
                                p.setup.crossing(),
                                p.hold.map_or(CrossingCheck::FalsePath, CheckEdge::crossing),
                            ),
                        };
                        coverage.crossings.push(crate::ClockCrossing {
                            launch_clock: src.name.clone(),
                            capture_clock: dst.name.clone(),
                            endpoint: endpoint(),
                            setup,
                            hold,
                            possible_second_stage: cap.possible_second_stage(
                                netlist,
                                idx,
                                &capture_index,
                            ),
                        });
                    }
                }
                let Some(checks) = checks else { continue };
                let n_setup = match checks.setup {
                    CheckEdge::Cycles(n) => n,
                    CheckEdge::Delay(_) => 1,
                };
                any_non_cut = true;

                let is_physical_reg_to_reg = !cap.is_io && ck.kind == LaunchKind::Reg;
                let launch_clk_info = ck.clock.as_ref().and_then(|ln| prep.clock_infos.get(ln));
                let is_constrained_launch =
                    ck.kind != LaunchKind::IoUnconstrained && launch_clk_info.is_some();
                if need_details && !is_constrained_launch && ck.kind != LaunchKind::Constant {
                    coverage
                        .unconstrained
                        .insert(format!("{}: no launch clock", endpoint()));
                }
                let (setup_off, hold_off) = cap
                    .output_delay
                    .unwrap_or((Some(cap.setup_time_ps), Some(cap.hold_time_ps)));
                if let Some(rule) = checks.hold_rule
                    && is_constrained_launch
                    && cap.capture_clock.is_some()
                    && arr.min.is_some()
                    && hold_off.is_some()
                {
                    // A hold-only cut is effective even though no slack is computed.
                    used[rule] = true;
                }
                let io_cd_max = i64::from(cap.io_cell_delay.max.0);
                let io_cd_min = i64::from(cap.io_cell_delay.min.0);
                let cap_clk_wire = cap
                    .capture_clock_pin
                    .map(|ckp| self.route_delay(ckp))
                    .unwrap_or_default();

                if let Some(drv_max) = arr.max
                    && let Some(setup_off) = setup_off
                {
                    let pin_max = drv_max.saturating_add(i64::from(route_d.max.0));
                    let arr_max = pin_max.saturating_add(io_cd_max);
                    let cap_clk_early_total = cap
                        .capture_clock
                        .as_ref()
                        .map_or(0i64, |c| c.early_latency_ps)
                        .saturating_add(i64::from(cap_clk_wire.max.0));
                    let eff_max = arr_max
                        .saturating_sub(cap_clk_early_total)
                        .saturating_add(setup_off);
                    worst_path_max = worst_path_max.max(eff_max);
                    let mut eff_reg_for_domain = 0i64;
                    if is_physical_reg_to_reg {
                        let raw_reg = pin_max
                            .saturating_sub(cap_clk_early_total)
                            .saturating_add(cap.setup_time_ps);
                        let eff_reg = if let (Some(l_info), Some(c_info)) =
                            (launch_clk_info, &cap.capture_clock)
                            && l_info.name == c_info.name
                        {
                            let se = setup_edge_ps(
                                l_info,
                                ck.launch_edge,
                                c_info,
                                cap.capture_edge,
                                n_setup,
                            )?;
                            if se > 0 && raw_reg > 0 && se != i64::from(c_info.period_ps) {
                                div_ceil_i128(
                                    i128::from(raw_reg) * i128::from(c_info.period_ps),
                                    i128::from(se),
                                )
                                .min(i128::from(i64::MAX)) as i64
                            } else {
                                raw_reg
                            }
                        } else if n_setup > 1 && raw_reg > 0 {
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
                            if let Some(rule) = checks.setup_rule {
                                used[rule] = true;
                            }
                            coverage.setup_checks += 1;
                            let setup_edge = match checks.setup {
                                CheckEdge::Delay(ps) => ps,
                                CheckEdge::Cycles(n) => setup_edge_ps(
                                    l_info,
                                    ck.launch_edge,
                                    c_info,
                                    cap.capture_edge,
                                    n,
                                )?,
                            };
                            let unc_setup = sdc
                                .clock_uncertainties
                                .get(&c_info.name)
                                .map_or(0i64, |u| i64::from(u.setup_ps));
                            let req_setup = setup_edge
                                .saturating_add(cap_clk_early_total)
                                .saturating_sub(unc_setup)
                                .saturating_sub(setup_off);
                            let slack = req_setup.saturating_sub(arr_max);

                            worst_all_setup_slack =
                                Some(worst_all_setup_slack.map_or(slack, |cur| cur.min(slack)));
                            worst_constrained_setup_slack = Some(
                                worst_constrained_setup_slack.map_or(slack, |cur| cur.min(slack)),
                            );
                            best_ep_setup_slack =
                                Some(best_ep_setup_slack.map_or(slack, |b| b.min(slack)));
                            let min_clk_period = i64::from(l_info.period_ps.min(c_info.period_ps));
                            let is_fixable_clock_pair = matches!(checks.setup, CheckEdge::Delay(_))
                                || l_info.name == c_info.name
                                || setup_edge >= min_clk_period / 10;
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
                                    setup_ps: setup_off,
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
                            let setup_edge = setup_edge_ps(
                                c_info,
                                ck.launch_edge,
                                c_info,
                                cap.capture_edge,
                                n_setup,
                            )?;
                            let unc_setup = sdc
                                .clock_uncertainties
                                .get(&c_info.name)
                                .map_or(0i64, |u| i64::from(u.setup_ps));
                            let req_setup = setup_edge
                                .saturating_add(cap_clk_early_total)
                                .saturating_sub(unc_setup)
                                .saturating_sub(setup_off);
                            let slack = req_setup.saturating_sub(arr_max);
                            worst_all_setup_slack =
                                Some(worst_all_setup_slack.map_or(slack, |cur| cur.min(slack)));
                            if !has_constrained_setup_paths {
                                best_ep_setup_slack =
                                    Some(best_ep_setup_slack.map_or(slack, |b| b.min(slack)));
                            }
                            if !has_constrained_setup_paths && max_paths > 0 {
                                setup_candidates.push(PathCandidate {
                                    check: CheckKind::Setup,
                                    slack_ps: slack,
                                    arrival_ps: arr_max,
                                    required_ps: req_setup,
                                    setup_ps: setup_off,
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
                            setup_offset_at_sink: setup_off
                                .saturating_add(io_cd_max)
                                .saturating_sub(cap_clk_early_total),
                            is_constrained: false,
                            is_same_clock: false,
                        });
                    }
                }

                // Hold check: only on constrained clocked launch -> clocked capture.
                if let (Some(drv_min), Some(l_info), Some(c_info)) =
                    (arr.min, launch_clk_info, &cap.capture_clock)
                    && let Some(hold_off) = hold_off
                    && let Some(hold) = checks.hold
                    && is_constrained_launch
                {
                    let pin_min = drv_min.saturating_add(i64::from(route_d.min.0));
                    let arr_min = pin_min.saturating_add(io_cd_min);
                    coverage.hold_checks += 1;
                    let hold_edge = match hold {
                        CheckEdge::Delay(ps) => ps,
                        CheckEdge::Cycles(m) => hold_edge_ps(
                            l_info,
                            ck.launch_edge,
                            c_info,
                            cap.capture_edge,
                            n_setup,
                            m,
                        )?,
                    };
                    let cap_clk_late_total = c_info
                        .late_latency_ps
                        .saturating_add(i64::from(cap_clk_wire.min.0));
                    let unc_hold = sdc
                        .clock_uncertainties
                        .get(&c_info.name)
                        .map_or(0i64, |u| i64::from(u.hold_ps));
                    let req_hold = if cap.output_delay.is_some() {
                        hold_edge
                            .saturating_add(cap_clk_late_total)
                            .saturating_add(unc_hold)
                            .saturating_sub(hold_off)
                    } else {
                        hold_edge
                            .saturating_add(cap_clk_late_total)
                            .saturating_add(unc_hold)
                            .saturating_add(hold_off)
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
                            setup_ps: hold_off,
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
                if need_details {
                    coverage
                        .unconstrained
                        .insert(format!("{}: no capture clock", endpoint()));
                }
            } else if need_details && !any_arriving {
                coverage
                    .unconstrained
                    .insert(format!("{}: no arrival", endpoint()));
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
            if let Some(ss) = best_ep_setup_slack
                && need_details
            {
                ep_setup_slack_i64
                    .entry(cap.sink_key.clone())
                    .and_modify(|cur| *cur = (*cur).min(ss))
                    .or_insert(ss);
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

        let setup_tns_ps: i64 = if need_details {
            ep_setup_slack_i64
                .values()
                .filter(|&&s| s < 0)
                .fold(0i64, |acc, &s| acc.saturating_add(s))
        } else {
            0
        };
        let hold_wns_ps = clamp_i64_to_i32(worst_hold_slack.unwrap_or(0));
        let hold_tns_ps: i64 = if need_details {
            ep_hold_slack_i64
                .values()
                .filter(|&&s| s < 0)
                .fold(0i64, |acc, &s| acc.saturating_add(s))
        } else {
            0
        };
        let sink_hold_slack_ps: BTreeMap<EndpointKey, i32> = if need_details {
            ep_hold_slack_i64
                .into_iter()
                .map(|(k, s)| (k, clamp_i64_to_i32(s)))
                .collect()
        } else {
            BTreeMap::new()
        };

        if need_details {
            coverage.unused_exceptions = used
                .iter()
                .enumerate()
                .filter_map(|(i, hit)| (!hit).then_some(i + 1))
                .collect();
        }
        let bus_skew = bundles
            .into_iter()
            .map(|(i, bundle)| Ok((i + 1, bundle.finish(i + 1)?)))
            .collect::<Result<_, StaError>>()?;
        Ok(CaptureEval {
            coverage,
            bus_skew,
            has_reg_paths,
            has_constrained_setup_paths,
            worst_path_max,
            worst_reg_max,
            worst_all_setup_slack,
            wns_ps,
            setup_tns_ps,
            fixable_wns_ps,
            same_clock_wns_ps,
            same_clock_tns_ps,
            clock_domains,
            hold_wns_ps,
            hold_tns_ps,
            sink_hold_slack_ps,
            unconstrained,
            setup_candidates,
            hold_candidates,
            endpoint_seeds,
        })
    }

    fn propagate_backward_required(
        &self,
        arch: &dyn Arch,
        netlist: &Netlist,
        prep: &PreparedSta,
        fwd: &ForwardResult,
        cap_eval: &mut CaptureEval,
        previous: Option<(RequiredTimes, &[Refresh])>,
    ) -> BackwardResult {
        let ref_period = if cap_eval.has_reg_paths {
            cap_eval.worst_reg_max.max(1)
        } else {
            cap_eval.worst_path_max.max(1)
        };
        // Unclocked paths use the measured worst period. A change to this
        // reference or to any endpoint requirement invalidates the entire pass.
        let implicit_period = (!cap_eval.has_constrained_setup_paths).then_some(ref_period);
        let (mut class_sink_req, mut same_clock_sink_req, dirty) = match previous {
            Some((mut prev, cone))
                if prev.implicit_period == implicit_period
                    && prev.seeds == cap_eval.endpoint_seeds =>
            {
                let dirty = upstream_cells(arch, netlist, cone);
                prev.all.retain(|&(_, (id, _)), _| !dirty[id.0 as usize]);
                prev.same_clock
                    .retain(|&(_, (id, _)), _| !dirty[id.0 as usize]);
                (prev.all, prev.same_clock, Some(dirty))
            }
            _ => (
                FxHashMap::with_capacity_and_hasher(prep.sink_to_net.len(), Default::default()),
                FxHashMap::default(),
                None,
            ),
        };
        let mut bare_net_req: FxHashMap<(usize, NetId), i64> = FxHashMap::default();
        let mut constrained_endpoint_keys: FxHashSet<(usize, SymPinKey)> = FxHashSet::default();
        let mut constrained_bare_keys: FxHashSet<(usize, NetId)> = FxHashSet::default();

        let has_fallback_clocked_setup =
            !cap_eval.has_constrained_setup_paths && cap_eval.worst_all_setup_slack.is_some();
        let has_mixed_clock_domains = cap_eval.has_constrained_setup_paths
            && cap_eval
                .endpoint_seeds
                .iter()
                .any(|s| s.is_constrained && s.is_same_clock)
            && cap_eval
                .endpoint_seeds
                .iter()
                .any(|s| s.is_constrained && !s.is_same_clock);
        let mut same_clock_ep_keys: FxHashSet<(usize, SymPinKey)> = FxHashSet::default();

        for seed in &cap_eval.endpoint_seeds {
            if cap_eval.has_constrained_setup_paths {
                if !seed.is_constrained {
                    continue;
                }
            } else if has_fallback_clocked_setup {
                if !seed.has_clock {
                    continue;
                }
            } else if cap_eval.has_reg_paths
                && fwd.class_keys[seed.class_id].kind != LaunchKind::Reg
            {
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

        for &nid in prep.topology.order.iter().rev() {
            let net = &netlist.nets[nid];
            if let Some(dirty) = &dirty
                && net
                    .driver
                    .as_ref()
                    .is_none_or(|d| !dirty[d.cell.0 as usize])
            {
                continue;
            }
            let arrivals = &fwd.net_arrivals[nid.0 as usize];
            if arrivals.is_empty() {
                continue;
            }
            for &(cid, _) in arrivals {
                let mut best_req: Option<i64> = None;
                let mut best_same_req: Option<i64> = None;
                for u in &net.users {
                    let skey = (u.cell, u.port);
                    let req = class_sink_req.get(&(cid, skey));
                    let same_req = if has_mixed_clock_domains {
                        same_clock_sink_req.get(&(cid, skey))
                    } else {
                        None
                    };
                    if req.is_none() && same_req.is_none() {
                        continue;
                    }
                    let wire_d = i64::from(self.route_delay(skey).max.0);
                    if let Some(&sreq) = req {
                        let cand = sreq.saturating_sub(wire_d);
                        best_req = Some(best_req.map_or(cand, |cur| cur.min(cand)));
                    }
                    if let Some(&sreq) = same_req {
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
                            && class_arrival_get(&fwd.net_arrivals[in_nid.0 as usize], cid)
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

        let mut sink_slack_sym: FxHashMap<SymPinKey, (NetId, i64)> =
            FxHashMap::with_capacity_and_hasher(class_sink_req.len(), Default::default());
        let mut same_clock_slack_sym: FxHashMap<SymPinKey, i64> = FxHashMap::default();
        let mut bare_out_slack: FxHashMap<NetId, i64> = FxHashMap::default();
        let mut min_all_slack: Option<i64> = None;
        let mut min_constrained_slack: Option<i64> = None;
        let mut min_same_clock_slack: Option<i64> = None;

        for (&(cid, bare_nid), &req) in &bare_net_req {
            let Some(drv_max) =
                class_arrival_get(&fwd.net_arrivals[bare_nid.0 as usize], cid).and_then(|a| a.max)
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

        // Slack and criticality still need a global reduction. A local change
        // can move the normalization floor for every net in the design.
        for (&(cid, skey), &req) in &class_sink_req {
            let Some(&in_nid) = prep.sink_to_net.get(&skey) else {
                continue;
            };
            let Some(drv_max) =
                class_arrival_get(&fwd.net_arrivals[in_nid.0 as usize], cid).and_then(|a| a.max)
            else {
                continue;
            };
            let wire_d = i64::from(self.route_delay(skey).max.0);
            let arr = drv_max.saturating_add(wire_d);
            let slack = req.saturating_sub(arr);
            min_all_slack = Some(min_all_slack.map_or(slack, |cur| cur.min(slack)));
            if constrained_endpoint_keys.contains(&(cid, skey)) {
                min_constrained_slack =
                    Some(min_constrained_slack.map_or(slack, |cur| cur.min(slack)));
            }
            sink_slack_sym
                .entry(skey)
                .and_modify(|(_, cur)| *cur = (*cur).min(slack))
                .or_insert((in_nid, slack));
        }

        if has_mixed_clock_domains {
            for (&(cid, skey), &req) in &same_clock_sink_req {
                let Some(&in_nid) = prep.sink_to_net.get(&skey) else {
                    continue;
                };
                let Some(drv_max) = class_arrival_get(&fwd.net_arrivals[in_nid.0 as usize], cid)
                    .and_then(|a| a.max)
                else {
                    continue;
                };
                let wire_d = i64::from(self.route_delay(skey).max.0);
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
        let norm_span = cap_eval.worst_reg_max.max(ref_period).max(1);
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

        // Both public maps have the same ordering. Sort the pins once, and
        // accumulate each net's maximum while its sink is already in hand.
        let mut net_max = vec![0u32; netlist.nets.len()];
        let mut pins = Vec::with_capacity(sink_slack_sym.len());
        for (skey, (net, slack)) in sink_slack_sym {
            let mut crit = compute_crit(slack);
            if let (Some(same_floor), Some(&same_slack)) =
                (min_same_clock_slack, same_clock_slack_sym.get(&skey))
            {
                crit = crit.max(compute_crit_for(same_slack, same_floor));
            }
            let max = &mut net_max[net.0 as usize];
            *max = (*max).max(crit);
            pins.push((skey, clamp_i64_to_i32(slack), crit));
        }
        for (id, slack) in bare_out_slack {
            let max = &mut net_max[id.0 as usize];
            *max = (*max).max(compute_crit(slack));
        }
        pins.sort_unstable_by_key(|&(key, _, _)| key);
        BackwardResult {
            required: RequiredTimes {
                seeds: std::mem::take(&mut cap_eval.endpoint_seeds),
                implicit_period,
                all: class_sink_req,
                same_clock: same_clock_sink_req,
            },
            sink_slack_ps: pins.iter().map(|&(key, slack, _)| (key, slack)).collect(),
            sink_criticality: pins.into_iter().map(|(key, _, crit)| (key, crit)).collect(),
            net_criticality: net_max
                .into_iter()
                .enumerate()
                .filter_map(|(i, crit)| (crit > 0).then_some((NetId(i as u32), crit)))
                .collect(),
        }
    }
}

fn collect_capture_endpoints(
    arch: &dyn Arch,
    netlist: &Netlist,
    input_delays: &[ResolvedIoDelay],
    output_delays: &[ResolvedIoDelay],
    net_to_clock: &FxHashMap<NetId, ClockInfo>,
) -> Vec<CaptureEndpoint> {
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
                if arch.is_clock_port(kind, pname) || arch.is_comb_input_on_endpoint(kind, pname) {
                    continue;
                }
                if let Signal::Net(nid) = p.signal {
                    if is_io && input_delay_nets.contains(&nid) {
                        continue;
                    }
                    let key = (cell.id, pname.to_owned());
                    let io_od = if is_io {
                        pad_output_delay.clone().or_else(|| {
                            let pad = arch.io_pad_port(kind)?;
                            output_delay_by_net
                                .get(&nid)
                                .copied()
                                .map(|od| (od, pad.to_owned()))
                        })
                    } else {
                        None
                    };
                    if let Some((od, out_port_name)) = io_od {
                        matched_output_delay_nets.insert(od.net);
                        let (io_cell_delay, io_arc_estimated) =
                            match arch.characterized_arc(kind, pname, &out_port_name) {
                                Some(d) => (d, false),
                                None => (arch.cell_delay(kind, pname, &out_port_name), true),
                            };
                        captures.push(CaptureEndpoint {
                            sink_key: key,
                            sym_key: Some((cell.id, p.port)),
                            cell: Some(cell.id),
                            in_port: Some(pname.to_owned()),
                            io_out_port: Some(out_port_name),
                            net: nid,
                            io_net: Some(od.net),
                            capture_clock: Some(od.clock_info.clone()),
                            capture_edge: ClockEdge::Rising,
                            capture_clock_pin: None,
                            is_io: true,
                            output_delay: Some((
                                od.max.map(|d| i64::from(d.0)),
                                od.min.map(|d| i64::from(d.0)),
                            )),
                            io_cell_delay,
                            io_arc_estimated,
                            setup_time_ps: 0,
                            hold_time_ps: 0,
                        });
                    } else {
                        let setup = i64::from(arch.setup_time(kind, pname).0);
                        let hold = i64::from(arch.hold_time(kind, pname).0);
                        let binding =
                            cell_pin_clock_binding(arch, netlist, net_to_clock, cell, pname);
                        let (capture_clock, capture_edge, capture_clock_pin) = match binding {
                            Some(b) => (b.info, b.edge, Some(b.clock_pin_key)),
                            None => (None, ClockEdge::Rising, None),
                        };
                        captures.push(CaptureEndpoint {
                            sink_key: key,
                            sym_key: Some((cell.id, p.port)),
                            cell: Some(cell.id),
                            in_port: Some(pname.to_owned()),
                            io_out_port: None,
                            net: nid,
                            io_net: None,
                            capture_clock,
                            capture_edge,
                            capture_clock_pin,
                            is_io,
                            output_delay: None,
                            io_cell_delay: DelayPair::default(),
                            io_arc_estimated: false,
                            setup_time_ps: setup,
                            hold_time_ps: hold,
                        });
                    }
                }
            }
        }
    }

    for od in output_delays {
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
                capture_edge: ClockEdge::Rising,
                capture_clock_pin: None,
                is_io: true,
                output_delay: Some((
                    od.max.map(|d| i64::from(d.0)),
                    od.min.map(|d| i64::from(d.0)),
                )),
                io_cell_delay: DelayPair::default(),
                io_arc_estimated: false,
                setup_time_ps: 0,
                hold_time_ps: 0,
            });
        }
    }

    captures
}
