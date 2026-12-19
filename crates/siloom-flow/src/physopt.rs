//! Post-placement physical synthesis: timing-driven LUT input pin swapping
//! ([`PhysicalPinSwapper`]) and critical-cone LUT remapping
//! ([`PhysicalLutRemapper`]).

use crate::{FlowError, FlowResult, sta_rejects_candidate};
use siloom_ir::{Cell, CellId, NetId, Netlist, PinKey, PortDir, Signal, StringInterner, SymId};
use siloom_physdb::{
    Arch, DelayTable, DeviceView, PackedDesign, PlacedRouted, TileCoord, WireId, archcheck,
};
use siloom_route::{Criticality, FreePinAlts, RouteDiff, RouteTarget, RouterCtx};
use siloom_sta::{SdcConstraints, StaEngine, TimingReport};
use siloom_synth::{
    AigLutMapper, LUT_INPUTS as INPUTS, SynthError, TechLibrary, is_keep_attr, parse_lut_partial,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Placement-aware critical-path LUT remapper.
///
/// Selects LUTs whose output net meets `criticality_threshold` (plus their
/// transitive combinational LUT fanin) and remaps only those cones using real
/// physical boundary arrival times from a [`TimingReport`], leaving all
/// non-critical LUTs untouched.
#[derive(Clone, Debug)]
pub struct PhysicalLutRemapper {
    library: TechLibrary,
    criticality_threshold: u32,
    lut_delay_ps: i32,
}

impl Default for PhysicalLutRemapper {
    fn default() -> Self {
        Self {
            library: TechLibrary::default(),
            criticality_threshold: 700,
            lut_delay_ps: 800,
        }
    }
}

impl PhysicalLutRemapper {
    pub fn with_library(mut self, library: TechLibrary) -> Self {
        self.library = library;
        self
    }

    pub fn with_threshold(mut self, criticality_threshold: u32) -> Self {
        self.criticality_threshold = criticality_threshold;
        self
    }

    pub fn with_lut_delay_ps(mut self, lut_delay_ps: i32) -> Self {
        self.lut_delay_ps = lut_delay_ps;
        self
    }

    /// Remap critical LUT cones using physical arrival times from `report`.
    ///
    /// Remaps critical LUT cones using real physical STA arrivals.
    /// Note: remapping renumbers cells in `netlist`, so callers must re-pack and
    /// re-place after an accepted remap.
    ///
    /// Returns `Ok(true)` if the netlist changed, or `Ok(false)` if no
    /// critical LUTs needed remapping.
    pub fn remap_critical_cones(
        &self,
        netlist: &mut Netlist,
        report: &TimingReport,
    ) -> Result<bool, SynthError> {
        if self.lut_delay_ps < 0 {
            return Err(SynthError::Failed("LUT delay must be nonnegative".into()));
        }

        let mut lut_by_net: Vec<Option<CellId>> = vec![None; netlist.nets.len()];
        let mut lut_inputs: Vec<Vec<NetId>> = vec![Vec::new(); netlist.cells.len()];
        let mut remappable = vec![false; netlist.cells.len()];
        let mut worklist = Vec::new();

        // Defer strict `parse_lut` validation until a LUT actually enters the selected
        // critical cone so unrelated non-critical LUTs cannot abort remapping.
        for cell in &netlist.cells {
            if is_keep_attr(cell) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            let Some(spec_idx) = self.library.match_lut(kind, |port_name| {
                cell.ports.iter().any(|p| {
                    p.dir == PortDir::Output && netlist.interner.resolve(p.port) == port_name
                })
            }) else {
                continue;
            };
            let out_port_name = self.library.luts[spec_idx].output_port;
            let Some(out_net) = cell.ports.iter().find_map(|p| {
                if p.dir == PortDir::Output && netlist.interner.resolve(p.port) == out_port_name {
                    match p.signal {
                        Signal::Net(n) => Some(n),
                        _ => None,
                    }
                } else {
                    None
                }
            }) else {
                continue;
            };
            if let Some(out_slot) = lut_by_net.get_mut(out_net.0 as usize) {
                *out_slot = Some(cell.id);
            }
            lut_inputs[cell.id.0 as usize] = cell
                .ports
                .iter()
                .filter(|p| p.dir == PortDir::Input)
                .filter_map(|p| match p.signal {
                    Signal::Net(net) => Some(net),
                    _ => None,
                })
                .collect();
            let crit = report.net_criticality.get(&out_net).copied().unwrap_or(0);
            if crit >= self.criticality_threshold {
                remappable[cell.id.0 as usize] = true;
                worklist.push(cell.id);
            }
        }

        if worklist.is_empty() {
            return Ok(false);
        }

        while let Some(cid) = worklist.pop() {
            for &in_net in &lut_inputs[cid.0 as usize] {
                if let Some(driver) = lut_by_net.get(in_net.0 as usize).copied().flatten()
                    && !remappable[driver.0 as usize]
                {
                    remappable[driver.0 as usize] = true;
                    worklist.push(driver);
                }
            }
        }

        let arrivals_ps: BTreeMap<NetId, i32> = report
            .driver_arrival_max
            .iter()
            .map(|(&net, delay)| (net, delay.0))
            .collect();

        let Some(mapped) = AigLutMapper::with_library(self.library.clone())
            .map_with_arrivals_masked(
                netlist,
                &arrivals_ps,
                self.lut_delay_ps,
                Some(&remappable),
            )?
        else {
            return Ok(false);
        };

        if cells_structurally_equal(netlist, &mapped) {
            return Ok(false);
        }

        *netlist = mapped;
        Ok(true)
    }
}

type CellSignature = (
    String,
    String,
    Vec<(String, String)>,
    Vec<(String, String)>,
    Vec<(String, PortDir, Signal)>,
);

fn cells_structurally_equal(before: &Netlist, after: &Netlist) -> bool {
    before.cells.len() == after.cells.len() && cell_signatures(before) == cell_signatures(after)
}

fn cell_signatures(nl: &Netlist) -> Vec<CellSignature> {
    let mut sigs: Vec<_> = nl
        .cells
        .iter()
        .map(|cell| {
            let kind = nl.interner.resolve(cell.kind).to_owned();
            let params = cell
                .params
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect();
            let attrs = cell
                .attrs
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect();
            let mut ports: Vec<_> = cell
                .ports
                .iter()
                .map(|p| (nl.interner.resolve(p.port).to_owned(), p.dir, p.signal))
                .collect();
            ports.sort_by(|a, b| a.0.cmp(&b.0));
            (cell.hier_name.clone(), kind, params, attrs, ports)
        })
        .collect();
    sigs.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    sigs
}

/// Timing-driven pin swapping on placed, unrouted standalone LUTs.
#[derive(Clone, Debug, Default)]
pub struct PhysicalPinSwapper {
    library: TechLibrary,
}

/// Mask of cells whose LUT input pins (`I0..I3`) cannot be freely permuted
/// according to [`Arch::cluster_lut_inputs_permutable`].
fn clustered_cells_mask(arch: &dyn Arch, packed: &PackedDesign) -> Vec<bool> {
    let mut mask = vec![false; packed.netlist.cells.len()];
    for cl in &packed.clusters {
        if arch.cluster_lut_inputs_permutable(&packed.netlist, cl) {
            continue;
        }
        if let Some(slot) = mask.get_mut(cl.root.0 as usize) {
            *slot = true;
        }
        for &(cid, _, _, _) in &cl.members {
            if let Some(slot) = mask.get_mut(cid.0 as usize) {
                *slot = true;
            }
        }
    }
    mask
}

impl PhysicalPinSwapper {
    pub fn with_library(library: TechLibrary) -> Self {
        Self { library }
    }

    /// [`Self::assign_pins_preroute_with_delay`] with a freshly built [`DelayTable`].
    #[cfg(test)]
    pub(crate) fn assign_pins_preroute(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &mut PackedDesign,
        pr: &PlacedRouted,
    ) -> usize {
        let delay_table = DelayTable::build(db, arch);
        self.assign_pins_preroute_with_delay(db, arch, packed, pr, &delay_table)
    }

    /// Fast O(V + E) topological pre-route LUT pin assignment using calibrated
    /// `(dx, dy)` interconnect delay estimates from `delay_table`.
    ///
    /// Visits all combinational LUTs in topological order before routing and
    /// permutes connected `I0..I{k-1}` inputs (updating `INIT`) so latest-arriving
    /// inputs land on the fastest physical LUT pins (e.g. `I3` on Gowin).
    pub fn assign_pins_preroute_with_delay(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &mut PackedDesign,
        pr: &PlacedRouted,
        delay_table: &DelayTable,
    ) -> usize {
        let num_cells = packed.netlist.cells.len();
        let num_nets = packed.netlist.nets.len();
        if num_cells == 0 || num_nets == 0 {
            return 0;
        }
        let cell_coord: Vec<Option<TileCoord>> = (0..num_cells)
            .map(|ci| {
                pr.cell_to_bel
                    .get(&CellId(ci as u32))
                    .and_then(|&b| db.bel_coord(b))
            })
            .collect();

        // Build topological order over nets for single-pass arrival propagation.
        let mut net_drv_cell: Vec<Option<CellId>> = vec![None; num_nets];
        let mut indeg = vec![0u32; num_nets];
        let mut succs: Vec<Vec<NetId>> = vec![Vec::new(); num_nets];
        let mut net_arr: Vec<i64> = vec![0; num_nets];

        for net in &packed.netlist.nets {
            let ni = net.id.0 as usize;
            let Some(drv) = &net.driver else {
                continue;
            };
            net_drv_cell[ni] = Some(drv.cell);
            let cell = &packed.netlist.cells[drv.cell];
            let kind = packed.netlist.interner.resolve(cell.kind);
            let out_port = packed.netlist.interner.resolve(drv.port);
            if arch.is_timing_endpoint(&packed.netlist, cell) {
                if !arch.is_io_endpoint(&packed.netlist, cell) {
                    net_arr[ni] = i64::from(arch.cell_delay(kind, "CLK", out_port).max.0);
                }
            } else {
                for p in &cell.ports {
                    if p.dir == PortDir::Input
                        && let Signal::Net(in_nid) = p.signal
                    {
                        succs[in_nid.0 as usize].push(net.id);
                        indeg[ni] += 1;
                    }
                }
            }
        }

        let mut q = VecDeque::new();
        for (ni, &deg) in indeg.iter().enumerate() {
            if deg == 0 {
                q.push_back(NetId(ni as u32));
            }
        }
        let mut topo = Vec::with_capacity(num_nets);
        while let Some(nid) = q.pop_front() {
            topo.push(nid);
            for &s in &succs[nid.0 as usize] {
                indeg[s.0 as usize] -= 1;
                if indeg[s.0 as usize] == 0 {
                    q.push_back(s);
                }
            }
        }
        if topo.len() != num_nets {
            return 0;
        }

        let clustered = clustered_cells_mask(arch, packed);
        let mut total_swaps = 0usize;
        for nid in topo {
            let ni = nid.0 as usize;
            let Some(cid) = net_drv_cell[ni] else {
                continue;
            };
            let cell = &packed.netlist.cells[cid];
            if arch.is_timing_endpoint(&packed.netlist, cell) {
                continue;
            }
            let c_coord = cell_coord[cid.0 as usize];
            let kind = packed.netlist.interner.resolve(cell.kind);
            let carry_enabled = cell.params.get("CARRY_ENABLE").is_some_and(|v| v == "1");
            let parsed = if clustered[cid.0 as usize]
                || carry_enabled
                || !arch.allow_preroute_pin_swap(kind)
            {
                None
            } else {
                parse_lut_partial(&packed.netlist, cell, &self.library)
                    .ok()
                    .flatten()
            };

            if let Some((spec_idx, gate)) = parsed
                && gate.inputs.len() >= 2
                && let Some(&bel) = pr.cell_to_bel.get(&cid)
            {
                let n = gate.inputs.len();
                let spec = &self.library.luts[spec_idx];
                let kind = packed.netlist.interner.resolve(cell.kind);
                let mut delays = [0; INPUTS.len()];
                for (delay, pin) in delays[..n].iter_mut().zip(INPUTS) {
                    *delay = arch.cell_delay(kind, pin, spec.output_port).max.0;
                }
                if !delays[..n].iter().all(|&d| d == delays[0]) {
                    let wires = per_pin(n, |pin| {
                        db.bel_pin_wire(bel, packed.physical_pin_by_name(cid, pin))
                    });
                    let mut arrivals = [None; INPUTS.len()];
                    let mut net_ids = [None; INPUTS.len()];
                    for (slot, pin) in INPUTS[..n].iter().enumerate() {
                        if let Some(ip) = InputPin::find(&packed.netlist, cid, pin)
                            && !packed.netlist.nets[ip.net].is_clock
                        {
                            let w_ps = match (
                                net_drv_cell[ip.net.0 as usize]
                                    .and_then(|dc| cell_coord[dc.0 as usize]),
                                c_coord,
                            ) {
                                (Some(a), Some(b)) => i64::from(delay_table.est_delay_ps(a, b)),
                                _ => 0,
                            };
                            arrivals[slot] = Some(net_arr[ip.net.0 as usize] + w_ps);
                            net_ids[slot] = Some(ip.net);
                        }
                    }
                    let has_port = per_pin(n, |pin| {
                        packed.netlist.cells[cid].ports.iter().any(|p| {
                            p.dir == PortDir::Input
                                && packed.netlist.interner.resolve(p.port) == pin
                        })
                    });
                    let (swaps, _) =
                        plan_local_swaps(n, arrivals, delays, wires, net_ids, has_port);
                    if !swaps.is_empty() {
                        let width = 1 << n;
                        let init_key = spec.init_param;
                        let mut table = gate.table;
                        let mut applied = 0usize;
                        for &(a, b) in &swaps {
                            match (
                                InputPin::find(&packed.netlist, cid, INPUTS[a]),
                                InputPin::find(&packed.netlist, cid, INPUTS[b]),
                            ) {
                                (Some(pin_a), Some(pin_b)) => {
                                    if pin_a.net == pin_b.net {
                                        continue;
                                    }
                                    table = swap_table(table, width, a, b);
                                    swap_inputs(&mut packed.netlist, cid, pin_a, pin_b);
                                    applied += 1;
                                }
                                (Some(pin_a), None) => {
                                    let target_sym = packed.netlist.interner.intern(INPUTS[b]);
                                    packed.netlist.cells[cid].ports[pin_a.slot].port = target_sym;
                                    packed.netlist.nets[pin_a.net].users[pin_a.user].port =
                                        target_sym;
                                    table = swap_table(table, width, a, b);
                                    applied += 1;
                                }
                                (None, Some(pin_b)) => {
                                    let target_sym = packed.netlist.interner.intern(INPUTS[a]);
                                    packed.netlist.cells[cid].ports[pin_b.slot].port = target_sym;
                                    packed.netlist.nets[pin_b.net].users[pin_b.user].port =
                                        target_sym;
                                    table = swap_table(table, width, a, b);
                                    applied += 1;
                                }
                                (None, None) => continue,
                            }
                        }
                        if applied > 0 {
                            packed.netlist.cells[cid]
                                .params
                                .insert(init_key.into(), format!("{table:0width$b}"));
                            total_swaps += applied;
                        }
                    }
                }
            }

            // Propagate updated arrival time to `nid`.
            let cell = &packed.netlist.cells[cid];
            let kind = packed.netlist.interner.resolve(cell.kind);
            let out_port = packed.netlist.nets[ni]
                .driver
                .as_ref()
                .map_or("", |d| packed.netlist.interner.resolve(d.port));
            let mut best = 0i64;
            for p in &cell.ports {
                if p.dir == PortDir::Input
                    && let Signal::Net(in_nid) = p.signal
                {
                    let in_port = packed.netlist.interner.resolve(p.port);
                    let w_ps = match (
                        net_drv_cell[in_nid.0 as usize].and_then(|dc| cell_coord[dc.0 as usize]),
                        c_coord,
                    ) {
                        (Some(a), Some(b)) => i64::from(delay_table.est_delay_ps(a, b)),
                        _ => 0,
                    };
                    let cd = i64::from(arch.cell_delay(kind, in_port, out_port).max.0);
                    best = best.max(net_arr[in_nid.0 as usize] + w_ps + cd);
                }
            }
            net_arr[ni] = best;
        }
        total_swaps
    }

    /// [`Self::run_routed_aware_with_ctx`] with a fresh single-thread [`RouterCtx`].
    #[cfg(test)]
    pub(crate) fn run_routed_aware(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &mut PackedDesign,
        pr: &mut PlacedRouted,
        sdc: &SdcConstraints,
        sta: &mut StaEngine,
    ) -> FlowResult<usize> {
        let mut router_ctx = RouterCtx::new(db, arch, 1);
        self.run_routed_aware_with_ctx(db, arch, packed, pr, sdc, sta, &mut router_ctx)
    }

    /// Post-route, arrival-aware LUT equivalent-pin swapping with selective net
    /// rerouting.
    ///
    /// Uses real routed arrival times from `sta.full_analyze` to permute
    /// `I0..I{k-1}` inputs (and update `INIT`) on critical standalone LUTs so
    /// late-arriving routed nets move onto faster physical LUT pins, then
    /// reroutes ONLY the swapped nets via [`siloom_route::PathFinderRouter::reroute_nets`].
    ///
    /// First tries all locally-improving critical LUT swaps as a single batch
    /// (handling parallel critical paths in one reroute); if the batch fails
    /// legality/routing or does not improve global timing, falls back to
    /// trying the most critical LUTs individually. Never regresses timing or
    /// legality: on zero improvement `packed`, `pr`, and `sta` are untouched.
    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    pub fn run_routed_aware_with_ctx(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &mut PackedDesign,
        pr: &mut PlacedRouted,
        sdc: &SdcConstraints,
        sta: &mut StaEngine,
        router_ctx: &mut RouterCtx,
    ) -> FlowResult<usize> {
        let mut report = sta.full_analyze(db, arch, packed, pr, sdc)?;
        self.refine_analyzed(db, arch, packed, pr, sdc, sta, &mut report, router_ctx)
    }

    /// Use the caller's current report and replace it and the engine together
    /// only when an independently checked swap improves timing.
    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    pub(crate) fn refine_analyzed(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &mut PackedDesign,
        pr: &mut PlacedRouted,
        sdc: &SdcConstraints,
        sta: &mut StaEngine,
        report: &mut TimingReport,
        router_ctx: &mut RouterCtx,
    ) -> FlowResult<usize> {
        const ROUTED_CRIT_THRESHOLD: u32 = 700;
        const MAX_SWAP_NET_FANOUT: usize = 64;
        const MAX_BATCH_LUTS: usize = 32;
        const MAX_FALLBACK_LUTS: usize = 6;
        const MAX_PASSES: usize = 2;

        let stop_when_met = report.wns_ps < 0;

        let clustered = clustered_cells_mask(arch, packed);
        let mut total_accepted = 0usize;
        for _pass in 0..MAX_PASSES {
            let mut candidates = Vec::new();
            for (idx, &is_clustered) in clustered.iter().enumerate() {
                if is_clustered {
                    continue;
                }
                let cell = &packed.netlist.cells[idx];
                if cell.params.get("CARRY_ENABLE").is_some_and(|v| v == "1") {
                    continue;
                }
                let id = cell.id;
                let Some(&bel) = pr.cell_to_bel.get(&id) else {
                    continue;
                };
                let is_ep = arch.is_timing_endpoint(&packed.netlist, cell);
                let Ok(Some((spec_idx, gate))) =
                    parse_lut_partial(&packed.netlist, cell, &self.library)
                else {
                    continue;
                };
                let n = gate.inputs.len();
                if n < 2 {
                    continue;
                }
                let out_crit =
                    if report.net_criticality.is_empty() && report.sink_criticality.is_empty() {
                        0
                    } else {
                        let crit = if is_ep {
                            INPUTS[..n]
                                .iter()
                                .filter_map(|pin| packed.netlist.pin_key(id, pin))
                                .filter_map(|key| report.sink_criticality.get(&key))
                                .copied()
                                .max()
                                .unwrap_or(0)
                        } else {
                            report
                                .net_criticality
                                .get(&gate.output)
                                .copied()
                                .unwrap_or(0)
                        };
                        if crit < ROUTED_CRIT_THRESHOLD {
                            continue;
                        }
                        crit
                    };
                let spec = &self.library.luts[spec_idx];
                let kind = packed.netlist.interner.resolve(cell.kind);
                let mut delays = [0; INPUTS.len()];
                for (delay, pin) in delays[..n].iter_mut().zip(INPUTS) {
                    *delay = if is_ep {
                        arch.setup_time(kind, pin).0
                    } else {
                        arch.cell_delay(kind, pin, spec.output_port).max.0
                    };
                }
                if delays[..n].iter().all(|&delay| delay == delays[0]) {
                    continue;
                }
                let wires = per_pin(n, |pin| {
                    db.bel_pin_wire(bel, packed.physical_pin_by_name(id, pin))
                });
                let arrivals = per_pin(n, |pin| {
                    packed
                        .netlist
                        .pin_key(id, pin)
                        .and_then(|key| report.sink_arrival_max.get(&key))
                        .map(|d| i64::from(d.0))
                });
                let net_ids = per_pin(n, |pin| {
                    InputPin::find(&packed.netlist, id, pin)
                        .map(|p| p.net)
                        .filter(|&net| {
                            let info = &packed.netlist.nets[net];
                            !info.is_clock && info.users.len() <= MAX_SWAP_NET_FANOUT
                        })
                });
                let has_port = per_pin(n, |pin| {
                    packed.netlist.cells[idx].ports.iter().any(|p| {
                        p.dir == PortDir::Input && packed.netlist.interner.resolve(p.port) == pin
                    })
                });
                let (swaps, gain_ps) =
                    plan_local_swaps(n, arrivals, delays, wires, net_ids, has_port);
                if swaps.is_empty() {
                    continue;
                }
                candidates.push(LutSwapCandidate {
                    cell_id: id,
                    out_crit,
                    gain_ps,
                    init_key: spec.init_param,
                    width: 1 << n,
                    table: gate.table,
                    swaps,
                });
            }

            if candidates.is_empty() {
                break;
            }
            candidates.sort_by_key(|c| (Reverse(c.out_crit), Reverse(c.gain_ps), c.cell_id));
            candidates.truncate(MAX_BATCH_LUTS);

            // Tier 1: apply all critical candidates in one batch + single partial reroute.
            if let Some((cand_report, next_sta, swaps)) =
                try_routed_swaps(db, arch, packed, pr, sdc, report, &candidates, router_ctx)?
            {
                *sta = next_sta;
                *report = cand_report;
                total_accepted += swaps;
                if stop_when_met && report.wns_ps >= 0 {
                    break;
                }
                continue;
            }

            // Tier 2: if a batch of >1 LUTs didn't improve or hit congestion, try
            // the most critical LUTs individually so clean wins are still captured.
            let mut pass_accepted = 0;
            if candidates.len() > 1 {
                for cand in candidates.iter().take(MAX_FALLBACK_LUTS) {
                    if let Some((cand_report, next_sta, swaps)) = try_routed_swaps(
                        db,
                        arch,
                        packed,
                        pr,
                        sdc,
                        report,
                        std::slice::from_ref(cand),
                        router_ctx,
                    )? {
                        *report = cand_report;
                        *sta = next_sta;
                        pass_accepted += swaps;
                    }
                }
            }
            total_accepted += pass_accepted;
            if pass_accepted == 0 || (stop_when_met && report.wns_ps >= 0) {
                break;
            }
        }
        Ok(total_accepted)
    }

    /// Collect equivalent LUT input pin targets `(port_name, wire_id, delay_offset_ps)`
    /// for multi-target A* routing:
    /// - For critical LUTs (`out_crit >= full_perm_crit`), every connected non-clock
    ///   input receives ALL non-constant pins `I0..I{n-1}` so PathFinder arbitrates
    ///   both cell-arc asymmetry and switchbox reachability across occupied & free pins.
    /// - For non-critical LUTs with unused pins (`$pass_lut`, promoted `LUT2`/`LUT3`),
    ///   connected pins receive disjoint unused pins (zero PathFinder pin contention).
    ///
    /// Offsets are relative to the fastest candidate pin (`>= 0`) so A* stays admissible.
    pub fn collect_free_lut_pins(
        &self,
        db: &dyn DeviceView,
        arch: &dyn Arch,
        packed: &PackedDesign,
        pr: &PlacedRouted,
        net_crit: &BTreeMap<NetId, u32>,
        full_perm_crit: u32,
    ) -> FreePinAlts {
        let clustered = clustered_cells_mask(arch, packed);
        let mut out = FreePinAlts::new();
        for cell in &packed.netlist.cells {
            let id = cell.id;
            let kind = packed.netlist.interner.resolve(cell.kind);
            if clustered[id.0 as usize]
                || !arch.allow_preroute_pin_swap(kind)
                || cell.params.get("CARRY_ENABLE").is_some_and(|v| v == "1")
            {
                continue;
            }
            let Some(&bel) = pr.cell_to_bel.get(&id) else {
                continue;
            };
            let Ok(Some((spec_idx, gate))) =
                parse_lut_partial(&packed.netlist, cell, &self.library)
            else {
                continue;
            };
            let n = gate.inputs.len();
            if n < 2 {
                continue;
            }
            let spec = &self.library.luts[spec_idx];
            let out_crit = net_crit.get(&gate.output).copied().unwrap_or(0);

            let mut used: Vec<(usize, WireId, NetId)> = Vec::new();
            let mut free: Vec<(usize, WireId)> = Vec::new();
            let mut seen_nets: Vec<NetId> = Vec::new();
            let mut has_dup_net = false;
            let mut has_clock_in = false;
            for i in (0..n).rev() {
                let Some(w) = db.bel_pin_wire(bel, packed.physical_pin_by_name(id, INPUTS[i]))
                else {
                    continue;
                };
                if let Some(pin) = InputPin::find(&packed.netlist, id, INPUTS[i]) {
                    if packed.netlist.nets[pin.net].is_clock {
                        has_clock_in = true;
                        break;
                    }
                    if seen_nets.contains(&pin.net) {
                        has_dup_net = true;
                        break;
                    }
                    seen_nets.push(pin.net);
                    used.push((i, w, pin.net));
                } else if !has_input_port(&packed.netlist, id, INPUTS[i]) {
                    free.push((i, w));
                }
            }
            if has_dup_net || has_clock_in || used.is_empty() {
                continue;
            }

            let build_list = |pins: &[(usize, WireId)]| -> Vec<(String, WireId, i32)> {
                let delays: Vec<i32> = pins
                    .iter()
                    .map(|&(p_idx, _)| arch.cell_delay(kind, INPUTS[p_idx], spec.output_port).max.0)
                    .collect();
                let min_d = delays.iter().copied().min().unwrap_or(0);
                pins.iter()
                    .zip(delays)
                    .map(|(&(p_idx, pw), d)| (INPUTS[p_idx].to_owned(), pw, (d - min_d).max(0)))
                    .collect()
            };

            // Used (connected) pins always exist in the interner.
            let used_key = |idx: usize| packed.netlist.pin_key(id, INPUTS[idx]);
            if out_crit >= full_perm_crit && used.len() + free.len() >= 2 {
                let mut all_pins: Vec<(usize, WireId)> =
                    used.iter().map(|&(i, w, _)| (i, w)).collect();
                all_pins.extend_from_slice(&free);
                let list = build_list(&all_pins);
                for &(u_idx, _, _) in &used {
                    if let Some(key) = used_key(u_idx) {
                        out.insert(key, list.clone());
                    }
                }
            } else if !free.is_empty() {
                if used.len() == 1 {
                    let mut all_pins = vec![(used[0].0, used[0].1)];
                    all_pins.extend_from_slice(&free);
                    if let Some(key) = used_key(used[0].0) {
                        out.insert(key, build_list(&all_pins));
                    }
                } else {
                    for (&(u_idx, uw, _), &(f_idx, fw)) in used.iter().zip(free.iter()) {
                        if let Some(key) = used_key(u_idx) {
                            out.insert(key, build_list(&[(u_idx, uw), (f_idx, fw)]));
                        }
                    }
                }
            }
        }
        out
    }

    /// Apply arbitrary `(cell, old_port) -> new_port` LUT pin permutations chosen
    /// by the router's multi-target A*, updating ports and `INIT` truth tables atomically.
    pub fn apply_chosen_pin_moves(
        &self,
        packed: &mut PackedDesign,
        moves: &BTreeMap<PinKey, String>,
    ) -> usize {
        if moves.is_empty() {
            return 0;
        }
        // Resolve names up front: the loop below mutates `packed.netlist`.
        let mut by_cell: BTreeMap<CellId, Vec<(String, &str)>> = BTreeMap::new();
        for (&(cid, old_p), new_p) in moves {
            by_cell.entry(cid).or_default().push((
                packed.netlist.interner.resolve(old_p).to_owned(),
                new_p.as_str(),
            ));
        }
        let mut total = 0usize;
        for (cid, cell_moves) in by_cell {
            let Ok(Some((spec_idx, gate))) =
                parse_lut_partial(&packed.netlist, &packed.netlist.cells[cid], &self.library)
            else {
                continue;
            };
            let n = gate.inputs.len();
            let spec = &self.library.luts[spec_idx];
            let width = 1usize << n;

            // Snapshot original connected pins before mutating any port names.
            let mut orig_pins: [Option<InputPin>; INPUTS.len()] = [None; INPUTS.len()];
            for i in 0..n {
                orig_pins[i] = InputPin::find(&packed.netlist, cid, INPUTS[i]);
            }

            let mut old_to_new: [Option<usize>; INPUTS.len()] = [None; INPUTS.len()];
            let mut valid = true;
            for (old_p, new_p) in &cell_moves {
                let (old_p, new_p) = (old_p.as_str(), *new_p);
                let (Some(a), Some(b)) = (
                    INPUTS[..n].iter().position(|&p| p == old_p),
                    INPUTS[..n].iter().position(|&p| p == new_p),
                ) else {
                    valid = false;
                    break;
                };
                if orig_pins[a].is_none()
                    || (orig_pins[b].is_none() && has_input_port(&packed.netlist, cid, new_p))
                {
                    valid = false;
                    break;
                }
                old_to_new[a] = Some(b);
            }
            if !valid {
                continue;
            }
            for i in 0..n {
                if orig_pins[i].is_some() && old_to_new[i].is_none() {
                    old_to_new[i] = Some(i);
                }
            }
            let mut used_old = [false; INPUTS.len()];
            let mut used_new = [false; INPUTS.len()];
            let mut new_to_old = [0usize; INPUTS.len()];
            for a in 0..n {
                if let Some(b) = old_to_new[a] {
                    if used_new[b] {
                        valid = false;
                        break;
                    }
                    used_old[a] = true;
                    used_new[b] = true;
                    new_to_old[b] = a;
                }
            }
            if !valid {
                continue;
            }
            // Complete the bijection on unused bits (the truth table is independent of them).
            for b in 0..n {
                if !used_new[b]
                    && let Some(a) = (0..n).find(|&a| !used_old[a])
                {
                    used_old[a] = true;
                    used_new[b] = true;
                    new_to_old[b] = a;
                }
            }

            let mut new_table = 0u64;
            for new_row in 0..width {
                let mut old_row = 0usize;
                for (new_b, &old_b) in new_to_old.iter().enumerate().take(n) {
                    if ((new_row >> new_b) & 1) != 0 {
                        old_row |= 1 << old_b;
                    }
                }
                new_table |= ((gate.table >> old_row) & 1) << new_row;
            }

            let mut changed = 0usize;
            for a in 0..n {
                if let (Some(pin_a), Some(b)) = (orig_pins[a], old_to_new[a])
                    && a != b
                {
                    move_input_port(&mut packed.netlist, cid, pin_a, INPUTS[b]);
                    changed += 1;
                }
            }
            if changed > 0 {
                packed.netlist.cells[cid]
                    .params
                    .insert(spec.init_param.into(), format!("{new_table:0width$b}"));
                total += changed;
            }
        }
        debug_assert!(
            packed.netlist.check_consistency().is_ok(),
            "netlist inconsistent after apply_chosen_pin_moves: {:?}",
            packed.netlist.check_consistency()
        );
        total
    }
}

struct LutSwapCandidate {
    cell_id: CellId,
    out_crit: u32,
    gain_ps: i64,
    init_key: &'static str,
    width: usize,
    table: u64,
    swaps: Vec<(usize, usize)>,
}

/// `f` of each of the first `n` LUT input pins; the unused slots keep the default.
fn per_pin<T: Copy + Default>(n: usize, mut f: impl FnMut(&'static str) -> T) -> [T; INPUTS.len()] {
    let mut out = [T::default(); INPUTS.len()];
    for (slot, pin) in out.iter_mut().zip(INPUTS).take(n) {
        *slot = f(pin);
    }
    out
}

fn sorted_pin_sums(
    arrivals: [Option<i64>; INPUTS.len()],
    delays: [i32; INPUTS.len()],
    n: usize,
) -> [i64; INPUTS.len()] {
    let mut sums = [i64::MIN; INPUTS.len()];
    for i in 0..n {
        if let Some(arr) = arrivals[i] {
            sums[i] = arr + i64::from(delays[i]);
        }
    }
    sums[..n].sort_unstable_by(|a, b| b.cmp(a));
    sums
}

fn plan_local_swaps(
    n: usize,
    mut arrivals: [Option<i64>; INPUTS.len()],
    delays: [i32; INPUTS.len()],
    wires: [Option<WireId>; INPUTS.len()],
    mut net_ids: [Option<NetId>; INPUTS.len()],
    mut has_port: [bool; INPUTS.len()],
) -> (Vec<(usize, usize)>, i64) {
    let initial_sums = sorted_pin_sums(arrivals, delays, n);
    let mut current_sums = initial_sums;
    let mut swaps = Vec::new();
    for _ in 0..n {
        let mut best: Option<([i64; INPUTS.len()], usize, usize)> = None;
        for a in 0..n {
            for b in a + 1..n {
                if delays[a] == delays[b]
                    || wires[a].is_none()
                    || wires[b].is_none()
                    || wires[a] == wires[b]
                {
                    continue;
                }
                let a_used = arrivals[a].is_some() && net_ids[a].is_some();
                let b_used = arrivals[b].is_some() && net_ids[b].is_some();
                let a_empty = !has_port[a] && arrivals[a].is_none() && net_ids[a].is_none();
                let b_empty = !has_port[b] && arrivals[b].is_none() && net_ids[b].is_none();
                let valid = (a_used && b_used && net_ids[a] != net_ids[b])
                    || (a_used && b_empty)
                    || (b_used && a_empty);
                if !valid {
                    continue;
                }
                let mut trial = arrivals;
                trial.swap(a, b);
                let cand_sums = sorted_pin_sums(trial, delays, n);
                if cand_sums < current_sums
                    && best.is_none_or(|(best_sums, _, _)| cand_sums < best_sums)
                {
                    best = Some((cand_sums, a, b));
                }
            }
        }
        let Some((next_sums, a, b)) = best else {
            break;
        };
        arrivals.swap(a, b);
        net_ids.swap(a, b);
        has_port.swap(a, b);
        current_sums = next_sums;
        swaps.push((a, b));
    }
    let gain_ps = initial_sums[0].saturating_sub(current_sums[0]);
    if gain_ps <= 0 {
        return (Vec::new(), 0);
    }
    (swaps, gain_ps)
}

fn routed_timing_improved(next: &TimingReport, prev: &TimingReport) -> bool {
    if prev.wns_ps < 0 || next.wns_ps < 0 {
        if next.wns_ps != prev.wns_ps {
            return next.wns_ps > prev.wns_ps;
        }
        return next.worst_reg_period_ps < prev.worst_reg_period_ps
            || (next.worst_reg_period_ps == prev.worst_reg_period_ps
                && worst_arrival(next) < worst_arrival(prev));
    }
    if next.worst_reg_period_ps > prev.worst_reg_period_ps || next.wns_ps < prev.wns_ps {
        return false;
    }
    next.worst_reg_period_ps < prev.worst_reg_period_ps
        || next.wns_ps > prev.wns_ps
        || worst_arrival(next) < worst_arrival(prev)
}

fn apply_candidate_swaps(
    packed: &mut PackedDesign,
    cand: &LutSwapCandidate,
    dirty_nets: &mut BTreeSet<NetId>,
) -> usize {
    let mut table = cand.table;
    let mut applied = 0;
    for &(a, b) in &cand.swaps {
        match (
            InputPin::find(&packed.netlist, cand.cell_id, INPUTS[a]),
            InputPin::find(&packed.netlist, cand.cell_id, INPUTS[b]),
        ) {
            (Some(pin_a), Some(pin_b)) => {
                if pin_a.net == pin_b.net {
                    continue;
                }
                table = swap_table(table, cand.width, a, b);
                swap_inputs(&mut packed.netlist, cand.cell_id, pin_a, pin_b);
                dirty_nets.insert(pin_a.net);
                dirty_nets.insert(pin_b.net);
                applied += 1;
            }
            (Some(pin_a), None) => {
                move_input_port(&mut packed.netlist, cand.cell_id, pin_a, INPUTS[b]);
                table = swap_table(table, cand.width, a, b);
                dirty_nets.insert(pin_a.net);
                applied += 1;
            }
            (None, Some(pin_b)) => {
                move_input_port(&mut packed.netlist, cand.cell_id, pin_b, INPUTS[a]);
                table = swap_table(table, cand.width, a, b);
                dirty_nets.insert(pin_b.net);
                applied += 1;
            }
            (None, None) => continue,
        }
    }
    if applied > 0 {
        let width = cand.width;
        packed.netlist.cells[cand.cell_id]
            .params
            .insert(cand.init_key.into(), format!("{table:0width$b}"));
    }
    applied
}

/// Pin swaps preserve port and user order. Snapshot just the LUTs and their
/// input backlinks, plus the interner if a move can introduce a new symbol.
struct PinUndo {
    cells: Vec<Cell>,
    users: Vec<(NetId, usize, SymId)>,
    interner: Option<StringInterner>,
    routes: RouteDiff,
}

impl PinUndo {
    fn save(nl: &Netlist, cands: &[LutSwapCandidate]) -> Self {
        let mut users = Vec::new();
        let mut cells = Vec::with_capacity(cands.len());
        let mut interner = None;
        for cand in cands {
            cells.push(nl.cells[cand.cell_id].clone());
            for &(a, b) in &cand.swaps {
                for name in [INPUTS[a], INPUTS[b]] {
                    if let Some(pin) = InputPin::find(nl, cand.cell_id, name) {
                        users.push((pin.net, pin.user, nl.nets[pin.net].users[pin.user].port));
                    } else if interner.is_none() && nl.interner.get(name).is_none() {
                        interner = Some(nl.interner.clone());
                    }
                }
            }
        }
        Self {
            cells,
            users,
            interner,
            routes: RouteDiff::default(),
        }
    }

    fn restore(mut self, nl: &mut Netlist, pr: &mut PlacedRouted) {
        self.routes.rollback(pr);
        for cell in self.cells {
            let id = cell.id;
            nl.cells[id] = cell;
        }
        for (net, user, port) in self.users {
            nl.nets[net].users[user].port = port;
        }
        if let Some(interner) = self.interner {
            nl.interner = interner;
        }
    }
}

/// Apply `cands` in place and roll back every edit on rejection or error.
///
/// Returns `Ok(None)` for an ordinary rejection (illegal swap, unroutable, a
/// pin selector the swap invalidates, or no gain) and [`FlowError::Internal`] when the router reports success on a design
/// that then fails `archcheck` or STA.
#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
fn try_routed_swaps(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &mut PackedDesign,
    pr: &mut PlacedRouted,
    sdc: &SdcConstraints,
    prev_report: &TimingReport,
    cands: &[LutSwapCandidate],
    router_ctx: &mut RouterCtx,
) -> FlowResult<Option<(TimingReport, StaEngine, usize)>> {
    let mut undo = PinUndo::save(&packed.netlist, cands);
    let result = (|| {
        let mut dirty_nets = BTreeSet::new();
        let mut remapped_sink_crit = prev_report.sink_criticality.clone();
        let mut total_swaps = 0;
        for cand in cands {
            let applied = apply_candidate_swaps(packed, cand, &mut dirty_nets);
            if applied > 0 {
                for &(a, b) in &cand.swaps {
                    // Both names are interned: the swap only touches existing ports.
                    let (Some(ka), Some(kb)) = (
                        packed.netlist.pin_key(cand.cell_id, INPUTS[a]),
                        packed.netlist.pin_key(cand.cell_id, INPUTS[b]),
                    ) else {
                        continue;
                    };
                    let va = remapped_sink_crit.remove(&ka);
                    let vb = remapped_sink_crit.remove(&kb);
                    if let Some(v) = va {
                        remapped_sink_crit.insert(kb, v);
                    }
                    if let Some(v) = vb {
                        remapped_sink_crit.insert(ka, v);
                    }
                }
            }
            total_swaps += applied;
        }
        if total_swaps == 0 || dirty_nets.is_empty() {
            return Ok(None);
        }
        if arch
            .check_placement_legality(db, packed, &pr.cell_to_bel)
            .is_err()
        {
            return Ok(None);
        }
        let dirty_vec: Vec<NetId> = dirty_nets.into_iter().collect();
        let Ok(routes) = router_ctx.reroute_nets(
            RouteTarget::new(db, arch, packed),
            pr,
            &dirty_vec,
            Criticality::new(&prev_report.net_criticality, &remapped_sink_crit),
            8,
        ) else {
            return Ok(None);
        };
        undo.routes = routes;
        archcheck(db, arch, packed, pr).map_err(|err| {
            FlowError::Internal(format!(
                "pin-swap reroute reported success but failed archcheck ({err})"
            ))
        })?;
        let mut trial_sta = StaEngine::default();
        let cand_report = match trial_sta.full_analyze(db, arch, packed, pr, sdc) {
            Ok(report) => report,
            Err(err) if sta_rejects_candidate(&err) => return Ok(None),
            Err(err) => {
                return Err(FlowError::Internal(format!(
                    "STA failed on a legal pin-swap reroute ({err})"
                )));
            }
        };
        Ok(
            routed_timing_improved(&cand_report, prev_report).then_some((
                cand_report,
                trial_sta,
                total_swaps,
            )),
        )
    })();
    if !matches!(result, Ok(Some(_))) {
        undo.restore(&mut packed.netlist, pr);
    }
    result
}

fn worst_arrival(report: &TimingReport) -> i32 {
    report
        .driver_arrival_max
        .values()
        .chain(report.sink_arrival_max.values())
        .map(|delay| delay.0)
        .max()
        .unwrap_or(0)
}

#[derive(Clone, Copy)]
struct InputPin {
    slot: usize,
    net: NetId,
    user: usize,
}

impl InputPin {
    fn find(nl: &Netlist, id: CellId, name: &str) -> Option<Self> {
        let ports = &nl.cells[id].ports;
        let slot = ports
            .iter()
            .position(|p| p.dir == PortDir::Input && nl.interner.resolve(p.port) == name)?;
        let Signal::Net(net) = ports[slot].signal else {
            return None;
        };
        let user = nl.nets[net]
            .users
            .iter()
            .position(|u| u.cell == id && u.port == ports[slot].port)?;
        Some(Self { slot, net, user })
    }
}

fn has_input_port(nl: &Netlist, id: CellId, name: &str) -> bool {
    nl.cells[id]
        .ports
        .iter()
        .any(|p| p.dir == PortDir::Input && nl.interner.resolve(p.port) == name)
}

fn move_input_port(nl: &mut Netlist, id: CellId, pin: InputPin, new_name: &str) {
    let sym = nl.interner.intern(new_name);
    nl.cells[id].ports[pin.slot].port = sym;
    nl.nets[pin.net].users[pin.user].port = sym;
}

// Keep port and backlink order intact, so applying the same transposition
// to the same slots/entries is an exact rollback.
fn swap_inputs(nl: &mut Netlist, id: CellId, a: InputPin, b: InputPin) {
    let ports = &mut nl.cells[id].ports;
    let signal = ports[a.slot].signal;
    ports[a.slot].signal = std::mem::replace(&mut ports[b.slot].signal, signal);
    let a_user = &nl.nets[a.net].users[a.user];
    let port = a_user.port;
    let b_user = &mut nl.nets[b.net].users[b.user];
    nl.nets[a.net].users[a.user].port = std::mem::replace(&mut b_user.port, port);
}

fn swap_table(table: u64, width: usize, a: usize, b: usize) -> u64 {
    let mut result = 0;
    for row in 0..width {
        let flip = ((row >> a) ^ (row >> b)) & 1;
        let original = row ^ ((flip << a) | (flip << b));
        result |= ((table >> original) & 1) << row;
    }
    result
}

#[cfg(test)]
mod tests;
