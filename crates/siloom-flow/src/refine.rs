//! Placement, routing, and closed-loop timing-driven refinement orchestration.

use crate::physopt::PhysicalPinSwapper;
use crate::seeds::{MAX_FALLBACK_SEEDS, SeedSource};
use crate::trial::{Detail, Target, TimedDesign, Undo, Workbench};
use crate::{
    Effort, FlowError, FlowResult, PnrOutcome, StageTimings, primary_wns, report_criticality,
    td_candidate_better, timing_not_worse,
};
use siloom_ir::{CellId, NetId, PinKey};
use siloom_physdb::{
    Arch, ArchCheckError, DelayTable, DeviceView, PackedDesign, PlacedRouted, TileCoord, WireId,
    archcheck_into,
};
use siloom_place::{AnalyticalPlacer, PhysState, PreparedPlacement};
use siloom_route::{
    Criticality, FreePinAlts, RouteDiff, RouteError, RouteOptions, RouteTarget, RouterCtx,
    reroute_sink_for_hold,
};
use siloom_sta::{SdcConstraints, StaEngine, TimingReport};
use siloom_synth::TechLibrary;
use std::collections::{BTreeMap, BTreeSet};
use std::time::Instant;

/// Configuration for [`place_route_and_refine_with_config`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlowConfig {
    pub effort: Effort,
    pub threads: usize,
    /// Optional starting placement seed (`None` starts at seed `1`).
    pub seed: Option<u64>,
    /// Cell count below which multi-seed placement uses a single seed.
    pub single_seed_cell_threshold: usize,
    /// Maximum cell count eligible for auto-tighten virtual-clock refinement.
    pub auto_tighten_max_cells: usize,
}

impl FlowConfig {
    pub const fn from_effort(effort: Effort, threads: usize) -> Self {
        Self {
            effort,
            threads,
            seed: None,
            single_seed_cell_threshold: 64,
            auto_tighten_max_cells: 4000,
        }
    }

    pub const fn with_seed(mut self, seed: Option<u64>) -> Self {
        self.seed = seed;
        self
    }
}

/// Why a placement has no legal routes.
enum RouteFailure {
    Route(RouteError),
    /// The router reported success on an illegal result, which is a bug.
    Illegal(ArchCheckError),
}

/// Route every net of a placed design, letting the router pick among
/// `free_pins`. Returns the design, its routes and the number of moved pins.
fn route_placement(
    target: Target<'_>,
    router: &mut RouterCtx,
    swapper: &PhysicalPinSwapper,
    (mut packed, mut pr): (PackedDesign, PlacedRouted),
    crit: Criticality<'_>,
    free_pins: &FreePinAlts,
) -> Result<(PackedDesign, PlacedRouted, usize), RouteFailure> {
    let options = RouteOptions::new(32).free_pins(free_pins);
    router
        .route(target.route(&packed), &mut pr, crit, options)
        .map_err(RouteFailure::Route)?;
    let moved = swapper.apply_chosen_pin_moves(&mut packed, &router.take_pin_moves());
    target.check(&packed, &pr).map_err(RouteFailure::Illegal)?;
    Ok((packed, pr, moved))
}

/// A legal, timed re-placement of the best design, ready to adopt or drop.
struct Candidate {
    design: TimedDesign,
    state: PhysState,
    pin_swaps: usize,
}

/// How to route a re-placed candidate.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Reroute {
    /// Keep the routes of unmoved cells if only few nets are affected.
    MovedNets,
    Everything,
}

/// Post-route timing-driven refinement of the best design so far.
struct Refinement<'a> {
    bench: Workbench<'a>,
    placer: &'a AnalyticalPlacer,
    delay_table: &'a DelayTable,
    clock_periods: &'a BTreeMap<NetId, i32>,
    pin_swapper: PhysicalPinSwapper,
    diagnostics: Vec<String>,
    auto_tighten_max_cells: usize,
    best: TimedDesign,
    state: PhysState,
    hpwl: u64,
    pin_swaps: usize,
    td_place: bool,
    td_passes: usize,
}

/// Reroute some nets of `design` and keep the result if timing improves.
fn try_reroute(
    bench: &mut Workbench<'_>,
    design: &mut TimedDesign,
    reroute: impl FnOnce(
        &mut RouterCtx,
        RouteTarget<'_>,
        &mut PlacedRouted,
        Criticality<'_>,
    ) -> Result<RouteDiff, RouteError>,
) -> bool {
    let target = bench.target;
    let improved = design.attempt(
        bench,
        "incremental reroute",
        Detail::Report,
        |packed, pr, report, router| {
            let routes = reroute(router, target.route(packed), pr, report_criticality(report));
            routes.ok().map(Undo::Routes)
        },
        |new, old, old_pips| {
            td_candidate_better(
                &new.report,
                old.pr.total_pips(),
                0,
                &old.report,
                old_pips,
                0,
            )
        },
    );
    improved.is_some()
}

/// Incremental timing-driven repair: rip up and reroute only the most critical
/// nets (`crit >= 800`), accepting only strict improvements.
fn repair_setup(bench: &mut Workbench<'_>, design: &mut TimedDesign) -> usize {
    const CRIT_THRESHOLD: u32 = 800;
    const MAX_REPAIR_NETS: usize = 32;
    const MAX_REPAIR_FANOUT: usize = 64;
    const MAX_FALLBACK_NETS: usize = 4;
    const MAX_PASSES: usize = 2;

    if !has_critical_paths(&design.report) {
        return 0;
    }
    let stop_when_met = primary_wns(&design.report) < 0;
    let done = |design: &TimedDesign| stop_when_met && primary_wns(&design.report) >= 0;
    let mut total_accepted = 0usize;

    for _pass in 0..MAX_PASSES {
        let mut crit_nets: Vec<(u32, NetId)> = design
            .report
            .net_criticality
            .iter()
            .filter_map(|(&nid, &c)| {
                let fanout = design.packed.netlist.nets[nid].users.len();
                (c >= CRIT_THRESHOLD && fanout <= MAX_REPAIR_FANOUT).then_some((c, nid))
            })
            .collect();
        if crit_nets.is_empty() {
            break;
        }
        crit_nets.sort_by_key(|&(c, nid)| (std::cmp::Reverse(c), nid));
        crit_nets.truncate(MAX_REPAIR_NETS);
        let dirty: Vec<NetId> = crit_nets.into_iter().map(|(_, nid)| nid).collect();

        // Tier 1: reroute all critical candidates as a single batch.
        if try_reroute(bench, design, |router, target, pr, crit| {
            router.reroute_nets(target, pr, &dirty, crit, 10)
        }) {
            total_accepted += 1;
            if done(design) {
                break;
            }
            continue;
        }

        // Tier 2: batch did not strictly improve; try the top individual nets.
        let mut pass_accepted = 0usize;
        for net in dirty.iter().take(MAX_FALLBACK_NETS) {
            if try_reroute(bench, design, |router, target, pr, crit| {
                router.reroute_nets(target, pr, std::slice::from_ref(net), crit, 10)
            }) {
                pass_accepted += 1;
                if done(design) {
                    break;
                }
            }
        }
        total_accepted += pass_accepted;
        if pass_accepted == 0 || done(design) {
            break;
        }
    }

    // Single-branch ripup for top critical sinks on high-fanout nets.
    let view = bench.target.view;
    let mut hf_sinks: Vec<(u32, NetId, WireId)> = Vec::new();
    for net in &design.packed.netlist.nets {
        if net.is_clock || net.users.len() <= MAX_REPAIR_FANOUT {
            continue;
        }
        for u in &net.users {
            if let Some(&c) = design.report.sink_criticality.get(&(u.cell, u.port))
                && c >= 900
                && let Some(wire) = sink_wire(view, design, (u.cell, u.port))
            {
                hf_sinks.push((c, net.id, wire));
            }
        }
    }
    hf_sinks.sort_by_key(|&(c, nid, w)| (std::cmp::Reverse(c), nid, w));
    hf_sinks.dedup_by_key(|&mut (_, nid, w)| (nid, w));
    for (_, nid, wire) in hf_sinks.into_iter().take(4) {
        if try_reroute(bench, design, |router, target, pr, crit| {
            router.reroute_sink_branch(target, pr, nid, wire, crit, 8)
        }) {
            total_accepted += 1;
            if done(design) {
                break;
            }
        }
    }
    total_accepted
}

/// Whether the design has register paths that refinement can aim at.
fn has_critical_paths(report: &TimingReport) -> bool {
    report.reg_to_reg_fmax_mhz > 0 && !report.net_criticality.is_empty()
}

/// Wire of the BEL pin that `sink` is placed on.
fn sink_wire(view: &dyn DeviceView, design: &TimedDesign, (cell, port): PinKey) -> Option<WireId> {
    let bel = *design.pr.cell_to_bel.get(&cell)?;
    view.bel_pin_wire(bel, design.packed.netlist.interner.resolve(port))
}

/// Repair negative hold slack without introducing or worsening setup violations.
fn repair_hold(bench: &mut Workbench<'_>, design: &mut TimedDesign) {
    const MAX_HOLD_FIXES: usize = 16;
    if design.report.whs_ps >= 0 {
        return;
    }
    let target = bench.target;
    let mut details = match design.hold_details(target) {
        Ok(details) => details,
        Err(err) => {
            bench.internal(format_args!(
                "STA failed re-analyzing the accepted design before hold repair ({err})"
            ));
            return;
        }
    };
    'repair: for _ in 0..MAX_HOLD_FIXES {
        if design.report.whs_ps >= 0 {
            break;
        }
        let mut violators: Vec<_> = std::mem::take(&mut details.sink_hold_slack_ps)
            .into_iter()
            .filter(|&(_, s)| s < 0)
            .collect();
        violators.sort_by(|a, b| a.1.cmp(&b.1).then_with(|| a.0.cmp(&b.0)));

        for ((cid, port_name), hold_slack) in violators {
            let Some(cell) = design.packed.netlist.cells.get(cid.0 as usize) else {
                continue;
            };
            let Some(p) = cell
                .ports
                .iter()
                .find(|p| design.packed.netlist.interner.resolve(p.port) == port_name)
            else {
                continue;
            };
            let siloom_ir::Signal::Net(nid) = p.signal else {
                continue;
            };
            let sink = (cid, p.port);
            let Some(wire) = sink_wire(target.view, design, sink) else {
                continue;
            };
            let setup_slack = design.report.sink_slack_ps.get(&sink).copied();
            let setup_headroom = setup_slack.unwrap_or(0).max(0);
            let need_ps = hold_slack.saturating_neg();
            let old_hold_tns = details.hold_tns_ps;
            let repaired = design.attempt(
                bench,
                "hold detour",
                Detail::Hold,
                |packed, pr, _, _| {
                    let target = target.route(packed);
                    let routes =
                        reroute_sink_for_hold(target, pr, nid, wire, need_ps, setup_headroom);
                    Some(Undo::Routes(routes))
                },
                |new, old, _| {
                    let setup_ok = new.report.wns_ps >= old.report.wns_ps.min(0)
                        && primary_wns(&new.report) >= primary_wns(&old.report).min(0);
                    // Repairing one of several tied worst endpoints only improves TNS.
                    let improves_hold = (new.report.whs_ps, new.details.hold_tns_ps)
                        > (old.report.whs_ps, old_hold_tns);
                    setup_ok && improves_hold
                },
            );
            if let Some(new) = repaired {
                details = new;
                continue 'repair;
            }
        }
        break;
    }
}

impl Refinement<'_> {
    fn num_cells(&self) -> usize {
        self.best.packed.netlist.cells.len()
    }

    fn wns(&self) -> i32 {
        primary_wns(&self.best.report)
    }

    fn repair_setup(&mut self) {
        self.td_passes += repair_setup(&mut self.bench, &mut self.best);
    }

    /// Run post-route arrival-aware LUT pin swapping, accepting only on strict gain.
    fn swap_pins(&mut self) -> bool {
        let hpwl = self.hpwl;
        let swaps = self.best.try_pass(
            |design| self.pin_swapper.refine(&mut self.bench, design),
            |&swaps, new, old, old_pips| {
                let pips = new.pr.total_pips();
                swaps.is_some_and(|n| n > 0)
                    && td_candidate_better(&new.report, pips, hpwl, old, old_pips, hpwl)
            },
        );
        self.pin_swaps += swaps.flatten().unwrap_or(0);
        swaps.is_some()
    }

    /// Reroute the whole design for timing.
    fn reroute_all(&mut self) {
        if !has_critical_paths(&self.best.report) {
            return;
        }
        let target = self.bench.target;
        let mut pr = self.best.pr.clone();
        if let Err(err) = self.bench.router.route(
            target.route(&self.best.packed),
            &mut pr,
            report_criticality(&self.best.report),
            RouteOptions::new(32),
        ) {
            self.diagnostics
                .push(format!("full TD refine route failed ({err})"));
            return;
        }
        if let Err(err) = target.check(&self.best.packed, &pr) {
            self.bench.internal(format_args!(
                "full TD refine route reported success but failed archcheck ({err})"
            ));
            return;
        }
        match self.best.replace_routes(target, pr, timing_not_worse) {
            Ok(true) => self.td_passes += 1,
            Ok(false) => {}
            Err(err) => self.bench.sta_failed("a legal full TD refine route", &err),
        }
    }

    /// Re-place the best design for its current criticalities, then route and
    /// time it. `None` if that fails; the reason is recorded.
    fn replace(&mut self, seed: u64, reroute: Reroute) -> Option<Candidate> {
        let target = self.bench.target;
        let best = &self.best;
        let state = match self.placer.refine_timing_with_delay(
            target.view,
            target.arch,
            &best.packed,
            &self.state,
            seed,
            &best.report.net_criticality,
            &best.report.sink_criticality,
            self.clock_periods,
            self.delay_table,
        ) {
            Ok(state) => state,
            Err(err) => {
                self.bench
                    .internal(format_args!("TD refine placement failed ({err})"));
                return None;
            }
        };
        let placed = state.to_placed_routed();
        if reroute == Reroute::MovedNets
            && let Some(pr) = self.reroute_moved(&placed)
        {
            return self.timed(self.best.packed.clone(), pr, state, 0);
        }
        let free_pins = self.pin_swapper.collect_free_lut_pins(
            target.view,
            target.arch,
            &self.best.packed,
            &placed,
            &self.best.report.net_criticality,
            700,
        );
        match route_placement(
            target,
            self.bench.router,
            &self.pin_swapper,
            (self.best.packed.clone(), placed),
            report_criticality(&self.best.report),
            &free_pins,
        ) {
            Ok((packed, pr, moved)) => self.timed(packed, pr, state, moved),
            Err(RouteFailure::Route(err)) => {
                self.diagnostics
                    .push(format!("TD refine route failed ({err})"));
                None
            }
            Err(RouteFailure::Illegal(err)) => {
                self.bench.internal(format_args!(
                    "TD refine route reported success but failed archcheck ({err})"
                ));
                None
            }
        }
    }

    fn timed(
        &mut self,
        packed: PackedDesign,
        pr: PlacedRouted,
        state: PhysState,
        pin_swaps: usize,
    ) -> Option<Candidate> {
        match TimedDesign::new(self.bench.target, packed, pr) {
            Ok(design) => Some(Candidate {
                design,
                state,
                pin_swaps,
            }),
            Err(err) => {
                self.bench.sta_failed("a legal TD refine candidate", &err);
                None
            }
        }
    }

    /// Route `placed` from the routes of the best design if few nets moved.
    fn reroute_moved(&mut self, placed: &PlacedRouted) -> Option<PlacedRouted> {
        const MAX_INCREMENTAL_DIRTY_NETS: usize = 2048;

        let best = &self.best;
        let moved: BTreeSet<CellId> = placed
            .cell_to_bel
            .iter()
            .filter(|&(cell, bel)| best.pr.cell_to_bel.get(cell) != Some(bel))
            .map(|(&cell, _)| cell)
            .collect();
        let nets = &best.packed.netlist.nets;
        let dirty: BTreeSet<NetId> = nets
            .iter()
            .filter(|net| {
                let mut pins = net.driver.iter().chain(&net.users);
                pins.any(|pin| moved.contains(&pin.cell))
            })
            .map(|net| net.id)
            .collect();
        if dirty.is_empty()
            || dirty.len() > MAX_INCREMENTAL_DIRTY_NETS
            || dirty.len() * 4 >= nets.len()
        {
            return None;
        }
        let mut pr = placed.clone();
        for (&nid, pips) in &best.pr.net_pips {
            if !dirty.contains(&nid) {
                pr.net_pips.insert(nid, pips.clone());
            }
        }
        let target = self.bench.target;
        let dirty: Vec<NetId> = dirty.into_iter().collect();
        self.bench
            .router
            .reroute_nets(
                target.route(&best.packed),
                &mut pr,
                &dirty,
                report_criticality(&best.report),
                12,
            )
            .ok()?;
        match target.check(&best.packed, &pr) {
            Ok(()) => Some(pr),
            Err(err) => {
                self.bench.internal(format_args!(
                    "TD refine incremental reroute reported success but failed archcheck ({err})"
                ));
                None
            }
        }
    }

    /// Make a candidate the best design if [`td_candidate_better`] ranks it above.
    fn adopt_if_better(&mut self, candidate: Candidate) -> bool {
        let Candidate {
            design,
            state,
            pin_swaps,
        } = candidate;
        let hpwl = state.hpwl(self.bench.target.view, &design.packed.netlist);
        if !td_candidate_better(
            &design.report,
            design.pr.total_pips(),
            hpwl,
            &self.best.report,
            self.best.pr.total_pips(),
            self.hpwl,
        ) {
            return false;
        }
        self.best = design;
        self.state = state;
        self.hpwl = hpwl;
        self.pin_swaps += pin_swaps;
        self.td_place = true;
        true
    }

    fn run_default_effort(&mut self) {
        const TIGHT_MARGIN_PIN_SWAP_PS: i32 = 600;
        const TIGHT_MARGIN_TD_REFINE_PS: i32 = 400;

        let has_period = |r: &TimingReport| r.worst_reg_period_ps > 0;
        let small = self.num_cells() <= self.auto_tighten_max_cells;
        if self.wns() < 0 || (has_period(&self.best.report) && small) {
            self.repair_setup();
        }

        let timed = has_period(&self.best.report) && !self.best.report.net_criticality.is_empty();
        let auto_tighten = timed && small;
        let tight_margin = timed && self.wns() < TIGHT_MARGIN_PIN_SWAP_PS;

        if (self.wns() < 0 || auto_tighten || tight_margin)
            && self.swap_pins()
            && (self.wns() < TIGHT_MARGIN_PIN_SWAP_PS || auto_tighten)
        {
            self.repair_setup();
        }

        for round in 0..2 {
            let timed =
                has_period(&self.best.report) && !self.best.report.net_criticality.is_empty();
            if !(timed && (self.wns() < TIGHT_MARGIN_TD_REFINE_PS || auto_tighten)) {
                break;
            }
            let Some(mut candidate) = self.replace(10 + round, Reroute::MovedNets) else {
                break;
            };
            // Spend pin swaps only on a candidate within reach of the best design.
            let period = self.best.report.worst_reg_period_ps;
            let within_strike = period > 0
                && candidate.design.report.worst_reg_period_ps <= period + (period / 8).max(1_000);
            candidate.pin_swaps = if self.pin_swaps > 0 && within_strike {
                let swaps = self
                    .pin_swapper
                    .refine(&mut self.bench, &mut candidate.design);
                let Some(swaps) = swaps else {
                    break;
                };
                swaps
            } else {
                0
            };
            if !self.adopt_if_better(candidate) {
                break;
            }
        }

        if self.td_place && (self.wns() < TIGHT_MARGIN_PIN_SWAP_PS || auto_tighten) {
            self.swap_pins();
            self.repair_setup();
        }
    }

    fn run_high_effort(&mut self) {
        if self.wns() < 0 {
            self.repair_setup();
        }

        if self.best.report.worst_reg_period_ps > 0 && !self.best.report.net_criticality.is_empty()
        {
            for pass in 0..2 {
                let Some(mut candidate) = self.replace(10 + pass, Reroute::Everything) else {
                    break;
                };
                if primary_wns(&candidate.design.report) < 0 {
                    self.td_passes += repair_setup(&mut self.bench, &mut candidate.design);
                }
                if !self.adopt_if_better(candidate) || self.wns() >= 0 {
                    break;
                }
            }
        }

        self.reroute_all();
        self.swap_pins();
    }
}

/// Error for the last placement seed failing to route. If an earlier seed's
/// route passed the router but failed `archcheck`, that bug must not be
/// hidden behind the final (possibly ordinary) error.
fn terminal_seed_error(last: FlowError, internal_errors: &[String]) -> FlowError {
    if internal_errors.is_empty() {
        last
    } else {
        FlowError::Internal(format!(
            "{}; last placement seed failed: {last}",
            internal_errors.join("; ")
        ))
    }
}

/// Place, route, analyze, and refine using a single persistent [`RouterCtx`].
/// Worker count limits concurrency, not search effort. Even one worker evaluates
/// two seeds at fast effort or four otherwise for designs of at least 64 cells.
pub fn place_route_and_refine(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed_base: PackedDesign,
    lib: TechLibrary,
    sdc: &SdcConstraints,
    effort: Effort,
    threads: usize,
) -> FlowResult<PnrOutcome> {
    place_route_and_refine_with_config(
        view,
        arch,
        packed_base,
        lib,
        sdc,
        FlowConfig::from_effort(effort, threads),
    )
}

/// Place the initial seeds and rank them, best first.
fn place_seeds(
    prepared: &PreparedPlacement<'_>,
    placer: &AnalyticalPlacer,
    view: &dyn DeviceView,
    packed: &PackedDesign,
    seeds: &[u64],
    threads: usize,
) -> FlowResult<Vec<PhysState>> {
    if let &[seed] = seeds {
        return Ok(vec![prepared.place(placer, seed)?]);
    }
    type SeedPlacement = (u64, PhysState, Option<i32>, i32, u64);
    let evaluate = |seed| -> Result<SeedPlacement, siloom_place::PlaceError> {
        let st = prepared.place(placer, seed)?;
        let (wns, worst_reg) = prepared.wns_and_period(&st);
        let hpwl = st.hpwl(view, &packed.netlist);
        Ok((seed, st, wns, worst_reg, hpwl))
    };
    let mut results = Vec::with_capacity(seeds.len());
    for batch in seeds.chunks(threads.max(1)) {
        std::thread::scope(|s| {
            let handles: Vec<_> = batch[1..]
                .iter()
                .map(|&seed| s.spawn(move || evaluate(seed)))
                .collect();
            results.push(evaluate(batch[0]));
            results.extend(
                handles
                    .into_iter()
                    .map(|h| h.join().expect("placement seed worker panicked")),
            );
        });
    }
    let mut placed: Vec<SeedPlacement> = Vec::with_capacity(results.len());
    let mut first_err = None;
    for result in results {
        match result {
            Ok(seed) => placed.push(seed),
            Err(err) => first_err = first_err.or(Some(err)),
        }
    }
    if placed.is_empty()
        && let Some(err) = first_err
    {
        return Err(err.into());
    }
    let min_hpwl = placed.iter().map(|s| s.4).min().unwrap_or(0);
    let hpwl_cap = min_hpwl.saturating_add(min_hpwl / 20);
    let all_have_wns = placed.iter().all(|s| s.2.is_some());
    placed.sort_by_key(|&(seed, _, wns, worst_reg, hpwl)| {
        let over_cap = hpwl > hpwl_cap;
        let primary = match (all_have_wns, wns) {
            (true, Some(w)) => (0u8, std::cmp::Reverse(w), 0i32),
            _ => (
                1u8,
                std::cmp::Reverse(0i32),
                if worst_reg > 0 { worst_reg } else { i32::MAX },
            ),
        };
        (over_cap, primary, hpwl, seed)
    });
    Ok(placed.into_iter().map(|(_, st, _, _, _)| st).collect())
}

/// Run placement, routing, and effort-scheduled timing refinement using explicit [`FlowConfig`].
pub fn place_route_and_refine_with_config(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed_base: PackedDesign,
    lib: TechLibrary,
    sdc: &SdcConstraints,
    config: FlowConfig,
) -> FlowResult<PnrOutcome> {
    let effort = config.effort;
    let threads = config.threads;
    let target = Target { view, arch, sdc };
    let seed_at = |offset: u64| config.seed.unwrap_or(1).wrapping_add(offset);
    let placer = AnalyticalPlacer::default();
    // A single worker executes the same routing batches and seed search as many.
    let delay_table = DelayTable::build(view, arch);
    let mut router = RouterCtx::with_delay_table(view, arch, delay_table.clone(), threads);
    let mut timings = StageTimings::default();

    let clock_periods = siloom_sta::resolve_clock_periods(arch, &packed_base.netlist, sdc);

    let t_place = Instant::now();
    let prepared = PreparedPlacement::new(view, arch, &packed_base, &clock_periods, &delay_table);
    let num_seeds: u64 = if packed_base.netlist.cells.len() < config.single_seed_cell_threshold {
        1
    } else if effort == Effort::Fast {
        2
    } else {
        4
    };
    let initial: Vec<u64> = (0..num_seeds).map(seed_at).collect();
    let ranked = place_seeds(&prepared, &placer, view, &packed_base, &initial, threads)?;
    timings.place_ms = t_place.elapsed().as_millis();

    let t_route = Instant::now();
    let pin_swapper = PhysicalPinSwapper::with_library(lib);
    let fresh = (num_seeds..num_seeds + MAX_FALLBACK_SEEDS).map(seed_at);
    let mut seeds = SeedSource::new(ranked, fresh.collect());
    let mut place_seed = |seed: u64| prepared.place(&placer, seed);
    let mut internal_errors: Vec<String> = Vec::new();
    let mut state = seeds.first();
    let (packed, pr, pin_swaps) = loop {
        let mut packed = packed_base.clone();
        let placed = state.to_placed_routed();
        let swaps = pin_swapper.assign_pins_preroute_with_delay(
            view,
            arch,
            &mut packed,
            &placed,
            &delay_table,
        );
        let (mut net_crit, sink_crit) =
            prepared.sink_criticality_with_packed(&packed, &state, &clock_periods);
        net_crit.retain(|_, c| *c >= 600);
        let free_pins =
            pin_swapper.collect_free_lut_pins(view, arch, &packed, &placed, &net_crit, 700);
        let failure = match route_placement(
            target,
            &mut router,
            &pin_swapper,
            (packed, placed),
            Criticality::new(&net_crit, &sink_crit),
            &free_pins,
        ) {
            Ok((packed, pr, moved)) => break (packed, pr, swaps + moved),
            Err(failure) => failure,
        };
        let (what, reseed) = match &failure {
            // A missing BEL pin is a property of the netlist, not of the placement.
            RouteFailure::Route(err) => (
                format!("did not route ({err})"),
                !matches!(err, RouteError::MissingPin { .. }),
            ),
            RouteFailure::Illegal(err) => (format!("failed archcheck ({err})"), true),
        };
        let next = seeds.next(&what, reseed, &mut place_seed);
        let err: FlowError = match failure {
            RouteFailure::Route(err) => err.into(),
            RouteFailure::Illegal(err) => {
                if next.is_some() {
                    internal_errors.push(format!(
                        "initial route reported success but failed archcheck ({err}); \
                         trying the next placement seed"
                    ));
                }
                err.into()
            }
        };
        match next {
            Some(next) => state = next,
            None => return Err(seeds.exhausted(terminal_seed_error(err, &internal_errors))),
        }
    };
    let hpwl = state.hpwl(view, &packed.netlist);
    // Fallback seed placement counts as placement, not routing.
    timings.place_ms += seeds.fallback_place.as_millis();
    timings.route_ms = t_route
        .elapsed()
        .saturating_sub(seeds.fallback_place)
        .as_millis();
    let mut diagnostics = seeds.diagnostics;
    if let Some((cpu, gpu, cached)) = router.lookahead_fields() {
        diagnostics.push(format!(
            "initial lookahead fields: cpu={cpu} gpu={gpu} cached={cached}"
        ));
    }

    let t_sta = Instant::now();
    let best = TimedDesign::new(target, packed, pr)?;
    timings.sta_ms = t_sta.elapsed().as_millis();
    let (initial_reg_fmax, initial_wns) = (best.report.reg_to_reg_fmax_mhz, best.report.wns_ps);

    let t_refine = Instant::now();
    let mut run = Refinement {
        bench: Workbench {
            target,
            router: &mut router,
            internal_errors,
        },
        placer: &placer,
        delay_table: &delay_table,
        clock_periods: &clock_periods,
        pin_swapper,
        diagnostics,
        auto_tighten_max_cells: config.auto_tighten_max_cells,
        best,
        state,
        hpwl,
        pin_swaps,
        td_place: false,
        td_passes: 0,
    };
    match effort {
        Effort::Fast => {}
        Effort::Default => run.run_default_effort(),
        Effort::High => run.run_high_effort(),
    }
    if effort != Effort::Fast {
        repair_hold(&mut run.bench, &mut run.best);
        timings.refine_ms = t_refine.elapsed().as_millis();
    }

    let route_stats = run.bench.router.last_stats();
    let legal = archcheck_into(view, arch, run.best.packed, run.best.pr)?;
    let one_hop_delay_ps =
        delay_table.est_delay_ps(TileCoord { x: 0, y: 0 }, TileCoord { x: 1, y: 1 });
    Ok(PnrOutcome {
        legal,
        hpwl: run.hpwl,
        one_hop_delay_ps,
        report: run.best.report,
        initial_reg_fmax,
        initial_wns,
        pin_swaps: run.pin_swaps,
        td_place: run.td_place,
        td_passes: run.td_passes,
        timings,
        route_stats,
        diagnostics: run.diagnostics,
        internal_errors: run.bench.internal_errors,
    })
}

impl PnrOutcome {
    /// Try a device-local routing alternative without disturbing the baseline.
    /// The view must preserve all existing BEL, wire and switch IDs. A fresh
    /// router and full STA avoid carrying topology caches across views.
    pub fn reroute_on(
        &self,
        view: &dyn DeviceView,
        arch: &dyn Arch,
        net: NetId,
        sdc: &SdcConstraints,
        threads: usize,
    ) -> FlowResult<Self> {
        let (packed, mut pr) = self.legal.clone().into_parts();
        let mut router = RouterCtx::new(view, arch, threads);
        router.reroute_nets(
            RouteTarget::new(view, arch, &packed),
            &mut pr,
            &[net],
            crate::report_criticality(&self.report),
            8,
        )?;
        let legal = archcheck_into(view, arch, packed, pr)?;
        let report =
            StaEngine::default().full_analyze(view, arch, legal.packed(), legal.pr(), sdc)?;
        Ok(Self {
            legal,
            report,
            hpwl: self.hpwl,
            one_hop_delay_ps: self.one_hop_delay_ps,
            initial_reg_fmax: self.initial_reg_fmax,
            initial_wns: self.initial_wns,
            pin_swaps: self.pin_swaps,
            td_place: self.td_place,
            td_passes: self.td_passes,
            timings: self.timings,
            route_stats: self.route_stats,
            diagnostics: self.diagnostics.clone(),
            internal_errors: self.internal_errors.clone(),
        })
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn hold_repair_detours_short_path_to_fix_hold_without_breaking_setup() {
        use siloom_ir::{Netlist, PortDir, Signal, TopPort};
        use siloom_physdb::{ChipDb, MockArch, PackedDesign};
        use siloom_sta::SdcConstraints;
        use siloom_synth::TechLibrary;

        let db = ChipDb::mock_grid(6, 6);
        let arch = MockArch;
        let mut nl = Netlist::new("hold_fix");
        let clk = nl.add_net("clk");
        nl.nets[clk].is_clock = true;
        nl.top_ports.push(TopPort {
            name: "clk".to_owned(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(clk)],
            range: Default::default(),
        });
        let clk_iob = nl.add_cell("u_clk_iob", "IOB");
        nl.connect(clk_iob, "O", PortDir::Output, clk).unwrap();

        let q0 = nl.add_net("q0");
        let d0 = nl.add_cell("d0", "DFF");
        let d1 = nl.add_cell("d1", "DFF");
        nl.connect(d0, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d0, "Q", PortDir::Output, q0).unwrap();
        nl.connect(d1, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(d1, "D", PortDir::Input, q0).unwrap();

        let packed = PackedDesign::from_netlist(nl);
        // Set hold uncertainty high enough that the direct shortest route fails hold,
        // while a 10 ns period leaves ample setup headroom for a routed detour.
        let sdc = SdcConstraints::parse_subset(
            "create_clock -period 10.0 clk\n\
             set_clock_uncertainty -hold 0.5 [get_clocks clk]\n",
        )
        .unwrap();

        let fast = crate::place_route_and_refine(
            &db,
            &arch,
            packed.clone(),
            TechLibrary::default(),
            &sdc,
            crate::Effort::Fast,
            1,
        )
        .unwrap();
        let default = crate::place_route_and_refine(
            &db,
            &arch,
            packed,
            TechLibrary::default(),
            &sdc,
            crate::Effort::Default,
            1,
        )
        .unwrap();
        assert!(
            fast.report.whs_ps < 0,
            "fast path should exhibit hold violation before repair (got {} ps)",
            fast.report.whs_ps
        );
        assert!(
            default.report.whs_ps > fast.report.whs_ps,
            "hold repair should improve whs_ps ({} -> {})",
            fast.report.whs_ps,
            default.report.whs_ps
        );
        assert!(
            default.report.wns_ps >= 0,
            "hold repair must not break setup (wns={} ps)",
            default.report.wns_ps
        );
    }
}
