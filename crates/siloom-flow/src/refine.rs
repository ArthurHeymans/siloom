//! Placement, routing, and closed-loop timing-driven refinement orchestration.

use crate::physopt::PhysicalPinSwapper;
use crate::{
    Effort, FlowError, FlowResult, PnrOutcome, StageTimings, primary_wns, report_criticality,
    sta_rejects_candidate, td_candidate_better, timing_not_worse,
};
use siloom_ir::{CellId, NetId};
use siloom_physdb::{
    Arch, DelayTable, DeviceView, PackedDesign, PlacedRouted, archcheck, archcheck_into,
};
use siloom_place::{
    AnalyticalPlacer, PhysState, placement_sink_criticality_with_clocks_and_delay,
    placement_wns_and_period_with_delay,
};
use siloom_route::{Criticality, FreePinAlts, RouteOptions, RouteTarget, RouterCtx};
use siloom_sta::{SdcConstraints, StaEngine, StaError, TimingReport};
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

/// A timing-driven re-placement of the best design, not yet routed.
struct TdCandidate {
    state: PhysState,
    packed: PackedDesign,
    pr: PlacedRouted,
    free_pins: FreePinAlts,
}

/// Shared state for post-route timing-driven refinement passes.
struct RefineSession<'a> {
    view: &'a dyn DeviceView,
    arch: &'a dyn Arch,
    placer: &'a AnalyticalPlacer,
    delay_table: &'a DelayTable,
    clock_periods: &'a BTreeMap<NetId, i32>,
    sdc: &'a SdcConstraints,
    pin_swapper: PhysicalPinSwapper,
    router_ctx: &'a mut RouterCtx,
    sta: &'a mut StaEngine,
    best_packed: PackedDesign,
    best_state: PhysState,
    best_pr: PlacedRouted,
    best_hpwl: u64,
    report: TimingReport,
    best_pin_swaps: usize,
    td_place: bool,
    td_passes: usize,
    diagnostics: Vec<String>,
    internal_errors: Vec<String>,
    auto_tighten_max_cells: usize,
}

impl<'a> RefineSession<'a> {
    /// Record a bug caught by an independent check; see
    /// [`PnrOutcome::internal_errors`].
    fn internal(&mut self, what: std::fmt::Arguments<'_>) {
        self.internal_errors.push(what.to_string());
    }

    /// STA failed on a legal candidate: a bug unless the failure is specific
    /// to that candidate (see [`sta_rejects_candidate`]), which is an
    /// ordinary rejection.
    fn candidate_sta_failed(&mut self, what: &str, err: &StaError) {
        if !sta_rejects_candidate(err) {
            self.internal(format_args!("STA failed on {what} ({err})"));
        }
    }

    /// A refinement step returned an error after the design was legal.
    fn candidate_step_failed(&mut self, what: &str, err: &FlowError) {
        if !matches!(err, FlowError::Sta(sta) if sta_rejects_candidate(sta)) {
            self.internal(format_args!("{what} failed ({err})"));
        }
    }

    /// Re-sync the shared STA cache with `best_pr` after rejecting a candidate
    /// that was analyzed with it.
    fn resync_sta(&mut self, after: &str) {
        if let Err(err) = self.sta.full_analyze(
            self.view,
            self.arch,
            &self.best_packed,
            &self.best_pr,
            self.sdc,
        ) {
            self.internal(format_args!(
                "STA failed re-analyzing the accepted design after {after} ({err})"
            ));
        }
    }

    /// Speculatively run `reroute_fn` on `pr`, using the router's complete
    /// changed-net delta (including any neighbouring nets displaced by
    /// congestion) for both incremental STA and exact rollback on rejection.
    fn try_dirty_reroute(
        &mut self,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        report: &mut TimingReport,
        reroute_fn: impl FnOnce(
            &mut RouterCtx,
            &mut PlacedRouted,
            &TimingReport,
        ) -> Result<siloom_route::RouteDiff, siloom_route::RouteError>,
    ) -> bool {
        let prev_pips_count = pr.total_pips();
        let Ok(mut diff) = reroute_fn(self.router_ctx, pr, report) else {
            return false;
        };
        // Placement and pins are fixed here. Identical routes imply the same
        // legal design and timing, even if the router visited many nets.
        if diff.is_empty() {
            return false;
        }
        if let Err(err) = archcheck(self.view, self.arch, packed, pr) {
            self.internal(format_args!(
                "incremental reroute reported success but failed archcheck ({err})"
            ));
            diff.rollback(pr);
            return false;
        }
        match self.sta.incremental_update(
            self.view,
            self.arch,
            packed,
            pr,
            self.sdc,
            diff.touched(),
        ) {
            Ok(cand_report)
                if td_candidate_better(
                    &cand_report,
                    pr.total_pips(),
                    0,
                    report,
                    prev_pips_count,
                    0,
                ) =>
            {
                *report = cand_report;
                return true;
            }
            Ok(_) => {}
            Err(err) => self.candidate_sta_failed("a legal incremental reroute", &err),
        }
        diff.rollback(pr);
        // Restore STA's cached physical cone for every net touched by the trial.
        if let Err(err) =
            self.sta
                .incremental_update(self.view, self.arch, packed, pr, self.sdc, diff.touched())
        {
            self.internal(format_args!(
                "STA failed restoring the design after a rejected reroute ({err})"
            ));
        }
        false
    }

    /// Incremental timing-driven repair: rip up and reroute only the most
    /// critical nets (`crit >= 800`) using the persistent [`RouterCtx`],
    /// accepting only on strict improvement.
    fn incremental_timing_repair_on(
        &mut self,
        packed: &PackedDesign,
        pr: &mut PlacedRouted,
        report: &mut TimingReport,
    ) -> usize {
        const CRIT_THRESHOLD: u32 = 800;
        const MAX_REPAIR_NETS: usize = 32;
        const MAX_REPAIR_FANOUT: usize = 64;
        const MAX_FALLBACK_NETS: usize = 4;
        const MAX_PASSES: usize = 2;

        if report.reg_to_reg_fmax_mhz == 0 || report.net_criticality.is_empty() {
            return 0;
        }
        let stop_when_met = primary_wns(report) < 0;
        let mut total_accepted = 0usize;

        for _pass in 0..MAX_PASSES {
            let mut crit_nets: Vec<(u32, NetId)> = report
                .net_criticality
                .iter()
                .filter_map(|(&nid, &c)| {
                    let fanout = packed.netlist.nets[nid].users.len();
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
            let view = self.view;
            let arch = self.arch;
            if self.try_dirty_reroute(packed, pr, report, |rctx, pr_mut, rep| {
                rctx.reroute_nets(
                    RouteTarget::new(view, arch, packed),
                    pr_mut,
                    &dirty,
                    report_criticality(rep),
                    10,
                )
            }) {
                total_accepted += 1;
                if stop_when_met && primary_wns(report) >= 0 {
                    break;
                }
                continue;
            }

            // Tier 2: batch did not strictly improve; try the top individual nets.
            let mut pass_accepted = 0usize;
            for &nid in dirty.iter().take(MAX_FALLBACK_NETS) {
                let single = [nid];
                if self.try_dirty_reroute(packed, pr, report, |rctx, pr_mut, rep| {
                    rctx.reroute_nets(
                        RouteTarget::new(view, arch, packed),
                        pr_mut,
                        &single,
                        report_criticality(rep),
                        10,
                    )
                }) {
                    pass_accepted += 1;
                    if stop_when_met && primary_wns(report) >= 0 {
                        break;
                    }
                }
            }
            total_accepted += pass_accepted;
            if pass_accepted == 0 || (stop_when_met && primary_wns(report) >= 0) {
                break;
            }
        }

        // Single-branch ripup for top critical sinks on high-fanout nets.
        let mut hf_sinks: Vec<(u32, NetId, siloom_physdb::WireId)> = Vec::new();
        for net in &packed.netlist.nets {
            if net.is_clock || net.users.len() <= MAX_REPAIR_FANOUT {
                continue;
            }
            for u in &net.users {
                if let Some(&c) = report.sink_criticality.get(&(u.cell, u.port))
                    && c >= 900
                    && let Some(&bel) = pr.cell_to_bel.get(&u.cell)
                    && let Some(wire) = self
                        .view
                        .bel_pin_wire(bel, packed.physical_pin(u.cell, u.port))
                {
                    hf_sinks.push((c, net.id, wire));
                }
            }
        }
        hf_sinks.sort_by_key(|&(c, nid, w)| (std::cmp::Reverse(c), nid, w));
        hf_sinks.dedup_by_key(|&mut (_, nid, w)| (nid, w));
        let view = self.view;
        let arch = self.arch;
        for (_, nid, sink_wire) in hf_sinks.into_iter().take(4) {
            if self.try_dirty_reroute(packed, pr, report, |rctx, pr_mut, rep| {
                rctx.reroute_sink_branch(
                    RouteTarget::new(view, arch, packed),
                    pr_mut,
                    nid,
                    sink_wire,
                    report_criticality(rep),
                    8,
                )
            }) {
                total_accepted += 1;
                if stop_when_met && primary_wns(report) >= 0 {
                    break;
                }
            }
        }

        total_accepted
    }

    fn run_incremental_repair(&mut self) -> usize {
        // Temporarily move `best_packed`, `best_pr`, `report` via split borrows.
        let mut pr = std::mem::take(&mut self.best_pr);
        let mut report = std::mem::replace(&mut self.report, empty_report());
        let packed = std::mem::replace(
            &mut self.best_packed,
            PackedDesign::from_netlist(siloom_ir::Netlist::new("")),
        );
        let accepted = self.incremental_timing_repair_on(&packed, &mut pr, &mut report);
        self.best_packed = packed;
        self.best_pr = pr;
        self.report = report;
        self.td_passes += accepted;
        accepted
    }

    /// Run post-route arrival-aware LUT pin swapping, accepting only on strict gain.
    fn try_post_route_pin_swap(&mut self) -> bool {
        let mut post_packed = self.best_packed.clone();
        let mut post_pr = self.best_pr.clone();
        let mut post_sta = StaEngine::default();
        match self.pin_swapper.run_routed_aware_with_ctx(
            self.view,
            self.arch,
            &mut post_packed,
            &mut post_pr,
            self.sdc,
            &mut post_sta,
            self.router_ctx,
        ) {
            Ok(routed_swaps) if routed_swaps > 0 => {
                if let Err(err) = archcheck(self.view, self.arch, &post_packed, &post_pr) {
                    self.internal(format_args!(
                        "post-route pin swap produced a design that failed archcheck ({err})"
                    ));
                    return false;
                }
                match post_sta.full_analyze(self.view, self.arch, &post_packed, &post_pr, self.sdc)
                {
                    Ok(post_report)
                        if td_candidate_better(
                            &post_report,
                            post_pr.total_pips(),
                            self.best_hpwl,
                            &self.report,
                            self.best_pr.total_pips(),
                            self.best_hpwl,
                        ) =>
                    {
                        self.best_packed = post_packed;
                        self.best_pr = post_pr;
                        self.report = post_report;
                        *self.sta = post_sta;
                        self.best_pin_swaps += routed_swaps;
                        return true;
                    }
                    Ok(_) => {}
                    Err(err) => self.candidate_sta_failed("a legal post-route pin swap", &err),
                }
            }
            Ok(_) => {}
            Err(err) => self.candidate_step_failed("post-route pin swap", &err),
        }
        false
    }

    /// Full timing-driven reroute pass (used in `Effort::High`).
    fn run_full_timing_refine(&mut self, max_passes: usize) {
        for _ in 0..max_passes {
            if self.report.reg_to_reg_fmax_mhz == 0 || self.report.net_criticality.is_empty() {
                break;
            }
            let mut cand = self.best_pr.clone();
            if let Err(err) = self.router_ctx.route(
                RouteTarget::new(self.view, self.arch, &self.best_packed),
                &mut cand,
                report_criticality(&self.report),
                RouteOptions::new(32).parallel(true),
            ) {
                self.diagnostics
                    .push(format!("full TD refine route failed ({err})"));
                break;
            }
            if let Err(err) = archcheck(self.view, self.arch, &self.best_packed, &cand) {
                self.internal(format_args!(
                    "full TD refine route reported success but failed archcheck ({err})"
                ));
                break;
            }
            let cand_report = match self.sta.full_analyze(
                self.view,
                self.arch,
                &self.best_packed,
                &cand,
                self.sdc,
            ) {
                Ok(report) => report,
                Err(err) => {
                    self.candidate_sta_failed("a legal full TD refine route", &err);
                    self.resync_sta("a failed full TD refine analysis");
                    break;
                }
            };
            if !timing_not_worse(&cand_report, &self.report) {
                self.resync_sta("a rejected full TD refine");
                break;
            }
            let unchanged = cand.net_pips == self.best_pr.net_pips;
            self.best_pr = cand;
            self.report = cand_report;
            self.td_passes += 1;
            if unchanged {
                break;
            }
        }
    }

    /// Re-place the best design driven by the current criticalities, or `None`
    /// (recorded as an internal error) when the placer fails.
    fn td_replace(&mut self, seed: u64) -> Option<TdCandidate> {
        let state = match self.placer.refine_timing_with_delay(
            self.view,
            self.arch,
            &self.best_packed,
            &self.best_state,
            seed,
            &self.report.net_criticality,
            &self.report.sink_criticality,
            self.clock_periods,
            self.delay_table,
        ) {
            Ok(state) => state,
            Err(err) => {
                self.internal(format_args!("TD refine placement failed ({err})"));
                return None;
            }
        };
        let packed = self.best_packed.clone();
        let pr = state.to_placed_routed();
        let free_pins = self.pin_swapper.collect_free_lut_pins(
            self.view,
            self.arch,
            &packed,
            &pr,
            &self.report.net_criticality,
            700,
        );
        Some(TdCandidate {
            state,
            packed,
            pr,
            free_pins,
        })
    }

    /// Make a routed and analyzed re-placement the best design if
    /// [`td_candidate_better`] ranks it above the current one.
    fn adopt_if_better(
        &mut self,
        cand: TdCandidate,
        report: TimingReport,
        pin_swaps: usize,
    ) -> bool {
        let hpwl = cand.state.hpwl(self.view, &cand.packed.netlist);
        if !td_candidate_better(
            &report,
            cand.pr.total_pips(),
            hpwl,
            &self.report,
            self.best_pr.total_pips(),
            self.best_hpwl,
        ) {
            return false;
        }
        self.best_state = cand.state;
        self.best_packed = cand.packed;
        self.best_pr = cand.pr;
        self.best_hpwl = hpwl;
        self.report = report;
        self.best_pin_swaps += pin_swaps;
        self.td_place = true;
        true
    }

    fn run_default_effort(&mut self) {
        const TIGHT_MARGIN_PIN_SWAP_PS: i32 = 600;
        const TIGHT_MARGIN_TD_REFINE_PS: i32 = 400;
        const MAX_INCREMENTAL_DIRTY_NETS: usize = 2048;

        if primary_wns(&self.report) < 0
            || (self.report.worst_reg_period_ps > 0
                && self.best_packed.netlist.cells.len() <= self.auto_tighten_max_cells)
        {
            self.run_incremental_repair();
        }

        let auto_tighten = self.report.worst_reg_period_ps > 0
            && !self.report.net_criticality.is_empty()
            && self.best_packed.netlist.cells.len() <= self.auto_tighten_max_cells;
        let tight_margin = self.report.worst_reg_period_ps > 0
            && !self.report.net_criticality.is_empty()
            && primary_wns(&self.report) < TIGHT_MARGIN_PIN_SWAP_PS;

        if (primary_wns(&self.report) < 0 || auto_tighten || tight_margin)
            && self.try_post_route_pin_swap()
            && (primary_wns(&self.report) < TIGHT_MARGIN_PIN_SWAP_PS || auto_tighten)
        {
            self.run_incremental_repair();
        }

        let max_td_rounds: u64 =
            if primary_wns(&self.report) < TIGHT_MARGIN_TD_REFINE_PS || auto_tighten {
                2
            } else {
                0
            };

        for refine_round in 0..max_td_rounds {
            if !(self.report.worst_reg_period_ps > 0
                && !self.report.net_criticality.is_empty()
                && (primary_wns(&self.report) < TIGHT_MARGIN_TD_REFINE_PS || auto_tighten))
            {
                break;
            }
            let Some(mut cand) = self.td_replace(10 + refine_round) else {
                break;
            };

            let mut dirty_cells: BTreeSet<CellId> = BTreeSet::new();
            for (&cid, &bel) in &cand.pr.cell_to_bel {
                if self.best_pr.cell_to_bel.get(&cid) != Some(&bel) {
                    dirty_cells.insert(cid);
                }
            }
            let dirty_nets: Vec<NetId> = cand
                .packed
                .netlist
                .nets
                .iter()
                .filter(|net| {
                    net.driver
                        .as_ref()
                        .is_some_and(|d| dirty_cells.contains(&d.cell))
                        || net.users.iter().any(|u| dirty_cells.contains(&u.cell))
                })
                .map(|net| net.id)
                .collect();

            let mut routed_ok = false;
            if !dirty_nets.is_empty()
                && dirty_nets.len() <= MAX_INCREMENTAL_DIRTY_NETS
                && dirty_nets.len() * 4 < cand.packed.netlist.nets.len()
            {
                let dirty_set: BTreeSet<NetId> = dirty_nets.iter().copied().collect();
                let mut inc_pr = cand.pr.clone();
                for (&nid, pips) in &self.best_pr.net_pips {
                    if !dirty_set.contains(&nid) {
                        inc_pr.net_pips.insert(nid, pips.clone());
                    }
                }
                if self
                    .router_ctx
                    .reroute_nets(
                        RouteTarget::new(self.view, self.arch, &cand.packed),
                        &mut inc_pr,
                        &dirty_nets,
                        report_criticality(&self.report),
                        12,
                    )
                    .is_ok()
                {
                    match archcheck(self.view, self.arch, &cand.packed, &inc_pr) {
                        Ok(()) => {
                            cand.pr = inc_pr;
                            routed_ok = true;
                        }
                        Err(err) => self.internal(format_args!(
                            "TD refine incremental reroute reported success but failed \
                             archcheck ({err})"
                        )),
                    }
                }
            }
            if !routed_ok
                && self
                    .router_ctx
                    .route(
                        RouteTarget::new(self.view, self.arch, &cand.packed),
                        &mut cand.pr,
                        report_criticality(&self.report),
                        RouteOptions::new(32)
                            .parallel(true)
                            .free_pins(&cand.free_pins),
                    )
                    .is_ok()
            {
                let chosen = self.router_ctx.take_pin_moves();
                self.pin_swapper
                    .apply_chosen_pin_moves(&mut cand.packed, &chosen);
                match archcheck(self.view, self.arch, &cand.packed, &cand.pr) {
                    Ok(()) => routed_ok = true,
                    Err(err) => self.internal(format_args!(
                        "TD refine route reported success but failed archcheck ({err})"
                    )),
                }
            }

            let mut accepted_round = false;
            let mut cand_sta = StaEngine::default();
            let cand_report = if routed_ok {
                match cand_sta.full_analyze(self.view, self.arch, &cand.packed, &cand.pr, self.sdc)
                {
                    Ok(report) => Some(report),
                    Err(err) => {
                        self.candidate_sta_failed("a legal TD refine candidate", &err);
                        None
                    }
                }
            } else {
                None
            };
            if let Some(mut cand_report) = cand_report {
                let mut cand_swaps = 0usize;
                // A pin-swap step that corrupts the candidate leaves it with a
                // stale report, so the whole round must be rejected.
                let mut cand_valid = true;
                let within_strike = self.report.worst_reg_period_ps > 0
                    && cand_report.worst_reg_period_ps
                        <= self.report.worst_reg_period_ps
                            + (self.report.worst_reg_period_ps / 8).max(1_000);
                if self.best_pin_swaps > 0 && within_strike {
                    match self.pin_swapper.run_routed_aware_with_ctx(
                        self.view,
                        self.arch,
                        &mut cand.packed,
                        &mut cand.pr,
                        self.sdc,
                        &mut cand_sta,
                        self.router_ctx,
                    ) {
                        Ok(rs) if rs > 0 => {
                            if let Err(err) =
                                archcheck(self.view, self.arch, &cand.packed, &cand.pr)
                            {
                                cand_valid = false;
                                self.internal(format_args!(
                                    "TD refine pin swap produced a design that failed \
                                     archcheck ({err})"
                                ));
                            } else {
                                match cand_sta.full_analyze(
                                    self.view,
                                    self.arch,
                                    &cand.packed,
                                    &cand.pr,
                                    self.sdc,
                                ) {
                                    Ok(swapped_rep) => {
                                        cand_swaps += rs;
                                        cand_report = swapped_rep;
                                    }
                                    Err(err) => {
                                        cand_valid = false;
                                        self.candidate_sta_failed(
                                            "a legal TD refine pin swap",
                                            &err,
                                        );
                                    }
                                }
                            }
                        }
                        Ok(_) => {}
                        Err(err) => {
                            cand_valid = false;
                            self.candidate_step_failed("TD refine pin swap", &err);
                        }
                    }
                }
                if cand_valid && self.adopt_if_better(cand, cand_report, cand_swaps) {
                    *self.sta = cand_sta;
                    accepted_round = true;
                }
            }
            if !accepted_round {
                break;
            }
        }

        if self.td_place && (primary_wns(&self.report) < TIGHT_MARGIN_PIN_SWAP_PS || auto_tighten) {
            self.try_post_route_pin_swap();
            self.run_incremental_repair();
        }
    }

    fn run_high_effort(&mut self) {
        if primary_wns(&self.report) < 0 {
            self.run_incremental_repair();
        }

        if self.report.worst_reg_period_ps > 0 && !self.report.net_criticality.is_empty() {
            for pass in 0..2u64 {
                let Some(mut cand) = self.td_replace(10 + pass) else {
                    break;
                };
                if let Err(err) = self.router_ctx.route(
                    RouteTarget::new(self.view, self.arch, &cand.packed),
                    &mut cand.pr,
                    report_criticality(&self.report),
                    RouteOptions::new(32)
                        .parallel(true)
                        .free_pins(&cand.free_pins),
                ) {
                    self.diagnostics
                        .push(format!("TD refine route failed ({err})"));
                    break;
                }
                let chosen = self.router_ctx.take_pin_moves();
                let moved = self
                    .pin_swapper
                    .apply_chosen_pin_moves(&mut cand.packed, &chosen);
                if let Err(err) = archcheck(self.view, self.arch, &cand.packed, &cand.pr) {
                    self.internal(format_args!(
                        "TD refine route reported success but failed archcheck ({err})"
                    ));
                    break;
                }
                let mut cand_report = match self.sta.full_analyze(
                    self.view,
                    self.arch,
                    &cand.packed,
                    &cand.pr,
                    self.sdc,
                ) {
                    Ok(r) => r,
                    Err(err) => {
                        self.candidate_sta_failed("a legal TD refine candidate", &err);
                        self.resync_sta("a failed TD refine analysis");
                        break;
                    }
                };
                if primary_wns(&cand_report) < 0 {
                    let extra = self.incremental_timing_repair_on(
                        &cand.packed,
                        &mut cand.pr,
                        &mut cand_report,
                    );
                    self.td_passes += extra;
                }
                if !self.adopt_if_better(cand, cand_report, moved) {
                    self.resync_sta("a rejected TD refine candidate");
                    break;
                }
                if primary_wns(&self.report) >= 0 {
                    break;
                }
            }
        }

        self.run_full_timing_refine(1);
        self.try_post_route_pin_swap();
    }

    /// Repair negative hold slack without introducing or worsening setup violations.
    fn run_hold_repair(&mut self) {
        if self.report.whs_ps >= 0 {
            return;
        }
        const MAX_HOLD_FIXES: usize = 16;
        let Ok(initial) = self.sta.full_analyze_detailed(
            self.view,
            self.arch,
            &self.best_packed,
            &self.best_pr,
            self.sdc,
            0,
        ) else {
            return;
        };
        let mut details = initial.details;
        'repair: for _ in 0..MAX_HOLD_FIXES {
            if self.report.whs_ps >= 0 {
                break;
            }
            let mut violators: Vec<_> = details
                .sink_hold_slack_ps
                .into_iter()
                .filter(|&(_, s)| s < 0)
                .collect();
            if violators.is_empty() {
                break;
            }
            violators.sort_by(|a, b| a.1.cmp(&b.1).then_with(|| a.0.cmp(&b.0)));

            for ((cid, port_name), hold_slack) in violators {
                let Some(cell) = self.best_packed.netlist.cells.get(cid.0 as usize) else {
                    continue;
                };
                let Some(p) = cell
                    .ports
                    .iter()
                    .find(|p| self.best_packed.netlist.interner.resolve(p.port) == port_name)
                else {
                    continue;
                };
                let siloom_ir::Signal::Net(nid) = p.signal else {
                    continue;
                };
                let Some(&bel) = self.best_pr.cell_to_bel.get(&cid) else {
                    continue;
                };
                let Some(sink_wire) = self.view.bel_pin_wire(bel, &port_name) else {
                    continue;
                };
                let setup_headroom = self
                    .report
                    .sink_slack_ps
                    .get(&(cid, p.port))
                    .copied()
                    .unwrap_or(0)
                    .max(0);
                let need_ps = hold_slack.saturating_neg();
                let Ok(mut diff) = self.router_ctx.reroute_sink_for_hold(
                    RouteTarget::new(self.view, self.arch, &self.best_packed),
                    &mut self.best_pr,
                    nid,
                    sink_wire,
                    need_ps,
                    setup_headroom,
                ) else {
                    continue;
                };
                if diff.is_empty() {
                    continue;
                }
                if archcheck(self.view, self.arch, &self.best_packed, &self.best_pr).is_err() {
                    diff.rollback(&mut self.best_pr);
                    continue;
                }
                let Ok(candidate) = self.sta.incremental_update_detailed(
                    self.view,
                    self.arch,
                    &self.best_packed,
                    &self.best_pr,
                    self.sdc,
                    diff.touched(),
                    0,
                ) else {
                    diff.rollback(&mut self.best_pr);
                    self.resync_sta("failed hold-repair STA");
                    continue;
                };
                let setup_ok = candidate.report.wns_ps >= self.report.wns_ps.min(0)
                    && primary_wns(&candidate.report) >= primary_wns(&self.report).min(0);
                // Repairing one of several tied worst endpoints only improves TNS.
                let improves_hold = (candidate.report.whs_ps, candidate.details.hold_tns_ps)
                    > (self.report.whs_ps, details.hold_tns_ps);
                if setup_ok && improves_hold {
                    self.report = candidate.report;
                    details = candidate.details;
                    continue 'repair;
                }
                diff.rollback(&mut self.best_pr);
                if self
                    .sta
                    .incremental_update(
                        self.view,
                        self.arch,
                        &self.best_packed,
                        &self.best_pr,
                        self.sdc,
                        diff.touched(),
                    )
                    .is_err()
                {
                    self.resync_sta("rejected hold-repair candidate");
                }
            }
            break;
        }
    }

    fn finish(
        self,
        initial_reg_fmax: u32,
        initial_wns: i32,
        t_ref: Instant,
        mut timings: StageTimings,
    ) -> FlowResult<PnrOutcome> {
        let route_stats = self.router_ctx.last_stats();
        timings.refine_ms = t_ref.elapsed().as_millis();
        let legal = archcheck_into(self.view, self.arch, self.best_packed, self.best_pr)?;
        let one_hop_delay_ps = self.delay_table.est_delay_ps(
            siloom_physdb::TileCoord { x: 0, y: 0 },
            siloom_physdb::TileCoord { x: 1, y: 1 },
        );
        Ok(PnrOutcome {
            legal,
            hpwl: self.best_hpwl,
            one_hop_delay_ps,
            report: self.report,
            initial_reg_fmax,
            initial_wns,
            pin_swaps: self.best_pin_swaps,
            td_place: self.td_place,
            td_passes: self.td_passes,
            timings,
            route_stats,
            diagnostics: self.diagnostics,
            internal_errors: self.internal_errors,
        })
    }
}

fn empty_report() -> TimingReport {
    TimingReport {
        wns_ps: 0,
        fixable_wns_ps: 0,
        same_clock_wns_ps: 0,
        same_clock_tns_ps: 0,
        whs_ps: 0,
        fmax_mhz: 0,
        reg_to_reg_fmax_mhz: 0,
        worst_reg_period_ps: 0,
        clock_domains: BTreeMap::new(),
        unconstrained_endpoints: 0,
        unmatched_clocks: Vec::new(),
        derived_clocks: BTreeMap::new(),
        estimated_timing_arcs: 0,
        driver_arrival_max: BTreeMap::new(),
        sink_arrival_max: BTreeMap::new(),
        sink_arrival_min: BTreeMap::new(),
        sink_slack_ps: BTreeMap::new(),
        sink_criticality: BTreeMap::new(),
        net_criticality: BTreeMap::new(),
    }
}

/// Fresh placement seeds [`place_route_and_refine`] may try after every
/// initially placed seed fails. A single placement can be too congested to
/// route, so try a few more before giving up.
const MAX_FALLBACK_SEEDS: u64 = 3;

/// Placements to try, in order: the ranked initial placements, then up to
/// `max_fallback` fresh seeds numbered after the initial `1..=num_seeds`, so
/// the retry sequence is deterministic and never repeats a seed.
struct SeedSource<P> {
    ranked: std::collections::VecDeque<P>,
    next_seed: u64,
    last_seed: u64,
    /// Fresh seeds placed so far (including ones that failed to place).
    fresh_seeds: u64,
    fallback_place: std::time::Duration,
    diagnostics: Vec<String>,
}

impl<P> SeedSource<P> {
    fn new(ranked: Vec<P>, num_seeds: u64, max_fallback: u64) -> Self {
        Self {
            ranked: ranked.into(),
            next_seed: num_seeds + 1,
            last_seed: num_seeds + max_fallback,
            fresh_seeds: 0,
            fallback_place: std::time::Duration::ZERO,
            diagnostics: Vec::new(),
        }
    }

    /// The best-ranked initial placement.
    fn first(&mut self) -> P {
        self.ranked
            .pop_front()
            .expect("at least one initial placement")
    }

    /// The placement to try after the current one hit `failure`: the next
    /// ranked placement, else (if `reseed`; false for failures no placement
    /// can fix) a freshly placed seed. A fresh seed that fails to place is
    /// recorded and skipped. `None` once the budget is spent.
    fn next<E: std::fmt::Display>(
        &mut self,
        failure: &str,
        reseed: bool,
        place: &mut impl FnMut(u64) -> Result<P, E>,
    ) -> Option<P> {
        if let Some(next) = self.ranked.pop_front() {
            self.diagnostics.push(format!(
                "placement {failure}; trying the next-ranked placement"
            ));
            return Some(next);
        }
        if !reseed {
            return None;
        }
        while self.next_seed <= self.last_seed {
            let seed = self.next_seed;
            self.next_seed += 1;
            self.fresh_seeds += 1;
            self.diagnostics.push(format!(
                "placement {failure}; retrying with placement seed {seed}"
            ));
            let t = Instant::now();
            let placed = place(seed);
            self.fallback_place += t.elapsed();
            match placed {
                Ok(state) => return Some(state),
                Err(err) => self
                    .diagnostics
                    .push(format!("placement seed {seed} failed ({err})")),
            }
        }
        None
    }

    /// The error to return once no placement is left: `last`, noting how many
    /// fresh seeds were tried so a slow failure is explained.
    fn exhausted(&self, last: crate::FlowError) -> crate::FlowError {
        if self.fresh_seeds == 0 {
            last
        } else {
            crate::FlowError::PlacementsExhausted {
                fresh_seeds: self.fresh_seeds,
                last: Box::new(last),
            }
        }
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
    let base_seed = config.seed.unwrap_or(1);
    let placer = AnalyticalPlacer::default();
    // A single worker executes the same routing batches and seed search as many.
    let delay_table = DelayTable::build(view, arch);
    let mut router_ctx = RouterCtx::with_delay_table(view, arch, delay_table.clone(), threads);
    let mut sta = StaEngine::default();
    let mut timings = StageTimings::default();

    let mut best_packed = packed_base;
    let clock_periods = siloom_sta::resolve_clock_periods(arch, &best_packed.netlist, sdc);

    let t_place = Instant::now();
    let num_seeds: usize = if best_packed.netlist.cells.len() < config.single_seed_cell_threshold {
        1
    } else if effort == Effort::Fast {
        2
    } else {
        4
    };
    let ranked_seeds: Vec<PhysState> = if num_seeds == 1 {
        vec![placer.place_with_options_and_delay(
            view,
            arch,
            &best_packed,
            base_seed,
            &BTreeMap::new(),
            &clock_periods,
            &delay_table,
        )?]
    } else {
        type SeedPlacement = (u64, PhysState, Option<i32>, i32, u64);
        let empty_weights = BTreeMap::new();
        let evaluate = |seed| -> Result<SeedPlacement, siloom_place::PlaceError> {
            let st = placer.place_with_options_and_delay(
                view,
                arch,
                &best_packed,
                seed,
                &empty_weights,
                &clock_periods,
                &delay_table,
            )?;
            let (wns, worst_reg) = placement_wns_and_period_with_delay(
                view,
                arch,
                &best_packed,
                &st,
                &clock_periods,
                &delay_table,
            );
            let hpwl = st.hpwl(view, &best_packed.netlist);
            Ok((seed, st, wns, worst_reg, hpwl))
        };
        let mut results = Vec::with_capacity(num_seeds);
        let seeds: Vec<_> = (0..num_seeds as u64)
            .map(|offset| base_seed.wrapping_add(offset))
            .collect();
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
        let mut ok_seeds: Vec<SeedPlacement> = Vec::with_capacity(results.len());
        let mut first_place_err = None;
        for res in results {
            match res {
                Ok(s) => ok_seeds.push(s),
                Err(e) => {
                    if first_place_err.is_none() {
                        first_place_err = Some(e);
                    }
                }
            }
        }
        if ok_seeds.is_empty() {
            return Err(first_place_err.unwrap().into());
        }
        let min_hpwl = ok_seeds.iter().map(|s| s.4).min().unwrap_or(0);
        let hpwl_cap = min_hpwl.saturating_add(min_hpwl / 20);
        let all_have_wns = ok_seeds.iter().all(|s| s.2.is_some());
        ok_seeds.sort_by_key(|&(seed, _, wns, worst_reg, hpwl)| {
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
        ok_seeds.into_iter().map(|(_, st, _, _, _)| st).collect()
    };
    timings.place_ms = t_place.elapsed().as_millis();

    let t_route = Instant::now();
    let pre_swapper = PhysicalPinSwapper::with_library(lib.clone());
    let mut seeds = SeedSource::new(ranked_seeds, num_seeds as u64, MAX_FALLBACK_SEEDS);
    let mut best_state = seeds.first();
    let mut place_seed = |seed: u64| {
        placer.place_with_options_and_delay(
            view,
            arch,
            &best_packed,
            seed,
            &BTreeMap::new(),
            &clock_periods,
            &delay_table,
        )
    };
    let mut internal_errors = Vec::new();
    let best_pr;
    let preroute_swaps;
    let best_hpwl;
    loop {
        let mut cand_packed = best_packed.clone();
        let mut cand_pr = best_state.to_placed_routed();
        let mut swaps = pre_swapper.assign_pins_preroute_with_delay(
            view,
            arch,
            &mut cand_packed,
            &cand_pr,
            &delay_table,
        );
        let (raw_net_crit, raw_sink_crit) = placement_sink_criticality_with_clocks_and_delay(
            view,
            arch,
            &cand_packed,
            &best_state,
            &clock_periods,
            &delay_table,
        );
        let init_net_crit: BTreeMap<NetId, u32> = raw_net_crit
            .into_iter()
            .filter(|&(_, c)| c >= 600)
            .collect();
        let init_free_pins = pre_swapper.collect_free_lut_pins(
            view,
            arch,
            &cand_packed,
            &cand_pr,
            &init_net_crit,
            700,
        );
        match router_ctx.route(
            RouteTarget::new(view, arch, &cand_packed),
            &mut cand_pr,
            Criticality::new(&init_net_crit, &raw_sink_crit),
            RouteOptions::new(32)
                .parallel(true)
                .free_pins(&init_free_pins),
        ) {
            Ok(()) => {
                let init_pin_moves = router_ctx.take_pin_moves();
                swaps += pre_swapper.apply_chosen_pin_moves(&mut cand_packed, &init_pin_moves);
                match archcheck(view, arch, &cand_packed, &cand_pr) {
                    Ok(()) => {
                        best_hpwl = best_state.hpwl(view, &cand_packed.netlist);
                        best_packed = cand_packed;
                        best_pr = cand_pr;
                        preroute_swaps = swaps;
                        break;
                    }
                    Err(err) => {
                        internal_errors.push(format!(
                            "initial route reported success but failed archcheck ({err}); \
                             trying the next placement seed"
                        ));
                        let failure = format!("failed archcheck ({err})");
                        match seeds.next(&failure, true, &mut place_seed) {
                            Some(next) => best_state = next,
                            None => {
                                internal_errors.pop();
                                let last = terminal_seed_error(err.into(), &internal_errors);
                                return Err(seeds.exhausted(last));
                            }
                        }
                    }
                }
            }
            Err(err) => {
                // A missing BEL pin is a property of the netlist, not of the placement.
                let reseed = !matches!(err, siloom_route::RouteError::MissingPin { .. });
                let failure = format!("did not route ({err})");
                match seeds.next(&failure, reseed, &mut place_seed) {
                    Some(next) => best_state = next,
                    None => {
                        let last = terminal_seed_error(err.into(), &internal_errors);
                        return Err(seeds.exhausted(last));
                    }
                }
            }
        }
    }
    // Fallback seed placement counts as placement, not routing.
    timings.place_ms += seeds.fallback_place.as_millis();
    timings.route_ms = t_route
        .elapsed()
        .saturating_sub(seeds.fallback_place)
        .as_millis();
    let mut seed_diagnostics = seeds.diagnostics;
    if let Some((cpu, gpu, cached)) = router_ctx.lookahead_fields() {
        seed_diagnostics.push(format!(
            "initial lookahead fields: cpu={cpu} gpu={gpu} cached={cached}"
        ));
    }
    let route_stats = router_ctx.last_stats();

    let t_sta = Instant::now();
    let initial = sta.full_analyze(view, arch, &best_packed, &best_pr, sdc)?;
    timings.sta_ms = t_sta.elapsed().as_millis();
    let (initial_reg_fmax, initial_wns) = (initial.reg_to_reg_fmax_mhz, initial.wns_ps);

    if effort == Effort::Fast {
        let legal = archcheck_into(view, arch, best_packed, best_pr)?;
        let one_hop_delay_ps = delay_table.est_delay_ps(
            siloom_physdb::TileCoord { x: 0, y: 0 },
            siloom_physdb::TileCoord { x: 1, y: 1 },
        );
        return Ok(PnrOutcome {
            legal,
            hpwl: best_hpwl,
            one_hop_delay_ps,
            report: initial,
            initial_reg_fmax,
            initial_wns,
            pin_swaps: preroute_swaps,
            td_place: false,
            td_passes: 0,
            timings,
            route_stats,
            diagnostics: seed_diagnostics,
            internal_errors,
        });
    }

    let t_ref = Instant::now();
    let mut session = RefineSession {
        view,
        arch,
        placer: &placer,
        delay_table: &delay_table,
        clock_periods: &clock_periods,
        sdc,
        pin_swapper: PhysicalPinSwapper::with_library(lib),
        router_ctx: &mut router_ctx,
        sta: &mut sta,
        best_packed,
        best_state,
        best_pr,
        best_hpwl,
        report: initial,
        best_pin_swaps: preroute_swaps,
        td_place: false,
        td_passes: 0,
        diagnostics: seed_diagnostics,
        internal_errors,
        auto_tighten_max_cells: config.auto_tighten_max_cells,
    };

    match effort {
        Effort::Default => session.run_default_effort(),
        Effort::High => session.run_high_effort(),
        Effort::Fast => unreachable!(),
    }
    session.run_hold_repair();

    session.finish(initial_reg_fmax, initial_wns, t_ref, timings)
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
mod seed_source_tests {
    use super::SeedSource;
    use crate::FlowError;

    fn failure(msg: &str) -> FlowError {
        siloom_synth::SynthError::Failed(msg.into()).into()
    }

    /// Fake placer: "places" seed `s` as `s * 10`, failing for seeds in `bad`.
    fn placer(bad: &'static [u64], calls: &mut Vec<u64>) -> impl FnMut(u64) -> Result<u64, String> {
        move |seed| {
            calls.push(seed);
            if bad.contains(&seed) {
                Err(format!("no sites for seed {seed}"))
            } else {
                Ok(seed * 10)
            }
        }
    }

    #[test]
    fn ranked_placements_are_used_before_any_fresh_seed() {
        let mut calls = Vec::new();
        let mut place = placer(&[], &mut calls);
        let mut seeds = SeedSource::new(vec![30, 10, 20], 3, 3);
        assert_eq!(seeds.first(), 30);
        assert_eq!(seeds.next("did not route", true, &mut place), Some(10));
        assert_eq!(seeds.next("did not route", true, &mut place), Some(20));
        // Fresh seeds continue after the initial `1..=3`.
        assert_eq!(seeds.next("did not route", true, &mut place), Some(40));
        drop(place);
        assert_eq!(calls, [4]);
    }

    #[test]
    fn fresh_seeds_are_bounded_skip_failed_placements_and_explain_exhaustion() {
        let mut calls = Vec::new();
        let mut place = placer(&[3], &mut calls);
        let mut seeds = SeedSource::new(vec![10], 1, 3);
        assert_eq!(seeds.first(), 10);
        assert_eq!(seeds.next("did not route", true, &mut place), Some(20));
        // Seed 3 fails to place: skipped, but it counts against the budget.
        assert_eq!(seeds.next("did not route", true, &mut place), Some(40));
        assert_eq!(seeds.next("did not route", true, &mut place), None);
        assert_eq!(seeds.next("did not route", true, &mut place), None);
        drop(place);
        assert_eq!(calls, [2, 3, 4]);
        assert_eq!(seeds.diagnostics.len(), 4, "{:?}", seeds.diagnostics);
        assert!(seeds.diagnostics[2].contains("placement seed 3 failed"));
        let err = seeds.exhausted(failure("failed to route net")).to_string();
        assert!(err.contains("including 3 extra placement seed(s)"), "{err}");
    }

    #[test]
    fn no_fresh_seeds_for_failures_no_placement_can_fix() {
        let mut calls = Vec::new();
        let mut place = placer(&[], &mut calls);
        let mut seeds = SeedSource::new(vec![10, 20], 2, 3);
        seeds.first();
        // Already-placed ranked seeds are still tried.
        assert_eq!(seeds.next("missing pin", false, &mut place), Some(20));
        assert_eq!(seeds.next("missing pin", false, &mut place), None);
        drop(place);
        assert!(calls.is_empty());
        // Without fresh seeds the original error is returned unchanged.
        assert_eq!(
            seeds.exhausted(failure("missing pin")).to_string(),
            "synthesis pass failed: missing pin"
        );
    }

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
