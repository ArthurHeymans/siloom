//! Transactions on a routed design.
//!
//! Every refinement step changes the routes, or the LUT pins and the routes,
//! of a design that is legal and timed. [`TimedDesign::attempt`] applies one
//! change, checks legality, times the result and then either keeps all of it or
//! restores the design exactly.

use crate::sta_rejects_candidate;
use siloom_ir::{Cell, NetId, Netlist, StringInterner, SymId};
use siloom_physdb::{Arch, ArchCheckError, DeviceView, PackedDesign, PlacedRouted, archcheck};
use siloom_route::{RouteDiff, RouteTarget, RouterCtx};
use siloom_sta::{
    DetailedTimingReport, SdcConstraints, StaEngine, StaError, TimingDetails, TimingReport,
};

/// What a design is implemented on and checked against.
#[derive(Clone, Copy)]
pub(crate) struct Target<'a> {
    pub(crate) view: &'a dyn DeviceView,
    pub(crate) arch: &'a dyn Arch,
    pub(crate) sdc: &'a SdcConstraints,
}

impl<'a> Target<'a> {
    pub(crate) fn route<'b>(self, packed: &'b PackedDesign) -> RouteTarget<'b>
    where
        'a: 'b,
    {
        RouteTarget::new(self.view, self.arch, packed)
    }

    pub(crate) fn check(
        self,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<(), ArchCheckError> {
        archcheck(self.view, self.arch, packed, pr)
    }
}

/// The router and the bugs that independent checks caught in its results; see
/// [`crate::PnrOutcome::internal_errors`].
pub(crate) struct Workbench<'a> {
    pub(crate) target: Target<'a>,
    pub(crate) router: &'a mut RouterCtx,
    pub(crate) internal_errors: Vec<String>,
}

impl Workbench<'_> {
    pub(crate) fn internal(&mut self, what: std::fmt::Arguments<'_>) {
        self.internal_errors.push(what.to_string());
    }

    /// STA failed on a legal candidate: a bug, unless the failure is specific
    /// to that candidate (see [`sta_rejects_candidate`]).
    pub(crate) fn sta_failed(&mut self, what: &str, err: &StaError) {
        if !sta_rejects_candidate(err) {
            self.internal(format_args!("STA failed on {what} ({err})"));
        }
    }
}

/// How to take back a change to a [`TimedDesign`].
pub(crate) enum Undo {
    Routes(RouteDiff),
    /// LUT pins moved as well, which changes the timing graph.
    Pins(PinUndo, RouteDiff),
}

impl Undo {
    fn routes(&self) -> &RouteDiff {
        match self {
            Self::Routes(routes) | Self::Pins(_, routes) => routes,
        }
    }

    fn revert(self, packed: &mut PackedDesign, pr: &mut PlacedRouted) {
        let mut routes = match self {
            Self::Routes(routes) => routes,
            Self::Pins(pins, routes) => {
                pins.restore(&mut packed.netlist);
                routes
            }
        };
        routes.rollback(pr);
    }
}

/// Pin moves preserve port and user order, so a snapshot needs just the edited
/// cells and their input backlinks, plus the interner if a move can add a name.
#[derive(Default)]
pub(crate) struct PinUndo {
    pub(crate) cells: Vec<Cell>,
    /// `(net, index in its users, port)`.
    pub(crate) users: Vec<(NetId, usize, SymId)>,
    pub(crate) interner: Option<StringInterner>,
}

impl PinUndo {
    pub(crate) fn restore(self, nl: &mut Netlist) {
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

/// Which parts of the timing result a trial needs.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Detail {
    Report,
    /// Also hold slack per sink, in [`TimingDetails`].
    Hold,
}

/// Nets that changed since the timing engine last saw the design.
enum Stale {
    Nets(Vec<NetId>),
    /// The engine has no usable state.
    All,
}

/// A legal routed design together with its timing.
pub(crate) struct TimedDesign {
    pub(crate) packed: PackedDesign,
    pub(crate) pr: PlacedRouted,
    pub(crate) report: TimingReport,
    sta: StaEngine,
    stale: Stale,
    /// Accepted changes since the outermost [`Self::try_pass`] began.
    journal: Option<Vec<Undo>>,
}

impl TimedDesign {
    /// Time a design that passed `archcheck`.
    pub(crate) fn new(
        target: Target<'_>,
        packed: PackedDesign,
        pr: PlacedRouted,
    ) -> Result<Self, StaError> {
        let mut sta = StaEngine::default();
        let report = sta.full_analyze(target.view, target.arch, &packed, &pr, target.sdc)?;
        Ok(Self {
            packed,
            pr,
            report,
            sta,
            stale: Stale::Nets(Vec::new()),
            journal: None,
        })
    }

    /// Apply `change`, which returns `None` after leaving the design as it was.
    /// Keep the result if it is legal and `accept(new, old design, old PIPs)`.
    ///
    /// Illegal or untimeable results of a successful change are bugs and are
    /// recorded in `bench`, under the name `what`.
    pub(crate) fn attempt(
        &mut self,
        bench: &mut Workbench<'_>,
        what: &str,
        detail: Detail,
        change: impl FnOnce(
            &mut PackedDesign,
            &mut PlacedRouted,
            &TimingReport,
            &mut RouterCtx,
        ) -> Option<Undo>,
        accept: impl FnOnce(&DetailedTimingReport, &Self, usize) -> bool,
    ) -> Option<TimingDetails> {
        let target = bench.target;
        let old_pips = self.pr.total_pips();
        let undo = change(&mut self.packed, &mut self.pr, &self.report, bench.router)?;
        // With the same pins, identical routes mean the same design and timing.
        if matches!(&undo, Undo::Routes(routes) if routes.is_empty()) {
            return None;
        }
        if let Err(err) = target.check(&self.packed, &self.pr) {
            bench.internal(format_args!(
                "{what} reported success but failed archcheck ({err})"
            ));
            undo.revert(&mut self.packed, &mut self.pr);
            return None;
        }
        // Different pins need a new timing graph. The current engine still
        // describes the old one, which is the one to keep on rejection.
        let mut fresh = matches!(undo, Undo::Pins(..)).then(StaEngine::default);
        let timed = match &mut fresh {
            Some(sta) => time(sta, &Stale::All, self, target, detail),
            None => {
                if let Stale::Nets(nets) = &mut self.stale {
                    nets.extend_from_slice(undo.routes().touched());
                }
                let mut sta = std::mem::take(&mut self.sta);
                let timed = time(&mut sta, &self.stale, self, target, detail);
                self.sta = sta;
                timed
            }
        };
        match timed {
            Ok(new) if accept(&new, self, old_pips) => {
                self.report = new.report;
                self.stale = Stale::Nets(Vec::new());
                if let Some(sta) = fresh {
                    self.sta = sta;
                }
                if let Some(journal) = &mut self.journal {
                    journal.push(undo);
                }
                return Some(new.details);
            }
            // The engine now describes the rejected routes.
            Ok(_) if fresh.is_none() => {
                self.stale = Stale::Nets(undo.routes().touched().to_vec());
            }
            Ok(_) => {}
            Err(err) => {
                bench.sta_failed(what, &err);
                if fresh.is_none() {
                    self.stale = Stale::All;
                }
            }
        }
        undo.revert(&mut self.packed, &mut self.pr);
        None
    }

    /// Run a pass of several attempts and keep their combined effect only if
    /// `accept(new design, old report, old PIPs)`.
    pub(crate) fn try_pass<T>(
        &mut self,
        pass: impl FnOnce(&mut Self) -> T,
        accept: impl FnOnce(&T, &Self, &TimingReport, usize) -> bool,
    ) -> Option<T> {
        assert!(self.journal.is_none(), "passes do not nest");
        let old_report = self.report.clone();
        let old_pips = self.pr.total_pips();
        self.journal = Some(Vec::new());
        let result = pass(self);
        let journal = self.journal.take().unwrap_or_default();
        if accept(&result, self, &old_report, old_pips) {
            return Some(result);
        }
        if !journal.is_empty() {
            for undo in journal.into_iter().rev() {
                undo.revert(&mut self.packed, &mut self.pr);
            }
            self.report = old_report;
            self.stale = Stale::All;
        }
        None
    }

    /// Use the legal routes `pr` instead if `accept(new report, old report)`.
    pub(crate) fn replace_routes(
        &mut self,
        target: Target<'_>,
        pr: PlacedRouted,
        accept: impl FnOnce(&TimingReport, &TimingReport) -> bool,
    ) -> Result<bool, StaError> {
        let mut sta = StaEngine::default();
        let report = sta.full_analyze(target.view, target.arch, &self.packed, &pr, target.sdc)?;
        let accepted = accept(&report, &self.report);
        if accepted {
            self.pr = pr;
            self.report = report;
            self.sta = sta;
            self.stale = Stale::Nets(Vec::new());
        }
        Ok(accepted)
    }

    /// Time the design again from scratch, with hold details.
    pub(crate) fn hold_details(&mut self, target: Target<'_>) -> Result<TimingDetails, StaError> {
        let mut sta = StaEngine::default();
        let timed = time(&mut sta, &Stale::All, self, target, Detail::Hold)?;
        self.sta = sta;
        self.stale = Stale::Nets(Vec::new());
        Ok(timed.details)
    }
}

fn time(
    sta: &mut StaEngine,
    stale: &Stale,
    design: &TimedDesign,
    Target { view, arch, sdc }: Target<'_>,
    detail: Detail,
) -> Result<DetailedTimingReport, StaError> {
    let (packed, pr) = (&design.packed, &design.pr);
    let report = match (stale, detail) {
        (Stale::All, Detail::Hold) => {
            return sta.full_analyze_detailed(view, arch, packed, pr, sdc, 0);
        }
        (Stale::Nets(nets), Detail::Hold) => {
            return sta.incremental_update_detailed(view, arch, packed, pr, sdc, nets, 0);
        }
        (Stale::All, Detail::Report) => sta.full_analyze(view, arch, packed, pr, sdc)?,
        (Stale::Nets(nets), Detail::Report) => {
            sta.incremental_update(view, arch, packed, pr, sdc, nets)?
        }
    };
    Ok(DetailedTimingReport {
        report,
        details: TimingDetails::default(),
    })
}
