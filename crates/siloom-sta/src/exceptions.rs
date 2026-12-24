//! Which checks apply between a launch and a capture: clock groups, path cuts,
//! multicycles and delay bounds.

use crate::clocks::{ClockInfo, NameIndex, are_clocks_async};
use crate::filters::{PointRef, filter_list_matches};
use crate::sdc::{ExceptionKind, PathException, PathFilter, SdcConstraints};
use siloom_ir::Netlist;

#[derive(Clone, Copy)]
pub(crate) enum CheckEdge {
    Cycles(u32),
    Delay(i64),
}

impl CheckEdge {
    pub(crate) fn crossing(self) -> crate::CrossingCheck {
        match self {
            Self::Cycles(_) => crate::CrossingCheck::Timed,
            Self::Delay(_) => crate::CrossingCheck::AbsoluteDelay,
        }
    }
}

pub(crate) struct PathChecks {
    pub(crate) setup: CheckEdge,
    pub(crate) hold: Option<CheckEdge>,
    pub(crate) setup_rule: Option<usize>,
    pub(crate) hold_rule: Option<usize>,
}

/// Why a path is not timed.
pub(crate) enum PathCut {
    AsyncClocks,
    /// Index of the exception that cuts it.
    Rule(usize),
}

/// Exceptions with a filter list that matches `point`, with its specificity.
pub(crate) fn matching_exceptions(
    sdc: &SdcConstraints,
    side: impl Fn(&PathException) -> &[PathFilter],
    netlist: &Netlist,
    idx: &NameIndex<'_>,
    point: &PointRef<'_>,
) -> Vec<(u32, u8)> {
    let exceptions = sdc.exceptions.iter().zip(0..);
    exceptions
        .filter_map(|(exc, i)| Some((i, filter_list_matches(side(exc), netlist, idx, point)?)))
        .collect()
}

/// Resolve the exceptions between a launch, which matched `from_matches`, and
/// a capture.
pub(crate) fn path_checks(
    sdc: &SdcConstraints,
    launch: Option<&ClockInfo>,
    capture: Option<&ClockInfo>,
    from_matches: &[(u32, u8)],
    to_specificity: impl Fn(usize) -> Option<u8>,
) -> Result<PathChecks, PathCut> {
    let clocks = launch.zip(capture);
    if clocks.is_some_and(|(l, c)| are_clocks_async(sdc, l, c)) {
        return Err(PathCut::AsyncClocks);
    }
    let mut checks = PathChecks {
        setup: CheckEdge::Cycles(1),
        hold: Some(CheckEdge::Cycles(0)),
        setup_rule: None,
        hold_rule: None,
    };
    let mut setup_spec = (false, 0);
    let mut hold_spec = (false, 0);

    for &(ei, from_spec) in from_matches {
        let rule = ei as usize;
        let Some(to_spec) = to_specificity(rule) else {
            continue;
        };
        let combined_spec = from_spec.saturating_add(to_spec);
        // A cut wins over an absolute bound, which wins over a
        // multicycle. Within each kind prefer specific then later rules.
        let (edge, winner, spec, candidate) = match sdc.exceptions[rule].kind {
            ExceptionKind::BusSkew(_) => continue,
            ExceptionKind::FalsePath => return Err(PathCut::Rule(rule)),
            ExceptionKind::FalseHold => {
                checks.hold_rule = Some(rule);
                checks.hold = None;
                continue;
            }
            ExceptionKind::MinDelay(_) | ExceptionKind::MaxDelay(_) if clocks.is_none() => {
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
            *winner = Some(rule);
        }
    }
    Ok(checks)
}
