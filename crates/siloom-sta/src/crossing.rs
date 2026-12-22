//! Cross-clock observations. A timing cut does not remove a physical crossing.

use crate::clocks::NameIndex;
use crate::filters::{CaptureEndpoint, ClassKey, ClassNetArrival, PointRef, filter_list_matches};
use crate::{ExceptionKind, SdcConstraints, StaError};
use serde::{Deserialize, Serialize};
use siloom_ir::{Netlist, PortDir, Signal};
use siloom_physdb::{CellRole, ClockEdge, DelayPair};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CrossingCheck {
    AsynchronousGroup,
    FalsePath,
    Timed,
    AbsoluteDelay,
}

/// One launch class reaching a different capture clock. A direct second
/// stage is a structural observation, not proof of a safe CDC protocol.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClockCrossing {
    pub launch_clock: String,
    pub capture_clock: String,
    pub endpoint: String,
    pub setup: CrossingCheck,
    pub hold: CrossingCheck,
    pub possible_second_stage: Option<String>,
}

/// Conservative max-late minus min-early bound. Includes launch clock
/// insertion and clock-to-Q, excludes capture clock and setup/hold offsets.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BusSkew {
    pub limit_ps: i32,
    pub earliest_ps: i64,
    pub latest_ps: i64,
    pub earliest_pin: String,
    pub latest_pin: String,
    pub slack_ps: i64,
}

#[derive(Default)]
pub(super) struct Bundle<'a> {
    clocks: Option<(&'a str, ClockEdge, &'a str, ClockEdge)>,
    pins: BTreeSet<&'a crate::EndpointKey>,
    bounds: Option<BusSkew>,
    limit_ps: i32,
}

impl<'a> Bundle<'a> {
    /// Check bundles before applying timing cuts. The launch classes already
    /// separate paths with different `-from` matches, even at reconvergence.
    pub(super) fn observe(
        &mut self,
        key: &'a ClassKey,
        cap: &'a CaptureEndpoint,
        arrival: &ClassNetArrival,
        wire: DelayPair,
        nl: &Netlist,
    ) -> Result<(), StaError> {
        let (Some(launch), Some(capture), Some(min), Some(max), Some(_)) = (
            &key.clock,
            &cap.capture_clock,
            arrival.min,
            arrival.max,
            cap.cell,
        ) else {
            return Err(StaError::UnmatchedConstraint(
                "set_bus_skew needs two clocked registers and both corners".into(),
            ));
        };
        let clocks = (
            launch.as_str(),
            key.launch_edge,
            capture.name.as_str(),
            cap.capture_edge,
        );
        if *self.clocks.get_or_insert(clocks) != clocks {
            return Err(StaError::UnmatchedConstraint(
                "set_bus_skew mixes clock pairs or active edges".into(),
            ));
        }
        self.pins.insert(&cap.sink_key);
        let pin = || cap.pin_name(nl);
        let early = min.saturating_add(i64::from(wire.min.0));
        let late = max.saturating_add(i64::from(wire.max.0));
        let limit_ps = self.limit_ps;
        let b = self.bounds.get_or_insert_with(|| BusSkew {
            limit_ps,
            earliest_ps: early,
            latest_ps: late,
            earliest_pin: pin(),
            latest_pin: pin(),
            slack_ps: 0,
        });
        if early < b.earliest_ps {
            b.earliest_ps = early;
            b.earliest_pin = pin();
        }
        if late > b.latest_ps {
            b.latest_ps = late;
            b.latest_pin = pin();
        }
        b.slack_ps = i64::from(limit_ps).saturating_sub(b.latest_ps.saturating_sub(b.earliest_ps));
        Ok(())
    }

    pub(super) fn finish(self, number: usize) -> Result<BusSkew, StaError> {
        self.bounds.filter(|_| self.pins.len() >= 2).ok_or_else(|| {
            StaError::UnmatchedConstraint(format!(
                "set_bus_skew #{number} matched fewer than two capture pins"
            ))
        })
    }
}

pub(super) fn bundles<'a>(sdc: &SdcConstraints) -> BTreeMap<usize, Bundle<'a>> {
    sdc.exceptions
        .iter()
        .enumerate()
        .filter_map(|(i, e)| match e.kind {
            ExceptionKind::BusSkew(limit) => Some((
                i,
                Bundle {
                    limit_ps: limit.0,
                    ..Bundle::default()
                },
            )),
            _ => None,
        })
        .collect()
}

impl CaptureEndpoint {
    pub(super) fn pin_name(&self, nl: &Netlist) -> String {
        match self.cell {
            Some(id) => format!("{}/{}", nl.cells[id].hier_name, self.sink_key.1),
            None => self.sink_key.1.clone(),
        }
    }

    pub(super) fn to_specificity(
        &self,
        exc: &crate::PathException,
        nl: &Netlist,
        idx: &NameIndex<'_>,
    ) -> Option<u8> {
        filter_list_matches(
            &exc.to,
            nl,
            idx,
            &PointRef {
                clock_name: self.capture_clock.as_ref().map(|c| c.name.as_str()),
                cell: self.cell,
                port: self.in_port.as_deref(),
                net: self.net,
                io_net: self.io_net,
            },
        )
    }

    /// Only call out a direct, single-consumer DFF.Q to DFF.D chain.
    /// A packed LUT in the path is not a documented synchronizer.
    pub(super) fn possible_second_stage(
        &self,
        nl: &Netlist,
        idx: &NameIndex<'_>,
        captures: &BTreeMap<crate::SymPinKey, &Self>,
    ) -> Option<String> {
        let first = &nl.cells[self.cell?];
        if idx.arch.cell_role(nl, first) != CellRole::Register || self.in_port.as_deref()? != "D" {
            return None;
        }
        let q = first
            .ports
            .iter()
            .find(|p| p.dir == PortDir::Output && nl.interner.resolve(p.port) == "Q")?;
        let Signal::Net(net) = q.signal else {
            return None;
        };
        let [user] = nl.nets[net].users.as_slice() else {
            return None;
        };
        let next = captures.get(&(user.cell, user.port))?;
        let second = &nl.cells[user.cell];
        if first.id == second.id
            || idx.arch.cell_role(nl, second) != CellRole::Register
            || next.in_port.as_deref()? != "D"
            || self.capture_clock.as_ref()?.name != next.capture_clock.as_ref()?.name
            || self.capture_edge != next.capture_edge
        {
            return None;
        }
        Some(second.hier_name.clone())
    }
}
