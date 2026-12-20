//! Detailed timing paths, hold-time metrics, and HDL provenance resolution.

use crate::{EndpointKey, TimingReport};
use serde::{Deserialize, Serialize};
use siloom_ir::{CellId, NetId, Netlist, SpanId};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

/// Resolved HDL source location attached to a timing path stage or endpoint.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct SourceLoc {
    pub span_id: SpanId,
    pub file: String,
    pub start_line: u32,
    pub start_col: u32,
    pub end_line: u32,
    pub end_col: u32,
}

impl fmt::Display for SourceLoc {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}:{}", self.file, self.start_line, self.start_col)
    }
}

/// Whether a reported timing path is a setup (max-delay) or hold (min-delay) check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CheckKind {
    Setup,
    Hold,
}

/// One stage along a reconstructed critical setup or hold path.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PathStage {
    pub cell: Option<CellId>,
    pub cell_name: String,
    pub cell_kind: String,
    pub in_port: Option<String>,
    pub out_port: Option<String>,
    pub net: Option<NetId>,
    pub net_name: Option<String>,
    pub cell_delay_ps: i32,
    pub wire_delay_ps: i32,
    pub arrival_ps: i32,
    pub sources: Vec<SourceLoc>,
}

/// A single launch-to-capture timing path with HDL provenance on every stage.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TimingPath {
    pub check: CheckKind,
    pub launch_clock: Option<String>,
    pub capture_clock: Option<String>,
    pub endpoint_name: String,
    pub endpoint_sources: Vec<SourceLoc>,
    pub arrival_ps: i32,
    pub required_ps: i32,
    pub slack_ps: i32,
    /// Intrinsic setup/output-delay offset at the capture endpoint (ps).
    #[serde(default)]
    pub setup_ps: i32,
    pub stages: Vec<PathStage>,
}

/// Coverage of actual launch-to-capture checks, independent of the top-N path limit.
#[derive(Debug, Default, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TimingCoverage {
    pub setup_checks: usize,
    pub hold_checks: usize,
    /// Cell instance and ports where the architecture supplied a fallback.
    pub estimated_arcs: Vec<String>,
    /// Includes unclocked launches even when another launch to the same pin is timed.
    pub unconstrained: BTreeSet<String>,
    /// Numbered from one in SDC path exception declaration order.
    pub unused_exceptions: Vec<usize>,
    /// Top-level non-clock pins missing at least one external timing bound.
    pub incomplete_io: BTreeSet<String>,
    /// Includes asynchronous groups and false paths omitted from slack.
    #[serde(default)]
    pub crossings: Vec<crate::ClockCrossing>,
}

/// Extended hold-time metrics and critical/hold paths with HDL provenance.
#[derive(Debug, Default, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TimingDetails {
    #[serde(default)]
    pub coverage: TimingCoverage,
    /// Total negative setup slack across constrained endpoints (ps; `<= 0`).
    #[serde(default)]
    pub setup_tns_ps: i64,
    /// Signed worst hold slack across constrained endpoints (ps; 0 if no hold checks).
    /// Matches `TimingReport::whs_ps`.
    pub hold_wns_ps: i32,
    /// Total negative hold slack across constrained endpoints (ps; `<= 0`).
    pub hold_tns_ps: i64,
    /// Worst hold slack (ps) at each constrained capture sink pin.
    pub sink_hold_slack_ps: BTreeMap<EndpointKey, i32>,
    /// Worst setup paths (sorted worst-slack first, up to `max_paths`).
    pub setup_paths: Vec<TimingPath>,
    /// Worst hold paths (sorted worst-slack first, up to `max_paths`).
    pub hold_paths: Vec<TimingPath>,
}

/// Combined summary [`TimingReport`] and [`TimingDetails`], returned by
/// `StaEngine::full_analyze_detailed` and `StaEngine::incremental_update_detailed`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DetailedTimingReport {
    pub report: TimingReport,
    pub details: TimingDetails,
}

/// Resolve provenance spans for a cell, falling back to an associated fabric
/// net and then an optional pad/port net if earlier lookups have no spans.
pub(crate) fn resolve_stage_sources(
    netlist: &Netlist,
    cell: Option<CellId>,
    net: Option<NetId>,
    extra_net: Option<NetId>,
) -> Vec<SourceLoc> {
    let mut span_ids: Vec<SpanId> = Vec::new();
    if let Some(cid) = cell {
        span_ids.extend_from_slice(netlist.provenance.cell_spans(cid));
    }
    if span_ids.is_empty()
        && let Some(nid) = net
    {
        span_ids.extend_from_slice(netlist.provenance.net_spans(nid));
    }
    if span_ids.is_empty()
        && let Some(nid) = extra_net
    {
        span_ids.extend_from_slice(netlist.provenance.net_spans(nid));
    }
    let mut locs: Vec<SourceLoc> = span_ids
        .into_iter()
        .map(|span_id| {
            let s = netlist.provenance.span(span_id);
            SourceLoc {
                span_id,
                file: netlist.provenance.file_path(s.file).to_owned(),
                start_line: s.start_line,
                start_col: s.start_col,
                end_line: s.end_line,
                end_col: s.end_col,
            }
        })
        .collect();
    locs.sort();
    locs.dedup();
    locs
}
