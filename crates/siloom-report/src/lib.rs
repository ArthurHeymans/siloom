//! Siloom design analysis, speculative what-if moves, and self-contained HTML reports.
//!
//! Provides structured design summary, timing, congestion, speculative what-if
//! move evaluation, and offline single-file HTML/SVG visualization APIs.

pub mod analysis;
pub mod design;
pub mod html;
pub mod whatif;

pub use analysis::{
    BelKindUtilization, CellKindCount, CellSummary, CongestionMap, CriticalPath, DerivedClockEntry,
    DesignSummary, DeviceSummary, NetCongestion, NetSummary, PathStep, PinEndpoint, ResolvedSpan,
    TileBBox, TileCongestion, TimingHeadline, TimingReportOutput, compute_endpoint_tns,
    compute_hpwl, congestion_map, design_summary, timing_report,
};
pub use design::{Design, DesignError, mock_design, mock_design_with_period_ns};
pub use html::{escape_html, escape_json_for_script, render_html_report};
pub use whatif::{
    AppliedMove, BelLocation, MoveMetrics, MoveMetricsDelta, MoveSpec, ToolError, WhatIfMoveArgs,
    WhatIfMoveResult, what_if_move,
};

#[cfg(test)]
mod tests;
