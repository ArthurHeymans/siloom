//! Siloom design analysis and self-contained HTML reports.
//!
//! Provides structured design summary, timing, and congestion APIs, plus
//! offline single-file HTML/SVG visualization.

pub mod analysis;
pub mod design;
pub mod html;

pub use analysis::{
    BelKindUtilization, CellKindCount, CellSummary, CongestionMap, CriticalPath, DerivedClockEntry,
    DesignSummary, DeviceSummary, NetCongestion, NetSummary, PathStep, PinEndpoint, ResolvedSpan,
    TileBBox, TileCongestion, TimingHeadline, TimingReportOutput, compute_endpoint_tns,
    congestion_map, design_summary, timing_report,
};
pub use design::{Design, DesignError};
pub use html::{escape_html, escape_json_for_script, render_html_report};

#[cfg(test)]
mod tests;
