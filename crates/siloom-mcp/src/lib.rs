//! Siloom Model Context Protocol (MCP) server & self-contained HTML reports.
//!
//! Provides a zero-bloat newline-delimited JSON-RPC 2.0 MCP server over generic
//! `BufRead`/`Write` streams alongside structured design, timing, congestion,
//! speculative what-if move, and offline HTML visualization APIs.

pub mod analysis;
pub mod design;
pub mod html;
pub mod rpc;
pub mod tools;
pub mod whatif;

pub use analysis::{
    BelKindUtilization, CellKindCount, CellSummary, CongestionMap, CriticalPath, DerivedClockEntry,
    DesignSummary, DeviceSummary, NetCongestion, NetSummary, PathStep, PinEndpoint, ResolvedSpan,
    TileBBox, TileCongestion, TimingHeadline, TimingReportOutput, compute_endpoint_tns,
    compute_hpwl, congestion_map, design_summary, timing_report,
};
pub use design::{Design, DesignError, mock_design, mock_design_with_period_ns};
pub use html::{escape_html, escape_json_for_script, render_html_report};
pub use rpc::{DEFAULT_PROTOCOL_VERSION, MAX_LINE_BYTES, McpServer};
pub use tools::{CallToolResult, TextContent, ToolDescriptor, call_tool, tool_descriptors};
pub use whatif::{
    AppliedMove, BelLocation, MoveMetrics, MoveMetricsDelta, MoveSpec, ToolError, WhatIfMoveArgs,
    WhatIfMoveResult, what_if_move,
};

#[cfg(test)]
mod tests;
