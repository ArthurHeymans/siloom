//! MCP tool descriptors, argument validation, and dispatch.

use crate::analysis::{congestion_map, design_summary, timing_report};
use crate::design::Design;
use crate::html::render_html_report;
use crate::whatif::{ToolError, WhatIfMoveArgs, what_if_move};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const DEFAULT_TOP_N: usize = 10;
const MAX_TOP_N: usize = 100;

/// Tool descriptor returned by `tools/list`.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ToolDescriptor {
    pub name: &'static str,
    pub description: &'static str,
    pub input_schema: Value,
    pub output_schema: Value,
}

/// Content item in an MCP `tools/call` result.
#[derive(Debug, Clone, Serialize)]
pub struct TextContent {
    #[serde(rename = "type")]
    pub kind: &'static str,
    pub text: String,
}

/// MCP `tools/call` result payload.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CallToolResult {
    pub content: Vec<TextContent>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub structured_content: Option<Value>,
    pub is_error: bool,
}

impl CallToolResult {
    fn ok(value: Value) -> Self {
        let text = value.to_string();
        Self {
            content: vec![TextContent { kind: "text", text }],
            structured_content: Some(value),
            is_error: false,
        }
    }

    fn err(err: &ToolError) -> Self {
        let payload = json!({
            "error": {
                "code": err.code(),
                "message": err.to_string(),
            }
        });
        Self {
            content: vec![TextContent {
                kind: "text",
                text: payload.to_string(),
            }],
            structured_content: None,
            is_error: true,
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct EmptyArgs {}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct TopNArgs {
    top_n: Option<usize>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct CongestionArgs {
    top_n: Option<usize>,
    include_grid: Option<bool>,
}

#[derive(Debug, Serialize)]
struct HtmlReportOutput {
    mime_type: &'static str,
    bytes: usize,
    html: String,
}

fn validate_top_n(top_n: Option<usize>) -> Result<usize, ToolError> {
    let n = top_n.unwrap_or(DEFAULT_TOP_N);
    if !(1..=MAX_TOP_N).contains(&n) {
        return Err(ToolError::InvalidArguments(format!(
            "`top_n` must be between 1 and {MAX_TOP_N} (got {n})"
        )));
    }
    Ok(n)
}

/// Return the static list of all 5 Siloom MCP tools with input and output schemas.
pub fn tool_descriptors() -> Vec<ToolDescriptor> {
    vec![
        ToolDescriptor {
            name: "siloom_design_summary",
            description: "Return cell, net, BEL utilization, tile grid dimensions, HPWL, and headline timing metrics for the active design.",
            input_schema: json!({
                "type": "object",
                "properties": {},
                "additionalProperties": false
            }),
            output_schema: json!({
                "type": "object",
                "required": ["design", "revision", "arch", "device", "cells", "nets", "bels", "hpwl", "timing"],
                "properties": {
                    "design": { "type": "string" },
                    "revision": { "type": "integer" },
                    "arch": { "type": "string" },
                    "device": { "type": "object" },
                    "cells": { "type": "object" },
                    "nets": { "type": "object" },
                    "bels": { "type": "array" },
                    "hpwl": { "type": "integer" },
                    "timing": { "type": "object" }
                }
            }),
        },
        ToolDescriptor {
            name: "siloom_timing_report",
            description: "Return structured WNS, endpoint TNS, Fmax, and top-N critical paths with cell/net delay breakdown and HDL provenance spans.",
            input_schema: json!({
                "type": "object",
                "properties": {
                    "top_n": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": MAX_TOP_N,
                        "default": DEFAULT_TOP_N
                    }
                },
                "additionalProperties": false
            }),
            output_schema: json!({
                "type": "object",
                "required": ["wns_ps", "tns_ps", "whs_ps", "fmax_mhz", "reg_to_reg_fmax_mhz", "worst_reg_period_ps", "unconstrained_endpoints", "unmatched_clocks", "derived_clocks", "paths"],
                "properties": {
                    "wns_ps": { "type": "integer" },
                    "tns_ps": { "type": "integer" },
                    "whs_ps": { "type": "integer" },
                    "fmax_mhz": { "type": "integer" },
                    "reg_to_reg_fmax_mhz": { "type": "integer" },
                    "worst_reg_period_ps": { "type": "integer" },
                    "unconstrained_endpoints": { "type": "integer" },
                    "unmatched_clocks": { "type": "array" },
                    "derived_clocks": { "type": "array" },
                    "paths": { "type": "array" }
                }
            }),
        },
        ToolDescriptor {
            name: "siloom_congestion_map",
            description: "Return per-tile fabric wire utilization, overused wire count, top congested tiles and nets, and an optional row-major utilization grid.",
            input_schema: json!({
                "type": "object",
                "properties": {
                    "top_n": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": MAX_TOP_N,
                        "default": DEFAULT_TOP_N
                    },
                    "include_grid": {
                        "type": "boolean",
                        "default": false
                    }
                },
                "additionalProperties": false
            }),
            output_schema: json!({
                "type": "object",
                "required": ["width", "height", "total_wires", "used_wires", "overused_wires", "mean_utilization_permille", "max_utilization_permille", "top_tiles", "top_nets"],
                "properties": {
                    "width": { "type": "integer" },
                    "height": { "type": "integer" },
                    "total_wires": { "type": "integer" },
                    "used_wires": { "type": "integer" },
                    "overused_wires": { "type": "integer" },
                    "mean_utilization_permille": { "type": "integer" },
                    "max_utilization_permille": { "type": "integer" },
                    "top_tiles": { "type": "array" },
                    "top_nets": { "type": "array" },
                    "grid": { "type": "array" }
                }
            }),
        },
        ToolDescriptor {
            name: "siloom_what_if_move",
            description: "Run a transactional speculative cell move and incremental reroute on a cloned design, returning before/after HPWL, WNS, TNS, and Fmax deltas without mutating the base state.",
            input_schema: json!({
                "type": "object",
                "required": ["moves"],
                "properties": {
                    "moves": {
                        "type": "array",
                        "minItems": 1,
                        "maxItems": 16,
                        "items": {
                            "type": "object",
                            "required": ["cell"],
                            "properties": {
                                "cell": { "type": "string" },
                                "bel": { "type": "integer", "minimum": 0 },
                                "x": { "type": "integer", "minimum": 0 },
                                "y": { "type": "integer", "minimum": 0 }
                            },
                            "additionalProperties": false
                        }
                    },
                    "max_route_iters": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": 256,
                        "default": 32
                    }
                },
                "additionalProperties": false
            }),
            output_schema: json!({
                "type": "object",
                "required": ["applied", "rerouted_nets", "before", "after", "delta", "committed"],
                "properties": {
                    "applied": { "type": "array" },
                    "rerouted_nets": { "type": "array" },
                    "before": { "type": "object" },
                    "after": { "type": "object" },
                    "delta": { "type": "object" },
                    "committed": { "type": "boolean" }
                }
            }),
        },
        ToolDescriptor {
            name: "siloom_render_html_report",
            description: "Generate a self-contained single-file HTML report (inline SVG, CSS, and vanilla JS; zero external dependencies) visualizing the tile grid, BEL heatmap, routing congestion, and interactive critical paths.",
            input_schema: json!({
                "type": "object",
                "properties": {
                    "top_n": {
                        "type": "integer",
                        "minimum": 1,
                        "maximum": MAX_TOP_N,
                        "default": DEFAULT_TOP_N
                    }
                },
                "additionalProperties": false
            }),
            output_schema: json!({
                "type": "object",
                "required": ["mime_type", "bytes", "html"],
                "properties": {
                    "mime_type": { "type": "string", "const": "text/html" },
                    "bytes": { "type": "integer" },
                    "html": { "type": "string" }
                }
            }),
        },
    ]
}

/// Dispatch a `tools/call` invocation.
///
/// Returns `Ok(CallToolResult)` for any known tool (including tool-level
/// `isError: true` outcomes), or `Err(unknown_tool_msg)` when `name` is unknown
/// so the JSON-RPC layer can emit `-32602 Invalid params`.
pub fn call_tool(design: &Design, name: &str, arguments: Value) -> Result<CallToolResult, String> {
    match name {
        "siloom_design_summary" => {
            if let Err(err) = serde_json::from_value::<EmptyArgs>(arguments) {
                return Ok(CallToolResult::err(&ToolError::InvalidArguments(
                    err.to_string(),
                )));
            }
            let summary = design_summary(design);
            let value = serde_json::to_value(summary).unwrap_or(Value::Null);
            Ok(CallToolResult::ok(value))
        }
        "siloom_timing_report" => {
            let args: TopNArgs = match serde_json::from_value(arguments) {
                Ok(a) => a,
                Err(err) => {
                    return Ok(CallToolResult::err(&ToolError::InvalidArguments(
                        err.to_string(),
                    )));
                }
            };
            let top_n = match validate_top_n(args.top_n) {
                Ok(n) => n,
                Err(err) => return Ok(CallToolResult::err(&err)),
            };
            let out = timing_report(design, top_n);
            let value = serde_json::to_value(out).unwrap_or(Value::Null);
            Ok(CallToolResult::ok(value))
        }
        "siloom_congestion_map" => {
            let args: CongestionArgs = match serde_json::from_value(arguments) {
                Ok(a) => a,
                Err(err) => {
                    return Ok(CallToolResult::err(&ToolError::InvalidArguments(
                        err.to_string(),
                    )));
                }
            };
            let top_n = match validate_top_n(args.top_n) {
                Ok(n) => n,
                Err(err) => return Ok(CallToolResult::err(&err)),
            };
            let include_grid = args.include_grid.unwrap_or(false);
            let out = congestion_map(design, top_n, include_grid);
            let value = serde_json::to_value(out).unwrap_or(Value::Null);
            Ok(CallToolResult::ok(value))
        }
        "siloom_what_if_move" => {
            let args: WhatIfMoveArgs = match serde_json::from_value(arguments) {
                Ok(a) => a,
                Err(err) => {
                    return Ok(CallToolResult::err(&ToolError::InvalidArguments(
                        err.to_string(),
                    )));
                }
            };
            match what_if_move(design, &args) {
                Ok(out) => {
                    let value = serde_json::to_value(out).unwrap_or(Value::Null);
                    Ok(CallToolResult::ok(value))
                }
                Err(err) => Ok(CallToolResult::err(&err)),
            }
        }
        "siloom_render_html_report" => {
            let args: TopNArgs = match serde_json::from_value(arguments) {
                Ok(a) => a,
                Err(err) => {
                    return Ok(CallToolResult::err(&ToolError::InvalidArguments(
                        err.to_string(),
                    )));
                }
            };
            let top_n = match validate_top_n(args.top_n) {
                Ok(n) => n,
                Err(err) => return Ok(CallToolResult::err(&err)),
            };
            let html = render_html_report(design, top_n);
            let out = HtmlReportOutput {
                mime_type: "text/html",
                bytes: html.len(),
                html,
            };
            let value = serde_json::to_value(out).unwrap_or(Value::Null);
            Ok(CallToolResult::ok(value))
        }
        other => Err(format!("unknown tool `{other}`")),
    }
}
