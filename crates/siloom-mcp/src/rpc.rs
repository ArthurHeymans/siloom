//! Zero-bloat newline-delimited JSON-RPC 2.0 MCP server over generic `BufRead`/`Write`.

use crate::design::Design;
use crate::tools::{call_tool, tool_descriptors};
use serde_json::{Value, json};
use std::io::{self, BufRead, Write};

/// Default MCP protocol version advertised by `siloom-mcp`.
pub const DEFAULT_PROTOCOL_VERSION: &str = "2025-06-18";

/// Supported MCP protocol versions (single-message stdio framing; no batching).
const SUPPORTED_PROTOCOL_VERSIONS: &[&str] = &["2025-06-18"];

/// Maximum accepted JSON-RPC line length (1 MiB).
pub const MAX_LINE_BYTES: usize = 1024 * 1024;

// Standard JSON-RPC 2.0 error codes.
const ERR_PARSE: i32 = -32700;
const ERR_INVALID_REQUEST: i32 = -32600;
const ERR_METHOD_NOT_FOUND: i32 = -32601;
const ERR_INVALID_PARAMS: i32 = -32602;
const ERR_INTERNAL: i32 = -32603;

/// Stateless JSON-RPC 2.0 MCP server bound to an immutable [`Design`].
pub struct McpServer {
    design: Design,
}

impl McpServer {
    /// Create a new MCP server serving `design`.
    pub fn new(design: Design) -> Self {
        Self { design }
    }

    /// Borrow the underlying immutable [`Design`].
    pub fn design(&self) -> &Design {
        &self.design
    }

    /// Process one newline-delimited JSON-RPC 2.0 message line.
    ///
    /// Returns `None` for blank lines, valid notifications (no `id`), or
    /// incoming client responses (no `method`).
    pub fn handle_line(&self, line: &str) -> Option<String> {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return None;
        }

        let value: Value = match serde_json::from_str(trimmed) {
            Ok(v) => v,
            Err(err) => {
                return Some(error_response(
                    Value::Null,
                    ERR_PARSE,
                    &format!("parse error: {err}"),
                ));
            }
        };

        let Some(obj) = value.as_object() else {
            return Some(error_response(
                Value::Null,
                ERR_INVALID_REQUEST,
                "JSON-RPC request must be an object (batches are not supported)",
            ));
        };

        let id = obj.get("id").cloned();
        let valid_id = match &id {
            None => None,
            Some(v) if v.is_string() || v.is_i64() || v.is_u64() => Some(v.clone()),
            Some(_) => {
                return Some(error_response(
                    Value::Null,
                    ERR_INVALID_REQUEST,
                    "`id` must be a string or integer",
                ));
            }
        };

        if obj.get("jsonrpc").and_then(Value::as_str) != Some("2.0") {
            return Some(error_response(
                valid_id.unwrap_or(Value::Null),
                ERR_INVALID_REQUEST,
                "`jsonrpc` must be \"2.0\"",
            ));
        }

        // Ignore incoming client responses that carry no `method`.
        let Some(method_val) = obj.get("method") else {
            if obj.contains_key("result") || obj.contains_key("error") {
                return None;
            }
            return Some(error_response(
                valid_id.unwrap_or(Value::Null),
                ERR_INVALID_REQUEST,
                "missing `method` field",
            ));
        };

        let Some(method) = method_val.as_str() else {
            return Some(error_response(
                valid_id.unwrap_or(Value::Null),
                ERR_INVALID_REQUEST,
                "`method` must be a string",
            ));
        };

        // Notifications omit `id` and never receive a response.
        let req_id = valid_id?;

        let params = obj.get("params");
        let response = match method {
            "initialize" => self.handle_initialize(req_id, params),
            "ping" => self.handle_ping(req_id, params),
            "tools/list" => self.handle_tools_list(req_id, params),
            "tools/call" => self.handle_tools_call(req_id, params),
            other => error_response(
                req_id,
                ERR_METHOD_NOT_FOUND,
                &format!("unknown method `{other}`"),
            ),
        };
        Some(response)
    }

    fn handle_initialize(&self, id: Value, params: Option<&Value>) -> String {
        let Some(obj) = params.and_then(Value::as_object) else {
            return error_response(
                id,
                ERR_INVALID_PARAMS,
                "`initialize` requires an object `params`",
            );
        };
        let Some(client_version) = obj.get("protocolVersion").and_then(Value::as_str) else {
            return error_response(
                id,
                ERR_INVALID_PARAMS,
                "missing string `params.protocolVersion`",
            );
        };
        let Some(client_info) = obj.get("clientInfo").and_then(Value::as_object) else {
            return error_response(id, ERR_INVALID_PARAMS, "missing object `params.clientInfo`");
        };
        if !client_info.get("name").is_some_and(Value::is_string) {
            return error_response(
                id,
                ERR_INVALID_PARAMS,
                "missing string `params.clientInfo.name`",
            );
        }
        if !client_info.get("version").is_some_and(Value::is_string) {
            return error_response(
                id,
                ERR_INVALID_PARAMS,
                "missing string `params.clientInfo.version`",
            );
        }
        if !obj.get("capabilities").is_some_and(Value::is_object) {
            return error_response(
                id,
                ERR_INVALID_PARAMS,
                "missing object `params.capabilities`",
            );
        }

        let negotiated = if SUPPORTED_PROTOCOL_VERSIONS.contains(&client_version) {
            client_version
        } else {
            DEFAULT_PROTOCOL_VERSION
        };

        ok_response(
            id,
            json!({
                "protocolVersion": negotiated,
                "capabilities": {
                    "tools": {
                        "listChanged": false
                    }
                },
                "serverInfo": {
                    "name": "siloom-mcp",
                    "version": env!("CARGO_PKG_VERSION")
                }
            }),
        )
    }

    fn handle_ping(&self, id: Value, params: Option<&Value>) -> String {
        if let Some(p) = params
            && !p.is_object()
        {
            return error_response(id, ERR_INVALID_PARAMS, "`params` must be an object");
        }
        ok_response(id, json!({}))
    }

    fn handle_tools_list(&self, id: Value, params: Option<&Value>) -> String {
        if let Some(p) = params
            && !p.is_object()
        {
            return error_response(id, ERR_INVALID_PARAMS, "`params` must be an object");
        }
        match serde_json::to_value(tool_descriptors()) {
            Ok(tools) => ok_response(id, json!({ "tools": tools })),
            Err(err) => error_response(
                id,
                ERR_INTERNAL,
                &format!("failed to serialize tool descriptors: {err}"),
            ),
        }
    }

    fn handle_tools_call(&self, id: Value, params: Option<&Value>) -> String {
        let Some(obj) = params.and_then(Value::as_object) else {
            return error_response(id, ERR_INVALID_PARAMS, "`params` must be an object");
        };
        let Some(name) = obj.get("name").and_then(Value::as_str) else {
            return error_response(id, ERR_INVALID_PARAMS, "missing string `params.name`");
        };
        let arguments = match obj.get("arguments") {
            None => json!({}),
            Some(v) if v.is_object() => v.clone(),
            Some(_) => {
                return error_response(
                    id,
                    ERR_INVALID_PARAMS,
                    "`params.arguments` must be an object",
                );
            }
        };

        match call_tool(&self.design, name, arguments) {
            Ok(result) => match serde_json::to_value(result) {
                Ok(v) => ok_response(id, v),
                Err(err) => error_response(
                    id,
                    ERR_INTERNAL,
                    &format!("failed to serialize tool result: {err}"),
                ),
            },
            Err(msg) => error_response(id, ERR_INVALID_PARAMS, &msg),
        }
    }

    /// Run the newline-delimited JSON-RPC 2.0 loop until EOF.
    ///
    /// Lines longer than [`MAX_LINE_BYTES`] are discarded through their
    /// trailing newline and answered with `-32600` (`Invalid Request`).
    pub fn serve<R: BufRead, W: Write>(&self, mut reader: R, mut writer: W) -> io::Result<()> {
        let mut buf = Vec::new();
        loop {
            buf.clear();
            let (read_bytes, truncated) = read_bounded_line(&mut reader, &mut buf, MAX_LINE_BYTES)?;
            if read_bytes == 0 {
                return Ok(());
            }

            if truncated {
                let resp = error_response(
                    Value::Null,
                    ERR_INVALID_REQUEST,
                    "request line exceeds 1 MiB limit",
                );
                writer.write_all(resp.as_bytes())?;
                writer.write_all(b"\n")?;
                writer.flush()?;
                continue;
            }

            let line = match std::str::from_utf8(&buf) {
                Ok(s) => s,
                Err(_) => {
                    let resp = error_response(Value::Null, ERR_PARSE, "invalid UTF-8 input");
                    writer.write_all(resp.as_bytes())?;
                    writer.write_all(b"\n")?;
                    writer.flush()?;
                    continue;
                }
            };

            if let Some(resp) = self.handle_line(line) {
                writer.write_all(resp.as_bytes())?;
                writer.write_all(b"\n")?;
                writer.flush()?;
            }
        }
    }
}

/// Read one `\n`-terminated line up to `limit` bytes.
///
/// If the line exceeds `limit`, remaining bytes up to the next `\n` (or EOF)
/// are drained and `(_, true)` is returned.
fn read_bounded_line<R: BufRead>(
    reader: &mut R,
    buf: &mut Vec<u8>,
    limit: usize,
) -> io::Result<(usize, bool)> {
    let mut total = 0usize;
    let mut truncated = false;
    loop {
        let available = reader.fill_buf()?;
        if available.is_empty() {
            return Ok((total, truncated));
        }
        let nl_pos = available.iter().position(|&b| b == b'\n');
        let chunk_len = nl_pos.map_or(available.len(), |p| p + 1);
        if !truncated {
            let remaining = limit.saturating_sub(buf.len());
            if chunk_len <= remaining {
                buf.extend_from_slice(&available[..chunk_len]);
            } else {
                truncated = true;
            }
        }
        total = total.saturating_add(chunk_len);
        reader.consume(chunk_len);
        if nl_pos.is_some() {
            return Ok((total, truncated));
        }
    }
}

fn ok_response(id: Value, result: Value) -> String {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "result": result,
    })
    .to_string()
}

fn error_response(id: Value, code: i32, message: &str) -> String {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": code,
            "message": message,
        }
    })
    .to_string()
}
