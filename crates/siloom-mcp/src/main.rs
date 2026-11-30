//! Standalone stdio JSON-RPC 2.0 MCP server binary (`siloom-mcp`).
//!
//! Serves the built-in deterministic mock design over newline-delimited stdio.
//! Library callers with real FPGA architectures (`siloom-arch-*`) can embed
//! [`siloom_mcp::McpServer`] directly with any [`siloom_mcp::Design`].

use siloom_mcp::{McpServer, mock_design};
use std::io::{self, Write as _};
use std::process::ExitCode;

fn main() -> ExitCode {
    let design = match mock_design() {
        Ok(d) => d,
        Err(err) => {
            let mut err_out = io::stderr().lock();
            let _ = writeln!(
                err_out,
                "siloom-mcp: failed to initialize mock design: {err}"
            );
            return ExitCode::FAILURE;
        }
    };

    let server = McpServer::new(design);
    let stdin = io::stdin().lock();
    let stdout = io::stdout().lock();
    if let Err(err) = server.serve(stdin, stdout) {
        let mut err_out = io::stderr().lock();
        let _ = writeln!(err_out, "siloom-mcp: I/O error: {err}");
        return ExitCode::FAILURE;
    }

    ExitCode::SUCCESS
}
