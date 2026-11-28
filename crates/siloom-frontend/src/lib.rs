//! Pure-Rust synthesizable Verilog-2001 RTL frontend for Siloom.
//!
//! Parses synthesizable Verilog modules and elaborates them directly into
//! [`siloom_ir::Netlist`] primitives described by a [`siloom_synth::TechLibrary`],
//! ready for [`siloom_synth::AigLutMapper`] and [`siloom_synth::ConeEquivOracle`].

pub mod ast;
pub mod elaborate;
pub mod lexer;
pub mod parser;

use siloom_ir::Netlist;
use siloom_synth::TechLibrary;
use thiserror::Error;

pub use ast::{Module, Span};
pub use elaborate::{ElaborateConfig, elaborate_module};
pub use parser::{parse_module, parse_modules};

/// Errors produced during lexing, parsing, or elaboration of Verilog RTL.
#[derive(Debug, Error)]
pub enum FrontendError {
    #[error("lex error at {line}:{col}: {message}")]
    Lex {
        line: u32,
        col: u32,
        message: String,
    },
    #[error("parse error at {line}:{col}: {message}")]
    Parse {
        line: u32,
        col: u32,
        message: String,
    },
    #[error("unsupported Verilog construct at {line}:{col}: {message}")]
    Unsupported {
        line: u32,
        col: u32,
        message: String,
    },
    #[error("undeclared signal `{name}` at {line}:{col}")]
    UndeclaredSignal {
        name: String,
        line: u32,
        col: u32,
    },
    #[error("width mismatch at {line}:{col}: expected {expected} bit(s), found {found} bit(s)")]
    WidthMismatch {
        expected: usize,
        found: usize,
        line: u32,
        col: u32,
    },
    #[error("elaboration error at {line}:{col}: {message}")]
    Elaborate {
        line: u32,
        col: u32,
        message: String,
    },
    #[error("undriven signal `{name}`")]
    UndrivenSignal { name: String },
    #[error("IR error: {0}")]
    Ir(#[from] siloom_ir::IrError),
}

/// Parse and elaborate a single Verilog-2001 module using the default generic [`TechLibrary`].
pub fn elaborate_verilog(src: &str) -> Result<Netlist, FrontendError> {
    elaborate_verilog_with_library(src, TechLibrary::generic())
}

/// Parse and elaborate a single Verilog-2001 module using a custom [`TechLibrary`].
pub fn elaborate_verilog_with_library(
    src: &str,
    tech_library: TechLibrary,
) -> Result<Netlist, FrontendError> {
    let module = parse_module(src)?;
    let config = ElaborateConfig {
        tech_library,
        ..ElaborateConfig::default()
    };
    elaborate_module(&module, &config)
}
