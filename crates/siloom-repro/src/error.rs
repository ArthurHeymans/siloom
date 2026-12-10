//! Error types for `siloom-repro`.

use crate::digest::Digest;
use std::path::PathBuf;
use thiserror::Error;

/// Errors returned by bundle I/O, integrity verification, anonymization, and reduction.
#[derive(Debug, Error)]
pub enum ReproError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),

    #[error("IR import error: {0}")]
    Ir(#[from] siloom_ir::IrError),

    #[error("unsupported bundle schema version {found} (expected {expected})")]
    UnsupportedSchemaVersion { found: u32, expected: u32 },

    #[error("bundle destination already exists: {}", .0.display())]
    DestinationExists(PathBuf),

    #[error("invalid bundle structure: {0}")]
    InvalidBundle(String),

    #[error("digest mismatch for `{file}`: expected {expected}, found {found}")]
    DigestMismatch {
        file: String,
        expected: Digest,
        found: Digest,
    },

    #[error("invalid Yosys JSON structure: {0}")]
    InvalidYosysJson(String),

    #[error("oracle did not reproduce the failure on the original input")]
    BaselineNotReproduced,

    #[error("oracle was non-deterministic: final recheck rejected the accepted reduced input")]
    FlakyOracle,

    #[error("unsupported construct prevented transformation: {0}")]
    UnsupportedTransform(String),
}
