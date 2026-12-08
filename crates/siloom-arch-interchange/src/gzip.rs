//! RFC 1952 (gzip) codec backed by `flate2` (`zlib-rs` pure-Rust backend).
//!
//! Supports concatenated gzip members, full RFC 1952 headers (`FEXTRA`,
//! `FNAME`, `FCOMMENT`, `FHCRC`), strict output-size limits, and deterministic
//! gzip compression (`MTIME=0`, `OS=255`).

use flate2::bufread::MultiGzDecoder;
use flate2::{Compression, Crc, GzBuilder};
use std::io::{Read, Write};
use thiserror::Error;

/// Standard gzip magic bytes (`1f 8b`).
pub const GZIP_MAGIC: [u8; 2] = [0x1f, 0x8b];

/// Default maximum decompressed payload size (512 MiB).
pub const DEFAULT_MAX_DECOMPRESSED_BYTES: usize = 512 * 1024 * 1024;

#[derive(Debug, Error, PartialEq, Eq)]
pub enum GzipError {
    #[error("invalid or corrupted gzip stream: {0}")]
    InvalidStream(String),
    #[error("decompressed output exceeds limit of {limit} bytes")]
    OutputLimitExceeded { limit: usize },
}

/// Returns `true` if `bytes` begins with the RFC 1952 gzip magic `0x1f, 0x8b`.
#[inline]
pub fn is_gzip(bytes: &[u8]) -> bool {
    bytes.len() >= 2 && bytes[0] == GZIP_MAGIC[0] && bytes[1] == GZIP_MAGIC[1]
}

/// Compute standard IEEE 802.3 CRC-32 (reflected polynomial `0xEDB88320`).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = Crc::new();
    crc.update(data);
    crc.sum()
}

/// Gzip-compress `payload` with a fixed header (`MTIME=0`, `OS=255`), so the
/// output depends only on the payload.
pub fn compress(payload: &[u8]) -> Vec<u8> {
    let mut encoder = GzBuilder::new()
        .mtime(0)
        .operating_system(255)
        .write(Vec::new(), Compression::default());
    encoder
        .write_all(payload)
        .expect("writing to Vec<u8> cannot fail");
    encoder.finish().expect("finishing Vec<u8> cannot fail")
}

/// Decompress one or more concatenated RFC 1952 gzip members, failing closed if
/// the stream is malformed, truncated, fails CRC-32/ISIZE checks, or exceeds
/// `max_output_bytes`.
pub fn decompress(input: &[u8], max_output_bytes: usize) -> Result<Vec<u8>, GzipError> {
    if !is_gzip(input) {
        return Err(GzipError::InvalidStream("missing gzip magic bytes".into()));
    }
    let decoder = MultiGzDecoder::new(input);
    let mut limited = decoder.take(max_output_bytes.saturating_add(1) as u64);
    let mut out = Vec::new();
    limited
        .read_to_end(&mut out)
        .map_err(|e| GzipError::InvalidStream(e.to_string()))?;
    if out.len() > max_output_bytes {
        return Err(GzipError::OutputLimitExceeded {
            limit: max_output_bytes,
        });
    }
    Ok(out)
}
