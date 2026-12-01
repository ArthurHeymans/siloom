//! Deterministic FNV-1a 64-bit content digests.

use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::fmt;

const FNV_OFFSET_BASIS: u64 = 0xcbf29ce484222325;
const FNV_PRIME: u64 = 0x100000001b3;

/// Compute a deterministic 64-bit FNV-1a digest over raw bytes.
///
/// Matches `siloom_archive::fnv1a_bytes` without pulling in archive dependencies.
pub fn fnv1a_u64(bytes: &[u8]) -> u64 {
    let mut h = FNV_OFFSET_BASIS;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(FNV_PRIME);
    }
    h
}

/// 64-bit FNV-1a digest serialized as a fixed 16-character lowercase hex string.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(transparent)]
pub struct Digest(pub u64);

impl Digest {
    /// Compute the FNV-1a digest of raw bytes.
    pub fn of_bytes(bytes: &[u8]) -> Self {
        Self(fnv1a_u64(bytes))
    }

    /// Compute the FNV-1a digest of a UTF-8 string's raw bytes.
    pub fn of_str(s: &str) -> Self {
        Self::of_bytes(s.as_bytes())
    }

    /// Return the raw 64-bit value.
    pub fn as_u64(self) -> u64 {
        self.0
    }
}

impl fmt::Display for Digest {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:016x}", self.0)
    }
}

impl Serialize for Digest {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_string())
    }
}

impl<'de> Deserialize<'de> for Digest {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let s = String::deserialize(deserializer)?;
        if s.len() != 16 || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(serde::de::Error::custom(format!(
                "invalid FNV-1a hex digest `{s}` (expected 16 hex chars)"
            )));
        }
        let val = u64::from_str_radix(&s, 16).map_err(serde::de::Error::custom)?;
        Ok(Self(val))
    }
}
