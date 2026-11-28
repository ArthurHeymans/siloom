//! Versioned zero-copy `rkyv` (0.8) chipdb archive implementing [`DeviceView`].
//!
//! Stores compact SoA + CSR routing graphs with pinned schema version and
//! upstream database digest, validated via `rkyv::access` + structural bounds
//! checks before exposing [`DeviceView`].

use rkyv::rancor::Error as RancorError;
use rkyv::util::AlignedVec;
use rkyv::{Archive, Deserialize, Serialize};
use siloom_physdb::{BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, PipId, TileCoord, WireId};
use std::collections::HashMap;
use thiserror::Error;

pub const SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Error)]
pub enum ArchiveError {
    #[error("rkyv serialization failed: {0}")]
    Serialize(String),
    #[error("rkyv bytecheck validation failed: {0}")]
    Validate(String),
    #[error("unsupported archive schema version {found} (expected {expected})")]
    VersionMismatch { found: u32, expected: u32 },
    #[error("corrupt archive structure: {0}")]
    Corrupt(String),
}

#[derive(Debug, Clone, Archive, Serialize, Deserialize)]
pub struct ChipArchive {
    pub schema_version: u32,
    pub upstream_digest: u64,
    pub family: String,
    pub part: String,
    pub package: String,
    pub speed_grade: String,
    pub source_version: String,
    pub width: u16,
    pub height: u16,

    /// Interned string table for BEL kinds and pin names.
    pub strings: Vec<String>,

    // BEL SoA + CSR pins
    pub bel_kind_sym: Vec<u32>,
    pub bel_x: Vec<u16>,
    pub bel_y: Vec<u16>,
    pub bel_z: Vec<u16>,
    pub bel_pin_offsets: Vec<u32>, // len = num_bels + 1
    pub bel_pin_sym: Vec<u32>,
    pub bel_pin_wire: Vec<u32>,

    // Wire SoA + CSR downhill PIPs
    pub wire_x: Vec<u16>,
    pub wire_y: Vec<u16>,
    pub wire_downhill_offsets: Vec<u32>, // len = num_wires + 1
    pub wire_downhill_pips: Vec<u32>,

    // PIP SoA
    pub pip_src: Vec<u32>,
    pub pip_dst: Vec<u32>,
    pub pip_delay_min: Vec<i32>,
    pub pip_delay_max: Vec<i32>,
}

impl ChipArchive {
    /// Build a compact, deterministic [`ChipArchive`] from any [`DeviceView`].
    pub fn from_device_view(view: &dyn DeviceView, upstream_digest: u64) -> Self {
        let meta = view.meta();
        let num_bels = view.num_bels();
        let num_wires = view.num_wires();
        let num_pips = view.num_pips();

        let mut strings: Vec<String> = Vec::new();
        let mut sym_map: HashMap<String, u32> = HashMap::new();
        let mut intern = |s: &str| -> u32 {
            if let Some(&id) = sym_map.get(s) {
                return id;
            }
            let id = strings.len() as u32;
            strings.push(s.to_owned());
            sym_map.insert(s.to_owned(), id);
            id
        };

        let mut bel_kind_sym = Vec::with_capacity(num_bels);
        let mut bel_x = Vec::with_capacity(num_bels);
        let mut bel_y = Vec::with_capacity(num_bels);
        let mut bel_z = Vec::with_capacity(num_bels);
        let mut bel_pin_offsets = Vec::with_capacity(num_bels + 1);
        let mut bel_pin_sym = Vec::new();
        let mut bel_pin_wire = Vec::new();
        bel_pin_offsets.push(0);

        for i in 0..num_bels {
            let bid = BelId(i as u32);
            let k = view.bel_kind(bid).unwrap_or("");
            let c = view.bel_coord(bid).unwrap_or(TileCoord { x: 0, y: 0 });
            let z = view.bel_z(bid).unwrap_or(0);
            bel_kind_sym.push(intern(k));
            bel_x.push(c.x);
            bel_y.push(c.y);
            bel_z.push(z);
            for (pn, wid) in view.bel_pins(bid) {
                bel_pin_sym.push(intern(pn));
                bel_pin_wire.push(wid.0);
            }
            bel_pin_offsets.push(bel_pin_sym.len() as u32);
        }

        let mut wire_x = Vec::with_capacity(num_wires);
        let mut wire_y = Vec::with_capacity(num_wires);
        let mut wire_downhill_offsets = Vec::with_capacity(num_wires + 1);
        let mut wire_downhill_pips = Vec::new();
        wire_downhill_offsets.push(0);

        for i in 0..num_wires {
            let wid = WireId(i as u32);
            let c = view.wire_coord(wid).unwrap_or(TileCoord { x: 0, y: 0 });
            wire_x.push(c.x);
            wire_y.push(c.y);
            if let Some(pips) = view.wire_downhill_pips(wid) {
                for &pid in pips {
                    wire_downhill_pips.push(pid.0);
                }
            }
            wire_downhill_offsets.push(wire_downhill_pips.len() as u32);
        }

        let mut pip_src = Vec::with_capacity(num_pips);
        let mut pip_dst = Vec::with_capacity(num_pips);
        let mut pip_delay_min = Vec::with_capacity(num_pips);
        let mut pip_delay_max = Vec::with_capacity(num_pips);

        for i in 0..num_pips {
            let pid = PipId(i as u32);
            pip_src.push(view.pip_src(pid).map_or(0, |w| w.0));
            pip_dst.push(view.pip_dst(pid).map_or(0, |w| w.0));
            let d = view.pip_delay(pid).unwrap_or_default();
            pip_delay_min.push(d.min.0);
            pip_delay_max.push(d.max.0);
        }

        Self {
            schema_version: SCHEMA_VERSION,
            upstream_digest,
            family: meta.family.clone(),
            part: meta.part.clone(),
            package: meta.package.clone(),
            speed_grade: meta.speed_grade.clone(),
            source_version: meta.source_version.clone(),
            width: meta.width,
            height: meta.height,
            strings,
            bel_kind_sym,
            bel_x,
            bel_y,
            bel_z,
            bel_pin_offsets,
            bel_pin_sym,
            bel_pin_wire,
            wire_x,
            wire_y,
            wire_downhill_offsets,
            wire_downhill_pips,
            pip_src,
            pip_dst,
            pip_delay_min,
            pip_delay_max,
        }
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, ArchiveError> {
        rkyv::to_bytes::<RancorError>(self)
            .map(|v| v.into_vec())
            .map_err(|e| ArchiveError::Serialize(e.to_string()))
    }
}

/// Validated zero-copy `rkyv` archive implementing [`DeviceView`].
pub struct LoadedArchive {
    bytes: AlignedVec<16>,
    meta: DeviceMeta,
    /// Native-endian contiguous CSR of downhill [`PipId`]s so
    /// [`DeviceView::wire_downhill_pips`] returns a direct `&[PipId]` slice.
    downhill_pips: Vec<PipId>,
}

impl LoadedArchive {
    /// Load and validate a serialized [`ChipArchive`] directly from a file into
    /// a single 16-byte-aligned buffer (avoiding an extra full-file copy).
    pub fn from_file(path: impl AsRef<std::path::Path>) -> Result<Self, ArchiveError> {
        let mut file = std::fs::File::open(path)
            .map_err(|e| ArchiveError::Corrupt(format!("cannot open archive: {e}")))?;
        let len = file
            .metadata()
            .map(|m| m.len() as usize)
            .unwrap_or(0);
        let mut bytes = AlignedVec::<16>::with_capacity(len);
        let mut buf = Vec::new();
        if len > 0 {
            bytes.resize(len, 0);
            use std::io::Read;
            file.read_exact(&mut bytes)
                .map_err(|e| ArchiveError::Corrupt(format!("cannot read archive: {e}")))?;
        } else {
            use std::io::Read;
            file.read_to_end(&mut buf)
                .map_err(|e| ArchiveError::Corrupt(format!("cannot read archive: {e}")))?;
            bytes.extend_from_slice(&buf);
        }
        Self::from_aligned(bytes)
    }

    /// Validate and load a serialized [`ChipArchive`] byte buffer.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, ArchiveError> {
        let mut bytes = AlignedVec::<16>::with_capacity(raw.len());
        bytes.extend_from_slice(raw);
        Self::from_aligned(bytes)
    }

    fn from_aligned(bytes: AlignedVec<16>) -> Result<Self, ArchiveError> {

        let arch = rkyv::access::<ArchivedChipArchive, RancorError>(&bytes)
            .map_err(|e| ArchiveError::Validate(e.to_string()))?;

        let version: u32 = arch.schema_version.into();
        if version != SCHEMA_VERSION {
            return Err(ArchiveError::VersionMismatch {
                found: version,
                expected: SCHEMA_VERSION,
            });
        }

        let num_strings = arch.strings.len();
        let num_bels = arch.bel_kind_sym.len();
        let num_wires = arch.wire_x.len();
        let num_pips = arch.pip_src.len();

        // Validate parallel SoA lengths.
        if arch.bel_x.len() != num_bels
            || arch.bel_y.len() != num_bels
            || arch.bel_z.len() != num_bels
            || arch.bel_pin_offsets.len() != num_bels + 1
            || arch.bel_pin_sym.len() != arch.bel_pin_wire.len()
        {
            return Err(ArchiveError::Corrupt("mismatched BEL SoA lengths".into()));
        }
        if arch.wire_y.len() != num_wires
            || arch.wire_downhill_offsets.len() != num_wires + 1
        {
            return Err(ArchiveError::Corrupt("mismatched wire SoA lengths".into()));
        }
        if arch.pip_dst.len() != num_pips
            || arch.pip_delay_min.len() != num_pips
            || arch.pip_delay_max.len() != num_pips
        {
            return Err(ArchiveError::Corrupt("mismatched PIP SoA lengths".into()));
        }

        // Validate BEL symbols & pin CSR zero-start, monotonicity, and bounds.
        for s in arch.bel_kind_sym.iter() {
            let sym: u32 = (*s).into();
            if (sym as usize) >= num_strings {
                return Err(ArchiveError::Corrupt("BEL kind sym out of bounds".into()));
            }
        }
        if u32::from(arch.bel_pin_offsets[0]) != 0 {
            return Err(ArchiveError::Corrupt("BEL pin CSR must start at offset 0".into()));
        }
        let mut prev_off = 0usize;
        for o in arch.bel_pin_offsets.iter() {
            let cur = u32::from(*o) as usize;
            if cur < prev_off || cur > arch.bel_pin_sym.len() {
                return Err(ArchiveError::Corrupt("non-monotonic or OOB BEL pin offset".into()));
            }
            prev_off = cur;
        }
        if prev_off != arch.bel_pin_sym.len() {
            return Err(ArchiveError::Corrupt("BEL pin offset tail mismatch".into()));
        }
        for (&sym_le, &w_le) in arch.bel_pin_sym.iter().zip(arch.bel_pin_wire.iter()) {
            if (u32::from(sym_le) as usize) >= num_strings
                || (u32::from(w_le) as usize) >= num_wires
            {
                return Err(ArchiveError::Corrupt("BEL pin sym/wire out of bounds".into()));
            }
        }

        // Validate PIP endpoints first so we can verify CSR source ownership.
        for (&s_le, &d_le) in arch.pip_src.iter().zip(arch.pip_dst.iter()) {
            if (u32::from(s_le) as usize) >= num_wires
                || (u32::from(d_le) as usize) >= num_wires
            {
                return Err(ArchiveError::Corrupt("PIP src/dst wire out of bounds".into()));
            }
        }

        // Validate wire downhill CSR: zero-start, monotonic, exact source ownership,
        // and exactly-once coverage of every PIP in `0..num_pips`.
        if u32::from(arch.wire_downhill_offsets[0]) != 0 {
            return Err(ArchiveError::Corrupt("wire CSR must start at offset 0".into()));
        }
        let mut prev_w = 0usize;
        for o in arch.wire_downhill_offsets.iter() {
            let cur = u32::from(*o) as usize;
            if cur < prev_w || cur > arch.wire_downhill_pips.len() {
                return Err(ArchiveError::Corrupt("non-monotonic or OOB wire CSR offset".into()));
            }
            prev_w = cur;
        }
        if prev_w != arch.wire_downhill_pips.len() {
            return Err(ArchiveError::Corrupt("wire CSR tail mismatch".into()));
        }
        if arch.wire_downhill_pips.len() != num_pips {
            return Err(ArchiveError::Corrupt(
                "wire CSR downhill PIP count != num_pips (omitted or repeated PIP)".into(),
            ));
        }

        let mut seen_pip = vec![false; num_pips];
        let mut downhill_pips = Vec::with_capacity(num_pips);
        for w_idx in 0..num_wires {
            let start = u32::from(arch.wire_downhill_offsets[w_idx]) as usize;
            let end = u32::from(arch.wire_downhill_offsets[w_idx + 1]) as usize;
            for k in start..end {
                let pid = u32::from(arch.wire_downhill_pips[k]) as usize;
                if pid >= num_pips {
                    return Err(ArchiveError::Corrupt("downhill PIP ID out of bounds".into()));
                }
                if u32::from(arch.pip_src[pid]) as usize != w_idx {
                    return Err(ArchiveError::Corrupt(
                        "downhill CSR lists PIP under wrong source wire".into(),
                    ));
                }
                if seen_pip[pid] {
                    return Err(ArchiveError::Corrupt("duplicate PIP ID in downhill CSR".into()));
                }
                seen_pip[pid] = true;
                downhill_pips.push(PipId(pid as u32));
            }
        }

        let meta = DeviceMeta {
            family: arch.family.as_str().to_owned(),
            part: arch.part.as_str().to_owned(),
            package: arch.package.as_str().to_owned(),
            speed_grade: arch.speed_grade.as_str().to_owned(),
            source_version: arch.source_version.as_str().to_owned(),
            width: arch.width.into(),
            height: arch.height.into(),
        };

        Ok(Self {
            bytes,
            meta,
            downhill_pips,
        })
    }

    #[inline]
    fn root(&self) -> &ArchivedChipArchive {
        // SAFETY: `self.bytes` was validated in `LoadedArchive::from_bytes` and never mutated.
        unsafe { rkyv::access_unchecked::<ArchivedChipArchive>(&self.bytes) }
    }

    pub fn upstream_digest(&self) -> u64 {
        self.root().upstream_digest.into()
    }
}

impl DeviceView for LoadedArchive {
    fn meta(&self) -> &DeviceMeta {
        &self.meta
    }
    fn num_bels(&self) -> usize {
        self.root().bel_kind_sym.len()
    }
    fn num_wires(&self) -> usize {
        self.root().wire_x.len()
    }
    fn num_pips(&self) -> usize {
        self.root().pip_src.len()
    }
    fn bel_kind(&self, bel: BelId) -> Option<&str> {
        let r = self.root();
        let sym = u32::from(*r.bel_kind_sym.get(bel.0 as usize)?) as usize;
        Some(r.strings[sym].as_str())
    }
    fn bel_coord(&self, bel: BelId) -> Option<TileCoord> {
        let r = self.root();
        let idx = bel.0 as usize;
        Some(TileCoord {
            x: (*r.bel_x.get(idx)?).into(),
            y: (*r.bel_y.get(idx)?).into(),
        })
    }
    fn bel_z(&self, bel: BelId) -> Option<u16> {
        let r = self.root();
        Some((*r.bel_z.get(bel.0 as usize)?).into())
    }
    fn bel_pin_wire(&self, bel: BelId, pin: &str) -> Option<WireId> {
        let r = self.root();
        let idx = bel.0 as usize;
        if idx >= r.bel_kind_sym.len() {
            return None;
        }
        let start = u32::from(r.bel_pin_offsets[idx]) as usize;
        let end = u32::from(r.bel_pin_offsets[idx + 1]) as usize;
        for k in start..end {
            let sym = u32::from(r.bel_pin_sym[k]) as usize;
            if r.strings[sym].as_str() == pin {
                return Some(WireId(r.bel_pin_wire[k].into()));
            }
        }
        None
    }
    fn bel_pins(&self, bel: BelId) -> Vec<(&str, WireId)> {
        let r = self.root();
        let idx = bel.0 as usize;
        if idx >= r.bel_kind_sym.len() {
            return Vec::new();
        }
        let start = u32::from(r.bel_pin_offsets[idx]) as usize;
        let end = u32::from(r.bel_pin_offsets[idx + 1]) as usize;
        let mut out = Vec::with_capacity(end - start);
        for k in start..end {
            let sym = u32::from(r.bel_pin_sym[k]) as usize;
            out.push((r.strings[sym].as_str(), WireId(r.bel_pin_wire[k].into())));
        }
        out
    }
    fn wire_coord(&self, wire: WireId) -> Option<TileCoord> {
        let r = self.root();
        let idx = wire.0 as usize;
        Some(TileCoord {
            x: (*r.wire_x.get(idx)?).into(),
            y: (*r.wire_y.get(idx)?).into(),
        })
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        let r = self.root();
        let idx = wire.0 as usize;
        if idx >= r.wire_x.len() {
            return None;
        }
        let start = u32::from(r.wire_downhill_offsets[idx]) as usize;
        let end = u32::from(r.wire_downhill_offsets[idx + 1]) as usize;
        Some(&self.downhill_pips[start..end])
    }
    fn pip_src(&self, pip: PipId) -> Option<WireId> {
        Some(WireId((*self.root().pip_src.get(pip.0 as usize)?).into()))
    }
    fn pip_dst(&self, pip: PipId) -> Option<WireId> {
        Some(WireId((*self.root().pip_dst.get(pip.0 as usize)?).into()))
    }
    fn pip_delay(&self, pip: PipId) -> Option<DelayPair> {
        let r = self.root();
        let idx = pip.0 as usize;
        Some(DelayPair {
            min: DelayPs((*r.pip_delay_min.get(idx)?).into()),
            max: DelayPs((*r.pip_delay_max.get(idx)?).into()),
        })
    }
}

/// FNV-1a 64-bit digest helper for recording upstream chipdb hashes.
pub fn fnv1a_bytes(data: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for &b in data {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_physdb::ChipDb;

    #[test]
    fn round_trip_parity_matches_mock_grid_exactly() {
        let db = ChipDb::mock_grid(6, 6);
        let archive = ChipArchive::from_device_view(&db, 0xdead_beef);
        let bytes = archive.to_bytes().unwrap();
        let loaded = LoadedArchive::from_bytes(&bytes).unwrap();

        assert_eq!(loaded.upstream_digest(), 0xdead_beef);
        assert_eq!(loaded.meta().part, db.meta().part);
        assert_eq!(loaded.num_bels(), db.num_bels());
        assert_eq!(loaded.num_wires(), db.num_wires());
        assert_eq!(loaded.num_pips(), db.num_pips());

        for i in 0..db.num_bels() {
            let b = BelId(i as u32);
            assert_eq!(loaded.bel_kind(b), db.bel_kind(b));
            assert_eq!(loaded.bel_coord(b), db.bel_coord(b));
            assert_eq!(loaded.bel_z(b), db.bel_z(b));
            assert_eq!(loaded.bel_pins(b), db.bel_pins(b));
            for (pn, w) in db.bel_pins(b) {
                assert_eq!(loaded.bel_pin_wire(b, pn), Some(w));
            }
        }
        for i in 0..db.num_wires() {
            let w = WireId(i as u32);
            assert_eq!(loaded.wire_coord(w), db.wire_coord(w));
            assert_eq!(loaded.wire_downhill_pips(w), db.wire_downhill_pips(w));
        }
        for i in 0..db.num_pips() {
            let p = PipId(i as u32);
            assert_eq!(loaded.pip_src(p), db.pip_src(p));
            assert_eq!(loaded.pip_dst(p), db.pip_dst(p));
            assert_eq!(loaded.pip_delay(p), db.pip_delay(p));
        }
    }

    #[test]
    fn rejects_truncated_and_wrong_version_archives() {
        let db = ChipDb::mock_grid(2, 2);
        let mut archive = ChipArchive::from_device_view(&db, 1);
        let bytes = archive.to_bytes().unwrap();
        assert!(LoadedArchive::from_bytes(&bytes[..bytes.len() / 2]).is_err());

        archive.schema_version = 999;
        let bad_ver = archive.to_bytes().unwrap();
        assert!(matches!(
            LoadedArchive::from_bytes(&bad_ver),
            Err(ArchiveError::VersionMismatch { found: 999, .. })
        ));

        // Corrupt CSR ownership: assign PIP 0's pip_src to a different wire than its CSR row.
        let mut bad_csr = ChipArchive::from_device_view(&db, 1);
        let orig_src = bad_csr.pip_src[0];
        bad_csr.pip_src[0] = (orig_src + 1) % (bad_csr.wire_x.len() as u32);
        let bad_csr_bytes = bad_csr.to_bytes().unwrap();
        assert!(matches!(
            LoadedArchive::from_bytes(&bad_csr_bytes),
            Err(ArchiveError::Corrupt(_))
        ));
    }
}
