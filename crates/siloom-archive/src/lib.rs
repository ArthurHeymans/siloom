//! Versioned zero-copy `rkyv` (0.8) + `memmap2` chipdb archive implementing [`DeviceView`].
//!
//! Stores compact SoA + pre-baked CSR routing graphs with pinned schema version
//! and upstream database digest. [`LoadedArchive::from_file`] reads and deeply
//! validates an owned 16-byte-aligned snapshot, while `unsafe` [`LoadedArchive::from_file_mmap`]
//! memory-maps immutable archives directly; both expose zero-copy [`FastRouterGraph`] slices.
#![allow(unsafe_code)]

use memmap2::Mmap;
use rkyv::rancor::Error as RancorError;
use rkyv::util::AlignedVec;
use rkyv::{Archive, Deserialize, Serialize};
use rustc_hash::FxHashMap;
use siloom_physdb::{
    BelId, DelayPair, DelayPs, DeviceMeta, DeviceView, FAST_EDGE_CLOCK, FastRouterGraph, PipId,
    TileCoord, WireId,
};
use std::ops::Deref;
use thiserror::Error;

pub const SCHEMA_VERSION: u32 = 3;
const COST_SCALE: i64 = 1024;
const FABRIC_PIP_MAX_SPAN: i64 = 8;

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
    #[error("stale archive: upstream_digest {found:016x} != DB digest {expected:016x}")]
    Stale { found: u64, expected: u64 },
    #[error("cannot write archive: {0}")]
    Write(#[from] std::io::Error),
}

#[derive(Debug, Clone, Copy, Archive, Serialize, Deserialize)]
#[repr(C)]
pub struct ArchiveCoord {
    pub x: u16,
    pub y: u16,
}

#[derive(Debug, Clone, Copy, Archive, Serialize, Deserialize)]
#[repr(C)]
pub struct ArchiveEdge {
    pub dst: u32,
    pub pip: u32,
    pub delay_max: i32,
    pub flags: u32,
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

    /// Precomputed admissible A* heuristics (scaled by `COST_SCALE = 1024`).
    pub fabric_h_per_tile: i64,
    pub global_h_per_tile: i64,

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

    // Wire SoA + CSR downhill PIPs & pre-baked router edges
    pub wire_coords: Vec<ArchiveCoord>,
    pub wire_downhill_offsets: Vec<u32>, // len = num_wires + 1
    pub wire_downhill_pips: Vec<u32>,
    pub wire_downhill_edges: Vec<ArchiveEdge>,

    // PIP SoA
    pub pip_src: Vec<u32>,
    pub pip_dst: Vec<u32>,
    pub pip_delay_min: Vec<i32>,
    pub pip_delay_max: Vec<i32>,
    pub pip_flags: Vec<u8>,
}

impl ChipArchive {
    /// Build a compact, deterministic [`ChipArchive`] from any [`DeviceView`].
    pub fn from_device_view(view: &dyn DeviceView, upstream_digest: u64) -> Self {
        let meta = view.meta();
        let num_bels = view.num_bels();
        let num_wires = view.num_wires();
        let num_pips = view.num_pips();

        let mut strings: Vec<String> = Vec::new();
        let mut sym_map: FxHashMap<String, u32> = FxHashMap::default();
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

        let mut wire_coords = Vec::with_capacity(num_wires);
        for i in 0..num_wires {
            let c = view
                .wire_coord(WireId(i as u32))
                .unwrap_or(TileCoord { x: 0, y: 0 });
            wire_coords.push(ArchiveCoord { x: c.x, y: c.y });
        }

        let mut pip_src = Vec::with_capacity(num_pips);
        let mut pip_dst = Vec::with_capacity(num_pips);
        let mut pip_delay_min = Vec::with_capacity(num_pips);
        let mut pip_delay_max = Vec::with_capacity(num_pips);
        let mut pip_flags = Vec::with_capacity(num_pips);
        let mut global_min = i64::MAX;
        let mut fabric_min = i64::MAX;

        for i in 0..num_pips {
            let pid = PipId(i as u32);
            let src = view.pip_src(pid).map_or(0, |w| w.0);
            let dst = view.pip_dst(pid).map_or(0, |w| w.0);
            let d = view.pip_delay(pid).unwrap_or_default();
            let pflag = if view.pip_is_clock(pid) {
                FAST_EDGE_CLOCK as u8
            } else {
                0
            };
            pip_src.push(src);
            pip_dst.push(dst);
            pip_delay_min.push(d.min.0);
            pip_delay_max.push(d.max.0);
            pip_flags.push(pflag);
            if (src as usize) < num_wires && (dst as usize) < num_wires {
                let sc = wire_coords[src as usize];
                let dc = wire_coords[dst as usize];
                let dist = i64::from((i32::from(sc.x) - i32::from(dc.x)).unsigned_abs())
                    + i64::from((i32::from(sc.y) - i32::from(dc.y)).unsigned_abs());
                if dist > 0 {
                    let rate = i64::from(d.max.0.max(1)).saturating_mul(COST_SCALE) / dist;
                    global_min = global_min.min(rate);
                    if dist <= FABRIC_PIP_MAX_SPAN {
                        fabric_min = fabric_min.min(rate);
                    }
                }
            }
        }
        let global_h_per_tile = if global_min == i64::MAX {
            0
        } else {
            global_min
        };
        let fabric_h_per_tile = if fabric_min == i64::MAX {
            global_h_per_tile
        } else {
            fabric_min
        };

        let mut wire_downhill_offsets = Vec::with_capacity(num_wires + 1);
        let mut wire_downhill_pips = Vec::with_capacity(num_pips);
        let mut wire_downhill_edges = Vec::with_capacity(num_pips);
        wire_downhill_offsets.push(0);

        for i in 0..num_wires {
            if let Some(pips) = view.wire_downhill_pips(WireId(i as u32)) {
                for &pid in pips {
                    wire_downhill_pips.push(pid.0);
                    let idx = pid.0 as usize;
                    let (dst, dmax, flags) = if idx < num_pips {
                        (
                            pip_dst[idx],
                            pip_delay_max[idx].max(1),
                            u32::from(pip_flags[idx]),
                        )
                    } else {
                        (0, 1, 0)
                    };
                    wire_downhill_edges.push(ArchiveEdge {
                        dst,
                        pip: pid.0,
                        delay_max: dmax,
                        flags,
                    });
                }
            }
            wire_downhill_offsets.push(wire_downhill_pips.len() as u32);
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
            fabric_h_per_tile,
            global_h_per_tile,
            strings,
            bel_kind_sym,
            bel_x,
            bel_y,
            bel_z,
            bel_pin_offsets,
            bel_pin_sym,
            bel_pin_wire,
            wire_coords,
            wire_downhill_offsets,
            wire_downhill_pips,
            wire_downhill_edges,
            pip_src,
            pip_dst,
            pip_delay_min,
            pip_delay_max,
            pip_flags,
        }
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, ArchiveError> {
        rkyv::to_bytes::<RancorError>(self)
            .map(|v| v.into_vec())
            .map_err(|e| ArchiveError::Serialize(e.to_string()))
    }
}

enum ArchiveBacking {
    Mmap(Mmap),
    Owned(AlignedVec<16>),
}

impl Deref for ArchiveBacking {
    type Target = [u8];
    #[inline]
    fn deref(&self) -> &[u8] {
        match self {
            Self::Mmap(m) => m,
            Self::Owned(v) => v,
        }
    }
}

/// Zero-copy `rkyv` archive view backed by either an owned 16-byte-aligned buffer
/// or a read-only memory-mapped cache file.
///
/// Centralizes all `memmap2` and `rkyv::access_unchecked` `unsafe` operations in
/// `siloom-archive` so architecture crates stay 100% safe Rust.
pub struct MappedRkyv<A> {
    backing: ArchiveBacking,
    _marker: std::marker::PhantomData<fn() -> A>,
}

impl<A> MappedRkyv<A>
where
    A: rkyv::Portable
        + for<'a> rkyv::bytecheck::CheckBytes<rkyv::api::high::HighValidator<'a, RancorError>>,
{
    /// Validate (`bytecheck`) and wrap raw archive bytes in a 16-byte-aligned buffer.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, ArchiveError> {
        let mut bytes = AlignedVec::<16>::with_capacity(raw.len());
        bytes.extend_from_slice(raw);
        let _ = rkyv::access::<A, RancorError>(&bytes)
            .map_err(|e| ArchiveError::Validate(e.to_string()))?;
        Ok(Self {
            backing: ArchiveBacking::Owned(bytes),
            _marker: std::marker::PhantomData,
        })
    }

    /// Read, `bytecheck`-validate, and wrap an archive file in an owned 16-byte-aligned buffer.
    ///
    /// Safe for arbitrary file paths: owns a private copy of the bytes so concurrent
    /// external edits or truncations cannot violate Rust aliasing invariants.
    pub fn from_file(path: impl AsRef<std::path::Path>) -> Result<Self, ArchiveError> {
        let raw = std::fs::read(path.as_ref())
            .map_err(|e| ArchiveError::Corrupt(format!("cannot read archive: {e}")))?;
        Self::from_bytes(&raw)
    }

    /// Memory-map and `bytecheck`-validate an immutable archive file with zero copies.
    ///
    /// # Safety
    /// The backing file must not be modified or truncated by any process during
    /// construction or while the returned [`MappedRkyv`] is alive.
    pub unsafe fn from_file_mmap(path: impl AsRef<std::path::Path>) -> Result<Self, ArchiveError> {
        let file = std::fs::File::open(path.as_ref())
            .map_err(|e| ArchiveError::Corrupt(format!("cannot open archive: {e}")))?;
        // SAFETY: Caller guarantees the backing file is immutable while mapped.
        let mmap = unsafe { Mmap::map(&file) }
            .map_err(|e| ArchiveError::Corrupt(format!("cannot mmap archive: {e}")))?;
        let bytes = mmap.as_ref();
        if !(bytes.as_ptr() as usize).is_multiple_of(core::mem::align_of::<A>()) {
            return Self::from_bytes(bytes);
        }
        let _ = rkyv::access::<A, RancorError>(bytes)
            .map_err(|e| ArchiveError::Validate(e.to_string()))?;
        Ok(Self {
            backing: ArchiveBacking::Mmap(mmap),
            _marker: std::marker::PhantomData,
        })
    }

    /// Borrow the archived root struct with zero copies.
    #[inline]
    pub fn root(&self) -> &A {
        // SAFETY: `self.backing` passed full `rkyv::access` (`bytecheck`) validation
        // on construction and is never mutated.
        unsafe { rkyv::access_unchecked::<A>(&self.backing) }
    }
}

/// Validated zero-copy `rkyv` archive implementing [`DeviceView`].
pub struct LoadedArchive {
    backing: ArchiveBacking,
    meta: DeviceMeta,
    #[cfg(not(target_endian = "little"))]
    downhill_pips: Vec<PipId>,
}

impl LoadedArchive {
    /// Read and deeply validate a serialized [`ChipArchive`] from disk into an
    /// owned 16-byte-aligned buffer.
    ///
    /// Safe for arbitrary file paths: runs full `bytecheck` and domain/index
    /// validation on an owned snapshot so concurrent external file mutations
    /// cannot cause UB or out-of-bounds panics.
    pub fn from_file(path: impl AsRef<std::path::Path>) -> Result<Self, ArchiveError> {
        let raw = std::fs::read(path.as_ref())
            .map_err(|e| ArchiveError::Corrupt(format!("cannot read archive: {e}")))?;
        Self::from_bytes(&raw)
    }

    /// Load a cache file from disk, rejecting it unless it was built from the
    /// device database whose digest is `upstream_digest`.
    pub fn from_file_with_digest(
        path: impl AsRef<std::path::Path>,
        upstream_digest: u64,
    ) -> Result<Self, ArchiveError> {
        let loaded = Self::from_file(path)?;
        if loaded.upstream_digest() != upstream_digest {
            return Err(ArchiveError::Stale {
                found: loaded.upstream_digest(),
                expected: upstream_digest,
            });
        }
        Ok(loaded)
    }

    /// Serialize `view` as a cache file at `path` (written atomically) and
    /// return the loaded archive.
    pub fn write_cache(
        view: &dyn DeviceView,
        upstream_digest: u64,
        path: impl AsRef<std::path::Path>,
    ) -> Result<Self, ArchiveError> {
        let bytes = ChipArchive::from_device_view(view, upstream_digest).to_bytes()?;
        write_file_atomic(path, &bytes)?;
        Self::from_bytes(&bytes)
    }

    /// Memory-map and deeply validate an immutable [`ChipArchive`] directly from disk.
    ///
    /// # Safety
    /// The backing file must not be modified or truncated by any process during
    /// construction or while the returned [`LoadedArchive`] is alive.
    pub unsafe fn from_file_mmap(path: impl AsRef<std::path::Path>) -> Result<Self, ArchiveError> {
        let file = std::fs::File::open(path)
            .map_err(|e| ArchiveError::Corrupt(format!("cannot open archive: {e}")))?;
        // SAFETY: Caller guarantees the backing file is immutable while mapped.
        let mmap = unsafe { Mmap::map(&file) }
            .map_err(|e| ArchiveError::Corrupt(format!("cannot mmap archive: {e}")))?;
        Self::from_backing(ArchiveBacking::Mmap(mmap), true)
    }

    /// Deep-validate and load a serialized [`ChipArchive`] byte buffer.
    pub fn from_bytes(raw: &[u8]) -> Result<Self, ArchiveError> {
        let mut bytes = AlignedVec::<16>::with_capacity(raw.len());
        bytes.extend_from_slice(raw);
        Self::from_backing(ArchiveBacking::Owned(bytes), true)
    }

    fn from_backing(backing: ArchiveBacking, deep_validate: bool) -> Result<Self, ArchiveError> {
        let arch = rkyv::access::<ArchivedChipArchive, RancorError>(&backing)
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
        let num_wires = arch.wire_coords.len();
        let num_pips = arch.pip_src.len();

        // O(1) SoA length consistency checks.
        if arch.bel_x.len() != num_bels
            || arch.bel_y.len() != num_bels
            || arch.bel_z.len() != num_bels
            || arch.bel_pin_offsets.len() != num_bels + 1
            || arch.bel_pin_sym.len() != arch.bel_pin_wire.len()
        {
            return Err(ArchiveError::Corrupt("mismatched BEL SoA lengths".into()));
        }
        if arch.wire_downhill_offsets.len() != num_wires + 1
            || arch.wire_downhill_pips.len() != num_pips
            || arch.wire_downhill_edges.len() != num_pips
        {
            return Err(ArchiveError::Corrupt("mismatched wire SoA lengths".into()));
        }
        if arch.pip_dst.len() != num_pips
            || arch.pip_delay_min.len() != num_pips
            || arch.pip_delay_max.len() != num_pips
            || arch.pip_flags.len() != num_pips
        {
            return Err(ArchiveError::Corrupt("mismatched PIP SoA lengths".into()));
        }
        if u32::from(arch.bel_pin_offsets[0]) != 0
            || u32::from(arch.bel_pin_offsets[num_bels]) as usize != arch.bel_pin_sym.len()
            || u32::from(arch.wire_downhill_offsets[0]) != 0
            || u32::from(arch.wire_downhill_offsets[num_wires]) as usize != num_pips
        {
            return Err(ArchiveError::Corrupt("corrupt CSR boundary offsets".into()));
        }

        if deep_validate {
            for s in arch.bel_kind_sym.iter() {
                if (u32::from(*s) as usize) >= num_strings {
                    return Err(ArchiveError::Corrupt("BEL kind sym out of bounds".into()));
                }
            }
            let mut prev_off = 0usize;
            for o in arch.bel_pin_offsets.iter() {
                let cur = u32::from(*o) as usize;
                if cur < prev_off || cur > arch.bel_pin_sym.len() {
                    return Err(ArchiveError::Corrupt(
                        "non-monotonic or OOB BEL pin offset".into(),
                    ));
                }
                prev_off = cur;
            }
            for (&sym_le, &w_le) in arch.bel_pin_sym.iter().zip(arch.bel_pin_wire.iter()) {
                if (u32::from(sym_le) as usize) >= num_strings
                    || (u32::from(w_le) as usize) >= num_wires
                {
                    return Err(ArchiveError::Corrupt(
                        "BEL pin sym/wire out of bounds".into(),
                    ));
                }
            }
            for (&s_le, &d_le) in arch.pip_src.iter().zip(arch.pip_dst.iter()) {
                if (u32::from(s_le) as usize) >= num_wires
                    || (u32::from(d_le) as usize) >= num_wires
                {
                    return Err(ArchiveError::Corrupt(
                        "PIP src/dst wire out of bounds".into(),
                    ));
                }
            }
            let mut prev_w = 0usize;
            for o in arch.wire_downhill_offsets.iter() {
                let cur = u32::from(*o) as usize;
                if cur < prev_w || cur > num_pips {
                    return Err(ArchiveError::Corrupt(
                        "non-monotonic or OOB wire CSR offset".into(),
                    ));
                }
                prev_w = cur;
            }
            let mut seen_pip = vec![false; num_pips];
            for w_idx in 0..num_wires {
                let start = u32::from(arch.wire_downhill_offsets[w_idx]) as usize;
                let end = u32::from(arch.wire_downhill_offsets[w_idx + 1]) as usize;
                for k in start..end {
                    let pid = u32::from(arch.wire_downhill_pips[k]) as usize;
                    if pid >= num_pips {
                        return Err(ArchiveError::Corrupt(
                            "downhill PIP ID out of bounds".into(),
                        ));
                    }
                    if u32::from(arch.pip_src[pid]) as usize != w_idx {
                        return Err(ArchiveError::Corrupt(
                            "downhill CSR lists PIP under wrong source wire".into(),
                        ));
                    }
                    if seen_pip[pid] {
                        return Err(ArchiveError::Corrupt(
                            "duplicate PIP ID in downhill CSR".into(),
                        ));
                    }
                    let edge = &arch.wire_downhill_edges[k];
                    let expected_dst = u32::from(arch.pip_dst[pid]);
                    let expected_delay = i32::from(arch.pip_delay_max[pid]).max(1);
                    let expected_flags = u32::from(arch.pip_flags[pid]);
                    if u32::from(edge.pip) as usize != pid
                        || u32::from(edge.dst) != expected_dst
                        || i32::from(edge.delay_max) != expected_delay
                        || u32::from(edge.flags) != expected_flags
                    {
                        return Err(ArchiveError::Corrupt(
                            "downhill fast-router edge mismatches canonical PIP table".into(),
                        ));
                    }
                    seen_pip[pid] = true;
                }
            }
        }

        #[cfg(not(target_endian = "little"))]
        let downhill_pips: Vec<PipId> = arch
            .wire_downhill_pips
            .iter()
            .map(|&p| PipId(p.into()))
            .collect();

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
            backing,
            meta,
            #[cfg(not(target_endian = "little"))]
            downhill_pips,
        })
    }

    #[inline]
    fn root(&self) -> &ArchivedChipArchive {
        // SAFETY: `self.backing` was validated in `LoadedArchive::from_backing` and never mutated.
        unsafe { rkyv::access_unchecked::<ArchivedChipArchive>(&self.backing) }
    }

    pub fn upstream_digest(&self) -> u64 {
        self.root().upstream_digest.into()
    }
}

#[cfg(target_endian = "little")]
#[inline]
unsafe fn cast_slice<A, B>(s: &[A]) -> &[B] {
    const {
        assert!(std::mem::size_of::<A>() == std::mem::size_of::<B>());
        assert!(std::mem::align_of::<A>() >= std::mem::align_of::<B>());
    }
    // SAFETY: Caller guarantees `A` and `B` have identical byte layout on little-endian
    // targets; size and alignment compatibility are asserted at compile time above.
    unsafe { std::slice::from_raw_parts(s.as_ptr().cast::<B>(), s.len()) }
}

impl DeviceView for LoadedArchive {
    fn meta(&self) -> &DeviceMeta {
        &self.meta
    }
    fn num_bels(&self) -> usize {
        self.root().bel_kind_sym.len()
    }
    fn num_wires(&self) -> usize {
        self.root().wire_coords.len()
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
        let c = self.root().wire_coords.get(wire.0 as usize)?;
        Some(TileCoord {
            x: c.x.into(),
            y: c.y.into(),
        })
    }
    fn wire_downhill_pips(&self, wire: WireId) -> Option<&[PipId]> {
        let r = self.root();
        let idx = wire.0 as usize;
        if idx >= r.wire_coords.len() {
            return None;
        }
        let start = u32::from(r.wire_downhill_offsets[idx]) as usize;
        let end = u32::from(r.wire_downhill_offsets[idx + 1]) as usize;
        #[cfg(target_endian = "little")]
        {
            // SAFETY: On little-endian, `rkyv::rend::u32_le` and `PipId(u32)` have identical layout.
            Some(unsafe { cast_slice(&r.wire_downhill_pips.as_slice()[start..end]) })
        }
        #[cfg(not(target_endian = "little"))]
        {
            Some(&self.downhill_pips[start..end])
        }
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
    fn pip_is_clock(&self, pip: PipId) -> bool {
        self.root()
            .pip_flags
            .get(pip.0 as usize)
            .is_some_and(|&f| (u32::from(f) & FAST_EDGE_CLOCK) != 0)
    }
    #[cfg(target_endian = "little")]
    fn fast_router_graph(&self) -> Option<FastRouterGraph<'_>> {
        let r = self.root();
        // SAFETY: On little-endian, `ArchivedArchiveCoord`/`TileCoord`, `u32_le`/`u32`/`WireId`,
        // `i32_le`/`i32`, and `ArchivedArchiveEdge`/`FastEdge` have identical `#[repr(C)]` layouts.
        unsafe {
            Some(FastRouterGraph {
                width: r.width.into(),
                height: r.height.into(),
                wire_coords: cast_slice(r.wire_coords.as_slice()),
                downhill_offsets: cast_slice(r.wire_downhill_offsets.as_slice()),
                downhill_edges: cast_slice(r.wire_downhill_edges.as_slice()),
                pip_src: cast_slice(r.pip_src.as_slice()),
                pip_dst: cast_slice(r.pip_dst.as_slice()),
                pip_delay_max: cast_slice(r.pip_delay_max.as_slice()),
                fabric_h_per_tile: r.fabric_h_per_tile.into(),
                global_h_per_tile: r.global_h_per_tile.into(),
            })
        }
    }
}

/// Write `bytes` to `path` via a uniquely named temporary file in the same
/// directory and an atomic rename, so concurrent readers never observe a
/// partially written cache file.
pub fn write_file_atomic(path: impl AsRef<std::path::Path>, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write as _;
    use std::sync::atomic::{AtomicU64, Ordering};

    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let path = path.as_ref();
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| std::path::Path::new("."));
    let base_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("archive");
    let pid = std::process::id();

    let (tmp_path, mut file) = loop {
        let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = parent.join(format!(".{base_name}.tmp.{pid}.{seq}"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(f) => break (candidate, f),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    };

    let res = file
        .write_all(bytes)
        .and_then(|()| file.flush())
        .and_then(|()| {
            drop(file);
            std::fs::rename(&tmp_path, path)
        });
    if res.is_err() {
        let _ = std::fs::remove_file(&tmp_path);
    }
    res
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
        let mut db = ChipDb::mock_grid(6, 6);
        db.pips[0].is_clock = true;
        let archive = ChipArchive::from_device_view(&db, 0xdead_beef);
        let bytes = archive.to_bytes().unwrap();
        let loaded = LoadedArchive::from_bytes(&bytes).unwrap();

        assert_eq!(loaded.upstream_digest(), 0xdead_beef);
        assert_eq!(loaded.meta().part, db.meta().part);
        assert_eq!(loaded.num_bels(), db.num_bels());
        assert_eq!(loaded.num_wires(), db.num_wires());
        assert_eq!(loaded.num_pips(), db.num_pips());
        assert!(loaded.fast_router_graph().is_some());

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
            assert_eq!(loaded.pip_is_clock(p), db.pip_is_clock(p));
        }
        let fg = loaded.fast_router_graph().unwrap();
        for edge in fg.downhill_edges {
            assert_eq!(edge.is_clock(), db.pip_is_clock(edge.pip));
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
        bad_csr.pip_src[0] = (orig_src + 1) % (bad_csr.wire_coords.len() as u32);
        let bad_csr_bytes = bad_csr.to_bytes().unwrap();
        assert!(matches!(
            LoadedArchive::from_bytes(&bad_csr_bytes),
            Err(ArchiveError::Corrupt(_))
        ));

        // Corrupt fast-router edge table: OOB destination wire must be rejected on load.
        let mut bad_edge = ChipArchive::from_device_view(&db, 1);
        bad_edge.wire_downhill_edges[0].dst = u32::MAX;
        let bad_edge_bytes = bad_edge.to_bytes().unwrap();
        assert!(matches!(
            LoadedArchive::from_bytes(&bad_edge_bytes),
            Err(ArchiveError::Corrupt(_))
        ));

        // File-based safe loaders must also run full bytecheck + domain validation.
        let tmp_dir = std::env::temp_dir();
        let pid = std::process::id();
        let trunc_path = tmp_dir.join(format!("siloom_archive_trunc_{pid}.slmar"));
        let corrupt_path = tmp_dir.join(format!("siloom_archive_corrupt_{pid}.slmar"));
        std::fs::write(&trunc_path, &bytes[..bytes.len() / 2]).unwrap();
        std::fs::write(&corrupt_path, &bad_csr_bytes).unwrap();
        assert!(MappedRkyv::<ArchivedChipArchive>::from_file(&trunc_path).is_err());
        assert!(LoadedArchive::from_file(&trunc_path).is_err());
        assert!(matches!(
            LoadedArchive::from_file(&corrupt_path),
            Err(ArchiveError::Corrupt(_))
        ));
        let _ = std::fs::remove_file(&trunc_path);
        let _ = std::fs::remove_file(&corrupt_path);
    }
}
