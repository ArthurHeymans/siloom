//! Zero-external-codegen pure-Rust Cap'n Proto wire-format reader (and minimal
//! writer for tests) supporting standard unpacked and packed multi-segment
//! streams, struct/list/far pointers, and fail-closed bounds checks.

use crate::gzip::{self, GzipError};
use std::cell::Cell;
use thiserror::Error;

/// Default maximum number of segments accepted in a single Cap'n Proto message.
pub const DEFAULT_MAX_SEGMENTS: usize = 4096;
/// Default maximum total words accepted per message (2 GiB of 8-byte words) so
/// real FPGA Interchange `.device` databases (hundreds of MiB–GiB) load cleanly.
pub const DEFAULT_MAX_TOTAL_WORDS: usize = 256 * 1024 * 1024;
/// Default maximum pointer indirection depth to prevent cyclic pointer bombs.
const MAX_DEPTH: usize = 64;
/// Default traversal budget in 64-bit words to bound repeated-pointer amplification.
const MAX_TRAVERSAL_WORDS: usize = 64 * 1024 * 1024;

/// Configurable resource limits for [`MessageReader`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReaderOptions {
    pub max_segments: usize,
    pub max_total_words: usize,
    pub max_depth: usize,
    pub max_traversal_words: usize,
    pub max_decompressed_bytes: usize,
}

impl Default for ReaderOptions {
    fn default() -> Self {
        Self {
            max_segments: DEFAULT_MAX_SEGMENTS,
            max_total_words: DEFAULT_MAX_TOTAL_WORDS,
            max_depth: MAX_DEPTH,
            max_traversal_words: MAX_TRAVERSAL_WORDS,
            max_decompressed_bytes: gzip::DEFAULT_MAX_DECOMPRESSED_BYTES,
        }
    }
}

impl ReaderOptions {
    /// Limits tuned for `PhysicalNetlist.capnp` (RapidWright uses nesting depth 64 * 128 = 8192
    /// because `RouteBranch` trees nest one level per routing hop).
    pub fn for_phys() -> Self {
        Self {
            max_depth: 8192,
            ..Self::default()
        }
    }

    /// Limits tuned for large `DeviceResources.capnp` files.
    pub fn for_device() -> Self {
        Self {
            max_segments: 4096,
            max_total_words: 256 * 1024 * 1024,
            max_depth: 128,
            max_traversal_words: 512 * 1024 * 1024,
            max_decompressed_bytes: 2 * 1024 * 1024 * 1024,
        }
    }
}

#[derive(Debug, Error, PartialEq, Eq)]
pub enum CapnpError {
    #[error("truncated Cap'n Proto stream: {0}")]
    Truncated(&'static str),
    #[error("invalid Cap'n Proto framing: {0}")]
    InvalidFraming(String),
    #[error("invalid Cap'n Proto pointer: {0}")]
    InvalidPointer(String),
    #[error("out-of-bounds access in segment {segment} at word {word} (len {len})")]
    OutOfBounds {
        segment: usize,
        word: usize,
        len: usize,
    },
    #[error("maximum Cap'n Proto nesting depth exceeded")]
    MaxDepthExceeded,
    #[error("Cap'n Proto traversal budget exceeded")]
    TraversalLimitExceeded,
    #[error("invalid UTF-8 in Cap'n Proto text field")]
    InvalidUtf8,
    #[error("gzip decode error: {0}")]
    Gzip(#[from] GzipError),
}

/// Unpack a Cap'n Proto packed byte stream into a standard framed (unpacked)
/// stream with the default output limit ([`DEFAULT_MAX_TOTAL_WORDS`]).
pub fn unpack_stream(packed: &[u8]) -> Result<Vec<u8>, CapnpError> {
    unpack_stream_with_limit(packed, DEFAULT_MAX_TOTAL_WORDS)
}

/// Unpack a Cap'n Proto packed byte stream with an explicit output word limit.
pub fn unpack_stream_with_limit(
    packed: &[u8],
    max_total_words: usize,
) -> Result<Vec<u8>, CapnpError> {
    let mut out = Vec::with_capacity(packed.len().saturating_mul(2).min(1 << 20));
    let mut i = 0usize;
    let max_out_bytes = max_total_words.saturating_mul(8);

    while i < packed.len() {
        let tag = packed[i];
        i += 1;

        match tag {
            0x00 => {
                // Next byte N means (N + 1) zero words (8 * (N + 1) zero bytes).
                if i >= packed.len() {
                    return Err(CapnpError::Truncated("packed zero-run count"));
                }
                let count = (packed[i] as usize) + 1;
                i += 1;
                let add = count.checked_mul(8).ok_or(CapnpError::InvalidFraming(
                    "packed zero-run overflow".into(),
                ))?;
                if out.len().saturating_add(add) > max_out_bytes {
                    return Err(CapnpError::InvalidFraming(
                        "unpacked stream exceeds maximum size".into(),
                    ));
                }
                out.resize(out.len() + add, 0);
            }
            0xFF => {
                // 8 literal bytes followed by count byte N, then N*8 literal bytes.
                if i + 8 > packed.len() {
                    return Err(CapnpError::Truncated("packed 0xFF literal word"));
                }
                if out.len().saturating_add(8) > max_out_bytes {
                    return Err(CapnpError::InvalidFraming(
                        "unpacked stream exceeds maximum size".into(),
                    ));
                }
                out.extend_from_slice(&packed[i..i + 8]);
                i += 8;
                if i >= packed.len() {
                    return Err(CapnpError::Truncated("packed 0xFF literal-run count"));
                }
                let extra_words = packed[i] as usize;
                i += 1;
                let extra_bytes = extra_words
                    .checked_mul(8)
                    .ok_or(CapnpError::InvalidFraming(
                        "packed literal-run overflow".into(),
                    ))?;
                if i + extra_bytes > packed.len() {
                    return Err(CapnpError::Truncated("packed 0xFF literal-run payload"));
                }
                if out.len().saturating_add(extra_bytes) > max_out_bytes {
                    return Err(CapnpError::InvalidFraming(
                        "unpacked stream exceeds maximum size".into(),
                    ));
                }
                out.extend_from_slice(&packed[i..i + extra_bytes]);
                i += extra_bytes;
            }
            bits => {
                if out.len().saturating_add(8) > max_out_bytes {
                    return Err(CapnpError::InvalidFraming(
                        "unpacked stream exceeds maximum size".into(),
                    ));
                }
                for bit in 0..8 {
                    if (bits & (1u8 << bit)) != 0 {
                        if i >= packed.len() {
                            return Err(CapnpError::Truncated("packed tagged byte"));
                        }
                        out.push(packed[i]);
                        i += 1;
                    } else {
                        out.push(0);
                    }
                }
            }
        }
    }

    Ok(out)
}

/// Pack a standard framed Cap'n Proto stream using the Cap'n Proto packing
/// algorithm. Input length must be a multiple of 8 bytes.
pub fn pack_stream(unpacked: &[u8]) -> Result<Vec<u8>, CapnpError> {
    if !unpacked.len().is_multiple_of(8) {
        return Err(CapnpError::InvalidFraming(
            "unpacked stream length must be a multiple of 8 bytes".into(),
        ));
    }
    let words = unpacked.len() / 8;
    let mut out = Vec::with_capacity(unpacked.len());
    let mut w = 0usize;

    while w < words {
        let slice = &unpacked[w * 8..(w + 1) * 8];
        let mut tag = 0u8;
        for (bit, &b) in slice.iter().enumerate() {
            if b != 0 {
                tag |= 1u8 << bit;
            }
        }
        out.push(tag);
        if tag == 0x00 {
            let mut zeros = 0usize;
            while w + 1 + zeros < words && zeros < 255 {
                let next = &unpacked[(w + 1 + zeros) * 8..(w + 2 + zeros) * 8];
                if next.iter().all(|&b| b == 0) {
                    zeros += 1;
                } else {
                    break;
                }
            }
            out.push(zeros as u8);
            w += 1 + zeros;
        } else if tag == 0xFF {
            out.extend_from_slice(slice);
            let mut lit = 0usize;
            while w + 1 + lit < words && lit < 255 {
                let next = &unpacked[(w + 1 + lit) * 8..(w + 2 + lit) * 8];
                let zero_count = next.iter().filter(|&&b| b == 0).count();
                if zero_count < 2 {
                    lit += 1;
                } else {
                    break;
                }
            }
            out.push(lit as u8);
            if lit > 0 {
                out.extend_from_slice(&unpacked[(w + 1) * 8..(w + 1 + lit) * 8]);
            }
            w += 1 + lit;
        } else {
            for &b in slice {
                if b != 0 {
                    out.push(b);
                }
            }
            w += 1;
        }
    }

    Ok(out)
}

/// Decoded multi-segment Cap'n Proto message.
#[derive(Debug, Clone)]
pub struct MessageReader {
    segments: Vec<Vec<u64>>,
    max_depth: usize,
    traversal_remaining: Cell<usize>,
}

impl MessageReader {
    /// Parse a standard unpacked Cap'n Proto stream using default limits.
    pub fn from_unpacked(bytes: &[u8]) -> Result<Self, CapnpError> {
        Self::from_unpacked_with_options(bytes, ReaderOptions::default())
    }

    /// Parse a standard unpacked Cap'n Proto stream with explicit [`ReaderOptions`].
    pub fn from_unpacked_with_options(
        bytes: &[u8],
        opts: ReaderOptions,
    ) -> Result<Self, CapnpError> {
        if bytes.len() < 8 {
            return Err(CapnpError::Truncated("segment table header"));
        }
        let seg_count_minus_one = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        let seg_count = (seg_count_minus_one as usize)
            .checked_add(1)
            .ok_or_else(|| CapnpError::InvalidFraming("segment count overflow".into()))?;
        if seg_count > opts.max_segments {
            return Err(CapnpError::InvalidFraming(format!(
                "segment count {seg_count} exceeds limit {}",
                opts.max_segments
            )));
        }

        // Header size in 32-bit words: 1 + seg_count, padded to 64-bit word boundary.
        let header_u32s = seg_count
            .checked_add(1)
            .ok_or_else(|| CapnpError::InvalidFraming("header word count overflow".into()))?;
        let header_words = header_u32s.div_ceil(2);
        let header_bytes = header_words
            .checked_mul(8)
            .ok_or_else(|| CapnpError::InvalidFraming("header byte length overflow".into()))?;
        if bytes.len() < header_bytes {
            return Err(CapnpError::Truncated("segment sizes table"));
        }

        let mut seg_lens = Vec::with_capacity(seg_count);
        let mut total_payload_words = 0usize;
        for s in 0..seg_count {
            let off = 4 + s * 4;
            let len_words =
                u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
                    as usize;
            total_payload_words = total_payload_words
                .checked_add(len_words)
                .ok_or_else(|| CapnpError::InvalidFraming("total segment words overflow".into()))?;
            let total_stream_words = header_words
                .checked_add(total_payload_words)
                .ok_or_else(|| CapnpError::InvalidFraming("total stream words overflow".into()))?;
            if total_stream_words > opts.max_total_words {
                return Err(CapnpError::InvalidFraming(format!(
                    "total message size {total_stream_words} words exceeds limit {}",
                    opts.max_total_words
                )));
            }
            seg_lens.push(len_words);
        }

        let payload_bytes = total_payload_words
            .checked_mul(8)
            .ok_or_else(|| CapnpError::InvalidFraming("payload byte length overflow".into()))?;
        let total_bytes = header_bytes.checked_add(payload_bytes).ok_or_else(|| {
            CapnpError::InvalidFraming("total message byte length overflow".into())
        })?;
        if bytes.len() < total_bytes {
            return Err(CapnpError::Truncated("segment payload words"));
        }
        if bytes.len() > total_bytes {
            return Err(CapnpError::InvalidFraming(format!(
                "trailing bytes after Cap'n Proto message: {} extra byte(s)",
                bytes.len() - total_bytes
            )));
        }

        let mut segments = Vec::with_capacity(seg_count);
        let mut cursor = header_bytes;
        for len_words in seg_lens {
            let mut seg = Vec::with_capacity(len_words);
            for _ in 0..len_words {
                let w = u64::from_le_bytes([
                    bytes[cursor],
                    bytes[cursor + 1],
                    bytes[cursor + 2],
                    bytes[cursor + 3],
                    bytes[cursor + 4],
                    bytes[cursor + 5],
                    bytes[cursor + 6],
                    bytes[cursor + 7],
                ]);
                seg.push(w);
                cursor += 8;
            }
            segments.push(seg);
        }

        if segments[0].is_empty() {
            return Err(CapnpError::InvalidFraming(
                "segment 0 must contain at least the root pointer word".into(),
            ));
        }

        Ok(Self {
            segments,
            max_depth: opts.max_depth,
            traversal_remaining: Cell::new(opts.max_traversal_words),
        })
    }

    /// Parse a packed Cap'n Proto stream using default limits.
    pub fn from_packed(packed: &[u8]) -> Result<Self, CapnpError> {
        Self::from_packed_with_options(packed, ReaderOptions::default())
    }

    /// Parse a packed Cap'n Proto stream with explicit [`ReaderOptions`].
    pub fn from_packed_with_options(
        packed: &[u8],
        opts: ReaderOptions,
    ) -> Result<Self, CapnpError> {
        let unpacked = unpack_stream_with_limit(packed, opts.max_total_words)?;
        Self::from_unpacked_with_options(&unpacked, opts)
    }

    /// Auto-detect gzip outer framing (`1f 8b`) and parse either a packed or unpacked
    /// Cap'n Proto stream with the given [`ReaderOptions`].
    pub fn from_bytes_auto(
        bytes: &[u8],
        packed: bool,
        opts: ReaderOptions,
    ) -> Result<Self, CapnpError> {
        if gzip::is_gzip(bytes) {
            let decompressed = gzip::decompress(bytes, opts.max_decompressed_bytes)?;
            if packed {
                Self::from_packed_with_options(&decompressed, opts)
            } else {
                Self::from_unpacked_with_options(&decompressed, opts)
            }
        } else if packed {
            Self::from_packed_with_options(bytes, opts)
        } else {
            Self::from_unpacked_with_options(bytes, opts)
        }
    }

    /// Number of segments in this message.
    pub fn segment_count(&self) -> usize {
        self.segments.len()
    }

    /// Read the root struct of the message (pointed to by word 0 of segment 0).
    pub fn root_struct(&self) -> Result<StructReader<'_>, CapnpError> {
        self.read_struct_ptr(0, 0, 0)?
            .ok_or_else(|| CapnpError::InvalidPointer("root struct pointer is null".into()))
    }

    fn word(&self, segment: usize, word: usize) -> Result<u64, CapnpError> {
        let seg = self.segments.get(segment).ok_or(CapnpError::OutOfBounds {
            segment,
            word,
            len: 0,
        })?;
        seg.get(word).copied().ok_or(CapnpError::OutOfBounds {
            segment,
            word,
            len: seg.len(),
        })
    }

    fn charge_traversal(&self, words: usize) -> Result<(), CapnpError> {
        let cost = words.max(1);
        let rem = self.traversal_remaining.get();
        if cost > rem {
            return Err(CapnpError::TraversalLimitExceeded);
        }
        self.traversal_remaining.set(rem - cost);
        Ok(())
    }

    fn check_range(&self, segment: usize, start: usize, words: usize) -> Result<(), CapnpError> {
        let seg = self.segments.get(segment).ok_or(CapnpError::OutOfBounds {
            segment,
            word: start,
            len: 0,
        })?;
        let end = start.checked_add(words).ok_or(CapnpError::OutOfBounds {
            segment,
            word: start,
            len: seg.len(),
        })?;
        if end > seg.len() {
            return Err(CapnpError::OutOfBounds {
                segment,
                word: end,
                len: seg.len(),
            });
        }
        Ok(())
    }

    /// Resolve a pointer at `(segment, ptr_word)`, following any far pointer
    /// landing pad, returning `(target_segment, base_word_for_offset, raw_ptr_word)`.
    fn resolve_far(
        &self,
        segment: usize,
        ptr_word: usize,
        depth: usize,
    ) -> Result<Option<(usize, usize, u64)>, CapnpError> {
        if depth > self.max_depth {
            return Err(CapnpError::MaxDepthExceeded);
        }
        let raw = self.word(segment, ptr_word)?;
        if raw == 0 {
            return Ok(None);
        }
        let tag = raw & 0b11;
        if tag != 2 {
            return Ok(Some((segment, ptr_word + 1, raw)));
        }

        // Far pointer:
        // bit 2: double-far flag (1 = 2-word landing pad, 0 = 1-word landing pad)
        // bits 3..32: offset in words into target segment (29-bit unsigned)
        // bits 32..64: target segment ID (32-bit unsigned)
        let double_far = ((raw >> 2) & 1) != 0;
        let pad_offset = ((raw >> 3) & 0x1fff_ffff) as usize;
        let target_seg = (raw >> 32) as usize;

        if !double_far {
            let pad_raw = self.word(target_seg, pad_offset)?;
            if (pad_raw & 0b11) == 2 {
                return Err(CapnpError::InvalidPointer(
                    "far pointer landing pad cannot itself be a far pointer".into(),
                ));
            }
            Ok(Some((target_seg, pad_offset + 1, pad_raw)))
        } else {
            // Double-far: pad[0] is another far pointer to the actual content,
            // pad[1] is the tag word (struct/list descriptor with offset 0).
            let pad0 = self.word(target_seg, pad_offset)?;
            let pad1 = self.word(target_seg, pad_offset + 1)?;
            if (pad0 & 0b11) != 2 || ((pad0 >> 2) & 1) != 0 {
                return Err(CapnpError::InvalidPointer(
                    "invalid double-far landing pad word 0".into(),
                ));
            }
            let content_offset = ((pad0 >> 3) & 0x1fff_ffff) as usize;
            let content_seg = (pad0 >> 32) as usize;
            // The tag word describes the content at `content_offset` and must
            // not carry an offset of its own.
            if (pad1 & 0xffff_fffc) != 0 {
                return Err(CapnpError::InvalidPointer(
                    "double-far landing pad tag word has a non-zero offset".into(),
                ));
            }
            Ok(Some((content_seg, content_offset, pad1)))
        }
    }

    fn read_struct_ptr(
        &self,
        segment: usize,
        ptr_word: usize,
        depth: usize,
    ) -> Result<Option<StructReader<'_>>, CapnpError> {
        let Some((seg, base, raw)) = self.resolve_far(segment, ptr_word, depth)? else {
            return Ok(None);
        };
        if (raw & 0b11) != 0 {
            return Err(CapnpError::InvalidPointer(format!(
                "expected struct pointer (tag 0), got tag {}",
                raw & 0b11
            )));
        }
        let rel_offset = ((raw as i32) >> 2) as isize;
        let data_words = ((raw >> 32) & 0xffff) as usize;
        let ptr_words = ((raw >> 48) & 0xffff) as usize;

        let target = base
            .checked_add_signed(rel_offset)
            .ok_or_else(|| CapnpError::InvalidPointer("struct pointer offset underflow".into()))?;
        let total = data_words
            .checked_add(ptr_words)
            .ok_or_else(|| CapnpError::InvalidPointer("struct size overflow".into()))?;
        self.check_range(seg, target, total)?;
        self.charge_traversal(total)?;

        Ok(Some(StructReader {
            msg: self,
            segment: seg,
            data_word: target,
            data_words,
            ptr_word: target + data_words,
            ptr_words,
            depth: depth + 1,
        }))
    }

    fn read_list_ptr(
        &self,
        segment: usize,
        ptr_word: usize,
        depth: usize,
    ) -> Result<Option<ListReader<'_>>, CapnpError> {
        let Some((seg, base, raw)) = self.resolve_far(segment, ptr_word, depth)? else {
            return Ok(None);
        };
        if (raw & 0b11) != 1 {
            return Err(CapnpError::InvalidPointer(format!(
                "expected list pointer (tag 1), got tag {}",
                raw & 0b11
            )));
        }
        let rel_offset = ((raw as i32) >> 2) as isize;
        let elem_size = ((raw >> 32) & 0b111) as u8;
        let count_or_words = ((raw >> 35) & 0x1fff_ffff) as usize;

        let target = base
            .checked_add_signed(rel_offset)
            .ok_or_else(|| CapnpError::InvalidPointer("list pointer offset underflow".into()))?;

        match elem_size {
            0 => {
                // Zero-sized elements take no space, so count each as a word
                // to bound the work a tiny message can ask for.
                self.check_range(seg, target, 0)?;
                self.charge_traversal(count_or_words.max(1))?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::Void,
                    depth: depth + 1,
                }))
            }
            1 => {
                let words = count_or_words.div_ceil(64);
                self.check_range(seg, target, words)?;
                self.charge_traversal(words)?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::Bit,
                    depth: depth + 1,
                }))
            }
            2 => {
                let words = count_or_words.div_ceil(8);
                self.check_range(seg, target, words)?;
                self.charge_traversal(words)?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::Byte,
                    depth: depth + 1,
                }))
            }
            3 => {
                let words = count_or_words.div_ceil(4);
                self.check_range(seg, target, words)?;
                self.charge_traversal(words)?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::TwoBytes,
                    depth: depth + 1,
                }))
            }
            4 => {
                let words = count_or_words.div_ceil(2);
                self.check_range(seg, target, words)?;
                self.charge_traversal(words)?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::FourBytes,
                    depth: depth + 1,
                }))
            }
            5 => {
                self.check_range(seg, target, count_or_words)?;
                self.charge_traversal(count_or_words)?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::EightBytes,
                    depth: depth + 1,
                }))
            }
            6 => {
                self.check_range(seg, target, count_or_words)?;
                self.charge_traversal(count_or_words)?;
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target,
                    len: count_or_words,
                    kind: ListKind::Pointer,
                    depth: depth + 1,
                }))
            }
            7 => {
                // Inline composite list: first word at `target` is a struct-like tag word.
                // count_or_words is total words AFTER the tag word.
                self.check_range(seg, target, 1 + count_or_words)?;
                self.charge_traversal(1 + count_or_words)?;
                let tag_word = self.word(seg, target)?;
                if (tag_word & 0b11) != 0 {
                    return Err(CapnpError::InvalidPointer(
                        "composite list tag word must have struct tag 0".into(),
                    ));
                }
                let elem_count = ((tag_word >> 2) & 0x3fff_ffff) as usize;
                let data_words = ((tag_word >> 32) & 0xffff) as usize;
                let ptr_words = ((tag_word >> 48) & 0xffff) as usize;
                let stride = data_words.checked_add(ptr_words).ok_or_else(|| {
                    CapnpError::InvalidPointer("composite stride overflow".into())
                })?;
                if stride == 0 && elem_count > 0 {
                    return Err(CapnpError::InvalidPointer(
                        "zero-stride composite list with non-zero element count".into(),
                    ));
                }
                let required = elem_count
                    .checked_mul(stride)
                    .ok_or_else(|| CapnpError::InvalidPointer("composite words overflow".into()))?;
                if required > count_or_words {
                    return Err(CapnpError::InvalidPointer(format!(
                        "composite list needs {required} words, pointer only provides {count_or_words}"
                    )));
                }
                Ok(Some(ListReader {
                    msg: self,
                    segment: seg,
                    start_word: target + 1,
                    len: elem_count,
                    kind: ListKind::Composite {
                        data_words,
                        ptr_words,
                    },
                    depth: depth + 1,
                }))
            }
            _ => unreachable!(),
        }
    }
}

/// Reader for a Cap'n Proto struct value.
#[derive(Debug, Clone, Copy)]
pub struct StructReader<'a> {
    msg: &'a MessageReader,
    segment: usize,
    data_word: usize,
    data_words: usize,
    ptr_word: usize,
    ptr_words: usize,
    depth: usize,
}

impl<'a> StructReader<'a> {
    pub fn data_words(&self) -> usize {
        self.data_words
    }

    pub fn ptr_words(&self) -> usize {
        self.ptr_words
    }

    /// Read a `bool` at bit index `bit_idx` in the data section (default `false` if past end).
    pub fn get_bool(&self, bit_idx: usize) -> bool {
        let word_idx = bit_idx / 64;
        if word_idx >= self.data_words {
            return false;
        }
        let w = self.msg.segments[self.segment][self.data_word + word_idx];
        ((w >> (bit_idx % 64)) & 1) != 0
    }

    /// Read a `u8` at byte offset `byte_idx` in the data section.
    pub fn get_u8(&self, byte_idx: usize) -> u8 {
        let word_idx = byte_idx / 8;
        if word_idx >= self.data_words {
            return 0;
        }
        let w = self.msg.segments[self.segment][self.data_word + word_idx];
        ((w >> ((byte_idx % 8) * 8)) & 0xff) as u8
    }

    /// Read a `u16` at 16-bit element index `idx` in the data section.
    pub fn get_u16(&self, idx: usize) -> u16 {
        let word_idx = idx / 4;
        if word_idx >= self.data_words {
            return 0;
        }
        let w = self.msg.segments[self.segment][self.data_word + word_idx];
        ((w >> ((idx % 4) * 16)) & 0xffff) as u16
    }

    /// Read an `i16` at 16-bit element index `idx` in the data section.
    pub fn get_i16(&self, idx: usize) -> i16 {
        self.get_u16(idx) as i16
    }

    /// Read a `u32` at 32-bit element index `idx` in the data section.
    pub fn get_u32(&self, idx: usize) -> u32 {
        let word_idx = idx / 2;
        if word_idx >= self.data_words {
            return 0;
        }
        let w = self.msg.segments[self.segment][self.data_word + word_idx];
        ((w >> ((idx % 2) * 32)) & 0xffff_ffff) as u32
    }

    /// Read an `i32` at 32-bit element index `idx` in the data section.
    pub fn get_i32(&self, idx: usize) -> i32 {
        self.get_u32(idx) as i32
    }

    /// Read an `f32` at 32-bit element index `idx` in the data section.
    pub fn get_f32(&self, idx: usize) -> f32 {
        f32::from_bits(self.get_u32(idx))
    }

    /// Read a `u64` at 64-bit word index `idx` in the data section.
    pub fn get_u64(&self, idx: usize) -> u64 {
        if idx >= self.data_words {
            return 0;
        }
        self.msg.segments[self.segment][self.data_word + idx]
    }

    /// Read a nested struct at pointer index `ptr_idx`.
    pub fn get_struct(&self, ptr_idx: usize) -> Result<Option<StructReader<'a>>, CapnpError> {
        if ptr_idx >= self.ptr_words {
            return Ok(None);
        }
        self.msg
            .read_struct_ptr(self.segment, self.ptr_word + ptr_idx, self.depth)
    }

    /// Read a list at pointer index `ptr_idx`.
    pub fn get_list(&self, ptr_idx: usize) -> Result<Option<ListReader<'a>>, CapnpError> {
        if ptr_idx >= self.ptr_words {
            return Ok(None);
        }
        self.msg
            .read_list_ptr(self.segment, self.ptr_word + ptr_idx, self.depth)
    }

    /// Read a NUL-terminated UTF-8 `Text` field at pointer index `ptr_idx`.
    pub fn get_text(&self, ptr_idx: usize) -> Result<String, CapnpError> {
        let Some(list) = self.get_list(ptr_idx)? else {
            return Ok(String::new());
        };
        list.as_text()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ListKind {
    Void,
    Bit,
    Byte,
    TwoBytes,
    FourBytes,
    EightBytes,
    Pointer,
    Composite { data_words: usize, ptr_words: usize },
}

/// Reader for a Cap'n Proto list value.
#[derive(Debug, Clone, Copy)]
pub struct ListReader<'a> {
    msg: &'a MessageReader,
    segment: usize,
    start_word: usize,
    len: usize,
    kind: ListKind,
    depth: usize,
}

impl<'a> ListReader<'a> {
    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Validate that this list is a composite `List(Struct)` before allocating.
    pub fn expect_composite(&self) -> Result<(), CapnpError> {
        if matches!(self.kind, ListKind::Composite { .. }) {
            Ok(())
        } else {
            Err(CapnpError::InvalidPointer(
                "expected composite list for List(Struct)".into(),
            ))
        }
    }

    /// Validate that this list is a pointer list (`List(Text)` / `List(List)`).
    pub fn expect_pointer_list(&self) -> Result<(), CapnpError> {
        if self.kind == ListKind::Pointer {
            Ok(())
        } else {
            Err(CapnpError::InvalidPointer(
                "expected pointer list for List(Text)".into(),
            ))
        }
    }

    /// Validate that this list is a 4-byte list (`List(UInt32)`).
    pub fn expect_u32_list(&self) -> Result<(), CapnpError> {
        if self.kind == ListKind::FourBytes {
            Ok(())
        } else {
            Err(CapnpError::InvalidPointer(
                "expected 4-byte list for List(UInt32)".into(),
            ))
        }
    }

    /// Decode a byte list as Cap'n Proto `Text` (requires and strips trailing NUL byte).
    pub fn as_text(&self) -> Result<String, CapnpError> {
        if self.kind != ListKind::Byte {
            return Err(CapnpError::InvalidPointer(
                "Text field must be a byte list".into(),
            ));
        }
        if self.len == 0 {
            return Ok(String::new());
        }
        let mut bytes = Vec::with_capacity(self.len);
        for i in 0..self.len {
            let w = self.msg.segments[self.segment][self.start_word + i / 8];
            bytes.push(((w >> ((i % 8) * 8)) & 0xff) as u8);
        }
        if bytes.pop() != Some(0) {
            return Err(CapnpError::InvalidPointer(
                "Cap'n Proto Text field missing required NUL terminator".into(),
            ));
        }
        String::from_utf8(bytes).map_err(|_| CapnpError::InvalidUtf8)
    }

    /// Decode a byte list (`List(UInt8)` / `Data`) as raw bytes.
    pub fn as_bytes(&self) -> Result<Vec<u8>, CapnpError> {
        if self.kind != ListKind::Byte {
            return Err(CapnpError::InvalidPointer(
                "Data/byte list must have 1-byte elements".into(),
            ));
        }
        let mut bytes = Vec::with_capacity(self.len);
        for i in 0..self.len {
            let w = self.msg.segments[self.segment][self.start_word + i / 8];
            bytes.push(((w >> ((i % 8) * 8)) & 0xff) as u8);
        }
        Ok(bytes)
    }

    /// Read a `u8` element from a 1-byte list.
    pub fn get_u8(&self, idx: usize) -> Result<u8, CapnpError> {
        if self.kind != ListKind::Byte {
            return Err(CapnpError::InvalidPointer(
                "expected 1-byte list for u8 element".into(),
            ));
        }
        if idx >= self.len {
            return Err(CapnpError::OutOfBounds {
                segment: self.segment,
                word: idx,
                len: self.len,
            });
        }
        let w = self.msg.segments[self.segment][self.start_word + idx / 8];
        Ok(((w >> ((idx % 8) * 8)) & 0xff) as u8)
    }

    /// Read a `u16` element from a 2-byte list.
    pub fn get_u16(&self, idx: usize) -> Result<u16, CapnpError> {
        if self.kind != ListKind::TwoBytes {
            return Err(CapnpError::InvalidPointer(
                "expected 2-byte list for u16 element".into(),
            ));
        }
        if idx >= self.len {
            return Err(CapnpError::OutOfBounds {
                segment: self.segment,
                word: idx,
                len: self.len,
            });
        }
        let w = self.msg.segments[self.segment][self.start_word + idx / 4];
        Ok(((w >> ((idx % 4) * 16)) & 0xffff) as u16)
    }

    /// Read a `u32` element from a 4-byte list.
    pub fn get_u32(&self, idx: usize) -> Result<u32, CapnpError> {
        if self.kind != ListKind::FourBytes {
            return Err(CapnpError::InvalidPointer(
                "expected 4-byte list for u32 element".into(),
            ));
        }
        if idx >= self.len {
            return Err(CapnpError::OutOfBounds {
                segment: self.segment,
                word: idx,
                len: self.len,
            });
        }
        let w = self.msg.segments[self.segment][self.start_word + idx / 2];
        Ok(((w >> ((idx % 2) * 32)) & 0xffff_ffff) as u32)
    }

    /// Read a `Text` element from a pointer list (`List(Text)`).
    pub fn get_text(&self, idx: usize) -> Result<String, CapnpError> {
        if self.kind != ListKind::Pointer {
            return Err(CapnpError::InvalidPointer(
                "expected pointer list for List(Text)".into(),
            ));
        }
        if idx >= self.len {
            return Err(CapnpError::OutOfBounds {
                segment: self.segment,
                word: idx,
                len: self.len,
            });
        }
        let Some(sub) = self
            .msg
            .read_list_ptr(self.segment, self.start_word + idx, self.depth)?
        else {
            return Ok(String::new());
        };
        sub.as_text()
    }

    /// Read a struct element from an inline composite list (`List(Struct)`).
    pub fn get_struct(&self, idx: usize) -> Result<StructReader<'a>, CapnpError> {
        let ListKind::Composite {
            data_words,
            ptr_words,
        } = self.kind
        else {
            return Err(CapnpError::InvalidPointer(
                "expected composite list for List(Struct)".into(),
            ));
        };
        if idx >= self.len {
            return Err(CapnpError::OutOfBounds {
                segment: self.segment,
                word: idx,
                len: self.len,
            });
        }
        let stride = data_words + ptr_words;
        let base = self.start_word + idx * stride;
        Ok(StructReader {
            msg: self.msg,
            segment: self.segment,
            data_word: base,
            data_words,
            ptr_word: base + data_words,
            ptr_words,
            depth: self.depth + 1,
        })
    }
}

/// Minimal pure-Rust Cap'n Proto message builder (supports single and
/// multi-segment encoding) used for constructing test fixtures and Interchange
/// archives without `capnpc`.
#[derive(Debug, Default)]
pub struct MessageBuilder {
    segments: Vec<Vec<u64>>,
}

impl MessageBuilder {
    pub fn new() -> Self {
        Self {
            segments: vec![vec![0u64]], // word 0 reserved for root struct pointer
        }
    }

    /// Add a new empty segment and return its segment index.
    pub fn add_segment(&mut self) -> usize {
        let id = self.segments.len();
        self.segments.push(Vec::new());
        id
    }

    /// Allocate `words` zeroed 64-bit words in `segment`, returning the starting word index.
    pub fn alloc_words(&mut self, segment: usize, words: usize) -> usize {
        let seg = &mut self.segments[segment];
        let start = seg.len();
        seg.resize(start + words, 0);
        start
    }

    /// Allocate the root struct in segment 0 and write word 0's struct pointer.
    pub fn init_root(&mut self, data_words: u16, ptr_words: u16) -> StructSlot {
        let total = data_words as usize + ptr_words as usize;
        let start = self.alloc_words(0, total);
        self.write_struct_ptr(0, 0, start, data_words, ptr_words);
        StructSlot {
            segment: 0,
            data_word: start,
            data_words: data_words as usize,
            ptr_word: start + data_words as usize,
        }
    }

    /// Allocate a local child struct in `seg` and write a struct pointer at `(seg, ptr_word)`.
    pub fn init_struct(
        &mut self,
        seg: usize,
        ptr_word: usize,
        data_words: u16,
        ptr_words: u16,
    ) -> StructSlot {
        let total = data_words as usize + ptr_words as usize;
        let start = self.alloc_words(seg, total);
        self.write_struct_ptr(seg, ptr_word, start, data_words, ptr_words);
        StructSlot {
            segment: seg,
            data_word: start,
            data_words: data_words as usize,
            ptr_word: start + data_words as usize,
        }
    }

    /// Write a local struct pointer at `(seg, ptr_word)` pointing to `target_word` in `seg`.
    pub fn write_struct_ptr(
        &mut self,
        seg: usize,
        ptr_word: usize,
        target_word: usize,
        data_words: u16,
        ptr_words: u16,
    ) {
        let rel = (target_word as isize - (ptr_word as isize + 1)) as i32;
        let lo = (((rel as u32) << 2) & 0xffff_fffc) as u64;
        let hi = (data_words as u64) | ((ptr_words as u64) << 16);
        self.segments[seg][ptr_word] = lo | (hi << 32);
    }

    /// Write a single-hop far pointer at `(src_seg, src_ptr_word)` pointing to a
    /// 1-word landing pad in `dst_seg`, which holds a local struct pointer to the
    /// allocated struct in `dst_seg`.
    pub fn alloc_far_struct(
        &mut self,
        src_seg: usize,
        src_ptr_word: usize,
        dst_seg: usize,
        data_words: u16,
        ptr_words: u16,
    ) -> StructSlot {
        let pad_word = self.alloc_words(dst_seg, 1);
        let target_word = self.alloc_words(dst_seg, data_words as usize + ptr_words as usize);
        self.write_struct_ptr(dst_seg, pad_word, target_word, data_words, ptr_words);
        // Far pointer: tag=2, double_far=0, offset=pad_word (bits 3..32), seg=dst_seg (bits 32..64).
        let raw = 2u64 | ((pad_word as u64) << 3) | ((dst_seg as u64) << 32);
        self.segments[src_seg][src_ptr_word] = raw;
        StructSlot {
            segment: dst_seg,
            data_word: target_word,
            data_words: data_words as usize,
            ptr_word: target_word + data_words as usize,
        }
    }

    /// Write a NUL-terminated UTF-8 `Text` into `seg` and store its list pointer at `(seg, ptr_word)`.
    pub fn set_text(&mut self, seg: usize, ptr_word: usize, text: &str) {
        let bytes = text.as_bytes();
        let len_with_nul = bytes.len() + 1;
        let words = len_with_nul.div_ceil(8);
        let start = self.alloc_words(seg, words);
        for (i, &b) in bytes.iter().enumerate() {
            self.segments[seg][start + i / 8] |= (b as u64) << ((i % 8) * 8);
        }
        // Trailing NUL is already 0.
        self.write_list_ptr(seg, ptr_word, start, 2, len_with_nul as u32);
    }

    /// Write a `List(Text)` into `seg` and store its pointer at `(seg, ptr_word)`.
    pub fn set_text_list(&mut self, seg: usize, ptr_word: usize, items: &[&str]) {
        let start = self.alloc_words(seg, items.len());
        self.write_list_ptr(seg, ptr_word, start, 6, items.len() as u32);
        for (i, s) in items.iter().enumerate() {
            self.set_text(seg, start + i, s);
        }
    }

    /// Write a `List(UInt8)` / `Data` into `seg` and store its pointer at `(seg, ptr_word)`.
    pub fn set_u8_list(&mut self, seg: usize, ptr_word: usize, items: &[u8]) {
        let words = items.len().div_ceil(8);
        let start = self.alloc_words(seg, words);
        for (i, &v) in items.iter().enumerate() {
            self.segments[seg][start + i / 8] |= (v as u64) << ((i % 8) * 8);
        }
        self.write_list_ptr(seg, ptr_word, start, 2, items.len() as u32);
    }

    /// Write a `List(UInt16)` into `seg` and store its pointer at `(seg, ptr_word)`.
    pub fn set_u16_list(&mut self, seg: usize, ptr_word: usize, items: &[u16]) {
        let words = items.len().div_ceil(4);
        let start = self.alloc_words(seg, words);
        for (i, &v) in items.iter().enumerate() {
            self.segments[seg][start + i / 4] |= (v as u64) << ((i % 4) * 16);
        }
        self.write_list_ptr(seg, ptr_word, start, 3, items.len() as u32);
    }

    /// Write a `List(UInt32)` into `seg` and store its pointer at `(seg, ptr_word)`.
    pub fn set_u32_list(&mut self, seg: usize, ptr_word: usize, items: &[u32]) {
        let words = items.len().div_ceil(2);
        let start = self.alloc_words(seg, words);
        for (i, &v) in items.iter().enumerate() {
            self.segments[seg][start + i / 2] |= (v as u64) << ((i % 2) * 32);
        }
        self.write_list_ptr(seg, ptr_word, start, 4, items.len() as u32);
    }

    /// Allocate an inline composite `List(Struct)` in `seg`, returning slots for each element.
    pub fn init_struct_list(
        &mut self,
        seg: usize,
        ptr_word: usize,
        count: usize,
        data_words: u16,
        ptr_words: u16,
    ) -> Vec<StructSlot> {
        let stride = data_words as usize + ptr_words as usize;
        let total_elem_words = count * stride;
        let tag_pos = self.alloc_words(seg, 1 + total_elem_words);
        // Tag word: tag=0, elem_count in bits 2..32, data_words in 32..48, ptr_words in 48..64.
        let tag_word =
            ((count as u64) << 2) | ((data_words as u64) << 32) | ((ptr_words as u64) << 48);
        self.segments[seg][tag_pos] = tag_word;
        self.write_list_ptr(seg, ptr_word, tag_pos, 7, total_elem_words as u32);

        (0..count)
            .map(|i| {
                let base = tag_pos + 1 + i * stride;
                StructSlot {
                    segment: seg,
                    data_word: base,
                    data_words: data_words as usize,
                    ptr_word: base + data_words as usize,
                }
            })
            .collect()
    }

    fn write_list_ptr(
        &mut self,
        seg: usize,
        ptr_word: usize,
        target_word: usize,
        elem_size: u8,
        count_or_words: u32,
    ) {
        let rel = (target_word as isize - (ptr_word as isize + 1)) as i32;
        let lo = 1u64 | ((((rel as u32) << 2) & 0xffff_fffc) as u64);
        let hi = (elem_size as u64) | ((count_or_words as u64) << 3);
        self.segments[seg][ptr_word] = lo | (hi << 32);
    }

    pub fn set_bool(&mut self, slot: StructSlot, bit_idx: usize, val: bool) {
        let w = &mut self.segments[slot.segment][slot.data_word + bit_idx / 64];
        let mask = 1u64 << (bit_idx % 64);
        if val {
            *w |= mask;
        } else {
            *w &= !mask;
        }
    }

    pub fn set_u8(&mut self, slot: StructSlot, byte_idx: usize, val: u8) {
        let shift = (byte_idx % 8) * 8;
        let w = &mut self.segments[slot.segment][slot.data_word + byte_idx / 8];
        *w = (*w & !(0xff_u64 << shift)) | ((val as u64) << shift);
    }

    pub fn set_u16(&mut self, slot: StructSlot, idx: usize, val: u16) {
        let shift = (idx % 4) * 16;
        let w = &mut self.segments[slot.segment][slot.data_word + idx / 4];
        *w = (*w & !(0xffff_u64 << shift)) | ((val as u64) << shift);
    }

    pub fn set_u32(&mut self, slot: StructSlot, idx: usize, val: u32) {
        let shift = (idx % 2) * 32;
        let w = &mut self.segments[slot.segment][slot.data_word + idx / 2];
        *w = (*w & !(0xffff_ffff_u64 << shift)) | ((val as u64) << shift);
    }

    pub fn set_i32(&mut self, slot: StructSlot, idx: usize, val: i32) {
        self.set_u32(slot, idx, val as u32);
    }

    pub fn set_f32(&mut self, slot: StructSlot, idx: usize, val: f32) {
        self.set_u32(slot, idx, val.to_bits());
    }

    /// Serialize into a deterministic gzipped unpacked Cap'n Proto stream
    /// (the default RapidWright FPGA Interchange format: `IS_GZIPPED=true, IS_PACKED=false`).
    pub fn to_gzipped_unpacked_bytes(&self) -> Vec<u8> {
        gzip::compress(&self.to_unpacked_bytes())
    }

    /// Serialize into a standard unpacked Cap'n Proto framed byte stream.
    pub fn to_unpacked_bytes(&self) -> Vec<u8> {
        let seg_count = self.segments.len();
        let header_u32s = 1 + seg_count;
        let padded_u32s = if header_u32s.is_multiple_of(2) {
            header_u32s
        } else {
            header_u32s + 1
        };
        let total_words: usize = self.segments.iter().map(Vec::len).sum();
        let mut out = Vec::with_capacity(padded_u32s * 4 + total_words * 8);
        out.extend_from_slice(&((seg_count - 1) as u32).to_le_bytes());
        for seg in &self.segments {
            out.extend_from_slice(&(seg.len() as u32).to_le_bytes());
        }
        if !header_u32s.is_multiple_of(2) {
            out.extend_from_slice(&0u32.to_le_bytes());
        }
        for seg in &self.segments {
            for &w in seg {
                out.extend_from_slice(&w.to_le_bytes());
            }
        }
        out
    }

    /// Serialize into a Cap'n Proto packed byte stream.
    pub fn to_packed_bytes(&self) -> Result<Vec<u8>, CapnpError> {
        pack_stream(&self.to_unpacked_bytes())
    }
}

/// Handle to an allocated struct inside [`MessageBuilder`].
#[derive(Debug, Clone, Copy)]
pub struct StructSlot {
    pub segment: usize,
    pub data_word: usize,
    pub data_words: usize,
    pub ptr_word: usize,
}
