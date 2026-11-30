//! Pure-Rust RFC 1952 (gzip) + RFC 1951 (DEFLATE) codec with zero `unsafe`.
//!
//! - Decoder supports standard gzip headers (`FEXTRA`, `FNAME`, `FCOMMENT`, `FHCRC`),
//!   concatenated gzip members, all three DEFLATE block types (stored, fixed Huffman,
//!   dynamic Huffman), strict output-size limits, and CRC-32 / ISIZE trailer verification.
//! - Encoder produces deterministic RFC 1952 gzip streams (`FLG=0`, `MTIME=0`, `XFL=0`,
//!   `OS=255`) using RFC 1951 stored DEFLATE blocks (up to 65535 bytes per block).

use thiserror::Error;

/// Standard gzip magic bytes (`1f 8b`).
pub const GZIP_MAGIC: [u8; 2] = [0x1f, 0x8b];

/// Default maximum decompressed payload size (512 MiB).
pub const DEFAULT_MAX_DECOMPRESSED_BYTES: usize = 512 * 1024 * 1024;

#[derive(Debug, Error, PartialEq, Eq)]
pub enum GzipError {
    #[error("truncated gzip/deflate stream: {0}")]
    Truncated(&'static str),
    #[error("invalid gzip header: {0}")]
    InvalidHeader(&'static str),
    #[error("invalid deflate stream: {0}")]
    InvalidDeflate(&'static str),
    #[error("gzip CRC-32 mismatch (expected {expected:#010x}, actual {actual:#010x})")]
    CrcMismatch { expected: u32, actual: u32 },
    #[error("gzip ISIZE mismatch (expected {expected}, actual {actual})")]
    SizeMismatch { expected: u32, actual: u32 },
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
    let mut crc = 0xffff_ffff_u32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320 & mask);
        }
    }
    !crc
}

/// Wrap `payload` in a deterministic RFC 1952 gzip stream using stored DEFLATE blocks.
pub fn compress_stored(payload: &[u8]) -> Vec<u8> {
    let num_blocks = if payload.is_empty() {
        1
    } else {
        payload.len().div_ceil(65_535)
    };
    let mut out = Vec::with_capacity(10 + payload.len() + num_blocks * 5 + 8);

    // Deterministic RFC 1952 header: ID1=1f, ID2=8b, CM=8 (deflate), FLG=0, MTIME=0, XFL=0, OS=255.
    out.extend_from_slice(&[0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff]);

    if payload.is_empty() {
        // Single final empty stored block.
        out.push(0x01); // BFINAL=1, BTYPE=00
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0xffffu16.to_le_bytes());
    } else {
        let mut offset = 0usize;
        while offset < payload.len() {
            let chunk_len = (payload.len() - offset).min(65_535);
            let is_final = offset + chunk_len == payload.len();
            out.push(u8::from(is_final)); // BTYPE=00
            let len16 = chunk_len as u16;
            out.extend_from_slice(&len16.to_le_bytes());
            out.extend_from_slice(&(!len16).to_le_bytes());
            out.extend_from_slice(&payload[offset..offset + chunk_len]);
            offset += chunk_len;
        }
    }

    let checksum = crc32(payload);
    let isize_mod = (payload.len() as u64 & 0xffff_ffff) as u32;
    out.extend_from_slice(&checksum.to_le_bytes());
    out.extend_from_slice(&isize_mod.to_le_bytes());
    out
}

/// Decompress an RFC 1952 gzip stream (supporting concatenated members) with an output byte cap.
pub fn decompress(input: &[u8], max_output_bytes: usize) -> Result<Vec<u8>, GzipError> {
    if input.len() < 18 {
        return Err(GzipError::Truncated("gzip stream shorter than 18 bytes"));
    }

    let mut out = Vec::new();
    let mut pos = 0usize;

    while pos < input.len() {
        let member_start = pos;
        if pos + 10 > input.len() {
            return Err(GzipError::Truncated("gzip member header"));
        }
        if input[pos] != 0x1f || input[pos + 1] != 0x8b {
            return Err(GzipError::InvalidHeader("bad gzip magic"));
        }
        if input[pos + 2] != 8 {
            return Err(GzipError::InvalidHeader(
                "unsupported compression method (expected deflate=8)",
            ));
        }
        let flg = input[pos + 3];
        if (flg & 0xe0) != 0 {
            return Err(GzipError::InvalidHeader("reserved gzip flag bits set"));
        }
        pos += 10;

        // FEXTRA
        if (flg & 0x04) != 0 {
            if pos + 2 > input.len() {
                return Err(GzipError::Truncated("gzip FEXTRA length"));
            }
            let xlen = u16::from_le_bytes([input[pos], input[pos + 1]]) as usize;
            pos += 2;
            if pos + xlen > input.len() {
                return Err(GzipError::Truncated("gzip FEXTRA payload"));
            }
            pos += xlen;
        }
        // FNAME (NUL-terminated)
        if (flg & 0x08) != 0 {
            let nul = input[pos..]
                .iter()
                .position(|&b| b == 0)
                .ok_or(GzipError::Truncated("unterminated gzip FNAME"))?;
            pos += nul + 1;
        }
        // FCOMMENT (NUL-terminated)
        if (flg & 0x10) != 0 {
            let nul = input[pos..]
                .iter()
                .position(|&b| b == 0)
                .ok_or(GzipError::Truncated("unterminated gzip FCOMMENT"))?;
            pos += nul + 1;
        }
        // FHCRC (2-byte CRC16 of header)
        if (flg & 0x02) != 0 {
            if pos + 2 > input.len() {
                return Err(GzipError::Truncated("gzip FHCRC"));
            }
            let expected_hcrc = u16::from_le_bytes([input[pos], input[pos + 1]]);
            let actual_hcrc = (crc32(&input[member_start..pos]) & 0xffff) as u16;
            if expected_hcrc != actual_hcrc {
                return Err(GzipError::InvalidHeader("gzip FHCRC mismatch"));
            }
            pos += 2;
        }

        let member_out_start = out.len();
        let consumed =
            inflate_deflate(&input[pos..], &mut out, member_out_start, max_output_bytes)?;
        pos += consumed;

        if pos + 8 > input.len() {
            return Err(GzipError::Truncated("gzip trailer"));
        }
        let expected_crc =
            u32::from_le_bytes([input[pos], input[pos + 1], input[pos + 2], input[pos + 3]]);
        let expected_isize = u32::from_le_bytes([
            input[pos + 4],
            input[pos + 5],
            input[pos + 6],
            input[pos + 7],
        ]);
        pos += 8;

        let member_bytes = &out[member_out_start..];
        let actual_crc = crc32(member_bytes);
        if actual_crc != expected_crc {
            return Err(GzipError::CrcMismatch {
                expected: expected_crc,
                actual: actual_crc,
            });
        }
        let actual_isize = (member_bytes.len() as u64 & 0xffff_ffff) as u32;
        if actual_isize != expected_isize {
            return Err(GzipError::SizeMismatch {
                expected: expected_isize,
                actual: actual_isize,
            });
        }
    }

    Ok(out)
}

/// LSB-first bit reader for RFC 1951 DEFLATE streams.
struct BitReader<'a> {
    data: &'a [u8],
    byte_pos: usize,
    bit_buf: u64,
    bit_count: u32,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            byte_pos: 0,
            bit_buf: 0,
            bit_count: 0,
        }
    }

    fn ensure_bits(&mut self, n: u32) -> Result<(), GzipError> {
        while self.bit_count < n {
            if self.byte_pos >= self.data.len() {
                return Err(GzipError::Truncated("deflate bitstream"));
            }
            self.bit_buf |= (self.data[self.byte_pos] as u64) << self.bit_count;
            self.byte_pos += 1;
            self.bit_count += 8;
        }
        Ok(())
    }

    fn read_bits(&mut self, n: u32) -> Result<u32, GzipError> {
        if n == 0 {
            return Ok(0);
        }
        self.ensure_bits(n)?;
        let val = (self.bit_buf & ((1u64 << n) - 1)) as u32;
        self.bit_buf >>= n;
        self.bit_count -= n;
        Ok(val)
    }

    fn align_to_byte(&mut self) {
        let discard = self.bit_count % 8;
        self.bit_buf >>= discard;
        self.bit_count -= discard;
    }

    fn read_aligned_bytes(&mut self, n: usize) -> Result<&'a [u8], GzipError> {
        self.align_to_byte();
        // Rewind any whole buffered bytes back into byte_pos.
        let buffered_bytes = (self.bit_count / 8) as usize;
        self.byte_pos -= buffered_bytes;
        self.bit_buf = 0;
        self.bit_count = 0;

        if self.byte_pos + n > self.data.len() {
            return Err(GzipError::Truncated("deflate stored block"));
        }
        let slice = &self.data[self.byte_pos..self.byte_pos + n];
        self.byte_pos += n;
        Ok(slice)
    }

    fn bytes_consumed(&self) -> usize {
        self.byte_pos - (self.bit_count / 8) as usize
    }
}

/// Canonical Huffman decoder for DEFLATE (max 15-bit code length).
struct HuffmanTable {
    counts: [u16; 16],
    symbols: Vec<u16>,
}

impl HuffmanTable {
    fn from_lengths(lengths: &[u8]) -> Result<Self, GzipError> {
        let mut counts = [0u16; 16];
        for &len in lengths {
            if len > 15 {
                return Err(GzipError::InvalidDeflate("Huffman code length > 15"));
            }
            if len > 0 {
                counts[len as usize] += 1;
            }
        }

        // Validate code space is not over-subscribed.
        let mut left = 1i32;
        for &c in &counts[1..] {
            left <<= 1;
            left -= c as i32;
            if left < 0 {
                return Err(GzipError::InvalidDeflate("over-subscribed Huffman tree"));
            }
        }

        let mut offsets = [0usize; 16];
        let mut total = 0usize;
        for bits in 1..16 {
            offsets[bits] = total;
            total += counts[bits] as usize;
        }

        let mut symbols = vec![0u16; total];
        for (sym, &len) in lengths.iter().enumerate() {
            if len > 0 {
                let idx = offsets[len as usize];
                symbols[idx] = sym as u16;
                offsets[len as usize] += 1;
            }
        }

        Ok(Self { counts, symbols })
    }

    fn decode(&self, br: &mut BitReader<'_>) -> Result<u16, GzipError> {
        let mut code = 0i32;
        let mut first = 0i32;
        let mut index = 0usize;

        for bits in 1..16 {
            code |= br.read_bits(1)? as i32;
            let count = self.counts[bits] as i32;
            if code - count < first {
                return Ok(self.symbols[index + (code - first) as usize]);
            }
            index += count as usize;
            first = (first + count) << 1;
            code <<= 1;
        }

        Err(GzipError::InvalidDeflate("invalid Huffman code"))
    }
}

fn fixed_tables() -> Result<(HuffmanTable, HuffmanTable), GzipError> {
    let mut lit_lens = [0u8; 288];
    for l in &mut lit_lens[0..144] {
        *l = 8;
    }
    for l in &mut lit_lens[144..256] {
        *l = 9;
    }
    for l in &mut lit_lens[256..280] {
        *l = 7;
    }
    for l in &mut lit_lens[280..288] {
        *l = 8;
    }
    let dist_lens = [5u8; 32];
    Ok((
        HuffmanTable::from_lengths(&lit_lens)?,
        HuffmanTable::from_lengths(&dist_lens)?,
    ))
}

fn decode_dynamic_tables(
    br: &mut BitReader<'_>,
) -> Result<(HuffmanTable, HuffmanTable), GzipError> {
    const CL_ORDER: [usize; 19] = [
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
    ];

    let hlit = br.read_bits(5)? as usize + 257;
    let hdist = br.read_bits(5)? as usize + 1;
    let hclen = br.read_bits(4)? as usize + 4;

    if hlit > 286 || hdist > 30 {
        return Err(GzipError::InvalidDeflate(
            "dynamic Huffman HLIT/HDIST out of range",
        ));
    }

    let mut cl_lens = [0u8; 19];
    for &idx in CL_ORDER.iter().take(hclen) {
        cl_lens[idx] = br.read_bits(3)? as u8;
    }
    let cl_table = HuffmanTable::from_lengths(&cl_lens)?;

    let total = hlit + hdist;
    let mut lens = Vec::with_capacity(total);
    while lens.len() < total {
        let sym = cl_table.decode(br)?;
        match sym {
            0..=15 => lens.push(sym as u8),
            16 => {
                let Some(&prev) = lens.last() else {
                    return Err(GzipError::InvalidDeflate(
                        "repeat code 16 with no previous length",
                    ));
                };
                let repeat = br.read_bits(2)? as usize + 3;
                if lens.len() + repeat > total {
                    return Err(GzipError::InvalidDeflate("repeat code overflows lengths"));
                }
                lens.resize(lens.len() + repeat, prev);
            }
            17 => {
                let repeat = br.read_bits(3)? as usize + 3;
                if lens.len() + repeat > total {
                    return Err(GzipError::InvalidDeflate("zero-repeat overflows lengths"));
                }
                lens.resize(lens.len() + repeat, 0);
            }
            18 => {
                let repeat = br.read_bits(7)? as usize + 11;
                if lens.len() + repeat > total {
                    return Err(GzipError::InvalidDeflate("zero-repeat overflows lengths"));
                }
                lens.resize(lens.len() + repeat, 0);
            }
            _ => return Err(GzipError::InvalidDeflate("invalid code-length symbol")),
        }
    }

    if lens[256] == 0 {
        return Err(GzipError::InvalidDeflate(
            "dynamic Huffman missing end-of-block symbol 256",
        ));
    }

    Ok((
        HuffmanTable::from_lengths(&lens[..hlit])?,
        HuffmanTable::from_lengths(&lens[hlit..])?,
    ))
}

fn inflate_deflate(
    input: &[u8],
    out: &mut Vec<u8>,
    member_out_start: usize,
    max_output_bytes: usize,
) -> Result<usize, GzipError> {
    const LEN_BASE: [u16; 29] = [
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
        131, 163, 195, 227, 258,
    ];
    const LEN_EXTRA: [u32; 29] = [
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
    ];
    const DIST_BASE: [u16; 30] = [
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
        2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
    ];
    const DIST_EXTRA: [u32; 30] = [
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12,
        13, 13,
    ];

    let mut br = BitReader::new(input);

    loop {
        let bfinal = br.read_bits(1)?;
        let btype = br.read_bits(2)?;

        match btype {
            0 => {
                let hdr = br.read_aligned_bytes(4)?;
                let len = u16::from_le_bytes([hdr[0], hdr[1]]);
                let nlen = u16::from_le_bytes([hdr[2], hdr[3]]);
                if len != !nlen {
                    return Err(GzipError::InvalidDeflate("stored block LEN/NLEN mismatch"));
                }
                let len = len as usize;
                if out.len().saturating_add(len) > max_output_bytes {
                    return Err(GzipError::OutputLimitExceeded {
                        limit: max_output_bytes,
                    });
                }
                let block = br.read_aligned_bytes(len)?;
                out.extend_from_slice(block);
            }
            1 | 2 => {
                let (lit_table, dist_table) = if btype == 1 {
                    fixed_tables()?
                } else {
                    decode_dynamic_tables(&mut br)?
                };

                loop {
                    let sym = lit_table.decode(&mut br)?;
                    match sym {
                        0..=255 => {
                            if out.len() >= max_output_bytes {
                                return Err(GzipError::OutputLimitExceeded {
                                    limit: max_output_bytes,
                                });
                            }
                            out.push(sym as u8);
                        }
                        256 => break,
                        257..=285 => {
                            let idx = (sym - 257) as usize;
                            let length =
                                LEN_BASE[idx] as usize + br.read_bits(LEN_EXTRA[idx])? as usize;
                            let dsym = dist_table.decode(&mut br)? as usize;
                            if dsym >= 30 {
                                return Err(GzipError::InvalidDeflate("invalid distance symbol"));
                            }
                            let dist =
                                DIST_BASE[dsym] as usize + br.read_bits(DIST_EXTRA[dsym])? as usize;
                            let member_written = out.len() - member_out_start;
                            if dist == 0 || dist > member_written {
                                return Err(GzipError::InvalidDeflate(
                                    "LZ77 back-reference exceeds member-local output history",
                                ));
                            }
                            if out.len().saturating_add(length) > max_output_bytes {
                                return Err(GzipError::OutputLimitExceeded {
                                    limit: max_output_bytes,
                                });
                            }
                            for _ in 0..length {
                                let b = out[out.len() - dist];
                                out.push(b);
                            }
                        }
                        _ => {
                            return Err(GzipError::InvalidDeflate("invalid literal/length symbol"));
                        }
                    }
                }
            }
            _ => return Err(GzipError::InvalidDeflate("reserved DEFLATE block type 3")),
        }

        if bfinal != 0 {
            break;
        }
    }

    Ok(br.bytes_consumed())
}
