//! Selective zero-DOM-overhead MessagePack reader for Apycula `.msgpack` payloads.
//!
//! Apycula device databases embed large per-tile fuse-bit tables (`flags`, `modes`,
//! PIP fuse coordinates, `albs`, `shortval`, `longval`) that place-and-route never
//! inspects. Skipping those subtrees directly on the byte stream avoids millions of
//! transient `rmpv::Value` allocations and dramatically reduces device load time
//! and peak RAM.

use crate::GowinError;
use crate::apycula::ParsedTile;
use rmpv::Value;
use rustc_hash::FxHashMap;
use std::collections::BTreeMap;
use std::io::Cursor;

fn mp_err(msg: impl Into<String>) -> GowinError {
    GowinError::DbParse {
        line: 0,
        msg: msg.into(),
    }
}

type ParsedBels = (
    BTreeMap<String, BTreeMap<String, String>>,
    BTreeMap<String, bool>,
);

pub(crate) struct MpReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> MpReader<'a> {
    pub(crate) fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn remaining(&self) -> usize {
        self.buf.len().saturating_sub(self.pos)
    }

    #[inline]
    fn read_u8(&mut self) -> Result<u8, GowinError> {
        let &b = self
            .buf
            .get(self.pos)
            .ok_or_else(|| mp_err("unexpected EOF in msgpack stream"))?;
        self.pos += 1;
        Ok(b)
    }

    #[inline]
    fn read_bytes(&mut self, n: usize) -> Result<&'a [u8], GowinError> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| mp_err("msgpack slice overflow"))?;
        let slice = self
            .buf
            .get(self.pos..end)
            .ok_or_else(|| mp_err("unexpected EOF in msgpack slice"))?;
        self.pos = end;
        Ok(slice)
    }

    #[inline]
    fn read_u16(&mut self) -> Result<u16, GowinError> {
        let b = self.read_bytes(2)?;
        Ok(u16::from_be_bytes([b[0], b[1]]))
    }

    #[inline]
    fn read_u32(&mut self) -> Result<u32, GowinError> {
        let b = self.read_bytes(4)?;
        Ok(u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
    }

    pub(crate) fn read_map_len(&mut self) -> Result<usize, GowinError> {
        let tag = self.read_u8()?;
        match tag {
            0x80..=0x8f => Ok(usize::from(tag & 0x0f)),
            0xde => Ok(usize::from(self.read_u16()?)),
            0xdf => Ok(self.read_u32()? as usize),
            _ => Err(mp_err(format!("expected msgpack map, got tag 0x{tag:02x}"))),
        }
    }

    pub(crate) fn read_str(&mut self) -> Result<&'a str, GowinError> {
        let tag = self.read_u8()?;
        let len = match tag {
            0xa0..=0xbf => usize::from(tag & 0x1f),
            0xd9 => usize::from(self.read_u8()?),
            0xda => usize::from(self.read_u16()?),
            0xdb => self.read_u32()? as usize,
            _ => {
                return Err(mp_err(format!(
                    "expected msgpack string, got tag 0x{tag:02x}"
                )));
            }
        };
        let bytes = self.read_bytes(len)?;
        std::str::from_utf8(bytes).map_err(|e| mp_err(format!("invalid UTF-8 in msgpack: {e}")))
    }

    pub(crate) fn read_i64(&mut self) -> Result<i64, GowinError> {
        let tag = self.read_u8()?;
        match tag {
            0x00..=0x7f => Ok(i64::from(tag)),
            0xe0..=0xff => Ok(i64::from(tag as i8)),
            0xcc => Ok(i64::from(self.read_u8()?)),
            0xcd => Ok(i64::from(self.read_u16()?)),
            0xce => Ok(i64::from(self.read_u32()?)),
            0xcf => {
                let b = self.read_bytes(8)?;
                i64::try_from(u64::from_be_bytes(b.try_into().unwrap()))
                    .map_err(|_| mp_err("msgpack u64 overflows i64"))
            }
            0xd0 => Ok(i64::from(self.read_u8()? as i8)),
            0xd1 => {
                let b = self.read_bytes(2)?;
                Ok(i64::from(i16::from_be_bytes([b[0], b[1]])))
            }
            0xd2 => {
                let b = self.read_bytes(4)?;
                Ok(i64::from(i32::from_be_bytes([b[0], b[1], b[2], b[3]])))
            }
            0xd3 => {
                let b = self.read_bytes(8)?;
                Ok(i64::from_be_bytes(b.try_into().unwrap()))
            }
            _ => Err(mp_err(format!("expected msgpack int, got tag 0x{tag:02x}"))),
        }
    }

    pub(crate) fn read_value(&mut self) -> Result<Value, GowinError> {
        let mut cursor = Cursor::new(&self.buf[self.pos..]);
        let val = rmpv::decode::read_value(&mut cursor)
            .map_err(|e| mp_err(format!("msgpack decode failed: {e}")))?;
        self.pos += cursor.position() as usize;
        Ok(val)
    }

    /// Skip one complete MessagePack value iteratively without allocating a DOM.
    pub(crate) fn skip_value(&mut self) -> Result<(), GowinError> {
        let mut remaining: usize = 1;
        while remaining > 0 {
            remaining -= 1;
            let tag = self.read_u8()?;
            match tag {
                0x00..=0x7f | 0xe0..=0xff | 0xc0 | 0xc2 | 0xc3 => {}
                0x80..=0x8f => {
                    let pairs = usize::from(tag & 0x0f);
                    remaining = remaining
                        .checked_add(pairs * 2)
                        .ok_or_else(|| mp_err("msgpack skip overflow"))?;
                }
                0x90..=0x9f => {
                    let elems = usize::from(tag & 0x0f);
                    remaining = remaining
                        .checked_add(elems)
                        .ok_or_else(|| mp_err("msgpack skip overflow"))?;
                }
                0xa0..=0xbf => {
                    let n = usize::from(tag & 0x1f);
                    self.read_bytes(n)?;
                }
                0xc4 | 0xd9 => {
                    let n = usize::from(self.read_u8()?);
                    self.read_bytes(n)?;
                }
                0xc5 | 0xda => {
                    let n = usize::from(self.read_u16()?);
                    self.read_bytes(n)?;
                }
                0xc6 | 0xdb => {
                    let n = self.read_u32()? as usize;
                    self.read_bytes(n)?;
                }
                0xc7 => {
                    let n = usize::from(self.read_u8()?);
                    let total = n.checked_add(1).ok_or_else(|| mp_err("ext8 overflow"))?;
                    self.read_bytes(total)?;
                }
                0xc8 => {
                    let n = usize::from(self.read_u16()?);
                    let total = n.checked_add(1).ok_or_else(|| mp_err("ext16 overflow"))?;
                    self.read_bytes(total)?;
                }
                0xc9 => {
                    let n = self.read_u32()? as usize;
                    let total = n.checked_add(1).ok_or_else(|| mp_err("ext32 overflow"))?;
                    self.read_bytes(total)?;
                }
                0xca | 0xce | 0xd2 => {
                    self.read_bytes(4)?;
                }
                0xcb | 0xcf | 0xd3 => {
                    self.read_bytes(8)?;
                }
                0xcc | 0xd0 => {
                    self.read_bytes(1)?;
                }
                0xcd | 0xd1 | 0xd4 => {
                    self.read_bytes(2)?;
                }
                0xd5 => {
                    self.read_bytes(3)?;
                }
                0xd6 => {
                    self.read_bytes(5)?;
                }
                0xd7 => {
                    self.read_bytes(9)?;
                }
                0xd8 => {
                    self.read_bytes(17)?;
                }
                0xdc => {
                    let elems = usize::from(self.read_u16()?);
                    remaining = remaining
                        .checked_add(elems)
                        .ok_or_else(|| mp_err("msgpack skip overflow"))?;
                }
                0xdd => {
                    let elems = self.read_u32()? as usize;
                    remaining = remaining
                        .checked_add(elems)
                        .ok_or_else(|| mp_err("msgpack skip overflow"))?;
                }
                0xde => {
                    let pairs = usize::from(self.read_u16()?);
                    remaining = remaining
                        .checked_add(pairs * 2)
                        .ok_or_else(|| mp_err("msgpack skip overflow"))?;
                }
                0xdf => {
                    let pairs = self.read_u32()? as usize;
                    remaining = remaining
                        .checked_add(pairs.checked_mul(2).ok_or_else(|| mp_err("overflow"))?)
                        .ok_or_else(|| mp_err("msgpack skip overflow"))?;
                }
                0xc1 => return Err(mp_err("invalid msgpack tag 0xc1")),
            }
        }
        Ok(())
    }

    fn parse_pip_map(&mut self) -> Result<BTreeMap<String, Vec<String>>, GowinError> {
        let mut out = BTreeMap::new();
        let n_dsts = self.read_map_len()?;
        for _ in 0..n_dsts {
            let dst = self.read_str()?.to_owned();
            let n_srcs = self.read_map_len()?;
            // Bound preallocation by remaining bytes (each entry needs at least 2 bytes).
            let mut srcs = Vec::with_capacity(n_srcs.min(self.remaining() / 2));
            for _ in 0..n_srcs {
                srcs.push(self.read_str()?.to_owned());
                // Skip fuse-bit coordinate list without allocating.
                self.skip_value()?;
            }
            srcs.sort();
            out.insert(dst, srcs);
        }
        Ok(out)
    }

    fn parse_bels_map(&mut self) -> Result<ParsedBels, GowinError> {
        let mut bels_map: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
        let mut iob_diff_true_lvds: BTreeMap<String, bool> = BTreeMap::new();
        let n_bels = self.read_map_len()?;
        for _ in 0..n_bels {
            let bname = self.read_str()?.to_owned();
            let n_fields = self.read_map_len()?;
            let mut is_diff = false;
            let mut simplified_iob = false;
            let mut is_true_lvds = false;
            let mut portmap = BTreeMap::new();

            for _ in 0..n_fields {
                let fk = self.read_str()?;
                match fk {
                    "is_diff" => {
                        is_diff = self.read_value()?.as_bool().unwrap_or(false);
                    }
                    "simplified_iob" => {
                        simplified_iob = self.read_value()?.as_bool().unwrap_or(false);
                    }
                    "is_true_lvds" => {
                        is_true_lvds = self.read_value()?.as_bool().unwrap_or(false);
                    }
                    "portmap" => {
                        let pm_val = self.read_value()?;
                        if let Some(pm) = pm_val.as_map() {
                            for (pk, pv) in pm {
                                let Some(pn) = pk.as_str() else {
                                    continue;
                                };
                                if let Some(wn) = pv.as_str() {
                                    portmap.insert(pn.to_owned(), wn.to_owned());
                                } else if let Some(arr) = pv.as_array() {
                                    for (i, elem) in arr.iter().enumerate() {
                                        if let Some(wn) = elem.as_str() {
                                            portmap.insert(format!("{pn}{i}"), wn.to_owned());
                                        } else if let Some(inner) = elem.as_array() {
                                            for (j, sub) in inner.iter().enumerate() {
                                                if let Some(wn) = sub.as_str() {
                                                    portmap.insert(
                                                        format!("{pn}{i}_{j}"),
                                                        wn.to_owned(),
                                                    );
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    _ => self.skip_value()?,
                }
            }

            if is_diff && !simplified_iob {
                iob_diff_true_lvds.insert(bname.clone(), is_true_lvds);
            }
            bels_map.insert(bname, portmap);
        }
        Ok((bels_map, iob_diff_true_lvds))
    }

    fn parse_tiles(&mut self) -> Result<FxHashMap<i64, ParsedTile>, GowinError> {
        let n_tiles = self.read_map_len()?;
        // Bound preallocation by remaining bytes (each tile entry needs at least 2 bytes).
        let mut tiles: FxHashMap<i64, ParsedTile> = FxHashMap::with_capacity_and_hasher(
            n_tiles.min(self.remaining() / 2),
            Default::default(),
        );
        for _ in 0..n_tiles {
            let ttyp = self.read_i64()?;
            let n_fields = self.read_map_len()?;
            let mut bels = BTreeMap::new();
            let mut iob_diff_true_lvds = BTreeMap::new();
            let mut pips = BTreeMap::new();
            let mut clock_pips = BTreeMap::new();

            for _ in 0..n_fields {
                let fk = self.read_str()?;
                match fk {
                    "bels" => {
                        let (b, d) = self.parse_bels_map()?;
                        bels = b;
                        iob_diff_true_lvds = d;
                    }
                    "pips" => {
                        pips = self.parse_pip_map()?;
                    }
                    "clock_pips" => {
                        clock_pips = self.parse_pip_map()?;
                    }
                    _ => self.skip_value()?,
                }
            }
            tiles.insert(
                ttyp,
                ParsedTile {
                    bels,
                    iob_diff_true_lvds,
                    pips,
                    clock_pips,
                },
            );
        }
        Ok(tiles)
    }
}

/// Top-level sections extracted from an Apycula `.msgpack` payload, with large
/// `tiles` fuse tables streamed/skipped and unused top-level sections skipped.
pub(crate) struct ApyculaPayload {
    pub(crate) sections: FxHashMap<String, Value>,
    pub(crate) tiles: FxHashMap<i64, ParsedTile>,
}

pub(crate) fn decode_apycula_payload(bytes: &[u8]) -> Result<ApyculaPayload, GowinError> {
    let mut r = MpReader::new(bytes);
    let n_keys = r.read_map_len()?;
    let mut sections: FxHashMap<String, Value> = FxHashMap::default();
    let mut tiles: Option<FxHashMap<i64, ParsedTile>> = None;

    for _ in 0..n_keys {
        let key = r.read_str()?;
        match key {
            "tiles" => {
                tiles = Some(r.parse_tiles()?);
            }
            "grid" | "tile_types" | "packages" | "pinout" | "corner_tiles_io" | "extra_func"
            | "wire_delay" | "timing" | "nodes" | "dqs_groups" | "dqs_pads" | "bottom_io" => {
                let val = r.read_value()?;
                sections.insert(key.to_owned(), val);
            }
            _ => r.skip_value()?,
        }
    }

    if r.remaining() != 0 {
        return Err(mp_err(format!(
            "trailing {} bytes after msgpack payload",
            r.remaining()
        )));
    }
    let tiles = tiles.ok_or_else(|| mp_err("missing `tiles`"))?;
    Ok(ApyculaPayload { sections, tiles })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corrupt_huge_map_len_and_ext32_fail_closed_without_oom() {
        // Root map(1) -> "tiles": map32(u32::MAX) truncated immediately.
        let mut bytes = vec![0x81, 0xa5];
        bytes.extend_from_slice(b"tiles");
        bytes.push(0xdf);
        bytes.extend_from_slice(&u32::MAX.to_be_bytes());
        assert!(decode_apycula_payload(&bytes).is_err());

        // Root map(1) -> "unused": ext32(u32::MAX) truncated immediately.
        let mut ext_bytes = vec![0x81, 0xa6];
        ext_bytes.extend_from_slice(b"unused");
        ext_bytes.push(0xc9);
        ext_bytes.extend_from_slice(&u32::MAX.to_be_bytes());
        assert!(decode_apycula_payload(&ext_bytes).is_err());
    }
}
