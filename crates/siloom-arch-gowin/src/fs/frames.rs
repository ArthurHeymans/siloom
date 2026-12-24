//! Uncompressed Gowin frames. The data checksum excludes padding and RAM,
//! while each frame CRC includes the padding and the previous trailer.
use super::{Image, Result, Value, array, err};
use crc::{CRC_16_ARC, Crc, Digest};
use std::collections::BTreeMap;
use std::fmt::Write;

fn commands(section: &Value) -> Result<Vec<Vec<u8>>> {
    array(section)?
        .iter()
        .map(|cmd| {
            cmd.as_slice()
                .map(<[u8]>::to_vec)
                .ok_or_else(|| err("invalid command"))
        })
        .collect()
}
fn line(out: &mut String, bytes: &[u8]) {
    for byte in bytes {
        write!(out, "{byte:08b}").unwrap();
    }
    out.push('\n');
}

/// Frame bytes, last bit first, with padding ones in front.
fn pack(row: &[bool]) -> Vec<u8> {
    let len = row.len().div_ceil(8);
    let mut frame = vec![0u8; len];
    if !row.len().is_multiple_of(8) {
        frame[0] = 0xff << (row.len() % 8);
    }
    for (i, _) in row.iter().enumerate().filter(|(_, set)| **set) {
        frame[len - 1 - i / 8] |= 1 << (i % 8);
    }
    frame
}

/// Optional frame reuse for callers compiling a succession of designs. Only
/// complete FS images are emitted. This does not program the device in place.
#[derive(Default)]
pub struct FrameCache {
    records: Vec<(Vec<bool>, String)>,
    reused: usize,
}
impl FrameCache {
    /// Number of non-header frames copied unchanged on the last invocation.
    pub fn reused(&self) -> usize {
        self.reused
    }
}

pub(super) fn encode(
    db: &Value,
    image: &Image,
    layout: super::Layout,
    mut cache: Option<&mut FrameCache>,
) -> Result<String> {
    let rows = if layout.is_5a() {
        let mut columns = vec![vec![false; image.rows.len()]; image.rows[0].len()];
        for (r, row) in image.rows.iter().enumerate() {
            for (c, &bit) in row.iter().enumerate() {
                columns[c][r] = bit;
            }
        }
        std::borrow::Cow::Owned(columns)
    } else {
        std::borrow::Cow::Borrowed(image.rows.as_slice())
    };
    let mut header = commands(&db["cmd_hdr"])?;
    let mut footer = commands(&db["cmd_ftr"])?;
    let count = (rows.len() + image.init.len()) as u16;
    header
        .last_mut()
        .ok_or_else(|| err("missing frame count"))?[2..]
        .copy_from_slice(&count.to_be_bytes());
    let mut checksum = 0u16;
    for (i, &set) in rows.iter().flat_map(|row| row.iter().rev()).enumerate() {
        if set {
            checksum = checksum.wrapping_add(1 << (15 - i % 16));
        }
    }
    footer[1][6..].copy_from_slice(&checksum.to_be_bytes());
    if layout.is_5a() {
        footer.insert(1, vec![0x68, 0, 0, 0, 0, 0, 0, 0]);
    }
    let mut out = format!("//CheckSum: 0x{checksum:04X}\n//UserCode: 0x{checksum:08X}\n");
    let crc = Crc::<u16>::new(&CRC_16_ARC);
    let mut digest = crc.digest();
    for (i, cmd) in header.iter().enumerate() {
        if i >= 3 && cmd[0] != 0xd2 {
            digest.update(cmd);
        }
        line(&mut out, cmd);
    }
    if let Some(state) = cache.as_deref_mut() {
        state.reused = 0;
        state
            .records
            .resize_with(usize::from(count) - 1, Default::default);
    }
    for (index, row) in rows.iter().chain(&image.init).enumerate() {
        // Frame zero covers the header (including the mutable frame count).
        // Every later frame starts with the same six trailer bytes, so equality
        // of the complete row is sufficient even across different designs.
        if index > 0
            && let Some(state) = cache.as_deref_mut()
            && state.records[index - 1].0 == *row
        {
            out.push_str(&state.records[index - 1].1);
            state.reused += 1;
            continue;
        }
        let mut frame = pack(row);
        digest.update(&frame);
        frame.extend(digest.finalize().to_le_bytes());
        frame.extend([0xff; 6]);
        let start = out.len();
        line(&mut out, &frame);
        if index > 0
            && let Some(state) = cache.as_deref_mut()
        {
            let (last, record) = &mut state.records[index - 1];
            last.clone_from(row);
            record.clear();
            record.push_str(&out[start..]);
        }
        digest = crc.digest();
        digest.update(&[0xff; 6]);
    }
    let mut footer = footer.iter();
    line(
        &mut out,
        footer.next().ok_or_else(|| err("missing footer"))?,
    );
    let mut digest = crc.digest();
    if !image.slots.is_empty() {
        slots(&mut out, &crc, &mut digest, &image.slots)?;
    }
    ram_columns(&mut out, &crc, digest, &image.ram_columns)?;
    for cmd in footer {
        line(&mut out, cmd);
    }
    Ok(out)
}

/// GW5A block settings. Each record checksum starts with the two last idle
/// bytes of the record before it.
fn slots<'c>(
    out: &mut String,
    crc: &'c Crc<u16>,
    digest: &mut Digest<'c, u16>,
    slots: &BTreeMap<u8, Vec<u8>>,
) -> Result<()> {
    let select = |index| [0x6a, 0, 0, 0, 0, 0, 0, index];
    let mut start = vec![0x6d, 0, 0, 0];
    digest.update(&select(0xff));
    digest.update(&start);
    line(out, &select(0xff));
    start.extend([0xff; 16]);
    line(out, &start);
    for (&index, bytes) in slots {
        digest.update(&select(index));
        line(out, &select(index));
        let mut record = vec![0x6b, 0x80, 0, u8::try_from(bytes.len()).map_err(err)?];
        record.extend(bytes);
        digest.update(&record);
        record.extend(
            std::mem::replace(digest, crc.digest())
                .finalize()
                .to_le_bytes(),
        );
        record.extend([0xff; 16]);
        line(out, &record);
        digest.update(&[0xff; 2]);
    }
    Ok(())
}

/// GW5A memory contents. Each run of adjacent initialized columns has its own
/// address and frame count.
fn ram_columns<'c>(
    out: &mut String,
    crc: &'c Crc<u16>,
    mut digest: Digest<'c, u16>,
    columns: &BTreeMap<usize, Vec<Vec<bool>>>,
) -> Result<()> {
    const TILES: usize = 3;
    let columns: Vec<_> = columns.iter().collect();
    for run in columns.chunk_by(|(a, _), (b, _)| **a + TILES == **b) {
        let skip = u8::try_from(run[0].0 / TILES + 1).map_err(err)?;
        let mut address = vec![0x70, 0, 0, skip];
        address.resize(address.len() + usize::from(skip), 0);
        let count = u8::try_from(run.len()).map_err(err)?;
        for command in [&[0x12, 0, 0, 0][..], &address, &[0x4e, 0x80, count, 0]] {
            digest.update(command);
            line(out, command);
        }
        for frame in run.iter().flat_map(|(_, frames)| frames.iter()) {
            let mut bytes = pack(frame);
            digest.update(&bytes);
            bytes.extend(
                std::mem::replace(&mut digest, crc.digest())
                    .finalize()
                    .to_le_bytes(),
            );
            bytes.extend([0xff; 6]);
            line(out, &bytes);
            digest.update(&[0xff; 6]);
        }
        let mut end = vec![0xff; 18];
        digest.update(&end);
        end.extend(
            std::mem::replace(&mut digest, crc.digest())
                .finalize()
                .to_le_bytes(),
        );
        line(out, &end);
    }
    Ok(())
}
