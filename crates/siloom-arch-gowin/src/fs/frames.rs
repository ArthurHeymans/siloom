//! Uncompressed Gowin frames. The data checksum excludes padding and RAM,
//! while each frame CRC includes the padding and the previous trailer.
use super::{Image, Result, Value, array, err};
use crc::{CRC_16_ARC, Crc};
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
        let len = row.len().div_ceil(8);
        let mut frame = vec![0u8; len];
        if !row.len().is_multiple_of(8) {
            frame[0] = 0xff << (row.len() % 8);
        }
        for (i, &set) in row.iter().enumerate() {
            if set {
                frame[len - 1 - i / 8] |= 1 << (i % 8);
            }
        }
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
    for cmd in footer {
        line(&mut out, &cmd);
    }
    Ok(out)
}
