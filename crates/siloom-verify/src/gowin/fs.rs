//! Independent decoder for uncompressed single-image Gowin FS files. This
//! checks the transport and exact fuse map, not the silicon meaning of a fuse.
use crate::VerifyError;
use crc::{CRC_16_ARC, Crc};
use std::collections::BTreeMap;

type Result<T> = std::result::Result<T, VerifyError>;
fn bad(msg: &str) -> VerifyError {
    VerifyError::Decode(format!("Gowin FS: {msg}"))
}

struct Lines<'a>(std::str::Lines<'a>);
impl Lines<'_> {
    fn bytes(&mut self, len: usize) -> Result<Vec<u8>> {
        let line = self.0.next().ok_or_else(|| bad("unexpected end of file"))?;
        if line.len() != len * 8 {
            return Err(bad("unexpected record length"));
        }
        line.as_bytes()
            .as_chunks::<8>()
            .0
            .iter()
            .map(|bits| {
                bits.iter().try_fold(0u8, |byte, b| match b {
                    b'0' => Ok(byte << 1),
                    b'1' => Ok(byte << 1 | 1),
                    _ => Err(bad("invalid binary digit")),
                })
            })
            .collect()
    }
    fn expect(&mut self, expected: &[u8]) -> Result<()> {
        if self.bytes(expected.len())? != expected {
            return Err(bad("unexpected command"));
        }
        Ok(())
    }
}

/// Bytes covered by a CRC, taken from consecutive records.
struct Covered<'c> {
    crc: &'c Crc<u16>,
    bytes: Vec<u8>,
}
impl Covered<'_> {
    fn command(&mut self, lines: &mut Lines, expected: &[u8]) -> Result<()> {
        lines.expect(expected)?;
        self.bytes.extend(expected);
        Ok(())
    }
    /// Read `len` bytes, a CRC and `idle` ones. The next CRC starts with the
    /// first `carry` idle bytes.
    fn record(
        &mut self,
        lines: &mut Lines,
        len: usize,
        idle: usize,
        carry: usize,
    ) -> Result<Vec<u8>> {
        let mut record = lines.bytes(len + 2 + idle)?;
        let trailer = record.split_off(len);
        self.bytes.extend(&record);
        if trailer[..2] != self.crc.checksum(&self.bytes).to_le_bytes()
            || trailer[2..].iter().any(|&b| b != 0xff)
        {
            return Err(bad("CRC or trailer mismatch after the logic frames"));
        }
        self.bytes = vec![0xff; carry];
        Ok(record)
    }
}

/// Returns the bytes that count towards the next CRC.
fn check_slots(
    lines: &mut Lines,
    crc: &Crc<u16>,
    slots: &BTreeMap<u8, Vec<u8>>,
) -> Result<Vec<u8>> {
    let mut covered = Covered { crc, bytes: vec![] };
    if slots.is_empty() {
        return Ok(vec![]);
    }
    covered.command(lines, &[0x6a, 0, 0, 0, 0, 0, 0, 0xff])?;
    let mut start = vec![0x6d, 0, 0, 0];
    covered.bytes.extend(&start);
    start.extend([0xff; 16]);
    lines.expect(&start)?;
    for (&slot, contents) in slots {
        covered.command(lines, &[0x6a, 0, 0, 0, 0, 0, 0, slot])?;
        let record = covered.record(lines, 4 + contents.len(), 16, 2)?;
        if record[..3] != [0x6b, 0x80, 0]
            || usize::from(record[3]) != contents.len()
            || record[4..] != contents[..]
        {
            return Err(bad(&format!("slot {slot} mismatch")));
        }
    }
    Ok(covered.bytes)
}

fn check_ram_columns(
    lines: &mut Lines,
    crc: &Crc<u16>,
    idle: Vec<u8>,
    columns: &BTreeMap<usize, Vec<Vec<bool>>>,
) -> Result<()> {
    // Three tiles for each block, two rows of blocks, 72 bits for each.
    const FRAMES: usize = 256;
    const WIDTH: usize = 144;
    let mut covered = Covered { crc, bytes: idle };
    let mut rest = columns.iter().peekable();
    while let Some((&first, frames)) = rest.next() {
        let mut run = vec![frames];
        while let Some((_, frames)) = rest.next_if(|(x, _)| **x == first + 3 * run.len()) {
            run.push(frames);
        }
        covered.command(lines, &[0x12, 0, 0, 0])?;
        let skip = first / 3 + 1;
        let mut address = vec![0x70, 0, 0, skip as u8];
        address.resize(4 + skip, 0);
        covered.command(lines, &address)?;
        covered.command(lines, &[0x4e, 0x80, run.len() as u8, 0])?;
        for frames in run {
            if frames.len() != FRAMES || frames.iter().any(|f| f.len() != WIDTH) {
                return Err(bad("wrong memory dimensions"));
            }
            for frame in frames {
                let record = covered.record(lines, WIDTH / 8, 6, 6)?;
                let set = |i: usize| record[i / 8] & (128 >> (i % 8)) != 0;
                if (0..WIDTH).any(|i| set(i) != frame[WIDTH - 1 - i]) {
                    return Err(bad(&format!("memory mismatch in column {first}")));
                }
            }
        }
        let end = covered.record(lines, 18, 0, 0)?;
        if end != [0xff; 18] {
            return Err(bad("bad end of memory contents"));
        }
    }
    Ok(())
}

/// The configuration that an FS file must carry.
#[derive(Clone, Copy)]
pub struct FsContents<'a> {
    /// Logic fuses by device row.
    pub logic: &'a [Vec<bool>],
    /// Memory frames that follow the logic frames.
    pub ram: &'a [Vec<bool>],
    /// GW5A memory frames of each block column, by its tile column.
    pub ram_columns: &'a BTreeMap<usize, Vec<Vec<bool>>>,
    /// GW5A PLL and ADC settings by slot number.
    pub slots: &'a BTreeMap<u8, Vec<u8>>,
}

/// Check the device ID, boot commands, every logic, memory and slot bit, all
/// CRCs and both copies of the checksum against the pre-serialization grid.
pub fn check_fs(family: &str, fs: &str, contents: FsContents) -> Result<()> {
    let FsContents {
        logic,
        ram,
        ram_columns,
        slots,
    } = contents;
    let (id, cols, rows, ram_rows) = match family {
        "GW1N-9C" => (0x1100481bu32, 2836, 712, 512),
        "GW2A-18C" => (0x0000081b, 3376, 1342, 768),
        "GW5A-25A" => (0x0001281b, 11072, 469, 0),
        _ => return Err(bad("unsupported device")),
    };
    if logic.len() != rows
        || (!ram.is_empty() && ram.len() != ram_rows)
        || logic.iter().chain(ram).any(|row| row.len() != cols)
    {
        return Err(bad("wrong bitmap dimensions"));
    }
    let transposed = family == "GW5A-25A";
    if !transposed && !(ram_columns.is_empty() && slots.is_empty()) {
        return Err(bad("this device has no slots or memory columns"));
    }
    let (frames, width) = if transposed {
        (cols, rows)
    } else {
        (rows + ram.len(), cols)
    };
    let mut lines = Lines(fs.lines());
    let meta = lines.0.next();
    let user = lines.0.next();
    lines.expect(&[255; 20])?;
    lines.expect(&[255; 2])?;
    lines.expect(&[0xa5, 0xc3])?;
    let crc = Crc::<u16>::new(&CRC_16_ARC);
    let mut digest = crc.digest();
    let mut command = |data: &[u8]| -> Result<()> {
        lines.expect(data)?;
        if data[0] != 0xd2 {
            digest.update(data);
        }
        Ok(())
    };
    let mut device = [6, 0, 0, 0, 0, 0, 0, 0];
    device[4..].copy_from_slice(&id.to_be_bytes());
    command(&device)?;
    command(&[0x10, 0, 0, 0, 0, 0xae, 0, 0])?;
    if transposed {
        command(&[0x62, 0, 0, 0, 0, 0, 0, 0x40])?;
    }
    command(&[0x51, 0, 255, 255, 255, 255, 255, 255])?;
    command(&[0x0b, 0, 0, 0])?;
    command(&[0xd2, 0, 255, 255, 0, 0, 0, 0])?;
    command(&[0x12, 0, 0, 0])?;
    let [hi, lo] = (frames as u16).to_be_bytes();
    command(&[0x3b, 0x80, hi, lo])?;
    let bytes = width.div_ceil(8);
    let pad = bytes * 8 - width;
    let mut sum = 0u16;
    let mut word = 0u16;
    for i in 0..frames {
        let record = lines.bytes(bytes + 8)?;
        let (payload, trailer) = record.split_at(bytes);
        digest.update(payload);
        if trailer[..2] != digest.finalize().to_le_bytes() || trailer[2..] != [255; 6] {
            return Err(bad(&format!("frame {i} CRC or trailer mismatch")));
        }
        digest = crc.digest();
        digest.update(&trailer[2..]);
        for bit in 0..bytes * 8 {
            let set = payload[bit / 8] & (128 >> (bit % 8)) != 0;
            if bit < pad {
                if !set {
                    return Err(bad("bad frame padding"));
                }
                continue;
            }
            let j = bytes * 8 - 1 - bit;
            let expected = if transposed {
                logic[j][i]
            } else if i < rows {
                logic[i][j]
            } else {
                ram[i - rows][j]
            };
            if set != expected {
                return Err(bad(&format!("fuse mismatch in frame {i}, bit {j}")));
            }
            if transposed || i < rows {
                word = (word << 1) | u16::from(set);
                if (i * width + bit - pad + 1).is_multiple_of(16) {
                    sum = sum.wrapping_add(word);
                }
            }
        }
    }
    if meta != Some(format!("//CheckSum: 0x{sum:04X}").as_str())
        || user != Some(format!("//UserCode: 0x{sum:08X}").as_str())
    {
        return Err(bad("checksum metadata mismatch"));
    }
    let mut marker = [255; 20];
    marker[18..].copy_from_slice(&[0x34, 0x73]);
    lines.expect(&marker)?;
    if transposed {
        let idle = check_slots(&mut lines, &crc, slots)?;
        check_ram_columns(&mut lines, &crc, idle, ram_columns)?;
        lines.expect(&[0x68, 0, 0, 0, 0, 0, 0, 0])?;
    }
    let [hi, lo] = sum.to_be_bytes();
    lines.expect(&[10, 0, 0, 0, 0, 0, hi, lo])?;
    lines.expect(&[255; 8])?;
    lines.expect(&[8, 0, 0, 0])?;
    lines.expect(&[255; 8])?;
    lines.expect(&[255; 2])?;
    if lines.0.next().is_some() {
        return Err(bad("trailing records"));
    }
    Ok(())
}
