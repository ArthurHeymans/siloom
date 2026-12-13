//! Independent decoder for uncompressed single-image Gowin FS files. This
//! checks the transport and exact fuse map, not the silicon meaning of a fuse.
use crate::VerifyError;
use crc::{CRC_16_ARC, Crc};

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

/// Check the device ID, boot commands, every logic/RAM bit, all frame CRCs
/// and both copies of the checksum against the pre-serialization grid.
pub fn check_fs(family: &str, fs: &str, logic: &[Vec<bool>], ram: &[Vec<bool>]) -> Result<()> {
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
