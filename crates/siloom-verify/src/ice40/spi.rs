//! Independent decoder for uncompressed single-image iCE40 SPI streams.
//! Consume each set bit once, including global pad enables and RAM contents.
use super::{AscFile, AscTile, Ice40BitDb, TileKind};
use crate::VerifyError;
use crc::{CRC_16_IBM_3740, Crc};
use std::fmt::Write;

type Result<T> = std::result::Result<T, VerifyError>;
fn bad() -> VerifyError {
    VerifyError::Decode("invalid or unsupported iCE40 SPI stream".into())
}

struct Reader<'a>(&'a [u8]);
impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let (data, rest) = self.0.split_at_checked(n).ok_or_else(bad)?;
        self.0 = rest;
        Ok(data)
    }
    fn expect(&mut self, bytes: &[u8]) -> Result<()> {
        if self.take(bytes.len())? != bytes {
            return Err(bad());
        }
        Ok(())
    }
    fn register(&mut self, opcode: u8, value: usize) -> Result<()> {
        self.expect(&[opcode])?;
        self.expect(&u16::try_from(value).map_err(|_| bad())?.to_be_bytes())
    }
}

#[derive(Default)]
struct Bank {
    stride: usize,
    data: Vec<u8>,
}
impl Bank {
    fn extract(&mut self, x: usize, y: usize) -> Result<bool> {
        if x >= self.stride {
            return Err(bad());
        }
        let index = y * self.stride + x;
        let byte = self.data.get_mut(index / 8).ok_or_else(bad)?;
        let mask = 128 >> (index % 8);
        let set = *byte & mask != 0;
        *byte &= !mask;
        Ok(set)
    }
}

impl AscFile {
    /// Decode SPI configuration memory and validate its CRC against a real chipdb.
    pub fn from_bin(bytes: &[u8], db: &Ice40BitDb) -> Result<Self> {
        let (width, height, split) = match db.device_code.as_str() {
            "384" => (8, 10, 4),
            "1k" => (14, 18, 8),
            "8k" => (34, 34, 16),
            "5k" => (26, 32, 20),
            "lm4k" | "u4k" => (26, 22, 10),
            _ => return Err(bad()),
        };
        if (db.width, db.height) != (width, height) {
            return Err(bad());
        }
        // Derive the CRAM columns independently from the first interior row.
        let mut offsets = vec![0usize];
        let mut has_ram = false;
        for x in 0..width / 2 {
            let kind = db.tiles.get(&(x, 1)).ok_or_else(bad)?;
            has_ram |= *kind == TileKind::RamB;
            let cols = db.tile_bits.get(kind).ok_or_else(bad)?.cols;
            if !matches!(cols, 18 | 42 | 54) {
                return Err(bad());
            }
            offsets.push(offsets[x as usize] + cols);
        }
        let stride = offsets[width as usize / 2] + 2;
        let unequal = split * 2 != height - 2;
        let rows = |bank: usize| {
            usize::from(if bank & 1 == 0 {
                split
            } else {
                height - 2 - split
            })
        };
        let mut input = Reader(bytes);
        // Only accept the empty comment emitted by Siloom or a bare preamble.
        if bytes.starts_with(&[0xff, 0]) {
            input.expect(&[0xff, 0, 0, 0xff])?;
        }
        input.expect(&[0x7e, 0xaa, 0x99, 0x7e, 0x51, 0, 1, 5])?;
        let checked = input.0;
        input.register(0x92, 32)?;
        input.register(0x62, stride - 1)?;
        if !unequal {
            input.register(0x72, 16 * (rows(0) + 1))?;
        }
        input.register(0x82, 0)?;
        let mut logic: [Bank; 4] = Default::default();
        let mut ram: [Bank; 4] = Default::default();
        for (i, dst) in logic.iter_mut().enumerate() {
            let h = 16 * (rows(i) + 1);
            if unequal {
                input.register(0x72, h)?;
            }
            input.expect(&[0x11, i as u8, 1, 1])?;
            dst.stride = stride;
            dst.data = input.take(h * stride / 8)?.to_vec();
            input.expect(&[0, 0])?;
        }
        if has_ram {
            if !unequal {
                input.register(0x62, 8 * rows(0) - 1)?;
            }
            input.register(0x72, 128)?;
            for (i, dst) in ram.iter_mut().enumerate() {
                dst.stride = 8 * rows(i);
                input.expect(&[0x11, i as u8])?;
                for offset in [0, 128] {
                    input.register(0x82, offset)?;
                    if unequal {
                        input.register(0x62, dst.stride - 1)?;
                    }
                    input.expect(&[1, 3])?;
                    dst.data.extend(input.take(16 * dst.stride)?);
                    input.expect(&[0, 0])?;
                }
            }
        }
        input.expect(&[0x22])?;
        input.take(2)?;
        if Crc::<u16>::new(&CRC_16_IBM_3740).checksum(&checked[..checked.len() - input.0.len()])
            != 0
        {
            return Err(VerifyError::Decode("iCE40 SPI CRC mismatch".into()));
        }
        if input.0 != [1, 6, 0] {
            return Err(bad());
        }
        let mut asc = AscFile {
            device_code: db.device_code.clone(),
            tiles: Default::default(),
            extra_bits: Default::default(),
            ram_data: Default::default(),
        };
        for (&(x, y), &kind) in &db.tiles {
            if x >= width || y >= height {
                return Err(bad());
            }
            let right = x >= width / 2;
            let upper = y > split;
            let bank = usize::from(right) * 2 + usize::from(upper);
            let column = usize::from(x.min(width - 1 - x));
            let base = offsets[column];
            let end = offsets[column + 1];
            let row = usize::from(if upper { height - 1 - y } else { y });
            let desc = db.tile_bits.get(&kind).ok_or_else(bad)?;
            if desc.rows != 16 || desc.cols > end - base {
                return Err(bad());
            }
            let mut bits = vec![vec![false; desc.cols]; 16];
            for (j, line) in bits.iter_mut().enumerate() {
                for (i, bit) in line.iter_mut().enumerate() {
                    let (u, v) = if row == 0 {
                        let wire = *[
                            23, 25, 26, 27, 16, 17, 18, 19, 20, 14, 32, 33, 34, 35, 36, 37, 4, 5,
                        ]
                        .get(i)
                        .ok_or_else(bad)?;
                        if wire >= end - base {
                            return Err(bad());
                        }
                        (
                            if right { end - 1 - wire } else { base + wire },
                            [15, 14, 12, 13, 11, 10, 8, 9, 7, 6, 4, 5, 3, 2, 0, 1][j],
                        )
                    } else {
                        let reverse = right || kind == TileKind::Io;
                        (
                            if reverse { end - 1 - i } else { base + i },
                            row * 16 + if upper { 15 - j } else { j },
                        )
                    };
                    *bit = logic[bank].extract(u, v)?;
                }
            }
            asc.tiles.insert((x, y), AscTile { kind, x, y, bits });
            if kind == TileKind::RamB {
                let slot = usize::from(if upper { y - split } else { y })
                    .checked_sub(1)
                    .ok_or_else(bad)?
                    / 2;
                let mut init: [String; 16] = Default::default();
                for (i, line) in init.iter_mut().enumerate() {
                    for word in (16 * i..16 * (i + 1)).rev() {
                        let mut value = 0u16;
                        for b in 0..16 {
                            value =
                                (value << 1) | u16::from(ram[bank].extract(slot * 16 + b, word)?);
                        }
                        write!(line, "{value:04x}").unwrap();
                    }
                }
                asc.ram_data.insert((x, y), init);
            }
        }
        for &(bank, x, y) in db.extra_bits.keys() {
            if logic
                .get_mut(usize::from(bank))
                .ok_or_else(bad)?
                .extract(x.into(), y.into())?
            {
                asc.extra_bits.insert((bank, x, y));
            }
        }
        if logic
            .iter()
            .chain(&ram)
            .any(|bank| bank.data.iter().any(|b| *b != 0))
        {
            return Err(VerifyError::Decode(
                "unmapped SPI configuration bits".into(),
            ));
        }
        Ok(asc)
    }
}
