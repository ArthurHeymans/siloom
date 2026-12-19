//! iCE40 single-image SPI stream. The four banks start at the outer corners.
use super::{EmitError, Ice40Config, TileKind};
use crc::{CRC_16_IBM_3740, Crc};

struct Bank {
    width: usize,
    height: usize,
    bytes: Vec<u8>,
}

/// Byte offset of a 16-bit BRAM `INIT` word within its bank buffer.
/// INIT rows are MSW first; the bank stores the least significant word first.
#[inline]
fn bram_word_pos(width: usize, split: usize, y: usize, row: usize, word: usize) -> usize {
    let offset = 16 * ((if y > split { y - split } else { y - 1 }) / 2);
    (row * 16 + 15 - word) * width / 8 + offset / 8
}

#[inline]
fn bank_bit_pos(width: usize, x: usize, y: usize) -> (usize, u8) {
    let bit = y * width + x;
    (bit / 8, 0x80 >> (bit % 8))
}

impl Bank {
    fn new(width: usize, height: usize) -> Self {
        debug_assert!((width * height).is_multiple_of(8));
        Self {
            width,
            height,
            bytes: vec![0; width * height / 8],
        }
    }

    fn set(&mut self, x: usize, y: usize) -> Result<(), EmitError> {
        if x >= self.width || y >= self.height {
            return Err(EmitError::Failed(format!(
                "bit {x},{y} outside {}x{} bank",
                self.width, self.height
            )));
        }
        let (byte, mask) = bank_bit_pos(self.width, x, y);
        self.bytes[byte] |= mask;
        Ok(())
    }
}

// Top and bottom I/O tiles fit into selected columns of the logic/RAM row.
const IO_COL: [usize; 18] = [
    23, 25, 26, 27, 16, 17, 18, 19, 20, 14, 32, 33, 34, 35, 36, 37, 4, 5,
];

/// End I/O tiles swap the last two rows of every group of four.
#[inline]
fn end_io_row(j: usize) -> usize {
    15 - (j ^ ((j >> 1) & 1))
}

#[derive(Clone, Copy)]
struct DeviceLayout {
    code: &'static str,
    nx: usize,
    ny: usize,
    edge: usize,
    ram: Option<usize>,
    width: usize,
    split: usize,
}

// Interior tiles, side-column width, RAM-column index, CRAM bank width
// (includes two extra columns for global pad connections), and bank split row.
// UP5K reserves part of the upper banks (y > split) for SPRAM.
const LAYOUTS: [DeviceLayout; 6] = [
    DeviceLayout {
        code: "384",
        nx: 6,
        ny: 8,
        edge: 18,
        ram: None,
        width: 182,
        split: 4,
    },
    DeviceLayout {
        code: "1k",
        nx: 12,
        ny: 16,
        edge: 18,
        ram: Some(3),
        width: 332,
        split: 8,
    },
    DeviceLayout {
        code: "8k",
        nx: 32,
        ny: 32,
        edge: 18,
        ram: Some(8),
        width: 872,
        split: 16,
    },
    DeviceLayout {
        code: "5k",
        nx: 24,
        ny: 30,
        edge: 54,
        ram: Some(6),
        width: 692,
        split: 20,
    },
    DeviceLayout {
        code: "u4k",
        nx: 24,
        ny: 20,
        edge: 54,
        ram: Some(6),
        width: 692,
        split: 10,
    },
    DeviceLayout {
        code: "lm4k",
        nx: 24,
        ny: 20,
        edge: 18,
        ram: Some(6),
        width: 656,
        split: 10,
    },
];

impl Ice40Config<'_> {
    /// Encode a warmboot-enabled image at the default low SPI clock rate.
    pub fn bin(&self) -> Result<Vec<u8>, EmitError> {
        let st = &self.0;
        let d = st.grid.device;
        let layout = LAYOUTS
            .iter()
            .copied()
            .find(|l| l.code == d.device_code.as_str())
            .ok_or_else(|| EmitError::Failed(format!("no binary layout for {}", d.device_code)))?;
        let DeviceLayout {
            nx,
            ny,
            edge,
            ram,
            width,
            split,
            ..
        } = layout;
        if st.grid.width != nx + 2 || st.grid.cells.len() != ny + 2 {
            return Err(EmitError::Failed(
                "chipdb dimensions disagree with binary layout".into(),
            ));
        }
        let asymmetric = d.device_code == "5k";
        let bank_rows = |b: usize| {
            if b.is_multiple_of(2) {
                split
            } else {
                ny - split
            }
        };
        let mut cram: [Bank; 4] =
            std::array::from_fn(|b| Bank::new(width, 16 * (bank_rows(b) + 1)));
        let mut bram: [Bank; 4] = std::array::from_fn(|b| {
            Bank::new(if ram.is_some() { 8 * bank_rows(b) } else { 0 }, 256)
        });
        let bank = |x: usize, y: usize| 2 * usize::from(x > nx / 2) + usize::from(y > split);
        for (y, row) in st.grid.cells.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                let kind = d.tiles[y * st.grid.width + x];
                let right = x > nx / 2;
                let top = y > split;
                let tx = x.min(nx + 1 - x);
                let ty = if top { ny + 1 - y } else { y };
                let expected = match (tx, ty) {
                    (0, 0) => TileKind::Empty,
                    (0, _) if edge == 54 => {
                        let starts: &[usize] = if asymmetric {
                            &[5, 10, 15, 23]
                        } else {
                            &[5, 13]
                        };
                        starts
                            .iter()
                            .find_map(|start| {
                                [
                                    TileKind::Dsp0,
                                    TileKind::Dsp1,
                                    TileKind::Dsp2,
                                    TileKind::Dsp3,
                                ]
                                .get(y.checked_sub(*start)?)
                                .copied()
                            })
                            .unwrap_or(TileKind::IpCon)
                    }
                    (0, _) | (_, 0) => TileKind::Io,
                    _ if Some(tx) == ram => {
                        if y.is_multiple_of(2) {
                            TileKind::RamT
                        } else {
                            TileKind::RamB
                        }
                    }
                    _ => TileKind::Logic,
                };
                if kind != expected {
                    return Err(EmitError::Failed(format!(
                        "expected {expected:?} at {x},{y}, got {kind:?}"
                    )));
                }
                if kind == TileKind::Empty {
                    continue;
                }
                let col_width = if tx == 0 {
                    edge
                } else if Some(tx) == ram {
                    42
                } else {
                    54
                };
                let offset = if tx == 0 {
                    0
                } else {
                    edge + 54 * (tx - 1) - 12 * usize::from(ram.is_some_and(|r| r < tx))
                };
                let end_io = kind == TileKind::Io && tx != 0;
                let cols = if end_io { 18 } else { col_width };
                if tile.len() != 16 || tile.iter().any(|r| r.len() != cols) {
                    return Err(EmitError::Failed(format!(
                        "bad configuration geometry at {x},{y}"
                    )));
                }
                let dst = &mut cram[bank(x, y)];
                for (j, bits) in tile.iter().enumerate() {
                    // The end I/Os swap the last two rows of every group of four.
                    let by = if end_io {
                        end_io_row(j)
                    } else if top {
                        15 - j
                    } else {
                        j
                    };
                    for (i, bit) in bits.iter().enumerate() {
                        if *bit != Some(true) {
                            continue;
                        }
                        let bx = if end_io { IO_COL[i] } else { i };
                        let bx = if right || (kind == TileKind::Io && tx == 0) {
                            col_width - 1 - bx
                        } else {
                            bx
                        };
                        dst.set(offset + bx, ty * 16 + by)?;
                    }
                }
            }
        }
        for &(b, x, y) in &st.extra_bits {
            cram.get_mut(usize::from(b))
                .ok_or_else(|| EmitError::Failed(format!("invalid CRAM bank {b}")))?
                .set(x.into(), y.into())?;
        }
        for &((x, y), ref rows) in &st.ram_data {
            let (x, y) = (usize::from(x), usize::from(y));
            if x > nx || y == 0 || y > ny || Some(x.min(nx + 1 - x)) != ram || y % 2 == 0 {
                return Err(EmitError::Failed(format!("invalid RAM site {x},{y}")));
            }
            let dst = &mut bram[bank(x, y)];
            for (row, data) in rows.iter().enumerate() {
                for (word, bits) in data.iter().enumerate() {
                    let pos = bram_word_pos(dst.width, split, y, row, word);
                    dst.bytes[pos..pos + 2].copy_from_slice(&bits.to_be_bytes());
                }
            }
        }
        Ok(stream(&cram, &bram, asymmetric))
    }
}

fn command(bytes: &mut Vec<u8>, opcode: u8, value: usize) {
    bytes.push(opcode);
    bytes.extend((value as u16).to_be_bytes());
}

fn stream(cram: &[Bank; 4], bram: &[Bank; 4], asymmetric: bool) -> Vec<u8> {
    // Empty comment, sync, clock, CRC reset.
    let mut out = vec![0xff, 0, 0, 0xff, 0x7e, 0xaa, 0x99, 0x7e, 0x51, 0, 1, 5];
    let start = out.len();
    command(&mut out, 0x92, 0x20);
    command(&mut out, 0x62, cram[0].width - 1);
    if !asymmetric {
        command(&mut out, 0x72, cram[0].height);
    }
    command(&mut out, 0x82, 0);
    for (b, bank) in cram.iter().enumerate() {
        if asymmetric {
            command(&mut out, 0x72, bank.height);
        }
        out.extend([0x11, b as u8, 1, 1]);
        out.extend(&bank.bytes);
        out.extend([0, 0]);
    }
    if bram[0].width != 0 {
        if !asymmetric {
            command(&mut out, 0x62, bram[0].width - 1);
        }
        command(&mut out, 0x72, 128);
        for (b, bank) in bram.iter().enumerate() {
            out.extend([0x11, b as u8]);
            for (i, chunk) in bank.bytes.chunks_exact(bank.width * 128 / 8).enumerate() {
                command(&mut out, 0x82, 128 * i);
                if asymmetric {
                    command(&mut out, 0x62, bank.width - 1);
                }
                out.extend([1, 3]);
                out.extend(chunk);
                out.extend([0, 0]);
            }
        }
    }
    out.push(0x22);
    let crc = Crc::<u16>::new(&CRC_16_IBM_3740).checksum(&out[start..]);
    out.extend(crc.to_be_bytes());
    out.extend([1, 6, 0]); // wake up and pad
    out
}

#[cfg(kani)]
mod kani_proofs {
    use super::*;

    #[kani::proof]
    fn prove_io_col_distinct_and_under_42() {
        let i: usize = kani::any();
        let j: usize = kani::any();
        kani::assume(i < IO_COL.len() && j < IO_COL.len());
        // Guards `col_width - 1 - bx` for end I/O columns (42 for RAM, 54 for logic).
        assert!(IO_COL[i] < 42);
        if i != j {
            assert_ne!(IO_COL[i], IO_COL[j]);
        }
    }

    #[kani::proof]
    fn prove_end_io_row_matches_icestorm_permy() {
        // Independent IceStorm `io_top_bottom_permy` table.
        const PERMY: [usize; 16] = [0, 1, 3, 2, 4, 5, 7, 6, 8, 9, 11, 10, 12, 13, 15, 14];
        let j: usize = kani::any();
        kani::assume(j < 16);
        assert_eq!(end_io_row(j), 15 - PERMY[j]);
    }

    #[kani::proof]
    fn prove_cram_bank_bit_pos_in_bounds_all_layouts() {
        let li: usize = kani::any();
        let b: usize = kani::any();
        kani::assume(li < LAYOUTS.len() && b < 4);
        let l = LAYOUTS[li];
        let bank_rows = if b.is_multiple_of(2) {
            l.split
        } else {
            l.ny - l.split
        };
        let width = l.width;
        let height = 16 * (bank_rows + 1);
        assert!((width * height).is_multiple_of(8));
        let x: usize = kani::any();
        let y: usize = kani::any();
        kani::assume(x < width && y < height);
        let (byte, mask) = bank_bit_pos(width, x, y);
        assert!(byte < width * height / 8);
        assert_eq!(mask.count_ones(), 1);
    }

    #[kani::proof]
    fn prove_bram_word_pos_in_bounds_and_disjoint_all_layouts() {
        let li: usize = kani::any();
        kani::assume(li < LAYOUTS.len());
        let l = LAYOUTS[li];
        kani::assume(l.ram.is_some());
        let x1: usize = kani::any();
        let x2: usize = kani::any();
        let y1: usize = kani::any();
        let y2: usize = kani::any();
        let r1: usize = kani::any();
        let r2: usize = kani::any();
        let w1: usize = kani::any();
        let w2: usize = kani::any();
        // Match the exact validity guard and `bank(x, y)` mapping in `Ice40Config::bin`.
        kani::assume(x1 <= l.nx && y1 > 0 && y1 <= l.ny && y1 % 2 == 1);
        kani::assume(Some(x1.min(l.nx + 1 - x1)) == l.ram);
        kani::assume(x2 <= l.nx && y2 > 0 && y2 <= l.ny && y2 % 2 == 1);
        kani::assume(Some(x2.min(l.nx + 1 - x2)) == l.ram);
        kani::assume(r1 < 16 && r2 < 16 && w1 < 16 && w2 < 16);
        let bank = |x: usize, y: usize| 2 * usize::from(x > l.nx / 2) + usize::from(y > l.split);
        let b1 = bank(x1, y1);
        let b2 = bank(x2, y2);
        assert!(b1 < 4 && b2 < 4);
        kani::assume(b1 == b2);
        // Each bank holds a single RAM column, so same bank implies same `x` and half.
        assert_eq!(x1, x2);
        assert_eq!(y1 > l.split, y2 > l.split);
        let bank_rows = if b1.is_multiple_of(2) {
            l.split
        } else {
            l.ny - l.split
        };
        let width = 8 * bank_rows;
        assert!((width * 256).is_multiple_of(8));
        let len = width * 256 / 8;
        let p1 = bram_word_pos(width, l.split, y1, r1, w1);
        let p2 = bram_word_pos(width, l.split, y2, r2, w2);
        assert!(p1 + 2 <= len);
        assert!(p2 + 2 <= len);
        // Distinct (RAM tile, init row, word) tuples write non-overlapping 2-byte slices.
        if (x1, y1, r1, w1) != (x2, y2, r2, w2) {
            assert!(p1 + 2 <= p2 || p2 + 2 <= p1);
        }
    }
}
