//! Strict IceStorm `.asc` bitstream text parser.

use crate::canon::VerifyError;
use crate::ice40::bram::{INIT_ROWS, ram_data_row};
use crate::ice40::chipdb::TileKind;
use std::collections::{BTreeMap, BTreeSet};

/// A single parsed tile bit grid from an `.asc` file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AscTile {
    pub kind: TileKind,
    pub x: u16,
    pub y: u16,
    /// `bits[row][col]` where `true` = `'1'`, `false` = `'0'`.
    pub bits: Vec<Vec<bool>>,
}

impl AscTile {
    pub fn rows(&self) -> usize {
        self.bits.len()
    }

    pub fn cols(&self) -> usize {
        self.bits.first().map_or(0, Vec::len)
    }

    pub fn get_bit(&self, row: usize, col: usize) -> Option<bool> {
        self.bits.get(row).and_then(|r| r.get(col)).copied()
    }
}

/// A parsed IceStorm `.asc` configuration file.
#[derive(Debug, Clone)]
pub struct AscFile {
    pub device_code: String,
    pub tiles: BTreeMap<(u16, u16), AscTile>,
    pub extra_bits: BTreeSet<(u8, u16, u16)>,
    /// `.ram_data X Y` block RAM contents: row `i` is `INIT_i` as 64
    /// lower-case hex digits (bit 255 first).
    pub ram_data: BTreeMap<(u16, u16), [String; INIT_ROWS]>,
}

/// Bit rows of every tile section. IceStorm `icepack` reads exactly this
/// many lines after a tile header, whatever the tile kind.
const TILE_ROWS: usize = 16;

/// A `.ram_data` block being read.
struct RamBlock {
    coord: (u16, u16),
    rows: Vec<String>,
}

impl AscFile {
    /// Parse an IceStorm `.asc` text file strictly.
    ///
    /// Rejects duplicate `.device`, duplicate tile or `.ram_data`
    /// coordinates, unknown directives, ragged tile rows, tile rows that are
    /// not exactly `0`/`1` characters (no whitespace, no blank lines), and
    /// `.ram_data` blocks that are not exactly 16 rows of 64 hex digits.
    pub fn parse(text: &str) -> Result<Self, VerifyError> {
        let mut device_code: Option<String> = None;
        let mut tiles: BTreeMap<(u16, u16), AscTile> = BTreeMap::new();
        let mut extra_bits: BTreeSet<(u8, u16, u16)> = BTreeSet::new();
        let mut ram_data: BTreeMap<(u16, u16), [String; INIT_ROWS]> = BTreeMap::new();
        let mut current: Option<AscTile> = None;
        let mut current_ram: Option<RamBlock> = None;
        let mut in_comment = false;

        let flush_ram = |current_ram: &mut Option<RamBlock>,
                         ram_data: &mut BTreeMap<(u16, u16), [String; INIT_ROWS]>|
         -> Result<(), VerifyError> {
            if let Some(RamBlock { coord, rows }) = current_ram.take() {
                let rows: [String; INIT_ROWS] = rows.try_into().map_err(|rows: Vec<_>| {
                    VerifyError::Decode(format!(
                        ".ram_data {} {} has {} rows, expected {INIT_ROWS}",
                        coord.0,
                        coord.1,
                        rows.len()
                    ))
                })?;
                if ram_data.insert(coord, rows).is_some() {
                    return Err(VerifyError::Decode(format!(
                        "duplicate .ram_data {} {}",
                        coord.0, coord.1
                    )));
                }
            }
            Ok(())
        };

        let flush_tile = |current: &mut Option<AscTile>,
                          tiles: &mut BTreeMap<(u16, u16), AscTile>|
         -> Result<(), VerifyError> {
            if let Some(tile) = current.take() {
                if tile.bits.is_empty() {
                    return Err(VerifyError::Decode(format!(
                        "tile ({}, {}) has no bit rows",
                        tile.x, tile.y
                    )));
                }
                let expected_cols = tile.bits[0].len();
                if expected_cols == 0 || tile.bits.iter().any(|r| r.len() != expected_cols) {
                    return Err(VerifyError::Decode(format!(
                        "tile ({}, {}) has inconsistent row widths",
                        tile.x, tile.y
                    )));
                }
                if tiles.insert((tile.x, tile.y), tile).is_some() {
                    return Err(VerifyError::Decode("duplicate tile in .asc".into()));
                }
            }
            Ok(())
        };

        for (line_idx, raw_line) in text.lines().enumerate() {
            let line_no = line_idx + 1;
            // icepack reads every line after `.comment` as comment text until
            // one whose first character is `.`, so an indented directive
            // there is text, not a directive.
            if in_comment && !raw_line.starts_with('.') {
                continue;
            }
            in_comment = false;
            if let Some(tile) = current.as_mut()
                && !raw_line.starts_with('.')
            {
                // icepack reads the next 16 raw lines as tile rows: character
                // `i` is column `i`, anything but `1` reads 0, and only a
                // leading `.` ends the section early. Accept only rows that
                // read the same way here, so no whitespace or blank lines.
                let row: Option<Vec<bool>> = raw_line
                    .bytes()
                    .map(|ch| match ch {
                        b'0' => Some(false),
                        b'1' => Some(true),
                        _ => None,
                    })
                    .collect();
                let row = row.filter(|r| !r.is_empty()).ok_or_else(|| {
                    VerifyError::Decode(format!(
                        ".asc line {line_no}: tile row is not a run of 0 and 1"
                    ))
                })?;
                tile.bits.push(row);
                if tile.bits.len() == TILE_ROWS {
                    flush_tile(&mut current, &mut tiles)?;
                }
                continue;
            }
            let line = raw_line.trim();
            if line.is_empty() {
                // icepack reads a blank line inside `.ram_data` as an all-zero
                // row. A 17th row lands outside any section and is rejected.
                if current_ram.is_some() {
                    return Err(VerifyError::Decode(format!(
                        ".asc line {line_no}: blank line inside .ram_data"
                    )));
                }
                continue;
            }
            if let Some(block) = current_ram.as_mut()
                && !line.starts_with('.')
            {
                // icepack reads each character of the raw line as a hex digit,
                // so surrounding whitespace is not allowed here.
                let row = ram_data_row(raw_line).ok_or_else(|| {
                    VerifyError::Decode(format!(
                        ".asc line {line_no}: .ram_data row is not 64 hex digits"
                    ))
                })?;
                block.rows.push(row);
                // Like icepack, a block ends after its 16th row, so a blank
                // separator line after it (as nextpnr writes) is fine.
                if block.rows.len() == INIT_ROWS {
                    flush_ram(&mut current_ram, &mut ram_data)?;
                }
                continue;
            }
            if line.starts_with('.') {
                flush_tile(&mut current, &mut tiles)?;
                flush_ram(&mut current_ram, &mut ram_data)?;
                let mut parts = line.split_whitespace();
                let directive = parts.next().unwrap_or("");
                match directive {
                    ".comment" => in_comment = true,
                    ".sym" => {
                        // Diagnostic metadata only; never trusted for semantics.
                    }
                    ".device" => {
                        let code = parts.next().ok_or_else(|| {
                            VerifyError::Decode(format!(".asc line {line_no}: missing device code"))
                        })?;
                        if parts.next().is_some() {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: extra tokens after .device"
                            )));
                        }
                        if device_code.replace(code.to_owned()).is_some() {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: duplicate .device directive"
                            )));
                        }
                    }
                    ".extra_bit" => {
                        let b_s = parts.next().ok_or_else(|| {
                            VerifyError::Decode(format!(
                                ".asc line {line_no}: missing extra_bit bank"
                            ))
                        })?;
                        let x_s = parts.next().ok_or_else(|| {
                            VerifyError::Decode(format!(".asc line {line_no}: missing extra_bit x"))
                        })?;
                        let y_s = parts.next().ok_or_else(|| {
                            VerifyError::Decode(format!(".asc line {line_no}: missing extra_bit y"))
                        })?;
                        if parts.next().is_some() {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: extra tokens in .extra_bit"
                            )));
                        }
                        let bank = b_s.parse::<u8>().map_err(|_| {
                            VerifyError::Decode(format!(
                                ".asc line {line_no}: invalid extra_bit bank `{b_s}`"
                            ))
                        })?;
                        let ax = x_s.parse::<u16>().map_err(|_| {
                            VerifyError::Decode(format!(
                                ".asc line {line_no}: invalid extra_bit x `{x_s}`"
                            ))
                        })?;
                        let ay = y_s.parse::<u16>().map_err(|_| {
                            VerifyError::Decode(format!(
                                ".asc line {line_no}: invalid extra_bit y `{y_s}`"
                            ))
                        })?;
                        extra_bits.insert((bank, ax, ay));
                    }
                    ".ram_data" => {
                        let mut coord = [0u16; 2];
                        for (slot, what) in coord.iter_mut().zip(["x", "y"]) {
                            let tok = parts.next().ok_or_else(|| {
                                VerifyError::Decode(format!(
                                    ".asc line {line_no}: missing .ram_data {what}"
                                ))
                            })?;
                            *slot = tok.parse().map_err(|_| {
                                VerifyError::Decode(format!(
                                    ".asc line {line_no}: invalid .ram_data {what} `{tok}`"
                                ))
                            })?;
                        }
                        if parts.next().is_some() {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: extra tokens in .ram_data"
                            )));
                        }
                        current_ram = Some(RamBlock {
                            coord: (coord[0], coord[1]),
                            rows: Vec::new(),
                        });
                    }
                    other => {
                        let Some(kind) = TileKind::from_asc_header(other) else {
                            return Err(VerifyError::Unsupported(format!(
                                ".asc line {line_no}: unknown directive `{other}`"
                            )));
                        };
                        let x_s = parts.next().ok_or_else(|| {
                            VerifyError::Decode(format!(".asc line {line_no}: missing tile x"))
                        })?;
                        let y_s = parts.next().ok_or_else(|| {
                            VerifyError::Decode(format!(".asc line {line_no}: missing tile y"))
                        })?;
                        if parts.next().is_some() {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: extra tokens in tile header"
                            )));
                        }
                        let x: u16 = x_s.parse().map_err(|_| {
                            VerifyError::Decode(format!(".asc line {line_no}: invalid x `{x_s}`"))
                        })?;
                        let y: u16 = y_s.parse().map_err(|_| {
                            VerifyError::Decode(format!(".asc line {line_no}: invalid y `{y_s}`"))
                        })?;
                        if tiles.contains_key(&(x, y)) {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: duplicate tile ({x}, {y})"
                            )));
                        }
                        current = Some(AscTile {
                            kind,
                            x,
                            y,
                            bits: Vec::new(),
                        });
                    }
                }
            } else {
                // icepack: "Unexpected data line".
                return Err(VerifyError::Decode(format!(
                    ".asc line {line_no}: data line outside a tile or .ram_data section"
                )));
            }
        }
        flush_tile(&mut current, &mut tiles)?;
        flush_ram(&mut current_ram, &mut ram_data)?;

        let device_code = device_code
            .ok_or_else(|| VerifyError::Decode(".asc missing required .device directive".into()))?;
        Ok(Self {
            device_code,
            tiles,
            extra_bits,
            ram_data,
        })
    }
}
