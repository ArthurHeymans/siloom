//! Strict IceStorm `.asc` bitstream text parser.

use crate::canon::VerifyError;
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
}

impl AscFile {
    /// Parse an IceStorm `.asc` text file strictly.
    ///
    /// Rejects duplicate `.device`, duplicate tile coordinates, `.ram_data`,
    /// unknown directives, ragged tile rows, and non-binary data.
    pub fn parse(text: &str) -> Result<Self, VerifyError> {
        let mut device_code: Option<String> = None;
        let mut tiles: BTreeMap<(u16, u16), AscTile> = BTreeMap::new();
        let mut extra_bits: BTreeSet<(u8, u16, u16)> = BTreeSet::new();
        let mut current: Option<AscTile> = None;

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
            let line = raw_line.trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with('.') {
                flush_tile(&mut current, &mut tiles)?;
                let mut parts = line.split_whitespace();
                let directive = parts.next().unwrap_or("");
                match directive {
                    ".comment" | ".sym" => {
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
                        return Err(VerifyError::Unsupported(format!(
                            ".asc line {line_no}: unsupported directive `{directive}`"
                        )));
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
                let Some(tile) = current.as_mut() else {
                    return Err(VerifyError::Decode(format!(
                        ".asc line {line_no}: bit row outside tile section"
                    )));
                };
                let mut row = Vec::with_capacity(line.len());
                for ch in line.bytes() {
                    match ch {
                        b'0' => row.push(false),
                        b'1' => row.push(true),
                        _ => {
                            return Err(VerifyError::Decode(format!(
                                ".asc line {line_no}: invalid bit character `{}`",
                                ch as char
                            )));
                        }
                    }
                }
                tile.bits.push(row);
            }
        }
        flush_tile(&mut current, &mut tiles)?;

        let device_code = device_code
            .ok_or_else(|| VerifyError::Decode(".asc missing required .device directive".into()))?;
        Ok(Self {
            device_code,
            tiles,
            extra_bits,
        })
    }
}
