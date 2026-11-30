//! Lattice iCE40 IceStorm `.asc` configuration emitter.

use crate::device::{CBit, Ice40Device, TileKind};
use crate::pack::parse_exact_bin_param;
use rustc_hash::FxHashSet;
use siloom_pack::{BitstreamEmitter, EmitError};
use siloom_physdb::{DeviceView, PackedDesign, PlacedRouted};
use std::fmt::Write as _;

/// Exact iCE40 LUT4 truth-table bit permutation (matches IceStorm & nextpnr).
const LUT_PERM: [usize; 16] = [4, 14, 15, 5, 6, 16, 17, 7, 3, 13, 12, 2, 1, 11, 10, 0];

/// Emits an IceStorm `.asc` file with UP5K defaults and full `0/1` mux-bit
/// conflict detection.
pub struct Ice40Emitter<'a> {
    pub device: &'a Ice40Device,
}

impl BitstreamEmitter for Ice40Emitter<'_> {
    fn emit_config(
        &self,
        _db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<String, EmitError> {
        let w = self.device.meta.width as usize;
        let h = self.device.meta.height as usize;

        let mut grid: Vec<Vec<Vec<Vec<Option<bool>>>>> = vec![vec![Vec::new(); w]; h];
        for (y, row) in grid.iter_mut().enumerate() {
            for (x, cell) in row.iter_mut().enumerate() {
                let tk = self.device.tiles[y * w + x];
                if let Some(desc) = self.device.tile_bits.get(&tk) {
                    *cell = vec![vec![None; desc.cols]; desc.rows];
                }
            }
        }

        let write_bit = |grid: &mut [Vec<Vec<Vec<Option<bool>>>>],
                         x: usize,
                         y: usize,
                         cb: CBit,
                         val: bool,
                         ctx: &str|
         -> Result<(), EmitError> {
            let slot = grid
                .get_mut(y)
                .and_then(|r| r.get_mut(x))
                .and_then(|t| t.get_mut(cb.row as usize))
                .and_then(|row| row.get_mut(cb.col as usize))
                .ok_or_else(|| {
                    EmitError::Failed(format!(
                        "cbit B{}[{}] out of bounds in tile ({x},{y}) for {ctx}",
                        cb.row, cb.col
                    ))
                })?;
            if let Some(prev) = *slot
                && prev != val
            {
                return Err(EmitError::Failed(format!(
                    "config bit conflict at tile ({x},{y}) B{}[{}]: existing={prev}, new={val} ({ctx})",
                    cb.row, cb.col
                )));
            }
            *slot = Some(val);
            Ok(())
        };

        let set_entry = |grid: &mut [Vec<Vec<Vec<Option<bool>>>>],
                         x: usize,
                         y: usize,
                         tk: TileKind,
                         entry_name: &str,
                         bit_idx: Option<usize>,
                         val: bool|
         -> Result<(), EmitError> {
            let desc = self
                .device
                .tile_bits
                .get(&tk)
                .ok_or_else(|| EmitError::Failed(format!("missing tile_bits for {tk:?}")))?;
            let cbits = desc.entries.get(entry_name).ok_or_else(|| {
                EmitError::Failed(format!("missing config entry `{entry_name}` in {tk:?}"))
            })?;
            if let Some(idx) = bit_idx {
                let cb = *cbits.get(idx).ok_or_else(|| {
                    EmitError::Failed(format!("cbit index {idx} out of range for `{entry_name}`"))
                })?;
                write_bit(grid, x, y, cb, val, entry_name)?;
            } else {
                for &cb in cbits {
                    write_bit(grid, x, y, cb, val, entry_name)?;
                }
            }
            Ok(())
        };

        // 1. UP5K column-buffer defaults & IPCON/DSP defaults (matches nextpnr bitstream.cc).
        if self.device.device_code == "5k" {
            for y in 0..h {
                for x in 0..w {
                    let tk = self.device.tiles[y * w + x];
                    if tk == TileKind::Empty {
                        continue;
                    }
                    if matches!(y, 4 | 5 | 14 | 15 | 26 | 27) {
                        for g in 0..8 {
                            let name = format!("ColBufCtrl.glb_netwk_{g}");
                            if self
                                .device
                                .tile_bits
                                .get(&tk)
                                .is_some_and(|d| d.entries.contains_key(&name))
                            {
                                set_entry(&mut grid, x, y, tk, &name, None, true)?;
                            }
                        }
                    }
                    if matches!(
                        tk,
                        TileKind::Dsp0
                            | TileKind::Dsp1
                            | TileKind::Dsp2
                            | TileKind::Dsp3
                            | TileKind::IpCon
                    ) && !(x == 25 && y == 14)
                    {
                        for lc_idx in 0..8 {
                            let lc_name = format!("LC_{lc_idx}");
                            for (i, &perm) in LUT_PERM.iter().enumerate() {
                                if (i % 8) >= 4 {
                                    set_entry(&mut grid, x, y, tk, &lc_name, Some(perm), true)?;
                                }
                            }
                            let casc = match tk {
                                TileKind::IpCon => format!("Cascade.IPCON_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp0 => format!("Cascade.MULT0_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp1 => format!("Cascade.MULT1_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp2 => format!("Cascade.MULT2_LC0{lc_idx}_inmux02_5"),
                                TileKind::Dsp3 => format!("Cascade.MULT3_LC0{lc_idx}_inmux02_5"),
                                _ => unreachable!(),
                            };
                            set_entry(&mut grid, x, y, tk, &casc, None, true)?;
                        }
                    }
                }
            }
        }

        // 2. Configure all placed cells.
        let mut used_io_locs: FxHashSet<(u16, u16, u8)> = FxHashSet::default();
        for cell in &packed.netlist.cells {
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let bel = &self.device.bels[bel_id.0 as usize];
            let x = bel.coord.x as usize;
            let y = bel.coord.y as usize;
            let z = bel.z as usize;
            let kind = packed.netlist.interner.resolve(cell.kind);

            match kind {
                "ICESTORM_LC" => {
                    let lut_init = cell
                        .params
                        .get("LUT_INIT")
                        .map(|s| parse_exact_bin_param(s, 16, "LUT_INIT"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    let carry_en = cell.params.get("CARRY_ENABLE").is_some_and(|v| v == "1");
                    let dff_en = cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1");
                    let set_noreset = cell.params.get("SET_NORESET").is_some_and(|v| v == "1");
                    let async_sr = cell.params.get("ASYNC_SR").is_some_and(|v| v == "1");
                    let neg_clk = cell.params.get("NEG_CLK").is_some_and(|v| v == "1");
                    let cin_const = cell.params.get("CIN_CONST").is_some_and(|v| v == "1");
                    let cin_set = cell.params.get("CIN_SET").is_some_and(|v| v == "1");

                    let mut lc = [false; 20];
                    for i in 0..16 {
                        if ((lut_init >> i) & 1) != 0 {
                            lc[LUT_PERM[i]] = true;
                        }
                    }
                    lc[8] = carry_en;
                    lc[9] = dff_en;
                    lc[18] = set_noreset;
                    lc[19] = async_sr;

                    let entry = format!("LC_{z}");
                    for (i, &val) in lc.iter().enumerate() {
                        set_entry(&mut grid, x, y, TileKind::Logic, &entry, Some(i), val)?;
                    }
                    if dff_en {
                        set_entry(&mut grid, x, y, TileKind::Logic, "NegClk", None, neg_clk)?;
                    }
                    if cin_const {
                        set_entry(
                            &mut grid,
                            x,
                            y,
                            TileKind::Logic,
                            "CarryInSet",
                            None,
                            cin_set,
                        )?;
                    }
                }
                "SB_IO" => {
                    used_io_locs.insert((bel.coord.x, bel.coord.y, bel.z));
                    let pin_type = cell
                        .params
                        .get("PIN_TYPE")
                        .map(|s| parse_exact_bin_param(s, 6, "PIN_TYPE"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0b000001);
                    for i in 0..6 {
                        let val = ((pin_type >> i) & 1) != 0;
                        let entry = format!("IOB_{z}.PINTYPE_{i}");
                        set_entry(&mut grid, x, y, TileKind::Io, &entry, None, val)?;
                    }
                    let input_en = cell.ports.iter().any(|p| {
                        matches!(packed.netlist.interner.resolve(p.port), "D_IN_0" | "D_IN_1")
                    });
                    if let Some(&(ierx, iery, ierz)) =
                        self.device.ieren.get(&(bel.coord.x, bel.coord.y, bel.z))
                    {
                        set_entry(
                            &mut grid,
                            ierx as usize,
                            iery as usize,
                            TileKind::Io,
                            &format!("IoCtrl.IE_{ierz}"),
                            None,
                            input_en,
                        )?;
                        set_entry(
                            &mut grid,
                            ierx as usize,
                            iery as usize,
                            TileKind::Io,
                            &format!("IoCtrl.REN_{ierz}"),
                            None,
                            true,
                        )?;
                        if self.device.device_code == "5k" {
                            let cf_bit = if ierz == 0 {
                                "IoCtrl.cf_bit_39"
                            } else {
                                "IoCtrl.cf_bit_35"
                            };
                            set_entry(
                                &mut grid,
                                ierx as usize,
                                iery as usize,
                                TileKind::Io,
                                cf_bit,
                                None,
                                true,
                            )?;
                        }
                    }
                }
                other => {
                    return Err(EmitError::Failed(format!(
                        "unsupported cell kind `{other}` in Ice40Emitter"
                    )));
                }
            }
        }

        // Unused pads: IE=false, REN=false, cf_bit_35/39 left unset (matches nextpnr UP5K).
        for (&(iox, ioy, ioz), &(ierx, iery, ierz)) in &self.device.ieren {
            if !used_io_locs.contains(&(iox, ioy, ioz)) {
                set_entry(
                    &mut grid,
                    ierx as usize,
                    iery as usize,
                    TileKind::Io,
                    &format!("IoCtrl.IE_{ierz}"),
                    None,
                    false,
                )?;
                set_entry(
                    &mut grid,
                    ierx as usize,
                    iery as usize,
                    TileKind::Io,
                    &format!("IoCtrl.REN_{ierz}"),
                    None,
                    false,
                )?;
            }
        }

        // 3. Emit all routed PIP config bits, checking BOTH 0 and 1 bits of every mux pattern.
        for (&net_id, pips) in &pr.net_pips {
            for &pip_id in pips {
                let pip = self.device.pips.get(pip_id.0 as usize).ok_or_else(|| {
                    EmitError::Failed(format!("invalid PIP {pip_id:?} on net {net_id:?}"))
                })?;
                let x = pip.tile.x as usize;
                let y = pip.tile.y as usize;
                let ctx = format!("net {net_id:?} pip {pip_id:?} switch {}", pip.switch_id);
                for (bit_i, &cb) in pip.cbits.iter().enumerate() {
                    let val = ((pip.pattern >> bit_i) & 1) != 0;
                    write_bit(&mut grid, x, y, cb, val, &ctx)?;
                }
            }
        }

        // 4. Serialize to IceStorm `.asc` format.
        let mut out = String::with_capacity(256 * 1024);
        writeln!(out, ".comment generated by siloom").unwrap();
        writeln!(out, ".device {}", self.device.device_code).unwrap();
        for (y, grid_row) in grid.iter().enumerate() {
            for (x, tile_grid) in grid_row.iter().enumerate() {
                let tk = self.device.tiles[y * w + x];
                if let Some(hdr) = tk.asc_header() {
                    writeln!(out, "{hdr} {x} {y}").unwrap();
                    for row in tile_grid {
                        for &b in row {
                            out.push(if b.unwrap_or(false) { '1' } else { '0' });
                        }
                        out.push('\n');
                    }
                }
            }
        }

        Ok(out)
    }
}
