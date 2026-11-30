//! Lattice iCE40 IceStorm `.asc` configuration emitter.

use crate::device::{CBit, Ice40Device, TileKind};
use crate::pack::{normalize_ram_init_hex, parse_exact_bin_param, parse_packed_u32};
use rustc_hash::FxHashSet;
use siloom_pack::{BitstreamEmitter, EmitError};
use siloom_physdb::{DeviceView, PackedDesign, PlacedRouted};
use std::collections::BTreeSet;
use std::fmt::Write as _;

/// Exact iCE40 LUT4 truth-table bit permutation (matches IceStorm & nextpnr).
const LUT_PERM: [usize; 16] = [4, 14, 15, 5, 6, 16, 17, 7, 3, 13, 12, 2, 1, 11, 10, 0];

struct ConfigGrid<'a> {
    device: &'a Ice40Device,
    width: usize,
    cells: Vec<Vec<Vec<Vec<Option<bool>>>>>,
}

impl<'a> ConfigGrid<'a> {
    fn new(device: &'a Ice40Device) -> Self {
        let w = device.meta.width as usize;
        let h = device.meta.height as usize;
        let mut cells = vec![vec![Vec::new(); w]; h];
        for (y, row) in cells.iter_mut().enumerate() {
            for (x, cell) in row.iter_mut().enumerate() {
                let tk = device.tiles[y * w + x];
                if let Some(desc) = device.tile_bits.get(&tk) {
                    *cell = vec![vec![None; desc.cols]; desc.rows];
                }
            }
        }
        Self {
            device,
            width: w,
            cells,
        }
    }

    fn write_bit(
        &mut self,
        x: usize,
        y: usize,
        cb: CBit,
        val: bool,
        ctx: &str,
    ) -> Result<(), EmitError> {
        let slot = self
            .cells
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
    }

    fn set_entry(
        &mut self,
        x: usize,
        y: usize,
        tk: TileKind,
        entry_name: &str,
        bit_idx: Option<usize>,
        val: bool,
    ) -> Result<(), EmitError> {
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
            self.write_bit(x, y, cb, val, entry_name)?;
        } else {
            for &cb in cbits {
                self.write_bit(x, y, cb, val, entry_name)?;
            }
        }
        Ok(())
    }

    fn set_entry_if_present(
        &mut self,
        x: usize,
        y: usize,
        tk: TileKind,
        entry_name: &str,
        val: bool,
    ) -> Result<(), EmitError> {
        if self
            .device
            .tile_bits
            .get(&tk)
            .is_some_and(|d| d.entries.contains_key(entry_name))
        {
            self.set_entry(x, y, tk, entry_name, None, val)?;
        }
        Ok(())
    }

    fn set_entry_at_tile(
        &mut self,
        x: usize,
        y: usize,
        entry_name: &str,
        val: bool,
    ) -> Result<(), EmitError> {
        let tk = self
            .device
            .tiles
            .get(y * self.width + x)
            .copied()
            .unwrap_or(TileKind::Empty);
        self.set_entry(x, y, tk, entry_name, None, val)
    }

    fn set_up5k_lc_passthrough(
        &mut self,
        x: usize,
        y: usize,
        tk: TileKind,
        lc_idx: usize,
    ) -> Result<(), EmitError> {
        let lc_name = format!("LC_{lc_idx}");
        if !self
            .device
            .tile_bits
            .get(&tk)
            .is_some_and(|d| d.entries.contains_key(&lc_name))
        {
            return Ok(());
        }
        for (i, &perm) in LUT_PERM.iter().enumerate() {
            if (i % 8) >= 4 {
                self.set_entry(x, y, tk, &lc_name, Some(perm), true)?;
            }
        }
        let casc = match tk {
            TileKind::IpCon => format!("Cascade.IPCON_LC0{lc_idx}_inmux02_5"),
            TileKind::Dsp0 => format!("Cascade.MULT0_LC0{lc_idx}_inmux02_5"),
            TileKind::Dsp1 => format!("Cascade.MULT1_LC0{lc_idx}_inmux02_5"),
            TileKind::Dsp2 => format!("Cascade.MULT2_LC0{lc_idx}_inmux02_5"),
            TileKind::Dsp3 => format!("Cascade.MULT3_LC0{lc_idx}_inmux02_5"),
            _ => return Ok(()),
        };
        self.set_entry_if_present(x, y, tk, &casc, true)
    }
}

fn lookup_padin_extra_bit(device: &Ice40Device, glb: u8) -> Result<(u8, u16, u16), EmitError> {
    let target = format!("padin_glb_netwk.{glb}");
    device
        .extra_bits
        .iter()
        .find(|eb| eb.name == target)
        .map(|eb| (eb.bank, eb.addr_x, eb.addr_y))
        .ok_or_else(|| {
            EmitError::Failed(format!(
                "missing `.extra_bits` entry `{target}` for dedicated global {glb}"
            ))
        })
}

/// Emits an IceStorm `.asc` file with family-accurate defaults, BRAM `.ram_data`,
/// `.extra_bit` entries, and full `0/1` mux-bit conflict detection.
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
        let is_1k = self.device.device_code == "1k";
        let is_5k = self.device.device_code == "5k";

        let mut grid = ConfigGrid::new(self.device);
        let mut extra_bits_out: BTreeSet<(u8, u16, u16)> = BTreeSet::new();
        let mut ram_data_out: Vec<((u16, u16), [String; 16])> = Vec::new();

        // Check whether UP5K MAC16 at (25, 10, 0) is occupied (for (25, 14) LC_0 pass-through).
        let mac16_25_10_used = packed.netlist.cells.iter().any(|cell| {
            packed.netlist.interner.resolve(cell.kind) == "SB_MAC16"
                && pr.cell_to_bel.get(&cell.id).is_some_and(|&bid| {
                    let b = &self.device.bels[bid.0 as usize];
                    b.coord.x == 25 && b.coord.y == 10 && b.z == 0
                })
        });

        // 1. Column-buffer defaults (from `.colbuf` controller tiles, or UP5K fallback)
        //    and UP5K IPCON/DSP pass-through defaults.
        if !self.device.colbuf.is_empty() {
            let controllers: BTreeSet<(u16, u16)> = self.device.colbuf.values().copied().collect();
            for (cx, cy) in controllers {
                let tk = self.device.tiles[cy as usize * w + cx as usize];
                if tk == TileKind::Empty {
                    continue;
                }
                for g in 0..8 {
                    let name = format!("ColBufCtrl.glb_netwk_{g}");
                    grid.set_entry_if_present(cx as usize, cy as usize, tk, &name, true)?;
                }
            }
        } else if is_5k {
            for y in 0..h {
                if !matches!(y, 4 | 5 | 14 | 15 | 26 | 27) {
                    continue;
                }
                for x in 0..w {
                    let tk = self.device.tiles[y * w + x];
                    if tk == TileKind::Empty {
                        continue;
                    }
                    for g in 0..8 {
                        let name = format!("ColBufCtrl.glb_netwk_{g}");
                        grid.set_entry_if_present(x, y, tk, &name, true)?;
                    }
                }
            }
        }

        if is_5k {
            for y in 0..h {
                for x in 0..w {
                    let tk = self.device.tiles[y * w + x];
                    if !matches!(
                        tk,
                        TileKind::Dsp0
                            | TileKind::Dsp1
                            | TileKind::Dsp2
                            | TileKind::Dsp3
                            | TileKind::IpCon
                    ) {
                        continue;
                    }
                    if x == 25 && y == 14 {
                        if mac16_25_10_used {
                            grid.set_up5k_lc_passthrough(x, y, tk, 0)?;
                        }
                    } else {
                        for lc_idx in 0..8 {
                            grid.set_up5k_lc_passthrough(x, y, tk, lc_idx)?;
                        }
                    }
                }
            }
        }

        // 2. Configure all placed cells.
        let mut used_io_locs: FxHashSet<(u16, u16, u8)> = FxHashSet::default();
        let mut used_ram_coords: FxHashSet<(u16, u16)> = FxHashSet::default();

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
                        grid.set_entry(x, y, TileKind::Logic, &entry, Some(i), val)?;
                    }
                    if dff_en {
                        grid.set_entry(x, y, TileKind::Logic, "NegClk", None, neg_clk)?;
                    }
                    if cin_const {
                        grid.set_entry(x, y, TileKind::Logic, "CarryInSet", None, cin_set)?;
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
                        grid.set_entry(x, y, TileKind::Io, &entry, None, val)?;
                    }
                    let is_clocked = cell.ports.iter().any(|p| {
                        matches!(
                            packed.netlist.interner.resolve(p.port),
                            "INPUT_CLK" | "OUTPUT_CLK"
                        )
                    });
                    if is_clocked {
                        let neg_trig = cell.params.get("NEG_TRIGGER").is_some_and(|v| v == "1");
                        grid.set_entry_if_present(x, y, TileKind::Io, "NegClk", neg_trig)?;
                    }
                    let force_ie = cell.params.get("FORCE_IE").is_some_and(|v| v == "1");
                    let input_en = force_ie
                        || cell.ports.iter().any(|p| {
                            matches!(packed.netlist.interner.resolve(p.port), "D_IN_0" | "D_IN_1")
                        });
                    let pullup = cell.params.get("PULLUP").is_some_and(|v| v == "1");
                    if let Some(&(ierx, iery, ierz)) =
                        self.device.ieren.get(&(bel.coord.x, bel.coord.y, bel.z))
                    {
                        let ie_val = if is_1k { !input_en } else { input_en };
                        grid.set_entry(
                            ierx as usize,
                            iery as usize,
                            TileKind::Io,
                            &format!("IoCtrl.IE_{ierz}"),
                            None,
                            ie_val,
                        )?;
                        grid.set_entry(
                            ierx as usize,
                            iery as usize,
                            TileKind::Io,
                            &format!("IoCtrl.REN_{ierz}"),
                            None,
                            !pullup,
                        )?;
                        if is_5k {
                            let cf_bit = if ierz == 0 {
                                "IoCtrl.cf_bit_39"
                            } else {
                                "IoCtrl.cf_bit_35"
                            };
                            // UP5K cf_bit_39/35 disables the 100k pull-up when set to 1.
                            grid.set_entry_if_present(
                                ierx as usize,
                                iery as usize,
                                TileKind::Io,
                                cf_bit,
                                !pullup,
                            )?;
                        }
                    }
                }
                "SB_GB" => {
                    if cell.params.get("FOR_PAD_IN").is_some_and(|v| v == "1") {
                        let &glb = self.device.gb_net_by_bel.get(&bel_id).ok_or_else(|| {
                            EmitError::Failed(format!(
                                "SB_GB BEL {bel_id:?} missing global network index"
                            ))
                        })?;
                        extra_bits_out.insert(lookup_padin_extra_bit(self.device, glb)?);
                    }
                }
                "ICESTORM_RAM" => {
                    used_ram_coords.insert((bel.coord.x, bel.coord.y));
                    let write_in_ramb = self
                        .device
                        .ram_write_in_ramb
                        .get(&bel_id)
                        .copied()
                        .unwrap_or(false);
                    let write_mode = cell
                        .params
                        .get("WRITE_MODE")
                        .map(|s| parse_packed_u32(s, "WRITE_MODE"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    let read_mode = cell
                        .params
                        .get("READ_MODE")
                        .map(|s| parse_packed_u32(s, "READ_MODE"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    let neg_r = cell.params.get("NEG_CLK_R").is_some_and(|v| v == "1");
                    let neg_w = cell.params.get("NEG_CLK_W").is_some_and(|v| v == "1");

                    // WRITE_MODE / READ_MODE live in RamT (x, y + 1).
                    grid.set_entry(
                        x,
                        y + 1,
                        TileKind::RamT,
                        "RamConfig.CBIT_0",
                        None,
                        (write_mode & 1) != 0,
                    )?;
                    grid.set_entry(
                        x,
                        y + 1,
                        TileKind::RamT,
                        "RamConfig.CBIT_1",
                        None,
                        ((write_mode >> 1) & 1) != 0,
                    )?;
                    grid.set_entry(
                        x,
                        y + 1,
                        TileKind::RamT,
                        "RamConfig.CBIT_2",
                        None,
                        (read_mode & 1) != 0,
                    )?;
                    grid.set_entry(
                        x,
                        y + 1,
                        TileKind::RamT,
                        "RamConfig.CBIT_3",
                        None,
                        ((read_mode >> 1) & 1) != 0,
                    )?;

                    // NegClk: write half gets neg_w, read half gets neg_r.
                    let (w_y, w_tk, r_y, r_tk) = if write_in_ramb {
                        (y, TileKind::RamB, y + 1, TileKind::RamT)
                    } else {
                        (y + 1, TileKind::RamT, y, TileKind::RamB)
                    };
                    grid.set_entry_if_present(x, w_y, w_tk, "NegClk", neg_w)?;
                    grid.set_entry_if_present(x, r_y, r_tk, "NegClk", neg_r)?;

                    // PowerUp lives in RamB: 1 when used on 8K/5K, 0 when used on 1K.
                    grid.set_entry_if_present(x, y, TileKind::RamB, "RamConfig.PowerUp", !is_1k)?;

                    // 16 rows of 64 lowercase hex digits (`INIT_0`..`INIT_F`).
                    let mut rows: [String; 16] = std::array::from_fn(|_| "0".repeat(64));
                    for (idx, slot) in rows.iter_mut().enumerate() {
                        let key = format!("INIT_{idx:X}");
                        if let Some(raw) = cell.params.get(&key) {
                            *slot = normalize_ram_init_hex(raw, &key)
                                .map_err(|e| EmitError::Failed(e.to_string()))?;
                        }
                    }
                    ram_data_out.push(((bel.coord.x, bel.coord.y), rows));
                }
                "SB_SPRAM256KA" => {
                    let meta = self.device.extra_cell_meta.get(&bel_id).ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing extra_cell metadata for SB_SPRAM256KA BEL {bel_id:?}"
                        ))
                    })?;
                    let &(cx, cy, ref cbit) =
                        meta.config_bits.get("SPRAM_EN").ok_or_else(|| {
                            EmitError::Failed(format!(
                                "missing SPRAM_EN config bit for SB_SPRAM256KA BEL {bel_id:?}"
                            ))
                        })?;
                    grid.set_entry_at_tile(
                        cx as usize,
                        cy as usize,
                        &format!("IpConfig.{cbit}"),
                        true,
                    )?;
                }
                "SB_HFOSC" => {
                    let meta = self.device.extra_cell_meta.get(&bel_id).ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing extra_cell metadata for SB_HFOSC BEL {bel_id:?}"
                        ))
                    })?;
                    let div = cell
                        .params
                        .get("CLKHF_DIV")
                        .map(|s| parse_packed_u32(s, "CLKHF_DIV"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    for bit_i in 0..2 {
                        let val = ((div >> bit_i) & 1) != 0;
                        let key = format!("CLKHF_DIV_{bit_i}");
                        if let Some(&(cx, cy, ref cbit)) = meta.config_bits.get(&key) {
                            grid.set_entry_at_tile(
                                cx as usize,
                                cy as usize,
                                &format!("IpConfig.{cbit}"),
                                val,
                            )?;
                        } else if val {
                            return Err(EmitError::Failed(format!(
                                "SB_HFOSC BEL {bel_id:?} missing config bit mapping for `{key}`"
                            )));
                        }
                    }
                    let trim = cell
                        .params
                        .get("TRIM_EN")
                        .map(|s| parse_packed_u32(s, "TRIM_EN"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    if let Some(&(cx, cy, ref cbit)) = meta.config_bits.get("TRIM_EN") {
                        grid.set_entry_at_tile(
                            cx as usize,
                            cy as usize,
                            &format!("IpConfig.{cbit}"),
                            (trim & 1) != 0,
                        )?;
                    } else if (trim & 1) != 0 {
                        return Err(EmitError::Failed(format!(
                            "SB_HFOSC BEL {bel_id:?} missing config bit mapping for `TRIM_EN`"
                        )));
                    }
                    let uses_clkhf = cell
                        .ports
                        .iter()
                        .any(|p| packed.netlist.interner.resolve(p.port) == "CLKHF");
                    if uses_clkhf {
                        let glb = bel
                            .pins
                            .get("CLKHF")
                            .and_then(|w| self.device.glb_wire_to_net.get(w).copied())
                            .ok_or_else(|| {
                                EmitError::Failed(format!(
                                    "SB_HFOSC BEL {bel_id:?} missing global network mapping for `CLKHF`"
                                ))
                            })?;
                        extra_bits_out.insert(lookup_padin_extra_bit(self.device, glb)?);
                    }
                }
                "SB_LFOSC" => {
                    let uses_clklf = cell
                        .ports
                        .iter()
                        .any(|p| packed.netlist.interner.resolve(p.port) == "CLKLF");
                    if uses_clklf {
                        let glb = bel
                            .pins
                            .get("CLKLF")
                            .and_then(|w| self.device.glb_wire_to_net.get(w).copied())
                            .ok_or_else(|| {
                                EmitError::Failed(format!(
                                    "SB_LFOSC BEL {bel_id:?} missing global network mapping for `CLKLF`"
                                ))
                            })?;
                        extra_bits_out.insert(lookup_padin_extra_bit(self.device, glb)?);
                    }
                }
                "SB_MAC16" => {
                    let meta = self.device.extra_cell_meta.get(&bel_id).ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing extra_cell metadata for SB_MAC16 BEL {bel_id:?}"
                        ))
                    })?;
                    const MAC16_PARAMS: &[(&str, usize)] = &[
                        ("C_REG", 1),
                        ("A_REG", 1),
                        ("B_REG", 1),
                        ("D_REG", 1),
                        ("TOP_8x8_MULT_REG", 1),
                        ("BOT_8x8_MULT_REG", 1),
                        ("PIPELINE_16x16_MULT_REG1", 1),
                        ("PIPELINE_16x16_MULT_REG2", 1),
                        ("TOPOUTPUT_SELECT", 2),
                        ("TOPADDSUB_LOWERINPUT", 2),
                        ("TOPADDSUB_UPPERINPUT", 1),
                        ("TOPADDSUB_CARRYSELECT", 2),
                        ("BOTOUTPUT_SELECT", 2),
                        ("BOTADDSUB_LOWERINPUT", 2),
                        ("BOTADDSUB_UPPERINPUT", 1),
                        ("BOTADDSUB_CARRYSELECT", 2),
                        ("MODE_8x8", 1),
                        ("A_SIGNED", 1),
                        ("B_SIGNED", 1),
                    ];
                    for &(pname, width) in MAC16_PARAMS {
                        let val = cell
                            .params
                            .get(pname)
                            .map(|s| parse_packed_u32(s, pname))
                            .transpose()
                            .map_err(|e| EmitError::Failed(e.to_string()))?
                            .unwrap_or(0);
                        for bit_i in 0..width {
                            let bit_val = ((val >> bit_i) & 1) != 0;
                            let lookup_key = if width == 1 {
                                pname.to_owned()
                            } else {
                                format!("{pname}_{bit_i}")
                            };
                            if let Some(&(cx, cy, ref cbit)) = meta.config_bits.get(&lookup_key) {
                                grid.set_entry_at_tile(
                                    cx as usize,
                                    cy as usize,
                                    &format!("IpConfig.{cbit}"),
                                    bit_val,
                                )?;
                            } else if bit_val {
                                return Err(EmitError::Failed(format!(
                                    "SB_MAC16 BEL {bel_id:?} missing config bit mapping for `{lookup_key}`"
                                )));
                            }
                        }
                    }
                    let neg_trig = cell
                        .params
                        .get("NEG_TRIGGER")
                        .map(|s| parse_packed_u32(s, "NEG_TRIGGER"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0)
                        != 0;
                    if neg_trig {
                        if let Some(&(cx, cy, ref cbit)) = meta.config_bits.get("NEG_TRIGGER") {
                            grid.set_entry_at_tile(
                                cx as usize,
                                cy as usize,
                                &format!("IpConfig.{cbit}"),
                                true,
                            )?;
                        } else {
                            // On UP5K, SB_MAC16 clock inversion is `NegClk` in the DSP2 tile (y + 2).
                            grid.set_entry(x, y + 2, TileKind::Dsp2, "NegClk", None, true)?;
                        }
                    }
                }
                "ICESTORM_PLL" => {
                    let meta = self.device.extra_cell_meta.get(&bel_id).ok_or_else(|| {
                        EmitError::Failed(format!(
                            "missing extra_cell metadata for ICESTORM_PLL BEL {bel_id:?}"
                        ))
                    })?;
                    const PLL_PARAMS: &[(&str, usize)] = &[
                        ("PLLTYPE", 3),
                        ("FEEDBACK_PATH", 3),
                        ("PLLOUT_SELECT_A", 2),
                        ("PLLOUT_SELECT_B", 2),
                        ("SHIFTREG_DIV_MODE", 2),
                        ("FDA_FEEDBACK", 4),
                        ("FDA_RELATIVE", 4),
                        ("DELAY_ADJMODE_FB", 1),
                        ("DELAY_ADJMODE_REL", 1),
                        ("DIVR", 4),
                        ("DIVF", 7),
                        ("DIVQ", 3),
                        ("FILTER_RANGE", 3),
                        ("ENABLE_ICEGATE_PORTA", 1),
                        ("ENABLE_ICEGATE_PORTB", 1),
                        ("TEST_MODE", 1),
                    ];
                    for &(pname, width) in PLL_PARAMS {
                        let val = cell
                            .params
                            .get(pname)
                            .map(|s| parse_packed_u32(s, pname))
                            .transpose()
                            .map_err(|e| EmitError::Failed(e.to_string()))?
                            .unwrap_or(0);
                        for bit_i in 0..width {
                            let bit_val = ((val >> bit_i) & 1) != 0;
                            let indexed = format!("{pname}_{bit_i}");
                            let target = meta.config_bits.get(&indexed).or_else(|| {
                                (bit_i == 0).then(|| meta.config_bits.get(pname)).flatten()
                            });
                            if let Some(&(cx, cy, ref cbit)) = target {
                                grid.set_entry_at_tile(
                                    cx as usize,
                                    cy as usize,
                                    &format!("PLL.{cbit}"),
                                    bit_val,
                                )?;
                            } else if bit_val {
                                return Err(EmitError::Failed(format!(
                                    "ICESTORM_PLL BEL {bel_id:?} missing config bit mapping for `{indexed}`"
                                )));
                            }
                        }
                    }

                    let plltype = cell
                        .params
                        .get("PLLTYPE")
                        .map(|s| parse_packed_u32(s, "PLLTYPE"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(3);
                    let icegate_a = cell
                        .params
                        .get("ENABLE_ICEGATE_PORTA")
                        .is_some_and(|v| v == "1");
                    let icegate_b = cell
                        .params
                        .get("ENABLE_ICEGATE_PORTB")
                        .is_some_and(|v| v == "1");
                    let uses_a_global = cell
                        .ports
                        .iter()
                        .any(|p| packed.netlist.interner.resolve(p.port) == "PLLOUT_A_GLOBAL");
                    let uses_b_out = cell.ports.iter().any(|p| {
                        matches!(
                            packed.netlist.interner.resolve(p.port),
                            "PLLOUT_B" | "PLLOUT_B_GLOBAL"
                        )
                    });
                    let uses_b_global = cell
                        .ports
                        .iter()
                        .any(|p| packed.netlist.interner.resolve(p.port) == "PLLOUT_B_GLOBAL");

                    if let Some((ax, ay, az)) = meta.pllout_a {
                        used_io_locs.insert((ax, ay, az));
                        grid.set_entry(
                            ax as usize,
                            ay as usize,
                            TileKind::Io,
                            &format!("IOB_{az}.PINTYPE_0"),
                            None,
                            true,
                        )?;
                        grid.set_entry(
                            ax as usize,
                            ay as usize,
                            TileKind::Io,
                            &format!("IOB_{az}.PINTYPE_1"),
                            None,
                            icegate_a,
                        )?;
                        // PAD variants (2, 4, 6) receive input clock on PLLOUT_A's pad.
                        if matches!(plltype, 2 | 4 | 6)
                            && let Some(&(ierx, iery, ierz)) = self.device.ieren.get(&(ax, ay, az))
                        {
                            let ie_val = !is_1k;
                            grid.set_entry(
                                ierx as usize,
                                iery as usize,
                                TileKind::Io,
                                &format!("IoCtrl.IE_{ierz}"),
                                None,
                                ie_val,
                            )?;
                            grid.set_entry(
                                ierx as usize,
                                iery as usize,
                                TileKind::Io,
                                &format!("IoCtrl.REN_{ierz}"),
                                None,
                                true,
                            )?;
                            if is_5k {
                                let cf_bit = if ierz == 0 {
                                    "IoCtrl.cf_bit_39"
                                } else {
                                    "IoCtrl.cf_bit_35"
                                };
                                grid.set_entry_if_present(
                                    ierx as usize,
                                    iery as usize,
                                    TileKind::Io,
                                    cf_bit,
                                    true,
                                )?;
                            }
                        }
                        if uses_a_global {
                            let &glb = self.device.gbufpin.get(&(ax, ay, az)).ok_or_else(|| {
                                EmitError::Failed(format!(
                                    "PLLOUT_A site ({ax},{ay},{az}) has no .gbufpin entry"
                                ))
                            })?;
                            extra_bits_out.insert(lookup_padin_extra_bit(self.device, glb)?);
                        }
                    }

                    if let Some((bx, by, bz)) = meta.pllout_b
                        && (uses_b_out || matches!(plltype, 4 | 6 | 7))
                    {
                        used_io_locs.insert((bx, by, bz));
                        grid.set_entry(
                            bx as usize,
                            by as usize,
                            TileKind::Io,
                            &format!("IOB_{bz}.PINTYPE_0"),
                            None,
                            true,
                        )?;
                        grid.set_entry(
                            bx as usize,
                            by as usize,
                            TileKind::Io,
                            &format!("IOB_{bz}.PINTYPE_1"),
                            None,
                            icegate_b,
                        )?;
                        if uses_b_global {
                            let &glb = self.device.gbufpin.get(&(bx, by, bz)).ok_or_else(|| {
                                EmitError::Failed(format!(
                                    "PLLOUT_B site ({bx},{by},{bz}) has no .gbufpin entry"
                                ))
                            })?;
                            extra_bits_out.insert(lookup_padin_extra_bit(self.device, glb)?);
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

        // Unused RAM tiles: PowerUp is 1 on 1K (active-low), 0 on 8K/5K.
        for y in 0..h {
            for x in 0..w {
                if self.device.tiles[y * w + x] == TileKind::RamB
                    && !used_ram_coords.contains(&(x as u16, y as u16))
                {
                    grid.set_entry_if_present(x, y, TileKind::RamB, "RamConfig.PowerUp", is_1k)?;
                }
            }
        }

        // Unused pads: IE = 0 (or 1 on 1K), REN = 0, and on UP5K disable 100k pull-up (`cf_bit_35/39 = 1`).
        for (&(iox, ioy, ioz), &(ierx, iery, ierz)) in &self.device.ieren {
            if !used_io_locs.contains(&(iox, ioy, ioz)) {
                grid.set_entry(
                    ierx as usize,
                    iery as usize,
                    TileKind::Io,
                    &format!("IoCtrl.IE_{ierz}"),
                    None,
                    is_1k,
                )?;
                grid.set_entry(
                    ierx as usize,
                    iery as usize,
                    TileKind::Io,
                    &format!("IoCtrl.REN_{ierz}"),
                    None,
                    false,
                )?;
                if is_5k {
                    let cf_bit = if ierz == 0 {
                        "IoCtrl.cf_bit_39"
                    } else {
                        "IoCtrl.cf_bit_35"
                    };
                    grid.set_entry_if_present(
                        ierx as usize,
                        iery as usize,
                        TileKind::Io,
                        cf_bit,
                        true,
                    )?;
                }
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
                    grid.write_bit(x, y, cb, val, &ctx)?;
                }
            }
        }

        // 4. Serialize to IceStorm `.asc` format deterministically.
        let mut out = String::with_capacity(256 * 1024);
        writeln!(out, ".comment generated by siloom").unwrap();
        writeln!(out, ".device {}", self.device.device_code).unwrap();
        for (y, grid_row) in grid.cells.iter().enumerate() {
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

        ram_data_out.sort_by_key(|&((rx, ry), _)| (ry, rx));
        for ((rx, ry), rows) in &ram_data_out {
            writeln!(out, ".ram_data {rx} {ry}").unwrap();
            for row in rows {
                writeln!(out, "{row}").unwrap();
            }
        }

        for (bank, ax, ay) in extra_bits_out {
            writeln!(out, ".extra_bit {bank} {ax} {ay}").unwrap();
        }

        Ok(out)
    }
}
