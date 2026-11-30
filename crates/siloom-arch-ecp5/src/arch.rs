//! Lattice ECP5 `Arch` legality, speed-grade timing tables, and technology library.

use crate::device::{Ecp5Db, Ecp5Error, SpeedGrade};
use rkyv::{Archive, Deserialize as RkyvDeserialize, Serialize as RkyvSerialize};
use rustc_hash::FxHashMap;
use serde::Deserialize;
use siloom_ir::{CellId, NetId, Netlist, Signal};
use siloom_physdb::{
    Arch, BelId, DelayPair, DelayPs, DeviceView, PackedDesign, TileBelIndex, TileCoord,
};
use std::collections::{BTreeMap, BTreeSet};

/// Picosecond `(min, max)` timing delay pair with `rkyv` support.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Archive, RkyvSerialize, RkyvDeserialize)]
pub struct TimingPair {
    pub min_ps: i32,
    pub max_ps: i32,
}

impl TimingPair {
    pub const fn new(min_ps: i32, max_ps: i32) -> Self {
        Self { min_ps, max_ps }
    }

    pub const fn to_delay_pair(self) -> DelayPair {
        DelayPair {
            min: DelayPs(self.min_ps),
            max: DelayPs(self.max_ps),
        }
    }
}

/// ECP5 speed-grade cell timing table (derived from Project Trellis `ECP5/timing/speed_*/cells.json`).
#[derive(Debug, Clone, PartialEq, Eq, Archive, RkyvSerialize, RkyvDeserialize)]
pub struct Ecp5Timing {
    pub lut_a_to_f: TimingPair,
    pub ff_clk_to_q: TimingPair,
    pub ccu2_a_to_fco: TimingPair,
    pub ccu2_fci_to_fco: TimingPair,
    pub ccu2_fci_to_f0: TimingPair,
    pub ccu2_fci_to_f1: TimingPair,
    pub ccu2_a_to_f1: TimingPair,
    pub pio_in: TimingPair,
    pub pio_out: TimingPair,
    pub dcca: TimingPair,
    pub bram_clk_to_do: TimingPair,
    pub dsp_comb: TimingPair,
    pub ff_setup_di_ps: i32,
    pub ff_setup_m_ps: i32,
    pub ff_setup_ce_ps: i32,
    pub ff_setup_lsr_ps: i32,
}

impl Ecp5Timing {
    /// Timing table for ECP5 speed grade `-6`.
    pub const fn speed6() -> Self {
        Self {
            lut_a_to_f: TimingPair::new(200, 236),
            ff_clk_to_q: TimingPair::new(430, 525),
            ccu2_a_to_fco: TimingPair::new(175, 447),
            ccu2_fci_to_fco: TimingPair::new(62, 71),
            ccu2_fci_to_f0: TimingPair::new(244, 443),
            ccu2_fci_to_f1: TimingPair::new(357, 474),
            ccu2_a_to_f1: TimingPair::new(591, 714),
            pio_in: TimingPair::new(452, 475),
            pio_out: TimingPair::new(1400, 1850),
            dcca: TimingPair::new(90, 110),
            bram_clk_to_do: TimingPair::new(4800, 5830),
            dsp_comb: TimingPair::new(2200, 2900),
            ff_setup_di_ps: 120,
            ff_setup_m_ps: 150,
            ff_setup_ce_ps: 180,
            ff_setup_lsr_ps: 424,
        }
    }

    /// Timing table for ECP5 speed grade `-7`.
    pub const fn speed7() -> Self {
        Self {
            lut_a_to_f: TimingPair::new(176, 208),
            ff_clk_to_q: TimingPair::new(379, 460),
            ccu2_a_to_fco: TimingPair::new(160, 401),
            ccu2_fci_to_fco: TimingPair::new(56, 63),
            ccu2_fci_to_f0: TimingPair::new(211, 385),
            ccu2_fci_to_f1: TimingPair::new(310, 412),
            ccu2_a_to_f1: TimingPair::new(515, 622),
            pio_in: TimingPair::new(398, 418),
            pio_out: TimingPair::new(1240, 1630),
            dcca: TimingPair::new(80, 96),
            bram_clk_to_do: TimingPair::new(4200, 5100),
            dsp_comb: TimingPair::new(1920, 2540),
            ff_setup_di_ps: 105,
            ff_setup_m_ps: 132,
            ff_setup_ce_ps: 158,
            ff_setup_lsr_ps: 356,
        }
    }

    /// Timing table for ECP5 speed grade `-8`.
    pub const fn speed8() -> Self {
        Self {
            lut_a_to_f: TimingPair::new(153, 180),
            ff_clk_to_q: TimingPair::new(329, 395),
            ccu2_a_to_fco: TimingPair::new(144, 355),
            ccu2_fci_to_fco: TimingPair::new(50, 56),
            ccu2_fci_to_f0: TimingPair::new(179, 328),
            ccu2_fci_to_f1: TimingPair::new(265, 352),
            ccu2_a_to_f1: TimingPair::new(440, 530),
            pio_in: TimingPair::new(345, 362),
            pio_out: TimingPair::new(1080, 1420),
            dcca: TimingPair::new(70, 84),
            bram_clk_to_do: TimingPair::new(3650, 4420),
            dsp_comb: TimingPair::new(1660, 2200),
            ff_setup_di_ps: 90,
            ff_setup_m_ps: 114,
            ff_setup_ce_ps: 136,
            ff_setup_lsr_ps: 287,
        }
    }

    pub const fn for_speed_grade(grade: SpeedGrade) -> Self {
        match grade {
            SpeedGrade::Grade6 => Self::speed6(),
            SpeedGrade::Grade7 => Self::speed7(),
            SpeedGrade::Grade8 => Self::speed8(),
        }
    }

    /// Overlay cell delays from a Project Trellis `cells.json` file onto a base speed-grade table.
    ///
    /// Supports both the upstream Project Trellis top-level format
    /// (`{ "SLOGICB": [ { "type": "IOPATH", "from_pin": "A0", "to_pin": "F0", "rising": [min, typ, max] }, ... ] }`)
    /// and a `{ "celltypes": { "SLOGICB": { "iopin_paths": [...] } } }` wrapper.
    pub fn from_cells_json(base: SpeedGrade, src: &str) -> Result<Self, Ecp5Error> {
        #[derive(Deserialize)]
        struct IoPath {
            #[serde(rename = "type", default)]
            kind: Option<String>,
            #[serde(default)]
            from_pin: String,
            #[serde(default)]
            to_pin: String,
            #[serde(default)]
            rising: [i32; 3],
        }
        #[derive(Deserialize)]
        struct WrappedCellType {
            #[serde(default)]
            iopin_paths: Vec<IoPath>,
        }
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum CellsJson {
            Wrapped {
                celltypes: BTreeMap<String, WrappedCellType>,
            },
            Trellis(BTreeMap<String, Vec<IoPath>>),
        }

        let parsed: CellsJson = serde_json::from_str(src).map_err(|e| Ecp5Error::DbParse {
            file: "cells.json",
            msg: e.to_string(),
        })?;
        let mut timing = Self::for_speed_grade(base);
        let mut applied = 0usize;

        let mut apply_paths = |cell_name: &str, paths: &[IoPath]| {
            for p in paths {
                if let Some(ref k) = p.kind
                    && !k.eq_ignore_ascii_case("IOPATH")
                {
                    continue;
                }
                if p.rising[2] <= 0 {
                    continue;
                }
                match (cell_name, p.from_pin.as_str(), p.to_pin.as_str()) {
                    ("SLOGICB", "A0", "F0") => {
                        timing.lut_a_to_f = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    ("SLOGICB", "CLK", "Q0") => {
                        timing.ff_clk_to_q = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    ("SCCU2C", "A0", "FCO") => {
                        timing.ccu2_a_to_fco = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    ("SCCU2C", "FCI", "FCO") => {
                        timing.ccu2_fci_to_fco = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    ("SCCU2C", "FCI", "F0") => {
                        timing.ccu2_fci_to_f0 = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    ("SCCU2C", "FCI", "F1") => {
                        timing.ccu2_fci_to_f1 = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    ("SCCU2C", "A0", "F1") => {
                        timing.ccu2_a_to_f1 = TimingPair::new(p.rising[0], p.rising[2]);
                        applied += 1;
                    }
                    _ => {}
                }
            }
        };

        match &parsed {
            CellsJson::Wrapped { celltypes } => {
                for (name, ct) in celltypes {
                    apply_paths(name, &ct.iopin_paths);
                }
            }
            CellsJson::Trellis(map) => {
                for (name, paths) in map {
                    apply_paths(name, paths);
                }
            }
        }

        if applied == 0 {
            return Err(Ecp5Error::DbParse {
                file: "cells.json",
                msg: "no recognized ECP5 IOPATH timing records found".into(),
            });
        }
        Ok(timing)
    }
}

/// Technology library descriptor for Lattice ECP5 (`LUT4` + `TRELLIS_FF`)
/// so `siloom-synth` stays architecture-agnostic.
pub fn ecp5_tech_library() -> siloom_synth::TechLibrary {
    let mut lib = siloom_synth::TechLibrary::generic();
    lib.flops.push(siloom_synth::FlopSchema {
        kind_prefix: "TRELLIS_FF",
        suffixes: &[""],
        allow_neg_prefix: false,
        clk_port: "CLK",
    });
    lib
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct SliceControlSet {
    clk: Option<NetId>,
    clkmux: String,
    ce: Option<NetId>,
    cemux: String,
    lsr: Option<NetId>,
    lsrmux: String,
    srmode: String,
    gsr: String,
}

fn cell_port_net(netlist: &Netlist, cell: &siloom_ir::Cell, port: &str) -> Option<NetId> {
    cell.ports.iter().find_map(|p| {
        if netlist.interner.resolve(p.port) == port {
            match p.signal {
                Signal::Net(n) => Some(n),
                Signal::Const(_) => None,
            }
        } else {
            None
        }
    })
}

fn ff_control_set(netlist: &Netlist, cell: &siloom_ir::Cell) -> SliceControlSet {
    SliceControlSet {
        clk: cell_port_net(netlist, cell, "CLK"),
        clkmux: cell
            .params
            .get("CLKMUX")
            .cloned()
            .unwrap_or_else(|| "CLK".into()),
        ce: cell_port_net(netlist, cell, "CE"),
        cemux: cell
            .params
            .get("CEMUX")
            .cloned()
            .unwrap_or_else(|| "1".into()),
        lsr: cell_port_net(netlist, cell, "LSR"),
        lsrmux: cell
            .params
            .get("LSRMUX")
            .cloned()
            .unwrap_or_else(|| "LSR".into()),
        srmode: cell
            .params
            .get("SRMODE")
            .cloned()
            .unwrap_or_else(|| "LSR_OVER_CE".into()),
        gsr: cell
            .params
            .get("GSR")
            .cloned()
            .unwrap_or_else(|| "DISABLED".into()),
    }
}

/// Shared single-tile legality validator used by full `check_placement_legality`,
/// O(1) incremental `check_move_legality`, and `Ecp5Emitter`.
pub(crate) fn check_ecp5_tile_legality(
    netlist: &Netlist,
    coord: TileCoord,
    occupants: &[(CellId, u16)],
    strict_tile_ctrl: bool,
) -> Result<(), String> {
    let mut slice_ctrl: [Option<SliceControlSet>; 4] = [None, None, None, None];
    let mut slice_has_ccu = [false; 4];
    let mut slice_has_comb = [false; 4];
    let mut comb_by_lc: [Option<CellId>; 8] = [None; 8];
    let mut ccu_by_slice: [Option<CellId>; 4] = [None; 4];
    let mut ff_by_lc: [Option<CellId>; 8] = [None; 8];

    for &(cid, z) in occupants {
        let cell = &netlist.cells[cid.0 as usize];
        let kind = netlist.interner.resolve(cell.kind);
        match kind {
            "TRELLIS_COMB" => {
                let lc = (z / 4) as usize;
                let s = lc / 2;
                if lc < 8 {
                    slice_has_comb[s] = true;
                    comb_by_lc[lc] = Some(cid);
                }
            }
            "CCU2C" => {
                let s = (z / 8) as usize;
                if s < 4 {
                    slice_has_ccu[s] = true;
                    ccu_by_slice[s] = Some(cid);
                }
            }
            "TRELLIS_FF" => {
                let lc = (z / 4) as usize;
                let s = lc / 2;
                if lc < 8 {
                    ff_by_lc[lc] = Some(cid);
                    let ctrl = ff_control_set(netlist, cell);
                    if let Some(prev) = &slice_ctrl[s] {
                        if prev != &ctrl {
                            return Err(format!(
                                "PLC2 tile ({},{}) slice {} has incompatible FF control sets: {:?} vs {:?}",
                                coord.x,
                                coord.y,
                                (b'A' + s as u8) as char,
                                prev,
                                ctrl
                            ));
                        }
                    } else {
                        slice_ctrl[s] = Some(ctrl);
                    }
                }
            }
            _ => {}
        }
    }

    // 1. CCU2C at slice `s` excludes both TRELLIS_COMBs in slice `s`.
    for s in 0..4 {
        if slice_has_ccu[s] && slice_has_comb[s] {
            return Err(format!(
                "PLC2 tile ({},{}) slice {} cannot contain both CCU2C and TRELLIS_COMB",
                coord.x,
                coord.y,
                (b'A' + s as u8) as char
            ));
        }
    }

    // 2. FF DI/M local pairing constraints (ECP5 hardware: SD=1 selects local DI, SD=0 selects fabric M).
    for lc in 0..8 {
        let Some(ff_cid) = ff_by_lc[lc] else {
            continue;
        };
        let ff_cell = &netlist.cells[ff_cid.0 as usize];
        let sd = ff_cell.params.get("SD").map(String::as_str).unwrap_or("0");
        if sd == "1"
            && let Some(di_net) = cell_port_net(netlist, ff_cell, "DI")
        {
            let s = lc / 2;
            let l = lc % 2;
            let expected_driver = if let Some(comb_cid) = comb_by_lc[lc] {
                cell_port_net(netlist, &netlist.cells[comb_cid.0 as usize], "F")
            } else if let Some(ccu_cid) = ccu_by_slice[s] {
                let sum_port = if l == 0 { "S0" } else { "S1" };
                cell_port_net(netlist, &netlist.cells[ccu_cid.0 as usize], sum_port)
            } else {
                None
            };
            if expected_driver != Some(di_net) {
                return Err(format!(
                    "PLC2 tile ({},{}) LC {lc}: FF `{}` uses DI (SD=1) but is not paired with driving COMB/CCU2C output",
                    coord.x, coord.y, ff_cell.hier_name
                ));
            }
        } else if sd == "0"
            && let Some(ff_m) = cell_port_net(netlist, ff_cell, "M")
            && let Some(comb_cid) = comb_by_lc[lc]
            && let Some(comb_m) = cell_port_net(netlist, &netlist.cells[comb_cid.0 as usize], "M")
            && ff_m != comb_m
        {
            return Err(format!(
                "PLC2 tile ({},{}) LC {lc}: FF and COMB share M wire with different nets",
                coord.x, coord.y
            ));
        }
    }

    // 3. Tile-level clock and LSR line limits (2 hardware lines per PLC2, or 1 in strict mode).
    let max_lines = if strict_tile_ctrl { 1 } else { 2 };
    let mut tile_clks: BTreeSet<(NetId, String)> = BTreeSet::new();
    let mut clk_polarity: FxHashMap<NetId, String> = FxHashMap::default();
    let mut tile_lsrs: BTreeSet<(NetId, String, String)> = BTreeSet::new();
    let mut lsr_mode: FxHashMap<NetId, (String, String)> = FxHashMap::default();

    for ctrl in slice_ctrl.iter().flatten() {
        if let Some(clk_net) = ctrl.clk {
            if let Some(prev_pol) = clk_polarity.get(&clk_net)
                && prev_pol != &ctrl.clkmux
            {
                return Err(format!(
                    "PLC2 tile ({},{}) uses clock net {clk_net:?} with conflicting CLKMUX (`{prev_pol}` vs `{}`)",
                    coord.x, coord.y, ctrl.clkmux
                ));
            }
            clk_polarity.insert(clk_net, ctrl.clkmux.clone());
            tile_clks.insert((clk_net, ctrl.clkmux.clone()));
        }
        if let Some(lsr_net) = ctrl.lsr {
            if let Some(prev) = lsr_mode.get(&lsr_net)
                && (prev.0 != ctrl.lsrmux || prev.1 != ctrl.srmode)
            {
                return Err(format!(
                    "PLC2 tile ({},{}) uses LSR net {lsr_net:?} with conflicting LSRMUX/SRMODE",
                    coord.x, coord.y
                ));
            }
            lsr_mode.insert(lsr_net, (ctrl.lsrmux.clone(), ctrl.srmode.clone()));
            tile_lsrs.insert((lsr_net, ctrl.lsrmux.clone(), ctrl.srmode.clone()));
        }
    }

    if tile_clks.len() > max_lines {
        return Err(format!(
            "PLC2 tile ({},{}) exceeds maximum {max_lines} distinct clock lines (got {})",
            coord.x,
            coord.y,
            tile_clks.len()
        ));
    }
    if tile_lsrs.len() > max_lines {
        return Err(format!(
            "PLC2 tile ({},{}) exceeds maximum {max_lines} distinct LSR lines (got {})",
            coord.x,
            coord.y,
            tile_lsrs.len()
        ));
    }

    Ok(())
}

/// Lattice ECP5 architecture implementation for Siloom's placer, router, STA, and archcheck.
#[derive(Debug, Clone)]
pub struct Ecp5Arch {
    pub timing: Ecp5Timing,
    /// When `true` (default, matching nextpnr's conservative ECP5 policy), restrict
    /// each PLC2 tile to at most 1 distinct CLK and 1 distinct LSR line.
    /// Set to `false` via [`Self::with_strict_tile_ctrl`] to allow the 2 hardware lines per tile.
    pub strict_tile_ctrl: bool,
    carry_next: Option<FxHashMap<BelId, BelId>>,
}

impl Default for Ecp5Arch {
    fn default() -> Self {
        Self {
            timing: Ecp5Timing::speed6(),
            strict_tile_ctrl: true,
            carry_next: None,
        }
    }
}

impl Ecp5Arch {
    pub fn from_device(dev: &dyn Ecp5Db) -> Self {
        let mut carry_next = FxHashMap::default();
        for i in 0..dev.num_bels() {
            let b = BelId(i as u32);
            if let Some(nxt) = dev.carry_next(b) {
                carry_next.insert(b, nxt);
            }
        }
        Self {
            timing: dev.timing().clone(),
            strict_tile_ctrl: true,
            carry_next: Some(carry_next),
        }
    }

    pub fn with_strict_tile_ctrl(mut self, strict: bool) -> Self {
        self.strict_tile_ctrl = strict;
        self
    }

    fn is_legal_carry_edge(
        &self,
        db: &dyn DeviceView,
        drv_bel: BelId,
        dst_bel: BelId,
    ) -> Result<bool, String> {
        if let Some(ref map) = self.carry_next {
            return Ok(map.get(&drv_bel).copied() == Some(dst_bel));
        }
        let drv_coord = db
            .bel_coord(drv_bel)
            .ok_or_else(|| format!("out-of-range BEL {drv_bel:?}"))?;
        let drv_z = db
            .bel_z(drv_bel)
            .ok_or_else(|| format!("out-of-range BEL {drv_bel:?}"))?;
        let dst_coord = db
            .bel_coord(dst_bel)
            .ok_or_else(|| format!("out-of-range BEL {dst_bel:?}"))?;
        let dst_z = db
            .bel_z(dst_bel)
            .ok_or_else(|| format!("out-of-range BEL {dst_bel:?}"))?;
        let drv_slice = drv_z / 8;
        let dst_slice = dst_z / 8;
        Ok(if drv_slice < 3 {
            dst_coord == drv_coord && dst_slice == drv_slice + 1
        } else {
            dst_coord.x == drv_coord.x + 1 && dst_coord.y == drv_coord.y && dst_slice == 0
        })
    }
}

impl Arch for Ecp5Arch {
    fn name(&self) -> &str {
        "ecp5"
    }

    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        match kind {
            "TRELLIS_FF" | "TRELLIS_IO" | "DP16KD" | "EHXPLLL" => true,
            "MULT18X18D" => cell
                .params
                .iter()
                .any(|(k, v)| k.starts_with("REG_") && v != "NONE"),
            _ => false,
        }
    }

    fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "TRELLIS_IO"
    }

    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(
            port,
            "CLK" | "CLKA" | "CLKB" | "CLK0" | "CLK1" | "CLK2" | "CLK3" | "CLKI" | "CLKFB"
        )
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        match cell_kind {
            "DCCA" => Some(("CLKI", "CLKO")),
            "TRELLIS_IO" => Some(("B", "O")),
            _ => None,
        }
    }

    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        if cell_kind != "EHXPLLL" {
            return Vec::new();
        }
        let fb = params
            .get("FEEDBK_PATH")
            .map(String::as_str)
            .unwrap_or("CLKOP");
        if !matches!(fb, "CLKOP" | "INT_OP") {
            return Vec::new();
        }
        let parse_pos = |k: &str, default: u64| -> Option<u64> {
            match params.get(k) {
                Some(s) => s.trim().parse::<u64>().ok().filter(|&v| v > 0),
                None => Some(default),
            }
        };
        let Some(clki_div) = parse_pos("CLKI_DIV", 1) else {
            return Vec::new();
        };
        let Some(clkfb_div) = parse_pos("CLKFB_DIV", 1) else {
            return Vec::new();
        };
        let Some(clkop_div) = parse_pos("CLKOP_DIV", 1) else {
            return Vec::new();
        };

        let mut out = vec![("CLKI", "CLKOP", clkfb_div, clki_div)];
        for (en_key, div_key, port) in [
            ("CLKOS_ENABLE", "CLKOS_DIV", "CLKOS"),
            ("CLKOS2_ENABLE", "CLKOS2_DIV", "CLKOS2"),
            ("CLKOS3_ENABLE", "CLKOS3_DIV", "CLKOS3"),
        ] {
            if params.get(en_key).is_some_and(|v| v == "ENABLED")
                && let Some(d) = parse_pos(div_key, 1)
                && let (Some(mul), Some(den)) =
                    (clkfb_div.checked_mul(clkop_div), clki_div.checked_mul(d))
            {
                out.push(("CLKI", port, mul, den));
            }
        }
        out
    }

    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        match cell_kind {
            "TRELLIS_COMB" => self.timing.lut_a_to_f.to_delay_pair(),
            "TRELLIS_FF" => self.timing.ff_clk_to_q.to_delay_pair(),
            "CCU2C" => match (in_port, out_port) {
                ("CIN", "COUT") => self.timing.ccu2_fci_to_fco.to_delay_pair(),
                ("CIN", "S0") => self.timing.ccu2_fci_to_f0.to_delay_pair(),
                ("CIN", "S1") => self.timing.ccu2_fci_to_f1.to_delay_pair(),
                (_, "COUT") => self.timing.ccu2_a_to_fco.to_delay_pair(),
                (_, "S1") => self.timing.ccu2_a_to_f1.to_delay_pair(),
                _ => self.timing.lut_a_to_f.to_delay_pair(),
            },
            "TRELLIS_IO" => {
                if out_port == "O" {
                    self.timing.pio_in.to_delay_pair()
                } else {
                    self.timing.pio_out.to_delay_pair()
                }
            }
            "DCCA" => self.timing.dcca.to_delay_pair(),
            "DP16KD" => self.timing.bram_clk_to_do.to_delay_pair(),
            "MULT18X18D" => self.timing.dsp_comb.to_delay_pair(),
            "EHXPLLL" => DelayPair::uniform(0),
            _ => self.timing.lut_a_to_f.to_delay_pair(),
        }
    }

    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        match (cell_kind, port) {
            ("TRELLIS_FF", "DI") => DelayPs(self.timing.ff_setup_di_ps),
            ("TRELLIS_FF", "M") => DelayPs(self.timing.ff_setup_m_ps),
            ("TRELLIS_FF", "CE") => DelayPs(self.timing.ff_setup_ce_ps),
            ("TRELLIS_FF", "LSR") => DelayPs(self.timing.ff_setup_lsr_ps),
            ("DP16KD", _) => DelayPs(350),
            _ => DelayPs(0),
        }
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        bel_kind == cell_kind
    }

    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let netlist = &packed.netlist;
        let mut by_tile: FxHashMap<TileCoord, Vec<(CellId, u16)>> = FxHashMap::default();
        let mut ccu_cout_driver: FxHashMap<NetId, (CellId, BelId)> = FxHashMap::default();

        for (&cid, &bid) in cell_to_bel {
            let coord = db
                .bel_coord(bid)
                .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
            let z = db
                .bel_z(bid)
                .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
            by_tile.entry(coord).or_default().push((cid, z));

            let cell = &netlist.cells[cid.0 as usize];
            if netlist.interner.resolve(cell.kind) == "CCU2C"
                && let Some(cout) = cell_port_net(netlist, cell, "COUT")
            {
                ccu_cout_driver.insert(cout, (cid, bid));
            }
        }

        for (&coord, occupants) in &by_tile {
            check_ecp5_tile_legality(netlist, coord, occupants, self.strict_tile_ctrl)?;
        }

        // Verify dedicated CCU2C carry adjacency using the device's carry_next edges.
        for (&cid, &bid) in cell_to_bel {
            let cell = &netlist.cells[cid.0 as usize];
            if netlist.interner.resolve(cell.kind) != "CCU2C" {
                continue;
            }
            if let Some(cin) = cell_port_net(netlist, cell, "CIN")
                && let Some(&(drv_cid, drv_bel)) = ccu_cout_driver.get(&cin)
                && !self.is_legal_carry_edge(db, drv_bel, bid)?
            {
                return Err(format!(
                    "CCU2C carry chain broken between {drv_cid:?} ({drv_bel:?}) and {cid:?} ({bid:?})"
                ));
            }
        }

        Ok(())
    }

    fn check_move_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &[Option<BelId>],
        bel_to_cell: &[Option<CellId>],
        tile_bels: &TileBelIndex,
        moved: &[CellId],
    ) -> Result<(), String> {
        let netlist = &packed.netlist;
        let mut checked_tiles: Vec<TileCoord> = Vec::with_capacity(moved.len());
        let mut occupants: Vec<(CellId, u16)> = Vec::with_capacity(24);

        for &cid in moved {
            let Some(bid) = cell_to_bel.get(cid.0 as usize).copied().flatten() else {
                continue;
            };
            let coord = db
                .bel_coord(bid)
                .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
            if !checked_tiles.contains(&coord) {
                checked_tiles.push(coord);
                occupants.clear();
                for &tb in tile_bels.tile_bels(coord.x, coord.y) {
                    if let Some(occ_cid) = bel_to_cell.get(tb.0 as usize).copied().flatten() {
                        let z = db
                            .bel_z(tb)
                            .ok_or_else(|| format!("out-of-range BEL {tb:?}"))?;
                        occupants.push((occ_cid, z));
                    }
                }
                check_ecp5_tile_legality(netlist, coord, &occupants, self.strict_tile_ctrl)?;
            }

            // Validate carry edges incident to any moved CCU2C cell.
            let cell = &netlist.cells[cid.0 as usize];
            if netlist.interner.resolve(cell.kind) == "CCU2C" {
                if let Some(cin) = cell_port_net(netlist, cell, "CIN")
                    && let Some(drv_pin) = &netlist.nets[cin.0 as usize].driver
                    && netlist
                        .interner
                        .resolve(netlist.cells[drv_pin.cell.0 as usize].kind)
                        == "CCU2C"
                    && let Some(drv_bel) =
                        cell_to_bel.get(drv_pin.cell.0 as usize).copied().flatten()
                    && !self.is_legal_carry_edge(db, drv_bel, bid)?
                {
                    return Err(format!(
                        "CCU2C carry chain broken between {:?} ({drv_bel:?}) and {cid:?} ({bid:?})",
                        drv_pin.cell
                    ));
                }
                if let Some(cout) = cell_port_net(netlist, cell, "COUT") {
                    for u in &netlist.nets[cout.0 as usize].users {
                        if netlist
                            .interner
                            .resolve(netlist.cells[u.cell.0 as usize].kind)
                            == "CCU2C"
                            && netlist.interner.resolve(u.port) == "CIN"
                            && let Some(dst_bel) =
                                cell_to_bel.get(u.cell.0 as usize).copied().flatten()
                            && !self.is_legal_carry_edge(db, bid, dst_bel)?
                        {
                            return Err(format!(
                                "CCU2C carry chain broken between {cid:?} ({bid:?}) and {:?} ({dst_bel:?})",
                                u.cell
                            ));
                        }
                    }
                }
            }
        }
        Ok(())
    }
}
