//! Lattice iCE40 `Arch` legality, timing, and technology library definitions.

use crate::device::Ice40Device;
use crate::timing::{Ice40SpeedGrade, Ice40Timing};
use rustc_hash::FxHashMap;
use siloom_ir::{Cell, CellId, NetId, Netlist, Signal, param};
use siloom_physdb::{Arch, BelId, DelayPair, DelayPs, DeviceView, PackedDesign, TileCoord, WireId};
use std::collections::BTreeMap;

/// Delay [`Arch::cell_delay`] assumes for a cell kind the iCE40 timing model
/// does not know ([`Arch::timing_arc`] returns `None`).
const UNMODELED_KIND_DELAY: DelayPair = DelayPair::uniform(400);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TileControlSet {
    clk: Option<NetId>,
    cen: Option<NetId>,
    sr: Option<NetId>,
    neg_clk: bool,
}

/// Control set an `ICESTORM_LC` imposes on its logic tile, or `None` when its
/// flip-flop is unused.
fn lc_control_set(netlist: &Netlist, cell: &Cell) -> Option<TileControlSet> {
    if !cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1") {
        return None;
    }
    let (mut clk, mut cen, mut sr) = (None, None, None);
    for p in &cell.ports {
        if let Signal::Net(nid) = p.signal {
            match netlist.interner.resolve(p.port) {
                "CLK" => clk = Some(nid),
                "CEN" => cen = Some(nid),
                "SR" => sr = Some(nid),
                _ => {}
            }
        }
    }
    Some(TileControlSet {
        clk,
        cen,
        sr,
        neg_clk: cell.params.get("NEG_CLK").is_some_and(|v| v == "1"),
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct IoTileControlSet {
    inclk: Option<NetId>,
    outclk: Option<NetId>,
    cen: Option<NetId>,
    neg_trigger: bool,
}

/// Technology library descriptor for Lattice iCE40 primitives (`SB_LUT4`,
/// `SB_DFF*`, `SB_CARRY`) so `siloom-synth` stays architecture-agnostic.
pub fn ice40_tech_library() -> siloom_synth::TechLibrary {
    let mut lib = siloom_synth::TechLibrary::generic();
    lib.luts.push(siloom_synth::LutSpec {
        kind: "SB_LUT4",
        arity: 4,
        output_port: "O",
        init_param: "LUT_INIT",
        family: "sb_lut4",
    });
    lib.luts.push(siloom_synth::LutSpec {
        kind: "ICESTORM_LC",
        arity: 4,
        output_port: "O",
        init_param: "LUT_INIT",
        family: "icestorm_lc",
    });
    lib.flops.push(siloom_synth::FlopSchema {
        kind_prefix: "SB_DFF",
        suffixes: &["", "E", "R", "S", "SR", "SS", "ER", "ES", "ESR", "ESS"],
        allow_neg_prefix: true,
        clk_port: "C",
    });
    lib.comb_cells.push(siloom_synth::CombCellSpec {
        kind: "SB_CARRY",
        inputs: &["I0", "I1", "CI"],
        output: "CO",
        table: 0xe8,
    });
    // LUT mapping keeps carry cells and hard macros. Check their identity,
    // parameters and every input at the equivalence boundary.
    lib.boxes.push("ALU");
    lib.boxes.extend(
        crate::ice40_primitive_stub_list()
            .iter()
            .map(|&(kind, _)| kind),
    );
    lib
}

/// Lattice iCE40 architecture implementation parameterized by silicon speed grade.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ice40Arch {
    pub speed: Ice40SpeedGrade,
}

impl Ice40Arch {
    /// Timing arc delay: `Ok` when the arc is listed (possibly as an estimate),
    /// otherwise `Err` with the fallback [`Arch::cell_delay`] has always used.
    ///
    /// Timing analysis and the placer query every connected input against
    /// each output, so arcs without a physical path (e.g. LC `I0 -> COUT`)
    /// are listed with the value they have always had.
    fn arc_delay(
        &self,
        cell_kind: &str,
        in_port: &str,
        out_port: &str,
    ) -> Result<DelayPair, DelayPair> {
        let t = self.timing();
        let p = Ice40Timing::pair;
        Ok(match cell_kind {
            "ICESTORM_LC" if in_port == "CLK" => p(t.lc_clk_to_q),
            "ICESTORM_LC" if out_port == "COUT" => match in_port {
                "I1" => p(t.lc_i1_to_cout),
                "I2" => p(t.lc_i2_to_cout),
                // In carry mode `I3` is fed from the carry-in.
                "CIN" | "I3" => p(t.lc_cin_to_cout),
                // No physical `I0 -> COUT` path, but a fused carry LUT can use `I0`.
                "I0" => p(t.lc_cin_to_cout),
                _ => return Err(p(t.lc_cin_to_cout)),
            },
            "ICESTORM_LC" if out_port == "LO" => match in_port {
                "I0" => p(t.lc_in_to_lo[0]),
                "I1" => p(t.lc_in_to_lo[1]),
                "I2" => p(t.lc_in_to_lo[2]),
                // `CIN` reaches the LUT through `I3`.
                "I3" | "CIN" => p(t.lc_in_to_lo[3]),
                _ => return Err(p(t.lc_in_to_lo[3])),
            },
            "ICESTORM_LC" => {
                let d = match in_port {
                    "I0" => p(t.lc_in_to_o[0]),
                    "I1" => p(t.lc_in_to_o[1]),
                    "I2" => p(t.lc_in_to_o[2]),
                    "I3" | "CIN" => p(t.lc_in_to_o[3]),
                    _ => return Err(p(t.lc_in_to_o[3])),
                };
                if out_port != "O" {
                    return Err(d);
                }
                d
            }
            "SB_IO" => match (in_port, out_port) {
                (_, "D_IN_0" | "D_IN_1") => p(t.io_in),
                ("OUTPUT_ENABLE", _) => p(t.io_oe),
                ("D_OUT_0" | "D_OUT_1", _) => p(t.io_out),
                // Registered/latched IO controls: not characterized, estimated
                // with the output path delay.
                ("CLOCK_ENABLE" | "LATCH_INPUT_VALUE" | "INPUT_CLK" | "OUTPUT_CLK", _) => {
                    p(t.io_out)
                }
                _ => return Err(p(t.io_out)),
            },
            "SB_GB" | "SB_GB_IO" => p(t.gb_delay),
            "ICESTORM_RAM" => p(t.ram_clk_to_rdata),
            "SB_SPRAM256KA" => p(t.spram_clk_to_out),
            "SB_MAC16" if in_port == "CLK" => p(t.mac16_clk_to_o),
            "SB_MAC16" => p(t.mac16_comb),
            "ICESTORM_PLL" => p(t.pll_clk_out),
            "SB_HFOSC" | "SB_LFOSC" => p(t.osc_out),
            _ => return Err(UNMODELED_KIND_DELAY),
        })
    }

    /// Construct an `Ice40Arch` with an explicit speed grade (`Hx`, `Lp`, `Up5k`).
    pub const fn new(speed: Ice40SpeedGrade) -> Self {
        Self { speed }
    }

    /// Construct an `Ice40Arch` from `device`'s resolved speed grade.
    pub fn for_device(device: &Ice40Device) -> Self {
        let speed = match device.meta.speed_grade.as_str() {
            "hx" => Ice40SpeedGrade::Hx,
            "lp" => Ice40SpeedGrade::Lp,
            "up5k" => Ice40SpeedGrade::Up5k,
            _ => Ice40SpeedGrade::from_device_code(&device.device_code),
        };
        Self { speed }
    }

    /// Return the silicon timing table for this architecture instance.
    #[inline]
    pub const fn timing(&self) -> &'static Ice40Timing {
        self.speed.timing()
    }
}

fn is_registered_mac16(cell: &siloom_ir::Cell) -> bool {
    let p = &cell.params;
    [
        "A_REG",
        "B_REG",
        "C_REG",
        "D_REG",
        "TOP_8x8_MULT_REG",
        "BOT_8x8_MULT_REG",
        "PIPELINE_16x16_MULT_REG1",
        "PIPELINE_16x16_MULT_REG2",
    ]
    .into_iter()
    .any(|k| param::get_flag(p, k))
        || param::get_packed_int(p, "TOPOUTPUT_SELECT").is_some_and(|v| (v & 1) != 0)
        || param::get_packed_int(p, "BOTOUTPUT_SELECT").is_some_and(|v| (v & 1) != 0)
}

fn pll_output_div(sel: u64, shiftreg_div_mode: u64) -> Option<u64> {
    match sel {
        0 => Some(1), // GENCLK
        1 => Some(2), // GENCLK_HALF
        2 | 3 => match shiftreg_div_mode {
            0 => Some(4),
            1 => Some(7),
            3 => Some(5),
            _ => None,
        },
        _ => None,
    }
}

fn gcd_u64(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a.max(1)
}

impl Arch for Ice40Arch {
    fn name(&self) -> &str {
        "ice40"
    }

    fn is_constant_source(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "ICESTORM_LC"
            && !self.is_timing_endpoint(netlist, cell)
            && matches!(
                cell.params.get("LUT_INIT").map(String::as_str),
                Some("0000000000000000" | "1111111111111111")
            )
    }

    fn is_register(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "ICESTORM_LC"
            && self.is_timing_endpoint(netlist, cell)
    }

    fn is_timing_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        let kind = netlist.interner.resolve(cell.kind);
        match kind {
            "SB_IO" | "ICESTORM_RAM" | "SB_SPRAM256KA" | "ICESTORM_PLL" | "SB_HFOSC"
            | "SB_LFOSC" => true,
            "ICESTORM_LC" => cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1"),
            "SB_MAC16" => is_registered_mac16(cell),
            _ => false,
        }
    }

    fn is_io_endpoint(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> bool {
        netlist.interner.resolve(cell.kind) == "SB_IO"
    }

    fn io_pad_port(&self, cell_kind: &str) -> Option<&'static str> {
        (cell_kind == "SB_IO").then_some("PACKAGE_PIN")
    }

    fn is_comb_output_on_endpoint(&self, cell_kind: &str, out_port: &str) -> bool {
        cell_kind == "ICESTORM_LC" && matches!(out_port, "COUT" | "LO")
    }

    fn is_comb_arc_on_endpoint(&self, cell_kind: &str, in_port: &str, out_port: &str) -> bool {
        if cell_kind == "ICESTORM_LC" {
            match out_port {
                "COUT" => matches!(in_port, "I1" | "I2" | "I3" | "CIN"),
                "LO" => matches!(in_port, "I0" | "I1" | "I2" | "I3" | "CIN"),
                _ => false,
            }
        } else {
            false
        }
    }

    fn allow_preroute_pin_swap(&self, cell_kind: &str) -> bool {
        cell_kind != "ICESTORM_LC"
    }

    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(
            port,
            "CLK"
                | "C"
                | "RCLK"
                | "WCLK"
                | "RCLKN"
                | "WCLKN"
                | "CLOCK"
                | "INPUT_CLK"
                | "OUTPUT_CLK"
                | "REFERENCECLK"
                | "PACKAGEPIN"
        )
    }

    fn pin_clock_port(&self, _cell_kind: &str, pin_name: &str) -> Option<&'static str> {
        if pin_name.starts_with("RADDR")
            || pin_name.starts_with("RDATA")
            || matches!(pin_name, "RCLKE" | "RE")
        {
            Some("RCLK")
        } else if pin_name.starts_with("WADDR")
            || pin_name.starts_with("WDATA")
            || pin_name.starts_with("MASK")
            || matches!(pin_name, "WCLKE" | "WE")
        {
            Some("WCLK")
        } else {
            None
        }
    }

    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        match cell_kind {
            "SB_GB" => Some(("USER_SIGNAL_TO_GLOBAL_BUFFER", "GLOBAL_BUFFER_OUTPUT")),
            "SB_GB_IO" => Some(("PACKAGE_PIN", "GLOBAL_BUFFER_OUTPUT")),
            _ => None,
        }
    }

    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        if cell_kind == "SB_GB" && param::get_flag(params, "FOR_PAD_IN") {
            return vec![("PACKAGE_PIN", "GLOBAL_BUFFER_OUTPUT", 1, 1)];
        }
        if cell_kind != "ICESTORM_PLL" {
            return Vec::new();
        }
        let fb = param::get_packed_int(params, "FEEDBACK_PATH").unwrap_or(1);
        let divr = param::get_packed_int(params, "DIVR").unwrap_or(0) + 1;
        let divf = param::get_packed_int(params, "DIVF").unwrap_or(0) + 1;
        let divq = param::get_packed_int(params, "DIVQ").unwrap_or(0);
        let plltype = param::get_packed_int(params, "PLLTYPE").unwrap_or(3);
        let shiftreg = param::get_packed_int(params, "SHIFTREG_DIV_MODE").unwrap_or(0);
        let sel_a = param::get_packed_int(params, "PLLOUT_SELECT_A").unwrap_or(0);
        let sel_b = param::get_packed_int(params, "PLLOUT_SELECT_B").unwrap_or(0);

        // PAD variants (2, 4, 6) propagate from PACKAGEPIN; CORE variants (3, 7) from REFERENCECLK.
        let in_port = if matches!(plltype, 2 | 4 | 6) {
            "PACKAGEPIN"
        } else {
            "REFERENCECLK"
        };

        let mut out = Vec::new();
        // Port A: `SB_PLL40_2_PAD` (PLLTYPE=4) passes input clock straight through on Port A,
        // even when FEEDBACK_PATH is EXTERNAL.
        if plltype == 4 {
            out.push((in_port, "PLLOUT_A", 1, 1));
            out.push((in_port, "PLLOUT_A_GLOBAL", 1, 1));
        }

        if fb == 6 {
            // EXTERNAL feedback depends on external fabric/board divider for PLL-synthesized outputs.
            return out;
        }

        // Compute `f_genclk / f_in = genclk_mul / genclk_den`:
        // - SIMPLE (1): f_genclk = f_in * (DIVF + 1) / ((DIVR + 1) * 2^DIVQ)
        // - DELAY (0):  f_genclk = f_in * (DIVF + 1) / (DIVR + 1)
        // - PHASE_AND_DELAY (2): feedback is after the shift-register divider (4/5/7),
        //   so f_genclk = f_in * (DIVF + 1) * div_fb / (DIVR + 1).
        let (genclk_mul, genclk_den) = match fb {
            1 => (divf, divr.saturating_mul(1u64 << divq.min(7))),
            0 => (divf, divr),
            2 => {
                // PHASE_AND_DELAY feedback comes from the shift register divider (4, 7, or 5).
                let Some(sr_div) = pll_output_div(2, shiftreg) else {
                    return out;
                };
                (divf.saturating_mul(sr_div), divr)
            }
            _ => return out,
        };
        if genclk_den == 0 {
            return out;
        }

        if plltype != 4
            && let Some(d_a) = pll_output_div(sel_a, shiftreg)
        {
            let num = genclk_mul;
            let den = genclk_den.saturating_mul(d_a);
            let g = gcd_u64(num, den);
            out.push((in_port, "PLLOUT_A", num / g, den / g));
            out.push((in_port, "PLLOUT_A_GLOBAL", num / g, den / g));
        }

        // Port B: present on 2_PAD (4), 2F_PAD (6), 2F_CORE (7).
        if matches!(plltype, 4 | 6 | 7)
            && let Some(d_b) = pll_output_div(sel_b, shiftreg)
        {
            let num = genclk_mul;
            let den = genclk_den.saturating_mul(d_b);
            let g = gcd_u64(num, den);
            out.push((in_port, "PLLOUT_B", num / g, den / g));
            out.push((in_port, "PLLOUT_B_GLOBAL", num / g, den / g));
        }

        out
    }

    fn cell_delay(&self, cell_kind: &str, in_port: &str, out_port: &str) -> DelayPair {
        self.arc_delay(cell_kind, in_port, out_port)
            .unwrap_or_else(|guess| guess)
    }
    fn characterized_arc(&self, kind: &str, input: &str, output: &str) -> Option<DelayPair> {
        if kind == "SB_IO"
            && matches!(
                input,
                "CLOCK_ENABLE" | "LATCH_INPUT_VALUE" | "INPUT_CLK" | "OUTPUT_CLK"
            )
        {
            return None;
        }
        self.timing_arc(kind, input, output)
    }
    fn timing_arc(&self, cell_kind: &str, in_port: &str, out_port: &str) -> Option<DelayPair> {
        self.arc_delay(cell_kind, in_port, out_port).ok()
    }

    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        let t = self.timing();
        let ps = match cell_kind {
            "ICESTORM_LC" => match port {
                "I0" => t.lc_setup_in[0],
                "I1" => t.lc_setup_in[1],
                "I2" => t.lc_setup_in[2],
                "I3" => t.lc_setup_in[3],
                "CEN" => t.lc_setup_cen,
                "SR" => t.lc_setup_sr,
                _ => 0,
            },
            "SB_IO" => match port {
                "D_OUT_0" | "D_OUT_1" | "OUTPUT_ENABLE" | "CLOCK_ENABLE" => t.io_setup,
                _ => 0,
            },
            "ICESTORM_RAM" => {
                if port.starts_with("RADDR") {
                    t.ram_setup_raddr
                } else if port.starts_with("WADDR") {
                    t.ram_setup_waddr
                } else if port.starts_with("WDATA") {
                    t.ram_setup_wdata
                } else if port.starts_with("MASK") {
                    t.ram_setup_mask
                } else if matches!(port, "RE" | "WE" | "RCLKE" | "WCLKE") {
                    t.ram_setup_ctrl
                } else {
                    0
                }
            }
            "SB_SPRAM256KA" => {
                if port.starts_with("ADDRESS") {
                    t.spram_setup_addr
                } else if port.starts_with("DATAIN")
                    || port.starts_with("MASKWREN")
                    || matches!(port, "WREN" | "CHIPSELECT")
                {
                    t.spram_setup_data
                } else {
                    0
                }
            }
            "SB_MAC16" if port != "CLK" => t.mac16_setup,
            _ => 0,
        };
        DelayPs(ps)
    }

    fn clock_edge(
        &self,
        netlist: &Netlist,
        cell: &siloom_ir::Cell,
        clock_port: &str,
    ) -> siloom_physdb::ClockEdge {
        let kind = netlist.interner.resolve(cell.kind);
        match kind {
            "ICESTORM_LC" if cell.params.get("NEG_CLK").is_some_and(|v| v == "1") => {
                siloom_physdb::ClockEdge::Falling
            }
            k if k.starts_with("SB_DFFN") => siloom_physdb::ClockEdge::Falling,
            "ICESTORM_RAM" => {
                let neg = matches!(clock_port, "RCLKN" | "WCLKN")
                    || (clock_port == "RCLK"
                        && cell.params.get("NEG_CLK_R").is_some_and(|v| v == "1"))
                    || (clock_port == "WCLK"
                        && cell.params.get("NEG_CLK_W").is_some_and(|v| v == "1"));
                if neg {
                    siloom_physdb::ClockEdge::Falling
                } else {
                    siloom_physdb::ClockEdge::Rising
                }
            }
            _ => siloom_physdb::ClockEdge::Rising,
        }
    }

    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        bel_kind == cell_kind
    }

    fn max_fabric_pip_span(&self) -> u16 {
        12
    }

    fn is_dedicated_wire(
        &self,
        drv_kind: Option<&str>,
        drv_port: Option<&str>,
        sink_kind: &str,
        sink_port: &str,
    ) -> bool {
        matches!(sink_port, "CIN" | "CI")
            || (sink_port == "I3"
                && sink_kind == "ICESTORM_LC"
                && matches!(drv_kind, Some("ICESTORM_LC"))
                && matches!(drv_port, Some("COUT" | "LO")))
            || (sink_port == "D"
                && sink_kind.starts_with("SB_DFF")
                && matches!(drv_kind, Some("SB_LUT4" | "SB_CARRY" | "ICESTORM_LC")))
    }

    fn dedicated_wire_zero_delay_reach(&self) -> (u16, u16) {
        // iCE40 carry chains propagate vertically (`y` -> `y + 1`).
        (0, 1)
    }

    fn delay_seed_pin(&self, bel_kind: &str) -> Option<&'static str> {
        matches!(bel_kind, "ICESTORM_LC" | "SB_LUT4").then_some("O")
    }

    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        let netlist = &packed.netlist;
        let mut tile_ctrl: FxHashMap<TileCoord, TileControlSet> = FxHashMap::default();
        let mut io_ctrl: FxHashMap<TileCoord, IoTileControlSet> = FxHashMap::default();
        let mut global_wire_owner: FxHashMap<WireId, CellId> = FxHashMap::default();
        let mut io_din_wire_owner: FxHashMap<WireId, CellId> = FxHashMap::default();
        let mut pll_reserved_din_wires: Vec<(CellId, WireId, &'static str)> = Vec::new();

        for (&cid, &bid) in cell_to_bel {
            let cell = &netlist.cells[cid];
            let kind = netlist.interner.resolve(cell.kind);

            match kind {
                "ICESTORM_LC" => {
                    if cell.params.get("CIN_CONST").is_some_and(|v| v == "1") {
                        let z = db
                            .bel_z(bid)
                            .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
                        if z != 0 {
                            return Err(format!(
                                "cell {cid:?} has CIN_CONST=1 but is placed at z={z} (must be z=0)"
                            ));
                        }
                    }
                    let Some(ctrl) = lc_control_set(netlist, cell) else {
                        continue;
                    };
                    let coord = db
                        .bel_coord(bid)
                        .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
                    if let Some(&prev) = tile_ctrl.get(&coord) {
                        if prev != ctrl {
                            return Err(format!(
                                "logic tile ({}, {}) has incompatible DFF control sets: {:?} vs {:?}",
                                coord.x, coord.y, prev, ctrl
                            ));
                        }
                    } else {
                        tile_ctrl.insert(coord, ctrl);
                    }
                }
                "SB_IO" => {
                    if let Some(din_w) = db.bel_pin_wire(bid, "D_IN_0") {
                        io_din_wire_owner.insert(din_w, cid);
                    }
                    let mut inclk = None;
                    let mut outclk = None;
                    let mut cen = None;
                    for p in &cell.ports {
                        if let Signal::Net(nid) = p.signal {
                            match netlist.interner.resolve(p.port) {
                                "INPUT_CLK" => inclk = Some(nid),
                                "OUTPUT_CLK" => outclk = Some(nid),
                                "CLOCK_ENABLE" => cen = Some(nid),
                                _ => {}
                            }
                        }
                    }
                    if inclk.is_some() || outclk.is_some() {
                        let coord = db
                            .bel_coord(bid)
                            .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
                        let neg_trigger = param::get_flag(&cell.params, "NEG_TRIGGER");
                        let ctrl = IoTileControlSet {
                            inclk,
                            outclk,
                            cen,
                            neg_trigger,
                        };
                        if let Some(&prev) = io_ctrl.get(&coord) {
                            if prev != ctrl {
                                return Err(format!(
                                    "IO tile ({}, {}) has incompatible clocked IO control sets: {:?} vs {:?}",
                                    coord.x, coord.y, prev, ctrl
                                ));
                            }
                        } else {
                            io_ctrl.insert(coord, ctrl);
                        }
                    }
                }
                "SB_GB" | "ICESTORM_PLL" | "SB_HFOSC" | "SB_LFOSC" => {
                    if kind == "ICESTORM_PLL" {
                        if let Some(w_a) = db.bel_pin_wire(bid, "PLLOUT_A") {
                            pll_reserved_din_wires.push((cid, w_a, "PLLOUT_A"));
                        }
                        let plltype = param::get_packed_int(&cell.params, "PLLTYPE").unwrap_or(3);
                        let uses_b = matches!(plltype, 4 | 6 | 7)
                            || cell.ports.iter().any(|p| {
                                matches!(
                                    netlist.interner.resolve(p.port),
                                    "PLLOUT_B" | "PLLOUT_B_GLOBAL"
                                )
                            });
                        if uses_b && let Some(w_b) = db.bel_pin_wire(bid, "PLLOUT_B") {
                            pll_reserved_din_wires.push((cid, w_b, "PLLOUT_B"));
                        }
                    }
                    for p in &cell.ports {
                        let pname = netlist.interner.resolve(p.port);
                        let is_glb_out = matches!(
                            (kind, pname),
                            ("SB_GB", "GLOBAL_BUFFER_OUTPUT")
                                | ("ICESTORM_PLL", "PLLOUT_A_GLOBAL" | "PLLOUT_B_GLOBAL")
                                | ("SB_HFOSC", "CLKHF")
                                | ("SB_LFOSC", "CLKLF")
                        );
                        if is_glb_out && let Some(wire) = db.bel_pin_wire(bid, pname) {
                            if let Some(&prev) = global_wire_owner.get(&wire) {
                                return Err(format!(
                                    "global network wire {wire:?} driven by both {prev:?} and {cid:?}"
                                ));
                            }
                            global_wire_owner.insert(wire, cid);
                        }
                    }
                }
                _ => {}
            }
        }

        for (pll_cid, pll_din_wire, port_label) in pll_reserved_din_wires {
            if let Some(&io_cid) = io_din_wire_owner.get(&pll_din_wire) {
                return Err(format!(
                    "ICESTORM_PLL {pll_cid:?} ({port_label}) conflicts with SB_IO {io_cid:?} sharing input path wire {pll_din_wire:?}"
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
        tile_bels: &siloom_physdb::TileBelIndex,
        moved: &[CellId],
    ) -> Result<(), String> {
        let netlist = &packed.netlist;
        // Fast O(1) tile-local path when all moved cells are `ICESTORM_LC`s.
        let all_lc = moved.iter().all(|&cid| {
            netlist
                .cells
                .get(cid.0 as usize)
                .is_some_and(|c| netlist.interner.resolve(c.kind) == "ICESTORM_LC")
        });
        if !all_lc {
            let map: BTreeMap<CellId, BelId> = cell_to_bel
                .iter()
                .enumerate()
                .filter_map(|(ci, &b)| b.map(|bel| (CellId(ci as u32), bel)))
                .collect();
            return self.check_placement_legality(db, packed, &map);
        }

        let mut checked_tiles: Vec<TileCoord> = Vec::with_capacity(moved.len());
        for &cid in moved {
            let Some(bid) = cell_to_bel.get(cid.0 as usize).copied().flatten() else {
                continue;
            };
            let cell = &netlist.cells[cid];
            if cell.params.get("CIN_CONST").is_some_and(|v| v == "1") {
                let z = db
                    .bel_z(bid)
                    .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
                if z != 0 {
                    return Err(format!(
                        "cell {cid:?} has CIN_CONST=1 but is placed at z={z} (must be z=0)"
                    ));
                }
            }
            if !cell.params.get("DFF_ENABLE").is_some_and(|v| v == "1") {
                continue;
            }
            let coord = db
                .bel_coord(bid)
                .ok_or_else(|| format!("out-of-range BEL {bid:?}"))?;
            if checked_tiles.contains(&coord) {
                continue;
            }
            checked_tiles.push(coord);

            let mut expected: Option<TileControlSet> = None;
            for &tb in tile_bels.tile_bels(coord.x, coord.y) {
                let Some(occ) = bel_to_cell.get(tb.0 as usize).copied().flatten() else {
                    continue;
                };
                let occ_cell = &netlist.cells[occ];
                if netlist.interner.resolve(occ_cell.kind) != "ICESTORM_LC" {
                    continue;
                }
                let Some(ctrl) = lc_control_set(netlist, occ_cell) else {
                    continue;
                };
                if let Some(prev) = expected {
                    if prev != ctrl {
                        return Err(format!(
                            "logic tile ({}, {}) has incompatible DFF control sets: {:?} vs {:?}",
                            coord.x, coord.y, prev, ctrl
                        ));
                    }
                } else {
                    expected = Some(ctrl);
                }
            }
        }
        Ok(())
    }
}
