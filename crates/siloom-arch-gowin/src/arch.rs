//! Gowin `Arch` timing/legality implementation, primitive predicates, and tech library.

use crate::device::{GowinDb, GowinFamily};
use crate::legality::{
    check_gowin_move_legality, check_gowin_placement_legality, is_registered_dsp,
};
use crate::pack::gearbox_is_input;
use crate::timing::{EST_DSP, EST_IO_BUF, EST_IOLOGIC, EST_RAM16_CLK_Q, GowinTiming};
use siloom_ir::{CellId, Netlist};
use siloom_physdb::{
    Arc, ArcStart, Arch, BelId, CellRole, DelayPair, DelayPs, DeviceView, PackedDesign, PinSwaps,
    TileBelIndex,
};
use std::collections::BTreeMap;

/// Estimate [`Arch::cell_delay`] uses for a cell kind the Gowin timing model
/// does not list ([`Arch::timing_arc`] returns `None`).
const UNMODELED_KIND_DELAY: DelayPair = DelayPair::uniform(350);

/// Whether `kind` is one of Gowin's flip-flop primitives, which are exactly
/// the generic flip-flops of [`siloom_synth::generic::GenericDff`].
pub(crate) fn is_gowin_dff(kind: &str) -> bool {
    siloom_synth::generic::GenericDff::parse(kind).is_some()
}

/// `z` of `ALU0` (ALUs occupy `z = 30..=35`, one per slice `0..6`).
pub(crate) const ALU0_Z: u16 = 30;
/// Number of ALU-capable slices per CLU tile.
pub(crate) const ALUS_PER_TILE: usize = 6;
/// `z` of `BUFG0` (matches nextpnr `gowin_arch_gen.py` `BUFG_Z = 76`).
pub(crate) const BUFG_Z: u16 = 76;
/// `z` of `RAM16SDP4` distributed SSRAM BELs (one per logic tile, occupying CLS 0..3).
pub(crate) const RAM16_Z: u16 = 64;
/// `z` of `BSRAM` BELs (matches nextpnr `gowin_arch_gen.py` `BSRAM_Z = 100`).
pub(crate) const BSRAM_Z: u16 = 100;
/// `z` of `OSC*` BELs (matches nextpnr `gowin_arch_gen.py` `OSC_Z = 274`).
pub(crate) const OSC_Z: u16 = 274;
/// `z` of `PLL` (`rPLL`/`PLLVR`/`PLLA`) BELs (matches nextpnr `gowin_arch_gen.py` `PLL_Z = 275`).
pub(crate) const PLL_Z: u16 = 275;
/// `z` of `IOLOGICA`/`IOLOGICB` output (`O`) and input (`I`) BELs (`OSER8*`, `IDES8*`).
pub(crate) const IOLOGICA_O_Z: u16 = 288;
pub(crate) const IOLOGICA_I_Z: u16 = 289;
pub(crate) const IOLOGICB_O_Z: u16 = 290;
pub(crate) const IOLOGICB_I_Z: u16 = 291;
/// `z` of `DQS` BELs.
pub(crate) const DQS_Z: u16 = 292;
/// `z` of `DLL` BELs.
pub(crate) const DLL_Z: u16 = 293;
/// `z` of `DHCEN0..5` HCLK dynamic enable BELs.
pub(crate) const DHCEN_Z: u16 = 294;
/// `z` of the first of four `CLKDIV` BELs at each GW5A chip edge.
pub(crate) const CLKDIV_Z: u16 = 620;
/// `z` of the first of two GW5A `DCS` BELs in a tile.
pub(crate) const DCS_Z: u16 = 286;
/// `z` of the GW5A `ADC` BEL.
pub(crate) const ADC_Z: u16 = 904;
/// `z` of GW5A `PINCFG` BEL.
pub(crate) const PINCFG_Z: u16 = 903;
/// Base `z` of DSP multiplier BELs (`MULT18X18_0_0_Z = 520` in nextpnr `gowin_arch_gen.py`).
pub(crate) const DSP_BASE_Z: u16 = 520;

pub(crate) fn is_gowin_osc(kind: &str) -> bool {
    matches!(
        kind,
        "OSC" | "OSCZ" | "OSCH" | "OSCF" | "OSCW" | "OSCO" | "OSCA"
    )
}

/// Block RAM primitives and the physical kinds they are packed into.
pub(crate) fn is_gowin_bsram(kind: &str) -> bool {
    matches!(
        kind,
        "SP" | "SPX9"
            | "SDP"
            | "SDPB"
            | "SDPX9B"
            | "DP"
            | "DPB"
            | "DPX9B"
            | "ROM"
            | "pROM"
            | "pROMX9"
    )
}

pub(crate) fn is_gowin_dsp(kind: &str) -> bool {
    matches!(kind, "MULT9X9" | "MULT18X18" | "MULTALU18X18") || is_gowin_dsp5a(kind)
}

/// GW5A DSP primitives. `MULT27X36` is packed into two `MULTALU27X18`.
pub(crate) fn is_gowin_dsp5a(kind: &str) -> bool {
    dsp5a_z(kind).is_some() || kind == "MULT27X36"
}

/// Base `z` of a GW5A DSP BEL (as in nextpnr `gowin_arch_gen.py`). One tile
/// holds two `MULT12X12` or one of the others.
pub(crate) fn dsp5a_z(kind: &str) -> Option<u16> {
    match kind {
        "MULT12X12" => Some(640),
        "MULTADDALU12X12" => Some(642),
        "MULTALU27X18" => Some(643),
        _ => None,
    }
}

/// Clocks of the registers nearest to a GW5A DSP pin. Each register picks its own
/// clock, enable and reset.
fn dsp5a_clocks(params: &BTreeMap<String, String>, pin: &str) -> &'static [&'static str] {
    // Clocks of the enabled registers that `select` takes.
    let clocks = |select: &dyn Fn(&str) -> bool| -> &'static [&'static str] {
        let uses = |clock: &str| {
            params
                .iter()
                .any(|(key, value)| value == clock && key.strip_suffix("_CLK").is_some_and(select))
        };
        match (uses("CLK0"), uses("CLK1")) {
            (true, true) => &["CLK0", "CLK1"],
            (true, false) => &["CLK0"],
            (false, true) => &["CLK1"],
            (false, false) => &[],
        }
    };
    let bus = pin.trim_end_matches(|c: char| c.is_ascii_digit());
    // MULTADDALU12X12 has two of each operand: `A0`, `A1`, `B0` and `B1`.
    let operand = pin.get(..2).unwrap_or(pin);
    let multiplier = operand.trim_start_matches(['A', 'B']);
    // The first stage with a register, seen from the pin.
    let stages: Vec<Vec<String>> = match bus {
        "CE" | "RESET" => {
            return clocks(&|register| match params.get(&format!("{register}_{bus}")) {
                Some(chosen) => chosen == pin,
                None => pin.ends_with('0'),
            });
        }
        "DOUT" | "CASO" => {
            let output = clocks(&|register| register == "OREG");
            if !output.is_empty() {
                return output;
            }
            // Without an output register, the last register of each path.
            return clocks(&|register| {
                let next = match register.strip_suffix("_IREG") {
                    Some("PSEL" | "PADDSUB") => "PREG".to_owned(),
                    Some(control) => format!("{control}_PREG"),
                    None if register.ends_with("PREG") || register.starts_with("PREG") => {
                        return true;
                    }
                    // `A1REG` feeds `PREG1`, `AREG` feeds `PREG`.
                    None => format!("PREG{}", register[1..].trim_end_matches("REG")),
                };
                clocks(&|other| other == next).is_empty()
            });
        }
        "ASEL" => vec![
            vec!["AREG".into()],
            vec!["PREG".into()],
            vec!["OREG".into()],
        ],
        "A" | "B" | "D" | "PSEL" | "PADDSUB" => vec![
            vec![
                format!("{operand}REG"),
                format!("{bus}REG"),
                format!("{bus}_IREG"),
            ],
            vec!["PREG".into(), format!("PREG{multiplier}")],
            vec!["OREG".into()],
        ],
        // These join behind the multiplier register.
        _ => vec![
            vec![format!("{pin}_IREG"), format!("{bus}_IREG")],
            vec![format!("{pin}_PREG"), format!("{bus}_PREG")],
            vec!["OREG".into()],
        ],
    };
    stages
        .iter()
        .map(|stage| clocks(&|register| stage.iter().any(|r| r == register)))
        .find(|found| !found.is_empty())
        // Without one, the path goes through. Any register can be at its end.
        .unwrap_or_else(|| clocks(&|_| true))
}

pub(crate) fn is_gowin_iologic(kind: &str) -> bool {
    matches!(kind, "OSER8_MEM" | "IDES8_MEM") || gearbox_is_input(kind).is_some()
}

pub(crate) fn is_gowin_lut(kind: &str) -> bool {
    matches!(kind, "LUT1" | "LUT2" | "LUT3" | "LUT4")
}

/// Inputs that a `DCS` in this mode can pass on, or `None` for an unknown mode.
pub(crate) fn dcs_sources(mode: &str) -> Option<&'static [&'static str]> {
    Some(match mode {
        "RISING" | "FALLING" => &["CLKIN0", "CLKIN1", "CLKIN2", "CLKIN3"],
        "CLK0" | "CLK0_GND" | "CLK0_VCC" => &["CLKIN0"],
        "CLK1" | "CLK1_GND" | "CLK1_VCC" => &["CLKIN1"],
        "CLK2" | "CLK2_GND" | "CLK2_VCC" => &["CLKIN2"],
        "CLK3" | "CLK3_GND" | "CLK3_VCC" => &["CLKIN3"],
        "GND" | "VCC" => &[],
        _ => return None,
    })
}

/// Output over input frequency of a `CLKDIV`, as `(multiply, divide)`.
pub(crate) fn clkdiv_ratio(params: &BTreeMap<String, String>) -> Option<(u64, u64)> {
    match params.get("DIV_MODE").map_or("2", String::as_str) {
        "3.5" => Some((2, 7)),
        mode => siloom_ir::param::parse_int(mode)
            .filter(|n| (1..=8).contains(n))
            .map(|n| (1, n)),
    }
}

/// Wide-LUT level of a `MUX2_LUT5..8` cell kind.
pub(crate) fn gowin_mux_level(kind: &str) -> Option<u8> {
    match kind {
        "MUX2_LUT5" => Some(5),
        "MUX2_LUT6" => Some(6),
        "MUX2_LUT7" => Some(7),
        "MUX2_LUT8" => Some(8),
        _ => None,
    }
}

/// Technology library descriptor for Gowin primitives (`LUT1..4`, `DFF*`,
/// `IBUF`/`OBUF`, `VCC`/`GND`) so `siloom-synth` and `siloom-flow` stay
/// architecture-agnostic.
pub fn gowin_tech_library() -> siloom_synth::TechLibrary {
    let mut lib = siloom_synth::TechLibrary::generic();
    lib.dff_control_factoring = siloom_synth::DffControlFactoring::Supported;
    lib.dff_power_up = siloom_synth::DffPowerUp::MatchesResetValue;
    lib.ff_d_routing = siloom_synth::FfDRouting {
        direct_from_routing: false,
        pairable_drivers: vec![("ALU", "SUM")],
    };
    lib.wide_mux = siloom_synth::WideMux::Enabled(siloom_synth::HardMuxes {
        mux5: "MUX2_LUT5",
        wider: &["MUX2_LUT6", "MUX2_LUT7", "MUX2_LUT8"],
    });
    lib.comb_cells.push(siloom_synth::CombCellSpec {
        kind: "MUX2_LUT5",
        inputs: &["I0", "I1", "S0"],
        output: "O",
        table: 0xCA,
    });
    lib.lut_delay_ps = 600;
    // Synchronous Gowin BSRAM read outputs (`CLK -> DO`) are slower than `DFF.Q`.
    // (Async `RAM16SDP4` is excluded since its delay is `RAD -> DO`, not `CLK -> Q`.)
    lib.boundary_output_arrivals_ps = vec![
        (siloom_synth::generic::GENERIC_SDP_RAM, 800),
        ("SDP", 800),
        ("SDPB", 800),
        ("SDPX9B", 800),
        ("SP", 800),
        ("SPX9", 800),
        ("DP", 800),
        ("DPB", 800),
        ("DPX9B", 800),
        ("ROM", 800),
        ("pROM", 800),
        ("pROMX9", 800),
    ];
    // LUT mapping preserves carry cells and hard macros. Check their
    // identity, parameters and every input at the equivalence boundary.
    lib.boxes.extend([
        "ALU",
        siloom_synth::generic::GENERIC_SDP_RAM,
        siloom_synth::generic::GENERIC_DIST_RAM,
        siloom_synth::generic::GENERIC_MUL,
    ]);
    lib.boxes.extend(
        crate::gowin_primitive_stub_list()
            .iter()
            .map(|&(kind, _)| kind),
    );
    lib.carry_chain_timing = Some(siloom_synth::tech::CarryChainTiming {
        cell_kind: "ALU",
        cin_port: "CIN",
        cout_port: "COUT",
        sum_port: "SUM",
        data_to_cout_ps: 550,
        cin_to_cout_ps: 35,
        data_to_sum_ps: 600,
        cin_to_sum_ps: 470,
    });
    lib
}

/// Gowin placement, timing, and legality rules. [`Default`] is the reference
/// `GW1N-9C` (timing table and GW1N legality); use [`GowinArch::from_device`]
/// for a real device.
#[derive(Debug, Clone, Default)]
pub struct GowinArch {
    pub timing: GowinTiming,
    /// Selects the family-specific legality rules.
    family: GowinFamily,
}

impl GowinArch {
    /// Timing arc delay: `Ok` when the arc is listed (possibly as an estimate),
    /// otherwise `Err` with a fallback.
    fn arc_delay(
        &self,
        cell_kind: &str,
        in_port: &str,
        out_port: &str,
    ) -> Result<DelayPair, DelayPair> {
        let t = &self.timing;
        let p = GowinTiming::pair;
        Ok(match cell_kind {
            "LUT1" | "LUT2" | "LUT3" | "LUT4" => match in_port {
                "I0" => p(t.lut_i[0]),
                "I1" => p(t.lut_i[1]),
                "I2" => p(t.lut_i[2]),
                "I3" => p(t.lut_i[3]),
                _ => return Err(p(t.lut_i[0])),
            },
            "ALU" => match (in_port, out_port) {
                ("CIN", "COUT") => p(t.alu_cin_cout),
                ("CIN", "SUM") => p(t.alu_cin_sum),
                ("I0", "COUT") => p(t.alu_i_cout[0]),
                ("I1", "COUT") => p(t.alu_i_cout[1]),
                ("I3", "COUT") => p(t.alu_i_cout[2]),
                ("I0", "SUM") => p(t.alu_i_sum[0]),
                ("I1", "SUM") => p(t.alu_i_sum[1]),
                ("I3", "SUM") => p(t.alu_i_sum[2]),
                // Apycula has no `I2` ALU arc, but the packer connects `I2`;
                // until it is characterized it uses the `I1 -> SUM` delay.
                ("I2", "COUT" | "SUM") => p(t.alu_i_sum[1]),
                _ => return Err(p(t.alu_i_sum[1])),
            },
            "VCC" | "GND" => DelayPair::uniform(0),
            k if gowin_mux_level(k).is_some() && in_port == "S0" => p(t.mux_sel),
            k if gowin_mux_level(k).is_some() => p(t.mux_in),
            k if is_gowin_dff(k) => p(t.dff_clk_q),
            "IBUF" | "OBUF" | "IOBUF" | "TBUF" => p(EST_IO_BUF),
            k if is_gowin_bsram(k) => p(t.bram_clk_q),
            "ADC" => p(EST_IOLOGIC),
            "RAM16SDP4" => match in_port {
                "CLK" => p(EST_RAM16_CLK_Q),
                p_ if p_.starts_with("RAD0") => p(t.lut_i[0]),
                p_ if p_.starts_with("RAD1") => p(t.lut_i[1]),
                p_ if p_.starts_with("RAD2") => p(t.lut_i[2]),
                p_ if p_.starts_with("RAD3") => p(t.lut_i[3]),
                _ => return Err(p(t.lut_i[0])),
            },
            k if is_gowin_dsp(k) => p(EST_DSP),
            "rPLL" | "PLLVR" | "PLLA" | "DLL" | "DQS" | "DHCEN" | "CLKDIV" | "DCS" | "PINCFG"
            | "GSR" | "BUFG" => DelayPair::uniform(0),
            k if is_gowin_iologic(k) => p(EST_IOLOGIC),
            k if is_gowin_osc(k) => DelayPair::uniform(0),
            _ => return Err(UNMODELED_KIND_DELAY),
        })
    }

    /// Construct a `GowinArch` loaded with the device's speed-grade timing table.
    pub fn from_device(db: &dyn GowinDb) -> Self {
        Self {
            timing: db.timing().clone(),
            family: db.family(),
        }
    }
}

impl Arch for GowinArch {
    fn name(&self) -> &str {
        "gowin"
    }
    fn cell_role(&self, netlist: &Netlist, cell: &siloom_ir::Cell) -> CellRole {
        match netlist.interner.resolve(cell.kind) {
            "GND" | "VCC" => CellRole::Constant,
            "IBUF" | "OBUF" | "IOBUF" | "TBUF" => CellRole::Io,
            "RAM16SDP4" | "rPLL" | "PLLVR" | "PLLA" | "DLL" | "DQS" | "CLKDIV" | "DCS" | "ADC" => {
                CellRole::Block
            }
            k if is_gowin_bsram(k) => CellRole::Block,
            k if is_gowin_dff(k) => CellRole::Register,
            k if is_gowin_iologic(k) || is_gowin_osc(k) => CellRole::Block,
            k if is_gowin_dsp(k) && is_registered_dsp(cell) => CellRole::Block,
            _ => CellRole::Logic,
        }
    }
    fn pin_swaps(&self, _cell: &siloom_ir::Cell, _cell_kind: &str) -> PinSwaps {
        PinSwaps::Always
    }

    fn arc(&self, kind: &str, start: ArcStart<'_>, out_port: &str) -> Arc {
        let input = start.table_pin();
        // Shared delays and borrowed LUT arcs are intentional model entries,
        // but must not pass a coverage gate as measured delays.
        let estimated = matches!(
            kind,
            "IBUF" | "OBUF" | "IOBUF" | "TBUF" | "RAM16SDP4" | "ADC"
        ) || is_gowin_dsp(kind)
            || is_gowin_iologic(kind)
            || (kind == "ALU" && input == "I2");
        match self.arc_delay(kind, input, out_port) {
            Ok(delay) if estimated => Arc::Estimated(delay),
            Ok(delay) => Arc::Characterized(delay),
            Err(guess) => Arc::Unlisted(guess),
        }
    }
    fn io_pad_port(&self, cell_kind: &str) -> Option<&'static str> {
        match cell_kind {
            "IBUF" => Some("I"),
            "OBUF" | "TBUF" => Some("O"),
            "IOBUF" => Some("IO"),
            _ => None,
        }
    }
    fn is_pad_pin(&self, cell_kind: &str, port: &str) -> bool {
        // The pad ports `lock_io_buffer` leaves on their top-port nets.
        matches!(
            (cell_kind, port),
            ("IBUF", "I") | ("IOBUF", "IO") | ("OBUF" | "TBUF", "O")
        )
    }
    fn is_clock_port(&self, _cell_kind: &str, port: &str) -> bool {
        matches!(
            port,
            "CLK"
                | "CLKA"
                | "CLKB"
                | "CLKIN"
                | "CLKFB"
                | "HCLKIN"
                | "CLKIN0"
                | "CLKIN1"
                | "CLKIN2"
                | "CLKIN3"
                | "MDRP_CLK"
                | "CLK0"
                | "CLK1"
                | "CLK2"
                | "CLK3"
                | "FCLK"
                | "PCLK"
                | "TCLK"
                | "ICLK"
        )
    }

    fn pin_clock_ports(
        &self,
        cell: &siloom_ir::Cell,
        cell_kind: &str,
        pin_name: &str,
    ) -> &'static [&'static str] {
        if is_gowin_dsp5a(cell_kind) {
            return dsp5a_clocks(&cell.params, pin_name);
        }
        if cell_kind == "ADC" && pin_name.starts_with("MDRP_") {
            return &["MDRP_CLK"];
        }
        // Serializers take and give words at the slow clock. DDR registers have
        // only one clock.
        if is_gowin_iologic(cell_kind)
            && (pin_name.starts_with(['D', 'Q'])
                || pin_name.starts_with("TX")
                || matches!(pin_name, "RESET" | "CALIB"))
        {
            return &["PCLK"];
        }
        if pin_name.starts_with("ADB")
            || pin_name.starts_with("DIB")
            || pin_name.starts_with("DOB")
            || (pin_name.starts_with("DO") && !pin_name.starts_with("DOA"))
            || pin_name.starts_with("BLKSELB")
            || matches!(pin_name, "CEB" | "WREB" | "RESETB" | "OCE" | "OCEB")
        {
            &["CLKB"]
        } else if pin_name.starts_with("ADA")
            || pin_name.starts_with("DI")
            || pin_name.starts_with("DOA")
            || pin_name.starts_with("BLKSELA")
            || matches!(pin_name, "CEA" | "WREA" | "RESETA" | "OCEA")
        {
            &["CLKA"]
        } else {
            &[]
        }
    }
    fn is_comb_input_on_endpoint(&self, cell_kind: &str, port: &str) -> bool {
        cell_kind == "RAM16SDP4" && port.starts_with("RAD")
    }
    fn generated_clocks(
        &self,
        cell_kind: &str,
        params: &BTreeMap<String, String>,
    ) -> Vec<(&'static str, &'static str, u64, u64)> {
        if cell_kind == "DCS" {
            // Timing analysis keeps the fastest of the selectable clocks.
            let mode = params.get("DCS_MODE").map_or("RISING", String::as_str);
            return dcs_sources(mode)
                .unwrap_or_default()
                .iter()
                .map(|&input| (input, "CLKOUT", 1, 1))
                .collect();
        }
        if cell_kind == "CLKDIV" {
            return clkdiv_ratio(params)
                .map(|(m, d)| ("HCLKIN", "CLKOUT", m, d))
                .into_iter()
                .collect();
        }
        if cell_kind == "PLLA" {
            if let Some(fb) = params.get("CLKFB_SEL")
                && !fb.eq_ignore_ascii_case("internal")
            {
                return Vec::new();
            }
            let parse_or_default = |k: &str, def: u64| -> Option<u64> {
                match params.get(k) {
                    Some(v) => siloom_ir::param::parse_int(v),
                    None => Some(def),
                }
            };
            if parse_or_default("MDIV_FRAC_SEL", 0) != Some(0)
                || parse_or_default("ODIV0_FRAC_SEL", 0) != Some(0)
            {
                return Vec::new();
            }
            let (Some(idiv), Some(fbdiv), Some(mdiv)) = (
                parse_or_default("IDIV_SEL", 1),
                parse_or_default("FBDIV_SEL", 1),
                parse_or_default("MDIV_SEL", 8),
            ) else {
                return Vec::new();
            };
            let vco = fbdiv.saturating_mul(mdiv);
            if idiv == 0 || vco == 0 {
                return Vec::new();
            }
            const OUT_PORTS: [&str; 7] = [
                "CLKOUT0", "CLKOUT1", "CLKOUT2", "CLKOUT3", "CLKOUT4", "CLKOUT5", "CLKOUT6",
            ];
            let mut out = Vec::new();
            for (i, &port) in OUT_PORTS.iter().enumerate() {
                let en_key = format!("CLKOUT{i}_EN");
                let enabled = match params.get(&en_key) {
                    Some(v) => v.eq_ignore_ascii_case("true"),
                    None => i == 0,
                };
                // The vendor wants an output that bypasses everything disabled.
                let select = |stage: &str| parse_or_default(&format!("CLK{i}_{stage}_SEL"), 0);
                if !enabled && select("OUT") != Some(1) {
                    continue;
                }
                let odiv_key = format!("ODIV{i}_SEL");
                let Some(odiv) = parse_or_default(&odiv_key, 8) else {
                    continue;
                };
                if odiv == 0 {
                    continue;
                }
                // A bypass skips the output divider, or the VCO before it.
                let bypass = if i == 4 { 2 } else { 1 };
                let ratio = match (select("OUT"), select("IN")) {
                    (Some(1), _) => (1, 1),
                    (_, Some(0)) => (vco, idiv.saturating_mul(odiv)),
                    (_, Some(source)) if source == bypass => (1, odiv),
                    // Output 4 can run from output 6, which is not modeled.
                    _ => continue,
                };
                out.push(("CLKIN", port, ratio.0, ratio.1));
            }
            return out;
        }
        if !matches!(cell_kind, "rPLL" | "PLLVR") {
            return Vec::new();
        }
        let is_true = |k: &str| {
            params
                .get(k)
                .is_some_and(|v| v.eq_ignore_ascii_case("true"))
        };
        // Dynamic dividers or external feedback cannot be derived statically; leave unconstrained
        // rather than deriving a potentially optimistic period.
        if is_true("DYN_IDIV_SEL") || is_true("DYN_FBDIV_SEL") || is_true("DYN_ODIV_SEL") {
            return Vec::new();
        }
        if let Some(fb) = params.get("CLKFB_SEL")
            && !fb.eq_ignore_ascii_case("internal")
        {
            return Vec::new();
        }
        let parse_or_default = |k: &str, def: u64| -> Option<u64> {
            match params.get(k) {
                Some(v) => siloom_ir::param::parse_int(v),
                None => Some(def),
            }
        };
        let (Some(idiv_sel), Some(fbdiv_sel), Some(sdiv_raw)) = (
            parse_or_default("IDIV_SEL", 0),
            parse_or_default("FBDIV_SEL", 0),
            parse_or_default("DYN_SDIV_SEL", 2),
        ) else {
            return Vec::new();
        };
        let idiv = idiv_sel + 1;
        let fbdiv = fbdiv_sel + 1;
        if sdiv_raw == 0 {
            return Vec::new();
        }
        let (clkout_m, clkout_d) = if is_true("CLKOUT_BYPASS") {
            (1, 1)
        } else {
            (fbdiv, idiv)
        };
        let (clkoutp_m, clkoutp_d) = if is_true("CLKOUTP_BYPASS") {
            (1, 1)
        } else {
            (fbdiv, idiv)
        };
        let (clkoutd_m, clkoutd_d) = if is_true("CLKOUTD_BYPASS") {
            (1, 1)
        } else {
            let (src_m, src_d) = if params
                .get("CLKOUTD_SRC")
                .is_some_and(|v| v.eq_ignore_ascii_case("CLKOUTP"))
            {
                (clkoutp_m, clkoutp_d)
            } else {
                (clkout_m, clkout_d)
            };
            (src_m, src_d.saturating_mul(sdiv_raw))
        };
        let (d3_src_m, d3_src_d) = if params
            .get("CLKOUTD3_SRC")
            .is_some_and(|v| v.eq_ignore_ascii_case("CLKOUTP"))
        {
            (clkoutp_m, clkoutp_d)
        } else {
            (clkout_m, clkout_d)
        };
        vec![
            ("CLKIN", "CLKOUT", clkout_m, clkout_d),
            ("CLKIN", "CLKOUTP", clkoutp_m, clkoutp_d),
            ("CLKIN", "CLKOUTD", clkoutd_m, clkoutd_d),
            ("CLKIN", "CLKOUTD3", d3_src_m, d3_src_d.saturating_mul(3)),
        ]
    }
    fn clock_buffer_ports(&self, cell_kind: &str) -> Option<(&'static str, &'static str)> {
        match cell_kind {
            "IBUF" | "BUFG" | "BUF" => Some(("I", "O")),
            "DHCEN" => Some(("CLKIN", "CLKOUT")),
            _ => None,
        }
    }
    fn setup_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        if let Some(ff) = siloom_synth::generic::GenericDff::parse(cell_kind) {
            match port {
                "D" if ff.negedge => DelayPs(self.timing.dff_setup_neg_ps),
                "D" => DelayPs(self.timing.dff_setup_ps),
                "RESET" | "SET" if ff.negedge => DelayPs(self.timing.lsr_setup_neg_ps),
                "RESET" | "SET" => DelayPs(self.timing.lsr_setup_pos_ps),
                "CE" if ff.negedge => DelayPs(self.timing.ce_setup_neg_ps),
                "CE" => DelayPs(self.timing.ce_setup_pos_ps),
                _ => DelayPs(0),
            }
        } else if matches!(cell_kind, "IOLOGICI_EMPTY" | "IOLOGICO_EMPTY") {
            // Not characterized. Take the fabric flip-flop's slower edge.
            let t = &self.timing;
            DelayPs(match port {
                "DI" => t.dff_setup_ps.max(t.dff_setup_neg_ps),
                "CE" => t.ce_setup_pos_ps.max(t.ce_setup_neg_ps),
                "RESET" | "SET" => t.lsr_setup_pos_ps.max(t.lsr_setup_neg_ps),
                _ => 0,
            })
        } else if (cell_kind == "RAM16SDP4"
            && (port == "WRE" || port.starts_with("DI") || port.starts_with("WAD")))
            || (matches!(
                cell_kind,
                "OSER4" | "OSER8" | "OSER8_MEM" | "OSER10" | "OSER16" | "OVIDEO" | "ODDR" | "ODDRC"
            ) && matches!(
                port,
                "D0" | "D1"
                    | "D2"
                    | "D3"
                    | "D4"
                    | "D5"
                    | "D6"
                    | "D7"
                    | "D8"
                    | "D9"
                    | "TX0"
                    | "TX1"
                    | "TX2"
                    | "TX3"
                    | "RESET"
                    | "CALIB"
            ))
            || (matches!(
                cell_kind,
                "IDES4" | "IDES8" | "IDES8_MEM" | "IDES10" | "IDES16" | "IVIDEO" | "IDDR" | "IDDRC"
            ) && matches!(port, "RESET" | "CALIB"))
            || (cell_kind == "DQS"
                && matches!(
                    port,
                    "RESET"
                        | "HOLD"
                        | "RLOADN"
                        | "WLOADN"
                        | "RMOVE"
                        | "WMOVE"
                        | "WSTEP0"
                        | "WSTEP1"
                        | "WSTEP2"
                        | "WSTEP3"
                        | "WSTEP4"
                        | "WSTEP5"
                        | "WSTEP6"
                        | "WSTEP7"
                        | "RCLKSEL0"
                        | "RCLKSEL1"
                        | "RCLKSEL2"
                        | "READ0"
                        | "READ1"
                        | "READ2"
                        | "READ3"
                ))
        {
            DelayPs(self.timing.dff_setup_ps)
        } else {
            DelayPs(0)
        }
    }
    fn hold_time(&self, cell_kind: &str, port: &str) -> DelayPs {
        if let Some(ff) = siloom_synth::generic::GenericDff::parse(cell_kind) {
            match port {
                "D" if ff.negedge => DelayPs(self.timing.dff_hold_neg_ps),
                "D" => DelayPs(self.timing.dff_hold_ps),
                "CE" if ff.negedge => DelayPs(self.timing.ce_hold_neg_ps),
                "CE" => DelayPs(self.timing.ce_hold_pos_ps),
                "RESET" | "SET" if ff.negedge => DelayPs(self.timing.lsr_hold_neg_ps),
                "RESET" | "SET" => DelayPs(self.timing.lsr_hold_pos_ps),
                _ => DelayPs(0),
            }
        } else {
            DelayPs(0)
        }
    }
    fn clock_edge(
        &self,
        netlist: &Netlist,
        cell: &siloom_ir::Cell,
        _clock_port: &str,
    ) -> siloom_physdb::ClockEdge {
        // A register in an I/O block keeps its flip-flop kind in an attribute.
        let kind = ["IREG_TYPE", "OREG_TYPE"]
            .iter()
            .find_map(|key| cell.attrs.get(*key))
            .map_or(netlist.interner.resolve(cell.kind), String::as_str);
        if siloom_synth::generic::GenericDff::parse(kind).is_some_and(|ff| ff.negedge) {
            siloom_physdb::ClockEdge::Falling
        } else {
            siloom_physdb::ClockEdge::Rising
        }
    }
    fn bel_accepts_cell(&self, bel_kind: &str, cell_kind: &str) -> bool {
        match (bel_kind, cell_kind) {
            ("LUT4", "LUT1" | "LUT2" | "LUT3" | "LUT4") => true,
            ("DFF", k) if is_gowin_dff(k) => true,
            ("IOB", "IBUF" | "OBUF" | "IOBUF" | "TBUF") => true,
            ("IOLOGICO", "OSER8_MEM" | "IOLOGIC_DUMMY") => true,
            ("IOLOGICO", k) if gearbox_is_input(k) == Some(false) => true,
            ("IOLOGICI", "IDES8_MEM" | "IOLOGIC_DUMMY") => true,
            ("IOLOGICI", k) if gearbox_is_input(k) == Some(true) => true,
            ("IOLOGIC", k) if is_gowin_iologic(k) => true,
            ("ALU", "ALU")
            | ("VCC", "VCC")
            | ("GND", "GND")
            | ("GSR", "GSR")
            | ("BUFG", "BUFG")
            | ("DHCEN", "DHCEN")
            | ("CLKDIV", "CLKDIV")
            | ("ADC", "ADC")
            | ("DCS", "DCS")
            | ("DLL", "DLL")
            | ("DQS", "DQS")
            | ("PINCFG", "PINCFG") => true,
            ("BSRAM", "SP" | "SDP" | "DP" | "ROM") => true,
            ("RAM16SDP4", "RAM16SDP4") => true,
            ("rPLL", "rPLL") | ("PLLVR", "PLLVR") | ("PLLA", "PLLA") => true,
            (b, c) if dsp5a_z(b).is_some() => b == c,
            ("MULT9X9", "MULT9X9")
            | ("MULT18X18", "MULT18X18")
            | ("MULTALU18X18", "MULTALU18X18") => true,
            (b, c) if is_gowin_osc(b) => b == c,
            (b, c) if gowin_mux_level(b).is_some() => b == c,
            _ => false,
        }
    }
    fn max_fabric_pip_span(&self) -> u16 {
        8
    }
    fn is_dedicated_wire(
        &self,
        drv_kind: Option<&str>,
        _drv_port: Option<&str>,
        sink_kind: &str,
        sink_port: &str,
    ) -> bool {
        sink_port == "CIN"
            || (sink_kind.starts_with("MUX2_LUT") && matches!(sink_port, "I0" | "I1"))
            || (sink_port == "D"
                && sink_kind.starts_with("DFF")
                && matches!(drv_kind, Some(k) if k.starts_with("LUT") || k == "ALU"))
    }
    fn dedicated_wire_zero_delay_reach(&self) -> (u16, u16) {
        // Gowin ALU carry chains propagate horizontally (`x` -> `x + 1`), while
        // `F -> XD` and `F -> MUX` are intra-tile.
        (1, 0)
    }
    fn cluster_lut_inputs_permutable(
        &self,
        nl: &siloom_ir::Netlist,
        cluster: &siloom_physdb::RelativeCluster,
    ) -> bool {
        // Gowin `LUT4 + DFF` and `LUT4 + MUX2_LUT*` clusters only hardwire the
        // LUT output `F`, so their `I0..I3` inputs remain freely permutable;
        // `ALU` carry clusters have fixed input pins.
        let is_alu = |cid: CellId| nl.interner.resolve(nl.cells[cid].kind) == "ALU";
        !is_alu(cluster.root) && !cluster.members.iter().any(|&(cid, _, _, _)| is_alu(cid))
    }
    fn delay_seed_pin(&self, bel_kind: &str) -> Option<&'static str> {
        matches!(bel_kind, "LUT4" | "LUT1" | "LUT2" | "LUT3").then_some("F")
    }
    fn check_placement_legality(
        &self,
        db: &dyn DeviceView,
        packed: &PackedDesign,
        cell_to_bel: &BTreeMap<CellId, BelId>,
    ) -> Result<(), String> {
        check_gowin_placement_legality(db, self.family, &packed.netlist, cell_to_bel)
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
        check_gowin_move_legality(
            db,
            self.family,
            packed,
            cell_to_bel,
            bel_to_cell,
            tile_bels,
            moved,
        )
    }
}
