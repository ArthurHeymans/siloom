//! Speed-grade-specific Lattice iCE40 silicon cell, setup, and interconnect
//! timing tables derived from IceStorm `icefuzz/timings_*.txt` models.

use siloom_physdb::{DelayPair, DelayPs};

/// iCE40 device speed-grade / silicon family timing profile.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Ice40SpeedGrade {
    /// High-performance `iCE40HX` (`hx1k` / `hx4k` / `hx8k`).
    Hx,
    /// Low-power `iCE40LP` (`lp384` / `lp1k` / `lp4k` / `lp8k` / `lm4k`).
    Lp,
    /// UltraPlus `iCE40UP` (`up3k` / `up5k` / `u4k`).
    #[default]
    Up5k,
}

impl Ice40SpeedGrade {
    /// Infer the default timing profile from an IceStorm `.device` code.
    ///
    /// Note: IceStorm uses the same `1k` and `8k` device codes for both HX and
    /// LP parts; when unspecified, this defaults conservatively to [`Self::Lp`].
    pub fn from_device_code(code: &str) -> Self {
        match code {
            "5k" | "u4k" | "3k" => Self::Up5k,
            "384" | "lm4k" | "1k" | "8k" => Self::Lp,
            _ => Self::Up5k,
        }
    }

    /// Return the static silicon timing table for this speed grade.
    pub const fn timing(self) -> &'static Ice40Timing {
        match self {
            Self::Hx => &ICE40_TIMING_HX,
            Self::Lp => &ICE40_TIMING_LP,
            Self::Up5k => &ICE40_TIMING_UP5K,
        }
    }
}

/// Per-speed-grade Lattice iCE40 cell, sequential setup, and routing mux delays
/// in picoseconds `(min_ps, max_ps)`.
///
/// Max corners match IceStorm `icefuzz/timings_{hx1k,lp1k,up5k}.txt` worst-case
/// rise/fall SDF arcs; min corners use a 70% fast-corner scaling where fast
/// corner data is not separately tabulated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ice40Timing {
    /// `ICESTORM_LC` `I0..I3 -> O` combinational LUT4 delays.
    pub lc_in_to_o: [(i32, i32); 4],
    /// `ICESTORM_LC` `I0..I3 -> LO` local-output delays.
    pub lc_in_to_lo: [(i32, i32); 4],
    /// `ICESTORM_LC` `I1 -> COUT` carry generate delay.
    pub lc_i1_to_cout: (i32, i32),
    /// `ICESTORM_LC` `I2 -> COUT` carry generate delay.
    pub lc_i2_to_cout: (i32, i32),
    /// `ICESTORM_LC` `CIN -> COUT` dedicated carry chain propagation delay.
    pub lc_cin_to_cout: (i32, i32),
    /// `ICESTORM_LC` `CLK -> O` flip-flop clock-to-Q delay.
    pub lc_clk_to_q: (i32, i32),
    /// `ICESTORM_LC` `I0..I3` flip-flop setup times (ps).
    pub lc_setup_in: [i32; 4],
    /// `ICESTORM_LC` `CEN` and `SR` setup times (ps).
    pub lc_setup_cen: i32,
    pub lc_setup_sr: i32,
    /// `SB_IO` input pad-to-fabric (`PADIN -> D_IN_0/1`) delay.
    pub io_in: (i32, i32),
    /// `SB_IO` output fabric-to-pad (`D_OUT_0/1 -> PADOUT`) delay.
    pub io_out: (i32, i32),
    /// `SB_IO` output enable delay (`OUTPUT_ENABLE -> PADOUT`).
    pub io_oe: (i32, i32),
    /// `SB_IO` registered input/output setup time (ps).
    pub io_setup: i32,
    /// `SB_GB` fabric-to-global buffer delay.
    pub gb_delay: (i32, i32),
    /// `ICESTORM_RAM` (`SB_RAM40_4K*`) `RCLK -> RDATA` clock-to-output delay.
    pub ram_clk_to_rdata: (i32, i32),
    /// `ICESTORM_RAM` setup times for `RADDR`, `WADDR`, `WDATA`, `MASK`, and control pins.
    pub ram_setup_raddr: i32,
    pub ram_setup_waddr: i32,
    pub ram_setup_wdata: i32,
    pub ram_setup_mask: i32,
    pub ram_setup_ctrl: i32,
    /// `SB_SPRAM256KA` `CLOCK -> DATAOUT` delay and setup times (UP5K).
    pub spram_clk_to_out: (i32, i32),
    pub spram_setup_addr: i32,
    pub spram_setup_data: i32,
    /// `SB_MAC16` combinational (unregistered) vs pipelined (`CLK -> O`) envelope.
    pub mac16_comb: (i32, i32),
    pub mac16_clk_to_o: (i32, i32),
    pub mac16_setup: i32,
    /// `ICESTORM_PLL` clock output buffer delay.
    pub pll_clk_out: (i32, i32),
    /// `SB_HFOSC` / `SB_LFOSC` internal oscillator launch delay.
    pub osc_out: (i32, i32),
    /// Routing mux delays (`icetime` / nextpnr `pipdelay` classes).
    pub pip_in_mux: i32,
    pub pip_local_mux: i32,
    pub pip_span4_h: i32,
    pub pip_span4_v: i32,
    pub pip_span12: i32,
    pub pip_sp12_to_4: i32,
    pub pip_io_span4: i32,
    pub pip_io_in: i32,
    pub pip_clk_mux: i32,
    pub pip_ce_mux: i32,
    pub pip_sr_mux: i32,
    pub pip_carry_in_mux: i32,
}

impl Ice40Timing {
    #[inline]
    pub const fn pair((min, max): (i32, i32)) -> DelayPair {
        DelayPair {
            min: DelayPs(min),
            max: DelayPs(max),
        }
    }

    #[inline]
    pub const fn pip_pair(max_ps: i32) -> DelayPair {
        DelayPair {
            min: DelayPs((max_ps * 7) / 10),
            max: DelayPs(max_ps),
        }
    }
}

/// `iCE40HX` (`timings_hx1k.txt` / `timings_hx8k.txt`) timing table.
pub(crate) const ICE40_TIMING_HX: Ice40Timing = Ice40Timing {
    lc_in_to_o: [(314, 449), (280, 400), (265, 379), (221, 316)],
    lc_in_to_lo: [(262, 374), (235, 336), (218, 311), (179, 256)],
    lc_i1_to_cout: (181, 259),
    lc_i2_to_cout: (162, 231),
    lc_cin_to_cout: (88, 126),
    lc_clk_to_q: (434, 540),
    lc_setup_in: [470, 400, 372, 274],
    lc_setup_cen: 260,
    lc_setup_sr: 295,
    io_in: (432, 617),
    io_out: (1566, 2237),
    io_oe: (1400, 2000),
    io_setup: 320,
    gb_delay: (432, 617),
    ram_clk_to_rdata: (1502, 2146),
    ram_setup_raddr: 203,
    ram_setup_waddr: 224,
    ram_setup_wdata: 161,
    ram_setup_mask: 274,
    ram_setup_ctrl: 210,
    spram_clk_to_out: (1275, 1821),
    spram_setup_addr: 268,
    spram_setup_data: 240,
    mac16_comb: (6230, 8900),
    mac16_clk_to_o: (1400, 2000),
    mac16_setup: 450,
    pll_clk_out: (210, 300),
    osc_out: (280, 400),
    pip_in_mux: 259,
    pip_local_mux: 330,
    pip_span4_h: 316,
    pip_span4_v: 372,
    pip_span12: 540,
    pip_sp12_to_4: 449,
    pip_io_span4: 323,
    pip_io_in: 259,
    pip_clk_mux: 309,
    pip_ce_mux: 603,
    pip_sr_mux: 463,
    pip_carry_in_mux: 196,
};

/// `iCE40LP` (`timings_lp1k.txt` / `timings_lp8k.txt`) timing table.
pub(crate) const ICE40_TIMING_LP: Ice40Timing = Ice40Timing {
    lc_in_to_o: [(463, 662), (412, 589), (391, 558), (326, 465)],
    lc_in_to_lo: [(386, 552), (346, 495), (321, 458), (264, 377)],
    lc_i1_to_cout: (267, 382),
    lc_i2_to_cout: (239, 341),
    lc_cin_to_cout: (130, 186),
    lc_clk_to_q: (504, 796),
    lc_setup_in: [693, 589, 548, 403],
    lc_setup_cen: 384,
    lc_setup_sr: 435,
    io_in: (637, 910),
    io_out: (2308, 3297),
    io_oe: (2065, 2950),
    io_setup: 470,
    gb_delay: (637, 910),
    ram_clk_to_rdata: (2214, 3163),
    ram_setup_raddr: 300,
    ram_setup_waddr: 331,
    ram_setup_wdata: 238,
    ram_setup_mask: 403,
    ram_setup_ctrl: 310,
    spram_clk_to_out: (1275, 1821),
    spram_setup_addr: 268,
    spram_setup_data: 240,
    mac16_comb: (6230, 8900),
    mac16_clk_to_o: (1400, 2000),
    mac16_setup: 450,
    pll_clk_out: (280, 400),
    osc_out: (350, 500),
    pip_in_mux: 382,
    pip_local_mux: 486,
    pip_span4_h: 465,
    pip_span4_v: 548,
    pip_span12: 796,
    pip_sp12_to_4: 662,
    pip_io_span4: 475,
    pip_io_in: 382,
    pip_clk_mux: 455,
    pip_ce_mux: 889,
    pip_sr_mux: 682,
    pip_carry_in_mux: 289,
};

/// `iCE40UP5K` (`timings_up5k.txt`) timing table.
pub(crate) const ICE40_TIMING_UP5K: Ice40Timing = Ice40Timing {
    lc_in_to_o: [(900, 1285), (862, 1232), (844, 1205), (612, 874)],
    lc_in_to_lo: [(750, 1072), (719, 1027), (703, 1004), (510, 728)],
    lc_i1_to_cout: (473, 675),
    lc_i2_to_cout: (426, 609),
    lc_cin_to_cout: (195, 278),
    lc_clk_to_q: (516, 1391),
    lc_setup_in: [1232, 1060, 980, 728],
    lc_setup_cen: 620,
    lc_setup_sr: 680,
    io_in: (343, 490),
    io_out: (538, 768),
    io_oe: (510, 730),
    io_setup: 450,
    gb_delay: (1112, 1589),
    ram_clk_to_rdata: (825, 1179),
    ram_setup_raddr: 384,
    ram_setup_waddr: 424,
    ram_setup_wdata: 305,
    ram_setup_mask: 517,
    ram_setup_ctrl: 390,
    spram_clk_to_out: (1275, 1821),
    spram_setup_addr: 268,
    spram_setup_data: 240,
    mac16_comb: (6230, 8900),
    mac16_clk_to_o: (1400, 2000),
    mac16_setup: 520,
    pll_clk_out: (280, 400),
    osc_out: (350, 500),
    pip_in_mux: 662,
    pip_local_mux: 1099,
    pip_span4_h: 543,
    pip_span4_v: 649,
    pip_span12: 1232,
    pip_sp12_to_4: 848,
    pip_io_span4: 742,
    pip_io_in: 662,
    pip_clk_mux: 927,
    pip_ce_mux: 702,
    pip_sr_mux: 636,
    pip_carry_in_mux: 556,
};
