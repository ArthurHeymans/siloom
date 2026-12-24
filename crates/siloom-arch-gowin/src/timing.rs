//! Speed-grade-specific Gowin silicon cell and setup/hold timing tables.

use siloom_physdb::{DelayPair, DelayPs};

/// Per-speed-grade Gowin cell arc and sequential setup/hold delays (in ps).
///
/// Stored as `(min_ps, max_ps)` pairs so it derives `rkyv::Archive` directly
/// inside [`crate::GowinNamesArchive`].
#[derive(Debug, Clone, PartialEq, Eq, rkyv::Archive, rkyv::Serialize, rkyv::Deserialize)]
pub struct GowinTiming {
    /// `LUT4` input-to-`F` delays for `I0..I3` (`a_f`, `b_f`, `c_f`, `d_f`).
    pub lut_i: [(i32, i32); 4],
    /// `ALU` `CIN -> COUT` (`fci_fco`).
    pub alu_cin_cout: (i32, i32),
    /// `ALU` `CIN -> SUM` (`fci_f0`).
    pub alu_cin_sum: (i32, i32),
    /// `ALU` `I0/I1/I3 -> COUT` (`a0_fco`, `b0_fco`, `d0_fco`).
    pub alu_i_cout: [(i32, i32); 3],
    /// `ALU` `I0/I1/I3 -> SUM` (`a_f`, `b_f`, `d_f`).
    pub alu_i_sum: [(i32, i32); 3],
    /// `DFF` `CLK -> Q` (`clk_qpos`).
    pub dff_clk_q: (i32, i32),
    /// `DFF` `D` setup time at the rising edge (`di_clksetpos`, max corner, ps).
    pub dff_setup_ps: i32,
    /// `DFFN` `D` setup time at the falling edge (`di_clksetneg`, max corner, ps).
    pub dff_setup_neg_ps: i32,
    /// Clock-enable setup at the rising edge (`ce_clksetpos`, max corner, ps).
    pub ce_setup_pos_ps: i32,
    /// Clock-enable setup at the falling edge (`ce_clksteneg`, max corner, ps).
    pub ce_setup_neg_ps: i32,
    /// Synchronous `RESET`/`SET` setup at the rising edge (`lsr_clksetpos_syn`, max corner, ps).
    pub lsr_setup_pos_ps: i32,
    /// Synchronous `RESET`/`SET` setup at the falling edge (`lsr_clksetneg_syn`, max corner, ps).
    pub lsr_setup_neg_ps: i32,
    /// `DFF` `D` hold time at the rising edge (`di_clkholdpos`, max corner, ps).
    pub dff_hold_ps: i32,
    /// `DFFN` `D` hold time at the falling edge (`di_clkholdneg`, max corner, ps).
    pub dff_hold_neg_ps: i32,
    /// Clock-enable hold at the rising edge (`ce_clkholdpos`, max corner, ps).
    pub ce_hold_pos_ps: i32,
    /// Clock-enable hold at the falling edge (`ce_clkholdneg`, max corner, ps).
    pub ce_hold_neg_ps: i32,
    /// Synchronous `RESET`/`SET` hold at the rising edge (`lsr_clkholdpos_syn`, max corner, ps).
    pub lsr_hold_pos_ps: i32,
    /// Synchronous `RESET`/`SET` hold at the falling edge (`lsr_clkholdneg_syn`, max corner, ps).
    pub lsr_hold_neg_ps: i32,
    /// Wide-LUT mux `S0 -> OF` (`m0_ofx0`).
    pub mux_sel: (i32, i32),
    /// Wide-LUT mux `I0/I1 -> OF` (`fx_ofx1`).
    pub mux_in: (i32, i32),
    /// `BSRAM` `CLK -> DO` (`clka_doa`).
    pub bram_clk_q: (i32, i32),
}

// Delays not characterized from Apycula: device-independent estimates, kept
// out of `GowinTiming` (which is archived in `.gwnames`) until they are.
/// `IBUF`/`OBUF`/`IOBUF`/`TBUF` pad buffer delay `(min, max)` ps.
pub const EST_IO_BUF: (i32, i32) = (700, 1000);
/// `RAM16SDP4` `CLK -> DO`.
pub const EST_RAM16_CLK_Q: (i32, i32) = (450, 700);
/// `MULT*`/`MULTALU*` DSP delay, any arc.
pub const EST_DSP: (i32, i32) = (1200, 1800);
/// `IOLOGIC` (`IDDR`/`ODDR`/`IDES*`/`OSER*`...) delay, any arc.
pub const EST_IOLOGIC: (i32, i32) = (300, 500);

impl Default for GowinTiming {
    fn default() -> Self {
        Self::gw1n9c_c6i5()
    }
}

impl GowinTiming {
    /// Reference Apycula GW1N-9C `C6/I5` silicon timing table (fallback for `.gwdb`
    /// text databases and unit tests).
    pub const fn gw1n9c_c6i5() -> Self {
        Self {
            lut_i: [(726, 1032), (724, 1099), (556, 822), (372, 626)],
            alu_cin_cout: (31, 57),
            alu_cin_sum: (426, 563),
            alu_i_cout: [(595, 958), (674, 1045), (302, 550)],
            alu_i_sum: [(702, 994), (517, 728), (394, 701)],
            dff_clk_q: (333, 458),
            dff_setup_ps: 400,
            dff_setup_neg_ps: 400,
            ce_setup_pos_ps: 43,
            ce_setup_neg_ps: 43,
            lsr_setup_pos_ps: 43,
            lsr_setup_neg_ps: 43,
            dff_hold_ps: 0,
            dff_hold_neg_ps: 0,
            ce_hold_pos_ps: 15,
            ce_hold_neg_ps: 15,
            lsr_hold_pos_ps: 15,
            lsr_hold_neg_ps: 15,
            mux_sel: (220, 330),
            mux_in: (100, 150),
            bram_clk_q: (600, 900),
        }
    }

    #[inline]
    pub const fn pair((min, max): (i32, i32)) -> DelayPair {
        DelayPair {
            min: DelayPs(min),
            max: DelayPs(max),
        }
    }
}
