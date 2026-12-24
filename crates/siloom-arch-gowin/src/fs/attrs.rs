//! Attribute names of the fuse tables. The database's `logicinfo` maps an
//! `(attribute, value)` pair to the feature number that the tile tables use.
//! These pairs are the vendor's own and do not change between databases, while
//! feature numbers do. Names and numbers follow Apycula's `attrids.py` (MIT).
use super::{Result, err, map};

/// Names in one `logicinfo` table.
pub(super) struct Space {
    table: &'static str,
    attrs: &'static [(&'static str, u16)],
    values: &'static [(&'static str, u16)],
}
fn id(names: &[(&str, u16)], name: &str) -> Option<u64> {
    names
        .iter()
        .find(|(n, _)| *n == name)
        .map(|&(_, id)| u64::from(id))
}

/// Features selected for one block.
pub(super) struct Features<'a> {
    space: &'static Space,
    rows: &'a [(super::Value, super::Value)],
    pub ids: Vec<i64>,
}
impl<'a> Features<'a> {
    pub fn new(db: &'a super::Value, space: &'static Space) -> Result<Self> {
        Ok(Self {
            space,
            rows: map(&db["logicinfo"][space.table])?,
            ids: Vec::new(),
        })
    }
    /// Select a named value. Returns whether the device has a feature for it.
    /// It has none for a value that the hardware takes when no fuse is set.
    pub fn set(&mut self, attr: &str, value: &str) -> Result<bool> {
        let value = id(self.space.values, value)
            .ok_or_else(|| err(format!("unknown {} value {attr}={value}", self.space.table)))?;
        self.number(attr, value)
    }
    /// Select a value that the tables list by number, such as a divider.
    pub fn number(&mut self, attr: &str, value: u64) -> Result<bool> {
        self.signed(attr, i64::try_from(value).map_err(err)?)
    }
    pub fn signed(&mut self, attr: &str, value: i64) -> Result<bool> {
        let attr = id(self.space.attrs, attr)
            .ok_or_else(|| err(format!("unknown {} attribute {attr}", self.space.table)))?;
        Ok(self.pair(attr, value))
    }
    fn pair(&mut self, attr: u64, value: i64) -> bool {
        let feature = self
            .rows
            .iter()
            .find(|(k, _)| k[0].as_u64() == Some(attr) && k[1].as_i64() == Some(value))
            .and_then(|(_, v)| v.as_i64());
        self.ids.extend(feature);
        feature.is_some()
    }
    /// Select a value of attribute `base + offset`, in a run of numbered ones.
    pub fn numbered(&mut self, base: u64, offset: u64, value: &str) -> Result<()> {
        let value = id(self.space.values, value).ok_or_else(|| err("unknown value"))?;
        self.pair(base + offset, value as i64);
        Ok(())
    }
    /// Select a design's value, which must exist unless it is the default.
    pub fn require(&mut self, attr: &str, value: u64, default: u64) -> Result<()> {
        if !self.number(attr, value)? && value != default {
            return Err(err(format!(
                "{} has no {attr} setting {value}",
                self.space.table
            )));
        }
        Ok(())
    }
}

#[rustfmt::skip]
pub(super) static BSRAM: Space = Space {
    table: "BSRAM",
    attrs: &[
        ("CEMUX_CEA", 0), ("CEMUX_CEB", 1), ("CLKMUX_CLKA", 2), ("CLKMUX_CLKB", 3), ("CSA2", 4),
        ("CSA_0", 5), ("CSA_1", 6), ("CSA_2", 7), ("CSB2", 8), ("CSB_0", 9), ("CSB_1", 10),
        ("CSB_2", 11), ("DBLWA", 12), ("DBLWB", 13), ("GSR", 14), ("MODE", 15), ("OUTREG_ASYNC", 16),
        ("OUTREG_CEA", 17), ("OUTREG_CEB", 18), ("PORTB_IBEH", 19), ("REGSET_RSTA", 20),
        ("REGSET_RSTB", 21), ("SYNC", 23), ("WEMUX_WEA", 24), ("WEMUX_WEB", 25), ("DPA_DATA_WIDTH", 26),
        ("DPB_DATA_WIDTH", 27), ("DPA_BEHB", 28), ("DPA_BELB", 29), ("DPA_MODE", 30),
        ("DPA_REGMODE", 31), ("DPB_BEHB", 32), ("DPB_BELB", 33), ("DPB_MODE", 34), ("DPB_REGMODE", 35),
        ("SDPA_DATA_WIDTH", 36), ("SDPB_DATA_WIDTH", 37), ("SDPA_BEHB", 38), ("SDPA_BELB", 39),
        ("SDPA_MODE", 40), ("SDPA_REGMODE", 41), ("SDPB_BEHB", 42), ("SDPB_BELB", 43),
        ("SDPB_MODE", 44), ("SDPB_REGMODE", 45), ("SPA_DATA_WIDTH", 46), ("SPB_DATA_WIDTH", 47),
        ("SPA_BEHB", 48), ("SPA_BELB", 49), ("SPB_BEHB", 50), ("SPB_BELB", 51), ("SPA_MODE", 52),
        ("SPA_REGMODE", 53), ("SPB_MODE", 54), ("SPB_REGMODE", 55), ("ROMA_DATA_WIDTH", 56),
        ("ROMB_DATA_WIDTH", 57), ("ROMA_BEHB", 59), ("ROMA_BELB", 60), ("ROMA_REGMODE", 61),
        ("ROMB_REGMODE", 62), ("ROMB_BELB", 63), ("ROMA_MODE", 64), ("ROMB_MODE", 65),
        ("ROMB_BEHB", 66),
    ],
    values: &[
        ("UNKNOWN", 0), ("INV", 1), ("ENABLE", 2), ("SET", 3), ("X36", 4), ("1", 5), ("2", 6), ("4", 7),
        ("9", 8), ("16", 9), ("RBW", 10), ("WT", 11), ("OUTREG", 12), ("DISABLE", 13), ("RESET", 14),
    ],
};

#[rustfmt::skip]
pub(super) static PLL: Space = Space {
    table: "PLL",
    attrs: &[
        ("FLDCOUNT", 16), ("FLOCK", 17), ("FLTOP", 18), ("KVCO", 28), ("PDN", 35), ("PLOCK", 37),
        ("PWDEN", 39), ("A_IDIV_SEL", 109), ("A_FBDIV_SEL", 110), ("A_ICP_SEL", 111),
        ("A_LPF_RES_SEL", 112), ("A_MDIV_SEL", 113), ("A_ODIV0_SEL", 114), ("A_ODIV1_SEL", 115),
        ("A_ODIV2_SEL", 116), ("A_ODIV3_SEL", 117), ("A_ODIV4_SEL", 118), ("A_ODIV5_SEL", 119),
        ("A_ODIV6_SEL", 120), ("A_RESET_I_EN", 121), ("A_RESET_EN", 122), ("A_RESET_O_EN", 123),
        ("A_LPF_CAP_SEL", 130), ("A_MDIV_FRAC_SEL", 139), ("A_ODIV0_FRAC_SEL", 140),
        ("A_CLKOUT0_DT_DIR", 142), ("A_CLKOUT0_DT_STEP", 143), ("A_CLKOUT1_DT_DIR", 145),
        ("A_CLKOUT1_DT_STEP", 146), ("A_CLKOUT2_DT_DIR", 148), ("A_CLKOUT2_DT_STEP", 149),
        ("A_CLKOUT3_DT_DIR", 151), ("A_CLKOUT3_DT_STEP", 152), ("A_CLKOUT0_EN", 153),
        ("A_CLKOUT1_EN", 154), ("A_CLKOUT2_EN", 155), ("A_CLKOUT3_EN", 156), ("A_CLKOUT4_EN", 157),
        ("A_CLKOUT5_EN", 158), ("A_CLKOUT6_EN", 159), ("A_CLK0_OUT_SEL", 160), ("A_CLK0_IN_SEL", 161),
        ("A_CLK1_OUT_SEL", 162), ("A_CLK1_IN_SEL", 163), ("A_CLK2_OUT_SEL", 164),
        ("A_CLK2_IN_SEL", 165), ("A_CLK3_OUT_SEL", 166), ("A_CLK3_IN_SEL", 167),
        ("A_CLK4_OUT_SEL", 168), ("A_CLK4_IN_SEL", 169), ("A_CLK5_OUT_SEL", 170),
        ("A_CLK5_IN_SEL", 171), ("A_CLK6_OUT_SEL", 172), ("A_CLK6_IN_SEL", 173),
        ("A_CLKFBOUT_PE_COARSE", 174), ("A_CLKFBOUT_PE_FINE", 175), ("A_CLKOUT0_PE_COARSE", 176),
        ("A_CLKOUT0_PE_FINE", 177), ("A_CLKOUT1_PE_COARSE", 178), ("A_CLKOUT1_PE_FINE", 179),
        ("A_CLKOUT2_PE_COARSE", 180), ("A_CLKOUT2_PE_FINE", 181), ("A_CLKOUT3_PE_COARSE", 182),
        ("A_CLKOUT3_PE_FINE", 183), ("A_CLKOUT4_PE_COARSE", 184), ("A_CLKOUT4_PE_FINE", 185),
        ("A_CLKOUT5_PE_COARSE", 186), ("A_CLKOUT5_PE_FINE", 187), ("A_CLKOUT6_PE_COARSE", 188),
        ("A_CLKOUT6_PE_FINE", 189), ("A_DYN_DPA_EN", 190), ("A_DYN_PE0_SEL", 191),
        ("A_DYN_PE1_SEL", 192), ("A_DYN_PE2_SEL", 193), ("A_DYN_PE3_SEL", 194), ("A_DYN_PE4_SEL", 195),
        ("A_DYN_PE5_SEL", 196), ("A_DYN_PE6_SEL", 197), ("A_DE0_EN", 198), ("A_DE1_EN", 199),
        ("A_DE2_EN", 200), ("A_DE3_EN", 201), ("A_DE4_EN", 202), ("A_DE5_EN", 203), ("A_DE6_EN", 204),
        ("A_SSC_EN", 207), ("A_CLKIN_SEL", 208), ("A_CLKFB_SEL", 209), ("A_GMC_SEL", 212),
        ("A_VR_EN", 213),
    ],
    values: &[
        ("FALSE", 0), ("DISABLE", 2), ("ENABLE", 3), ("CLKFB2", 12), ("CLKIN0", 18), ("R1", 23),
        ("R2", 24), ("R3", 25), ("R4", 26), ("R5", 27), ("R6", 28), ("R7", 29), ("CASCADE", 45),
        ("TRUE", 50), ("A_BYPASS", 51),
    ],
};

#[rustfmt::skip]
pub(super) static IOB: Space = Space {
    table: "IOB",
    attrs: &[
        ("IO_TYPE", 0), ("SLEWRATE", 1), ("PULLMODE", 2), ("DRIVE", 3), ("OPENDRAIN", 4),
        ("HYSTERESIS", 5), ("CLAMP", 6), ("DIFFRESISTOR", 7), ("SINGLERESISTOR", 8), ("VREF", 9),
        ("BANK_VCCIO", 10), ("LVDS_OUT", 16), ("PERSISTENT", 20), ("ODMUX", 22), ("ODMUX_1", 23),
        ("PADDI", 24), ("TRI_MUX", 27), ("PULL_STRENGTH", 50), ("IOB_UNKNOWN51", 51), ("IOB_UNKNOWN60", 60), ("IOB_UNKNOWN61", 61),
        ("IOB_UNKNOWN67", 67), ("IOB_GW5_ADC_IN", 68), ("IOB_GW5_ADC_DYN_IN", 69),
    ],
    values: &[
        ("LVCMOS12", 29), ("LVCMOS15", 30), ("LVCMOS18", 31), ("LVCMOS25", 32), ("LVCMOS33", 33),
        ("LVDS25", 42), ("PCI33", 51), ("ENABLE", 78), ("TRIMUX", 79), ("PADDI", 80),
        ("0", 82), ("1", 83), ("1.2", 87), ("1.5", 89), ("1.8", 90), ("2.5", 92), ("3.3", 93),
        ("2", 95), ("4", 96), ("6", 97), ("8", 98), ("12", 99), ("16", 100), ("24", 102), ("ON", 107),
        ("OFF", 108), ("DOWN", 113), ("KEEPER", 114), ("NONE", 115), ("UP", 116), ("FAST", 117),
        ("SLOW", 118), ("TMDDR", 123), ("3", 136), ("MEDIUM", 186), ("STRONG", 188),
        ("DISELMUX", 263), ("INCK_II", 266),
    ],
};

#[rustfmt::skip]
pub(super) static OSC: Space = Space {
    table: "OSC",
    attrs: &[
        ("MCLKCIB", 0), ("MCLKCIB_EN", 4),
    ],
    values: &[
        ("ENABLE", 1),
    ],
};

#[rustfmt::skip]
pub(super) static DSP: Space = Space {
    table: "5A_DSP",
    attrs: &[
        ("PSEL_IREG_CE", 0), ("PSEL_IREG_CLK", 1), ("PSEL_IREG_RESET", 2), ("CSEL_IREG_CE", 6),
        ("CSEL_IREG_CLK", 7), ("CSEL_IREG_RESET", 8), ("CASISEL_IREG_CE", 9), ("CASISEL_IREG_CLK", 10),
        ("CASISEL_IREG_RESET", 11), ("PADDSUB_IREG_CE", 12), ("PADDSUB_IREG_CLK", 13),
        ("PADDSUB_IREG_RESET", 14), ("ACCSEL_0_IREG_CE", 15), ("ACCSEL_0_IREG_CLK", 16),
        ("ACCSEL_0_IREG_RESET", 17), ("ACCSEL_1_IREG_CE", 18), ("ACCSEL_1_IREG_CLK", 19),
        ("ACCSEL_1_IREG_RESET", 20), ("ADDSUB0_IREG_CE", 21), ("ADDSUB0_IREG_CLK", 22),
        ("ADDSUB0_IREG_RESET", 23), ("ADDSUB1_IREG_CE", 24), ("ADDSUB1_IREG_CLK", 25),
        ("ADDSUB1_IREG_RESET", 26), ("C_IREG_CE", 27), ("C_IREG_CLK", 28), ("C_IREG_RESET", 29),
        ("C_PREG_CE", 30), ("C_PREG_CLK", 31), ("C_PREG_RESET", 32), ("ACCSEL_0_PREG_CE", 39),
        ("ACCSEL_0_PREG_CLK", 40), ("ACCSEL_0_PREG_RESET", 41), ("ACCSEL_1_PREG_CE", 42),
        ("ACCSEL_1_PREG_CLK", 43), ("ACCSEL_1_PREG_RESET", 44), ("ADDSUB0_PREG_CE", 45),
        ("ADDSUB0_PREG_CLK", 46), ("ADDSUB0_PREG_RESET", 47), ("ADDSUB1_PREG_CE", 48),
        ("ADDSUB1_PREG_CLK", 49), ("ADDSUB1_PREG_RESET", 50), ("CASISEL_PREG_CE", 51),
        ("CASISEL_PREG_CLK", 52), ("CASISEL_PREG_RESET", 53), ("CSEL_PREG_CE", 54),
        ("CSEL_PREG_CLK", 55), ("CSEL_PREG_RESET", 56), ("A1REG_CE", 60), ("A1REG_CLK", 61),
        ("A1REG_RESET", 62), ("B1REG_CE", 63), ("B1REG_CLK", 64), ("B1REG_RESET", 65), ("P0REG_CE", 66),
        ("P0REG_CLK", 67), ("P0REG_RESET", 68), ("P1REG_CE", 69), ("P1REG_CLK", 70),
        ("P1REG_RESET", 71), ("A0REG_CE", 72), ("A0REG_CLK", 73), ("A0REG_RESET", 74), ("B0REG_CE", 75),
        ("B0REG_CLK", 76), ("B0REG_RESET", 77), ("MULT27X36", 97), ("MULT12_1_EN", 98),
        ("MULT12X12_EN", 99), ("MULT_RESET_MODE", 100), ("FB_PREG_EN", 101), ("SOA_PREG_EN", 102),
        ("DYN_P_ADDSUB", 103), ("P_ADDSUB", 104), ("DYN_A_SEL", 105), ("A_SEL", 106),
        ("DYN_P_SEL", 107), ("P_SEL", 108), ("DYN_C_SEL", 109), ("C_SEL", 110), ("DYN_CASI_SEL", 111),
        ("CASI_SEL", 112), ("DYN_ACC_SEL", 113), ("ACC_SEL", 114), ("DYN_ADD_SUB_0", 115),
        ("ADD_SUB_0", 116), ("DYN_ADD_SUB_1", 117), ("ADD_SUB_1", 118), ("CASO", 119), ("ALU", 120),
        ("ALU_OP0_MUX", 122), ("CE0_MUX", 123), ("CE1_MUX", 124), ("O0REG_CLK", 173),
        ("O1REG_CLK", 174), ("O0REG_CE", 175), ("O1REG_CE", 176), ("O0REG_RESET", 177),
        ("O1REG_RESET", 178),
    ],
    values: &[
        ("BYPASS", 0), ("CE0", 0), ("RESET0", 0), ("SYNC", 0), ("1", 1), ("0", 2), ("CE1", 3),
        ("CLK0", 4), ("CLK1", 5), ("RESET1", 6), ("ASYNC", 8), ("ENABLE", 9), ("TRUE", 11),
        ("FALSE", 12), ("MULT0", 13), ("CE0_IN", 19), ("CE1_IN", 20),
    ],
};

#[rustfmt::skip]
pub(super) static IOLOGIC: Space = Space {
    table: "IOLOGIC",
    attrs: &[
        ("INMODE", 0), ("OUTMODE", 1), ("GSR", 5), ("CLKOMUX_CLK", 15), ("LSRMUX_LSR", 19),
        ("LSRIMUX_0", 20), ("LSROMUX_0", 21), ("CLKIMUX", 56), ("CLKOMUX", 57), ("OUTCLK", 58),
        ("FCLKSEL5", 74), ("FCLKSEL0", 79), ("WRFCLKSEL", 84), ("FCLKSEL1", 85), ("FCLKSEL2", 86),
        ("OCLKCE", 93), ("FCLKSEL6", 97), ("FCLKSEL7", 98), ("TXCLK_POL", 116), ("HWL", 117),
        ("FCLKSEL3", 129), ("FCLKSEL4", 130),
        ("CLKIMUX_1", 12), ("CLKOMUX_1", 14), ("CLKIMUX_CLK", 13), ("CEIMUX_1", 9), ("CEOMUX_1", 10), ("IREG_INREGMODE", 25), ("OREG_OUTREGMODE", 27), ("TREG_OUTREGMODE", 30), ("SRMODE", 2), ("IREG_REGSET", 26), ("OREG_REGSET", 28),
    ],
    values: &[
        ("0", 1), ("1", 2), ("SIG", 4), ("IDDRX1", 9), ("IDDRX2", 10), ("IDDRX4", 11), ("IDDRX5", 12),
        ("ODDRX1", 13), ("ODDRX2", 14), ("ODDRX4", 15), ("ODDRX5", 16), ("DDRENABLE", 36),
        ("ENGSR", 45), ("ENABLE", 61), ("LVDSOUT", 74), ("LVDSIN", 75), ("HCLK0", 79), ("HCLK1", 80),
        ("HCLK2", 81), ("HCLK3", 82), ("HCLK0_", 86), ("CE", 91), ("HCLK1_", 93), ("UNK102", 102),
        ("TRUE", 107), ("HCLK2_", 114), ("HCLK3_", 115),
        ("INV", 3), ("LATCH", 54), ("OREG", 49), ("LSR_OVER_CE", 52), ("SET", 55),
    ],
};

#[rustfmt::skip]
pub(super) static HCLK: Space = Space {
    table: "HCLK",
    attrs: &[
        ("HCLKDIV0_DIV", 14), ("HCLKDIV1_DIV", 16), ("HCLKDIV2_DIV", 29), ("HCLKDIV3_DIV", 31),
    ],
    values: &[
        ("2", 13), ("3.5", 14), ("4", 15), ("5", 16), ("8", 23), ("1", 27), ("3", 28), ("6", 29),
        ("7", 30),
    ],
};

#[rustfmt::skip]
pub(super) static ADC: Space = Space {
    table: "ADC",
    attrs: &[
        ("CLK_SEL", 0), ("DIV_CTL", 1), ("PHASE_SEL", 2), ("UNK0", 3), ("ADC_EN_SEL", 4),
        ("IBIAS_CTL", 5), ("UNK1", 6), ("UNK2", 7), ("CHOP_EN", 8), ("GAIN", 9), ("CAP_CTL", 10),
        ("BUF_0_EN", 12), ("BUF_1_EN", 13), ("BUF_2_EN", 14), ("BUF_3_EN", 15), ("BUF_4_EN", 16),
        ("BUF_5_EN", 17), ("BUF_6_EN", 18), ("BUF_7_EN", 19), ("BUF_8_EN", 20), ("BUF_9_EN", 21),
        ("BUF_10_EN", 22), ("BUF_11_EN", 23), ("CSR_ADC_MODE", 32), ("CSR_VSEN_CTRL", 33),
        ("CSR_SAMPLE_CNT_SEL", 34), ("CSR_RATE_CHANGE_CTRL", 35), ("CSR_FSCAL0", 36),
        ("CSR_FSCAL1", 37), ("CSR_OFFSET", 38),
    ],
    values: &[
        ("OFF", 1027), ("ON", 1028), ("PHASE_180", 1029), ("ADC", 1030), ("CLK_CLK", 1031),
        ("UNK0", 1034), ("UNK1", 1035), ("1", 1036),
    ],
};

#[rustfmt::skip]
pub(super) static DCS: Space = Space {
    table: "DCS",
    attrs: &[
        ("2", 0), ("1", 1), ("3", 2), ("4", 3),
    ],
    values: &[
        ("FALLING", 1), ("RISING", 2), ("CLK0", 3), ("CLK1", 4), ("CLK2", 5), ("CLK3", 6),
        ("CLK0_VCC", 13), ("CLK1_VCC", 14), ("CLK2_GND", 15), ("CLK2_VCC", 16), ("CLK3_VCC", 17),
        ("CLK0_GND", 18), ("CLK1_GND", 19), ("CLK3_GND", 20), ("GND", 21), ("VCC", 22),
    ],
};
