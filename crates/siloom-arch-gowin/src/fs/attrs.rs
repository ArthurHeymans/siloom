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
        let attr = id(self.space.attrs, attr)
            .ok_or_else(|| err(format!("unknown {} attribute {attr}", self.space.table)))?;
        let feature = self
            .rows
            .iter()
            .find(|(k, _)| k[0].as_u64() == Some(attr) && k[1].as_u64() == Some(value))
            .and_then(|(_, v)| v.as_i64());
        self.ids.extend(feature);
        Ok(feature.is_some())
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
        ("PADDI", 24), ("PULL_STRENGTH", 50), ("IOB_UNKNOWN51", 51), ("IOB_UNKNOWN67", 67),
    ],
    values: &[
        ("LVCMOS12", 29), ("LVCMOS15", 30), ("LVCMOS18", 31), ("LVCMOS25", 32), ("LVCMOS33", 33),
        ("LVCMOS_D", 34), ("LVDS25", 42), ("LVDS25E", 43), ("PCI33", 51), ("TRIMUX", 79), ("PADDI", 80),
        ("0", 82), ("1", 83), ("1.2", 87), ("1.5", 89), ("1.8", 90), ("2.5", 92), ("3.3", 93),
        ("2", 95), ("4", 96), ("6", 97), ("8", 98), ("12", 99), ("16", 100), ("24", 102), ("ON", 107),
        ("OFF", 108), ("DOWN", 113), ("KEEPER", 114), ("NONE", 115), ("UP", 116), ("FAST", 117),
        ("SLOW", 118), ("3", 136), ("MEDIUM", 186), ("STRONG", 188),
        ("DISELMUX", 263), ("INCK_II", 266),
    ],
};
