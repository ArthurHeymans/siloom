//! Wire classification and scalar token parsers for IceStorm chipdb files.

use super::{CBit, Ice40Error};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum WireClass {
    Other,
    Global,
    Glb2Local,
    Fabout,
    Span4H,
    Span4V,
    Span12,
    Local,
    LcIn,
    CarryOut,
    CarryInMux,
    Clk,
    IpClk,
    Cen,
    Sr,
    IoOut,
}

impl WireClass {
    pub(super) fn from_segment(name: &str) -> Self {
        if name.starts_with("glb_netwk_") {
            Self::Global
        } else if name.starts_with("glb2local_") {
            Self::Glb2Local
        } else if name == "fabout" {
            Self::Fabout
        } else if name.starts_with("sp12_")
            || name.starts_with("span12_horz_")
            || name.starts_with("span12_vert_")
        {
            Self::Span12
        } else if name.starts_with("sp4_h_") || name.starts_with("span4_horz_") {
            Self::Span4H
        } else if name.starts_with("sp4_v_")
            || name.starts_with("sp4_r_v_")
            || name.starts_with("span4_vert_")
        {
            Self::Span4V
        } else if name.starts_with("local_") {
            Self::Local
        } else if name == "clk" {
            Self::IpClk
        } else if name == "lutff_global/clk"
            || name == "io_global/inclk"
            || name == "io_global/outclk"
            || name == "ram/RCLK"
            || name == "ram/WCLK"
        {
            Self::Clk
        } else if name == "lutff_global/cen"
            || name == "io_global/cen"
            || name == "ram/RCLKE"
            || name == "ram/WCLKE"
        {
            Self::Cen
        } else if name == "lutff_global/s_r"
            || name == "io_global/latch"
            || name == "ram/RE"
            || name == "ram/WE"
        {
            Self::Sr
        } else if name == "carry_in_mux" {
            Self::CarryInMux
        } else if name == "carry_in" || (name.starts_with("lutff_") && name.ends_with("/cout")) {
            Self::CarryOut
        } else if (name.starts_with("lutff_") && name.contains("/in_"))
            || name.starts_with("ram/MASK_")
            || name.starts_with("ram/RADDR_")
            || name.starts_with("ram/WADDR_")
            || name.starts_with("ram/WDATA_")
        {
            Self::LcIn
        } else if name.starts_with("io_")
            && (name.contains("/D_OUT_") || name.ends_with("/OUT_ENB"))
        {
            Self::IoOut
        } else {
            Self::Other
        }
    }

    pub(super) fn priority(self) -> u8 {
        match self {
            Self::Other => 0,
            Self::Local => 1,
            Self::Span4H | Self::Span4V => 2,
            Self::Span12 => 3,
            Self::LcIn | Self::IoOut => 4,
            Self::CarryOut | Self::CarryInMux => 5,
            Self::Cen | Self::Sr => 6,
            Self::IpClk => 7,
            Self::Clk => 8,
            Self::Fabout => 9,
            Self::Glb2Local => 10,
            Self::Global => 11,
        }
    }
}

pub(super) fn should_index_wire_name(wname: &str) -> bool {
    !(wname.starts_with("sp4_")
        || wname.starts_with("sp12_")
        || wname.starts_with("span4_")
        || wname.starts_with("span12_")
        || wname.starts_with("local_")
        || wname.starts_with("logic_op_"))
}

pub(super) fn parse_u8(tok: &str, line: usize, ctx: &str) -> Result<u8, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid u8 for {ctx}: `{tok}`"),
    })
}

pub(super) fn parse_u16(tok: &str, line: usize, ctx: &str) -> Result<u16, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid u16 for {ctx}: `{tok}`"),
    })
}

pub(super) fn parse_u32(tok: &str, line: usize, ctx: &str) -> Result<u32, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid u32 for {ctx}: `{tok}`"),
    })
}

pub(super) fn parse_usize(tok: &str, line: usize, ctx: &str) -> Result<usize, Ice40Error> {
    tok.parse().map_err(|_| Ice40Error::ChipDbParse {
        line,
        msg: format!("invalid usize for {ctx}: `{tok}`"),
    })
}

pub(super) fn parse_cbit(tok: &str, line: usize) -> Result<CBit, Ice40Error> {
    let rest = tok
        .strip_prefix('B')
        .ok_or_else(|| Ice40Error::ChipDbParse {
            line,
            msg: format!("expected B<row>[<col>], got `{tok}`"),
        })?;
    let (row_s, col_rest) = rest
        .split_once('[')
        .ok_or_else(|| Ice40Error::ChipDbParse {
            line,
            msg: format!("missing `[` in cbit `{tok}`"),
        })?;
    let col_s = col_rest
        .strip_suffix(']')
        .ok_or_else(|| Ice40Error::ChipDbParse {
            line,
            msg: format!("missing `]` in cbit `{tok}`"),
        })?;
    Ok(CBit {
        row: parse_u8(row_s, line, "cbit row")?,
        col: parse_u8(col_s, line, "cbit col")?,
    })
}

pub(super) fn format_part_name(device_code: &str) -> String {
    match device_code {
        "5k" => "iCE40UP5K".into(),
        "3k" => "iCE40UP3K".into(),
        "u4k" => "iCE40U4K".into(),
        "384" => "iCE40LP384".into(),
        "lm4k" => "iCE40LM4K".into(),
        other => format!("iCE40{}", other.to_uppercase()),
    }
}

pub(super) fn is_config_bit_target(target: &str) -> bool {
    target.starts_with("CBIT_")
        || target.starts_with("PLLCONFIG_")
        || target.starts_with("cbit2usealt_in_")
        || target.starts_with("SDA_")
}

pub(super) fn extra_cell_bel_kind(cell_type: &str) -> String {
    match cell_type {
        "PLL" => "ICESTORM_PLL".into(),
        "SPRAM" => "SB_SPRAM256KA".into(),
        "MAC16" => "SB_MAC16".into(),
        "HFOSC" => "SB_HFOSC".into(),
        "LFOSC" => "SB_LFOSC".into(),
        "WARMBOOT" => "SB_WARMBOOT".into(),
        "RGBA_DRV" => "SB_RGBA_DRV".into(),
        other => other.to_owned(),
    }
}
