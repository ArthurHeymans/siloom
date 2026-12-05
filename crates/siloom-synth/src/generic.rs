//! The generic primitive cells shared by the frontend and the packers.
//!
//! `siloom-frontend` lowers SystemVerilog to these cells, and every
//! architecture packer either packs them directly (Gowin) or translates them to
//! its own primitives (iCE40). The names and port conventions follow Gowin's
//! primitive library, which was the first target; the semantics below are the
//! contract, not Gowin's documentation.
//!
//! | Cell | Ports | Meaning |
//! |---|---|---|
//! | `LUT1`..`LUT4` | `I0`..`I3` -> `F`, param `INIT` | truth table, `INIT[0]` selected when all inputs are 0 (see [`siloom_ir::param::parse_lut_init`]) |
//! | `DFF*` | `CLK`, `D` -> `Q` (+ `CE`, + reset/set port) | flip-flop, see [`GenericDff`] |
//! | `ALU` | `I0`, `I1`, `I3` (tied 0), `CIN` -> `SUM`, `COUT`, param `ALU_MODE` | one bit of a carry chain; `ALU_MODE` `"0"` adds, `"1"` subtracts |
//! | `IBUF` / `OBUF` / `IOBUF` | `I` -> `O` (+ `OEN`) | top-level pad buffers (only with `FrontendOptions::io_buffers` / `iobuf_kind`) |
//! | `$siloom_sdp_ram` | `CLKA`/`CEA`/`ADA*`/`DI*`, `CLKB`/`CEB`/`ADB*`/`DO*`, params `BIT_WIDTH`, `IS_X9`, `INIT_RAM_*` | generic synchronous 18Kbit simple-dual-port block RAM lowered by target packers |
//! | `$siloom_dist_ram` | `CLK`, `WRE`, `WAD[3:0]`, `DI[3:0]`, `RAD[3:0]` -> `DO[3:0]`, params `INIT_0..INIT_3` | generic 16-deep distributed RAM lowered by target packers |
//! | `$siloom_mul` | `A[..]` * `B[..]` -> `DOUT[..]`, params `A_WIDTH`, `B_WIDTH`, `OUT_WIDTH` | generic unsigned hard multiplier lowered by target packers |

/// Generic synchronous simple-dual-port block RAM cell kind emitted by `siloom-frontend`.
pub const GENERIC_SDP_RAM: &str = "$siloom_sdp_ram";
/// Generic 16-deep distributed RAM cell kind emitted by `siloom-frontend`.
pub const GENERIC_DIST_RAM: &str = "$siloom_dist_ram";
/// Generic unsigned hard multiplier cell kind emitted by `siloom-frontend`.
/// Uses a Siloom-specific prefix so it never collides with Yosys's coarse `$mul`.
pub const GENERIC_MUL: &str = "$siloom_mul";

/// Reset/set behaviour of a generic flip-flop.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DffReset {
    None,
    /// Synchronous reset to 0 on port `RESET` (`DFFR`).
    SyncReset,
    /// Synchronous set to 1 on port `SET` (`DFFS`).
    SyncSet,
    /// Asynchronous clear to 0 on port `CLEAR` (`DFFC`).
    AsyncClear,
    /// Asynchronous preset to 1 on port `PRESET` (`DFFP`).
    AsyncPreset,
}

impl DffReset {
    /// Reset/set input port name.
    pub const fn port(self) -> Option<&'static str> {
        match self {
            Self::None => None,
            Self::SyncReset => Some("RESET"),
            Self::SyncSet => Some("SET"),
            Self::AsyncClear => Some("CLEAR"),
            Self::AsyncPreset => Some("PRESET"),
        }
    }

    /// Value the flip-flop takes while reset/set is asserted.
    pub const fn value(self) -> Option<bool> {
        match self {
            Self::None => None,
            Self::SyncReset | Self::AsyncClear => Some(false),
            Self::SyncSet | Self::AsyncPreset => Some(true),
        }
    }

    pub const fn is_async(self) -> bool {
        matches!(self, Self::AsyncClear | Self::AsyncPreset)
    }
}

/// A generic flip-flop: `DFF` + `N` (falling edge) + reset letter + `E`
/// (clock enable), e.g. `DFFNCE` = falling edge, asynchronous clear, enable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GenericDff {
    pub negedge: bool,
    pub enable: bool,
    pub reset: DffReset,
}

macro_rules! dff_kinds {
    ($($neg:literal $rst:ident $en:literal => $name:literal),* $(,)?) => {
        /// Every generic flip-flop and its cell kind.
        const DFF_KINDS: &[(GenericDff, &str)] = &[$(
            (GenericDff { negedge: $neg, enable: $en, reset: DffReset::$rst }, $name),
        )*];
    };
}

dff_kinds! {
    false None false => "DFF", false None true => "DFFE",
    true None false => "DFFN", true None true => "DFFNE",
    false SyncReset false => "DFFR", false SyncReset true => "DFFRE",
    true SyncReset false => "DFFNR", true SyncReset true => "DFFNRE",
    false SyncSet false => "DFFS", false SyncSet true => "DFFSE",
    true SyncSet false => "DFFNS", true SyncSet true => "DFFNSE",
    false AsyncClear false => "DFFC", false AsyncClear true => "DFFCE",
    true AsyncClear false => "DFFNC", true AsyncClear true => "DFFNCE",
    false AsyncPreset false => "DFFP", false AsyncPreset true => "DFFPE",
    true AsyncPreset false => "DFFNP", true AsyncPreset true => "DFFNPE",
}

impl GenericDff {
    /// Cell kind name (e.g. `"DFFNCE"`).
    pub fn kind(self) -> &'static str {
        DFF_KINDS
            .iter()
            .find(|(dff, _)| *dff == self)
            .map(|(_, name)| *name)
            .expect("DFF_KINDS covers every GenericDff")
    }

    /// Parse a generic flip-flop cell kind.
    pub fn parse(kind: &str) -> Option<Self> {
        DFF_KINDS
            .iter()
            .find(|(_, name)| *name == kind)
            .map(|(dff, _)| *dff)
    }

    /// Clock-enable port name, if any.
    pub fn enable_port(self) -> Option<&'static str> {
        self.enable.then_some("CE")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn letter(reset: DffReset) -> &'static str {
        match reset {
            DffReset::None => "",
            DffReset::SyncReset => "R",
            DffReset::SyncSet => "S",
            DffReset::AsyncClear => "C",
            DffReset::AsyncPreset => "P",
        }
    }

    #[test]
    fn dff_kinds_round_trip_and_follow_the_naming_scheme() {
        let mut n = 0;
        for reset in [
            DffReset::None,
            DffReset::SyncReset,
            DffReset::SyncSet,
            DffReset::AsyncClear,
            DffReset::AsyncPreset,
        ] {
            for negedge in [false, true] {
                for enable in [false, true] {
                    let dff = GenericDff {
                        negedge,
                        enable,
                        reset,
                    };
                    let name = format!(
                        "DFF{}{}{}",
                        if negedge { "N" } else { "" },
                        letter(reset),
                        if enable { "E" } else { "" }
                    );
                    assert_eq!(dff.kind(), name);
                    assert_eq!(GenericDff::parse(&name), Some(dff));
                    n += 1;
                }
            }
        }
        assert_eq!(n, DFF_KINDS.len());
        assert_eq!(GenericDff::parse("SB_DFF"), None);
    }
}
