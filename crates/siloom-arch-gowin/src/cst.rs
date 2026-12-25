//! Strict Gowin `.cst` constraint parser (`IO_LOC` and `IO_PORT`).

use crate::GowinError;
use rustc_hash::FxHashMap;
use siloom_board::constraints::{CstDirectiveKind, parse_gowin_cst_directives};
use std::collections::BTreeMap;

/// Strict Gowin `.cst` constraint parser (`IO_LOC`, `IO_PORT`, `CLOCK_LOC`, and `INS_LOC`).
#[derive(Debug, Default, Clone)]
pub struct GowinCst {
    pub port_to_pin: BTreeMap<String, String>,
    /// Optional negative-side pin for differential `IO_LOC "<port>" P,N;` constraints.
    pub port_to_pin_n: BTreeMap<String, String>,
    /// Per-port `IO_PORT` electrical attributes (uppercased `KEY -> VALUE`, e.g. `IO_TYPE -> LVCMOS33`).
    pub port_attrs: BTreeMap<String, BTreeMap<String, String>>,
    /// Per-net/port `CLOCK_LOC` target (e.g. `BUFG`, `LOCAL_CLOCK`).
    pub clock_locs: BTreeMap<String, String>,
    /// Instance location constraints (`INS_LOC "<hier_name>" <site>;`, e.g. `PLL_L[0]`).
    pub ins_locs: BTreeMap<String, String>,
    /// Analog input pairs (`USE_ADC_SRC bus1 IOR20;`) as bus and pad pair.
    pub adc_sources: Vec<(u8, String)>,
    /// Release GW5A dual-purpose I2C pins as GPIO (`PINCFG.I2C`).
    pub i2c_as_gpio: bool,
    /// Release GW5A dual-purpose SSPI pins as GPIO (`PINCFG.SSPI`).
    pub sspi_as_gpio: bool,
    /// Route unpaired DFF `D` inputs directly through `SEL{i} -> XD{i}` instead of
    /// inserting passthrough `LUT1`s (requires Apycula `ff_d_from_sel` support).
    pub ff_d_from_sel: bool,
}

impl GowinCst {
    pub fn parse(src: &str) -> Result<Self, GowinError> {
        let mut out = Self::default();
        let mut used_pins: FxHashMap<String, String> = FxHashMap::default();
        for dir in parse_gowin_cst_directives(src) {
            let line = dir.line;
            match dir.kind {
                CstDirectiveKind::IoLoc { port, pins } => {
                    if out.port_to_pin.contains_key(&port) {
                        return Err(GowinError::CstParse {
                            line,
                            msg: format!("duplicate IO_LOC for port `{port}`"),
                        });
                    }
                    let pin_p = pins[0].clone();
                    let pin_n = pins.get(1).cloned();
                    if let Some(prev) = used_pins.get(&pin_p) {
                        return Err(GowinError::CstParse {
                            line,
                            msg: format!("duplicate IO_LOC for pin `{pin_p}` (already `{prev}`)"),
                        });
                    }
                    used_pins.insert(pin_p.clone(), port.clone());
                    out.port_to_pin.insert(port.clone(), pin_p);
                    if let Some(pin_n) = pin_n {
                        if let Some(prev) = used_pins.get(&pin_n) {
                            return Err(GowinError::CstParse {
                                line,
                                msg: format!(
                                    "duplicate IO_LOC for pin `{pin_n}` (already `{prev}`)"
                                ),
                            });
                        }
                        used_pins.insert(pin_n.clone(), port.clone());
                        out.port_to_pin_n.insert(port, pin_n);
                    }
                }
                CstDirectiveKind::IoPort { port, attrs } => {
                    let entry = out.port_attrs.entry(port.clone()).or_default();
                    for item in attrs {
                        let (key, val) = item.map_err(|msg| GowinError::CstParse { line, msg })?;
                        if entry.insert(key.clone(), val).is_some() {
                            return Err(GowinError::CstParse {
                                line,
                                msg: format!("duplicate IO_PORT key `{key}` for port `{port}`"),
                            });
                        }
                    }
                }
                CstDirectiveKind::ClockLoc { net, target } => {
                    out.clock_locs.insert(net, target);
                }
                CstDirectiveKind::InsLoc { instance, site } => {
                    if out.ins_locs.contains_key(&instance) {
                        return Err(GowinError::CstParse {
                            line,
                            msg: format!("duplicate INS_LOC constraint for instance `{instance}`"),
                        });
                    }
                    out.ins_locs.insert(instance, site);
                }
                CstDirectiveKind::AdcSource { bus, site } => out.adc_sources.push((bus, site)),
                CstDirectiveKind::Unknown { raw, .. } => {
                    return Err(GowinError::CstParse {
                        line,
                        msg: format!(
                            "expected `IO_LOC`, `IO_PORT`, `CLOCK_LOC`, `INS_LOC`, or `USE_ADC_SRC` constraint, got `{raw}`"
                        ),
                    });
                }
                CstDirectiveKind::SyntaxError { message, .. } => {
                    return Err(GowinError::CstParse { line, msg: message });
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cst_parser_accepts_io_loc_and_rejects_duplicates() {
        let cst = GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"y\" 10; // comment").unwrap();
        assert_eq!(cst.port_to_pin["a"], "3");
        assert_eq!(cst.port_to_pin["y"], "10");
        assert!(GowinCst::parse("IO_LOC \"a\" 3;\nIO_LOC \"b\" 3;").is_err());
    }

    #[test]
    fn cst_parser_parses_io_port_and_rejects_bad_or_duplicate_keys() {
        let cst = GowinCst::parse(
            "IO_LOC \"a\" 3;\n\
                 IO_PORT \"a\" IO_TYPE=LVCMOS33 PULL_MODE=UP DRIVE=8;\n\
                 IO_PORT \"a\" slew_rate=fast; // second line with distinct key\n",
        )
        .unwrap();
        assert_eq!(cst.port_to_pin["a"], "3");
        let attrs = &cst.port_attrs["a"];
        assert_eq!(attrs["IO_TYPE"], "LVCMOS33");
        assert_eq!(attrs["PULL_MODE"], "UP");
        assert_eq!(attrs["DRIVE"], "8");
        assert_eq!(attrs["SLEW_RATE"], "FAST");

        // Duplicate key on same port fails closed.
        let err =
            GowinCst::parse("IO_PORT \"a\" IO_TYPE=LVCMOS33;\nIO_PORT \"a\" io_type=LVCMOS18;")
                .unwrap_err()
                .to_string();
        assert!(err.contains("duplicate IO_PORT key"), "{err}");

        // CLOCK_LOC is accepted (with or without trailing semicolon).
        let clk_cst =
            GowinCst::parse("CLOCK_LOC \"clk\" BUFG\nCLOCK_LOC \"spi_clk\" LOCAL_CLOCK;").unwrap();
        assert_eq!(clk_cst.clock_locs["clk"], "BUFG");
        assert_eq!(clk_cst.clock_locs["spi_clk"], "LOCAL_CLOCK");

        // INS_LOC and differential pin-pair IO_LOC are accepted.
        let ddr_cst = GowinCst::parse(
            "INS_LOC \"pll/rpll_inst\" PLL_L[0];\nIO_LOC \"DDR3_CK\" J1,J3;\nIO_PORT \"DDR3_CK\" IO_TYPE=SSTL15D;",
        )
        .unwrap();
        assert_eq!(ddr_cst.ins_locs["pll/rpll_inst"], "PLL_L[0]");
        assert_eq!(ddr_cst.port_to_pin["DDR3_CK"], "J1");
        assert_eq!(ddr_cst.port_to_pin_n["DDR3_CK"], "J3");

        // Unknown statement or malformed KV fails closed.
        assert!(GowinCst::parse("UNKNOWN_CMD \"u0\" R1C1;").is_err());
        assert!(GowinCst::parse("IO_PORT \"a\" BADTOKEN;").is_err());
        assert!(GowinCst::parse("IO_PORT \"a\" KEY=;").is_err());
    }
}
