//! Strict Gowin `.cst` constraint parser (`IO_LOC` and `IO_PORT`).

use crate::GowinError;
use rustc_hash::FxHashMap;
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
        for (idx, raw) in src.lines().enumerate() {
            let line_no = idx + 1;
            let line = raw
                .split("//")
                .next()
                .unwrap_or("")
                .trim()
                .trim_end_matches(';')
                .trim();
            if line.is_empty() {
                continue;
            }
            let toks: Vec<&str> = line.split_whitespace().collect();
            match toks[0] {
                "IO_LOC" => {
                    if toks.len() != 3 {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("expected `IO_LOC \"<port>\" <pin>;`, got `{line}`"),
                        });
                    }
                    let port = toks[1].trim_matches('"').to_owned();
                    let raw_pin = toks[2].trim_matches('"');
                    if port.is_empty() || raw_pin.is_empty() {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("empty port or pin in `{line}`"),
                        });
                    }
                    if out.port_to_pin.contains_key(&port) {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("duplicate IO_LOC for port `{port}`"),
                        });
                    }
                    let (pin_p, pin_n) = match raw_pin.split_once(',') {
                        Some((p, n)) => {
                            let p = p.trim().to_owned();
                            let n = n.trim().to_owned();
                            if p.is_empty() || n.is_empty() {
                                return Err(GowinError::CstParse {
                                    line: line_no,
                                    msg: format!("malformed differential pin pair in `{line}`"),
                                });
                            }
                            (p, Some(n))
                        }
                        None => (raw_pin.to_owned(), None),
                    };
                    if let Some(prev) = used_pins.get(&pin_p) {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("duplicate IO_LOC for pin `{pin_p}` (already `{prev}`)"),
                        });
                    }
                    used_pins.insert(pin_p.clone(), port.clone());
                    out.port_to_pin.insert(port.clone(), pin_p);
                    if let Some(pin_n) = pin_n {
                        if let Some(prev) = used_pins.get(&pin_n) {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!(
                                    "duplicate IO_LOC for pin `{pin_n}` (already `{prev}`)"
                                ),
                            });
                        }
                        used_pins.insert(pin_n.clone(), port.clone());
                        out.port_to_pin_n.insert(port, pin_n);
                    }
                }
                "IO_PORT" => {
                    if toks.len() < 3 {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!(
                                "expected `IO_PORT \"<port>\" KEY=VALUE ...;`, got `{line}`"
                            ),
                        });
                    }
                    let port = toks[1].trim_matches('"').to_owned();
                    if port.is_empty() {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("empty port name in `{line}`"),
                        });
                    }
                    let entry = out.port_attrs.entry(port.clone()).or_default();
                    for &kv in &toks[2..] {
                        let Some((raw_k, raw_v)) = kv.split_once('=') else {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!(
                                    "expected `KEY=VALUE` in IO_PORT for `{port}`, got `{kv}`"
                                ),
                            });
                        };
                        let key = raw_k.trim_matches('"').to_ascii_uppercase();
                        let val = raw_v.trim_matches('"').to_ascii_uppercase();
                        if key.is_empty() || val.is_empty() {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!("empty key or value in IO_PORT `{kv}` for `{port}`"),
                            });
                        }
                        if entry.insert(key.clone(), val).is_some() {
                            return Err(GowinError::CstParse {
                                line: line_no,
                                msg: format!("duplicate IO_PORT key `{key}` for port `{port}`"),
                            });
                        }
                    }
                }
                "CLOCK_LOC" => {
                    if toks.len() < 3 {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("expected `CLOCK_LOC \"<net>\" <target>;`, got `{line}`"),
                        });
                    }
                    let net = toks[1].trim_matches('"').to_owned();
                    let target = toks[2].trim_matches('"').to_ascii_uppercase();
                    if net.is_empty() || target.is_empty() {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("empty net or target in `{line}`"),
                        });
                    }
                    out.clock_locs.insert(net, target);
                }
                "INS_LOC" => {
                    if toks.len() != 3 {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("expected `INS_LOC \"<instance>\" <site>;`, got `{line}`"),
                        });
                    }
                    let inst = toks[1].trim_matches('"').to_owned();
                    let site = toks[2].trim_matches('"').to_owned();
                    if inst.is_empty() || site.is_empty() {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("empty instance or site in `{line}`"),
                        });
                    }
                    if out.ins_locs.contains_key(&inst) {
                        return Err(GowinError::CstParse {
                            line: line_no,
                            msg: format!("duplicate INS_LOC constraint for instance `{inst}`"),
                        });
                    }
                    out.ins_locs.insert(inst, site);
                }
                _ => {
                    return Err(GowinError::CstParse {
                        line: line_no,
                        msg: format!(
                            "expected `IO_LOC`, `IO_PORT`, `CLOCK_LOC`, or `INS_LOC` constraint, got `{line}`"
                        ),
                    });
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
