//! Bank voltage selection precedes pad configuration, including unused pads.
use super::{Layout, Result, err};
use siloom_ir::Cell;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Standard {
    Cmos12,
    Cmos15,
    Cmos18,
    Cmos25,
    Cmos33,
    Sstl15,
}
impl Standard {
    fn features(self) -> [i64; 2] {
        match self {
            Self::Cmos12 => [7, 64],
            Self::Cmos15 => [8, 65],
            Self::Cmos18 => [9, 66],
            Self::Cmos25 => [10, 67],
            Self::Cmos33 => [11, 68],
            Self::Sstl15 => [5, 65],
        }
    }
}
#[derive(Default)]
pub(super) struct Bank {
    standard: Option<Standard>,
    inputs: usize,
    outputs: usize,
    differential: bool,
    emulated: bool,
    internal_vref: bool,
}

impl Bank {
    pub(super) fn add(&mut self, layout: Layout, kind: &str, cell: &Cell) -> Result<()> {
        let io = cell.attrs.get("IO_TYPE").map(String::as_str);
        let diff = cell.params.get("DIFF_TYPE").map(String::as_str);
        if diff.is_some() != cell.params.contains_key("DIFF")
            || cell.params.keys().any(|k| {
                !matches!(
                    k.as_str(),
                    "DIFF" | "DIFF_TYPE" | "NET_OEN" | "NET_I" | "NET_O"
                )
            })
        {
            return Err(err("invalid or unsupported IO mode"));
        }
        let standard = match (io, diff, kind) {
            (Some("SSTL15D"), Some("TLVDS_OBUF"), "OBUF")
            | (Some("SSTL15D"), Some("TLVDS_IOBUF"), "IOBUF")
                if layout == Layout::Gw2a18c =>
            {
                // A differential output fixes VCCIO, not the single-ended
                // standard or the input voltage reference.
                self.differential = true;
                None
            }
            (Some("SSTL15D"), Some("ELVDS_OBUF"), "OBUF")
            | (Some("SSTL15D"), Some("ELVDS_IOBUF"), "IOBUF")
                if layout == Layout::Gw2a18c =>
            {
                self.emulated = true;
                None
            }
            (Some("SSTL15"), None, "IOBUF" | "OBUF") if layout == Layout::Gw2a18c => {
                self.internal_vref |= kind == "IOBUF";
                Some(Standard::Sstl15)
            }
            (Some("LVCMOS33"), None, "IOBUF") if layout == Layout::Gw2a18c => {
                Some(Standard::Cmos33)
            }
            (io, None, "IBUF" | "OBUF") if cell.params.is_empty() => match io {
                None => None,
                Some("LVCMOS12") => Some(Standard::Cmos12),
                Some("LVCMOS15") => Some(Standard::Cmos15),
                Some("LVCMOS18") => Some(Standard::Cmos18),
                Some("LVCMOS25") => Some(Standard::Cmos25),
                Some("LVCMOS33") => Some(Standard::Cmos33),
                Some(other) => return Err(err(other)),
            },
            _ => return Err(err(format!("unsupported {kind} {io:?} {diff:?}"))),
        };
        // SSTL15 and LVCMOS15 share VCCIO. SSTL determines the bank mode,
        // while the reset button still uses its own CMOS input buffer.
        if matches!(
            (self.standard, standard),
            (Some(Standard::Sstl15), Some(Standard::Cmos15))
                | (Some(Standard::Cmos15), Some(Standard::Sstl15))
        ) {
            self.standard = Some(Standard::Sstl15);
        } else if self.standard.is_some() && standard.is_some() && standard != self.standard {
            return Err(err("conflicting IO_TYPE"));
        } else {
            self.standard = standard.or(self.standard);
        }
        if (self.differential || self.emulated)
            && !matches!(
                self.standard,
                None | Some(Standard::Sstl15 | Standard::Cmos15)
            )
        {
            return Err(err("SSTL15D requires a 1.5 V bank"));
        }
        if kind == "IBUF" {
            self.inputs += 1;
        } else {
            self.outputs += 1;
        }
        Ok(())
    }
    pub(super) fn base(&self) -> [i64; 2] {
        if self.inputs + self.outputs == 0 {
            return Standard::Cmos18.features();
        }
        let mut fields = self.standard.unwrap_or(Standard::Cmos12).features();
        if self.differential || self.emulated {
            fields[1] = 65;
        } else if self.outputs == 0 {
            fields[1] = 64;
        }
        fields
    }
    fn gw5_base(&self) -> Vec<i64> {
        if self.inputs + self.outputs == 0 {
            return vec![28, 127];
        }
        let [standard, vccio] = self.base();
        vec![standard + 17, vccio + 59]
    }
    pub(super) fn gw5_pad(
        &self,
        defaults: super::PadDefaults,
        pad: Option<(&str, &Cell)>,
        cfg: &super::Value,
    ) -> Result<Vec<i64>> {
        let mut ids = self.gw5_base();
        if let Some((kind, cell)) = pad {
            let vendor = defaults == super::PadDefaults::Vendor33
                && cell.attrs.get("IO_TYPE").is_none_or(|v| v == "LVCMOS33");
            ids.extend([134, 145]);
            if kind == "IBUF" {
                ids.extend([113, 138]);
                ids.push(if vendor { 109 } else { 108 });
                if self.standard == Some(Standard::Cmos33) {
                    ids.push(190);
                }
            } else {
                ids.extend([103, 108, 137, 147]);
                if !vendor {
                    ids.push(96);
                }
            }
            for k in cell.attrs.keys() {
                if !matches!(
                    k.as_str(),
                    "IO_TYPE"
                        | "PULL_MODE"
                        | "BEL"
                        | "LOC"
                        | "src"
                        | "hdlname"
                        | "keep"
                        | "module_not_derived"
                ) {
                    return Err(err(format!("unsupported GW5A pad field {k}")));
                }
            }
            match cell
                .attrs
                .get("PULL_MODE")
                .map(String::as_str)
                .unwrap_or(if vendor { "NONE" } else { "UP" })
            {
                "UP" => {}
                "DOWN" => ids.push(97),
                "KEEPER" => ids.push(98),
                "NONE" => ids.push(99),
                other => return Err(err(other)),
            }
        } else {
            ids.extend([103, 108]);
            let names = super::array(cfg)?
                .iter()
                .filter_map(super::Value::as_str)
                .collect::<Vec<_>>();
            if names.iter().any(|s| matches!(*s, "TDO" | "DOUT")) {
                ids.push(137);
            } else {
                ids.push(138);
                if names
                    .iter()
                    .any(|s| matches!(*s, "RDWR" | "RDWR_B" | "PUDC_B"))
                {
                    ids.push(97);
                } else if names.iter().any(|s| {
                    matches!(*s, "INITDLY0" | "INITDLY1")
                        || s.strip_prefix('D')
                            .and_then(|v| v.parse::<u8>().ok())
                            .is_some_and(|v| (8..32).contains(&v))
                }) {
                    ids.push(99);
                }
            }
        }
        Ok(ids)
    }
    pub(super) fn features(&self, layout: Layout) -> Vec<i64> {
        if layout.is_5a() {
            let mut ids = self.gw5_base();
            if self.inputs + self.outputs != 0 {
                ids.extend([134, 145]);
            }
            return ids;
        }
        let mut ids = self.base().to_vec();
        if self.differential {
            ids.push(79); // LVDS_OUT
        }
        if self.internal_vref {
            ids.push(83);
        } // I50 internal VREF
        ids
    }
    pub(super) fn pad(
        &self,
        layout: Layout,
        kind: &str,
        name: &str,
        cell: &Cell,
        oen_connected: bool,
    ) -> Result<Vec<i64>> {
        let mut ids = self.base().to_vec();
        if kind == "OBUF"
            && self.standard == Some(Standard::Sstl15)
            && cell.attrs.get("IO_TYPE").is_some_and(|s| s == "LVCMOS15")
        {
            return Err(err("LVCMOS15 output in SSTL15 bank is unsupported"));
        }
        let differential = cell.params.contains_key("DIFF");
        let emulated = cell
            .params
            .get("DIFF_TYPE")
            .is_some_and(|t| t.starts_with("ELVDS_"));
        if emulated {
            ids = vec![6, 42, 45, 50, 56, 63, 65, 85, 86];
            if kind == "IOBUF" {
                ids.push(88);
            }
        } else if let Some(side) = cell.params.get("DIFF") {
            // Differential pairs share the SSTL bank voltage but use the
            // LVDS driver controls on A and the complementary B buffer.
            ids = vec![42, 45, 46, 56, 63, 64, 85, 86];
            match (name, side.as_str()) {
                ("IOBA", "P") => ids.push(79),
                ("IOBB", "N") => {}
                _ => return Err(err("invalid differential pad pair")),
            }
            if kind == "IOBUF" {
                ids.push(88);
            }
        } else if kind == "IOBUF" {
            ids.extend([42, 50, 56, 63, 85, 86, 88]);
        } else if kind == "IBUF" {
            if cell.attrs.get("IO_TYPE").is_some_and(|s| s == "LVCMOS15") {
                ids[0] = 8;
            }
            ids.extend([46, 56, 60, 63, 88]);
        } else {
            ids.extend([42, 56, 87]);
            ids.push(match layout {
                Layout::Gw1n9c => 73,
                Layout::Gw2a18c => 50,
                Layout::Gw5a25a(_) => return Err(err("expected GW5A pad configuration")),
            });
        }
        if kind == "IOBUF" && !oen_connected {
            ids.push(87);
        }
        for (key, value) in &cell.attrs {
            match (key.as_str(), value.as_str()) {
                (
                    "IO_TYPE" | "BEL" | "LOC" | "src" | "module_not_derived" | "hdlname" | "keep",
                    _,
                ) => {}
                ("PULL_MODE", "UP") if !differential => {}
                ("PULL_MODE", "NONE") => ids.push(45),
                ("PULL_MODE", "DOWN") if !differential => ids.push(43),
                ("PULL_MODE", "KEEPER") if !differential => ids.push(44),
                ("DRIVE", "8")
                    if matches!(kind, "OBUF" | "IOBUF") && (!differential || emulated) =>
                {
                    ids.push(50)
                }
                ("BANK_VCCIO", "1.5") if self.base()[1] == 65 => {}
                ("VREF", "INTERNAL") if self.internal_vref && kind == "IOBUF" => {}
                _ => return Err(err(format!("unsupported {kind} {key}={value}"))),
            }
        }
        Ok(ids)
    }
}
