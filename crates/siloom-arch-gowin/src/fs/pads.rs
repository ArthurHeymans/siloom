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
}

impl Bank {
    pub(super) fn add(&mut self, layout: Layout, kind: &str, cell: &Cell) -> Result<()> {
        let io = cell.attrs.get("IO_TYPE").map(String::as_str);
        let diff = cell.params.get("DIFF_TYPE").map(String::as_str);
        let standard = match (io, diff, kind) {
            (Some("SSTL15D"), Some("TLVDS_OBUF"), "OBUF")
            | (Some("SSTL15D"), Some("TLVDS_IOBUF"), "IOBUF")
                if layout == Layout::Gw2a18c =>
            {
                self.differential = true;
                Some(Standard::Sstl15)
            }
            (Some("SSTL15"), None, "IOBUF") if layout == Layout::Gw2a18c => Some(Standard::Sstl15),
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
        if self.standard.is_some() && standard.is_some() && standard != self.standard {
            return Err(err("conflicting IO_TYPE"));
        }
        self.standard = standard.or(self.standard);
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
        if self.outputs == 0 {
            fields[1] = 64;
        }
        fields
    }
    pub(super) fn features(&self) -> Vec<i64> {
        let mut ids = self.base().to_vec();
        if self.differential {
            ids.extend([79, 83]);
        } // LVDS_OUT and I50
        ids
    }
    pub(super) fn pad(
        &self,
        layout: Layout,
        kind: &str,
        name: &str,
        cell: &Cell,
    ) -> Result<Vec<i64>> {
        let mut ids = self.base().to_vec();
        if let Some(side) = cell.params.get("DIFF") {
            // Differential pairs share the SSTL bank voltage but use the
            // LVDS driver controls on A and the complementary B buffer.
            ids = vec![42, 45, 46, 56, 63, 64, 85, 86];
            match (name, side.as_str()) {
                ("IOBA", "P") => ids.push(79),
                ("IOBB", "N") => {
                    if kind == "IOBUF" {
                        ids.push(87);
                    }
                }
                _ => return Err(err("invalid differential pad pair")),
            }
            if kind == "IOBUF" {
                ids.push(88);
            }
        } else if kind == "IOBUF" {
            ids.extend([42, 50, 56, 63, 85, 86, 88]);
        } else if kind == "IBUF" {
            ids.extend([46, 56, 60, 63, 88]);
        } else {
            ids.extend([42, 56, 87]);
            ids.push(match layout {
                Layout::Gw1n9c => 73,
                Layout::Gw2a18c => 50,
            });
        }
        for (key, value) in &cell.attrs {
            match (key.as_str(), value.as_str()) {
                (
                    "IO_TYPE" | "BEL" | "LOC" | "src" | "module_not_derived" | "hdlname" | "keep",
                    _,
                ) => {}
                ("PULL_MODE", "UP") if !self.differential => {}
                ("PULL_MODE", "NONE") => ids.push(45),
                ("PULL_MODE", "DOWN") if !self.differential => ids.push(43),
                ("PULL_MODE", "KEEPER") if !self.differential => ids.push(44),
                ("DRIVE", "8") if kind == "OBUF" && !self.differential => ids.push(50),
                _ => return Err(err(format!("unsupported {kind} {key}={value}"))),
            }
        }
        Ok(ids)
    }
}
