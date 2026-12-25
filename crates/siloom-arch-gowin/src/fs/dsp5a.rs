//! GW5A DSP registers, operand selects and preload value.
use super::attrs::{self, Features};
use super::{Grid, Image, Result, Site, err, lookup};
use siloom_ir::Cell;
use std::collections::BTreeSet;

/// First of the 48 `PRELOAD_BIT_n` attributes.
const PRELOAD: u64 = 125;

/// Primitive register name and the block registers it configures.
type Registers = &'static [(&'static str, &'static [&'static str])];

const MULTADDALU12X12: Registers = &[
    ("OREG", &["O0REG", "O1REG"]),
    ("PREG0", &["P0REG"]),
    ("PREG1", &["P1REG"]),
    ("A0REG", &["A0REG"]),
    ("B0REG", &["B0REG"]),
    ("A1REG", &["A1REG"]),
    ("B1REG", &["B1REG"]),
];
const MULTALU27X18: Registers = &[
    ("OREG", &["O0REG", "O1REG"]),
    ("PREG", &["P0REG"]),
    ("AREG", &["A0REG"]),
    ("BREG", &["B0REG"]),
    ("DREG", &["A1REG", "B1REG"]),
    ("C_IREG", &["C_IREG"]),
    ("C_PREG", &["C_PREG"]),
    ("PADDSUB_IREG", &["PADDSUB_IREG"]),
    ("PSEL_IREG", &["PSEL_IREG"]),
    ("CSEL_IREG", &["CSEL_IREG"]),
    ("CSEL_PREG", &["CSEL_PREG"]),
];
/// Control registers that both accumulating primitives have.
const CONTROL: Registers = &[
    ("ACCSEL_IREG", &["ACCSEL_0_IREG", "ACCSEL_1_IREG"]),
    ("ACCSEL_PREG", &["ACCSEL_0_PREG", "ACCSEL_1_PREG"]),
    ("ADDSUB0_IREG", &["ADDSUB0_IREG"]),
    ("ADDSUB0_PREG", &["ADDSUB0_PREG"]),
    ("ADDSUB1_IREG", &["ADDSUB1_IREG"]),
    ("ADDSUB1_PREG", &["ADDSUB1_PREG"]),
    ("CASISEL_IREG", &["CASISEL_IREG"]),
    ("CASISEL_PREG", &["CASISEL_PREG"]),
];

struct Block<'a> {
    cell: &'a Cell,
    features: Features<'a>,
    /// Parameters that were encoded. Any other one is an error.
    seen: BTreeSet<String>,
}
impl<'a> Block<'a> {
    fn param(&mut self, name: &str) -> Option<&'a str> {
        self.seen.insert(name.to_owned());
        self.cell.params.get(name).map(String::as_str)
    }
    fn registers(&mut self, registers: Registers) -> Result<()> {
        for (name, targets) in registers {
            self.register(name, targets)?;
        }
        Ok(())
    }
    fn register(&mut self, name: &str, targets: &[&str]) -> Result<()> {
        for (pin, choices) in [
            ("CLK", ["BYPASS", "CLK0", "CLK1"].as_slice()),
            ("CE", &["CE0", "CE1"]),
            ("RESET", &["RESET0", "RESET1"]),
        ] {
            let value = self.param(&format!("{name}_{pin}")).unwrap_or(choices[0]);
            if !choices.contains(&value) {
                return Err(err(format!("bad DSP {name}_{pin}={value}")));
            }
            for target in targets {
                self.features.set(&format!("{target}_{pin}"), value)?;
            }
        }
        Ok(())
    }
    fn switches(&mut self, names: &[&str]) -> Result<()> {
        for name in names {
            let value = self.param(name).unwrap_or("FALSE");
            if !matches!(value, "TRUE" | "FALSE") {
                return Err(err(format!("bad DSP {name}={value}")));
            }
            self.features.set(name, value)?;
        }
        Ok(())
    }
    /// One-bit selects with their defaults. The vendor also sets the fuses of a
    /// default. Apicula sets none for a parameter that is left out.
    fn selects(&mut self, selects: &[(&str, &str)]) -> Result<()> {
        for &(name, default) in selects {
            let raw = self.param(name).unwrap_or(default);
            let value = match siloom_ir::param::parse_int(raw) {
                Some(0) => "0",
                Some(1) => "1",
                _ => return Err(err(format!("bad DSP {name}={raw}"))),
            };
            self.features.set(name, value)?;
        }
        Ok(())
    }
    fn preload(&mut self) -> Result<()> {
        let bits = self.param("PRE_LOAD").unwrap_or("0");
        for (i, bit) in bits.bytes().rev().enumerate() {
            match bit {
                b'0' => {}
                b'1' if i < 48 => self.features.numbered(PRELOAD, i as u64, "1")?,
                _ => return Err(err(format!("bad DSP PRE_LOAD={bits}"))),
            }
        }
        Ok(())
    }
    /// Settings of the accumulator, which only `MULT12X12` leaves unused.
    fn accumulator(&mut self) -> Result<()> {
        for (attr, value) in [("ALU_OP0_MUX", "MULT0"), ("ALU", "ENABLE")] {
            self.features.set(attr, value)?;
        }
        if self.cell.attrs.contains_key("USE_CASCADE_OUT") {
            self.features.set("CASO", "ENABLE")?;
        }
        self.registers(CONTROL)?;
        self.switches(&[
            "DYN_CASI_SEL",
            "DYN_ADD_SUB_0",
            "DYN_ADD_SUB_1",
            "DYN_ACC_SEL",
            "FB_PREG_EN",
        ])?;
        self.selects(&[("ADD_SUB_0", "0"), ("ADD_SUB_1", "0")])?;
        self.preload()
    }
}

impl Grid<'_> {
    pub(super) fn dsp5a(
        &self,
        image: &mut Image,
        (x, y): Site,
        kind: &str,
        index: usize,
        cell: &Cell,
    ) -> Result<()> {
        let mut block = Block {
            cell,
            features: Features::new(self.db, &attrs::DSP)?,
            seen: BTreeSet::new(),
        };
        for (attr, value) in [("CE0_MUX", "CE0_IN"), ("CE1_MUX", "CE1_IN")] {
            block.features.set(attr, value)?;
        }
        match block.param("MULT_RESET_MODE").unwrap_or("SYNC") {
            mode @ ("SYNC" | "ASYNC") => block.features.set("MULT_RESET_MODE", mode)?,
            other => return Err(err(format!("bad MULT_RESET_MODE={other}"))),
        };
        match kind {
            "MULT12X12" => {
                if index == 0 {
                    block.features.set("MULT12X12_EN", "TRUE")?;
                    block.features.set("ALU_OP0_MUX", "MULT0")?;
                } else {
                    block.features.set("MULT12_1_EN", "TRUE")?;
                }
                for register in ["A", "B", "P", "O"] {
                    let target = format!("{register}{index}REG");
                    block.register(&format!("{register}REG"), &[&target])?;
                }
            }
            "MULTADDALU12X12" => {
                block.features.set("MULT12_1_EN", "TRUE")?;
                block.features.set("MULT12X12_EN", "TRUE")?;
                block.accumulator()?;
                block.registers(MULTADDALU12X12)?;
                block.selects(&[("CASI_SEL", "0"), ("ACC_SEL", "0")])?;
            }
            "MULTALU27X18" => {
                block.accumulator()?;
                block.registers(MULTALU27X18)?;
                block.switches(&[
                    "SOA_PREG_EN",
                    "DYN_A_SEL",
                    "DYN_P_SEL",
                    "DYN_P_ADDSUB",
                    "DYN_C_SEL",
                ])?;
                block.selects(&[("A_SEL", "0"), ("P_SEL", "0"), ("P_ADDSUB", "0")])?;
                if block.param("MULT12X12_EN").is_some_and(|v| v != "FALSE") {
                    return Err(err("MULTALU27X18 with MULT12X12_EN is not supported"));
                }
                if cell.attrs.contains_key("MULT27X36_MAIN") {
                    block.features.set("MULT27X36", "ENABLE")?;
                } else if cell.attrs.contains_key("MULT27X36_AUX") {
                    block.features.set("CASI_SEL", "1")?;
                } else {
                    block.selects(&[("CASI_SEL", "0"), ("C_SEL", "1"), ("ACC_SEL", "0")])?;
                }
            }
            _ => return Err(err(format!("unknown DSP {kind}"))),
        }
        if let Some(key) = cell.params.keys().find(|k| !block.seen.contains(*k)) {
            return Err(err(format!("unsupported {kind} parameter {key}")));
        }
        let mut tiles = 0;
        for column in x..x + 3 {
            let tables = lookup(&self.db["shortval"], self.tile((column, y))?.kind);
            if tables.is_some_and(|t| !t["5A_DSP"].is_nil()) {
                self.apply(image, (column, y), "5A_DSP", &block.features.ids, None)?;
                tiles += 1;
            }
        }
        if tiles == 0 {
            return Err(err(format!("no DSP fuses at X{x}Y{y}")));
        }
        Ok(())
    }
}
