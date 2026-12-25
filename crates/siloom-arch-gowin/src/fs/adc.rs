//! GW5A-25A analog-to-digital converter and its input pads.
use super::attrs::{self, Features};
use super::{Grid, Image, Result, Site, err, lookup};
use siloom_ir::Cell;

/// Key of the ADC slot layout among the tile tables.
const SLOT_TABLE: usize = 1026;
const SLOT_BYTES: usize = 6;

/// Analog bus that connects a pad pair to the converter. The first two carry
/// one pair each. The third takes several, enabled at run time.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Bus {
    Left,
    Right,
    Dynamic,
}

impl Grid<'_> {
    pub(super) fn adc(&self, image: &mut Image, (x, y): Site, cell: &Cell) -> Result<()> {
        let number = |key: &str, default: u64| {
            cell.params.get(key).map_or(Ok(default), |v| {
                siloom_ir::param::parse_int(v).ok_or_else(|| err(format!("bad ADC {key}={v}")))
            })
        };
        for (key, value) in &cell.params {
            let known = match key.as_str() {
                "DIV_CTL"
                | "CSR_VSEN_CTRL"
                | "CSR_SAMPLE_CNT_SEL"
                | "CSR_RATE_CHANGE_CTRL"
                | "CSR_OFFSET"
                | "CSR_FSCAL"
                | "CSR_ADC_MODE"
                | "CLK_SEL"
                | "BUF_EN"
                | "PHASE_SEL"
                | "ADC_EN_SEL"
                | "IBIAS_CTL"
                | "CHOP_EN"
                | "GAIN"
                | "CAP_CTL" => true,
                // The fuses of these reference switches are not known.
                k if k.starts_with("BUF_BK") && k.ends_with("_VREF_EN") => number(k, 0)? == 0,
                _ => false,
            };
            if !known {
                return Err(err(format!("unsupported ADC {key}={value}")));
            }
        }
        let mut f = Features::new(self.db, &attrs::ADC)?;
        let divider = number("DIV_CTL", 0)?;
        if divider != 0 {
            f.require("DIV_CTL", 1 << divider.min(8), u64::MAX)?;
        }
        match number("CSR_VSEN_CTRL", 0)? {
            4 => f.set("CSR_VSEN_CTRL", "UNK1")?,
            7 => f.set("CSR_VSEN_CTRL", "UNK0")?,
            _ => false,
        };
        let samples = number("CSR_SAMPLE_CNT_SEL", 4)?;
        f.number("CSR_SAMPLE_CNT_SEL", 64 << samples.min(5))?;
        let rate = number("CSR_RATE_CHANGE_CTRL", 4)?;
        f.number(
            "CSR_RATE_CHANGE_CTRL",
            // Apicula has 80 here, which is not in the tables.
            if rate > 4 { 128 } else { 4 << rate },
        )?;
        // Two's complement in 12 bits, or in 32 bits for a plain integer.
        let offset = match number("CSR_OFFSET", 0xb64)? as i64 {
            raw @ 0..0x800 => raw,
            raw @ 0x800..0x1000 => raw - 0x1000,
            raw => raw - (1 << 32),
        };
        if offset != 0 && !((-0x800..0x800).contains(&offset) && f.signed("CSR_OFFSET", offset)?) {
            return Err(err(format!("ADC offset {offset} out of range")));
        }
        let scale = number("CSR_FSCAL", 730)?;
        // One range for temperatures and one for voltages.
        let ranges = [
            f.number("CSR_FSCAL0", scale)?,
            f.number("CSR_FSCAL1", scale)?,
        ];
        if !ranges.contains(&true) {
            return Err(err(format!("ADC has no CSR_FSCAL setting {scale}")));
        }
        for (key, default, value) in [
            ("CSR_ADC_MODE", 1, "1"),
            ("CLK_SEL", 0, "CLK_CLK"),
            ("PHASE_SEL", 0, "PHASE_180"),
            ("ADC_EN_SEL", 0, "ADC"),
            ("CHOP_EN", 1, "ON"),
        ] {
            match number(key, default)? {
                0 => {}
                1 => {
                    f.set(key, value)?;
                }
                other => return Err(err(format!("bad ADC {key}={other}"))),
            }
        }
        let buffers = number("BUF_EN", 0)?;
        if buffers >> 12 != 0 {
            return Err(err(format!("bad ADC BUF_EN={buffers}")));
        }
        for i in (0..12).filter(|i| buffers & (1 << i) != 0) {
            f.set(&format!("BUF_{i}_EN"), "ON")?;
        }
        for (key, default) in [("IBIAS_CTL", 8), ("GAIN", 4), ("CAP_CTL", 0)] {
            f.require(key, number(key, default)?, 0)?;
        }
        // Vendor defaults without a parameter.
        f.number("UNK0", 5)?;
        f.set("UNK1", "OFF")?;
        f.number("UNK2", 16)?;

        let slot = self.slot((x, y), "adc")?;
        let bytes = self.slot_bytes(SLOT_TABLE, "ADC", &f.ids, SLOT_BYTES)?;
        if bytes.iter().any(|&b| b != 0) {
            image.slots.insert(slot, bytes);
        }
        // Some buffers have their fuses in other tiles, which Apicula leaves out.
        for (y, row) in self.tiles.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                let tables = lookup(&self.db["shortval"], tile.kind);
                if tables.is_some_and(|t| !t["ADC"].is_nil()) {
                    self.apply(image, (x, y), "ADC", &f.ids, None)?;
                }
            }
        }
        Ok(())
    }

    /// Switch both pads of a pair from digital I/O to an analog bus.
    pub(super) fn adc_pads(&self, image: &mut Image, site: Site, bus: Bus) -> Result<()> {
        let wired = self
            .functions(site)?
            .and_then(|functions| functions["adcio"]["bus"].as_str());
        let expected = match bus {
            Bus::Left => "BUS0",
            Bus::Right => "BUS1",
            Bus::Dynamic => "BUS2",
        };
        if wired != Some(expected) {
            return Err(err(format!(
                "the pads at {site:?} connect to ADC {wired:?}, not to {expected}"
            )));
        }
        for name in ["IOBA", "IOBB"] {
            let mut f = Features::new(self.db, &attrs::IOB)?;
            f.set("IOB_GW5_ADC_IN", "ENABLE")?;
            f.set("PULLMODE", "NONE")?;
            f.set("OPENDRAIN", "OFF")?;
            f.set("PADDI", "PADDI")?;
            if bus == Bus::Dynamic {
                f.set("IOB_GW5_ADC_DYN_IN", "ENABLE")?;
            } else if name == "IOBB" {
                f.set("IOB_UNKNOWN60", "ON")?;
                f.set("IOB_UNKNOWN61", "ON")?;
            }
            let at = self.pad_fuses(site, name)?;
            let name = if at == (91, 2) { "IOBA" } else { name };
            self.apply(image, at, name, &f.ids, None)?;
        }
        Ok(())
    }
}
