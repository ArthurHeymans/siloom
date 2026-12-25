//! GW5A PLLA with static dividers and internal feedback. Its settings are not
//! in the logic frames. Each PLL has a numbered slot that follows them.
use super::attrs::{self, Features};
use super::{Grid, Image, Result, Site, err, lookup, map, number};
use rmpv::Value;
use siloom_ir::Cell;

/// Key of the PLL slot layout among the tile tables.
const SLOT_TABLE: usize = 1024;
const SLOT_BYTES: usize = 35;

/// Loop filter resistors: lowest reference in MHz, ohms, name. The vendor also
/// lists 864 ohm above 270.95 MHz, but that needs too much current for any VCO.
const RESISTORS: [(f64, f64, &str); 7] = [
    (136.1, 1720., "R1"),
    (68.05, 3440., "R2"),
    (34.08, 6870., "R3"),
    (17.09, 13700., "R4"),
    (9.22, 25400., "R5"),
    (4.79, 48900., "R6"),
    (3.24, 72300., "R7"),
];

/// Charge pump current in units of 10 uA and the loop filter resistor.
fn pump(reference: f64, vco: f64) -> (u64, Option<&'static str>) {
    let gain = if vco >= 1400. { 240e6 } else { 120e6 };
    let amps = |ohms: f64| 1.8769 / (ohms * ohms * gain * 4.725e-11) * 4. * (vco / reference);
    let (ohms, name) = RESISTORS
        .into_iter()
        .find(|&(lowest, ohms, _)| lowest < reference && amps(ohms) <= 0.00028)
        // Without a match the vendor uses 200 kohm and selects no resistor.
        .map_or((200_000., None), |(_, ohms, name)| (ohms, Some(name)));
    ((amps(ohms) * 100_000. + 0.5) as u64, name)
}

struct Params<'a>(&'a Cell);
impl Params<'_> {
    fn number(&self, key: &str, default: u64) -> Result<u64> {
        self.0.params.get(key).map_or(Ok(default), |v| {
            siloom_ir::param::parse_int(v).ok_or_else(|| err(format!("bad PLLA {key}={v}")))
        })
    }
    fn flag(&self, key: &str, default: bool) -> Result<bool> {
        match self.0.params.get(key) {
            None => Ok(default),
            Some(v) if v.eq_ignore_ascii_case("true") => Ok(true),
            Some(v) if v.eq_ignore_ascii_case("false") => Ok(false),
            Some(v) => Err(err(format!("bad PLLA {key}={v}"))),
        }
    }
    /// Reject settings that the slot has no known encoding for.
    fn check(&self) -> Result<()> {
        for (key, value) in &self.0.params {
            let auto = value.bytes().any(|b| matches!(b, b'x' | b'X'));
            let known = match key.as_str() {
                "CLKFB_SEL" => value.eq_ignore_ascii_case("internal"),
                "SSC_EN" | "DYN_DPA_EN" => !self.flag(key, false)?,
                "ICP_SEL" | "LPF_RES" => auto,
                "LPF_CAP" => auto || self.number(key, 0)? == 0,
                "FCLKIN" | "IDIV_SEL" | "FBDIV_SEL" | "MDIV_SEL" | "MDIV_FRAC_SEL"
                | "ODIV0_FRAC_SEL" | "RESET_I_EN" | "RESET_O_EN" => true,
                _ => PER_OUTPUT.iter().any(|(prefix, suffix, outputs)| {
                    key.strip_prefix(prefix)
                        .and_then(|k| k.strip_suffix(suffix))
                        .and_then(|k| k.parse::<u8>().ok())
                        .is_some_and(|i| i < *outputs)
                }),
            };
            if !known {
                return Err(err(format!("unsupported PLLA {key}={value}")));
            }
        }
        Ok(())
    }
}

/// Parameters repeated for each output: prefix, suffix, number of outputs.
const PER_OUTPUT: [(&str, &str, u8); 10] = [
    ("ODIV", "_SEL", 7),
    ("CLKOUT", "_EN", 7),
    ("CLKOUT", "_DT_DIR", 4),
    ("CLKOUT", "_DT_STEP", 4),
    ("CLKOUT", "_PE_COARSE", 7),
    ("CLKOUT", "_PE_FINE", 7),
    ("CLK", "_IN_SEL", 7),
    ("CLK", "_OUT_SEL", 7),
    ("DE", "_EN", 7),
    ("DYN_PE", "_SEL", 7),
];

impl Grid<'_> {
    pub(super) fn plla(&self, image: &mut Image, (x, y): Site, cell: &Cell) -> Result<()> {
        let p = Params(cell);
        p.check()?;
        let input = match cell.params.get("FCLKIN") {
            Some(v) => v.trim().trim_matches('"').parse::<f64>().map_err(err)?,
            None => 100.,
        };
        let idiv = p.number("IDIV_SEL", 1)?;
        let fbdiv = p.number("FBDIV_SEL", 1)?;
        let mdiv = p.number("MDIV_SEL", 8)?;
        let reference = input / idiv as f64;
        // The fraction counts eighths. Apicula leaves it out of the loop filter.
        let vco = reference * fbdiv as f64 * mdiv as f64;
        let exact = vco + reference * fbdiv as f64 * p.number("MDIV_FRAC_SEL", 0)? as f64 / 8.;
        // The bands below start at 1 MHz.
        if reference < 1. {
            return Err(err(format!("PLLA reference {reference} MHz is too low")));
        }
        if !(3.0..=800.).contains(&input) || !(800.0..=1600.).contains(&exact) {
            return Err(err(format!(
                "PLLA input {input} MHz or VCO {exact} MHz outside device range"
            )));
        }

        let mut f = Features::new(self.db, &attrs::PLL)?;
        // Dividers and phases have a row for every legal value.
        f.require("A_IDIV_SEL", idiv, u64::MAX)?;
        f.require("A_FBDIV_SEL", fbdiv, u64::MAX)?;
        f.require("A_MDIV_SEL", mdiv, u64::MAX)?;
        for key in ["MDIV_FRAC_SEL", "ODIV0_FRAC_SEL"] {
            f.require(&format!("A_{key}"), p.number(key, 0)?, u64::MAX)?;
        }
        for i in 0..7 {
            for (key, default) in [
                (format!("ODIV{i}_SEL"), 8),
                (format!("CLKOUT{i}_PE_COARSE"), 0),
                (format!("CLKOUT{i}_PE_FINE"), 0),
            ] {
                f.require(&format!("A_{key}"), p.number(&key, default)?, u64::MAX)?;
            }
            for (key, default) in [
                (format!("CLKOUT{i}_EN"), i == 0),
                (format!("DYN_PE{i}_SEL"), false),
                (format!("DE{i}_EN"), false),
            ] {
                if p.flag(&key, default)? {
                    f.set(&format!("A_{key}"), "TRUE")?;
                }
            }
            let key = format!("CLK{i}_IN_SEL");
            let source = match (i, p.number(&key, 0)?) {
                (_, 0) => None,
                (4, 1) => Some("CASCADE"),
                (4, 2) | (_, 1) => Some("A_BYPASS"),
                (_, other) => return Err(err(format!("bad PLLA {key}={other}"))),
            };
            if let Some(source) = source {
                f.set(&format!("A_{key}"), source)?;
            }
            let key = format!("CLK{i}_OUT_SEL");
            match p.number(&key, 0)? {
                0 => {}
                1 => {
                    f.set(&format!("A_{key}"), "A_BYPASS")?;
                }
                other => return Err(err(format!("bad PLLA {key}={other}"))),
            }
        }
        for i in 0..4 {
            for (key, default) in [
                (format!("CLKOUT{i}_DT_DIR"), 1),
                (format!("CLKOUT{i}_DT_STEP"), 0),
            ] {
                f.require(&format!("A_{key}"), p.number(&key, default)?, u64::MAX)?;
            }
        }
        for key in ["RESET_I_EN", "RESET_O_EN"] {
            if p.flag(key, false)? {
                f.set(&format!("A_{key}"), "TRUE")?;
            }
        }

        let mut band = ((reference - 1.) / 30.).floor() as u64;
        if (band == 13 && reference <= 395.)
            || (band == 14 && reference <= 430.)
            || (band == 15 && reference <= 465.)
            || band == 16
        {
            band -= 1;
        }
        let (current, resistor) = pump(reference, vco);
        f.number("KVCO", band + 1)?;
        // The vendor leaves the lock filter unset for a fast VCO.
        if vco <= 1400. {
            f.number("FLDCOUNT", (band + 1) * 16)?;
        }
        f.require("A_ICP_SEL", current * 10, 10)?;
        if let Some(name) = resistor {
            f.set("A_LPF_RES_SEL", name)?;
        }
        for (attr, value) in [
            ("A_CLKFB_SEL", "CLKFB2"),
            ("A_CLKIN_SEL", "CLKIN0"),
            ("A_RESET_EN", "TRUE"),
            ("PWDEN", "ENABLE"),
            ("PDN", "ENABLE"),
            ("PLOCK", "ENABLE"),
            ("FLOCK", "ENABLE"),
            ("FLTOP", "ENABLE"),
        ] {
            f.set(attr, value)?;
        }
        f.number("A_GMC_SEL", 15)?;
        f.number("A_CLKFBOUT_PE_COARSE", 0)?;
        f.number("A_CLKFBOUT_PE_FINE", 0)?;

        let slot = self.slot((x, y), "pll")?;
        let bytes = self.slot_bytes(SLOT_TABLE, "PLL", &f.ids, SLOT_BYTES)?;
        image.slots.insert(slot, bytes);
        Ok(())
    }

    /// Special blocks at a tile, from the database.
    pub(super) fn functions(&self, (x, y): Site) -> Result<Option<&Value>> {
        let at = |k: &Value| k[0].as_u64() == Some(y as u64) && k[1].as_u64() == Some(x as u64);
        let mut tiles = map(&self.db["extra_func"])?.iter();
        Ok(tiles.find(|(k, _)| at(k)).map(|(_, functions)| functions))
    }

    /// Slot number of the block of this `kind` at a tile.
    pub(super) fn slot(&self, (x, y): Site, kind: &str) -> Result<u8> {
        let functions = self
            .functions((x, y))?
            .ok_or_else(|| err(format!("no {kind} at X{x}Y{y}")))?;
        u8::try_from(number(&functions[kind]["slot_idx"])?).map_err(err)
    }

    /// Slot contents: byte `c` holds bit `r` of each fuse `(r, c)`.
    pub(super) fn slot_bytes(
        &self,
        table: usize,
        name: &str,
        features: &[i64],
        len: usize,
    ) -> Result<Vec<u8>> {
        let entries = lookup(&self.db["shortval"], table)
            .map(|t| &t[name])
            .ok_or_else(|| err(format!("no {name} slot table")))?;
        let mut bytes = vec![0u8; len];
        for bits in super::selected(entries, features, None)? {
            for bit in super::array(bits?)? {
                let (row, column) = (number(&bit[0])?, number(&bit[1])?);
                let byte = bytes
                    .get_mut(column)
                    .filter(|_| row < 8)
                    .ok_or_else(|| err("slot fuse outside slot"))?;
                *byte |= 1 << row;
            }
        }
        Ok(bytes)
    }
}
