//! GW1N-9C rPLL with static dividers and internal feedback.
use super::{Grid, Image, Layout, Result, Site, err, lookup, map};
use siloom_ir::Cell;

// Apycula PLL attribute IDs; values are translated through logicinfo, not
// treated as physical bit indices.
#[derive(Clone, Copy)]
#[repr(u64)]
enum Field {
    Duty = 9,
    FeedbackDiv = 13,
    FilterCount = 16,
    Pump = 23,
    InputDiv = 24,
    Resistance = 29,
    OutputDiv = 30,
    Phase = 36,
    SecondaryDiv = 42,
}

/// Pick the smallest eligible loop resistance with a pump current <= 280 uA.
fn pump(layout: Layout, reference: f64, vco: f64) -> Result<(u64, u64)> {
    let (gain, choices) = match layout {
        Layout::Gw5a25a(_) => return Err(err("GW5A requires PLL slots")),
        Layout::Gw2a18c => {
            let k = (-28.938 + (837.407844 - (385.07 - vco) * 0.9892).sqrt()) / 0.4846;
            (
                1e6 * (0.1942 * k * k - 13.173 * k + 518.86),
                [
                    (187.13, 890.),
                    (102.81, 1620.),
                    (51.4, 3240.),
                    (25.7, 6480.),
                    (12.93, 12880.),
                    (6.82, 24430.),
                    (3.53, 47150.),
                    (2.4, 69410.),
                ],
            )
        }
        Layout::Gw1n9c => {
            let k = (497.5 - (247506.25 - (2675.4 - vco) * 78.46).sqrt()) / 39.23;
            let gain = 1e6 * (4.8714 * k * k + 6.5257 * k + 142.67);
            let choices = [
                (206.34, 820.),
                (114.41, 1480.),
                (57.01, 2970.),
                (28.51, 5940.),
                (14.35, 11800.),
                (7.53, 22250.),
                (3.87, 43800.),
                (2.6, 65100.),
            ];
            (gain, choices)
        }
    };
    for (index, (threshold, r)) in choices.into_iter().enumerate() {
        let amps = 1.8769 / (r * r * gain * 6.69244e-11) * 4.0 * (vco / reference);
        if reference > threshold && amps <= 0.00028 {
            return Ok((index as u64, (amps * 100000.).round() as u64 * 10));
        }
    }
    Err(err("no valid rPLL charge pump setting"))
}

impl Grid<'_> {
    pub(super) fn pll(&self, image: &mut Image, (x, y): Site, cell: &Cell) -> Result<()> {
        let param = |key: &str| cell.params.get(key).map(String::as_str);
        let binary = |key: &str, default: u64| {
            param(key)
                .map(|s| u64::from_str_radix(s.trim(), 2).map_err(err))
                .unwrap_or(Ok(default))
        };
        for (key, value) in &cell.params {
            let valid = match key.as_str() {
                "FCLKIN" | "DEVICE" | "IDIV_SEL" | "ODIV_SEL" | "FBDIV_SEL" | "DYN_SDIV_SEL"
                | "PSDA_SEL" | "DUTYDA_SEL" => true,
                "CLKFB_SEL" => value.eq_ignore_ascii_case("internal"),
                "DYN_IDIV_SEL" | "DYN_FBDIV_SEL" | "DYN_ODIV_SEL" | "DYN_DA_EN"
                | "CLKOUTP_BYPASS" | "CLKOUT_BYPASS" | "CLKOUTD_BYPASS" => {
                    value.eq_ignore_ascii_case("false")
                }
                "CLKOUTD_SRC" | "CLKOUTD3_SRC" => value == "CLKOUT",
                "CLKOUTP_FT_DIR" | "CLKOUT_FT_DIR" => value == "1",
                "CLKOUTP_DLY_STEP" | "CLKOUT_DLY_STEP" => binary(key, 0)? == 0,
                _ => false,
            };
            if !valid {
                return Err(err(format!("unsupported rPLL {key}={value}")));
            }
        }
        let input = param("FCLKIN")
            .unwrap_or("100")
            .parse::<f64>()
            .map_err(err)?;
        let idiv = binary("IDIV_SEL", 0)?
            .checked_add(1)
            .ok_or_else(|| err("IDIV overflow"))?;
        let fdiv = binary("FBDIV_SEL", 0)?
            .checked_add(1)
            .ok_or_else(|| err("FDIV overflow"))?;
        let odiv = binary("ODIV_SEL", 8)?;
        let sdiv = binary("DYN_SDIV_SEL", 2)?;
        let phase = binary("PSDA_SEL", 0)?;
        let duty = binary("DUTYDA_SEL", 8)?;
        let reference = input / idiv as f64;
        let output = input * fdiv as f64 / idiv as f64;
        let vco = odiv as f64 * fdiv as f64 * input / idiv as f64;
        let (max_in, min_out, max_out, vco_range) = match self.layout {
            Layout::Gw5a25a(_) => return Err(err("GW5A requires PLL slots")),
            Layout::Gw1n9c => (400., 3.125, 600., 400.0..=1200.0),
            Layout::Gw2a18c => (500., 3.90625, 625., 500.0..=1250.0),
        };
        if !(3.0..=max_in).contains(&input)
            || reference < 3.0
            || output <= min_out
            || output > max_out
            || !vco_range.contains(&vco)
            || phase > 15
            || duty > 15
            || idiv > 64
            || fdiv > 64
        {
            return Err(err("rPLL divider, phase or frequency outside device range"));
        }
        let (resistance, current) = pump(self.layout, reference, vco)?;
        let mut band = ((reference - 1.) / 30.).floor() as u64;
        if (band == 13 && reference <= 395.)
            || (band == 14 && reference <= 430.)
            || (band == 15 && reference <= 465.)
            || band == 16
        {
            band -= 1;
        }
        // Static clock outputs, internal CLKFB3, lock detection, reset and bias.
        let mut features = vec![
            5, 8, 11, 34, 117, 119, 141, 242, 246, 281, 287, 304, 306, 308, 377,
        ];
        if self.layout == Layout::Gw2a18c {
            features.extend([382, 383]);
        } // VCO bias up and down
        let table = map(&self.db["logicinfo"]["PLL"])?;
        for (field, value) in [
            (Field::InputDiv, idiv),
            (Field::OutputDiv, odiv),
            (Field::FeedbackDiv, fdiv),
            (Field::SecondaryDiv, sdiv),
            (Field::Phase, phase),
            (Field::Duty, (phase + duty) % 16),
            (Field::FilterCount, (band + 1) * 16),
            (Field::Pump, current),
            (Field::Resistance, 22 + resistance),
        ] {
            let id = table
                .iter()
                .find(|(k, _)| k[0].as_u64() == Some(field as u64) && k[1].as_u64() == Some(value))
                .and_then(|(_, v)| v.as_i64());
            if let Some(id) = id {
                features.push(id);
            } else if !matches!(
                (field, value),
                (Field::Phase | Field::Duty, 0) | (Field::Pump, 0 | 10) | (Field::Resistance, 22)
            ) {
                return Err(err(format!(
                    "unknown PLL field {} value {value}",
                    field as u64
                )));
            }
        }
        if odiv == 32
            && let Some(id) = table
                .iter()
                .find(|(k, _)| k[0].as_u64() == Some(44) && k[1].as_u64() == Some(1))
                .and_then(|(_, v)| v.as_i64())
        {
            features.push(id);
        }
        let mut count = 0;
        for offset in 0..4 {
            let site = (if x > 27 { x - offset } else { x + offset }, y);
            let kind = self.tile(site)?.kind;
            if lookup(&self.db["shortval"], kind).is_some_and(|tables| !tables["PLL"].is_nil()) {
                self.apply(image, site, "PLL", &features, None)?;
                count += 1;
            }
        }
        if count != 3 {
            return Err(err("unexpected rPLL footprint"));
        }
        Ok(())
    }
}
