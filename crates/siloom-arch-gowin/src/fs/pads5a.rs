//! GW5A-25A I/O buffers and banks. Its pad pairs are all true LVDS. The A and B pads of a pair keep their fuses in
//! different tiles, and unused pads need explicit settings too.
use super::adc::Bus;
use super::attrs::{self, Features};
use super::{Grid, Image, PadDefaults, Result, Site, Value, array, err, lookup, map, number};
use siloom_ir::Cell;
use std::collections::{BTreeMap, BTreeSet};

type Settings = &'static [(&'static str, &'static str)];

// Vendor settings of each buffer that select at least one feature.
const INPUT: Settings = &[
    ("PADDI", "PADDI"),
    ("PULLMODE", "UP"),
    ("SLEWRATE", "SLOW"),
    ("DRIVE", "0"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("OPENDRAIN", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("VREF", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"),
];
const OUTPUT: Settings = &[
    ("ODMUX_1", "1"),
    ("PULLMODE", "UP"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"),
    ("IOB_UNKNOWN51", "TRIMUX"),
];
const TRISTATE: Settings = &[
    ("PULLMODE", "UP"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"),
    ("IOB_UNKNOWN51", "TRIMUX"),
];
const BIDIRECTIONAL: Settings = &[
    ("PADDI", "PADDI"),
    ("PULLMODE", "UP"),
    ("SLEWRATE", "FAST"),
    ("DRIVE", "8"),
    ("HYSTERESIS", "NONE"),
    ("CLAMP", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("LVDS_OUT", "OFF"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"),
    ("IOB_UNKNOWN51", "TRIMUX"),
];
const LVDS_INPUT: Settings = &[
    ("PADDI", "PADDI"),
    ("PULLMODE", "NONE"),
    ("SLEWRATE", "SLOW"),
    ("DRIVE", "0"),
    ("CLAMP", "OFF"),
    ("OPENDRAIN", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("VREF", "OFF"),
    ("LVDS_OUT", "OFF"),
];
const LVDS_OUTPUT: Settings = &[
    ("PULLMODE", "NONE"),
    ("SLEWRATE", "FAST"),
    ("CLAMP", "OFF"),
    ("DIFFRESISTOR", "OFF"),
    ("SINGLERESISTOR", "OFF"),
    ("PERSISTENT", "OFF"),
    ("ODMUX", "TRIMUX"),
    ("OPENDRAIN", "OFF"),
    ("PULL_STRENGTH", "MEDIUM"),
    ("IOB_UNKNOWN51", "TRIMUX"),
];

/// Name of a CST attribute in the fuse tables.
fn attribute(key: &str) -> &str {
    match key {
        "SLEW_RATE" => "SLEWRATE",
        "PULL_MODE" => "PULLMODE",
        "OPEN_DRAIN" => "OPENDRAIN",
        "PCI_CLAMP" => "CLAMP",
        other => other,
    }
}
fn setting<'a>(cell: &'a Cell, attr: &str) -> Option<&'a str> {
    cell.attrs
        .iter()
        .find(|(k, _)| attribute(k) == attr)
        .map(|(_, v)| v.as_str())
}
/// Supply that a standard needs.
fn supply(io_type: &str) -> Result<&'static str> {
    Ok(match io_type {
        "LVCMOS12" => "1.2",
        "LVCMOS15" => "1.5",
        "LVCMOS18" => "1.8",
        "LVCMOS25" | "LVDS25" => "2.5",
        "LVCMOS33" | "LVTTL33" => "3.3",
        other => return Err(err(format!("unsupported GW5A IO_TYPE={other}"))),
    })
}
/// Both names select the same buffer.
fn table_type(io_type: &str) -> &str {
    if io_type == "LVTTL33" {
        "LVCMOS33"
    } else {
        io_type
    }
}

/// A used pad.
#[derive(Clone, Copy)]
pub(super) struct Pad<'a> {
    pub kind: &'a str,
    pub cell: &'a Cell,
    /// A signal or constant drives the output enable.
    pub enable: bool,
    /// The I/O logic of this pad provides the output enable.
    pub enable_from_logic: bool,
    /// The input drives a clock through the HCLK mux.
    pub hclk: bool,
}
impl Pad<'_> {
    fn differential(&self) -> Option<&str> {
        self.cell.params.get("DIFF_TYPE").map(String::as_str)
    }
    fn output(&self) -> bool {
        self.kind != "IBUF"
    }
    fn check(&self) -> Result<()> {
        let fail = |what: String| {
            Err(err(format!(
                "{} `{}`: {what}",
                self.kind, self.cell.hier_name
            )))
        };
        for key in self.cell.params.keys() {
            if !matches!(
                key.as_str(),
                "DIFF" | "DIFF_TYPE" | "NET_I" | "NET_O" | "NET_OEN"
            ) {
                return fail(format!("unsupported parameter {key}"));
            }
        }
        for (key, value) in &self.cell.attrs {
            if !matches!(
                attribute(key),
                "IO_TYPE"
                    | "BANK_VCCIO"
                    | "PULLMODE"
                    | "SLEWRATE"
                    | "DRIVE"
                    | "HYSTERESIS"
                    | "CLAMP"
                    | "OPENDRAIN"
                    | "DIFFRESISTOR"
                    | "SINGLERESISTOR"
                    | "PULL_STRENGTH"
                    | "BEL"
                    | "LOC"
                    | "src"
                    | "hdlname"
                    | "keep"
                    | "module_not_derived"
            ) {
                return fail(format!("unsupported attribute {key}={value}"));
            }
        }
        Ok(())
    }
}

#[derive(Default)]
struct Bank<'a> {
    io_type: Option<&'a str>,
    vccio: Option<&'a str>,
    pull_strength: Option<&'a str>,
    used: bool,
    outputs: bool,
    /// Supply of the differential outputs.
    lvds: Option<&'static str>,
    lvds_type: Option<&'a str>,
}
impl<'a> Bank<'a> {
    fn add(&mut self, pad: &Pad<'a>) -> Result<()> {
        pad.check()?;
        self.used = true;
        let merge = |slot: &mut Option<&'a str>, attr: &str| -> Result<()> {
            let Some(value) = setting(pad.cell, attr) else {
                return Ok(());
            };
            match *slot {
                Some(old) if old != value => {
                    // LVCMOS33 and LVTTL33, for example, share a supply.
                    if attr != "IO_TYPE" || supply(old)? != supply(value)? {
                        return Err(err(format!(
                            "conflicting {attr} in one bank: {old} and {value}"
                        )));
                    }
                }
                _ => *slot = Some(value),
            }
            Ok(())
        };
        merge(&mut self.pull_strength, "PULL_STRENGTH")?;
        match pad.differential() {
            None => {
                merge(&mut self.io_type, "IO_TYPE")?;
                if pad.output() {
                    merge(&mut self.vccio, "BANK_VCCIO")?;
                    self.outputs = true;
                }
            }
            Some(_) if pad.output() => {
                let io_type = setting(pad.cell, "IO_TYPE")
                    .ok_or_else(|| err("a differential output needs an IO_TYPE"))?;
                let vccio = supply(io_type)?;
                if self.lvds.is_some_and(|old| old != vccio) {
                    return Err(err(
                        "differential outputs in one bank need different supplies",
                    ));
                }
                self.lvds = Some(vccio);
                self.lvds_type = Some(io_type);
            }
            Some(_) => {}
        }
        Ok(())
    }
    fn io_type(&self) -> &str {
        self.io_type
            .unwrap_or(if self.used { "LVCMOS12" } else { "LVCMOS33" })
    }
    fn vccio(&self) -> Result<&str> {
        let own = supply(self.io_type())?;
        if let Some(vccio) = self.vccio
            && vccio != own
        {
            return Err(err(format!(
                "IO_TYPE={} conflicts with BANK_VCCIO={vccio}",
                self.io_type()
            )));
        }
        Ok(match self.lvds {
            // Single-ended outputs decide, if the pairs can run from more.
            Some(lvds) if self.outputs => {
                if own < lvds {
                    return Err(err(format!(
                        "differential outputs need {lvds} V in a bank at {own} V"
                    )));
                }
                own
            }
            Some(lvds) => lvds,
            None if self.outputs || self.vccio.is_some() || !self.used => own,
            // LVCMOS inputs do not set the supply.
            None => "1.2",
        })
    }
    /// Settings that every pad of the bank repeats.
    fn common(&self, f: &mut Features) -> Result<()> {
        f.set("IO_TYPE", table_type(self.io_type()))?;
        f.set("BANK_VCCIO", self.vccio()?)?;
        Ok(())
    }
    fn features<'v>(&self, db: &'v Value) -> Result<Features<'v>> {
        let mut f = Features::new(db, &attrs::IOB)?;
        self.common(&mut f)?;
        if let Some(io_type) = self.lvds_type {
            f.set("IO_TYPE", table_type(io_type))?;
        }
        if self.used {
            f.set("LVDS_OUT", if self.lvds.is_some() { "ON" } else { "OFF" })?;
            f.set("PULL_STRENGTH", self.pull_strength.unwrap_or("MEDIUM"))?;
        }
        Ok(f)
    }
    fn pad<'v>(
        &self,
        db: &'v Value,
        defaults: PadDefaults,
        name: &str,
        pad: Pad,
    ) -> Result<Features<'v>> {
        let mut f = Features::new(db, &attrs::IOB)?;
        let own_type = setting(pad.cell, "IO_TYPE");
        let vendor33 = defaults == PadDefaults::Vendor33
            && own_type.is_none_or(|t| t == "LVCMOS33")
            && pad.differential().is_none();
        let table = match (pad.differential(), pad.kind) {
            (None, "IBUF") => INPUT,
            (None, "OBUF") => OUTPUT,
            (None, "TBUF") => TRISTATE,
            (None, _) => BIDIRECTIONAL,
            (Some(_), "IBUF") => LVDS_INPUT,
            (Some(_), _) => LVDS_OUTPUT,
        };
        // A setting that this kind of pad lacks must not be dropped in silence.
        for (key, value) in &pad.cell.attrs {
            let attr = attribute(key);
            if [INPUT, OUTPUT, BIDIRECTIONAL]
                .iter()
                .any(|table| table.iter().any(|row| row.0 == attr))
                && !table.iter().any(|row| row.0 == attr)
                && !matches!(value.as_str(), "OFF" | "NONE")
            {
                return Err(err(format!(
                    "{} `{}` has no setting {key}={value}",
                    pad.kind, pad.cell.hier_name
                )));
            }
        }
        for &(attr, default) in table {
            let default = match (attr, pad.kind) {
                ("PULLMODE", _) if vendor33 => "NONE",
                ("HYSTERESIS", "IBUF") if vendor33 => "ON",
                ("OPENDRAIN", "IBUF") if vendor33 => continue,
                ("SLEWRATE", "OBUF" | "TBUF" | "IOBUF") if vendor33 => "SLOW",
                _ => default,
            };
            let user = setting(pad.cell, attr);
            let known = f.set(attr, user.unwrap_or(default))?;
            // These are what an unset fuse means, or an output strength on an input.
            if let Some(value) = user
                && !known
                && !matches!(
                    (attr, value),
                    ("PULLMODE", "UP") | ("SLEWRATE", "SLOW") | (_, "OFF" | "NONE")
                )
            {
                return Err(err(format!("GW5A pads have no {attr}={value}")));
            }
        }
        match pad.differential() {
            None => {
                f.set("BANK_VCCIO", self.vccio()?)?;
                let io_type = match pad.kind {
                    "IBUF" => self.io_type(),
                    _ => own_type.unwrap_or(self.io_type()),
                };
                f.set("IO_TYPE", table_type(io_type))?;
                if pad.kind == "IBUF"
                    && (pad.hclk
                        || (defaults == PadDefaults::Vendor33 && self.io_type() == "LVCMOS33"))
                    || pad.kind == "IOBUF" && vendor33
                {
                    f.set("IOB_UNKNOWN67", "DISELMUX")?;
                }
            }
            Some(_) => {
                f.set("IO_TYPE", own_type.unwrap_or("LVDS25"))?;
                if pad.output() {
                    f.set("BANK_VCCIO", self.vccio()?)?;
                    if name == "IOBA" {
                        f.set("LVDS_OUT", "ON")?;
                    }
                }
                if pad.kind == "IOBUF" {
                    f.set("PADDI", "PADDI")?;
                }
            }
        }
        if pad.enable_from_logic {
            f.set("TRI_MUX", "TMDDR")?;
        }
        // The other cases leave the multiplexer to the routed enable.
        if pad.kind == "IOBUF" && !pad.enable {
            f.set("ODMUX_1", "1")?;
        }
        Ok(f)
    }
    fn unused<'v>(&self, db: &'v Value, cfg: &Value, clock_pair: bool) -> Result<Features<'v>> {
        let mut f = Features::new(db, &attrs::IOB)?;
        self.common(&mut f)?;
        f.set("OPENDRAIN", "OFF")?;
        f.set("DRIVE", "8")?;
        let functions = array(cfg)?;
        let has = |names: &[&str]| {
            functions
                .iter()
                .filter_map(Value::as_str)
                .any(|f| names.contains(&f))
        };
        if has(&["TDO", "DOUT"]) {
            f.set("ODMUX_1", "1")?;
        } else {
            f.set("PADDI", "PADDI")?;
            let data = |f: &str| {
                f.strip_prefix('D')
                    .and_then(|n| n.parse::<u8>().ok())
                    .is_some_and(|n| (8..32).contains(&n))
            };
            if has(&["RDWR", "RDWR_B", "PUDC_B"]) {
                f.set("PULLMODE", "DOWN")?;
            } else if has(&["INITDLY0", "INITDLY1"])
                || functions.iter().filter_map(Value::as_str).any(data)
            {
                f.set("PULLMODE", "NONE")?;
            }
        }
        if clock_pair {
            f.set("IOB_UNKNOWN67", "INCK_II")?;
        }
        Ok(f)
    }
}

/// Clock inputs that reach a global clock through HCLK also enable the clock
/// input of a second, otherwise unused pad.
const CLOCK_PAIRS: [(Site, Site); 4] = [
    ((11, 36), (30, 36)),
    ((25, 36), (32, 36)),
    ((53, 36), (28, 36)),
    ((74, 36), (90, 36)),
];

impl Grid<'_> {
    pub(super) fn pads5a(
        &self,
        image: &mut Image,
        defaults: PadDefaults,
        mut used: BTreeMap<(Site, &str), Pad>,
        adc: Vec<(Site, Bus)>,
    ) -> Result<()> {
        for (i, &(site, bus)) in adc.iter().enumerate() {
            let shared = adc[..i]
                .iter()
                .any(|&(s, b)| s == site || (b == bus && bus != Bus::Dynamic));
            if shared || used.keys().any(|(s, _)| *s == site) {
                return Err(err(format!("ADC input at {site:?} is already in use")));
            }
            self.adc_pads(image, site, bus)?;
        }
        let mut clock_pairs = BTreeSet::new();
        for (&(site, _), pad) in &mut used {
            let pair = CLOCK_PAIRS.iter().find(|(s, _)| *s == site);
            pad.hclk &= pad.kind == "IBUF" && pair.is_some();
            if let Some(&(_, other)) = pair
                && pad.hclk
            {
                clock_pairs.insert(other);
            }
        }
        let mut banks: BTreeMap<usize, (Site, Bank)> = self
            .bank_sites()?
            .into_iter()
            .map(|(bank, site)| (bank, (site, Bank::default())))
            .collect();
        let mut pads = Vec::new();
        for (loc, site, name, cfg) in self.io_sites()? {
            let pin = &self.db["pin_bank"][loc];
            if pin.is_nil() || adc.iter().any(|(s, _)| *s == site) {
                continue;
            }
            let bank = number(pin)?;
            let pad = used.remove(&(site, name));
            if let Some(pad) = &pad {
                self.check_pair(loc, site, name, pad.cell)?;
                banks
                    .get_mut(&bank)
                    .ok_or_else(|| err("missing IO bank"))?
                    .1
                    .add(pad)?;
            }
            pads.push((site, name, bank, pad, cfg));
        }
        if !used.is_empty() {
            return Err(err("unmapped IO site"));
        }
        for (&bank, (site, state)) in &banks {
            let ids = state.features(self.db)?.ids;
            self.apply(image, *site, "BANK", &ids, Some(bank))?;
            // The bank shares a tile with pads that repeat its settings.
            if let Some(tables) = lookup(&self.db["longval"], self.tile(*site)?.kind)
                && let Some(name) = ["IOBA", "IOBB"].into_iter().find(|&n| !tables[n].is_nil())
            {
                self.apply(image, *site, name, &ids, None)?;
            }
        }
        for (site, name, bank, pad, cfg) in pads {
            let (_, state) = banks.get(&bank).ok_or_else(|| err("missing bank"))?;
            let features = match pad {
                Some(pad) => state.pad(self.db, defaults, name, pad)?,
                None => {
                    let clock = name == "IOBA" && clock_pairs.contains(&site);
                    state.unused(self.db, cfg, clock)?
                }
            };
            let site = self.pad_fuses(site, name)?;
            let name = if site == (91, 2) { "IOBA" } else { name };
            self.apply(image, site, name, &features.ids, None)?;
        }
        Ok(())
    }

    /// Tile that holds the fuses of a pad.
    pub(super) fn pad_fuses(&self, site: Site, name: &str) -> Result<Site> {
        let offset = &self.tile(site)?.data["bels"][name]["fuse_cell_offset"];
        if offset.is_nil() {
            return Ok(site);
        }
        Ok((site.0 + number(&offset[1])?, site.1 + number(&offset[0])?))
    }

    /// Tile of each bank's own settings.
    pub(super) fn bank_sites(&self) -> Result<BTreeMap<usize, Site>> {
        let mut sites = BTreeMap::new();
        for (y, row) in self.tiles.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                for (bel, _) in map(&tile.data["bels"])? {
                    if let Some(bank) = bel
                        .as_str()
                        .and_then(|s| s.strip_prefix("BANK"))
                        .and_then(|s| s.parse().ok())
                    {
                        sites.insert(bank, (x, y));
                    }
                }
            }
        }
        Ok(sites)
    }

    /// Every pad of the device: name, tile, BEL and configuration functions.
    pub(super) fn io_sites(&self) -> Result<Vec<(&str, Site, &'static str, &Value)>> {
        map(&self.db["io_cfg"])?
            .iter()
            .map(|(key, cfg)| {
                let loc = key.as_str().ok_or_else(|| err("bad IO name"))?;
                let bad = || err(format!("bad IO name {loc}"));
                let (edge, rest) = loc
                    .strip_prefix("IO")
                    .and_then(|s| s.split_at_checked(1))
                    .ok_or_else(bad)?;
                let (index, name) = match rest.strip_suffix('A') {
                    Some(index) => (index, "IOBA"),
                    None => (rest.strip_suffix('B').ok_or_else(bad)?, "IOBB"),
                };
                let pos = index
                    .parse::<usize>()
                    .ok()
                    .and_then(|p| p.checked_sub(1))
                    .ok_or_else(bad)?;
                let site = match edge {
                    "T" => (pos, 0),
                    "B" => (pos, self.tiles.len() - 1),
                    "L" => (0, pos),
                    "R" => (self.tiles[0].len() - 1, pos),
                    _ => return Err(bad()),
                };
                Ok((loc, site, name, cfg))
            })
            .collect()
    }

    /// A differential buffer must sit on a pair of its kind, positive side on A.
    pub(super) fn check_pair(&self, loc: &str, site: Site, name: &str, cell: &Cell) -> Result<()> {
        let Some(side) = cell.params.get("DIFF") else {
            return Ok(());
        };
        let bel = &self.tile(site)?.data["bels"][name];
        let true_lvds = cell
            .params
            .get("DIFF_TYPE")
            .is_some_and(|t| t.starts_with("TLVDS_"));
        if bel["is_diff"].as_bool() != Some(true)
            || bel["is_true_lvds"].as_bool() != Some(true_lvds)
            || bel["is_diff_p"].as_bool() != Some(side == "P")
        {
            return Err(err(format!("invalid differential pad location {loc}")));
        }
        Ok(())
    }
}
