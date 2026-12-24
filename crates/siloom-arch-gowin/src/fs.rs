//! Native Gowin configuration. Only load fuse tables when FS is requested.
mod adc;
mod attrs;
mod bsram;
mod cache;
mod cells;
mod ddr;
mod dsp5a;
mod frames;
mod gearbox;
pub use frames::FrameCache;
mod pads;
mod pads5a;
mod parking;
mod pll;
mod plla;
use crate::GowinEmitter;
use rmpv::Value;
use siloom_pack::EmitError;
use siloom_physdb::{DeviceView, LegalDesign};
use std::collections::BTreeMap;

type Result<T> = std::result::Result<T, EmitError>;
type Site = (usize, usize);
fn err(reason: impl std::fmt::Display) -> EmitError {
    EmitError::Failed(format!("Gowin FS: {reason}"))
}
fn array(v: &Value) -> Result<&[Value]> {
    v.as_array()
        .map(Vec::as_slice)
        .ok_or_else(|| err("missing array"))
}
fn map(v: &Value) -> Result<&[(Value, Value)]> {
    v.as_map()
        .map(Vec::as_slice)
        .ok_or_else(|| err("missing table"))
}
fn number(v: &Value) -> Result<usize> {
    v.as_u64()
        .and_then(|n| usize::try_from(n).ok())
        .ok_or_else(|| err("invalid index"))
}
fn lookup(v: &Value, key: usize) -> Option<&Value> {
    v.as_map()?
        .iter()
        .find(|(k, _)| k.as_u64() == Some(key as u64))
        .map(|(_, v)| v)
}

/// Fuses of the table records that `features` select. In a record, positive
/// feature numbers are requirements, negative numbers are defaults disabled by
/// the matching feature. Bank records have a leading bank id.
fn selected<'v>(
    entries: &'v Value,
    features: &[i64],
    bank: Option<usize>,
) -> Result<impl Iterator<Item = Result<&'v Value>>> {
    Ok(map(entries)?.iter().filter_map(move |(key, bits)| {
        let matches = || -> Result<bool> {
            let mut ids = array(key)?.iter();
            if let Some(b) = bank
                && ids.next().and_then(Value::as_u64) != Some(b as u64)
            {
                return Ok(false);
            }
            for value in ids {
                let id = value.as_i64().ok_or_else(|| err("bad feature"))?;
                if id == 0 {
                    break;
                }
                if features.contains(&id.abs()) != (id > 0) {
                    return Ok(false);
                }
            }
            Ok(true)
        };
        match matches() {
            Ok(true) => Some(Ok(bits)),
            Ok(false) => None,
            Err(e) => Some(Err(e)),
        }
    }))
}

struct Tile<'a> {
    kind: usize,
    data: &'a Value,
    routes: &'a cache::ArchivedTileRoutes,
    origin: Site,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Layout {
    Gw1n9c,
    Gw2a18c,
    Gw5a25a(PadDefaults),
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum PadDefaults {
    Apycula036,
    Vendor33,
}
impl Layout {
    fn is_5a(self) -> bool {
        matches!(self, Self::Gw5a25a(_))
    }
    fn name(self) -> &'static str {
        match self {
            Self::Gw1n9c => "GW1N-9C",
            Self::Gw2a18c => "GW2A-18C",
            Self::Gw5a25a(_) => "GW5A-25A",
        }
    }
    /// `CFG` feature that turns a configuration pin into a GPIO.
    fn release(self, pin: ConfigPin) -> Result<i64> {
        Ok(match (self, pin) {
            (Self::Gw2a18c, ConfigPin::Done) => 1,
            (Self::Gw2a18c, ConfigPin::Ready) => 18,
            (Self::Gw2a18c, ConfigPin::Mspi) => 19,
            (Self::Gw2a18c, ConfigPin::Sspi) => 21,
            (Self::Gw5a25a(_), ConfigPin::Done) => 1,
            (Self::Gw5a25a(_), ConfigPin::Ready) => 18,
            (Self::Gw5a25a(_), ConfigPin::Mspi) => 19,
            (Self::Gw5a25a(_), ConfigPin::Jtag) => 17,
            (Self::Gw5a25a(_), ConfigPin::Reconfig) => 20,
            (Self::Gw5a25a(_), ConfigPin::Cpu) => 27,
            _ => {
                return Err(err(format!(
                    "{} cannot release the {pin:?} pins",
                    self.name()
                )));
            }
        })
    }
}
struct Grid<'a> {
    layout: Layout,
    db: &'a Value,
    tiles: Vec<Vec<Tile<'a>>>,
}
struct Image {
    rows: Vec<Vec<bool>>,
    /// GW1N and GW2A memory contents, appended to the logic frames.
    init: Vec<Vec<bool>>,
    /// GW5A memory contents: 256 frames for each initialized block column.
    ram_columns: BTreeMap<usize, Vec<Vec<bool>>>,
    /// GW5A PLL and ADC settings by slot number.
    slots: BTreeMap<u8, Vec<u8>>,
    direct: std::collections::BTreeSet<(Site, usize)>,
}

impl<'a> Grid<'a> {
    fn new(fuses: &'a GowinFuseDb) -> Result<(Self, Image)> {
        let db = &fuses.0;
        let layout = fuses.1;
        let routes = &fuses.2.root().routes;
        let (cols, rows, width, height) = match layout {
            Layout::Gw1n9c => (47, 29, 2836, 712),
            Layout::Gw2a18c => (56, 55, 3376, 1342),
            Layout::Gw5a25a(_) => (92, 37, 11072, 469),
        };
        let mut tiles = Vec::new();
        let mut y = 0;
        for row in array(&db["grid"])? {
            let mut line = Vec::new();
            let mut x = 0;
            for id in array(row)? {
                let kind = number(id)?;
                let data = lookup(&db["tiles"], kind).ok_or_else(|| err("unknown tile type"))?;
                let routing = routes
                    .iter()
                    .find(|r| usize::from(r.kind.to_native()) == kind)
                    .ok_or_else(|| err("missing tile routing table"))?;
                line.push(Tile {
                    kind,
                    data,
                    routes: routing,
                    origin: (x, y),
                });
                x += number(&data["width"])?;
            }
            if x != width || line.len() != cols {
                return Err(err("unexpected row width"));
            }
            y += number(&line[0].data["height"])?;
            tiles.push(line);
        }
        if y != height || tiles.len() != rows {
            return Err(err("unexpected frame count"));
        }
        Ok((
            Self { layout, db, tiles },
            Image {
                rows: vec![vec![false; width]; y],
                init: Vec::new(),
                ram_columns: BTreeMap::new(),
                slots: BTreeMap::new(),
                direct: Default::default(),
            },
        ))
    }
    fn tile(&self, (x, y): Site) -> Result<&Tile<'a>> {
        self.tiles
            .get(y)
            .and_then(|r| r.get(x))
            .ok_or_else(|| err(format!("invalid site X{x}Y{y}")))
    }
    fn set(&self, image: &mut Image, site: Site, bits: &Value) -> Result<()> {
        let tile = self.tile(site)?;
        let (x, y) = tile.origin;
        for bit in array(bits)? {
            let (r, c) = (number(&bit[0])?, number(&bit[1])?);
            if r >= number(&tile.data["height"])? || c >= number(&tile.data["width"])? {
                return Err(err(format!("bad fuse at {site:?} {r},{c}")));
            }
            image.rows[y + r][x + c] = true;
        }
        Ok(())
    }
    fn apply(
        &self,
        image: &mut Image,
        site: Site,
        name: &str,
        features: &[i64],
        bank: Option<usize>,
    ) -> Result<()> {
        let section = if name.starts_with("DQS") || name.starts_with("DCS") {
            "longfuses"
        } else if name.starts_with("IOB") || name == "BANK" {
            "longval"
        } else {
            "shortval"
        };
        let kind = self.tile(site)?.kind;
        let table = lookup(&self.db[section], kind)
            .ok_or_else(|| err(format!("no {section} for {kind}")))?;
        if table[name].is_nil() {
            return Err(err(format!("no {name} for tile {kind} at {site:?}")));
        }
        for bits in selected(&table[name], features, bank)? {
            self.set(image, site, bits?)?;
        }
        Ok(())
    }
    fn route(&self, image: &mut Image, pip: &str) -> Result<Option<(Site, String)>> {
        let bad = || err(format!("unsupported PIP {pip}"));
        let (xy, wires) = pip.split_once('/').ok_or_else(bad)?;
        let (dest, src) = wires.split_once('/').ok_or_else(bad)?;
        if (dest.starts_with("XD") && (src.starts_with('F') || src.starts_with("DI")))
            || pip.contains("DUMMY")
        {
            return Ok(None);
        }
        let (x, y) = xy
            .strip_prefix('X')
            .and_then(|s| s.split_once('Y'))
            .ok_or_else(bad)?;
        let site = (x.parse().map_err(|_| bad())?, y.parse().map_err(|_| bad())?);
        let tile = self.tile(site)?.data;
        if self.layout.is_5a()
            && let Some(lane) = dest.strip_prefix("XD")
        {
            if src.strip_prefix("SEL") != Some(lane) {
                return Err(bad());
            }
            let index = lane.parse::<usize>().map_err(|_| bad())?;
            if index > 7 {
                return Err(bad());
            }
            image.direct.insert((site, index));
            return Ok(None);
        }
        if let Some((_, hclk)) = map(&self.db["hclk_pips"])?.iter().find(|(k, _)| {
            k[0].as_u64() == Some(site.1 as u64) && k[1].as_u64() == Some(site.0 as u64)
        }) && !hclk[dest][src].is_nil()
        {
            if dest.starts_with("HCLK_BANK_OUT") || dest.starts_with("HCLK_TO_IHCLK") {
                return Err(bad());
            }
            self.set(image, site, &hclk[dest][src])?;
            return Ok(Some((site, dest.to_owned())));
        }
        // GW1N-9C quadrant disables are active high. The characterized
        // left LW0 feed needs the opposite spine isolated (Education 1.9.11.03).
        if self.layout == Layout::Gw1n9c && src == "UNK159" {
            let right = match (site, dest) {
                ((27, 9), "LWT0") => Some(((27, 0), "LWSPINETR0")),
                ((28, 9), "LWB0") => Some(((27, 28), "LWSPINEB1R0")),
                _ => None,
            };
            if let Some((gate, wire)) = right {
                self.set(
                    image,
                    gate,
                    &self.tile(gate)?.data["clock_pips"][wire][dest],
                )?;
            }
        }
        // LWSPINE destinations can have both regular and clock sources.
        if !tile["clock_pips"][dest][src].is_nil() {
            if self.layout.is_5a() && !matches!(dest, "GT00" | "GT10") {
                // GW5A clock muxes can span multiple tiles.
                let enable = dest
                    .strip_prefix("SPINE")
                    .and_then(|s| s.parse::<usize>().ok())
                    .map(|n| format!("5A_PCLK_ENABLE_{n:02}"));
                for (y, row) in self.tiles.iter().enumerate() {
                    for (x, t) in row.iter().enumerate() {
                        let bits = &t.data["clock_pips"][dest][src];
                        if !bits.is_nil() {
                            self.set(image, (x, y), bits)?;
                        }
                        if let Some(ref name) = enable
                            && let Some(tables) = lookup(&self.db["shortval"], t.kind)
                            && !tables[name.as_str()].is_nil()
                        {
                            self.apply(image, (x, y), name, &[1], None)?;
                        }
                    }
                }
                return Ok(None);
            }
            self.set(image, site, &tile["clock_pips"][dest][src])
                .map_err(|_| bad())?;
            return Ok(Some((site, dest.to_owned())));
        }
        let mux = self
            .tile(site)?
            .routes
            .muxes
            .iter()
            .find(|mux| mux.dest.as_str() == dest)
            .ok_or_else(bad)?;
        let index = mux
            .switches
            .binary_search_by(|s| s.source.as_str().cmp(src))
            .map_err(|_| bad())?;
        self.connect(image, site, mux, &mux.switches[index])?;
        // The OF -> DI mux and the register's direct-input select are
        // separate fuses. DI -> XD is only a graph bridge.
        if let Some(lane) = dest.strip_prefix("DI")
            && src.strip_prefix("OF") == Some(lane)
            && let Ok(i @ 0..=5) = lane.parse::<usize>()
        {
            image.direct.insert((site, i));
        }
        Ok(Some((site, dest.to_owned())))
    }

    fn connect(
        &self,
        image: &mut Image,
        site: Site,
        mux: &cache::ArchivedMux,
        switch: &cache::ArchivedSwitch,
    ) -> Result<()> {
        let t = self.tile(site)?;
        let (x, y) = t.origin;
        let tile = t.data;
        for &[r, c] in switch.bits.iter() {
            let (r, c) = (usize::from(r), usize::from(c));
            if r >= number(&tile["height"])? || c >= number(&tile["width"])? {
                return Err(err("PIP outside tile"));
            }
            image.rows[y + r][x + c] = true;
        }
        let dest = mux.dest.as_str();
        let src = switch.source.as_str();
        if let Some(groups) = tile["alonenode"][dest].as_array() {
            for group in groups {
                if !array(&group[0])?.iter().any(|s| s.as_str() == Some(src)) {
                    self.set(image, site, &group[1])?;
                }
            }
        }
        Ok(())
    }
}

/// Fuse data is optional and separate from the routing archive. Open it once
/// before synthesis and reuse it across implementations of the same device.
pub struct GowinFuseDb(Value, Layout, cache::Backing);

impl GowinFuseDb {
    pub fn open(family: &str, raw: &[u8]) -> Result<Self> {
        Self::open_cached(family, raw, None)
    }

    /// Use the optional fuse sidecar, rebuilding it for stale or corrupt data.
    pub fn open_cached(family: &str, raw: &[u8], path: Option<&str>) -> Result<Self> {
        // Feature numbers are local to a database revision. Never interpret a
        // different revision as this layout, even if its family name matches.
        let layout = match (family, siloom_archive::fnv1a_bytes(raw)) {
            ("GW1N-9C", 0x59a6474f68db9f8c | 0xeffaf006732ef15f) => Layout::Gw1n9c,
            ("GW2A-18C", 0x9d683c52f3e7cce6) => Layout::Gw2a18c,
            ("GW5A-25A", 0x699fd30841333526) => Layout::Gw5a25a(PadDefaults::Vendor33),
            ("GW5A-25A", 0xb981e2ab5ceb39ff) => Layout::Gw5a25a(PadDefaults::Apycula036),
            _ => {
                return Err(err(
                    "unsupported fuse database; use --pnr-json for this device or database revision",
                ));
            }
        };
        let (db, backing) = cache::open(raw, path)?;
        Ok(Self(db, layout, backing))
    }
}

/// Dual-purpose configuration pins explicitly released after boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigPin {
    Done,
    Ready,
    Mspi,
    /// GW2A only. On GW5A the design's `PINCFG` cell releases SSPI and I2C.
    Sspi,
    /// GW5A only, like the pins below.
    Jtag,
    Reconfig,
    Cpu,
}

/// Resolved physical fuses before wire-format transforms.
pub struct GowinConfig<'a> {
    fuses: &'a GowinFuseDb,
    image: Image,
}
impl GowinConfig<'_> {
    pub fn logic(&self) -> &[Vec<bool>] {
        &self.image.rows
    }
    pub fn ram(&self) -> &[Vec<bool>] {
        &self.image.init
    }
    /// GW5A memory contents: 256 frames for each block column, by its tile column.
    pub fn ram_columns(&self) -> &BTreeMap<usize, Vec<Vec<bool>>> {
        &self.image.ram_columns
    }
    /// GW5A PLL and ADC settings by slot number.
    pub fn slots(&self) -> &BTreeMap<u8, Vec<u8>> {
        &self.image.slots
    }
    pub fn fs(&self) -> Result<String> {
        frames::encode(&self.fuses.0, &self.image, self.fuses.1, None)
    }
    /// Re-encode changed rows and the header, checksum and footer.
    pub fn fs_incremental(&self, cache: &mut FrameCache) -> Result<String> {
        frames::encode(&self.fuses.0, &self.image, self.fuses.1, Some(cache))
    }
}

impl GowinEmitter<'_> {
    pub fn emit_fs(
        &self,
        view: &dyn DeviceView,
        design: &LegalDesign,
        fuses: &GowinFuseDb,
    ) -> Result<String> {
        self.configure(view, design, fuses)?.fs()
    }

    /// Resolve fuses directly from a checked routed design, without JSON or Python.
    pub fn configure<'a>(
        &self,
        view: &dyn DeviceView,
        design: &LegalDesign,
        fuses: &'a GowinFuseDb,
    ) -> Result<GowinConfig<'a>> {
        self.configure_with_gpio(view, design, fuses, &[])
    }

    pub fn configure_with_gpio<'a>(
        &self,
        view: &dyn DeviceView,
        design: &LegalDesign,
        fuses: &'a GowinFuseDb,
        pins: &[ConfigPin],
    ) -> Result<GowinConfig<'a>> {
        self.validate(view, design)?;
        let released = pins
            .iter()
            .map(|&pin| fuses.1.release(pin))
            .collect::<Result<Vec<_>>>()?;
        if self.device.family_code() != fuses.1.name() {
            return Err(err("fuse database does not match design"));
        }
        let db = &fuses.0;
        let (grid, mut image) = Grid::new(fuses)?;
        for (y, row) in grid.tiles.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                if let Some(bits) = lookup(&db["const"], tile.kind) {
                    grid.set(&mut image, (x, y), bits)?;
                }
            }
        }
        let mut driven = BTreeMap::<Site, std::collections::BTreeSet<String>>::new();
        for route in design.pr().net_pips.values() {
            let mut spine = None;
            let mut regions = [false; 2];
            for &id in route {
                let pip = self.device.pip_name(id);
                if let Some((site, dest)) = grid.route(&mut image, &pip)?
                    && grid.layout == Layout::Gw2a18c
                {
                    match pip.as_str() {
                        "X27Y27/LWT0/UNK164" => {
                            spine =
                                Some(("LWT0", "LWSPINEBL0", "LWSPINETR0", "UNK1049", "LWSPINEB1R0"))
                        }
                        "X27Y27/LWT1/UNK157" => {
                            spine =
                                Some(("LWT1", "LWSPINEBL1", "LWSPINETR1", "UNK1050", "LWSPINEB1R1"))
                        }
                        _ if site.1 == 0 && pip.ends_with("/LT02/SS00") => regions[0] = true,
                        _ if site.1 == 18 && pip.ends_with("/LT00/SS00") => regions[1] = true,
                        _ => (),
                    }
                    driven.entry(site).or_default().insert(dest);
                }
            }
            // GW2A-18C Education 1.9.11.03: isolate the opposite side and
            // any unused left region. Only taps on this net count.
            if let Some((src, right, left, right1, left1)) = spine {
                for (y, opposite, gate, used) in [
                    (0, right, left, regions[0]),
                    (17, right1, left1, regions[1]),
                ] {
                    let site = (27, y);
                    let switches = &grid.tile(site)?.data["clock_pips"];
                    grid.set(&mut image, site, &switches[opposite][src])?;
                    if !used {
                        grid.set(&mut image, site, &switches[gate][src])?;
                    }
                }
            }
        }
        if grid.layout == Layout::Gw2a18c {
            grid.park(&mut image, &driven)?;
        }
        grid.place(&mut image, self.device, design, pins)?;
        if !released.is_empty() {
            for (y, row) in grid.tiles.iter().enumerate() {
                for (x, tile) in row.iter().enumerate() {
                    if lookup(&db["shortval"], tile.kind).is_some_and(|t| !t["CFG"].is_nil()) {
                        grid.apply(&mut image, (x, y), "CFG", &released, None)?;
                    }
                }
            }
        }
        Ok(GowinConfig { fuses, image })
    }
}
