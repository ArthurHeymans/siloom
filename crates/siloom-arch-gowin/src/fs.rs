//! Native GW1N-9C configuration. Only load fuse tables when FS is requested.
mod cells;
mod frames;
mod pll;
mod ram;
use crate::GowinEmitter;
use rmpv::Value;
use siloom_pack::EmitError;
use siloom_physdb::{DeviceView, LegalDesign};
use std::io::Cursor;

type Result<T> = std::result::Result<T, EmitError>;
type Site = (usize, usize);
fn err(reason: impl std::fmt::Display) -> EmitError {
    EmitError::Failed(format!("GW1N-9C FS: {reason}"))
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

struct Tile<'a> {
    kind: usize,
    data: &'a Value,
    origin: Site,
}
struct Grid<'a> {
    db: &'a Value,
    tiles: Vec<Vec<Tile<'a>>>,
}
struct Image {
    rows: Vec<Vec<bool>>,
    init: Vec<Vec<bool>>,
    direct: std::collections::BTreeSet<(Site, usize)>,
}

impl<'a> Grid<'a> {
    fn new(db: &'a Value) -> Result<(Self, Image)> {
        let mut tiles = Vec::new();
        let mut y = 0;
        for row in array(&db["grid"])? {
            let mut line = Vec::new();
            let mut x = 0;
            for id in array(row)? {
                let kind = number(id)?;
                let data = lookup(&db["tiles"], kind).ok_or_else(|| err("unknown tile type"))?;
                line.push(Tile {
                    kind,
                    data,
                    origin: (x, y),
                });
                x += number(&data["width"])?;
            }
            if x != 2836 || line.len() != 47 {
                return Err(err("unexpected row width"));
            }
            y += number(&line[0].data["height"])?;
            tiles.push(line);
        }
        if y != 712 || tiles.len() != 29 {
            return Err(err("unexpected frame count"));
        }
        Ok((
            Self { db, tiles },
            Image {
                rows: vec![vec![false; 2836]; y],
                init: Vec::new(),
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
    // Positive feature numbers are requirements, negative numbers are defaults
    // disabled by the matching feature. Bank records have a leading bank id.
    fn apply(
        &self,
        image: &mut Image,
        site: Site,
        name: &str,
        features: &[i64],
        bank: Option<usize>,
    ) -> Result<()> {
        let section = if name.starts_with("IOB") || name == "BANK" {
            "longval"
        } else {
            "shortval"
        };
        let kind = self.tile(site)?.kind;
        let table = lookup(&self.db[section], kind)
            .ok_or_else(|| err(format!("no {section} for {kind}")))?;
        let entries =
            map(&table[name]).map_err(|_| err(format!("no {name} for tile {kind} at {site:?}")))?;
        'record: for (key, bits) in entries {
            let mut ids = array(key)?.iter();
            if let Some(b) = bank
                && ids.next().and_then(Value::as_u64) != Some(b as u64)
            {
                continue;
            }
            for value in ids {
                let id = value.as_i64().ok_or_else(|| err("bad feature"))?;
                if id == 0 {
                    break;
                }
                if features.contains(&id.abs()) != (id > 0) {
                    continue 'record;
                }
            }
            self.set(image, site, bits)?;
        }
        Ok(())
    }
    fn route(&self, image: &mut Image, pip: &str) -> Result<()> {
        let bad = || err(format!("unsupported PIP {pip}"));
        let (xy, wires) = pip.split_once('/').ok_or_else(bad)?;
        let (dest, src) = wires.split_once('/').ok_or_else(bad)?;
        if (dest.starts_with("XD") && (src.starts_with('F') || src.starts_with("DI")))
            || pip.contains("DUMMY")
        {
            return Ok(());
        }
        let (x, y) = xy
            .strip_prefix('X')
            .and_then(|s| s.split_once('Y'))
            .ok_or_else(bad)?;
        let site = (x.parse().map_err(|_| bad())?, y.parse().map_err(|_| bad())?);
        let tile = self.tile(site)?.data;
        if let Some((_, hclk)) = map(&self.db["hclk_pips"])?.iter().find(|(k, _)| {
            k[0].as_u64() == Some(site.1 as u64) && k[1].as_u64() == Some(site.0 as u64)
        }) && !hclk[dest][src].is_nil()
        {
            return Err(bad());
        }
        // LWSPINE destinations can have both regular and clock sources.
        if !tile["clock_pips"][dest][src].is_nil() {
            return self
                .set(image, site, &tile["clock_pips"][dest][src])
                .map_err(|_| bad());
        }
        self.set(image, site, &tile["pips"][dest][src])
            .map_err(|_| bad())?;
        // The OF -> DI mux and the register's direct-input select are
        // separate fuses. DI -> XD is only a graph bridge.
        if let Some(lane) = dest.strip_prefix("DI")
            && src.strip_prefix("OF") == Some(lane)
            && let Ok(i @ 0..=5) = lane.parse::<usize>()
        {
            image.direct.insert((site, i));
        }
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
pub struct GowinFuseDb(Value);

impl GowinFuseDb {
    pub fn open(family: &str, raw: &[u8]) -> Result<Self> {
        // Feature numbers are local to a database revision. Never interpret a
        // different revision as this layout, even if its family name matches.
        if family != "GW1N-9C"
            || !matches!(
                siloom_archive::fnv1a_bytes(raw),
                0x59a6474f68db9f8c | 0xeffaf006732ef15f
            )
        {
            return Err(err(
                "unsupported fuse database; use Apycula 0.36 GW1N-9C.msgpack.xz or --pnr-json",
            ));
        }
        let mut payload = Vec::new();
        lzma_rs::xz_decompress(&mut Cursor::new(raw), &mut payload).map_err(err)?;
        let db = rmpv::decode::read_value(&mut payload.as_slice()).map_err(err)?;
        Ok(Self(db))
    }
}

impl GowinEmitter<'_> {
    /// Resolve fuses directly from a checked routed design, without JSON or Python.
    pub fn emit_fs(
        &self,
        view: &dyn DeviceView,
        design: &LegalDesign,
        fuses: &GowinFuseDb,
    ) -> Result<String> {
        self.validate(view, design)?;
        if self.device.family_code() != "GW1N-9C" {
            return Err(err("fuse database does not match design"));
        }
        let db = &fuses.0;
        let (grid, mut image) = Grid::new(db)?;
        for (y, row) in grid.tiles.iter().enumerate() {
            for (x, tile) in row.iter().enumerate() {
                if let Some(bits) = lookup(&db["const"], tile.kind) {
                    grid.set(&mut image, (x, y), bits)?;
                }
            }
        }
        for &id in design.pr().net_pips.values().flatten() {
            grid.route(&mut image, &self.device.pip_name(id))?;
        }
        grid.place(&mut image, self.device, design)?;
        frames::encode(db, image)
    }
}
