//! Block RAM modes, port options and initial contents.
use super::attrs::{self, Features};
use super::{Grid, Image, Layout, Result, Site, array, err, map, number};
use siloom_ir::{Cell, Netlist};

/// Frames that hold the contents of one memory.
const INIT_FRAMES: usize = 256;
/// Data lines of one memory: 18 bits, four address quarters. GW5A frames have
/// one bit for each. GW1N and GW2A spread them over the three tiles.
const INIT_LINES: usize = 72;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Single,
    SemiDual,
    Dual,
    Rom,
}
impl Mode {
    fn parse(kind: &str) -> Option<Self> {
        match kind {
            "SP" => Some(Self::Single),
            "SDP" => Some(Self::SemiDual),
            "DP" => Some(Self::Dual),
            "ROM" => Some(Self::Rom),
            _ => None,
        }
    }
    /// Prefix of the mode's port attributes and suffix of its tile table.
    fn name(self) -> &'static str {
        match self {
            Self::Single => "SP",
            Self::SemiDual => "SDP",
            Self::Dual => "DP",
            Self::Rom => "ROM",
        }
    }
    /// Whether one parameter without a port suffix configures both ports.
    fn shares_ports(self) -> bool {
        matches!(self, Self::Single | Self::Rom)
    }
}

/// Settings of port A or B.
struct Port {
    letter: char,
    width: u64,
    select: u64,
    registered: bool,
    write: u64,
    /// Every byte-enable pin is a constant.
    fixed_bytes: bool,
}
impl Port {
    fn wide(&self) -> bool {
        self.width >= 32
    }
}

struct Pins<'a>(&'a Netlist, &'a Cell);
impl Pins<'_> {
    /// The low address pins of a 16-bit or wider port are its byte enables.
    fn constant(&self, prefix: &str, count: u64) -> bool {
        (0..count).all(|i| {
            self.0
                .port_net(self.1.id, &format!("{prefix}{i}"))
                .is_none_or(|net| {
                    matches!(
                        self.0.nets[net].hier_name.as_str(),
                        "$PACKER_GND" | "$PACKER_VCC"
                    )
                })
        })
    }
}

/// The packer writes every integer parameter as a binary string.
fn binary(cell: &Cell, key: &str, default: u64) -> Result<u64> {
    cell.params.get(key).map_or(Ok(default), |v| {
        u64::from_str_radix(v, 2).map_err(|_| err(format!("bad {key}={v}")))
    })
}

fn ports(mode: Mode, cell: &Cell, pins: &Pins) -> Result<[Port; 2]> {
    let x9 = cell.attrs.get("BSRAM_SUBTYPE").is_some_and(|s| s == "X9");
    let port = |index: u64| -> Result<Port> {
        let key = |name: &str, separator: &str| {
            if mode.shares_ports() {
                name.to_owned()
            } else {
                format!("{name}{separator}{index}")
            }
        };
        let width = binary(cell, &key("BIT_WIDTH", "_"), if x9 { 36 } else { 32 })?;
        let bytes = width / 8;
        let fixed_bytes = match (mode, index) {
            _ if width < 16 => false,
            (Mode::Rom, _) => false,
            // The packer moves the upper two enables of a wide SP to port B. With
            // any of them driven, both ports read their pins. Apicula misses the
            // ones on port B, and then writes disabled bytes (measured on GW2A-18C).
            (Mode::Single, _) if width >= 32 => pins.constant("AD", 2) && pins.constant("ADB", 2),
            (Mode::Single, index) => index == 0 && pins.constant("AD", 2),
            (Mode::SemiDual, 0) => pins.constant("ADA", bytes),
            // The read port follows the write port, see `encode`.
            (Mode::SemiDual, _) => true,
            (Mode::Dual, 0) => pins.constant("ADA", bytes),
            (Mode::Dual, _) => pins.constant("ADB", bytes),
        };
        let registered = match mode {
            Mode::Dual => binary(cell, &format!("READ_MODE{index}"), 0)?,
            _ => binary(cell, "READ_MODE", 0)?,
        };
        Ok(Port {
            letter: if index == 0 { 'A' } else { 'B' },
            width,
            select: binary(
                cell,
                &key("BLK_SEL", "_"),
                if mode == Mode::Rom { 7 } else { 0 },
            )?,
            registered: registered == 1,
            write: match mode {
                Mode::Single => binary(cell, "WRITE_MODE", 0)?,
                Mode::Dual => binary(cell, &format!("WRITE_MODE{index}"), 0)?,
                Mode::SemiDual | Mode::Rom => 0,
            },
            fixed_bytes,
        })
    };
    let [a, mut b] = [port(0)?, port(1)?];
    if mode == Mode::SemiDual {
        b.fixed_bytes = a.fixed_bytes && (a.wide() || b.width >= 16);
    }
    if mode == Mode::Dual && (a.wide() || b.wide()) {
        return Err(err("dual-port memories have at most 18 data bits"));
    }
    Ok([a, b])
}

impl Grid<'_> {
    pub(super) fn bsram(
        &self,
        image: &mut Image,
        (x, y): Site,
        kind: &str,
        cell: &Cell,
        nl: &Netlist,
    ) -> Result<()> {
        let mode = Mode::parse(kind).ok_or_else(|| err("unknown memory mode"))?;
        let mut f = Features::new(self.db, &attrs::BSRAM)?;
        f.set("MODE", "ENABLE")?;
        // The vendor leaves this row clear on GW5A-25A in every mode.
        if !self.layout.is_5a() {
            f.set("GSR", "DISABLE")?;
        }
        match cell.params.get("RESET_MODE").map(String::as_str) {
            None | Some("SYNC") => {}
            Some("ASYNC") => {
                f.set("OUTREG_ASYNC", "RESET")?;
            }
            Some(other) => return Err(err(format!("bad RESET_MODE={other}"))),
        }
        if mode == Mode::Rom {
            // The vendor inverts port A's enable in every ROM.
            f.set("CEMUX_CEA", "INV")?;
        }
        for port in ports(mode, cell, &Pins(nl, cell))? {
            let Port { letter, width, .. } = port;
            let attr = |suffix: &str| format!("{}{letter}_{suffix}", mode.name());
            for i in (0..3).filter(|i| port.select >> i & 1 == 0) {
                f.set(&format!("CS{letter}_{i}"), "SET")?;
            }
            let value = match width {
                1 => "1",
                2 => "2",
                4 => "4",
                8 | 9 => "9",
                16 | 18 => "16",
                32 | 36 => "X36",
                _ => return Err(err(format!("unsupported memory width {width}"))),
            };
            match (mode, port.wide()) {
                // A wide single-port memory has no width setting.
                (Mode::Single, true) => {}
                (_, true) => {
                    f.set(&format!("DBLW{letter}"), value)?;
                }
                (_, false) => {
                    f.set(&attr("DATA_WIDTH"), value)?;
                }
            }
            let bytes = if port.fixed_bytes {
                "ENABLE"
            } else {
                "DISABLE"
            };
            f.set(&attr("BEHB"), bytes)?;
            f.set(&attr("BELB"), bytes)?;
            if port.registered {
                f.set(&attr("REGMODE"), "OUTREG")?;
            }
            match port.write {
                0 => {}
                1 => {
                    f.set(&attr("MODE"), "WT")?;
                }
                2 => {
                    f.set(&attr("MODE"), "RBW")?;
                }
                other => return Err(err(format!("unsupported write mode {other}"))),
            }
        }
        if cell.params.keys().any(|k| k.starts_with("INIT_RAM_")) {
            self.bsram_init(image, (x, y), cell)?;
        }
        let table = format!("BSRAM_{}", mode.name());
        for col in x..x + 3 {
            self.apply(image, (col, y), &table, &f.ids, None)?;
        }
        Ok(())
    }

    /// Place the set bits of `INIT_RAM_*`. GW1N and GW2A append frames for each
    /// physical memory row after the logic array, including space for blocks
    /// without contents. GW5A sends 256 frames for each initialized column,
    /// with both memory rows side by side.
    fn bsram_init(&self, image: &mut Image, (x, y): Site, cell: &Cell) -> Result<()> {
        let mut rows = array(&self.db["simplio_rows"])?
            .iter()
            .map(number)
            .collect::<Result<Vec<_>>>()?;
        rows.sort_unstable();
        let row = rows
            .iter()
            .position(|&r| r == y)
            .ok_or_else(|| err("invalid memory row"))?;
        let bits = self.init_bits(cell)?;
        if matches!(self.layout, Layout::Gw5a25a(_)) {
            let width = rows.len() * INIT_LINES;
            let block = image
                .ram_columns
                .entry(x)
                .or_insert_with(|| vec![vec![false; width]; INIT_FRAMES]);
            for (frame, column) in bits {
                let line = (INIT_LINES - 1)
                    .checked_sub(column)
                    .ok_or_else(|| err("memory column outside frame"))?;
                block[frame][row * INIT_LINES + line] = true;
            }
            return Ok(());
        }
        let offset = self.tile((x, 0))?.origin.0;
        if image.init.is_empty() {
            let width = image.rows[0].len();
            image
                .init
                .resize(rows.len() * INIT_FRAMES, vec![false; width]);
        }
        for (frame, column) in bits {
            *image.init[row * INIT_FRAMES + INIT_FRAMES - 1 - frame]
                .get_mut(offset + column)
                .ok_or_else(|| err("memory column outside frame"))? = true;
        }
        Ok(())
    }

    /// `(frame, column)` of each set bit within one memory.
    fn init_bits(&self, cell: &Cell) -> Result<Vec<(usize, usize)>> {
        let mut columns = [None; INIT_LINES];
        for (pair, line) in map(&self.db["logicinfo"]["BSRAM_INIT"])? {
            if let Some(column) = columns.get_mut(number(line)?) {
                *column = number(&pair[0])?.checked_sub(1);
            }
        }
        let word = if cell.attrs.get("BSRAM_SUBTYPE").is_some_and(|s| s == "X9") {
            9
        } else {
            8
        };
        let mut set = Vec::new();
        for (key, bits) in &cell.params {
            let Some(suffix) = key.strip_prefix("INIT_RAM_") else {
                continue;
            };
            let row = usize::from_str_radix(suffix, 16).map_err(err)?;
            if row >= 64
                || suffix != format!("{row:02X}")
                || bits.len() != word * 32
                || !bits.bytes().all(|bit| matches!(bit, b'0' | b'1'))
            {
                return Err(err(format!("malformed {key}")));
            }
            for (i, _) in bits.bytes().rev().enumerate().filter(|&(_, b)| b == b'1') {
                // The ninth (parity) bit shares the eighth bit's address.
                let addr = row * 256 + (i / word) * 8 + (i % word).min(7);
                let lane = (i / word % 2) * 9 + i % word;
                let column = columns[lane * 4 + (addr >> 12)]
                    .ok_or_else(|| err("missing memory fuse column"))?;
                let frame = ((addr & 16) << 3) | ((addr & 32) << 1) | ((addr >> 6) & 63);
                set.push((frame, column));
            }
        }
        Ok(set)
    }
}
