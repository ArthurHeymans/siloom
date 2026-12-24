//! GW5A input and output registers and serializers. Both directions of a pad
//! share one table, so they are selected together.
use super::attrs::{self, Features};
use super::{Grid, Image, Result, Site, err};
use crate::GowinDb;
use crate::emit::fast_clock_line;
use siloom_ir::{Cell, Netlist, Signal};
use siloom_physdb::LegalDesign;
use std::collections::{BTreeMap, BTreeSet};

/// Whether anything other than ground drives the reset.
fn resets(nl: &Netlist, cell: &Cell) -> bool {
    ["RESET", "CLEAR", "SET", "PRESET"].iter().any(|pin| {
        matches!(nl.port_signal(cell.id, pin),
            Some(Signal::Net(net)) if nl.nets[net].hier_name != "$PACKER_GND")
    })
}

#[derive(Default)]
struct Directions<'a> {
    input: Option<Half<'a>>,
    output: Option<Half<'a>>,
}
struct Half<'a> {
    mode: &'a str,
    /// Mode of the primitive, for the half that its second pad provides.
    main_mode: &'a str,
    reset: bool,
    clock: Option<usize>,
    /// Kind of the flip-flop that the block replaces.
    register: Option<&'a str>,
    /// The register's clock enable is absent or always on.
    enabled: bool,
    params: &'a BTreeMap<String, String>,
}

impl Half<'_> {
    fn common(&self, f: &mut Features) -> Result<()> {
        for (key, value) in self.params {
            match key.as_str() {
                // These have no effect on GW5A.
                "GSREN" | "LSREN" | "INMODE" | "OUTMODE" | "ID" => {}
                "Q0_INIT" | "Q1_INIT" | "INIT" | "TXCLK_POL"
                    if siloom_ir::param::parse_int(value) == Some(0) => {}
                "TXCLK_POL" if siloom_ir::param::parse_int(value) == Some(1) => {
                    f.set("TXCLK_POL", "1")?;
                }
                "HWL" if value.eq_ignore_ascii_case("false") => {}
                "HWL" if value.eq_ignore_ascii_case("true") => {
                    f.set("HWL", "TRUE")?;
                }
                _ => return Err(err(format!("unsupported I/O logic {key}={value}"))),
            }
        }
        if !self.params.contains_key("TXCLK_POL") {
            f.set("TXCLK_POL", "0")?;
        }
        f.set("GSR", "ENGSR")?;
        Ok(())
    }
    /// The select fields of the four fast clock lines are partly shared.
    fn clock(&self, f: &mut Features, fields: [&str; 3]) -> Result<()> {
        if let Some(line) = self.clock {
            f.set(fields[0], &format!("HCLK{line}"))?;
            f.set(fields[1], &format!("HCLK{line}"))?;
            f.set(fields[2], &format!("HCLK{line}_"))?;
            let shared = if line % 2 == 0 {
                "FCLKSEL3"
            } else {
                "FCLKSEL4"
            };
            f.set(shared, &format!("HCLK{line}"))?;
        }
        Ok(())
    }
    /// A flip-flop moved from the fabric. `side` is `I` or `O`.
    fn flip_flop(&self, f: &mut Features, side: char, kind: &str) -> Result<()> {
        f.set(&format!("CLK{side}MUX"), "ENABLE")?;
        if kind.starts_with("DFFN") {
            f.set(&format!("CLK{side}MUX_1"), "0")?;
            f.set(&format!("CLK{side}MUX_CLK"), "INV")?;
            // The vendor's name for the falling edge.
            if side == 'I' {
                f.set("IREG_INREGMODE", "LATCH")?;
            } else {
                f.set("OREG_OUTREGMODE", "LATCH")?;
                f.set("TREG_OUTREGMODE", "LATCH")?;
            }
        }
        if side == 'O' {
            f.set("OUTMODE", "OREG")?;
        }
        if self.enabled {
            f.set(&format!("CE{side}MUX_1"), "1")?;
        }
        if !self.reset {
            f.set(&format!("LSR{side}MUX_0"), "0")?;
        }
        if !kind.contains(['C', 'P']) {
            f.set("SRMODE", "LSR_OVER_CE")?;
        }
        if kind.contains(['S', 'P']) {
            f.set(&format!("{side}REG_REGSET"), "SET")?;
        }
        Ok(())
    }
    fn output(&self, f: &mut Features) -> Result<()> {
        self.common(f)?;
        if let Some(kind) = self.register {
            return self.flip_flop(f, 'O', kind);
        }
        self.clock(f, ["FCLKSEL0", "FCLKSEL1", "FCLKSEL2"])?;
        if self.clock.is_some() {
            f.set("WRFCLKSEL", "UNK102")?;
        }
        f.set("CLKOMUX", "ENABLE")?;
        f.set("OCLKCE", "CE")?;
        let video = self.main_mode == "VIDEOTX";
        let reset = if self.reset && !video { "1" } else { "0" };
        f.set("LSROMUX_0", reset)?;
        match self.mode {
            _ if video => {
                f.set("OUTMODE", "LVDSOUT")?;
            }
            "ODDRX5" => {
                f.set("HWL", "TRUE")?;
                f.set("CLKOMUX_CLK", "SIG")?;
                f.set("OUTMODE", "ODDRX5")?;
            }
            "DDRENABLE" => {
                f.set("CLKOMUX_CLK", "SIG")?;
                f.set("OUTCLK", "ENABLE")?;
            }
            mode => {
                f.set("OUTMODE", mode)?;
            }
        }
        Ok(())
    }
    fn input(&self, f: &mut Features) -> Result<()> {
        self.common(f)?;
        if let Some(kind) = self.register {
            return self.flip_flop(f, 'I', kind);
        }
        self.clock(f, ["FCLKSEL5", "FCLKSEL6", "FCLKSEL7"])?;
        f.set("LSRMUX_LSR", "SIG")?;
        let second = self.mode == "DDRENABLE";
        let reset = if self.reset && !second { "1" } else { "0" };
        f.set("LSRIMUX_0", reset)?;
        let mode = if self.mode == "VIDEORX" {
            "LVDSIN"
        } else {
            self.mode
        };
        f.set("INMODE", mode)?;
        if !second {
            f.set("CLKIMUX", "ENABLE")?;
        }
        Ok(())
    }
}

/// Pads whose output enable comes from their own I/O logic.
pub(super) fn enables_from_logic(
    dev: &dyn GowinDb,
    design: &LegalDesign,
) -> Result<BTreeSet<(Site, char)>> {
    let nl = &design.packed().netlist;
    let mut pads = BTreeSet::new();
    for cell in &nl.cells {
        let kind = nl.interner.resolve(cell.kind);
        // The packer leaves TX inputs connected only for this case.
        let used = ["TX", "TX0", "TX1", "TX2", "TX3"]
            .iter()
            .any(|pin| nl.port_signal(cell.id, pin).is_some());
        if crate::arch::is_gowin_iologic(kind) && used {
            pads.insert(location(dev, design, cell)?);
        }
    }
    Ok(pads)
}

/// Tile and pad letter of an I/O logic cell.
fn location(dev: &dyn GowinDb, design: &LegalDesign, cell: &Cell) -> Result<(Site, char)> {
    let bel = design.pr().cell_to_bel[&cell.id];
    let at = dev
        .bel_coord(bel)
        .ok_or_else(|| err("I/O logic without a tile"))?;
    let letter = match dev.bel_name(bel) {
        "IOLOGICAI" | "IOLOGICAO" => 'A',
        "IOLOGICBI" | "IOLOGICBO" => 'B',
        other => return Err(err(format!("I/O logic at {other}"))),
    };
    Ok(((at.x.into(), at.y.into()), letter))
}

impl Grid<'_> {
    pub(super) fn gearboxes(
        &self,
        image: &mut Image,
        dev: &dyn GowinDb,
        design: &LegalDesign,
    ) -> Result<()> {
        let nl = &design.packed().netlist;
        let mut pads = BTreeMap::<(Site, char), Directions>::new();
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            let second = kind == "IOLOGIC_DUMMY";
            if !second && !crate::arch::is_gowin_iologic(kind) {
                continue;
            }
            let main = if second {
                let name = cell.attrs.get("MAIN_CELL");
                nl.cells
                    .iter()
                    .find(|c| Some(c.hier_name.as_str()) == name.map(String::as_str))
                    .ok_or_else(|| err("half of an I/O logic pair without its primitive"))?
            } else {
                cell
            };
            let input = cell.params.contains_key("INMODE");
            let key = if input { "INMODE" } else { "OUTMODE" };
            let half = Half {
                mode: cell
                    .params
                    .get(key)
                    .ok_or_else(|| err("I/O logic without a mode"))?,
                main_mode: main.params.get(key).map_or("", String::as_str),
                reset: resets(nl, main),
                clock: nl
                    .port_signal(main.id, "FCLK")
                    .map(|_| fast_clock_line(dev, design, main))
                    .transpose()?,
                register: ["IREG_TYPE", "OREG_TYPE"]
                    .iter()
                    .find_map(|key| cell.attrs.get(*key))
                    .map(String::as_str),
                enabled: nl
                    .port_net(cell.id, "CE")
                    .is_none_or(|net| nl.nets[net].hier_name == "$PACKER_VCC"),
                params: &cell.params,
            };
            // OSER8 needs nothing from the second pad.
            if second && half.main_mode == "ODDRX4" {
                continue;
            }
            let pad = pads.entry(location(dev, design, cell)?).or_default();
            let slot = if input {
                &mut pad.input
            } else {
                &mut pad.output
            };
            if slot.replace(half).is_some() {
                return Err(err("two I/O logic cells in one place"));
            }
        }
        for ((site, letter), pad) in pads {
            let mut f = Features::new(self.db, &attrs::IOLOGIC)?;
            match &pad.output {
                Some(half) => half.output(&mut f)?,
                None => {
                    f.set("LSROMUX_0", "0")?;
                }
            }
            match &pad.input {
                Some(half) => half.input(&mut f)?,
                None => {
                    f.set("LSRIMUX_0", "0")?;
                }
            }
            let site = self.pad_fuses(site, &format!("IOB{letter}"))?;
            self.apply(image, site, &format!("IOLOGIC{letter}"), &f.ids, None)?;
        }
        Ok(())
    }
}
