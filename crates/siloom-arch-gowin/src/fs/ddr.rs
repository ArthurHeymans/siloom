//! GW2A DLL, X4 strobe and paired 8:1 IOLOGIC. The transmit and receive
//! halves must be merged before evaluating the shared fuse predicates.
use super::{Grid, Image, Result, Site, err};
use crate::GowinDb;
use siloom_ir::Cell;
use siloom_physdb::LegalDesign;
use std::collections::BTreeMap;

fn flag(cell: &Cell, key: &str, default: bool) -> Result<bool> {
    let Some(value) = cell.params.get(key) else {
        return Ok(default);
    };
    if value.eq_ignore_ascii_case("true") {
        return Ok(true);
    }
    if value.eq_ignore_ascii_case("false") {
        return Ok(false);
    }
    match siloom_ir::param::parse_int(value) {
        Some(0) => Ok(false),
        Some(1) => Ok(true),
        _ => Err(err(format!("invalid {key}={value}"))),
    }
}
fn supported(cell: &Cell, params: &[&str], attrs: &[&str]) -> Result<()> {
    for key in cell.params.keys() {
        if key != "ID" && !params.contains(&key.as_str()) {
            return Err(err(format!(
                "unsupported {} parameter {key}",
                cell.hier_name
            )));
        }
    }
    for key in cell.attrs.keys() {
        if !matches!(
            key.as_str(),
            "src" | "hdlname" | "module_not_derived" | "keep" | "BEL" | "LOC"
        ) && !attrs.contains(&key.as_str())
        {
            return Err(err(format!(
                "unsupported {} attribute {key}",
                cell.hier_name
            )));
        }
    }
    Ok(())
}

#[derive(Default)]
struct Slot {
    input: Option<bool>,
    output: Option<(i64, i64, bool)>,
    reset: Option<bool>,
    dummy_input: bool,
    dummy_output: bool,
}

impl Grid<'_> {
    pub(super) fn dll(&self, image: &mut Image, site: Site, cell: &Cell) -> Result<()> {
        supported(
            cell,
            &["SCAL_EN", "CODESCAL", "DIV_SEL", "DLL_FORCE"],
            &["DLL_CLKSEL"],
        )?;
        if cell.attrs.get("DLL_CLKSEL").is_some_and(|s| s != "SYSCLK") {
            return Err(err("DLL requires SYSCLK"));
        }
        let mut ids = vec![5, 17, 18, 19]; // SYSCLK, ring oscillator, rounding, active high reset
        if flag(cell, "SCAL_EN", true)? {
            ids.push(13);
            let code = cell.params.get("CODESCAL").map_or("000", String::as_str);
            let scale = u8::from_str_radix(code, 2).map_err(err)?;
            if code.len() != 3 || scale > 7 {
                return Err(err("bad DLL scale"));
            }
            if scale != 0 {
                ids.push(5 + i64::from(scale));
            }
        }
        if flag(cell, "DIV_SEL", false)? {
            ids.push(14);
        }
        if flag(cell, "DLL_FORCE", false)? {
            ids.push(15);
        }
        self.apply(image, site, "DLL0", &ids, None)
    }
    pub(super) fn dqs(&self, image: &mut Image, site: Site, cell: &Cell) -> Result<()> {
        supported(
            cell,
            &["DQS_MODE", "RD_PNTR", "FIFO_MODE_SEL", "GSREN", "HWL"],
            &[],
        )?;
        if !cell
            .params
            .get("DQS_MODE")
            .is_some_and(|s| s.eq_ignore_ascii_case("X4"))
            || flag(cell, "RD_PNTR", false)?
            || flag(cell, "FIFO_MODE_SEL", false)?
        {
            return Err(err(
                "only DQS X4 with default read pointer and FIFO is supported",
            ));
        }
        let mut ids = vec![8, 13, 14, 17, 18, 19, 28, 30, 31, 34, 35];
        if !flag(cell, "GSREN", false)? {
            ids.push(12);
        }
        if flag(cell, "HWL", false)? {
            ids.push(29);
        }
        if site.0 < self.tiles[0].len() / 2 {
            ids.push(7);
        }
        self.apply(image, site, "DQS", &ids, None)
    }
    pub(super) fn serializers(
        &self,
        image: &mut Image,
        dev: &dyn GowinDb,
        design: &LegalDesign,
    ) -> Result<()> {
        let nl = &design.packed().netlist;
        let mut slots = BTreeMap::<Site, Slot>::new();
        for cell in &nl.cells {
            let kind = nl.interner.resolve(cell.kind);
            if !matches!(kind, "OSER8" | "OSER8_MEM" | "IDES8_MEM" | "IOLOGIC_DUMMY") {
                continue;
            }
            let id = design.pr().cell_to_bel[&cell.id];
            let loc = dev
                .bel_coord(id)
                .ok_or_else(|| err("missing IOLOGIC coordinates"))?;
            let site = (loc.x.into(), loc.y.into());
            let slot = slots.entry(site).or_default();
            let name = dev.bel_name(id);
            let (field, mode, params, attrs): (&str, &str, &[&str], &[&str]) = match kind {
                "IOLOGIC_DUMMY" => (
                    if name == "IOLOGICBI" {
                        "INMODE"
                    } else {
                        "OUTMODE"
                    },
                    "DDRENABLE",
                    &["GSREN", "LSREN", "INMODE", "OUTMODE"],
                    &["IOLOGIC_TYPE", "MAIN_CELL"],
                ),
                "IDES8_MEM" => (
                    "INMODE",
                    "MIDDRX4",
                    &["GSREN", "LSREN", "INMODE"],
                    &["IOLOGIC_FCLK"],
                ),
                "OSER8_MEM" => (
                    "OUTMODE",
                    "MODDRX4",
                    &[
                        "GSREN",
                        "LSREN",
                        "HWL",
                        "OUTMODE",
                        "TXCLK_POL",
                        "TCLK_SOURCE",
                    ],
                    &["IOLOGIC_FCLK"],
                ),
                _ => (
                    "OUTMODE",
                    "ODDRX4",
                    &["GSREN", "LSREN", "HWL", "OUTMODE", "TXCLK_POL"],
                    &["IOLOGIC_FCLK"],
                ),
            };
            supported(cell, params, attrs)?;
            if cell
                .params
                .get(field)
                .is_none_or(|v| !v.eq_ignore_ascii_case(mode))
                || !flag(cell, "LSREN", true)?
                || (cell.params.contains_key("INMODE") && cell.params.contains_key("OUTMODE"))
            {
                return Err(err(format!("unsupported {kind} mode at {site:?}")));
            }
            let reset = flag(cell, "GSREN", false)?;
            if slot.reset.replace(reset).is_some_and(|old| old != reset) {
                return Err(err("conflicting IOLOGIC GSREN"));
            }
            if kind == "IOLOGIC_DUMMY" {
                match name {
                    "IOLOGICBI" => slot.dummy_input = true,
                    "IOLOGICBO" => slot.dummy_output = true,
                    _ => return Err(err("unexpected IOLOGIC companion")),
                }
                continue;
            }
            if !matches!(name, "IOLOGICAI" | "IOLOGICAO")
                || flag(cell, "HWL", false)?
                || flag(cell, "TXCLK_POL", false)?
            {
                return Err(err("unsupported IOLOGIC mode"));
            }
            let wire = dev
                .bel_pin_wire(id, "FCLK")
                .ok_or_else(|| err("missing FCLK wire"))?;
            let net = nl
                .port_net(cell.id, "FCLK")
                .ok_or_else(|| err("missing FCLK"))?;
            let source = design
                .pr()
                .net_pips
                .get(&net)
                .and_then(|pips| pips.iter().find(|&&id| dev.pip_dst(id) == Some(wire)))
                .map(|&id| dev.pip_name(id))
                .ok_or_else(|| err("unrouted FCLK"))?;
            if cell
                .attrs
                .get("IOLOGIC_FCLK")
                .is_some_and(|v| Some(v.as_str()) != source.rsplit('/').next())
            {
                return Err(err("IOLOGIC_FCLK contradicts routed PIP"));
            }
            let high = match source.rsplit('/').next() {
                Some("HCLK_OUT0" | "HCLK_OUT1") => false,
                Some("HCLK_OUT2" | "HCLK_OUT3") => true,
                _ => return Err(err(source)),
            };
            match kind {
                "IDES8_MEM" => slot.input = Some(high),
                "OSER8" => slot.output = Some((11, 81, high)),
                _ => {
                    let clk = match cell.params.get("TCLK_SOURCE").map(String::as_str) {
                        None | Some("DQSW0") => 84,
                        Some("DQSW270") => 85,
                        _ => return Err(err("unsupported TCLK_SOURCE")),
                    };
                    slot.output = Some((14, clk, high));
                    if cell
                        .ports
                        .iter()
                        .any(|p| nl.interner.resolve(p.port) == "Q1")
                    {
                        self.apply(image, site, "IOBA", &[92], None)?;
                    }
                }
            }
        }
        for (site, slot) in slots {
            if slot.dummy_input != slot.input.is_some()
                || slot.dummy_output != slot.output.is_some()
            {
                return Err(err("incomplete 8:1 IOLOGIC pair"));
            }
            for (name, main) in [("IOLOGICA", true), ("IOLOGICB", false)] {
                let mut ids = Vec::new();
                if slot.reset == Some(false) {
                    ids.push(27);
                }
                if !main {
                    ids.extend([23, 76]);
                }
                if let Some((mode, wr, high)) = slot.output {
                    ids.extend([wr, 88]);
                    if main {
                        ids.push(mode);
                    }
                    if high {
                        ids.push(79);
                    }
                    if slot.input.is_none() {
                        ids.push(44);
                    }
                }
                if let Some(high) = slot.input {
                    if slot.output.is_none() {
                        return Err(err("standalone IDES8_MEM not supported"));
                    }
                    ids.push(87);
                    if main {
                        ids.extend([7, 74]);
                    }
                    if high {
                        ids.push(86);
                    }
                }
                self.apply(image, site, name, &ids, None)?;
            }
        }
        Ok(())
    }
}
