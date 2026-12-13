//! GW2A unused routing inputs default to nearby toggling logic. First tie off
//! free spans directly, then via quiet spans, then disconnect unused LUT pins.
use super::{Grid, Image, Result, Site};
use std::collections::{BTreeMap, BTreeSet};

type Wires = BTreeMap<Site, BTreeSet<String>>;
fn span(name: &str) -> bool {
    matches!(
        name.as_bytes(),
        [
            b'N' | b'S' | b'E' | b'W',
            b'1' | b'2' | b'8',
            b'0'..=b'9',
            b'0'..=b'9'
        ]
    )
}
fn local(name: &str) -> bool {
    matches!(name.as_bytes(), [b'X', b'0', b'0'..=b'9'])
}
fn quiet(site: Site, src: &str, used: &Wires, parked: &Wires) -> bool {
    if !span(src) {
        return false;
    }
    let global = crate::apycula::wire2global(site.1 as i32 + 1, site.0 as i32 + 1, 55, 56, src);
    let Some((coords, wire)) = global.split_once('_') else {
        return false;
    };
    let Some((row, col)) = coords.trim_start_matches('R').split_once('C') else {
        return false;
    };
    let (Ok(r), Ok(c)) = (row.parse::<usize>(), col.parse::<usize>()) else {
        return false;
    };
    let root = (c - 1, r - 1);
    !used.contains_key(&root)
        || parked
            .get(&root)
            .is_some_and(|set| set.contains(&format!("{wire}0")))
}

#[derive(Clone, Copy, PartialEq)]
enum Pass {
    Constant,
    Span,
    Lut,
}
impl Grid<'_> {
    pub(super) fn park(&self, image: &mut Image, used: &Wires) -> Result<()> {
        let mut parked = Wires::new();
        for pass in [Pass::Constant, Pass::Span, Pass::Lut] {
            for (&site, driven) in used {
                let tile = self.tile(site)?;
                if tile.data["bels"]["LUT0"].is_nil() {
                    continue;
                }
                for mux in tile.routes.muxes.iter() {
                    let dest = mux.dest.as_str();
                    let eligible = if pass == Pass::Lut {
                        matches!(dest.as_bytes(), [b'A'..=b'D', b'0'..=b'5'])
                    } else {
                        local(dest) || (span(dest) && dest.ends_with('0'))
                    };
                    if !eligible
                        || driven.contains(dest)
                        || parked.get(&site).is_some_and(|set| set.contains(dest))
                    {
                        continue;
                    }
                    let source = mux
                        .switches
                        .iter()
                        .filter_map(|switch| {
                            let s = switch.source.as_str();
                            let priority = match s {
                                "VCC" => 0,
                                "VSS" => 1,
                                _ if pass == Pass::Lut
                                    && local(s)
                                    && parked.get(&site).is_some_and(|set| set.contains(s)) =>
                                {
                                    2
                                }
                                _ if pass != Pass::Constant && quiet(site, s, used, &parked) => 3,
                                _ => return None,
                            };
                            Some((priority, switch))
                        })
                        .min_by_key(|(priority, _)| *priority);
                    if let Some((_, switch)) = source {
                        self.connect(image, site, mux, switch)?;
                        parked.entry(site).or_default().insert(dest.to_owned());
                    }
                }
            }
        }
        Ok(())
    }
}
