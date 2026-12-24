//! GW5A DSP packing: pin names, `MULT27X36` as a pair of `MULTALU27X18`, and
//! the dedicated buses that chain neighbouring blocks.
use super::{ConstNets, copy_cell_port, strip_port_brackets};
use crate::arch::dsp5a_z;
use crate::device::GowinDb;
use rustc_hash::FxHashSet;
use siloom_ir::{CellId, Netlist, PortDir};
use siloom_pack::PackError;
use siloom_physdb::{BelId, RelativeCluster, TileCoord};
use std::collections::BTreeMap;

/// Dedicated buses from one block to the next: output, input, width.
const CASCADES: [(&str, &str, usize); 2] = [("CASO", "CASI", 48), ("SOA", "SIA", 27)];

pub(super) fn pack(
    nl: &mut Netlist,
    consts: &ConstNets,
    cells: Vec<CellId>,
    device: &dyn GowinDb,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
    clusters: &mut Vec<RelativeCluster>,
) -> Result<(), PackError> {
    let mut blocks = Vec::new();
    for cell in cells {
        strip_port_brackets(nl, cell);
        if nl.cell_kind(cell) == "MULT27X36" {
            blocks.extend(split_mult27x36(nl, cell)?);
        } else {
            blocks.push(cell);
        }
    }
    for &cell in &blocks {
        // An unused clock would make timing analysis see registers.
        for clock in ["CLK0", "CLK1"] {
            let used = |(key, value): (&String, &String)| key.ends_with("_CLK") && value == clock;
            if !nl.cells[cell].params.iter().any(used) {
                nl.disconnect_port(cell, clock);
            }
        }
        // Both halves of the accumulator select have their own pin.
        if nl.rename_port(cell, "ACCSEL", "ACCSEL0") {
            copy_cell_port(nl, cell, "ACCSEL0", "ACCSEL1")?;
        }
    }
    chain(nl, consts, &blocks, device, fixed_bels, clusters)
}

/// Build the 27x36 multiplier from two blocks. Both take `A` and `D`. The first
/// multiplies the low half of `B` and passes its result up the cascade.
fn split_mult27x36(nl: &mut Netlist, low: CellId) -> Result<[CellId; 2], PackError> {
    let name = nl.cells[low].hier_name.clone();
    let high = nl.add_cell(format!("{name}$high"), "MULTALU27X18");
    nl.cells[low].kind = nl.interner.intern("MULTALU27X18");
    nl.cells[high].params = nl.cells[low].params.clone();
    let one = || "00000000000000000000000000000001".to_owned();
    nl.cells[low].attrs.insert("MULT27X36_MAIN".into(), one());
    nl.cells[high].attrs.insert("MULT27X36_AUX".into(), one());
    let buses = [("A", 27), ("D", 26), ("CLK", 2), ("CE", 2), ("RESET", 2)];
    let shared = buses
        .into_iter()
        .flat_map(|(bus, width)| (0..width).map(move |i| format!("{bus}{i}")))
        .chain(["PSEL".to_owned(), "PADDSUB".to_owned()]);
    for pin in shared {
        if let Some(net) = nl.port_net(low, &pin) {
            nl.connect(high, &pin, PortDir::Input, net)?;
        }
    }
    let upper = [("B", 18, PortDir::Input), ("DOUT", 45, PortDir::Output)];
    for (bus, width, dir) in upper {
        for i in 0..width {
            if let Some(net) = nl.port_net(low, &format!("{bus}{}", i + 18)) {
                nl.disconnect_port(low, &format!("{bus}{}", i + 18));
                nl.connect(high, &format!("{bus}{i}"), dir, net)?;
            }
        }
    }
    for i in 0..48 {
        let net = nl.add_net(format!("{name}$cascade[{i}]"));
        nl.connect(low, &format!("CASO{i}"), PortDir::Output, net)?;
        nl.connect(high, &format!("CASI{i}"), PortDir::Input, net)?;
    }
    Ok([low, high])
}

/// The block whose `output` bus feeds the whole `input` bus of `cell`.
fn source(
    nl: &Netlist,
    consts: &ConstNets,
    cell: CellId,
    (output, input, width): (&str, &str, usize),
) -> Result<Option<CellId>, PackError> {
    let fail = |why: &str| {
        PackError::Failed(format!(
            "DSP `{}` input {input}: {why}",
            nl.cells[cell].hier_name
        ))
    };
    let mut from = None;
    let mut used = 0;
    for i in 0..width {
        let Some(net) = nl.port_net(cell, &format!("{input}{i}")) else {
            continue;
        };
        let Some(driver) = &nl.nets[net].driver else {
            continue;
        };
        if consts.is_const(Some(net)) {
            continue;
        }
        if nl.interner.resolve(driver.port) != format!("{output}{i}")
            || dsp5a_z(nl.cell_kind(driver.cell)).is_none()
            || nl.nets[net].users.len() != 1
            || *from.get_or_insert(driver.cell) != driver.cell
        {
            return Err(fail("only the cascade output of one DSP can drive it"));
        }
        used += 1;
    }
    if used != 0 && used != width {
        return Err(fail("the cascade must be connected in full"));
    }
    Ok(from)
}

/// Detach the dedicated buses and keep chained blocks next to each other.
fn chain(
    nl: &mut Netlist,
    consts: &ConstNets,
    blocks: &[CellId],
    device: &dyn GowinDb,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
    clusters: &mut Vec<RelativeCluster>,
) -> Result<(), PackError> {
    // (block, its predecessor)
    let mut links: Vec<(CellId, CellId)> = Vec::new();
    for &cell in blocks {
        for cascade in CASCADES {
            let Some(from) = source(nl, consts, cell, cascade)? else {
                continue;
            };
            if cascade.0 == "CASO" {
                let used = || "00000000000000000000000000000001".to_owned();
                nl.cells[from]
                    .attrs
                    .insert("USE_CASCADE_OUT".into(), used());
                nl.cells[cell].attrs.insert("USE_CASCADE_IN".into(), used());
            }
            if !links.contains(&(cell, from)) {
                links.push((cell, from));
            }
        }
    }
    let conflict = |nl: &Netlist, cell: CellId| {
        PackError::Failed(format!(
            "DSP `{}` cannot be placed next to all blocks in its cascade",
            nl.cells[cell].hier_name
        ))
    };
    let mut starts: FxHashSet<CellId> = links.iter().map(|&(_, from)| from).collect();
    for &(cell, from) in &links {
        starts.remove(&cell);
        let repeated = |key: fn(&(CellId, CellId)) -> CellId, value| {
            links.iter().filter(|l| key(l) == value).count() > 1
        };
        if repeated(|l| l.0, cell) || repeated(|l| l.1, from) {
            return Err(conflict(nl, cell));
        }
    }
    let mut placed = 0;
    for &root in blocks.iter().filter(|cell| starts.contains(cell)) {
        let kind = nl.cell_kind(root);
        let base = dsp5a_z(kind).unwrap_or_default();
        // Blocks that can hold the root, row by row from left to right.
        let mut sites: Vec<(TileCoord, BelId)> = (0..device.num_bels())
            .map(|i| BelId(i as u32))
            .filter(|&b| device.bel_kind(b) == Some(kind) && device.bel_z(b) == Some(base))
            .filter_map(|b| Some((device.bel_coord(b)?, b)))
            .collect();
        sites.sort_unstable_by_key(|(tile, _)| (tile.y, tile.x));
        let chain: Vec<CellId> = std::iter::successors(Some(root), |&at| {
            links.iter().find(|&&(_, from)| from == at).map(|l| l.0)
        })
        .collect();
        let locked = fixed_bels.get(&root).copied();
        let start = locked.map_or(Some(0), |bel| sites.iter().position(|s| s.1 == bel));
        // The bus does not continue in the next row.
        let run = start
            .and_then(|at| sites.get(at..at + chain.len()))
            .filter(|run| run.iter().all(|(tile, _)| tile.y == run[0].0.y));
        let Some(sites) = run else {
            return Err(PackError::Failed(format!(
                "no room for the chain of {} DSPs that starts at `{}`",
                chain.len(),
                nl.cells[root].hier_name
            )));
        };
        let offset = |n: usize| sites[n].0.x as i16 - sites[0].0.x as i16;
        // The bus also crosses the gap in the middle of the chip. Offsets are
        // then only right from this start, so other chains must fit without it.
        let crosses = (1..chain.len()).any(|n| offset(n) != offset(1) * n as i16);
        if crosses && locked.is_none() {
            if fixed_bels.values().any(|&bel| bel == sites[0].1) {
                return Err(conflict(nl, root));
            }
            fixed_bels.insert(root, sites[0].1);
        }
        let members: Vec<_> = chain
            .iter()
            .enumerate()
            .skip(1)
            .map(|(n, &cell)| {
                let z = dsp5a_z(nl.cell_kind(cell)).unwrap_or_default();
                (cell, offset(n), 0, z as i16 - base as i16)
            })
            .collect();
        placed += members.len();
        clusters.push(RelativeCluster {
            root,
            members,
            require_root_z: None,
        });
    }
    // Blocks in a loop have no start.
    if placed != links.len() {
        return Err(conflict(nl, links[0].0));
    }
    let pins = |select: fn(&(&'static str, &'static str, usize)) -> &'static str| {
        CASCADES
            .into_iter()
            .flat_map(move |c| (0..c.2).map(move |i| format!("{}{i}", select(&c))))
    };
    for &cell in blocks {
        for pin in pins(|c| c.1) {
            nl.disconnect_port(cell, &pin);
        }
    }
    // Only the inputs detached above can take a cascade output.
    for &cell in blocks {
        for pin in pins(|c| c.0) {
            if let Some(net) = nl.port_net(cell, &pin)
                && !nl.nets[net].users.is_empty()
            {
                return Err(PackError::Failed(format!(
                    "DSP `{}` output {pin} can only drive the cascade input of the next DSP",
                    nl.cells[cell].hier_name
                )));
            }
            nl.disconnect_port(cell, &pin);
        }
    }
    Ok(())
}
