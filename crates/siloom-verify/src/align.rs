//! Port and sequential-register boundary alignment between a canonical
//! reference netlist and a canonical decoded candidate netlist.

use crate::canon::{CANON_BOX_KIND, CANON_DFF_KIND, VerifyError};
use crate::signature::align_by_function;
use siloom_ir::{NetId, Netlist, PortDir, Signal};
use std::collections::{BTreeMap, BTreeSet};

/// Physical logic-cell coordinate `(x, y, z)` on iCE40.
pub type TileSite = (u16, u16, u8);

/// Untrusted register-correspondence witness mapping reference flip-flop and
/// block RAM hierarchical names to decoded physical sites.
///
/// The verifier treats this purely as a naming hint: after renaming decoded
/// flops and RAM boxes according to the bijection, every combinational cone
/// (`D`, `CLK`, `ARST`, `ARVAL`, `INITVAL`, every box input, and all primary
/// outputs) is formally proved equivalent and box parameters must match. A
/// wrong map can never cause a false `Verified` result.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct BoundaryMap {
    /// Reference flip-flop `hier_name` -> decoded physical site `(x, y, z)`.
    pub ref_flop_to_site: BTreeMap<String, TileSite>,
    /// Reference block RAM `hier_name` -> decoded RAMB tile `(x, y)`.
    pub ref_ram_to_site: BTreeMap<String, (u16, u16)>,
}

impl BoundaryMap {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(&mut self, ref_flop: impl Into<String>, site: TileSite) {
        self.ref_flop_to_site.insert(ref_flop.into(), site);
    }

    pub fn insert_ram(&mut self, ref_ram: impl Into<String>, ramb_tile: (u16, u16)) {
        self.ref_ram_to_site.insert(ref_ram.into(), ramb_tile);
    }

    pub fn is_empty(&self) -> bool {
        self.ref_flop_to_site.is_empty() && self.ref_ram_to_site.is_empty()
    }
}

/// Format the canonical physical flop name produced by the iCE40 `.asc` decoder.
pub fn site_flop_name(x: u16, y: u16, z: u8) -> String {
    format!("LC_X{x}_Y{y}_Z{z}")
}

/// Format the canonical block RAM box name produced by the iCE40 `.asc`
/// decoder for the RAM whose RAMB tile is `(x, y)`.
pub fn site_ram_name(x: u16, y: u16) -> String {
    format!("RAM_X{x}_Y{y}")
}

/// Validate that primary I/O top ports match exactly in name, direction, and
/// bit width, and align sequential flop names in `candidate` to match
/// `reference`.
///
/// Alignment strategy for flip-flops:
/// 1. If `reference` and `candidate` have zero flops, nothing to align.
/// 2. If `boundary_map` names any flop, apply its strict bijection
///    `ref_flop -> site_flop_name(x, y, z)`.
/// 3. Else if the exact set of flop `hier_name`s already matches (as in Gowin
///    PNR JSON), keep them as-is.
/// 4. Else attempt **unambiguous direct-to-PO inference**: if every flop's `Q`
///    in both netlists directly drives a unique primary output port bit (for
///    example `cnt[0]..cnt[3]` in a counter), infer the unique bijection from
///    matching `(port_name, bit_idx)`.
/// 5. Otherwise pair flops and boxes by function
///    ([`align_by_function`](crate::signature::align_by_function)), or fail
///    closed with [`VerifyError::Alignment`] if that is ambiguous.
///
/// With a `boundary_map`, block RAM boxes are renamed through
/// `ref_ram_to_site`; boxes it does not name keep their names, and the oracle
/// fails closed unless both sides then have the same box names. Without one,
/// box names that differ are paired by function, along with the flops.
pub fn align_boundaries(
    reference: &Netlist,
    candidate: &mut Netlist,
    boundary_map: Option<&BoundaryMap>,
) -> Result<(), VerifyError> {
    check_top_ports(reference, candidate)?;
    if let Some(map) = boundary_map {
        align_rams(reference, candidate, map)?;
    } else if cell_names(reference, CANON_BOX_KIND) != cell_names(candidate, CANON_BOX_KIND) {
        align_by_function(reference, candidate)?;
    }
    check_box_params(reference, candidate)?;

    let ref_flops = collect_flops(reference)?;
    let cand_flops = collect_flops(candidate)?;

    if ref_flops.len() != cand_flops.len() {
        return Err(VerifyError::Alignment(format!(
            "flip-flop count mismatch: reference has {}, candidate has {}",
            ref_flops.len(),
            cand_flops.len()
        )));
    }
    if ref_flops.is_empty() {
        return Ok(());
    }

    if let Some(map) = boundary_map.filter(|m| !m.ref_flop_to_site.is_empty()) {
        return apply_boundary_map(&ref_flops, &cand_flops, candidate, map);
    }

    let ref_names: BTreeSet<&str> = ref_flops.keys().map(String::as_str).collect();
    let cand_names: BTreeSet<&str> = cand_flops.keys().map(String::as_str).collect();
    if ref_names == cand_names {
        return Ok(());
    }

    // Try unambiguous direct Q -> primary output bijection.
    let ref_po_map = direct_po_flop_map(reference, &ref_flops);
    let cand_po_map = direct_po_flop_map(candidate, &cand_flops);

    if ref_po_map.len() == ref_flops.len()
        && cand_po_map.len() == cand_flops.len()
        && ref_po_map.keys().eq(cand_po_map.keys())
    {
        let mut rename: BTreeMap<String, String> = BTreeMap::new();
        for (po_key, ref_name) in &ref_po_map {
            let cand_name = &cand_po_map[po_key];
            if rename.insert(cand_name.clone(), ref_name.clone()).is_some() {
                return Err(VerifyError::Alignment(format!(
                    "ambiguous PO-based flop mapping for `{cand_name}`"
                )));
            }
        }
        rename_flops(candidate, &rename);
        return Ok(());
    }

    align_by_function(reference, candidate)
}

fn cell_names<'a>(nl: &'a Netlist, kind: &str) -> BTreeSet<&'a str> {
    nl.cells
        .iter()
        .filter(|c| nl.interner.resolve(c.kind) == kind)
        .map(|c| c.hier_name.as_str())
        .collect()
}

fn check_top_ports(reference: &Netlist, candidate: &Netlist) -> Result<(), VerifyError> {
    fn to_map<'a>(
        nl: &'a Netlist,
        side: &str,
    ) -> Result<BTreeMap<&'a str, (PortDir, usize)>, VerifyError> {
        let mut out = BTreeMap::new();
        for tp in &nl.top_ports {
            if tp.bits.is_empty() {
                return Err(VerifyError::Alignment(format!(
                    "{side}: empty top port `{}`",
                    tp.name
                )));
            }
            if out
                .insert(tp.name.as_str(), (tp.dir, tp.bits.len()))
                .is_some()
            {
                return Err(VerifyError::Alignment(format!(
                    "{side}: duplicate top port `{}`",
                    tp.name
                )));
            }
        }
        Ok(out)
    }

    let ref_ports = to_map(reference, "reference")?;
    let cand_ports = to_map(candidate, "candidate")?;
    if ref_ports != cand_ports {
        return Err(VerifyError::Alignment(format!(
            "top-level ports do not match: reference={ref_ports:?}, candidate={cand_ports:?}"
        )));
    }
    Ok(())
}

/// Map `hier_name -> q_net` for every `CANON_DFF` in `nl`.
fn collect_flops(nl: &Netlist) -> Result<BTreeMap<String, NetId>, VerifyError> {
    let mut out = BTreeMap::new();
    for cell in &nl.cells {
        if nl.interner.resolve(cell.kind) != CANON_DFF_KIND {
            continue;
        }
        let q_net = cell
            .ports
            .iter()
            .find(|p| p.dir == PortDir::Output && nl.interner.resolve(p.port) == "Q")
            .and_then(|p| match p.signal {
                Signal::Net(n) => Some(n),
                _ => None,
            })
            .ok_or_else(|| {
                VerifyError::Alignment(format!("canonical flop `{}` missing Q net", cell.hier_name))
            })?;
        if out.insert(cell.hier_name.clone(), q_net).is_some() {
            return Err(VerifyError::Alignment(format!(
                "duplicate canonical flop `{}`",
                cell.hier_name
            )));
        }
    }
    Ok(out)
}

fn apply_boundary_map(
    ref_flops: &BTreeMap<String, NetId>,
    cand_flops: &BTreeMap<String, NetId>,
    candidate: &mut Netlist,
    map: &BoundaryMap,
) -> Result<(), VerifyError> {
    if map.ref_flop_to_site.len() != ref_flops.len() {
        return Err(VerifyError::Alignment(format!(
            "BoundaryMap has {} entries but design has {} flip-flops",
            map.ref_flop_to_site.len(),
            ref_flops.len()
        )));
    }
    let mut rename: BTreeMap<String, String> = BTreeMap::new();
    for ref_name in ref_flops.keys() {
        let Some(&(x, y, z)) = map.ref_flop_to_site.get(ref_name) else {
            return Err(VerifyError::Alignment(format!(
                "BoundaryMap missing entry for reference flop `{ref_name}`"
            )));
        };
        let site_name = site_flop_name(x, y, z);
        if !cand_flops.contains_key(&site_name) {
            return Err(VerifyError::Alignment(format!(
                "BoundaryMap maps `{ref_name}` to `{site_name}` which is not a decoded flip-flop"
            )));
        }
        if rename.insert(site_name.clone(), ref_name.clone()).is_some() {
            return Err(VerifyError::Alignment(format!(
                "BoundaryMap maps multiple reference flops to `{site_name}`"
            )));
        }
    }
    rename_flops(candidate, &rename);
    Ok(())
}

/// For each flop whose `Q` net directly (or through single-input identity LUT1
/// buffers) drives a primary output `(port_name, bit_idx)`, record the unique
/// `(port_name, bit_idx) -> flop_name` binding if 1-to-1.
fn direct_po_flop_map(
    nl: &Netlist,
    flops: &BTreeMap<String, NetId>,
) -> BTreeMap<(String, usize), String> {
    // Trace back through identity LUT1 buffers to find if a net is directly driven by a flop Q.
    let q_to_flop: BTreeMap<NetId, &str> =
        flops.iter().map(|(name, &q)| (q, name.as_str())).collect();

    let resolve_direct_flop = |mut net: NetId| -> Option<&str> {
        let mut visited = BTreeSet::new();
        while visited.insert(net) {
            if let Some(&fname) = q_to_flop.get(&net) {
                return Some(fname);
            }
            let drv = nl.nets[net].driver.as_ref()?;
            let cell = &nl.cells[drv.cell];
            if nl.interner.resolve(cell.kind) != "LUT1" {
                return None;
            }
            if cell.params.get("INIT").map(String::as_str) != Some("10") {
                return None;
            }
            let inp = cell
                .ports
                .iter()
                .find(|p| p.dir == PortDir::Input && nl.interner.resolve(p.port) == "I0")?;
            match inp.signal {
                Signal::Net(prev) => net = prev,
                Signal::Const(_) => return None,
            }
        }
        None
    };

    // Map each flop to the smallest (port_name, bit_idx) it drives, ensuring uniqueness.
    let mut flop_to_po: BTreeMap<&str, (String, usize)> = BTreeMap::new();
    let mut po_to_flop: BTreeMap<(String, usize), String> = BTreeMap::new();
    for tp in &nl.top_ports {
        if tp.dir != PortDir::Output {
            continue;
        }
        for (bit_idx, &sig) in tp.bits.iter().enumerate() {
            if let Signal::Net(net) = sig
                && let Some(fname) = resolve_direct_flop(net)
                && !flop_to_po.contains_key(fname)
            {
                let key = (tp.name.clone(), bit_idx);
                flop_to_po.insert(fname, key.clone());
                po_to_flop.insert(key, fname.to_owned());
            }
        }
    }
    po_to_flop
}

/// Report the first configuration difference between same-named boxes (the
/// oracle also rejects it, without saying which parameter differs).
fn check_box_params(reference: &Netlist, candidate: &Netlist) -> Result<(), VerifyError> {
    let boxes = |nl: &Netlist| -> BTreeMap<String, BTreeMap<String, String>> {
        nl.cells
            .iter()
            .filter(|c| nl.interner.resolve(c.kind) == CANON_BOX_KIND)
            .map(|c| (c.hier_name.clone(), c.params.clone()))
            .collect()
    };
    let cand_boxes = boxes(candidate);
    for (name, ref_params) in boxes(reference) {
        let Some(cand_params) = cand_boxes.get(&name) else {
            continue;
        };
        let keys: BTreeSet<&String> = ref_params.keys().chain(cand_params.keys()).collect();
        if let Some(key) = keys
            .into_iter()
            .find(|&k| ref_params.get(k) != cand_params.get(k))
        {
            return Err(VerifyError::Alignment(format!(
                "block `{name}` parameter `{key}` differs: reference={:?}, candidate={:?}",
                ref_params.get(key),
                cand_params.get(key)
            )));
        }
    }
    Ok(())
}

/// Rename decoded RAM boxes to the reference names `map` gives them.
fn align_rams(
    reference: &Netlist,
    candidate: &mut Netlist,
    map: &BoundaryMap,
) -> Result<(), VerifyError> {
    let boxes = |nl: &Netlist| -> BTreeSet<String> {
        nl.cells
            .iter()
            .filter(|c| nl.interner.resolve(c.kind) == CANON_BOX_KIND)
            .map(|c| c.hier_name.clone())
            .collect()
    };
    let (ref_boxes, cand_boxes) = (boxes(reference), boxes(candidate));
    let mut rename: BTreeMap<String, String> = BTreeMap::new();
    for (ref_name, &(x, y)) in &map.ref_ram_to_site {
        let site_name = site_ram_name(x, y);
        if !ref_boxes.contains(ref_name) {
            return Err(VerifyError::Alignment(format!(
                "BoundaryMap names `{ref_name}`, which is not a reference block RAM"
            )));
        }
        if !cand_boxes.contains(&site_name) {
            return Err(VerifyError::Alignment(format!(
                "BoundaryMap maps `{ref_name}` to `{site_name}`, which is not a decoded block RAM"
            )));
        }
        if rename.insert(site_name.clone(), ref_name.clone()).is_some() {
            return Err(VerifyError::Alignment(format!(
                "BoundaryMap maps multiple reference block RAMs to `{site_name}`"
            )));
        }
    }
    for cell in &mut candidate.cells {
        if candidate.interner.resolve(cell.kind) == CANON_BOX_KIND
            && let Some(new_name) = rename.get(&cell.hier_name)
        {
            cell.hier_name = new_name.clone();
        }
    }
    Ok(())
}

fn rename_flops(candidate: &mut Netlist, rename: &BTreeMap<String, String>) {
    for cell in &mut candidate.cells {
        if candidate.interner.resolve(cell.kind) == CANON_DFF_KIND
            && let Some(new_name) = rename.get(&cell.hier_name)
        {
            cell.hier_name = new_name.clone();
        }
    }
}
