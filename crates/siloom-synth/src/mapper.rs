use crate::cone::{INPUTS, lower_gate, parse_lut, topological};
use crate::{Aig, AigLit, AigNode, LogicPass, SynthError, TechLibrary, truth_mask};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, ProvenanceTable, Signal, SpanId};
use std::collections::{BTreeMap, BTreeSet};

/// Four-input cut mapper for LUT-only regions. Non-LUT cells
/// delimit regions; their pins are not rewritten.
#[derive(Clone, Debug, Default)]
pub struct AigLutMapper {
    library: TechLibrary,
}

impl LogicPass for AigLutMapper {
    fn name(&self) -> &str {
        "aig-lut-mapper"
    }

    fn run(&self, netlist: &mut Netlist) -> Result<(), SynthError> {
        self.map_with_arrivals(netlist, &BTreeMap::new(), 1)
    }
}

impl AigLutMapper {
    pub fn with_library(library: TechLibrary) -> Self {
        Self { library }
    }

    /// Map using a uniform LUT delay and max-corner boundary input arrivals.
    /// Missing boundary arrivals default to zero. Arrivals of remapped LUT
    /// outputs are recomputed, not taken from the original netlist.
    pub fn map_with_arrivals(
        &self,
        netlist: &mut Netlist,
        arrivals_ps: &BTreeMap<NetId, i32>,
        lut_delay_ps: i32,
    ) -> Result<(), SynthError> {
        if let Some(mapped) =
            self.map_with_arrivals_masked(netlist, arrivals_ps, lut_delay_ps, None)?
        {
            *netlist = mapped;
        }
        Ok(())
    }

    /// Like [`Self::map_with_arrivals`], but only cells with
    /// `remappable[cell] == true` may be re-covered (all others stay fixed),
    /// and the result is returned instead of written back. `Ok(None)` means
    /// nothing changed.
    pub fn map_with_arrivals_masked(
        &self,
        netlist: &Netlist,
        arrivals_ps: &BTreeMap<NetId, i32>,
        lut_delay_ps: i32,
        remappable: Option<&[bool]>,
    ) -> Result<Option<Netlist>, SynthError> {
        if lut_delay_ps < 0 {
            return Err(SynthError::Failed("LUT delay must be nonnegative".into()));
        }
        map(
            netlist,
            arrivals_ps,
            lut_delay_ps,
            &self.library,
            remappable,
        )
        .map_err(SynthError::Failed)
    }
}

/// Whether `cell` carries a truthy Yosys `keep` attribute.
pub fn is_keep_attr(cell: &siloom_ir::Cell) -> bool {
    cell.attrs.get("keep").is_some_and(|v| {
        let t = v.trim();
        t.eq_ignore_ascii_case("true")
            || (!t.is_empty()
                && t.bytes().all(|b| b == b'0' || b == b'1')
                && t.bytes().any(|b| b == b'1'))
            || t.parse::<i64>().is_ok_and(|n| n != 0)
    })
}

fn map(
    nl: &Netlist,
    arrivals_ps: &BTreeMap<NetId, i32>,
    lut_delay_ps: i32,
    lib: &TechLibrary,
    remappable: Option<&[bool]>,
) -> Result<Option<Netlist>, String> {
    let mut gates = Vec::new();
    let mut formats = Vec::new();
    let mut cells = Vec::new();
    let mut by_cell = vec![None; nl.cells.len()];
    let mut by_net = vec![None; nl.nets.len()];
    for cell in &nl.cells {
        if is_keep_attr(cell) || remappable.is_some_and(|mask| !mask[cell.id.0 as usize]) {
            continue;
        }
        if let Some((spec_idx, gate)) = parse_lut(nl, cell, lib)? {
            let i = gates.len();
            by_cell[cell.id.0 as usize] = Some(i);
            *by_net
                .get_mut(gate.output.0 as usize)
                .ok_or("invalid LUT output net")? = Some(i);
            gates.push(gate);
            formats.push(spec_idx);
            cells.push(cell.id);
        }
    }
    if gates.is_empty() {
        return Ok(None);
    }
    let order = topological(&gates, nl.nets.len())?;
    // Discover boundary sinks from the pins themselves, not cached backlinks.
    let mut roots: BTreeSet<_> = nl
        .nets
        .iter()
        .filter(|net| net.is_clock)
        .map(|net| net.id)
        .collect();
    for port in &nl.top_ports {
        if port.dir != PortDir::Input {
            roots.extend(port.bits.iter().filter_map(|sig| match sig {
                Signal::Net(net) => Some(*net),
                _ => None,
            }));
        }
    }
    let mut out = Emitter::new(nl, lib);
    for cell in &nl.cells {
        if by_cell[cell.id.0 as usize].is_none() {
            let kind = nl.interner.resolve(cell.kind);
            let id = out.add_cell(Some(cell.id), kind);
            for pin in &cell.ports {
                if pin.dir != PortDir::Output
                    && let Signal::Net(net) = pin.signal
                {
                    roots.insert(net);
                }
                out.connect(id, nl.interner.resolve(pin.port), pin.dir, pin.signal)?;
            }
        }
    }
    let mut aig = Aig::default();
    let mut nets = BTreeMap::new();
    let mut origins = vec![0usize]; // Node zero has no LUT spec.
    for i in order {
        for &input in &gates[i].inputs {
            if let Signal::Net(net) = input {
                nets.entry(net).or_insert_with(|| aig.add_pi(net.0));
            }
        }
        lower_gate(&mut aig, &gates[i], &mut nets)?;
        origins.resize(aig.nodes().len(), formats[i]);
    }
    let roots: Vec<_> = roots
        .iter()
        .filter_map(|&net| by_net[net.0 as usize].map(|i| (net, cells[i], formats[i])))
        .collect();
    aig.pos.extend(roots.iter().map(|&(net, _, _)| nets[&net]));
    let default_family = formats.first().copied().unwrap_or(0);
    let remap_families = |old_fam: &[usize], remap: Vec<Option<AigLit>>, new_len: usize| {
        let mut next = vec![default_family; new_len];
        for (old, new) in remap.into_iter().enumerate() {
            if let Some(new) = new {
                next[new.node_index()] = old_fam[old];
            }
        }
        next
    };
    let remap1 = aig.sweep();
    let fam = remap_families(&origins, remap1, aig.nodes().len());
    let remap1b = aig.fraig();
    let fam = remap_families(&fam, remap1b, aig.nodes().len());
    let remap2 = aig.rewrite_ex(false, true);
    let fam = remap_families(&fam, remap2, aig.nodes().len());
    let remap3 = aig.refactor(false, true);
    let fam = remap_families(&fam, remap3, aig.nodes().len());
    let remap4 = aig.balance();
    let fam = remap_families(&fam, remap4, aig.nodes().len());
    let remap4b = aig.resub(true);
    let fam = remap_families(&fam, remap4b, aig.nodes().len());
    let remap5 = aig.rewrite_ex(false, true);
    let fam = remap_families(&fam, remap5, aig.nodes().len());
    let remap6 = aig.refactor(false, true);
    let fam = remap_families(&fam, remap6, aig.nodes().len());
    let remap7 = aig.balance();
    let fam = remap_families(&fam, remap7, aig.nodes().len());
    let remap8 = aig.rewrite_ex(true, true);
    let fam = remap_families(&fam, remap8, aig.nodes().len());
    let remap9 = aig.refactor(true, true);
    let fam = remap_families(&fam, remap9, aig.nodes().len());
    let remap10 = aig.balance();
    let fam = remap_families(&fam, remap10, aig.nodes().len());
    let remap11 = aig.resub(true);
    let fam = remap_families(&fam, remap11, aig.nodes().len());
    let remap12 = aig.rewrite_ex(false, true);
    let fam = remap_families(&fam, remap12, aig.nodes().len());
    let remap13 = aig.refactor(false, true);
    let fam = remap_families(&fam, remap13, aig.nodes().len());
    let remap13b = aig.fraig();
    let fam = remap_families(&fam, remap13b, aig.nodes().len());
    let remap14 = aig.balance();
    let families = remap_families(&fam, remap14, aig.nodes().len());
    let cover = best_cuts(&aig, arrivals_ps, lut_delay_ps);
    emit_cover(&mut out, &aig, &roots, &families, &cover)?;
    Ok(Some(out.nl))
}

fn emit_cover(
    out: &mut Emitter<'_>,
    aig: &Aig,
    roots: &[(NetId, CellId, usize)],
    families: &[usize],
    cover: &[Option<Cut>],
) -> Result<(), String> {
    // A positive AND already emitted at a boundary can also implement a
    // shared internal cover node. Boundary aliases and inverted outputs still
    // get their own drivers, so no fixed cell or external port is rewired.
    let mut anchors = BTreeMap::new();
    let mut needed = BTreeSet::new();
    let mut stack = Vec::new();
    for (&lit, &(net, cell, family)) in aig.pos.iter().zip(roots) {
        let i = lit.node_index();
        if let Some(cut) = &cover[i] {
            if !lit.is_inverted() {
                anchors.entry(i).or_insert((net, cell, family));
            }
            stack.extend_from_slice(&cut.leaves);
        }
    }
    while let Some(i) = stack.pop() {
        if let Some(cut) = &cover[i]
            && needed.insert(i)
        {
            stack.extend_from_slice(&cut.leaves);
        }
    }
    let mut nets: Vec<_> = aig
        .nodes()
        .iter()
        .map(|node| match node {
            AigNode::Pi(id) => Some(NetId(*id)),
            _ => None,
        })
        .collect();
    for i in needed {
        let (net, source, family) = if let Some(&(net, source, family)) = anchors.get(&i) {
            (net, Some(source), family)
        } else {
            (out.new_net(), None, families[i])
        };
        let cut = cover[i].as_ref().unwrap();
        out.lut(family, source, net, &cut.leaves, &nets, cut.table)?;
        nets[i] = Some(net);
    }
    for (&lit, &(net, source, family)) in aig.pos.iter().zip(roots) {
        let i = lit.node_index();
        if !lit.is_inverted() && cover[i].is_some() && nets[i] == Some(net) {
            continue;
        }
        let (leaves, table) = match &cover[i] {
            Some(cut) => (&cut.leaves[..], cut.table),
            None if i == 0 => (&[][..], 0),
            None => (std::slice::from_ref(&i), 0b10),
        };
        let table = table
            ^ if lit.is_inverted() {
                truth_mask(leaves.len())
            } else {
                0
            };
        out.lut(family, Some(source), net, leaves, &nets, table)?;
    }
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct CutLeaves {
    len: u8,
    leaves: [u32; 4],
}

impl CutLeaves {
    #[inline]
    fn empty() -> Self {
        Self {
            len: 0,
            leaves: [0; 4],
        }
    }

    #[inline]
    fn unit(i: usize) -> Self {
        Self {
            len: 1,
            leaves: [i as u32, 0, 0, 0],
        }
    }

    #[inline]
    fn as_slice(&self) -> &[u32] {
        &self.leaves[..self.len as usize]
    }
}

struct Cut {
    leaves: Vec<usize>,
    table: u16,
    arrival: i64,
    area_flow: f64,
}

const MAX_STORED_CUTS: usize = 24;

fn best_cuts(aig: &Aig, arrivals_ps: &BTreeMap<NetId, i32>, lut_delay_ps: i32) -> Vec<Option<Cut>> {
    let mut arrivals = vec![0i64; aig.nodes().len()];
    let mut min_area_flows = vec![0.0f64; aig.nodes().len()];
    let mut cuts: Vec<Vec<CutLeaves>> = Vec::with_capacity(aig.nodes().len());
    let mut choices: Vec<Vec<Cut>> = Vec::with_capacity(aig.nodes().len());
    let mut fanout = vec![0; aig.nodes().len()];
    for node in aig.nodes() {
        if let AigNode::And(a, b) = *node {
            fanout[a.node_index()] += 1;
            fanout[b.node_index()] += 1;
        }
    }
    for &lit in &aig.pos {
        fanout[lit.node_index()] += 1;
    }
    let mut merged: Vec<CutLeaves> = Vec::with_capacity(512);
    for (i, node) in aig.nodes().iter().enumerate() {
        if let AigNode::And(a, b) = *node {
            merged.clear();
            for &ca in &cuts[a.node_index()] {
                for &cb in &cuts[b.node_index()] {
                    if let Some(cut) = merge_cut(ca, cb) {
                        merged.push(cut);
                    }
                }
            }
            merged.sort_unstable();
            merged.dedup();
            let mut min_arrival = i64::MAX;
            let mut min_af = f64::INFINITY;
            let mut candidates: Vec<(Cut, CutLeaves)> = Vec::with_capacity(merged.len());
            for &raw_leaves in &merged {
                let raw_slice = raw_leaves.as_slice();
                let mut lits = [AigLit::FALSE; 4];
                for (k, &j) in raw_slice.iter().enumerate() {
                    lits[k] = AigLit(j << 1);
                }
                let table = aig
                    .truth_table(AigLit((i as u32) << 1), &lits[..raw_slice.len()])
                    .unwrap();
                let raw_vec: Vec<usize> = raw_slice.iter().map(|&j| j as usize).collect();
                let (leaves, table) = reduce_support(raw_vec, table);
                let arrival = leaves.iter().map(|&j| arrivals[j]).max().unwrap_or(0)
                    + i64::from(lut_delay_ps);
                // Fractional area counts a mapped LUT once across an estimate
                // of its fanouts, using each leaf's best area-flow cut.
                let mut area_flow = 1.0;
                for &j in &leaves {
                    if !choices[j].is_empty() {
                        area_flow += min_area_flows[j] / f64::from(fanout[j].max(1));
                    }
                }
                min_arrival = min_arrival.min(arrival);
                min_af = min_af.min(area_flow);
                candidates.push((
                    Cut {
                        leaves,
                        table,
                        arrival,
                        area_flow,
                    },
                    raw_leaves,
                ));
            }
            arrivals[i] = min_arrival;
            min_area_flows[i] = if min_af.is_finite() { min_af } else { 0.0 };
            // Keep priority cuts sorted by arrival first, then area flow, while
            // also retaining the best area-flow cuts for slack-aware recovery.
            candidates.sort_by(|(a, _), (b, _)| {
                a.arrival
                    .cmp(&b.arrival)
                    .then_with(|| a.area_flow.total_cmp(&b.area_flow))
                    .then_with(|| {
                        (a.leaves.len(), &a.leaves, a.table).cmp(&(
                            b.leaves.len(),
                            &b.leaves,
                            b.table,
                        ))
                    })
            });
            candidates.dedup_by(|(a, _), (b, _)| a.leaves == b.leaves && a.table == b.table);
            if candidates.len() > MAX_STORED_CUTS {
                // Keep the top delay-optimal cuts plus the lowest area-flow cuts.
                let mut by_area: Vec<usize> = (0..candidates.len()).collect();
                by_area.sort_by(|&a, &b| {
                    candidates[a]
                        .0
                        .area_flow
                        .total_cmp(&candidates[b].0.area_flow)
                        .then_with(|| candidates[a].0.arrival.cmp(&candidates[b].0.arrival))
                });
                let mut keep = BTreeSet::new();
                for idx in 0..(MAX_STORED_CUTS / 3).min(candidates.len()) {
                    keep.insert(idx);
                }
                for idx in by_area {
                    if keep.len() >= MAX_STORED_CUTS {
                        break;
                    }
                    keep.insert(idx);
                }
                let mut pruned = Vec::with_capacity(keep.len());
                for (idx, item) in candidates.into_iter().enumerate() {
                    if keep.contains(&idx) {
                        pruned.push(item);
                    }
                }
                candidates = pruned;
            }
            let mut stored_cuts: Vec<CutLeaves> = Vec::with_capacity(candidates.len() + 1);
            let mut node_choices: Vec<Cut> = Vec::with_capacity(candidates.len());
            for (cut, raw_leaves) in candidates {
                stored_cuts.push(raw_leaves);
                node_choices.push(cut);
            }
            stored_cuts.push(CutLeaves::unit(i)); // Unit cut for fanouts, never for this LUT.
            cuts.push(stored_cuts);
            choices.push(node_choices);
        } else {
            if let AigNode::Pi(net) = *node {
                arrivals[i] = i64::from(arrivals_ps.get(&NetId(net)).copied().unwrap_or(0));
            }
            cuts.push(vec![if i == 0 {
                CutLeaves::empty()
            } else {
                CutLeaves::unit(i)
            }]);
            choices.push(Vec::new());
        }
    }
    let selected = recover_area(aig, &choices, &arrivals, lut_delay_ps);
    choices
        .into_iter()
        .zip(selected)
        .map(|(mut cuts, i)| (!cuts.is_empty()).then(|| cuts.swap_remove(i)))
        .collect()
}

/// Refine the arrival-optimal cover using slack-aware exact marginal LUT area
/// recovery (ABC `if`-style): nodes on non-critical paths may pick any cut whose
/// arrival stays within the node's required time, dramatically reducing logic
/// duplication without worsening the critical path delay.
/// Depth multiple above which a PO is treated as a late/tight endpoint and
/// pinned to its arrival-optimal time during area recovery so deeper unrelated
/// clock domains cannot inflate it.
const LATE_PO_DEPTH_FACTOR: i64 = 8;

/// Compute per-PO required time for area recovery.
#[inline]
fn po_required_time(arrival: i64, delay: i64, max_po_arrival: i64) -> i64 {
    if arrival >= LATE_PO_DEPTH_FACTOR * delay {
        arrival
    } else {
        (arrival + delay).min(max_po_arrival)
    }
}

fn recover_area(
    aig: &Aig,
    choices: &[Vec<Cut>],
    arrivals: &[i64],
    lut_delay_ps: i32,
) -> Vec<usize> {
    let mut selected = vec![0; choices.len()];
    let mut refs = vec![0; choices.len()];
    let mut roots = vec![false; choices.len()];
    let mut anchored = vec![false; choices.len()];
    let mut max_po_arrival = 0i64;
    for &lit in &aig.pos {
        let idx = lit.node_index();
        roots[idx] = true;
        anchored[idx] |= !lit.is_inverted();
        max_po_arrival = max_po_arrival.max(arrivals[idx]);
    }
    for i in (0..choices.len()).rev() {
        if (roots[i] || refs[i] != 0)
            && let Some(cut) = choices[i].first()
        {
            for &leaf in &cut.leaves {
                refs[leaf] += 1;
            }
        }
    }
    let mut stack = Vec::new();
    // Update a cut's references, propagating only across 0/1 transitions.
    let mut update = |refs: &mut [usize], selected: &[usize], leaves: &[usize], add: bool| {
        stack.extend_from_slice(leaves);
        let mut area = 0;
        while let Some(i) = stack.pop() {
            let transition = if add {
                refs[i] += 1;
                refs[i] == 1
            } else {
                refs[i] -= 1;
                refs[i] == 0
            };
            if transition && let Some(cut) = choices[i].get(selected[i]) {
                area += usize::from(!anchored[i]);
                if !roots[i] {
                    stack.extend_from_slice(&cut.leaves);
                }
            }
        }
        area
    };
    let delay = i64::from(lut_delay_ps);
    // Passes 0..2 (ABC `if` area-flow passes): iteratively blend estimated
    // mapped fanouts `(2 * est + actual) / 3` and re-pick the lowest area-flow
    // cut within required time in forward topological order.
    let mut est_refs: Vec<f64> = refs
        .iter()
        .enumerate()
        .map(|(i, &r)| (r + usize::from(roots[i])).max(1) as f64)
        .collect();
    let count_active_luts = |refs: &[usize]| -> usize {
        (0..choices.len())
            .filter(|&i| (roots[i] || refs[i] != 0) && !choices[i].is_empty())
            .count()
    };
    let mut best_selected = selected.clone();
    let mut best_refs = refs.clone();
    let mut best_luts = count_active_luts(&refs);
    for af_pass in 0..2 {
        let mut required = vec![i64::MAX; choices.len()];
        for &lit in &aig.pos {
            let idx = lit.node_index();
            required[idx] =
                required[idx].min(po_required_time(arrivals[idx], delay, max_po_arrival));
        }
        for i in (0..choices.len()).rev() {
            if (!roots[i] && refs[i] == 0) || choices[i].is_empty() {
                continue;
            }
            let leaf_req = required[i].saturating_sub(delay);
            for &leaf in &choices[i][selected[i]].leaves {
                required[leaf] = required[leaf].min(leaf_req);
            }
        }
        if af_pass > 0 {
            for i in 0..choices.len() {
                let actual = (refs[i] + usize::from(roots[i])).max(1) as f64;
                est_refs[i] = (2.0 * est_refs[i] + actual) / 3.0;
            }
        }
        let mut dyn_af = vec![0.0f64; choices.len()];
        let mut dyn_arr = arrivals.to_vec();
        for i in 0..choices.len() {
            if choices[i].is_empty() {
                continue;
            }
            let req_i = required[i];
            let mut best_j = selected[i];
            let mut best_af = f64::INFINITY;
            let mut best_arr = i64::MAX;
            let mut best_len = usize::MAX;
            for (j, cut) in choices[i].iter().enumerate() {
                let arr = cut.leaves.iter().map(|&l| dyn_arr[l]).max().unwrap_or(0) + delay;
                if arr > req_i {
                    continue;
                }
                let mut af = 1.0;
                for &l in &cut.leaves {
                    if !choices[l].is_empty() {
                        af += dyn_af[l] / est_refs[l];
                    }
                }
                if af < best_af - 1e-6
                    || ((af - best_af).abs() <= 1e-6
                        && (arr, cut.leaves.len()) < (best_arr, best_len))
                {
                    best_j = j;
                    best_af = af;
                    best_arr = arr;
                    best_len = cut.leaves.len();
                }
            }
            if best_af.is_finite() {
                selected[i] = best_j;
                dyn_af[i] = best_af;
                dyn_arr[i] = best_arr;
            } else {
                let cut = &choices[i][selected[i]];
                dyn_arr[i] = cut.leaves.iter().map(|&l| dyn_arr[l]).max().unwrap_or(0) + delay;
                let mut af = 1.0;
                for &l in &cut.leaves {
                    if !choices[l].is_empty() {
                        af += dyn_af[l] / est_refs[l];
                    }
                }
                dyn_af[i] = af;
            }
        }
        refs.fill(0);
        for i in (0..choices.len()).rev() {
            if (roots[i] || refs[i] != 0)
                && let Some(cut) = choices[i].get(selected[i])
            {
                for &leaf in &cut.leaves {
                    refs[leaf] += 1;
                }
            }
        }
        let cur_luts = count_active_luts(&refs);
        if cur_luts <= best_luts {
            best_luts = cur_luts;
            best_selected = selected.clone();
            best_refs = refs.clone();
        }
    }
    selected = best_selected;
    refs = best_refs;

    for _pass in 0..3 {
        // Compute required times from POs for the current cover.
        let mut required = vec![i64::MAX; choices.len()];
        for &lit in &aig.pos {
            let idx = lit.node_index();
            required[idx] =
                required[idx].min(po_required_time(arrivals[idx], delay, max_po_arrival));
        }
        for i in (0..choices.len()).rev() {
            if !roots[i] && refs[i] == 0 {
                continue;
            }
            let req_i = required[i];
            if choices[i].len() > 1 {
                let cur = selected[i];
                let mut best_area = update(&mut refs, &selected, &choices[i][cur].leaves, false);
                let mut best = cur;
                let mut best_infeasible = choices[i][cur].arrival > req_i;
                let mut best_arr = choices[i][cur].arrival;
                let mut best_len = choices[i][cur].leaves.len();
                for (j, cut) in choices[i].iter().enumerate() {
                    if j == cur || cut.arrival > req_i {
                        continue;
                    }
                    let area = update(&mut refs, &selected, &cut.leaves, true);
                    update(&mut refs, &selected, &cut.leaves, false);
                    if (false, area, cut.arrival, cut.leaves.len())
                        < (best_infeasible, best_area, best_arr, best_len)
                    {
                        best = j;
                        best_infeasible = false;
                        best_area = area;
                        best_arr = cut.arrival;
                        best_len = cut.leaves.len();
                    }
                }
                selected[i] = best;
                update(&mut refs, &selected, &choices[i][best].leaves, true);
            }
            if let Some(cut) = choices[i].get(selected[i]) {
                let leaf_req = req_i.saturating_sub(delay);
                for &leaf in &cut.leaves {
                    required[leaf] = required[leaf].min(leaf_req);
                }
            }
        }
    }
    selected
}

fn merge_cut(a: CutLeaves, b: CutLeaves) -> Option<CutLeaves> {
    let sa = a.as_slice();
    let sb = b.as_slice();
    let (mut ia, mut ib) = (0usize, 0usize);
    let mut leaves = [0u32; 4];
    let mut len = 0usize;
    while ia < sa.len() || ib < sb.len() {
        if len == 4 {
            return None;
        }
        let next = if ia < sa.len() && ib < sb.len() {
            if sa[ia] == sb[ib] {
                let v = sa[ia];
                ia += 1;
                ib += 1;
                v
            } else if sa[ia] < sb[ib] {
                let v = sa[ia];
                ia += 1;
                v
            } else {
                let v = sb[ib];
                ib += 1;
                v
            }
        } else if ia < sa.len() {
            let v = sa[ia];
            ia += 1;
            v
        } else {
            let v = sb[ib];
            ib += 1;
            v
        };
        leaves[len] = next;
        len += 1;
    }
    Some(CutLeaves {
        len: len as u8,
        leaves,
    })
}

fn reduce_support(mut leaves: Vec<usize>, mut table: u16) -> (Vec<usize>, u16) {
    for bit in (0..leaves.len()).rev() {
        let stride = 1 << bit;
        let mut compact = 0;
        let mut redundant = true;
        for i in 0..(1 << (leaves.len() - 1)) {
            let low = (i & (stride - 1)) | ((i & !(stride - 1)) << 1);
            let v = (table >> low) & 1;
            if (table >> (low | stride)) & 1 != v {
                redundant = false;
                break;
            }
            compact |= v << i;
        }
        if redundant {
            leaves.remove(bit);
            table = compact;
        }
    }
    (leaves, table)
}

struct Emitter<'a> {
    source: &'a Netlist,
    lib: &'a TechLibrary,
    nl: Netlist,
    cell_names: BTreeSet<String>,
    net_names: BTreeSet<String>,
    spans: BTreeMap<SpanId, SpanId>,
    next_cell: usize,
    next_net: usize,
}

impl<'a> Emitter<'a> {
    fn new(source: &'a Netlist, lib: &'a TechLibrary) -> Self {
        let mut nl = source.clone();
        nl.cells.clear();
        for net in &mut nl.nets {
            net.driver = None;
            net.users.clear();
        }
        // Cell handles are dense, so rebuild provenance with the new handles.
        nl.provenance = ProvenanceTable::default();
        let mut out = Self {
            source,
            lib,
            nl,
            cell_names: source.cells.iter().map(|c| c.hier_name.clone()).collect(),
            net_names: source.nets.iter().map(|n| n.hier_name.clone()).collect(),
            spans: BTreeMap::new(),
            next_cell: 0,
            next_net: 0,
        };
        for net in &source.nets {
            for &span in source.provenance.net_spans(net.id) {
                let span = out.copy_span(span);
                out.nl.provenance.attach_net_span(net.id, span);
            }
        }
        out
    }

    fn copy_span(&mut self, id: SpanId) -> SpanId {
        *self.spans.entry(id).or_insert_with(|| {
            let mut span = self.source.provenance.span(id).clone();
            span.file = self
                .nl
                .provenance
                .intern_file(self.source.provenance.file_path(span.file));
            self.nl.provenance.add_span(span)
        })
    }

    fn add_cell(&mut self, source: Option<CellId>, kind: &str) -> CellId {
        if let Some(source) = source {
            let old = &self.source.cells[source];
            let new = self.nl.add_cell(&old.hier_name, kind);
            self.nl.cells[new].attrs = old.attrs.clone();
            self.nl.cells[new].params = old.params.clone();
            for &span in self.source.provenance.cell_spans(source) {
                let span = self.copy_span(span);
                self.nl.provenance.attach_cell_span(new, span);
            }
            new
        } else {
            let name = fresh_name(&mut self.cell_names, &mut self.next_cell, "cell");
            self.nl.add_cell(name, kind)
        }
    }

    fn new_net(&mut self) -> NetId {
        self.nl
            .add_net(fresh_name(&mut self.net_names, &mut self.next_net, "net"))
    }

    fn connect(
        &mut self,
        id: CellId,
        port: &str,
        dir: PortDir,
        signal: Signal,
    ) -> Result<(), String> {
        self.nl
            .connect_signal(id, port, dir, signal)
            .map_err(|err| err.to_string())
    }

    fn lut(
        &mut self,
        spec_idx: usize,
        source: Option<CellId>,
        output: NetId,
        leaves: &[usize],
        nets: &[Option<NetId>],
        table: u16,
    ) -> Result<(), String> {
        let spec = self.lib.select_lut(spec_idx, leaves.len());
        let pin_count = spec.arity;
        if pin_count < leaves.len() {
            return Err(format!(
                "LUT spec `{}` (arity {pin_count}) cannot implement {}-input cut",
                spec.kind,
                leaves.len()
            ));
        }
        let id = self.add_cell(source, spec.kind);
        let width = 1 << pin_count;
        let mut init = 0;
        for i in 0..width {
            let row = i & ((1 << leaves.len()) - 1);
            init |= ((table >> row) & 1) << i;
        }
        self.nl.cells[id]
            .params
            .insert(spec.init_param.into(), format!("{init:0width$b}"));
        for (i, pin) in INPUTS[..pin_count].iter().enumerate() {
            let sig = leaves.get(i).map_or(Signal::Const(ConstBit::Zero), |&j| {
                Signal::Net(nets[j].unwrap())
            });
            self.connect(id, pin, PortDir::Input, sig)?;
        }
        self.connect(id, spec.output_port, PortDir::Output, Signal::Net(output))
    }
}

fn fresh_name(names: &mut BTreeSet<String>, next: &mut usize, kind: &str) -> String {
    loop {
        let name = format!("$aig${kind}${next}");
        *next += 1;
        if names.insert(name.clone()) {
            return name;
        }
    }
}
