use crate::cone::{INPUTS, lower_gate, parse_lut, topological};
use crate::{Aig, AigLit, AigNode, LogicPass, SynthError, TechLibrary, truth_mask};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, ProvenanceTable, Signal, SpanId};
use std::collections::{BTreeMap, BTreeSet};

/// K-input cut mapper (`K <= 6`, derived from `TechLibrary`) for LUT-only regions.
/// Non-LUT cells delimit regions; their pins are not rewritten.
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
    let remap2 = aig.rewrite();
    let fam = remap_families(&fam, remap2, aig.nodes().len());
    let remap3 = aig.balance();
    let fam = remap_families(&fam, remap3, aig.nodes().len());
    let remap4 = aig.rewrite();
    let fam = remap_families(&fam, remap4, aig.nodes().len());
    let remap5 = aig.balance();
    let families = remap_families(&fam, remap5, aig.nodes().len());
    let max_k = formats
        .iter()
        .map(|&idx| {
            let fam = lib.luts[idx].family;
            lib.luts
                .iter()
                .filter(|s| s.family == fam)
                .map(|s| s.arity)
                .max()
                .unwrap_or(4)
        })
        .min()
        .unwrap_or(4)
        .clamp(1, 6);
    let cover = best_cuts(&aig, arrivals_ps, lut_delay_ps, max_k);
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

struct Cut {
    leaves: Vec<usize>,
    table: u64,
    arrival: i64,
    area_flow: f64,
}

const MAX_STORED_CUTS: usize = 8;

fn best_cuts(
    aig: &Aig,
    arrivals_ps: &BTreeMap<NetId, i32>,
    lut_delay_ps: i32,
    max_k: usize,
) -> Vec<Option<Cut>> {
    let mut arrivals = vec![0i64; aig.nodes().len()];
    let mut cuts: Vec<Vec<Vec<usize>>> = Vec::with_capacity(aig.nodes().len());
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
    for (i, node) in aig.nodes().iter().enumerate() {
        if let AigNode::And(a, b) = *node {
            let mut merged = BTreeSet::new();
            for a in &cuts[a.node_index()] {
                for b in &cuts[b.node_index()] {
                    if let Some(cut) = merge_cut(a, b, max_k) {
                        merged.insert(cut);
                    }
                }
            }
            let mut min_arrival = i64::MAX;
            let mut candidates: Vec<(Cut, Vec<usize>)> = Vec::with_capacity(merged.len());
            for raw_leaves in merged {
                let lits: Vec<_> = raw_leaves
                    .iter()
                    .map(|&j| AigLit((j as u32) << 1))
                    .collect();
                let table = aig.truth_table(AigLit((i as u32) << 1), &lits).unwrap();
                let (leaves, table) = reduce_support(raw_leaves.clone(), table);
                let arrival = leaves.iter().map(|&j| arrivals[j]).max().unwrap_or(0)
                    + i64::from(lut_delay_ps);
                // Fractional area counts a mapped LUT once across an estimate
                // of its fanouts, rather than charging for a whole copy per sink.
                let mut area_flow = 1.0;
                for &j in &leaves {
                    if let Some(cut) = choices[j].first() {
                        area_flow += cut.area_flow / f64::from(fanout[j].max(1));
                    }
                }
                min_arrival = min_arrival.min(arrival);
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
                for idx in 0..(MAX_STORED_CUTS / 2).min(candidates.len()) {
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
            let mut stored_cuts: Vec<Vec<usize>> = Vec::with_capacity(candidates.len() + 1);
            let mut node_choices: Vec<Cut> = Vec::with_capacity(candidates.len());
            for (cut, raw_leaves) in candidates {
                stored_cuts.push(raw_leaves);
                node_choices.push(cut);
            }
            stored_cuts.push(vec![i]); // Unit cut for fanouts, never for this LUT.
            cuts.push(stored_cuts);
            choices.push(node_choices);
        } else {
            if let AigNode::Pi(net) = *node {
                arrivals[i] = i64::from(arrivals_ps.get(&NetId(net)).copied().unwrap_or(0));
            }
            cuts.push(vec![if i == 0 { vec![] } else { vec![i] }]);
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
    for _pass in 0..2 {
        // Compute required times from POs for the current cover.
        let mut required = vec![i64::MAX; choices.len()];
        for &lit in &aig.pos {
            let idx = lit.node_index();
            // Cap each PO's required time at +1 LUT level past its own minimum
            // arrival so one deep path does not leak fake slack to faster domains.
            let po_req = (arrivals[idx] + delay).min(max_po_arrival);
            required[idx] = required[idx].min(po_req);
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

fn merge_cut(a: &[usize], b: &[usize], max_k: usize) -> Option<Vec<usize>> {
    let (mut a, mut b) = (a.iter().peekable(), b.iter().peekable());
    let mut cut = Vec::with_capacity(max_k);
    while a.peek().is_some() || b.peek().is_some() {
        if cut.len() == max_k {
            return None;
        }
        let next = match (a.peek(), b.peek()) {
            (Some(x), Some(y)) if x == y => {
                b.next();
                a.next()
            }
            (Some(x), Some(y)) if x < y => a.next(),
            (_, Some(_)) => b.next(),
            _ => a.next(),
        };
        cut.push(*next.unwrap());
    }
    Some(cut)
}

fn reduce_support(mut leaves: Vec<usize>, mut table: u64) -> (Vec<usize>, u64) {
    for bit in (0..leaves.len()).rev() {
        let stride = 1 << bit;
        let mut compact = 0u64;
        let mut redundant = true;
        for i in 0..(1usize << (leaves.len() - 1)) {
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
        table: u64,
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
        let width = 1usize << pin_count;
        let mut init = 0u64;
        for i in 0..width {
            let row = i & ((1usize << leaves.len()) - 1);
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
