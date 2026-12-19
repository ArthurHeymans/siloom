use crate::cone::{INPUTS, lower_gate, parse_lut, topological};
use crate::{Aig, AigLit, AigNode, SynthError, TechLibrary};
use siloom_ir::param::widen_lut_table;
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, ProvenanceTable, Signal, SpanId};
use std::collections::{BTreeMap, BTreeSet};

/// Cut mapper for LUT-only regions. Cuts are as wide as the widest LUT of
/// the library (four to six inputs), or five inputs on a four-input library
/// with a hard wide mux. Non-LUT cells delimit regions; their pins are not
/// rewritten.
#[derive(Clone, Debug, Default)]
pub struct AigLutMapper {
    library: TechLibrary,
}

impl AigLutMapper {
    pub fn with_library(library: TechLibrary) -> Self {
        Self { library }
    }

    /// Map with unit LUT delay and zero boundary arrivals.
    pub fn run(&self, netlist: &mut Netlist) -> Result<(), SynthError> {
        self.map_with_arrivals(netlist, &BTreeMap::new(), 1)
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
    let mut fixed_mux_data_nets: BTreeSet<NetId> = BTreeSet::new();
    for cell in &nl.cells {
        if by_cell[cell.id.0 as usize].is_none() {
            let kind = nl.interner.resolve(cell.kind);
            let is_wide_mux = lib.wide_mux.is_hard_mux(kind);
            let id = out.add_cell(Some(cell.id), kind);
            for pin in &cell.ports {
                let pname = nl.interner.resolve(pin.port);
                if pin.dir != PortDir::Output
                    && let Signal::Net(net) = pin.signal
                {
                    roots.insert(net);
                    if is_wide_mux && matches!(pname, "I0" | "I1") {
                        fixed_mux_data_nets.insert(net);
                    }
                }
                out.connect(id, pname, pin.dir, pin.signal)?;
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
    let fam0 = remap_families(&fam, remap1b, aig.nodes().len());
    let snap0 = aig;
    let model = CutModel::for_library(lib, &formats);
    // Binary parity trees pack into 4-input cuts. For K=5/6 they can
    // displace full-width cuts with groups of four, wasting LUT inputs.
    let balance = |aig: &mut Aig| aig.balance_for_cuts(model.native_k == 4);
    // Build Snapshot 1 (unconstrained area) and Snapshot 2 (depth-balanced) in parallel.
    let ((snap1, fam1), (snap2, fam2)) = std::thread::scope(|s| {
        let h1 = s.spawn(|| {
            let mut snap1 = snap0.clone();
            let mut fam1 = fam0.clone();
            let r = snap1.rewrite_ex(false, false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.refactor(false, false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.resub(false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.rewrite_ex(true, false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.refactor(true, false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.resub(false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.rewrite_ex(false, false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.refactor(false, false);
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            let r = snap1.fraig();
            fam1 = remap_families(&fam1, r, snap1.nodes().len());
            (snap1, fam1)
        });
        let h2 = s.spawn(|| {
            let mut snap2 = snap0.clone();
            let mut fam2 = fam0.clone();
            let r = snap2.rewrite_ex(false, true);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = snap2.refactor(false, true);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = balance(&mut snap2);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = snap2.resub(true);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = snap2.rewrite_ex(true, true);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = snap2.refactor(true, true);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = balance(&mut snap2);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = snap2.fraig();
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            let r = balance(&mut snap2);
            fam2 = remap_families(&fam2, r, snap2.nodes().len());
            (snap2, fam2)
        });
        (h1.join().unwrap(), h2.join().unwrap())
    });

    let cg = crate::fraig::build_choice_graph(
        &[(&snap0, &fam0), (&snap1, &fam1), (&snap2, &fam2)],
        default_family,
    );
    // The wide mux only helps a four-input library.
    let max_k = if model.native_k == 4 && lib.wide_mux.emitted_mux5().is_some() {
        7
    } else {
        model.native_k
    };
    // The data inputs of an existing wide mux must not be driven by another
    // wide mux, so their cones only get cuts that fit one LUT. That only
    // restricts anything when wider cuts are split into a mux.
    let mut k4_only_nodes = vec![false; cg.aig.nodes().len()];
    if max_k > model.native_k && !fixed_mux_data_nets.is_empty() {
        for (&lit, &(net, _, _)) in cg.aig.pos.iter().zip(&roots) {
            if fixed_mux_data_nets.contains(&net) {
                k4_only_nodes[lit.node_index()] = true;
            }
        }
    }
    let (cover, node_arrivals) =
        best_cuts(&cg, arrivals_ps, lut_delay_ps, model, max_k, &k4_only_nodes);
    emit_cover(
        &mut out,
        &cg,
        &roots,
        &cover,
        &node_arrivals,
        lut_delay_ps,
        model,
    )?;
    Ok(Some(out.nl))
}

fn emit_cover(
    out: &mut Emitter<'_>,
    cg: &crate::fraig::ChoiceGraph,
    roots: &[(NetId, CellId, usize)],
    cover: &[Option<Cut>],
    node_arrivals: &[i64],
    lut_delay_ps: i32,
    model: CutModel,
) -> Result<(), String> {
    let aig = &cg.aig;
    let families = &cg.families;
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
    for &i in &cg.topo_reps {
        if !needed.contains(&i) {
            continue;
        }
        let (net, source, family) = if let Some(&(net, source, family)) = anchors.get(&i) {
            (net, Some(source), family)
        } else {
            (out.new_net(), None, families[i])
        };
        let cut = cover[i].as_ref().unwrap();
        out.lut(
            family,
            source,
            net,
            &cut.leaves,
            &nets,
            cut.table,
            node_arrivals,
            i64::from(lut_delay_ps),
            model,
        )?;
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
                truth_mask128(leaves.len())
            } else {
                0
            };
        out.lut(
            family,
            Some(source),
            net,
            leaves,
            &nets,
            table,
            node_arrivals,
            i64::from(lut_delay_ps),
            model,
        )?;
    }
    Ok(())
}

/// How the mapper implements a cut of a given size on the target library.
///
/// A cut of up to `native_k` leaves is one LUT. A wider cut only occurs on a
/// four-input library with a hard wide mux, where 5..=7 leaves cost two LUTs
/// and the mux (or a LUT pair when a cofactor is constant).
#[derive(Clone, Copy)]
struct CutModel {
    native_k: usize,
}

impl CutModel {
    /// The widest LUT of every family in use, at least 4 and at most
    /// [`MAX_NATIVE_K`].
    fn for_library(lib: &TechLibrary, formats: &[usize]) -> Self {
        let family_max = |idx: usize| {
            let family = lib.luts[idx].family;
            lib.luts
                .iter()
                .filter(|spec| spec.family == family)
                .map(|spec| spec.arity)
                .max()
                .unwrap_or(4)
        };
        let native_k = formats
            .iter()
            .map(|&idx| family_max(idx))
            .min()
            .unwrap_or(4);
        Self {
            native_k: native_k.clamp(4, MAX_NATIVE_K),
        }
    }

    #[inline]
    fn is_native(self, len: usize) -> bool {
        len <= self.native_k
    }

    #[inline]
    fn lut_count(self, len: usize) -> usize {
        if self.is_native(len) { 1 } else { 2 }
    }

    #[inline]
    fn area_cost(self, len: usize) -> f64 {
        if self.is_native(len) { 1.0 } else { 2.4 }
    }

    #[inline]
    fn delay_ps(self, len: usize, delay: i64) -> i64 {
        if self.is_native(len) {
            delay
        } else {
            delay + delay / 4
        }
    }

    #[inline]
    fn arrival_ps(self, leaves: &[usize], table: u128, arrivals: &[i64], delay: i64) -> i64 {
        if self.is_native(leaves.len()) {
            leaves.iter().map(|&j| arrivals[j]).max().unwrap_or(0) + delay
        } else {
            score_mux5_split(leaves, table, arrivals, delay).map_or(i64::MAX / 4, |s| s.arrival)
        }
    }
}

/// Most leaves a single native LUT can have (64-bit truth table).
const MAX_NATIVE_K: usize = 6;
/// Most leaves any cut can have (up to 7 for `MUX2_LUT5` Shannon-split cuts).
const MAX_CUT_LEAVES: usize = 7;

#[inline]
fn truth_mask128(k: usize) -> u128 {
    if k >= 7 {
        u128::MAX
    } else {
        (1u128 << (1usize << k)) - 1
    }
}

const VAR7: [u128; 7] = [
    0xAAAA_AAAA_AAAA_AAAA_AAAA_AAAA_AAAA_AAAA,
    0xCCCC_CCCC_CCCC_CCCC_CCCC_CCCC_CCCC_CCCC,
    0xF0F0_F0F0_F0F0_F0F0_F0F0_F0F0_F0F0_F0F0,
    0xFF00_FF00_FF00_FF00_FF00_FF00_FF00_FF00,
    0xFFFF_0000_FFFF_0000_FFFF_0000_FFFF_0000,
    0xFFFF_FFFF_0000_0000_FFFF_FFFF_0000_0000,
    0xFFFF_FFFF_FFFF_FFFF_0000_0000_0000_0000,
];

const MASK7: [u128; 7] = [
    !VAR7[0], !VAR7[1], !VAR7[2], !VAR7[3], !VAR7[4], !VAR7[5], !VAR7[6],
];

/// Fast O(1) check whether a 6-input truth table Shannon-splits on some variable
/// `s` into two cofactors each having support size `<= 4` (i.e. mappable to a
/// single `MUX2_LUT5` + two `LUT4` leaves, such as any 4:1 mux).
#[inline]
fn can_split_k6_mux5(tt: u64) -> bool {
    let diff = [
        (tt ^ (tt >> 1)) & MASK6[0],
        (tt ^ (tt >> 2)) & MASK6[1],
        (tt ^ (tt >> 4)) & MASK6[2],
        (tt ^ (tt >> 8)) & MASK6[3],
        (tt ^ (tt >> 16)) & MASK6[4],
        (tt ^ (tt >> 32)) & MASK6[5],
    ];
    for (s, &m0) in MASK6.iter().enumerate() {
        let m1 = !m0;
        let mut ok0 = false;
        let mut ok1 = false;
        for (v, &dv) in diff.iter().enumerate() {
            if v == s {
                continue;
            }
            if (dv & m0) == 0 {
                ok0 = true;
            }
            if (dv & m1) == 0 {
                ok1 = true;
            }
            if ok0 && ok1 {
                return true;
            }
        }
    }
    false
}

/// Fast O(1) check whether a 7-input truth table Shannon-splits on some variable
/// `s` into two cofactors each having support size `<= 4` (e.g. an enabled or
/// reset-gated 4:1 mux `en & mux4(s1, s0, d0..d3)`).
#[inline]
fn can_split_k7_mux5(tt: u128) -> bool {
    let diff = [
        (tt ^ (tt >> 1)) & MASK7[0],
        (tt ^ (tt >> 2)) & MASK7[1],
        (tt ^ (tt >> 4)) & MASK7[2],
        (tt ^ (tt >> 8)) & MASK7[3],
        (tt ^ (tt >> 16)) & MASK7[4],
        (tt ^ (tt >> 32)) & MASK7[5],
        (tt ^ (tt >> 64)) & MASK7[6],
    ];
    for (s, &m0) in MASK7.iter().enumerate() {
        let m1 = !m0;
        let mut red0 = 0u32;
        let mut red1 = 0u32;
        for (v, &dv) in diff.iter().enumerate() {
            if v == s {
                continue;
            }
            if (dv & m0) == 0 {
                red0 += 1;
            }
            if (dv & m1) == 0 {
                red1 += 1;
            }
            if red0 >= 2 && red1 >= 2 {
                return true;
            }
        }
    }
    false
}

/// Select the split without allocating leaf vectors or building cofactor LUTs.
/// `diff[v]` marks the rows where toggling v changes the output. Intersect
/// with either half of the select variable to find that cofactor's support.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
struct SplitScore {
    // Field order is the mapping policy: prefer a hard mux over a constant
    // cofactor, then minimize arrival, total LUT inputs and select index.
    constant: bool,
    arrival: i64,
    inputs: usize,
    select: usize,
}

fn score_mux5_split(
    leaves: &[usize],
    table: u128,
    arrivals: &[i64],
    delay: i64,
) -> Option<SplitScore> {
    let n = leaves.len();
    debug_assert!((5..=7).contains(&n));
    let rows = truth_mask128(n);
    let mut diff = [0; MAX_CUT_LEAVES];
    let (mut latest, mut second) = (i64::MIN, i64::MIN);
    for (v, &leaf) in leaves.iter().enumerate() {
        diff[v] = (table ^ (table >> (1 << v))) & MASK7[v] & rows;
        let t = arrivals[leaf];
        second = second.max(latest.min(t));
        latest = latest.max(t);
    }
    let mut best = None;
    for (select, &leaf) in leaves.iter().enumerate() {
        let (mut low, mut high) = (0, 0);
        for (v, &d) in diff[..n].iter().enumerate() {
            if v != select {
                low += usize::from(d & MASK7[select] != 0);
                high += usize::from(d & VAR7[select] != 0);
            }
        }
        if low > 4 || high > 4 {
            continue;
        }
        let constant = low == 0 || high == 0;
        let arrival = if constant {
            latest + 2 * delay
        } else {
            // The select bypasses the LUT, but not the mux itself.
            let sel = arrivals[leaf];
            let other = if sel == latest { second } else { latest };
            (other + delay).max(sel) + delay / 4
        };
        let score = SplitScore {
            constant,
            arrival,
            inputs: low + high,
            select,
        };
        if best.is_none_or(|b| score < b) {
            best = Some(score);
        }
    }
    best
}

struct K5Split {
    s_idx: usize,
    l0: Vec<usize>,
    t0: u16,
    l1: Vec<usize>,
    t1: u16,
    is_const_split: bool,
}

/// Materialize just the winning cofactors during emission.
fn select_mux5_split(
    leaves: &[usize],
    table: u128,
    arrivals: &[i64],
    delay: i64,
) -> Option<K5Split> {
    let score = score_mux5_split(leaves, table, arrivals, delay)?;
    let s_idx = score.select;
    let cofactor = |value: usize| {
        let mut pins = leaves.to_vec();
        pins.remove(s_idx);
        let mut tt = compact_tt128(table >> (value << s_idx), s_idx) & truth_mask128(pins.len());
        for bit in (0..pins.len()).rev() {
            if (tt ^ (tt >> (1 << bit))) & MASK7[bit] & truth_mask128(pins.len()) == 0 {
                pins.remove(bit);
                tt = compact_tt128(tt, bit);
            }
        }
        debug_assert!(pins.len() <= 4);
        (pins, tt as u16)
    };
    let (l0, t0) = cofactor(0);
    let (l1, t1) = cofactor(1);
    Some(K5Split {
        s_idx,
        l0,
        t0,
        l1,
        t1,
        is_const_split: score.constant,
    })
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct CutLeaves {
    len: u8,
    leaves: [u32; MAX_CUT_LEAVES],
    sig: u64,
}

impl CutLeaves {
    #[inline]
    fn from_parts(len: u8, leaves: [u32; MAX_CUT_LEAVES]) -> Self {
        let mut sig = 0u64;
        for &v in &leaves[..len as usize] {
            sig |= 1u64 << (v & 63);
        }
        Self { len, leaves, sig }
    }

    #[inline]
    fn empty() -> Self {
        Self {
            len: 0,
            leaves: [0; MAX_CUT_LEAVES],
            sig: 0,
        }
    }

    #[inline]
    fn unit(i: usize) -> Self {
        Self {
            len: 1,
            leaves: {
                let mut leaves = [0; MAX_CUT_LEAVES];
                leaves[0] = i as u32;
                leaves
            },
            sig: 1u64 << (i & 63),
        }
    }

    #[inline]
    fn as_slice(&self) -> &[u32] {
        &self.leaves[..self.len as usize]
    }

    #[inline]
    fn is_subset_of(&self, other: &Self) -> bool {
        if self.len > other.len || (self.sig & !other.sig) != 0 {
            return false;
        }
        let sa = self.as_slice();
        let sb = other.as_slice();
        let (mut ia, mut ib) = (0usize, 0usize);
        while ia < sa.len() && ib < sb.len() {
            if sa[ia] == sb[ib] {
                ia += 1;
                ib += 1;
            } else if sa[ia] > sb[ib] {
                ib += 1;
            } else {
                return false;
            }
        }
        ia == sa.len()
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct CutWithTt {
    leaves: CutLeaves,
    table: u128,
}

struct Cut {
    leaves: Vec<usize>,
    table: u128,
    arrival: i64,
    area_flow: f64,
}

const MAX_STORED_CUTS: usize = 32;

const MASK6: [u64; 6] = [
    0x5555_5555_5555_5555,
    0x3333_3333_3333_3333,
    0x0f0f_0f0f_0f0f_0f0f,
    0x00ff_00ff_00ff_00ff,
    0x0000_ffff_0000_ffff,
    0x0000_0000_ffff_ffff,
];

/// Insert the absent axes in ascending order. Spread each block of rows
/// into the zero half of its new axis, then duplicate it into the one half.
/// The operands' common leaves already have the same relative order.
#[inline]
fn expand_table(mut tt: u128, mut missing: u8) -> u128 {
    while missing != 0 {
        let bit = missing.trailing_zeros() as usize;
        missing &= missing - 1;
        for v in (bit..6).rev() {
            tt = (tt | (tt << (1 << v))) & MASK7[v];
        }
        tt |= tt << (1 << bit);
    }
    tt
}

/// Branchlessly remove variable `bit` (`0..7`) from a `<= 7`-variable truth table,
/// keeping the `bit == 0` half and packing it contiguously into the lower half.
#[inline(always)]
fn compact_tt128(tt: u128, bit: usize) -> u128 {
    match bit {
        6 => tt & 0xFFFF_FFFF_FFFF_FFFF,
        5 => {
            let x = tt & 0x0000_0000_FFFF_FFFF_0000_0000_FFFF_FFFFu128;
            (x | (x >> 32)) & 0xFFFF_FFFF_FFFF_FFFFu128
        }
        4 => {
            let mut x = tt & 0x0000_FFFF_0000_FFFF_0000_FFFF_0000_FFFFu128;
            x = (x | (x >> 16)) & 0x0000_0000_FFFF_FFFF_0000_0000_FFFF_FFFFu128;
            (x | (x >> 32)) & 0xFFFF_FFFF_FFFF_FFFFu128
        }
        3 => {
            let mut x = tt & 0x00FF_00FF_00FF_00FF_00FF_00FF_00FF_00FFu128;
            x = (x | (x >> 8)) & 0x0000_FFFF_0000_FFFF_0000_FFFF_0000_FFFFu128;
            x = (x | (x >> 16)) & 0x0000_0000_FFFF_FFFF_0000_0000_FFFF_FFFFu128;
            (x | (x >> 32)) & 0xFFFF_FFFF_FFFF_FFFFu128
        }
        2 => {
            let mut x = tt & 0x0F0F_0F0F_0F0F_0F0F_0F0F_0F0F_0F0F_0F0Fu128;
            x = (x | (x >> 4)) & 0x00FF_00FF_00FF_00FF_00FF_00FF_00FF_00FFu128;
            x = (x | (x >> 8)) & 0x0000_FFFF_0000_FFFF_0000_FFFF_0000_FFFFu128;
            x = (x | (x >> 16)) & 0x0000_0000_FFFF_FFFF_0000_0000_FFFF_FFFFu128;
            (x | (x >> 32)) & 0xFFFF_FFFF_FFFF_FFFFu128
        }
        1 => {
            let mut x = tt & 0x3333_3333_3333_3333_3333_3333_3333_3333u128;
            x = (x | (x >> 2)) & 0x0F0F_0F0F_0F0F_0F0F_0F0F_0F0F_0F0F_0F0Fu128;
            x = (x | (x >> 4)) & 0x00FF_00FF_00FF_00FF_00FF_00FF_00FF_00FFu128;
            x = (x | (x >> 8)) & 0x0000_FFFF_0000_FFFF_0000_FFFF_0000_FFFFu128;
            x = (x | (x >> 16)) & 0x0000_0000_FFFF_FFFF_0000_0000_FFFF_FFFFu128;
            (x | (x >> 32)) & 0xFFFF_FFFF_FFFF_FFFFu128
        }
        0 => {
            let mut x = tt & 0x5555_5555_5555_5555_5555_5555_5555_5555u128;
            x = (x | (x >> 1)) & 0x3333_3333_3333_3333_3333_3333_3333_3333u128;
            x = (x | (x >> 2)) & 0x0F0F_0F0F_0F0F_0F0F_0F0F_0F0F_0F0F_0F0Fu128;
            x = (x | (x >> 4)) & 0x00FF_00FF_00FF_00FF_00FF_00FF_00FF_00FFu128;
            x = (x | (x >> 8)) & 0x0000_FFFF_0000_FFFF_0000_FFFF_0000_FFFFu128;
            x = (x | (x >> 16)) & 0x0000_0000_FFFF_FFFF_0000_0000_FFFF_FFFFu128;
            (x | (x >> 32)) & 0xFFFF_FFFF_FFFF_FFFFu128
        }
        _ => tt,
    }
}

/// Only retained cuts become operands. Cache the number of independent
/// inputs that fit alongside both cofactors of the best selector. Polarity
/// does not change support, so this is shared across all parent merges.
#[derive(Clone, Copy)]
struct Operand {
    leaves: CutLeaves,
    table: u128,
    spare: u8,
}

impl Operand {
    fn new(cut: CutWithTt, max_k: usize) -> Self {
        let n = cut.leaves.len as usize;
        // Only disjoint 6/7-input pairs consult this cache. With one or two
        // leaves this operand cannot supply a selector; seven leaves cannot
        // be paired with another nonempty cut.
        let spare = if max_k > MAX_NATIVE_K && (3..=6).contains(&n) {
            selector_capacity(cut.table as u64, n)
        } else {
            0
        };
        Self {
            leaves: cut.leaves,
            table: cut.table,
            spare,
        }
    }
}

fn selector_capacity(tt: u64, n: usize) -> u8 {
    let mut best = 4;
    let mut diff = [0u64; 6];
    let mask = truth_mask128(n) as u64;
    for (v, d) in diff[..n].iter_mut().enumerate() {
        *d = (tt ^ (tt >> (1 << v))) & MASK6[v] & mask;
    }
    for (s, &lo) in MASK6[..n].iter().enumerate() {
        let (mut low, mut high) = (0, 0);
        for (v, &d) in diff[..n].iter().enumerate() {
            if v != s {
                low += usize::from(d & lo != 0);
                high += usize::from(d & !lo != 0);
            }
        }
        best = best.min(low.max(high));
        // The two halves together cover all remaining variables.
        if best == (n - 1).div_ceil(2) {
            break;
        }
    }
    (4 - best) as u8
}

/// Merge two `max_k`-feasible cuts (`max_k <= MAX_CUT_LEAVES`) with O(1) truth-table
/// composition, inline redundant-support reduction, and K=6/K=7 `MUX2_LUT5`
/// Shannon-split filtering when wider than `model.native_k`.
#[inline]
fn merge_cut_with_tt(
    a: &Operand,
    inv_a: bool,
    b: &Operand,
    inv_b: bool,
    max_k: usize,
    model: CutModel,
) -> Option<CutWithTt> {
    let sa = a.leaves.as_slice();
    let sb = b.leaves.as_slice();
    // Signature collisions can hide distinct leaves, but never a shared one.
    let disjoint = a.leaves.sig & b.leaves.sig == 0;
    let min_size = if disjoint {
        sa.len() + sb.len()
    } else {
        (a.leaves.sig | b.leaves.sig).count_ones() as usize
    };
    if min_size > max_k {
        return None;
    }
    let independent = disjoint && !sa.is_empty() && !sb.is_empty();
    if independent
        && min_size >= 6
        && !model.is_native(min_size)
        && a.spare < b.leaves.len
        && b.spare < a.leaves.len
    {
        return None;
    }
    let (mut ia, mut ib) = (0usize, 0usize);
    let mut leaves = [0u32; MAX_CUT_LEAVES];
    let (mut missing_a, mut missing_b) = (0u8, 0u8);
    let mut len = 0usize;
    while ia < sa.len() || ib < sb.len() {
        if len == max_k {
            return None;
        }
        let next = if ia < sa.len() && ib < sb.len() {
            if sa[ia] == sb[ib] {
                let v = sa[ia];
                ia += 1;
                ib += 1;
                v
            } else if sa[ia] < sb[ib] {
                missing_b |= 1 << len;
                let v = sa[ia];
                ia += 1;
                v
            } else {
                missing_a |= 1 << len;
                let v = sb[ib];
                ib += 1;
                v
            }
        } else if ia < sa.len() {
            missing_b |= 1 << len;
            let v = sa[ia];
            ia += 1;
            v
        } else {
            missing_a |= 1 << len;
            let v = sb[ib];
            ib += 1;
            v
        };
        leaves[len] = next;
        len += 1;
    }
    let ta = expand_table(a.table, missing_a);
    let tb = expand_table(b.table, missing_b);
    let mut table =
        (if inv_a { !ta } else { ta }) & (if inv_b { !tb } else { tb }) & truth_mask128(len);
    // For disjoint nonconstant operands, setting either operand to one
    // preserves every essential variable of the other.
    for bit in (0..if independent { 0 } else { len }).rev() {
        let stride = 1usize << bit;
        let check_mask = MASK7[bit] & truth_mask128(len);
        if ((table ^ (table >> stride)) & check_mask) == 0 {
            table = compact_tt128(table, bit) & truth_mask128(len - 1);
            for k in bit..(len - 1) {
                leaves[k] = leaves[k + 1];
            }
            len -= 1;
            leaves[len] = 0;
        }
    }
    if !independent && len == 7 && !can_split_k7_mux5(table) {
        return None;
    }
    if !independent && len == 6 && !model.is_native(6) && !can_split_k6_mux5(table as u64) {
        return None;
    }
    Some(CutWithTt {
        leaves: CutLeaves::from_parts(len as u8, leaves),
        table,
    })
}

#[expect(
    clippy::too_many_arguments,
    reason = "existing signature; bundle into a struct if touched further"
)]
fn enumerate_cuts(
    cg: &crate::fraig::ChoiceGraph,
    arrivals_ps: &BTreeMap<NetId, i32>,
    lut_delay_ps: i32,
    model: CutModel,
    max_k: usize,
    k4_only_nodes: &[bool],
    est_refs: Option<&[f64]>,
    required: Option<&[i64]>,
    seed_delay_cuts: Option<&[Vec<Cut>]>,
) -> (Vec<Vec<Cut>>, Vec<i64>) {
    let aig = &cg.aig;
    let n = aig.nodes().len();
    let mut arrivals = vec![0i64; n];
    let mut min_area_flows = vec![0.0f64; n];
    let mut cuts: Vec<Vec<Operand>> = vec![Vec::new(); n];
    let mut choices: Vec<Vec<Cut>> = (0..n).map(|_| Vec::new()).collect();
    let mut fanout = vec![0u32; n];
    for &r in &cg.topo_reps {
        if let AigNode::And(a, b) = aig.nodes()[r] {
            fanout[cg.rep_of[a.node_index()].node_index()] += 1;
            fanout[cg.rep_of[b.node_index()].node_index()] += 1;
        }
    }
    for &lit in &aig.pos {
        fanout[lit.node_index()] += 1;
    }
    let area_mode = est_refs.is_some();
    let mut merged: Vec<CutWithTt> = Vec::with_capacity(1024);
    for &i in &cg.topo_reps {
        if matches!(aig.nodes()[i], AigNode::And(..)) {
            merged.clear();
            let node_max_k = if k4_only_nodes[i] {
                model.native_k
            } else {
                max_k
            };
            for &(m, inv_m) in &cg.members[i] {
                if let AigNode::And(a, b) = aig.nodes()[m] {
                    let ra = cg.rep_of[a.node_index()];
                    let rb = cg.rep_of[b.node_index()];
                    let ia = ra.node_index();
                    let ib = rb.node_index();
                    let inv_a = a.is_inverted() ^ ra.is_inverted();
                    let inv_b = b.is_inverted() ^ rb.is_inverted();
                    for ca in &cuts[ia] {
                        for cb in &cuts[ib] {
                            if let Some(mut cut) =
                                merge_cut_with_tt(ca, inv_a, cb, inv_b, node_max_k, model)
                            {
                                if inv_m {
                                    cut.table ^= truth_mask128(cut.leaves.len as usize);
                                }
                                merged.push(cut);
                            }
                        }
                    }
                }
            }
            // Also include seed delay-optimal cut (if any) during area re-enumeration
            // so timing can never regress.
            if let Some(seeds) = seed_delay_cuts
                && let Some(c0) = seeds[i].first()
            {
                let mut larr = [0u32; MAX_CUT_LEAVES];
                for (k, &v) in c0.leaves.iter().enumerate() {
                    larr[k] = v as u32;
                }
                merged.push(CutWithTt {
                    leaves: CutLeaves::from_parts(c0.leaves.len() as u8, larr),
                    table: c0.table,
                });
            }
            // Sort by leaf count ascending for deduplication and dominance pruning:
            // if cut `c1` is a subset of `c2` for the same node, `c1` strictly dominates `c2`.
            merged.sort_unstable_by(|x, y| {
                (x.leaves.len, x.leaves.leaves, x.table).cmp(&(
                    y.leaves.len,
                    y.leaves.leaves,
                    y.table,
                ))
            });
            merged.dedup_by(|x, y| x.leaves == y.leaves && x.table == y.table);
            let mut undominated: Vec<CutWithTt> = Vec::with_capacity(merged.len());
            let mut prev_len_end = 0usize;
            let mut cur_len = 0u8;
            for &c in &merged {
                if c.leaves.len != cur_len {
                    prev_len_end = undominated.len();
                    cur_len = c.leaves.len;
                }
                if !undominated[..prev_len_end]
                    .iter()
                    .any(|u| u.leaves.is_subset_of(&c.leaves))
                {
                    undominated.push(c);
                }
            }

            let mut min_arrival = i64::MAX;
            let mut min_af = f64::INFINITY;
            let req_i = required.map_or(i64::MAX, |r| r[i]);
            let mut k4_cands: Vec<(Cut, CutWithTt)> = Vec::with_capacity(undominated.len());
            let mut k5_cands: Vec<(Cut, CutWithTt)> = Vec::new();
            for c in undominated {
                let leaves: Vec<usize> = c.leaves.as_slice().iter().map(|&j| j as usize).collect();
                let arrival =
                    model.arrival_ps(&leaves, c.table, &arrivals, i64::from(lut_delay_ps));
                let mut area_flow = model.area_cost(leaves.len());
                for &j in &leaves {
                    if !choices[j].is_empty() {
                        let denom = if let Some(er) = est_refs {
                            er[j].max(1.0)
                        } else {
                            f64::from(fanout[j].max(1))
                        };
                        area_flow += min_area_flows[j] / denom;
                    }
                }
                if model.is_native(leaves.len()) {
                    min_arrival = min_arrival.min(arrival);
                }
                if arrival <= req_i {
                    min_af = min_af.min(area_flow);
                }
                let entry = (
                    Cut {
                        leaves,
                        table: c.table,
                        arrival,
                        area_flow,
                    },
                    c,
                );
                if model.is_native(c.leaves.len as usize) {
                    k4_cands.push(entry);
                } else {
                    k5_cands.push(entry);
                }
            }
            if min_arrival == i64::MAX {
                min_arrival = k5_cands.iter().map(|(c, _)| c.arrival).min().unwrap_or(0);
            }
            if !min_af.is_finite() {
                min_af = k4_cands
                    .iter()
                    .chain(k5_cands.iter())
                    .map(|(c, _)| c.area_flow)
                    .fold(f64::INFINITY, f64::min);
            }
            arrivals[i] = min_arrival;
            min_area_flows[i] = if min_af.is_finite() { min_af } else { 0.0 };

            // Keep slot 0 K<=4 arrival-optimal; prioritize area-flow for remaining K<=4 slots,
            // and append up to 8 best K=5 cuts without ever evicting a K<=4 cut.
            k4_cands.sort_by(|(a, _), (b, _)| {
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
            if k4_cands.len() > MAX_STORED_CUTS {
                let mut by_area: Vec<usize> = (0..k4_cands.len()).collect();
                by_area.sort_by(|&a, &b| {
                    let fa = k4_cands[a].0.arrival > req_i;
                    let fb = k4_cands[b].0.arrival > req_i;
                    fa.cmp(&fb)
                        .then_with(|| k4_cands[a].0.area_flow.total_cmp(&k4_cands[b].0.area_flow))
                        .then_with(|| k4_cands[a].0.arrival.cmp(&k4_cands[b].0.arrival))
                });
                let delay_quota = if area_mode {
                    (MAX_STORED_CUTS / 6).max(2)
                } else {
                    MAX_STORED_CUTS / 4
                };
                let mut keep = BTreeSet::new();
                for idx in 0..delay_quota.min(k4_cands.len()) {
                    keep.insert(idx);
                }
                for idx in by_area {
                    if keep.len() >= MAX_STORED_CUTS {
                        break;
                    }
                    keep.insert(idx);
                }
                let mut pruned = Vec::with_capacity(keep.len());
                for (idx, item) in k4_cands.into_iter().enumerate() {
                    if keep.contains(&idx) {
                        pruned.push(item);
                    }
                }
                k4_cands = pruned;
            }
            // Keep up to 16 best K=5..7 cuts (strictly by area-flow within required time).
            k5_cands.sort_by(|(a, _), (b, _)| {
                (a.arrival > req_i)
                    .cmp(&(b.arrival > req_i))
                    .then_with(|| a.area_flow.total_cmp(&b.area_flow))
                    .then_with(|| a.arrival.cmp(&b.arrival))
            });
            k5_cands.truncate(16);

            let mut stored_cuts = Vec::with_capacity(k4_cands.len() + k5_cands.len() + 1);
            let mut node_choices: Vec<Cut> = Vec::with_capacity(k4_cands.len() + k5_cands.len());
            for (cut, cwt) in k4_cands.into_iter().chain(k5_cands) {
                stored_cuts.push(Operand::new(cwt, max_k));
                node_choices.push(cut);
            }
            stored_cuts.push(Operand {
                leaves: CutLeaves::unit(i),
                table: 0b10,
                spare: 0,
            });
            cuts[i] = stored_cuts;
            choices[i] = node_choices;
        } else {
            if let AigNode::Pi(net) = aig.nodes()[i] {
                arrivals[i] = i64::from(arrivals_ps.get(&NetId(net)).copied().unwrap_or(0));
            }
            cuts[i] = vec![Operand {
                leaves: if i == 0 {
                    CutLeaves::empty()
                } else {
                    CutLeaves::unit(i)
                },
                table: if i == 0 { 0 } else { 0b10 },
                spare: 0,
            }];
            choices[i] = Vec::new();
        }
    }
    (choices, arrivals)
}

fn best_cuts(
    cg: &crate::fraig::ChoiceGraph,
    arrivals_ps: &BTreeMap<NetId, i32>,
    lut_delay_ps: i32,
    model: CutModel,
    max_k: usize,
    k4_only_nodes: &[bool],
) -> (Vec<Option<Cut>>, Vec<i64>) {
    // Round 1: delay-first priority cut enumeration + area recovery.
    let (choices1, arrivals1) = enumerate_cuts(
        cg,
        arrivals_ps,
        lut_delay_ps,
        model,
        max_k,
        k4_only_nodes,
        None,
        None,
        None,
    );
    let (sel1, est_refs, required) =
        recover_area_with_state(cg, &choices1, &arrivals1, lut_delay_ps, model);

    // Round 2: area-flow cut re-enumeration using mapped `est_refs` and `required` times,
    // retaining Round 1's delay-optimal cut as slot 0.
    let (choices2, arrivals2) = enumerate_cuts(
        cg,
        arrivals_ps,
        lut_delay_ps,
        model,
        max_k,
        k4_only_nodes,
        Some(&est_refs),
        Some(&required),
        Some(&choices1),
    );
    let (sel2, _, _) = recover_area_with_state(cg, &choices2, &arrivals2, lut_delay_ps, model);

    // Pick whichever cover uses fewer active LUTs (keeping timing constraints satisfied).
    let count_luts = |choices: &[Vec<Cut>], sel: &[usize]| -> usize {
        let mut refs = vec![0usize; choices.len()];
        let mut roots = vec![false; choices.len()];
        for &lit in &cg.aig.pos {
            roots[lit.node_index()] = true;
        }
        for &i in cg.topo_reps.iter().rev() {
            if (roots[i] || refs[i] != 0)
                && let Some(cut) = choices[i].get(sel[i])
            {
                for &leaf in &cut.leaves {
                    refs[leaf] += 1;
                }
            }
        }
        cg.topo_reps
            .iter()
            .filter_map(|&i| {
                (roots[i] || refs[i] != 0)
                    .then(|| {
                        choices[i]
                            .get(sel[i])
                            .map(|c| model.lut_count(c.leaves.len()))
                    })
                    .flatten()
            })
            .sum()
    };

    let (choices, selected, final_arrivals) =
        if count_luts(&choices2, &sel2) <= count_luts(&choices1, &sel1) {
            (choices2, sel2, arrivals2)
        } else {
            (choices1, sel1, arrivals1)
        };
    let cover = choices
        .into_iter()
        .zip(selected)
        .map(|(mut cuts, i)| (!cuts.is_empty()).then(|| cuts.swap_remove(i)))
        .collect();
    (cover, final_arrivals)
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

fn recover_area_with_state(
    cg: &crate::fraig::ChoiceGraph,
    choices: &[Vec<Cut>],
    arrivals: &[i64],
    lut_delay_ps: i32,
    model: CutModel,
) -> (Vec<usize>, Vec<f64>, Vec<i64>) {
    let aig = &cg.aig;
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
    for &i in cg.topo_reps.iter().rev() {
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
                if !anchored[i] {
                    area += model.lut_count(cut.leaves.len());
                }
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
    let count_active_luts = |refs: &[usize], selected: &[usize]| -> usize {
        (0..choices.len())
            .filter_map(|i| {
                (roots[i] || refs[i] != 0)
                    .then(|| {
                        choices[i]
                            .get(selected[i])
                            .map(|c| model.lut_count(c.leaves.len()))
                    })
                    .flatten()
            })
            .sum()
    };
    let mut best_selected = selected.clone();
    let mut best_refs = refs.clone();
    let mut best_luts = count_active_luts(&refs, &selected);
    for af_pass in 0..3 {
        let mut required = vec![i64::MAX; choices.len()];
        for &lit in &aig.pos {
            let idx = lit.node_index();
            required[idx] =
                required[idx].min(po_required_time(arrivals[idx], delay, max_po_arrival));
        }
        for &i in cg.topo_reps.iter().rev() {
            if (!roots[i] && refs[i] == 0) || choices[i].is_empty() {
                continue;
            }
            let cut = &choices[i][selected[i]];
            let leaf_req = required[i].saturating_sub(model.delay_ps(cut.leaves.len(), delay));
            for &leaf in &cut.leaves {
                required[leaf] = required[leaf].min(leaf_req);
            }
        }
        if af_pass > 0 {
            for &i in &cg.topo_reps {
                let actual = (refs[i] + usize::from(roots[i])).max(1) as f64;
                est_refs[i] = (2.0 * est_refs[i] + actual) / 3.0;
            }
        }
        let mut dyn_af = vec![0.0f64; choices.len()];
        let mut dyn_arr = arrivals.to_vec();
        for &i in &cg.topo_reps {
            if choices[i].is_empty() {
                continue;
            }
            let req_i = required[i];
            let mut best_j = selected[i];
            let mut best_af = f64::INFINITY;
            let mut best_arr = i64::MAX;
            let mut best_len = usize::MAX;
            for (j, cut) in choices[i].iter().enumerate() {
                let arr = model.arrival_ps(&cut.leaves, cut.table, &dyn_arr, delay);
                if arr > req_i {
                    continue;
                }
                let mut af = model.area_cost(cut.leaves.len());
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
                dyn_arr[i] = model.arrival_ps(&cut.leaves, cut.table, &dyn_arr, delay);
                let mut af = model.area_cost(cut.leaves.len());
                for &l in &cut.leaves {
                    if !choices[l].is_empty() {
                        af += dyn_af[l] / est_refs[l];
                    }
                }
                dyn_af[i] = af;
            }
        }
        refs.fill(0);
        for &i in cg.topo_reps.iter().rev() {
            if (roots[i] || refs[i] != 0)
                && let Some(cut) = choices[i].get(selected[i])
            {
                for &leaf in &cut.leaves {
                    refs[leaf] += 1;
                }
            }
        }
        let cur_luts = count_active_luts(&refs, &selected);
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
        for &i in cg.topo_reps.iter().rev() {
            if !roots[i] && refs[i] == 0 {
                continue;
            }
            let req_i = required[i];
            if choices[i].len() > 1 {
                let cur = selected[i];
                let mut best_area = model.lut_count(choices[i][cur].leaves.len())
                    + update(&mut refs, &selected, &choices[i][cur].leaves, false);
                let mut best = cur;
                let mut best_infeasible = choices[i][cur].arrival > req_i;
                let mut best_arr = choices[i][cur].arrival;
                let mut best_len = choices[i][cur].leaves.len();
                for (j, cut) in choices[i].iter().enumerate() {
                    if j == cur || cut.arrival > req_i {
                        continue;
                    }
                    let area = model.lut_count(cut.leaves.len())
                        + update(&mut refs, &selected, &cut.leaves, true);
                    update(&mut refs, &selected, &cut.leaves, false);
                    let cur_k = model.lut_count(choices[i][best].leaves.len());
                    let cand_k = model.lut_count(cut.leaves.len());
                    if (false, area, cand_k, cut.arrival, cut.leaves.len())
                        < (best_infeasible, best_area, cur_k, best_arr, best_len)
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
                let leaf_req = req_i.saturating_sub(model.delay_ps(cut.leaves.len(), delay));
                for &leaf in &cut.leaves {
                    required[leaf] = required[leaf].min(leaf_req);
                }
            }
        }
    }
    let mut final_required = vec![i64::MAX; choices.len()];
    for &lit in &aig.pos {
        let idx = lit.node_index();
        final_required[idx] =
            final_required[idx].min(po_required_time(arrivals[idx], delay, max_po_arrival));
    }
    for &i in cg.topo_reps.iter().rev() {
        if (roots[i] || refs[i] != 0)
            && let Some(cut) = choices[i].get(selected[i])
        {
            let leaf_req =
                final_required[i].saturating_sub(model.delay_ps(cut.leaves.len(), delay));
            for &leaf in &cut.leaves {
                final_required[leaf] = final_required[leaf].min(leaf_req);
            }
        }
    }
    for i in 0..choices.len() {
        let actual = (refs[i] + usize::from(roots[i])).max(1) as f64;
        est_refs[i] = (2.0 * est_refs[i] + actual) / 3.0;
    }
    (selected, est_refs, final_required)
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

    #[expect(
        clippy::too_many_arguments,
        reason = "existing signature; bundle into a struct if touched further"
    )]
    fn lut(
        &mut self,
        spec_idx: usize,
        source: Option<CellId>,
        output: NetId,
        leaves: &[usize],
        nets: &[Option<NetId>],
        table: u128,
        arrivals: &[i64],
        delay: i64,
        model: CutModel,
    ) -> Result<(), String> {
        if !model.is_native(leaves.len()) {
            let mux_kind = self
                .lib
                .wide_mux
                .emitted_mux5()
                .ok_or("5-input cut emitted without WideMux::Enabled in TechLibrary")?;
            let split = select_mux5_split(leaves, table, arrivals, delay)
                .ok_or("MUX2_LUT5 cut has no <=4-input cofactor split")?;
            let s_net = nets[leaves[split.s_idx]].ok_or_else(|| {
                format!(
                    "missing net for MUX2_LUT5 select leaf {}",
                    leaves[split.s_idx]
                )
            })?;
            // If every split has a constant cofactor (0-input), emit 1 LUT for the
            // non-constant cofactor plus a 2-input LUT combining it with `s`.
            if split.is_const_split {
                let (non_const_l, non_const_t, const_val, const_is_i0) = if split.l0.is_empty() {
                    (split.l1, split.t1, (split.t0 & 1) != 0, true)
                } else {
                    (split.l0, split.t0, (split.t1 & 1) != 0, false)
                };
                let nc_net = self.new_net();
                self.lut(
                    spec_idx,
                    None,
                    nc_net,
                    &non_const_l,
                    nets,
                    u128::from(non_const_t),
                    arrivals,
                    delay,
                    model,
                )?;
                let mut comb_tt = 0u64;
                for m in 0..4usize {
                    let s_bit = (m & 1) != 0;
                    let nc_bit = ((m >> 1) & 1) != 0;
                    let out_bit = if const_is_i0 {
                        if s_bit { nc_bit } else { const_val }
                    } else if s_bit {
                        const_val
                    } else {
                        nc_bit
                    };
                    if out_bit {
                        comb_tt |= 1 << m;
                    }
                }
                let spec = self.lib.select_lut(spec_idx, 2);
                let pin_count = spec.arity;
                let id = self.add_cell(source, spec.kind);
                let width = 1usize << pin_count;
                let init = widen_lut_table(comb_tt, 2, pin_count);
                self.nl.cells[id]
                    .params
                    .insert(spec.init_param.into(), format!("{init:0width$b}"));
                let comb_sigs = [Signal::Net(s_net), Signal::Net(nc_net)];
                for (i, pin) in INPUTS[..pin_count].iter().enumerate() {
                    let sig = comb_sigs
                        .get(i)
                        .copied()
                        .unwrap_or(Signal::Const(ConstBit::Zero));
                    self.connect(id, pin, PortDir::Input, sig)?;
                }
                return self.connect(id, spec.output_port, PortDir::Output, Signal::Net(output));
            }
            let n0 = self.new_net();
            let n1 = self.new_net();
            self.lut(
                spec_idx,
                None,
                n0,
                &split.l0,
                nets,
                u128::from(split.t0),
                arrivals,
                delay,
                model,
            )?;
            self.lut(
                spec_idx,
                None,
                n1,
                &split.l1,
                nets,
                u128::from(split.t1),
                arrivals,
                delay,
                model,
            )?;
            let mux_id = self.add_cell(source, mux_kind);
            // Wide mux primitives carry no parameters; clear any inherited LUT params.
            self.nl.cells[mux_id].params.clear();
            self.connect(mux_id, "I0", PortDir::Input, Signal::Net(n0))?;
            self.connect(mux_id, "I1", PortDir::Input, Signal::Net(n1))?;
            self.connect(mux_id, "S0", PortDir::Input, Signal::Net(s_net))?;
            return self.connect(mux_id, "O", PortDir::Output, Signal::Net(output));
        }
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
        let init = widen_lut_table(table as u64, leaves.len(), pin_count);
        self.nl.cells[id]
            .params
            .insert(spec.init_param.into(), format!("{init:0width$b}"));
        for (i, pin) in INPUTS[..pin_count].iter().enumerate() {
            let sig = match leaves.get(i) {
                None => Signal::Const(ConstBit::Zero),
                Some(&j) => {
                    Signal::Net(nets[j].ok_or_else(|| format!("missing net for LUT leaf {j}"))?)
                }
            };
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

#[cfg(test)]
mod truth_tests {
    use super::*;

    #[test]
    fn disjoint_mux_pruning_matches_composed_tables() {
        let model = CutModel { native_k: 4 };
        let operand = |n: usize, base: u32, table: u128| {
            let mut ids = [0; MAX_CUT_LEAVES];
            for (i, id) in ids[..n].iter_mut().enumerate() {
                *id = base + i as u32;
            }
            Operand::new(
                CutWithTt {
                    leaves: CutLeaves::from_parts(n as u8, ids),
                    table,
                },
                7,
            )
        };
        for total in [6, 7] {
            for n in 1..total {
                let m = total - n;
                let b = operand(m, 16, 1);
                // Full-support functions only: all stored cuts have already
                // had redundant inputs removed. Include sparse mux cofactors.
                let mut seed = 42;
                for _ in 0..512 {
                    seed = crate::splitmix64(seed);
                    let table = u128::from(seed) & truth_mask128(n);
                    if (0..n)
                        .any(|v| (table ^ (table >> (1 << v))) & MASK7[v] & truth_mask128(n) == 0)
                    {
                        continue;
                    }
                    let a = operand(n, 0, table);
                    for inv in [false, true] {
                        let actual = merge_cut_with_tt(&a, inv, &b, !inv, 7, model);
                        // A signature collision forces the general overlap path
                        // without changing the functions or their leaf IDs.
                        let mut collision = b;
                        collision.leaves.sig |= a.leaves.sig;
                        let expected = merge_cut_with_tt(&a, inv, &collision, !inv, 7, model);
                        assert!(actual == expected, "n={n} m={m} table={table:x} inv={inv}");
                    }
                }
            }
        }
    }

    #[test]
    fn expansion_maps_every_row_for_each_subset_of_seven_leaves() {
        for missing in 0u8..128 {
            let mut rows = vec![0u128; 1 << (7 - missing.count_ones())];
            for row in 0..128 {
                let mut src = 0usize;
                for bit in (0..7).rev() {
                    if missing & (1 << bit) == 0 {
                        src = (src << 1) | ((row >> bit) & 1);
                    }
                }
                rows[src] |= 1u128 << row;
            }
            for (i, want) in rows.into_iter().enumerate() {
                assert_eq!(
                    expand_table(1u128 << i, missing),
                    want,
                    "missing {missing:#09b}, row {i}"
                );
            }
        }
    }

    #[test]
    fn mux_scores_and_emitted_cofactors_agree_with_row_enumeration() {
        let times = [2, 5, 21, 21, 0, 8, 7];
        for n in 5..=7 {
            let leaves: Vec<_> = (0..n).collect();
            for sel in 0..n {
                for (a, b) in [
                    (0, 0x6996u16),
                    (0x9669, 0x8000),
                    (0x1234, 0xabcd),
                    (0, 0xffff),
                ] {
                    let mut tt = 0u128;
                    for row in 0usize..1 << n {
                        let rest = (row & ((1 << sel) - 1)) | ((row >> (sel + 1)) << sel);
                        let (lut, idx) = if row & (1 << sel) == 0 {
                            (a, rest & 15)
                        } else {
                            (b, rest >> (n - 5))
                        };
                        tt |= u128::from((lut >> idx) & 1) << row;
                    }
                    let score = score_mux5_split(&leaves, tt, &times, 8).unwrap();
                    let split = select_mux5_split(&leaves, tt, &times, 8).unwrap();
                    assert_eq!(split.l0.len() + split.l1.len(), score.inputs);
                    assert_eq!(split.l0.is_empty() || split.l1.is_empty(), score.constant);
                    for row in 0usize..1 << n {
                        let (pins, lut) = if row & (1 << split.s_idx) == 0 {
                            (&split.l0, split.t0)
                        } else {
                            (&split.l1, split.t1)
                        };
                        let idx = pins
                            .iter()
                            .rev()
                            .fold(0usize, |x, &v| (x << 1) | ((row >> v) & 1));
                        assert_eq!(u128::from((lut >> idx) & 1), (tt >> row) & 1);
                    }
                }
            }
        }
    }
}
