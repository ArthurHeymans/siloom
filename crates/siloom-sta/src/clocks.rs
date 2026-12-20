//! Clock resolution, generated-clock propagation, and setup/hold edge math.

use crate::StaError;
use crate::sdc::{ClockLatency, SdcConstraints, TargetKind};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, NetId, Netlist, PortDir, Signal};
use siloom_physdb::{Arch, ClockEdge};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

pub(crate) struct NameIndex<'a> {
    pub(crate) arch: &'a dyn Arch,
    /// Unambiguous net names and aliases (only from `netlist.nets`).
    pub(crate) raw_net_name_to_id: FxHashMap<&'a str, NetId>,
    /// Union of net names and top-level port names (top ports take precedence).
    pub(crate) net_name_to_id: FxHashMap<Cow<'a, str>, NetId>,
    /// Top-level port bit name ([`siloom_ir::TopPort::bit_name`]) -> `(NetId, PortDir)`.
    pub(crate) top_port_to_net: FxHashMap<Cow<'a, str>, (NetId, PortDir)>,
    pub(crate) cell_name_to_id: FxHashMap<&'a str, CellId>,
}

impl<'a> NameIndex<'a> {
    pub(crate) fn build(netlist: &'a Netlist, arch: &'a dyn Arch) -> Self {
        let mut raw_net_name_to_id: FxHashMap<&'a str, NetId> =
            FxHashMap::with_capacity_and_hasher(netlist.nets.len(), Default::default());
        let mut net_name_to_id: FxHashMap<Cow<'a, str>, NetId> =
            FxHashMap::with_capacity_and_hasher(
                netlist.nets.len() + netlist.top_ports.len(),
                Default::default(),
            );
        let mut ambiguous = FxHashSet::default();
        for n in &netlist.nets {
            for name in std::iter::once(&n.hier_name).chain(&n.aliases) {
                if raw_net_name_to_id
                    .insert(name, n.id)
                    .is_some_and(|id| id != n.id)
                {
                    ambiguous.insert(name.as_str());
                }
            }
        }
        for name in ambiguous {
            raw_net_name_to_id.remove(name);
        }
        net_name_to_id.extend(
            raw_net_name_to_id
                .iter()
                .map(|(&name, &id)| (Cow::Borrowed(name), id)),
        );
        let mut top_port_to_net: FxHashMap<Cow<'a, str>, (NetId, PortDir)> = FxHashMap::default();
        for tp in &netlist.top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                if let Signal::Net(nid) = *sig {
                    let pname: Cow<'a, str> = Cow::Owned(tp.bit_name(bit_idx));
                    net_name_to_id.insert(pname.clone(), nid);
                    top_port_to_net.insert(pname, (nid, tp.dir));
                }
            }
        }
        let mut cell_name_to_id: FxHashMap<&'a str, CellId> =
            FxHashMap::with_capacity_and_hasher(netlist.cells.len(), Default::default());
        for c in &netlist.cells {
            cell_name_to_id.insert(c.hier_name.as_str(), c.id);
        }
        Self {
            arch,
            raw_net_name_to_id,
            net_name_to_id,
            top_port_to_net,
            cell_name_to_id,
        }
    }

    pub(crate) fn resolve_pin_net(&self, netlist: &Netlist, target: &str) -> Option<NetId> {
        let (cell_name, pin_name) = target.rsplit_once('/')?;
        let &cid = self.cell_name_to_id.get(cell_name)?;
        for p in &netlist.cells[cid].ports {
            if netlist.interner.resolve(p.port) == pin_name
                && let Signal::Net(nid) = p.signal
            {
                return Some(nid);
            }
        }
        None
    }

    pub(crate) fn resolve_typed_net(
        &self,
        netlist: &Netlist,
        target: &str,
        kind: TargetKind,
    ) -> Option<NetId> {
        match kind {
            TargetKind::Port => self.top_port_to_net.get(target).map(|&(n, _)| n),
            TargetKind::Net => self.raw_net_name_to_id.get(target).copied(),
            TargetKind::Pin => self.resolve_pin_net(netlist, target),
            TargetKind::Any => self
                .net_name_to_id
                .get(target)
                .copied()
                .or_else(|| self.resolve_pin_net(netlist, target)),
            TargetKind::Clock => None,
        }
    }
}

pub(crate) fn gcd_u128(mut a: u128, mut b: u128) -> u128 {
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a.max(1)
}

pub(crate) fn lcm_u128(a: u128, b: u128) -> Option<u128> {
    let g = gcd_u128(a, b);
    (a / g).checked_mul(b)
}

pub(crate) fn div_ceil_i128(num: i128, den: i128) -> i128 {
    debug_assert!(den > 0);
    let q = num / den;
    let r = num % den;
    if r > 0 { q + 1 } else { q }
}

pub(crate) fn clamp_i64_to_i32(v: i64) -> i32 {
    v.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

#[derive(Debug, Clone)]
pub(crate) struct ClockInfo {
    pub(crate) name: String,
    /// Exact period in picoseconds as a reduced rational `period_num / period_den`.
    pub(crate) period_num: u128,
    pub(crate) period_den: u128,
    /// Exact rising-edge offset in `[0, period_num)` over `period_den`.
    pub(crate) rise_num: u128,
    /// Exact falling-edge offset in `[0, period_num)` over `period_den`.
    pub(crate) fall_num: u128,
    /// Rounded/clamped integer period in picoseconds (for reporting & `derived_clocks`).
    pub(crate) period_ps: i32,
    /// Clock name used for async-group matching (arch-derived clocks inherit
    /// their master's group name; explicit SDC clocks use their own name).
    pub(crate) group_name: String,
    /// Early (min) SDC clock latency in picoseconds (source + network).
    pub(crate) early_latency_ps: i64,
    /// Late (max) SDC clock latency in picoseconds (source + network).
    pub(crate) late_latency_ps: i64,
}

/// Half-cycle offset `(rise_num + p_num / 2) % p_num` for an even `p_num > 0`
/// and `rise_num < p_num`, without overflowing `u128` near `u128::MAX`.
#[inline]
fn half_cycle_offset(p_num: u128, rise_num: u128) -> u128 {
    debug_assert!(p_num > 0 && p_num.is_multiple_of(2) && rise_num < p_num);
    let half = p_num / 2;
    if rise_num >= half {
        rise_num - half
    } else {
        rise_num + half
    }
}

impl ClockInfo {
    pub(crate) fn from_primary(
        name: String,
        period_ps: i32,
        waveform_ps: Option<(i32, i32)>,
        latency: Option<ClockLatency>,
    ) -> Self {
        let (period_num, period_den, rise_num, fall_num) = match waveform_ps {
            Some((rise, fall)) => (period_ps as u128, 1u128, rise as u128, fall as u128),
            None if period_ps % 2 == 0 => {
                (period_ps as u128, 1u128, 0u128, (period_ps / 2) as u128)
            }
            None => ((period_ps as u128) * 2, 2u128, 0u128, period_ps as u128),
        };
        let lat = latency.unwrap_or_default();
        Self {
            group_name: name.clone(),
            name,
            period_num,
            period_den,
            rise_num,
            fall_num,
            period_ps,
            early_latency_ps: lat.total_early_ps(),
            late_latency_ps: lat.total_late_ps(),
        }
    }

    fn scaled_rational(
        period_num: u128,
        period_den: u128,
        rise_num: u128,
        mul: u64,
        den: u64,
    ) -> Option<(u128, u128, u128, u128, i32)> {
        if period_num == 0 || period_den == 0 || mul == 0 || den == 0 {
            return None;
        }
        let raw_num = period_num.checked_mul(u128::from(den))?;
        let raw_den = period_den.checked_mul(u128::from(mul))?;
        let g = gcd_u128(raw_num, raw_den);
        let mut p_num = raw_num / g;
        let mut p_den = raw_den / g;
        let period_ps = (p_num / p_den).clamp(1, i32::MAX as u128) as i32;

        // Preserve 50% duty cycle; align rising edge to master's rising edge (mod new period).
        if !p_num.is_multiple_of(2) {
            p_num = p_num.checked_mul(2)?;
            p_den = p_den.checked_mul(2)?;
        }
        let new_rise_num = if rise_num == 0 {
            0
        } else {
            let d = lcm_u128(period_den, p_den)?;
            let scale_new = d / p_den;
            let scale_old = d / period_den;
            p_num = p_num.checked_mul(scale_new)?;
            p_den = d;
            let r = rise_num.checked_mul(scale_old)?;
            r % p_num
        };
        let fall_num = half_cycle_offset(p_num, new_rise_num);
        let g_all = gcd_u128(gcd_u128(p_num, p_den), gcd_u128(new_rise_num, fall_num));
        Some((
            p_num / g_all,
            p_den / g_all,
            new_rise_num / g_all,
            fall_num / g_all,
            period_ps,
        ))
    }

    pub(crate) fn scaled(
        &self,
        mul: u64,
        den: u64,
        name: String,
        group_name: String,
        latency: Option<ClockLatency>,
    ) -> Option<Self> {
        let (period_num, period_den, rise_num, fall_num, period_ps) =
            Self::scaled_rational(self.period_num, self.period_den, self.rise_num, mul, den)?;
        let (early_latency_ps, late_latency_ps) = match latency {
            Some(lat) => (lat.total_early_ps(), lat.total_late_ps()),
            None => (self.early_latency_ps, self.late_latency_ps),
        };
        Some(Self {
            name,
            period_num,
            period_den,
            rise_num,
            fall_num,
            period_ps,
            group_name,
            early_latency_ps,
            late_latency_ps,
        })
    }

    /// Rotate both edges after frequency scaling, relative to the master's rise.
    fn shifted(mut self, phase_udeg: i32) -> Option<Self> {
        const TURN: i32 = 360_000_000;
        let angle = phase_udeg.rem_euclid(TURN) as u128;
        if angle == 0 {
            return Some(self);
        }
        let g = gcd_u128(angle, TURN as u128);
        let den = TURN as u128 / g;
        let cancel = gcd_u128(self.period_num, den);
        let scale = den / cancel;
        let shift = (self.period_num / cancel).checked_mul(angle / g)?;
        let period = self.period_num.checked_mul(scale)?;
        let rise = self.rise_num.checked_mul(scale)?;
        let wrap = period - shift;
        self.rise_num = if rise >= wrap {
            rise - wrap
        } else {
            rise + shift
        };
        self.fall_num = half_cycle_offset(period, self.rise_num);
        self.period_num = period;
        self.period_den = self.period_den.checked_mul(scale)?;
        Some(self)
    }

    #[inline]
    pub(crate) fn edge_offset_num(&self, edge: ClockEdge) -> u128 {
        match edge {
            ClockEdge::Rising => self.rise_num,
            ClockEdge::Falling => self.fall_num,
        }
    }

    fn edge_ratio(&self, edge: ClockEdge) -> ClockEdgeRatio {
        ClockEdgeRatio {
            period_num: self.period_num,
            period_den: self.period_den,
            off_num: self.edge_offset_num(edge),
        }
    }

    /// Compare two rational periods (`self < other`).
    pub(crate) fn is_faster_than(&self, other: &Self) -> bool {
        match (
            self.period_num.checked_mul(other.period_den),
            other.period_num.checked_mul(self.period_den),
        ) {
            (Some(lhs), Some(rhs)) => lhs < rhs,
            _ => self.period_ps < other.period_ps,
        }
    }
}

/// Exact rational period and active-edge offset of a clock endpoint.
#[derive(Clone, Copy)]
struct ClockEdgeRatio {
    period_num: u128,
    period_den: u128,
    off_num: u128,
}

/// Pure rational parameters shared by [`setup_edge_ps`] and [`hold_edge_ps`].
/// Returns `(d, l_num, c_num, g, setup_base_num)` or `None` on overflow.
fn common_edge_basis(
    launch: ClockEdgeRatio,
    capture: ClockEdgeRatio,
) -> Option<(u128, u128, u128, u128, u128)> {
    if launch.period_num == 0
        || launch.period_den == 0
        || capture.period_num == 0
        || capture.period_den == 0
    {
        return None;
    }
    let d = lcm_u128(launch.period_den, capture.period_den)?;
    let l_scale = d / launch.period_den;
    let c_scale = d / capture.period_den;
    let l_num = launch.period_num.checked_mul(l_scale)?;
    let c_num = capture.period_num.checked_mul(c_scale)?;
    let l_off = launch.off_num.checked_mul(l_scale)?;
    let c_off = capture.off_num.checked_mul(c_scale)?;
    let g = gcd_u128(l_num, c_num);
    let g_i = i128::try_from(g).ok()?;
    let l_off_i = i128::try_from(l_off).ok()?;
    let c_off_i = i128::try_from(c_off).ok()?;
    let diff_mod = c_off_i.checked_sub(l_off_i)?.rem_euclid(g_i);
    let base_num = if diff_mod == 0 { g } else { diff_mod as u128 };
    Some((d, l_num, c_num, g, base_num))
}

fn setup_edge_raw(launch: ClockEdgeRatio, capture: ClockEdgeRatio, n_setup: u32) -> Option<i64> {
    let (d, _l_num, c_num, _g, base_num) = common_edge_basis(launch, capture)?;
    let extra = u128::from(n_setup.saturating_sub(1)).checked_mul(c_num)?;
    let edge_num = base_num.checked_add(extra)?;
    i64::try_from(edge_num / d).ok()
}

fn hold_edge_raw(
    launch: ClockEdgeRatio,
    capture: ClockEdgeRatio,
    n_setup: u32,
    m_hold: u32,
) -> Option<i64> {
    let (d, l_num, c_num, g, setup_base_num) = common_edge_basis(launch, capture)?;
    let d_i = i128::try_from(d).ok()?;
    let l_i = i128::try_from(l_num).ok()?;
    let c_i = i128::try_from(c_num).ok()?;
    let g_i = i128::try_from(g).ok()?;
    let setup_base_i = i128::try_from(setup_base_num).ok()?;
    let hold_base_i = setup_base_i.checked_sub(g_i)?;
    let term_c = i128::from(n_setup.saturating_sub(1)).checked_mul(c_i)?;
    let term_l = i128::from(m_hold).checked_mul(l_i)?;
    let num = hold_base_i.checked_add(term_c)?.checked_sub(term_l)?;
    i64::try_from(div_ceil_i128(num, d_i)).ok()
}

/// Exact conservative setup edge (floor to ps) between two clocks with waveform
/// offsets and active launch/capture edge polarities.
/// Fails closed if exact rational edge arithmetic overflows `u128`/`i128`/`i64`.
pub(crate) fn setup_edge_ps(
    launch: &ClockInfo,
    launch_edge: ClockEdge,
    capture: &ClockInfo,
    capture_edge: ClockEdge,
    n_setup: u32,
) -> Result<i64, StaError> {
    setup_edge_raw(
        launch.edge_ratio(launch_edge),
        capture.edge_ratio(capture_edge),
        n_setup,
    )
    .ok_or_else(|| {
        StaError::InvalidClock(format!(
            "clock edge arithmetic overflow between `{}` and `{}`",
            launch.name, capture.name
        ))
    })
}

/// Exact conservative hold edge (ceil to ps) between two clocks with waveform
/// offsets and active launch/capture edge polarities.
/// Fails closed if exact rational edge arithmetic overflows `i128`/`i64`.
pub(crate) fn hold_edge_ps(
    launch: &ClockInfo,
    launch_edge: ClockEdge,
    capture: &ClockInfo,
    capture_edge: ClockEdge,
    n_setup: u32,
    m_hold: u32,
) -> Result<i64, StaError> {
    hold_edge_raw(
        launch.edge_ratio(launch_edge),
        capture.edge_ratio(capture_edge),
        n_setup,
        m_hold,
    )
    .ok_or_else(|| {
        StaError::InvalidClock(format!(
            "clock edge arithmetic overflow between `{}` and `{}`",
            launch.name, capture.name
        ))
    })
}

#[cfg(kani)]
mod kani_proofs {
    use super::*;

    #[kani::proof]
    fn prove_clamp_i64_to_i32_spec() {
        let v: i64 = kani::any();
        let c = clamp_i64_to_i32(v);
        if v < i64::from(i32::MIN) {
            assert_eq!(c, i32::MIN);
        } else if v > i64::from(i32::MAX) {
            assert_eq!(c, i32::MAX);
        } else {
            assert_eq!(i64::from(c), v);
        }
    }

    #[kani::proof]
    fn prove_half_cycle_offset_full_u128() {
        // Full 128-bit proof for the bug Kani caught in `scaled_rational`:
        // `rise_num + (p_num / 2)` can only overflow when `p_num > (2/3) * u128::MAX`.
        let p_num: u128 = kani::any();
        let rise_num: u128 = kani::any();
        kani::assume(p_num > 0 && p_num.is_multiple_of(2));
        kani::assume(rise_num < p_num);
        let fall_num = half_cycle_offset(p_num, rise_num);
        assert!(fall_num < p_num);
        // For even `p_num` and `fall_num < p_num`, `|fall_num - rise_num| == p_num / 2`
        // uniquely characterizes `(rise_num + p_num / 2) % p_num` with zero overflow.
        assert_eq!(fall_num.abs_diff(rise_num), p_num / 2);
        assert_eq!(half_cycle_offset(p_num, fall_num), rise_num);
    }

    // Full 128-bit `gcd_u128`, `lcm_u128`, `div_ceil_i128`, `half_cycle_offset`,
    // `scaled_rational`, `common_edge_basis`, `setup_edge_raw`, and
    // `hold_edge_raw` are proved unboundedly in `verus/clocks.rs`.
}

pub(crate) struct ClockResolution {
    pub(crate) net_to_clock: FxHashMap<NetId, ClockInfo>,
    pub(crate) clock_name_to_info: FxHashMap<String, ClockInfo>,
    pub(crate) unmatched_clocks: Vec<String>,
    pub(crate) derived_clocks: BTreeMap<String, i32>,
    pub(crate) error: Option<StaError>,
}

/// Resolve all SDC `create_clock` and `create_generated_clock` targets and
/// propagate them through architecture-declared clock buffers and PLLs.
pub(crate) fn resolve_clocks_internal(
    arch: &dyn Arch,
    netlist: &Netlist,
    sdc: &SdcConstraints,
    idx: &NameIndex<'_>,
) -> ClockResolution {
    let mut net_to_clock: FxHashMap<NetId, ClockInfo> = FxHashMap::default();
    let mut clock_name_to_info: FxHashMap<String, ClockInfo> = FxHashMap::default();
    let mut unmatched_clocks = Vec::new();
    let mut first_error: Option<StaError> = None;

    for clk in sdc.clocks.values() {
        if clk.period_ps <= 0 {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "clock `{}` has non-positive period {} ps",
                    clk.name, clk.period_ps
                )));
            }
            continue;
        }
        let latency = sdc
            .clock_latencies
            .get(&clk.name)
            .or_else(|| sdc.clock_latencies.get(&clk.target))
            .copied();
        let info =
            ClockInfo::from_primary(clk.name.clone(), clk.period_ps, clk.waveform_ps, latency);
        clock_name_to_info.insert(clk.name.clone(), info.clone());
        let kind = sdc
            .clock_target_kinds
            .get(&clk.name)
            .copied()
            .unwrap_or(TargetKind::Any);
        if let Some(nid) = idx.resolve_typed_net(netlist, clk.target.as_str(), kind) {
            if let Some(existing) = net_to_clock.get(&nid) {
                if first_error.is_none() {
                    first_error = Some(StaError::InvalidClock(format!(
                        "multiple primary clocks (`{}` and `{}`) target net `{}`",
                        existing.name, clk.name, netlist.nets[nid].hier_name
                    )));
                }
            } else {
                net_to_clock.insert(nid, info);
            }
        } else {
            unmatched_clocks.push(clk.target.clone());
        }
    }

    let sdc_clock_nets: FxHashSet<NetId> = net_to_clock.keys().copied().collect();
    let mut derived_clocks: BTreeMap<String, i32> = BTreeMap::new();

    enum Source<'a> {
        Buffer,
        Explicit(&'a crate::GeneratedClockConstraint),
        Generated { mul: u64, den: u64 },
    }
    let mut clk_edges: FxHashMap<NetId, Vec<(NetId, Source<'_>)>> = FxHashMap::default();
    let mut explicit_gen_targets: FxHashSet<NetId> = FxHashSet::default();
    let mut resolved_gen_clocks: Vec<(String, NetId)> = Vec::new();

    for gen_clk in sdc.generated_clocks.values() {
        if gen_clk.divide_by == 0 || gen_clk.multiply_by == 0 {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "create_generated_clock `{}` has zero divide_by or multiply_by ratio",
                    gen_clk.name
                )));
            }
            continue;
        }
        let Some(src_n) =
            idx.resolve_typed_net(netlist, gen_clk.source.as_str(), gen_clk.source_kind)
        else {
            if first_error.is_none() {
                first_error = Some(StaError::UnmatchedConstraint(format!(
                    "create_generated_clock `{}` source `{}` not found",
                    gen_clk.name, gen_clk.source
                )));
            }
            continue;
        };
        let Some(tgt_n) =
            idx.resolve_typed_net(netlist, gen_clk.target.as_str(), gen_clk.target_kind)
        else {
            if first_error.is_none() {
                first_error = Some(StaError::UnmatchedConstraint(format!(
                    "create_generated_clock `{}` target `{}` not found",
                    gen_clk.name, gen_clk.target
                )));
            }
            continue;
        };
        if src_n == tgt_n {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "create_generated_clock `{}` source and target resolve to the same net",
                    gen_clk.name
                )));
            }
            continue;
        }
        if sdc_clock_nets.contains(&tgt_n) {
            if first_error.is_none() {
                first_error = Some(StaError::InvalidClock(format!(
                    "create_generated_clock `{}` targets net `{}` which already has a primary clock",
                    gen_clk.name, netlist.nets[tgt_n].hier_name
                )));
            }
            continue;
        }
        if !explicit_gen_targets.insert(tgt_n) && first_error.is_none() {
            first_error = Some(StaError::InvalidClock(format!(
                "multiple generated clocks target net `{}`",
                netlist.nets[tgt_n].hier_name
            )));
        }
        clk_edges
            .entry(src_n)
            .or_default()
            .push((tgt_n, Source::Explicit(gen_clk)));
        resolved_gen_clocks.push((gen_clk.name.clone(), tgt_n));
    }

    let find_port_net = |cell: &siloom_ir::Cell, port_name: &str| -> Option<NetId> {
        cell.ports.iter().find_map(|p| {
            if netlist.interner.resolve(p.port) == port_name {
                match p.signal {
                    Signal::Net(n) => Some(n),
                    _ => None,
                }
            } else {
                None
            }
        })
    };

    for cell in &netlist.cells {
        let kind = netlist.interner.resolve(cell.kind);
        if let Some((in_name, out_name)) = arch.clock_buffer_ports(kind)
            && let (Some(in_n), Some(out_n)) =
                (find_port_net(cell, in_name), find_port_net(cell, out_name))
            && !explicit_gen_targets.contains(&out_n)
        {
            clk_edges
                .entry(in_n)
                .or_default()
                .push((out_n, Source::Buffer));
        }
        for (in_name, out_name, mul, den) in arch.generated_clocks(kind, &cell.params) {
            if mul == 0 || den == 0 {
                continue;
            }
            if let (Some(in_n), Some(out_n)) =
                (find_port_net(cell, in_name), find_port_net(cell, out_name))
                && !explicit_gen_targets.contains(&out_n)
            {
                // A buffer may have an alternate input selected by a cell
                // parameter (e.g. direct pad instead of fabric). It preserves
                // clock identity, waveform and all get_clocks exceptions.
                let source = if mul == den
                    && arch
                        .clock_buffer_ports(kind)
                        .is_some_and(|(_, port)| port == out_name)
                {
                    Source::Buffer
                } else {
                    Source::Generated { mul, den }
                };
                clk_edges.entry(in_n).or_default().push((out_n, source));
            }
        }
    }

    let mut worklist: VecDeque<NetId> = {
        let mut seeds: Vec<NetId> = net_to_clock.keys().copied().collect();
        seeds.sort_by_key(|n| n.0);
        seeds.into()
    };
    let mut expanded: FxHashSet<NetId> = FxHashSet::default();
    while let Some(in_n) = worklist.pop_front() {
        if !expanded.insert(in_n) {
            continue;
        }
        let Some(base_info) = net_to_clock.get(&in_n).cloned() else {
            continue;
        };
        if base_info.period_ps <= 0 {
            continue;
        }
        let Some(edges) = clk_edges.get(&in_n) else {
            continue;
        };
        for (out_n, source) in edges {
            let out_n = *out_n;
            if sdc_clock_nets.contains(&out_n) || expanded.contains(&out_n) {
                continue;
            }
            let cand_info = match source {
                Source::Buffer => base_info.clone(),
                Source::Explicit(clock) => {
                    let gen_name = &clock.name;
                    let lat = sdc.clock_latencies.get(gen_name).copied();
                    let Some(scaled) = base_info
                        .scaled(
                            u64::from(clock.multiply_by),
                            u64::from(clock.divide_by),
                            gen_name.clone(),
                            gen_name.clone(),
                            lat,
                        )
                        .and_then(|c| c.shifted(clock.phase_udeg))
                    else {
                        if first_error.is_none() {
                            first_error = Some(StaError::InvalidClock(format!(
                                "generated clock `{gen_name}` period or phase arithmetic overflow"
                            )));
                        }
                        continue;
                    };
                    scaled
                }
                Source::Generated { mul, den } => {
                    let out_net_name = &netlist.nets[out_n].hier_name;
                    let derived_name = format!("{}->{out_net_name}", base_info.name);
                    let lat = sdc.clock_latencies.get(&derived_name).copied();
                    let Some(scaled) = base_info.scaled(
                        *mul,
                        *den,
                        derived_name,
                        base_info.group_name.clone(),
                        lat,
                    ) else {
                        continue;
                    };
                    scaled
                }
            };

            let improves = net_to_clock
                .get(&out_n)
                .is_none_or(|cur| cand_info.is_faster_than(cur));
            if improves {
                if matches!(source, Source::Explicit(_)) {
                    derived_clocks.insert(cand_info.name.clone(), cand_info.period_ps);
                    clock_name_to_info.insert(cand_info.name.clone(), cand_info.clone());
                } else if matches!(source, Source::Generated { .. }) {
                    derived_clocks
                        .entry(cand_info.name.clone())
                        .and_modify(|p| *p = (*p).min(cand_info.period_ps))
                        .or_insert(cand_info.period_ps);
                    clock_name_to_info
                        .entry(cand_info.name.clone())
                        .and_modify(|cur| {
                            if cand_info.is_faster_than(cur) {
                                *cur = cand_info.clone();
                            }
                        })
                        .or_insert_with(|| cand_info.clone());
                }
                net_to_clock.insert(out_n, cand_info);
                worklist.push_back(out_n);
            }
        }
    }

    // Verify all explicit generated clocks were reached (catches disconnected sources & cycles).
    for (gen_name, tgt_n) in resolved_gen_clocks {
        if net_to_clock
            .get(&tgt_n)
            .is_none_or(|info| info.name != gen_name)
            && first_error.is_none()
        {
            first_error = Some(StaError::InvalidClock(format!(
                "create_generated_clock `{gen_name}` could not derive from a valid clock source (missing master clock or cycle)"
            )));
        }
    }

    ClockResolution {
        net_to_clock,
        clock_name_to_info,
        unmatched_clocks,
        derived_clocks,
        error: first_error,
    }
}

/// Resolve per-clock-net periods (ps) from SDC constraints and architecture
/// clock buffers / generated clocks (e.g. PLLs), for multi-clock placement.
pub fn resolve_clock_periods(
    arch: &dyn Arch,
    netlist: &Netlist,
    sdc: &SdcConstraints,
) -> BTreeMap<NetId, i32> {
    let idx = NameIndex::build(netlist, arch);
    let resolved = resolve_clocks_internal(arch, netlist, sdc, &idx);
    resolved
        .net_to_clock
        .into_iter()
        .map(|(nid, info)| (nid, info.period_ps))
        .collect()
}

pub(crate) fn clock_in_group(group: &BTreeSet<String>, info: &ClockInfo) -> bool {
    group.contains(&info.name) || group.contains(&info.group_name)
}

pub(crate) fn are_clocks_async(sdc: &SdcConstraints, clk_a: &ClockInfo, clk_b: &ClockInfo) -> bool {
    if clk_a.name == clk_b.name {
        return false;
    }
    for groups in &sdc.async_clock_groups {
        if groups.len() == 1 {
            let g = &groups[0];
            if clock_in_group(g, clk_a) != clock_in_group(g, clk_b) {
                return true;
            }
        } else {
            let a_in: Vec<usize> = groups
                .iter()
                .enumerate()
                .filter_map(|(i, g)| clock_in_group(g, clk_a).then_some(i))
                .collect();
            let b_in: Vec<usize> = groups
                .iter()
                .enumerate()
                .filter_map(|(i, g)| clock_in_group(g, clk_b).then_some(i))
                .collect();
            for &ga in &a_in {
                for &gb in &b_in {
                    if ga != gb {
                        return true;
                    }
                }
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaled_rational_large_period_does_not_overflow_fall_edge() {
        let p_num = u128::MAX - 1;
        let rise_num = p_num - 2;
        let (np, nd, nr, nf, _ps) =
            ClockInfo::scaled_rational(p_num, 1, rise_num, 1, 1).expect("no overflow");
        assert_eq!((np, nd, nr), (p_num, 1, rise_num));
        assert_eq!(nf, rise_num - p_num / 2);
    }
}
