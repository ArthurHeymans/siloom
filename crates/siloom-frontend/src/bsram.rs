//! Block-RAM and distributed-RAM inference from word-level
//! [`svlang::netlist::Memory`] arrays.
//!
//! [`analyze_sdp_bsrams`] recognizes synchronous 1-write-port,
//! 1..=8-synchronous-read-port memories (`depth >= 32`, fitting within a single
//! 18Kbit block) whose every `ValueKind::MemRead` feeds directly into a
//! rising-edge [`State`] (with optional clock-enable hold mux). Each inferred
//! read port becomes one generic `$siloom_sdp_ram` cell per width slice
//! (`BIT_WIDTH` 1..=8, 16, 32, or 9, 18, 36 with `IS_X9 = "1"`) in bypass mode
//! (`READ_MODE = "0"`), replacing the read register's DFFs.
//!
//! [`analyze_ram16s`] maps shallow memories to generic 16-deep
//! `$siloom_dist_ram` cells. Target packers lower both cell kinds; see
//! [`siloom_synth::generic`].

use crate::lower::mux_args;
use crate::{FrontendError, TargetCapabilities};
use rustc_hash::{FxHashMap, FxHashSet};
use svlang::BitState;
use svlang::netlist::{
    ClockSpec, Edge, MemId, Memory, NetOp, Netlist as SvNetlist, StateId, ValueId, ValueKind,
};

/// One inferred synchronous read port on a BSRAM-eligible memory.
#[derive(Debug, Clone)]
pub(crate) struct InferredReadPort {
    /// The `ValueId` of the `ValueKind::MemRead` node.
    pub mem_read_vid: ValueId,
    /// The registered output `StateId` absorbed into the BSRAM output (`Some` for
    /// registered-data reads `q <= mem[addr]`; `None` for registered-address reads
    /// `addr_q <= addr; assign q = mem[addr_q]`, where the BSRAM drives `mem_read_vid`).
    pub state_id: Option<StateId>,
    /// Read clock signal (1-bit, rising edge).
    pub rd_clk: ValueId,
    /// Optional 1-bit read enable `(signal, active_high)` extracted from a hold mux.
    pub rd_en: Option<(ValueId, bool)>,
    /// Zero-based read address `ValueId`.
    pub rd_addr: ValueId,
    /// When `true`, bitwise-invert `rd_addr` (descending-range `depth-1 - addr` for power-of-2 depth).
    pub rd_addr_invert: bool,
}

/// Write port of an inferred SDP BSRAM (absent for read-only synchronous ROMs).
#[derive(Debug, Clone, Copy)]
pub(crate) struct InferredWritePort {
    /// Write clock signal (1-bit, rising edge).
    pub wr_clk: ValueId,
    /// Write enable signal (1-bit, active high).
    pub wr_en: ValueId,
    /// Zero-based write address `ValueId`.
    pub wr_addr: ValueId,
    /// Write data `ValueId`.
    pub wr_data: ValueId,
}

/// One physical 18Kbit SDP RAM width slice covering word bits `bit_lo..bit_hi`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct InferredBsramSlice {
    pub bit_lo: u32,
    pub bit_hi: u32,
    /// Physical port width (`1, 2, 4, 8, 9, 16, 18, 32, 36`).
    pub bit_width: u32,
    /// Whether this slice uses a 9-bit-parity width (`9, 18, 36`).
    pub is_x9: bool,
    /// Left-shift applied to word address onto `ADA[13:0]` / `ADB[13:0]`.
    pub addr_shift: u32,
}

/// One generic 18Kbit SDP block RAM plan for a [`Memory`].
#[derive(Debug, Clone)]
pub(crate) struct InferredBsram {
    pub mem_id: MemId,
    pub mem_name: String,
    /// Physical width slices (1 for narrow memories, multiple for wide memories).
    pub slices: Vec<InferredBsramSlice>,
    /// Optional write port (`None` for initialized read-only synchronous ROMs).
    pub write: Option<InferredWritePort>,
    /// Synchronous read ports (each emitted as one BSRAM per width slice).
    pub reads: Vec<InferredReadPort>,
    /// Whether `sv.memories[mem_id].init` is non-empty and must be emitted via `INIT_RAM_*`.
    pub has_init: bool,
}

/// Pick the smallest 18Kb SDP RAM mode (`is_x9`, `bit_width`, `addr_shift`, `max_depth`)
/// that holds `(width, depth)` with `bit_width <= max_slice_width`.
fn select_bsram_mode(
    width: u32,
    depth: u32,
    max_slice_width: u32,
) -> Option<(bool, u32, u32, u32)> {
    const MODES: &[(bool, u32, u32, u32)] = &[
        (false, 1, 0, 16384),
        (false, 2, 1, 8192),
        (false, 4, 2, 4096),
        (false, 8, 3, 2048),
        (true, 9, 3, 2048),
        (false, 16, 4, 1024),
        (true, 18, 4, 1024),
        (false, 32, 5, 512),
        (true, 36, 5, 512),
    ];
    MODES
        .iter()
        .copied()
        .find(|&(_, bw, _, max_d)| bw <= max_slice_width && width <= bw && depth <= max_d)
}

/// Partition `(width, depth)` into one or more physical 18Kbit SDP RAM width slices.
/// When `has_init` is true, caps per-slice width to 18 bits so architectures that
/// split 36-bit init rows across halves stay uniform.
fn select_bsram_slices(width: u32, depth: u32, has_init: bool) -> Option<Vec<InferredBsramSlice>> {
    const MAX_MODES: &[(u32, u32)] = &[
        (36, 512),
        (18, 1024),
        (9, 2048),
        (4, 4096),
        (2, 8192),
        (1, 16384),
    ];
    let cap = if has_init { 18 } else { 36 };
    let max_slice_w = MAX_MODES
        .iter()
        .copied()
        .find(|&(bw, max_d)| bw <= cap && depth <= max_d)?
        .0;
    let mut slices = Vec::new();
    let mut bit_lo = 0u32;
    while bit_lo < width {
        let rem = width - bit_lo;
        let chunk = rem.min(max_slice_w);
        let (is_x9, bit_width, addr_shift, _) = select_bsram_mode(chunk, depth, max_slice_w)?;
        slices.push(InferredBsramSlice {
            bit_lo,
            bit_hi: bit_lo + chunk,
            bit_width,
            is_x9,
            addr_shift,
        });
        bit_lo += chunk;
    }
    (!slices.is_empty()).then_some(slices)
}

/// Unwrap `svlang`'s out-of-bounds don't-care mux `Mux(in_bounds, MemRead, Const(all_x))`
/// to reach the underlying `ValueKind::MemRead` node.
fn unwrap_mem_read(sv: &SvNetlist, use_count: &[usize], vid: ValueId) -> Option<ValueId> {
    match &sv.values[vid.0 as usize].kind {
        ValueKind::MemRead { .. } => Some(vid),
        ValueKind::Op {
            op: NetOp::Mux,
            args,
        } if args.len() == 3 => {
            let (t_val, f_val) = (args[1], args[2]);
            let f_is_x = matches!(
                &sv.values[f_val.0 as usize].kind,
                ValueKind::Const(cv) if (0..cv.w).all(|i| cv.bit_state(i) == svlang::BitState::X)
            );
            if f_is_x
                && use_count[t_val.0 as usize] == 1
                && matches!(sv.values[t_val.0 as usize].kind, ValueKind::MemRead { .. })
            {
                Some(t_val)
            } else {
                None
            }
        }
        _ => None,
    }
}

type ReadStateBinding = (StateId, ValueId, Option<(ValueId, bool)>);

/// Inspect `sv` and return all memories eligible for SDP 18Kbit block-RAM inference.
pub(crate) fn analyze_sdp_bsrams(sv: &SvNetlist) -> Vec<InferredBsram> {
    if sv.memories.is_empty() {
        return Vec::new();
    }

    // Count all uses of every ValueId across values, states, outputs, and memory writes.
    let mut use_count = vec![0usize; sv.values.len()];
    for v in &sv.values {
        match &v.kind {
            ValueKind::Op { args, .. } => {
                for &a in args {
                    use_count[a.0 as usize] += 1;
                }
            }
            ValueKind::MemRead { addr, .. } => {
                use_count[addr.0 as usize] += 1;
            }
            _ => {}
        }
    }
    for st in &sv.states {
        use_count[st.next.0 as usize] += 1;
        if let Some(c) = st.clock {
            use_count[c.signal.0 as usize] += 1;
        }
        if let Some(ar) = st.async_reset {
            use_count[ar.signal.0 as usize] += 1;
            use_count[ar.value.0 as usize] += 1;
        }
        if let Some(le) = st.latch_enable {
            use_count[le.0 as usize] += 1;
        }
    }
    for out in &sv.outputs {
        use_count[out.value.0 as usize] += 1;
    }
    for m in &sv.memories {
        for wp in &m.writes {
            if let Some(c) = wp.clock {
                use_count[c.signal.0 as usize] += 1;
            }
            use_count[wp.addr.0 as usize] += 1;
            use_count[wp.data.0 as usize] += 1;
            use_count[wp.enable.0 as usize] += 1;
        }
    }

    // Map each `StateId` whose `next` directly registers a `MemRead` (with optional hold mux).
    // Returns `(mem_read_vid, mem_id, rd_addr, rd_en_opt)`.
    let mut read_to_state: FxHashMap<ValueId, ReadStateBinding> = FxHashMap::default();
    for (si, st) in sv.states.iter().enumerate() {
        if st.latch_enable.is_some() || st.async_reset.is_some() {
            continue;
        }
        let Some(ClockSpec {
            signal: rd_clk,
            edge: Edge::Posedge,
        }) = st.clock
        else {
            continue;
        };
        let sid = StateId(si as u32);
        if use_count[st.next.0 as usize] != 1 {
            continue;
        }
        if let Some(mr) = unwrap_mem_read(sv, &use_count, st.next) {
            read_to_state.insert(mr, (sid, rd_clk, None));
            continue;
        }
        if let ValueKind::Op {
            op: NetOp::Mux,
            args,
        } = &sv.values[st.next.0 as usize].kind
            && args.len() == 3
        {
            let (sel, t_val, f_val) = (args[0], args[1], args[2]);
            let t_is_self =
                matches!(sv.values[t_val.0 as usize].kind, ValueKind::StateOut(s) if s == sid);
            let f_is_self =
                matches!(sv.values[f_val.0 as usize].kind, ValueKind::StateOut(s) if s == sid);
            if f_is_self
                && use_count[t_val.0 as usize] == 1
                && let Some(mr) = unwrap_mem_read(sv, &use_count, t_val)
            {
                read_to_state.insert(mr, (sid, rd_clk, Some((sel, true))));
            } else if t_is_self
                && use_count[f_val.0 as usize] == 1
                && let Some(mr) = unwrap_mem_read(sv, &use_count, f_val)
            {
                read_to_state.insert(mr, (sid, rd_clk, Some((sel, false))));
            }
        }
    }

    // Collect all `MemRead` nodes per `MemId`.
    let mut mem_reads: FxHashMap<MemId, Vec<(ValueId, ValueId)>> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if let ValueKind::MemRead { mem, addr } = v.kind {
            mem_reads
                .entry(mem)
                .or_default()
                .push((ValueId(vi as u32), addr));
        }
    }

    let mut plans = Vec::new();
    for mem in &sv.memories {
        if let Some(plan) = try_infer_one(sv, mem, &mem_reads, &read_to_state) {
            plans.push(plan);
        }
    }
    plans
}

fn cval_to_u64(cv: &svlang::CVal) -> Option<u64> {
    if cv.w > 64 {
        return None;
    }
    let mut acc = 0u64;
    for i in 0..cv.w {
        match cv.bit_state(i) {
            svlang::BitState::Zero => {}
            svlang::BitState::One => acc |= 1u64 << i,
            _ => return None,
        }
    }
    Some(acc)
}

struct RegisteredReadAddr {
    rd_clk: ValueId,
    rd_en: Option<(ValueId, bool)>,
    rd_addr: ValueId,
    rd_addr_invert: bool,
}

/// Extract registered read-address metadata if `addr_vid` is a rising-edge registered
/// read address (`always @(posedge clk) addr_q <= raw_addr; assign q = mem[addr_q];`),
/// unwrapping `Slice`/`ZeroExt`, `Sub(x, 0)`, and power-of-2 descending-range `Sub(2^k - 1, x)`.
fn extract_registered_read_addr(sv: &SvNetlist, addr_vid: ValueId) -> Option<RegisteredReadAddr> {
    let addr_w = sv.values[addr_vid.0 as usize].width;
    let mut cur = addr_vid;
    let mut rd_addr_invert = false;
    for _ in 0..8 {
        match &sv.values[cur.0 as usize].kind {
            ValueKind::StateOut(addr_sid) => {
                let st = &sv.states[addr_sid.0 as usize];
                if st.latch_enable.is_some() || st.async_reset.is_some() {
                    return None;
                }
                let ClockSpec {
                    signal: rd_clk,
                    edge: Edge::Posedge,
                } = st.clock?
                else {
                    return None;
                };
                if let ValueKind::Op {
                    op: NetOp::Mux,
                    args,
                } = &sv.values[st.next.0 as usize].kind
                    && args.len() == 3
                {
                    let (sel, t_val, f_val) = (args[0], args[1], args[2]);
                    let t_is_self = matches!(
                        sv.values[t_val.0 as usize].kind,
                        ValueKind::StateOut(s) if s == *addr_sid
                    );
                    let f_is_self = matches!(
                        sv.values[f_val.0 as usize].kind,
                        ValueKind::StateOut(s) if s == *addr_sid
                    );
                    if f_is_self {
                        return Some(RegisteredReadAddr {
                            rd_clk,
                            rd_en: Some((sel, true)),
                            rd_addr: t_val,
                            rd_addr_invert,
                        });
                    }
                    if t_is_self {
                        return Some(RegisteredReadAddr {
                            rd_clk,
                            rd_en: Some((sel, false)),
                            rd_addr: f_val,
                            rd_addr_invert,
                        });
                    }
                }
                return Some(RegisteredReadAddr {
                    rd_clk,
                    rd_en: None,
                    rd_addr: st.next,
                    rd_addr_invert,
                });
            }
            ValueKind::Op {
                op: NetOp::Slice { lo: 0, .. } | NetOp::ZeroExt { .. } | NetOp::CastFourState { .. },
                args,
            } if args.len() == 1 => {
                cur = args[0];
            }
            ValueKind::Op {
                op: NetOp::Sub,
                args,
            } if args.len() == 2 => {
                if let ValueKind::Const(cv) = &sv.values[args[1].0 as usize].kind
                    && cval_to_u64(cv) == Some(0)
                {
                    cur = args[0];
                } else if let ValueKind::Const(cv) = &sv.values[args[0].0 as usize].kind
                    && addr_w > 0
                    && addr_w <= 32
                    && let Some(k) = cval_to_u64(cv)
                    && k == (1u64 << addr_w) - 1
                {
                    rd_addr_invert = !rd_addr_invert;
                    cur = args[1];
                } else {
                    return None;
                }
            }
            _ => return None,
        }
    }
    None
}

fn try_infer_one(
    sv: &SvNetlist,
    mem: &Memory,
    mem_reads: &FxHashMap<MemId, Vec<(ValueId, ValueId)>>,
    read_to_state: &FxHashMap<ValueId, ReadStateBinding>,
) -> Option<InferredBsram> {
    // Infer BSRAM for arrays with enough storage (`>= 512` bits, `>= 4` words)
    // and at most one synchronous write port (0 writes = initialized ROM, 1 write = SDP RAM).
    let total_bits = u64::from(mem.width).saturating_mul(u64::from(mem.depth));
    if mem.depth < 4 || total_bits < 512 || mem.writes.len() > 1 {
        return None;
    }
    let has_nonzero_init = mem
        .init
        .iter()
        .any(|(_, cv)| (0..cv.w).any(|i| cv.bit_state(i) == svlang::BitState::One));
    let has_init = has_nonzero_init;
    let write = if let Some(wp) = mem.writes.first() {
        // Keep non-zero-initialized writable RAMs on the fallback path unless collision-safe;
        // all-zero initializers (e.g. Amaranth/Yosys dumps) match Gowin BSRAM power-on state.
        if has_nonzero_init {
            return None;
        }
        let ClockSpec {
            signal: wr_clk,
            edge: Edge::Posedge,
        } = wp.clock?
        else {
            return None;
        };
        Some(InferredWritePort {
            wr_clk,
            wr_en: wp.enable,
            wr_addr: wp.addr,
            wr_data: wp.data,
        })
    } else if !mem.init.is_empty() {
        None
    } else {
        return None;
    };
    let slices = select_bsram_slices(mem.width, mem.depth, has_init)?;
    let raw_reads = mem_reads.get(&mem.id)?;
    if raw_reads.is_empty() || raw_reads.len() > 8 {
        return None;
    }
    let mut reads = Vec::with_capacity(raw_reads.len());
    let mut seen_states = FxHashSet::default();
    for &(mr_vid, rd_addr) in raw_reads {
        if let Some(&(state_id, rd_clk, rd_en)) = read_to_state.get(&mr_vid) {
            if !seen_states.insert(state_id) {
                return None;
            }
            reads.push(InferredReadPort {
                mem_read_vid: mr_vid,
                state_id: Some(state_id),
                rd_clk,
                rd_en,
                rd_addr,
                rd_addr_invert: false,
            });
        } else {
            let reg = extract_registered_read_addr(sv, rd_addr)?;
            reads.push(InferredReadPort {
                mem_read_vid: mr_vid,
                state_id: None,
                rd_clk: reg.rd_clk,
                rd_en: reg.rd_en,
                rd_addr: reg.rd_addr,
                rd_addr_invert: reg.rd_addr_invert,
            });
        }
    }
    Some(InferredBsram {
        mem_id: mem.id,
        mem_name: mem.name.clone(),
        slices,
        write,
        reads,
        has_init,
    })
}

/// One asynchronous read port on an inferred `$siloom_dist_ram` distributed RAM.
#[derive(Debug, Clone, Copy)]
pub(crate) struct InferredRam16Read {
    /// The `ValueId` of the `ValueKind::MemRead` node.
    pub mem_read_vid: ValueId,
    /// Zero-based read address `ValueId` (4-bit zero-extended on `RAD[3:0]`).
    pub rd_addr: ValueId,
}

/// One `$siloom_dist_ram` distributed RAM plan for a small [`Memory`] (`depth <= 16`).
#[derive(Debug, Clone)]
pub(crate) struct InferredRam16 {
    pub mem_id: MemId,
    pub mem_name: String,
    pub width: u32,
    pub write: InferredWritePort,
    pub reads: Vec<InferredRam16Read>,
    pub has_init: bool,
}

/// Compute backward reachability from primary outputs and `extra_roots` (e.g.
/// black-box inputs) so dead `ValueKind::MemRead` nodes never allocate
/// `$siloom_dist_ram` banks.
fn reachable_values(sv: &SvNetlist, extra_roots: &[ValueId]) -> Vec<bool> {
    let mut live = vec![false; sv.values.len()];
    let mut live_state = vec![false; sv.states.len()];
    let mut live_mem = vec![false; sv.memories.len()];
    let mut q = std::collections::VecDeque::new();
    let enqueue = |vid: ValueId, live: &mut [bool], q: &mut std::collections::VecDeque<ValueId>| {
        let idx = vid.0 as usize;
        if idx < live.len() && !live[idx] {
            live[idx] = true;
            q.push_back(vid);
        }
    };
    for out in &sv.outputs {
        enqueue(out.value, &mut live, &mut q);
    }
    for &r in extra_roots {
        enqueue(r, &mut live, &mut q);
    }
    while let Some(vid) = q.pop_front() {
        match &sv.values[vid.0 as usize].kind {
            ValueKind::Op { args, .. } => {
                for &a in args {
                    enqueue(a, &mut live, &mut q);
                }
            }
            ValueKind::StateOut(sid) => {
                let si = sid.0 as usize;
                if si < live_state.len() && !live_state[si] {
                    live_state[si] = true;
                    let st = &sv.states[si];
                    enqueue(st.next, &mut live, &mut q);
                    if let Some(clk) = st.clock {
                        enqueue(clk.signal, &mut live, &mut q);
                    }
                    if let Some(ar) = &st.async_reset {
                        enqueue(ar.signal, &mut live, &mut q);
                    }
                }
            }
            ValueKind::MemRead { mem, addr } => {
                enqueue(*addr, &mut live, &mut q);
                let mi = mem.0 as usize;
                if mi < live_mem.len() && !live_mem[mi] {
                    live_mem[mi] = true;
                    for wp in &sv.memories[mi].writes {
                        if let Some(clk) = wp.clock {
                            enqueue(clk.signal, &mut live, &mut q);
                        }
                        enqueue(wp.enable, &mut live, &mut q);
                        enqueue(wp.addr, &mut live, &mut q);
                        enqueue(wp.data, &mut live, &mut q);
                    }
                }
            }
            ValueKind::Input(_)
            | ValueKind::Const(_)
            | ValueKind::Undriven(_)
            | ValueKind::Sampled(_) => {}
        }
    }
    live
}

/// Infer `$siloom_dist_ram` distributed RAMs from shallow memories
/// (`4 <= depth <= 16`, `1 <= width <= 256`, `width * depth >= 32`, 1 rising-edge
/// write port, `1..=4` live read ports). Memories already claimed are skipped via
/// `excluded`.
pub(crate) fn analyze_ram16s(
    sv: &SvNetlist,
    excluded: &FxHashSet<MemId>,
    extra_roots: &[ValueId],
) -> Vec<InferredRam16> {
    let live = reachable_values(sv, extra_roots);
    let mut mem_reads: FxHashMap<MemId, Vec<InferredRam16Read>> = FxHashMap::default();
    for (vi, v) in sv.values.iter().enumerate() {
        if live[vi]
            && let ValueKind::MemRead { mem, addr } = v.kind
        {
            mem_reads.entry(mem).or_default().push(InferredRam16Read {
                mem_read_vid: ValueId(vi as u32),
                rd_addr: addr,
            });
        }
    }

    let mut plans = Vec::new();
    for mem in &sv.memories {
        if excluded.contains(&mem.id) {
            continue;
        }
        let total_bits = u64::from(mem.width).saturating_mul(u64::from(mem.depth));
        if !(4..=16).contains(&mem.depth)
            || !(1..=256).contains(&mem.width)
            || total_bits < 32
            || mem.writes.len() != 1
        {
            continue;
        }
        let wp = &mem.writes[0];
        let Some(ClockSpec {
            signal: wr_clk,
            edge: Edge::Posedge,
        }) = wp.clock
        else {
            continue;
        };
        let Some(reads) = mem_reads.get(&mem.id) else {
            continue;
        };
        if reads.is_empty() || reads.len() > 4 {
            continue;
        }
        // Cap total distributed RAM tiles (`ceil(width / 4) * reads`) so very wide
        // multi-read shallow memories stay on BSRAM instead of consuming excessive CFUs.
        const MAX_RAM16_TILES: u32 = 32;
        if mem.width.div_ceil(4).saturating_mul(reads.len() as u32) > MAX_RAM16_TILES {
            continue;
        }
        plans.push(InferredRam16 {
            mem_id: mem.id,
            mem_name: mem.name.clone(),
            width: mem.width,
            write: InferredWritePort {
                wr_clk,
                wr_en: wp.enable,
                wr_addr: wp.addr,
                wr_data: wp.data,
            },
            reads: reads.clone(),
            has_init: !mem.init.is_empty(),
        });
    }
    plans
}

/// How every memory of a netlist maps to RAM primitives.
pub(crate) struct Memories {
    pub block: Vec<InferredBsram>,
    pub dist: Vec<InferredRam16>,
    /// Registers that the output register of a block RAM replaces.
    pub states: FxHashSet<StateId>,
    /// Every `MemRead` that a block RAM performs.
    pub block_reads: FxHashSet<ValueId>,
    /// The `block_reads` that logic reads directly, because the block RAM
    /// registers the address rather than the data.
    addr_registered: FxHashSet<ValueId>,
}

impl Memories {
    /// Assign shallow writable memories to distributed RAM, which leaves block
    /// RAM for deeper ones. Fails if a memory fits neither.
    pub(crate) fn infer(
        sv: &SvNetlist,
        target: TargetCapabilities,
        extra_roots: &[ValueId],
    ) -> Result<Self, FrontendError> {
        let mut dist = Vec::new();
        if target.infer_ram16 && !sv.memories.is_empty() {
            dist = analyze_ram16s(sv, &FxHashSet::default(), extra_roots);
        }
        let mut inferred: FxHashSet<MemId> = dist.iter().map(|p| p.mem_id).collect();
        let mut block = Vec::new();
        if target.infer_block_ram {
            block = analyze_sdp_bsrams(sv);
            block.retain(|p| !inferred.contains(&p.mem_id));
        }
        inferred.extend(block.iter().map(|p| p.mem_id));
        if let Some(unhandled) = sv.memories.iter().find(|m| !inferred.contains(&m.id)) {
            return Err(FrontendError::Unsupported(format!(
                "unblasted memory array `{}` ({}x{}) is not yet supported in bit-blasting",
                unhandled.name, unhandled.depth, unhandled.width
            )));
        }
        let reads = || block.iter().flat_map(|plan| &plan.reads);
        Ok(Self {
            states: reads().filter_map(|r| r.state_id).collect(),
            block_reads: reads().map(|r| r.mem_read_vid).collect(),
            addr_registered: reads()
                .filter(|r| r.state_id.is_none())
                .map(|r| r.mem_read_vid)
                .collect(),
            block,
            dist,
        })
    }

    /// The block RAM read that `v` passes through, if `v` is a mux that only
    /// replaces it with X, as for an address out of range.
    pub(crate) fn masked_read(&self, sv: &SvNetlist, v: ValueId) -> Option<ValueId> {
        let [_, read, other] = mux_args(sv, v)?;
        let is_x = matches!(
            &sv.values[other.0 as usize].kind,
            ValueKind::Const(cv) if (0..cv.w).all(|i| cv.bit_state(i) == BitState::X)
        );
        (is_x && self.addr_registered.contains(&read)).then_some(read)
    }
}
