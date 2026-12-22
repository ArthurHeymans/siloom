//! Flip-flops with the reset and enable that the target offers.

use super::{Leaves, Plan, Source, ValueBits, symbol_range};
use crate::blaster::{Blaster, FlattenedBitDff, ONE, ZERO, flatten_next_state_mux_tree};
use crate::{FrontendError, dff_opt};
use rustc_hash::FxHashMap;
use siloom_ir::{ConstBit, PortDir, Signal};
use siloom_synth::generic::{DffReset, GenericDff};
use svlang::BitState;
use svlang::netlist::{Edge, State, StateId};

/// The plain posedge flop comes from the target's `TechLibrary`.
const PLAIN: GenericDff = GenericDff {
    negedge: false,
    enable: false,
    reset: DffReset::None,
};

/// Add the Q nets of every live state, or fail for one that the target has no
/// flip-flop for.
pub(super) fn add_output_nets(
    b: &mut Blaster<'_>,
    src: Source<'_>,
    plan: &Plan,
) -> Result<Vec<Vec<Signal>>, FrontendError> {
    let Source {
        sv, design, opts, ..
    } = src;
    let mut nets = Vec::with_capacity(sv.states.len());
    for (st, &live) in sv.states.iter().zip(&plan.usage.live_states) {
        if !live {
            nets.push(Vec::new());
            continue;
        }
        check_supported(st, opts.target.extended_dffs)?;
        let width = st.width as usize;
        // A whole register (`top.q`, not a slice `top.q[3:0]`) names its bits by its range.
        let range = symbol_range(design, design.symbol_by_path(&st.name))?;
        let bit = |i| Signal::Net(b.nl.add_net(range.bit_name(&st.name, width, i)));
        nets.push((0..width).map(bit).collect());
    }
    Ok(nets)
}

fn check_supported(st: &State, extended_dffs: bool) -> Result<(), FrontendError> {
    let name = &st.name;
    let problem = if st.latch_enable.is_some() {
        format!("level-sensitive latch `{name}` is not supported")
    } else if st.async_reset.is_some() && !extended_dffs {
        format!("asynchronous reset on `{name}` is not yet supported in generic lowering")
    } else {
        match st.clock {
            None => format!("state `{name}` has no clock"),
            Some(clk) if clk.edge != Edge::Posedge && !extended_dffs => {
                format!("negedge clock on `{name}` is not yet supported in generic lowering")
            }
            Some(_) => return Ok(()),
        }
    };
    Err(FrontendError::Unsupported(problem))
}

pub(super) fn emit(
    b: &mut Blaster<'_>,
    src: Source<'_>,
    plan: &Plan,
    leaves: &Leaves,
    bits: &ValueBits,
) -> Result<(), FrontendError> {
    for &state in &plan.usage.registers {
        emit_register(b, src, plan, state, &leaves.states[state.0 as usize], bits)?;
    }
    Ok(())
}

/// Enable terms `(signal, active_high)` that all have to hold.
type EnableTerms = Vec<(Signal, bool)>;

fn emit_register(
    b: &mut Blaster<'_>,
    src: Source<'_>,
    plan: &Plan,
    state: StateId,
    q_bits: &[Signal],
    bits: &ValueBits,
) -> Result<(), FrontendError> {
    let sv = src.sv;
    let extended_dffs = src.opts.target.extended_dffs;
    let st = &sv.states[state.0 as usize];
    let ctrl = &plan.controls[state.0 as usize];
    let clk_spec = st.clock.expect("checked with the Q nets");
    let (clk, negedge) = dff_opt::unwrap_clock_spec(sv, clk_spec, extended_dffs);
    let clk = bits[clk][0];
    b.mark_clock(clk);
    let next_bits = &bits[ctrl.data];

    let terms = ctrl.ce_terms.iter().map(|&(v, high)| (bits[v][0], high));
    let word_enable = and_enables(b, None, terms)?;
    let word_enable_net = enable_net(b, word_enable)?;
    let async_reset = match st.async_reset {
        Some(ar) => {
            let reset = active_high(b, bits[ar.signal][0], ar.active_high)?;
            Some((Signal::Net(b.ensure_net(reset)?), &bits[ar.value]))
        }
        None => None,
    };
    let sync_reset = match &ctrl.sync_rst {
        Some((reset, high, value)) => match active_high(b, bits[*reset][0], *high)? {
            ZERO => None,
            reset => Some((Signal::Net(b.ensure_net(reset)?), value)),
        },
        None => None,
    };

    // Flatten single-use (and wide DAG) next-state mux trees into mutually
    // exclusive `(path_cond, leaf)` arms so nested hold branches become
    // native CE, shared clear arms become native sync RESET (when LSR is
    // free), and sibling-hold selects are pruned from `D` conditions.
    let flat = if extended_dffs {
        let allow_sync_reset = async_reset.is_none() && sync_reset.is_none();
        flatten_next_state_mux_tree(
            b,
            sv,
            ctrl.data,
            q_bits,
            &bits.0,
            &plan.usage.uses,
            allow_sync_reset,
        )?
    } else {
        None
    };
    let holds = if extended_dffs {
        peel_holds(b, next_bits, q_bits, flat.as_deref())
    } else {
        Vec::new()
    };
    let mut lanes: FxHashMap<&EnableTerms, usize> = FxHashMap::default();
    for (_, terms) in holds.iter().filter(|(_, terms)| !terms.is_empty()) {
        *lanes.entry(terms).or_default() += 1;
    }
    let mut lane_enables: FxHashMap<&EnableTerms, Option<Signal>> = FxHashMap::default();

    for (i, &q) in q_bits.iter().enumerate() {
        let mut d = next_bits[i];
        let mut enable = word_enable_net;
        let mut bit_reset = sync_reset.map(|(reset, value)| {
            let kind = match value.bit_state(i as u32) {
                BitState::One => DffReset::SyncSet,
                _ => DffReset::SyncReset,
            };
            (kind, reset)
        });
        if let Some((data, terms)) = holds.get(i).filter(|(_, terms)| !terms.is_empty()) {
            // Without an existing CE, peeling always saves a feedback LUT.
            // With an existing CE, composing saves a LUT per further bit that
            // shares the same lane enable chain.
            if word_enable_net.is_none() || lanes[terms] >= 2 {
                d = *data;
                enable = match lane_enables.get(terms) {
                    Some(&enable) => enable,
                    None => {
                        let lane = and_enables(b, word_enable, terms.iter().copied())?;
                        let lane = enable_net(b, lane)?;
                        lane_enables.insert(terms, lane);
                        lane
                    }
                };
            }
        } else if let Some(flat) = &flat {
            d = flat[i].d;
            let with_flat = and_enables(b, word_enable, flat[i].ce.map(|ce| (ce, true)))?;
            enable = enable_net(b, with_flat)?;
            if let Some(reset) = flat[i].sync_rst {
                // Only without a word-level reset. On targets with extended
                // flip-flops a synchronous reset overrides the enable.
                let reset = match word_enable {
                    Some(word_enable) => b.and2(word_enable, reset)?,
                    None => reset,
                };
                if reset != ZERO {
                    debug_assert!(bit_reset.is_none());
                    let reset = Signal::Net(b.ensure_net(reset)?);
                    bit_reset = Some((DffReset::SyncReset, reset));
                }
            }
        }
        if let Some((reset, value)) = async_reset {
            let kind = match value[i] {
                ONE => DffReset::AsyncPreset,
                Signal::Const(_) => DffReset::AsyncClear,
                Signal::Net(_) => {
                    return Err(FrontendError::Unsupported(format!(
                        "non-constant asynchronous reset value on `{}`[{i}]",
                        st.name
                    )));
                }
            };
            bit_reset = Some((kind, reset));
        }

        let name = match st.width {
            1 => format!("{}$dff", st.name),
            _ => format!("{}_{i}$dff", st.name),
        };
        let dff = GenericDff {
            negedge,
            enable: enable.is_some(),
            reset: bit_reset.map_or(DffReset::None, |(kind, _)| kind),
        };
        if dff == PLAIN {
            b.emit_dff(&name, clk, d, q)?;
            continue;
        }
        let cell = b.nl.add_cell(&name, dff.kind());
        let d = Signal::Net(b.ensure_net(d)?);
        b.connect(cell, "CLK", PortDir::Input, clk)?;
        b.connect(cell, "D", PortDir::Input, d)?;
        if let Some((kind, reset)) = bit_reset {
            let port = kind.port().expect("reset kind has a port");
            b.connect(cell, port, PortDir::Input, reset)?;
        }
        if let Some(enable) = enable {
            b.connect(cell, "CE", PortDir::Input, enable)?;
        }
        b.connect(cell, "Q", PortDir::Output, q)?;
    }
    Ok(())
}

/// Find the bits whose D still holds Q through a mux or AND-OR LUT, such as
/// indexed partial writes, and return their data and enable terms. Bits that
/// already have a control from `flat` have no terms.
fn peel_holds(
    b: &Blaster<'_>,
    next_bits: &[Signal],
    q_bits: &[Signal],
    flat: Option<&[FlattenedBitDff]>,
) -> Vec<(Signal, EnableTerms)> {
    let peel = |(i, &q): (usize, &Signal)| {
        let mut terms = EnableTerms::new();
        let mut d = next_bits[i];
        if let Some(flat) = flat.map(|flat| flat[i]) {
            d = flat.d;
            if flat.ce.is_some() || flat.sync_rst.is_some() {
                return (d, terms);
            }
        }
        while terms.len() < 4
            && let Some((data, enable, high)) = b.try_peel_lut_ce_raw(d, q)
        {
            terms.push((enable, high));
            d = data;
        }
        (d, terms)
    };
    q_bits.iter().enumerate().map(peel).collect()
}

fn active_high(b: &mut Blaster<'_>, signal: Signal, high: bool) -> Result<Signal, FrontendError> {
    if high { Ok(signal) } else { b.not1(signal) }
}

/// AND `terms` onto `enable`, where `None` is always enabled.
fn and_enables(
    b: &mut Blaster<'_>,
    mut enable: Option<Signal>,
    terms: impl IntoIterator<Item = (Signal, bool)>,
) -> Result<Option<Signal>, FrontendError> {
    for (signal, high) in terms {
        enable = match (enable, active_high(b, signal, high)?) {
            (enable, ONE) => enable,
            (_, ZERO) | (Some(ZERO), _) => Some(ZERO),
            (None, term) => Some(term),
            (Some(enable), term) => Some(b.and2(enable, term)?),
        };
    }
    Ok(enable)
}

/// Net for a CE pin, or `None` if the flip-flop needs none.
fn enable_net(
    b: &mut Blaster<'_>,
    enable: Option<Signal>,
) -> Result<Option<Signal>, FrontendError> {
    match enable {
        None | Some(Signal::Const(ConstBit::One)) => Ok(None),
        Some(enable) => Ok(Some(Signal::Net(b.ensure_net(enable)?))),
    }
}
