//! Cells of the inferred block and distributed RAMs.

use super::{Leaves, ValueBits};
use crate::FrontendError;
use crate::blaster::{Blaster, ONE, ZERO};
use crate::bsram::{InferredBsramSlice, Memories};
use rustc_hash::FxHashMap;
use siloom_ir::{PortDir, Signal};
use std::collections::BTreeMap;
use std::ops::Range;
use svlang::BitState;
use svlang::netlist::{Memory, Netlist as SvNetlist, ValueId};

/// Add the nets of every read port that logic reads directly. A block RAM that
/// absorbs the register of a read drives that register's nets instead.
pub(super) fn add_output_nets(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    memories: &Memories,
) -> FxHashMap<ValueId, Vec<Signal>> {
    let mut nets = FxHashMap::default();
    let mut add = |read: ValueId, prefix: String| {
        let bits = (0..sv.values[read.0 as usize].width)
            .map(|bit| Signal::Net(b.nl.add_net(format!("{prefix}[{bit}]"))))
            .collect();
        nets.insert(read, bits);
    };
    for plan in &memories.block {
        for (ri, rp) in plan.reads.iter().enumerate() {
            if rp.state_id.is_none() {
                let (name, id) = (&plan.mem_name, plan.mem_id.0);
                add(rp.mem_read_vid, format!("{name}$m{id}$bsram_r{ri}_do"));
            }
        }
    }
    for plan in &memories.dist {
        for (ri, rp) in plan.reads.iter().enumerate() {
            let (name, id) = (&plan.mem_name, plan.mem_id.0);
            add(rp.mem_read_vid, format!("{name}$m{id}$ram16_r{ri}_do"));
        }
    }
    nets
}

pub(super) fn emit(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    memories: &Memories,
    leaves: &Leaves,
    bits: &ValueBits,
) -> Result<(), FrontendError> {
    emit_block_rams(b, sv, memories, leaves, bits)?;
    emit_dist_rams(b, sv, memories, leaves, bits)
}

/// One generic simple dual-port block RAM per read port and width slice.
fn emit_block_rams(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    memories: &Memories,
    leaves: &Leaves,
    bits: &ValueBits,
) -> Result<(), FrontendError> {
    for plan in &memories.block {
        let mem = &sv.memories[plan.mem_id.0 as usize];
        let write_sigs = plan.write.map(|wp| {
            let wr_clk = bits[wp.wr_clk][0];
            b.mark_clock(wr_clk);
            (
                wr_clk,
                bits[wp.wr_en][0],
                &bits[wp.wr_addr],
                &bits[wp.wr_data],
            )
        });
        for (ri, rp) in plan.reads.iter().enumerate() {
            let rd_clk = bits[rp.rd_clk][0];
            b.mark_clock(rd_clk);
            let rd_en = match rp.rd_en {
                None => ONE,
                Some((s, true)) => bits[s][0],
                Some((s, false)) => b.not1(bits[s][0])?,
            };
            let rd_addr_raw = &bits[rp.rd_addr];
            let rd_addr_inv: Vec<Signal> = if rp.rd_addr_invert {
                let mut inv = Vec::with_capacity(rd_addr_raw.len());
                for &sig in rd_addr_raw {
                    inv.push(b.not1(sig)?);
                }
                inv
            } else {
                Vec::new()
            };
            let rd_addr = if rp.rd_addr_invert {
                &rd_addr_inv
            } else {
                rd_addr_raw
            };
            let q_bits = match rp.state_id {
                Some(sid) => &leaves.states[sid.0 as usize],
                None => &leaves.cell_outputs[&rp.mem_read_vid],
            };

            for (si, slice) in plan.slices.iter().enumerate() {
                let cname = match (plan.reads.len() == 1, plan.slices.len() == 1) {
                    (true, true) => format!("{}$m{}$bsram", plan.mem_name, plan.mem_id.0),
                    (true, false) => format!("{}$m{}$bsram_s{si}", plan.mem_name, plan.mem_id.0),
                    (false, true) => format!("{}$m{}$bsram_{ri}", plan.mem_name, plan.mem_id.0),
                    (false, false) => {
                        format!("{}$m{}$bsram_{ri}_s{si}", plan.mem_name, plan.mem_id.0)
                    }
                };
                let cid = b.nl.add_cell(cname, siloom_synth::generic::GENERIC_SDP_RAM);
                {
                    let params = &mut b.nl.cells[cid].params;
                    params.insert("BIT_WIDTH".into(), slice.bit_width.to_string());
                    params.insert("IS_X9".into(), if slice.is_x9 { "1" } else { "0" }.into());
                    params.insert("READ_MODE".into(), "0".into());
                    if plan.has_init {
                        params.extend(block_init_params(mem, slice));
                    }
                }

                // Port A (write; tied disabled for read-only ROMs)
                let (wr_clk, wr_en, wr_addr_opt, wr_data_opt) = match write_sigs {
                    Some((c, e, a, d)) => (c, e, Some(a), Some(d)),
                    None => (rd_clk, ZERO, None, None),
                };
                b.connect(cid, "CLKA", PortDir::Input, wr_clk)?;
                b.connect(cid, "CEA", PortDir::Input, wr_en)?;
                b.connect(cid, "RESETA", PortDir::Input, ZERO)?;
                for k in 0..3 {
                    b.connect(cid, &format!("BLKSELA[{k}]"), PortDir::Input, ZERO)?;
                }
                for bit_idx in 0..14u32 {
                    let sig = if (slice.bit_width == 16 || slice.bit_width == 18) && bit_idx < 2
                        || (slice.bit_width == 32 || slice.bit_width == 36) && bit_idx < 4
                    {
                        ONE
                    } else if let Some(wr_addr) = wr_addr_opt
                        && bit_idx >= slice.addr_shift
                        && ((bit_idx - slice.addr_shift) as usize) < wr_addr.len()
                    {
                        wr_addr[(bit_idx - slice.addr_shift) as usize]
                    } else {
                        ZERO
                    };
                    b.connect(cid, &format!("ADA[{bit_idx}]"), PortDir::Input, sig)?;
                }
                for i in 0..slice.bit_width as usize {
                    let word_bit = slice.bit_lo as usize + i;
                    let sig = if word_bit < slice.bit_hi as usize {
                        wr_data_opt
                            .and_then(|wd| wd.get(word_bit).copied())
                            .unwrap_or(ZERO)
                    } else {
                        ZERO
                    };
                    b.connect(cid, &format!("DI[{i}]"), PortDir::Input, sig)?;
                }

                // Port B (read)
                b.connect(cid, "CLKB", PortDir::Input, rd_clk)?;
                b.connect(cid, "CEB", PortDir::Input, rd_en)?;
                b.connect(cid, "RESETB", PortDir::Input, ZERO)?;
                b.connect(cid, "OCE", PortDir::Input, ONE)?;
                for k in 0..3 {
                    b.connect(cid, &format!("BLKSELB[{k}]"), PortDir::Input, ZERO)?;
                }
                for bit_idx in 0..14u32 {
                    let sig = if bit_idx >= slice.addr_shift
                        && ((bit_idx - slice.addr_shift) as usize) < rd_addr.len()
                    {
                        rd_addr[(bit_idx - slice.addr_shift) as usize]
                    } else {
                        ZERO
                    };
                    b.connect(cid, &format!("ADB[{bit_idx}]"), PortDir::Input, sig)?;
                }
                for i in 0..(slice.bit_hi - slice.bit_lo) as usize {
                    if let Some(&q_sig) = q_bits.get(slice.bit_lo as usize + i) {
                        b.connect(cid, &format!("DO[{i}]"), PortDir::Output, q_sig)?;
                    }
                }
            }
        }
    }
    Ok(())
}

/// `INIT_RAM_*` rows of one width slice of `mem`.
fn block_init_params(
    mem: &Memory,
    slice: &InferredBsramSlice,
) -> impl Iterator<Item = (String, String)> + use<> {
    let row_width: usize = if slice.is_x9 { 288 } else { 256 };
    let mut rows: BTreeMap<usize, Vec<u8>> = BTreeMap::new();
    for &(word, ref value) in &mem.init {
        let word_start = word as usize * slice.bit_width as usize;
        for (i, bit) in (slice.bit_lo..slice.bit_hi).enumerate() {
            if bit < value.w && value.bit_state(bit) == BitState::One {
                let (row, column) = ((word_start + i) / row_width, (word_start + i) % row_width);
                if row < 64 {
                    let bits = rows.entry(row).or_insert_with(|| vec![b'0'; row_width]);
                    bits[row_width - 1 - column] = b'1';
                }
            }
        }
    }
    // Apycula skips all block RAM contents unless there is an `INIT_RAM_00`.
    if !rows.is_empty() {
        rows.entry(0).or_insert_with(|| vec![b'0'; row_width]);
    }
    rows.into_iter().map(|(row, bits)| {
        let bits = bits.into_iter().map(char::from).collect();
        (format!("INIT_RAM_{row:02X}"), bits)
    })
}

/// One generic 16-deep distributed RAM per read port and 4 bits of width.
fn emit_dist_rams(
    b: &mut Blaster<'_>,
    sv: &SvNetlist,
    memories: &Memories,
    leaves: &Leaves,
    bits: &ValueBits,
) -> Result<(), FrontendError> {
    for plan in &memories.dist {
        let mem = &sv.memories[plan.mem_id.0 as usize];
        let wr_clk = bits[plan.write.wr_clk][0];
        b.mark_clock(wr_clk);
        let wr_en = bits[plan.write.wr_en][0];
        let wr_addr = &bits[plan.write.wr_addr];
        let wr_data = &bits[plan.write.wr_data];
        let num_slices = plan.width.div_ceil(4) as usize;

        for (ri, rp) in plan.reads.iter().enumerate() {
            let rd_addr = &bits[rp.rd_addr];
            let do_bits = &leaves.cell_outputs[&rp.mem_read_vid];

            for si in 0..num_slices {
                let bit_lo = (si * 4) as u32;
                let bit_hi = ((si + 1) * 4).min(plan.width as usize) as u32;
                let cname = match (plan.reads.len() == 1, num_slices == 1) {
                    (true, true) => format!("{}$m{}$ram16", plan.mem_name, plan.mem_id.0),
                    (true, false) => format!("{}$m{}$ram16_s{si}", plan.mem_name, plan.mem_id.0),
                    (false, true) => format!("{}$m{}$ram16_r{ri}", plan.mem_name, plan.mem_id.0),
                    (false, false) => {
                        format!("{}$m{}$ram16_r{ri}_s{si}", plan.mem_name, plan.mem_id.0)
                    }
                };
                let cid =
                    b.nl.add_cell(cname, siloom_synth::generic::GENERIC_DIST_RAM);
                {
                    let params = &mut b.nl.cells[cid].params;
                    let init = plan.has_init.then_some(mem);
                    params.extend(dist_init_params(init, bit_lo..bit_hi));
                }
                b.connect(cid, "CLK", PortDir::Input, wr_clk)?;
                b.connect(cid, "WRE", PortDir::Input, wr_en)?;
                for k in 0..4usize {
                    let wa = wr_addr.get(k).copied().unwrap_or(ZERO);
                    let ra = rd_addr.get(k).copied().unwrap_or(ZERO);
                    b.connect(cid, &format!("WAD[{k}]"), PortDir::Input, wa)?;
                    b.connect(cid, &format!("RAD[{k}]"), PortDir::Input, ra)?;
                }
                for k in 0..4usize {
                    let word_bit = bit_lo as usize + k;
                    let di = if word_bit < bit_hi as usize {
                        wr_data.get(word_bit).copied().unwrap_or(ZERO)
                    } else {
                        ZERO
                    };
                    b.connect(cid, &format!("DI[{k}]"), PortDir::Input, di)?;
                    if let Some(&do_sig) = do_bits.get(word_bit) {
                        b.connect(cid, &format!("DO[{k}]"), PortDir::Output, do_sig)?;
                    }
                }
            }
        }
    }
    Ok(())
}

/// `INIT_0` to `INIT_3`, one per data bit in `word_bits`: all zero without `mem`.
fn dist_init_params(
    mem: Option<&Memory>,
    word_bits: Range<u32>,
) -> impl Iterator<Item = (String, String)> {
    let mut rows = [[b'0'; 16]; 4];
    for &(word, ref value) in mem.into_iter().flat_map(|m| &m.init) {
        if word >= 16 {
            continue;
        }
        for (row, bit) in rows.iter_mut().zip(word_bits.clone()) {
            if bit < value.w && value.bit_state(bit) == BitState::One {
                // `gowin_pack` reads `INIT_{i}` MSB-first (`init[::-1]`),
                // so address `word` sits at index `15 - word`.
                row[15 - word as usize] = b'1';
            }
        }
    }
    rows.into_iter().enumerate().map(|(i, row)| {
        let row = row.iter().map(|&bit| char::from(bit)).collect();
        (format!("INIT_{i}"), row)
    })
}
