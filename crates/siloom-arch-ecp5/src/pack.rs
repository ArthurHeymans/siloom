//! Lattice ECP5 packer (`LUT1..4`/`TRELLIS_COMB`, `DFF*`/`TRELLIS_FF`,
//! `CCU2C` carry chains, `TRELLIS_IO`, `DCCA`, `DP16KD`, `MULT18X18D`, `EHXPLLL`).

use crate::device::Ecp5Db;
use crate::lpf::{Ecp5Lpf, io_type_vccio_mv};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{CellId, ConstBit, NetId, Netlist, PortDir, Signal};
use siloom_pack::{PackError, Packer};
use siloom_physdb::{BelId, DeviceView, PackedDesign, RelativeCluster};
use std::collections::BTreeMap;

/// Parse a 16-bit LUT `INIT` parameter from binary (`"0101..."`) or hex (`"0x..."`).
pub(crate) fn parse_lut_init(s: &str, name: &str) -> Result<u16, PackError> {
    let trimmed = s.trim();
    if let Some(hex) = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
    {
        if hex.is_empty() || hex.len() > 4 {
            return Err(PackError::Failed(format!(
                "parameter `{name}` hex value `{trimmed}` has invalid width (expected 1..=4 hex digits)"
            )));
        }
        return u16::from_str_radix(hex, 16).map_err(|_| {
            PackError::Failed(format!(
                "parameter `{name}` contains invalid hex in `{trimmed}`"
            ))
        });
    }
    if trimmed.is_empty() || trimmed.len() > 16 {
        return Err(PackError::Failed(format!(
            "parameter `{name}` value `{trimmed}` has invalid width (expected 1..=16 binary bits or 0x hex)"
        )));
    }
    let mut val = 0u16;
    for ch in trimmed.chars() {
        val <<= 1;
        match ch {
            '0' => {}
            '1' => val |= 1,
            other => {
                return Err(PackError::Failed(format!(
                    "parameter `{name}` contains non-binary char `{other}` in `{trimmed}`"
                )));
            }
        }
    }
    Ok(val)
}

/// Fold a known constant bit (`0` or `1`) on LUT4 input `input_idx` (`0..=3`,
/// where `0 = A/I0` is the LSB of the truth table address) directly into `lut_init`.
pub fn fold_lut4_const(mut lut_init: u16, input_idx: usize, val: bool) -> u16 {
    let mask = 1usize << input_idx;
    for idx in 0..16usize {
        let bit_set = (idx & mask) != 0;
        if bit_set != val {
            let src_idx = if val { idx | mask } else { idx & !mask };
            let src_bit = (lut_init >> src_idx) & 1;
            if src_bit != 0 {
                lut_init |= 1u16 << idx;
            } else {
                lut_init &= !(1u16 << idx);
            }
        }
    }
    lut_init
}

/// Expand a narrow LUT (`LUT1`/`LUT2`/`LUT3`) truth table across unused upper
/// input dimensions so tied-high unused inputs (`C`/`D`) never select zero-padded quadrants.
fn expand_narrow_lut_init(kind: &str, raw_init: u16, cell_name: &str) -> Result<u16, PackError> {
    match kind {
        "LUT1" => {
            if raw_init > 0x3 {
                return Err(PackError::Failed(format!(
                    "LUT1 `{cell_name}` INIT 0x{raw_init:x} exceeds 2-bit width"
                )));
            }
            let v = raw_init & 0x3;
            Ok(v | (v << 2) | (v << 4) | (v << 6) | (v << 8) | (v << 10) | (v << 12) | (v << 14))
        }
        "LUT2" => {
            if raw_init > 0xF {
                return Err(PackError::Failed(format!(
                    "LUT2 `{cell_name}` INIT 0x{raw_init:x} exceeds 4-bit width"
                )));
            }
            let v = raw_init & 0xF;
            Ok(v | (v << 4) | (v << 8) | (v << 12))
        }
        "LUT3" => {
            if raw_init > 0xFF {
                return Err(PackError::Failed(format!(
                    "LUT3 `{cell_name}` INIT 0x{raw_init:x} exceeds 8-bit width"
                )));
            }
            let v = raw_init & 0xFF;
            Ok(v | (v << 8))
        }
        _ => Ok(raw_init),
    }
}

struct GenericDffSpec {
    has_en: bool,
    has_sr: bool,
    set_noreset: bool,
    async_sr: bool,
    neg_clk: bool,
}

fn classify_generic_dff(kind: &str) -> Option<GenericDffSpec> {
    let (base, neg_clk) = if let Some(rest) = kind.strip_prefix("DFFN") {
        (rest, true)
    } else {
        let rest = kind.strip_prefix("DFF")?;
        (rest, false)
    };
    // Synchronous reset/set: R, S, RE, SE, ER, ES, SR, SS, ESR, ESS (matches Siloom frontend).
    // Asynchronous clear/preset: C, P, CE, PE, EC, EP.
    let spec = match base {
        "" => (false, false, false, false),
        "E" => (true, false, false, false),
        "R" | "SR" => (false, true, false, false),
        "S" | "SS" => (false, true, true, false),
        "RE" | "ER" | "ESR" => (true, true, false, false),
        "SE" | "ES" | "ESS" => (true, true, true, false),
        "C" => (false, true, false, true),
        "P" => (false, true, true, true),
        "CE" | "EC" => (true, true, false, true),
        "PE" | "EP" => (true, true, true, true),
        _ => return None,
    };
    Some(GenericDffSpec {
        has_en: spec.0,
        has_sr: spec.1,
        set_noreset: spec.2,
        async_sr: spec.3,
        neg_clk,
    })
}

fn cell_port_signal(netlist: &Netlist, cell: &siloom_ir::Cell, port_name: &str) -> Option<Signal> {
    cell.ports
        .iter()
        .find(|p| netlist.interner.resolve(p.port) == port_name)
        .map(|p| p.signal)
}

fn validate_enum(
    cell_name: &str,
    param: &str,
    val: &str,
    allowed: &[&str],
) -> Result<(), PackError> {
    if !allowed.contains(&val) {
        return Err(PackError::Failed(format!(
            "cell `{cell_name}` has unsupported parameter {param}=`{val}` (allowed: {allowed:?})"
        )));
    }
    Ok(())
}

/// Lattice ECP5 packer:
/// - Lowers `LUT1..4` / `TRELLIS_COMB` with constant folding into `TRELLIS_COMB`.
/// - Lowers `DFF*` / `TRELLIS_FF` and pairs compatible LUT/CCU2C -> FF via `DI` (`SD=0`)
///   or standalone via `M` (`SD=1`).
/// - Clusters `CCU2C` carry chains horizontally along `carry_step` with cycle/fork handling.
/// - Locks `TRELLIS_IO` / `IBUF` / `OBUF` / `IOBUF` from `.lpf` and checks bank VCCIO.
/// - Validates and passes through `DCCA`, `DP16KD`, `MULT18X18D`, and `EHXPLLL`.
pub struct Ecp5Packer<'a> {
    pub device: &'a dyn Ecp5Db,
    pub lpf: &'a Ecp5Lpf,
}

impl Packer for Ecp5Packer<'_> {
    fn family(&self) -> &str {
        "ecp5"
    }

    fn pack(&self, netlist: &Netlist, _db: &dyn DeviceView) -> Result<PackedDesign, PackError> {
        let mut out = Netlist::new(netlist.top_module.clone());
        out.revision = netlist.revision;
        out.provenance = netlist.provenance.clone();
        out.top_ports = netlist.top_ports.clone();

        for n in &netlist.nets {
            let nid = out.add_net(n.hier_name.clone());
            out.nets[nid.0 as usize].is_clock = n.is_clock;
        }

        let mut const0_net: Option<NetId> = None;
        let mut const1_net: Option<NetId> = None;
        let mut get_const_net = |out: &mut Netlist, val: bool| -> Result<NetId, PackError> {
            let slot = if val {
                &mut const1_net
            } else {
                &mut const0_net
            };
            if let Some(nid) = *slot {
                return Ok(nid);
            }
            let nid = out.add_net(if val { "$PACKER_VCC" } else { "$PACKER_GND" });
            let cid = out.add_cell(
                if val { "$packer_vcc" } else { "$packer_gnd" },
                "TRELLIS_COMB",
            );
            out.cells[cid.0 as usize]
                .params
                .insert("MODE".into(), "LOGIC".into());
            out.cells[cid.0 as usize].params.insert(
                "INIT".into(),
                if val {
                    "1111111111111111".into()
                } else {
                    "0000000000000000".into()
                },
            );
            out.connect(cid, "F", PortDir::Output, nid)
                .map_err(|e| PackError::Failed(e.to_string()))?;
            *slot = Some(nid);
            Ok(nid)
        };

        let mut fixed_bels: BTreeMap<CellId, BelId> = BTreeMap::new();
        let mut clusters: Vec<RelativeCluster> = Vec::new();
        let mut consumed_cells: FxHashSet<CellId> = FxHashSet::default();
        let mut consumed_lpf_locate: FxHashSet<String> = FxHashSet::default();
        let mut consumed_lpf_iobuf: FxHashSet<String> = FxHashSet::default();

        // Track output nets of newly emitted TRELLIS_COMB / CCU2C for FF DI-pairing.
        // Maps `output_net -> (packed_cell_id, Option<(cluster_idx, dx, dy, base_dz, lane)>)`.
        let mut comb_driver_by_net: FxHashMap<NetId, CellId> = FxHashMap::default();
        let mut ccu_sum_driver_by_net: FxHashMap<NetId, (usize, i16, i16, i16, u16)> =
            FxHashMap::default();
        let mut paired_comb: FxHashSet<CellId> = FxHashSet::default();

        // 1. Pack `CCU2C` carry chains into horizontal RelativeClusters.
        let ccu_cells: Vec<CellId> = netlist
            .cells
            .iter()
            .filter(|c| netlist.interner.resolve(c.kind) == "CCU2C")
            .map(|c| c.id)
            .collect();

        if !ccu_cells.is_empty() {
            let mut cout_driver: FxHashMap<NetId, CellId> = FxHashMap::default();
            let mut cin_consumers: FxHashMap<NetId, Vec<CellId>> = FxHashMap::default();
            for &cid in &ccu_cells {
                let c = &netlist.cells[cid.0 as usize];
                if let Some(Signal::Net(co)) = cell_port_signal(netlist, c, "COUT") {
                    cout_driver.insert(co, cid);
                }
                if let Some(Signal::Net(ci)) = cell_port_signal(netlist, c, "CIN") {
                    cin_consumers.entry(ci).or_default().push(cid);
                }
            }
            for v in cin_consumers.values_mut() {
                v.sort();
            }

            // Determine which COUT nets have any fabric consumer (fork, top port, non-CCU2C user).
            let mut needs_feedout: FxHashSet<CellId> = FxHashSet::default();
            for &cid in &ccu_cells {
                let c = &netlist.cells[cid.0 as usize];
                let Some(Signal::Net(co_net)) = cell_port_signal(netlist, c, "COUT") else {
                    continue;
                };
                let top_uses = netlist
                    .top_ports
                    .iter()
                    .any(|tp| tp.dir == PortDir::Output && tp.bits.contains(&Signal::Net(co_net)));
                let ccu_users = cin_consumers.get(&co_net).map_or(&[][..], Vec::as_slice);
                if top_uses || ccu_users.len() > 1 {
                    needs_feedout.insert(cid);
                    continue;
                }
                let next_ccu = ccu_users.first().copied();
                for u in &netlist.nets[co_net.0 as usize].users {
                    let uport = netlist.interner.resolve(u.port);
                    if Some(u.cell) == next_ccu && uport == "CIN" {
                        continue;
                    }
                    needs_feedout.insert(cid);
                    break;
                }
            }

            let mut primary_next: FxHashMap<CellId, CellId> = FxHashMap::default();
            let mut split_heads: FxHashSet<CellId> = FxHashSet::default();
            for (&co_net, &drv) in &cout_driver {
                if let Some(consumers) = cin_consumers.get(&co_net) {
                    if needs_feedout.contains(&drv) {
                        for &b in consumers {
                            split_heads.insert(b);
                        }
                    } else if let Some(&first) = consumers.first() {
                        primary_next.insert(drv, first);
                    }
                }
            }

            let mut heads: Vec<CellId> = ccu_cells
                .iter()
                .copied()
                .filter(|&cid| {
                    if split_heads.contains(&cid) {
                        return true;
                    }
                    let c = &netlist.cells[cid.0 as usize];
                    match cell_port_signal(netlist, c, "CIN") {
                        Some(Signal::Net(ci)) => !cout_driver.contains_key(&ci),
                        _ => true,
                    }
                })
                .collect();
            heads.sort();

            // Compute maximum contiguous PLC2 carry run length in the device (bounded against cycles).
            let mut max_chain_len = 0usize;
            let bel_bound = self.device.num_bels();
            for i in 0..bel_bound {
                let bid = BelId(i as u32);
                if self.device.bel_kind(bid) == Some("CCU2C") && self.device.bel_z(bid) == Some(3) {
                    let mut len = 1usize;
                    let mut cur = bid;
                    while let Some(nxt) = self.device.carry_next(cur) {
                        len += 1;
                        if len > bel_bound {
                            return Err(PackError::Failed(
                                "device carry_next graph contains a cycle".into(),
                            ));
                        }
                        cur = nxt;
                    }
                    max_chain_len = max_chain_len.max(len);
                }
            }
            let (step_x, step_y) = self.device.carry_step();

            for head in heads {
                let mut chain = Vec::new();
                let mut cur = Some(head);
                while let Some(cid) = cur {
                    if !consumed_cells.insert(cid) {
                        return Err(PackError::Failed(
                            "cyclic CCU2C carry chain detected".into(),
                        ));
                    }
                    chain.push(cid);
                    cur = primary_next.get(&cid).copied();
                }

                let mut packed_chain: Vec<CellId> = Vec::new();
                let mut prev_ded_cout: Option<NetId> = None;

                // Optional fabric/const CIN feed-in CCU2C at head.
                if let Some(head_cin) =
                    cell_port_signal(netlist, &netlist.cells[head.0 as usize], "CIN")
                {
                    match head_cin {
                        Signal::Net(cin_net) => {
                            // Half 0 forces CO0 = A0 (INIT0=0x000A, C0/D0 tied high -> l4_0=0, l2_0=A0).
                            // Half 1 propagates CO0 -> COUT (INIT1=0xFFFF -> l4_1=1, COUT=CO0).
                            let fi_cid = out.add_cell(format!("$ccu_feedin_{}", head.0), "CCU2C");
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INIT0".into(), "0000000000001010".into());
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INIT1".into(), "1111111111111111".into());
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INJECT1_0".into(), "NO".into());
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INJECT1_1".into(), "NO".into());
                            out.connect(fi_cid, "A0", PortDir::Input, cin_net)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            let ded = out.add_net(format!("$ccu_fi_co_{}", head.0));
                            out.connect(fi_cid, "COUT", PortDir::Output, ded)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(ded);
                            packed_chain.push(fi_cid);
                        }
                        Signal::Const(ConstBit::Zero) => {
                            // Default CIN=0 requires no feed-in cell.
                        }
                        Signal::Const(ConstBit::One) => {
                            // Half 0 forces CO0 = 1 (INIT0=0x000F -> l4_0=0, l2_0=1);
                            // Half 1 propagates CO0 -> COUT (INIT1=0xFFFF).
                            let fi_cid = out.add_cell(format!("$ccu_feedin1_{}", head.0), "CCU2C");
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INIT0".into(), "0000000000001111".into());
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INIT1".into(), "1111111111111111".into());
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INJECT1_0".into(), "NO".into());
                            out.cells[fi_cid.0 as usize]
                                .params
                                .insert("INJECT1_1".into(), "NO".into());
                            let ded = out.add_net(format!("$ccu_fi1_co_{}", head.0));
                            out.connect(fi_cid, "COUT", PortDir::Output, ded)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(ded);
                            packed_chain.push(fi_cid);
                        }
                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                            return Err(PackError::Failed("CCU2C CIN cannot be X/Z".into()));
                        }
                    }
                }

                let cluster_idx = clusters.len();

                for &orig_cid in &chain {
                    let orig = &netlist.cells[orig_cid.0 as usize];
                    let init0 = orig
                        .params
                        .get("INIT0")
                        .map(|s| parse_lut_init(s, "INIT0"))
                        .transpose()?
                        .unwrap_or(0);
                    let init1 = orig
                        .params
                        .get("INIT1")
                        .map(|s| parse_lut_init(s, "INIT1"))
                        .transpose()?
                        .unwrap_or(0);
                    let inj0 = orig
                        .params
                        .get("INJECT1_0")
                        .map(String::as_str)
                        .unwrap_or("YES");
                    let inj1 = orig
                        .params
                        .get("INJECT1_1")
                        .map(String::as_str)
                        .unwrap_or("YES");
                    validate_enum(&orig.hier_name, "INJECT1_0", inj0, &["YES", "NO"])?;
                    validate_enum(&orig.hier_name, "INJECT1_1", inj1, &["YES", "NO"])?;

                    let new_cid = out.add_cell(orig.hier_name.clone(), "CCU2C");
                    out.cells[new_cid.0 as usize]
                        .params
                        .insert("INIT0".into(), format!("{init0:016b}"));
                    out.cells[new_cid.0 as usize]
                        .params
                        .insert("INIT1".into(), format!("{init1:016b}"));
                    out.cells[new_cid.0 as usize]
                        .params
                        .insert("INJECT1_0".into(), inj0.to_owned());
                    out.cells[new_cid.0 as usize]
                        .params
                        .insert("INJECT1_1".into(), inj1.to_owned());

                    let pos_in_chain = packed_chain.len();
                    let dx = (pos_in_chain / 4) as i16 * step_x;
                    let dy = (pos_in_chain / 4) as i16 * step_y;
                    let base_dz = ((pos_in_chain % 4) * 8) as i16;

                    if let Some(ded_cin) = prev_ded_cout {
                        out.connect(new_cid, "CIN", PortDir::Input, ded_cin)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }

                    let mut cout_net: Option<NetId> = None;
                    for p in &orig.ports {
                        let pname = netlist.interner.resolve(p.port);
                        match pname {
                            "CIN" => {}
                            "COUT" => {
                                if let Signal::Net(n) = p.signal {
                                    cout_net = Some(n);
                                }
                            }
                            "S0" | "S1" => {
                                if let Signal::Net(n) = p.signal {
                                    out.connect(new_cid, pname, PortDir::Output, n)
                                        .map_err(|e| PackError::Failed(e.to_string()))?;
                                    let lane = if pname == "S0" { 0 } else { 1 };
                                    ccu_sum_driver_by_net
                                        .insert(n, (cluster_idx, dx, dy, base_dz, lane));
                                }
                            }
                            "A0" | "B0" | "C0" | "D0" | "A1" | "B1" | "C1" | "D1" => {
                                let nid = match p.signal {
                                    Signal::Net(n) => n,
                                    Signal::Const(ConstBit::Zero) => {
                                        get_const_net(&mut out, false)?
                                    }
                                    Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                                    Signal::Const(ConstBit::X | ConstBit::Z) => {
                                        return Err(PackError::Failed(format!(
                                            "X/Z constant on CCU2C `{}` port `{pname}`",
                                            orig.hier_name
                                        )));
                                    }
                                };
                                out.connect(new_cid, pname, PortDir::Input, nid)
                                    .map_err(|e| PackError::Failed(e.to_string()))?;
                            }
                            other => {
                                return Err(PackError::Failed(format!(
                                    "unexpected port `{other}` on CCU2C `{}`",
                                    orig.hier_name
                                )));
                            }
                        }
                    }

                    packed_chain.push(new_cid);

                    if let Some(co_n) = cout_net {
                        if needs_feedout.contains(&orig_cid) {
                            let ded = out.add_net(format!("$ccu_ded_co_{}", orig_cid.0));
                            out.connect(new_cid, "COUT", PortDir::Output, ded)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            let fo_cid =
                                out.add_cell(format!("$ccu_feedout_{}", orig_cid.0), "CCU2C");
                            out.cells[fo_cid.0 as usize]
                                .params
                                .insert("INIT0".into(), "0000000000000000".into());
                            out.cells[fo_cid.0 as usize]
                                .params
                                .insert("INIT1".into(), "0000000000000000".into());
                            out.cells[fo_cid.0 as usize]
                                .params
                                .insert("INJECT1_0".into(), "NO".into());
                            out.cells[fo_cid.0 as usize]
                                .params
                                .insert("INJECT1_1".into(), "NO".into());
                            out.connect(fo_cid, "CIN", PortDir::Input, ded)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            out.connect(fo_cid, "S0", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            packed_chain.push(fo_cid);
                            prev_ded_cout = None;
                        } else {
                            out.connect(new_cid, "COUT", PortDir::Output, co_n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            prev_ded_cout = Some(co_n);
                        }
                    } else {
                        prev_ded_cout = None;
                    }
                }

                if packed_chain.len() > max_chain_len {
                    return Err(PackError::Failed(format!(
                        "CCU2C carry chain length {} exceeds maximum device run length {max_chain_len}",
                        packed_chain.len()
                    )));
                }

                let root = packed_chain[0];
                let members: Vec<(CellId, i16, i16, i16)> = packed_chain[1..]
                    .iter()
                    .enumerate()
                    .map(|(i, &cid)| {
                        let k = i + 1;
                        (
                            cid,
                            (k / 4) as i16 * step_x,
                            (k / 4) as i16 * step_y,
                            ((k % 4) * 8) as i16,
                        )
                    })
                    .collect();
                clusters.push(RelativeCluster {
                    root,
                    require_root_z: Some(3),
                    members,
                });
            }

            // Fail closed on pure carry cycles with no head.
            for &cid in &ccu_cells {
                if !consumed_cells.contains(&cid) {
                    return Err(PackError::Failed(format!(
                        "pure cyclic CCU2C carry loop involving cell {cid:?}"
                    )));
                }
            }
        }

        // 2. First pass for combinational cells (LUT1..4, TRELLIS_COMB, VCC, GND) so
        //    subsequent FF pass can pair LUT->FF cleanly regardless of input cell order.
        for cell in &netlist.cells {
            if consumed_cells.contains(&cell.id) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);
            match kind {
                "VCC" | "GND" => {
                    consumed_cells.insert(cell.id);
                    let is_vcc = kind == "VCC";
                    let cid = out.add_cell(cell.hier_name.clone(), "TRELLIS_COMB");
                    out.cells[cid.0 as usize]
                        .params
                        .insert("MODE".into(), "LOGIC".into());
                    out.cells[cid.0 as usize].params.insert(
                        "INIT".into(),
                        if is_vcc {
                            "1111111111111111".into()
                        } else {
                            "0000000000000000".into()
                        },
                    );
                    for p in &cell.ports {
                        if let Signal::Net(nid) = p.signal {
                            out.connect(cid, "F", PortDir::Output, nid)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            comb_driver_by_net.insert(nid, cid);
                        }
                    }
                }
                "LUT1" | "LUT2" | "LUT3" | "LUT4" | "TRELLIS_COMB" => {
                    consumed_cells.insert(cell.id);
                    let raw_init = cell
                        .params
                        .get("INIT")
                        .or_else(|| cell.params.get("LUT_INIT"))
                        .ok_or_else(|| {
                            PackError::Failed(format!(
                                "{kind} `{}` missing INIT parameter",
                                cell.hier_name
                            ))
                        })?;
                    let raw_u16 = parse_lut_init(raw_init, "INIT")?;
                    let mut lut_init = expand_narrow_lut_init(kind, raw_u16, &cell.hier_name)?;
                    let mut net_conns: Vec<(&str, PortDir, NetId)> = Vec::new();
                    let mut out_net: Option<NetId> = None;

                    for p in &cell.ports {
                        let pname = netlist.interner.resolve(p.port);
                        let (mapped, idx_opt) = match pname {
                            "A" | "I0" => ("A", Some(0usize)),
                            "B" | "I1" => ("B", Some(1usize)),
                            "C" | "I2" => ("C", Some(2usize)),
                            "D" | "I3" => ("D", Some(3usize)),
                            "F" | "Z" | "O" => ("F", None),
                            "M" if kind == "TRELLIS_COMB" => ("M", None),
                            other => {
                                return Err(PackError::Failed(format!(
                                    "unexpected port `{other}` on {kind} `{}`",
                                    cell.hier_name
                                )));
                            }
                        };
                        match p.signal {
                            Signal::Net(nid) => {
                                if mapped == "F" {
                                    out_net = Some(nid);
                                    net_conns.push(("F", PortDir::Output, nid));
                                } else {
                                    net_conns.push((mapped, PortDir::Input, nid));
                                }
                            }
                            Signal::Const(cb) => {
                                let Some(idx) = idx_opt else {
                                    return Err(PackError::Failed(format!(
                                        "constant connected to non-input port `{pname}` on {kind} `{}`",
                                        cell.hier_name
                                    )));
                                };
                                let val = match cb {
                                    ConstBit::Zero => false,
                                    ConstBit::One => true,
                                    ConstBit::X | ConstBit::Z => {
                                        return Err(PackError::Failed(format!(
                                            "unsupported X/Z constant on {kind} `{}` port `{pname}`",
                                            cell.hier_name
                                        )));
                                    }
                                };
                                lut_init = fold_lut4_const(lut_init, idx, val);
                            }
                        }
                    }

                    let cid = out.add_cell(cell.hier_name.clone(), "TRELLIS_COMB");
                    out.cells[cid.0 as usize]
                        .params
                        .insert("MODE".into(), "LOGIC".into());
                    out.cells[cid.0 as usize]
                        .params
                        .insert("INIT".into(), format!("{lut_init:016b}"));
                    for (pname, dir, nid) in net_conns {
                        out.connect(cid, pname, dir, nid)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    if let Some(on) = out_net {
                        comb_driver_by_net.insert(on, cid);
                    }
                }
                _ => {}
            }
        }

        // 3. Lower remaining cells: FFs, explicit I/O, DCCA, DP16KD, MULT18X18D, EHXPLLL.
        let mut explicit_io_ports: FxHashSet<String> = FxHashSet::default();
        let mut bank_vccio: FxHashMap<u8, (u16, String)> = FxHashMap::default();
        // Track FF control-set signature per (cluster_idx, dx, dy, base_dz) so two FFs paired
        // into the same CCU2C slice never have conflicting control sets.
        let mut ccu_slice_ff_sig: FxHashMap<(usize, i16, i16, i16), String> = FxHashMap::default();
        let mut ccu_lane_taken: FxHashSet<(usize, i16, i16, i16, u16)> = FxHashSet::default();

        for cell in &netlist.cells {
            if consumed_cells.contains(&cell.id) {
                continue;
            }
            let kind = netlist.interner.resolve(cell.kind);

            if kind == "TRELLIS_FF" || classify_generic_dff(kind).is_some() {
                consumed_cells.insert(cell.id);
                let cid = out.add_cell(cell.hier_name.clone(), "TRELLIS_FF");

                let generic_dff = classify_generic_dff(kind);
                let (clkmux, cemux_default, lsrmux, regset, srmode, lsrmode, gsr) =
                    if let Some(ref dff) = generic_dff {
                        (
                            if dff.neg_clk { "INV" } else { "CLK" }.to_owned(),
                            if dff.has_en { "CE" } else { "1" }.to_owned(),
                            "LSR".to_owned(),
                            if dff.set_noreset { "SET" } else { "RESET" }.to_owned(),
                            if dff.async_sr { "ASYNC" } else { "LSR_OVER_CE" }.to_owned(),
                            "LSR".to_owned(),
                            "DISABLED".to_owned(),
                        )
                    } else {
                        let clkmux = cell
                            .params
                            .get("CLKMUX")
                            .cloned()
                            .unwrap_or_else(|| "CLK".into());
                        let cemux = cell
                            .params
                            .get("CEMUX")
                            .cloned()
                            .unwrap_or_else(|| "1".into());
                        let lsrmux = cell
                            .params
                            .get("LSRMUX")
                            .cloned()
                            .unwrap_or_else(|| "LSR".into());
                        let regset = cell
                            .params
                            .get("REGSET")
                            .cloned()
                            .unwrap_or_else(|| "RESET".into());
                        let srmode = cell
                            .params
                            .get("SRMODE")
                            .cloned()
                            .unwrap_or_else(|| "LSR_OVER_CE".into());
                        let lsrmode = cell
                            .params
                            .get("LSRMODE")
                            .cloned()
                            .unwrap_or_else(|| "LSR".into());
                        let gsr = cell
                            .params
                            .get("GSR")
                            .cloned()
                            .unwrap_or_else(|| "DISABLED".into());
                        validate_enum(&cell.hier_name, "CLKMUX", &clkmux, &["CLK", "INV"])?;
                        validate_enum(&cell.hier_name, "CEMUX", &cemux, &["CE", "INV", "1", "0"])?;
                        validate_enum(&cell.hier_name, "LSRMUX", &lsrmux, &["LSR", "INV"])?;
                        validate_enum(&cell.hier_name, "REGSET", &regset, &["RESET", "SET"])?;
                        validate_enum(
                            &cell.hier_name,
                            "SRMODE",
                            &srmode,
                            &["LSR_OVER_CE", "ASYNC"],
                        )?;
                        validate_enum(&cell.hier_name, "LSRMODE", &lsrmode, &["LSR", "PRLD"])?;
                        validate_enum(&cell.hier_name, "GSR", &gsr, &["ENABLED", "DISABLED"])?;
                        (clkmux, cemux, lsrmux, regset, srmode, lsrmode, gsr)
                    };

                let mut data_net: Option<NetId> = None;
                let mut clk_net: Option<NetId> = None;
                let mut ce_net: Option<NetId> = None;
                let mut lsr_net: Option<NetId> = None;
                let mut q_net: Option<NetId> = None;

                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    let nid = match p.signal {
                        Signal::Net(n) => n,
                        Signal::Const(ConstBit::Zero) => get_const_net(&mut out, false)?,
                        Signal::Const(ConstBit::One) => get_const_net(&mut out, true)?,
                        Signal::Const(ConstBit::X | ConstBit::Z) => {
                            return Err(PackError::Failed(format!(
                                "unsupported X/Z constant on {kind} `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    };
                    match pname {
                        "D" | "DI" | "M" => data_net = Some(nid),
                        "CLK" | "C" => clk_net = Some(nid),
                        "CE" | "E" => {
                            if let Some(ref dff) = generic_dff
                                && !dff.has_en
                            {
                                return Err(PackError::Failed(format!(
                                    "unexpected enable port `{pname}` on {kind} `{}`",
                                    cell.hier_name
                                )));
                            }
                            ce_net = Some(nid);
                        }
                        "LSR" | "R" | "S" | "SR" | "CLR" | "PRE" | "RESET" | "SET" | "CLEAR"
                        | "PRESET" => {
                            if let Some(ref dff) = generic_dff
                                && !dff.has_sr
                            {
                                return Err(PackError::Failed(format!(
                                    "unexpected reset/set port `{pname}` on {kind} `{}`",
                                    cell.hier_name
                                )));
                            }
                            lsr_net = Some(nid);
                        }
                        "Q" => q_net = Some(nid),
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on {kind} `{}`",
                                cell.hier_name
                            )));
                        }
                    }
                }

                let cemux = if ce_net.is_some() && cemux_default == "1" {
                    "CE".to_owned()
                } else {
                    cemux_default
                };

                let ctrl_sig = format!(
                    "{:?}|{clkmux}|{:?}|{cemux}|{:?}|{lsrmux}|{srmode}|{gsr}",
                    clk_net, ce_net, lsr_net
                );

                // Decide DI (SD=0, clustered with driving COMB/CCU2C) vs M (SD=1, standalone).
                let mut paired = false;
                if let Some(dn) = data_net {
                    if let Some(&comb_cid) = comb_driver_by_net.get(&dn)
                        && paired_comb.insert(comb_cid)
                    {
                        out.connect(cid, "DI", PortDir::Input, dn)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                        clusters.push(RelativeCluster {
                            root: comb_cid,
                            require_root_z: None,
                            members: vec![(cid, 0, 0, 1)],
                        });
                        paired = true;
                    } else if let Some(&(cl_idx, dx, dy, base_dz, lane)) =
                        ccu_sum_driver_by_net.get(&dn)
                    {
                        let slice_key = (cl_idx, dx, dy, base_dz);
                        let lane_key = (cl_idx, dx, dy, base_dz, lane);
                        let ctrl_ok = ccu_slice_ff_sig
                            .get(&slice_key)
                            .is_none_or(|prev| prev == &ctrl_sig);
                        if ctrl_ok && ccu_lane_taken.insert(lane_key) {
                            ccu_slice_ff_sig.insert(slice_key, ctrl_sig.clone());
                            out.connect(cid, "DI", PortDir::Input, dn)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                            let ff_dz = base_dz + if lane == 0 { -2 } else { 2 };
                            clusters[cl_idx].members.push((cid, dx, dy, ff_dz));
                            paired = true;
                        }
                    }
                    if !paired {
                        out.connect(cid, "M", PortDir::Input, dn)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                }

                if let Some(cn) = clk_net {
                    out.connect(cid, "CLK", PortDir::Input, cn)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
                if let Some(en) = ce_net {
                    out.connect(cid, "CE", PortDir::Input, en)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
                if let Some(ln) = lsr_net {
                    out.connect(cid, "LSR", PortDir::Input, ln)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }
                if let Some(qn) = q_net {
                    out.connect(cid, "Q", PortDir::Output, qn)
                        .map_err(|e| PackError::Failed(e.to_string()))?;
                }

                // ECP5 hardware: SD=1 selects local DI (from COMB/CCU2C), SD=0 selects fabric M.
                let params = &mut out.cells[cid.0 as usize].params;
                params.insert("SD".into(), if paired { "1" } else { "0" }.into());
                params.insert("CLKMUX".into(), clkmux);
                params.insert("CEMUX".into(), cemux);
                params.insert("LSRMUX".into(), lsrmux);
                params.insert("REGSET".into(), regset);
                params.insert("SRMODE".into(), srmode);
                params.insert("LSRMODE".into(), lsrmode);
                params.insert("GSR".into(), gsr);
            } else if matches!(kind, "TRELLIS_IO" | "IBUF" | "OBUF" | "IOBUF") {
                consumed_cells.insert(cell.id);
                // Resolve which top-level port this explicit I/O primitive drives/reads.
                let pad_port = match kind {
                    "TRELLIS_IO" => "B",
                    "IBUF" => "I",
                    "OBUF" => "O",
                    "IOBUF" => "IO",
                    _ => unreachable!(),
                };
                let pad_net = match cell_port_signal(netlist, cell, pad_port) {
                    Some(Signal::Net(n)) => n,
                    _ => {
                        return Err(PackError::Failed(format!(
                            "{kind} `{}` missing pad net on port `{pad_port}`",
                            cell.hier_name
                        )));
                    }
                };
                let port_key = find_top_port_for_net(netlist, pad_net).ok_or_else(|| {
                    PackError::Failed(format!(
                        "{kind} `{}` pad net is not connected to any top-level port",
                        cell.hier_name
                    ))
                })?;
                if !explicit_io_ports.insert(port_key.clone()) {
                    return Err(PackError::Failed(format!(
                        "multiple explicit I/O primitives attached to top port `{port_key}`"
                    )));
                }
                let dir = match kind {
                    "IBUF" => "INPUT",
                    "OBUF" => "OUTPUT",
                    "IOBUF" => "BIDIR",
                    "TRELLIS_IO" => cell
                        .params
                        .get("DIR")
                        .map(String::as_str)
                        .unwrap_or("BIDIR"),
                    _ => unreachable!(),
                };
                validate_enum(&cell.hier_name, "DIR", dir, &["INPUT", "OUTPUT", "BIDIR"])?;

                let bel_id = resolve_io_bel(
                    self.device,
                    self.lpf,
                    &port_key,
                    &mut consumed_lpf_locate,
                    &mut consumed_lpf_iobuf,
                    &mut bank_vccio,
                )?;

                let io_cid = out.add_cell(cell.hier_name.clone(), "TRELLIS_IO");
                apply_io_params(
                    &mut out.cells[io_cid.0 as usize].params,
                    dir,
                    self.lpf,
                    &port_key,
                );

                // Connect fabric pins (do NOT connect pad pin `B` as a fabric routing sink).
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    if pname == pad_port {
                        continue;
                    }
                    let mapped = match (kind, pname) {
                        ("TRELLIS_IO", "I") => ("I", PortDir::Input),
                        ("TRELLIS_IO", "T") => ("T", PortDir::Input),
                        ("TRELLIS_IO", "O") => ("O", PortDir::Output),
                        ("IBUF", "O") => ("O", PortDir::Output),
                        ("OBUF", "I") => ("I", PortDir::Input),
                        ("IOBUF", "I") => ("I", PortDir::Input),
                        ("IOBUF", "T") => ("T", PortDir::Input),
                        ("IOBUF", "O") => ("O", PortDir::Output),
                        (_, other) => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on {kind} `{}`",
                                cell.hier_name
                            )));
                        }
                    };
                    match p.signal {
                        Signal::Net(n) => {
                            out.connect(io_cid, mapped.0, mapped.1, n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        Signal::Const(ConstBit::Zero) if mapped.1 == PortDir::Input => {
                            let gn = get_const_net(&mut out, false)?;
                            out.connect(io_cid, mapped.0, PortDir::Input, gn)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        Signal::Const(ConstBit::One) if mapped.1 == PortDir::Input => {
                            let vn = get_const_net(&mut out, true)?;
                            out.connect(io_cid, mapped.0, PortDir::Input, vn)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        Signal::Const(other) => {
                            return Err(PackError::Failed(format!(
                                "unsupported constant {other:?} on {kind} `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    }
                }
                fixed_bels.insert(io_cid, bel_id);
            } else if kind == "DCCA" {
                consumed_cells.insert(cell.id);
                let cid = out.add_cell(cell.hier_name.clone(), "DCCA");
                for p in &cell.ports {
                    let pname = netlist.interner.resolve(p.port);
                    let dir = match pname {
                        "CLKI" | "CE" => PortDir::Input,
                        "CLKO" => PortDir::Output,
                        other => {
                            return Err(PackError::Failed(format!(
                                "unexpected port `{other}` on DCCA `{}`",
                                cell.hier_name
                            )));
                        }
                    };
                    match p.signal {
                        Signal::Net(n) => {
                            out.connect(cid, pname, dir, n)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        Signal::Const(ConstBit::Zero) if dir == PortDir::Input => {
                            let gn = get_const_net(&mut out, false)?;
                            out.connect(cid, pname, PortDir::Input, gn)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        Signal::Const(ConstBit::One) if dir == PortDir::Input => {
                            let vn = get_const_net(&mut out, true)?;
                            out.connect(cid, pname, PortDir::Input, vn)
                                .map_err(|e| PackError::Failed(e.to_string()))?;
                        }
                        Signal::Const(other) => {
                            return Err(PackError::Failed(format!(
                                "unsupported constant {other:?} on DCCA `{}` port `{pname}`",
                                cell.hier_name
                            )));
                        }
                    }
                }
                if let Some(site) = self.lpf.locate.get(&cell.hier_name) {
                    let bel = self.device.site_bel(site).ok_or_else(|| {
                        PackError::Failed(format!(
                            "LOCATE COMP `{}` SITE `{site}` does not match any site on {}",
                            cell.hier_name,
                            self.device.part()
                        ))
                    })?;
                    consumed_lpf_locate.insert(cell.hier_name.clone());
                    fixed_bels.insert(cid, bel);
                }
            } else if kind == "DP16KD" {
                consumed_cells.insert(cell.id);
                validate_dp16kd(cell)?;
                let cid = copy_hard_block(&mut out, netlist, cell, "DP16KD", &mut get_const_net)?;
                lock_hard_block_site(
                    self.device,
                    self.lpf,
                    &cell.hier_name,
                    cid,
                    &mut consumed_lpf_locate,
                    &mut fixed_bels,
                )?;
            } else if kind == "MULT18X18D" {
                consumed_cells.insert(cell.id);
                validate_mult18x18d(cell)?;
                let cid =
                    copy_hard_block(&mut out, netlist, cell, "MULT18X18D", &mut get_const_net)?;
                lock_hard_block_site(
                    self.device,
                    self.lpf,
                    &cell.hier_name,
                    cid,
                    &mut consumed_lpf_locate,
                    &mut fixed_bels,
                )?;
            } else if kind == "EHXPLLL" {
                consumed_cells.insert(cell.id);
                validate_ehxplll(cell)?;
                let cid = copy_hard_block(&mut out, netlist, cell, "EHXPLLL", &mut get_const_net)?;
                lock_hard_block_site(
                    self.device,
                    self.lpf,
                    &cell.hier_name,
                    cid,
                    &mut consumed_lpf_locate,
                    &mut fixed_bels,
                )?;
            } else {
                return Err(PackError::UnsupportedPrimitive(
                    kind.to_owned(),
                    "ecp5".into(),
                ));
            }
        }

        // 4. Insert TRELLIS_IO cells for top-level ports without explicit I/O primitives.
        let top_ports = out.top_ports.clone();
        for tp in &top_ports {
            for (bit_idx, sig) in tp.bits.iter().enumerate() {
                let port_key = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                if explicit_io_ports.contains(&port_key) {
                    continue;
                }
                let bel_id = resolve_io_bel(
                    self.device,
                    self.lpf,
                    &port_key,
                    &mut consumed_lpf_locate,
                    &mut consumed_lpf_iobuf,
                    &mut bank_vccio,
                )?;

                let net_id = match *sig {
                    Signal::Net(n) => n,
                    Signal::Const(ConstBit::Zero) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, false)?
                    }
                    Signal::Const(ConstBit::One) if tp.dir == PortDir::Output => {
                        get_const_net(&mut out, true)?
                    }
                    other => {
                        return Err(PackError::Failed(format!(
                            "unsupported constant signal {other:?} on top port `{port_key}`"
                        )));
                    }
                };

                let io_cid = out.add_cell(format!("$io_{port_key}"), "TRELLIS_IO");
                let dir = match tp.dir {
                    PortDir::Input => "INPUT",
                    PortDir::Output => "OUTPUT",
                    PortDir::Inout => "BIDIR",
                };
                apply_io_params(
                    &mut out.cells[io_cid.0 as usize].params,
                    dir,
                    self.lpf,
                    &port_key,
                );

                match tp.dir {
                    PortDir::Input => {
                        out.connect(io_cid, "O", PortDir::Output, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Output => {
                        out.connect(io_cid, "I", PortDir::Input, net_id)
                            .map_err(|e| PackError::Failed(e.to_string()))?;
                    }
                    PortDir::Inout => {
                        return Err(PackError::Failed(format!(
                            "top-level inout port `{port_key}` requires an explicit TRELLIS_IO/IOBUF primitive"
                        )));
                    }
                }
                fixed_bels.insert(io_cid, bel_id);
            }
        }

        // 5. Fail closed on unconsumed LPF LOCATE or IOBUF entries.
        for comp in self.lpf.locate.keys() {
            if !consumed_lpf_locate.contains(comp) {
                return Err(PackError::Failed(format!(
                    "LPF `LOCATE COMP \"{comp}\"` does not match any top-level port or instance"
                )));
            }
        }
        for port in self.lpf.iobuf.keys() {
            if !consumed_lpf_iobuf.contains(port) {
                return Err(PackError::Failed(format!(
                    "LPF `IOBUF PORT \"{port}\"` does not match any top-level port"
                )));
            }
        }

        let mut pd = PackedDesign::from_netlist(out);
        pd.fixed_bels = fixed_bels;
        pd.clusters = clusters;
        Ok(pd)
    }
}

fn find_top_port_for_net(netlist: &Netlist, target: NetId) -> Option<String> {
    for tp in &netlist.top_ports {
        for (bit_idx, &sig) in tp.bits.iter().enumerate() {
            if sig == Signal::Net(target) {
                return Some(if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                });
            }
        }
    }
    None
}

fn resolve_io_bel(
    device: &dyn Ecp5Db,
    lpf: &Ecp5Lpf,
    port_key: &str,
    consumed_locate: &mut FxHashSet<String>,
    consumed_iobuf: &mut FxHashSet<String>,
    bank_vccio: &mut FxHashMap<u8, (u16, String)>,
) -> Result<BelId, PackError> {
    let site = lpf.locate.get(port_key).ok_or_else(|| {
        PackError::Failed(format!(
            "missing LPF `LOCATE COMP \"{port_key}\" SITE ...` for top-level port"
        ))
    })?;
    consumed_locate.insert(port_key.to_owned());
    if lpf.iobuf.contains_key(port_key) {
        consumed_iobuf.insert(port_key.to_owned());
    }
    let bel_id = device
        .pin_bel(site)
        .map_err(|e| PackError::Failed(e.to_string()))?;

    let io_type = lpf
        .iobuf
        .get(port_key)
        .and_then(|m| m.get("IO_TYPE"))
        .map(String::as_str)
        .unwrap_or("LVCMOS33");
    let bank = device.bel_bank(bel_id).ok_or_else(|| {
        PackError::Failed(format!(
            "PIO site `{site}` for port `{port_key}` is missing bank metadata in device database"
        ))
    })?;
    let mv = io_type_vccio_mv(io_type).ok_or_else(|| {
        PackError::Failed(format!(
            "unsupported IO_TYPE `{io_type}` on port `{port_key}`"
        ))
    })?;
    if let Some((prev_mv, prev_port)) = bank_vccio.get(&bank) {
        if *prev_mv != mv {
            return Err(PackError::Failed(format!(
                "I/O bank {bank} VCCIO conflict: `{prev_port}` requires {prev_mv} mV but `{port_key}` ({io_type}) requires {mv} mV"
            )));
        }
    } else {
        bank_vccio.insert(bank, (mv, port_key.to_owned()));
    }
    Ok(bel_id)
}

fn apply_io_params(
    params: &mut BTreeMap<String, String>,
    dir: &str,
    lpf: &Ecp5Lpf,
    port_key: &str,
) {
    params.insert("DIR".into(), dir.to_owned());
    let io_type = lpf
        .iobuf
        .get(port_key)
        .and_then(|m| m.get("IO_TYPE"))
        .cloned()
        .unwrap_or_else(|| "LVCMOS33".into());
    params.insert("IO_TYPE".into(), io_type);
    if let Some(attrs) = lpf.iobuf.get(port_key) {
        for (k, v) in attrs {
            params.insert(k.clone(), v.clone());
        }
    }
}

fn copy_hard_block<F>(
    out: &mut Netlist,
    netlist: &Netlist,
    cell: &siloom_ir::Cell,
    kind: &str,
    get_const_net: &mut F,
) -> Result<CellId, PackError>
where
    F: FnMut(&mut Netlist, bool) -> Result<NetId, PackError>,
{
    let cid = out.add_cell(cell.hier_name.clone(), kind);
    out.cells[cid.0 as usize].params = cell.params.clone();
    for p in &cell.ports {
        let pname = netlist.interner.resolve(p.port);
        match p.signal {
            Signal::Net(n) => {
                out.connect(cid, pname, p.dir, n)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
            Signal::Const(ConstBit::Zero) if p.dir == PortDir::Input => {
                let gn = get_const_net(out, false)?;
                out.connect(cid, pname, PortDir::Input, gn)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
            Signal::Const(ConstBit::One) if p.dir == PortDir::Input => {
                let vn = get_const_net(out, true)?;
                out.connect(cid, pname, PortDir::Input, vn)
                    .map_err(|e| PackError::Failed(e.to_string()))?;
            }
            Signal::Const(other) => {
                return Err(PackError::Failed(format!(
                    "unsupported constant {other:?} on {kind} `{}` port `{pname}`",
                    cell.hier_name
                )));
            }
        }
    }
    Ok(cid)
}

fn lock_hard_block_site(
    device: &dyn Ecp5Db,
    lpf: &Ecp5Lpf,
    hier_name: &str,
    cid: CellId,
    consumed_locate: &mut FxHashSet<String>,
    fixed_bels: &mut BTreeMap<CellId, BelId>,
) -> Result<(), PackError> {
    if let Some(site) = lpf.locate.get(hier_name) {
        let bel = device.site_bel(site).ok_or_else(|| {
            PackError::Failed(format!(
                "LOCATE COMP `{hier_name}` SITE `{site}` does not match any site on {}",
                device.part()
            ))
        })?;
        consumed_locate.insert(hier_name.to_owned());
        fixed_bels.insert(cid, bel);
    }
    Ok(())
}

fn validate_dp16kd(cell: &siloom_ir::Cell) -> Result<(), PackError> {
    for (k, v) in &cell.params {
        match k.as_str() {
            "DATA_WIDTH_A" | "DATA_WIDTH_B" => {
                validate_enum(&cell.hier_name, k, v, &["1", "2", "4", "9", "18", "36"])?;
            }
            "REGMODE_A" | "REGMODE_B" => {
                validate_enum(&cell.hier_name, k, v, &["NOREG", "OUTREG"])?;
            }
            "WRITEMODE_A" | "WRITEMODE_B" => {
                validate_enum(
                    &cell.hier_name,
                    k,
                    v,
                    &["NORMAL", "WRITETHROUGH", "READBEFOREWRITE"],
                )?;
            }
            "RESETMODE" => validate_enum(&cell.hier_name, k, v, &["SYNC", "ASYNC"])?,
            "GSR" => validate_enum(&cell.hier_name, k, v, &["ENABLED", "DISABLED"])?,
            _ => {}
        }
    }
    Ok(())
}

fn validate_mult18x18d(cell: &siloom_ir::Cell) -> Result<(), PackError> {
    for (k, v) in &cell.params {
        if k.starts_with("REG_") {
            validate_enum(
                &cell.hier_name,
                k,
                v,
                &["NONE", "CLK0", "CLK1", "CLK2", "CLK3"],
            )?;
        } else if k == "GSR" {
            validate_enum(&cell.hier_name, k, v, &["ENABLED", "DISABLED"])?;
        }
    }
    Ok(())
}

fn validate_ehxplll(cell: &siloom_ir::Cell) -> Result<(), PackError> {
    for (k, v) in &cell.params {
        match k.as_str() {
            "CLKI_DIV" | "CLKFB_DIV" | "CLKOP_DIV" | "CLKOS_DIV" | "CLKOS2_DIV" | "CLKOS3_DIV" => {
                let d: u32 = v.trim().parse().map_err(|_| {
                    PackError::Failed(format!(
                        "EHXPLLL `{}` has non-numeric divider {k}=`{v}`",
                        cell.hier_name
                    ))
                })?;
                if d == 0 || d > 128 {
                    return Err(PackError::Failed(format!(
                        "EHXPLLL `{}` divider {k}={d} out of range 1..=128",
                        cell.hier_name
                    )));
                }
            }
            "FEEDBK_PATH" => {
                validate_enum(
                    &cell.hier_name,
                    k,
                    v,
                    &["CLKOP", "CLKOS", "CLKOS2", "CLKOS3", "INT_OP", "USERCLOCK"],
                )?;
            }
            _ => {}
        }
    }
    Ok(())
}
