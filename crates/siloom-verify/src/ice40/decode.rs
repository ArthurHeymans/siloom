//! Independent bit-level Lattice iCE40 `.asc` decoder.
//!
//! Decodes `.asc` tile bit grids using an independently parsed [`Ice40BitDb`]
//! and [`Ice40Pcf`] into a canonical [`Netlist`] (`LUT1..4` + `CANON_DFF`,
//! plus one `CANON_BOX` per powered-up block RAM tile pair).
//!
//! Security/soundness properties:
//! - Full bit accounting: every set (`1`) bit in every tile must be explained
//!   by an active chipdb switch, a supported LC/IO configuration entry, or an
//!   exact documented UP5K default pattern. Any unexplained set bit fails closed.
//! - Switch decoding matches the full control-bit vector (both `0` and `1`
//!   bits); non-zero patterns not present in chipdb fail closed.
//! - Global clock branches are gated by their `.colbuf`-mapped
//!   `ColBufCtrl.glb_netwk_N` bits.
//! - `.routing` switches form undirected equivalence classes; `.buffer`
//!   switches form directed edges. Multi-driver nets, routing cycles, and
//!   enabled-but-undriven routes fail closed across all active components.

use crate::align::{site_flop_name, site_ram_name};
use crate::canon::{CanonDffSpec, CanonicalBuilder, Reset, SyncPriority, VerifyError, const_sig};
use crate::ice40::asc::AscFile;
use crate::ice40::bram::{
    INIT_HEX_DIGITS, RDATA_BITS, RamClocks, RamConfig, RamInput, add_ram_box, rdata_wire,
};
use crate::ice40::chipdb::{CBit, Ice40BitDb, SwitchKind, TileKind};
use crate::ice40::pcf::{Ice40Pcf, PortBitKey};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal};
use std::collections::{BTreeMap, BTreeSet};

/// Exact iCE40 LC LUT4 truth-table bit permutation (IceStorm specification):
/// logical truth-table bit `i` (`I0 + 2*I1 + 4*I2 + 8*I3`) lives at `LC_z[LUT_PERM[i]]`.
pub const LUT_PERM: [usize; 16] = [4, 14, 15, 5, 6, 16, 17, 7, 3, 13, 12, 2, 1, 11, 10, 0];

/// Decoded configuration of a single iCE40 Logic Cell (`LC_0..7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecodedLc {
    pub x: u16,
    pub y: u16,
    pub z: u8,
    pub lut_init: u16,
    pub carry_enable: bool,
    pub dff_enable: bool,
    pub set_noreset: bool,
    pub async_sr: bool,
    pub neg_clk: bool,
}

impl DecodedLc {
    pub fn is_active(&self) -> bool {
        self.lut_init != 0 || self.carry_enable || self.dff_enable
    }
}

/// Decoded result of an iCE40 `.asc` file.
#[derive(Debug, Clone)]
pub struct DecodedIce40 {
    pub netlist: Netlist,
    pub decoded_lcs: BTreeMap<(u16, u16, u8), DecodedLc>,
    pub active_switches: usize,
}

/// Decode a 20-bit `LC_z` configuration vector (plus tile-wide `neg_clk`).
pub fn decode_lc_bits(x: u16, y: u16, z: u8, bits: &[bool; 20], neg_clk: bool) -> DecodedLc {
    let mut lut_init: u16 = 0;
    for (i, &perm) in LUT_PERM.iter().enumerate() {
        if bits[perm] {
            lut_init |= 1u16 << i;
        }
    }
    DecodedLc {
        x,
        y,
        z,
        lut_init,
        carry_enable: bits[8],
        dff_enable: bits[9],
        set_noreset: bits[18],
        async_sr: bits[19],
        neg_clk,
    }
}

/// Whether `RamConfig.PowerUp` is set on a used block RAM: active-low on the
/// 1k die, active-high on 8k, 5k and u4k (IceStorm RAM tile docs and
/// `icebox_vlog`). Other dies are not supported.
fn ram_powerup_active_high(device_code: &str) -> Result<bool, VerifyError> {
    match device_code {
        "8k" | "5k" | "u4k" => Ok(true),
        "1k" => Ok(false),
        other => Err(VerifyError::Unsupported(format!(
            "block RAM on iCE40 device `{other}` (unknown RamConfig.PowerUp polarity)"
        ))),
    }
}

/// A powered-up block RAM decoded from its RAMB tile `(x, y)` and RAMT tile
/// `(x, y + 1)`.
#[derive(Debug, Clone)]
struct DecodedRam {
    x: u16,
    y: u16,
    config: RamConfig,
    clocks: RamClocks,
}

/// Row of the tile holding chipdb wire `wire` of the RAM whose RAMB tile is
/// `(x, y)`; each RAM wire lives in exactly one of the two tiles.
fn ram_wire_tile(db: &Ice40BitDb, x: u16, y: u16, wire: &str) -> Result<u16, VerifyError> {
    let has = |ty: u16| db.wire_to_net.contains_key(&(x, ty, wire.to_owned()));
    match (has(y), has(y + 1)) {
        (true, false) => Ok(y),
        (false, true) => Ok(y + 1),
        _ => Err(VerifyError::Decode(format!(
            "chipdb RAM ({x},{y}) wire `{wire}` is not in exactly one of its two tiles"
        ))),
    }
}

/// Device-specific input-enable (`IoCtrl.IE_*`) polarity: active-low on the
/// 1k die, active-high on 8k (IceStorm IO tile docs) and 5k.
fn ie_active_high(device_code: &str) -> Result<bool, VerifyError> {
    match device_code {
        "5k" | "u4k" | "8k" | "mini" => Ok(true),
        "1k" | "384" => Ok(false),
        other => Err(VerifyError::Unsupported(format!(
            "unsupported iCE40 device `{other}` (unknown IE polarity contract)"
        ))),
    }
}

/// Disjoint-set union over chipdb net IDs for bidirectional `.routing` switches.
struct UnionFind {
    parent: Vec<u32>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n as u32).collect(),
        }
    }

    fn find(&mut self, mut x: u32) -> u32 {
        while self.parent[x as usize] != x {
            let p = self.parent[x as usize];
            self.parent[x as usize] = self.parent[p as usize];
            x = p;
        }
        x
    }

    fn union(&mut self, a: u32, b: u32) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            if ra < rb {
                self.parent[rb as usize] = ra;
            } else {
                self.parent[ra as usize] = rb;
            }
        }
    }
}

/// Electrical source driving a chipdb net class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum ElectricalSource {
    PrimaryInput(NetId),
    LcOut { x: u16, y: u16, z: u8 },
    LcLout { x: u16, y: u16, z: u8 },
    LcCout { x: u16, y: u16, z: u8 },
    RamRdata { x: u16, y: u16, bit: u8 },
}

/// Independently decode an iCE40 `.asc` bitstream into a canonical [`Netlist`].
pub fn decode_asc(
    asc: &AscFile,
    db: &Ice40BitDb,
    pcf: &Ice40Pcf,
    package: &str,
    top_module: &str,
) -> Result<DecodedIce40, VerifyError> {
    if asc.device_code != db.device_code {
        return Err(VerifyError::Decode(format!(
            ".asc device `{}` does not match chipdb device `{}`",
            asc.device_code, db.device_code
        )));
    }
    let ie_is_active_high = ie_active_high(&db.device_code)?;
    let pkg_pins = db
        .packages
        .get(package)
        .ok_or_else(|| VerifyError::Decode(format!("package `{package}` not found in chipdb")))?;

    // Validate all `.extra_bit` entries fail-closed: only `padin_glb_netwk.<g>`
    // (hardwired global-buffer pad-in) is supported here.
    let mut active_padin_glbs: BTreeSet<u8> = BTreeSet::new();
    for &eb in &asc.extra_bits {
        let Some(name) = db.extra_bits.get(&eb) else {
            return Err(VerifyError::Unsupported(format!(
                ".asc contains unknown .extra_bit {} {} {}",
                eb.0, eb.1, eb.2
            )));
        };
        if let Some(rest) = name.strip_prefix("padin_glb_netwk.")
            && let Ok(g) = rest.parse::<u8>()
        {
            active_padin_glbs.insert(g);
        } else {
            return Err(VerifyError::Unsupported(format!(
                ".asc contains unsupported .extra_bit `{name}`"
            )));
        }
    }

    // 1. Validate tile grid completeness and dimensions, and initialize bit-accounting tracker.
    let mut claimed: BTreeMap<(u16, u16), Vec<Vec<bool>>> = BTreeMap::new();
    for (&coord, &expected_kind) in &db.tiles {
        let tile = asc.tiles.get(&coord).ok_or_else(|| {
            VerifyError::Decode(format!(
                ".asc missing required tile {:?} at ({}, {})",
                expected_kind, coord.0, coord.1
            ))
        })?;
        if tile.kind != expected_kind {
            return Err(VerifyError::Decode(format!(
                ".asc tile ({}, {}) has kind {:?}, expected {:?}",
                coord.0, coord.1, tile.kind, expected_kind
            )));
        }
        let desc = db.tile_bits.get(&expected_kind).ok_or_else(|| {
            VerifyError::Decode(format!("chipdb missing tile_bits for {:?}", expected_kind))
        })?;
        if tile.rows() != desc.rows || tile.cols() != desc.cols {
            return Err(VerifyError::Decode(format!(
                ".asc tile ({}, {}) has dimensions {}x{}, expected {}x{}",
                coord.0,
                coord.1,
                tile.rows(),
                tile.cols(),
                desc.rows,
                desc.cols
            )));
        }
        claimed.insert(coord, vec![vec![false; desc.cols]; desc.rows]);
    }
    for &coord in asc.tiles.keys() {
        if !db.tiles.contains_key(&coord) {
            return Err(VerifyError::Decode(format!(
                ".asc contains unexpected tile at ({}, {})",
                coord.0, coord.1
            )));
        }
    }

    let read_cbit = |coord: (u16, u16), cb: CBit| -> Result<bool, VerifyError> {
        asc.tiles
            .get(&coord)
            .ok_or_else(|| {
                VerifyError::Decode(format!(
                    "tile ({}, {}) not present in .asc",
                    coord.0, coord.1
                ))
            })?
            .get_bit(cb.row as usize, cb.col as usize)
            .ok_or_else(|| {
                VerifyError::Decode(format!(
                    "cbit B{}[{}] out of bounds in tile ({}, {})",
                    cb.row, cb.col, coord.0, coord.1
                ))
            })
    };

    let claim_cbit =
        |claimed: &mut BTreeMap<(u16, u16), Vec<Vec<bool>>>, coord: (u16, u16), cb: CBit| {
            if let Some(grid) = claimed.get_mut(&coord)
                && let Some(row) = grid.get_mut(cb.row as usize)
                && let Some(slot) = row.get_mut(cb.col as usize)
            {
                *slot = true;
            }
        };

    // 2. Claim documented UP5K default bits ONLY when the exact default pattern is present.
    if db.device_code == "5k" {
        for (&(x, y), &tk) in &db.tiles {
            let desc = &db.tile_bits[&tk];
            if matches!(y, 4 | 5 | 14 | 15 | 26 | 27) {
                for g in 0..8 {
                    let name = format!("ColBufCtrl.glb_netwk_{g}");
                    if let Some(cbits) = desc.entries.get(&name) {
                        for &cb in cbits {
                            claim_cbit(&mut claimed, (x, y), cb);
                        }
                    }
                }
            }
            if matches!(
                tk,
                TileKind::Dsp0 | TileKind::Dsp1 | TileKind::Dsp2 | TileKind::Dsp3 | TileKind::IpCon
            ) && !(x == 25 && y == 14)
            {
                let mut default_cbits = Vec::new();
                for lc_idx in 0..8 {
                    let lc_name = format!("LC_{lc_idx}");
                    if let Some(cbits) = desc.entries.get(&lc_name) {
                        for (i, &perm) in LUT_PERM.iter().enumerate() {
                            if (i % 8) >= 4
                                && let Some(&cb) = cbits.get(perm)
                            {
                                default_cbits.push(cb);
                            }
                        }
                    }
                    let casc = match tk {
                        TileKind::IpCon => format!("Cascade.IPCON_LC0{lc_idx}_inmux02_5"),
                        TileKind::Dsp0 => format!("Cascade.MULT0_LC0{lc_idx}_inmux02_5"),
                        TileKind::Dsp1 => format!("Cascade.MULT1_LC0{lc_idx}_inmux02_5"),
                        TileKind::Dsp2 => format!("Cascade.MULT2_LC0{lc_idx}_inmux02_5"),
                        TileKind::Dsp3 => format!("Cascade.MULT3_LC0{lc_idx}_inmux02_5"),
                        _ => unreachable!(),
                    };
                    if let Some(cbits) = desc.entries.get(&casc) {
                        default_cbits.extend(cbits.iter().copied());
                    }
                }
                // Only claim if ALL documented default bits are set (exact inactive UP5K default).
                let all_set = !default_cbits.is_empty()
                    && default_cbits
                        .iter()
                        .all(|&cb| read_cbit((x, y), cb).unwrap_or(false));
                if all_set {
                    for cb in default_cbits {
                        claim_cbit(&mut claimed, (x, y), cb);
                    }
                }
            }
        }
    }

    // Helper: read `ColBufCtrl.glb_netwk_{g}` gating a tile `(x, y)` via `db.colbuf`.
    let colbuf_enabled = |x: u16, y: u16, g: u8| -> Result<bool, VerifyError> {
        let Some(&(cx, cy)) = db.colbuf.get(&(x, y)) else {
            return Ok(true);
        };
        let Some(&ctk) = db.tiles.get(&(cx, cy)) else {
            return Err(VerifyError::Decode(format!(
                "colbuf controller ({cx},{cy}) for tile ({x},{y}) missing from chipdb"
            )));
        };
        let desc = &db.tile_bits[&ctk];
        let name = format!("ColBufCtrl.glb_netwk_{g}");
        let Some(cbits) = desc.entries.get(&name) else {
            return Err(VerifyError::Decode(format!(
                "colbuf controller ({cx},{cy}) missing `{name}` in tile_bits"
            )));
        };
        let mut enabled = false;
        for &cb in cbits {
            enabled |= read_cbit((cx, cy), cb)?;
        }
        Ok(enabled)
    };

    // Map `(tile_x, tile_y, net_id)` -> `glb_idx` when a net is a `glb_netwk_{g}` at that tile.
    let mut tile_net_to_glb: FxHashMap<(u16, u16, u32), u8> = FxHashMap::default();
    for (&(x, y, ref wname), &nid) in &db.wire_to_net {
        if let Some(rest) = wname.strip_prefix("glb_netwk_")
            && let Ok(g) = rest.parse::<u8>()
        {
            tile_net_to_glb.insert((x, y, nid), g);
        }
    }

    // 3. Decode all `.buffer` and `.routing` switches (full pattern matching + bounds checks).
    for &nid in db.net_segments.keys().chain(db.wire_to_net.values()) {
        if nid >= db.num_nets {
            return Err(VerifyError::Decode(format!(
                "chipdb net {nid} out of bounds (num_nets={})",
                db.num_nets
            )));
        }
    }
    for sw in &db.switches {
        if sw.dst_net >= db.num_nets || sw.rows.iter().any(|&(_, src)| src >= db.num_nets) {
            return Err(VerifyError::Decode(format!(
                "chipdb switch net ID out of bounds (num_nets={})",
                db.num_nets
            )));
        }
    }

    let mut uf = UnionFind::new(db.num_nets as usize);
    let mut active_buffers: Vec<(u32, u32)> = Vec::new(); // (src_net, dst_net)
    let mut active_net_nodes: BTreeSet<u32> = BTreeSet::new();
    let mut active_switches: usize = 0;

    for sw in &db.switches {
        if sw.cbits.len() > 32 {
            return Err(VerifyError::Decode(format!(
                "tile ({}, {}) switch dst_net={} has >32 cbits",
                sw.tile.0, sw.tile.1, sw.dst_net
            )));
        }
        let mut pattern: u32 = 0;
        for (bit_i, &cb) in sw.cbits.iter().enumerate() {
            if read_cbit(sw.tile, cb)? {
                pattern |= 1u32 << bit_i;
            }
        }
        if pattern == 0 {
            if let Some(&(_, src_net)) = sw.rows.iter().find(|&&(p, _)| p == 0) {
                active_switches += 1;
                active_net_nodes.insert(src_net);
                active_net_nodes.insert(sw.dst_net);
                match sw.kind {
                    SwitchKind::Routing => uf.union(src_net, sw.dst_net),
                    SwitchKind::Buffer => active_buffers.push((src_net, sw.dst_net)),
                }
            }
            continue;
        }
        let Some(&(_, src_net)) = sw.rows.iter().find(|&&(p, _)| p == pattern) else {
            return Err(VerifyError::Decode(format!(
                "tile ({}, {}) switch dst_net={} has illegal pattern 0b{:b}",
                sw.tile.0, sw.tile.1, sw.dst_net, pattern
            )));
        };
        active_switches += 1;
        for &cb in &sw.cbits {
            claim_cbit(&mut claimed, sw.tile, cb);
        }
        // Gate global-network branches by their `.colbuf` `ColBufCtrl.glb_netwk_N` bit!
        if let Some(&g) = tile_net_to_glb.get(&(sw.tile.0, sw.tile.1, src_net))
            && !colbuf_enabled(sw.tile.0, sw.tile.1, g)?
        {
            // Column buffer disabled: this switch cannot receive the global clock.
            // Record dst_net as having an enabled-but-undriven switch so it fails closed!
            active_net_nodes.insert(sw.dst_net);
            continue;
        }
        active_net_nodes.insert(src_net);
        active_net_nodes.insert(sw.dst_net);
        match sw.kind {
            SwitchKind::Routing => uf.union(src_net, sw.dst_net),
            SwitchKind::Buffer => active_buffers.push((src_net, sw.dst_net)),
        }
    }

    // 4. Decode all `.logic_tile` LCs, `NegClk`, `CarryInSet`, and `ColBufCtrl`.
    let mut decoded_lcs: BTreeMap<(u16, u16, u8), DecodedLc> = BTreeMap::new();
    let mut tile_carry_in_set: BTreeMap<(u16, u16), bool> = BTreeMap::new();

    for (&(x, y), &tk) in &db.tiles {
        if tk != TileKind::Logic {
            continue;
        }
        let desc = &db.tile_bits[&TileKind::Logic];
        let neg_clk = if let Some(cbits) = desc.entries.get("NegClk") {
            let mut val = false;
            for &cb in cbits {
                val |= read_cbit((x, y), cb)?;
                claim_cbit(&mut claimed, (x, y), cb);
            }
            val
        } else {
            false
        };
        let carry_in_set = if let Some(cbits) = desc.entries.get("CarryInSet") {
            let mut val = false;
            for &cb in cbits {
                val |= read_cbit((x, y), cb)?;
                claim_cbit(&mut claimed, (x, y), cb);
            }
            val
        } else {
            false
        };
        tile_carry_in_set.insert((x, y), carry_in_set);

        for g in 0..8 {
            let name = format!("ColBufCtrl.glb_netwk_{g}");
            if let Some(cbits) = desc.entries.get(&name) {
                for &cb in cbits {
                    claim_cbit(&mut claimed, (x, y), cb);
                }
            }
        }

        for z in 0u8..8 {
            let entry = format!("LC_{z}");
            let Some(cbits) = desc.entries.get(&entry) else {
                continue;
            };
            if cbits.len() != 20 {
                return Err(VerifyError::Decode(format!(
                    "chipdb logic_tile_bits `{entry}` has {} bits, expected 20",
                    cbits.len()
                )));
            }
            let mut lc_bits = [false; 20];
            for (i, &cb) in cbits.iter().enumerate() {
                lc_bits[i] = read_cbit((x, y), cb)?;
                claim_cbit(&mut claimed, (x, y), cb);
            }
            let lc = decode_lc_bits(x, y, z, &lc_bits, neg_clk);
            decoded_lcs.insert((x, y, z), lc);
        }
    }

    // 4b. Decode block RAM tile pairs. `RamConfig.PowerUp` (RAMB) says whether
    //     the RAM is used; a used RAM's width comes from `RamConfig.CBIT_*`
    //     (RAMT) and each port's clock polarity from the `NegClk` bit of the
    //     tile that holds that port's clock wire. Bits of unused RAMs and
    //     `RamCascade.*` stay unclaimed and fail closed below.
    let mut decoded_rams: Vec<DecodedRam> = Vec::new();
    for (&(x, y), &tk) in &db.tiles {
        if tk != TileKind::RamB {
            continue;
        }
        if db.tiles.get(&(x, y + 1)) != Some(&TileKind::RamT) {
            return Err(VerifyError::Decode(format!(
                "chipdb RAMB tile ({x},{y}) has no RAMT tile above it"
            )));
        }
        let entry_bits = |coord: (u16, u16), kind: TileKind, name: &str| {
            db.tile_bits[&kind]
                .entries
                .get(name)
                .filter(|cbits| cbits.len() == 1)
                .map(|cbits| (coord, cbits[0]))
                .ok_or_else(|| {
                    VerifyError::Decode(format!("chipdb {kind:?} tile_bits missing 1-bit `{name}`"))
                })
        };
        let (ramb, ramt) = ((x, y), (x, y + 1));
        let powerup = entry_bits(ramb, TileKind::RamB, "RamConfig.PowerUp")?;
        claim_cbit(&mut claimed, powerup.0, powerup.1);
        for (coord, kind) in [(ramb, TileKind::RamB), (ramt, TileKind::RamT)] {
            for g in 0..8 {
                let name = format!("ColBufCtrl.glb_netwk_{g}");
                if let Some(cbits) = db.tile_bits[&kind].entries.get(&name) {
                    for &cb in cbits {
                        claim_cbit(&mut claimed, coord, cb);
                    }
                }
            }
        }
        let used = read_cbit(powerup.0, powerup.1)? == ram_powerup_active_high(&db.device_code)?;
        if !used {
            continue;
        }
        let mut read_used = |(coord, cb): ((u16, u16), CBit)| -> Result<bool, VerifyError> {
            claim_cbit(&mut claimed, coord, cb);
            read_cbit(coord, cb)
        };
        let mut cbit = [false; 4];
        for (i, slot) in cbit.iter_mut().enumerate() {
            *slot = read_used(entry_bits(
                ramt,
                TileKind::RamT,
                &format!("RamConfig.CBIT_{i}"),
            )?)?;
        }
        let neg_clk_of = |wire: &str| -> Result<((u16, u16), CBit), VerifyError> {
            if ram_wire_tile(db, x, y, wire)? == y {
                entry_bits(ramb, TileKind::RamB, "NegClk")
            } else {
                entry_bits(ramt, TileKind::RamT, "NegClk")
            }
        };
        let (neg_w_bit, neg_r_bit) = (neg_clk_of("ram/WCLK")?, neg_clk_of("ram/RCLK")?);
        if neg_w_bit == neg_r_bit {
            return Err(VerifyError::Decode(format!(
                "chipdb RAM ({x},{y}) has WCLK and RCLK in the same tile"
            )));
        }
        let clocks = RamClocks {
            neg_write: read_used(neg_w_bit)?,
            neg_read: read_used(neg_r_bit)?,
        };
        let init = match asc.ram_data.get(&ramb) {
            Some(rows) => rows.clone(),
            None => std::array::from_fn(|_| "0".repeat(INIT_HEX_DIGITS)),
        };
        decoded_rams.push(DecodedRam {
            x,
            y,
            config: RamConfig {
                read_mode: u8::from(cbit[2]) | (u8::from(cbit[3]) << 1),
                write_mode: u8::from(cbit[0]) | (u8::from(cbit[1]) << 1),
                init,
            },
            clocks,
        });
    }
    for &(x, y) in asc.ram_data.keys() {
        if !decoded_rams.iter().any(|r| (r.x, r.y) == (x, y)) {
            return Err(VerifyError::Unsupported(format!(
                ".ram_data {x} {y} does not belong to a powered-up block RAM"
            )));
        }
    }

    // 5. Decode all `.io_tile` pads and bind PCF ports.
    let mut pcf_site_to_port: BTreeMap<(u16, u16, u8), PortBitKey> = BTreeMap::new();
    for (port_key, pin_name) in &pcf.port_to_pin {
        let &site = pkg_pins.get(pin_name).ok_or_else(|| {
            VerifyError::Decode(format!(
                "PCF pin `{pin_name}` for port `{}[{}]` not found in package `{package}`",
                port_key.port, port_key.bit
            ))
        })?;
        if pcf_site_to_port.insert(site, port_key.clone()).is_some() {
            return Err(VerifyError::Decode(format!(
                "multiple PCF ports map to IO site {site:?}"
            )));
        }
    }

    let mut io_sites: BTreeMap<(u16, u16, u8), (u8, bool)> = BTreeMap::new(); // (pin_type, input_enabled)
    for (&(x, y), &tk) in &db.tiles {
        if tk != TileKind::Io {
            continue;
        }
        let desc = &db.tile_bits[&TileKind::Io];
        for name in [
            "IoCtrl.IE_0",
            "IoCtrl.IE_1",
            "IoCtrl.REN_0",
            "IoCtrl.REN_1",
            "IoCtrl.cf_bit_35",
            "IoCtrl.cf_bit_39",
        ] {
            if let Some(cbits) = desc.entries.get(name) {
                for &cb in cbits {
                    claim_cbit(&mut claimed, (x, y), cb);
                }
            }
        }
        for g in 0..8 {
            let name = format!("ColBufCtrl.glb_netwk_{g}");
            if let Some(cbits) = desc.entries.get(&name) {
                for &cb in cbits {
                    claim_cbit(&mut claimed, (x, y), cb);
                }
            }
        }
        for z in 0u8..2 {
            let mut pin_type: u8 = 0;
            for i in 0u8..6 {
                let entry = format!("IOB_{z}.PINTYPE_{i}");
                if let Some(cbits) = desc.entries.get(&entry) {
                    let mut val = false;
                    for &cb in cbits {
                        val |= read_cbit((x, y), cb)?;
                        claim_cbit(&mut claimed, (x, y), cb);
                    }
                    if val {
                        pin_type |= 1u8 << i;
                    }
                }
            }
            let input_enabled = if let Some(&(erx, ery, erz)) = db.ieren.get(&(x, y, z)) {
                let ie_entry = format!("IoCtrl.IE_{erz}");
                let cbits = desc.entries.get(&ie_entry).ok_or_else(|| {
                    VerifyError::Decode(format!("chipdb io_tile_bits missing `{ie_entry}`"))
                })?;
                let mut raw_ie = false;
                for &cb in cbits {
                    raw_ie |= read_cbit((erx, ery), cb)?;
                }
                if ie_is_active_high { raw_ie } else { !raw_ie }
            } else {
                db.ieren.is_empty()
            };
            io_sites.insert((x, y, z), (pin_type, input_enabled));
        }
    }

    // 6. Full bit accounting: reject ANY unexplained `1` bit in ANY tile.
    for (&(x, y), tile) in &asc.tiles {
        let claim_grid = &claimed[&(x, y)];
        for (r, row) in tile.bits.iter().enumerate() {
            for (c, &bit) in row.iter().enumerate() {
                if bit && !claim_grid[r][c] {
                    return Err(VerifyError::Unsupported(format!(
                        "unexplained set config bit at {:?} tile ({x},{y}) B{r}[{c}]",
                        tile.kind
                    )));
                }
            }
        }
    }

    // 7. Build directed routing graph over union-find net equivalence classes.
    //    - Active `.buffer` switches
    //    - Fixed vertical carry link: `(x, y-1) lutff_7/cout` -> `(x, y) carry_in`
    //      (which only reaches `carry_in_mux` if the programmable `carry_in -> carry_in_mux` switch is ON!)
    //    - Fabric-to-global buffers: `fabout` -> `glb_netwk_{g}` via `.gbufin`
    let mut rev_edges: FxHashMap<u32, Vec<u32>> = FxHashMap::default();
    let mut has_active_switch_to: FxHashSet<u32> = FxHashSet::default();
    for &(src, dst) in &active_buffers {
        let r_src = uf.find(src);
        let r_dst = uf.find(dst);
        has_active_switch_to.insert(r_dst);
        if r_src != r_dst {
            rev_edges.entry(r_dst).or_default().push(r_src);
        }
    }

    for (&(x, y), &tk) in &db.tiles {
        if tk == TileKind::Logic
            && y > 0
            && let (Some(&below_cout), Some(&cur_carry_in)) = (
                db.wire_to_net.get(&(x, y - 1, "lutff_7/cout".to_owned())),
                db.wire_to_net.get(&(x, y, "carry_in".to_owned())),
            )
        {
            let r_src = uf.find(below_cout);
            let r_dst = uf.find(cur_carry_in);
            if r_src != r_dst {
                rev_edges.entry(r_dst).or_default().push(r_src);
            }
        }
    }

    for (&(gx, gy), &glb_idx) in &db.gbufin {
        if let Some(&fabout_net) = db.wire_to_net.get(&(gx, gy, "fabout".to_owned())) {
            let glb_name = format!("glb_netwk_{glb_idx}");
            if let Some(&glb_net) = db.wire_to_net.get(&(gx, gy, glb_name)) {
                let r_src = uf.find(fabout_net);
                let r_dst = uf.find(glb_net);
                if r_src != r_dst {
                    rev_edges.entry(r_dst).or_default().push(r_src);
                }
            }
        }
    }

    // 8. Register primary I/O ports and collect electrical sources.
    let mut builder = CanonicalBuilder::new(top_module);
    let mut class_sources: BTreeMap<u32, Vec<ElectricalSource>> = BTreeMap::new();
    let mut register_source = |net_id: u32, src: ElectricalSource, uf: &mut UnionFind| {
        let root = uf.find(net_id);
        let entry = class_sources.entry(root).or_default();
        if !entry.contains(&src) {
            entry.push(src);
        }
    };

    let mut input_ports: BTreeMap<String, BTreeMap<usize, Signal>> = BTreeMap::new();
    let mut output_port_sites: BTreeMap<String, BTreeMap<usize, (u16, u16, u8)>> = BTreeMap::new();
    let mut output_only_din_nets: Vec<((u16, u16, u8), u32)> = Vec::new();

    for (&site, &(pin_type, input_enabled)) in &io_sites {
        let bound_port = pcf_site_to_port.get(&site);
        match pin_type {
            0b000000 => {
                if let Some(p) = bound_port {
                    return Err(VerifyError::Decode(format!(
                        "PCF-bound IO site {site:?} (`{}[{}]`) has inactive PIN_TYPE=000000",
                        p.port, p.bit
                    )));
                }
            }
            0b000001 => {
                // Simple input pad.
                let Some(p) = bound_port else {
                    return Err(VerifyError::Decode(format!(
                        "active input IO site {site:?} is not bound in PCF"
                    )));
                };
                if !input_enabled {
                    return Err(VerifyError::Decode(format!(
                        "input IO site {site:?} (`{}[{}]`) has disabled input buffer (IE)",
                        p.port, p.bit
                    )));
                }
                let net_name = if p.bit == 0 {
                    p.port.clone()
                } else {
                    format!("{}[{}]", p.port, p.bit)
                };
                let pi_net = builder.add_net(net_name);
                input_ports
                    .entry(p.port.clone())
                    .or_default()
                    .insert(p.bit, Signal::Net(pi_net));

                let wire_name = format!("io_{}/D_IN_0", site.2);
                if let Some(&chip_net) = db.wire_to_net.get(&(site.0, site.1, wire_name)) {
                    register_source(chip_net, ElectricalSource::PrimaryInput(pi_net), &mut uf);
                }
                if let Some(&g) = db.gbufpin.get(&site)
                    && active_padin_glbs.contains(&g)
                {
                    let glb_name = format!("glb_netwk_{g}");
                    if let Some(&glb_net) =
                        db.wire_to_net
                            .get(&(site.0, site.1, glb_name.clone()))
                            .or_else(|| {
                                db.gbufin.iter().find(|&(_, &gi)| gi == g).and_then(
                                    |(&(gx, gy), _)| {
                                        db.wire_to_net.get(&(gx, gy, glb_name.clone()))
                                    },
                                )
                            })
                    {
                        register_source(glb_net, ElectricalSource::PrimaryInput(pi_net), &mut uf);
                    }
                }
            }
            0b011000 | 0b011001 => {
                // Simple always-driven output pad (`011000` or nextpnr's `011001` with unused input).
                let Some(p) = bound_port else {
                    return Err(VerifyError::Decode(format!(
                        "active output IO site {site:?} is not bound in PCF"
                    )));
                };
                output_port_sites
                    .entry(p.port.clone())
                    .or_default()
                    .insert(p.bit, site);
                if pin_type == 0b011001
                    && let Some(&din_net) =
                        db.wire_to_net
                            .get(&(site.0, site.1, format!("io_{}/D_IN_0", site.2)))
                {
                    output_only_din_nets.push((site, din_net));
                }
            }
            other => {
                return Err(VerifyError::Unsupported(format!(
                    "IO site {site:?} uses unsupported PIN_TYPE={other:06b}"
                )));
            }
        }
    }

    // Ensure `011001` output pads do not actually feed internal fabric routing via `D_IN_0`.
    for (site, din_net) in output_only_din_nets {
        let root = uf.find(din_net);
        let used_as_src = active_buffers.iter().any(|&(s, _)| uf.find(s) == root);
        if used_as_src {
            return Err(VerifyError::Unsupported(format!(
                "output IO site {site:?} (PIN_TYPE=011001) feeds fabric via D_IN_0 (bidirectional I/O unsupported)"
            )));
        }
    }

    // Ensure every PCF port was realized on an IO tile.
    for (site, p) in &pcf_site_to_port {
        if !io_sites.contains_key(site) {
            return Err(VerifyError::Decode(format!(
                "PCF port `{}[{}]` maps to non-IO site {site:?}",
                p.port, p.bit
            )));
        }
    }

    // Register LC output sources for active LCs and any LC whose output wire is
    // actually routed (an all-zero LUT_INIT still drives constant 0 in hardware).
    let mut materialized_lcs: BTreeSet<(u16, u16, u8)> = BTreeSet::new();
    for (&(x, y, z), lc) in &decoded_lcs {
        let out_net = db
            .wire_to_net
            .get(&(x, y, format!("lutff_{z}/out")))
            .copied();
        let lout_net = db
            .wire_to_net
            .get(&(x, y, format!("lutff_{z}/lout")))
            .copied();
        let cout_net = db
            .wire_to_net
            .get(&(x, y, format!("lutff_{z}/cout")))
            .copied();
        let routed = out_net.is_some_and(|n| active_net_nodes.contains(&n))
            || lout_net.is_some_and(|n| active_net_nodes.contains(&n))
            || cout_net.is_some_and(|n| active_net_nodes.contains(&n));
        if !lc.is_active() && !routed {
            continue;
        }
        materialized_lcs.insert((x, y, z));
        if let Some(net) = out_net {
            register_source(net, ElectricalSource::LcOut { x, y, z }, &mut uf);
        }
        if let Some(net) = lout_net {
            register_source(net, ElectricalSource::LcLout { x, y, z }, &mut uf);
        }
        if let Some(net) = cout_net
            && (lc.carry_enable || active_net_nodes.contains(&net))
        {
            register_source(net, ElectricalSource::LcCout { x, y, z }, &mut uf);
        }
    }

    // Register block RAM read-data outputs.
    for ram in &decoded_rams {
        for bit in 0..RDATA_BITS {
            let wire = rdata_wire(bit);
            let tile_y = ram_wire_tile(db, ram.x, ram.y, &wire)?;
            let net = db.wire_to_net[&(ram.x, tile_y, wire)];
            register_source(
                net,
                ElectricalSource::RamRdata {
                    x: ram.x,
                    y: ram.y,
                    bit,
                },
                &mut uf,
            );
        }
    }

    // Helper: trace a net class root back through `rev_edges` to its driving sources.
    let trace_root = |start_root: u32,
                      rev_edges: &FxHashMap<u32, Vec<u32>>,
                      class_sources: &BTreeMap<u32, Vec<ElectricalSource>>|
     -> Result<BTreeSet<ElectricalSource>, VerifyError> {
        let mut visited: FxHashSet<u32> = FxHashSet::default();
        let mut active_path: FxHashSet<u32> = FxHashSet::default();
        let mut found_sources: BTreeSet<ElectricalSource> = BTreeSet::new();

        #[allow(clippy::items_after_statements)]
        fn dfs(
            node: u32,
            rev_edges: &FxHashMap<u32, Vec<u32>>,
            class_sources: &BTreeMap<u32, Vec<ElectricalSource>>,
            visited: &mut FxHashSet<u32>,
            active_path: &mut FxHashSet<u32>,
            found_sources: &mut BTreeSet<ElectricalSource>,
        ) -> Result<(), VerifyError> {
            if !active_path.insert(node) {
                return Err(VerifyError::Decode(
                    "routing cycle detected in .asc switch graph".into(),
                ));
            }
            if let Some(srcs) = class_sources.get(&node) {
                for &s in srcs {
                    found_sources.insert(s);
                }
            }
            if visited.insert(node)
                && let Some(preds) = rev_edges.get(&node)
            {
                for &p in preds {
                    dfs(
                        p,
                        rev_edges,
                        class_sources,
                        visited,
                        active_path,
                        found_sources,
                    )?;
                }
            }
            active_path.remove(&node);
            Ok(())
        }

        dfs(
            start_root,
            rev_edges,
            class_sources,
            &mut visited,
            &mut active_path,
            &mut found_sources,
        )?;
        Ok(found_sources)
    };

    // Validate ALL active routing components globally for cycles, multi-driver
    // conflicts, and detached enabled-but-undriven switches.
    let mut checked_roots: FxHashSet<u32> = FxHashSet::default();
    for &nid in &active_net_nodes {
        let root = uf.find(nid);
        if checked_roots.insert(root) {
            let srcs = trace_root(root, &rev_edges, &class_sources)?;
            if srcs.is_empty() {
                return Err(VerifyError::Decode(format!(
                    "active routing net class {root} has an enabled switch with no electrical driver"
                )));
            }
            if srcs.len() > 1 {
                return Err(VerifyError::Decode(format!(
                    "active routing net class {root} has {} conflicting drivers",
                    srcs.len()
                )));
            }
        }
    }

    // Helper: trace a specific sink wire, failing closed if an active switch drives an undriven net.
    let trace_wire = |x: u16,
                      y: u16,
                      wire_name: &str,
                      uf: &mut UnionFind|
     -> Result<Option<ElectricalSource>, VerifyError> {
        let Some(&start_net) = db.wire_to_net.get(&(x, y, wire_name.to_owned())) else {
            return Ok(None);
        };
        let start_root = uf.find(start_net);
        let found_sources = trace_root(start_root, &rev_edges, &class_sources)?;
        match found_sources.len() {
            0 => {
                if has_active_switch_to.contains(&start_root)
                    || active_net_nodes.contains(&start_net)
                {
                    return Err(VerifyError::Decode(format!(
                        "wire ({x},{y}) `{wire_name}` has an enabled routing switch with no electrical driver"
                    )));
                }
                Ok(None)
            }
            1 => Ok(found_sources.into_iter().next()),
            n => Err(VerifyError::Decode(format!(
                "wire ({x},{y}) `{wire_name}` has {n} conflicting drivers"
            ))),
        }
    };

    // 9. Pre-allocate canonical nets for all materialized LC outputs (`lut_out`, `dff_q`, `cout`).
    let mut lc_lut_nets: BTreeMap<(u16, u16, u8), NetId> = BTreeMap::new();
    let mut lc_out_nets: BTreeMap<(u16, u16, u8), NetId> = BTreeMap::new();
    let mut lc_cout_nets: BTreeMap<(u16, u16, u8), NetId> = BTreeMap::new();

    for &(x, y, z) in &materialized_lcs {
        let lc = decoded_lcs[&(x, y, z)];
        let lut_net = builder.add_net(format!("lc_{x}_{y}_{z}_lout"));
        lc_lut_nets.insert((x, y, z), lut_net);
        if lc.dff_enable {
            let q_net = builder.add_net(format!("lc_{x}_{y}_{z}_q"));
            lc_out_nets.insert((x, y, z), q_net);
        } else {
            lc_out_nets.insert((x, y, z), lut_net);
        }
        let cout_routed = db
            .wire_to_net
            .get(&(x, y, format!("lutff_{z}/cout")))
            .is_some_and(|n| active_net_nodes.contains(n));
        if lc.carry_enable || cout_routed {
            let cout_net = builder.add_net(format!("lc_{x}_{y}_{z}_cout"));
            lc_cout_nets.insert((x, y, z), cout_net);
        }
    }

    let mut ram_rdata_nets: BTreeMap<(u16, u16), [NetId; RDATA_BITS as usize]> = BTreeMap::new();
    for ram in &decoded_rams {
        let (x, y) = (ram.x, ram.y);
        let nets = std::array::from_fn(|bit| builder.add_net(format!("ram_{x}_{y}_rdata_{bit}")));
        ram_rdata_nets.insert((x, y), nets);
    }

    let source_to_signal = |src: ElectricalSource| -> Result<Signal, VerifyError> {
        match src {
            ElectricalSource::PrimaryInput(n) => Ok(Signal::Net(n)),
            ElectricalSource::LcOut { x, y, z } => Ok(Signal::Net(lc_out_nets[&(x, y, z)])),
            ElectricalSource::LcLout { x, y, z } => Ok(Signal::Net(lc_lut_nets[&(x, y, z)])),
            ElectricalSource::LcCout { x, y, z } => Ok(Signal::Net(lc_cout_nets[&(x, y, z)])),
            ElectricalSource::RamRdata { x, y, bit } => {
                Ok(Signal::Net(ram_rdata_nets[&(x, y)][bit as usize]))
            }
        }
    };

    // 10. Emit canonical LUT4, carry, and DFF cells for every materialized LC.
    for &(x, y, z) in &materialized_lcs {
        let lc = decoded_lcs[&(x, y, z)];
        let mut inputs = [Signal::Const(ConstBit::Zero); 4];
        for (i, slot) in inputs.iter_mut().enumerate() {
            let wire = format!("lutff_{z}/in_{i}");
            if let Some(src) = trace_wire(x, y, &wire, &mut uf)? {
                *slot = source_to_signal(src)?;
            }
        }

        let lut_net = lc_lut_nets[&(x, y, z)];
        builder.add_lut_to(format!("LUT_X{x}_Y{y}_Z{z}"), &inputs, lc.lut_init, lut_net)?;

        if let Some(&cout_net) = lc_cout_nets.get(&(x, y, z)) {
            if lc.carry_enable {
                let cin = if z == 0 {
                    if tile_carry_in_set.get(&(x, y)).copied().unwrap_or(false) {
                        const_sig(true)
                    } else if let Some(src) = trace_wire(x, y, "carry_in_mux", &mut uf)? {
                        source_to_signal(src)?
                    } else {
                        const_sig(false)
                    }
                } else if let Some(&prev_cout) = lc_cout_nets.get(&(x, y, z - 1)) {
                    Signal::Net(prev_cout)
                } else {
                    const_sig(false)
                };
                builder.add_maj3_to(
                    format!("CARRY_X{x}_Y{y}_Z{z}"),
                    inputs[1],
                    inputs[2],
                    cin,
                    cout_net,
                )?;
            } else {
                // Disabled carry outputs 0 in iCE40 hardware.
                builder.add_buf_to(
                    format!("CARRY_OFF_X{x}_Y{y}_Z{z}"),
                    const_sig(false),
                    cout_net,
                )?;
            }
        }

        if lc.dff_enable {
            let clk_src = trace_wire(x, y, "lutff_global/clk", &mut uf)?.ok_or_else(|| {
                VerifyError::Decode(format!(
                    "DFF at LC ({x},{y},{z}) has no routed clock (`lutff_global/clk`)"
                ))
            })?;
            let clk = source_to_signal(clk_src)?;
            let ce = match trace_wire(x, y, "lutff_global/cen", &mut uf)? {
                Some(src) => Some(source_to_signal(src)?),
                None => None, // Unrouted CEN defaults to 1.
            };
            let sr = match trace_wire(x, y, "lutff_global/s_r", &mut uf)? {
                Some(src) => Some(source_to_signal(src)?),
                None => None, // Unrouted S/R defaults to 0.
            };
            let q_net = lc_out_nets[&(x, y, z)];
            builder.add_canon_dff(CanonDffSpec {
                hier_name: site_flop_name(x, y, z),
                q_net,
                d: Signal::Net(lut_net),
                clk,
                neg_clk: lc.neg_clk,
                ce,
                reset: Reset::new(sr, lc.set_noreset, lc.async_sr, SyncPriority::CeGatesSr),
                init_val: false,
            })?;
        }
    }

    // 10b. Emit one canonical box per powered-up block RAM.
    for ram in &decoded_rams {
        let (x, y) = (ram.x, ram.y);
        let mut inputs = BTreeMap::new();
        for input in RamInput::all() {
            let wire = input.wire();
            let tile_y = ram_wire_tile(db, x, y, &wire)?;
            if let Some(src) = trace_wire(x, tile_y, &wire, &mut uf)? {
                inputs.insert(input.pin(), source_to_signal(src)?);
            }
        }
        add_ram_box(
            &mut builder,
            &site_ram_name(x, y),
            &ram.config,
            ram.clocks,
            inputs,
            &ram_rdata_nets[&(x, y)],
        )?;
    }

    // 11. Emit top-level primary input and output ports.
    for (name, bit_map) in input_ports {
        let width = bit_map.keys().next_back().map_or(0, |&m| m + 1);
        let mut bits = Vec::with_capacity(width);
        for i in 0..width {
            let sig = *bit_map.get(&i).ok_or_else(|| {
                VerifyError::Decode(format!("input port `{name}` missing bit {i} in PCF"))
            })?;
            bits.push(sig);
        }
        builder.add_top_port(name, PortDir::Input, bits);
    }

    for (name, bit_map) in output_port_sites {
        let width = bit_map.keys().next_back().map_or(0, |&m| m + 1);
        let mut bits = Vec::with_capacity(width);
        for i in 0..width {
            let &(ox, oy, oz) = bit_map.get(&i).ok_or_else(|| {
                VerifyError::Decode(format!("output port `{name}` missing bit {i} in PCF"))
            })?;
            let wire = format!("io_{oz}/D_OUT_0");
            let sig = match trace_wire(ox, oy, &wire, &mut uf)? {
                Some(src) => source_to_signal(src)?,
                None => Signal::Const(ConstBit::Zero),
            };
            bits.push(sig);
        }
        builder.add_top_port(name, PortDir::Output, bits);
    }

    Ok(DecodedIce40 {
        netlist: builder.into_netlist(),
        decoded_lcs,
        active_switches,
    })
}
