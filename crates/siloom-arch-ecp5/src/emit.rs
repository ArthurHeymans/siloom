//! Lattice ECP5 Project Trellis `.config` emitter (`ecppack`-compatible text format).

use crate::arch::check_ecp5_tile_legality;
use crate::device::Ecp5Db;
use crate::lpf::{Ecp5Lpf, io_type_vccio_mv, vccio_mv_to_trellis};
use crate::pack::parse_lut_init;
use rustc_hash::FxHashMap;
use siloom_ir::{CellId, NetId, Signal};
use siloom_pack::{BitstreamEmitter, EmitError};
use siloom_physdb::{DeviceView, PackedDesign, PipId, PlacedRouted, TileCoord, WireId};
use std::collections::BTreeMap;
use std::fmt::Write as _;

#[derive(Debug, Default, Clone)]
struct TileCfg {
    arcs: BTreeMap<String, String>,
    enums: BTreeMap<String, String>,
    words: BTreeMap<String, String>,
}

impl TileCfg {
    fn is_empty(&self) -> bool {
        self.arcs.is_empty() && self.enums.is_empty() && self.words.is_empty()
    }

    fn set_arc(&mut self, tile: &str, sink: &str, src: &str) -> Result<(), EmitError> {
        if let Some(prev) = self.arcs.get(sink) {
            if prev != src {
                return Err(EmitError::Failed(format!(
                    "arc conflict in tile `{tile}` for sink `{sink}`: `{prev}` vs `{src}`"
                )));
            }
            return Ok(());
        }
        self.arcs.insert(sink.to_owned(), src.to_owned());
        Ok(())
    }

    fn set_enum(&mut self, tile: &str, name: &str, val: &str) -> Result<(), EmitError> {
        if let Some(prev) = self.enums.get(name) {
            if prev != val {
                return Err(EmitError::Failed(format!(
                    "enum conflict in tile `{tile}` for `{name}`: `{prev}` vs `{val}`"
                )));
            }
            return Ok(());
        }
        self.enums.insert(name.to_owned(), val.to_owned());
        Ok(())
    }

    fn set_word(&mut self, tile: &str, name: &str, bits: &str) -> Result<(), EmitError> {
        if let Some(prev) = self.words.get(name) {
            if prev != bits {
                return Err(EmitError::Failed(format!(
                    "word conflict in tile `{tile}` for `{name}`: `{prev}` vs `{bits}`"
                )));
            }
            return Ok(());
        }
        self.words.insert(name.to_owned(), bits.to_owned());
        Ok(())
    }
}

/// Emits `ecppack`-compatible Project Trellis text `.config` output with full
/// arc/enum/word conflict checking and deterministic ordering.
pub struct Ecp5Emitter<'a> {
    pub device: &'a dyn Ecp5Db,
    pub base_config: Option<&'a str>,
    pub lpf: Option<&'a Ecp5Lpf>,
}

impl<'a> Ecp5Emitter<'a> {
    pub fn new(device: &'a dyn Ecp5Db) -> Self {
        Self {
            device,
            base_config: None,
            lpf: None,
        }
    }

    pub fn with_lpf(mut self, lpf: &'a Ecp5Lpf) -> Self {
        self.lpf = Some(lpf);
        self
    }

    pub fn with_base_config(mut self, base_config: &'a str) -> Self {
        self.base_config = Some(base_config);
        self
    }
}

fn set_sysconfig(
    sysconfig: &mut BTreeMap<String, String>,
    key: &str,
    val: &str,
) -> Result<(), EmitError> {
    if let Some(prev) = sysconfig.get(key) {
        if prev != val {
            return Err(EmitError::Failed(format!(
                "sysconfig conflict for `{key}`: `{prev}` vs `{val}`"
            )));
        }
        return Ok(());
    }
    sysconfig.insert(key.to_owned(), val.to_owned());
    Ok(())
}

fn parse_base_config(
    expected_device: &str,
    src: &str,
    tiles: &mut BTreeMap<String, TileCfg>,
    sysconfig: &mut BTreeMap<String, String>,
) -> Result<(), EmitError> {
    let mut cur_tile: Option<String> = None;
    for (idx, raw) in src.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty()
            || line.starts_with('#')
            || line == ".comment"
            || line.starts_with(".comment ")
        {
            continue;
        }
        if let Some(dev_name) = line.strip_prefix(".device ") {
            let dev_name = dev_name.trim();
            if dev_name != expected_device {
                return Err(EmitError::Failed(format!(
                    "base_config `.device {dev_name}` does not match target device `{expected_device}`"
                )));
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix(".sysconfig ") {
            let toks: Vec<&str> = rest.split_whitespace().collect();
            if toks.len() != 2 {
                return Err(EmitError::Failed(format!(
                    "malformed base_config .sysconfig at line {}: `{line}`",
                    idx + 1
                )));
            }
            set_sysconfig(sysconfig, toks[0], toks[1])?;
            continue;
        }
        if let Some(rest) = line.strip_prefix(".tile ") {
            let tname = rest.trim();
            if tname.is_empty() {
                return Err(EmitError::Failed(format!(
                    "empty `.tile` header in base_config at line {}",
                    idx + 1
                )));
            }
            cur_tile = Some(tname.to_owned());
            continue;
        }
        if line.starts_with('.') {
            return Err(EmitError::Failed(format!(
                "unsupported base_config directive at line {}: `{line}`",
                idx + 1
            )));
        }
        let Some(tile_name) = cur_tile.as_deref() else {
            return Err(EmitError::Failed(format!(
                "base_config line {} outside `.tile` block: `{line}`",
                idx + 1
            )));
        };
        let entry = tiles.entry(tile_name.to_owned()).or_default();
        if let Some(rest) = line.strip_prefix("arc:") {
            let toks: Vec<&str> = rest.split_whitespace().collect();
            if toks.len() != 2 {
                return Err(EmitError::Failed(format!(
                    "malformed base_config arc at line {}: `{line}`",
                    idx + 1
                )));
            }
            entry.set_arc(tile_name, toks[0], toks[1])?;
        } else if let Some(rest) = line.strip_prefix("enum:") {
            let toks: Vec<&str> = rest.split_whitespace().collect();
            if toks.len() != 2 {
                return Err(EmitError::Failed(format!(
                    "malformed base_config enum at line {}: `{line}`",
                    idx + 1
                )));
            }
            entry.set_enum(tile_name, toks[0], toks[1])?;
        } else if let Some(rest) = line.strip_prefix("word:") {
            let toks: Vec<&str> = rest.split_whitespace().collect();
            if toks.len() != 2 {
                return Err(EmitError::Failed(format!(
                    "malformed base_config word at line {}: `{line}`",
                    idx + 1
                )));
            }
            entry.set_word(tile_name, toks[0], toks[1])?;
        } else {
            return Err(EmitError::Failed(format!(
                "unsupported base_config entry at line {}: `{line}`",
                idx + 1
            )));
        }
    }
    Ok(())
}

/// Follow fixed uphill connections from a PIO `T` pin wire (e.g. `PADDTA_PIO` <- `JPADDTA` <- `JB0`)
/// to find the actual CIB source wire and its owning CIB tile.
fn find_upstream_cib_tie(device: &dyn Ecp5Db, start_wire: WireId) -> Option<(&str, &str)> {
    let mut cur = start_wire;
    let mut visited = [WireId(u32::MAX); 8];
    for step in 0..visited.len() {
        visited[step] = cur;
        let mut next: Option<WireId> = None;
        for i in 0..device.num_pips() {
            let pid = PipId(i as u32);
            if device.pip_is_fixed(pid) && device.pip_dst(pid) == Some(cur) {
                next = device.pip_src(pid);
                break;
            }
        }
        let Some(src) = next else {
            break;
        };
        if visited.contains(&src) {
            break;
        }
        cur = src;
    }
    let coord = device.wire_coord(cur)?;
    let cib_tile = device.cib_tile_at(coord)?;
    let wname = device.wire_local_name(cur)?;
    Some((cib_tile, wname))
}

fn find_routed_line(
    device: &dyn Ecp5Db,
    pr: &PlacedRouted,
    net: NetId,
    tile_name: &str,
    mux_sink: &str,
    prefix: &str,
) -> Option<usize> {
    let pips = pr.net_pips.get(&net)?;
    for &pid in pips {
        if device.pip_tile_name(pid) != Some(tile_name) {
            continue;
        }
        if let Some((dst, src)) = device.pip_arc(pid)
            && dst == mux_sink
            && let Some(idx_str) = src.strip_prefix(prefix)
            && let Ok(idx) = idx_str.parse::<usize>()
        {
            return Some(idx);
        }
    }
    None
}

/// Format a 9-bit `DP16KD` WID in Trellis's bit-reversed word order.
fn format_bit_reversed_wid9(wid: u16) -> String {
    let mut s = String::with_capacity(9);
    for bit in 0..9u16 {
        s.push(if ((wid >> bit) & 1) != 0 { '1' } else { '0' });
    }
    s
}

/// Format a DCCA BEL name (e.g. Trellis `"TDCC0"`, `"BDCC1"`, `"LDCC0"`, `"RDCC0"`,
/// or `"DCCT0"` / `"DCC_T0"`) into Trellis's `"DCC_<side><idx>"` enum prefix.
fn format_dcc_enum_prefix(bel_name: &str) -> String {
    if bel_name.starts_with("DCC_") {
        bel_name.to_owned()
    } else if let Some(rest) = bel_name.strip_prefix("DCC") {
        format!("DCC_{rest}")
    } else if bel_name.len() >= 5
        && matches!(bel_name.as_bytes()[0], b'T' | b'B' | b'L' | b'R')
        && bel_name[1..].starts_with("DCC")
    {
        let side = &bel_name[..1];
        let idx = &bel_name[4..];
        format!("DCC_{side}{idx}")
    } else {
        bel_name.to_owned()
    }
}

/// Parse `INITVAL_00`..`INITVAL_3F` hex parameters into Trellis's 2,048 × 9-bit BRAM words.
///
/// Matches nextpnr `ecp5/bitstream.cc`: each `INITVAL_*` holds 16 groups of 20 bits
/// (18 data bits = two 9-bit words, followed by 2 padding bits).
fn build_bram_init_words(
    cell_name: &str,
    params: &BTreeMap<String, String>,
) -> Result<Option<Vec<u16>>, EmitError> {
    let mut has_any = false;
    let mut words = vec![0u16; 2048];
    for (k, v) in params {
        let Some(hex_idx) = k.strip_prefix("INITVAL_") else {
            continue;
        };
        let row_idx = usize::from_str_radix(hex_idx, 16).map_err(|_| {
            EmitError::Failed(format!(
                "DP16KD `{cell_name}` has malformed init parameter `{k}`"
            ))
        })?;
        if row_idx >= 64 {
            return Err(EmitError::Failed(format!(
                "DP16KD `{cell_name}` `{k}` index {row_idx} out of range 0..64"
            )));
        }
        has_any = true;
        let hex = v
            .trim()
            .strip_prefix("0x")
            .or_else(|| v.trim().strip_prefix("0X"))
            .unwrap_or(v.trim());
        if hex.is_empty() || !hex.chars().all(|c| c.is_ascii_hexdigit()) {
            return Err(EmitError::Failed(format!(
                "DP16KD `{cell_name}` `{k}` has invalid hex value `{v}`"
            )));
        }
        let mut nibbles: Vec<u8> = Vec::with_capacity(hex.len());
        for ch in hex.chars().rev() {
            let n = ch.to_digit(16).unwrap_or(0) as u8;
            nibbles.push(n);
        }
        let get_bit = |bit_idx: usize| -> u16 {
            let nib_idx = bit_idx / 4;
            let shift = bit_idx % 4;
            nibbles
                .get(nib_idx)
                .map_or(0, |&nib| u16::from((nib >> shift) & 1))
        };
        // 16 groups per INITVAL row: each group is 20 bits (word_lo[8:0], word_hi[8:0], 2 pad bits).
        for g in 0..16usize {
            let base_bit = g * 20;
            let mut w_lo = 0u16;
            let mut w_hi = 0u16;
            for b in 0..9usize {
                w_lo |= get_bit(base_bit + b) << b;
                w_hi |= get_bit(base_bit + 9 + b) << b;
            }
            words[row_idx * 32 + g * 2] = w_lo;
            words[row_idx * 32 + g * 2 + 1] = w_hi;
        }
    }
    Ok(has_any.then_some(words))
}

impl BitstreamEmitter for Ecp5Emitter<'_> {
    fn emit_config(
        &self,
        _db: &dyn DeviceView,
        packed: &PackedDesign,
        pr: &PlacedRouted,
    ) -> Result<String, EmitError> {
        let mut tiles: BTreeMap<String, TileCfg> = BTreeMap::new();
        let mut tile_groups: BTreeMap<Vec<String>, TileCfg> = BTreeMap::new();
        let mut sysconfig: BTreeMap<String, String> = BTreeMap::new();
        let mut bram_inits: BTreeMap<u16, Vec<u16>> = BTreeMap::new();

        if let Some(base) = self.base_config {
            parse_base_config(self.device.part(), base, &mut tiles, &mut sysconfig)?;
        }
        if let Some(lpf) = self.lpf {
            for (k, v) in &lpf.sysconfig {
                set_sysconfig(&mut sysconfig, k, v)?;
            }
        }

        // 1. Defense-in-depth placement legality check on every occupied tile.
        let mut by_tile: FxHashMap<TileCoord, Vec<(CellId, u16)>> = FxHashMap::default();
        for cell in &packed.netlist.cells {
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let coord = self
                .device
                .bel_coord(bel_id)
                .ok_or_else(|| EmitError::Failed(format!("invalid BEL {bel_id:?}")))?;
            let z = self
                .device
                .bel_z(bel_id)
                .ok_or_else(|| EmitError::Failed(format!("invalid BEL {bel_id:?}")))?;
            by_tile.entry(coord).or_default().push((cell.id, z));
        }
        for (&coord, occupants) in &by_tile {
            check_ecp5_tile_legality(&packed.netlist, coord, occupants, false)
                .map_err(EmitError::Failed)?;
        }

        // 2. Emit all configurable routed PIP arcs (skipping fixed hardwired connections).
        for (&net_id, pips) in &pr.net_pips {
            for &pip_id in pips {
                if self.device.pip_is_fixed(pip_id) {
                    continue;
                }
                let tile_name = self.device.pip_tile_name(pip_id).ok_or_else(|| {
                    EmitError::Failed(format!("invalid PIP {pip_id:?} on net {net_id:?}"))
                })?;
                let (dst_local, src_local) = self.device.pip_arc(pip_id).ok_or_else(|| {
                    EmitError::Failed(format!("missing arc names for PIP {pip_id:?}"))
                })?;
                tiles
                    .entry(tile_name.to_owned())
                    .or_default()
                    .set_arc(tile_name, dst_local, src_local)?;
            }
        }

        // 3. Emit configuration words & enums for all placed cells.
        let mut next_bram_wid = 1u16;
        let mut bank_vccio_emitted: FxHashMap<u8, String> = FxHashMap::default();

        for cell in &packed.netlist.cells {
            let &bel_id = pr
                .cell_to_bel
                .get(&cell.id)
                .ok_or_else(|| EmitError::Failed(format!("unplaced cell {:?}", cell.id)))?;
            let cfg_tiles = self.device.bel_cfg_tiles(bel_id);
            let primary_tile = *cfg_tiles.first().ok_or_else(|| {
                EmitError::Failed(format!("BEL {bel_id:?} has no owning config tile"))
            })?;
            let z = self.device.bel_z(bel_id).unwrap_or(0);
            let bel_name = self.device.bel_name(bel_id).unwrap_or("UNKNOWN");
            let kind = packed.netlist.interner.resolve(cell.kind);

            match kind {
                "TRELLIS_COMB" => {
                    let lc = z / 4;
                    let s = lc / 2;
                    let lane = lc % 2;
                    let sl = format!("SLICE{}", (b'A' + s as u8) as char);
                    let init = cell
                        .params
                        .get("INIT")
                        .map(|v| parse_lut_init(v, "INIT"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);

                    let tcfg = tiles.entry(primary_tile.to_owned()).or_default();
                    tcfg.set_enum(primary_tile, &format!("{sl}.MODE"), "LOGIC")?;
                    tcfg.set_word(
                        primary_tile,
                        &format!("{sl}.K{lane}.INIT"),
                        &format!("{init:016b}"),
                    )?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.CCU2.INJECT1_{lane}"), "_NONE_")?;

                    for pin in ["A", "B", "C", "D"] {
                        let connected = cell
                            .ports
                            .iter()
                            .any(|p| packed.netlist.interner.resolve(p.port) == pin);
                        if !connected {
                            tcfg.set_enum(primary_tile, &format!("{sl}.{pin}{lane}MUX"), "1")?;
                        }
                    }
                }
                "CCU2C" => {
                    let s = z / 8;
                    let sl = format!("SLICE{}", (b'A' + s as u8) as char);
                    let init0 = cell
                        .params
                        .get("INIT0")
                        .map(|v| parse_lut_init(v, "INIT0"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    let init1 = cell
                        .params
                        .get("INIT1")
                        .map(|v| parse_lut_init(v, "INIT1"))
                        .transpose()
                        .map_err(|e| EmitError::Failed(e.to_string()))?
                        .unwrap_or(0);
                    let inj0 = cell
                        .params
                        .get("INJECT1_0")
                        .map(String::as_str)
                        .unwrap_or("YES");
                    let inj1 = cell
                        .params
                        .get("INJECT1_1")
                        .map(String::as_str)
                        .unwrap_or("YES");

                    let tcfg = tiles.entry(primary_tile.to_owned()).or_default();
                    tcfg.set_enum(primary_tile, &format!("{sl}.MODE"), "CCU2")?;
                    tcfg.set_word(
                        primary_tile,
                        &format!("{sl}.K0.INIT"),
                        &format!("{init0:016b}"),
                    )?;
                    tcfg.set_word(
                        primary_tile,
                        &format!("{sl}.K1.INIT"),
                        &format!("{init1:016b}"),
                    )?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.CCU2.INJECT1_0"), inj0)?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.CCU2.INJECT1_1"), inj1)?;
                    for pin in ["A0", "B0", "C0", "D0", "A1", "B1", "C1", "D1"] {
                        let connected = cell
                            .ports
                            .iter()
                            .any(|p| packed.netlist.interner.resolve(p.port) == pin);
                        if !connected {
                            tcfg.set_enum(primary_tile, &format!("{sl}.{pin}MUX"), "1")?;
                        }
                    }
                }
                "TRELLIS_FF" => {
                    let lc = z / 4;
                    let s = lc / 2;
                    let lane = lc % 2;
                    let sl = format!("SLICE{}", (b'A' + s as u8) as char);
                    // ECP5 hardware: SD=1 selects local DI, SD=0 selects fabric M.
                    let sd = cell.params.get("SD").map(String::as_str).unwrap_or("0");
                    let regset = cell
                        .params
                        .get("REGSET")
                        .map(String::as_str)
                        .unwrap_or("RESET");
                    let lsrmode = cell
                        .params
                        .get("LSRMODE")
                        .map(String::as_str)
                        .unwrap_or("LSR");
                    let gsr = cell
                        .params
                        .get("GSR")
                        .map(String::as_str)
                        .unwrap_or("DISABLED");
                    let cemux = cell.params.get("CEMUX").map(String::as_str).unwrap_or("1");
                    let clkmux = cell
                        .params
                        .get("CLKMUX")
                        .map(String::as_str)
                        .unwrap_or("CLK");
                    let lsrmux = cell
                        .params
                        .get("LSRMUX")
                        .map(String::as_str)
                        .unwrap_or("LSR");
                    let srmode = cell
                        .params
                        .get("SRMODE")
                        .map(String::as_str)
                        .unwrap_or("LSR_OVER_CE");

                    let tcfg = tiles.entry(primary_tile.to_owned()).or_default();
                    tcfg.set_enum(primary_tile, &format!("{sl}.GSR"), gsr)?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.CEMUX"), cemux)?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.REG{lane}.SD"), sd)?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.REG{lane}.REGSET"), regset)?;
                    tcfg.set_enum(primary_tile, &format!("{sl}.REG{lane}.LSRMODE"), lsrmode)?;

                    if let Some(Signal::Net(clk_net)) = cell
                        .ports
                        .iter()
                        .find(|p| packed.netlist.interner.resolve(p.port) == "CLK")
                        .map(|p| p.signal)
                    {
                        let mux_sink = format!("MUXCLK{s}");
                        let clk_idx = find_routed_line(
                            self.device,
                            pr,
                            clk_net,
                            primary_tile,
                            &mux_sink,
                            "CLK",
                        )
                        .ok_or_else(|| {
                            EmitError::Failed(format!(
                                "FF `{}` CLK net {clk_net:?} has no routed arc into `{mux_sink}` in tile `{primary_tile}`",
                                cell.hier_name
                            ))
                        })?;
                        tcfg.set_enum(primary_tile, &format!("CLK{clk_idx}.CLKMUX"), clkmux)?;
                    }

                    if let Some(Signal::Net(lsr_net)) = cell
                        .ports
                        .iter()
                        .find(|p| packed.netlist.interner.resolve(p.port) == "LSR")
                        .map(|p| p.signal)
                    {
                        let mux_sink = format!("MUXLSR{s}");
                        let lsr_idx = find_routed_line(
                            self.device,
                            pr,
                            lsr_net,
                            primary_tile,
                            &mux_sink,
                            "LSR",
                        )
                        .ok_or_else(|| {
                            EmitError::Failed(format!(
                                "FF `{}` LSR net {lsr_net:?} has no routed arc into `{mux_sink}` in tile `{primary_tile}`",
                                cell.hier_name
                            ))
                        })?;
                        tcfg.set_enum(primary_tile, &format!("LSR{lsr_idx}.LSRMUX"), lsrmux)?;
                        tcfg.set_enum(primary_tile, &format!("LSR{lsr_idx}.SRMODE"), srmode)?;
                    }
                }
                "TRELLIS_IO" => {
                    let dir = cell
                        .params
                        .get("DIR")
                        .map(String::as_str)
                        .unwrap_or("INPUT");
                    let io_type = cell
                        .params
                        .get("IO_TYPE")
                        .map(String::as_str)
                        .unwrap_or("LVCMOS33");
                    let base_type = format!("{dir}_{io_type}");
                    for &tname in &cfg_tiles {
                        tiles.entry(tname.to_owned()).or_default().set_enum(
                            tname,
                            &format!("{bel_name}.BASE_TYPE"),
                            &base_type,
                        )?;
                    }
                    let tcfg = tiles.entry(primary_tile.to_owned()).or_default();
                    for attr in [
                        "PULLMODE",
                        "DRIVE",
                        "SLEWRATE",
                        "HYSTERESIS",
                        "CLAMP",
                        "OPENDRAIN",
                    ] {
                        if let Some(v) = cell.params.get(attr) {
                            tcfg.set_enum(primary_tile, &format!("{bel_name}.{attr}"), v)?;
                        }
                    }
                    // For OUTPUT pads without a routed T port, follow upstream fixed links to the
                    // CIB source wire (e.g. PADDTA_PIO <- JPADDTA <- JB0) and tie `CIB.<wire>MUX 0`.
                    let has_t = cell
                        .ports
                        .iter()
                        .any(|p| packed.netlist.interner.resolve(p.port) == "T");
                    if dir == "OUTPUT" && !has_t {
                        let t_wire = self.device.bel_pin_wire(bel_id, "T").ok_or_else(|| {
                            EmitError::Failed(format!(
                                "TRELLIS_IO `{}` BEL `{bel_name}` missing `T` pin wire for output tie-off",
                                cell.hier_name
                            ))
                        })?;
                        let (cib_tile, cib_wire) =
                            find_upstream_cib_tie(self.device, t_wire).ok_or_else(|| {
                                EmitError::Failed(format!(
                                    "cannot resolve upstream CIB tristate tie wire for TRELLIS_IO `{}`",
                                    cell.hier_name
                                ))
                            })?;
                        tiles.entry(cib_tile.to_owned()).or_default().set_enum(
                            cib_tile,
                            &format!("CIB.{cib_wire}MUX"),
                            "0",
                        )?;
                    }
                    // Emit BANK.VCCIO on the bank's `BANKREF<bank>` tile with conflict detection.
                    if let (Some(bank), Some(mv)) =
                        (self.device.bel_bank(bel_id), io_type_vccio_mv(io_type))
                        && let Some(vccio_str) = vccio_mv_to_trellis(mv)
                    {
                        if let Some(prev) = bank_vccio_emitted.get(&bank) {
                            if prev != vccio_str {
                                return Err(EmitError::Failed(format!(
                                    "bank {bank} VCCIO conflict during emission: `{prev}` vs `{vccio_str}`"
                                )));
                            }
                        } else {
                            bank_vccio_emitted.insert(bank, vccio_str.to_owned());
                        }
                        let bank_tile = self.device.bank_ref_tile(bank).ok_or_else(|| {
                            EmitError::Failed(format!(
                                "missing BANKREF{bank} tile in device database for `{}`",
                                cell.hier_name
                            ))
                        })?;
                        tiles.entry(bank_tile.to_owned()).or_default().set_enum(
                            bank_tile,
                            "BANK.VCCIO",
                            vccio_str,
                        )?;
                    }
                }
                "DCCA" => {
                    let has_ce = cell
                        .ports
                        .iter()
                        .any(|p| packed.netlist.interner.resolve(p.port) == "CE");
                    if has_ce {
                        let dcc_prefix = format_dcc_enum_prefix(bel_name);
                        let target_cfg = if cfg_tiles.len() > 1 {
                            let key: Vec<String> =
                                cfg_tiles.iter().map(|&s| s.to_owned()).collect();
                            tile_groups.entry(key).or_default()
                        } else {
                            tiles.entry(primary_tile.to_owned()).or_default()
                        };
                        target_cfg.set_enum(primary_tile, &format!("{dcc_prefix}.MODE"), "DCCA")?;
                    }
                }
                "DP16KD" => {
                    let (target_label, target_cfg) = if cfg_tiles.len() > 1 {
                        let key: Vec<String> = cfg_tiles.iter().map(|&s| s.to_owned()).collect();
                        (key.join(" "), tile_groups.entry(key).or_default())
                    } else {
                        (
                            primary_tile.to_owned(),
                            tiles.entry(primary_tile.to_owned()).or_default(),
                        )
                    };
                    target_cfg.set_enum(&target_label, &format!("{bel_name}.MODE"), "DP16KD")?;
                    // Trellis `MIB_EBR0/bits.db`: DATA_WIDTH_* and WRITEMODE_* take `.DP16KD.`;
                    // REGMODE_*, RESETMODE, and GSR sit directly under `EBRn.`.
                    for k in ["DATA_WIDTH_A", "DATA_WIDTH_B", "WRITEMODE_A", "WRITEMODE_B"] {
                        if let Some(v) = cell.params.get(k) {
                            target_cfg.set_enum(
                                &target_label,
                                &format!("{bel_name}.DP16KD.{k}"),
                                v,
                            )?;
                        }
                    }
                    for k in ["REGMODE_A", "REGMODE_B", "RESETMODE", "GSR"] {
                        if let Some(v) = cell.params.get(k) {
                            target_cfg.set_enum(&target_label, &format!("{bel_name}.{k}"), v)?;
                        }
                    }
                    if let Some(words) = build_bram_init_words(&cell.hier_name, &cell.params)? {
                        let wid = next_bram_wid;
                        next_bram_wid = next_bram_wid.saturating_add(1);
                        target_cfg.set_word(
                            &target_label,
                            &format!("{bel_name}.WID"),
                            &format_bit_reversed_wid9(wid),
                        )?;
                        bram_inits.insert(wid, words);
                    }
                }
                "MULT18X18D" => {
                    let (target_label, target_cfg) = if cfg_tiles.len() > 1 {
                        let key: Vec<String> = cfg_tiles.iter().map(|&s| s.to_owned()).collect();
                        (key.join(" "), tile_groups.entry(key).or_default())
                    } else {
                        (
                            primary_tile.to_owned(),
                            tiles.entry(primary_tile.to_owned()).or_default(),
                        )
                    };
                    let prefix = format!("MULT18_{z}");
                    target_cfg.set_enum(&target_label, &format!("{prefix}.MODE"), "MULT18X18D")?;
                    for (k, v) in &cell.params {
                        if k.starts_with("REG_") || k == "GSR" {
                            target_cfg.set_enum(&target_label, &format!("{prefix}.{k}"), v)?;
                        }
                    }
                }
                "EHXPLLL" => {
                    let (target_label, target_cfg) = if cfg_tiles.len() > 1 {
                        let key: Vec<String> = cfg_tiles.iter().map(|&s| s.to_owned()).collect();
                        (key.join(" "), tile_groups.entry(key).or_default())
                    } else {
                        (
                            primary_tile.to_owned(),
                            tiles.entry(primary_tile.to_owned()).or_default(),
                        )
                    };
                    target_cfg.set_enum(&target_label, "MODE", "EHXPLLL")?;
                    for (k, v) in &cell.params {
                        match k.as_str() {
                            "CLKI_DIV" | "CLKFB_DIV" | "CLKOP_DIV" | "CLKOS_DIV" | "CLKOS2_DIV"
                            | "CLKOS3_DIV" => {
                                let d: u32 = v.trim().parse().map_err(|_| {
                                    EmitError::Failed(format!(
                                        "EHXPLLL `{}` invalid divider {k}=`{v}`",
                                        cell.hier_name
                                    ))
                                })?;
                                if d == 0 || d > 128 {
                                    return Err(EmitError::Failed(format!(
                                        "EHXPLLL `{}` divider {k}={d} out of range 1..=128",
                                        cell.hier_name
                                    )));
                                }
                                target_cfg.set_word(&target_label, k, &format!("{:07b}", d - 1))?;
                            }
                            "FEEDBK_PATH" | "CLKOS_ENABLE" | "CLKOS2_ENABLE" | "CLKOS3_ENABLE" => {
                                target_cfg.set_enum(&target_label, k, v)?;
                            }
                            _ => {}
                        }
                    }
                }
                other => {
                    return Err(EmitError::Failed(format!(
                        "unsupported cell kind `{other}` in Ecp5Emitter"
                    )));
                }
            }
        }

        // 4. Serialize deterministically in Project Trellis `.config` text format.
        let mut out = String::with_capacity(16 * 1024);
        writeln!(out, ".device {}", self.device.part()).unwrap();
        writeln!(out).unwrap();
        writeln!(out, ".comment generated by siloom").unwrap();
        for (k, v) in &sysconfig {
            writeln!(out, ".sysconfig {k} {v}").unwrap();
        }
        for (tile_name, tcfg) in &tiles {
            if tcfg.is_empty() {
                continue;
            }
            writeln!(out).unwrap();
            writeln!(out, ".tile {tile_name}").unwrap();
            for (sink, src) in &tcfg.arcs {
                writeln!(out, "arc: {sink} {src}").unwrap();
            }
            for (name, val) in &tcfg.enums {
                writeln!(out, "enum: {name} {val}").unwrap();
            }
            for (name, bits) in &tcfg.words {
                writeln!(out, "word: {name} {bits}").unwrap();
            }
        }
        for (group_tiles, tcfg) in &tile_groups {
            if tcfg.is_empty() {
                continue;
            }
            writeln!(out).unwrap();
            writeln!(out, ".tile_group {}", group_tiles.join(" ")).unwrap();
            for (sink, src) in &tcfg.arcs {
                writeln!(out, "arc: {sink} {src}").unwrap();
            }
            for (name, val) in &tcfg.enums {
                writeln!(out, "enum: {name} {val}").unwrap();
            }
            for (name, bits) in &tcfg.words {
                writeln!(out, "word: {name} {bits}").unwrap();
            }
        }
        for (wid, words) in &bram_inits {
            writeln!(out).unwrap();
            writeln!(out, ".bram_init {wid}").unwrap();
            for row in words.chunks(16) {
                for (i, &w) in row.iter().enumerate() {
                    if i > 0 {
                        out.push(' ');
                    }
                    write!(out, "{w:03x}").unwrap();
                }
                out.push('\n');
            }
        }

        Ok(out)
    }
}
