//! Pure-Rust importer for Project Apicula Gowin chip databases (`*.msgpack.xz`).
//!
//! Reads Apycula's XZ-compressed MessagePack `Device` struct directly without
//! Python or intermediate `.gwdb` files.

use crate::{GowinBel, GowinDevice, GowinError, GowinPip, GowinTiming};
use rmpv::Value;
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_physdb::{BelId, DelayPair, DelayPs, DeviceMeta, PipId, TileCoord, WireId};
use std::collections::BTreeMap;
use std::io::Cursor;

struct UnionFind {
    parent: FxHashMap<String, String>,
}

impl UnionFind {
    fn new() -> Self {
        Self {
            parent: FxHashMap::default(),
        }
    }

    fn find(&mut self, x: &str) -> String {
        if !self.parent.contains_key(x) {
            self.parent.insert(x.to_owned(), x.to_owned());
            return x.to_owned();
        }
        let mut cur = x.to_owned();
        let mut trail = Vec::new();
        while let Some(p) = self.parent.get(&cur) {
            if *p == cur {
                break;
            }
            trail.push(cur.clone());
            cur = p.clone();
        }
        for node in trail {
            self.parent.insert(node, cur.clone());
        }
        cur
    }

    fn union(&mut self, a: &str, b: &str) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            if ra < rb {
                self.parent.insert(rb, ra);
            } else {
                self.parent.insert(ra, rb);
            }
        }
    }
}

fn db_err(msg: impl Into<String>) -> GowinError {
    GowinError::DbParse {
        line: 0,
        msg: msg.into(),
    }
}

fn map_get<'a>(v: &'a Value, key: &str) -> Option<&'a Value> {
    v.as_map()?.iter().find_map(|(k, val)| {
        if k.as_str() == Some(key) {
            Some(val)
        } else {
            None
        }
    })
}

fn as_i64(v: &Value, ctx: &str) -> Result<i64, GowinError> {
    v.as_i64()
        .ok_or_else(|| db_err(format!("expected integer for {ctx}")))
}

fn as_str<'a>(v: &'a Value, ctx: &str) -> Result<&'a str, GowinError> {
    v.as_str()
        .ok_or_else(|| db_err(format!("expected string for {ctx}")))
}

/// Exact Rust port of `apycula.chipdb.wire2global` (1-based `row`, `col`).
fn wire2global(row: i32, col: i32, rows: i32, cols: i32, wire: &str) -> String {
    if wire == "VCC" || wire == "VSS" {
        return wire.to_owned();
    }
    let bytes = wire.as_bytes();
    if bytes.len() == 4 {
        let dch = bytes[0] as char;
        let d1 = bytes[1] as char;
        let d2 = bytes[2] as char;
        let seg = bytes[3] as char;
        if matches!(dch, 'N' | 'E' | 'S' | 'W')
            && matches!(d1, '1' | '2' | '8')
            && d2.is_ascii_digit()
            && seg.is_ascii_digit()
        {
            let seg_i = (seg as u8 - b'0') as i32;
            let (dr, dc) = match dch {
                'N' => (1, 0),
                'E' => (0, -1),
                'S' => (-1, 0),
                'W' => (0, 1),
                _ => unreachable!(),
            };
            let uturn = |d: char| match d {
                'N' => 'S',
                'S' => 'N',
                'E' => 'W',
                'W' => 'E',
                _ => d,
            };
            let mut dir = dch;
            let mut rootrow = row + dr * seg_i;
            let mut rootcol = col + dc * seg_i;
            if rootrow < 1 {
                rootrow = 1 - rootrow;
                dir = uturn(dir);
            }
            if rootcol < 1 {
                rootcol = 1 - rootcol;
                dir = uturn(dir);
            }
            if rootrow > rows {
                rootrow = 2 * rows + 1 - rootrow;
                dir = uturn(dir);
            }
            if rootcol > cols {
                rootcol = 2 * cols + 1 - rootcol;
                dir = uturn(dir);
            }
            return format!("R{rootrow}C{rootcol}_{dir}{d1}{d2}");
        }
    }
    format!("R{row}C{col}_{wire}")
}

/// Exact Rust port of `apycula.chipdb.rc2tbrl_0` (0-based `row`, `col`).
fn rc2tbrl_0(
    corner_tiles_io: &FxHashMap<(usize, usize), String>,
    rows: usize,
    cols: usize,
    row: usize,
    col: usize,
) -> Option<String> {
    let edge = if let Some(e) = corner_tiles_io.get(&(row, col)) {
        e.as_str()
    } else if row == 0 {
        "T"
    } else if row + 1 == rows {
        "B"
    } else if col == 0 {
        "L"
    } else if col + 1 == cols {
        "R"
    } else {
        return None;
    };
    let idx = if edge == "T" || edge == "B" {
        col + 1
    } else {
        row + 1
    };
    Some(format!("IO{edge}{idx}"))
}

/// One synthesized Gowin wide-LUT mux BEL (`MUX2_LUT5..8`) inside a logic tile.
pub(crate) struct WideLutBel {
    pub kind: &'static str,
    pub name: &'static str,
    pub z: u16,
    pub i0: &'static str,
    pub i1: &'static str,
    pub o: &'static str,
    pub s0: &'static str,
}

const fn wl(
    kind: &'static str,
    name: &'static str,
    z: u16,
    i0: &'static str,
    i1: &'static str,
    o: &'static str,
    s0: &'static str,
) -> WideLutBel {
    WideLutBel {
        kind,
        name,
        z,
        i0,
        i1,
        o,
        s0,
    }
}

/// Wide-LUT mux BELs, pins and `z` exactly as nextpnr `gowin_arch_gen.py`
/// (`MUX20_Z = 16`, `MUX21_Z = 18`, `MUX23_Z = 22`, `MUX27_Z = 29`).
pub(crate) const WIDE_LUT_BELS: [WideLutBel; 8] = [
    wl("MUX2_LUT5", "MUX0", 16, "F0", "F1", "OF0", "SEL0"),
    wl("MUX2_LUT5", "MUX2", 20, "F2", "F3", "OF2", "SEL2"),
    wl("MUX2_LUT5", "MUX4", 24, "F4", "F5", "OF4", "SEL4"),
    wl("MUX2_LUT5", "MUX6", 28, "F6", "F7", "OF6", "SEL6"),
    wl("MUX2_LUT6", "MUX1", 18, "OF2", "OF0", "OF1", "SEL1"),
    wl("MUX2_LUT6", "MUX5", 26, "OF6", "OF4", "OF5", "SEL5"),
    wl("MUX2_LUT7", "MUX3", 22, "OF5", "OF1", "OF3", "SEL3"),
    wl("MUX2_LUT8", "MUX7", 29, "OF30", "OF3", "OF7", "SEL7"),
];

struct ParsedTile {
    bels: BTreeMap<String, BTreeMap<String, String>>,
    iob_diff_true_lvds: BTreeMap<String, bool>,
    pips: BTreeMap<String, Vec<String>>,
    clock_pips: BTreeMap<String, Vec<String>>,
}

/// Map an Apycula DSP BEL name (`MULT9X9{mac}{idx}`, `MULT18X18{mac}{idx}`,
/// `MULTALU18X18{mac}`) to `(bel_kind, z)` matching nextpnr `gowin_arch_gen.py`.
fn dsp_bel_spec(bname: &str) -> Option<(&'static str, u16)> {
    if let Some(rest) = bname.strip_prefix("MULT9X9") {
        let b = rest.as_bytes();
        if b.len() == 2 && b[0].is_ascii_digit() && b[1].is_ascii_digit() {
            let mac = u16::from(b[0] - b'0');
            let idx = u16::from(b[1] - b'0');
            if mac < 2 && idx < 4 {
                return Some((
                    "MULT9X9",
                    crate::DSP_BASE_Z + mac * 32 + (idx / 2) * 4 + (idx % 2) + 1,
                ));
            }
        }
    } else if let Some(rest) = bname.strip_prefix("MULT18X18") {
        let b = rest.as_bytes();
        if b.len() == 2 && b[0].is_ascii_digit() && b[1].is_ascii_digit() {
            let mac = u16::from(b[0] - b'0');
            let idx = u16::from(b[1] - b'0');
            if mac < 2 && idx < 2 {
                return Some(("MULT18X18", crate::DSP_BASE_Z + mac * 32 + idx * 4));
            }
        }
    } else if let Some(rest) = bname.strip_prefix("MULTALU18X18") {
        let b = rest.as_bytes();
        if b.len() == 1 && b[0].is_ascii_digit() {
            let mac = u16::from(b[0] - b'0');
            if mac < 2 {
                return Some(("MULTALU18X18", crate::DSP_BASE_Z + 8 + mac * 32));
            }
        }
    }
    None
}

impl GowinDevice {
    /// Load a Gowin device directly from an Apycula `.msgpack.xz` file in pure Rust.
    pub fn from_apycula_msgpack_xz(
        xz_bytes: &[u8],
        family_code: &str,
        part: &str,
        expected_package: Option<&str>,
    ) -> Result<Self, GowinError> {
        let mut decompressed = Vec::new();
        lzma_rs::xz_decompress(&mut Cursor::new(xz_bytes), &mut decompressed)
            .map_err(|e| db_err(format!("xz decompress failed: {e}")))?;

        let mut cursor = Cursor::new(&decompressed);
        let root = rmpv::decode::read_value(&mut cursor)
            .map_err(|e| db_err(format!("msgpack decode failed: {e}")))?;
        if cursor.position() as usize != decompressed.len() {
            return Err(db_err(format!(
                "trailing {} bytes after msgpack payload",
                decompressed.len() - cursor.position() as usize
            )));
        }

        // 1. Parse `grid`: Vec<Vec<i64>>
        let grid_val = map_get(&root, "grid").ok_or_else(|| db_err("missing `grid`"))?;
        let grid_rows = grid_val
            .as_array()
            .ok_or_else(|| db_err("`grid` is not an array"))?;
        let rows = grid_rows.len();
        if rows == 0 {
            return Err(db_err("empty `grid`"));
        }
        let mut grid: Vec<Vec<i64>> = Vec::with_capacity(rows);
        let mut cols = 0usize;
        for row_v in grid_rows {
            let arr = row_v
                .as_array()
                .ok_or_else(|| db_err("`grid` row is not an array"))?;
            if cols == 0 {
                cols = arr.len();
            } else if arr.len() != cols {
                return Err(db_err("ragged `grid` rows"));
            }
            let mut r = Vec::with_capacity(cols);
            for cell in arr {
                r.push(as_i64(cell, "grid cell")?);
            }
            grid.push(r);
        }
        let width = u16::try_from(cols).map_err(|_| db_err("cols overflow u16"))?;
        let height = u16::try_from(rows).map_err(|_| db_err("rows overflow u16"))?;

        // Parse `tile_types["M"]` (SSRAM-capable tile type IDs). Apycula clears
        // `tile_types["M"]` on families without distributed RAM (e.g. GW5AT-60B)
        // even when raw `RAM16` BEL portmaps remain in the tile records.
        let mut ssram_tile_types: FxHashSet<i64> = FxHashSet::default();
        if let Some(tt_map) = map_get(&root, "tile_types")
            && let Some(m_list) = map_get(tt_map, "M").and_then(|v| v.as_array())
        {
            for item in m_list {
                if let Ok(tt) = as_i64(item, "tile_types[M] entry") {
                    ssram_tile_types.insert(tt);
                }
            }
        }

        // 2. Resolve `(pkg, variant, speed)` from `packages[part]`
        let pkgs_val = map_get(&root, "packages").ok_or_else(|| db_err("missing `packages`"))?;
        let part_entry = map_get(pkgs_val, part)
            .ok_or_else(|| db_err(format!("part `{part}` not found in {family_code} packages")))?;
        let part_tup = part_entry
            .as_array()
            .ok_or_else(|| db_err("packages[part] is not a 3-tuple"))?;
        if part_tup.len() != 3 {
            return Err(db_err("packages[part] must have 3 elements"));
        }
        let pkg = as_str(&part_tup[0], "package")?.to_owned();
        let variant = as_str(&part_tup[1], "variant")?.to_owned();
        let speed = as_str(&part_tup[2], "speed")?.to_owned();
        if let Some(exp) = expected_package
            && exp != pkg
        {
            return Err(db_err(format!(
                "package mismatch for `{part}`: requested `{exp}`, db specifies `{pkg}`"
            )));
        }

        // 3. Parse `pinout[variant][pkg]`
        let pinout_val = map_get(&root, "pinout").ok_or_else(|| db_err("missing `pinout`"))?;
        let var_pinout = map_get(pinout_val, &variant)
            .ok_or_else(|| db_err(format!("variant `{variant}` missing in pinout")))?;
        let pkg_pinout = map_get(var_pinout, &pkg)
            .ok_or_else(|| db_err(format!("package `{pkg}` missing in pinout[{variant}]")))?;
        let mut pin_table: BTreeMap<String, String> = BTreeMap::new();
        for (k, v) in pkg_pinout
            .as_map()
            .ok_or_else(|| db_err("pinout[variant][pkg] is not a map"))?
        {
            let pin_num = match k {
                Value::String(s) => s
                    .as_str()
                    .ok_or_else(|| db_err("non-utf8 pin key"))?
                    .to_owned(),
                Value::Integer(n) => n.to_string(),
                _ => return Err(db_err("unexpected pin key type")),
            };
            let arr = v
                .as_array()
                .ok_or_else(|| db_err("pinout entry is not a tuple"))?;
            if arr.is_empty() {
                return Err(db_err("empty pinout tuple"));
            }
            let loc_name = as_str(&arr[0], "pinout loc_name")?.to_owned();
            pin_table.insert(pin_num, loc_name);
        }

        // 4. Parse `corner_tiles_io` and `extra_func` (for disabled PLL tiles).
        let mut corner_tiles_io: FxHashMap<(usize, usize), String> = FxHashMap::default();
        if let Some(ct_val) = map_get(&root, "corner_tiles_io")
            && let Some(ct_map) = ct_val.as_map()
        {
            for (k, v) in ct_map {
                if let (Some(coord), Some(edge)) = (k.as_array(), v.as_str())
                    && coord.len() == 2
                    && let (Some(r), Some(c)) = (coord[0].as_i64(), coord[1].as_i64())
                    && r >= 0
                    && c >= 0
                {
                    corner_tiles_io.insert((r as usize, c as usize), edge.to_owned());
                }
            }
        }
        let mut disabled_plls: FxHashSet<(usize, usize)> = FxHashSet::default();
        let mut gsr_bel: Option<(usize, usize, String)> = None;
        let mut osc_bel: Option<(usize, usize, String)> = None;
        let mut bufg_bels: FxHashMap<(usize, usize), Vec<String>> = FxHashMap::default();
        struct DhcenEntry {
            ce_w: String,
            hclk_r: usize,
            hclk_c: usize,
            hclk_w: String,
        }
        let mut dhcen_bels: FxHashMap<(usize, usize), Vec<DhcenEntry>> = FxHashMap::default();
        let mut plla_bels: FxHashMap<(usize, usize), BTreeMap<String, String>> =
            FxHashMap::default();
        let mut pincfg_bels: FxHashMap<(usize, usize), BTreeMap<String, String>> =
            FxHashMap::default();
        let mut hclk_pips: FxHashMap<(usize, usize), BTreeMap<String, Vec<String>>> =
            FxHashMap::default();
        if let Some(ef_map) = map_get(&root, "extra_func").and_then(Value::as_map) {
            for (k, v) in ef_map {
                let Some(coord) = k.as_array() else { continue };
                if coord.len() != 2 {
                    continue;
                }
                let (Some(r), Some(c)) = (coord[0].as_i64(), coord[1].as_i64()) else {
                    continue;
                };
                if r < 0 || c < 0 {
                    continue;
                }
                let (ru, cu) = (r as usize, c as usize);
                let pll_disabled = map_get(v, "disabled")
                    .and_then(|d| map_get(d, "PLL"))
                    .is_some_and(|pv| {
                        pv.as_bool() == Some(true) || pv.as_i64().is_some_and(|n| n != 0)
                    });
                if pll_disabled {
                    disabled_plls.insert((ru, cu));
                }
                if let Some(gsr_wire) = map_get(v, "gsr")
                    .and_then(|g| map_get(g, "wire"))
                    .and_then(Value::as_str)
                {
                    gsr_bel = Some((ru, cu, gsr_wire.to_owned()));
                }
                if let Some(osc_type) = map_get(v, "osc")
                    .and_then(|o| map_get(o, "type"))
                    .and_then(Value::as_str)
                {
                    osc_bel = Some((ru, cu, osc_type.to_owned()));
                }
                if let Some(buf_wires) = map_get(v, "buf")
                    .and_then(|b| map_get(b, "BUFG"))
                    .and_then(Value::as_array)
                {
                    let wires: Vec<String> = buf_wires
                        .iter()
                        .filter_map(Value::as_str)
                        .map(str::to_owned)
                        .collect();
                    if !wires.is_empty() {
                        bufg_bels.insert((ru, cu), wires);
                    }
                }
                if let Some(dhcen_arr) = map_get(v, "dhcen").and_then(Value::as_array) {
                    let mut entries = Vec::new();
                    for item in dhcen_arr {
                        let Some(ce_w) = map_get(item, "ce").and_then(Value::as_str) else {
                            continue;
                        };
                        let Some(pip_arr) = map_get(item, "pip").and_then(Value::as_array) else {
                            continue;
                        };
                        if pip_arr.len() < 2 {
                            continue;
                        }
                        let (Some(tile_s), Some(hclk_w)) =
                            (pip_arr[0].as_str(), pip_arr[1].as_str())
                        else {
                            continue;
                        };
                        let Some((hx, hy)) = tile_s
                            .strip_prefix('X')
                            .and_then(|s| s.split_once('Y'))
                            .and_then(|(xs, ys)| {
                                Some((xs.parse::<usize>().ok()?, ys.parse::<usize>().ok()?))
                            })
                        else {
                            continue;
                        };
                        entries.push(DhcenEntry {
                            ce_w: ce_w.to_owned(),
                            hclk_r: hy,
                            hclk_c: hx,
                            hclk_w: hclk_w.to_owned(),
                        });
                    }
                    if !entries.is_empty() {
                        dhcen_bels.insert((ru, cu), entries);
                    }
                }
                if let Some(pll_v) = map_get(v, "pll") {
                    let mut pm = BTreeMap::new();
                    for sub in ["inputs", "outputs"] {
                        if let Some(m) = map_get(pll_v, sub).and_then(Value::as_map) {
                            for (pk, pv) in m {
                                if let (Some(pn), Some(wn)) = (pk.as_str(), pv.as_str()) {
                                    pm.insert(pn.to_owned(), wn.to_owned());
                                }
                            }
                        }
                    }
                    if !pm.is_empty() {
                        plla_bels.insert((ru, cu), pm);
                    }
                }
                if let Some(pc_ins) = map_get(v, "pincfg")
                    .and_then(|p| map_get(p, "ins"))
                    .and_then(Value::as_map)
                {
                    let mut pm = BTreeMap::new();
                    for (pk, pv) in pc_ins {
                        if let (Some(pn), Some(wn)) = (pk.as_str(), pv.as_str()) {
                            pm.insert(pn.to_owned(), wn.to_owned());
                        }
                    }
                    if !pm.is_empty() {
                        pincfg_bels.insert((ru, cu), pm);
                    }
                }
                if let Some(hp_map) = map_get(v, "hclk_pips").and_then(Value::as_map) {
                    let mut out = BTreeMap::new();
                    for (dk, dv) in hp_map {
                        let Some(dst) = dk.as_str() else { continue };
                        let mut srcs = Vec::new();
                        if let Some(sm) = dv.as_map() {
                            for (sk, _) in sm {
                                if let Some(s) = sk.as_str() {
                                    srcs.push(s.to_owned());
                                }
                            }
                        }
                        srcs.sort();
                        if !srcs.is_empty() {
                            out.insert(dst.to_owned(), srcs);
                        }
                    }
                    if !out.is_empty() {
                        hclk_pips.insert((ru, cu), out);
                    }
                }
            }
        }

        // 4b. Parse real silicon wire timing tables (`wire_delay` + `timing[speed]["wire"]`).
        let mut wire_class: FxHashMap<String, String> = FxHashMap::default();
        if let Some(wd) = map_get(&root, "wire_delay").and_then(Value::as_map) {
            for (k, v) in wd {
                if let (Some(w), Some(cls)) = (k.as_str(), v.as_str()) {
                    wire_class.insert(w.to_owned(), cls.to_owned());
                }
            }
        }
        let parse_timing_quad = |arr: &[Value]| -> Option<(i32, i32)> {
            let nums: Vec<f64> = arr.iter().filter_map(Value::as_f64).collect();
            if nums.len() >= 4 {
                let min_ns = nums.iter().copied().fold(f64::INFINITY, f64::min);
                let max_ns = nums.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let min_ps = (min_ns * 1000.0).round().max(0.0) as i32;
                let max_ps = (max_ns * 1000.0).round().max(0.0) as i32;
                Some((min_ps, max_ps))
            } else {
                None
            }
        };
        let mut class_delay: FxHashMap<String, DelayPair> = FxHashMap::default();
        let sg_timing = map_get(&root, "timing")
            .and_then(|t| map_get(t, &speed).or_else(|| map_get(t, "C6/I5")));
        if let Some(sg) = sg_timing {
            for cat in ["wire", "glbsrc", "hclk"] {
                if let Some(tbl) = map_get(sg, cat).and_then(Value::as_map) {
                    for (k, v) in tbl {
                        if let (Some(cls), Some(arr)) = (k.as_str(), v.as_array())
                            && let Some((min_ps, max_ps)) = parse_timing_quad(arr)
                        {
                            let dp = DelayPair {
                                min: DelayPs(min_ps),
                                max: DelayPs(max_ps),
                            };
                            class_delay.insert(cls.to_owned(), dp);
                            if cat == "glbsrc" && cls == "BRANCH_PCLK" {
                                class_delay.insert("GCLK_BRANCH".to_owned(), dp);
                            }
                        }
                    }
                }
            }
        }
        // Match `nextpnr-himbaechel` (`gowin_arch_gen.py`): cell output pins
        // (`LUT_OUT`, `FF_OUT`, `OF`) have fanout-only delay (~10 ps, since cell
        // arcs already include output driver delay), and local input/mux classes
        // (`LUT_IN`, `DI`, `SEL`) have 0 ps base delay instead of 142–300 ps fallback.
        for cls in ["LUT_OUT", "FF_OUT", "OF"] {
            class_delay
                .entry(cls.to_owned())
                .or_insert(DelayPair::uniform(10));
        }
        for cls in ["LUT_IN", "DI", "SEL"] {
            class_delay
                .entry(cls.to_owned())
                .or_insert(DelayPair::uniform(0));
        }
        // Extract real per-speed-grade cell & setup/hold timing from Apycula `timing[speed]`.
        let mut cell_timing = GowinTiming::gw1n9c_c6i5();
        if let Some(sg) = sg_timing {
            let read_pair = |cat: &str, key: &str| -> Option<(i32, i32)> {
                let arr = map_get(sg, cat)?
                    .as_map()
                    .and_then(|m| {
                        m.iter()
                            .find_map(|(k, v)| (k.as_str() == Some(key)).then_some(v))
                    })?
                    .as_array()?;
                parse_timing_quad(arr)
            };
            for (i, key) in ["a_f", "b_f", "c_f", "d_f"].iter().enumerate() {
                if let Some(p) = read_pair("lut", key) {
                    cell_timing.lut_i[i] = p;
                }
            }
            if let Some(p) = read_pair("lut", "m0_ofx0") {
                cell_timing.mux_sel = p;
            }
            if let (Some(a_ofx), Some(a_f)) = (read_pair("lut", "a_ofx"), read_pair("lut", "a_f")) {
                cell_timing.mux_in = (
                    a_ofx.0.saturating_sub(a_f.0).max(0),
                    a_ofx.1.saturating_sub(a_f.1).max(0),
                );
            } else if let Some(p) = read_pair("lut", "fx_ofx1") {
                cell_timing.mux_in = p;
            }
            if let Some(p) = read_pair("alu", "fci_fco") {
                cell_timing.alu_cin_cout = p;
            }
            if let Some(p) = read_pair("alu", "fci_f0") {
                cell_timing.alu_cin_sum = p;
            }
            for (i, key) in ["a0_fco", "b0_fco", "d0_fco"].iter().enumerate() {
                if let Some(p) = read_pair("alu", key) {
                    cell_timing.alu_i_cout[i] = p;
                }
            }
            for (i, key) in ["a_f", "b_f", "d_f"].iter().enumerate() {
                if let Some(p) = read_pair("alu", key) {
                    cell_timing.alu_i_sum[i] = p;
                }
            }
            if let Some(p) = read_pair("dff", "clk_qpos") {
                cell_timing.dff_clk_q = p;
            }
            if let Some((_, max_ps)) = read_pair("dff", "di_clksetpos") {
                cell_timing.dff_setup_ps = max_ps;
            }
            if let Some((_, max_ps)) = read_pair("dff", "di_clkholdpos") {
                cell_timing.dff_hold_ps = max_ps;
            }
            if let Some(reg_p) = read_pair("bram", "clka_doa") {
                // Conservative upper bound covering unregistered (`*_bypass`) BRAM outputs
                // when `Arch::cell_delay` does not inspect cell params.
                let bypass_max = read_pair("bram", "clk_do_bypass")
                    .or_else(|| read_pair("bram", "clka_doa_bypass"))
                    .map_or(reg_p.1, |b| b.1);
                cell_timing.bram_clk_q = (reg_p.0, reg_p.1.max(bypass_max));
            }
        }
        let pip_delay_for = |src_w: &str, is_clock_pip: bool| -> DelayPair {
            // Apycula's `wire_delay` classifies `F0` as `LUT_IN` rather than `LUT_OUT`
            // (which lists `F1..F7`); handle `F0` explicitly as a 10 ps LUT output.
            if src_w == "F0" {
                return DelayPair::uniform(10);
            }
            if let Some(cls) = wire_class.get(src_w)
                && let Some(&dp) = class_delay.get(cls)
            {
                return dp;
            }
            if is_clock_pip {
                // Dedicated global clock tree PIPs (`SPINE`/`GT`/`GBO`/`GB`) must stay
                // cheaper than general-fabric `X2` wires (~178 ps) so clock nets stay on
                // the global clock network instead of spilling onto general routing.
                return DelayPair::uniform(25);
            }
            // Fallback for wires without an explicit class (e.g. local muxes).
            if src_w.starts_with("X0") || src_w.starts_with('F') || src_w.starts_with('Q') {
                class_delay.get("X0").copied().unwrap_or(DelayPair {
                    min: DelayPs(229),
                    max: DelayPs(327),
                })
            } else {
                DelayPair {
                    min: DelayPs(200),
                    max: DelayPs(300),
                }
            }
        };
        let is_clock_pip_for = |src_w: &str, from_clk_map: bool| -> bool {
            from_clk_map
                || wire_class.get(src_w).is_some_and(|cls| {
                    matches!(
                        cls.as_str(),
                        "CENT_SPINE_PCLK"
                            | "SPINE_TAP_PCLK"
                            | "TAP_BRANCH_PCLK"
                            | "GCLK_BRANCH"
                            | "BRANCH_PCLK"
                            | "X0CLK"
                    )
                })
                || src_w.starts_with("GB")
                || src_w.starts_with("GT")
                || src_w.starts_with("SPINE")
                || src_w.starts_with("HCLK")
                || src_w.starts_with("GCLK")
                || src_w.starts_with("PCLK")
        };

        // 5. Parse `tiles` (only bels.portmap, pips, clock_pips)
        let tiles_val = map_get(&root, "tiles").ok_or_else(|| db_err("missing `tiles`"))?;
        let mut tiles: FxHashMap<i64, ParsedTile> = FxHashMap::default();
        for (tk, tv) in tiles_val
            .as_map()
            .ok_or_else(|| db_err("`tiles` is not a map"))?
        {
            let ttyp = as_i64(tk, "tile type id")?;
            let mut bels_map: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
            let mut iob_diff_true_lvds: BTreeMap<String, bool> = BTreeMap::new();
            if let Some(bels_v) = map_get(tv, "bels").and_then(Value::as_map) {
                for (bk, bv) in bels_v {
                    let bname = as_str(bk, "bel name")?.to_owned();
                    let is_diff = map_get(bv, "is_diff")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    let simplified_iob = map_get(bv, "simplified_iob")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    let is_true_lvds = map_get(bv, "is_true_lvds")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    if is_diff && !simplified_iob {
                        iob_diff_true_lvds.insert(bname.clone(), is_true_lvds);
                    }
                    let mut portmap = BTreeMap::new();
                    if let Some(pm) = map_get(bv, "portmap").and_then(Value::as_map) {
                        for (pk, pv) in pm {
                            let Some(pn) = pk.as_str() else {
                                continue;
                            };
                            if let Some(wn) = pv.as_str() {
                                portmap.insert(pn.to_owned(), wn.to_owned());
                            } else if let Some(arr) = pv.as_array() {
                                for (i, elem) in arr.iter().enumerate() {
                                    if let Some(wn) = elem.as_str() {
                                        portmap.insert(format!("{pn}{i}"), wn.to_owned());
                                    } else if let Some(inner) = elem.as_array() {
                                        for (j, sub) in inner.iter().enumerate() {
                                            if let Some(wn) = sub.as_str() {
                                                portmap
                                                    .insert(format!("{pn}{i}_{j}"), wn.to_owned());
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    bels_map.insert(bname, portmap);
                }
            }
            let parse_pip_map = |field: &str| -> Result<BTreeMap<String, Vec<String>>, GowinError> {
                let mut out = BTreeMap::new();
                if let Some(pm) = map_get(tv, field).and_then(Value::as_map) {
                    for (dk, dv) in pm {
                        let dst = as_str(dk, "pip dst")?.to_owned();
                        let mut srcs = Vec::new();
                        if let Some(sm) = dv.as_map() {
                            for (sk, _) in sm {
                                srcs.push(as_str(sk, "pip src")?.to_owned());
                            }
                        }
                        srcs.sort();
                        out.insert(dst, srcs);
                    }
                }
                Ok(out)
            };
            let pips = parse_pip_map("pips")?;
            let clock_pips = parse_pip_map("clock_pips")?;
            tiles.insert(
                ttyp,
                ParsedTile {
                    bels: bels_map,
                    iob_diff_true_lvds,
                    pips,
                    clock_pips,
                },
            );
        }

        // 6. Build canonical node equivalence classes from `nodes` + `wire2global`
        let mut uf = UnionFind::new();
        if let Some(nodes_val) = map_get(&root, "nodes").and_then(Value::as_map) {
            for (_nname, nval) in nodes_val {
                let Some(ntup) = nval.as_array() else {
                    continue;
                };
                if ntup.len() < 2 {
                    continue;
                }
                let Some(members) = ntup[1].as_array() else {
                    continue;
                };
                let mut first_key: Option<String> = None;
                for m in members {
                    let Some(marr) = m.as_array() else { continue };
                    if marr.len() != 3 {
                        continue;
                    }
                    let (Some(r), Some(c), Some(w)) =
                        (marr[0].as_i64(), marr[1].as_i64(), marr[2].as_str())
                    else {
                        continue;
                    };
                    let key = wire2global(r as i32 + 1, c as i32 + 1, rows as i32, cols as i32, w);
                    if let Some(ref fk) = first_key {
                        uf.union(fk, &key);
                    } else {
                        uf.find(&key);
                        first_key = Some(key);
                    }
                }
            }
        }

        // Bidirectional 1-hop `SN{1,2}0` / `EW{1,2}0` wires: Apycula's `nodes` table
        // omits these, so union each tile's `SN{i}0` with its `N1{i}`/`S1{i}` roots and
        // `EW{i}0` with its `W1{i}`/`E1{i}` roots (matching nextpnr `create_nodes`,
        // with `wire2global` already handling edge U-turns).
        for r in 0..rows {
            let row1 = r + 1;
            for c in 0..cols {
                let col1 = c + 1;
                for i in [1u8, 2u8] {
                    let sn = format!("R{row1}C{col1}_SN{i}0");
                    uf.union(&sn, &format!("R{row1}C{col1}_N1{i}"));
                    uf.union(&sn, &format!("R{row1}C{col1}_S1{i}"));
                    let ew = format!("R{row1}C{col1}_EW{i}0");
                    uf.union(&ew, &format!("R{row1}C{col1}_W1{i}"));
                    uf.union(&ew, &format!("R{row1}C{col1}_E1{i}"));
                }
            }
        }

        // Dedicated ALU carry-chain nodes (`COUT{i}`/`CIN{i+1}` and `X{x-1}/COUT5` -> `X{x}/CIN0`)
        let is_logic = |r: usize, c: usize| -> bool {
            c < cols
                && tiles
                    .get(&grid[r][c])
                    .is_some_and(|t| t.bels.contains_key("ALU0"))
        };
        for r in 0..rows {
            for c in 0..cols {
                if !is_logic(r, c) {
                    continue;
                }
                for i in 0..5 {
                    let a = wire2global(
                        r as i32 + 1,
                        c as i32 + 1,
                        rows as i32,
                        cols as i32,
                        &format!("COUT{i}"),
                    );
                    let b = wire2global(
                        r as i32 + 1,
                        c as i32 + 1,
                        rows as i32,
                        cols as i32,
                        &format!("CIN{}", i + 1),
                    );
                    uf.union(&a, &b);
                }
                if c > 1 && is_logic(r, c - 1) {
                    let a = wire2global(r as i32 + 1, c as i32, rows as i32, cols as i32, "COUT5");
                    let b =
                        wire2global(r as i32 + 1, c as i32 + 1, rows as i32, cols as i32, "CIN0");
                    uf.union(&a, &b);
                }
                // `MUX2_LUT8.I0` (`X{x}/OF30`) is the `MUX2_LUT7` output of the next
                // logic tile (`X{x+1}/OF3`), as in nextpnr `gowin_arch_gen.py`.
                if is_logic(r, c + 1) {
                    let a =
                        wire2global(r as i32 + 1, c as i32 + 1, rows as i32, cols as i32, "OF30");
                    let b =
                        wire2global(r as i32 + 1, c as i32 + 2, rows as i32, cols as i32, "OF3");
                    uf.union(&a, &b);
                }
            }
        }

        // 7. Materialize wires, BELs, PIPs, and package PINs
        let mut node_id: FxHashMap<String, WireId> = FxHashMap::default();
        let mut wire_coords: Vec<TileCoord> = Vec::new();
        let mut wire_names: Vec<String> = Vec::new();

        let mut get_wire = |row: usize, col: usize, wname: &str| -> WireId {
            let gname = wire2global(
                row as i32 + 1,
                col as i32 + 1,
                rows as i32,
                cols as i32,
                wname,
            );
            let canon = uf.find(&gname);
            if let Some(&wid) = node_id.get(&canon) {
                return wid;
            }
            let wid = WireId(wire_coords.len() as u32);
            node_id.insert(canon, wid);
            wire_coords.push(TileCoord {
                x: col as u16,
                y: row as u16,
            });
            wire_names.push(format!("X{col}Y{row}/{wname}"));
            wid
        };

        let mut bels: Vec<GowinBel> = Vec::new();
        let mut bel_by_loc_name: FxHashMap<(u16, u16, String), BelId> = FxHashMap::default();
        let mut pips: Vec<GowinPip> = Vec::new();
        let mut io_loc_map: FxHashMap<String, BelId> = FxHashMap::default();
        let mut diff_iob_true_lvds: FxHashMap<BelId, bool> = FxHashMap::default();

        let mut push_bel = |x: u16,
                            y: u16,
                            z: u16,
                            kind: &str,
                            name: &str,
                            pins: BTreeMap<String, WireId>|
         -> BelId {
            let id = BelId(bels.len() as u32);
            bel_by_loc_name.insert((x, y, name.to_owned()), id);
            bels.push(GowinBel {
                id,
                kind: kind.to_owned(),
                name: name.to_owned(),
                coord: TileCoord { x, y },
                z,
                pins,
            });
            id
        };

        for (r, grid_row) in grid.iter().enumerate() {
            for (c, tile_name) in grid_row.iter().enumerate() {
                let Some(t) = tiles.get(tile_name) else {
                    continue;
                };
                let tbrl = if t.bels.contains_key("IOBA") || t.bels.contains_key("IOBB") {
                    rc2tbrl_0(&corner_tiles_io, rows, cols, r, c)
                } else {
                    None
                };
                let mut seen_pips: FxHashSet<(WireId, WireId)> = FxHashSet::default();

                for (bname, portmap) in &t.bels {
                    if let Some(rest) = bname.strip_prefix("LUT") {
                        if let Ok(idx) = rest.parse::<u16>() {
                            let mut pins = BTreeMap::new();
                            for (pn, wn) in portmap {
                                pins.insert(pn.clone(), get_wire(r, c, wn));
                            }
                            push_bel(c as u16, r as u16, idx * 2, "LUT4", bname, pins);
                        }
                    } else if let Some(rest) = bname.strip_prefix("DFF") {
                        if let Ok(idx) = rest.parse::<u16>() {
                            let cls_idx = if idx < 6 { idx / 2 } else { 2 };
                            let xd_w = get_wire(r, c, &format!("XD{idx}"));
                            let f_w = get_wire(r, c, &format!("F{idx}"));
                            let q_w = get_wire(r, c, &format!("Q{idx}"));
                            let clk_w = get_wire(r, c, &format!("CLK{cls_idx}"));
                            let ce_w = get_wire(r, c, &format!("CE{cls_idx}"));
                            let lsr_w = get_wire(r, c, &format!("LSR{cls_idx}"));
                            let mut pins = BTreeMap::new();
                            pins.insert("CE".into(), ce_w);
                            pins.insert("CLEAR".into(), lsr_w);
                            pins.insert("CLK".into(), clk_w);
                            pins.insert("D".into(), xd_w);
                            pins.insert("PRESET".into(), lsr_w);
                            pins.insert("Q".into(), q_w);
                            pins.insert("RESET".into(), lsr_w);
                            pins.insert("SET".into(), lsr_w);
                            push_bel(c as u16, r as u16, idx * 2 + 1, "DFF", bname, pins);
                            if f_w != xd_w && seen_pips.insert((f_w, xd_w)) {
                                pips.push(GowinPip {
                                    src: f_w,
                                    dst: xd_w,
                                    tile: TileCoord {
                                        x: c as u16,
                                        y: r as u16,
                                    },
                                    dst_local: format!("XD{idx}"),
                                    src_local: format!("F{idx}"),
                                    delay: DelayPair::uniform(0),
                                    is_clock: false,
                                });
                            }
                            let sel_name = format!("SEL{idx}");
                            if t.pips.contains_key(&sel_name) {
                                let sel_w = get_wire(r, c, &sel_name);
                                if sel_w != xd_w && seen_pips.insert((sel_w, xd_w)) {
                                    pips.push(GowinPip {
                                        src: sel_w,
                                        dst: xd_w,
                                        tile: TileCoord {
                                            x: c as u16,
                                            y: r as u16,
                                        },
                                        dst_local: format!("XD{idx}"),
                                        src_local: sel_name,
                                        delay: DelayPair::uniform(0),
                                        is_clock: false,
                                    });
                                }
                            }
                        }
                    } else if let Some(rest) = bname.strip_prefix("ALU") {
                        if let Ok(idx) = rest.parse::<u16>() {
                            let mut pins = BTreeMap::new();
                            pins.insert("CIN".into(), get_wire(r, c, &format!("CIN{idx}")));
                            pins.insert("COUT".into(), get_wire(r, c, &format!("COUT{idx}")));
                            pins.insert("I0".into(), get_wire(r, c, &format!("A{idx}")));
                            pins.insert("I1".into(), get_wire(r, c, &format!("B{idx}")));
                            pins.insert("I2".into(), get_wire(r, c, &format!("C{idx}")));
                            pins.insert("I3".into(), get_wire(r, c, &format!("D{idx}")));
                            pins.insert("SUM".into(), get_wire(r, c, &format!("F{idx}")));
                            push_bel(c as u16, r as u16, 30 + idx, "ALU", bname, pins);
                        }
                    } else if bname == "IOBA" || bname == "IOBB" {
                        let z = if bname == "IOBA" { 0 } else { 1 };
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            // Apycula names the tristate enable pin `OE`, while Gowin
                            // primitives (`IOBUF`/`TBUF`) and nextpnr use `OEN`.
                            let bel_pin = if pn == "OE" { "OEN" } else { pn.as_str() };
                            pins.insert(bel_pin.to_owned(), get_wire(r, c, wn));
                        }
                        let bid = push_bel(c as u16, r as u16, z, "IOB", bname, pins);
                        if let Some(&is_true_lvds) = t.iob_diff_true_lvds.get(bname) {
                            diff_iob_true_lvds.insert(bid, is_true_lvds);
                        }
                        if let Some(ref base) = tbrl {
                            let suffix = bname.chars().last().unwrap();
                            io_loc_map.insert(format!("{base}{suffix}"), bid);
                        }
                    } else if (bname == "IOLOGICA" || bname == "IOLOGICB") && !portmap.is_empty() {
                        let is_a = bname == "IOLOGICA";
                        let fclk_wire = if is_a { "FCLKA" } else { "FCLKB" };
                        let has_hclk_fclk = hclk_pips
                            .get(&(r, c))
                            .is_some_and(|m| m.contains_key(fclk_wire));
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            let wire_name = if pn == "FCLK" && has_hclk_fclk {
                                fclk_wire
                            } else {
                                wn.as_str()
                            };
                            pins.insert(pn.clone(), get_wire(r, c, wire_name));
                        }
                        let (z_o, name_o, z_i, name_i) = if is_a {
                            (
                                crate::IOLOGICA_O_Z,
                                "IOLOGICAO",
                                crate::IOLOGICA_I_Z,
                                "IOLOGICAI",
                            )
                        } else {
                            (
                                crate::IOLOGICB_O_Z,
                                "IOLOGICBO",
                                crate::IOLOGICB_I_Z,
                                "IOLOGICBI",
                            )
                        };
                        push_bel(c as u16, r as u16, z_o, "IOLOGICO", name_o, pins.clone());
                        push_bel(c as u16, r as u16, z_i, "IOLOGICI", name_i, pins);
                    } else if bname == "DLL" && !portmap.is_empty() {
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            pins.insert(pn.clone(), get_wire(r, c, wn));
                        }
                        push_bel(c as u16, r as u16, crate::DLL_Z, "DLL", "DLL", pins);
                    } else if bname == "DQS" && !portmap.is_empty() {
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            pins.insert(pn.clone(), get_wire(r, c, wn));
                        }
                        push_bel(c as u16, r as u16, crate::DQS_Z, "DQS", "DQS", pins);
                    } else if bname == "BSRAM" && !portmap.is_empty() {
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            pins.insert(pn.clone(), get_wire(r, c, wn));
                        }
                        push_bel(c as u16, r as u16, crate::BSRAM_Z, "BSRAM", "BSRAM", pins);
                    } else if (bname == "RPLLA" || bname == "PLLVR")
                        && !portmap.is_empty()
                        && !disabled_plls.contains(&(r, c))
                    {
                        let bel_kind = if bname == "PLLVR" { "PLLVR" } else { "rPLL" };
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            pins.insert(pn.clone(), get_wire(r, c, wn));
                        }
                        push_bel(c as u16, r as u16, crate::PLL_Z, bel_kind, "PLL", pins);
                    } else if bname == "RAM16"
                        && !portmap.is_empty()
                        && ssram_tile_types.contains(tile_name)
                    {
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            pins.insert(pn.clone(), get_wire(r, c, wn));
                        }
                        push_bel(
                            c as u16,
                            r as u16,
                            crate::arch::RAM16_Z,
                            "RAM16SDP4",
                            "RAM16SDP4",
                            pins,
                        );
                    } else if let Some((dsp_kind, dsp_z)) = dsp_bel_spec(bname)
                        && !portmap.is_empty()
                    {
                        let mut pins = BTreeMap::new();
                        for (pn, wn) in portmap {
                            pins.insert(pn.clone(), get_wire(r, c, wn));
                        }
                        push_bel(c as u16, r as u16, dsp_z, dsp_kind, bname, pins);
                    }
                }

                // Global clock buffer (`BUFG`) BELs from `extra_func[(r, c)]["buf"]["BUFG"]`.
                // `BUFG` is a zero-fuse clock-gate marker in `gowin_pack`: its output sits on
                // the real `GLOBAL_CLK` clock-gate wire (`CLK0`/`CLK1` -> `SPINE*`), while its
                // input uses a tile-local `BUFG{i}_I` wire fed by parallel copies of the real
                // fabric-to-gate PIPs (emitting the real `X{c}Y{r}/{wire}/{src}` PIP names) so
                // the input and output nets never collide on the same wire in the router.
                if let Some(wires) = bufg_bels.get(&(r, c)) {
                    for (i, wire) in wires.iter().enumerate() {
                        let w_in = get_wire(r, c, &format!("BUFG{i}_I"));
                        let w_out = get_wire(r, c, wire);
                        let mut pins = BTreeMap::new();
                        pins.insert("I".into(), w_in);
                        pins.insert("O".into(), w_out);
                        push_bel(
                            c as u16,
                            r as u16,
                            crate::BUFG_Z + i as u16,
                            "BUFG",
                            &format!("BUFG{i}"),
                            pins,
                        );
                        for (pip_map, is_clk) in [(&t.pips, false), (&t.clock_pips, true)] {
                            if let Some(srcs) = pip_map.get(wire) {
                                for src_w in srcs {
                                    let src_id = get_wire(r, c, src_w);
                                    if src_id != w_in && seen_pips.insert((src_id, w_in)) {
                                        pips.push(GowinPip {
                                            src: src_id,
                                            dst: w_in,
                                            tile: TileCoord {
                                                x: c as u16,
                                                y: r as u16,
                                            },
                                            dst_local: wire.clone(),
                                            src_local: src_w.clone(),
                                            delay: pip_delay_for(src_w, is_clk),
                                            is_clock: is_clock_pip_for(src_w, is_clk),
                                        });
                                    }
                                }
                            }
                        }
                    }
                }

                // HCLK dynamic enable (`DHCEN`) BELs from `extra_func[(r, c)]["dhcen"]`.
                // Like `BUFG`, `CLKIN` uses a virtual `DHCEN_{hclk_w}_CLKIN` wire (keyed by
                // `hclk_w` because multiple CE tiles can target the same HCLK tile) fed by
                // parallel copies of the real `hclk_pips` into `hclk_wire`, while `CLKOUT`
                // sits on the real `hclk_wire` (`HCLK_IN0..3` / `HCLK_BANK_OUT0..1`) and
                // `CE` sits on the control wire in tile `(r, c)`.
                if let Some(entries) = dhcen_bels.get(&(r, c)) {
                    for (
                        i,
                        DhcenEntry {
                            ce_w,
                            hclk_r,
                            hclk_c,
                            hclk_w,
                        },
                    ) in entries.iter().enumerate()
                    {
                        debug_assert!(i < 6, "unexpected DHCEN index {i} >= 6 in tile ({r}, {c})");
                        let w_ce = get_wire(r, c, ce_w);
                        let w_in = get_wire(*hclk_r, *hclk_c, &format!("DHCEN_{hclk_w}_CLKIN"));
                        let w_out = get_wire(*hclk_r, *hclk_c, hclk_w);
                        let mut pins = BTreeMap::new();
                        pins.insert("CE".into(), w_ce);
                        pins.insert("CLKIN".into(), w_in);
                        pins.insert("CLKOUT".into(), w_out);
                        push_bel(
                            c as u16,
                            r as u16,
                            crate::DHCEN_Z + i as u16,
                            "DHCEN",
                            &format!("DHCEN{i}"),
                            pins,
                        );
                        if let Some(srcs) = hclk_pips
                            .get(&(*hclk_r, *hclk_c))
                            .and_then(|m| m.get(hclk_w))
                        {
                            for src_w in srcs {
                                let src_id = get_wire(*hclk_r, *hclk_c, src_w);
                                if src_id != w_in && seen_pips.insert((src_id, w_in)) {
                                    pips.push(GowinPip {
                                        src: src_id,
                                        dst: w_in,
                                        tile: TileCoord {
                                            x: *hclk_c as u16,
                                            y: *hclk_r as u16,
                                        },
                                        dst_local: hclk_w.clone(),
                                        src_local: src_w.clone(),
                                        delay: pip_delay_for(src_w, true),
                                        is_clock: is_clock_pip_for(src_w, true),
                                    });
                                }
                            }
                        }
                    }
                }

                // GW5A `PLLA` BEL from `extra_func[(r, c)]["pll"]`.
                if let Some(pm) = plla_bels.get(&(r, c))
                    && !disabled_plls.contains(&(r, c))
                {
                    let mut pins = BTreeMap::new();
                    for (pn, wn) in pm {
                        pins.insert(pn.clone(), get_wire(r, c, wn));
                    }
                    push_bel(c as u16, r as u16, crate::PLL_Z, "PLLA", "PLL", pins);
                }

                // GW5A `PINCFG` BEL from `extra_func[(r, c)]["pincfg"]`.
                if let Some(pm) = pincfg_bels.get(&(r, c)) {
                    let mut pins = BTreeMap::new();
                    for (pn, wn) in pm {
                        pins.insert(pn.clone(), get_wire(r, c, wn));
                    }
                    push_bel(
                        c as u16,
                        r as u16,
                        crate::PINCFG_Z,
                        "PINCFG",
                        "PINCFG",
                        pins,
                    );
                }

                // Wide-LUT muxes are not Apycula BELs: synthesize them once per logic
                // tile (8 LUTs + ALUs), exactly as nextpnr `create_logic_tiletype`.
                if t.bels.contains_key("ALU0")
                    && (0..8).all(|i| t.bels.contains_key(&format!("LUT{i}")))
                {
                    for wb in WIDE_LUT_BELS {
                        let mut pins = BTreeMap::new();
                        for (pin, wire) in
                            [("I0", wb.i0), ("I1", wb.i1), ("O", wb.o), ("S0", wb.s0)]
                        {
                            pins.insert(pin.to_owned(), get_wire(r, c, wire));
                        }
                        push_bel(c as u16, r as u16, wb.z, wb.kind, wb.name, pins);
                    }
                }

                let bufg_gate_wires = bufg_bels.get(&(r, c));
                for (pip_map, is_clk) in [
                    (Some(&t.pips), false),
                    (Some(&t.clock_pips), true),
                    (hclk_pips.get(&(r, c)), true),
                ]
                .into_iter()
                .filter_map(|(m, is_clk)| m.map(|m| (m, is_clk)))
                {
                    for (dst_w, srcs) in pip_map {
                        if dst_w == "VCC" || dst_w == "VSS" {
                            continue;
                        }
                        // Never allow fabric nets to bypass a `BUFG` clock-gate BEL:
                        // entry into a clock-gate wire must go through its `BUFG{i}` BEL.
                        if bufg_gate_wires.is_some_and(|ws| ws.iter().any(|w| w == dst_w)) {
                            continue;
                        }
                        let dst_id = get_wire(r, c, dst_w);
                        for src_w in srcs {
                            let src_id = get_wire(r, c, src_w);
                            if src_id != dst_id && seen_pips.insert((src_id, dst_id)) {
                                pips.push(GowinPip {
                                    src: src_id,
                                    dst: dst_id,
                                    tile: TileCoord {
                                        x: c as u16,
                                        y: r as u16,
                                    },
                                    dst_local: dst_w.clone(),
                                    src_local: src_w.clone(),
                                    delay: pip_delay_for(src_w, is_clk),
                                    is_clock: is_clock_pip_for(src_w, is_clk),
                                });
                            }
                        }
                    }
                }
            }
        }

        // Global constant drivers (chip-wide `VCC`/`VSS` wires) at tile (0, 0).
        let mut vcc_pins = BTreeMap::new();
        vcc_pins.insert("V".into(), get_wire(0, 0, "VCC"));
        push_bel(0, 0, 900, "VCC", "VCC", vcc_pins);
        let mut gnd_pins = BTreeMap::new();
        gnd_pins.insert("G".into(), get_wire(0, 0, "VSS"));
        push_bel(0, 0, 901, "GND", "GND", gnd_pins);
        if let Some((gr, gc, ref gwire)) = gsr_bel {
            let mut gsr_pins = BTreeMap::new();
            gsr_pins.insert("GSRI".into(), get_wire(gr, gc, gwire));
            push_bel(gc as u16, gr as u16, 902, "GSR", "GSR", gsr_pins);
        }
        if let Some((or, oc, ref otype)) = osc_bel {
            let mut osc_pins = BTreeMap::new();
            if let Some(pm) = tiles.get(&grid[or][oc]).and_then(|t| t.bels.get(otype)) {
                for (pn, wn) in pm {
                    osc_pins.insert(pn.clone(), get_wire(or, oc, wn));
                }
            }
            push_bel(oc as u16, or as u16, crate::OSC_Z, otype, otype, osc_pins);
        }
        drop(get_wire);

        let mut wire_downhill: Vec<Vec<PipId>> = vec![Vec::new(); wire_coords.len()];
        for (idx, pip) in pips.iter().enumerate() {
            wire_downhill[pip.src.0 as usize].push(PipId(idx as u32));
        }

        let mut dqs_groups: BTreeMap<u32, TileCoord> = BTreeMap::new();
        if let Some(dg_map) = map_get(&root, "dqs_groups").and_then(Value::as_map) {
            for (k, v) in dg_map {
                if let (Some(gid), Some(rc)) = (k.as_u64(), v.as_array())
                    && rc.len() == 2
                    && let (Some(r), Some(c)) = (rc[0].as_u64(), rc[1].as_u64())
                {
                    dqs_groups.insert(
                        gid as u32,
                        TileCoord {
                            x: c as u16,
                            y: r as u16,
                        },
                    );
                }
            }
        }
        let mut dqs_pads: FxHashMap<BelId, (u32, bool)> = FxHashMap::default();
        if let Some(dp_map) = map_get(&root, "dqs_pads").and_then(Value::as_map) {
            for (k, v) in dp_map {
                if let (Some(loc), Some(arr)) = (k.as_str(), v.as_array())
                    && arr.len() == 2
                    && let (Some(gid), Some(is_strobe)) = (arr[0].as_u64(), arr[1].as_bool())
                    && let Some(&bid) = io_loc_map.get(loc)
                {
                    dqs_pads.insert(bid, (gid as u32, is_strobe));
                }
            }
        }
        let mut bottom_io_tiles: std::collections::BTreeSet<TileCoord> =
            std::collections::BTreeSet::new();
        // Apycula stores `bottom_io` as a 3-tuple `(wire0, wire1, [(mode0_0, mode0_1), ...])`
        // (e.g. `('D6', 'C6', [('VSS', 'VSS'), ('VCC', 'VSS')])` on GW1N-9C, or `('', '', [])` on GW2A).
        if let Some(bio_arr) = map_get(&root, "bottom_io").and_then(Value::as_array)
            && bio_arr.len() == 3
            && bio_arr[0].as_str().is_some_and(|s| !s.is_empty())
            && rows > 0
        {
            let bottom_y = (rows - 1) as u16;
            for c in 0..cols {
                bottom_io_tiles.insert(TileCoord {
                    x: c as u16,
                    y: bottom_y,
                });
            }
        }

        let mut pin_to_bel: FxHashMap<String, BelId> = FxHashMap::default();
        for (pin_num, loc_name) in pin_table {
            if let Some(&bid) = io_loc_map.get(&loc_name) {
                pin_to_bel.insert(pin_num, bid);
            }
        }
        // Also index raw IOB site names (`IOL3A`, `IOR11B`, ...) so internal
        // wire-bonded interfaces (e.g. GW2AR-18C SDRAM) can constrain by site name.
        for (loc_name, bid) in io_loc_map {
            pin_to_bel.entry(loc_name).or_insert(bid);
        }

        Ok(Self {
            meta: DeviceMeta {
                family: "gowin".into(),
                part: part.to_owned(),
                package: pkg,
                speed_grade: speed,
                source_version: format!("apycula-{family_code}"),
                width,
                height,
            },
            family_code: family_code.to_owned(),
            bels,
            bel_by_loc_name,
            pin_to_bel,
            wire_coords,
            wire_names,
            wire_downhill,
            pips,
            timing: cell_timing,
            dqs_groups,
            dqs_pads,
            bottom_io_tiles,
            diff_iob_true_lvds,
        })
    }
}
