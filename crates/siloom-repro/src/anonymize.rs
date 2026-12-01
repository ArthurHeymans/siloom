//! Deterministic, fail-closed identifier anonymization across Yosys JSON netlists and constraints.

use crate::bundle::ReproInputs;
use crate::constraints::{rewrite_pin_constraints, rewrite_sdc_constraints};
use crate::error::ReproError;
use crate::yosys::{
    module_obj, module_obj_mut, parse_yosys_doc, resolve_top_module, resolve_top_module_from_doc,
    serialize_yosys_doc,
};
use serde_json::{Map, Value};
use std::collections::{BTreeMap, BTreeSet};

/// Allowlisted functional cell attributes retained during anonymization.
const ALLOWED_CELL_ATTRS: &[&str] = &[
    "keep",
    "module_not_derived",
    "init",
    "BEL",
    "LOC",
    "IO_TYPE",
    "blackbox",
    "whitebox",
];

/// Deterministic mapping produced by [`anonymize_inputs`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct RenameMap {
    /// `(original_top_module, anonymized_top_module)`.
    pub top_module: (String, String),
    /// Original cell name -> anonymized cell name (`c0`, `c1`, ...).
    pub cells: BTreeMap<String, String>,
    /// Original top-port name -> anonymized port name (`p0`, `p1`, ...).
    pub ports: BTreeMap<String, String>,
    /// Original non-port netname -> anonymized netname (`n0`, `n1`, ...).
    ///
    /// Note: any `netnames` entry sharing the exact name of a top port receives the
    /// port's `p...` name so port/netname identity stays aligned.
    pub nets: BTreeMap<String, String>,
}

impl RenameMap {
    /// Combined signal map covering both top ports and internal netnames.
    pub fn signal_map(&self) -> BTreeMap<String, String> {
        let mut combined = self.nets.clone();
        for (k, v) in &self.ports {
            combined.insert(k.clone(), v.clone());
        }
        combined
    }
}

/// Output of [`anonymize_inputs`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AnonymizedInputs {
    pub inputs: ReproInputs,
    pub rename_map: RenameMap,
}

fn indexed_name(prefix: char, idx: usize, total: usize) -> String {
    if total <= 10 {
        format!("{prefix}{idx}")
    } else {
        let width = (total - 1).to_string().len();
        format!("{prefix}{idx:0width$}")
    }
}

fn filter_cell_attrs(obj: &mut Map<String, Value>) {
    if let Some(attrs) = obj.get_mut("attributes").and_then(Value::as_object_mut) {
        attrs.retain(|k, _| ALLOWED_CELL_ATTRS.contains(&k.as_str()));
    }
}

fn clear_attrs(obj: &mut Map<String, Value>) {
    if let Some(attrs) = obj.get_mut("attributes").and_then(Value::as_object_mut) {
        attrs.clear();
    }
}

fn is_known_primitive_cell_type(kind: &str) -> bool {
    matches!(
        kind,
        // Generic / siloom mock primitives
        "LUT"
            | "LUT1"
            | "LUT2"
            | "LUT3"
            | "LUT4"
            | "LUT5"
            | "LUT6"
            | "LUT7"
            | "LUT8"
            | "DFF"
            | "DFFE"
            | "DFFR"
            | "DFFRE"
            | "DFFS"
            | "DFFSE"
            | "DFFP"
            | "DFFPE"
            | "DFFC"
            | "DFFCE"
            | "DFFN"
            | "DFFNE"
            | "DFFNR"
            | "DFFNRE"
            | "DFFNS"
            | "DFFNSE"
            | "DFFNP"
            | "DFFNPE"
            | "DFFNC"
            | "DFFNCE"
            | "CARRY"
            | "CARRY4"
            | "CARRY8"
            | "BUF"
            | "INV"
            | "IOB"
            | "IBUF"
            | "OBUF"
            | "IOBUF"
            | "TBUF"
            | "BUFG"
            | "BUFGCE"
            | "GSR"
            | "VCC"
            | "GND"
            // Yosys standard internal cells
            | "$lut"
            | "$dff"
            | "$dffe"
            | "$sdff"
            | "$sdffe"
            | "$adff"
            | "$adffe"
            | "$buf"
            | "$not"
            | "$and"
            | "$or"
            | "$xor"
            | "$mux"
            | "$_NOT_"
            | "$_AND_"
            | "$_OR_"
            | "$_XOR_"
            | "$_MUX_"
            | "$_DFF_P_"
            | "$_DFF_N_"
            | "$_DFFE_PP_"
            | "$_DFFE_PN_"
            | "$__ICE40_CARRY_WRAPPER"
            // Lattice iCE40 primitives
            | "ICESTORM_LC"
            | "ICESTORM_RAM"
            | "ICESTORM_DSP"
            | "ICESTORM_HFOSC"
            | "ICESTORM_LFOSC"
            | "ICESTORM_PLL"
            | "ICESTORM_SPRAM"
            | "SB_LUT4"
            | "SB_CARRY"
            | "SB_DFF"
            | "SB_DFFE"
            | "SB_DFFSR"
            | "SB_DFFR"
            | "SB_DFFSS"
            | "SB_DFFS"
            | "SB_DFFESR"
            | "SB_DFFER"
            | "SB_DFFESS"
            | "SB_DFFES"
            | "SB_DFFN"
            | "SB_DFFNE"
            | "SB_DFFNSR"
            | "SB_DFFNR"
            | "SB_DFFNSS"
            | "SB_DFFNS"
            | "SB_DFFNESR"
            | "SB_DFFNER"
            | "SB_DFFNESS"
            | "SB_DFFNES"
            | "SB_IO"
            | "SB_GB"
            | "SB_GB_IO"
            | "SB_RAM40_4K"
            | "SB_RAM40_4KNR"
            | "SB_RAM40_4KNW"
            | "SB_RAM40_4KNRNW"
            | "SB_SPRAM256KA"
            | "SB_MAC16"
            | "SB_PLL40_CORE"
            | "SB_PLL40_PAD"
            | "SB_PLL40_2_PAD"
            | "SB_PLL40_2F_CORE"
            | "SB_PLL40_2F_PAD"
            | "SB_HFOSC"
            | "SB_LFOSC"
            | "SB_WARMBOOT"
            | "SB_RGBA_DRV"
            | "SB_LEDDA_IP"
            | "SB_I2C"
            | "SB_SPI"
            // Gowin primitives
            | "ALU"
            | "ALU54D"
            | "CLKDIV"
            | "MUX2_LUT5"
            | "MUX2_LUT6"
            | "MUX2_LUT7"
            | "MUX2_LUT8"
            | "RAM16S1"
            | "RAM16S2"
            | "RAM16S4"
            | "RAM16SDP1"
            | "RAM16SDP2"
            | "RAM16SDP4"
            | "SP"
            | "SDP"
            | "DP"
            | "SPX9"
            | "SDPX9"
            | "DPX9"
            | "OSC"
            | "OSCA"
            | "OSCH"
            | "OSCF"
            | "OSCW"
            | "OSCZ"
            | "OSCO"
            | "rPLL"
            | "PLLVR"
            | "PLLA"
            | "MULT9X9"
            | "MULT18X18"
            | "MULT36X36"
            | "MULTALU18X18"
            | "MULTALU36X18"
            | "MULTADDALU18X18"
            | "PADD9"
            | "PADD18"
            // Xilinx / Interchange primitives
            | "FDCE"
            | "FDPE"
            | "FDRE"
            | "FDSE"
            | "MUXF7"
            | "MUXF8"
            | "RAMB18E1"
            | "RAMB36E1"
            | "RAMB36E2"
            | "URAM288"
            | "DSP48E1"
    )
}

fn is_blackbox_or_whitebox(module: &Map<String, Value>) -> bool {
    let Some(attrs) = module.get("attributes").and_then(Value::as_object) else {
        return false;
    };
    for key in ["blackbox", "whitebox"] {
        if let Some(val) = attrs.get(key) {
            let s = match val {
                Value::String(s) => s.clone(),
                other => other.to_string(),
            };
            if s.contains('1') {
                return true;
            }
        }
    }
    false
}

/// Build the exact STA-resolvable `name -> bit` map and canonical `bit -> Net::hier_name` map
/// matching `Netlist::from_yosys_json` + `siloom-sta`:
/// - Only the lexicographically first `netnames` entry per numeric bit is canonical (`Net::hier_name`).
/// - Every numeric top-port bit is also resolvable (overlaying `netnames`).
pub(crate) fn build_sta_bit_maps(
    module: &Map<String, Value>,
) -> (BTreeMap<String, u64>, BTreeMap<u64, String>) {
    let mut name_to_bit: BTreeMap<String, u64> = BTreeMap::new();
    let mut bit_to_canonical: BTreeMap<u64, String> = BTreeMap::new();

    if let Some(netnames) = module.get("netnames").and_then(Value::as_object) {
        for (net_name, info) in netnames {
            let Some(bits) = info.get("bits").and_then(Value::as_array) else {
                continue;
            };
            for (bit_idx, bit_val) in bits.iter().enumerate() {
                if let Some(bit_num) = bit_val.as_u64() {
                    let elem_name = if bits.len() == 1 {
                        net_name.clone()
                    } else {
                        format!("{net_name}[{bit_idx}]")
                    };
                    if let std::collections::btree_map::Entry::Vacant(e) =
                        bit_to_canonical.entry(bit_num)
                    {
                        e.insert(elem_name.clone());
                        name_to_bit.insert(elem_name, bit_num);
                    }
                }
            }
        }
    }

    // Pass 2: register IR-generated `$bit_<n>` canonical names for unnamed numeric bits
    // in ports and cells BEFORE overlaying top-port names. Uses `insert` (not `or_insert`)
    // because `Netlist::from_yosys_json` appends `$bit_<n>` nets after `netnames`, so in
    // `siloom-sta` the later `nl.nets` entry overwrites an earlier `netnames["$bit_<n>"]`.
    if let Some(ports) = module.get("ports").and_then(Value::as_object) {
        for port in ports.values() {
            if let Some(bits) = port.get("bits").and_then(Value::as_array) {
                for bit_val in bits {
                    if let Some(bit_num) = bit_val.as_u64()
                        && let std::collections::btree_map::Entry::Vacant(e) =
                            bit_to_canonical.entry(bit_num)
                    {
                        let fallback = format!("$bit_{bit_num}");
                        e.insert(fallback.clone());
                        name_to_bit.insert(fallback, bit_num);
                    }
                }
            }
        }
    }

    if let Some(cells) = module.get("cells").and_then(Value::as_object) {
        for cell_val in cells.values() {
            let Some(cell) = cell_val.as_object() else {
                continue;
            };
            if cell.get("type").and_then(Value::as_str) == Some("$scopeinfo") {
                continue;
            }
            if let Some(conns) = cell.get("connections").and_then(Value::as_object) {
                for bits_val in conns.values() {
                    if let Some(bits) = bits_val.as_array() {
                        for bit_val in bits {
                            if let Some(bit_num) = bit_val.as_u64()
                                && let std::collections::btree_map::Entry::Vacant(e) =
                                    bit_to_canonical.entry(bit_num)
                            {
                                let fallback = format!("$bit_{bit_num}");
                                e.insert(fallback.clone());
                                name_to_bit.insert(fallback, bit_num);
                            }
                        }
                    }
                }
            }
        }
    }

    // Pass 3: overlay every numeric top-port name/bit (matches `siloom-sta` precedence).
    if let Some(ports) = module.get("ports").and_then(Value::as_object) {
        for (port_name, port) in ports {
            let Some(bits) = port.get("bits").and_then(Value::as_array) else {
                continue;
            };
            for (bit_idx, bit_val) in bits.iter().enumerate() {
                if let Some(bit_num) = bit_val.as_u64() {
                    let elem_name = if bits.len() == 1 {
                        port_name.clone()
                    } else {
                        format!("{port_name}[{bit_idx}]")
                    };
                    name_to_bit.insert(elem_name, bit_num);
                }
            }
        }
    }

    (name_to_bit, bit_to_canonical)
}

/// Deterministically anonymize module, cell, port, and net identifiers across the Yosys JSON
/// netlist and any attached pin/SDC constraints while preserving structural validity and STA
/// clock resolution.
///
/// Fails closed (`ReproError::UnsupportedTransform`) if the netlist contains non-top user
/// modules (non-blackbox/whitebox) or if any constraint statement/target cannot be safely
/// rewritten. Non-top blackbox/whitebox definitions are dropped so no library paths or
/// blackbox names leak.
pub fn anonymize_inputs(inputs: &ReproInputs) -> Result<AnonymizedInputs, ReproError> {
    let mut doc = parse_yosys_doc(&inputs.netlist_json)?;
    let orig_top = resolve_top_module(&inputs.netlist_json, inputs.top.as_deref())
        .or_else(|_| resolve_top_module_from_doc(&doc, inputs.top.as_deref()))?;

    // Inspect non-top modules: fail closed on non-blackbox user modules, and drop blackbox/
    // whitebox definitions (which `Netlist::from_yosys_json` ignores) so no module names or
    // host paths leak.
    if let Some(modules) = doc.get_mut("modules").and_then(Value::as_object_mut) {
        let mut to_drop = BTreeSet::new();
        for (name, mod_val) in modules.iter() {
            if name == &orig_top {
                continue;
            }
            let Some(mod_obj) = mod_val.as_object() else {
                return Err(ReproError::InvalidYosysJson(format!(
                    "module `{name}` is not a JSON object"
                )));
            };
            if !is_blackbox_or_whitebox(mod_obj) {
                return Err(ReproError::UnsupportedTransform(format!(
                    "non-top user module `{name}` cannot be anonymized safely"
                )));
            }
            to_drop.insert(name.clone());
        }
        for name in to_drop {
            modules.remove(&name);
        }
    }
    let new_top = "m0".to_owned();

    // Record exact pre-anonymization STA resolution before mutating `doc`.
    let (orig_sta_to_bit, _) = build_sta_bit_maps(module_obj(&doc, &orig_top)?);

    // Strip top-level creator string.
    if let Some(root) = doc.as_object_mut() {
        root.remove("creator");
    }

    let mut rename_map = RenameMap {
        top_module: (orig_top.clone(), new_top.clone()),
        cells: BTreeMap::new(),
        ports: BTreeMap::new(),
        nets: BTreeMap::new(),
    };

    {
        let module = module_obj_mut(&mut doc, &orig_top)?;

        // Retain ONLY the `top` attribute on the top module.
        if let Some(attrs) = module.get_mut("attributes").and_then(Value::as_object_mut) {
            attrs.retain(|k, _| k == "top");
        }

        // 1. Rename top ports deterministically (`p0`, `p1`, ...).
        if let Some(ports_val) = module.get("ports").and_then(Value::as_object) {
            let mut port_keys: Vec<String> = ports_val.keys().cloned().collect();
            port_keys.sort();
            let total_ports = port_keys.len();
            let mut new_ports = Map::new();
            for (idx, old_name) in port_keys.into_iter().enumerate() {
                let new_name = indexed_name('p', idx, total_ports);
                if let Some(v) = ports_val.get(&old_name) {
                    new_ports.insert(new_name.clone(), v.clone());
                }
                rename_map.ports.insert(old_name, new_name);
            }
            module.insert("ports".to_owned(), Value::Object(new_ports));
        }

        // 2. Rename cells deterministically (`c0`, `c1`, ...), dropping `$scopeinfo` and
        //    retaining only allowlisted functional cell attributes.
        if let Some(cells_val) = module.get("cells").and_then(Value::as_object) {
            let mut cell_keys: Vec<String> = cells_val
                .iter()
                .filter(|(_, v)| v.get("type").and_then(Value::as_str) != Some("$scopeinfo"))
                .map(|(k, _)| k.clone())
                .collect();
            cell_keys.sort();
            let total_cells = cell_keys.len();
            let mut new_cells = Map::new();
            for (idx, old_name) in cell_keys.into_iter().enumerate() {
                let new_name = indexed_name('c', idx, total_cells);
                if let Some(mut v) = cells_val.get(&old_name).cloned() {
                    let kind = v.get("type").and_then(Value::as_str).ok_or_else(|| {
                        ReproError::InvalidYosysJson(format!(
                            "cell `{old_name}` is missing a string `type` field"
                        ))
                    })?;
                    if !is_known_primitive_cell_type(kind) {
                        return Err(ReproError::UnsupportedTransform(format!(
                            "non-primitive cell type `{kind}` on cell `{old_name}` cannot be anonymized safely"
                        )));
                    }
                    if let Some(obj) = v.as_object_mut() {
                        filter_cell_attrs(obj);
                    }
                    new_cells.insert(new_name.clone(), v);
                }
                rename_map.cells.insert(old_name, new_name);
            }
            module.insert("cells".to_owned(), Value::Object(new_cells));
        }

        // 3. Rename netnames deterministically and clear all netname attributes.
        if let Some(nets_val) = module.get("netnames").and_then(Value::as_object) {
            let mut other_net_keys: Vec<String> = nets_val
                .keys()
                .filter(|k| !rename_map.ports.contains_key(*k))
                .cloned()
                .collect();
            other_net_keys.sort();
            let total_nets = other_net_keys.len();
            for (idx, old_name) in other_net_keys.into_iter().enumerate() {
                let new_name = indexed_name('n', idx, total_nets);
                rename_map.nets.insert(old_name, new_name);
            }

            let mut all_net_keys: Vec<String> = nets_val.keys().cloned().collect();
            all_net_keys.sort();
            let mut new_nets = Map::new();
            for old_name in all_net_keys {
                let new_name = rename_map
                    .ports
                    .get(&old_name)
                    .or_else(|| rename_map.nets.get(&old_name))
                    .cloned()
                    .unwrap_or_else(|| old_name.clone());
                if let Some(mut v) = nets_val.get(&old_name).cloned() {
                    if let Some(obj) = v.as_object_mut() {
                        clear_attrs(obj);
                    }
                    new_nets.insert(new_name, v);
                }
            }
            module.insert("netnames".to_owned(), Value::Object(new_nets));
        }
    }

    // Map ONLY originally STA-resolvable targets to a post-anonymization target name that
    // is verified to resolve to the EXACT same numeric bit in `anon_sta_to_bit` (avoiding
    // any canonical name shadowed by a top port on a different bit).
    let (anon_sta_to_bit, anon_bit_to_canonical) = build_sta_bit_maps(module_obj(&doc, &orig_top)?);
    let mut anon_bit_to_verified: BTreeMap<u64, String> = BTreeMap::new();
    for (bit, canonical) in anon_bit_to_canonical {
        if anon_sta_to_bit.get(&canonical) == Some(&bit) {
            anon_bit_to_verified.insert(bit, canonical);
        }
    }
    for (name, bit) in &anon_sta_to_bit {
        anon_bit_to_verified
            .entry(*bit)
            .or_insert_with(|| name.clone());
    }

    let mut timing_map: BTreeMap<String, String> = BTreeMap::new();
    for (orig_name, bit) in &orig_sta_to_bit {
        if let Some(anon_target) = anon_bit_to_verified.get(bit) {
            timing_map.insert(orig_name.clone(), anon_target.clone());
        }
    }

    // Build exact numeric port-bit rename map (only live numeric port bits, no bus-base fallback).
    let mut live_port_bit_map: BTreeMap<String, String> = BTreeMap::new();
    if let Some(ports) = module_obj(&doc, &orig_top)?
        .get("ports")
        .and_then(Value::as_object)
    {
        for (orig_port, anon_port) in &rename_map.ports {
            if let Some(bits) = ports
                .get(anon_port)
                .and_then(|p| p.get("bits"))
                .and_then(Value::as_array)
            {
                for (bit_idx, bit_val) in bits.iter().enumerate() {
                    if bit_val.as_u64().is_some() {
                        let (orig_elem, anon_elem) = if bits.len() == 1 {
                            (orig_port.clone(), anon_port.clone())
                        } else {
                            (
                                format!("{orig_port}[{bit_idx}]"),
                                format!("{anon_port}[{bit_idx}]"),
                            )
                        };
                        live_port_bit_map.insert(orig_elem, anon_elem);
                    }
                }
            }
        }
    }

    // 4. Rename the top module key in `modules`.
    if let Some(modules) = doc.get_mut("modules").and_then(Value::as_object_mut)
        && let Some(top_val) = modules.remove(&orig_top)
    {
        modules.insert(new_top.clone(), top_val);
    }

    let netlist_json = serialize_yosys_doc(&doc)?;
    let pins = match &inputs.pins {
        Some(p) => Some(rewrite_pin_constraints(
            p,
            &rename_map.ports,
            &timing_map,
            true,
        )?),
        None => None,
    };
    let sdc = match inputs.sdc.as_deref() {
        Some(s) => Some(rewrite_sdc_constraints(
            s,
            &live_port_bit_map,
            &timing_map,
            &rename_map.cells,
            true,
        )?),
        None => None,
    };
    let top = inputs.top.as_ref().map(|_| new_top);

    Ok(AnonymizedInputs {
        inputs: ReproInputs {
            netlist_json,
            top,
            pins,
            sdc,
        },
        rename_map,
    })
}
