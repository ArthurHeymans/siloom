//! Independent Gowin PNR JSON decoder into canonical [`Netlist`].
//!
//! Supports two explicit verification depths:
//! - **Full routing (`wires: Some(&dyn GowinWireResolver)`)**: reconstructs
//!   every inter-cell signal directly from `netnames[].attributes.ROUTING` and
//!   `cells[].attributes.NEXTPNR_BEL`, validating BOTH endpoints of every PIP,
//!   validating all route roots and components globally, and ignoring
//!   `cells[].connections` for routed signals so physical routing mutations
//!   produce real counterexamples or fail closed.
//! - **Endpoints-only (`wires: None`)**: validates `NEXTPNR_BEL`, `ROUTING`
//!   syntax, global single-driver wire uniqueness, and slice endpoint
//!   consistency, then lowers the validated cell network.

use super::bsram::{PinConn, placed_sdp_x9, sdp_box_params, sdp_box_pins};
use crate::RoutingCoverage;
use crate::canon::{CanonDffSpec, CanonicalBuilder, Reset, SyncPriority, VerifyError, const_sig};
use crate::gowin::json::{GowinPnrCell, GowinPnrDoc, JsonBit};
use crate::gowin::prims::{
    classify_gowin_dff, emit_gowin_lut, gowin_lut_arity, is_gowin_mux2, lower_gowin_alu,
    validate_gowin_dff_config,
};
use rustc_hash::{FxHashMap, FxHashSet};
use siloom_ir::{ConstBit, NetId, Netlist, PortDir, Signal};
use std::collections::{BTreeMap, BTreeSet};

/// Independent physical wire/PIP resolver for full Gowin `ROUTING`
/// reconstruction without depending on `siloom-arch-gowin`.
pub trait GowinWireResolver {
    /// Physical wire name attached to `(bel, port)` (e.g. `("X1Y1/LUT0", "F") -> "X1Y1/F0"`).
    fn bel_pin_wire(&self, bel: &str, port: &str) -> Option<String>;
    /// Directed `(src_wire, dst_wire)` endpoints of a PIP name as recorded in `ROUTING`.
    fn pip_endpoints(&self, pip_name: &str) -> Option<(String, String)>;
    /// Optional constant value (`false` = GND, `true` = VCC) of a dedicated
    /// constant root wire (e.g. `"X0Y0/VSS"` or `"X0Y0/VCC"`).
    fn const_wire(&self, _wire_name: &str) -> Option<bool> {
        None
    }
}

/// [`GowinWireResolver`] backed by explicit lookup tables, e.g. collected
/// from a device database for the BELs and PIPs a design actually uses.
#[derive(Debug, Default, Clone)]
pub struct MapWireResolver {
    bel_pins: BTreeMap<(String, String), String>,
    pips: BTreeMap<String, (String, String)>,
    const_wires: BTreeMap<String, bool>,
}

impl MapWireResolver {
    /// Record that `bel.port` connects to `wire`.
    pub fn add_bel_pin(&mut self, bel: &str, port: &str, wire: &str) {
        self.bel_pins
            .insert((bel.to_owned(), port.to_owned()), wire.to_owned());
    }

    /// Record the directed endpoints of PIP `name`.
    pub fn add_pip(&mut self, name: &str, src_wire: &str, dst_wire: &str) {
        self.pips
            .insert(name.to_owned(), (src_wire.to_owned(), dst_wire.to_owned()));
    }

    /// Record that `wire` is a constant root (`false` = GND, `true` = VCC).
    pub fn add_const_wire(&mut self, wire: &str, value: bool) {
        self.const_wires.insert(wire.to_owned(), value);
    }
}

impl GowinWireResolver for MapWireResolver {
    fn bel_pin_wire(&self, bel: &str, port: &str) -> Option<String> {
        self.bel_pins
            .get(&(bel.to_owned(), port.to_owned()))
            .cloned()
    }

    fn pip_endpoints(&self, pip_name: &str) -> Option<(String, String)> {
        self.pips.get(pip_name).cloned()
    }

    fn const_wire(&self, wire_name: &str) -> Option<bool> {
        self.const_wires.get(wire_name).copied()
    }
}

/// Decoded result of a Gowin PNR JSON file.
#[derive(Debug, Clone)]
pub struct DecodedGowin {
    pub netlist: Netlist,
    pub coverage: RoutingCoverage,
}

fn single_bit(cell: &GowinPnrCell, port: &str) -> Result<Option<JsonBit>, VerifyError> {
    let Some(bits) = cell.connections.get(port) else {
        return Ok(None);
    };
    if bits.len() != 1 {
        return Err(VerifyError::Decode(format!(
            "cell `{}` port `{port}` has width {} (expected 1)",
            cell.name,
            bits.len()
        )));
    }
    Ok(Some(bits[0]))
}

fn bind_const_bit(
    const_bits: &mut FxHashMap<u64, Signal>,
    bit_id: u64,
    sig: Signal,
    ctx: &str,
) -> Result<(), VerifyError> {
    if let Some(&prev) = const_bits.get(&bit_id)
        && prev != sig
    {
        return Err(VerifyError::Decode(format!(
            "conflicting constant binding for bit {bit_id} at {ctx}"
        )));
    }
    const_bits.insert(bit_id, sig);
    Ok(())
}

/// Independently decode a Gowin PNR JSON document into a canonical [`Netlist`].
pub fn decode_gowin_pnr_json(
    json: &str,
    top: Option<&str>,
    wires: Option<&dyn GowinWireResolver>,
) -> Result<DecodedGowin, VerifyError> {
    let doc = GowinPnrDoc::parse(json, top)?;

    // 1. Identify reserved `$PACKER_GND` / `$PACKER_VCC` constant bit IDs (disjoint & scalar).
    let mut const_bits: FxHashMap<u64, Signal> = FxHashMap::default();
    const_bits.insert(0, Signal::Const(ConstBit::Zero));
    const_bits.insert(1, Signal::Const(ConstBit::One));
    if let Some(gnd) = doc.netnames.get("$PACKER_GND") {
        if gnd.bits.len() != 1 {
            return Err(VerifyError::Decode(
                "$PACKER_GND must be a scalar 1-bit net".into(),
            ));
        }
        if let JsonBit::Net(id) = gnd.bits[0] {
            bind_const_bit(
                &mut const_bits,
                id,
                Signal::Const(ConstBit::Zero),
                "$PACKER_GND",
            )?;
        }
    }
    if let Some(vcc) = doc.netnames.get("$PACKER_VCC") {
        if vcc.bits.len() != 1 {
            return Err(VerifyError::Decode(
                "$PACKER_VCC must be a scalar 1-bit net".into(),
            ));
        }
        if let JsonBit::Net(id) = vcc.bits[0] {
            bind_const_bit(
                &mut const_bits,
                id,
                Signal::Const(ConstBit::One),
                "$PACKER_VCC",
            )?;
        }
    }
    for cell in doc.cells.values() {
        if cell.kind == "GND"
            && let Some(JsonBit::Net(id)) = single_bit(cell, "G")?
        {
            bind_const_bit(
                &mut const_bits,
                id,
                Signal::Const(ConstBit::Zero),
                &cell.name,
            )?;
        } else if cell.kind == "VCC"
            && let Some(JsonBit::Net(id)) = single_bit(cell, "V")?
        {
            bind_const_bit(
                &mut const_bits,
                id,
                Signal::Const(ConstBit::One),
                &cell.name,
            )?;
        }
    }

    // 2. Build bit-id -> routing info for endpoint checks in EndpointsOnly mode.
    let mut bit_to_routing_wires: FxHashMap<u64, BTreeSet<String>> = FxHashMap::default();
    let mut bit_has_empty_routing: FxHashSet<u64> = FxHashSet::default();
    for net in doc.netnames.values() {
        if net.bits.len() == 1
            && let JsonBit::Net(id) = net.bits[0]
        {
            if !net.routing.is_empty() {
                let entry = bit_to_routing_wires.entry(id).or_default();
                for r in &net.routing {
                    entry.insert(r.wire.clone());
                }
            } else if net.has_routing_attr && !const_bits.contains_key(&id) {
                bit_has_empty_routing.insert(id);
            }
        }
    }

    // 3. Allocate canonical nets.
    let mut builder = CanonicalBuilder::new(doc.top_module.clone());
    let mut bit_to_net: FxHashMap<u64, NetId> = FxHashMap::default();

    let mut intern_bit_net = |bit_id: u64, builder: &mut CanonicalBuilder| -> NetId {
        *bit_to_net
            .entry(bit_id)
            .or_insert_with(|| builder.add_net(format!("$pnr_bit_{bit_id}")))
    };

    // Register top-level ports.
    let mut top_in_bits: FxHashSet<u64> = FxHashSet::default();
    for (pname, port) in &doc.ports {
        let mut bits = Vec::with_capacity(port.bits.len());
        for &b in &port.bits {
            let sig = match b {
                JsonBit::Zero => Signal::Const(ConstBit::Zero),
                JsonBit::One => Signal::Const(ConstBit::One),
                JsonBit::Net(id) => {
                    if let Some(&c) = const_bits.get(&id) {
                        c
                    } else {
                        if port.dir == PortDir::Input {
                            top_in_bits.insert(id);
                        }
                        Signal::Net(intern_bit_net(id, &mut builder))
                    }
                }
            };
            bits.push(sig);
        }
        builder.add_top_port(pname.clone(), port.dir, bits);
    }

    // If full wire resolver is supplied, reconstruct every cell input signal directly from ROUTING!
    let full_resolved_inputs: Option<BTreeMap<(String, String), Signal>> = if let Some(resolver) =
        wires
    {
        Some(reconstruct_from_routing(
            &doc,
            resolver,
            &top_in_bits,
            &mut bit_to_net,
            &mut builder,
        )?)
    } else {
        validate_endpoints_without_resolver(&doc, &bit_to_routing_wires, &bit_has_empty_routing)?;
        None
    };

    let resolve_input = |cell: &GowinPnrCell,
                         port: &str,
                         builder: &mut CanonicalBuilder,
                         bit_to_net: &mut FxHashMap<u64, NetId>|
     -> Result<Option<Signal>, VerifyError> {
        if let Some(ref resolved) = full_resolved_inputs {
            if let Some(&sig) = resolved.get(&(cell.name.clone(), port.to_owned())) {
                return Ok(Some(sig));
            }
            // Top-level IBUF.I connects to the external top port directly.
            if cell.kind == "IBUF" && port == "I" {
                // Fall through to top-port bit lookup.
            } else if !cell.connections.contains_key(port) {
                return Ok(None);
            } else {
                return Err(VerifyError::Decode(format!(
                    "cell `{}` ({}) input `{port}` has no physical route in ROUTING",
                    cell.name, cell.kind
                )));
            }
        }
        let Some(b) = single_bit(cell, port)? else {
            return Ok(None);
        };
        Ok(Some(match b {
            JsonBit::Zero => Signal::Const(ConstBit::Zero),
            JsonBit::One => Signal::Const(ConstBit::One),
            JsonBit::Net(id) => {
                if let Some(&c) = const_bits.get(&id) {
                    c
                } else {
                    let nid = *bit_to_net
                        .entry(id)
                        .or_insert_with(|| builder.add_net(format!("$pnr_bit_{id}")));
                    Signal::Net(nid)
                }
            }
        }))
    };

    let resolve_output = |cell: &GowinPnrCell,
                          port: &str,
                          builder: &mut CanonicalBuilder,
                          bit_to_net: &mut FxHashMap<u64, NetId>|
     -> Result<Option<NetId>, VerifyError> {
        let Some(b) = single_bit(cell, port)? else {
            return Ok(None);
        };
        match b {
            JsonBit::Net(id) => {
                if const_bits.contains_key(&id) {
                    return Err(VerifyError::Decode(format!(
                        "cell `{}` output `{port}` drives constant net {id}",
                        cell.name
                    )));
                }
                let nid = *bit_to_net
                    .entry(id)
                    .or_insert_with(|| builder.add_net(format!("$pnr_bit_{id}")));
                Ok(Some(nid))
            }
            JsonBit::Zero | JsonBit::One => Err(VerifyError::Decode(format!(
                "cell `{}` output `{port}` connected to constant literal",
                cell.name
            ))),
        }
    };

    // 4. Lower every cell in deterministic order.
    for cell in doc.cells.values() {
        let kind = cell.kind.as_str();
        if matches!(kind, "VCC" | "GND") {
            continue;
        }
        if kind == "PINCFG" {
            // GW5A-25A reserves five pins tied high. GPIO release is valid
            // only when the matching parameter and routed tie agree.
            let mut required = vec!["UNK0_VCC", "UNK1_VCC", "UNK2_VCC", "UNK3_VCC", "UNK4_VCC"];
            for (key, value) in &cell.params {
                if !matches!(key.as_str(), "I2C" | "SSPI")
                    || siloom_ir::param::parse_int(value) != Some(1)
                {
                    return Err(VerifyError::Unsupported(format!(
                        "unsupported PINCFG {key}={value}"
                    )));
                }
                required.push(key.as_str());
            }
            if cell.connections.len() != required.len() {
                return Err(VerifyError::Decode("unexpected PINCFG connections".into()));
            }
            for pin in required {
                if cell.port_dirs.get(pin) != Some(&PortDir::Input)
                    || resolve_input(cell, pin, &mut builder, &mut bit_to_net)?
                        != Some(Signal::Const(ConstBit::One))
                {
                    return Err(VerifyError::Decode(format!(
                        "PINCFG {pin} must be tied high"
                    )));
                }
            }
            continue;
        }
        if kind == "GSR" {
            let sig =
                resolve_input(cell, "GSRI", &mut builder, &mut bit_to_net)?.ok_or_else(|| {
                    VerifyError::Decode(format!("GSR `{}` missing required GSRI input", cell.name))
                })?;
            if sig != Signal::Const(ConstBit::One) {
                return Err(VerifyError::Unsupported(format!(
                    "active GSR `{}` is not supported",
                    cell.name
                )));
            }
            continue;
        }
        if let Some(arity) = gowin_lut_arity(kind) {
            if cell.params.len() != 1 || !cell.params.contains_key("INIT") {
                return Err(VerifyError::Unsupported(format!(
                    "{kind} `{}` has unsupported parameters: {:?}",
                    cell.name,
                    cell.params.keys().collect::<Vec<_>>()
                )));
            }
            let out_net =
                resolve_output(cell, "F", &mut builder, &mut bit_to_net)?.ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing F output", cell.name))
                })?;
            const PINS: [&str; 4] = ["I0", "I1", "I2", "I3"];
            for p in cell.connections.keys() {
                if p != "F" && !PINS[..arity].contains(&p.as_str()) {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unexpected port `{p}`",
                        cell.name
                    )));
                }
            }
            let mut inputs = [None; 4];
            for (i, &pin) in PINS.iter().take(arity).enumerate() {
                inputs[i] = resolve_input(cell, pin, &mut builder, &mut bit_to_net)?;
            }
            emit_gowin_lut(
                &mut builder,
                &cell.name,
                arity,
                &cell.params["INIT"],
                true,
                inputs,
                out_net,
            )?;
            continue;
        }
        if matches!(kind, "IBUF" | "OBUF" | "BUFG") {
            for k in cell.params.keys() {
                if !matches!(k.as_str(), "NET_I" | "NET_O") {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unsupported parameter `{k}`",
                        cell.name
                    )));
                }
            }
            for (k, v) in &cell.attrs {
                let allowed = matches!(
                    k.as_str(),
                    "NEXTPNR_BEL"
                        | "BEL_STRENGTH"
                        | "NEXTPNR_LOC"
                        | "LOC"
                        | "src"
                        | "keep"
                        | "module_not_derived"
                        | "hdlname"
                        | "IO_TYPE"
                        | "DRIVE"
                        | "PULL_MODE"
                        | "SLEW_RATE"
                        | "BANK_VCCIO"
                        | "HYSTERESIS"
                        | "CLAMP"
                ) || (matches!(k.as_str(), "OPENDRAIN" | "OPEN_DRAIN")
                    && v.eq_ignore_ascii_case("OFF"));
                if !allowed {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unsupported behavioral attribute `{k}={v}`",
                        cell.name
                    )));
                }
            }
            for p in cell.connections.keys() {
                if !matches!(p.as_str(), "I" | "O") {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unexpected port `{p}`",
                        cell.name
                    )));
                }
            }
            let inp =
                resolve_input(cell, "I", &mut builder, &mut bit_to_net)?.ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing I input", cell.name))
                })?;
            let out =
                resolve_output(cell, "O", &mut builder, &mut bit_to_net)?.ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing O output", cell.name))
                })?;
            // Validate both NET_I and NET_O classifications when present.
            if let Some(net_i) = cell.params.get("NET_I") {
                let expected = match inp {
                    Signal::Const(ConstBit::One) => "VCC",
                    Signal::Const(ConstBit::Zero) => "GND",
                    _ => "NET",
                };
                if net_i != expected {
                    return Err(VerifyError::Decode(format!(
                        "{kind} `{}` NET_I=`{net_i}` disagrees with actual input `{expected}`",
                        cell.name
                    )));
                }
            }
            if let Some(net_o) = cell.params.get("NET_O")
                && net_o != "NET"
            {
                return Err(VerifyError::Decode(format!(
                    "{kind} `{}` NET_O=`{net_o}` disagrees with non-constant output `NET`",
                    cell.name
                )));
            }
            builder.add_buf_to(cell.name.clone(), inp, out)?;
            continue;
        }
        if is_gowin_mux2(kind) {
            if !cell.params.is_empty() {
                return Err(VerifyError::Unsupported(format!(
                    "{kind} `{}` has unexpected parameters",
                    cell.name
                )));
            }
            for p in cell.connections.keys() {
                if !matches!(p.as_str(), "I0" | "I1" | "S0" | "O") {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unexpected port `{p}`",
                        cell.name
                    )));
                }
            }
            let i0 = resolve_input(cell, "I0", &mut builder, &mut bit_to_net)?
                .ok_or_else(|| VerifyError::Decode(format!("{kind} `{}` missing I0", cell.name)))?;
            let i1 = resolve_input(cell, "I1", &mut builder, &mut bit_to_net)?
                .ok_or_else(|| VerifyError::Decode(format!("{kind} `{}` missing I1", cell.name)))?;
            let s0 = resolve_input(cell, "S0", &mut builder, &mut bit_to_net)?
                .ok_or_else(|| VerifyError::Decode(format!("{kind} `{}` missing S0", cell.name)))?;
            let out = resolve_output(cell, "O", &mut builder, &mut bit_to_net)?
                .ok_or_else(|| VerifyError::Decode(format!("{kind} `{}` missing O", cell.name)))?;
            builder.add_lut_to(cell.name.clone(), &[s0, i0, i1], 0x00E4, out)?;
            continue;
        }
        if kind == "ALU" {
            for p in cell.connections.keys() {
                if !matches!(
                    p.as_str(),
                    "I0" | "I1" | "I2" | "I3" | "CIN" | "SUM" | "COUT"
                ) {
                    return Err(VerifyError::Unsupported(format!(
                        "ALU `{}` has unexpected port `{p}`",
                        cell.name
                    )));
                }
            }
            let i0 = resolve_input(cell, "I0", &mut builder, &mut bit_to_net)?;
            let i1 = resolve_input(cell, "I1", &mut builder, &mut bit_to_net)?;
            let i3 = resolve_input(cell, "I3", &mut builder, &mut bit_to_net)?;
            if (cell.params.contains_key("RAW_ALU_LUT") || cell.attrs.contains_key("RAW_ALU_LUT"))
                && cell.params.get("ALU_MODE").is_none_or(|mode| mode != "C2L")
                && resolve_input(cell, "I2", &mut builder, &mut bit_to_net)?
                    != Some(const_sig(true))
            {
                return Err(VerifyError::Unsupported(format!(
                    "ALU `{}` raw table requires I2 high",
                    cell.name
                )));
            }
            let cin = resolve_input(cell, "CIN", &mut builder, &mut bit_to_net)?;
            let sum_out = resolve_output(cell, "SUM", &mut builder, &mut bit_to_net)?;
            let cout_out = resolve_output(cell, "COUT", &mut builder, &mut bit_to_net)?;
            lower_gowin_alu(
                &mut builder,
                &cell.name,
                &cell.params,
                &cell.attrs,
                i0,
                i1,
                i3,
                cin,
                sum_out,
                cout_out,
            )?;
            continue;
        }
        if let Some(info) = classify_gowin_dff(kind) {
            let init_val = validate_gowin_dff_config(
                &cell.params,
                &cell.attrs,
                info.default_init,
                &cell.name,
            )?;
            let mut allowed = vec!["D", "CLK", "Q"];
            if info.has_ce {
                allowed.push("CE");
            }
            if let Some(sr_pin) = info.sr_pin {
                allowed.push(sr_pin);
            }
            for p in cell.connections.keys() {
                if !allowed.contains(&p.as_str()) {
                    return Err(VerifyError::Unsupported(format!(
                        "{kind} `{}` has unexpected port `{p}`",
                        cell.name
                    )));
                }
            }
            let d = resolve_input(cell, "D", &mut builder, &mut bit_to_net)?
                .ok_or_else(|| VerifyError::Decode(format!("{kind} `{}` missing D", cell.name)))?;
            let clk =
                resolve_input(cell, "CLK", &mut builder, &mut bit_to_net)?.ok_or_else(|| {
                    VerifyError::Decode(format!("{kind} `{}` missing CLK", cell.name))
                })?;
            let q_net = resolve_output(cell, "Q", &mut builder, &mut bit_to_net)?
                .ok_or_else(|| VerifyError::Decode(format!("{kind} `{}` missing Q", cell.name)))?;
            let ce = if info.has_ce {
                Some(
                    resolve_input(cell, "CE", &mut builder, &mut bit_to_net)?.ok_or_else(|| {
                        VerifyError::Decode(format!("{kind} `{}` missing CE", cell.name))
                    })?,
                )
            } else {
                None
            };
            let sr = if let Some(sr_pin) = info.sr_pin {
                Some(
                    resolve_input(cell, sr_pin, &mut builder, &mut bit_to_net)?.ok_or_else(
                        || VerifyError::Decode(format!("{kind} `{}` missing {sr_pin}", cell.name)),
                    )?,
                )
            } else {
                None
            };
            let ce = match ce {
                Some(Signal::Const(ConstBit::One)) => None,
                other => other,
            };
            let sr = match sr {
                Some(Signal::Const(ConstBit::Zero)) => None,
                other => other,
            };
            builder.add_canon_dff(CanonDffSpec {
                hier_name: cell.name.clone(),
                q_net,
                d,
                clk,
                neg_clk: info.neg_clk,
                ce,
                reset: Reset::new(sr, info.sr_val, info.async_sr, SyncPriority::SrOverridesCe),
                init_val,
            })?;
            continue;
        }
        if matches!(kind, "SDP" | "RAM16SDP4") {
            let params = if kind == "RAM16SDP4" {
                super::bsram::ram16_params(&cell.name, &cell.params, Some(&cell.attrs))?
            } else {
                let x9 = placed_sdp_x9(&cell.name, &cell.attrs)?;
                sdp_box_params(&cell.name, kind, x9, true, &cell.params)?
            };
            let mut pins = Vec::with_capacity(cell.connections.len());
            // `gowin_pack` reads `connections`; every one needs a direction.
            for port in cell.connections.keys() {
                let dir = *cell.port_dirs.get(port).ok_or_else(|| {
                    VerifyError::Decode(format!(
                        "{kind} `{}` port `{port}` has no port_directions entry",
                        cell.name
                    ))
                })?;
                let conn = if dir == PortDir::Output {
                    match resolve_output(cell, port, &mut builder, &mut bit_to_net)? {
                        Some(net) => PinConn::Out(net),
                        None => continue,
                    }
                } else {
                    match resolve_input(cell, port, &mut builder, &mut bit_to_net)? {
                        Some(sig) => PinConn::In(sig),
                        None => continue,
                    }
                };
                pins.push((port.clone(), conn));
            }
            let (inputs, outputs) = if kind == "RAM16SDP4" {
                super::bsram::ram16_pins(&cell.name, true, pins)?
            } else {
                let width = params["BIT_WIDTH_1"]
                    .parse()
                    .map_err(|_| VerifyError::Decode("non-numeric BIT_WIDTH_1".into()))?;
                sdp_box_pins(&cell.name, width, true, pins)?
            };
            builder.add_box(cell.name.clone(), params, &inputs, &outputs)?;
            continue;
        }
        return Err(VerifyError::Unsupported(format!(
            "unsupported Gowin PNR cell `{kind}` ({})",
            cell.name
        )));
    }

    let coverage = if wires.is_some() {
        RoutingCoverage::Full
    } else {
        RoutingCoverage::EndpointsOnly
    };
    Ok(DecodedGowin {
        netlist: builder.into_netlist(),
        coverage,
    })
}

/// Without a full device wire resolver, check that:
/// 1. Inter-tile nets with an explicit empty `ROUTING: ""` fail closed.
/// 2. Whenever a net has a non-empty `ROUTING` tree, every slice LUT/DFF
///    input and output pin connected to that net has its expected slice wire
///    present in that net's routing tree.
fn validate_endpoints_without_resolver(
    doc: &GowinPnrDoc,
    bit_to_routing_wires: &FxHashMap<u64, BTreeSet<String>>,
    bit_has_empty_routing: &FxHashSet<u64>,
) -> Result<(), VerifyError> {
    // Track tiles touched by each net bit to detect unrouted inter-tile nets.
    let mut bit_tiles: FxHashMap<u64, BTreeSet<String>> = FxHashMap::default();
    for cell in doc.cells.values() {
        let Some(bel) = cell.bel.as_deref() else {
            continue;
        };
        let Some((tile_xy, bel_name)) = bel.split_once('/') else {
            continue;
        };
        for bits in cell.connections.values() {
            for &b in bits {
                if let JsonBit::Net(id) = b {
                    bit_tiles.entry(id).or_default().insert(tile_xy.to_owned());
                }
            }
        }

        if let Some(lut_idx) = bel_name
            .strip_prefix("LUT")
            .and_then(|s| s.parse::<u8>().ok())
        {
            for (port, expected_prefix) in [
                ("I0", "A"),
                ("I1", "B"),
                ("I2", "C"),
                ("I3", "D"),
                ("F", "F"),
            ] {
                let Some(JsonBit::Net(bit_id)) = single_bit(cell, port)? else {
                    continue;
                };
                if let Some(wires) = bit_to_routing_wires.get(&bit_id) {
                    let expected_wire = format!("{tile_xy}/{expected_prefix}{lut_idx}");
                    if !wires.contains(&expected_wire) {
                        return Err(VerifyError::Decode(format!(
                            "endpoint mismatch: cell `{}` ({bel}) port `{port}` expects wire `{expected_wire}` in net {bit_id} ROUTING, found {wires:?}",
                            cell.name
                        )));
                    }
                }
            }
        } else if let Some(dff_idx) = bel_name
            .strip_prefix("DFF")
            .and_then(|s| s.parse::<u8>().ok())
        {
            let cls = dff_idx / 2;
            let checks: [(&str, String); 7] = [
                ("Q", format!("{tile_xy}/Q{dff_idx}")),
                ("CLK", format!("{tile_xy}/CLK{cls}")),
                ("CE", format!("{tile_xy}/CE{cls}")),
                ("RESET", format!("{tile_xy}/LSR{cls}")),
                ("SET", format!("{tile_xy}/LSR{cls}")),
                ("CLEAR", format!("{tile_xy}/LSR{cls}")),
                ("PRESET", format!("{tile_xy}/LSR{cls}")),
            ];
            for (port, expected_wire) in checks {
                let Some(JsonBit::Net(bit_id)) = single_bit(cell, port)? else {
                    continue;
                };
                if let Some(wires) = bit_to_routing_wires.get(&bit_id)
                    && !wires.contains(&expected_wire)
                {
                    return Err(VerifyError::Decode(format!(
                        "endpoint mismatch: cell `{}` ({bel}) port `{port}` expects wire `{expected_wire}` in net {bit_id} ROUTING, found {wires:?}",
                        cell.name
                    )));
                }
            }
        }
    }

    for (&bit_id, tiles) in &bit_tiles {
        if tiles.len() > 1
            && (bit_has_empty_routing.contains(&bit_id)
                || !bit_to_routing_wires.contains_key(&bit_id))
        {
            return Err(VerifyError::Decode(format!(
                "net bit {bit_id} connects multiple tiles {tiles:?} but has missing or empty `ROUTING`"
            )));
        }
    }
    Ok(())
}

/// Reconstruct every cell input's driving [`Signal`] strictly from `ROUTING`
/// triples and `NEXTPNR_BEL` using `resolver`.
///
/// Validates BOTH endpoints of every PIP, rejects fabricated roots, rejects
/// PIPs driving already-driven physical sources, and validates all routing
/// components globally (not just paths visited from recognized inputs).
fn reconstruct_from_routing(
    doc: &GowinPnrDoc,
    resolver: &dyn GowinWireResolver,
    top_in_bits: &FxHashSet<u64>,
    bit_to_net: &mut FxHashMap<u64, NetId>,
    builder: &mut CanonicalBuilder,
) -> Result<BTreeMap<(String, String), Signal>, VerifyError> {
    // 1. Map every physical driver wire (`bel_pin_wire(bel, out_port)`) to its canonical Signal.
    let mut wire_source: FxHashMap<String, Signal> = FxHashMap::default();
    for cell in doc.cells.values() {
        let Some(bel) = cell.bel.as_deref() else {
            continue;
        };
        for (port, &dir) in &cell.port_dirs {
            if dir != PortDir::Output {
                continue;
            }
            let Some(JsonBit::Net(bit_id)) = single_bit(cell, port)? else {
                continue;
            };
            let nid = *bit_to_net
                .entry(bit_id)
                .or_insert_with(|| builder.add_net(format!("$pnr_bit_{bit_id}")));
            let sig = Signal::Net(nid);
            if let Some(wire) = resolver.bel_pin_wire(bel, port)
                && wire_source.insert(wire.clone(), sig).is_some()
            {
                return Err(VerifyError::Decode(format!(
                    "multiple cell outputs drive physical wire `{wire}`"
                )));
            }
        }
    }

    // 2. Build reverse directed routing graph (`dst_wire -> src_wire`) from all `ROUTING` entries,
    //    verifying BOTH PIP endpoints and validating every route root.
    let mut rev_edge: FxHashMap<String, String> = FxHashMap::default();
    let mut all_routed_wires: BTreeSet<String> = BTreeSet::new();

    for net in doc.netnames.values() {
        for entry in &net.routing {
            all_routed_wires.insert(entry.wire.clone());
            if let Some(cval) = resolver.const_wire(&entry.wire)
                && let Some(prev) = wire_source.insert(entry.wire.clone(), const_sig(cval))
                && prev != const_sig(cval)
            {
                return Err(VerifyError::Decode(format!(
                    "constant wire `{}` conflicts with cell output driver",
                    entry.wire
                )));
            }
            match &entry.pip {
                None => {
                    // Root wire (`wire;;1`): must be an actual physical driver or constant wire!
                    if !wire_source.contains_key(&entry.wire)
                        && resolver.const_wire(&entry.wire).is_none()
                    {
                        return Err(VerifyError::Decode(format!(
                            "net `{}` ROUTING declares fabricated root wire `{}` with no physical driver",
                            net.name, entry.wire
                        )));
                    }
                }
                Some(pip) => {
                    let (src_wire, dst_wire) = resolver.pip_endpoints(pip).ok_or_else(|| {
                        VerifyError::Decode(format!(
                            "net `{}` ROUTING references unknown PIP `{pip}`",
                            net.name
                        ))
                    })?;
                    if dst_wire != entry.wire {
                        return Err(VerifyError::Decode(format!(
                            "net `{}` ROUTING PIP `{pip}` drives `{dst_wire}`, not declared wire `{}`",
                            net.name, entry.wire
                        )));
                    }
                    if wire_source.contains_key(&dst_wire) {
                        return Err(VerifyError::Decode(format!(
                            "net `{}` ROUTING PIP `{pip}` drives already-driven physical source wire `{dst_wire}`",
                            net.name
                        )));
                    }
                    all_routed_wires.insert(src_wire.clone());
                    if let Some(prev) = rev_edge.insert(dst_wire.clone(), src_wire.clone())
                        && prev != src_wire
                    {
                        return Err(VerifyError::Decode(format!(
                            "physical wire `{dst_wire}` driven by multiple PIPs (`{prev}` and `{src_wire}`)"
                        )));
                    }
                }
            }
        }
    }

    // 3. Validate EVERY wire in the routing graph globally (no cycles, no dangling branches).
    let trace_physical = |start: &str| -> Result<Signal, VerifyError> {
        let mut cur = start;
        let mut visited: FxHashSet<&str> = FxHashSet::default();
        loop {
            if !visited.insert(cur) {
                return Err(VerifyError::Decode(format!(
                    "routing cycle detected in ROUTING at wire `{cur}`"
                )));
            }
            if let Some(&sig) = wire_source.get(cur) {
                return Ok(sig);
            }
            if let Some(cval) = resolver.const_wire(cur) {
                return Ok(const_sig(cval));
            }
            let Some(next) = rev_edge.get(cur) else {
                return Err(VerifyError::Decode(format!(
                    "undriven physical wire `{cur}` in ROUTING"
                )));
            };
            cur = next.as_str();
        }
    };

    for wire in &all_routed_wires {
        let _ = trace_physical(wire)?;
    }

    // 4. Trace every cell input pin's physical wire back to its driving Signal.
    let mut resolved = BTreeMap::new();
    for cell in doc.cells.values() {
        let Some(bel) = cell.bel.as_deref() else {
            continue;
        };
        for (port, &dir) in &cell.port_dirs {
            if dir != PortDir::Input {
                continue;
            }
            if cell.kind == "IBUF"
                && port == "I"
                && let Some(JsonBit::Net(bid)) = single_bit(cell, port)?
                && top_in_bits.contains(&bid)
            {
                continue;
            }
            let Some(start_wire) = resolver.bel_pin_wire(bel, port) else {
                return Err(VerifyError::Decode(format!(
                    "wire resolver has no wire for BEL `{bel}` port `{port}`"
                )));
            };
            // On GW1N/GW2A, direct `OF{i} -> DI{i}` mux-to-DFF routing drives
            // `DFF{i}.D` via `{tile}/DI{i}` (`REG{i%2}_SD = 0`), while the
            // emitter omits the fuse-less `DI{i} -> XD{i}` pin bridge because
            // upstream `gowin_pack` only skips `XD*/F*`.
            let trace_wire = if port == "D"
                && classify_gowin_dff(&cell.kind).is_some()
                && let Some((tile, idx)) = start_wire.rsplit_once("/XD")
                && idx.len() == 1
                && idx.as_bytes()[0].is_ascii_digit()
            {
                let di_wire = format!("{tile}/DI{idx}");
                let xd_driven =
                    wire_source.contains_key(&start_wire) || rev_edge.contains_key(&start_wire);
                let di_driven =
                    wire_source.contains_key(&di_wire) || rev_edge.contains_key(&di_wire);
                if xd_driven && di_driven {
                    return Err(VerifyError::Decode(format!(
                        "DFF `{}` D input has both `{start_wire}` and `{di_wire}` driven in ROUTING",
                        cell.name
                    )));
                }
                if !xd_driven && di_driven {
                    di_wire
                } else {
                    start_wire
                }
            } else {
                start_wire
            };
            let sig = trace_physical(&trace_wire)?;
            resolved.insert((cell.name.clone(), port.clone()), sig);
        }
    }

    Ok(resolved)
}
