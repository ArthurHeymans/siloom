//! Strict parser and structural validator for Gowin `gowin_pack`-compatible
//! PNR JSON files.

use crate::canon::VerifyError;
use serde_json::Value;
use siloom_ir::PortDir;
use std::collections::{BTreeMap, BTreeSet};

/// A single bit value inside a Gowin PNR JSON `bits` array.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum JsonBit {
    Net(u64),
    Zero,
    One,
}

/// A parsed triple `wire;pip;strength` from a net's `ROUTING` attribute.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RoutingEntry {
    pub wire: String,
    pub pip: Option<String>,
    pub strength: u32,
}

/// A parsed top-level port from PNR JSON.
#[derive(Debug, Clone)]
pub struct GowinPnrPort {
    pub dir: PortDir,
    pub bits: Vec<JsonBit>,
}

/// A parsed cell from PNR JSON.
#[derive(Debug, Clone)]
pub struct GowinPnrCell {
    pub name: String,
    pub kind: String,
    pub bel: Option<String>,
    pub params: BTreeMap<String, String>,
    pub attrs: BTreeMap<String, String>,
    pub port_dirs: BTreeMap<String, PortDir>,
    pub connections: BTreeMap<String, Vec<JsonBit>>,
}

/// A parsed netname entry from PNR JSON.
#[derive(Debug, Clone)]
pub struct GowinPnrNet {
    pub name: String,
    pub bits: Vec<JsonBit>,
    pub routing: Vec<RoutingEntry>,
    pub has_routing_attr: bool,
}

/// Strictly parsed Gowin PNR JSON document.
#[derive(Debug, Clone)]
pub struct GowinPnrDoc {
    pub top_module: String,
    pub ports: BTreeMap<String, GowinPnrPort>,
    pub cells: BTreeMap<String, GowinPnrCell>,
    pub netnames: BTreeMap<String, GowinPnrNet>,
}

fn parse_port_dir(raw: &str, ctx: &str) -> Result<PortDir, VerifyError> {
    match raw {
        "input" => Ok(PortDir::Input),
        "output" => Ok(PortDir::Output),
        "inout" => Err(VerifyError::Unsupported(format!(
            "{ctx}: inout port direction is not supported"
        ))),
        other => Err(VerifyError::Decode(format!(
            "{ctx}: invalid port direction `{other}`"
        ))),
    }
}

fn parse_bit(val: &Value, ctx: &str) -> Result<JsonBit, VerifyError> {
    if let Some(n) = val.as_u64() {
        Ok(JsonBit::Net(n))
    } else if let Some(s) = val.as_str() {
        match s {
            "0" => Ok(JsonBit::Zero),
            "1" => Ok(JsonBit::One),
            "x" | "X" | "z" | "Z" => Err(VerifyError::Unsupported(format!(
                "{ctx}: unsupported 4-state constant `{s}`"
            ))),
            other => Err(VerifyError::Decode(format!(
                "{ctx}: invalid bit literal `{other}`"
            ))),
        }
    } else {
        Err(VerifyError::Decode(format!(
            "{ctx}: invalid JSON bit `{val}`"
        )))
    }
}

fn value_to_scalar(val: &Value, ctx: &str) -> Result<String, VerifyError> {
    match val {
        Value::String(s) => Ok(s.clone()),
        Value::Number(n) => Ok(n.to_string()),
        Value::Bool(b) => Ok(if *b { "1" } else { "0" }.to_owned()),
        other => Err(VerifyError::Decode(format!(
            "{ctx}: non-scalar attribute/parameter value `{other}`"
        ))),
    }
}

fn expect_opt_object<'a>(
    map: &'a serde_json::Map<String, Value>,
    key: &str,
    ctx: &str,
) -> Result<Option<&'a serde_json::Map<String, Value>>, VerifyError> {
    match map.get(key) {
        None => Ok(None),
        Some(Value::Object(obj)) => Ok(Some(obj)),
        Some(other) => Err(VerifyError::Decode(format!(
            "{ctx}: expected JSON object for `{key}`, got `{other}`"
        ))),
    }
}

/// Parse a nextpnr/gowin_pack `ROUTING` string (`wire;pip;strength;...`).
pub fn parse_routing_attr(raw: &str, net_name: &str) -> Result<Vec<RoutingEntry>, VerifyError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Ok(Vec::new());
    }
    let parts: Vec<&str> = trimmed.split(';').collect();
    if !parts.len().is_multiple_of(3) {
        return Err(VerifyError::Decode(format!(
            "net `{net_name}` ROUTING has {} semicolon-separated fields (expected multiple of 3)",
            parts.len()
        )));
    }
    let mut entries = Vec::with_capacity(parts.len() / 3);
    for chunk in parts.as_chunks::<3>().0 {
        let wire = chunk[0].trim();
        let pip = chunk[1].trim();
        let strength_s = chunk[2].trim();
        if wire.is_empty() {
            return Err(VerifyError::Decode(format!(
                "net `{net_name}` ROUTING contains empty wire name"
            )));
        }
        let strength: u32 = strength_s.parse().map_err(|_| {
            VerifyError::Decode(format!(
                "net `{net_name}` ROUTING has invalid strength `{strength_s}`"
            ))
        })?;
        entries.push(RoutingEntry {
            wire: wire.to_owned(),
            pip: (!pip.is_empty()).then(|| pip.to_owned()),
            strength,
        });
    }
    Ok(entries)
}

fn is_single_digit_range(s: &str, max: u8) -> bool {
    s.len() == 1 && s.as_bytes()[0].is_ascii_digit() && (s.as_bytes()[0] - b'0') <= max
}

/// Check that a `NEXTPNR_BEL` string has valid `X<x>Y<y>/<bel>` form and an
/// exact canonical BEL identity compatible with `cell_kind`.
fn validate_bel_compatibility(
    cell_name: &str,
    cell_kind: &str,
    bel: &str,
) -> Result<(), VerifyError> {
    let Some((coord_part, bel_name)) = bel.split_once('/') else {
        return Err(VerifyError::Decode(format!(
            "cell `{cell_name}` has malformed NEXTPNR_BEL `{bel}` (expected `X<x>Y<y>/<bel>`)"
        )));
    };
    let Some(rest) = coord_part.strip_prefix('X') else {
        return Err(VerifyError::Decode(format!(
            "cell `{cell_name}` NEXTPNR_BEL `{bel}` missing `X` prefix"
        )));
    };
    let Some((xs, ys)) = rest.split_once('Y') else {
        return Err(VerifyError::Decode(format!(
            "cell `{cell_name}` NEXTPNR_BEL `{bel}` missing `Y` coordinate"
        )));
    };
    if xs.parse::<u16>().is_err() || ys.parse::<u16>().is_err() || bel_name.is_empty() {
        return Err(VerifyError::Decode(format!(
            "cell `{cell_name}` has invalid NEXTPNR_BEL `{bel}`"
        )));
    }
    let ok = match cell_kind {
        "LUT1" | "LUT2" | "LUT3" | "LUT4" => bel_name
            .strip_prefix("LUT")
            .is_some_and(|d| is_single_digit_range(d, 7)),
        k if k.starts_with("DFF") => bel_name
            .strip_prefix("DFF")
            .is_some_and(|d| is_single_digit_range(d, 7)),
        "ALU" => {
            bel_name
                .strip_prefix("ALU")
                .is_some_and(|d| is_single_digit_range(d, 5))
                || bel_name
                    .strip_prefix("LUT")
                    .is_some_and(|d| is_single_digit_range(d, 7))
        }
        "IBUF" | "OBUF" => bel_name
            .strip_prefix("IOB")
            .is_some_and(|s| s.len() == 1 && matches!(s.as_bytes()[0], b'A'..=b'J')),
        "BUFG" => bel_name.starts_with("BUFG") || bel_name.starts_with("DHCE"),
        "MUX2_LUT5" => matches!(
            bel_name,
            "MUX0" | "MUX2" | "MUX4" | "MUX6" | "MUX20" | "MUX22" | "MUX24" | "MUX26"
        ),
        "MUX2_LUT6" => matches!(bel_name, "MUX1" | "MUX5" | "MUX21" | "MUX25"),
        "MUX2_LUT7" => matches!(bel_name, "MUX3" | "MUX23"),
        "MUX2_LUT8" => matches!(bel_name, "MUX7" | "MUX27"),
        "GSR" => bel_name == "GSR",
        "PINCFG" => bel == "X88Y9/PINCFG",
        "SDP" => bel_name == "BSRAM",
        "RAM16SDP4" => bel_name == "RAM16SDP4",
        _ => false,
    };
    if !ok {
        return Err(VerifyError::Decode(format!(
            "cell `{cell_name}` ({cell_kind}) placed on incompatible or malformed BEL `{bel}`"
        )));
    }
    Ok(())
}

impl GowinPnrDoc {
    /// Strictly parse a Gowin PNR JSON string.
    pub fn parse(json: &str, top: Option<&str>) -> Result<Self, VerifyError> {
        let root: Value = serde_json::from_str(json)
            .map_err(|e| VerifyError::Decode(format!("invalid Gowin PNR JSON: {e}")))?;
        let modules = root
            .get("modules")
            .and_then(Value::as_object)
            .ok_or_else(|| VerifyError::Decode("Gowin PNR JSON missing `modules` object".into()))?;

        let (top_name, module_val) = match top {
            Some(name) => modules
                .get_key_value(name)
                .ok_or_else(|| VerifyError::Decode(format!("top module `{name}` not found")))?,
            None => {
                if modules.is_empty() {
                    return Err(VerifyError::Decode("Gowin PNR JSON has no modules".into()));
                } else if modules.len() == 1 {
                    modules.iter().next().expect("single module")
                } else {
                    let flagged: Vec<_> = modules
                        .iter()
                        .filter(|(_, m)| {
                            m.get("attributes")
                                .and_then(Value::as_object)
                                .and_then(|a| a.get("top"))
                                .and_then(Value::as_str)
                                .is_some_and(|s| s.contains('1'))
                        })
                        .collect();
                    if flagged.len() == 1 {
                        flagged[0]
                    } else {
                        return Err(VerifyError::Decode(
                            "ambiguous top module in Gowin PNR JSON".into(),
                        ));
                    }
                }
            }
        };

        let module = module_val
            .as_object()
            .ok_or_else(|| VerifyError::Decode("top module is not a JSON object".into()))?;

        // 1. Parse `ports`.
        let ports_obj = module
            .get("ports")
            .and_then(Value::as_object)
            .ok_or_else(|| VerifyError::Decode("module missing `ports` object".into()))?;
        let mut ports = BTreeMap::new();
        for (pname, pval) in ports_obj {
            let pobj = pval
                .as_object()
                .ok_or_else(|| VerifyError::Decode(format!("port `{pname}` is not an object")))?;
            let dir_s = pobj
                .get("direction")
                .and_then(Value::as_str)
                .ok_or_else(|| VerifyError::Decode(format!("port `{pname}` missing direction")))?;
            let dir = parse_port_dir(dir_s, &format!("port `{pname}`"))?;
            let bits_arr = pobj
                .get("bits")
                .and_then(Value::as_array)
                .ok_or_else(|| VerifyError::Decode(format!("port `{pname}` missing bits")))?;
            if bits_arr.is_empty() {
                return Err(VerifyError::Decode(format!(
                    "port `{pname}` has empty bits"
                )));
            }
            let mut bits = Vec::with_capacity(bits_arr.len());
            for bv in bits_arr {
                bits.push(parse_bit(bv, &format!("port `{pname}`"))?);
            }
            ports.insert(pname.clone(), GowinPnrPort { dir, bits });
        }

        // 2. Parse `cells`.
        let cells_obj = module
            .get("cells")
            .and_then(Value::as_object)
            .ok_or_else(|| VerifyError::Decode("module missing `cells` object".into()))?;
        let mut cells = BTreeMap::new();
        let mut seen_bels: BTreeSet<String> = BTreeSet::new();

        for (cname, cval) in cells_obj {
            let cobj = cval
                .as_object()
                .ok_or_else(|| VerifyError::Decode(format!("cell `{cname}` is not an object")))?;
            let kind = cobj
                .get("type")
                .and_then(Value::as_str)
                .ok_or_else(|| VerifyError::Decode(format!("cell `{cname}` missing `type`")))?
                .to_owned();

            let mut params = BTreeMap::new();
            if let Some(pmap) = expect_opt_object(cobj, "parameters", &format!("cell `{cname}`"))? {
                for (k, v) in pmap {
                    params.insert(
                        k.clone(),
                        value_to_scalar(v, &format!("cell `{cname}`.{k}"))?,
                    );
                }
            }
            let mut attrs = BTreeMap::new();
            if let Some(amap) = expect_opt_object(cobj, "attributes", &format!("cell `{cname}`"))? {
                for (k, v) in amap {
                    attrs.insert(
                        k.clone(),
                        value_to_scalar(v, &format!("cell `{cname}`.{k}"))?,
                    );
                }
            }

            let bel = attrs.get("NEXTPNR_BEL").cloned();
            if !matches!(kind.as_str(), "VCC" | "GND") {
                let Some(bel_str) = bel.as_deref() else {
                    return Err(VerifyError::Decode(format!(
                        "cell `{cname}` ({kind}) missing required `NEXTPNR_BEL` attribute"
                    )));
                };
                validate_bel_compatibility(cname, &kind, bel_str)?;
                if !seen_bels.insert(bel_str.to_owned()) {
                    return Err(VerifyError::Decode(format!(
                        "duplicate `NEXTPNR_BEL` `{bel_str}` claimed by cell `{cname}`"
                    )));
                }
            }

            let mut port_dirs = BTreeMap::new();
            if let Some(pdmap) =
                expect_opt_object(cobj, "port_directions", &format!("cell `{cname}`"))?
            {
                for (pn, pv) in pdmap {
                    let ds = pv.as_str().ok_or_else(|| {
                        VerifyError::Decode(format!("cell `{cname}` port `{pn}` dir not string"))
                    })?;
                    port_dirs.insert(
                        pn.clone(),
                        parse_port_dir(ds, &format!("cell `{cname}`.{pn}"))?,
                    );
                }
            }

            let mut connections = BTreeMap::new();
            if let Some(cmap) = expect_opt_object(cobj, "connections", &format!("cell `{cname}`"))?
            {
                for (pn, cv) in cmap {
                    let arr = cv.as_array().ok_or_else(|| {
                        VerifyError::Decode(format!("cell `{cname}` connection `{pn}` not array"))
                    })?;
                    let mut bits = Vec::with_capacity(arr.len());
                    for bv in arr {
                        bits.push(parse_bit(bv, &format!("cell `{cname}`.{pn}"))?);
                    }
                    connections.insert(pn.clone(), bits);
                }
            }

            cells.insert(
                cname.clone(),
                GowinPnrCell {
                    name: cname.clone(),
                    kind,
                    bel,
                    params,
                    attrs,
                    port_dirs,
                    connections,
                },
            );
        }

        // 3. Parse `netnames` and validate `ROUTING` syntax + global single-driver wire check.
        let netnames_obj = module
            .get("netnames")
            .and_then(Value::as_object)
            .ok_or_else(|| VerifyError::Decode("module missing `netnames` object".into()))?;
        let mut netnames = BTreeMap::new();
        let mut driven_wires: BTreeMap<String, String> = BTreeMap::new();

        for (nname, nval) in netnames_obj {
            let nobj = nval.as_object().ok_or_else(|| {
                VerifyError::Decode(format!("netname `{nname}` is not an object"))
            })?;
            let bits_arr = nobj
                .get("bits")
                .and_then(Value::as_array)
                .ok_or_else(|| VerifyError::Decode(format!("netname `{nname}` missing `bits`")))?;
            let mut bits = Vec::with_capacity(bits_arr.len());
            for bv in bits_arr {
                bits.push(parse_bit(bv, &format!("netname `{nname}`"))?);
            }

            let nattrs = expect_opt_object(nobj, "attributes", &format!("netname `{nname}`"))?;
            let (has_routing_attr, routing) = match nattrs.and_then(|a| a.get("ROUTING")) {
                None => (false, Vec::new()),
                Some(Value::String(s)) => (true, parse_routing_attr(s, nname)?),
                Some(other) => {
                    return Err(VerifyError::Decode(format!(
                        "netname `{nname}` has non-string `ROUTING` attribute: `{other}`"
                    )));
                }
            };

            // Check that no wire is driven by two different nets globally.
            for entry in &routing {
                if let Some(existing_net) = driven_wires.insert(entry.wire.clone(), nname.clone())
                    && existing_net != *nname
                {
                    return Err(VerifyError::Decode(format!(
                        "routing short: wire `{}` claimed by both net `{existing_net}` and `{nname}`",
                        entry.wire
                    )));
                }
            }

            netnames.insert(
                nname.clone(),
                GowinPnrNet {
                    name: nname.clone(),
                    bits,
                    routing,
                    has_routing_attr,
                },
            );
        }

        Ok(Self {
            top_module: top_name.clone(),
            ports,
            cells,
            netnames,
        })
    }
}
