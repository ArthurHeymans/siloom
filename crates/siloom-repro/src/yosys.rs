//! Deterministic `serde_json::Value` transformations over Yosys JSON netlists.

use crate::error::ReproError;
use serde_json::{Map, Value};
use siloom_ir::Netlist;
use std::collections::{BTreeMap, BTreeSet};

/// Parse a Yosys JSON string and validate that `modules` is a JSON object.
pub fn parse_yosys_doc(json: &str) -> Result<Value, ReproError> {
    let doc: Value = serde_json::from_str(json)?;
    if doc.get("modules").and_then(Value::as_object).is_none() {
        return Err(ReproError::InvalidYosysJson(
            "missing top-level `modules` object".to_owned(),
        ));
    }
    Ok(doc)
}

/// Serialize a Yosys JSON document deterministically (pretty-printed with trailing newline).
pub fn serialize_yosys_doc(doc: &Value) -> Result<String, ReproError> {
    let mut s = serde_json::to_string_pretty(doc)?;
    s.push('\n');
    Ok(s)
}

/// Resolve the selected top module name using `siloom_ir::Netlist::from_yosys_json` semantics.
pub fn resolve_top_module(json: &str, top: Option<&str>) -> Result<String, ReproError> {
    let nl = Netlist::from_yosys_json(json, top)?;
    Ok(nl.top_module)
}

/// Resolve the top module directly from a `serde_json::Value` when `Netlist::from_yosys_json`
/// itself fails (e.g. reducing an `IrError` reproducer).
pub fn resolve_top_module_from_doc(doc: &Value, top: Option<&str>) -> Result<String, ReproError> {
    let modules = doc
        .get("modules")
        .and_then(Value::as_object)
        .ok_or_else(|| ReproError::InvalidYosysJson("missing `modules` object".to_owned()))?;
    if let Some(name) = top {
        if modules.contains_key(name) {
            return Ok(name.to_owned());
        }
        return Err(ReproError::InvalidYosysJson(format!(
            "top module `{name}` not found"
        )));
    }
    if modules.is_empty() {
        return Err(ReproError::InvalidYosysJson(
            "Yosys JSON contains no modules".to_owned(),
        ));
    }
    if modules.len() == 1 {
        return Ok(modules.keys().next().cloned().unwrap_or_default());
    }
    let flagged: Vec<&String> = modules
        .iter()
        .filter(|(_, m)| {
            m.get("attributes")
                .and_then(Value::as_object)
                .and_then(|a| a.get("top"))
                .map(|v| match v {
                    Value::String(s) => s.clone(),
                    other => other.to_string(),
                })
                .is_some_and(|v| v.contains('1'))
        })
        .map(|(k, _)| k)
        .collect();
    if flagged.len() == 1 {
        Ok(flagged[0].clone())
    } else {
        Err(ReproError::InvalidYosysJson(
            "ambiguous top module in Yosys JSON".to_owned(),
        ))
    }
}

pub(crate) fn module_obj<'a>(
    doc: &'a Value,
    top: &str,
) -> Result<&'a Map<String, Value>, ReproError> {
    doc.get("modules")
        .and_then(Value::as_object)
        .and_then(|m| m.get(top))
        .and_then(Value::as_object)
        .ok_or_else(|| ReproError::InvalidYosysJson(format!("module `{top}` not found")))
}

pub(crate) fn module_obj_mut<'a>(
    doc: &'a mut Value,
    top: &str,
) -> Result<&'a mut Map<String, Value>, ReproError> {
    doc.get_mut("modules")
        .and_then(Value::as_object_mut)
        .and_then(|m| m.get_mut(top))
        .and_then(Value::as_object_mut)
        .ok_or_else(|| ReproError::InvalidYosysJson(format!("module `{top}` not found")))
}

/// Summary counts of the selected top module in a Yosys JSON document.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ModuleCounts {
    pub cells: usize,
    pub ports: usize,
    pub netnames: usize,
}

/// Count cells (excluding `$scopeinfo`), ports, and netnames in `top`.
pub fn count_module_items(doc: &Value, top: &str) -> Result<ModuleCounts, ReproError> {
    let m = module_obj(doc, top)?;
    let cells = m
        .get("cells")
        .and_then(Value::as_object)
        .map(|c| {
            c.values()
                .filter(|v| v.get("type").and_then(Value::as_str) != Some("$scopeinfo"))
                .count()
        })
        .unwrap_or(0);
    let ports = m
        .get("ports")
        .and_then(Value::as_object)
        .map_or(0, Map::len);
    let netnames = m
        .get("netnames")
        .and_then(Value::as_object)
        .map_or(0, Map::len);
    Ok(ModuleCounts {
        cells,
        ports,
        netnames,
    })
}

/// Return sorted cell keys in `top` (excluding `$scopeinfo`).
pub fn sorted_cell_names(doc: &Value, top: &str) -> Result<Vec<String>, ReproError> {
    let m = module_obj(doc, top)?;
    let mut names: Vec<String> = m
        .get("cells")
        .and_then(Value::as_object)
        .into_iter()
        .flatten()
        .filter(|(_, v)| v.get("type").and_then(Value::as_str) != Some("$scopeinfo"))
        .map(|(k, _)| k.clone())
        .collect();
    names.sort();
    Ok(names)
}

/// Return sorted top-level port names in `top`.
pub fn sorted_port_names(doc: &Value, top: &str) -> Result<Vec<String>, ReproError> {
    let m = module_obj(doc, top)?;
    let mut names: Vec<String> = m
        .get("ports")
        .and_then(Value::as_object)
        .into_iter()
        .flatten()
        .map(|(k, _)| k.clone())
        .collect();
    names.sort();
    Ok(names)
}

/// Return sorted `netnames` keys in `top`.
pub fn sorted_netnames(doc: &Value, top: &str) -> Result<Vec<String>, ReproError> {
    let m = module_obj(doc, top)?;
    let mut names: Vec<String> = m
        .get("netnames")
        .and_then(Value::as_object)
        .into_iter()
        .flatten()
        .map(|(k, _)| k.clone())
        .collect();
    names.sort();
    Ok(names)
}

/// Strip non-top modules (such as blackbox library definitions), `$scopeinfo` cells,
/// and the top-level `creator` metadata field.
pub fn strip_non_top_and_metadata(doc: &Value, top: &str) -> Result<Value, ReproError> {
    let mut next = doc.clone();
    if let Some(root) = next.as_object_mut() {
        root.remove("creator");
    }
    if let Some(modules) = next.get_mut("modules").and_then(Value::as_object_mut) {
        modules.retain(|k, _| k == top);
    }
    let m = module_obj_mut(&mut next, top)?;
    if let Some(cells) = m.get_mut("cells").and_then(Value::as_object_mut) {
        cells.retain(|_, v| v.get("type").and_then(Value::as_str) != Some("$scopeinfo"));
    }
    Ok(next)
}

fn collect_bits_from_array(arr: &[Value], out: &mut BTreeSet<u64>) {
    for v in arr {
        if let Some(b) = v.as_u64() {
            out.insert(b);
        }
    }
}

fn cell_port_direction<'a>(cell: &'a Map<String, Value>, port: &str) -> Option<&'a str> {
    cell.get("port_directions")
        .and_then(Value::as_object)
        .and_then(|pd| pd.get(port))
        .and_then(Value::as_str)
}

fn is_driver_cell_dir(dir: Option<&str>) -> bool {
    // Conservatively treat missing direction as a potential driver so we never tie off
    // a net driven by an untyped/unknown pin.
    !matches!(dir, Some("input"))
}

fn collect_surviving_drivers(module: &Map<String, Value>) -> BTreeSet<u64> {
    let mut drivers = BTreeSet::new();
    if let Some(ports) = module.get("ports").and_then(Value::as_object) {
        for port in ports.values() {
            let dir = port.get("direction").and_then(Value::as_str);
            if matches!(dir, Some("input" | "inout"))
                && let Some(bits) = port.get("bits").and_then(Value::as_array)
            {
                collect_bits_from_array(bits, &mut drivers);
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
                for (port, bits_val) in conns {
                    if is_driver_cell_dir(cell_port_direction(cell, port))
                        && let Some(bits) = bits_val.as_array()
                    {
                        collect_bits_from_array(bits, &mut drivers);
                    }
                }
            }
        }
    }
    drivers
}

fn collect_live_bits(module: &Map<String, Value>) -> BTreeSet<u64> {
    let mut live = BTreeSet::new();
    if let Some(ports) = module.get("ports").and_then(Value::as_object) {
        for port in ports.values() {
            if let Some(bits) = port.get("bits").and_then(Value::as_array) {
                collect_bits_from_array(bits, &mut live);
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
                        collect_bits_from_array(bits, &mut live);
                    }
                }
            }
        }
    }
    live
}

/// Replace any dead numeric bit in `netnames` with `"x"` in place (preserving vector widths
/// and indices) and remove `netnames` entries that have no remaining numeric bits.
pub fn sweep_dead_netnames(module: &mut Map<String, Value>) {
    let live = collect_live_bits(module);
    let Some(netnames) = module.get_mut("netnames").and_then(Value::as_object_mut) else {
        return;
    };
    let mut to_remove = Vec::new();
    for (name, info_val) in netnames.iter_mut() {
        let Some(bits) = info_val
            .as_object_mut()
            .and_then(|o| o.get_mut("bits"))
            .and_then(Value::as_array_mut)
        else {
            continue;
        };
        let mut any_live = false;
        for bit in bits.iter_mut() {
            if let Some(n) = bit.as_u64() {
                if live.contains(&n) {
                    any_live = true;
                } else {
                    *bit = Value::String("x".to_owned());
                }
            }
        }
        if !any_live {
            to_remove.push(name.clone());
        }
    }
    for name in to_remove {
        netnames.remove(&name);
    }
}

/// Remove `remove_cells` from `top`, tie off newly dangling fanout inputs and top outputs
/// to `"0"` in place without changing vector widths, and sweep dead `netnames`.
pub fn remove_cells_and_tie_off(
    doc: &Value,
    top: &str,
    remove_cells: &BTreeSet<String>,
) -> Result<Value, ReproError> {
    let mut next = doc.clone();
    let module = module_obj_mut(&mut next, top)?;

    // 1. Collect numeric bits driven by cells scheduled for removal.
    let mut removed_driven_bits = BTreeSet::new();
    if let Some(cells) = module.get("cells").and_then(Value::as_object) {
        for cell_name in remove_cells {
            let Some(cell) = cells.get(cell_name).and_then(Value::as_object) else {
                continue;
            };
            if let Some(conns) = cell.get("connections").and_then(Value::as_object) {
                for (port, bits_val) in conns {
                    if is_driver_cell_dir(cell_port_direction(cell, port))
                        && let Some(bits) = bits_val.as_array()
                    {
                        collect_bits_from_array(bits, &mut removed_driven_bits);
                    }
                }
            }
        }
    }

    // 2. Delete the selected cells.
    if let Some(cells) = module.get_mut("cells").and_then(Value::as_object_mut) {
        for cell_name in remove_cells {
            cells.remove(cell_name);
        }
    }

    // 3. Determine newly orphaned bits (driven by removed cells and no longer driven anywhere).
    let surviving_drivers = collect_surviving_drivers(module);
    let orphan_bits: BTreeSet<u64> = removed_driven_bits
        .difference(&surviving_drivers)
        .copied()
        .collect();

    // 4. Tie off orphaned bits to `"0"` at surviving cell inputs and top outputs.
    if !orphan_bits.is_empty() {
        if let Some(cells) = module.get_mut("cells").and_then(Value::as_object_mut) {
            for cell_val in cells.values_mut() {
                let Some(cell) = cell_val.as_object_mut() else {
                    continue;
                };
                let input_ports: BTreeSet<String> = cell
                    .get("port_directions")
                    .and_then(Value::as_object)
                    .into_iter()
                    .flatten()
                    .filter(|(_, d)| d.as_str() == Some("input"))
                    .map(|(p, _)| p.clone())
                    .collect();
                if let Some(conns) = cell.get_mut("connections").and_then(Value::as_object_mut) {
                    for (port, bits_val) in conns.iter_mut() {
                        if !input_ports.contains(port) {
                            continue;
                        }
                        if let Some(bits) = bits_val.as_array_mut() {
                            for bit in bits.iter_mut() {
                                if bit.as_u64().is_some_and(|b| orphan_bits.contains(&b)) {
                                    *bit = Value::String("0".to_owned());
                                }
                            }
                        }
                    }
                }
            }
        }
        if let Some(ports) = module.get_mut("ports").and_then(Value::as_object_mut) {
            for port_val in ports.values_mut() {
                let Some(port) = port_val.as_object_mut() else {
                    continue;
                };
                if port.get("direction").and_then(Value::as_str) != Some("output") {
                    continue;
                }
                if let Some(bits) = port.get_mut("bits").and_then(Value::as_array_mut) {
                    for bit in bits.iter_mut() {
                        if bit.as_u64().is_some_and(|b| orphan_bits.contains(&b)) {
                            *bit = Value::String("0".to_owned());
                        }
                    }
                }
            }
        }
    }

    // 5. Prune dead netnames.
    sweep_dead_netnames(module);
    Ok(next)
}

/// Return sorted names of top-level ports in `top` that are completely unused by surviving cells
/// and not participating in direct top-port-to-top-port feedthroughs.
pub fn droppable_ports(doc: &Value, top: &str) -> Result<Vec<String>, ReproError> {
    let module = module_obj(doc, top)?;
    let mut cell_bits = BTreeSet::new();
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
                        collect_bits_from_array(bits, &mut cell_bits);
                    }
                }
            }
        }
    }

    let mut port_bit_refs: BTreeMap<u64, usize> = BTreeMap::new();
    if let Some(ports) = module.get("ports").and_then(Value::as_object) {
        for port_val in ports.values() {
            let mut seen_in_port = BTreeSet::new();
            if let Some(bits) = port_val.get("bits").and_then(Value::as_array) {
                collect_bits_from_array(bits, &mut seen_in_port);
            }
            for b in seen_in_port {
                *port_bit_refs.entry(b).or_insert(0) += 1;
            }
        }
    }

    let mut out = Vec::new();
    if let Some(ports) = module.get("ports").and_then(Value::as_object) {
        for (name, port_val) in ports {
            let bits = port_val
                .get("bits")
                .and_then(Value::as_array)
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let live = bits
                .iter()
                .filter_map(Value::as_u64)
                .any(|b| cell_bits.contains(&b) || port_bit_refs.get(&b).copied().unwrap_or(0) > 1);
            if !live {
                out.push(name.clone());
            }
        }
    }
    out.sort();
    Ok(out)
}

/// Remove `drop_ports` from `top` and sweep any newly dead `netnames`.
pub fn remove_ports_and_sweep(
    doc: &Value,
    top: &str,
    drop_ports: &BTreeSet<String>,
) -> Result<Value, ReproError> {
    let mut next = doc.clone();
    let module = module_obj_mut(&mut next, top)?;
    if let Some(ports) = module.get_mut("ports").and_then(Value::as_object_mut) {
        for p in drop_ports {
            ports.remove(p);
        }
    }
    sweep_dead_netnames(module);
    Ok(next)
}

/// Sweep dead `netnames` from `top` without modifying cells or ports.
pub fn sweep_module_netnames(doc: &Value, top: &str) -> Result<Value, ReproError> {
    let mut next = doc.clone();
    let module = module_obj_mut(&mut next, top)?;
    sweep_dead_netnames(module);
    Ok(next)
}
