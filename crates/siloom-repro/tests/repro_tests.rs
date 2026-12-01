use serde_json::{Value, json};
use siloom_ir::{ConstBit, Netlist, PortDir, Signal};
use siloom_repro::{
    BUNDLE_SCHEMA_VERSION, BundleMeta, Digest, FailureSignature, NetlistReducer, PinConstraints,
    PinFormat, ReducerConfig, ReproBundle, ReproError, ReproInputs, anonymize_inputs, fnv1a_u64,
};
use siloom_sta::SdcConstraints;
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

fn fresh_temp_dir(label: &str) -> PathBuf {
    let id = TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "siloom_repro_test_{}_{}_{}",
        label,
        std::process::id(),
        id
    ));
    let _ = fs::remove_dir_all(&dir);
    dir
}

/// Build a synthetic 50-cell Yosys JSON netlist with a chain of LUT4 cells, a planted
/// 2-cell failing pattern (`u_bug_src` -> `u_bug_dst` with `BUG_ROLE`), an unused input
/// port, and a multi-bit bus output port.
fn synthetic_50_cell_yosys() -> String {
    let mut cells = serde_json::Map::new();
    let mut netnames = serde_json::Map::new();
    let mut next_bit: u64 = 2;

    let clk_bit = next_bit;
    next_bit += 1;
    let in_bit = next_bit;
    next_bit += 1;
    let unused_in_bit = next_bit;
    next_bit += 1;

    netnames.insert(
        "clk".to_owned(),
        json!({ "hide_name": 0, "bits": [clk_bit], "attributes": { "src": "secret_design.v:1.1-1.5" } }),
    );
    netnames.insert(
        "data_in".to_owned(),
        json!({ "hide_name": 0, "bits": [in_bit], "attributes": { "src": "secret_design.v:2.1-2.8" } }),
    );
    netnames.insert(
        "unused_in".to_owned(),
        json!({ "hide_name": 0, "bits": [unused_in_bit], "attributes": { "src": "secret_design.v:3.1-3.10" } }),
    );

    let mut prev = in_bit;
    let mut out_bits = Vec::new();
    for i in 0..48usize {
        let out_b = next_bit;
        next_bit += 1;
        let cname = format!("u_secret_lut_{i:02}");
        let nname = format!("secret_wire_{i:02}");
        cells.insert(
            cname,
            json!({
                "hide_name": 0,
                "type": "SB_LUT4",
                "parameters": { "LUT_INIT": "0000111100001111" },
                "attributes": { "src": format!("secret_design.v:{}.1-{}.10", i + 10, i + 10) },
                "port_directions": { "I0": "input", "I1": "input", "I2": "input", "I3": "input", "O": "output" },
                "connections": { "I0": [prev], "I1": ["0"], "I2": ["1"], "I3": ["0"], "O": [out_b] }
            }),
        );
        netnames.insert(
            nname,
            json!({ "hide_name": 0, "bits": [out_b], "attributes": {} }),
        );
        if i < 12 {
            out_bits.push(json!(out_b));
        }
        prev = out_b;
    }

    let bug_mid = next_bit;
    next_bit += 1;
    let bug_out = next_bit;
    cells.insert(
        "u_bug_src".to_owned(),
        json!({
            "hide_name": 0,
            "type": "SB_LUT4",
            "parameters": { "LUT_INIT": "1111000011110000", "BUG_ROLE": "SRC" },
            "attributes": { "src": "secret_bug.v:100.1-100.20" },
            "port_directions": { "I0": "input", "I1": "input", "O": "output" },
            "connections": { "I0": [prev], "I1": [clk_bit], "O": [bug_mid] }
        }),
    );
    cells.insert(
        "u_bug_dst".to_owned(),
        json!({
            "hide_name": 0,
            "type": "SB_DFF",
            "parameters": { "BUG_ROLE": "DST" },
            "attributes": { "src": "secret_bug.v:101.1-101.20" },
            "port_directions": { "C": "input", "D": "input", "Q": "output" },
            "connections": { "C": [clk_bit], "D": [bug_mid], "Q": [bug_out] }
        }),
    );
    netnames.insert(
        "bug_mid_net".to_owned(),
        json!({ "hide_name": 0, "bits": [bug_mid], "attributes": {} }),
    );
    netnames.insert(
        "bug_out".to_owned(),
        json!({ "hide_name": 0, "bits": [bug_out], "attributes": {} }),
    );
    netnames.insert(
        "cnt".to_owned(),
        json!({ "hide_name": 0, "bits": out_bits, "attributes": {} }),
    );

    let doc = json!({
        "creator": "Yosys 0.71 (proprietary build)",
        "modules": {
            "SB_LUT4": {
                "attributes": {
                    "blackbox": "00000000000000000000000000000001",
                    "src": "/nix/store/secret-host-path/cells_sim.v:1.1-5.10"
                },
                "ports": { "I0": { "direction": "input", "bits": [2] }, "O": { "direction": "output", "bits": [3] } },
                "cells": {},
                "netnames": {}
            },
            "secret_top": {
                "attributes": {
                    "top": "00000000000000000000000000000001",
                    "hdlname": "secret_top",
                    "src": "secret_design.v:1.1-200.10"
                },
                "ports": {
                    "clk": { "direction": "input", "bits": [clk_bit] },
                    "data_in": { "direction": "input", "bits": [in_bit] },
                    "unused_in": { "direction": "input", "bits": [unused_in_bit] },
                    "cnt": { "direction": "output", "bits": out_bits },
                    "bug_out": { "direction": "output", "bits": [bug_out] }
                },
                "cells": cells,
                "netnames": netnames
            }
        }
    });
    serde_json::to_string_pretty(&doc).unwrap()
}

fn planted_bug_oracle(json: &str) -> bool {
    let Ok(nl) = Netlist::from_yosys_json(json, None) else {
        return false;
    };
    let src_cells: BTreeSet<_> = nl
        .cells
        .iter()
        .filter(|c| c.params.get("BUG_ROLE").map(String::as_str) == Some("SRC"))
        .map(|c| c.id)
        .collect();
    let dst_cells: BTreeSet<_> = nl
        .cells
        .iter()
        .filter(|c| c.params.get("BUG_ROLE").map(String::as_str) == Some("DST"))
        .map(|c| c.id)
        .collect();
    nl.nets.iter().any(|net| {
        net.driver
            .as_ref()
            .is_some_and(|d| src_cells.contains(&d.cell))
            && net.users.iter().any(|u| dst_cells.contains(&u.cell))
    })
}

/// Resolve an SDC/clock target against a parsed `Netlist` using the same rule as `siloom-sta`.
fn resolve_clock_net_id(nl: &Netlist, target: &str) -> Option<siloom_ir::NetId> {
    let mut table = BTreeMap::new();
    for n in &nl.nets {
        table.insert(n.hier_name.clone(), n.id);
    }
    for tp in &nl.top_ports {
        for (bit_idx, sig) in tp.bits.iter().enumerate() {
            if let Signal::Net(nid) = *sig {
                let pname = if tp.bits.len() == 1 {
                    tp.name.clone()
                } else {
                    format!("{}[{bit_idx}]", tp.name)
                };
                table.insert(pname, nid);
            }
        }
    }
    table.get(target).copied()
}

#[test]
fn fnv1a_matches_standard_reference_vectors() {
    assert_eq!(fnv1a_u64(b""), 0xcbf29ce484222325);
    assert_eq!(fnv1a_u64(b"foobar"), 0x85944171f73967e8);
    assert_eq!(Digest::of_bytes(b"foobar").to_string(), "85944171f73967e8");
}

#[test]
fn failure_signature_matching_modes_and_glob_wildcard_precedence() {
    let sig = FailureSignature::from_error(
        "pack::MissingPin",
        "missing CST IO_LOC for port `led[3]` on NetId(412)",
    );
    assert!(sig.matches(
        "pack::MissingPin",
        "missing   CST IO_LOC for port `p0[11]` on NetId(7)"
    ));
    assert!(!sig.matches(
        "route::Unroutable",
        "missing CST IO_LOC for port `p0[11]` on NetId(7)"
    ));

    let exact = FailureSignature::exact("sta::Loop", "combinational loop\r\ndetected");
    assert!(exact.matches("sta::Loop", "combinational loop\ndetected"));
    assert!(!exact.matches("sta::Loop", "combinational loop detected"));

    let glob = FailureSignature::glob("route::Congestion", "failed after * iterations on net *");
    assert!(glob.matches("route::Congestion", "failed after 32 iterations on net clk"));
    assert!(!glob.matches(
        "route::Congestion",
        "prefix failed after 32 iterations on net clk"
    ));

    // Regression: `*` wildcard must take precedence over literal `*` character matching.
    let star_glob = FailureSignature::glob("any", "a*b");
    assert!(star_glob.matches("any", "a*xb"));
    assert!(star_glob.matches("any", "ab"));
}

#[test]
fn bundle_atomic_save_load_and_strict_integrity_checks() {
    let dir = fresh_temp_dir("roundtrip");
    let db_bytes = b"mock-chipdb-bytes-v1";
    let mut config = BTreeMap::new();
    config.insert("effort".to_owned(), "default".to_owned());
    config.insert("threads".to_owned(), "4".to_owned());
    config.insert(
        "secret_workspace_path".to_owned(),
        "/home/corp/top_secret".to_owned(),
    );

    let meta = BundleMeta {
        tool_version: "0.1.0".to_owned(),
        args: vec![
            "ice40".to_owned(),
            "--json".to_owned(),
            "/home/secret/design.json".to_owned(),
        ],
        config,
        seed: 42,
        family: "ice40".to_owned(),
        part: "up5k-sg48".to_owned(),
        db_digest: Digest::of_bytes(db_bytes),
        signature: FailureSignature::from_error("route::Unroutable", "net `n_0` failed at iter 32"),
    };
    let inputs = ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: Some(PinConstraints {
            format: PinFormat::Pcf,
            text: "set_io clk 35\nset_io bug_out 6\n".to_owned(),
        }),
        sdc: Some("create_clock -period 83.333 clk\n".to_owned()),
    };

    let bundle = ReproBundle::capture(meta, inputs);
    bundle.save(&dir).unwrap();

    // Failed save over an existing directory must fail with DestinationExists and leave
    // the original bundle completely intact and readable.
    assert!(matches!(
        bundle.save(&dir),
        Err(ReproError::DestinationExists(_))
    ));
    let loaded = ReproBundle::load(&dir).unwrap();
    assert_eq!(loaded, bundle);
    assert_eq!(loaded.manifest.schema_version, BUNDLE_SCHEMA_VERSION);
    loaded.verify_db_bytes(db_bytes).unwrap();
    assert!(matches!(
        loaded.verify_db_bytes(b"different-db"),
        Err(ReproError::DigestMismatch { .. })
    ));

    // Bundle-level anonymization clears raw host args, filters config to safe keys,
    // redacts signature message, and preserves integrity.
    let (anon_bundle, _) = bundle.anonymize().unwrap();
    assert!(anon_bundle.manifest.args.is_empty());
    assert_eq!(
        anon_bundle
            .manifest
            .config
            .get("effort")
            .map(String::as_str),
        Some("default")
    );
    assert!(
        !anon_bundle
            .manifest
            .config
            .contains_key("secret_workspace_path")
    );
    assert_eq!(anon_bundle.manifest.signature.kind, "route::Unroutable");
    assert_eq!(anon_bundle.manifest.signature.message, "*");
    anon_bundle.verify_integrity().unwrap();

    // Unknown manifest field must be rejected (`deny_unknown_fields`).
    let mut manifest_val: Value =
        serde_json::from_str(&fs::read_to_string(dir.join("manifest.json")).unwrap()).unwrap();
    manifest_val
        .as_object_mut()
        .unwrap()
        .insert("unexpected_field".to_owned(), json!(123));
    let bad_manifest_dir = fresh_temp_dir("bad_manifest");
    bundle.save(&bad_manifest_dir).unwrap();
    fs::write(
        bad_manifest_dir.join("manifest.json"),
        serde_json::to_string_pretty(&manifest_val).unwrap(),
    )
    .unwrap();
    assert!(matches!(
        ReproBundle::load(&bad_manifest_dir),
        Err(ReproError::Json(_))
    ));

    // Tamper with netlist.json and ensure load rejects with DigestMismatch.
    fs::write(dir.join("netlist.json"), "{}").unwrap();
    assert!(matches!(
        ReproBundle::load(&dir),
        Err(ReproError::DigestMismatch { file, .. }) if file == "netlist.json"
    ));

    // Contradictory pins.cst alongside pins.pcf must be rejected.
    let contra_dir = fresh_temp_dir("contra");
    bundle.save(&contra_dir).unwrap();
    fs::write(contra_dir.join("pins.cst"), "IO_LOC \"clk\" 35;\n").unwrap();
    assert!(matches!(
        ReproBundle::load(&contra_dir),
        Err(ReproError::InvalidBundle(_))
    ));

    // Symlinked member must be rejected without following it.
    #[cfg(unix)]
    {
        let sym_dir = fresh_temp_dir("symlink");
        bundle.save(&sym_dir).unwrap();
        let target = sym_dir.join("real_netlist.json");
        fs::rename(sym_dir.join("netlist.json"), &target).unwrap();
        std::os::unix::fs::symlink(&target, sym_dir.join("netlist.json")).unwrap();
        assert!(matches!(
            ReproBundle::load(&sym_dir),
            Err(ReproError::InvalidBundle(_))
        ));
        let _ = fs::remove_dir_all(&sym_dir);
    }

    let _ = fs::remove_dir_all(&dir);
    let _ = fs::remove_dir_all(&bad_manifest_dir);
    let _ = fs::remove_dir_all(&contra_dir);
}

#[test]
fn reducer_deterministically_shrinks_50_cell_design_to_minimal_core() {
    let json = synthetic_50_cell_yosys();
    let reducer = NetlistReducer::new(ReducerConfig {
        prune_ports: true,
        trim_constraints: true,
        anonymize: false,
        max_oracle_calls: None,
    });

    let res1 = reducer
        .reduce_json(&json, None, |cand| {
            assert!(Netlist::from_yosys_json(cand, None).is_ok());
            planted_bug_oracle(cand)
        })
        .unwrap();

    let res2 = reducer
        .reduce_json(&json, None, planted_bug_oracle)
        .unwrap();

    assert_eq!(res1.inputs, res2.inputs);
    assert_eq!(res1.stats, res2.stats);
    assert_eq!(res1.stats.original_cells, 50);
    assert_eq!(res1.stats.reduced_cells, 2);
    assert!(res1.stats.reduced_ports < res1.stats.original_ports);
    assert!(res1.stats.preserved_signature);
    assert!(planted_bug_oracle(&res1.inputs.netlist_json));

    let nl = Netlist::from_yosys_json(&res1.inputs.netlist_json, None).unwrap();
    assert_eq!(nl.cells.len(), 2);
    let src_cell = nl
        .cells
        .iter()
        .find(|c| c.params.get("BUG_ROLE").map(String::as_str) == Some("SRC"))
        .unwrap();
    let i0 = src_cell
        .ports
        .iter()
        .find(|p| nl.interner.resolve(p.port) == "I0")
        .unwrap();
    assert_eq!(i0.signal, Signal::Const(ConstBit::Zero));
}

#[test]
fn reducer_handles_real_ice40_inv_and_json_with_blackboxes() {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../benchmarks/ice40_smoke/inv_and.json");
    let json = fs::read_to_string(&path).expect("inv_and.json exists in benchmarks");

    let reducer = NetlistReducer::default();
    let res = reducer
        .reduce_json(&json, None, |cand| {
            let Ok(nl) = Netlist::from_yosys_json(cand, None) else {
                return false;
            };
            nl.cells
                .iter()
                .any(|c| nl.interner.resolve(c.kind) == "SB_LUT4")
        })
        .unwrap();

    assert!(res.stats.preserved_signature);
    assert_eq!(res.stats.reduced_cells, 1);
    assert!(res.stats.reduced_bytes < res.stats.original_bytes / 10);
    let doc: Value = serde_json::from_str(&res.inputs.netlist_json).unwrap();
    assert_eq!(doc["modules"].as_object().unwrap().len(), 1);
    assert!(Netlist::from_yosys_json(&res.inputs.netlist_json, None).is_ok());
}

#[test]
fn reducer_tie_off_preserves_vector_widths_constants_shared_drivers_and_inouts() {
    // Mixed-width bus with:
    // - bit 2: driven only by removable cell `u_drop` -> must be tied off to "0"
    // - bit 3: driven by top input `ext_in` -> must stay bit 3
    // - bit 4: connected to surviving cell `u_pad` inout -> must stay bit 4
    // - literal "1", "x", "z" -> must stay untouched
    let json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {
                    "ext_in": { "direction": "input", "bits": [3] },
                    "pad_io": { "direction": "inout", "bits": [4] }
                },
                "cells": {
                    "u_drop": {
                        "type": "SB_LUT4",
                        "port_directions": { "I0": "input", "O": "output" },
                        "connections": { "I0": [3], "O": [2] }
                    },
                    "u_pad": {
                        "type": "SB_IO",
                        "port_directions": { "PACKAGE_PIN": "inout" },
                        "connections": { "PACKAGE_PIN": [4] }
                    },
                    "u_keep": {
                        "type": "WIDE_SINK",
                        "port_directions": { "A": "input" },
                        "connections": { "A": [2, 3, 4, "1", "x", "z"] }
                    }
                },
                "netnames": {
                    "w_drop": { "bits": [2] },
                    "ext_in": { "bits": [3] },
                    "pad_io": { "bits": [4] }
                }
            }
        }
    }))
    .unwrap();

    let reducer = NetlistReducer::new(ReducerConfig {
        prune_ports: false,
        trim_constraints: false,
        anonymize: false,
        max_oracle_calls: None,
    });
    let res = reducer
        .reduce_json(&json, None, |cand| {
            let Ok(nl) = Netlist::from_yosys_json(cand, None) else {
                return false;
            };
            nl.cells.iter().any(|c| c.hier_name == "u_keep")
                && nl.cells.iter().any(|c| c.hier_name == "u_pad")
        })
        .unwrap();

    assert_eq!(res.stats.reduced_cells, 2);
    let doc: Value = serde_json::from_str(&res.inputs.netlist_json).unwrap();
    let a_bits = doc["modules"]["top"]["cells"]["u_keep"]["connections"]["A"]
        .as_array()
        .unwrap();
    assert_eq!(a_bits.len(), 6);
    assert_eq!(a_bits[0], json!("0")); // orphaned bit 2 tied off
    assert_eq!(a_bits[1], json!(3)); // top input preserved
    assert_eq!(a_bits[2], json!(4)); // inout preserved
    assert_eq!(a_bits[3], json!("1")); // constant preserved
    assert_eq!(a_bits[4], json!("x")); // constant preserved
    assert_eq!(a_bits[5], json!("z")); // constant preserved
}

#[test]
fn reducer_trims_stale_cst_and_sdc_atomically_during_cell_and_port_removal() {
    let json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {
                    "clk": { "direction": "input", "bits": [2] },
                    "ft_in": { "direction": "input", "bits": [3] },
                    "ft_out": { "direction": "output", "bits": [3] },
                    "dead_p": { "direction": "output", "bits": [4] }
                },
                "cells": {
                    "u_dead_clk": {
                        "type": "SB_LUT4",
                        "port_directions": { "I0": "input", "O": "output" },
                        "connections": { "I0": [2], "O": [5] }
                    },
                    "u_dead_out": {
                        "type": "SB_LUT4",
                        "port_directions": { "I0": "input", "O": "output" },
                        "connections": { "I0": [5], "O": [4] }
                    }
                },
                "netnames": {
                    "clk": { "bits": [2] },
                    "ft_in": { "bits": [3] },
                    "ft_out": { "bits": [3] },
                    "dead_p": { "bits": [4] },
                    "dead_internal_clk": { "bits": [5] }
                }
            }
        }
    }))
    .unwrap();

    // Bare unquoted CST targets + quoted targets + CLOCK_LOC on an internal net + SDC get_pins.
    let cst = "\
IO_LOC clk 35;
IO_LOC ft_in 1;
IO_LOC \"ft_out\" 2;
IO_LOC dead_p 9;
CLOCK_LOC dead_internal_clk BUFG;
";
    let sdc = "\
create_clock -period 10.0 [get_ports clk]
create_clock -period 20.0 [get_nets dead_internal_clk]
create_clock -period 25.0 [get_pins u_dead_clk/O]
";

    let inputs = ReproInputs {
        netlist_json: json,
        top: None,
        pins: Some(PinConstraints {
            format: PinFormat::Cst,
            text: cst.to_owned(),
        }),
        sdc: Some(sdc.to_owned()),
    };

    // Strict constraint-aware oracle: rejects any candidate where a CST/SDC target does not
    // exist in the netlist! Without atomic trimming during Pass 1 & Pass 2, no cell or port
    // could be removed.
    let reducer = NetlistReducer::new(ReducerConfig {
        prune_ports: true,
        trim_constraints: true,
        anonymize: true,
        max_oracle_calls: None,
    });
    let res = reducer
        .reduce(&inputs, |cand| {
            let Ok(nl) = Netlist::from_yosys_json(&cand.netlist_json, cand.top.as_deref()) else {
                return false;
            };
            let port_names: BTreeSet<&str> = nl.top_ports.iter().map(|p| p.name.as_str()).collect();
            let net_names: BTreeSet<&str> = nl.nets.iter().map(|n| n.hier_name.as_str()).collect();
            let cell_names: BTreeSet<&str> =
                nl.cells.iter().map(|c| c.hier_name.as_str()).collect();

            if let Some(pins) = &cand.pins {
                for line in pins.text.lines() {
                    let l = line.trim().trim_end_matches(';').trim();
                    if l.is_empty() || l.starts_with("//") {
                        continue;
                    }
                    let toks: Vec<&str> = l.split_whitespace().collect();
                    let tgt = toks[1].trim_matches('"');
                    match toks[0] {
                        "IO_LOC" | "IO_PORT" if !port_names.contains(tgt) => return false,
                        "CLOCK_LOC" if !port_names.contains(tgt) && !net_names.contains(tgt) => {
                            return false;
                        }
                        _ => {}
                    }
                }
            }
            if let Some(sdc_txt) = &cand.sdc {
                for line in sdc_txt.lines() {
                    let l = line.trim();
                    if l.is_empty() || l.starts_with('#') {
                        continue;
                    }
                    if let Some(rest) = l.split("[get_ports ").nth(1) {
                        let tgt = rest.trim_end_matches(']').trim();
                        if !port_names.contains(tgt) {
                            return false;
                        }
                    } else if let Some(rest) = l.split("[get_nets ").nth(1) {
                        let tgt = rest.trim_end_matches(']').trim();
                        if !net_names.contains(tgt) {
                            return false;
                        }
                    } else if let Some(rest) = l.split("[get_pins ").nth(1) {
                        let tgt = rest.trim_end_matches(']').trim();
                        let cell = tgt.split('/').next().unwrap_or("");
                        if !cell_names.contains(cell) {
                            return false;
                        }
                    }
                }
            }

            // Require feedthrough `ft_in` -> `ft_out` to survive.
            let in_nets: BTreeSet<_> = nl
                .top_ports
                .iter()
                .filter(|p| p.dir == PortDir::Input)
                .flat_map(|p| {
                    p.bits.iter().filter_map(|&b| match b {
                        Signal::Net(n) => Some(n),
                        Signal::Const(_) => None,
                    })
                })
                .collect();
            nl.top_ports
                .iter()
                .filter(|p| p.dir == PortDir::Output)
                .any(|p| {
                    p.bits.iter().any(|&b| match b {
                        Signal::Net(n) => in_nets.contains(&n),
                        Signal::Const(_) => false,
                    })
                })
        })
        .unwrap();

    assert!(res.stats.preserved_signature);
    assert!(res.stats.anonymized);
    assert_eq!(res.stats.reduced_cells, 0);
    assert_eq!(res.stats.reduced_ports, 2);
    let final_cst = &res.inputs.pins.as_ref().unwrap().text;
    assert!(final_cst.contains("IO_LOC p0 1;"));
    assert!(final_cst.contains("IO_LOC \"p1\" 2;"));
    assert!(!final_cst.contains("CLOCK_LOC"));
    assert!(res.inputs.sdc.as_ref().unwrap().trim().is_empty());
}

#[test]
fn anonymizer_preserves_full_connectivity_isomorphism_and_aliased_clock_resolution() {
    // End-to-end test where `clk` (top port) and `z_alias` (internal netname) share bit 2,
    // so `n0` sorts before `p0` after anonymization.
    let mut doc: Value = serde_json::from_str(&synthetic_50_cell_yosys()).unwrap();
    doc["modules"]["secret_top"]["netnames"]
        .as_object_mut()
        .unwrap()
        .insert("z_clk_alias".to_owned(), json!({ "bits": [2] }));
    let json = serde_json::to_string_pretty(&doc).unwrap();

    let cst = "\
// proprietary board comment
IO_LOC \"clk\" 35;
IO_PORT \"clk\" IO_TYPE=LVCMOS33;
IO_LOC cnt[11] 25;
CLOCK_LOC \"clk\" BUFG;
CLOCK_LOC \"bug_mid_net\" BUFG;
";
    let sdc = "\
# proprietary timing constraint
create_clock -period 12.5 -name secret_pll_clk [get_ports clk]
create_clock -period 12.5 [get_nets clk]
create_clock -period 25.0 [get_pins u_bug_dst/Q]
";

    let inputs = ReproInputs {
        netlist_json: json,
        top: Some("secret_top".to_owned()),
        pins: Some(PinConstraints {
            format: PinFormat::Cst,
            text: cst.to_owned(),
        }),
        sdc: Some(sdc.to_owned()),
    };

    let anon = anonymize_inputs(&inputs).unwrap();

    // 1. No original proprietary identifiers or host paths leak anywhere (including blackbox src).
    let combined_text = format!(
        "{}\n{}\n{}",
        anon.inputs.netlist_json,
        anon.inputs.pins.as_ref().unwrap().text,
        anon.inputs.sdc.as_ref().unwrap()
    );
    for forbidden in [
        "secret_top",
        "secret_design",
        "secret_wire",
        "secret_bug",
        "secret_pll_clk",
        "secret-host-path",
        "u_secret_lut",
        "u_bug_src",
        "u_bug_dst",
        "bug_mid_net",
        "z_clk_alias",
        "proprietary",
        "data_in",
        "unused_in",
    ] {
        assert!(
            !combined_text.contains(forbidden),
            "anonymized output leaked `{forbidden}`"
        );
    }

    // 2. End-to-end clock resolution: `get_ports` and `get_nets` targets both resolve to the
    // exact same clock net in the anonymized `Netlist`.
    let orig_nl = Netlist::from_yosys_json(&inputs.netlist_json, inputs.top.as_deref()).unwrap();
    let anon_nl =
        Netlist::from_yosys_json(&anon.inputs.netlist_json, anon.inputs.top.as_deref()).unwrap();

    let orig_clk_net = resolve_clock_net_id(&orig_nl, "clk").unwrap();
    let anon_sdc = anon.inputs.sdc.as_ref().unwrap();
    let sdc_lines: Vec<&str> = anon_sdc.lines().collect();
    assert_eq!(sdc_lines.len(), 3);
    let port_target = sdc_lines[0]
        .split("[get_ports ")
        .nth(1)
        .unwrap()
        .trim_end_matches(']');
    let net_target = sdc_lines[1]
        .split("[get_nets ")
        .nth(1)
        .unwrap()
        .trim_end_matches(']');
    let anon_clk_from_port = resolve_clock_net_id(&anon_nl, port_target).unwrap();
    let anon_clk_from_net = resolve_clock_net_id(&anon_nl, net_target).unwrap();
    assert_eq!(anon_clk_from_port, anon_clk_from_net);
    // And verify the net target matches an actual `Net::hier_name` in `anon_nl.nets`.
    assert!(anon_nl.nets.iter().any(|n| n.hier_name == net_target));
    // And the clock net drives the exact same number of cell inputs as before.
    assert_eq!(
        orig_nl.nets[orig_clk_net.0 as usize].users.len(),
        anon_nl.nets[anon_clk_from_net.0 as usize].users.len()
    );

    // 3. Full structural connectivity isomorphism across every cell pin and top port.
    assert_eq!(orig_nl.cells.len(), anon_nl.cells.len());
    assert_eq!(orig_nl.top_ports.len(), anon_nl.top_ports.len());
    assert_eq!(orig_nl.nets.len(), anon_nl.nets.len());

    // Build bijection between original and anonymized NetIds via cell pins + top ports.
    let mut net_map: BTreeMap<siloom_ir::NetId, siloom_ir::NetId> = BTreeMap::new();
    let mut check_sig = |os: Signal, asig: Signal| match (os, asig) {
        (Signal::Const(oc), Signal::Const(ac)) => assert_eq!(oc, ac),
        (Signal::Net(on), Signal::Net(an)) => {
            if let Some(&prev) = net_map.get(&on) {
                assert_eq!(prev, an, "inconsistent net bijection for {on:?}");
            } else {
                net_map.insert(on, an);
            }
        }
        _ => panic!("signal kind mismatch: {os:?} vs {asig:?}"),
    };

    for (op, ap) in orig_nl.top_ports.iter().zip(anon_nl.top_ports.iter()) {
        assert_eq!(op.dir, ap.dir);
        assert_eq!(anon.rename_map.ports[&op.name], ap.name);
        assert_eq!(op.bits.len(), ap.bits.len());
        for (&ob, &ab) in op.bits.iter().zip(ap.bits.iter()) {
            check_sig(ob, ab);
        }
    }
    for (oc, ac) in orig_nl.cells.iter().zip(anon_nl.cells.iter()) {
        assert_eq!(
            orig_nl.interner.resolve(oc.kind),
            anon_nl.interner.resolve(ac.kind)
        );
        assert_eq!(oc.params, ac.params);
        assert_eq!(anon.rename_map.cells[&oc.hier_name], ac.hier_name);
        assert_eq!(oc.ports.len(), ac.ports.len());
        for (op, ap) in oc.ports.iter().zip(ac.ports.iter()) {
            assert_eq!(
                orig_nl.interner.resolve(op.port),
                anon_nl.interner.resolve(ap.port)
            );
            assert_eq!(op.dir, ap.dir);
            check_sig(op.signal, ap.signal);
        }
    }
    // Verify net_map is injective (true bijection).
    let unique_targets: BTreeSet<_> = net_map.values().copied().collect();
    assert_eq!(unique_targets.len(), net_map.len());
}

#[test]
fn anonymizer_fails_closed_on_non_blackbox_submodules_and_unmapped_constraints() {
    // 1. Non-top non-blackbox user module must be rejected.
    let submod_json = serde_json::to_string(&json!({
        "modules": {
            "secret_sub": { "ports": {}, "cells": {}, "netnames": {} },
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {},
                "cells": {},
                "netnames": {}
            }
        }
    }))
    .unwrap();
    let res = anonymize_inputs(&ReproInputs {
        netlist_json: submod_json,
        top: Some("top".to_owned()),
        pins: None,
        sdc: None,
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    // 2. Unmapped or unsupported constraint statement must fail closed.
    let res = anonymize_inputs(&ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: Some(PinConstraints {
            format: PinFormat::Pcf,
            text: "set_io nonexistent_secret_port 12\n".to_owned(),
        }),
        sdc: None,
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    // 3. Unknown PCF flag and duplicate SDC -name must fail closed.
    let res = anonymize_inputs(&ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: Some(PinConstraints {
            format: PinFormat::Pcf,
            text: "set_io --unknown-flag clk 35\n".to_owned(),
        }),
        sdc: None,
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    let res = anonymize_inputs(&ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: None,
        sdc: Some("create_clock -period 10.0 -name a -name b clk\n".to_owned()),
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    // 4. Flag-like pin arg, invalid `-period`, and out-of-range `get_ports` bus bit fail closed.
    let res = anonymize_inputs(&ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: Some(PinConstraints {
            format: PinFormat::Pcf,
            text: "set_io clk --private-flag\n".to_owned(),
        }),
        sdc: None,
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    let res = anonymize_inputs(&ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: None,
        sdc: Some("create_clock -period private_project clk\n".to_owned()),
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    let res = anonymize_inputs(&ReproInputs {
        netlist_json: synthetic_50_cell_yosys(),
        top: Some("secret_top".to_owned()),
        pins: None,
        sdc: Some("create_clock -period 10.0 [get_ports cnt[99]]\n".to_owned()),
    });
    assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));

    // 5. Surviving instance of a proprietary user-named blackbox (`secret_ip` or prefix-colliding
    //    `SB_secret_ip`) must fail closed, while bare `LUT` is accepted.
    for bad_type in ["secret_ip", "SB_secret_ip"] {
        let secret_bb_json = serde_json::to_string_pretty(&json!({
            "modules": {
                bad_type: {
                    "attributes": { "blackbox": "00000000000000000000000000000001" },
                    "ports": { "A": { "direction": "input", "bits": [2] } },
                    "cells": {},
                    "netnames": {}
                },
                "top": {
                    "attributes": { "top": "00000000000000000000000000000001" },
                    "ports": { "a": { "direction": "input", "bits": [2] } },
                    "cells": {
                        "u_ip": {
                            "type": bad_type,
                            "port_directions": { "A": "input" },
                            "connections": { "A": [2] }
                        }
                    },
                    "netnames": { "a": { "bits": [2] } }
                }
            }
        }))
        .unwrap();
        let res = anonymize_inputs(&ReproInputs {
            netlist_json: secret_bb_json,
            top: Some("top".to_owned()),
            pins: None,
            sdc: None,
        });
        assert!(matches!(res, Err(ReproError::UnsupportedTransform(_))));
    }

    for good_type in ["LUT", "OSCA", "BUFGCE", "CARRY8", "RAMB36E2", "URAM288"] {
        let prim_json = serde_json::to_string_pretty(&json!({
            "modules": {
                "top": {
                    "attributes": { "top": "00000000000000000000000000000001" },
                    "ports": {
                        "a": { "direction": "input", "bits": [2] },
                        "y": { "direction": "output", "bits": [3] }
                    },
                    "cells": {
                        "u_prim": {
                            "type": good_type,
                            "port_directions": { "I0": "input", "F": "output" },
                            "connections": { "I0": [2], "F": [3] }
                        }
                    },
                    "netnames": { "a": { "bits": [2] }, "y": { "bits": [3] } }
                }
            }
        }))
        .unwrap();
        let anon_prim = anonymize_inputs(&ReproInputs {
            netlist_json: prim_json,
            top: Some("top".to_owned()),
            pins: None,
            sdc: None,
        })
        .unwrap();
        assert!(Netlist::from_yosys_json(&anon_prim.inputs.netlist_json, None).is_ok());
    }
}

#[test]
fn anonymizer_preserves_distinct_unnamed_clocks_and_rejects_unmatched_alias() {
    // Two ports `clk_a` and `clk_b` share bit 2 alongside an internal alias `z_unmatched`.
    // Two unnamed clocks (5.0 ns on `clk_a`, 20.0 ns on `clk_b`) must remain distinct so
    // the 20.0 ns line does not overwrite the 5.0 ns effective minimum period.
    let json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {
                    "clk_a": { "direction": "input", "bits": [2] },
                    "clk_b": { "direction": "input", "bits": [2] }
                },
                "cells": {},
                "netnames": {
                    "clk_a": { "bits": [2] },
                    "clk_b": { "bits": [2] },
                    "z_unmatched": { "bits": [2] }
                }
            }
        }
    }))
    .unwrap();

    let sdc = "create_clock -period 5.0 clk_a\ncreate_clock -period 20.0 clk_b\n";
    let anon = anonymize_inputs(&ReproInputs {
        netlist_json: json.clone(),
        top: None,
        pins: None,
        sdc: Some(sdc.to_owned()),
    })
    .unwrap();

    let anon_nl = Netlist::from_yosys_json(&anon.inputs.netlist_json, None).unwrap();
    let parsed_sdc = SdcConstraints::parse_subset(anon.inputs.sdc.as_ref().unwrap()).unwrap();
    assert_eq!(parsed_sdc.clocks.len(), 2);
    let effective_min_ps = parsed_sdc
        .clocks
        .values()
        .map(|clk| {
            assert!(resolve_clock_net_id(&anon_nl, &clk.target).is_some());
            clk.period_ps
        })
        .min()
        .unwrap();
    assert_eq!(effective_min_ps, 5000);

    // Targeting the originally unmatched internal alias `z_unmatched` must fail closed.
    let err = anonymize_inputs(&ReproInputs {
        netlist_json: json,
        top: None,
        pins: None,
        sdc: Some("create_clock -period 10.0 z_unmatched\n".to_owned()),
    });
    assert!(matches!(err, Err(ReproError::UnsupportedTransform(_))));
}

#[test]
fn reducer_trims_clock_on_constant_tied_port_and_unnamed_bit_net() {
    let json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {
                    "out_clk": { "direction": "output", "bits": [2] }
                },
                "cells": {
                    "u_drv": {
                        "type": "SB_LUT4",
                        "port_directions": { "O": "output" },
                        "connections": { "O": [2] }
                    },
                    "u_unnamed": {
                        "type": "SB_LUT4",
                        "port_directions": { "O": "output" },
                        "connections": { "O": [5] }
                    }
                },
                "netnames": {
                    "out_clk": { "bits": [2] }
                }
            }
        }
    }))
    .unwrap();

    let inputs = ReproInputs {
        netlist_json: json,
        top: None,
        pins: Some(PinConstraints {
            format: PinFormat::Pcf,
            text: "set_io out_clk 10\n".to_owned(),
        }),
        sdc: Some(
            "create_clock -period 10.0 [get_ports out_clk]\ncreate_clock -period 20.0 [get_nets $bit_5]\n"
                .to_owned(),
        ),
    };

    // Disable port pruning so `out_clk` stays a physical port, tied to `"0"` once `u_drv` is removed.
    // Oracle uses production `SdcConstraints::parse_subset` and rejects any candidate with an
    // unmatched clock target or missing PCF binding for `out_clk`.
    let reducer = NetlistReducer::new(ReducerConfig {
        prune_ports: false,
        trim_constraints: true,
        anonymize: false,
        max_oracle_calls: None,
    });
    let res = reducer
        .reduce(&inputs, |cand| {
            let Ok(nl) = Netlist::from_yosys_json(&cand.netlist_json, None) else {
                return false;
            };
            if !cand
                .pins
                .as_ref()
                .is_some_and(|p| p.text.contains("set_io out_clk 10"))
            {
                return false;
            }
            if let Some(sdc_txt) = &cand.sdc {
                let Ok(sdc) = SdcConstraints::parse_subset(sdc_txt) else {
                    return false;
                };
                if sdc
                    .clocks
                    .values()
                    .any(|c| resolve_clock_net_id(&nl, &c.target).is_none())
                {
                    return false;
                }
            }
            true
        })
        .unwrap();

    assert_eq!(res.stats.reduced_cells, 0);
    assert_eq!(res.stats.reduced_ports, 1);
    assert!(
        res.inputs
            .pins
            .as_ref()
            .unwrap()
            .text
            .contains("set_io out_clk 10")
    );
    assert!(res.inputs.sdc.as_ref().unwrap().trim().is_empty());
}

#[test]
fn sta_precedence_and_exact_timing_trimming_edge_cases() {
    // 1. Netname `$bit_42` on bit 2 while a cell drives TRULY unnamed bit 42 (no netname
    //    entry for bit 42): STA resolves `$bit_42` to bit 42 (the later `$bit_42` net),
    //    so anonymization must keep the clock on bit 42 (driven by `u_c.O`).
    let unnamed_bit_json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {
                    "in_a": { "direction": "input", "bits": [2] },
                    "cnt": { "direction": "input", "bits": [3, 4] }
                },
                "cells": {
                    "u_c": {
                        "type": "SB_LUT4",
                        "port_directions": { "I0": "input", "O": "output" },
                        "connections": { "I0": [2], "O": [42] }
                    }
                },
                "netnames": {
                    "$bit_42": { "bits": [2] },
                    "cnt": { "bits": [3, 4] },
                    "cnt[99]": { "bits": [3] }
                }
            }
        }
    }))
    .unwrap();

    let anon = anonymize_inputs(&ReproInputs {
        netlist_json: unnamed_bit_json.clone(),
        top: None,
        pins: None,
        sdc: Some("create_clock -period 10.0 $bit_42\n".to_owned()),
    })
    .unwrap();
    let anon_nl = Netlist::from_yosys_json(&anon.inputs.netlist_json, None).unwrap();
    let parsed = SdcConstraints::parse_subset(anon.inputs.sdc.as_ref().unwrap()).unwrap();
    let clk_target = &parsed.clocks.values().next().unwrap().target;
    let resolved_nid = resolve_clock_net_id(&anon_nl, clk_target).unwrap();
    // Bit 42 is driven by `u_c.O` (1 driver, 0 users), unlike bit 2 (0 drivers, 1 user).
    assert!(anon_nl.nets[resolved_nid.0 as usize].driver.is_some());
    assert_eq!(anon_nl.nets[resolved_nid.0 as usize].users.len(), 0);

    // 2. Shadowed canonical netname: port `clk` on bit 2, port `other` on bit 3, and
    //    `netnames["clk"]` on bit 3. `other` resolves to bit 3; anonymization must NOT
    //    rewrite `other` to `p0` (which STA resolves to port `clk` on bit 2) — it must
    //    resolve to bit 3's verified name (`p1`).
    let shadowed_json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": {
                    "clk": { "direction": "input", "bits": [2] },
                    "other": { "direction": "input", "bits": [3] }
                },
                "cells": {
                    "u_on_3": {
                        "type": "SB_LUT4",
                        "port_directions": { "I0": "input", "O": "output" },
                        "connections": { "I0": [3], "O": [4] }
                    }
                },
                "netnames": {
                    "clk": { "bits": [3] }
                }
            }
        }
    }))
    .unwrap();
    let anon_sh = anonymize_inputs(&ReproInputs {
        netlist_json: shadowed_json,
        top: None,
        pins: None,
        sdc: Some("create_clock -period 10.0 other\n".to_owned()),
    })
    .unwrap();
    let anon_sh_nl = Netlist::from_yosys_json(&anon_sh.inputs.netlist_json, None).unwrap();
    let parsed_sh = SdcConstraints::parse_subset(anon_sh.inputs.sdc.as_ref().unwrap()).unwrap();
    let sh_target = &parsed_sh.clocks.values().next().unwrap().target;
    let sh_nid = resolve_clock_net_id(&anon_sh_nl, sh_target).unwrap();
    // Bit 3 has 1 user (`u_on_3.I0`), whereas bit 2 has 0 users.
    assert_eq!(anon_sh_nl.nets[sh_nid.0 as usize].users.len(), 1);

    // 3. `[get_ports cnt[99]]` must fail closed even though a scalar net `cnt[99]` exists.
    let err = anonymize_inputs(&ReproInputs {
        netlist_json: unnamed_bit_json.clone(),
        top: None,
        pins: None,
        sdc: Some("create_clock -period 10.0 [get_ports cnt[99]]\n".to_owned()),
    });
    assert!(matches!(err, Err(ReproError::UnsupportedTransform(_))));

    // 4. Exact SDC trimming: removing scalar `clk` must NOT drop `create_clock ... clk[0]`.
    let removed = siloom_repro::constraints::RemovedRefs {
        ports: BTreeSet::new(),
        timing_targets: BTreeSet::from(["clk".to_owned()]),
        surviving_timing_targets: BTreeSet::new(),
        cells: BTreeSet::new(),
    };
    let trimmed = siloom_repro::constraints::trim_sdc_constraints(
        "create_clock -period 10.0 clk\ncreate_clock -period 20.0 clk[0]\n",
        &removed,
    );
    assert_eq!(trimmed, "create_clock -period 20.0 clk[0]\n");

    // 4b. `[get_pins u/O]` respects STA bit-resolution when `u/O` is a canonical netname:
    //     drops when net `u/O` disappears even if `u` survives, and keeps when net `u/O`
    //     survives even if cell `u` is removed.
    let drop_net_keep_cell = siloom_repro::constraints::RemovedRefs {
        ports: BTreeSet::new(),
        timing_targets: BTreeSet::from(["u/O".to_owned()]),
        surviving_timing_targets: BTreeSet::new(),
        cells: BTreeSet::new(),
    };
    assert!(
        siloom_repro::constraints::trim_sdc_constraints(
            "create_clock -period 10.0 [get_pins u/O]\n",
            &drop_net_keep_cell,
        )
        .is_empty()
    );
    let keep_net_drop_cell = siloom_repro::constraints::RemovedRefs {
        ports: BTreeSet::new(),
        timing_targets: BTreeSet::new(),
        surviving_timing_targets: BTreeSet::from(["u/O".to_owned()]),
        cells: BTreeSet::from(["u".to_owned()]),
    };
    assert_eq!(
        siloom_repro::constraints::trim_sdc_constraints(
            "create_clock -period 10.0 [get_pins u/O]\n",
            &keep_net_drop_cell,
        ),
        "create_clock -period 10.0 [get_pins u/O]\n"
    );

    // 5. Reduction trims a clock if removing a cell would silently retarget `$bit_42` from
    //    bit 42 to a different bit (bit 2, via `netnames["$bit_42"]`).
    let retarget_res = NetlistReducer::new(ReducerConfig {
        prune_ports: false,
        trim_constraints: true,
        anonymize: false,
        max_oracle_calls: None,
    })
    .reduce(
        &ReproInputs {
            netlist_json: unnamed_bit_json.clone(),
            top: None,
            pins: None,
            sdc: Some("create_clock -period 10.0 $bit_42\n".to_owned()),
        },
        |_| true,
    )
    .unwrap();
    assert_eq!(retarget_res.stats.reduced_cells, 0);
    assert!(retarget_res.inputs.sdc.as_ref().unwrap().trim().is_empty());

    // 6. `[get_pins u/O]` when `u/O` is also a canonical netname preserves STA bit binding.
    let pin_net_json = serde_json::to_string_pretty(&json!({
        "modules": {
            "top": {
                "attributes": { "top": "00000000000000000000000000000001" },
                "ports": { "a": { "direction": "input", "bits": [2] } },
                "cells": {
                    "u": {
                        "type": "SB_LUT4",
                        "port_directions": { "I0": "input", "O": "output" },
                        "connections": { "I0": [2], "O": [3] }
                    }
                },
                "netnames": {
                    "a": { "bits": [2] },
                    "u/O": { "bits": [3] }
                }
            }
        }
    }))
    .unwrap();
    let anon_pn = anonymize_inputs(&ReproInputs {
        netlist_json: pin_net_json,
        top: None,
        pins: None,
        sdc: Some("create_clock -period 10.0 [get_pins u/O]\n".to_owned()),
    })
    .unwrap();
    let anon_pn_nl = Netlist::from_yosys_json(&anon_pn.inputs.netlist_json, None).unwrap();
    let parsed_pn = SdcConstraints::parse_subset(anon_pn.inputs.sdc.as_ref().unwrap()).unwrap();
    let pn_target = &parsed_pn.clocks.values().next().unwrap().target;
    let pn_nid = resolve_clock_net_id(&anon_pn_nl, pn_target).unwrap();
    assert!(anon_pn_nl.nets[pn_nid.0 as usize].driver.is_some());
}

#[test]
fn reducer_respects_oracle_call_budget_and_detects_flaky_oracle() {
    let json = synthetic_50_cell_yosys();

    // Budget = 0: runs baseline only (1 total call, 0 post-baseline calls).
    let reducer_zero = NetlistReducer::new(ReducerConfig {
        max_oracle_calls: Some(0),
        ..ReducerConfig::default()
    });
    let res_zero = reducer_zero
        .reduce_json(&json, None, planted_bug_oracle)
        .unwrap();
    assert_eq!(res_zero.stats.oracle_calls, 1);
    assert!(res_zero.stats.budget_exhausted);
    assert_eq!(res_zero.stats.reduced_cells, 50);

    // Budget = 1: runs baseline + 1 trial (2 total calls).
    let reducer_one = NetlistReducer::new(ReducerConfig {
        max_oracle_calls: Some(1),
        ..ReducerConfig::default()
    });
    let res_one = reducer_one
        .reduce_json(&json, None, planted_bug_oracle)
        .unwrap();
    assert_eq!(res_one.stats.oracle_calls, 2);
    assert!(res_one.stats.budget_exhausted);

    // Flaky oracle (returns true once at baseline, then false on every subsequent call,
    // including the final recheck) must return FlakyOracle error.
    let mut calls = 0usize;
    let err = NetlistReducer::default()
        .reduce_json(&json, None, |_| {
            calls += 1;
            calls == 1
        })
        .unwrap_err();
    assert!(matches!(err, ReproError::FlakyOracle));
}

#[test]
fn reducer_falls_back_gracefully_when_oracle_rejects_anonymization() {
    let json = synthetic_50_cell_yosys();
    let reducer = NetlistReducer::new(ReducerConfig {
        prune_ports: true,
        trim_constraints: true,
        anonymize: true,
        max_oracle_calls: None,
    });
    let res = reducer
        .reduce_json(&json, None, |cand| {
            let Ok(nl) = Netlist::from_yosys_json(cand, None) else {
                return false;
            };
            nl.cells.iter().any(|c| c.hier_name == "u_bug_src")
        })
        .unwrap();

    assert_eq!(res.stats.reduced_cells, 1);
    assert!(!res.stats.anonymized);
    assert!(res.rename_map.is_none());
    assert!(res.stats.preserved_signature);
}
