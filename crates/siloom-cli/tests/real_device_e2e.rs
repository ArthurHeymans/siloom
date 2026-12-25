//! Real-device database integrity and end-to-end PnR + verification tests.
//!
//! Modeled after nextpnr's `ice40/tests/hx1k.cc` graph integrity checks and
//! `ice40/smoketest/attosoc/smoketest.sh` post-PnR tool verification.
//!
//! Device databases are discovered by [`siloom_testkit::devices`] (see its docs
//! for the `SILOOM_*` environment variables). Tests skip when a database or
//! tool is missing, unless `SILOOM_REQUIRE_REAL_DB=1` (as in the CI
//! `real-device-e2e` job).

use siloom_arch_gowin::{
    GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinEmitter,
    GowinNamesArchive, GowinPacker, LoadedGowinNames, apycula_archive_digest, gowin_tech_library,
    promote_global_clocks,
};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf, ice40_tech_library,
};
use siloom_archive::{ChipArchive, LoadedArchive, fnv1a_bytes};
use siloom_board::{
    BoardProfile, DiagnosticCode, PreflightOptions, preflight_gowin_cst, preflight_ice40_pcf,
};
use siloom_cli::targets::{
    gowin_frontend_options, gowin_wire_resolver, ice40_boundary_map, ice40_frontend_options,
};
use siloom_flow::conformance::assert_arch_conformance;
use siloom_flow::{Effort, LutOpt, place_route_and_refine};
use siloom_frontend::{FrontendOptions, elaborate_sv_args, elaborate_sv_source};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{Arch, BelId, CellRole, DeviceView, PipId, WireId, archcheck};
use siloom_sta::{SdcConstraints, StaEngine};
use siloom_testkit::arch::StrictTimingArch;
use siloom_testkit::devices::{
    env_flag, find_apycula_db, find_attosoc_dir, find_ice40_chipdb, repo_root, require_real_db,
    skip_or_fail, tool_in_path,
};
use siloom_verify::ice40::TileKind;
use siloom_verify::{
    BoundaryMap, Ice40BitDb, VerdictOutcome, verify_gowin_pnr_json, verify_ice40_asc,
};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Exhaustively verify graph integrity on any `DeviceView` (mirroring nextpnr's `hx1k.cc`).
fn assert_device_graph_integrity(view: &dyn DeviceView) {
    let nb = view.num_bels();
    let nw = view.num_wires();
    let np = view.num_pips();
    assert!(nb > 0 && nw > 0 && np > 0);

    // Every BEL has a valid kind, coordinate, and z-slot.
    for i in 0..nb {
        let b = BelId(i as u32);
        assert!(view.bel_kind(b).is_some(), "BEL {i} missing kind");
        assert!(view.bel_coord(b).is_some(), "BEL {i} missing coord");
        assert!(view.bel_z(b).is_some(), "BEL {i} missing z");
    }

    // Every PIP's src/dst wire is in bounds, and wire_downhill_pips covers all PIPs cleanly.
    let mut downhill_count = 0usize;
    for p_idx in 0..np {
        let p = PipId(p_idx as u32);
        let src = view.pip_src(p).expect("PIP missing src");
        let dst = view.pip_dst(p).expect("PIP missing dst");
        assert!((src.0 as usize) < nw, "PIP {p_idx} src wire OOB");
        assert!((dst.0 as usize) < nw, "PIP {p_idx} dst wire OOB");
    }
    for w_idx in 0..nw {
        let w = WireId(w_idx as u32);
        let dh = view
            .wire_downhill_pips(w)
            .expect("wire_downhill_pips missing");
        downhill_count += dh.len();
        for &p in dh {
            let src = view.pip_src(p).expect("downhill PIP valid");
            assert_eq!(src, w, "downhill PIP {p:?} src mismatch for {w:?}");
        }
    }
    assert_eq!(
        downhill_count, np,
        "sum of wire_downhill_pips ({downhill_count}) != num_pips ({np})"
    );
}

#[test]
fn ice40_real_chipdb_graph_integrity_and_archive_roundtrip() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };

    let raw = fs::read(&chipdb_path).expect("read chipdb-5k.txt");
    let txt = std::str::from_utf8(&raw).expect("valid utf-8 chipdb");
    let device = Ice40Device::from_icestorm_chipdb(txt, "sg48").expect("parse chipdb-5k.txt");

    assert!(
        device.num_bels() > 5_000,
        "unexpectedly small UP5K BEL count"
    );
    assert!(
        device.num_wires() > 50_000,
        "unexpectedly small UP5K wire count"
    );
    assert!(
        device.num_pips() > 200_000,
        "unexpectedly small UP5K PIP count"
    );
    assert_device_graph_integrity(&device);

    // Full .slmar binary archive round-trip on the real UP5K database.
    let digest = fnv1a_bytes(&raw);
    let archive_bytes =
        ChipArchive::from_device_view(&device, &Ice40Arch::for_device(&device), digest)
            .to_bytes()
            .expect("serialize UP5K ChipArchive");
    let loaded = LoadedArchive::from_bytes(&archive_bytes).expect("validate UP5K ChipArchive");
    assert_eq!(loaded.upstream_digest(), digest);
    assert_eq!(loaded.num_bels(), device.num_bels());
    assert_eq!(loaded.num_wires(), device.num_wires());
    assert_eq!(loaded.num_pips(), device.num_pips());
    assert_eq!(loaded.meta().part, device.meta.part);
    assert_eq!(loaded.meta().package, device.meta.package);
    // Spot-check PIP endpoints across the archived view.
    for step in (0..device.num_pips()).step_by(1024) {
        let p = PipId(step as u32);
        assert_eq!(loaded.pip_src(p), device.pip_src(p));
        assert_eq!(loaded.pip_dst(p), device.pip_dst(p));
    }
}

#[test]
fn gowin_real_apycula_db_graph_integrity_and_archive_roundtrip() {
    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };

    let raw = fs::read(&db_path).expect("read GW1N-9C.msgpack.xz");
    let device = GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None)
        .expect("load GW1N-9C.msgpack.xz");

    assert!(
        device.num_bels() > 10_000,
        "unexpectedly small GW1N-9C BELs"
    );
    assert!(
        device.num_wires() > 50_000,
        "unexpectedly small GW1N-9C wires"
    );
    assert!(
        device.num_pips() > 200_000,
        "unexpectedly small GW1N-9C PIPs"
    );
    assert_device_graph_integrity(&device);

    // Full ChipArchive + GowinNamesArchive round-trip on the real GW1N-9C database.
    let digest = fnv1a_bytes(&raw);
    let chip_bytes =
        ChipArchive::from_device_view(&device, &GowinArch::from_device(&device), digest)
            .to_bytes()
            .expect("serialize GW1N-9C ChipArchive");
    let loaded_chip = LoadedArchive::from_bytes(&chip_bytes).expect("load GW1N-9C ChipArchive");
    let names_bytes = GowinNamesArchive::from_device(&device, digest)
        .expect("build GowinNamesArchive")
        .to_bytes()
        .expect("serialize GowinNamesArchive");
    let loaded_names = LoadedGowinNames::from_bytes(&names_bytes).expect("load GowinNamesArchive");
    let archived =
        GowinArchivedDevice::new(loaded_chip, loaded_names).expect("build GowinArchivedDevice");

    assert_eq!(archived.num_bels(), device.num_bels());
    assert_eq!(archived.num_wires(), device.num_wires());
    assert_eq!(archived.num_pips(), device.num_pips());
    for step in (0..device.num_pips()).step_by(2048) {
        let p = PipId(step as u32);
        assert_eq!(archived.pip_src(p), device.pip_src(p));
        assert_eq!(archived.pip_dst(p), device.pip_dst(p));
    }
}

#[test]
fn ice40_real_conformance_contract_passes() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let chipdb = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb, "sg48").expect("parse chipdb-5k");
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let read = |name: &str| fs::read_to_string(smoke_dir.join(name)).unwrap();

    let sv = smoke_dir.join("counter12.v").to_string_lossy().into_owned();
    let raw = elaborate_sv_args(&[sv], &ice40_frontend_options()).expect("elaborate counter12.v");
    let netlist = LutOpt::On
        .optimize(raw, &ice40_tech_library())
        .expect("optimize counter12.v")
        .netlist;
    assert_arch_conformance(
        &device,
        &StrictTimingArch::new(&Ice40Arch::for_device(&device)),
        &Ice40Packer {
            device: &device,
            pcf: &Ice40Pcf::parse(&read("counter12.pcf")).unwrap(),
        },
        &Ice40Emitter { device: &device },
        &netlist,
        ice40_tech_library(),
        &SdcConstraints::parse_subset(&read("counter12.sdc")).unwrap(),
    );
}

#[test]
fn gowin_real_conformance_contract_passes() {
    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };
    let raw = fs::read(&db_path).expect("read GW1N-9C.msgpack.xz");
    let device = GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None)
        .expect("load GW1N-9C.msgpack.xz");
    let hw_dir = repo_root().join("benchmarks/hw_selftest");
    let read = |name: &str| fs::read_to_string(hw_dir.join(name)).unwrap();

    let mut netlist = elaborate_for_gowin(&device, &hw_dir.join("tangnano9k_selftest.sv"));
    promote_global_clocks(&device, &mut netlist).expect("promote global clocks");
    assert_arch_conformance(
        &device,
        &StrictTimingArch::new(&GowinArch::from_device(&device)),
        &GowinPacker {
            device: &device,
            cst: &GowinCst::parse(&read("tangnano9k_selftest.cst")).unwrap(),
        },
        &GowinEmitter { device: &device },
        &netlist,
        gowin_tech_library(),
        &SdcConstraints::parse_subset(&read("tangnano9k_selftest.sdc")).unwrap(),
    );
}

/// Registers that do not drive outputs directly verify with the map
/// `siloom ice40 --verify` passes, and without one, as `siloom verify ice40`
/// runs.
#[test]
fn ice40_real_verify_internal_registers() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48").expect("parse chipdb-5k");
    let bit_db = Ice40BitDb::parse(&chipdb_txt).expect("parse Ice40BitDb");
    let arch = Ice40Arch::for_device(&device);
    // Fail on any timing arc the model does not cover.
    let arch = StrictTimingArch::new(&arch);
    let lib = ice40_tech_library();

    let sv = "module top(input wire clk, input wire en, output wire y);\n\
              reg [7:0] c;\n\
              always @(posedge clk) if (en) c <= c + 8'd1;\n\
              assign y = ^c;\n\
              endmodule\n";
    let raw = elaborate_sv_source("parity_counter.v", sv, &ice40_frontend_options())
        .expect("elaborate parity counter");
    let nl = LutOpt::On
        .optimize(raw, &lib)
        .expect("optimize parity counter")
        .netlist;
    let pcf_txt = "set_io clk 35\nset_io en 6\nset_io y 9\n";
    let pcf = Ice40Pcf::parse(pcf_txt).unwrap();
    let packed = Ice40Packer {
        device: &device,
        pcf: &pcf,
    }
    .pack(&nl, &device)
    .expect("pack parity counter");
    let out = place_route_and_refine(
        &device,
        &arch,
        packed,
        lib,
        &SdcConstraints::default(),
        Effort::Fast,
        1,
    )
    .expect("PnR parity counter");
    let asc = Ice40Emitter { device: &device }
        .emit_config(&device, &out.legal)
        .expect("emit parity counter");

    let bmap = ice40_boundary_map(&nl, out.packed(), out.pr(), &device);
    assert_eq!(bmap.ref_flop_to_site.len(), 8, "{bmap:?}");
    for map in [Some(&bmap), None] {
        let verdict = verify_ice40_asc(&nl, &asc, &bit_db, pcf_txt, "sg48", map);
        assert!(
            verdict.is_fully_verified(),
            "parity counter, map {}: {verdict:?}",
            map.is_some()
        );
    }
}

/// Flip bit `B<row>[<col>]` of the `.asc` tile section headed `header`.
fn flip_asc_tile_bit(asc: &str, header: &str, row: u8, col: u8) -> String {
    let mut lines: Vec<String> = asc.lines().map(str::to_owned).collect();
    let at = lines.iter().position(|l| l == header).expect(header) + 1 + usize::from(row);
    let mut bits = lines[at].clone().into_bytes();
    bits[usize::from(col)] ^= b'0' ^ b'1';
    lines[at] = String::from_utf8(bits).unwrap();
    lines.join("\n") + "\n"
}

/// Flip bit 0 of `INIT_<row>` in the `.ram_data` block of RAMB tile `(x, y)`.
fn flip_ram_init_bit(asc: &str, x: u16, y: u16, row: usize) -> String {
    let header = format!(".ram_data {x} {y}");
    let mut lines: Vec<String> = asc.lines().map(str::to_owned).collect();
    let at = lines.iter().position(|l| *l == header).expect(&header) + 1 + row;
    let last = lines[at].pop().unwrap().to_digit(16).unwrap();
    lines[at].push(char::from_digit(last ^ 1, 16).unwrap());
    lines.join("\n") + "\n"
}

/// `bram4.sv` (every `SB_RAM40_4K*` clock variant and width, with initial
/// contents) verifies on UP5K and HX8K from both frontends, and one flipped
/// init bit or RAM config bit in the emitted `.asc` fails verification.
/// A Yosys-inferred RAM without initial contents verifies too.
#[test]
fn ice40_real_bram_verify_and_mutations() {
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let have_yosys = tool_in_path("yosys");
    if !have_yosys {
        skip_or_fail(require_real_db(), "yosys not in PATH (bram4 Yosys flow)");
    }
    let tmp_dir = std::env::temp_dir().join(format!("siloom_bram4_{}", std::process::id()));
    fs::create_dir_all(&tmp_dir).unwrap();
    let lib = ice40_tech_library();
    for (code, env, package, pcf_file) in [
        ("5k", "SILOOM_ICE40_CHIPDB", "sg48", "bram4_up5k.pcf"),
        ("8k", "SILOOM_ICE40_CHIPDB_8K", "ct256", "bram4_hx8k.pcf"),
    ] {
        let Some(chipdb_path) = find_ice40_chipdb(code, env) else {
            skip_or_fail(
                require_real_db(),
                &format!("iCE40 chipdb-{code}.txt not found"),
            );
            continue;
        };
        let chipdb_txt = fs::read_to_string(&chipdb_path).unwrap();
        let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, package).unwrap();
        let bit_db = Ice40BitDb::parse(&chipdb_txt).unwrap();
        let arch = Ice40Arch::for_device(&device);
        let pcf_txt = fs::read_to_string(smoke_dir.join(pcf_file)).unwrap();
        let pcf = Ice40Pcf::parse(&pcf_txt).unwrap();

        let sv = smoke_dir.join("bram4.sv").to_string_lossy().into_owned();
        // (design, frontend, netlist, block RAM count)
        let mut designs = vec![(
            "bram4",
            "siloom",
            elaborate_sv_args(std::slice::from_ref(&sv), &ice40_frontend_options())
                .expect("elaborate bram4"),
            4,
        )];
        if have_yosys {
            let yosys = |top: &str, src: &str| {
                let json = tmp_dir.join(format!("{top}.json"));
                let out = Command::new("yosys")
                    .args([
                        "-q",
                        "-p",
                        &format!("synth_ice40 -top {top} -json {}", json.display()),
                        src,
                    ])
                    .output()
                    .expect("run yosys");
                assert!(
                    out.status.success(),
                    "{}",
                    String::from_utf8_lossy(&out.stderr)
                );
                Netlist::from_yosys_json(&fs::read_to_string(&json).unwrap(), None).unwrap()
            };
            designs.push(("bram4", "yosys", yosys("bram4", &sv), 4));
            // Inferred RAM without initial contents: Yosys writes `x` INIT rows.
            let infer = smoke_dir.join("bram_infer.v");
            designs.push((
                "bram_infer",
                "yosys",
                yosys("bram_infer", &infer.to_string_lossy()),
                1,
            ));
        }
        for (design, frontend, raw, rams) in designs {
            let what = format!("{design} {frontend} {code}");
            let nl = LutOpt::On.optimize(raw, &lib).expect(&what).netlist;
            let packed = Ice40Packer {
                device: &device,
                pcf: &pcf,
            }
            .pack(&nl, &device)
            .expect(&what);
            let sdc = SdcConstraints::default();
            let out =
                place_route_and_refine(&device, &arch, packed, lib.clone(), &sdc, Effort::Fast, 1)
                    .expect(&what);
            let config = Ice40Emitter { device: &device }
                .configure(&device, &out.legal)
                .expect(&what);
            let asc = config.asc();
            let image = config.bin().unwrap();
            check_icepack(&asc, &image);
            let bmap = ice40_boundary_map(&nl, out.packed(), out.pr(), &device);
            assert_eq!(bmap.ref_ram_to_site.len(), rams, "{what}: {bmap:?}");
            let spi = siloom_verify::AscFile::from_bin(&image, &bit_db).unwrap();
            let verdict = siloom_verify::verify_ice40_config(
                &nl,
                &spi,
                &bit_db,
                &pcf_txt,
                package,
                Some(&bmap),
            );
            assert!(verdict.is_fully_verified(), "{what} SPI: {verdict:?}");
            let verify =
                |asc: &str| verify_ice40_asc(&nl, asc, &bit_db, &pcf_txt, package, Some(&bmap));

            let verdict = verify(&asc);
            assert!(verdict.is_fully_verified(), "{what}: {verdict:?}");
            assert_eq!(verdict.unmodeled().len(), rams, "{what}: {verdict:?}");
            // `siloom verify ice40` has no map: flops and RAMs pair by function.
            let alone = verify_ice40_asc(&nl, &asc, &bit_db, &pcf_txt, package, None);
            assert!(alone.is_fully_verified(), "{what} without map: {alone:?}");
            if design != "bram4" {
                continue;
            }

            // `ram_pp`: both clocks positive-edge, non-zero INIT_0.
            let (_, &(x, y)) = bmap
                .ref_ram_to_site
                .iter()
                .find(|(name, _)| name.ends_with("ram_pp"))
                .expect("ram_pp placed");
            let ramt = format!(".ramt_tile {x} {}", y + 1);
            let ramt_bit = |name: &str| bit_db.tile_bits[&TileKind::RamT].entries[name][0];

            let rejects = |v: &siloom_verify::Verdict, param: &str| {
                matches!(&v.outcome, VerdictOutcome::Inconclusive(m)
                    if m.contains(&format!("parameter `{param}` differs")))
            };
            let init = verify(&flip_ram_init_bit(&asc, x, y, 0));
            assert!(rejects(&init, "INIT_0"), "{what}: INIT_0 flip: {init:?}");

            let mode = ramt_bit("RamConfig.CBIT_2");
            let mode = verify(&flip_asc_tile_bit(&asc, &ramt, mode.row, mode.col));
            assert!(
                rejects(&mode, "READ_MODE"),
                "{what}: READ_MODE flip: {mode:?}"
            );

            // On 5k and 8k the RAMT tile holds WCLK, so its NegClk inverts it.
            let neg = ramt_bit("NegClk");
            let neg = verify(&flip_asc_tile_bit(&asc, &ramt, neg.row, neg.col));
            assert!(
                matches!(&neg.outcome, VerdictOutcome::Refuted(m) if m.contains(".WCLK differs")),
                "{what}: NegClk flip not refuted on WCLK: {neg:?}"
            );
        }
    }
    let _ = fs::remove_dir_all(&tmp_dir);
}

/// LP384 reads `IoCtrl.IE_*` active-high, as nextpnr writes it: the checked-in
/// `inv_and.json` verifies after PnR on the real 384 chipdb.
#[test]
fn ice40_real_lp384_inv_and_verify() {
    let Some(chipdb_path) = find_ice40_chipdb("384", "SILOOM_ICE40_CHIPDB_384") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-384.txt not found");
        return;
    };
    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-384.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "qn32").expect("parse chipdb-384");
    let bit_db = Ice40BitDb::parse(&chipdb_txt).expect("parse Ice40BitDb");
    let arch = Ice40Arch::for_device(&device);
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let nl = Netlist::from_yosys_json(
        &fs::read_to_string(smoke_dir.join("inv_and.json")).unwrap(),
        None,
    )
    .unwrap();
    let pcf_txt = "set_io a 1\nset_io b 2\nset_io y 12\n";
    let pcf = Ice40Pcf::parse(pcf_txt).unwrap();
    let packed = Ice40Packer {
        device: &device,
        pcf: &pcf,
    }
    .pack(&nl, &device)
    .expect("pack inv_and");
    let out = place_route_and_refine(
        &device,
        &arch,
        packed,
        ice40_tech_library(),
        &SdcConstraints::default(),
        Effort::Fast,
        1,
    )
    .expect("PnR inv_and");
    let config = Ice40Emitter { device: &device }
        .configure(&device, &out.legal)
        .expect("emit inv_and");
    let asc = config.asc();
    let mut image = config.bin().unwrap();
    check_icepack(&asc, &image);
    let spi = siloom_verify::AscFile::from_bin(&image, &bit_db).unwrap();
    assert!(spi.tiles == siloom_verify::AscFile::parse(&asc).unwrap().tiles);
    assert!(siloom_verify::AscFile::from_bin(&image[..image.len() - 1], &bit_db).is_err());
    let middle = image.len() / 2;
    image[middle] ^= 1;
    assert!(
        siloom_verify::AscFile::from_bin(&image, &bit_db)
            .unwrap_err()
            .to_string()
            .contains("CRC")
    );
    let verdict = verify_ice40_asc(&nl, &asc, &bit_db, pcf_txt, "qn32", None);
    assert!(verdict.is_fully_verified(), "LP384 inv_and: {verdict:?}");
}

/// PnR, `--verify` and `--board` preflight must accept or reject a PCF
/// together, binding it as nextpnr-ice40 does: `--warn-no-port` drops a line that names no port and leaves its pin
/// free, `a[0]` names a 1-bit port `a`, and a second line for one port bit is
/// an error. A line naming no port without `--warn-no-port` is an error here,
/// unlike nextpnr.
#[test]
fn ice40_real_pnr_verify_and_preflight_agree_on_pcf_port_binding() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48").expect("parse chipdb-5k");
    let bit_db = Ice40BitDb::parse(&chipdb_txt).expect("parse Ice40BitDb");
    let arch = Ice40Arch::for_device(&device);
    let lib = ice40_tech_library();
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let read = |name: &str| fs::read_to_string(smoke_dir.join(name)).expect(name);
    let elaborate = |name: &str| {
        let path = smoke_dir.join(name).to_string_lossy().into_owned();
        let raw = elaborate_sv_args(&[path], &ice40_frontend_options()).expect(name);
        let flags = LutOpt::On;
        flags.optimize(raw, &lib).expect(name).netlist
    };
    let inv_and = elaborate("inv_and.v");
    let counter12 = elaborate("counter12.v");
    let (inv_pcf, c12_pcf) = (read("mch2022.pcf"), read("counter12.pcf"));
    let replace = |pcf: &str, from: &str, to: &str| {
        assert!(pcf.contains(from), "{from:?} not in {pcf}");
        pcf.replacen(from, to, 1)
    };

    // The two halves of `siloom ice40 --verify`.
    let pnr = |nl: &Netlist, pcf_txt: &str| -> Result<(String, BoundaryMap), String> {
        let pcf = Ice40Pcf::parse(pcf_txt).map_err(|e| e.to_string())?;
        let packed = Ice40Packer {
            device: &device,
            pcf: &pcf,
        }
        .pack(nl, &device)
        .map_err(|e| e.to_string())?;
        let sdc = SdcConstraints::default();
        let out =
            place_route_and_refine(&device, &arch, packed, lib.clone(), &sdc, Effort::Fast, 1)
                .map_err(|e| e.to_string())?;
        let asc = Ice40Emitter { device: &device }
            .emit_config(&device, &out.legal)
            .map_err(|e| e.to_string())?;
        Ok((asc, ice40_boundary_map(nl, out.packed(), out.pr(), &device)))
    };
    let verify = |nl: &Netlist, (asc, bmap): &(String, BoundaryMap), pcf_txt: &str| {
        let bmap = (!bmap.ref_flop_to_site.is_empty()).then_some(bmap);
        let verdict = verify_ice40_asc(nl, asc, &bit_db, pcf_txt, "sg48", bmap);
        match verdict.is_fully_verified() {
            true => Ok(()),
            false => Err(format!("verify: {:?}", verdict.outcome)),
        }
    };
    // Bitstreams routed with the checked-in PCFs, to show that `--verify`
    // alone rejects the PCFs that PnR rejects.
    let inv_and_asc = pnr(&inv_and, &inv_pcf).expect("PnR inv_and");
    let counter12_asc = pnr(&counter12, &c12_pcf).expect("PnR counter12");

    // (case, design, baseline bitstream, PCF, `None` to accept or the PnR error)
    let cases = [
        (
            "--warn-no-port on no port",
            &inv_and,
            &inv_and_asc,
            format!("{inv_pcf}set_io --warn-no-port nope 11\n"),
            None,
        ),
        (
            "-nowarn on no port",
            &inv_and,
            &inv_and_asc,
            format!("{inv_pcf}set_io -nowarn nope 11\n"),
            None,
        ),
        (
            "--warn-no-port on no port, reusing a's pin",
            &inv_and,
            &inv_and_asc,
            format!("{inv_pcf}set_io --warn-no-port nope 6\n"),
            None,
        ),
        (
            "--warn-no-port on a missing bit",
            &inv_and,
            &inv_and_asc,
            format!("{inv_pcf}set_io --warn-no-port a[1] 11\n"),
            None,
        ),
        (
            "--warn-no-port on a vector's base name",
            &counter12,
            &counter12_asc,
            format!("{c12_pcf}set_io --warn-no-port cnt 26\n"),
            None,
        ),
        (
            "a[0] for 1-bit a",
            &inv_and,
            &inv_and_asc,
            replace(&inv_pcf, "set_io a 6", "set_io a[0] 6"),
            None,
        ),
        (
            "a and a[0] for 1-bit a",
            &inv_and,
            &inv_and_asc,
            format!("{inv_pcf}set_io a[0] 11\n"),
            Some("duplicate binding for port `a` (`a[0]`)"),
        ),
        (
            "base name for cnt[0]",
            &counter12,
            &counter12_asc,
            replace(&c12_pcf, "set_io cnt[0] ", "set_io cnt "),
            Some("unknown port `cnt`"),
        ),
        (
            "no port without --warn-no-port",
            &inv_and,
            &inv_and_asc,
            format!("{inv_pcf}set_io nope 11\n"),
            Some("unknown port `nope`"),
        ),
    ];
    let board = BoardProfile::mch2022();
    for (what, nl, baseline, pcf, reject) in cases {
        let got = pnr(nl, &pcf).and_then(|implemented| verify(nl, &implemented, &pcf));
        let preflight = preflight_ice40_pcf(
            &board,
            &pcf,
            Some(&nl.top_ports),
            &PreflightOptions::default(),
        );
        // counter12.pcf puts outputs cnt[0] and cnt[11] on pins 6 and 25,
        // which the board drives; only binding errors matter here.
        let binding_errors: Vec<_> = preflight
            .errors
            .iter()
            .filter(|e| e.code != DiagnosticCode::BoardDrivenContention)
            .collect();
        assert_eq!(
            binding_errors.is_empty(),
            reject.is_none(),
            "{what}: preflight {binding_errors:?}\n{pcf}"
        );
        match reject {
            None => assert!(got.is_ok(), "{what}: {got:?}\n{pcf}"),
            Some(err) => {
                assert!(
                    got.as_ref().is_err_and(|e| e.contains(err)),
                    "{what}: {got:?}\n{pcf}"
                );
                let alone = verify(nl, baseline, &pcf);
                assert!(alone.is_err(), "{what}: verify alone accepted\n{pcf}");
            }
        }
    }
}

/// Run `siloom ice40` or `siloom gowin` on `constraints` with `--board`, and
/// return whether it succeeded and its stderr, where preflight findings go.
fn run_with_board(args: &[&str], tmp_dir: &Path, constraints: &str) -> (bool, String) {
    fs::create_dir_all(tmp_dir).unwrap();
    let path = tmp_dir.join("pins");
    fs::write(&path, constraints).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_siloom"))
        .args(args)
        .arg(&path)
        .output()
        .expect("run siloom");
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    (out.status.success(), stderr)
}

fn check_icepack(asc: &str, native: &[u8]) {
    use std::io::Write;
    use std::process::Stdio;
    if !tool_in_path("icepack") || !tool_in_path("iceunpack") {
        skip_or_fail(
            require_real_db(),
            "icepack and iceunpack required for SPI comparison",
        );
        return;
    }
    let run = |tool: &str, input: &[u8]| {
        let mut child = Command::new(tool)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut stdin = child.stdin.take().unwrap();
        std::thread::scope(|s| {
            s.spawn(move || stdin.write_all(input).unwrap());
            let output = child.wait_with_output().unwrap();
            assert!(output.status.success(), "{tool} failed");
            output.stdout
        })
    };
    let reference = run("icepack", asc.as_bytes());
    assert_eq!(native.len(), reference.len());
    assert_eq!(
        native.iter().zip(&reference).position(|(a, b)| a != b),
        None,
        "first SPI byte differing from icepack"
    );
    assert!(
        run("icepack", &run("iceunpack", native)) == native,
        "SPI round trip"
    );
}

#[test]
fn ice40_repair_tied_hold_violations() {
    let Some(path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let device =
        Ice40Device::from_icestorm_chipdb(&fs::read_to_string(path).unwrap(), "sg48").unwrap();
    let arch = Ice40Arch::for_device(&device);
    let nl = elaborate_sv_source(
        "shift.v",
        "module top(input clk, input d, output q);
         reg [2:0] shift;
         always @(posedge clk) shift <= {shift[1:0],d};
         assign q = shift[2];
         endmodule",
        &ice40_frontend_options(),
    )
    .unwrap();
    let pcf = Ice40Pcf::parse("set_io clk 35\nset_io d 6\nset_io q 9\n").unwrap();
    let packed = Ice40Packer {
        device: &device,
        pcf: &pcf,
    }
    .pack(&nl, &device)
    .unwrap();
    // Identical local register hops tie for worst hold slack. A single detour
    // reduces the total deficit but cannot improve the worst slack on its own.
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 20.0 clk\nset_clock_uncertainty -hold 1.8 [get_clocks clk]",
    )
    .unwrap();
    let run = |effort| {
        place_route_and_refine(
            &device,
            &arch,
            packed.clone(),
            ice40_tech_library(),
            &sdc,
            effort,
            1,
        )
        .unwrap()
    };
    let fast = run(Effort::Fast);
    let initial = StaEngine::default()
        .full_analyze_detailed(&device, &arch, fast.packed(), fast.pr(), &sdc, 0)
        .unwrap();
    let worst = fast.report.whs_ps;
    assert!(worst < 0);
    assert!(
        initial
            .details
            .sink_hold_slack_ps
            .values()
            .filter(|&&s| s == worst)
            .count()
            > 1
    );
    let fixed = run(Effort::Default);
    assert!(fixed.report.whs_ps >= 0, "hold: {} ps", fixed.report.whs_ps);
    assert!(fixed.report.wns_ps >= 0);

    // Replay the repaired register paths one route at a time. Include the
    // routed clock: its launch and capture dependencies cross sequential cuts.
    let mut sta = StaEngine::default();
    let pr = fixed.pr();
    let packed = fixed.packed();
    let regs: Vec<_> = packed
        .netlist
        .cells
        .iter()
        .filter(|c| arch.cell_role(&packed.netlist, c) == CellRole::Register)
        .map(|c| c.hier_name.as_str())
        .collect();
    assert_eq!(regs.len(), 3);
    let names = regs.join(" ");
    let sdc = SdcConstraints::parse_subset(&format!(
        "create_clock -period 20 clk\n\
        set_max_delay 18 -from [get_clocks clk] -to [get_clocks clk]\n\
        set_min_delay 1 -from [get_clocks clk] -to [get_clocks clk]\n\
        set_bus_skew 2 -from [get_regs {{{names}}}] -to [get_regs {{{names}}}]"
    ))
    .unwrap();
    let full = sta
        .full_analyze_detailed(&device, &arch, packed, pr, &sdc, 4)
        .unwrap();
    assert_eq!(full.report.bus_skew.len(), 1);
    assert!(full.details.coverage.unused_exceptions.is_empty());
    let mut skew_changed = false;
    let mut trial = pr.clone();
    for (&net, pips) in &pr.net_pips {
        trial.net_pips.remove(&net);
        let inc = sta
            .incremental_update_detailed(&device, &arch, packed, &trial, &sdc, &[net], 4)
            .unwrap();
        let fresh = StaEngine::default()
            .full_analyze_detailed(&device, &arch, packed, &trial, &sdc, 4)
            .unwrap();
        assert_eq!(inc, fresh, "removed {net:?}");
        skew_changed |= inc.report.bus_skew != full.report.bus_skew;
        trial.net_pips.insert(net, pips.clone());
        let restored = sta
            .incremental_update_detailed(&device, &arch, packed, &trial, &sdc, &[net], 4)
            .unwrap();
        assert_eq!(restored, full, "restored {net:?}");
    }
    assert!(skew_changed);
}

#[test]
fn ice40_timing_policy_reports_before_rejecting_emission() {
    let Some(db) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let smoke = repo_root().join("benchmarks/ice40_smoke");
    let dir = std::env::temp_dir().join(format!(
        "siloom_timing_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    fs::create_dir(&dir).unwrap();
    let run = |policy: &str, sdc: &str, name: &str| {
        fs::write(dir.join("test.sdc"), sdc).unwrap();
        let output = Command::new(env!("CARGO_BIN_EXE_siloom"))
            .current_dir(&dir)
            .args(["ice40", "--chipdb"])
            .arg(&db)
            .arg("--sv")
            .arg(smoke.join("counter12.v"))
            .arg("--pcf")
            .arg(smoke.join("counter12.pcf"))
            .args([
                "--sdc",
                "test.sdc",
                "--timing-policy",
                policy,
                "--timing-json",
                name,
                "--report-timing",
                "1",
                "--html-report",
                "timing.html",
                "--asc",
                "out.asc",
                "--bin",
                "out.bin",
            ])
            .output()
            .unwrap();
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        assert!(stdout.contains("timing details:"), "{stdout} {stderr}");
        assert_eq!(stdout.contains("ice40 OK:"), output.status.success());
        fs::remove_file(dir.join("timing.html")).expect("HTML report even for rejected designs");
        let json: serde_json::Value = serde_json::from_slice(
            &fs::read(dir.join(name)).unwrap_or_else(|e| panic!("{e}: {stderr}")),
        )
        .unwrap();
        assert_eq!(
            output.status.success(),
            dir.join("out.asc").exists(),
            "{stderr}"
        );
        assert_eq!(output.status.success(), dir.join("out.bin").exists());
        if output.status.success() {
            check_icepack(
                &fs::read_to_string(dir.join("out.asc")).unwrap(),
                &fs::read(dir.join("out.bin")).unwrap(),
            );
            fs::remove_file(dir.join("out.bin")).unwrap();
            fs::remove_file(dir.join("out.asc")).unwrap();
        }
        (output.status.success(), json)
    };
    let mut complete = fs::read_to_string(smoke.join("counter12.sdc")).unwrap();
    let (ok, incomplete) = run("strict", &complete, "incomplete.json");
    assert!(
        !ok && incomplete["unconstrained_endpoints"] == 12,
        "{incomplete}"
    );
    for i in 0..12 {
        complete.push_str(&format!(
            "\nset_output_delay -clock clk -max 1.0 [get_ports {{cnt[{i}]}}]"
        ));
    }
    let (ok, met) = run("strict", &complete, "met.json");
    assert!(ok, "{met}");
    let (ok, gaps) = run("signoff", &complete, "gaps.json");
    assert!(
        !ok && gaps["coverage"]["incomplete_io"].as_array().unwrap().len() == 12,
        "{gaps}"
    );
    let both = complete.replace("-max 1.0", "1.0");
    let (ok, closed) = run("signoff", &both, "covered.json");
    assert!(
        ok && closed["coverage_gaps"] == serde_json::json!([]),
        "{closed}"
    );
    for target in ["[get_clocks clk]", "[get_regs {$alu*}]"] {
        let (ok, min) = run(
            "signoff",
            &format!("{both}\nset_min_delay 2 -to {target}"),
            "min.json",
        );
        assert!(!ok && min["whs_ps"].as_i64().unwrap() < 0, "{min}");
    }
    let (ok, specific) = run(
        "signoff",
        &format!(
            "{both}\nset_max_delay 1 -from [get_regs {{$alu$30$carry}}]\nset_max_delay 40 -from [get_regs {{$alu$3*}}]"
        ),
        "specific.json",
    );
    assert!(
        !ok && specific["wns_ps"].as_i64().unwrap() < 0,
        "{specific}"
    );
    let tight = complete.replace("83.333", "0.1");
    let (ok, strict) = run("strict", &tight, "strict.json");
    assert!(!ok && strict["wns_ps"].as_i64().unwrap() < 0, "{strict}");
    let (ok, report) = run("report", &tight, "report.json");
    assert!(ok);
    assert_eq!(strict, report);
    let (ok, missing) = run(
        "strict",
        &format!("{complete}\ncreate_clock -period 80 typo"),
        "missing.json",
    );
    assert!(
        !ok && missing["unmatched_clocks"] == serde_json::json!(["typo"]),
        "{missing}"
    );
    let (ok, hold) = run(
        "strict",
        &format!("{complete}\nset_output_delay -clock clk -min -100 [get_ports {{cnt[0]}}]"),
        "hold.json",
    );
    assert!(!ok && hold["whs_ps"].as_i64().unwrap() < 0, "{hold}");
    fs::remove_dir_all(dir).unwrap();
}

/// `siloom ice40 --board` checks each pin with its port's direction: output
/// `y` on MCH2022 pin 6, which the RP2040 drives, fails preflight, while the
/// checked-in PCF, with input `a` there, passes.
#[test]
fn ice40_real_board_preflight_rejects_output_on_board_driven_pin() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let tmp_dir = std::env::temp_dir().join(format!("siloom_ice40_board_{}", std::process::id()));
    let (chipdb, sv, asc) = (
        chipdb_path.to_string_lossy(),
        smoke_dir.join("inv_and.v").to_string_lossy().into_owned(),
        tmp_dir.join("out.asc").to_string_lossy().into_owned(),
    );
    let args = [
        "ice40", "--chipdb", &chipdb, "--sv", &sv, "--asc", &asc, "--board", "mch2022", "--pcf",
    ];
    let pcf = fs::read_to_string(smoke_dir.join("mch2022.pcf")).unwrap();
    let (ok, stderr) = run_with_board(&args, &tmp_dir, &pcf);
    assert!(ok, "checked-in mch2022.pcf:\n{stderr}");

    let swapped =
        pcf.replacen("set_io a 6", "set_io a 10", 1)
            .replacen("set_io y 10", "set_io y 6", 1);
    assert_ne!(swapped, pcf);
    let (ok, stderr) = run_with_board(&args, &tmp_dir, &swapped);
    assert!(
        !ok && stderr.contains("[ERROR BoardDrivenContention] port `y` drives pin `6`"),
        "y on pin 6:\n{stderr}"
    );
    let _ = fs::remove_dir_all(&tmp_dir);
}

/// PCF `x[i]` names HDL bit `x[i]` of a port declared `[0:1]` or `[4:1]`,
/// and bit `i` of a multi-dimensional packed port, as Yosys flattens it to
/// `[N-1:0]`, whether siloom reads the SV or Yosys JSON: the bitstream
/// behaves like nextpnr-ice40's for the same PCF, pin for pin.
#[test]
fn ice40_real_pcf_names_hdl_port_bits_like_nextpnr() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    if let Some(tool) = ["yosys", "nextpnr-ice40", "icebox_vlog"]
        .into_iter()
        .find(|t| !tool_in_path(t))
    {
        skip_or_fail(require_real_db(), &format!("{tool} not in PATH"));
        return;
    }
    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48").expect("parse chipdb-5k");
    let bit_db = Ice40BitDb::parse(&chipdb_txt).expect("parse Ice40BitDb");
    let arch = Ice40Arch::for_device(&device);
    let lib = ice40_tech_library();
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    for (design, pcf_name) in [
        ("port_ranges.v", "port_ranges.pcf"),
        ("port_ranges_packed.sv", "port_ranges_packed.pcf"),
    ] {
        let (sv_path, pcf_path) = (smoke_dir.join(design), smoke_dir.join(pcf_name));
        let pcf_txt = fs::read_to_string(&pcf_path).expect("read PCF");
        let tmp_dir =
            std::env::temp_dir().join(format!("siloom_{pcf_name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp_dir);
        fs::create_dir_all(&tmp_dir).unwrap();
        let run = |cmd: &str, args: &[&str]| {
            let out = Command::new(cmd)
                .current_dir(&tmp_dir)
                .args(args)
                .output()
                .unwrap_or_else(|e| panic!("run {cmd}: {e}"));
            assert!(
                out.status.success(),
                "{cmd} {args:?} failed:\n{}{}",
                String::from_utf8_lossy(&out.stdout),
                String::from_utf8_lossy(&out.stderr)
            );
            out.stdout
        };
        let (sv, pcf) = (sv_path.to_string_lossy(), pcf_path.to_string_lossy());
        run("yosys", &["-q", "-p", "synth_ice40 -json yosys.json", &sv]);
        run(
            "nextpnr-ice40",
            &[
                "-q",
                "--up5k",
                "--package",
                "sg48",
                "--json",
                "yosys.json",
                "--pcf",
                &pcf,
                "--asc",
                "nextpnr.asc",
            ],
        );
        let to_verilog = |asc: &str, v: &str| {
            let vlog = run("icebox_vlog", &["-p", &pcf, asc]);
            fs::write(tmp_dir.join(v), vlog).unwrap();
        };
        to_verilog("nextpnr.asc", "nextpnr.v");

        let from_sv = LutOpt::On
            .optimize(
                elaborate_sv_args(&[sv.to_string()], &ice40_frontend_options())
                    .expect("elaborate SV"),
                &lib,
            )
            .expect("optimize SV")
            .netlist;
        let from_json = Netlist::from_yosys_json(
            &fs::read_to_string(tmp_dir.join("yosys.json")).unwrap(),
            None,
        )
        .expect("read yosys.json");
        for (what, nl) in [("sv", &from_sv), ("json", &from_json)] {
            let pcf = Ice40Pcf::parse(&pcf_txt).expect("parse PCF");
            let packed = Ice40Packer {
                device: &device,
                pcf: &pcf,
            }
            .pack(nl, &device)
            .unwrap_or_else(|e| panic!("{design} {what}: pack: {e}"));
            let out = place_route_and_refine(
                &device,
                &arch,
                packed,
                lib.clone(),
                &SdcConstraints::default(),
                Effort::Fast,
                1,
            )
            .unwrap_or_else(|e| panic!("{design} {what}: PnR: {e}"));
            let asc = Ice40Emitter { device: &device }
                .emit_config(&device, &out.legal)
                .expect("emit .asc");
            let verdict = verify_ice40_asc(nl, &asc, &bit_db, &pcf_txt, "sg48", None);
            assert!(verdict.is_fully_verified(), "{design} {what}: {verdict:?}");
            fs::write(tmp_dir.join(format!("{what}.asc")), &asc).unwrap();
            to_verilog(&format!("{what}.asc"), &format!("{what}.v"));
            // Both decompiled bitstreams have one port per PCF line, so a miter
            // compares them pin for pin.
            run(
                "yosys",
                &[
                    "-q",
                    "-p",
                    &format!(
                        "read_verilog nextpnr.v; rename chip gold; read_verilog {what}.v; \
                         rename chip gate; miter -equiv -flatten -make_assert gold gate miter; \
                         sat -verify -prove-asserts -show-ports miter"
                    ),
                ],
            );
        }
        let _ = fs::remove_dir_all(&tmp_dir);
    }
}

/// SDC `get_ports {x[i]}` names HDL bit `x[i]` of a port declared `[4:1]` or
/// `[0:3]`, as nextpnr's `get_ports` does: the worst setup path starts at the
/// IO cell of the input bit with the input delay and ends at the IO cell of
/// the output bit with the output delay. A bare `x[i]` names the same bit, as
/// the port's net has the same name.
#[test]
fn ice40_real_sdc_get_ports_names_hdl_port_bits() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48").expect("parse chipdb-5k");
    let arch = Ice40Arch::for_device(&device);
    let lib = ice40_tech_library();
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let sv = smoke_dir
        .join("port_ranges.v")
        .to_string_lossy()
        .into_owned();
    let nl = LutOpt::On
        .optimize(
            elaborate_sv_args(&[sv], &ice40_frontend_options()).expect("elaborate port_ranges.v"),
            &lib,
        )
        .expect("optimize port_ranges.v")
        .netlist;
    let pcf_txt = fs::read_to_string(smoke_dir.join("port_ranges.pcf")).unwrap();
    let pcf = Ice40Pcf::parse(&pcf_txt).expect("parse port_ranges.pcf");
    let packed = Ice40Packer {
        device: &device,
        pcf: &pcf,
    }
    .pack(&nl, &device)
    .expect("pack port_ranges.v");
    let out = place_route_and_refine(
        &device,
        &arch,
        packed,
        lib,
        &SdcConstraints::default(),
        Effort::Fast,
        1,
    )
    .expect("PnR port_ranges.v");

    // `z = b ^ {a, a}`: z[3] reads b[1] and z[0] reads b[4]. `a` also feeds
    // `y` directly, so the clock goes on `a`, not an input delay.
    for (input, output) in [("b[1]", "z[3]"), ("b[4]", "z[0]")] {
        let sdc = SdcConstraints::parse_subset(&format!(
            "create_clock -period 20 -name clk [get_ports {{a[0]}}]\n\
             set_input_delay -clock clk 8 [get_ports {{{input}}}]\n\
             set_output_delay -clock clk 2 [get_ports {{{output}}}]\n"
        ))
        .expect("parse SDC");
        let detailed = StaEngine::default()
            .full_analyze_detailed(&device, &arch, out.packed(), out.pr(), &sdc, 1)
            .unwrap_or_else(|e| panic!("{input} -> {output}: STA: {e}"));
        let path = &detailed.details.setup_paths[0];
        let start = &path.stages[0];
        assert_eq!(
            (path.launch_clock.as_deref(), start.cell_name.as_str()),
            (Some("clk"), format!("$io_{input}").as_str()),
            "{input} -> {output}: {path:#?}"
        );
        assert!(start.arrival_ps >= 8000, "{input}: {path:#?}");
        assert_eq!(
            path.endpoint_name,
            format!("$io_{output}/D_OUT_0"),
            "{input} -> {output}: {path:#?}"
        );
    }

    // With both paths constrained, cutting the bare `b[1]` leaves only b[4]'s.
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 20 -name clk [get_ports {a[0]}]\n\
         set_input_delay -clock clk 8 [get_ports {b[1]}]\n\
         set_input_delay -clock clk 8 [get_ports {b[4]}]\n\
         set_output_delay -clock clk 2 [get_ports {z[3]}]\n\
         set_output_delay -clock clk 2 [get_ports {z[0]}]\n\
         set_false_path -from {b[1]}\n",
    )
    .expect("parse SDC");
    let detailed = StaEngine::default()
        .full_analyze_detailed(&device, &arch, out.packed(), out.pr(), &sdc, 4)
        .unwrap_or_else(|e| panic!("false path from b[1]: STA: {e}"));
    let starts: Vec<_> = detailed
        .details
        .setup_paths
        .iter()
        .filter(|p| p.launch_clock.is_some())
        .map(|p| p.stages[0].cell_name.as_str())
        .collect();
    assert_eq!(starts, ["$io_b[4]"], "{:#?}", detailed.details.setup_paths);
}

/// SDC `get_nets {top.q[i]}` names the Q net of HDL bit `q[i]` of a register
/// declared `[4:1]`: cutting paths from `top.q[1]` leaves those to the IO
/// cells of q[2], q[3] and q[4].
#[test]
fn ice40_real_sdc_get_nets_names_hdl_register_bits() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48").expect("parse chipdb-5k");
    let arch = Ice40Arch::for_device(&device);
    let lib = ice40_tech_library();
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let sv = smoke_dir
        .join("port_ranges_reg.sv")
        .to_string_lossy()
        .into_owned();
    let nl = LutOpt::On
        .optimize(
            elaborate_sv_args(&[sv], &ice40_frontend_options())
                .expect("elaborate port_ranges_reg.sv"),
            &lib,
        )
        .expect("optimize port_ranges_reg.sv")
        .netlist;
    let pcf_txt = fs::read_to_string(smoke_dir.join("port_ranges_reg.pcf")).unwrap();
    let pcf = Ice40Pcf::parse(&pcf_txt).expect("parse port_ranges_reg.pcf");
    let packed = Ice40Packer {
        device: &device,
        pcf: &pcf,
    }
    .pack(&nl, &device)
    .expect("pack port_ranges_reg.sv");
    let out = place_route_and_refine(
        &device,
        &arch,
        packed,
        lib,
        &SdcConstraints::default(),
        Effort::Fast,
        1,
    )
    .expect("PnR port_ranges_reg.sv");
    let sdc = SdcConstraints::parse_subset(
        "create_clock -period 20 -name clk [get_ports clk]\n\
         set_output_delay -clock clk 2 [get_ports {q[1] q[2] q[3] q[4]}]\n\
         set_false_path -from [get_nets {top.q[1]}]\n",
    )
    .expect("parse SDC");
    let detailed = StaEngine::default()
        .full_analyze_detailed(&device, &arch, out.packed(), out.pr(), &sdc, 8)
        .unwrap_or_else(|e| panic!("STA: {e}"));
    let mut ends: Vec<_> = detailed
        .details
        .setup_paths
        .iter()
        .map(|p| p.endpoint_name.as_str())
        .filter(|e| e.starts_with("$io_q"))
        .collect();
    ends.sort_unstable();
    assert_eq!(
        ends,
        ["$io_q[2]/D_OUT_0", "$io_q[3]/D_OUT_0", "$io_q[4]/D_OUT_0"],
        "{:#?}",
        detailed.details.setup_paths
    );
}

#[test]
fn ice40_real_e2e_inv_and_counter12_verify_and_tools() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };

    let chipdb_txt = fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, "sg48").expect("parse chipdb-5k");
    let bit_db = Ice40BitDb::parse(&chipdb_txt).expect("parse Ice40BitDb");
    let arch = Ice40Arch::for_device(&device);
    // Fail on any timing arc the model does not cover.
    let arch = StrictTimingArch::new(&arch);
    let lib = ice40_tech_library();

    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let tmp_dir = std::env::temp_dir().join(format!("siloom_ice40_e2e_{}", std::process::id()));
    let _ = fs::create_dir_all(&tmp_dir);

    // 1. Checked-in inv_and.json -> PnR -> archcheck -> siloom-verify -> icebox_vlog + icetime.
    let inv_json = fs::read_to_string(smoke_dir.join("inv_and.json")).unwrap();
    let inv_pcf_txt = fs::read_to_string(smoke_dir.join("mch2022.pcf")).unwrap();
    let inv_nl = Netlist::from_yosys_json(&inv_json, None).unwrap();
    let inv_pcf = Ice40Pcf::parse(&inv_pcf_txt).unwrap();
    let packer = Ice40Packer {
        device: &device,
        pcf: &inv_pcf,
    };
    let packed = packer.pack(&inv_nl, &device).expect("pack inv_and");
    let outcome = place_route_and_refine(
        &device,
        &arch,
        packed,
        lib.clone(),
        &SdcConstraints::default(),
        Effort::Default,
        4,
    )
    .expect("PnR inv_and");
    archcheck(&device, &arch, outcome.packed(), outcome.pr()).expect("archcheck inv_and");
    assert!(
        outcome.internal_errors.is_empty(),
        "refinement caught internal errors: {:?}",
        outcome.internal_errors
    );

    let emitter = Ice40Emitter { device: &device };
    let asc = emitter
        .emit_config(&device, &outcome.legal)
        .expect("emit inv_and.asc");
    let verdict = verify_ice40_asc(&inv_nl, &asc, &bit_db, &inv_pcf_txt, "sg48", None);
    assert!(
        verdict.is_fully_verified(),
        "inv_and failed independent ASC verification: {verdict:?}"
    );
    // Independent external simulation cross-check via iverilog (breaks shared-semantics TCB).
    let parsed_asc = siloom_verify::AscFile::parse(&asc).expect("parse inv_and.asc");
    let parsed_pcf =
        siloom_verify::Ice40Pcf::parse(&inv_pcf_txt, &inv_nl.top_ports).expect("parse inv_and.pcf");
    let decoded = siloom_verify::decode_asc(
        &parsed_asc,
        &bit_db,
        &parsed_pcf,
        "sg48",
        &inv_nl.top_module,
    )
    .expect("decode inv_and.asc");
    match siloom_verify::cross_check_iverilog_combinational(
        &decoded.netlist,
        &["a", "b"],
        &["y"],
        |v| vec![!(v[0] && v[1])],
    ) {
        siloom_verify::ExternalOracleStatus::Verified => {}
        siloom_verify::ExternalOracleStatus::NotVerified(reason) => {
            skip_or_fail(
                require_real_db(),
                &format!("iverilog cross-check: {reason}"),
            );
        }
        siloom_verify::ExternalOracleStatus::Failed(msg) => {
            panic!("inv_and failed external iverilog cross-check: {msg}");
        }
    }

    let asc_path = tmp_dir.join("inv_and.asc");
    fs::write(&asc_path, &asc).unwrap();
    if tool_in_path("icebox_vlog") {
        let status = Command::new("icebox_vlog")
            .args([
                "-L",
                "-l",
                "-p",
                &smoke_dir.join("mch2022.pcf").to_string_lossy(),
                &asc_path.to_string_lossy(),
            ])
            .output()
            .expect("run icebox_vlog");
        assert!(
            status.status.success(),
            "icebox_vlog failed: {}",
            String::from_utf8_lossy(&status.stderr)
        );
    } else {
        skip_or_fail(require_real_db(), "icebox_vlog not in PATH");
    }
    if tool_in_path("icetime") {
        let status = Command::new("icetime")
            .args(["-tmd", "up5k", &asc_path.to_string_lossy()])
            .output()
            .expect("run icetime");
        assert!(
            status.status.success(),
            "icetime failed: {}",
            String::from_utf8_lossy(&status.stderr)
        );
    } else {
        skip_or_fail(require_real_db(), "icetime not in PATH");
    }

    // 2. Pure-Rust SV frontend -> iCE40 UP5K counter12.v -> PnR -> archcheck -> Full ASC verify!
    let c12_sv_opts = ice40_frontend_options();
    let c12_sv_raw = elaborate_sv_args(
        &[smoke_dir.join("counter12.v").to_string_lossy().into_owned()],
        &c12_sv_opts,
    )
    .expect("elaborate counter12.v for iCE40");
    let c12_sv_nl = LutOpt::On
        .optimize(c12_sv_raw, &lib)
        .expect("optimize counter12.v for iCE40")
        .netlist;
    let c12_pcf_txt = fs::read_to_string(smoke_dir.join("counter12.pcf")).unwrap();
    let c12_pcf = Ice40Pcf::parse(&c12_pcf_txt).unwrap();
    let c12_sdc =
        SdcConstraints::parse_subset(&fs::read_to_string(smoke_dir.join("counter12.sdc")).unwrap())
            .unwrap();
    let c12_sv_packed = Ice40Packer {
        device: &device,
        pcf: &c12_pcf,
    }
    .pack(&c12_sv_nl, &device)
    .expect("pack SV counter12");
    let c12_sv_out = place_route_and_refine(
        &device,
        &arch,
        c12_sv_packed,
        lib.clone(),
        &c12_sdc,
        Effort::Default,
        4,
    )
    .expect("PnR SV counter12");
    archcheck(&device, &arch, c12_sv_out.packed(), c12_sv_out.pr())
        .expect("archcheck SV counter12");
    assert!(
        c12_sv_out
            .report
            .clock_domains
            .values()
            .any(|d| d.endpoints > 0),
        "SV counter12 has no endpoints on the 12 MHz clock: {:?}",
        c12_sv_out.report.clock_domains
    );
    assert!(
        c12_sv_out.report.wns_ps >= 0,
        "SV counter12 failed 12 MHz timing: wns={}ps",
        c12_sv_out.report.wns_ps
    );
    assert!(
        c12_sv_out.internal_errors.is_empty(),
        "refinement caught internal errors: {:?}",
        c12_sv_out.internal_errors
    );
    let c12_sv_asc = emitter
        .emit_config(&device, &c12_sv_out.legal)
        .expect("emit SV counter12.asc");
    let c12_sv_verdict =
        verify_ice40_asc(&c12_sv_nl, &c12_sv_asc, &bit_db, &c12_pcf_txt, "sg48", None);
    assert!(
        c12_sv_verdict.is_fully_verified(),
        "SV counter12 failed independent ASC verification: {c12_sv_verdict:?}"
    );
    // Same check with the register map `siloom ice40 --verify` passes (the
    // counter's flops share LCs with its carry chain).
    let c12_bmap = ice40_boundary_map(&c12_sv_nl, c12_sv_out.packed(), c12_sv_out.pr(), &device);
    assert_eq!(c12_bmap.ref_flop_to_site.len(), 12, "{c12_bmap:?}");
    let c12_sv_verdict = verify_ice40_asc(
        &c12_sv_nl,
        &c12_sv_asc,
        &bit_db,
        &c12_pcf_txt,
        "sg48",
        Some(&c12_bmap),
    );
    assert!(
        c12_sv_verdict.is_fully_verified(),
        "SV counter12 failed ASC verification with boundary map: {c12_sv_verdict:?}"
    );

    // 3. If Yosys is available, also synthesize & verify counter12.v end-to-end on real UP5K!
    if tool_in_path("yosys") {
        let c12_json = tmp_dir.join("counter12.json");
        let yosys_out = Command::new("yosys")
            .args([
                "-q",
                "-p",
                &format!("synth_ice40 -json {}", c12_json.display()),
                &smoke_dir.join("counter12.v").to_string_lossy(),
            ])
            .output()
            .expect("run yosys on counter12.v");
        assert!(
            yosys_out.status.success(),
            "yosys synth_ice40 failed on counter12.v: {}",
            String::from_utf8_lossy(&yosys_out.stderr)
        );
        let c12_nl =
            Netlist::from_yosys_json(&fs::read_to_string(&c12_json).unwrap(), None).unwrap();
        let c12_pcf_txt = fs::read_to_string(smoke_dir.join("counter12.pcf")).unwrap();
        let c12_pcf = Ice40Pcf::parse(&c12_pcf_txt).unwrap();
        let c12_sdc = SdcConstraints::parse_subset(
            &fs::read_to_string(smoke_dir.join("counter12.sdc")).unwrap(),
        )
        .unwrap();
        let c12_packed = Ice40Packer {
            device: &device,
            pcf: &c12_pcf,
        }
        .pack(&c12_nl, &device)
        .expect("pack counter12");
        let c12_out = place_route_and_refine(
            &device,
            &arch,
            c12_packed,
            lib,
            &c12_sdc,
            Effort::Default,
            4,
        )
        .expect("PnR counter12");
        archcheck(&device, &arch, c12_out.packed(), c12_out.pr()).expect("archcheck counter12");
        assert!(
            c12_out
                .report
                .clock_domains
                .values()
                .any(|d| d.endpoints > 0),
            "counter12 has no endpoints on the 12 MHz clock: {:?}",
            c12_out.report.clock_domains
        );
        assert!(
            c12_out.report.wns_ps >= 0,
            "counter12 failed 12 MHz timing: wns={}ps",
            c12_out.report.wns_ps
        );
        assert!(
            c12_out.internal_errors.is_empty(),
            "refinement caught internal errors: {:?}",
            c12_out.internal_errors
        );
        let c12_asc = emitter
            .emit_config(&device, &c12_out.legal)
            .expect("emit counter12.asc");
        let c12_asc_path = tmp_dir.join("counter12.asc");
        fs::write(&c12_asc_path, &c12_asc).unwrap();
        if tool_in_path("icebox_vlog") {
            let status = Command::new("icebox_vlog")
                .args([
                    "-L",
                    "-l",
                    "-p",
                    &smoke_dir.join("counter12.pcf").to_string_lossy(),
                    &c12_asc_path.to_string_lossy(),
                ])
                .output()
                .expect("run icebox_vlog on counter12");
            assert!(status.status.success(), "icebox_vlog failed on counter12");
        }
    } else {
        skip_or_fail(
            require_real_db(),
            "yosys not in PATH (counter12 Yosys flow)",
        );
    }

    let _ = fs::remove_dir_all(&tmp_dir);
}

/// `siloom ice40 --verify` exits 0 and prints the verifier's OK before the
/// summary OK, so a failed verdict returns before the summary. `siloom verify
/// ice40` exits 1 when the PCF does not match the bitstream.
#[test]
fn ice40_cli_verify_runs_before_ok_and_fails_with_exit_1() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let smoke_dir = repo_root().join("benchmarks/ice40_smoke");
    let tmp_dir = std::env::temp_dir().join(format!("siloom_cli_verify_{}", std::process::id()));
    fs::create_dir_all(&tmp_dir).unwrap();
    let asc = tmp_dir.join("inv_and.asc");
    let siloom = |args: &[&Path]| {
        Command::new(env!("CARGO_BIN_EXE_siloom"))
            .args(args)
            .output()
            .expect("run siloom")
    };

    let pass = siloom(&[
        Path::new("ice40"),
        Path::new("--chipdb"),
        &chipdb_path,
        Path::new("--json"),
        &smoke_dir.join("inv_and.json"),
        Path::new("--pcf"),
        &smoke_dir.join("mch2022.pcf"),
        Path::new("--asc"),
        &asc,
        Path::new("--verify"),
    ]);
    let stdout = String::from_utf8_lossy(&pass.stdout);
    assert_eq!(
        pass.status.code(),
        Some(0),
        "{stdout}{}",
        String::from_utf8_lossy(&pass.stderr)
    );
    let verified = stdout.find("siloom verify ice40 OK").expect(&stdout);
    let summary = stdout.find("siloom ice40 OK").expect(&stdout);
    assert!(
        verified < summary,
        "OK printed before verification: {stdout}"
    );

    // The same bitstream checked against a pinout with `a` and `y` swapped.
    let pcf = fs::read_to_string(smoke_dir.join("mch2022.pcf")).unwrap();
    let swapped = pcf
        .replace("set_io a 6", "set_io a 10")
        .replace("set_io y 10", "set_io y 6");
    assert_ne!(swapped, pcf, "mch2022.pcf no longer pins a=6 y=10");
    let swapped_pcf = tmp_dir.join("swapped.pcf");
    fs::write(&swapped_pcf, swapped).unwrap();
    let fail = siloom(&[
        Path::new("verify"),
        Path::new("ice40"),
        Path::new("--chipdb"),
        &chipdb_path,
        Path::new("--json"),
        &smoke_dir.join("inv_and.json"),
        Path::new("--pcf"),
        &swapped_pcf,
        Path::new("--asc"),
        &asc,
    ]);
    let stderr = String::from_utf8_lossy(&fail.stderr);
    assert_eq!(fail.status.code(), Some(1), "{stderr}");
    assert!(
        stderr.contains("siloom verify ice40 NOT VERIFIED"),
        "{stderr}"
    );
    assert!(
        fail.stdout.is_empty(),
        "{}",
        String::from_utf8_lossy(&fail.stdout)
    );

    let _ = fs::remove_dir_all(&tmp_dir);
}

fn elaborate_for_gowin(device: &GowinDevice, sv_path: &Path) -> Netlist {
    let view: &dyn DeviceView = device;
    let opts = gowin_frontend_options(Some(view));
    let raw = elaborate_sv_args(&[sv_path.to_string_lossy().into_owned()], &opts)
        .expect("elaborate SV for Gowin");
    LutOpt::On
        .optimize(raw, &gowin_tech_library())
        .expect("optimize Gowin netlist")
        .netlist
}

/// `siloom gowin --board` checks each pin with its port's direction: output
/// `y` on Tang Nano 9K pin 18, which the BL702 drives, fails preflight, while
/// the checked-in CST passes.
#[test]
fn gowin_real_board_preflight_rejects_output_on_board_driven_pin() {
    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };
    let smoke_dir = repo_root().join("benchmarks/gowin_smoke");
    let tmp_dir = std::env::temp_dir().join(format!("siloom_gowin_board_{}", std::process::id()));
    let (db, sv, pnr_json) = (
        db_path.to_string_lossy(),
        smoke_dir.join("inv_and.v").to_string_lossy().into_owned(),
        tmp_dir.join("out.json").to_string_lossy().into_owned(),
    );
    let args = [
        "gowin",
        "--db",
        &db,
        "--sv",
        &sv,
        "--pnr-json",
        &pnr_json,
        "--board",
        "tangnano9k",
        "--cst",
    ];
    let cst = fs::read_to_string(smoke_dir.join("tangnano9k.cst")).unwrap();
    let (ok, stderr) = run_with_board(&args, &tmp_dir, &cst);
    assert!(ok, "checked-in tangnano9k.cst:\n{stderr}");

    let moved = cst.replacen("IO_LOC \"y\" 10;", "IO_LOC \"y\" 18;", 1);
    assert_ne!(moved, cst);
    let (ok, stderr) = run_with_board(&args, &tmp_dir, &moved);
    assert!(
        !ok && stderr.contains("[ERROR BoardDrivenContention] port `y` drives pin `18`"),
        "y on pin 18:\n{stderr}"
    );
    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn gowin_board_build_verifies_rtl_and_reuses_the_same_image() {
    let Some(db) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };
    let work = std::env::temp_dir().join(format!("siloom_board_cache_{}", std::process::id()));
    fs::create_dir(&work).unwrap();
    let run = |image: &str| {
        let output = Command::new(env!("CARGO_BIN_EXE_siloom"))
            .current_dir(repo_root().join("benchmarks/hw_selftest"))
            .env("APYCULA_DIR", db.parent().unwrap().canonicalize().unwrap())
            .env("XDG_CACHE_HOME", &work)
            .args([
                "gowin",
                "--board",
                "tang-nano-9k",
                "--sv",
                "tangnano9k_selftest.sv",
                "--cst",
                "tangnano9k_selftest.cst",
                "--sdc",
                "tangnano9k_selftest.sdc",
                "--verify",
                "--fs",
            ])
            .arg(work.join(image))
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let log = String::from_utf8(output.stdout).unwrap();
        assert!(
            log.contains("LUT optimization equivalence verified")
                && log.contains("siloom verify gowin OK"),
            "{log}"
        );
        log
    };
    assert!(run("cold.fs").contains("device=archive-rebuilt"));
    assert!(run("warm.fs").contains("device=archive-hit"));
    assert!(fs::read(work.join("cold.fs")).unwrap() == fs::read(work.join("warm.fs")).unwrap());
    fs::remove_dir_all(work).unwrap();
}

#[path = "support/gw1n_reference.rs"]
mod gw1n_reference;

#[test]
fn gowin_real_e2e_inv_and_verified_and_tangnano9k_selftest_bitstream() {
    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };

    let raw = fs::read(&db_path).expect("read GW1N-9C.msgpack.xz");
    let device = GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None)
        .expect("load GW1N-9C.msgpack.xz");
    let arch = GowinArch::from_device(&device);
    // Fail on any timing arc the model does not cover.
    let arch = StrictTimingArch::new(&arch);
    let lib = gowin_tech_library();

    // 1. inv_and.v -> SV frontend -> opt -> pack -> PnR -> archcheck -> emit -> full ROUTING verify!
    let smoke_dir = repo_root().join("benchmarks/gowin_smoke");
    let inv_nl = elaborate_for_gowin(&device, &smoke_dir.join("inv_and.v"));
    let inv_cst = GowinCst::parse(&fs::read_to_string(smoke_dir.join("tangnano9k.cst")).unwrap())
        .expect("parse tangnano9k.cst");
    let inv_packed = GowinPacker {
        device: &device,
        cst: &inv_cst,
    }
    .pack(&inv_nl, &device)
    .expect("pack gowin inv_and");
    let inv_out = place_route_and_refine(
        &device,
        &arch,
        inv_packed,
        lib.clone(),
        &SdcConstraints::default(),
        Effort::Default,
        4,
    )
    .expect("PnR gowin inv_and");
    archcheck(&device, &arch, inv_out.packed(), inv_out.pr()).expect("archcheck gowin inv_and");
    assert!(
        inv_out.internal_errors.is_empty(),
        "refinement caught internal errors: {:?}",
        inv_out.internal_errors
    );
    let inv_pnr_json = GowinEmitter { device: &device }
        .emit_config(&device, &inv_out.legal)
        .expect("emit gowin inv_and PNR JSON");
    let resolver = gowin_wire_resolver(&device, inv_out.pr());
    let verdict = verify_gowin_pnr_json(&inv_nl, &inv_pnr_json, None, Some(&resolver));
    assert!(
        verdict.is_fully_verified(),
        "gowin inv_and failed full ROUTING verification: {verdict:?}"
    );

    // 2. rPLL with `CLKFB` tied low: the packer drops the dedicated `CLKFB` pin from routing
    // and must leave a consistent netlist.
    let pll_nl = elaborate_for_gowin(&device, &smoke_dir.join("rpll_blink.sv"));
    let pll_cst = GowinCst::parse(&fs::read_to_string(smoke_dir.join("rpll_blink.cst")).unwrap())
        .expect("parse rpll_blink.cst");
    let pll_packed = GowinPacker {
        device: &device,
        cst: &pll_cst,
    }
    .pack(&pll_nl, &device)
    .expect("pack gowin rpll_blink");
    let pll_out = place_route_and_refine(
        &device,
        &GowinArch::from_device(&device),
        pll_packed,
        lib.clone(),
        &SdcConstraints::default(),
        Effort::Fast,
        1,
    )
    .expect("PnR rPLL");
    let pll_json = GowinEmitter { device: &device }
        .emit_config(&device, &pll_out.legal)
        .unwrap();

    let rom_nl = elaborate_for_gowin(&device, &smoke_dir.join("init_rom.sv"));
    let rom_cst = GowinCst::parse(
        &fs::read_to_string(repo_root().join("benchmarks/gowin_attosoc/tangnano9k.cst")).unwrap(),
    )
    .unwrap();
    let rom_packed = GowinPacker {
        device: &device,
        cst: &rom_cst,
    }
    .pack(&rom_nl, &device)
    .unwrap();
    let rom_out = place_route_and_refine(
        &device,
        &arch,
        rom_packed,
        lib.clone(),
        &SdcConstraints::default(),
        Effort::Default,
        1,
    )
    .expect("PnR initialized ROM");
    let rom_json = GowinEmitter { device: &device }
        .emit_config(&device, &rom_out.legal)
        .unwrap();
    assert!(rom_json.contains("INIT_RAM_3F"));

    // Tang Nano 9K UART + BSRAM hardware self-test.
    let hw_dir = repo_root().join("benchmarks/hw_selftest");
    let cst_txt = fs::read_to_string(hw_dir.join("tangnano9k_selftest.cst")).unwrap();
    let profile = BoardProfile::builtin("tangnano9k").expect("builtin tangnano9k profile");
    let mut st_nl = elaborate_for_gowin(&device, &hw_dir.join("tangnano9k_selftest.sv"));
    let preflight = preflight_gowin_cst(
        &profile,
        &cst_txt,
        Some(&st_nl.top_ports),
        &PreflightOptions::default(),
    );
    assert!(
        preflight.is_ok(),
        "tangnano9k_selftest.cst preflight failed: {:?}",
        preflight.errors
    );

    promote_global_clocks(&device, &mut st_nl).expect("promote global clocks");
    let st_cst = GowinCst::parse(&cst_txt).expect("parse tangnano9k_selftest.cst");
    let st_sdc = SdcConstraints::parse_subset(
        &fs::read_to_string(hw_dir.join("tangnano9k_selftest.sdc")).unwrap(),
    )
    .expect("parse tangnano9k_selftest.sdc");
    let st_packed = GowinPacker {
        device: &device,
        cst: &st_cst,
    }
    .pack(&st_nl, &device)
    .expect("pack tangnano9k_selftest");
    let st_out =
        place_route_and_refine(&device, &arch, st_packed, lib, &st_sdc, Effort::Default, 4)
            .expect("PnR tangnano9k_selftest");
    archcheck(&device, &arch, st_out.packed(), st_out.pr()).expect("archcheck tangnano9k_selftest");
    assert!(
        st_out.internal_errors.is_empty(),
        "refinement caught internal errors: {:?}",
        st_out.internal_errors
    );
    assert!(
        st_out.report.wns_ps >= 0,
        "tangnano9k_selftest failed 27 MHz timing: wns={}ps",
        st_out.report.wns_ps
    );
    let st_pnr_json = GowinEmitter { device: &device }
        .emit_config(&device, &st_out.legal)
        .expect("emit tangnano9k_selftest PNR JSON");
    // Full post-emit verification, with the block RAM checked as an opaque box.
    let st_resolver = gowin_wire_resolver(&device, st_out.pr());
    let st_verdict = verify_gowin_pnr_json(&st_nl, &st_pnr_json, None, Some(&st_resolver));
    assert!(
        st_verdict.is_fully_verified(),
        "tangnano9k_selftest failed full ROUTING verification: {st_verdict:?}"
    );

    if tool_in_path("gowin_pack") {
        let tmp_dir = std::env::temp_dir().join(format!("siloom_gowin_e2e_{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let cache = tmp_dir.join("test.gwfuses");
        let open = || {
            siloom_arch_gowin::GowinFuseDb::open_cached("GW1N-9C", &raw, cache.to_str()).unwrap()
        };
        let emit = |db: &siloom_arch_gowin::GowinFuseDb| {
            GowinEmitter { device: &device }
                .emit_fs(&device, &inv_out.legal, db)
                .unwrap()
        };
        let reference = emit(&open());
        let mut bytes = fs::read(&cache).unwrap();
        let middle = bytes.len() / 2;
        bytes[middle] ^= 1;
        fs::write(&cache, bytes).unwrap();
        assert!(reference == emit(&open()), "corrupt fuse cache not rebuilt");
        let fuses = open();
        assert!(reference == emit(&fuses), "cached fuse image changed");
        let mut frames = siloom_arch_gowin::FrameCache::default();
        for (name, legal, json) in [
            ("inv_and", &inv_out.legal, &inv_pnr_json),
            ("rpll_blink", &pll_out.legal, &pll_json),
            ("init_rom", &rom_out.legal, &rom_json),
            ("selftest", &st_out.legal, &st_pnr_json),
        ] {
            let pnr_path = tmp_dir.join(format!("{name}_pnr.json"));
            let fs_path = tmp_dir.join(format!("{name}.fs"));
            let native_path = tmp_dir.join(format!("{name}.native.fs"));
            let config = GowinEmitter { device: &device }
                .configure(&device, legal, &fuses)
                .unwrap();
            let native = config.fs().expect("native FS");
            assert!(
                config.fs_incremental(&mut frames).unwrap() == native,
                "{name}: incremental FS differs"
            );
            if name == "rpll_blink" {
                assert!(frames.reused() > 0, "no unchanged frame reused");
            }
            siloom_cli::targets::check_gowin_fs("GW1N-9C", &native, &config).unwrap();
            if name == "inv_and" {
                let mut damaged = native.as_bytes().to_vec();
                let index = damaged.len() / 2;
                damaged[index] ^= 1;
                assert!(
                    siloom_cli::targets::check_gowin_fs(
                        "GW1N-9C",
                        std::str::from_utf8(&damaged).unwrap(),
                        &config
                    )
                    .is_err()
                );
            }
            fs::write(&native_path, &native).unwrap();
            fs::write(&pnr_path, json).unwrap();
            let pack_out = Command::new("gowin_pack")
                .args([
                    "-d",
                    "GW1N-9C",
                    "-o",
                    &fs_path.to_string_lossy(),
                    &pnr_path.to_string_lossy(),
                ])
                .output()
                .expect("run gowin_pack");
            assert!(
                pack_out.status.success(),
                "gowin_pack failed: {}",
                String::from_utf8_lossy(&pack_out.stderr)
            );
            assert!(
                fs::metadata(&fs_path)
                    .map(|m| m.len() > 1024)
                    .unwrap_or(false),
                "gowin_pack produced empty bitstream"
            );
            if name != "selftest" {
                assert!(
                    fs::read(&fs_path).unwrap() == native.as_bytes(),
                    "{name}: FS mismatch"
                );
            } else {
                // The stock 0.36 tool lacks the OF->DI register input select.
                let expected =
                    gw1n_reference::corrected(&raw, json, &fs::read_to_string(&fs_path).unwrap());
                fs::write(tmp_dir.join("expected.fs"), &expected).unwrap();
                assert!(
                    native == expected,
                    "{name}: FS mismatch in {}",
                    tmp_dir.display()
                );
            }
        }
        let _ = fs::remove_dir_all(&tmp_dir);
    } else {
        skip_or_fail(
            require_real_db(),
            "gowin_pack not in PATH (Tang Nano 9K self-test bitstream check)",
        );
    }
}

#[test]
fn gowin_lw0_matches_vendor_enable_switches() {
    use siloom_arch_gowin::longwire::{EnableBank, LongWireView};
    use std::sync::Arc;

    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };
    if !tool_in_path("yosys") {
        skip_or_fail(require_real_db(), "yosys not in PATH");
        return;
    }
    let raw = fs::read(db_path).unwrap();
    let device: Arc<dyn siloom_arch_gowin::GowinDb> = Arc::new(
        GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None).unwrap(),
    );
    let dir = std::env::temp_dir().join(format!("siloom_lw0_{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let mut rtl = String::from(
        "module top(input clk, input d, input enable, output q);\nwire [256:0] x; wire ce; assign x[0]=d; assign q=x[256];\nDFF source (.CLK(clk),.D(enable),.Q(ce));\n",
    );
    let mut pins = String::from(
        "IO_LOC \"clk\" 52;\nIO_LOC \"q\" 10;\nIO_LOC \"d\" 3;\nIO_LOC \"enable\" 4;\nINS_LOC \"source\" R18C27[1][A];\n",
    );
    for i in 0..256 {
        let row = i / 16;
        let col = if row % 2 == 0 {
            10 + i % 16
        } else {
            25 - i % 16
        };
        let row = if row < 8 { 11 + row } else { 12 + row };
        rtl.push_str(&format!(
            "DFFE sink{i} (.CLK(clk),.CE(ce),.D(x[{i}]),.Q(x[{}]));\n",
            i + 1
        ));
        pins.push_str(&format!("INS_LOC \"sink{i}\" R{row}C{col}[0][A];\n"));
    }
    rtl.push_str("endmodule\n");
    fs::write(dir.join("top.v"), rtl).unwrap();
    let status = Command::new("yosys")
        .current_dir(&dir)
        .args(["-qp", "synth_gowin -top top -json top.json", "top.v"])
        .status()
        .unwrap();
    assert!(status.success());
    let mut nl =
        Netlist::from_yosys_json(&fs::read_to_string(dir.join("top.json")).unwrap(), None).unwrap();
    fs::remove_dir_all(dir).unwrap();
    promote_global_clocks(device.as_ref(), &mut nl).unwrap();
    let cst = GowinCst::parse(&pins).unwrap();
    let packed = GowinPacker {
        device: device.as_ref(),
        cst: &cst,
    }
    .pack(&nl, device.as_ref())
    .unwrap();
    let bank = EnableBank::fixed(device.as_ref(), &packed).expect("GW1N-9C enable bank");
    let view = LongWireView::new(device.clone(), &bank, bank.channels()[0]).unwrap();
    let arch = GowinArch::from_device(&view);
    let out = place_route_and_refine(
        &view,
        &arch,
        packed,
        gowin_tech_library(),
        &SdcConstraints::default(),
        Effort::Default,
        4,
    )
    .unwrap();
    assert!(view.used_by(&out.legal, &bank));
    let emitter = GowinEmitter { device: &view };
    let json = emitter.emit_config(&view, &out.legal).unwrap();
    let resolver = gowin_wire_resolver(&view, out.pr());
    let verdict = verify_gowin_pnr_json(&nl, &json, None, Some(&resolver));
    assert!(verdict.is_fully_verified(), "{verdict:?}");
    let fuses = siloom_arch_gowin::GowinFuseDb::open("GW1N-9C", &raw).unwrap();
    let config = emitter.configure(&view, &out.legal, &fuses).unwrap();
    // Independently decoded from Education 1.9.11.03, not from the
    // router graph: central selectors, quadrant gates, top/bottom taps,
    // row branches and CE0 at opposite corners of the sink rectangle.
    let logic = config.logic();
    for (r, c) in [
        (245, 1670),
        (245, 1677),
        (245, 1705),
        (245, 1698),
        (24, 1687),
        (704, 1687),
        (26, 472),
        (704, 459),
        (704, 463),
        (706, 472),
        (268, 485),
        (656, 1445),
        (246, 549),
        (247, 551),
        (634, 1449),
        (635, 1451),
    ] {
        assert!(logic[r][c], "missing LW0 fuse ({r},{c})");
    }
    assert!(!logic[23][1686] && !logic[703][1686]);
}

/// `INS_LOC` holds a chain in two tiles eight columns apart. Under a loose
/// clock the placer once pulled such cells together, and the flow then
/// rejected every placement because the cells had left their sites.
#[test]
fn gowin_placement_keeps_a_critical_chain_on_distant_fixed_sites() {
    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };
    if !tool_in_path("yosys") {
        skip_or_fail(require_real_db(), "yosys not in PATH");
        return;
    }
    let raw = fs::read(db_path).unwrap();
    let device =
        GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None).unwrap();
    let mut rtl = String::from(
        "module top(input clk, input d, output q);\nwire [6:0] x; wire s, r;\n\
         DFF source (.CLK(clk),.D(d),.Q(s));\nDFF launch (.CLK(clk),.D(s),.Q(x[0]));\n\
         DFF capture (.CLK(clk),.D(x[6]),.Q(r));\nDFF sink (.CLK(clk),.D(r),.Q(q));\n",
    );
    let mut pins = String::from(
        "IO_LOC \"clk\" 52;\nIO_LOC \"d\" 3;\nIO_LOC \"q\" 10;\nINS_LOC \"launch\" R11C10[0][A];\nINS_LOC \"capture\" R11C10[0][B];\n",
    );
    // Even stages sit in column 18. The last one shares a slot with `capture`.
    let sites = [
        "C18[0][A]",
        "C10[1][A]",
        "C18[0][B]",
        "C10[1][B]",
        "C18[1][A]",
        "C10[0][B]",
    ];
    for (i, site) in sites.into_iter().enumerate() {
        rtl.push_str(&format!(
            "LUT1 #(.INIT(2'b10)) stage{i} (.I0(x[{i}]),.F(x[{}]));\n",
            i + 1
        ));
        pins.push_str(&format!("INS_LOC \"stage{i}\" R11{site};\n"));
    }
    rtl.push_str("endmodule\n");
    let dir = std::env::temp_dir().join(format!("siloom_fixed_chain_{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join("top.v"), rtl).unwrap();
    let status = Command::new("yosys")
        .current_dir(&dir)
        .args(["-qp", "synth_gowin -top top -json top.json", "top.v"])
        .status()
        .unwrap();
    assert!(status.success());
    let json = fs::read_to_string(dir.join("top.json")).unwrap();
    fs::remove_dir_all(dir).unwrap();
    let mut nl = Netlist::from_yosys_json(&json, None).unwrap();
    promote_global_clocks(&device, &mut nl).unwrap();
    let cst = GowinCst::parse(&pins).unwrap();
    let packed = GowinPacker {
        device: &device,
        cst: &cst,
    }
    .pack(&nl, &device)
    .unwrap();
    let fixed = packed.fixed_bels.clone();
    let out = place_route_and_refine(
        &device,
        &GowinArch::from_device(&device),
        packed,
        gowin_tech_library(),
        &SdcConstraints::parse_subset("create_clock -period 37.037 [get_ports {clk}]\n").unwrap(),
        Effort::Default,
        4,
    )
    .unwrap();
    for (cell, bel) in fixed {
        assert_eq!(out.pr().cell_to_bel.get(&cell), Some(&bel));
    }
}

/// The `.slmar` archive backing must pack, place, route, and emit exactly what
/// the text backing does. Yosys `synth_gowin` maps PicoRV32 attosoc onto
/// `MUX2_LUT5..8` roots that feed DFFs, which pair through `OF -> DI` only when
/// [`GowinDb::has_of_to_di`] holds.
#[test]
fn gowin_real_archive_and_text_device_emit_identical_attosoc_pnr_json() {
    let Some(db_path) = find_apycula_db("GW1N-9C", "SILOOM_GOWIN_DB") else {
        skip_or_fail(require_real_db(), "GW1N-9C.msgpack.xz not found");
        return;
    };
    let Some(attosoc_dir) = find_attosoc_dir() else {
        skip_or_fail(
            require_real_db(),
            "PicoRV32 attosoc not found (set SILOOM_ATTOSOC_DIR or check out nextpnr next to the repo)",
        );
        return;
    };
    if !tool_in_path("yosys") {
        skip_or_fail(require_real_db(), "yosys not in PATH");
        return;
    }

    let tmp_dir = std::env::temp_dir().join(format!(
        "siloom_gowin_attosoc_archive_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).unwrap();
    fs::copy(
        attosoc_dir.join("firmware.hex"),
        tmp_dir.join("firmware.hex"),
    )
    .unwrap();
    let yosys_out = Command::new("yosys")
        .current_dir(&tmp_dir)
        .args([
            "-q",
            "-p",
            "synth_gowin -json attosoc.json -top attosoc",
            &attosoc_dir.join("attosoc.v").to_string_lossy(),
            &attosoc_dir.join("picorv32.v").to_string_lossy(),
        ])
        .output()
        .expect("run yosys on attosoc");
    assert!(
        yosys_out.status.success(),
        "yosys synth_gowin failed: {}",
        String::from_utf8_lossy(&yosys_out.stderr)
    );
    let nl = Netlist::from_yosys_json(
        &fs::read_to_string(tmp_dir.join("attosoc.json")).unwrap(),
        None,
    )
    .expect("parse attosoc.json");
    let _ = fs::remove_dir_all(&tmp_dir);

    let raw = fs::read(&db_path).expect("read GW1N-9C.msgpack.xz");
    let (family, part) = ("GW1N-9C", "GW1NR-LV9QN88PC6/I5");
    let text = GowinDevice::from_apycula_msgpack_xz(&raw, family, part, None)
        .expect("load GW1N-9C.msgpack.xz");
    let digest = apycula_archive_digest(&raw, family, part);
    let chip_bytes = ChipArchive::from_device_view(&text, &GowinArch::from_device(&text), digest)
        .to_bytes()
        .expect("serialize GW1N-9C ChipArchive");
    let names_bytes = GowinNamesArchive::from_device(&text, digest)
        .expect("build GowinNamesArchive")
        .to_bytes()
        .expect("serialize GowinNamesArchive");
    let archived = GowinArchivedDevice::new(
        LoadedArchive::from_bytes(&chip_bytes).expect("load GW1N-9C ChipArchive"),
        LoadedGowinNames::from_bytes(&names_bytes).expect("load GowinNamesArchive"),
    )
    .expect("build GowinArchivedDevice");
    assert!(text.has_of_to_di(), "GW1N-9C must expose OF0 -> DI0");
    assert_eq!(archived.has_of_to_di(), text.has_of_to_di());

    // Tang Nano 9K: 27 MHz oscillator, six onboard LEDs, two header pins.
    let mut cst_txt = String::from("IO_LOC \"clk\" 52;\nIO_PORT \"clk\" IO_TYPE=LVCMOS33;\n");
    for (i, (pin, io)) in [10, 11, 13, 14, 15, 16]
        .map(|p| (p, "LVCMOS18"))
        .into_iter()
        .chain([(25, "LVCMOS33"), (26, "LVCMOS33")])
        .enumerate()
    {
        cst_txt.push_str(&format!(
            "IO_LOC \"led[{i}]\" {pin};\nIO_PORT \"led[{i}]\" IO_TYPE={io};\n"
        ));
    }
    let cst = GowinCst::parse(&cst_txt).expect("parse attosoc CST");
    let pnr_json = |device: &dyn GowinDb, threads| {
        let arch = GowinArch::from_device(device);
        let packed = GowinPacker { device, cst: &cst }
            .pack(&nl, device)
            .expect("pack attosoc");
        let out = place_route_and_refine(
            device,
            &arch,
            packed,
            gowin_tech_library(),
            &SdcConstraints::default(),
            Effort::Default,
            threads,
        )
        .expect("PnR attosoc");
        let json = GowinEmitter { device }
            .emit_config(device, &out.legal)
            .expect("emit attosoc PNR JSON");
        (json, out.report)
    };
    let (text_json, timing) = pnr_json(&text, 4);
    // Use the real register file: both its data and the broadcast address
    // must be checked, even though its internal state is opaque.
    let verify = |json: &str| verify_gowin_pnr_json(&nl, json, None, None);
    let good = verify(&text_json);
    assert!(good.is_verified(), "{good:?}");
    let mut doc: serde_json::Value = serde_json::from_str(&text_json).unwrap();
    let module = doc["modules"].as_object().unwrap().values().next().unwrap();
    if let Some((name, _)) = module["cells"]
        .as_object()
        .unwrap()
        .iter()
        .find(|(_, c)| c["type"] == "RAM16SDP4")
    {
        let name = name.clone();
        let module = doc["modules"]
            .as_object_mut()
            .unwrap()
            .values_mut()
            .next()
            .unwrap();
        let cell = &mut module["cells"][&name];
        let init = cell["parameters"]["INIT_0"].as_str().unwrap();
        let flipped = format!("{:016b}", u16::from_str_radix(init, 2).unwrap() ^ 1);
        let mut bad_init = cell.clone();
        bad_init["parameters"]["INIT_0"] = flipped.into();
        let original = std::mem::replace(cell, bad_init);
        assert!(!verify(&doc.to_string()).is_verified());
        let module = doc["modules"]
            .as_object_mut()
            .unwrap()
            .values_mut()
            .next()
            .unwrap();
        let cell = &mut module["cells"][&name];
        *cell = original;
        cell["connections"]["RAD0_3"] = serde_json::json!(["0"]);
        assert!(!verify(&doc.to_string()).is_verified());
    }
    assert!(
        text_json.contains("\"MUX2_LUT5\""),
        "attosoc must map onto MUX2_LUT5 wide muxes"
    );
    for threads in [4, 1, 2, 8] {
        let (json, report) = pnr_json(&archived, threads);
        assert_eq!(
            timing, report,
            "GW1N-9C attosoc timing at {threads} threads"
        );
        assert!(
            text_json == json,
            "GW1N-9C attosoc JSON differs at {threads} threads"
        );
    }
}

#[test]
fn ice40_real_e2e_picorv32_attosoc_post_pnr_sim() {
    let Some(chipdb_8k) = find_ice40_chipdb("8k", "SILOOM_ICE40_CHIPDB_8K") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-8k.txt not found");
        return;
    };
    let Some(attosoc_dir) = find_attosoc_dir() else {
        skip_or_fail(
            require_real_db(),
            "PicoRV32 attosoc not found (set SILOOM_ATTOSOC_DIR or check out nextpnr next to the repo)",
        );
        return;
    };
    if let Some(tool) = ["yosys", "yosys-config", "icebox_vlog", "iverilog", "vvp"]
        .into_iter()
        .find(|t| !tool_in_path(t))
    {
        skip_or_fail(require_real_db(), &format!("{tool} not in PATH"));
        return;
    }

    let tmp_dir = std::env::temp_dir().join(format!("siloom_attosoc_e2e_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).unwrap();
    fs::copy(
        attosoc_dir.join("firmware.hex"),
        tmp_dir.join("firmware.hex"),
    )
    .unwrap();

    // 1. Synthesize PicoRV32 attosoc with Yosys in tmp_dir (so $readmemh finds firmware.hex).
    let yosys_out = Command::new("yosys")
        .current_dir(&tmp_dir)
        .args([
            "-q",
            "-p",
            "synth_ice40 -json attosoc.json -top attosoc",
            &attosoc_dir.join("attosoc.v").to_string_lossy(),
            &attosoc_dir.join("picorv32.v").to_string_lossy(),
        ])
        .output()
        .expect("run yosys on attosoc");
    assert!(
        yosys_out.status.success(),
        "yosys synth_ice40 failed: {}",
        String::from_utf8_lossy(&yosys_out.stderr)
    );

    // 2. Pack, place, route, archcheck, and emit HX8K `.asc` with Siloom.
    let chipdb_txt = fs::read_to_string(&chipdb_8k).expect("read chipdb-8k.txt");
    let device = Ice40Device::from_icestorm_chipdb_with_speed(
        &chipdb_txt,
        "ct256",
        siloom_arch_ice40::Ice40SpeedGrade::Hx,
    )
    .expect("parse chipdb-8k.txt");
    let bit_db = Ice40BitDb::parse(&chipdb_txt).expect("parse Ice40BitDb");
    let arch = Ice40Arch::for_device(&device);
    // Fail on any timing arc the model does not cover.
    let arch = StrictTimingArch::new(&arch);
    let nl = Netlist::from_yosys_json(
        &fs::read_to_string(tmp_dir.join("attosoc.json")).unwrap(),
        None,
    )
    .expect("parse attosoc.json");
    let pcf_txt = fs::read_to_string(attosoc_dir.join("attosoc.pcf")).unwrap();
    let pcf = Ice40Pcf::parse(&pcf_txt).unwrap();
    let packed = Ice40Packer {
        device: &device,
        pcf: &pcf,
    }
    .pack(&nl, &device)
    .expect("pack attosoc");
    let mut reference = None;
    for threads in [4, 1, 2, 8] {
        let outcome = place_route_and_refine(
            &device,
            &arch,
            packed.clone(),
            ice40_tech_library(),
            &SdcConstraints::default(),
            Effort::Default,
            threads,
        )
        .unwrap_or_else(|e| panic!("PnR attosoc ({threads} threads): {e}"));
        archcheck(&device, &arch, outcome.packed(), outcome.pr()).expect("archcheck attosoc");
        assert!(
            outcome.internal_errors.is_empty(),
            "refinement caught internal errors: {:?}",
            outcome.internal_errors
        );

        let asc = Ice40Emitter { device: &device }
            .emit_config(&device, &outcome.legal)
            .expect("emit attosoc.asc");
        if let Some((expected, timing)) = &reference {
            assert_eq!(timing, &outcome.report, "HX8K timing at {threads} threads");
            assert!(expected == &asc, "HX8K ASC differs at {threads} threads");
            // Identical configurations need only one SAT run and simulation.
            continue;
        }
        reference = Some((asc.clone(), outcome.report));
        let asc_path = tmp_dir.join(format!("attosoc_t{threads}.asc"));
        fs::write(&asc_path, &asc).unwrap();
        // Without a map, as `siloom verify ice40` runs: every flop and RAM
        // pairs by function (`instr_xor` and `instr_xori` are the hardest).
        let verdict = verify_ice40_asc(&nl, &asc, &bit_db, &pcf_txt, "ct256", None);
        assert!(verdict.is_fully_verified(), "attosoc: {verdict:?}");

        // 3. Decompile with icebox_vlog, simulate in iverilog/vvp, and diff against golden.txt.
        let vlog = Command::new("icebox_vlog")
            .args([
                "-L",
                "-l",
                "-p",
                &attosoc_dir.join("attosoc.pcf").to_string_lossy(),
                "-c",
                "-n",
                "attosoc",
                &asc_path.to_string_lossy(),
            ])
            .output()
            .expect("run icebox_vlog");
        assert!(vlog.status.success(), "icebox_vlog failed on attosoc");
        let pnr_v = tmp_dir.join(format!("attosoc_pnr_t{threads}.v"));
        fs::write(&pnr_v, &vlog.stdout).unwrap();

        let datdir_out = Command::new("yosys-config")
            .arg("--datdir")
            .output()
            .expect("run yosys-config --datdir");
        assert!(datdir_out.status.success());
        let cells_sim = PathBuf::from(String::from_utf8_lossy(&datdir_out.stdout).trim())
            .join("ice40/cells_sim.v");

        let tb_bin = tmp_dir.join(format!("attosoc_pnr_tb_t{threads}"));
        let iv = Command::new("iverilog")
            .args([
                "-DNO_ICE40_DEFAULT_ASSIGNMENTS",
                "-o",
                &tb_bin.to_string_lossy(),
                &pnr_v.to_string_lossy(),
                &attosoc_dir.join("attosoc_tb.v").to_string_lossy(),
                &cells_sim.to_string_lossy(),
            ])
            .output()
            .expect("run iverilog");
        assert!(
            iv.status.success(),
            "iverilog failed: {}",
            String::from_utf8_lossy(&iv.stderr)
        );

        let _ = fs::remove_file(tmp_dir.join("output.txt"));
        let sim = Command::new("vvp")
            .current_dir(&tmp_dir)
            .arg(&tb_bin)
            .output()
            .expect("run vvp");
        assert!(
            sim.status.success(),
            "vvp failed: {}",
            String::from_utf8_lossy(&sim.stderr)
        );

        let got = fs::read_to_string(tmp_dir.join("output.txt")).expect("read output.txt");
        let golden = fs::read_to_string(attosoc_dir.join("golden.txt")).expect("read golden.txt");
        assert_eq!(
            got, golden,
            "PicoRV32 attosoc post-PnR simulation ({threads} threads) diverged from golden.txt"
        );
    }

    let _ = fs::remove_dir_all(&tmp_dir);
}

fn require_ddr3_db() -> bool {
    env_flag("SILOOM_REQUIRE_DDR3_DB")
}

#[test]
fn gowin_gw5a25a_native_shift_register() {
    let Some(db) = find_apycula_db("GW5A-25A", "SILOOM_GOWIN_DB_GW5A25A") else {
        skip_or_fail(require_real_db(), "GW5A-25A database unavailable");
        return;
    };
    if !tool_in_path("gowin_pack") {
        skip_or_fail(require_real_db(), "gowin_pack unavailable");
        return;
    }
    let dir = std::env::temp_dir().join(format!("siloom_gw5_spi_{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join("shift.sv"), "module top(input clk, input d, output q); reg [7:0] s; always @(posedge clk) s <= {s[6:0],d}; assign q = s[7]; endmodule\n").unwrap();
    fs::write(
        dir.join("shift.cst"),
        "IO_LOC \"clk\" A1;\nIO_LOC \"d\" A10;\nIO_LOC \"q\" A11;\n",
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_siloom"))
        .current_dir(&dir)
        .args(["gowin", "--db"])
        .arg(db.canonicalize().unwrap())
        .args([
            "--part",
            "GW5A-LV25MG121NC1/I0",
            "--sv",
            "shift.sv",
            "--top",
            "top",
            "--cst",
            "shift.cst",
            "--fs",
            "native.fs",
            "--verify",
            "--pnr-json",
            "shift.json",
        ])
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let status = Command::new("gowin_pack")
        .current_dir(&dir)
        .args(["-d", "GW5A-25A", "-o", "reference.fs", "shift.json"])
        .status()
        .unwrap();
    assert!(status.success());
    let native = fs::read(dir.join("native.fs")).unwrap();
    assert!(
        native.len() > 1024 && native == fs::read(dir.join("reference.fs")).unwrap(),
        "GW5A image mismatch: {}",
        dir.display()
    );
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn gowin_gw5a25a_packs_only_what_the_blocks_can_do() {
    let Some(db) = find_apycula_db("GW5A-25A", "SILOOM_GOWIN_DB_GW5A25A") else {
        skip_or_fail(require_real_db(), "GW5A-25A database unavailable");
        return;
    };
    let raw = fs::read(&db).unwrap();
    let device =
        GowinDevice::from_apycula_msgpack_xz(&raw, "GW5A-25A", "GW5A-LV25MG121NC1/I0", None)
            .unwrap();
    let cst = GowinCst::parse("IO_LOC \"q\" A11;\n").unwrap();
    let packer = GowinPacker {
        device: &device,
        cst: &cst,
    };

    // An I/O block has flip-flops, but no latches.
    let in_io_block = |register: &str| {
        let mut nl = Netlist::new("top");
        let [clk, d, x, q] = ["clk", "d", "x", "q"].map(|name| nl.add_net(name));
        let cell = nl.add_cell("r", register);
        let pad = nl.add_cell("o", "OBUF");
        for (cell, port, dir, net) in [
            (cell, "CLK", PortDir::Input, clk),
            (cell, "D", PortDir::Input, d),
            (cell, "Q", PortDir::Output, x),
            (pad, "I", PortDir::Input, x),
            (pad, "O", PortDir::Output, q),
        ] {
            nl.connect(cell, port, dir, net).unwrap();
        }
        nl.cells[pad].attrs.insert("IOBFF".into(), "1".into());
        for (name, dir, net) in [
            ("clk", PortDir::Input, clk),
            ("d", PortDir::Input, d),
            ("q", PortDir::Output, q),
        ] {
            siloom_testkit::netlist::add_top_port(&mut nl, name, dir, &[net]);
        }
        let packed = packer.pack(&nl, &device).unwrap();
        let nl = &packed.netlist;
        nl.cells
            .iter()
            .any(|c| nl.cell_kind(c.id) == "IOLOGICO_EMPTY")
    };
    assert!(in_io_block("DFF"));
    assert!(!in_io_block("DL"));

    // `SOA` only reaches `SIA` of the next block.
    let mut nl = Netlist::new("top");
    let [from, to] = ["from", "to"].map(|name| nl.add_cell(name, "MULTALU27X18"));
    let net = nl.add_net("s");
    nl.connect(from, "SOA0", PortDir::Output, net).unwrap();
    nl.connect(to, "A0", PortDir::Input, net).unwrap();
    let packer = GowinPacker {
        device: &device,
        cst: &GowinCst::parse("").unwrap(),
    };
    let error = packer.pack(&nl, &device).map(|_| ()).unwrap_err();
    assert!(error.to_string().contains("SOA0"), "{error}");

    // No constant reaches a clock selector. An input that cannot be selected
    // stays open.
    let selector = |select: &str| {
        let mut nl = Netlist::new("top");
        let [clk, out] = ["clk", "out"].map(|name| nl.add_net(name));
        let cell = nl.add_cell("dcs", "DCS");
        nl.connect(cell, "CLKIN0", PortDir::Input, clk).unwrap();
        nl.connect(cell, "CLKSEL[1]", PortDir::Input, clk).unwrap();
        nl.connect(cell, "CLKOUT", PortDir::Output, out).unwrap();
        for pin in [
            "CLKIN1",
            "CLKIN2",
            "CLKIN3",
            "CLKSEL[0]",
            "CLKSEL[2]",
            "CLKSEL[3]",
        ] {
            if pin != select {
                let zero = siloom_ir::Signal::Const(siloom_ir::ConstBit::Zero);
                nl.connect_signal(cell, pin, PortDir::Input, zero).unwrap();
            }
        }
        packer.pack(&nl, &device).map(|_| ())
    };
    // `CLKSEL[1]` is driven, so `CLKIN1` must not be a constant.
    assert!(selector("CLKIN1").is_ok());
    let error = selector("").unwrap_err();
    assert!(error.to_string().contains("can select CLKIN1"), "{error}");

    // Fourteen blocks fit on each side of the middle. A longer chain starts
    // at the left and steps over the gap.
    let mut nl = Netlist::new("top");
    let blocks: Vec<_> = (0..16)
        .map(|i| nl.add_cell(format!("m{i}"), "MULTALU27X18"))
        .collect();
    for (i, pair) in blocks.windows(2).enumerate() {
        for bit in 0..48 {
            let net = nl.add_net(format!("c{i}_{bit}"));
            nl.connect(pair[0], &format!("CASO{bit}"), PortDir::Output, net)
                .unwrap();
            nl.connect(pair[1], &format!("CASI{bit}"), PortDir::Input, net)
                .unwrap();
        }
    }
    let packed = packer.pack(&nl, &device).unwrap();
    let start = device.bel_coord(packed.fixed_bels[&blocks[0]]).unwrap();
    let offsets: Vec<_> = packed.clusters[0].members.iter().map(|m| m.1).collect();
    assert_eq!(start.x, 1);
    assert_eq!(offsets[11..], [36, 39, 48, 51]);
}

#[test]
fn gowin_gw5a25a_native_pll_and_block_ram() {
    let Some(db) = find_apycula_db("GW5A-25A", "SILOOM_GOWIN_DB_GW5A25A") else {
        skip_or_fail(require_real_db(), "GW5A-25A database unavailable");
        return;
    };
    let raw = fs::read(&db).unwrap();
    let device =
        GowinDevice::from_apycula_msgpack_xz(&raw, "GW5A-25A", "GW5A-LV25MG121NC1/I0", None)
            .unwrap();
    let source = repo_root().join("benchmarks/gowin_smoke/gw5a_pll_rom.sv");
    let netlist = elaborate_for_gowin(&device, &source);
    let cst = GowinCst::parse("IO_LOC \"clk\" E2;\nIO_LOC \"q\" A11;\n").unwrap();
    let packer = GowinPacker {
        device: &device,
        cst: &cst,
    };
    let outcome = place_route_and_refine(
        &device,
        &GowinArch::from_device(&device),
        packer.pack(&netlist, &device).unwrap(),
        gowin_tech_library(),
        &SdcConstraints::default(),
        Effort::Fast,
        1,
    )
    .unwrap();
    let emitter = GowinEmitter { device: &device };
    let fuses = siloom_arch_gowin::GowinFuseDb::open("GW5A-25A", &raw).unwrap();
    let config = emitter.configure(&device, &outcome.legal, &fuses).unwrap();
    let native = config.fs().unwrap();
    assert_eq!(config.slots().len(), 1, "one PLL slot");
    assert!(!config.ram_columns().is_empty(), "no memory contents");

    let check = |image: &str| siloom_cli::targets::check_gowin_fs("GW5A-25A", image, &config);
    check(&native).unwrap();
    // Damage the PLL settings and the memory contents, which follow the logic.
    let lines: Vec<&str> = native.lines().collect();
    for record in ["01101011", "01001110"] {
        let at = lines.iter().rposition(|l| l.starts_with(record)).unwrap()
            + usize::from(record == "01001110");
        let mut damaged: Vec<String> = lines.iter().map(|&l| l.to_owned()).collect();
        let flipped = if &damaged[at][40..41] == "0" {
            "1"
        } else {
            "0"
        };
        damaged[at].replace_range(40..41, flipped);
        assert!(
            check(&(damaged.join("\n") + "\n")).is_err(),
            "damage in line {at} not found"
        );
    }

    if !tool_in_path("gowin_pack") {
        skip_or_fail(require_real_db(), "gowin_pack unavailable");
        return;
    }
    let dir = std::env::temp_dir().join(format!("siloom_gw5_pll_{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let json = emitter.emit_config(&device, &outcome.legal).unwrap();
    fs::write(dir.join("top.json"), json).unwrap();
    let status = Command::new("gowin_pack")
        .current_dir(&dir)
        .args(["-d", "GW5A-25A", "-o", "reference.fs", "top.json"])
        .status()
        .unwrap();
    assert!(status.success());
    assert!(
        native == fs::read_to_string(dir.join("reference.fs")).unwrap(),
        "GW5A PLL and memory image mismatch"
    );
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn gowin_real_e2e_gw2a18c_ddr3_phy_and_gowin_pack() {
    let Some(db_path) = find_apycula_db("GW2A-18C", "SILOOM_GOWIN_DB_2A18C") else {
        skip_or_fail(require_ddr3_db(), "GW2A-18C.msgpack.xz not found");
        return;
    };
    let raw = fs::read(&db_path).expect("read GW2A-18C.msgpack.xz");
    let device =
        GowinDevice::from_apycula_msgpack_xz(&raw, "GW2A-18C", "GW2A-LV18PG256C8/I7", None)
            .expect("load GW2A-18C.msgpack.xz");
    // Published PyPI Apycula <= 0.36 does not yet include DQS byte-lane metadata or DLL/DQS
    // fuse handlers; skip unless a DQS-capable DB is present or `SILOOM_REQUIRE_DDR3_DB=1`.
    if !device.has_dqs_metadata() {
        skip_or_fail(
            require_ddr3_db(),
            &format!("{} lacks DQS byte-lane metadata", db_path.display()),
        );
        return;
    }

    let tmp_dir =
        std::env::temp_dir().join(format!("siloom_gowin_ddr3_e2e_{}", std::process::id()));
    let _ = fs::create_dir_all(&tmp_dir);
    let sv_path = tmp_dir.join("ddr3_phy_smoke.sv");
    let sv = r#"
        module ddr3_phy_smoke (
            input  wire clk_in,
            input  wire rst,
            inout  wire ddr_dqs,
            inout  wire ddr_dq,
            output wire ddr_ck,
            output wire lock_out
        );
            wire fclk, pclk, pll_lock;
            rPLL #(
                .FCLKIN("27"),
                .IDIV_SEL(0),
                .FBDIV_SEL(7),
                .ODIV_SEL(4)
            ) u_pll (
                .CLKIN(clk_in),
                .CLKFB(1'b0),
                .RESET(rst),
                .RESET_P(1'b0),
                .FBDSEL(6'b0),
                .IDSEL(6'b0),
                .ODSEL(6'b0),
                .PSDA(4'b0),
                .DUTYDA(4'b0),
                .FDLY(4'b0),
                .CLKOUT(fclk),
                .CLKOUTD(pclk),
                .LOCK(pll_lock)
            );

            wire [7:0] dll_step;
            wire dll_lock;
            DLL u_dll (
                .CLKIN(pclk),
                .RESET(rst),
                .STEP(dll_step),
                .LOCK(dll_lock)
            );

            wire dqsr90, dqsw0, dqsw270;
            wire [2:0] wpoint, rpoint;
            DQS #(.DQS_MODE("X4")) u_dqs (
                .FCLK(fclk),
                .PCLK(pclk),
                .DQSIN(ddr_dqs),
                .RESET(rst),
                .DLLSTEP(dll_step),
                .DQSR90(dqsr90),
                .DQSW0(dqsw0),
                .DQSW270(dqsw270),
                .WPOINT(wpoint),
                .RPOINT(rpoint)
            );

            wire dqs_o, dqs_oe;
            OSER8_MEM #(.TCLK_SOURCE("DQSW0")) u_oser_dqs (
                .D0(1'b0), .D1(1'b1), .D2(1'b0), .D3(1'b1),
                .D4(1'b0), .D5(1'b1), .D6(1'b0), .D7(1'b1),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .FCLK(fclk), .PCLK(pclk), .TCLK(dqsw0), .RESET(rst),
                .Q0(dqs_o), .Q1(dqs_oe)
            );
            assign ddr_dqs = dqs_oe ? 1'bz : dqs_o;

            wire dq_o, dq_oe;
            wire dq_r0, dq_r1, dq_r2, dq_r3, dq_r4, dq_r5, dq_r6, dq_r7;
            OSER8_MEM #(.TCLK_SOURCE("DQSW270")) u_oser_dq (
                .D0(dq_r0), .D1(dq_r1), .D2(dq_r2), .D3(dq_r3),
                .D4(dq_r4), .D5(dq_r5), .D6(dq_r6), .D7(dq_r7),
                .TX0(1'b0), .TX1(1'b0), .TX2(1'b0), .TX3(1'b0),
                .FCLK(fclk), .PCLK(pclk), .TCLK(dqsw270), .RESET(rst),
                .Q0(dq_o), .Q1(dq_oe)
            );
            assign ddr_dq = dq_oe ? 1'bz : dq_o;

            IDES8_MEM u_ides_dq (
                .D(ddr_dq),
                .ICLK(dqsr90),
                .FCLK(fclk),
                .PCLK(pclk),
                .WADDR(wpoint),
                .RADDR(rpoint),
                .RESET(rst),
                .Q0(dq_r0), .Q1(dq_r1), .Q2(dq_r2), .Q3(dq_r3),
                .Q4(dq_r4), .Q5(dq_r5), .Q6(dq_r6), .Q7(dq_r7)
            );

            wire ck_o;
            OSER8 u_oser_ck (
                .D0(1'b0), .D1(1'b1), .D2(1'b0), .D3(1'b1),
                .D4(1'b0), .D5(1'b1), .D6(1'b0), .D7(1'b1),
                .FCLK(fclk), .PCLK(pclk), .RESET(rst),
                .Q0(ck_o)
            );
            assign ddr_ck = ck_o;
            assign lock_out = pll_lock & dll_lock;
        endmodule
    "#;
    fs::write(&sv_path, sv).unwrap();

    let cst = GowinCst::parse(
        r#"
        IO_LOC "clk_in" B14;
        IO_LOC "rst" A4;
        IO_LOC "lock_out" A3;
        IO_LOC "ddr_dqs" R3,T2;
        IO_PORT "ddr_dqs" IO_TYPE=SSTL15D;
        IO_LOC "ddr_dq" P5;
        IO_PORT "ddr_dq" IO_TYPE=SSTL15;
        IO_LOC "ddr_ck" R4,T3;
        IO_PORT "ddr_ck" IO_TYPE=SSTL15D;
        INS_LOC "u_pll" PLL_R[0];
        "#,
    )
    .expect("parse GW2A-18C DDR3 CST");

    let arch = GowinArch::default();
    // Fail on any timing arc the model does not cover.
    let arch = StrictTimingArch::new(&arch);
    let lib = gowin_tech_library();
    let opts = FrontendOptions {
        top: Some("ddr3_phy_smoke".into()),
        ..gowin_frontend_options(Some(&device as &dyn DeviceView))
    };
    let raw_nl = elaborate_sv_args(&[sv_path.to_string_lossy().into_owned()], &opts)
        .expect("elaborate ddr3_phy_smoke.sv");
    let nl = LutOpt::On
        .optimize(raw_nl, &lib)
        .expect("optimize ddr3_phy_smoke.sv")
        .netlist;

    let packed = GowinPacker {
        device: &device,
        cst: &cst,
    }
    .pack(&nl, &device)
    .expect("pack ddr3_phy_smoke on GW2A-18C");

    // Verify DLL was automatically locked to bottom-right corner (55, 54) matching lane 7 DQS (46, 54).
    let dll_id = packed
        .netlist
        .cells_of_kind("DLL")
        .next()
        .expect("DLL cell")
        .id;
    let dll_bel = packed
        .fixed_bels
        .get(&dll_id)
        .copied()
        .expect("u_dll must be locked to matching corner BEL");
    assert_eq!(
        device.bel_coord(dll_bel),
        Some(siloom_physdb::TileCoord { x: 55, y: 54 }),
        "u_dll must lock to bottom-right corner X55Y54 for lane 7"
    );

    let sdc =
        SdcConstraints::parse_subset("create_clock -name clk_in -period 37.0 [get_ports clk_in]\n")
            .expect("parse sdc");
    let out = place_route_and_refine(&device, &arch, packed, lib, &sdc, Effort::Fast, 2)
        .expect("PnR ddr3_phy_smoke on GW2A-18C");
    archcheck(&device, &arch, out.packed(), out.pr()).expect("archcheck ddr3_phy_smoke");
    assert!(
        out.internal_errors.is_empty(),
        "refinement caught internal errors: {:?}",
        out.internal_errors
    );

    let pnr_json = GowinEmitter { device: &device }
        .emit_config(&device, &out.legal)
        .expect("emit ddr3_phy_smoke PNR JSON");
    // gowin_pack sets TRI_MUX=TMDDR only when an OSER8_MEM keeps its Q1 connection;
    // without it the DQ/DQS pads never tristate and gowin_pack still succeeds.
    let pnr: serde_json::Value = serde_json::from_str(&pnr_json).expect("parse PNR JSON");
    for oser in ["ddr3_phy_smoke.u_oser_dq", "ddr3_phy_smoke.u_oser_dqs"] {
        let q1 = &pnr["modules"]["ddr3_phy_smoke"]["cells"][oser]["connections"]["Q1"];
        assert!(
            q1.as_array().is_some_and(|b| !b.is_empty()),
            "{oser} lost its Q1 connection: {q1}"
        );
    }

    if tool_in_path("gowin_pack") {
        let pnr_path = tmp_dir.join("ddr3_pnr.json");
        let fs_path = tmp_dir.join("ddr3.fs");
        fs::write(&pnr_path, &pnr_json).unwrap();
        let pack_out = Command::new("gowin_pack")
            .args([
                "-d",
                "GW2A-18C",
                "-o",
                &fs_path.to_string_lossy(),
                &pnr_path.to_string_lossy(),
            ])
            .output()
            .expect("run gowin_pack");
        assert!(
            pack_out.status.success(),
            "gowin_pack -d GW2A-18C failed:\nstdout: {}\nstderr: {}",
            String::from_utf8_lossy(&pack_out.stdout),
            String::from_utf8_lossy(&pack_out.stderr)
        );
        assert!(
            fs::metadata(&fs_path)
                .map(|m| m.len() > 1024)
                .unwrap_or(false),
            "gowin_pack produced empty GW2A-18C bitstream"
        );
        let db = siloom_arch_gowin::GowinFuseDb::open("GW2A-18C", &raw).unwrap();
        let config = GowinEmitter { device: &device }
            .configure(&device, &out.legal, &db)
            .unwrap();
        let native = config.fs().expect("native DDR3 frames");
        siloom_cli::targets::check_gowin_fs("GW2A-18C", &native, &config).unwrap();
        assert!(
            fs::read(&fs_path).unwrap() == native.as_bytes(),
            "GW2A-18C DDR3 image differs from gowin_pack"
        );

        // Exercise the wide SDP byte enables and a real Primer 20K LED on DONE.
        let wide_sv = tmp_dir.join("wide.sv");
        fs::write(
            &wide_sv,
            r#"
            module top(input clk, input d, output q);
                reg [9:0] addr;
                reg [15:0] mem [0:1023];
                reg [15:0] word;
                always @(posedge clk) begin
                    addr <= addr + 1'b1;
                    mem[addr] <= {addr, {6{d}}};
                    word <= mem[addr ^ 10'h155];
                end
                assign q = ^word;
            endmodule
        "#,
        )
        .unwrap();
        let wide = elaborate_for_gowin(&device, &wide_sv);
        let pins =
            GowinCst::parse("IO_LOC \"clk\" H11;\nIO_LOC \"d\" T13;\nIO_LOC \"q\" C13;\n").unwrap();
        let packed = GowinPacker {
            device: &device,
            cst: &pins,
        }
        .pack(&wide, &device)
        .unwrap();
        let wide_out = place_route_and_refine(
            &device,
            &GowinArch::from_device(&device),
            packed,
            gowin_tech_library(),
            &SdcConstraints::default(),
            Effort::Fast,
            1,
        )
        .unwrap();
        let emitter = GowinEmitter { device: &device };
        let sdp = wide_out
            .packed()
            .netlist
            .cells_of_kind("SDP")
            .next()
            .expect("wide RAM was not inferred");
        assert_eq!(
            siloom_ir::param::parse_int(&sdp.params["BIT_WIDTH_0"]),
            Some(16)
        );
        let failure = emitter.emit_fs(&device, &wide_out.legal, &db).unwrap_err();
        assert!(
            failure.to_string().contains("--config-gpio done"),
            "{failure}"
        );
        let wide_json = emitter.emit_config(&device, &wide_out.legal).unwrap();
        fs::write(&pnr_path, wide_json).unwrap();
        let wide_fs = emitter
            .configure_with_gpio(&device, &wide_out.legal, &db, &[ConfigPin::Done])
            .unwrap()
            .fs()
            .unwrap();
        assert!(
            Command::new("gowin_pack")
                .args(["-d", "GW2A-18C", "--done_as_gpio", "-o"])
                .arg(&fs_path)
                .arg(&pnr_path)
                .status()
                .unwrap()
                .success()
        );
        assert!(
            wide_fs.as_bytes() == fs::read(&fs_path).unwrap(),
            "wide SDP configuration differs from gowin_pack"
        );
        fs::write(&pnr_path, &pnr_json).unwrap();

        // The Primer 20K NORbert build reuses these four configuration pins.
        // Check each option separately so swapped fuse assignments cannot pass.
        use siloom_arch_gowin::ConfigPin;
        for (pin, flag) in [
            (ConfigPin::Mspi, "--mspi_as_gpio"),
            (ConfigPin::Sspi, "--sspi_as_gpio"),
            (ConfigPin::Done, "--done_as_gpio"),
            (ConfigPin::Ready, "--ready_as_gpio"),
        ] {
            let expected = Command::new("gowin_pack")
                .args(["-d", "GW2A-18C", flag, "-o"])
                .arg(&fs_path)
                .arg(&pnr_path)
                .output()
                .unwrap();
            assert!(
                expected.status.success(),
                "{flag}: {}",
                String::from_utf8_lossy(&expected.stderr)
            );
            let selected = GowinEmitter { device: &device }
                .configure_with_gpio(&device, &out.legal, &db, &[pin])
                .unwrap()
                .fs()
                .unwrap();
            assert!(selected != native, "{flag} did not change the image");
            assert!(
                selected.as_bytes() == fs::read(&fs_path).unwrap(),
                "{flag} differs from gowin_pack"
            );
        }
    } else {
        skip_or_fail(
            require_ddr3_db() || require_real_db(),
            "gowin_pack not in PATH (GW2A-18C DDR3 bitstream check)",
        );
    }
    let _ = fs::remove_dir_all(&tmp_dir);
}
