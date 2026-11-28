use siloom_arch_gowin::{GowinArch, GowinCst, GowinDevice, GowinEmitter, GowinPacker};
use siloom_arch_ice40::{Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, MockPacker, Packer};
use siloom_physdb::{ChipDb, MockArch, archcheck};
use siloom_place::{BaselinePlacer, Placer};
use siloom_route::{PathFinderRouter, Router};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};
use std::fs;
use std::time::Instant;

fn build_demo_netlist() -> Result<Netlist, Box<dyn std::error::Error>> {
    let mut nl = Netlist::new("demo_pipe");
    let n_in = nl.add_net("in_q");
    let n_mid = nl.add_net("lut_mid");
    let n_out = nl.add_net("lut_out");

    let dff_in = nl.add_cell("u_dff_in", "DFF");
    let lut0 = nl.add_cell("u_lut0", "LUT4");
    let lut1 = nl.add_cell("u_lut1", "LUT4");
    let dff_out = nl.add_cell("u_dff_out", "DFF");

    nl.connect(dff_in, "Q", PortDir::Output, n_in)?;
    nl.connect(lut0, "I0", PortDir::Input, n_in)?;
    nl.connect(lut0, "F", PortDir::Output, n_mid)?;
    nl.connect(lut1, "I0", PortDir::Input, n_mid)?;
    nl.connect(lut1, "F", PortDir::Output, n_out)?;
    nl.connect(dff_out, "D", PortDir::Input, n_out)?;
    Ok(nl)
}

fn run_mock() -> Result<(), Box<dyn std::error::Error>> {
    let db = ChipDb::mock_grid(6, 6);
    let arch = MockArch;
    let raw = build_demo_netlist()?;
    let packed = MockPacker.pack(&raw, &db)?;
    let state = BaselinePlacer.place(&db, &arch, &packed, 1)?;
    let mut pr = state.to_placed_routed();
    PathFinderRouter::default().route(&db, &arch, &packed, &mut pr)?;
    archcheck(&db, &arch, &packed, &pr)?;

    let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk")?;
    let mut sta = StaEngine::default();
    let report = sta.full_analyze(&db, &arch, &packed, &pr, &sdc)?;

    println!(
        "siloom mock flow OK: cells={} nets={} hpwl={} wns={}ps fmax={}MHz",
        packed.netlist.cells.len(),
        packed.netlist.nets.len(),
        state.hpwl(&db, &packed.netlist),
        report.wns_ps,
        report.fmax_mhz
    );
    Ok(())
}

fn run_ice40(args: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    let mut chipdb_path = None;
    let mut json_path = None;
    let mut pcf_path = None;
    let mut sdc_path = None;
    let mut asc_path = None;
    let mut package = "sg48".to_owned();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--chipdb" => {
                i += 1;
                chipdb_path = args.get(i).cloned();
            }
            "--json" => {
                i += 1;
                json_path = args.get(i).cloned();
            }
            "--pcf" => {
                i += 1;
                pcf_path = args.get(i).cloned();
            }
            "--sdc" => {
                i += 1;
                sdc_path = args.get(i).cloned();
            }
            "--asc" => {
                i += 1;
                asc_path = args.get(i).cloned();
            }
            "--package" => {
                i += 1;
                if let Some(p) = args.get(i) {
                    package = p.clone();
                }
            }
            other => return Err(format!("unknown ice40 option `{other}`").into()),
        }
        i += 1;
    }

    let chipdb_path = chipdb_path.ok_or("missing --chipdb <path>")?;
    let json_path = json_path.ok_or("missing --json <path>")?;
    let pcf_path = pcf_path.ok_or("missing --pcf <path>")?;
    let asc_path = asc_path.ok_or("missing --asc <path>")?;

    let t0 = Instant::now();
    let chipdb_txt = fs::read_to_string(&chipdb_path)?;
    let device = Ice40Device::from_icestorm_chipdb(&chipdb_txt, &package)?;
    let t_db = t0.elapsed();

    let json_txt = fs::read_to_string(&json_path)?;
    let netlist = Netlist::from_yosys_json(&json_txt, None)?;
    let pcf = Ice40Pcf::parse(&fs::read_to_string(&pcf_path)?)?;
    let sdc = match sdc_path {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    };

    let arch = Ice40Arch;
    let packer = Ice40Packer {
        device: &device,
        pcf: &pcf,
    };
    let packed = packer.pack(&netlist, &device)?;
    let state = BaselinePlacer.place(&device, &arch, &packed, 1)?;
    let mut pr = state.to_placed_routed();
    PathFinderRouter::default().route(&device, &arch, &packed, &mut pr)?;
    archcheck(&device, &arch, &packed, &pr)?;

    let mut sta = StaEngine::default();
    let report = sta.full_analyze(&device, &arch, &packed, &pr, &sdc)?;

    let emitter = Ice40Emitter { device: &device };
    let asc = emitter.emit_config(&device, &packed, &pr)?;
    fs::write(&asc_path, asc)?;

    println!(
        "siloom ice40 OK: part={} pkg={} cells={} nets={} pips={} hpwl={} wns={}ps fmax={}MHz unconstrained={} unmatched_clocks={:?} db_load={}ms total={}ms",
        device.meta.part,
        device.meta.package,
        packed.netlist.cells.len(),
        packed.netlist.nets.len(),
        pr.net_pips.values().map(Vec::len).sum::<usize>(),
        state.hpwl(&device, &packed.netlist),
        report.wns_ps,
        report.fmax_mhz,
        report.unconstrained_endpoints,
        report.unmatched_clocks,
        t_db.as_millis(),
        t0.elapsed().as_millis()
    );
    Ok(())
}

fn run_gowin(args: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    let mut db_path = None;
    let mut json_path = None;
    let mut cst_path = None;
    let mut pnr_json_path = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--db" => {
                i += 1;
                db_path = args.get(i).cloned();
            }
            "--json" => {
                i += 1;
                json_path = args.get(i).cloned();
            }
            "--cst" => {
                i += 1;
                cst_path = args.get(i).cloned();
            }
            "--pnr-json" => {
                i += 1;
                pnr_json_path = args.get(i).cloned();
            }
            other => return Err(format!("unknown gowin option `{other}`").into()),
        }
        i += 1;
    }

    let db_path = db_path.ok_or("missing --db <path>")?;
    let json_path = json_path.ok_or("missing --json <path>")?;
    let cst_path = cst_path.ok_or("missing --cst <path>")?;
    let pnr_json_path = pnr_json_path.ok_or("missing --pnr-json <path>")?;

    let t0 = Instant::now();
    let device = GowinDevice::from_gwdb(&fs::read_to_string(&db_path)?)?;
    let t_db = t0.elapsed();

    let netlist = Netlist::from_yosys_json(&fs::read_to_string(&json_path)?, None)?;
    let cst = GowinCst::parse(&fs::read_to_string(&cst_path)?)?;

    let arch = GowinArch;
    let packer = GowinPacker {
        device: &device,
        cst: &cst,
    };
    let packed = packer.pack(&netlist, &device)?;
    let state = BaselinePlacer.place(&device, &arch, &packed, 1)?;
    let mut pr = state.to_placed_routed();
    PathFinderRouter::default().route(&device, &arch, &packed, &mut pr)?;
    archcheck(&device, &arch, &packed, &pr)?;

    let sdc = SdcConstraints::default();
    let mut sta = StaEngine::default();
    let report = sta.full_analyze(&device, &arch, &packed, &pr, &sdc)?;

    let emitter = GowinEmitter { device: &device };
    let out_json = emitter.emit_config(&device, &packed, &pr)?;
    fs::write(&pnr_json_path, out_json)?;

    println!(
        "siloom gowin OK: part={} pkg={} cells={} nets={} pips={} hpwl={} unconstrained={} db_load={}ms total={}ms",
        device.meta.part,
        device.meta.package,
        packed.netlist.cells.len(),
        packed.netlist.nets.len(),
        pr.net_pips.values().map(Vec::len).sum::<usize>(),
        state.hpwl(&device, &packed.netlist),
        report.unconstrained_endpoints,
        t_db.as_millis(),
        t0.elapsed().as_millis()
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None | Some("mock") => run_mock(),
        Some("ice40") => run_ice40(&args[1..]),
        Some("gowin") => run_gowin(&args[1..]),
        Some(other) => {
            Err(format!("unknown subcommand `{other}` (expected `mock`, `ice40`, or `gowin`)").into())
        }
    }
}
