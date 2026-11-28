use siloom_arch_gowin::{
    GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinEmitter,
    GowinNamesArchive, GowinPacker, gowin_tech_library,
};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Emitter, Ice40Packer, Ice40Pcf, ice40_tech_library,
};
use siloom_archive::{ChipArchive, LoadedArchive, fnv1a_bytes};
use siloom_ir::{Netlist, PortDir};
use siloom_pack::{BitstreamEmitter, MockPacker, Packer};
use siloom_physdb::{Arch, ChipDb, DeviceView, MockArch, PackedDesign, PlacedRouted, archcheck};
use siloom_place::{AnalyticalPlacer, BaselinePlacer, Placer};
use siloom_route::{ParallelPathFinderRouter, PathFinderRouter, Router};
use siloom_sta::{SdcConstraints, StaEngine, TimingEngine, TimingReport};
use siloom_synth::{
    AigLutMapper, ConeEquivOracle, EquivalenceOracle, EquivalenceResult, LogicPass,
    PhysicalLutRemapper, PhysicalPinSwapper, TechLibrary,
};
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

type CliResult<T> = Result<T, Box<dyn std::error::Error>>;

/// Maximum number of STA-driven reroute refinement passes.
const TIMING_REFINE_PASSES: usize = 2;

fn total_pips(pr: &PlacedRouted) -> usize {
    pr.net_pips.values().map(Vec::len).sum()
}

/// Whether `new` is at least as good as `old`: neither exact reg-to-reg period
/// nor setup WNS may regress.
fn timing_not_worse(new: &TimingReport, old: &TimingReport) -> bool {
    new.worst_reg_period_ps <= old.worst_reg_period_ps && new.wns_ps >= old.wns_ps
}

/// Whether a closed-loop timing-driven re-placement candidate strictly beats
/// the current best: never regresses on exact reg-to-reg period or WNS, and
/// strictly improves timing or (on equal timing) lowers PIP count / HPWL.
fn td_candidate_better(
    cand_report: &TimingReport,
    cand_pips: usize,
    cand_hpwl: u64,
    best_report: &TimingReport,
    best_pips: usize,
    best_hpwl: u64,
) -> bool {
    timing_not_worse(cand_report, best_report)
        && (
            std::cmp::Reverse(cand_report.worst_reg_period_ps),
            cand_report.wns_ps,
            std::cmp::Reverse(cand_pips),
            std::cmp::Reverse(cand_hpwl),
        ) > (
            std::cmp::Reverse(best_report.worst_reg_period_ps),
            best_report.wns_ps,
            std::cmp::Reverse(best_pips),
            std::cmp::Reverse(best_hpwl),
        )
}

/// Timing-driven reroute refinement: reroute with the STA's per-net and
/// per-sink criticality, keeping each legal result only if reg-to-reg Fmax /
/// WNS does not regress. Returns the final report and the accepted pass count.
#[allow(clippy::too_many_arguments)]
fn timing_driven_refine(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    pr: &mut PlacedRouted,
    sta: &mut StaEngine,
    sdc: &SdcConstraints,
    mut report: TimingReport,
    max_passes: usize,
) -> CliResult<(TimingReport, usize)> {
    let router = ParallelPathFinderRouter::default();
    let mut accepted = 0;
    for _ in 0..max_passes {
        if report.reg_to_reg_fmax_mhz == 0 || report.net_criticality.is_empty() {
            break;
        }
        let mut cand = pr.clone();
        let routed = router.route_with_sink_criticality(
            view,
            arch,
            packed,
            &mut cand,
            &report.net_criticality,
            &report.sink_criticality,
        );
        if routed.is_err() || archcheck(view, arch, packed, &cand).is_err() {
            break;
        }
        let cand_report = sta.full_analyze(view, arch, packed, &cand, sdc)?;
        if !timing_not_worse(&cand_report, &report) {
            break;
        }
        let unchanged = cand.net_pips == pr.net_pips;
        *pr = cand;
        report = cand_report;
        accepted += 1;
        if unchanged {
            break;
        }
    }
    Ok((report, accepted))
}

struct PnrOutcome {
    packed: PackedDesign,
    pr: PlacedRouted,
    hpwl: u64,
    report: TimingReport,
    initial_reg_fmax: u32,
    initial_wns: i32,
    pin_swaps: usize,
    td_place: bool,
    td_passes: usize,
}

/// Place, pre-route physical pin swap, route, run 1 closed-loop timing-driven
/// re-placement pass (accepted only when strictly better), then refine routing.
fn place_route_and_refine(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packed_base: PackedDesign,
    lib: TechLibrary,
    sdc: &SdcConstraints,
) -> CliResult<PnrOutcome> {
    let placer = AnalyticalPlacer::default();
    let router = ParallelPathFinderRouter::default();
    let pin_swapper = PhysicalPinSwapper::with_library(lib);
    let mut sta = StaEngine::default();

    let mut best_packed = packed_base.clone();
    let state = placer.place(view, arch, &best_packed, 1)?;
    let mut best_pr = state.to_placed_routed();
    let mut best_pin_swaps =
        pin_swapper.run(view, arch, &mut best_packed, &best_pr, sdc, &mut sta)?;
    router.route(view, arch, &best_packed, &mut best_pr)?;
    archcheck(view, arch, &best_packed, &best_pr)?;

    let initial = sta.full_analyze(view, arch, &best_packed, &best_pr, sdc)?;
    let mut best_hpwl = state.hpwl(view, &best_packed.netlist);
    let (initial_reg_fmax, initial_wns) = (initial.reg_to_reg_fmax_mhz, initial.wns_ps);

    // Run 1 timing-driven reroute pass on the initial placement first so that
    // closed-loop re-placement receives post-TD-route criticalities and is
    // compared apples-to-apples against a timing-driven routed baseline.
    let (mut best_report, mut td_passes) =
        timing_driven_refine(view, arch, &best_packed, &mut best_pr, &mut sta, sdc, initial, 1)?;

    let mut td_place = false;
    if best_report.worst_reg_period_ps > 0
        && !best_report.net_criticality.is_empty()
        && let Ok(cand_state) = placer.place_with_net_weights(
            view,
            arch,
            &packed_base,
            1,
            &best_report.net_criticality,
        )
    {
        let mut cand_packed = packed_base;
        let mut cand_pr = cand_state.to_placed_routed();
        if let Ok(cand_pin_swaps) =
            pin_swapper.run(view, arch, &mut cand_packed, &cand_pr, sdc, &mut sta)
        {
            // Use per-net criticality only (candidate pin swaps may differ from baseline).
            let routed = router.route_with_criticality(
                view,
                arch,
                &cand_packed,
                &mut cand_pr,
                &best_report.net_criticality,
            );
            if routed.is_ok()
                && archcheck(view, arch, &cand_packed, &cand_pr).is_ok()
                && let Ok(cand_report) = sta.full_analyze(view, arch, &cand_packed, &cand_pr, sdc)
            {
                let cand_pips = total_pips(&cand_pr);
                let best_pips = total_pips(&best_pr);
                let cand_hpwl = cand_state.hpwl(view, &cand_packed.netlist);
                if td_candidate_better(
                    &cand_report,
                    cand_pips,
                    cand_hpwl,
                    &best_report,
                    best_pips,
                    best_hpwl,
                ) {
                    best_packed = cand_packed;
                    best_pr = cand_pr;
                    best_report = cand_report;
                    best_hpwl = cand_hpwl;
                    best_pin_swaps = cand_pin_swaps;
                    td_place = true;
                }
            }
        }
    }

    let (mut report, post_passes) = timing_driven_refine(
        view,
        arch,
        &best_packed,
        &mut best_pr,
        &mut sta,
        sdc,
        best_report,
        TIMING_REFINE_PASSES.saturating_sub(1),
    )?;
    td_passes += post_passes;

    // Post-route arrival-aware LUT pin swapping with selective net rerouting.
    let mut post_packed = best_packed.clone();
    let mut post_pr = best_pr.clone();
    let mut post_sta = StaEngine::default();
    if let Ok(routed_swaps) = pin_swapper.run_routed_aware(
        view,
        arch,
        &mut post_packed,
        &mut post_pr,
        sdc,
        &mut post_sta,
    ) && routed_swaps > 0
        && archcheck(view, arch, &post_packed, &post_pr).is_ok()
        && let Ok(post_report) = post_sta.full_analyze(view, arch, &post_packed, &post_pr, sdc)
    {
        let post_pips = total_pips(&post_pr);
        let best_pips = total_pips(&best_pr);
        if td_candidate_better(
            &post_report,
            post_pips,
            best_hpwl,
            &report,
            best_pips,
            best_hpwl,
        ) {
            best_packed = post_packed;
            best_pr = post_pr;
            report = post_report;
            best_pin_swaps += routed_swaps;
        }
    }

    Ok(PnrOutcome {
        packed: best_packed,
        pr: best_pr,
        hpwl: best_hpwl,
        report,
        initial_reg_fmax,
        initial_wns,
        pin_swaps: best_pin_swaps,
        td_place,
        td_passes,
    })
}

/// Optional post-PnR critical-cone physical LUT remapping (`--phys-remap`).
///
/// Remaps critical cones using real physical STA arrivals, verifies equivalence
/// when `--verify-opt` is set (fail-closed), then re-packs, re-places,
/// re-routes, `archcheck`s, and re-analyzes. Keeps the remapped result ONLY if
/// [`td_candidate_better`] strictly improves over the baseline.
#[allow(clippy::too_many_arguments)]
fn maybe_phys_remap(
    view: &dyn DeviceView,
    arch: &dyn Arch,
    packer: &dyn Packer,
    orig_nl: &Netlist,
    lib: &TechLibrary,
    sdc: &SdcConstraints,
    opt: &OptFlags,
    outcome: &mut PnrOutcome,
) -> CliResult<bool> {
    if !opt.phys_remap {
        return Ok(false);
    }
    let mut remapped_nl = orig_nl.clone();
    let changed = PhysicalLutRemapper::default()
        .with_library(lib.clone())
        .remap_critical_cones(&mut remapped_nl, &outcome.report)?;
    if !changed {
        return Ok(false);
    }
    if opt.verify {
        match ConeEquivOracle::default()
            .with_library(lib.clone())
            .check_combinational(orig_nl, &remapped_nl)
        {
            EquivalenceResult::Verified => {
                println!("siloom: physical LUT remapping equivalence verified");
            }
            EquivalenceResult::NotVerified(reason) => {
                eprintln!("siloom: physical LUT remapping not verified ({reason}); keeping baseline");
                return Ok(false);
            }
            EquivalenceResult::Counterexample(details) => {
                return Err(format!("physical LUT remapping changed behavior: {details}").into());
            }
        }
    }
    let Ok(cand_packed) = packer.pack(&remapped_nl, view) else {
        return Ok(false);
    };
    let Ok(mut cand_outcome) = place_route_and_refine(view, arch, cand_packed, lib.clone(), sdc)
    else {
        return Ok(false);
    };
    if archcheck(view, arch, &cand_outcome.packed, &cand_outcome.pr).is_err() {
        return Ok(false);
    }
    if td_candidate_better(
        &cand_outcome.report,
        total_pips(&cand_outcome.pr),
        cand_outcome.hpwl,
        &outcome.report,
        total_pips(&outcome.pr),
        outcome.hpwl,
    ) {
        cand_outcome.initial_reg_fmax = outcome.initial_reg_fmax;
        cand_outcome.initial_wns = outcome.initial_wns;
        *outcome = cand_outcome;
        Ok(true)
    } else {
        Ok(false)
    }
}

/// Outcome of resolving `--archive <path>` against the text DB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ArchiveUse {
    /// No `--archive`: the text DB is the `DeviceView`.
    TextOnly,
    /// Archive existed with a matching `upstream_digest` and was loaded directly.
    Hit,
    /// Archive was missing/stale/invalid: rebuilt from the text DB, written, and loaded.
    Rebuilt,
}

impl std::fmt::Display for ArchiveUse {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::TextOnly => "text",
            Self::Hit => "archive-hit",
            Self::Rebuilt => "archive-rebuilt",
        })
    }
}

/// Read and validate a [`LoadedArchive`] whose digest must equal `digest`.
fn load_chip_archive(path: &str, digest: u64) -> Result<LoadedArchive, String> {
    let bytes = fs::read(path).map_err(|e| format!("cannot read `{path}`: {e}"))?;
    let loaded = LoadedArchive::from_bytes(&bytes).map_err(|e| e.to_string())?;
    if loaded.upstream_digest() != digest {
        return Err(format!(
            "stale archive: upstream_digest {:016x} != DB digest {digest:016x}",
            loaded.upstream_digest()
        ));
    }
    Ok(loaded)
}

/// Serialize `view` into a [`ChipArchive`], write it to `path`, and load it back.
fn write_chip_archive(view: &dyn DeviceView, digest: u64, path: &str) -> CliResult<LoadedArchive> {
    let bytes = ChipArchive::from_device_view(view, digest).to_bytes()?;
    fs::write(path, &bytes)?;
    Ok(LoadedArchive::from_bytes(&bytes)?)
}

fn take_value(args: &[String], i: &mut usize, flag: &str) -> CliResult<String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("missing value for `{flag}`").into())
}

#[derive(Default)]
struct OptFlags {
    enabled: bool,
    verify: bool,
    phys_remap: bool,
}

impl OptFlags {
    fn parse(&mut self, flag: &str) -> bool {
        match flag {
            "--opt" => self.enabled = true,
            "--verify-opt" => {
                self.enabled = true;
                self.verify = true;
            }
            "--phys-remap" => self.phys_remap = true,
            _ => return false,
        }
        true
    }

    fn optimize(&self, mut netlist: Netlist, lib: &TechLibrary) -> CliResult<Netlist> {
        if !self.enabled {
            return Ok(netlist);
        }
        let lut_count = |nl: &Netlist| {
            nl.cells
                .iter()
                .filter(|c| lib.is_lut_kind(nl.interner.resolve(c.kind)))
                .count()
        };
        let before = lut_count(&netlist);
        let original = self.verify.then(|| netlist.clone());
        AigLutMapper::with_library(lib.clone()).run(&mut netlist)?;
        if let Some(original) = original {
            match ConeEquivOracle::default()
                .with_library(lib.clone())
                .check_combinational(&original, &netlist)
            {
                EquivalenceResult::Verified => {
                    println!("siloom: LUT optimization equivalence verified")
                }
                EquivalenceResult::NotVerified(reason) => {
                    return Err(format!("LUT optimization could not be verified: {reason}").into());
                }
                EquivalenceResult::Counterexample(details) => {
                    return Err(format!("LUT optimization changed behavior: {details}").into());
                }
            }
        }
        println!("siloom: LUT count {before} → {}", lut_count(&netlist));
        Ok(netlist)
    }
}

fn run_ice40(args: &[String]) -> CliResult<()> {
    let mut chipdb_path = None;
    let mut json_path = None;
    let mut pcf_path = None;
    let mut sdc_path = None;
    let mut asc_path = None;
    let mut archive_path: Option<String> = None;
    let mut package = "sg48".to_owned();
    let mut opt = OptFlags::default();

    let mut i = 0;
    while i < args.len() {
        let flag = args[i].as_str();
        match flag {
            "--chipdb" => chipdb_path = Some(take_value(args, &mut i, flag)?),
            "--json" => json_path = Some(take_value(args, &mut i, flag)?),
            "--pcf" => pcf_path = Some(take_value(args, &mut i, flag)?),
            "--sdc" => sdc_path = Some(take_value(args, &mut i, flag)?),
            "--asc" => asc_path = Some(take_value(args, &mut i, flag)?),
            "--archive" => archive_path = Some(take_value(args, &mut i, flag)?),
            "--package" => package = take_value(args, &mut i, flag)?,
            flag if opt.parse(flag) => {}
            other => return Err(format!("unknown ice40 option `{other}`").into()),
        }
        i += 1;
    }

    let chipdb_path = chipdb_path.ok_or("missing --chipdb <path>")?;
    let json_path = json_path.ok_or("missing --json <path>")?;
    let pcf_path = pcf_path.ok_or("missing --pcf <path>")?;
    let asc_path = asc_path.ok_or("missing --asc <path>")?;

    let t0 = Instant::now();
    let chipdb_raw = fs::read(&chipdb_path)?;
    let chipdb_txt = std::str::from_utf8(&chipdb_raw)?;
    // The iCE40 packer/emitter need the full IceStorm tile config tables, so the
    // text DB is always parsed; the archive (when given) is the PnR/STA DeviceView.
    let device = Ice40Device::from_icestorm_chipdb(chipdb_txt, &package)?;
    let t_text = t0.elapsed();

    let t_arch = Instant::now();
    let (archive, archive_use) = match &archive_path {
        None => (None, ArchiveUse::TextOnly),
        Some(ap) => {
            let digest = fnv1a_bytes(&chipdb_raw);
            let loaded = load_chip_archive(ap, digest).and_then(|a| {
                if a.meta().package != device.meta.package || a.meta().part != device.meta.part {
                    Err(format!(
                        "archive is for {}/{} but {}/{} was requested",
                        a.meta().part,
                        a.meta().package,
                        device.meta.part,
                        device.meta.package
                    ))
                } else {
                    Ok(a)
                }
            });
            match loaded {
                Ok(a) => (Some(a), ArchiveUse::Hit),
                Err(reason) => {
                    eprintln!("siloom ice40: rebuilding archive `{ap}` ({reason})");
                    (
                        Some(write_chip_archive(&device, digest, ap)?),
                        ArchiveUse::Rebuilt,
                    )
                }
            }
        }
    };
    let t_arch = t_arch.elapsed();
    let view: &dyn DeviceView = match &archive {
        Some(a) => a,
        None => &device,
    };

    let json_txt = fs::read_to_string(&json_path)?;
    let netlist = opt.optimize(
        Netlist::from_yosys_json(&json_txt, None)?,
        &ice40_tech_library(),
    )?;
    let pcf = Ice40Pcf::parse(&fs::read_to_string(&pcf_path)?)?;
    let sdc = match sdc_path {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    };

    let t_pnr = Instant::now();
    let arch = Ice40Arch;
    let lib = ice40_tech_library();
    let packer = Ice40Packer {
        device: &device,
        pcf: &pcf,
    };
    let packed_base = packer.pack(&netlist, view)?;
    let mut outcome = place_route_and_refine(view, &arch, packed_base, lib.clone(), &sdc)?;
    let phys_remap_accepted =
        maybe_phys_remap(view, &arch, &packer, &netlist, &lib, &sdc, &opt, &mut outcome)?;

    let emitter = Ice40Emitter { device: &device };
    let asc = emitter.emit_config(view, &outcome.packed, &outcome.pr)?;
    fs::write(&asc_path, asc)?;
    let t_pnr = t_pnr.elapsed();
    let phys_remap_str = if opt.phys_remap {
        if phys_remap_accepted {
            " phys_remap=yes"
        } else {
            " phys_remap=no"
        }
    } else {
        ""
    };

    let derived_clocks_str = if outcome.report.derived_clocks.is_empty() {
        String::new()
    } else {
        format!(" derived_clocks={}", outcome.report.derived_clocks.len())
    };

    println!(
        "siloom ice40 OK: part={} pkg={} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{} wns={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}) unconstrained={} unmatched_clocks={:?}{} device={} text_db_load={}ms archive_load={}ms pnr={}ms total={}ms",
        view.meta().part,
        view.meta().package,
        outcome.packed.netlist.cells.len(),
        outcome.packed.netlist.nets.len(),
        total_pips(&outcome.pr),
        outcome.hpwl,
        outcome.pin_swaps,
        if outcome.td_place { "yes" } else { "no" },
        phys_remap_str,
        outcome.report.wns_ps,
        outcome.report.fmax_mhz,
        outcome.report.reg_to_reg_fmax_mhz,
        outcome.initial_reg_fmax,
        outcome.initial_wns,
        outcome.td_passes,
        outcome.report.unconstrained_endpoints,
        outcome.report.unmatched_clocks,
        derived_clocks_str,
        archive_use,
        t_text.as_millis(),
        t_arch.as_millis(),
        t_pnr.as_millis(),
        t0.elapsed().as_millis()
    );
    Ok(())
}

/// Path of the Gowin vendor-names side archive paired with `--archive <path>`.
fn gowin_names_path(archive: &str) -> String {
    format!("{archive}.gwnames")
}

fn load_gowin_archive(path: &str, digest: u64) -> Result<GowinArchivedDevice, String> {
    let view = load_chip_archive(path, digest)?;
    let names_path = gowin_names_path(path);
    let raw = fs::read(&names_path).map_err(|e| format!("cannot read `{names_path}`: {e}"))?;
    let names = GowinNamesArchive::from_bytes(&raw).map_err(|e| e.to_string())?;
    GowinArchivedDevice::new(view, names).map_err(|e| e.to_string())
}

fn run_gowin(args: &[String]) -> CliResult<()> {
    let mut db_path = None;
    let mut part = "GW1NR-LV9QN88PC6/I5".to_owned();
    let mut family = None;
    let mut json_path = None;
    let mut sv_args: Vec<String> = Vec::new();
    let mut sv_top: Option<String> = None;
    let mut cst_path = None;
    let mut sdc_path = None;
    let mut pnr_json_path = None;
    let mut archive_path: Option<String> = None;
    let mut opt = OptFlags::default();

    let mut i = 0;
    while i < args.len() {
        let flag = args[i].as_str();
        match flag {
            "--db" => db_path = Some(take_value(args, &mut i, flag)?),
            "--part" => part = take_value(args, &mut i, flag)?,
            "--family" => family = Some(take_value(args, &mut i, flag)?),
            "--json" => json_path = Some(take_value(args, &mut i, flag)?),
            "--sv" | "--verilog" => sv_args.push(take_value(args, &mut i, flag)?),
            "-f" | "-F" => {
                sv_args.push(flag.to_owned());
                sv_args.push(take_value(args, &mut i, flag)?);
            }
            "--top" => sv_top = Some(take_value(args, &mut i, flag)?),
            "--cst" => cst_path = Some(take_value(args, &mut i, flag)?),
            "--sdc" => sdc_path = Some(take_value(args, &mut i, flag)?),
            "--pnr-json" => pnr_json_path = Some(take_value(args, &mut i, flag)?),
            "--archive" => archive_path = Some(take_value(args, &mut i, flag)?),
            flag if opt.parse(flag) => {}
            other => return Err(format!("unknown gowin option `{other}`").into()),
        }
        i += 1;
    }

    let db_path = db_path.ok_or("missing --db <path>")?;
    if json_path.is_some() && !sv_args.is_empty() {
        return Err("cannot combine --json with --sv/--verilog/-f".into());
    }
    if json_path.is_none() && sv_args.is_empty() {
        return Err("missing --json <path> or --sv <path>".into());
    }
    let cst_path = cst_path.ok_or("missing --cst <path>")?;
    let pnr_json_path = pnr_json_path.ok_or("missing --pnr-json <path>")?;

    let is_apycula = db_path.ends_with(".msgpack.xz");
    let file_family = std::path::Path::new(&db_path)
        .file_name()
        .and_then(|s| s.to_str())
        .and_then(|s| s.strip_suffix(".msgpack.xz"))
        .map(str::to_owned);
    let family_code = match (family, file_family) {
        (Some(explicit), Some(inferred)) if is_apycula && explicit != inferred => {
            return Err(format!(
                "--family `{explicit}` conflicts with Apycula DB filename family `{inferred}`"
            )
            .into());
        }
        (Some(explicit), _) => explicit,
        (None, Some(inferred)) => inferred,
        (None, None) => "GW1N-9C".to_owned(),
    };

    let load_gowin_source = |raw: &[u8]| -> CliResult<GowinDevice> {
        if is_apycula {
            Ok(GowinDevice::from_apycula_msgpack_xz(
                raw,
                &family_code,
                &part,
                None,
            )?)
        } else {
            Ok(GowinDevice::from_gwdb(std::str::from_utf8(raw)?)?)
        }
    };

    let t0 = Instant::now();
    let text_device;
    let archived_device;
    let (device, archive_use): (&dyn GowinDb, ArchiveUse) = match &archive_path {
        None => {
            let raw = fs::read(&db_path)?;
            text_device = load_gowin_source(&raw)?;
            (&text_device, ArchiveUse::TextOnly)
        }
        Some(ap) => {
            let raw = fs::read(&db_path)?;
            // Mix importer revision, `family_code`, and `part` into digest for `.msgpack.xz`
            // so importer timing upgrades or part/family switches invalidate stale archives.
            const GOWIN_IMPORTER_REV: &[u8] = b"gowin-apycula-v4-bufg-osc-dsp";
            let digest = if is_apycula {
                let mut key = Vec::with_capacity(
                    raw.len() + GOWIN_IMPORTER_REV.len() + family_code.len() + part.len() + 3,
                );
                key.extend_from_slice(GOWIN_IMPORTER_REV);
                key.push(0);
                key.extend_from_slice(&raw);
                key.push(0);
                key.extend_from_slice(family_code.as_bytes());
                key.push(0);
                key.extend_from_slice(part.as_bytes());
                fnv1a_bytes(&key)
            } else {
                fnv1a_bytes(&raw)
            };
            match load_gowin_archive(ap, digest) {
                Ok(dev) => {
                    archived_device = dev;
                    (&archived_device, ArchiveUse::Hit)
                }
                Err(reason) => {
                    eprintln!("siloom gowin: rebuilding archive `{ap}` ({reason})");
                    let dev = load_gowin_source(&raw)?;
                    let view = write_chip_archive(&dev, digest, ap)?;
                    let names_bytes = GowinNamesArchive::from_device(&dev, digest)?.to_bytes()?;
                    fs::write(gowin_names_path(ap), &names_bytes)?;
                    let names = GowinNamesArchive::from_bytes(&names_bytes)?;
                    archived_device = GowinArchivedDevice::new(view, names)?;
                    (&archived_device, ArchiveUse::Rebuilt)
                }
            }
        }
    };
    let view: &dyn DeviceView = device;
    let t_db = t0.elapsed();

    let gowin_lib = gowin_tech_library();
    let raw_nl = if let Some(jp) = json_path {
        Netlist::from_yosys_json(&fs::read_to_string(&jp)?, None)?
    } else {
        let mut fe_opts = siloom_frontend::FrontendOptions {
            lib: gowin_lib.clone(),
            top: sv_top,
            io_buffers: Some(("IBUF".into(), "OBUF".into())),
            ..siloom_frontend::FrontendOptions::default()
        };
        fe_opts.single_unit = true;
        let mut nl = siloom_frontend::elaborate_sv_args(&sv_args, &fe_opts)?;
        // Always collapse bit-blasted LUT1/2/3 gates into K=4 LUTs when coming from RTL.
        AigLutMapper::with_library(gowin_lib.clone()).run(&mut nl)?;
        nl
    };
    let netlist = opt.optimize(raw_nl, &gowin_lib)?;
    let cst = GowinCst::parse(&fs::read_to_string(&cst_path)?)?;
    let sdc = match sdc_path {
        Some(p) => SdcConstraints::parse_subset(&fs::read_to_string(p)?)?,
        None => SdcConstraints::default(),
    };

    let t_pnr = Instant::now();
    let arch = GowinArch;
    let lib = gowin_tech_library();
    let packer = GowinPacker { device, cst: &cst };
    let packed_base = packer.pack(&netlist, view)?;
    let mut outcome = place_route_and_refine(view, &arch, packed_base, lib.clone(), &sdc)?;
    let phys_remap_accepted =
        maybe_phys_remap(view, &arch, &packer, &netlist, &lib, &sdc, &opt, &mut outcome)?;

    let emitter = GowinEmitter { device };
    let out_json = emitter.emit_config(view, &outcome.packed, &outcome.pr)?;
    fs::write(&pnr_json_path, out_json)?;
    let t_pnr = t_pnr.elapsed();
    let phys_remap_str = if opt.phys_remap {
        if phys_remap_accepted {
            " phys_remap=yes"
        } else {
            " phys_remap=no"
        }
    } else {
        ""
    };

    let derived_clocks_str = if outcome.report.derived_clocks.is_empty() {
        String::new()
    } else {
        format!(" derived_clocks={}", outcome.report.derived_clocks.len())
    };

    println!(
        "siloom gowin OK: part={} pkg={} cells={} nets={} pips={} hpwl={} pin_swaps={} td_place={}{} wns={}ps fmax={}MHz reg_fmax={}MHz (initial={}MHz/{}ps, td_passes={}) unconstrained={} unmatched_clocks={:?}{} device={} db_load={}ms pnr={}ms total={}ms",
        view.meta().part,
        view.meta().package,
        outcome.packed.netlist.cells.len(),
        outcome.packed.netlist.nets.len(),
        total_pips(&outcome.pr),
        outcome.hpwl,
        outcome.pin_swaps,
        if outcome.td_place { "yes" } else { "no" },
        phys_remap_str,
        outcome.report.wns_ps,
        outcome.report.fmax_mhz,
        outcome.report.reg_to_reg_fmax_mhz,
        outcome.initial_reg_fmax,
        outcome.initial_wns,
        outcome.td_passes,
        outcome.report.unconstrained_endpoints,
        outcome.report.unmatched_clocks,
        derived_clocks_str,
        archive_use,
        t_db.as_millis(),
        t_pnr.as_millis(),
        t0.elapsed().as_millis()
    );
    Ok(())
}

fn run_archive_bench(args: &[String]) -> Result<(), Box<dyn std::error::Error>> {
    let family = args
        .first()
        .map(String::as_str)
        .ok_or("expected ice40 or gowin")?;
    let path = args.get(1).ok_or("expected <db_path>")?;
    let raw = fs::read(path)?;
    let digest = fnv1a_bytes(&raw);
    let txt = String::from_utf8(raw)?;

    let t_parse = Instant::now();
    let (bytes, orig_bels, orig_wires, orig_pips) = match family {
        "ice40" => {
            let dev = Ice40Device::from_icestorm_chipdb(&txt, "sg48")?;
            let parse_ms = t_parse.elapsed().as_millis();
            let t_ser = Instant::now();
            let arch = ChipArchive::from_device_view(&dev, digest);
            let b = arch.to_bytes()?;
            println!(
                "archive-bench ice40: text_parse={}ms archive_build+ser={}ms archive_bytes={}KB",
                parse_ms,
                t_ser.elapsed().as_millis(),
                b.len() / 1024
            );
            (b, dev.num_bels(), dev.num_wires(), dev.num_pips())
        }
        "gowin" => {
            let dev = GowinDevice::from_gwdb(&txt)?;
            let parse_ms = t_parse.elapsed().as_millis();
            let t_ser = Instant::now();
            let arch = ChipArchive::from_device_view(&dev, digest);
            let b = arch.to_bytes()?;
            println!(
                "archive-bench gowin: text_parse={}ms archive_build+ser={}ms archive_bytes={}KB",
                parse_ms,
                t_ser.elapsed().as_millis(),
                b.len() / 1024
            );
            (b, dev.num_bels(), dev.num_wires(), dev.num_pips())
        }
        other => return Err(format!("unknown family `{other}`").into()),
    };

    let t_load = Instant::now();
    let loaded = LoadedArchive::from_bytes(&bytes)?;
    let load_ms = t_load.elapsed().as_millis();
    assert_eq!(loaded.num_bels(), orig_bels);
    assert_eq!(loaded.num_wires(), orig_wires);
    assert_eq!(loaded.num_pips(), orig_pips);
    assert_eq!(loaded.upstream_digest(), digest);
    println!(
        "archive-bench {family}: validated_load={}ms bels={} wires={} pips={} digest={:016x}",
        load_ms,
        loaded.num_bels(),
        loaded.num_wires(),
        loaded.num_pips(),
        loaded.upstream_digest()
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None | Some("mock") => run_mock(),
        Some("ice40") => run_ice40(&args[1..]),
        Some("gowin") => run_gowin(&args[1..]),
        Some("archive-bench") => run_archive_bench(&args[1..]),
        Some(other) => Err(format!(
            "unknown subcommand `{other}` (expected `mock`, `ice40`, `gowin`, or `archive-bench`)"
        )
        .into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verify_opt_implies_optimization_and_rejects_unmodeled_cells() {
        let mut flags = OptFlags::default();
        assert!(flags.parse("--verify-opt"));
        assert!(flags.enabled);
        let mut nl = Netlist::new("unmodeled_design");
        nl.add_cell("opaque", "UNMODELED_PRIMITIVE");
        let err = flags.optimize(nl, &TechLibrary::generic()).unwrap_err();
        assert!(
            err.to_string()
                .contains("LUT optimization could not be verified")
        );
        assert!(err.to_string().contains("UNMODELED_PRIMITIVE"));
    }

    #[test]
    fn timing_driven_refine_never_regresses_and_stays_legal() {
        let db = ChipDb::mock_grid(6, 6);
        let arch = MockArch;
        let packed = MockPacker
            .pack(&build_demo_netlist().unwrap(), &db)
            .unwrap();
        let state = BaselinePlacer.place(&db, &arch, &packed, 1).unwrap();
        let mut pr = state.to_placed_routed();
        ParallelPathFinderRouter::default()
            .route(&db, &arch, &packed, &mut pr)
            .unwrap();
        let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
        let mut sta = StaEngine::default();
        let initial = sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap();
        let (report, passes) = timing_driven_refine(
            &db,
            &arch,
            &packed,
            &mut pr,
            &mut sta,
            &sdc,
            initial.clone(),
            TIMING_REFINE_PASSES,
        )
        .unwrap();
        assert!(passes <= TIMING_REFINE_PASSES);
        assert!(timing_not_worse(&report, &initial));
        archcheck(&db, &arch, &packed, &pr).unwrap();
        assert_eq!(
            report,
            sta.full_analyze(&db, &arch, &packed, &pr, &sdc).unwrap()
        );
    }

    #[test]
    fn td_candidate_better_respects_timing_and_tiebreakers() {
        let db = ChipDb::mock_grid(6, 6);
        let arch = MockArch;
        let packed = MockPacker
            .pack(&build_demo_netlist().unwrap(), &db)
            .unwrap();
        let pr = BaselinePlacer
            .place(&db, &arch, &packed, 1)
            .unwrap()
            .to_placed_routed();
        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        let mut best = StaEngine::default()
            .full_analyze(&db, &arch, &packed, &pr, &sdc)
            .unwrap();
        best.worst_reg_period_ps = 10_000;
        best.wns_ps = -500;
        let mut cand = best.clone();
        // Equal on everything is not strictly better.
        assert!(!td_candidate_better(&cand, 100, 50, &best, 100, 50));
        // Strictly lower period wins even with more PIPs/HPWL.
        cand.worst_reg_period_ps = 9_500;
        assert!(td_candidate_better(&cand, 120, 80, &best, 100, 50));
        // Worse period is always rejected even with fewer PIPs/HPWL.
        cand.worst_reg_period_ps = 10_100;
        cand.wns_ps = 0;
        assert!(!td_candidate_better(&cand, 10, 5, &best, 100, 50));
        // Equal period and better WNS wins.
        cand.worst_reg_period_ps = 10_000;
        cand.wns_ps = -400;
        assert!(td_candidate_better(&cand, 120, 80, &best, 100, 50));
        // Equal timing and lower PIPs wins.
        cand.wns_ps = -500;
        assert!(td_candidate_better(&cand, 99, 80, &best, 100, 50));
        // Equal timing and PIPs, lower HPWL wins.
        assert!(td_candidate_better(&cand, 100, 49, &best, 100, 50));
        // Equal timing and higher PIPs loses even if HPWL is lower.
        assert!(!td_candidate_better(&cand, 101, 10, &best, 100, 50));
        best.wns_ps = -300;
        assert!(!td_candidate_better(&cand, 50, 10, &best, 100, 50));
    }

    #[test]
    fn place_route_and_refine_stays_legal() {
        let db = ChipDb::mock_grid(6, 6);
        let arch = MockArch;
        let packed = MockPacker
            .pack(&build_demo_netlist().unwrap(), &db)
            .unwrap();
        let sdc = SdcConstraints::parse_subset("create_clock -period 1.0 clk").unwrap();
        let outcome =
            place_route_and_refine(&db, &arch, packed, TechLibrary::generic(), &sdc).unwrap();
        archcheck(&db, &arch, &outcome.packed, &outcome.pr).unwrap();
        let mut sta = StaEngine::default();
        assert_eq!(
            outcome.report,
            sta.full_analyze(&db, &arch, &outcome.packed, &outcome.pr, &sdc)
                .unwrap()
        );
        assert!(outcome.td_passes <= TIMING_REFINE_PASSES);
    }

    #[test]
    fn phys_remap_flag_parses_independently() {
        let mut flags = OptFlags::default();
        assert!(flags.parse("--phys-remap"));
        assert!(flags.phys_remap);
        assert!(!flags.enabled);
        assert!(!flags.verify);
    }

    #[test]
    fn maybe_phys_remap_improves_critical_cone_and_never_regresses() {
        use siloom_ir::{ConstBit, Signal, TopPort};
        use siloom_synth::{FlopSchema, LutSpec};

        let mut nl = Netlist::new("phys_remap_cli");
        let clk_gen = nl.add_cell("clk_gen", "LUT4");
        nl.cells[clk_gen.0 as usize]
            .params
            .insert("INIT".into(), "0xffff".into());
        nl.cells[clk_gen.0 as usize]
            .attrs
            .insert("keep".into(), "1".into());
        let clk = nl.add_net("clk");
        for p in ["I0", "I1", "I2", "I3"] {
            nl.connect_signal(clk_gen, p, PortDir::Input, Signal::Const(ConstBit::Zero))
                .unwrap();
        }
        nl.connect(clk_gen, "F", PortDir::Output, clk).unwrap();

        let mut x = Vec::new();
        for i in 0..5 {
            let dff = nl.add_cell(format!("src_{i}"), "DFF");
            let q = nl.add_net(format!("x{i}"));
            nl.connect(dff, "CLK", PortDir::Input, clk).unwrap();
            nl.connect_signal(dff, "D", PortDir::Input, Signal::Const(ConstBit::Zero))
                .unwrap();
            nl.connect(dff, "Q", PortDir::Output, q).unwrap();
            x.push(q);
        }

        // A `keep` LUT delays `x[0]` by one level, creating a late boundary signal `late`.
        let buf = nl.add_cell("delay_late", "LUT4");
        nl.cells[buf.0 as usize]
            .params
            .insert("INIT".into(), "0xaaaa".into());
        nl.cells[buf.0 as usize]
            .attrs
            .insert("keep".into(), "1".into());
        let late = nl.add_net("late");
        nl.connect(buf, "I0", PortDir::Input, x[0]).unwrap();
        nl.connect(buf, "I1", PortDir::Input, x[0]).unwrap();
        nl.connect(buf, "I2", PortDir::Input, x[0]).unwrap();
        nl.connect(buf, "I3", PortDir::Input, x[0]).unwrap();
        nl.connect(buf, "F", PortDir::Output, late).unwrap();

        // Critical cone: 5-input AND with `late` buried at depth 2.
        let l1 = nl.add_cell("c_l1", "LUT4");
        nl.cells[l1.0 as usize]
            .params
            .insert("INIT".into(), "0x8888".into());
        let l1_out = nl.add_net("c_l1_out");
        nl.connect(l1, "I0", PortDir::Input, late).unwrap();
        nl.connect(l1, "I1", PortDir::Input, x[1]).unwrap();
        nl.connect(l1, "I2", PortDir::Input, x[1]).unwrap();
        nl.connect(l1, "I3", PortDir::Input, x[1]).unwrap();
        nl.connect(l1, "F", PortDir::Output, l1_out).unwrap();

        let l2 = nl.add_cell("c_l2", "LUT4");
        nl.cells[l2.0 as usize]
            .params
            .insert("INIT".into(), "0x8080".into());
        let l2_out = nl.add_net("c_l2_out");
        nl.connect(l2, "I0", PortDir::Input, x[2]).unwrap();
        nl.connect(l2, "I1", PortDir::Input, x[3]).unwrap();
        nl.connect(l2, "I2", PortDir::Input, x[4]).unwrap();
        nl.connect(l2, "I3", PortDir::Input, x[4]).unwrap();
        nl.connect(l2, "F", PortDir::Output, l2_out).unwrap();

        let l3 = nl.add_cell("c_out", "LUT4");
        nl.cells[l3.0 as usize]
            .params
            .insert("INIT".into(), "0x8888".into());
        let l3_out = nl.add_net("c_out_net");
        nl.connect(l3, "I0", PortDir::Input, l1_out).unwrap();
        nl.connect(l3, "I1", PortDir::Input, l2_out).unwrap();
        nl.connect(l3, "I2", PortDir::Input, l2_out).unwrap();
        nl.connect(l3, "I3", PortDir::Input, l2_out).unwrap();
        nl.connect(l3, "F", PortDir::Output, l3_out).unwrap();

        let cap = nl.add_cell("capture", "DFF");
        let y = nl.add_net("y");
        nl.connect(cap, "CLK", PortDir::Input, clk).unwrap();
        nl.connect(cap, "D", PortDir::Input, l3_out).unwrap();
        nl.connect(cap, "Q", PortDir::Output, y).unwrap();
        nl.top_ports.push(TopPort {
            name: "y".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(y)],
        });

        let lib = TechLibrary {
            luts: vec![LutSpec {
                kind: "LUT4",
                arity: 4,
                output_port: "F",
                init_param: "INIT",
                family: "lut4",
            }],
            flops: vec![FlopSchema {
                kind_prefix: "DFF",
                suffixes: &[""],
                allow_neg_prefix: false,
                clk_port: "CLK",
            }],
            comb_cells: Vec::new(),
        };

        let db = ChipDb::mock_grid(6, 6);
        let arch = MockArch;
        let sdc = SdcConstraints::parse_subset("create_clock -period 0.5 clk").unwrap();
        let packed_base = MockPacker.pack(&nl, &db).unwrap();
        let mut outcome =
            place_route_and_refine(&db, &arch, packed_base, lib.clone(), &sdc).unwrap();
        let before_report = outcome.report.clone();

        let opt = OptFlags {
            enabled: false,
            verify: true,
            phys_remap: true,
        };
        let accepted = maybe_phys_remap(
            &db,
            &arch,
            &MockPacker,
            &nl,
            &lib,
            &sdc,
            &opt,
            &mut outcome,
        )
        .unwrap();
        assert!(accepted, "expected --phys-remap to accept improving remap");
        assert!(timing_not_worse(&outcome.report, &before_report));
        assert!(outcome.report.worst_reg_period_ps < before_report.worst_reg_period_ps);
        archcheck(&db, &arch, &outcome.packed, &outcome.pr).unwrap();
    }
}
