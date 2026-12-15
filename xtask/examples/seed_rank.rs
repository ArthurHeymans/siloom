//! Compare placement predictions with the initial route of each seed. See benchmarks/README.md.
use clap::{Parser, Subcommand};
use siloom_arch_gowin::{
    GowinArch, GowinArchivedDevice, GowinCst, GowinDb, GowinDevice, GowinPacker,
    apycula_archive_digest, promote_global_clocks,
};
use siloom_arch_ice40::{
    Ice40Arch, Ice40Device, Ice40Packer, Ice40Pcf, Ice40SpeedGrade, ice40_tech_library,
};
use siloom_cli::targets::gowin_frontend_options;
use siloom_flow::{Effort, FlowConfig, LutOpt, PhysicalPinSwapper};
use siloom_ir::Netlist;
use siloom_pack::Packer;
use siloom_physdb::{Arch, DelayTable, DeviceView, PackedDesign, archcheck};
use siloom_place::{
    AnalyticalPlacer, PhysState, placement_sink_criticality_with_clocks_and_delay,
    placement_wns_and_period_with_delay,
};
use siloom_route::{Criticality, RouteError, RouteOptions, RouteTarget, RouterCtx};
use siloom_sta::{SdcConstraints, StaEngine, resolve_clock_periods};
use siloom_synth::TechLibrary;
use std::{
    cmp::Reverse,
    collections::BTreeMap,
    fs,
    io::{self, Write},
    path::Path,
    time::Instant,
};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

#[derive(Parser)]
struct Args {
    #[arg(long)]
    sdc: Option<String>,
    #[arg(long, default_value_t = 4)]
    threads: usize,
    #[command(subcommand)]
    device: Device,
}

#[derive(Subcommand)]
enum Device {
    Gowin {
        #[arg(long)]
        db: String,
        #[arg(long)]
        part: String,
        /// Existing .slmar and .gwnames pair, not a routed design.
        #[arg(long)]
        archive: Option<String>,
        #[arg(long)]
        cst: String,
        #[arg(long, required_unless_present = "sv", conflicts_with = "sv")]
        json: Option<String>,
        #[arg(long)]
        sv: Option<String>,
        /// Release the GW5A I2C and SSPI pins.
        #[arg(long)]
        gpio: bool,
        /// Measure the promoted clock candidate instead of direct clocks.
        #[arg(long)]
        promote: bool,
    },
    /// iCE40 HX8K, CT256 package.
    Ice40 {
        #[arg(long)]
        chipdb: String,
        #[arg(long)]
        pcf: String,
        #[arg(long)]
        json: String,
    },
}

fn main() -> Result<()> {
    let args = Args::parse();
    let sdc = match args.sdc {
        Some(path) => SdcConstraints::parse_subset(&fs::read_to_string(path)?)?,
        None => SdcConstraints::default(),
    };
    match args.device {
        Device::Gowin {
            db,
            part,
            archive,
            cst,
            json,
            sv,
            gpio,
            promote,
        } => {
            let family = Path::new(&db)
                .file_name()
                .and_then(|n| n.to_str())
                .and_then(|n| n.strip_suffix(".msgpack.xz"))
                .ok_or("expected FAMILY.msgpack.xz")?;
            let raw = fs::read(&db)?;
            let device: Box<dyn GowinDb> = match archive {
                Some(path) => Box::new(GowinArchivedDevice::open(
                    &path,
                    apycula_archive_digest(&raw, family, &part),
                )?),
                None => Box::new(GowinDevice::from_apycula_msgpack_xz(
                    &raw, family, &part, None,
                )?),
            };
            let device = device.as_ref();
            let mut cst = GowinCst::parse(&fs::read_to_string(cst)?)?;
            cst.i2c_as_gpio = gpio;
            cst.sspi_as_gpio = gpio;
            let opts = gowin_frontend_options(Some(device));
            let mut nl = match json {
                Some(path) => Netlist::from_yosys_json(&fs::read_to_string(path)?, None)?,
                None => {
                    let raw =
                        siloom_frontend::elaborate_sv_args(&[sv.ok_or("missing --sv")?], &opts)?;
                    let protected: Vec<_> = cst.ins_locs.keys().cloned().collect();
                    LutOpt::On
                        .optimize_with_protected(raw, &opts.lib, &protected, Effort::Default)?
                        .netlist
                }
            };
            if promote {
                promote_global_clocks(device, &mut nl)?;
            }
            let packed = GowinPacker { device, cst: &cst }.pack(&nl, device)?;
            replay(
                device,
                &GowinArch::from_device(device),
                &packed,
                opts.lib,
                &sdc,
                args.threads,
            )
        }
        Device::Ice40 { chipdb, pcf, json } => {
            let device = Ice40Device::from_icestorm_chipdb_with_speed(
                &fs::read_to_string(chipdb)?,
                "ct256",
                Ice40SpeedGrade::Hx,
            )?;
            let pcf = Ice40Pcf::parse(&fs::read_to_string(pcf)?)?;
            let nl = Netlist::from_yosys_json(&fs::read_to_string(json)?, None)?;
            let packed = Ice40Packer {
                device: &device,
                pcf: &pcf,
            }
            .pack(&nl, &device)?;
            replay(
                &device,
                &Ice40Arch::for_device(&device),
                &packed,
                ice40_tech_library(),
                &sdc,
                args.threads,
            )
        }
    }
}

/// RUDY over inclusive tile boxes. Report peak demand and the mean of the
/// busiest 1% of the device, not the value of the 99th percentile itself.
fn demand(db: &dyn DeviceView, arch: &dyn Arch, nl: &Netlist, state: &PhysState) -> (f64, f64) {
    let width = usize::from(db.meta().width);
    let mut tiles = vec![0.0_f64; width * usize::from(db.meta().height)];
    let coord = |id| {
        db.bel_coord(state.bel_of(id).expect("placed cell"))
            .expect("BEL coordinate")
    };
    for net in &nl.nets {
        let Some(driver) = &net.driver else { continue };
        if net.is_clock
            || net.users.is_empty()
            || net.users.len() >= 64
            || net
                .users
                .iter()
                .any(|u| arch.is_clock_port(nl.cell_kind(u.cell), nl.interner.resolve(u.port)))
        {
            continue;
        }
        let start = coord(driver.cell);
        let (mut lo, mut hi) = (start, start);
        for sink in &net.users {
            let c = coord(sink.cell);
            lo.x = lo.x.min(c.x);
            lo.y = lo.y.min(c.y);
            hi.x = hi.x.max(c.x);
            hi.y = hi.y.max(c.y);
        }
        let w = f64::from(hi.x - lo.x) + 1.0;
        let h = f64::from(hi.y - lo.y) + 1.0;
        for y in lo.y..=hi.y {
            for x in lo.x..=hi.x {
                tiles[usize::from(y) * width + usize::from(x)] += (w + h) / (w * h);
            }
        }
    }
    let n = tiles.len().div_ceil(100);
    tiles.sort_unstable_by(|a, b| b.total_cmp(a));
    (tiles[0], tiles[..n].iter().sum::<f64>() / n as f64)
}

struct Score {
    seed: u64,
    hpwl: u64,
    pre: (Option<i32>, i32),
    post: (Option<i32>, i32),
    peak: f64,
    top: f64,
    routed: Option<(i32, i32)>,
}

// Mirror the production key in siloom-flow/src/refine.rs. Recompute the
// cap within each budget, including placements that later failed to route.
fn summarize(scores: &[Score], budget: u64) -> Result<()> {
    let rows: Vec<_> = scores.iter().filter(|s| s.seed <= budget).collect();
    let Some(min) = rows.iter().map(|s| s.hpwl).min() else {
        return Ok(());
    };
    let cap = min.saturating_add(min / 20);
    let pick = |estimate: fn(&Score) -> (Option<i32>, i32), capped: bool| {
        let constrained = rows.iter().all(|s| estimate(s).0.is_some());
        rows.iter()
            .min_by_key(|s| {
                let (wns, period) = estimate(s);
                let cost = if constrained {
                    -i64::from(wns.unwrap())
                } else {
                    i64::from(if period > 0 { period } else { i32::MAX })
                };
                (capped && s.hpwl > cap, cost, s.hpwl, s.seed)
            })
            .unwrap()
            .seed
    };
    let best = rows
        .iter()
        .filter_map(|s| {
            let (wns, period) = s.routed?;
            let score = if rows.iter().all(|r| r.pre.0.is_some()) {
                i64::from(wns)
            } else if period > 0 {
                -i64::from(period)
            } else {
                return None;
            };
            Some((score, Reverse(s.seed)))
        })
        .max()
        .map(|(_, Reverse(seed))| seed);
    writeln!(
        io::stderr(),
        "budget={budget} hpwl_cap={cap} current={} post_swap={} uncapped={} min_peak={} min_top1={} best_routed={}",
        pick(|s| s.pre, true),
        pick(|s| s.post, true),
        pick(|s| s.pre, false),
        rows.iter()
            .min_by(|a, b| a.peak.total_cmp(&b.peak))
            .unwrap()
            .seed,
        rows.iter()
            .min_by(|a, b| a.top.total_cmp(&b.top))
            .unwrap()
            .seed,
        best.map(|s| s.to_string()).unwrap_or_else(|| "none".into())
    )?;
    Ok(())
}

fn replay(
    db: &dyn DeviceView,
    arch: &dyn Arch,
    packed: &PackedDesign,
    lib: TechLibrary,
    sdc: &SdcConstraints,
    threads: usize,
) -> Result<()> {
    let delay = DelayTable::build(db, arch);
    let clocks = resolve_clock_periods(arch, &packed.netlist, sdc);
    let placer = AnalyticalPlacer::default();
    let swapper = PhysicalPinSwapper::with_library(lib);
    let mut router = RouterCtx::with_delay_table(db, arch, delay.clone(), threads);
    let mut out = io::stdout().lock();
    writeln!(
        out,
        "seed,place_ms,hpwl,pre_swap_wns_ps,pre_period_ps,post_swap_wns_ps,post_period_ps,rudy_max,rudy_top1_mean,status,route_ms,route_iters,heap_pops,total_pips,routed_wns_ps,fixable_wns_ps,same_clock_tns_ps,reg_fmax_mhz,reg_period_ps,whs_ps,unconstrained,unmatched_clocks"
    )?;
    let mut scores = Vec::new();
    for seed in 1..=8 {
        let t = Instant::now();
        let state = match placer.place_with_options_and_delay(
            db,
            arch,
            packed,
            seed,
            &BTreeMap::new(),
            &clocks,
            &delay,
        ) {
            Ok(s) => s,
            Err(err) => {
                writeln!(io::stderr(), "seed {seed}: {err}")?;
                writeln!(
                    out,
                    "{seed},{},,,,,,,,place_failed,,,,,,,,,,,,",
                    t.elapsed().as_millis()
                )?;
                continue;
            }
        };
        let place = t.elapsed().as_millis();
        let hpwl = state.hpwl(db, &packed.netlist);
        let estimate =
            |p| placement_wns_and_period_with_delay(db, arch, p, &state, &clocks, &delay);
        let (pre, pre_period) = estimate(packed);
        let (peak, top) = demand(db, arch, &packed.netlist, &state);
        // Match the initial route in place_route_and_refine_with_config. Never
        // feed a seed's mutated pin assignments to another placement.
        let mut candidate = packed.clone();
        let mut pr = state.to_placed_routed();
        swapper.assign_pins_preroute_with_delay(db, arch, &mut candidate, &pr, &delay);
        let (post, post_period) = estimate(&candidate);
        let mut score = Score {
            seed,
            hpwl,
            pre: (pre, pre_period),
            post: (post, post_period),
            peak,
            top,
            routed: None,
        };
        let optional = |v: Option<i32>| v.map(|x| x.to_string()).unwrap_or_default();
        write!(
            out,
            "{seed},{place},{hpwl},{},{pre_period},{},{post_period},{peak:.6},{top:.6},",
            optional(pre),
            optional(post)
        )?;
        let (mut nets, sinks) = placement_sink_criticality_with_clocks_and_delay(
            db, arch, &candidate, &state, &clocks, &delay,
        );
        nets.retain(|_, c| *c >= 600);
        let free = swapper.collect_free_lut_pins(db, arch, &candidate, &pr, &nets, 700);
        let t = Instant::now();
        let result = router.route(
            RouteTarget::new(db, arch, &candidate),
            &mut pr,
            Criticality::new(&nets, &sinks),
            RouteOptions::new(32).parallel(true).free_pins(&free),
        );
        let route = t.elapsed().as_millis();
        if let Err(RouteError::Unroutable(net, iters)) = result {
            writeln!(io::stderr(), "seed {seed}: unroutable {net:?}")?;
            scores.push(score);
            writeln!(out, "unroutable,{route},{iters},,,,,,,,,,")?;
            continue;
        }
        result?;
        swapper.apply_chosen_pin_moves(&mut candidate, &router.take_pin_moves());
        archcheck(db, arch, &candidate, &pr)?;
        let r = StaEngine::default().full_analyze(db, arch, &candidate, &pr, sdc)?;
        let stats = router.last_stats();
        writeln!(
            out,
            "ok,{route},{},{},{},{},{},{},{},{},{},{},{}",
            stats.iterations,
            stats.heap_pops,
            pr.total_pips(),
            r.wns_ps,
            r.fixable_wns_ps,
            r.same_clock_tns_ps,
            r.reg_to_reg_fmax_mhz,
            r.worst_reg_period_ps,
            r.whs_ps,
            r.unconstrained_endpoints,
            r.unmatched_clocks.len()
        )?;
        score.routed = Some((r.fixable_wns_ps, r.worst_reg_period_ps));
        scores.push(score);
    }
    if packed.netlist.cells.len()
        < FlowConfig::from_effort(Effort::Default, threads).single_seed_cell_threshold
    {
        writeln!(io::stderr(), "Production uses only seed 1 for this design.")?;
    }
    for budget in [2, 4, 8] {
        summarize(&scores, budget)?;
    }
    if !scores.iter().any(|s| s.routed.is_some()) {
        return Err("no seed routed".into());
    }
    Ok(())
}
