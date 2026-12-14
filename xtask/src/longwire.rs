//! Compare two verified routes on a GW1N-9C C6/I5 characterization fixture.
use siloom_arch_gowin::{
    GowinArch, GowinCst, GowinDevice, GowinEmitter, GowinFuseDb, GowinPacker, gowin_tech_library,
    promote_global_clocks,
};
use siloom_cli::targets::gowin_wire_resolver;
use siloom_flow::{Effort, place_route_and_refine, td_candidate_better};
use siloom_ir::Netlist;
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_physdb::{DelayPair, DelayPs, PackedDesign, PipId, WireId};
use siloom_sta::SdcConstraints;
use siloom_synth::generic::GenericDff;
use siloom_verify::verify_gowin_pnr_json;
use std::{collections::BTreeMap, fs};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

// Only the registered enable bank with the most characterized CE0 sinks
// competes for the one available channel. No user-supplied net name.
fn bank(device: &GowinDevice, packed: &PackedDesign) -> Option<Vec<(u16, u16)>> {
    let nl = &packed.netlist;
    nl.nets
        .iter()
        .filter_map(|net| {
            let driver = net.driver.as_ref()?;
            if net.is_clock || net.users.is_empty() || nl.interner.resolve(driver.port) != "Q" {
                return None;
            }
            GenericDff::parse(nl.cell_kind(driver.cell))?;
            net.users
                .iter()
                .map(|u| {
                    GenericDff::parse(nl.cell_kind(u.cell))?;
                    let bel = &device.bels[packed.fixed_bels.get(&u.cell)?.0 as usize];
                    let (x, y) = (bel.coord.x, bel.coord.y);
                    (nl.interner.resolve(u.port) == "CE"
                        && bel.name == "DFF0"
                        && (7..=24).contains(&x)
                        && matches!(y,10..=17 | 19..=26))
                    .then_some((x, y))
                })
                .collect::<Option<Vec<_>>>()
        })
        .max_by_key(Vec::len)
}

// Apycula has the switches but omits fixed links between local wire names.
// Restrict only the experimental graph. Never archive it or reuse its PIP IDs.
fn connect_lw0(device: &mut GowinDevice, sites: &[(u16, u16)]) -> Result<()> {
    if device.family_code != "GW1N-9C" || device.meta.speed_grade != "C6/I5" {
        return Err("uncharacterized device or speed grade".into());
    }
    let feed = device
        .pips
        .iter()
        .find(|p| p.tile.x == 26 && p.tile.y == 18 && p.dst_local == "CLK2")
        .ok_or("missing R19C27 CLK2")?
        .dst;
    let mut switches = BTreeMap::new();
    for (i, p) in device.pips.iter().enumerate() {
        if matches!(
            p.dst_local.as_str(),
            "LWT0" | "LWB0" | "LT02" | "LBO0" | "CE0"
        ) && matches!(p.src_local.as_str(), "UNK159" | "SS00" | "LT01" | "LB01")
        {
            switches.insert(
                (p.tile.x, p.tile.y, p.dst_local.clone(), p.src_local.clone()),
                i,
            );
        }
    }
    let mut selected = BTreeMap::new();
    let mut link = |x, y, dst: &str, src: &str, from: WireId, min, max| -> Result<WireId> {
        let i = *switches
            .get(&(x, y, dst.to_owned(), src.to_owned()))
            .ok_or_else(|| format!("missing X{x}Y{y}/{dst}/{src}"))?;
        let p = &mut device.pips[i];
        selected.insert(p.dst, i);
        p.src = from;
        p.delay = DelayPair {
            min: DelayPs(min),
            max: DelayPs(max),
        };
        Ok(p.dst)
    };
    // C6/I5 glbsrc SCLK arcs, in ps. A single tap covers four columns.
    for &(col, y) in sites {
        let (x, spine, edge) = if y < 18 {
            (27, "LWT0", 0)
        } else {
            (28, "LWB0", 28)
        };
        let trunk = link(x, 9, spine, "UNK159", feed, 149, 214)?;
        let tap_x = ((col + 2) / 4) * 4 - 1;
        let tap = link(tap_x, edge, "LT02", "SS00", trunk, 717 + 292, 984 + 414)?;
        let branch = link(tap_x, y, "LBO0", "LT01", tap, 69, 102)?;
        link(col, y, "CE0", "LB01", branch, 56, 80)?;
    }
    let mut i = 0;
    device.pips.retain(|p| {
        let keep = selected.get(&p.dst).is_none_or(|&choice| choice == i);
        i += 1;
        keep
    });
    for edges in &mut device.wire_downhill {
        edges.clear();
    }
    for (i, p) in device.pips.iter().enumerate() {
        device.wire_downhill[p.src.0 as usize].push(PipId(i as u32));
    }
    Ok(())
}

pub fn compare(db: String, json: String, cst: String) -> Result<()> {
    let raw = fs::read(db)?;
    let mut device =
        GowinDevice::from_apycula_msgpack_xz(&raw, "GW1N-9C", "GW1NR-LV9QN88PC6/I5", None)?;
    let fuses = GowinFuseDb::open("GW1N-9C", &raw)?;
    let mut nl = Netlist::from_yosys_json(&fs::read_to_string(json)?, None)?;
    promote_global_clocks(&device, &mut nl)?;
    let cst = GowinCst::parse(&fs::read_to_string(cst)?)?;
    let packed = GowinPacker {
        device: &device,
        cst: &cst,
    }
    .pack(&nl, &device)?;
    let sites =
        bank(&device, &packed).ok_or("no eligible registered enable with fixed CE0 sinks")?;
    let measure = |device: &GowinDevice, label: &str, expected: usize| -> Result<_> {
        let out = place_route_and_refine(
            device,
            &GowinArch::from_device(device),
            packed.clone(),
            gowin_tech_library(),
            &SdcConstraints::default(),
            Effort::Default,
            4,
        )?;
        let emitter = GowinEmitter { device };
        let json = emitter.emit_config(device, &out.legal)?;
        let resolver = gowin_wire_resolver(device, out.pr());
        let verdict = verify_gowin_pnr_json(&nl, &json, None, Some(&resolver));
        if !verdict.is_fully_verified() {
            return Err(format!("{label}: {verdict:?}").into());
        }
        let config = emitter.configure(device, &out.legal, &fuses)?;
        siloom_verify::gowin::check_fs("GW1N-9C", &config.fs()?, config.logic(), config.ram())?;
        let sinks = out
            .pr()
            .net_pips
            .values()
            .flatten()
            .filter(|id| {
                let p = &device.pips[id.0 as usize];
                p.dst_local == "CE0" && p.src_local == "LB01"
            })
            .count();
        if sinks != expected {
            return Err(format!("expected {expected} LW0 sinks, found {sinks}").into());
        }
        let pips = out.pr().total_pips();
        println!(
            "{label}: LW0 sinks={sinks} pips={pips} reg_fmax={}MHz",
            out.report.reg_to_reg_fmax_mhz
        );
        Ok((out.report, pips, out.hpwl))
    };
    let (base, bp, bh) = measure(&device, "fabric", 0)?;
    connect_lw0(&mut device, &sites)?;
    let (alt, ap, ah) = measure(&device, "LW0", sites.len())?;
    let winner = if td_candidate_better(&alt, ap, ah, &base, bp, bh) {
        "LW0"
    } else {
        "fabric"
    };
    println!("selected {winner}");
    Ok(())
}
