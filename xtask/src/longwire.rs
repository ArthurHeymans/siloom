//! Compare fabric and a characterized long-wire route on a fixed enable bank.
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

#[derive(Clone, Copy)]
enum Channel {
    NanoLw0,
    PrimerLw0,
    PrimerLw1,
}

impl Channel {
    fn sink(self) -> &'static str {
        match self {
            Self::NanoLw0 | Self::PrimerLw0 => "LB01",
            Self::PrimerLw1 => "LB11",
        }
    }
    fn name(self) -> &'static str {
        match self {
            Self::NanoLw0 | Self::PrimerLw0 => "LW0",
            Self::PrimerLw1 => "LW1",
        }
    }
}

// Only the registered enable bank with the most characterized CE0 sinks
// competes for the one available channel. No user-supplied net name.
fn bank(device: &GowinDevice, packed: &PackedDesign, channel: Channel) -> Option<Vec<(u16, u16)>> {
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
                        && (match channel {
                            Channel::NanoLw0 => 7..=24,
                            Channel::PrimerLw0 | Channel::PrimerLw1 => 9..=24,
                        })
                        .contains(&x)
                        && matches!(y,10..=17 | 19..=26))
                    .then_some((x, y))
                })
                .collect::<Option<Vec<_>>>()
        })
        .max_by_key(Vec::len)
}

// Apycula has the switches but omits fixed links between local wire names.
// Restrict only the experimental graph. Never archive it or reuse its PIP IDs.
fn connect(device: &mut GowinDevice, sites: &[(u16, u16)], channel: Channel) -> Result<()> {
    let (feed_x, feed_y) = match channel {
        Channel::NanoLw0 => (26, 18),
        Channel::PrimerLw0 => (0, 25),
        Channel::PrimerLw1 => (26, 27),
    };
    let feed = device
        .pips
        .iter()
        .find(|p| p.tile.x == feed_x && p.tile.y == feed_y && p.dst_local == "CLK2")
        .ok_or("missing CLK2 feed")?
        .dst;
    let mut switches = BTreeMap::new();
    for (i, p) in device.pips.iter().enumerate() {
        if matches!(
            p.dst_local.as_str(),
            "LWT0" | "LWT1" | "LWB0" | "LT02" | "LT00" | "LBO0" | "CE0"
        ) && matches!(
            p.src_local.as_str(),
            "UNK159" | "UNK157" | "UNK164" | "SS00" | "LT01" | "LB01" | "LB11"
        ) {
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
    // glbsrc SCLK arcs in ps. The two parts stagger the taps differently.
    for &(col, y) in sites {
        if !matches!(channel, Channel::NanoLw0) {
            // GW2A-18C C8/I7: Education 1.9.11.03 uses a common top
            // selector for both left regions. R19 has LT00, not LT02.
            let (trunk, tap_x) = if matches!(channel, Channel::PrimerLw1) {
                (
                    link(27, 27, "LWT1", "UNK157", feed, 99, 143)?,
                    ((col - 1) / 4) * 4 + 2,
                )
            } else {
                (
                    link(27, 27, "LWT0", "UNK164", feed, 99, 143)?,
                    ((col + 2) / 4) * 4 - 1,
                )
            };
            let (edge, dst) = if y < 18 { (0, "LT02") } else { (18, "LT00") };
            let tap = link(tap_x, edge, dst, "SS00", trunk, 478 + 195, 656 + 276)?;
            let branch = link(tap_x, y, "LBO0", "LT01", tap, 46, 68)?;
            link(col, y, "CE0", channel.sink(), branch, 37, 53)?;
            continue;
        }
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

pub fn compare(db: &str, json: &str, cst: &str, output: Option<&String>) -> Result<()> {
    let family = std::path::Path::new(db)
        .file_name()
        .and_then(|f| f.to_str())
        .and_then(|f| f.strip_suffix(".msgpack.xz"))
        .ok_or("expected FAMILY.msgpack.xz")?;
    let (part, channels): (_, &[Channel]) = match family {
        "GW1N-9C" => ("GW1NR-LV9QN88PC6/I5", &[Channel::NanoLw0]),
        "GW2A-18C" => (
            "GW2A-LV18PG256C8/I7",
            &[Channel::PrimerLw1, Channel::PrimerLw0],
        ),
        _ => return Err("uncharacterized device".into()),
    };
    let raw = fs::read(db)?;
    let device = GowinDevice::from_apycula_msgpack_xz(&raw, family, part, None)?;
    let fuses = GowinFuseDb::open(family, &raw)?;
    let mut nl = Netlist::from_yosys_json(&fs::read_to_string(json)?, None)?;
    promote_global_clocks(&device, &mut nl)?;
    let cst = GowinCst::parse(&fs::read_to_string(cst)?)?;
    let packed = GowinPacker {
        device: &device,
        cst: &cst,
    }
    .pack(&nl, &device)?;
    let measure = |device: &GowinDevice, label: &str, sink: &str, expected: usize| -> Result<_> {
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
        let image = config.fs()?;
        siloom_verify::gowin::check_fs(family, &image, config.logic(), config.ram())?;
        let sinks = out
            .pr()
            .net_pips
            .values()
            .flatten()
            .filter(|id| {
                let p = &device.pips[id.0 as usize];
                p.dst_local == "CE0" && p.src_local == sink
            })
            .count();
        if sinks != expected {
            return Err(format!("expected {expected} long-wire sinks, found {sinks}").into());
        }
        if let Some(dir) = output {
            fs::create_dir_all(dir)?;
            fs::write(std::path::Path::new(dir).join(format!("{label}.fs")), image)?;
        }
        let pips = out.pr().total_pips();
        println!(
            "{label}: long-wire sinks={sinks} pips={pips} reg_fmax={}MHz",
            out.report.reg_to_reg_fmax_mhz
        );
        Ok((out.report, pips, out.hpwl))
    };
    let mut best = measure(&device, "fabric", channels[0].sink(), 0)?;
    let mut winner = "fabric";
    for &channel in channels {
        let sites = bank(&device, &packed, channel)
            .ok_or("no eligible registered enable with fixed CE0 sinks")?;
        let mut candidate = device.clone();
        connect(&mut candidate, &sites, channel)?;
        let alt = measure(&candidate, channel.name(), channel.sink(), sites.len())?;
        if td_candidate_better(&alt.0, alt.1, alt.2, &best.0, best.1, best.2) {
            best = alt;
            winner = channel.name();
        }
    }
    println!("selected {winner}");
    Ok(())
}
