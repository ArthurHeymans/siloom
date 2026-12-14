//! Compare fabric and characterized long-wire routes on a fixed enable bank.
use siloom_arch_gowin::{
    GowinArch, GowinCst, GowinDb, GowinDevice, GowinEmitter, GowinFuseDb, GowinPacker,
    gowin_tech_library,
    longwire::{EnableBank, LongWireView},
    promote_global_clocks,
};
use siloom_cli::targets::gowin_wire_resolver;
use siloom_flow::{Effort, place_route_and_refine};
use siloom_ir::Netlist;
use siloom_pack::{BitstreamEmitter, Packer};
use siloom_sta::SdcConstraints;
use siloom_verify::verify_gowin_pnr_json;
use std::{fs, path::Path, sync::Arc};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

pub fn compare(db: &str, json: &str, cst: &str, output: Option<&String>) -> Result<()> {
    let family = Path::new(db)
        .file_name()
        .and_then(|f| f.to_str())
        .and_then(|f| f.strip_suffix(".msgpack.xz"))
        .ok_or("expected FAMILY.msgpack.xz")?;
    let part = match family {
        "GW1N-9C" => "GW1NR-LV9QN88PC6/I5",
        "GW2A-18C" => "GW2A-LV18PG256C8/I7",
        _ => return Err("uncharacterized device".into()),
    };
    let raw = fs::read(db)?;
    let base: Arc<dyn GowinDb> = Arc::new(GowinDevice::from_apycula_msgpack_xz(
        &raw, family, part, None,
    )?);
    let fuses = GowinFuseDb::open(family, &raw)?;
    let mut nl = Netlist::from_yosys_json(&fs::read_to_string(json)?, None)?;
    promote_global_clocks(base.as_ref(), &mut nl)?;
    let cst = GowinCst::parse(&fs::read_to_string(cst)?)?;
    let packed = GowinPacker {
        device: base.as_ref(),
        cst: &cst,
    }
    .pack(&nl, base.as_ref())?;
    let bank = EnableBank::fixed(base.as_ref(), &packed)
        .ok_or("no eligible registered enable with fixed CE0 sinks")?;
    let measure = |device: &dyn GowinDb, label: &str, view: Option<&LongWireView>| -> Result<_> {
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
        if view.is_some_and(|v| !v.used_by(&out.legal, &bank)) {
            return Err(format!("incomplete {label} route").into());
        }
        if let Some(dir) = output {
            fs::create_dir_all(dir)?;
            fs::write(Path::new(dir).join(format!("{label}.fs")), image)?;
        }
        let sinks = if view.is_some() { bank.sinks() } else { 0 };
        println!(
            "{label}: long-wire sinks={sinks} pips={} reg_fmax={}MHz",
            out.pr().total_pips(),
            out.report.reg_to_reg_fmax_mhz
        );
        Ok(out)
    };
    let mut best = measure(base.as_ref(), "fabric", None)?;
    let mut winner = "fabric";
    for &channel in bank.channels() {
        let candidate = LongWireView::new(base.clone(), &bank, channel)?;
        let alt = measure(&candidate, channel.name(), Some(&candidate))?;
        if alt.improves_on(&best) {
            best = alt;
            winner = channel.name();
        }
    }
    println!("selected {winner}");
    Ok(())
}
