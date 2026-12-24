//! Per-architecture configuration that combines architecture crates with the
//! vendor-neutral frontend and verifier.

use siloom_arch_gowin::{
    GowinArch, GowinDb, gowin_explicit_io_pad_ports, gowin_primitive_stub_list, gowin_tech_library,
};
use siloom_arch_ice40::{ice40_primitive_stub_list, ice40_tech_library};
use siloom_flow::PnrOutcome;
use siloom_frontend::{Budget, DspBudget, FrontendOptions, TargetCapabilities};
use siloom_ir::{NetId, Netlist, PortDir, Signal};
use siloom_physdb::{BelId, DeviceView, PackedDesign, PlacedRouted};
use siloom_sta::SdcConstraints;
use siloom_synth::generic::GenericDff;
use siloom_verify::{BoundaryMap, MapWireResolver};
use std::collections::{BTreeMap, BTreeSet};
use std::num::NonZeroUsize;
use std::sync::Arc;
use std::time::Instant;

fn owned_stubs(stubs: &[(&str, &str)]) -> Vec<(String, String)> {
    stubs
        .iter()
        .map(|&(name, src)| (name.to_owned(), src.to_owned()))
        .collect()
}

/// Frontend options used by `siloom ice40 --sv`: iCE40 tech library, carry
/// chains, and `SB_*` primitive stubs.
pub fn ice40_frontend_options() -> FrontendOptions {
    FrontendOptions {
        lib: ice40_tech_library(),
        single_unit: true,
        target: TargetCapabilities {
            alu_carry_chains: NonZeroUsize::new(5),
            ..TargetCapabilities::default()
        },
        black_box_stubs: owned_stubs(ice40_primitive_stub_list()),
        ..FrontendOptions::default()
    }
}

/// Frontend options used by `siloom prove` and `siloom diff`: sources are read
/// as for a build, and the primitives of every vendor are black boxes.
pub fn prove_frontend_options(blast_memories_up_to: usize) -> FrontendOptions {
    let mut black_box_stubs = owned_stubs(ice40_primitive_stub_list());
    black_box_stubs.extend(owned_stubs(gowin_primitive_stub_list()));
    FrontendOptions {
        single_unit: true,
        blast_memories_up_to,
        black_box_stubs,
        ..FrontendOptions::default()
    }
}

/// Frontend options used by `siloom gowin --sv`: Gowin tech library, explicit
/// IO buffers, all target-assisted lowering, and Gowin primitive stubs.
///
/// With `device`, DSP and `RAM16SDP4` inference is limited to the hard blocks
/// that device has; with `None`, it is unlimited.
pub fn gowin_frontend_options(device: Option<&dyn DeviceView>) -> FrontendOptions {
    let bel_count = |view: &dyn DeviceView, kind: &str| {
        (0..view.num_bels())
            .filter(|&i| view.bel_kind(BelId(i as u32)) == Some(kind))
            .count()
    };
    let (dsp, infer_ram16) = match device {
        None => (TargetCapabilities::all().dsp, true),
        Some(view) => {
            let (n9, n18) = (bel_count(view, "MULT9X9"), bel_count(view, "MULT18X18"));
            // On GW1N/GW2A each MULT18X18 slot doubles as two MULT9X9 slots,
            // which shows as exactly twice as many MULT9X9 BELs. A `.gwdb`
            // may list the two kinds independently.
            let dsp = if n18 > 0 && n9 == 2 * n18 {
                DspBudget::Shared {
                    mult18x18_slots: Budget::at_most(n18),
                }
            } else {
                DspBudget::Separate {
                    mult9x9: Budget::at_most(n9),
                    mult18x18: Budget::at_most(n18),
                }
            };
            (dsp, bel_count(view, "RAM16SDP4") > 0)
        }
    };
    FrontendOptions {
        lib: gowin_tech_library(),
        single_unit: true,
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        blast_memories_up_to: 256,
        target: TargetCapabilities {
            alu_carry_chains: NonZeroUsize::new(7),
            dsp,
            infer_ram16,
            ..TargetCapabilities::all()
        },
        black_box_stubs: owned_stubs(gowin_primitive_stub_list()),
        explicit_io_pad_ports: gowin_explicit_io_pad_ports(),
        clock_output_ports: vec![
            ("rPLL".into(), "CLKOUT".into()),
            ("PLLVR".into(), "CLKOUT".into()),
            ("PLLA".into(), "CLKOUT".into()),
        ],
        ..FrontendOptions::default()
    }
}

/// Wire/PIP tables for full `ROUTING` verification of Gowin PNR JSON, taken
/// from `device` for the BELs and PIPs used by `pr`. Gowin's dedicated
/// constant roots are the wires named `*/VSS` (GND) and `*/VCC`.
pub fn gowin_wire_resolver(device: &dyn GowinDb, pr: &PlacedRouted) -> MapWireResolver {
    let mut resolver = MapWireResolver::default();
    let note_const = |resolver: &mut MapWireResolver, wire: &str| {
        if wire.ends_with("/VSS") {
            resolver.add_const_wire(wire, false);
        } else if wire.ends_with("/VCC") {
            resolver.add_const_wire(wire, true);
        }
    };
    for &bel in pr.cell_to_bel.values() {
        let Some(t) = device.bel_coord(bel) else {
            continue;
        };
        let bel_full = format!("X{}Y{}/{}", t.x, t.y, device.bel_name(bel));
        for (pin_name, wire) in device.bel_pins(bel) {
            let wire = device.wire_name(wire);
            note_const(&mut resolver, &wire);
            resolver.add_bel_pin(&bel_full, pin_name, &wire);
        }
    }
    for &pip in pr.net_pips.values().flatten() {
        if let (Some(src), Some(dst)) = (device.pip_src(pip), device.pip_dst(pip)) {
            let (src, dst) = (device.wire_name(src), device.wire_name(dst));
            note_const(&mut resolver, &src);
            note_const(&mut resolver, &dst);
            resolver.add_pip(&device.pip_name(pip), &src, &dst);
        }
    }
    resolver
}

/// Register-correspondence hint for iCE40 `.asc` verification: maps each
/// flip-flop of `reference` (the netlist handed to the packer) to the
/// `(x, y, z)` logic cell that implements it.
///
/// Flip-flops are matched through their `Q` net, which the packer keeps:
/// a registered `ICESTORM_LC` drives the absorbed flip-flop's `Q` net on
/// `O`. (Its name cannot be used: an LC that also holds a carry is named
/// after the carry cell.) Block RAMs are matched by name: the packer names
/// each `ICESTORM_RAM` after its `SB_RAM40_4K*` cell, and the BEL sits on the
/// RAMB tile. The map is only a hint; a wrong entry makes verification fail,
/// never pass.
pub fn ice40_boundary_map(
    reference: &Netlist,
    packed: &PackedDesign,
    pr: &PlacedRouted,
    view: &dyn DeviceView,
) -> BoundaryMap {
    let output_net = |nl: &Netlist, cell: &siloom_ir::Cell, port: &str| {
        cell.ports.iter().find_map(|p| match p.signal {
            Signal::Net(n) if p.dir == PortDir::Output && nl.interner.resolve(p.port) == port => {
                Some(n)
            }
            _ => None,
        })
    };
    let flop_by_q: BTreeMap<NetId, &str> = reference
        .cells
        .iter()
        .filter(|c| {
            let kind = reference.interner.resolve(c.kind);
            kind.starts_with("SB_DFF") || GenericDff::parse(kind).is_some()
        })
        .filter_map(|c| Some((output_net(reference, c, "Q")?, c.hier_name.as_str())))
        .collect();

    let nl = &packed.netlist;
    let mut map = BoundaryMap::new();
    for lc in nl.cells_of_kind("ICESTORM_LC") {
        if !siloom_ir::param::get_flag(&lc.params, "DFF_ENABLE") {
            continue;
        }
        let Some(q) = output_net(nl, lc, "O") else {
            continue;
        };
        let Some(&flop) = flop_by_q.get(&q) else {
            continue;
        };
        // The packer keeps net identities; double-check by name.
        if reference.nets.get(q.0 as usize).map(|n| &n.hier_name) != Some(&nl.nets[q].hier_name) {
            continue;
        }
        if let Some(&bel) = pr.cell_to_bel.get(&lc.id)
            && let (Some(coord), Some(z)) = (view.bel_coord(bel), view.bel_z(bel))
            && let Ok(z) = u8::try_from(z)
        {
            map.insert(flop, (coord.x, coord.y, z));
        }
    }
    let ref_rams: BTreeSet<&str> = reference
        .cells
        .iter()
        .filter(|c| {
            reference
                .interner
                .resolve(c.kind)
                .starts_with("SB_RAM40_4K")
        })
        .map(|c| c.hier_name.as_str())
        .collect();
    for ram in nl.cells_of_kind("ICESTORM_RAM") {
        if ref_rams.contains(ram.hier_name.as_str())
            && let Some(&bel) = pr.cell_to_bel.get(&ram.id)
            && let Some(coord) = view.bel_coord(bel)
        {
            map.insert_ram(ram.hier_name.clone(), (coord.x, coord.y));
        }
    }
    map
}

/// Compare Gowin long-wire enable feeds against the same placed fabric solution.
/// Returns the winning device view to keep alive for verification, bitstream
/// emission, and reporting.
pub(crate) fn refine_gowin_enables(
    base: Arc<dyn GowinDb>,
    outcome: &mut PnrOutcome,
    arch: &GowinArch,
    sdc: &SdcConstraints,
    threads: usize,
) -> Arc<dyn GowinDb> {
    use siloom_arch_gowin::longwire::{EnableBank, LongWireView};
    let Some(bank) = EnableBank::placed(base.as_ref(), &outcome.legal) else {
        return base;
    };
    let started = Instant::now();
    let mut best = None;
    for &channel in bank.channels() {
        let trial = || -> Result<_, Box<dyn std::error::Error>> {
            let view = LongWireView::new(base.clone(), &bank, channel)?;
            let candidate = outcome.reroute_on(&view, arch, bank.net(), sdc, threads)?;
            if !view.used_by(&candidate.legal, &bank) {
                return Err("incomplete long-wire route".into());
            }
            Ok((view, candidate))
        };
        match trial() {
            Ok((view, candidate)) => {
                let incumbent = best.as_ref().map(|(_, _, out)| out).unwrap_or(outcome);
                if candidate.improves_on(incumbent) {
                    best = Some((channel, view, candidate));
                }
            }
            Err(err) => {
                outcome
                    .diagnostics
                    .push(format!("{} candidate rejected: {err}", channel.name()));
            }
        }
    }
    let (name, device): (_, Arc<dyn GowinDb>) = match best {
        Some((channel, view, out)) => {
            *outcome = out;
            (channel.name(), Arc::new(view))
        }
        None => ("fabric", base),
    };
    outcome.timings.refine_ms += started.elapsed().as_millis();
    outcome
        .diagnostics
        .push(format!("selected {name} for {} enable sinks", bank.sinks()));
    device
}

/// Decode a native Gowin image and check it against the fuses it came from.
pub fn check_gowin_fs(
    family: &str,
    image: &str,
    config: &siloom_arch_gowin::GowinConfig,
) -> Result<(), siloom_verify::VerifyError> {
    let contents = siloom_verify::gowin::FsContents {
        logic: config.logic(),
        ram: config.ram(),
        ram_columns: config.ram_columns(),
        slots: config.slots(),
    };
    siloom_verify::gowin::check_fs(family, image, contents)
}
