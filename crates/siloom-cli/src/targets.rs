//! Per-architecture configuration that combines architecture crates with the
//! vendor-neutral frontend and verifier.

use siloom_arch_gowin::{
    GowinDb, gowin_explicit_io_pad_ports, gowin_primitive_stub_list, gowin_tech_library,
};
use siloom_arch_ice40::{ice40_primitive_stub_list, ice40_tech_library};
use siloom_frontend::{FrontendOptions, TargetCapabilities};
use siloom_physdb::{BelId, DeviceView, PlacedRouted};
use siloom_verify::MapWireResolver;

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
            alu_carry_chains: true,
            ..TargetCapabilities::default()
        },
        black_box_stubs: owned_stubs(ice40_primitive_stub_list()),
        ..FrontendOptions::default()
    }
}

/// Frontend options used by `siloom gowin --sv`: Gowin tech library, explicit
/// IO buffers, all target-assisted lowering, and Gowin primitive stubs.
///
/// With `device`, DSP and `RAM16SDP4` inference is limited to the hard blocks
/// that device has; with `None`, it is unlimited.
pub fn gowin_frontend_options(device: Option<&dyn DeviceView>) -> FrontendOptions {
    let bel_count = |kind: &str| {
        device.map_or(usize::MAX, |view| {
            (0..view.num_bels())
                .filter(|&i| view.bel_kind(BelId(i as u32)) == Some(kind))
                .count()
        })
    };
    FrontendOptions {
        lib: gowin_tech_library(),
        single_unit: true,
        io_buffers: Some(("IBUF".into(), "OBUF".into())),
        iobuf_kind: Some("IOBUF".into()),
        blast_memories_up_to: 256,
        target: TargetCapabilities {
            max_dsp_mult9x9: bel_count("MULT9X9"),
            max_dsp_mult18x18: bel_count("MULT18X18"),
            infer_ram16: bel_count("RAM16SDP4") > 0,
            ..TargetCapabilities::all()
        },
        black_box_stubs: owned_stubs(gowin_primitive_stub_list()),
        explicit_io_pad_ports: gowin_explicit_io_pad_ports(),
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
