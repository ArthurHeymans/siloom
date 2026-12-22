//! Pure-Rust FPGA Interchange Format (IF) architecture backend for Siloom
//! (RapidWright / Xilinx 7-series / UltraScale+ / Versal `xcvc1902` north star).
//!
//! Provides:
//! - [`capnp_wire`]: zero-external-codegen pure-Rust Cap'n Proto wire-format reader
//!   supporting unpacked and packed multi-segment streams with fail-closed bounds checks.
//! - [`InterchangeDevice`]: `DeviceView` implementation + JSON, Cap'n Proto, and
//!   `siloom_archive::ChipArchive` (`rkyv`) round-trip conversions.
//! - [`InterchangeArch`]: `Arch` timing tables and O(1) tile-local control-set legality.
//! - [`InterchangeXdc`] + [`InterchangePacker`]: XDC `PACKAGE_PIN` constraint parsing,
//!   `IOB` BEL locking, and `LUT` + `FDRE` slice packing.
//! - [`InterchangeEmitter`]: FPGA Interchange `PhysicalNetlist` JSON emitter.

pub mod arch;
pub mod capnp_wire;
pub mod device;
pub mod emit;
pub mod pack;
pub mod xdc;

pub use arch::InterchangeArch;
pub use capnp_wire::{CapnpError, ListReader, MessageBuilder, MessageReader, StructReader};
pub use device::{
    InterchangeBel, InterchangeDevice, InterchangeError, InterchangeNode, InterchangePip,
    InterchangeSite, InterchangeTile, LogicalNetlistRecord, PackagePin, TileWire,
};
pub use emit::InterchangeEmitter;
pub use pack::InterchangePacker;
pub use xdc::{InterchangeXdc, XdcError};

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_archive::{LoadedArchive, fnv1a_bytes};
    use siloom_ir::{Netlist, PortDir, Signal};
    use siloom_pack::{BitstreamEmitter, PackError, Packer};
    use siloom_physdb::{
        Arc, ArcStart, Arch, BelId, DelayPs, DeviceView, PipId, TileBelIndex, WireId, archcheck,
    };
    use siloom_place::{AnalyticalPlacer, Placer};
    use siloom_route::{Criticality, RouteTarget, route_once};
    use std::collections::BTreeMap;

    #[test]
    fn strict_timing_lists_carry_select_and_data_arcs() {
        use siloom_physdb::Arch;
        let arch = crate::InterchangeArch;
        for (in_port, out_port) in [("S0", "O0"), ("DI3", "CO3"), ("CI", "CO7")] {
            assert!(
                arch.arc("CARRY8", ArcStart::Pin(in_port), out_port)
                    .is_characterized(),
                "CARRY8 {in_port} -> {out_port}"
            );
        }
        assert!(matches!(
            arch.arc("CARRY8", ArcStart::Pin("BOGUS"), "O0"),
            Arc::Unlisted(_)
        ));
    }

    #[test]
    fn capnp_unpacked_and_packed_multisegment_roundtrip() {
        let mut mb = MessageBuilder::new();
        let seg1 = mb.add_segment();

        // Root struct in segment 0: 1 data word, 4 pointers.
        let root = mb.init_root(1, 4);
        mb.set_u16(root, 0, 12);
        mb.set_u16(root, 1, 24);
        mb.set_u32(root, 1, 0x1234_5678);
        mb.set_text(0, root.ptr_word, "xcvc1902");
        mb.set_text_list(0, root.ptr_word + 1, &["SLICE", "LUT6", "FDRE"]);
        mb.set_u32_list(0, root.ptr_word + 2, &[10, 20, 30, 40, 50]);

        // Cross-segment far pointer from segment 0 to segment 1.
        let far_child = mb.alloc_far_struct(0, root.ptr_word + 3, seg1, 1, 1);
        mb.set_i32(far_child, 0, -42);
        mb.set_bool(far_child, 32, true);
        mb.set_text(seg1, far_child.ptr_word, "far-segment-text");

        let unpacked = mb.to_unpacked_bytes();
        let packed = mb.to_packed_bytes().unwrap();
        assert!(packed.len() < unpacked.len());

        for msg in [
            MessageReader::from_unpacked(&unpacked).unwrap(),
            MessageReader::from_packed(&packed).unwrap(),
        ] {
            assert_eq!(msg.segment_count(), 2);
            let r = msg.root_struct().unwrap();
            assert_eq!(r.get_u16(0), 12);
            assert_eq!(r.get_u16(1), 24);
            assert_eq!(r.get_u32(1), 0x1234_5678);
            assert_eq!(r.get_text(0).unwrap(), "xcvc1902");

            let strs = r.get_list(1).unwrap().unwrap();
            assert_eq!(strs.len(), 3);
            assert_eq!(strs.get_text(0).unwrap(), "SLICE");
            assert_eq!(strs.get_text(1).unwrap(), "LUT6");
            assert_eq!(strs.get_text(2).unwrap(), "FDRE");

            let nums = r.get_list(2).unwrap().unwrap();
            assert_eq!(nums.len(), 5);
            for (i, expected) in [10, 20, 30, 40, 50].into_iter().enumerate() {
                assert_eq!(nums.get_u32(i).unwrap(), expected);
            }

            let fc = r.get_struct(3).unwrap().unwrap();
            assert_eq!(fc.get_i32(0), -42);
            assert!(fc.get_bool(32));
            assert_eq!(fc.get_text(0).unwrap(), "far-segment-text");
        }
    }

    #[test]
    fn capnp_fail_closed_on_malformed_inputs() {
        // Truncated header.
        assert!(matches!(
            MessageReader::from_unpacked(&[0, 0, 0]),
            Err(CapnpError::Truncated(_))
        ));
        // Huge segment count (above default limit and custom tight limit).
        let mut huge_segs = vec![0u8; 16];
        huge_segs[0..4].copy_from_slice(&(capnp_wire::DEFAULT_MAX_SEGMENTS as u32).to_le_bytes());
        assert!(matches!(
            MessageReader::from_unpacked(&huge_segs),
            Err(CapnpError::InvalidFraming(_))
        ));
        let mut ten_segs = vec![0u8; 16];
        ten_segs[0..4].copy_from_slice(&9u32.to_le_bytes());
        assert!(matches!(
            MessageReader::from_unpacked_with_limits(
                &ten_segs,
                capnp_wire::CapnpLimits {
                    max_segments: 4,
                    max_total_words: 1024,
                },
            ),
            Err(CapnpError::InvalidFraming(_))
        ));
        // Truncated payload.
        let mut trunc_payload = Vec::new();
        trunc_payload.extend_from_slice(&0u32.to_le_bytes()); // 1 segment
        trunc_payload.extend_from_slice(&10u32.to_le_bytes()); // 10 words promised
        trunc_payload.extend_from_slice(&[0u8; 16]); // only 2 words supplied
        assert!(matches!(
            MessageReader::from_unpacked(&trunc_payload),
            Err(CapnpError::Truncated(_))
        ));
        // Truncated packed zero-run.
        assert!(matches!(
            capnp_wire::unpack_stream(&[0x00]),
            Err(CapnpError::Truncated(_))
        ));
        // Truncated packed 0xFF literal word.
        assert!(matches!(
            capnp_wire::unpack_stream(&[0xFF, 1, 2, 3]),
            Err(CapnpError::Truncated(_))
        ));
        // Out-of-bounds struct pointer offset.
        let mut oob = Vec::new();
        oob.extend_from_slice(&0u32.to_le_bytes()); // 1 segment
        oob.extend_from_slice(&1u32.to_le_bytes()); // 1 word total
        // Struct pointer pointing +50 words ahead with 1 data word.
        let bad_ptr: u64 = (50u64 << 2) | (1u64 << 32);
        oob.extend_from_slice(&bad_ptr.to_le_bytes());
        let msg = MessageReader::from_unpacked(&oob).unwrap();
        assert!(matches!(
            msg.root_struct(),
            Err(CapnpError::OutOfBounds { .. })
        ));
        // Exact-boundary parity between unpacked and packed readers (1 header word + 1 payload word = 2 words).
        let packed_oob = capnp_wire::pack_stream(&oob).unwrap();
        let exact = capnp_wire::CapnpLimits {
            max_segments: 1,
            max_total_words: 2,
        };
        let too_small = capnp_wire::CapnpLimits {
            max_segments: 1,
            max_total_words: 1,
        };
        assert!(MessageReader::from_unpacked_with_limits(&oob, exact).is_ok());
        assert!(MessageReader::from_packed_with_limits(&packed_oob, exact).is_ok());
        assert!(matches!(
            MessageReader::from_unpacked_with_limits(&oob, too_small),
            Err(CapnpError::InvalidFraming(_))
        ));
        assert!(matches!(
            MessageReader::from_packed_with_limits(&packed_oob, too_small),
            Err(CapnpError::InvalidFraming(_))
        ));
        // Trailing-data parity: a 2-word frame plus an extra trailing word is rejected
        // by both unpacked and packed readers at the 2-word limit and at larger limits.
        let mut oob_trailing = oob.clone();
        oob_trailing.extend_from_slice(&0u64.to_le_bytes());
        let packed_trailing = capnp_wire::pack_stream(&oob_trailing).unwrap();
        let generous = capnp_wire::CapnpLimits {
            max_segments: 1,
            max_total_words: 8,
        };
        for lim in [exact, generous] {
            assert!(matches!(
                MessageReader::from_unpacked_with_limits(&oob_trailing, lim),
                Err(CapnpError::InvalidFraming(_))
            ));
            assert!(matches!(
                MessageReader::from_packed_with_limits(&packed_trailing, lim),
                Err(CapnpError::InvalidFraming(_))
            ));
        }
    }

    #[test]
    fn capnp_device_resources_and_logical_netlist_decode() {
        // Build a minimal DeviceResources Cap'n Proto message.
        let mut mb = MessageBuilder::new();
        let root = mb.init_root(1, 8);
        mb.set_u16(root, 0, 2);
        mb.set_u16(root, 1, 2);
        mb.set_text(0, root.ptr_word, "xcvc1902-mini");
        mb.set_text_list(
            0,
            root.ptr_word + 1,
            &[
                "CLE_X0Y0",   // 0
                "CLE",        // 1
                "SLICE_X0Y0", // 2
                "SLICEL",     // 3
                "A6LUT",      // 4
                "LUT6",       // 5
                "I0",         // 6
                "O",          // 7
                "W_I0",       // 8
                "W_O",        // 9
                "A1",         // 10
            ],
        );
        mb.set_text(0, root.ptr_word + 7, "VSVA2197");

        let tiles = mb.init_struct_list(0, root.ptr_word + 2, 1, 2, 0);
        mb.set_u32(tiles[0], 0, 0);
        mb.set_u32(tiles[0], 1, 1);
        mb.set_u16(tiles[0], 4, 0);
        mb.set_u16(tiles[0], 5, 0);

        let nodes = mb.init_struct_list(0, root.ptr_word + 4, 2, 2, 0);
        mb.set_u32(nodes[0], 0, 8);
        mb.set_u32(nodes[0], 1, 0);
        mb.set_u16(nodes[0], 4, 0);
        mb.set_u16(nodes[0], 5, 0);
        mb.set_u32(nodes[1], 0, 9);
        mb.set_u32(nodes[1], 1, 0);
        mb.set_u16(nodes[1], 4, 0);
        mb.set_u16(nodes[1], 5, 0);

        let bels = mb.init_struct_list(0, root.ptr_word + 3, 1, 4, 2);
        mb.set_u32(bels[0], 0, 0);
        mb.set_u32(bels[0], 1, 2);
        mb.set_u32(bels[0], 2, 3);
        mb.set_u32(bels[0], 3, 4);
        mb.set_u32(bels[0], 4, 5);
        mb.set_u16(bels[0], 10, 0);
        mb.set_u16(bels[0], 11, 0);
        mb.set_u16(bels[0], 12, 0);
        mb.set_u32_list(0, bels[0].ptr_word, &[6, 7]);
        mb.set_u32_list(0, bels[0].ptr_word + 1, &[0, 1]);

        let pips = mb.init_struct_list(0, root.ptr_word + 5, 1, 4, 0);
        mb.set_u32(pips[0], 0, 0);
        mb.set_u32(pips[0], 1, 1);
        mb.set_u32(pips[0], 2, 0);
        mb.set_u32(pips[0], 3, 9);
        mb.set_u32(pips[0], 4, 8);
        mb.set_i32(pips[0], 5, 30);
        mb.set_i32(pips[0], 6, 45);
        mb.set_bool(pips[0], 224, true);

        let ppins = mb.init_struct_list(0, root.ptr_word + 6, 1, 2, 0);
        mb.set_u32(ppins[0], 0, 10);
        mb.set_u32(ppins[0], 1, 2);
        mb.set_u32(ppins[0], 2, 0);

        let packed = mb.to_packed_bytes().unwrap();
        let dev = InterchangeDevice::from_capnp_bytes(&packed, true).unwrap();
        assert_eq!(dev.meta().part, "xcvc1902-mini");
        assert_eq!(dev.num_bels(), 1);
        assert_eq!(dev.num_wires(), 2);
        assert_eq!(dev.num_pips(), 1);
        assert_eq!(dev.bel_kind(BelId(0)), Some("LUT6"));
        assert_eq!(dev.bel_pin_wire(BelId(0), "I0"), Some(WireId(0)));
        assert_eq!(dev.bel_pin_wire(BelId(0), "O"), Some(WireId(1)));
        assert_eq!(dev.pip_delay(PipId(0)).unwrap().max, DelayPs(45));
        assert_eq!(dev.pin_bel("A1").unwrap(), BelId(0));

        // LogicalNetlist Cap'n Proto decode test.
        let mut lmb = MessageBuilder::new();
        let lroot = lmb.init_root(0, 4);
        lmb.set_text(0, lroot.ptr_word, "top");
        lmb.set_text_list(0, lroot.ptr_word + 1, &["u_lut", "LUT6", "n_out"]);
        let lcells = lmb.init_struct_list(0, lroot.ptr_word + 2, 1, 1, 0);
        lmb.set_u32(lcells[0], 0, 0);
        lmb.set_u32(lcells[0], 1, 1);
        lmb.set_u32_list(0, lroot.ptr_word + 3, &[2]);

        let rec =
            InterchangeDevice::decode_logical_netlist_capnp(&lmb.to_packed_bytes().unwrap(), true)
                .unwrap();
        assert_eq!(rec.name, "top");
        assert_eq!(rec.cells, vec![("u_lut".into(), "LUT6".into())]);
        assert_eq!(rec.nets, vec!["n_out".to_owned()]);
    }

    #[test]
    fn xdc_parser_valid_and_fail_closed() {
        let src = r#"
            # Clock and I/O pin constraints
            set_property PACKAGE_PIN A1 [get_ports clk]
            set_property IOSTANDARD LVCMOS18 [get_ports {clk}]
            set_property -dict { PACKAGE_PIN A2 IOSTANDARD LVCMOS18 } [get_ports "in0"]
            set_property PACKAGE_PIN A3 [get_ports {out[0]}] # inline comment
        "#;
        let xdc = InterchangeXdc::parse(src).unwrap();
        assert_eq!(xdc.port_to_pin.get("clk").map(String::as_str), Some("A1"));
        assert_eq!(xdc.port_to_pin.get("in0").map(String::as_str), Some("A2"));
        assert_eq!(
            xdc.port_to_pin.get("out[0]").map(String::as_str),
            Some("A3")
        );
        assert_eq!(xdc.port_properties["in0"]["IOSTANDARD"], "LVCMOS18");

        // Duplicate pin must fail closed.
        let dup_pin = "set_property PACKAGE_PIN A1 [get_ports a]\nset_property PACKAGE_PIN A1 [get_ports b]\n";
        assert!(InterchangeXdc::parse(dup_pin).is_err());

        // Duplicate port must fail closed.
        let dup_port = "set_property PACKAGE_PIN A1 [get_ports a]\nset_property PACKAGE_PIN A2 [get_ports a]\n";
        assert!(InterchangeXdc::parse(dup_port).is_err());

        // Unknown command must fail closed.
        assert!(InterchangeXdc::parse("create_clock -period 10 [get_ports clk]").is_err());
    }

    #[test]
    fn arch_tile_control_set_legality_checks() {
        let dev = InterchangeDevice::synthetic_versal_grid(4, 4);
        let arch = InterchangeArch;

        // Build two FDRE cells with different clocks placed in the same CLE tile (1, 1).
        let mut nl = Netlist::new("cs_test");
        let clk_a = nl.add_net("clk_a");
        let clk_b = nl.add_net("clk_b");
        let rst = nl.add_net("rst");
        let ff0 = nl.add_cell("ff0", "FDRE");
        let ff1 = nl.add_cell("ff1", "FDRE");
        nl.connect(ff0, "C", PortDir::Input, clk_a).unwrap();
        nl.connect(ff0, "R", PortDir::Input, rst).unwrap();
        nl.connect(ff1, "C", PortDir::Input, clk_b).unwrap();
        nl.connect(ff1, "R", PortDir::Input, rst).unwrap();

        let tile_bels = TileBelIndex::build(&dev);
        let tile11_ffs: Vec<BelId> = tile_bels
            .tile_bels(1, 1)
            .iter()
            .copied()
            .filter(|&b| dev.bel_kind(b) == Some("FDRE"))
            .collect();
        assert!(tile11_ffs.len() >= 2);

        let packed = siloom_physdb::PackedDesign::from_netlist(nl);
        let mut map = BTreeMap::new();
        map.insert(ff0, tile11_ffs[0]);
        map.insert(ff1, tile11_ffs[1]);
        assert!(arch.check_placement_legality(&dev, &packed, &map).is_err());

        let cell_to_bel = vec![Some(tile11_ffs[0]), Some(tile11_ffs[1])];
        let mut bel_to_cell = vec![None; dev.num_bels()];
        bel_to_cell[tile11_ffs[0].0 as usize] = Some(ff0);
        bel_to_cell[tile11_ffs[1].0 as usize] = Some(ff1);
        assert!(
            arch.check_move_legality(
                &dev,
                &packed,
                &cell_to_bel,
                &bel_to_cell,
                &tile_bels,
                &[ff1]
            )
            .is_err()
        );
    }

    #[test]
    fn packer_rejects_unknown_primitive_and_bad_pin() {
        let dev = InterchangeDevice::synthetic_versal_grid(4, 4);

        let mut bad_nl = Netlist::new("bad_prim");
        bad_nl.add_cell("u0", "MYSTERY_CELL");
        let packer = InterchangePacker::new(&dev, InterchangeXdc::default());
        assert!(matches!(
            packer.pack(&bad_nl, &dev),
            Err(PackError::UnsupportedPrimitive(ref k, _)) if k == "MYSTERY_CELL"
        ));

        let mut io_nl = Netlist::new("bad_pin");
        let n = io_nl.add_net("a");
        let ib = io_nl.add_cell("ib_a", "IBUF");
        io_nl.connect(ib, "O", PortDir::Output, n).unwrap();
        io_nl.top_ports.push(siloom_ir::TopPort {
            name: "a".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n)],
            range: Default::default(),
        });
        let bad_xdc = InterchangeXdc::parse("set_property PACKAGE_PIN Z99 [get_ports a]").unwrap();
        let bad_packer = InterchangePacker::new(&dev, bad_xdc);
        assert!(matches!(
            bad_packer.pack(&io_nl, &dev),
            Err(PackError::Failed(_))
        ));
    }

    #[test]
    fn end_to_end_versal_archive_pack_place_route_archcheck_emit() {
        // 1. Build a synthetic Versal-like InterchangeDevice.
        let dev = InterchangeDevice::synthetic_versal_grid(5, 5);
        assert_eq!(dev.meta().family, "interchange");
        assert!(dev.num_bels() > 0 && dev.num_wires() > 0 && dev.num_pips() > 0);

        // 2. Round-trip through siloom_archive::ChipArchive (rkyv zero-copy) and verify parity.
        let json_str = dev.to_json().unwrap();
        let digest = fnv1a_bytes(json_str.as_bytes());
        let archive_bytes = dev.to_archive_bytes(digest).unwrap();
        let loaded = LoadedArchive::from_bytes(&archive_bytes).unwrap();
        assert_eq!(loaded.upstream_digest(), digest);
        assert_eq!(loaded.num_bels(), dev.num_bels());
        assert_eq!(loaded.num_wires(), dev.num_wires());
        assert_eq!(loaded.num_pips(), dev.num_pips());
        for i in 0..dev.num_bels() {
            let b = BelId(i as u32);
            assert_eq!(loaded.bel_kind(b), dev.bel_kind(b));
            assert_eq!(loaded.bel_coord(b), dev.bel_coord(b));
            assert_eq!(loaded.bel_z(b), dev.bel_z(b));
            assert_eq!(loaded.bel_pins(b), dev.bel_pins(b));
        }
        let reconstructed = InterchangeDevice::from_loaded_archive(&loaded);
        assert_eq!(reconstructed.num_bels(), dev.num_bels());
        assert_eq!(reconstructed.num_wires(), dev.num_wires());
        assert_eq!(reconstructed.num_pips(), dev.num_pips());

        // 3. Build a LUT6 + FDRE + IOB + BUFGCE design.
        let mut nl = Netlist::new("versal_top");
        let n_clk_pad = nl.add_net("clk");
        let n_clk_buf = nl.add_net("clk_g");
        nl.nets[n_clk_buf.0 as usize].is_clock = true;
        let n_in0 = nl.add_net("in0");
        let n_in1 = nl.add_net("in1");
        let n_lut = nl.add_net("lut_y");
        let n_q = nl.add_net("ff_q");

        nl.top_ports.push(siloom_ir::TopPort {
            name: "clk".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_clk_pad)],
            range: Default::default(),
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "in0".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_in0)],
            range: Default::default(),
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "in1".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_in1)],
            range: Default::default(),
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "out0".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_q)],
            range: Default::default(),
        });

        let c_ib_clk = nl.add_cell("ibuf_clk", "IBUF");
        nl.connect(c_ib_clk, "O", PortDir::Output, n_clk_pad)
            .unwrap();

        let c_bufg = nl.add_cell("bufg_clk", "BUFGCE");
        nl.connect(c_bufg, "I", PortDir::Input, n_clk_pad).unwrap();
        nl.connect(c_bufg, "O", PortDir::Output, n_clk_buf).unwrap();

        let c_ib0 = nl.add_cell("ibuf_in0", "IBUF");
        nl.connect(c_ib0, "O", PortDir::Output, n_in0).unwrap();

        let c_ib1 = nl.add_cell("ibuf_in1", "IBUF");
        nl.connect(c_ib1, "O", PortDir::Output, n_in1).unwrap();

        let c_lut = nl.add_cell("u_lut6", "LUT6");
        nl.connect(c_lut, "I0", PortDir::Input, n_in0).unwrap();
        nl.connect(c_lut, "I1", PortDir::Input, n_in1).unwrap();
        nl.connect(c_lut, "O", PortDir::Output, n_lut).unwrap();

        let c_ff = nl.add_cell("u_fdre", "FDRE");
        nl.connect(c_ff, "C", PortDir::Input, n_clk_buf).unwrap();
        nl.connect(c_ff, "D", PortDir::Input, n_lut).unwrap();
        nl.connect(c_ff, "Q", PortDir::Output, n_q).unwrap();

        let c_ob = nl.add_cell("obuf_out0", "OBUF");
        nl.connect(c_ob, "I", PortDir::Input, n_q).unwrap();

        // 4. Parse XDC constraints and pack with InterchangePacker.
        let xdc = InterchangeXdc::parse(
            r#"
            set_property PACKAGE_PIN A1 [get_ports clk]
            set_property PACKAGE_PIN A2 [get_ports in0]
            set_property PACKAGE_PIN A3 [get_ports in1]
            set_property PACKAGE_PIN A4 [get_ports out0]
            "#,
        )
        .unwrap();
        let packer = InterchangePacker::new(&dev, xdc);
        let packed = packer.pack(&nl, &loaded).unwrap();
        assert_eq!(packed.fixed_bels.len(), 4);
        assert_eq!(packed.clusters.len(), 1);
        assert_eq!(packed.clusters[0].root, c_lut);
        assert_eq!(packed.clusters[0].members, vec![(c_ff, 0, 0, 1)]);

        // 5. Place with AnalyticalPlacer against the rkyv LoadedArchive.
        let arch = InterchangeArch;
        let placer = AnalyticalPlacer::default();
        let state = placer.place(&loaded, &arch, &packed, 42).unwrap();
        let mut pr = state.to_placed_routed();

        // 6. Route against the rkyv LoadedArchive.
        route_once(
            RouteTarget::new(&loaded, &arch, &packed),
            &mut pr,
            Criticality::NONE,
            1,
        )
        .unwrap();

        // 7. Independently verify placement & routing with archcheck.
        archcheck(&loaded, &arch, &packed, &pr).unwrap();
        archcheck(&dev, &arch, &packed, &pr).unwrap();

        // Verify LUT6 + FDRE landed in the same tile with dz = +1.
        let lut_bel = pr.cell_to_bel[&c_lut];
        let ff_bel = pr.cell_to_bel[&c_ff];
        assert_eq!(dev.bel_coord(lut_bel), dev.bel_coord(ff_bel));
        assert_eq!(dev.bel_z(ff_bel).unwrap(), dev.bel_z(lut_bel).unwrap() + 1);

        // 8. Emit FPGA Interchange PhysicalNetlist JSON and validate structure.
        let emitter = InterchangeEmitter::new(&dev);
        let out_json = emitter
            .emit_config(
                &dev,
                &siloom_physdb::LegalDesign::unchecked(
                    packed.clone(),
                    pr.clone(),
                    dev.meta().clone(),
                ),
            )
            .unwrap();
        let parsed: serde_json::Value = serde_json::from_str(&out_json).unwrap();
        assert_eq!(parsed["format"], "fpga-interchange-physical-netlist-json");
        assert_eq!(parsed["topModule"], "versal_top");
        assert_eq!(
            parsed["placements"].as_array().unwrap().len(),
            nl.cells.len()
        );
        assert_eq!(parsed["physNets"].as_array().unwrap().len(), nl.nets.len());
        // Every routed multi-pin net has at least one PIP.
        let routed_nets: usize = parsed["physNets"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|n| !n["pips"].as_array().unwrap().is_empty())
            .count();
        assert_eq!(routed_nets, nl.nets.len());

        // 9. Run the shared architecture conformance contract (determinism, 1T vs 4T, inc STA).
        let sdc =
            siloom_sta::SdcConstraints::parse_subset("create_clock -period 10.0 clk").unwrap();
        siloom_flow::conformance::assert_arch_conformance(
            &loaded,
            &siloom_testkit::arch::StrictTimingArch::new(&arch),
            &packer,
            &emitter,
            &nl,
            siloom_synth::TechLibrary::generic(),
            &sdc,
        );
    }
}
