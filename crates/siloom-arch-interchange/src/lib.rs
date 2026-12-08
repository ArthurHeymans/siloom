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
pub mod gzip;
pub mod pack;
pub mod schema;
pub mod xdc;

pub use arch::{InterchangeArch, XilinxArch};
pub use capnp_wire::{
    CapnpError, ListReader, MessageBuilder, MessageReader, ReaderOptions, StructReader,
};
pub use device::{
    CellBelPinMap, DeviceConstants, InterchangeBel, InterchangeDevice, InterchangeError,
    InterchangeNode, InterchangePip, InterchangeSite, InterchangeTile, LogicalNetlistRecord,
    PackagePin, PipKind, TileWire, UpstreamCell, UpstreamCellDecl, UpstreamCellInst,
    UpstreamLogicalNetlist, UpstreamNet, UpstreamPort, UpstreamPortInst, UpstreamPropValue,
};
pub use emit::{
    DecodedCellPlacement, DecodedPhysCell, DecodedPhysNet, DecodedPhysNetlist, DecodedPhysNode,
    DecodedPinMapping, DecodedRouteBranch, DecodedRouteSegment, DecodedSiteInstance,
    InterchangeEmitter, PhysCellType, PhysNetType, decode_phys_netlist_capnp,
    encode_phys_netlist_capnp,
};
pub use gzip::GzipError;
pub use pack::InterchangePacker;
pub use xdc::{InterchangeXdc, XdcError};

#[cfg(test)]
mod tests {
    use super::*;
    use siloom_archive::{LoadedArchive, fnv1a_bytes};
    use siloom_ir::{ConstBit, Netlist, PortDir, Signal};
    use siloom_pack::{BitstreamEmitter, PackError, Packer};
    use siloom_physdb::{Arch, BelId, DelayPs, DeviceView, PipId, TileBelIndex, WireId, archcheck};
    use siloom_place::{AnalyticalPlacer, Placer};
    use siloom_route::{PathFinderRouter, RouteTarget, Router};
    use std::collections::BTreeMap;

    #[test]
    fn strict_timing_lists_carry_select_and_data_arcs() {
        use siloom_physdb::Arch;
        let arch = crate::InterchangeArch;
        for (in_port, out_port) in [("S0", "O0"), ("DI3", "CO3"), ("CI", "CO7")] {
            assert!(
                arch.timing_arc("CARRY8", in_port, out_port).is_some(),
                "CARRY8 {in_port} -> {out_port}"
            );
        }
        assert!(arch.timing_arc("CARRY8", "BOGUS", "O0").is_none());
        // The chain-start input is a listed arc on both architectures.
        let xilinx = XilinxArch::from_device(&InterchangeDevice::synthetic_7series_grid(2, 2));
        for kind in ["CARRY4", "CARRY8"] {
            for out_port in ["O0", "CO[3]"] {
                assert!(arch.timing_arc(kind, "CYINIT", out_port).is_some());
                assert_eq!(
                    xilinx.timing_arc(kind, "CYINIT", out_port),
                    arch.timing_arc(kind, "CYINIT", out_port)
                );
            }
        }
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
            MessageReader::from_unpacked_with_options(
                &ten_segs,
                capnp_wire::ReaderOptions {
                    max_segments: 4,
                    max_total_words: 1024,
                    ..capnp_wire::ReaderOptions::default()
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
        let exact = capnp_wire::ReaderOptions {
            max_segments: 1,
            max_total_words: 2,
            ..capnp_wire::ReaderOptions::default()
        };
        let too_small = capnp_wire::ReaderOptions {
            max_segments: 1,
            max_total_words: 1,
            ..capnp_wire::ReaderOptions::default()
        };
        assert!(MessageReader::from_unpacked_with_options(&oob, exact).is_ok());
        assert!(MessageReader::from_packed_with_options(&packed_oob, exact).is_ok());
        assert!(matches!(
            MessageReader::from_unpacked_with_options(&oob, too_small),
            Err(CapnpError::InvalidFraming(_))
        ));
        assert!(matches!(
            MessageReader::from_packed_with_options(&packed_oob, too_small),
            Err(CapnpError::InvalidFraming(_))
        ));
        // Trailing-data parity: a 2-word frame plus an extra trailing word is rejected
        // by both unpacked and packed readers at the 2-word limit and at larger limits.
        let mut oob_trailing = oob.clone();
        oob_trailing.extend_from_slice(&0u64.to_le_bytes());
        let packed_trailing = capnp_wire::pack_stream(&oob_trailing).unwrap();
        let generous = capnp_wire::ReaderOptions {
            max_segments: 1,
            max_total_words: 8,
            ..capnp_wire::ReaderOptions::default()
        };
        for lim in [exact, generous] {
            assert!(matches!(
                MessageReader::from_unpacked_with_options(&oob_trailing, lim),
                Err(CapnpError::InvalidFraming(_))
            ));
            assert!(matches!(
                MessageReader::from_packed_with_options(&packed_trailing, lim),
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
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "in0".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_in0)],
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "in1".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_in1)],
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "out0".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_q)],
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

        // 6. Route with PathFinderRouter against the rkyv LoadedArchive.
        let router = PathFinderRouter::default();
        router
            .route(RouteTarget::new(&loaded, &arch, &packed), &mut pr)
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
        let out_json = emitter.emit_config(&dev, &packed, &pr).unwrap();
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

    #[test]
    fn gzip_roundtrip_headers_concat_and_fail_closed() {
        let payload = b"CHIPS Alliance FPGA Interchange Format test payload 0123456789!";
        let gz = gzip::compress(payload);
        assert!(gzip::is_gzip(&gz));
        // Deterministic header: FLG=0, MTIME=0, XFL=0, OS=255.
        assert_eq!(&gz[..10], &[0x1f, 0x8b, 0x08, 0, 0, 0, 0, 0, 0, 0xff]);
        assert_eq!(gzip::decompress(&gz, 1024).unwrap(), payload);

        // Concatenated gzip members.
        let mut concat = gz.clone();
        concat.extend_from_slice(&gzip::compress(b"++second"));
        let mut expected = payload.to_vec();
        expected.extend_from_slice(b"++second");
        assert_eq!(gzip::decompress(&concat, 1024).unwrap(), expected);

        // Header with FEXTRA | FNAME | FCOMMENT | FHCRC.
        let mut fancy = Vec::new();
        fancy.extend_from_slice(&[0x1f, 0x8b, 0x08, 0x1e, 0, 0, 0, 0, 0, 0xff]);
        fancy.extend_from_slice(&2u16.to_le_bytes()); // FEXTRA len=2
        fancy.extend_from_slice(b"EX");
        fancy.extend_from_slice(b"test.phys\0"); // FNAME
        fancy.extend_from_slice(b"comment\0"); // FCOMMENT
        let hcrc = (gzip::crc32(&fancy) & 0xffff) as u16;
        fancy.extend_from_slice(&hcrc.to_le_bytes()); // FHCRC
        fancy.extend_from_slice(&gz[10..]); // stored deflate + trailer
        assert_eq!(gzip::decompress(&fancy, 1024).unwrap(), payload);

        // Real fixed-Huffman gzip stream for "hello\n" (verified RFC 1952/1951).
        let fixed_gz: &[u8] = &[
            0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xcb, 0x48, 0xcd, 0xc9,
            0xc9, 0xe7, 0x02, 0x00, 0x20, 0x30, 0x3a, 0x36, 0x06, 0x00, 0x00, 0x00,
        ];
        assert_eq!(gzip::decompress(fixed_gz, 64).unwrap(), b"hello\n");

        // Corrupt CRC-32 must fail closed.
        let mut bad_crc = gz.clone();
        let last_crc_byte = bad_crc.len() - 5;
        bad_crc[last_crc_byte] ^= 0xff;
        assert!(matches!(
            gzip::decompress(&bad_crc, 1024),
            Err(GzipError::InvalidStream(_))
        ));

        // Corrupt ISIZE must fail closed.
        let mut bad_size = gz.clone();
        let last_byte = bad_size.len() - 1;
        bad_size[last_byte] ^= 0x01;
        assert!(matches!(
            gzip::decompress(&bad_size, 1024),
            Err(GzipError::InvalidStream(_))
        ));

        // Output limit exceeded must fail closed.
        assert!(matches!(
            gzip::decompress(&gz, 8),
            Err(GzipError::OutputLimitExceeded { limit: 8 })
        ));

        // Bytes after the last member that are not another member must fail closed.
        let mut trailing = gz.clone();
        trailing.extend_from_slice(b"garbage");
        assert!(matches!(
            gzip::decompress(&trailing, 1024),
            Err(GzipError::InvalidStream(_))
        ));

        // A truncated member must fail closed.
        assert!(matches!(
            gzip::decompress(&gz[..gz.len() - 5], 1024),
            Err(GzipError::InvalidStream(_))
        ));
    }

    #[test]
    fn upstream_device_resources_capnp_roundtrip() {
        use crate::schema::device_resources as dr;

        let mut mb = MessageBuilder::new();
        let root = mb.init_root(dr::DEVICE_DATA_WORDS, dr::DEVICE_PTR_WORDS);
        mb.set_text(0, root.ptr_word + dr::DEVICE_PTR_NAME, "xc7a35t-upstream");

        let strs = [
            "CLBLL_L_X0Y0",  // 0
            "CLBLL_L",       // 1
            "SLICE_X0Y0",    // 2
            "SLICEL",        // 3
            "A6LUT",         // 4
            "LUT6",          // 5
            "A1",            // 6
            "O6",            // 7
            "A1_PIN",        // 8
            "A_OUT",         // 9
            "SW_A1",         // 10
            "SW_O6",         // 11
            "SW_MUX_OUT",    // 12
            "AMUX",          // 13
            "TW_A1",         // 14
            "TW_O6",         // 15
            "TW_EAST",       // 16
            "cpg236",        // 17
            "-1",            // 18
            "C",             // 19
            "P1",            // 20
            "I0",            // 21
            "O",             // 22
            "GND",           // 23
            "G",             // 24
            "VCC",           // 25
            "P",             // 26
            "GLOBAL_LOGIC0", // 27
            "GLOBAL_LOGIC1", // 28
        ];
        mb.set_text_list(0, root.ptr_word + dr::DEVICE_PTR_STR_LIST, &strs);

        // SiteTypeList: 1 SiteType ("SLICEL")
        let st_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_SITE_TYPE_LIST,
            1,
            dr::SITE_TYPE_DATA_WORDS,
            dr::SITE_TYPE_PTR_WORDS,
        );
        mb.set_u32(st_list[0], dr::SITE_TYPE_U32_NAME, 3);
        mb.set_u32(st_list[0], dr::SITE_TYPE_U32_LAST_INPUT, 1);

        // BELPins: 0=(A1, A6LUT), 1=(O6, A6LUT), 2=(O6, AMUX), 3=(OUT, AMUX)
        let bp_list = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_BEL_PINS,
            4,
            dr::BEL_PIN_DATA_WORDS,
            dr::BEL_PIN_PTR_WORDS,
        );
        mb.set_u32(bp_list[0], dr::BEL_PIN_U32_NAME, 6);
        mb.set_u16(bp_list[0], dr::BEL_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(bp_list[0], dr::BEL_PIN_U32_BEL, 4);

        mb.set_u32(bp_list[1], dr::BEL_PIN_U32_NAME, 7);
        mb.set_u16(bp_list[1], dr::BEL_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(bp_list[1], dr::BEL_PIN_U32_BEL, 4);

        mb.set_u32(bp_list[2], dr::BEL_PIN_U32_NAME, 7);
        mb.set_u16(bp_list[2], dr::BEL_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(bp_list[2], dr::BEL_PIN_U32_BEL, 13);

        mb.set_u32(bp_list[3], dr::BEL_PIN_U32_NAME, 9);
        mb.set_u16(bp_list[3], dr::BEL_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(bp_list[3], dr::BEL_PIN_U32_BEL, 13);

        // SitePins: 0=(A1_PIN, input, belpin=0), 1=(A_OUT, output, belpin=3)
        let sp_list = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_PINS,
            2,
            dr::SITE_PIN_DATA_WORDS,
            dr::SITE_PIN_PTR_WORDS,
        );
        mb.set_u32(sp_list[0], dr::SITE_PIN_U32_NAME, 8);
        mb.set_u16(sp_list[0], dr::SITE_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(sp_list[0], dr::SITE_PIN_U32_BELPIN, 0);
        mb.set_u16(sp_list[0], dr::SITE_PIN_U16_MODEL_TAG, 2); // noModel

        mb.set_u32(sp_list[1], dr::SITE_PIN_U32_NAME, 9);
        mb.set_u16(sp_list[1], dr::SITE_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(sp_list[1], dr::SITE_PIN_U32_BELPIN, 3);
        mb.set_u16(sp_list[1], dr::SITE_PIN_U16_MODEL_TAG, 2);

        // BELs: 0=(A6LUT, LUT6, logic, pins=[0, 1]), 1=(AMUX, AMUX, routing, pins=[2, 3])
        let b_list = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_BELS,
            2,
            dr::BEL_DATA_WORDS,
            dr::BEL_PTR_WORDS,
        );
        mb.set_u32(b_list[0], dr::BEL_U32_NAME, 4);
        mb.set_u32(b_list[0], dr::BEL_U32_TYPE, 5);
        mb.set_u16(b_list[0], dr::BEL_U16_CATEGORY, dr::BEL_CAT_LOGIC);
        mb.set_u32_list(0, b_list[0].ptr_word + dr::BEL_PTR_PINS, &[0, 1]);

        mb.set_u32(b_list[1], dr::BEL_U32_NAME, 13);
        mb.set_u32(b_list[1], dr::BEL_U32_TYPE, 13);
        mb.set_u16(b_list[1], dr::BEL_U16_CATEGORY, dr::BEL_CAT_ROUTING);
        mb.set_u32_list(0, b_list[1].ptr_word + dr::BEL_PTR_PINS, &[2, 3]);

        // SitePIPs: belpin 2 (AMUX.O6) -> belpin 3 (AMUX.A_OUT)
        let spip_list = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_SITE_PIPS,
            1,
            dr::SITE_PIP_DATA_WORDS,
            dr::SITE_PIP_PTR_WORDS,
        );
        mb.set_u32(spip_list[0], dr::SITE_PIP_U32_INPIN, 2);
        mb.set_u32(spip_list[0], dr::SITE_PIP_U32_OUTPIN, 3);

        // SiteWires: SW_A1=[0], SW_O6=[1, 2], SW_MUX_OUT=[3]
        let sw_list = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_SITE_WIRES,
            3,
            dr::SITE_WIRE_DATA_WORDS,
            dr::SITE_WIRE_PTR_WORDS,
        );
        mb.set_u32(sw_list[0], dr::SITE_WIRE_U32_NAME, 10);
        mb.set_u32_list(0, sw_list[0].ptr_word + dr::SITE_WIRE_PTR_PINS, &[0]);
        mb.set_u32(sw_list[1], dr::SITE_WIRE_U32_NAME, 11);
        mb.set_u32_list(0, sw_list[1].ptr_word + dr::SITE_WIRE_PTR_PINS, &[1, 2]);
        mb.set_u32(sw_list[2], dr::SITE_WIRE_U32_NAME, 12);
        mb.set_u32_list(0, sw_list[2].ptr_word + dr::SITE_WIRE_PTR_PINS, &[3]);

        // TileTypeList: 1 TileType ("CLBLL_L") with wires [TW_A1(14), TW_O6(15), TW_EAST(16)]
        // and 2 PIPs: directional TW_O6->TW_EAST, bidirectional TW_EAST<->TW_A1.
        let tt_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_TILE_TYPE_LIST,
            1,
            dr::TILE_TYPE_DATA_WORDS,
            dr::TILE_TYPE_PTR_WORDS,
        );
        mb.set_u32(tt_list[0], dr::TILE_TYPE_U32_NAME, 1);
        let sit_list = mb.init_struct_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_SITE_TYPES,
            1,
            dr::SITE_IN_TILE_DATA_WORDS,
            dr::SITE_IN_TILE_PTR_WORDS,
        );
        mb.set_u32(sit_list[0], dr::SITE_IN_TILE_U32_PRIMARY_TYPE, 0);
        // primaryPinsToTileWires: string indices [14 (TW_A1), 15 (TW_O6)]
        mb.set_u32_list(
            0,
            sit_list[0].ptr_word + dr::SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES,
            &[14, 15],
        );
        mb.set_u32_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_WIRES,
            &[14, 15, 16],
        );
        let tpip_list = mb.init_struct_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_PIPS,
            2,
            dr::PIP_DATA_WORDS,
            dr::PIP_PTR_WORDS,
        );
        // PIP 0: wire0=1 (TW_O6), wire1=2 (TW_EAST), directional=true, timing=0
        mb.set_u32(tpip_list[0], dr::PIP_U32_WIRE0, 1);
        mb.set_u32(tpip_list[0], dr::PIP_U32_WIRE1, 2);
        mb.set_bool(tpip_list[0], dr::PIP_BIT_DIRECTIONAL, true);
        mb.set_u32(tpip_list[0], dr::PIP_U32_TIMING, 0);
        // PIP 1: wire0=2 (TW_EAST), wire1=0 (TW_A1), directional=false (bidirectional!), timing=0
        mb.set_u32(tpip_list[1], dr::PIP_U32_WIRE0, 2);
        mb.set_u32(tpip_list[1], dr::PIP_U32_WIRE1, 0);
        mb.set_bool(tpip_list[1], dr::PIP_BIT_DIRECTIONAL, false);
        mb.set_u32(tpip_list[1], dr::PIP_U32_TIMING, 0);

        // TileList: 1 Tile ("CLBLL_L_X0Y0", type=0, row=0, col=0) with 1 Site ("SLICE_X0Y0", type=0)
        let tile_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_TILE_LIST,
            1,
            dr::TILE_DATA_WORDS,
            dr::TILE_PTR_WORDS,
        );
        mb.set_u32(tile_list[0], dr::TILE_U32_NAME, 0);
        mb.set_u32(tile_list[0], dr::TILE_U32_TYPE, 0);
        mb.set_u16(tile_list[0], dr::TILE_U16_ROW, 0);
        mb.set_u16(tile_list[0], dr::TILE_U16_COL, 0);
        let t_sites = mb.init_struct_list(
            0,
            tile_list[0].ptr_word + dr::TILE_PTR_SITES,
            1,
            dr::SITE_DATA_WORDS,
            dr::SITE_PTR_WORDS,
        );
        mb.set_u32(t_sites[0], dr::SITE_U32_NAME, 2);
        mb.set_u32(t_sites[0], dr::SITE_U32_TYPE, 0);

        // Global wires (3) and nodes (3)
        let gw_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_WIRES,
            3,
            dr::WIRE_DATA_WORDS,
            dr::WIRE_PTR_WORDS,
        );
        for (idx, w_str) in [14u32, 15, 16].into_iter().enumerate() {
            mb.set_u32(gw_list[idx], dr::WIRE_U32_TILE, 0);
            mb.set_u32(gw_list[idx], dr::WIRE_U32_WIRE, w_str);
        }
        let n_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_NODES,
            3,
            dr::NODE_DATA_WORDS,
            dr::NODE_PTR_WORDS,
        );
        for (idx, nslot) in n_list.iter().enumerate() {
            mb.set_u32_list(0, nslot.ptr_word + dr::NODE_PTR_WIRES, &[idx as u32]);
        }

        // CellBelMap: LUT6 -> SLICEL/A6LUT (I0->A1, O->O6)
        let cbm_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_CELL_BEL_MAP,
            1,
            dr::CELL_BEL_MAP_DATA_WORDS,
            dr::CELL_BEL_MAP_PTR_WORDS,
        );
        mb.set_u32(cbm_list[0], dr::CELL_BEL_MAP_U32_CELL, 5);
        let cp_list = mb.init_struct_list(
            0,
            cbm_list[0].ptr_word + dr::CELL_BEL_MAP_PTR_COMMON_PINS,
            1,
            dr::COMMON_PIN_MAPS_DATA_WORDS,
            dr::COMMON_PIN_MAPS_PTR_WORDS,
        );
        let ste_list = mb.init_struct_list(
            0,
            cp_list[0].ptr_word + dr::COMMON_PIN_MAPS_PTR_SITE_TYPES,
            1,
            dr::SITE_TYPE_BEL_ENTRY_DATA_WORDS,
            dr::SITE_TYPE_BEL_ENTRY_PTR_WORDS,
        );
        mb.set_u32(ste_list[0], dr::SITE_TYPE_BEL_ENTRY_U32_SITE_TYPE, 3);
        mb.set_u32_list(
            0,
            ste_list[0].ptr_word + dr::SITE_TYPE_BEL_ENTRY_PTR_BELS,
            &[4],
        );
        let pe_list = mb.init_struct_list(
            0,
            cp_list[0].ptr_word + dr::COMMON_PIN_MAPS_PTR_PINS,
            2,
            dr::CELL_BEL_PIN_ENTRY_DATA_WORDS,
            dr::CELL_BEL_PIN_ENTRY_PTR_WORDS,
        );
        mb.set_u32(pe_list[0], dr::CELL_BEL_PIN_ENTRY_U32_CELL_PIN, 21); // I0
        mb.set_u32(pe_list[0], dr::CELL_BEL_PIN_ENTRY_U32_BEL_PIN, 6); // A1
        mb.set_u32(pe_list[1], dr::CELL_BEL_PIN_ENTRY_U32_CELL_PIN, 22); // O
        mb.set_u32(pe_list[1], dr::CELL_BEL_PIN_ENTRY_U32_BEL_PIN, 7); // O6

        // Packages: cpg236, grade -1, pin P1 -> (SLICE_X0Y0, A6LUT)
        let pkg_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_PACKAGES,
            1,
            dr::PACKAGE_DATA_WORDS,
            dr::PACKAGE_PTR_WORDS,
        );
        mb.set_u32(pkg_list[0], dr::PACKAGE_U32_NAME, 17);
        let pp_list = mb.init_struct_list(
            0,
            pkg_list[0].ptr_word + dr::PACKAGE_PTR_PINS,
            1,
            dr::PACKAGE_PIN_DATA_WORDS,
            dr::PACKAGE_PIN_PTR_WORDS,
        );
        mb.set_u32(pp_list[0], dr::PACKAGE_PIN_U32_NAME, 20);
        mb.set_u16(pp_list[0], dr::PACKAGE_PIN_U16_SITE_TAG, 1);
        mb.set_u32(pp_list[0], dr::PACKAGE_PIN_U32_SITE, 2);
        mb.set_u16(pp_list[0], dr::PACKAGE_PIN_U16_BEL_TAG, 1);
        mb.set_u32(pp_list[0], dr::PACKAGE_PIN_U32_BEL, 4);
        let grade_list = mb.init_struct_list(
            0,
            pkg_list[0].ptr_word + dr::PACKAGE_PTR_GRADES,
            1,
            dr::GRADE_DATA_WORDS,
            dr::GRADE_PTR_WORDS,
        );
        mb.set_u32(grade_list[0], dr::GRADE_U32_NAME, 18);
        mb.set_u32(grade_list[0], dr::GRADE_U32_SPEED_GRADE, 18);
        mb.set_u32(grade_list[0], dr::GRADE_U32_TEMP_GRADE, 19);

        // Constants
        let c_slot = mb.init_struct(
            0,
            root.ptr_word + dr::DEVICE_PTR_CONSTANTS,
            dr::CONSTANTS_DATA_WORDS,
            dr::CONSTANTS_PTR_WORDS,
        );
        mb.set_u32(c_slot, dr::CONSTANTS_U32_GND_CELL_TYPE, 23);
        mb.set_u32(c_slot, dr::CONSTANTS_U32_GND_CELL_PIN, 24);
        mb.set_u32(c_slot, dr::CONSTANTS_U32_VCC_CELL_TYPE, 25);
        mb.set_u32(c_slot, dr::CONSTANTS_U32_VCC_CELL_PIN, 26);
        mb.set_u16(c_slot, dr::CONSTANTS_U16_GND_NET_NAME_TAG, 1);
        mb.set_u32(c_slot, dr::CONSTANTS_U32_GND_NET_NAME, 27);
        mb.set_u16(c_slot, dr::CONSTANTS_U16_VCC_NET_NAME_TAG, 1);
        mb.set_u32(c_slot, dr::CONSTANTS_U32_VCC_NET_NAME, 28);

        // PIPTimings: fast min = 30ps (3.0e-11 s), slow max = 65ps (6.5e-11 s)
        let pt_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_PIP_TIMINGS,
            1,
            dr::PIP_TIMING_DATA_WORDS,
            dr::PIP_TIMING_PTR_WORDS,
        );
        let cm = mb.init_struct(
            0,
            pt_list[0].ptr_word + dr::PIP_TIMING_PTR_INTERNAL_DELAY,
            dr::CORNER_MODEL_DATA_WORDS,
            dr::CORNER_MODEL_PTR_WORDS,
        );
        mb.set_u16(cm, dr::CORNER_MODEL_U16_SLOW_TAG, 1);
        mb.set_u16(cm, dr::CORNER_MODEL_U16_FAST_TAG, 1);
        let slow_v = mb.init_struct(
            0,
            cm.ptr_word + dr::CORNER_MODEL_PTR_SLOW,
            dr::CORNER_VALUES_DATA_WORDS,
            dr::CORNER_VALUES_PTR_WORDS,
        );
        mb.set_u16(slow_v, dr::CORNER_VALUES_U16_MAX_TAG, 1);
        mb.set_f32(slow_v, dr::CORNER_VALUES_F32_MAX, 65.0e-12_f32);
        let fast_v = mb.init_struct(
            0,
            cm.ptr_word + dr::CORNER_MODEL_PTR_FAST,
            dr::CORNER_VALUES_DATA_WORDS,
            dr::CORNER_VALUES_PTR_WORDS,
        );
        mb.set_u16(fast_v, dr::CORNER_VALUES_U16_MIN_TAG, 1);
        mb.set_f32(fast_v, dr::CORNER_VALUES_F32_MIN, 30.0e-12_f32);

        // Decode from gzipped unpacked, raw unpacked, and packed streams.
        let gzipped = mb.to_gzipped_unpacked_bytes();
        let unpacked = mb.to_unpacked_bytes();
        let packed = mb.to_packed_bytes().unwrap();

        for (bytes, is_packed) in [
            (gzipped.as_slice(), false),
            (unpacked.as_slice(), false),
            (packed.as_slice(), true),
        ] {
            let dev = InterchangeDevice::from_device_resources_bytes(bytes, is_packed).unwrap();
            assert_eq!(dev.meta.part, "xc7a35t-upstream");
            assert_eq!(dev.meta.package, "cpg236");
            assert_eq!(dev.meta.speed_grade, "-1");
            assert_eq!(dev.num_bels(), 1); // Only logic BEL A6LUT (AMUX is routing)
            assert_eq!(dev.bel_kind(BelId(0)), Some("LUT6"));
            assert!(dev.bel_pin_wire(BelId(0), "A1").is_some());
            assert!(dev.bel_pin_wire(BelId(0), "O6").is_some());
            assert_eq!(dev.pin_bel("P1").unwrap(), BelId(0));

            // Verify SitePin, SitePip, and forward + reverse TilePip edges were instantiated.
            let site_pins = dev
                .pips
                .iter()
                .filter(|p| matches!(p.kind, PipKind::SitePin { .. }))
                .count();
            let site_pips = dev
                .pips
                .iter()
                .filter(|p| matches!(p.kind, PipKind::SitePip { .. }))
                .count();
            let rev_tile_pips = dev
                .pips
                .iter()
                .filter(|p| matches!(p.kind, PipKind::TilePip { forward: false }))
                .count();
            assert_eq!(site_pins, 2);
            assert_eq!(site_pips, 1);
            assert_eq!(rev_tile_pips, 1);

            let tile_pip = dev
                .pips
                .iter()
                .find(|p| matches!(p.kind, PipKind::TilePip { forward: true }))
                .unwrap();
            assert_eq!(tile_pip.delay.min, DelayPs(30));
            assert_eq!(tile_pip.delay.max, DelayPs(65));

            assert_eq!(
                dev.cell_bel_maps["LUT6"][0]
                    .pin_map
                    .get("I0")
                    .map(Vec::as_slice),
                Some(&["A1".to_owned()][..])
            );
            assert_eq!(dev.constants.gnd_net_name.as_deref(), Some("GLOBAL_LOGIC0"));
            assert_eq!(dev.constants.vcc_net_name.as_deref(), Some("GLOBAL_LOGIC1"));
        }
    }

    #[test]
    fn upstream_logical_netlist_capnp_roundtrip_and_ir_conversion() {
        use crate::schema::{device_resources as dr, logical_netlist as ln};

        let mut mb = MessageBuilder::new();
        let root = mb.init_root(ln::NETLIST_DATA_WORDS, ln::NETLIST_PTR_WORDS);
        mb.set_text(0, root.ptr_word + ln::NETLIST_PTR_NAME, "adder_top");

        let strs = [
            "top",      // 0
            "netlist",  // 1
            "work",     // 2
            "LUT2",     // 3
            "hdi_prim", // 4
            "a",        // 5
            "y",        // 6
            "I0",       // 7
            "O",        // 8
            "u_lut",    // 9
            "n_a",      // 10
            "n_y",      // 11
            "INIT",     // 12
            "SIM_MODE", // 13
            "FAST",     // 14
        ];
        mb.set_text_list(0, root.ptr_word + ln::NETLIST_PTR_STR_LIST, &strs);

        // Ports: 0=a (bus [1:0] input), 1=y (bit output), 2=I0 (bit input), 3=O (bit output)
        let ports = mb.init_struct_list(
            0,
            root.ptr_word + ln::NETLIST_PTR_PORT_LIST,
            4,
            ln::PORT_DATA_WORDS,
            ln::PORT_PTR_WORDS,
        );
        mb.set_u32(ports[0], ln::PORT_U32_NAME, 5);
        mb.set_u16(ports[0], ln::PORT_U16_DIR, dr::DIR_INPUT);
        mb.set_u16(ports[0], ln::PORT_U16_BUS_TAG, ln::PORT_TAG_BUS);
        let bus = mb.init_struct(
            0,
            ports[0].ptr_word + ln::PORT_PTR_BUS,
            ln::BUS_DATA_WORDS,
            ln::BUS_PTR_WORDS,
        );
        mb.set_u32(bus, ln::BUS_U32_START, 1);
        mb.set_u32(bus, ln::BUS_U32_END, 0);

        mb.set_u32(ports[1], ln::PORT_U32_NAME, 6);
        mb.set_u16(ports[1], ln::PORT_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u16(ports[1], ln::PORT_U16_BUS_TAG, ln::PORT_TAG_BIT);

        mb.set_u32(ports[2], ln::PORT_U32_NAME, 7);
        mb.set_u16(ports[2], ln::PORT_U16_DIR, dr::DIR_INPUT);
        mb.set_u16(ports[2], ln::PORT_U16_BUS_TAG, ln::PORT_TAG_BIT);

        mb.set_u32(ports[3], ln::PORT_U32_NAME, 8);
        mb.set_u16(ports[3], ln::PORT_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u16(ports[3], ln::PORT_U16_BUS_TAG, ln::PORT_TAG_BIT);

        // CellDecls: 0=top (ports [0, 1]), 1=LUT2 (ports [2, 3])
        let decls = mb.init_struct_list(
            0,
            root.ptr_word + ln::NETLIST_PTR_CELL_DECLS,
            2,
            ln::CELL_DECL_DATA_WORDS,
            ln::CELL_DECL_PTR_WORDS,
        );
        mb.set_u32(decls[0], ln::CELL_DECL_U32_NAME, 0);
        mb.set_u32(decls[0], ln::CELL_DECL_U32_VIEW, 1);
        mb.set_u32(decls[0], ln::CELL_DECL_U32_LIB, 2);
        mb.set_u32_list(0, decls[0].ptr_word + ln::CELL_DECL_PTR_PORTS, &[0, 1]);

        mb.set_u32(decls[1], ln::CELL_DECL_U32_NAME, 3);
        mb.set_u32(decls[1], ln::CELL_DECL_U32_VIEW, 1);
        mb.set_u32(decls[1], ln::CELL_DECL_U32_LIB, 4);
        mb.set_u32_list(0, decls[1].ptr_word + ln::CELL_DECL_PTR_PORTS, &[2, 3]);

        // topInst: name="top", view="netlist", cell=0
        let top_inst = mb.init_struct(
            0,
            root.ptr_word + ln::NETLIST_PTR_TOP_INST,
            ln::CELL_INST_DATA_WORDS,
            ln::CELL_INST_PTR_WORDS,
        );
        mb.set_u32(top_inst, ln::CELL_INST_U32_NAME, 0);
        mb.set_u32(top_inst, ln::CELL_INST_U32_VIEW, 1);
        mb.set_u32(top_inst, ln::CELL_INST_U32_CELL, 0);

        // instList: 0 = u_lut (decl=1) with INIT bitstring & SIM_MODE text property
        let insts = mb.init_struct_list(
            0,
            root.ptr_word + ln::NETLIST_PTR_INST_LIST,
            1,
            ln::CELL_INST_DATA_WORDS,
            ln::CELL_INST_PTR_WORDS,
        );
        mb.set_u32(insts[0], ln::CELL_INST_U32_NAME, 9);
        mb.set_u32(insts[0], ln::CELL_INST_U32_VIEW, 1);
        mb.set_u32(insts[0], ln::CELL_INST_U32_CELL, 1);
        let pm = mb.init_struct(
            0,
            insts[0].ptr_word + ln::CELL_INST_PTR_PROP_MAP,
            ln::PROP_MAP_DATA_WORDS,
            ln::PROP_MAP_PTR_WORDS,
        );
        let entries = mb.init_struct_list(
            0,
            pm.ptr_word + ln::PROP_MAP_PTR_ENTRIES,
            2,
            ln::PROP_ENTRY_DATA_WORDS,
            ln::PROP_ENTRY_PTR_WORDS,
        );
        mb.set_u32(entries[0], ln::PROP_ENTRY_U32_KEY, 12);
        mb.set_u16(
            entries[0],
            ln::PROP_ENTRY_U16_TAG,
            ln::PROP_ENTRY_TAG_BITSTRING,
        );
        let bs = mb.init_struct(
            0,
            entries[0].ptr_word + ln::PROP_ENTRY_PTR_BITSTRING,
            ln::BITSTRING_DATA_WORDS,
            ln::BITSTRING_PTR_WORDS,
        );
        mb.set_u32(bs, ln::BITSTRING_U32_WIDTH, 4);
        mb.set_u8_list(0, bs.ptr_word + ln::BITSTRING_PTR_DATA, &[0x08]);

        mb.set_u32(entries[1], ln::PROP_ENTRY_U32_KEY, 13);
        mb.set_u16(entries[1], ln::PROP_ENTRY_U16_TAG, ln::PROP_ENTRY_TAG_TEXT);
        mb.set_u32(entries[1], ln::PROP_ENTRY_U32_TEXT_OR_INT, 14);

        // cellList: 1 cell (index=0, insts=[0], nets=[n_a, n_y])
        let cells = mb.init_struct_list(
            0,
            root.ptr_word + ln::NETLIST_PTR_CELL_LIST,
            1,
            ln::CELL_DATA_WORDS,
            ln::CELL_PTR_WORDS,
        );
        mb.set_u32(cells[0], ln::CELL_U32_INDEX, 0);
        mb.set_u32_list(0, cells[0].ptr_word + ln::CELL_PTR_INSTS, &[0]);
        let nets = mb.init_struct_list(
            0,
            cells[0].ptr_word + ln::CELL_PTR_NETS,
            2,
            ln::NET_DATA_WORDS,
            ln::NET_PTR_WORDS,
        );
        // n_a connects extPort a[0] (bus idx=1) to inst 0 port I0 (port=2)
        mb.set_u32(nets[0], ln::NET_U32_NAME, 10);
        let pis0 = mb.init_struct_list(
            0,
            nets[0].ptr_word + ln::NET_PTR_PORT_INSTS,
            2,
            ln::PORT_INST_DATA_WORDS,
            ln::PORT_INST_PTR_WORDS,
        );
        mb.set_u32(pis0[0], ln::PORT_INST_U32_PORT, 0);
        mb.set_u16(
            pis0[0],
            ln::PORT_INST_U16_BUS_IDX_TAG,
            ln::PORT_INST_TAG_IDX,
        );
        mb.set_u32(pis0[0], ln::PORT_INST_U32_IDX, 1);
        mb.set_u16(
            pis0[0],
            ln::PORT_INST_U16_OWNER_TAG,
            ln::PORT_INST_TAG_EXT_PORT,
        );
        mb.set_u32(pis0[1], ln::PORT_INST_U32_PORT, 2);
        mb.set_u16(
            pis0[1],
            ln::PORT_INST_U16_BUS_IDX_TAG,
            ln::PORT_INST_TAG_SINGLE_BIT,
        );
        mb.set_u16(pis0[1], ln::PORT_INST_U16_OWNER_TAG, ln::PORT_INST_TAG_INST);
        mb.set_u32(pis0[1], ln::PORT_INST_U32_INST, 0);

        // n_y connects inst 0 port O (port=3) to extPort y (port=1)
        mb.set_u32(nets[1], ln::NET_U32_NAME, 11);
        let pis1 = mb.init_struct_list(
            0,
            nets[1].ptr_word + ln::NET_PTR_PORT_INSTS,
            2,
            ln::PORT_INST_DATA_WORDS,
            ln::PORT_INST_PTR_WORDS,
        );
        mb.set_u32(pis1[0], ln::PORT_INST_U32_PORT, 3);
        mb.set_u16(pis1[0], ln::PORT_INST_U16_OWNER_TAG, ln::PORT_INST_TAG_INST);
        mb.set_u32(pis1[0], ln::PORT_INST_U32_INST, 0);
        mb.set_u32(pis1[1], ln::PORT_INST_U32_PORT, 1);
        mb.set_u16(
            pis1[1],
            ln::PORT_INST_U16_OWNER_TAG,
            ln::PORT_INST_TAG_EXT_PORT,
        );

        let gz = mb.to_gzipped_unpacked_bytes();
        let decoded = InterchangeDevice::decode_upstream_logical_netlist(&gz, false).unwrap();
        assert_eq!(decoded.name, "adder_top");
        assert_eq!(decoded.ports[0].bus, Some((1, 0)));
        assert_eq!(
            decoded.insts[0].props.get("INIT"),
            Some(&UpstreamPropValue::Bitstring {
                width: 4,
                data: vec![0x08],
            })
        );
        assert_eq!(
            decoded.insts[0].props.get("SIM_MODE"),
            Some(&UpstreamPropValue::Text("FAST".into()))
        );

        let siloom_nl = decoded.to_siloom_netlist().unwrap();
        assert_eq!(siloom_nl.top_module, "top");
        assert_eq!(siloom_nl.cells.len(), 1);
        assert_eq!(siloom_nl.nets.len(), 2);
        assert_eq!(siloom_nl.top_ports.len(), 2);
        // Port `a[1:0]`: bus index 1 is `a[0]`, which is `bits[0]`; `a[1]` is unconnected.
        let a_bits = &siloom_nl.top_ports[0].bits;
        assert!(matches!(a_bits[0], Signal::Net(_)), "{a_bits:?}");
        assert_eq!(a_bits[1], Signal::Const(ConstBit::Zero));
        assert_eq!(
            siloom_nl.cells[0].params.get("INIT").map(String::as_str),
            Some("4'h08")
        );
    }

    #[test]
    fn upstream_physical_netlist_capnp_binary_roundtrip_all_segments() {
        let model = DecodedPhysNetlist {
            part: "xc7a35tcpg236-1".into(),
            placements: vec![DecodedCellPlacement {
                cell_name: "u_lut".into(),
                cell_type: "LUT6".into(),
                site: "SLICE_X0Y0".into(),
                bel: "A6LUT".into(),
                pin_map: vec![
                    DecodedPinMapping {
                        cell_pin: "I0".into(),
                        bel: "A6LUT".into(),
                        bel_pin: "A1".into(),
                        is_fixed: true,
                        other_cell: None,
                    },
                    DecodedPinMapping {
                        cell_pin: "O".into(),
                        bel: "A6LUT".into(),
                        bel_pin: "O6".into(),
                        is_fixed: false,
                        other_cell: Some(("u_other".into(), "LUT5".into())),
                    },
                ],
                other_bels: vec!["A5LUT".into()],
                is_bel_fixed: true,
                is_site_fixed: true,
                alt_site_type: "SLICEM".into(),
            }],
            phys_nets: vec![
                DecodedPhysNet {
                    name: "n_sig".into(),
                    net_type: PhysNetType::Signal,
                    sources: vec![DecodedRouteBranch {
                        segment: DecodedRouteSegment::BelPin {
                            site: "SLICE_X0Y0".into(),
                            bel: "A6LUT".into(),
                            pin: "O6".into(),
                        },
                        branches: vec![DecodedRouteBranch {
                            segment: DecodedRouteSegment::SitePip {
                                site: "SLICE_X0Y0".into(),
                                bel: "AMUX".into(),
                                pin: "O6".into(),
                                is_fixed: false,
                                is_inverting: true,
                            },
                            branches: vec![DecodedRouteBranch {
                                segment: DecodedRouteSegment::SitePin {
                                    site: "SLICE_X0Y0".into(),
                                    pin: "A_OUT".into(),
                                },
                                branches: vec![DecodedRouteBranch {
                                    segment: DecodedRouteSegment::Pip {
                                        tile: "INT_L_X0Y0".into(),
                                        wire0: "EE2BEG0".into(),
                                        wire1: "IMUX_L0".into(),
                                        forward: false,
                                        is_fixed: true,
                                        site: Some("SLICE_X0Y0".into()),
                                    },
                                    branches: vec![DecodedRouteBranch {
                                        segment: DecodedRouteSegment::BelPin {
                                            site: "SLICE_X1Y0".into(),
                                            bel: "AFF".into(),
                                            pin: "D".into(),
                                        },
                                        branches: Vec::new(),
                                    }],
                                }],
                            }],
                        }],
                    }],
                    stubs: Vec::new(),
                    stub_nodes: vec![DecodedPhysNode {
                        tile: "INT_L_X0Y0".into(),
                        wire: "DEAD_W".into(),
                        is_fixed: false,
                    }],
                },
                DecodedPhysNet {
                    name: "GLOBAL_LOGIC1".into(),
                    net_type: PhysNetType::Vcc,
                    sources: Vec::new(),
                    stubs: Vec::new(),
                    stub_nodes: Vec::new(),
                },
            ],
            phys_cells: vec![DecodedPhysCell {
                cell_name: "clk_pad".into(),
                phys_type: PhysCellType::Port,
            }],
            site_insts: vec![DecodedSiteInstance {
                site: "SLICE_X0Y0".into(),
                site_type: "SLICEL".into(),
            }],
            properties: vec![("TOOL".into(), "siloom".into())],
            null_net: Some(DecodedPhysNet {
                name: String::new(),
                net_type: PhysNetType::Signal,
                sources: Vec::new(),
                stubs: Vec::new(),
                stub_nodes: Vec::new(),
            }),
        };

        let gz1 = encode_phys_netlist_capnp(&model, true);
        let gz2 = encode_phys_netlist_capnp(&model, true);
        assert_eq!(
            gz1, gz2,
            "gzipped .phys encoding must be byte-deterministic"
        );
        assert!(gzip::is_gzip(&gz1));

        let raw = encode_phys_netlist_capnp(&model, false);
        assert!(!gzip::is_gzip(&raw));

        assert_eq!(decode_phys_netlist_capnp(&gz1, false).unwrap(), model);
        assert_eq!(decode_phys_netlist_capnp(&raw, false).unwrap(), model);
    }

    #[test]
    fn xilinx_7series_primitives_pack_place_route_and_emit_phys() {
        let dev = InterchangeDevice::synthetic_7series_grid(5, 5);
        let arch = XilinxArch::from_device(&dev);

        // Verify MMCM/PLL generated_clocks scaling.
        let mut mmcm_params = BTreeMap::new();
        mmcm_params.insert("CLKFBOUT_MULT_F".into(), "10.0".into());
        mmcm_params.insert("DIVCLK_DIVIDE".into(), "1".into());
        mmcm_params.insert("CLKOUT0_DIVIDE_F".into(), "5.0".into());
        mmcm_params.insert("CLKOUT1_DIVIDE".into(), "20".into());
        let gclks = arch.generated_clocks("MMCME2_ADV", &mmcm_params);
        assert_eq!(
            gclks,
            vec![
                ("CLKIN1", "CLKOUT0", 10_000, 5_000),
                ("CLKIN1", "CLKOUT1", 10_000, 20_000),
            ]
        );

        let mut nl = Netlist::new("xc7_top");
        let n_clk_pad = nl.add_net("clk_pad");
        let n_clk_mmcm = nl.add_net("clk_mmcm");
        let n_clk_g = nl.add_net("clk_g");
        nl.nets[n_clk_g.0 as usize].is_clock = true;
        let n_in = nl.add_net("in0");
        let n_vcc = nl.add_net("GLOBAL_LOGIC1");
        let n_gnd = nl.add_net("GLOBAL_LOGIC0");
        let n_lut = nl.add_net("lut_o");
        let n_co = nl.add_net("carry_co");
        let n_sum = nl.add_net("carry_sum");
        let n_dsp = nl.add_net("dsp_p");
        let n_ram = nl.add_net("ram_do");
        let n_q = nl.add_net("ff_q");

        for (name, dir, net) in [
            ("clk", PortDir::Input, n_clk_pad),
            ("in0", PortDir::Input, n_in),
            ("out0", PortDir::Output, n_q),
        ] {
            nl.top_ports.push(siloom_ir::TopPort {
                name: name.into(),
                dir,
                bits: vec![Signal::Net(net)],
            });
        }

        let c_ib_clk = nl.add_cell("ib_clk", "IBUF");
        nl.connect(c_ib_clk, "O", PortDir::Output, n_clk_pad)
            .unwrap();
        let c_mmcm = nl.add_cell("u_mmcm", "MMCME2_ADV");
        nl.connect(c_mmcm, "CLKIN1", PortDir::Input, n_clk_pad)
            .unwrap();
        nl.connect(c_mmcm, "CLKOUT0", PortDir::Output, n_clk_mmcm)
            .unwrap();
        let c_bufg = nl.add_cell("u_bufg", "BUFG");
        nl.connect(c_bufg, "I", PortDir::Input, n_clk_mmcm).unwrap();
        nl.connect(c_bufg, "O", PortDir::Output, n_clk_g).unwrap();

        let c_vcc = nl.add_cell("u_vcc", "VCC");
        nl.connect(c_vcc, "P", PortDir::Output, n_vcc).unwrap();
        let c_gnd = nl.add_cell("u_gnd", "GND");
        nl.connect(c_gnd, "G", PortDir::Output, n_gnd).unwrap();

        let c_ib0 = nl.add_cell("ib_in0", "IBUF");
        nl.connect(c_ib0, "O", PortDir::Output, n_in).unwrap();

        let c_lut = nl.add_cell("u_lut", "LUT6");
        nl.connect(c_lut, "I0", PortDir::Input, n_in).unwrap();
        nl.connect(c_lut, "O", PortDir::Output, n_lut).unwrap();

        // Two chained CARRY4 primitives using bracketed bus ports (S[0], CO[3], O[0]).
        let c_cy0 = nl.add_cell("u_cy0", "CARRY4");
        nl.connect(c_cy0, "CYINIT", PortDir::Input, n_gnd).unwrap();
        nl.connect(c_cy0, "S[0]", PortDir::Input, n_lut).unwrap();
        nl.connect(c_cy0, "DI[0]", PortDir::Input, n_in).unwrap();
        nl.connect(c_cy0, "CO[3]", PortDir::Output, n_co).unwrap();

        let c_cy1 = nl.add_cell("u_cy1", "CARRY4");
        nl.connect(c_cy1, "CI", PortDir::Input, n_co).unwrap();
        nl.connect(c_cy1, "S[0]", PortDir::Input, n_vcc).unwrap();
        nl.connect(c_cy1, "O[0]", PortDir::Output, n_sum).unwrap();

        let c_dsp = nl.add_cell("u_dsp", "DSP48E1");
        nl.connect(c_dsp, "CLK", PortDir::Input, n_clk_g).unwrap();
        nl.connect(c_dsp, "A[0]", PortDir::Input, n_sum).unwrap();
        nl.connect(c_dsp, "P[0]", PortDir::Output, n_dsp).unwrap();

        let c_ram = nl.add_cell("u_ram", "RAMB36E1");
        nl.connect(c_ram, "CLKARDCLK", PortDir::Input, n_clk_g)
            .unwrap();
        nl.connect(c_ram, "DIADI[0]", PortDir::Input, n_dsp)
            .unwrap();
        nl.connect(c_ram, "DOADO[0]", PortDir::Output, n_ram)
            .unwrap();

        let c_ff = nl.add_cell("u_ff", "FDRE");
        nl.connect(c_ff, "C", PortDir::Input, n_clk_g).unwrap();
        nl.connect(c_ff, "CE", PortDir::Input, n_vcc).unwrap();
        nl.connect(c_ff, "R", PortDir::Input, n_gnd).unwrap();
        nl.connect(c_ff, "D", PortDir::Input, n_ram).unwrap();
        nl.connect(c_ff, "Q", PortDir::Output, n_q).unwrap();

        let c_ob = nl.add_cell("ob_out0", "OBUF");
        nl.connect(c_ob, "I", PortDir::Input, n_q).unwrap();

        let xdc = InterchangeXdc::parse(
            "set_property PACKAGE_PIN A1 [get_ports clk]\n\
             set_property PACKAGE_PIN A2 [get_ports in0]\n\
             set_property PACKAGE_PIN A3 [get_ports out0]\n",
        )
        .unwrap();
        let packer = InterchangePacker::new(&dev, xdc);
        let packed = packer.pack(&nl, &dev).unwrap();

        // Verify logical -> Xilinx 7-series BEL pin remappings.
        assert_eq!(packed.physical_pin_by_name(c_lut, "I0"), "A1");
        assert_eq!(packed.physical_pin_by_name(c_lut, "O"), "O6");
        assert_eq!(packed.physical_pin_by_name(c_ff, "C"), "CK");
        assert_eq!(packed.physical_pin_by_name(c_ff, "R"), "SR");
        assert_eq!(packed.physical_pin_by_name(c_cy1, "CI"), "CIN");
        assert_eq!(packed.physical_pin_by_name(c_cy0, "CO[3]"), "CO3");
        assert_eq!(packed.physical_pin_by_name(c_bufg, "I"), "I0");
        // Verify CARRY4 vertical carry chain cluster.
        assert!(
            packed
                .clusters
                .iter()
                .any(|cl| cl.root == c_cy0 && cl.members == vec![(c_cy1, 0, 1, 0)])
        );

        let state = AnalyticalPlacer::default()
            .place(&dev, &arch, &packed, 7)
            .unwrap();
        let mut pr = state.to_placed_routed();
        PathFinderRouter::default()
            .route(RouteTarget::new(&dev, &arch, &packed), &mut pr)
            .unwrap();
        archcheck(&dev, &arch, &packed, &pr).unwrap();

        // Emit binary gzipped PhysicalNetlist.capnp (.phys) and round-trip decode it!
        let emitter = InterchangeEmitter::new(&dev);
        let phys_bytes = emitter.emit_phys_capnp(&packed, &pr, true).unwrap();
        assert!(gzip::is_gzip(&phys_bytes));
        let decoded = decode_phys_netlist_capnp(&phys_bytes, false).unwrap();
        assert_eq!(decoded.part, dev.meta.part);
        assert_eq!(decoded.placements.len(), nl.cells.len());
        assert_eq!(decoded.phys_nets.len(), nl.nets.len());
        assert!(!decoded.site_insts.is_empty());
        assert!(
            decoded
                .phys_nets
                .iter()
                .any(|n| n.name == "GLOBAL_LOGIC1" && n.net_type == PhysNetType::Vcc)
        );
        assert!(
            decoded
                .phys_nets
                .iter()
                .any(|n| n.name == "GLOBAL_LOGIC0" && n.net_type == PhysNetType::Gnd)
        );
    }

    #[test]
    fn phys_netlist_keeps_the_sinks_of_an_undriven_net_as_stubs() {
        let dev = InterchangeDevice::synthetic_7series_grid(4, 4);
        let arch = XilinxArch::from_device(&dev);
        let mut nl = Netlist::new("undriven");
        let ext_in = nl.add_net("ext_in");
        let y = nl.add_net("y");
        let lut = nl.add_cell("u_lut", "LUT6");
        nl.cells[lut].params.insert("INIT".into(), "64'h2".into());
        nl.connect(lut, "I0", PortDir::Input, ext_in).unwrap();
        nl.connect(lut, "O", PortDir::Output, y).unwrap();

        let packed = InterchangePacker::new(&dev, InterchangeXdc::default())
            .pack(&nl, &dev)
            .unwrap();
        let pr = AnalyticalPlacer::default()
            .place(&dev, &arch, &packed, 1)
            .unwrap()
            .to_placed_routed();
        let phys = InterchangeEmitter::new(&dev)
            .build_phys_netlist(&packed, &pr)
            .unwrap();
        let net = phys
            .phys_nets
            .iter()
            .find(|n| n.name == "ext_in")
            .expect("net is emitted");
        assert!(net.sources.is_empty());
        assert_eq!(net.stubs.len(), 1, "{:?}", net.stubs);
        assert!(matches!(
            net.stubs[0].segment,
            emit::DecodedRouteSegment::BelPin { .. }
        ));
    }

    #[test]
    fn xilinx_control_set_slice_isolation_and_bram_overlap_legality() {
        let dev = InterchangeDevice::synthetic_7series_grid(4, 4);
        let arch = XilinxArch::from_device(&dev);

        // CARRY4 BEL must reject CARRY8 cell and vice versa.
        assert!(arch.bel_accepts_cell("CARRY4", "CARRY4"));
        assert!(!arch.bel_accepts_cell("CARRY4", "CARRY8"));
        assert!(arch.bel_accepts_cell("CARRY8", "CARRY8"));
        assert!(!arch.bel_accepts_cell("CARRY8", "CARRY4"));

        // Find two FFs in slice 0 (z < 16) and one FF in slice 1 (z >= 16) of the SAME CLB tile (1,1).
        let tile_bels = TileBelIndex::build(&dev);
        let s0_ffs: Vec<BelId> = tile_bels
            .tile_bels(1, 1)
            .iter()
            .copied()
            .filter(|&b| dev.bel_kind(b) == Some("FDRE") && dev.bel_z(b).unwrap() < 16)
            .collect();
        let s1_ffs: Vec<BelId> = tile_bels
            .tile_bels(1, 1)
            .iter()
            .copied()
            .filter(|&b| dev.bel_kind(b) == Some("FDRE") && dev.bel_z(b).unwrap() >= 16)
            .collect();
        assert!(s0_ffs.len() >= 2 && !s1_ffs.is_empty());

        // Two FFs on the same clock net, one clocking on the falling edge:
        // the clock inverter is shared, so they cannot share a slice.
        let mut inv = Netlist::new("clk_inv_test");
        let inv_clk = inv.add_net("clk");
        let inv_ffs = ["ff0", "ff1"].map(|name| {
            let ff = inv.add_cell(name, "FDRE");
            inv.connect(ff, "C", PortDir::Input, inv_clk).unwrap();
            ff
        });
        assert!(arch::ffs_slice_compatible(&inv, inv_ffs[0], inv_ffs[1]));
        inv.cells[inv_ffs[1]]
            .params
            .insert("IS_C_INVERTED".into(), "1".into());
        assert!(!arch::ffs_slice_compatible(&inv, inv_ffs[0], inv_ffs[1]));
        let inv_packed = siloom_physdb::PackedDesign::from_netlist(inv);
        let mut inv_same_slice = BTreeMap::new();
        inv_same_slice.insert(inv_ffs[0], s0_ffs[0]);
        inv_same_slice.insert(inv_ffs[1], s0_ffs[1]);
        assert!(
            arch.check_placement_legality(&dev, &inv_packed, &inv_same_slice)
                .is_err()
        );
        assert!(
            InterchangeArch
                .check_placement_legality(&dev, &inv_packed, &inv_same_slice)
                .is_err()
        );

        // Two FFs with same CLK but DIFFERENT CE.
        let mut nl = Netlist::new("ce_test");
        let clk = nl.add_net("clk");
        let ce_a = nl.add_net("ce_a");
        let ce_b = nl.add_net("ce_b");
        let ff0 = nl.add_cell("ff0", "FDRE");
        let ff1 = nl.add_cell("ff1", "FDRE");
        nl.connect(ff0, "C", PortDir::Input, clk).unwrap();
        nl.connect(ff0, "CE", PortDir::Input, ce_a).unwrap();
        nl.connect(ff1, "C", PortDir::Input, clk).unwrap();
        nl.connect(ff1, "CE", PortDir::Input, ce_b).unwrap();
        let packed = siloom_physdb::PackedDesign::from_netlist(nl);

        // Same SLICE (s0) with different CE -> ILLEGAL for both InterchangeArch and XilinxArch.
        let mut same_slice = BTreeMap::new();
        same_slice.insert(ff0, s0_ffs[0]);
        same_slice.insert(ff1, s0_ffs[1]);
        assert!(
            arch.check_placement_legality(&dev, &packed, &same_slice)
                .is_err()
        );
        assert!(
            InterchangeArch
                .check_placement_legality(&dev, &packed, &same_slice)
                .is_err()
        );

        // Different SLICEs (s0 vs s1) in the SAME CLB tile -> LEGAL!
        let mut diff_slice = BTreeMap::new();
        diff_slice.insert(ff0, s0_ffs[0]);
        diff_slice.insert(ff1, s1_ffs[0]);
        assert!(
            arch.check_placement_legality(&dev, &packed, &diff_slice)
                .is_ok()
        );
        assert!(
            InterchangeArch
                .check_placement_legality(&dev, &packed, &diff_slice)
                .is_ok()
        );

        // BRAM footprint conflict: RAMB36E1 and RAMB18E1 in the same tile (2, 1) -> ILLEGAL.
        let r36 = tile_bels
            .tile_bels(2, 1)
            .iter()
            .copied()
            .find(|&b| dev.bel_kind(b) == Some("RAMB36E1"))
            .unwrap();
        let r18 = tile_bels
            .tile_bels(2, 1)
            .iter()
            .copied()
            .find(|&b| dev.bel_kind(b) == Some("RAMB18E1"))
            .unwrap();
        let mut bram_nl = Netlist::new("bram_overlap");
        let c36 = bram_nl.add_cell("u_r36", "RAMB36E1");
        let c18 = bram_nl.add_cell("u_r18", "RAMB18E1");
        let bram_packed = siloom_physdb::PackedDesign::from_netlist(bram_nl);
        let mut bram_map = BTreeMap::new();
        bram_map.insert(c36, r36);
        bram_map.insert(c18, r18);
        assert!(
            arch.check_placement_legality(&dev, &bram_packed, &bram_map)
                .is_err()
        );
        assert!(
            InterchangeArch
                .check_placement_legality(&dev, &bram_packed, &bram_map)
                .is_err()
        );
    }

    #[test]
    fn golden_capnp_1_5_phys_netlist_decode() {
        // Independently generated by `capnp 1.5.0` from upstream CHIPS Alliance `PhysicalNetlist.capnp`
        // (commit c985b46) exercising all 4 RouteSegment variants (belPin, sitePin, pip, sitePIP).
        const GOLDEN_PHYS_BIN: &[u8] = &[
            0x00, 0x00, 0x00, 0x00, 0x51, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x08, 0x00, 0x1d, 0x00, 0x00, 0x00, 0x82, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00,
            0x2f, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xb1, 0x00, 0x00, 0x00, 0x6e, 0x00, 0x00, 0x00,
            0x1d, 0x01, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x21, 0x01, 0x00, 0x00, 0x07, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x78, 0x63, 0x37, 0x61,
            0x33, 0x35, 0x74, 0x63, 0x70, 0x67, 0x32, 0x33, 0x36, 0x2d, 0x31, 0x00, 0x04, 0x00,
            0x00, 0x00, 0x03, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0b, 0x00,
            0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x02, 0x00, 0x01, 0x00, 0x04, 0x00,
            0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x03, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00,
            0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x02, 0x00,
            0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
            0x03, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00,
            0x00, 0x00, 0x01, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x04, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x1f, 0x00,
            0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
            0x01, 0x00, 0x02, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00,
            0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00,
            0x07, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
            0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00,
            0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00,
            0x2a, 0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x5a, 0x00, 0x00, 0x00, 0x35, 0x00,
            0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x35, 0x00, 0x00, 0x00, 0x1a, 0x00, 0x00, 0x00,
            0x35, 0x00, 0x00, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x35, 0x00, 0x00, 0x00, 0x1a, 0x00,
            0x00, 0x00, 0x35, 0x00, 0x00, 0x00, 0x5a, 0x00, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00,
            0x1a, 0x00, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x39, 0x00,
            0x00, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x3a, 0x00, 0x00, 0x00,
            0x39, 0x00, 0x00, 0x00, 0x12, 0x00, 0x00, 0x00, 0x75, 0x5f, 0x6c, 0x75, 0x74, 0x00,
            0x00, 0x00, 0x4c, 0x55, 0x54, 0x32, 0x00, 0x00, 0x00, 0x00, 0x53, 0x4c, 0x49, 0x43,
            0x45, 0x5f, 0x58, 0x30, 0x59, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x41, 0x36,
            0x4c, 0x55, 0x54, 0x00, 0x00, 0x00, 0x49, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x41, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6e, 0x31, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x49, 0x4e, 0x54, 0x5f, 0x4c, 0x5f, 0x58, 0x30, 0x59, 0x30, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x57, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x57, 0x31,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4f, 0x36, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x53, 0x4c, 0x49, 0x43, 0x45, 0x4c, 0x00, 0x00, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
            0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
        ];

        let decoded = decode_phys_netlist_capnp(GOLDEN_PHYS_BIN, false).unwrap();
        assert_eq!(decoded.part, "xc7a35tcpg236-1");
        assert_eq!(decoded.placements.len(), 1);
        let p = &decoded.placements[0];
        assert_eq!(p.cell_name, "u_lut");
        assert_eq!(p.cell_type, "LUT2");
        assert_eq!(p.site, "SLICE_X0Y0");
        assert_eq!(p.bel, "A6LUT");
        assert!(p.is_bel_fixed);
        assert!(!p.is_site_fixed);
        assert_eq!(p.alt_site_type, "SLICEL");
        assert_eq!(p.pin_map.len(), 1);
        assert_eq!(p.pin_map[0].cell_pin, "I0");
        assert_eq!(p.pin_map[0].bel_pin, "A1");
        assert!(p.pin_map[0].is_fixed);

        assert_eq!(decoded.phys_nets.len(), 1);
        let net = &decoded.phys_nets[0];
        assert_eq!(net.name, "n1");
        assert_eq!(net.net_type, PhysNetType::Signal);
        let b0 = &net.sources[0];
        assert_eq!(
            b0.segment,
            DecodedRouteSegment::BelPin {
                site: "SLICE_X0Y0".into(),
                bel: "A6LUT".into(),
                pin: "O6".into(),
            }
        );
        let b1 = &b0.branches[0];
        assert_eq!(
            b1.segment,
            DecodedRouteSegment::SitePin {
                site: "SLICE_X0Y0".into(),
                pin: "A".into(),
            }
        );
        let b2 = &b1.branches[0];
        assert_eq!(
            b2.segment,
            DecodedRouteSegment::Pip {
                tile: "INT_L_X0Y0".into(),
                wire0: "W0".into(),
                wire1: "W1".into(),
                forward: true,
                is_fixed: false,
                site: None,
            }
        );
        let b3 = &b2.branches[0];
        assert_eq!(
            b3.segment,
            DecodedRouteSegment::SitePip {
                site: "SLICE_X0Y0".into(),
                bel: "A6LUT".into(),
                pin: "A1".into(),
                is_fixed: false,
                is_inverting: false,
            }
        );
        assert_eq!(decoded.site_insts.len(), 1);
        assert_eq!(decoded.site_insts[0].site, "SLICE_X0Y0");
        assert_eq!(decoded.site_insts[0].site_type, "SLICEL");
    }

    #[test]
    fn gzip_dynamic_huffman_and_member_history_isolation() {
        // Externally generated (zlib/gzip level 9) dynamic-Huffman (BTYPE=2) gzip stream.
        const DYNAMIC_GZ: &[u8] = &[
            0x1f, 0x8b, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xff, 0xed, 0x8e, 0x5b, 0x0a,
            0x02, 0x21, 0x18, 0x46, 0xb7, 0xe2, 0x06, 0x42, 0x1d, 0x07, 0x09, 0x84, 0x40, 0x7f,
            0x6d, 0x90, 0x74, 0x1c, 0xbc, 0x84, 0x3e, 0xb9, 0xff, 0x5d, 0x64, 0x19, 0xb4, 0x81,
            0x1e, 0xe7, 0xf5, 0x7c, 0x17, 0x4e, 0x72, 0x16, 0x4c, 0xaf, 0xa4, 0x11, 0x2c, 0xb9,
            0x2b, 0x19, 0x07, 0x8e, 0x2e, 0x37, 0x64, 0xf7, 0xdc, 0xdd, 0xc4, 0xc6, 0x2c, 0xca,
            0x6c, 0xe4, 0x43, 0x7d, 0xa9, 0xdd, 0x11, 0x81, 0x40, 0xc6, 0xd8, 0xd6, 0x5e, 0x69,
            0x5b, 0x30, 0x04, 0xf6, 0xce, 0x7e, 0x88, 0x61, 0xb0, 0xbb, 0x40, 0x51, 0x7a, 0xc5,
            0xb8, 0xa1, 0xf3, 0x45, 0x07, 0xa9, 0xc3, 0x58, 0xea, 0x74, 0xac, 0xd7, 0x09, 0x29,
            0x3e, 0x06, 0xf0, 0x1e, 0xbc, 0x59, 0xba, 0xd4, 0xcf, 0x59, 0x04, 0xf7, 0x08, 0x25,
            0x8f, 0x40, 0x95, 0xfb, 0x06, 0x39, 0x7e, 0x2d, 0x82, 0x40, 0xe9, 0x54, 0x3d, 0x55,
            0x4f, 0xd5, 0x7f, 0xab, 0xbe, 0x00, 0x64, 0x0b, 0x39, 0x75, 0x02, 0x04, 0x00, 0x00,
        ];
        let expected = (b"SLICE_X0Y0/A6LUT/O6 -> INT_L_X0Y0/EE2BEG0 -> IMUX_L0; \
CARRY4_X1Y2/CO3 -> CARRY4_X1Y3/CIN; RAMB36E1_X0Y0/DOADO0; \
DSP48E1_X0Y1/P0; MMCME2_ADV_X0Y0/CLKOUT0; BUFGCTRL_X0Y0/O; ")
            .repeat(6);
        assert_eq!(gzip::decompress(DYNAMIC_GZ, 4096).unwrap(), expected);

        // Concatenated member 2 trying to back-reference into member 1's output must fail closed!
        let mut bad_concat = gzip::compress(b"FIRST_MEMBER_BYTES");
        // Member 2: valid gzip header + fixed-Huffman block (BFINAL=1, BTYPE=01) immediately
        // emitting length=3 (sym 257 = 7-bit 0000001) + dist=1 (5-bit 00000) + EOB (sym 256 = 7-bit 0000000).
        // Bitstream LSB-first: 1 (BFINAL), 10 (BTYPE=1), 0000001 (sym 257 MSB-first -> 0b1000000),
        // 00000 (dist 0), 0000000 (EOB).
        // Bits: [1, 1, 0, 0,0,0,0,0,0,1, 0,0,0,0,0, 0,0,0,0,0,0,0] = 0x03, 0x02, 0x00
        bad_concat.extend_from_slice(&[0x1f, 0x8b, 0x08, 0, 0, 0, 0, 0, 0, 0xff]);
        bad_concat.extend_from_slice(&[0x03, 0x02, 0x00]);
        bad_concat.extend_from_slice(&[0; 8]); // dummy trailer
        assert!(matches!(
            gzip::decompress(&bad_concat, 1024),
            Err(GzipError::InvalidStream(_))
        ));
    }

    #[test]
    fn capnp_missing_nul_text_and_traversal_budget_fail_closed() {
        // Missing NUL terminator in Text must fail closed.
        let mut mb = MessageBuilder::new();
        let root = mb.init_root(0, 1);
        mb.set_u8_list(0, root.ptr_word, b"NO_NUL");
        let bytes = mb.to_unpacked_bytes();
        let reader = MessageReader::from_unpacked(&bytes).unwrap();
        assert!(matches!(
            reader.root_struct().unwrap().get_text(0),
            Err(CapnpError::InvalidPointer(_))
        ));

        // A list of zero-sized elements claims 2^29 entries in one word: it
        // must not be handed out, in range or not.
        for offset in [0u64, 999_999] {
            let root_ptr: u64 = 1 << 48; // struct, no data, one pointer
            let void_list: u64 = 1 | (offset << 2) | (0x1fff_ffff << 35);
            let mut msg = Vec::new();
            msg.extend_from_slice(&0u32.to_le_bytes()); // one segment
            msg.extend_from_slice(&2u32.to_le_bytes()); // of two words
            msg.extend_from_slice(&root_ptr.to_le_bytes());
            msg.extend_from_slice(&void_list.to_le_bytes());
            let reader = MessageReader::from_unpacked(&msg).unwrap();
            assert!(reader.root_struct().unwrap().get_list(0).is_err());
        }

        // A double-far landing pad whose tag word carries an offset is malformed.
        let double_far = |tag_offset: u64| {
            let far: u64 = 2 | (1 << 2) | (1 << 32); // double-far to segment 1, word 0
            let pad0: u64 = 2 | (2 << 32); // far to segment 2, word 0
            let pad1: u64 = (tag_offset << 2) | (1 << 32); // struct tag: one data word
            let mut msg = Vec::new();
            msg.extend_from_slice(&2u32.to_le_bytes()); // three segments
            for len in [1u32, 2, 1] {
                msg.extend_from_slice(&len.to_le_bytes());
            }
            for word in [far, pad0, pad1, 0x1234] {
                msg.extend_from_slice(&word.to_le_bytes());
            }
            msg
        };
        let good = MessageReader::from_unpacked(&double_far(0)).unwrap();
        assert_eq!(good.root_struct().unwrap().get_u32(0), 0x1234);
        let bad = MessageReader::from_unpacked(&double_far(5)).unwrap();
        assert!(matches!(
            bad.root_struct(),
            Err(CapnpError::InvalidPointer(_))
        ));

        // Tight traversal budget must fail closed on repeated reads.
        let mut mb2 = MessageBuilder::new();
        let r2 = mb2.init_root(1, 1);
        mb2.set_u32_list(0, r2.ptr_word, &[1, 2, 3, 4, 5, 6, 7, 8]);
        let bytes2 = mb2.to_unpacked_bytes();
        let opts = ReaderOptions {
            max_traversal_words: 3,
            ..ReaderOptions::default()
        };
        let reader2 = MessageReader::from_unpacked_with_options(&bytes2, opts).unwrap();
        let rs2 = reader2.root_struct().unwrap();
        assert!(matches!(
            rs2.get_list(0),
            Err(CapnpError::TraversalLimitExceeded)
        ));
    }

    #[test]
    fn logical_netlist_conversion_rejects_invalid_ownership_and_bus_bounds() {
        let base = UpstreamLogicalNetlist {
            name: "bad".into(),
            props: BTreeMap::new(),
            ports: vec![
                UpstreamPort {
                    name: "bus_a".into(),
                    dir: PortDir::Input,
                    bus: Some((3, 0)),
                    props: BTreeMap::new(),
                },
                UpstreamPort {
                    name: "other_port".into(),
                    dir: PortDir::Input,
                    bus: None,
                    props: BTreeMap::new(),
                },
            ],
            cell_decls: vec![UpstreamCellDecl {
                name: "top".into(),
                view: "netlist".into(),
                lib: "work".into(),
                ports: vec![0], // Does NOT own port 1
                props: BTreeMap::new(),
            }],
            top_inst: Some(UpstreamCellInst {
                name: "top".into(),
                view: "netlist".into(),
                cell_decl: 0,
                props: BTreeMap::new(),
            }),
            insts: Vec::new(),
            cells: vec![UpstreamCell {
                decl_index: 0,
                insts: Vec::new(),
                nets: vec![UpstreamNet {
                    name: "n0".into(),
                    port_insts: vec![UpstreamPortInst {
                        port: 1, // Not owned by top decl!
                        bus_idx: None,
                        inst: None,
                    }],
                    props: BTreeMap::new(),
                }],
            }],
        };
        assert!(base.to_siloom_netlist().is_err());

        // Out-of-range bus index must fail closed.
        let mut bad_bus = base.clone();
        bad_bus.cells[0].nets[0].port_insts[0] = UpstreamPortInst {
            port: 0,
            bus_idx: Some(9), // bus is [3:0], max index is 3
            inst: None,
        };
        assert!(bad_bus.to_siloom_netlist().is_err());

        // SingleBit on bus port must fail closed.
        bad_bus.cells[0].nets[0].port_insts[0] = UpstreamPortInst {
            port: 0,
            bus_idx: None,
            inst: None,
        };
        assert!(bad_bus.to_siloom_netlist().is_err());

        // Huge bus width must fail closed before allocation.
        let mut huge_bus = base;
        huge_bus.ports[0].bus = Some((1_000_000, 0));
        huge_bus.cells[0].nets.clear();
        assert!(huge_bus.to_siloom_netlist().is_err());
    }

    #[test]
    fn ultrascale_half_slice_ce_groups_reordered_bels_and_cmt_defaults() {
        // LUT5 BEL must reject LUT6 cell.
        assert!(InterchangeArch.bel_accepts_cell("LUT5", "LUT5"));
        assert!(!InterchangeArch.bel_accepts_cell("LUT5", "LUT6"));

        // MMCM/PLL default generated clocks (when dividers are omitted) + CLKIN2 selection.
        let empty = BTreeMap::new();
        assert_eq!(
            InterchangeArch.generated_clocks("MMCME2_ADV", &empty),
            vec![("CLKIN1", "CLKOUT0", 5_000, 1_000)]
        );
        let mut clkin2_params = BTreeMap::new();
        clkin2_params.insert("CLKINSEL".into(), "0".into());
        clkin2_params.insert("CLKOUT0_DIVIDE".into(), "2".into());
        assert_eq!(
            InterchangeArch.generated_clocks("MMCME4_ADV", &clkin2_params),
            vec![("CLKIN2", "CLKOUT0", 5_000, 2_000)]
        );

        // Construct an UltraScale+ SLICEL with reordered BELs: AFF, BFF, AFF2, EFF.
        let mut dev = InterchangeDevice::synthetic_versal_grid(3, 3);
        let coord = siloom_physdb::TileCoord { x: 1, y: 1 };
        let base_bel = dev.bels.len() as u32;
        for (idx, bname) in ["EFF", "AFF2", "BFF", "AFF"].into_iter().enumerate() {
            dev.bels.push(InterchangeBel {
                id: BelId(base_bel + idx as u32),
                tile_name: "CLEL_X1Y1".into(),
                site_name: "SLICE_US_X1Y1".into(),
                site_type: "SLICEL".into(),
                bel_name: bname.into(),
                kind: "FDRE".into(),
                coord,
                z: 100 + idx as u16,
                pins: BTreeMap::new(),
            });
        }
        let b_eff = BelId(base_bel);
        let b_aff2 = BelId(base_bel + 1);
        let b_bff = BelId(base_bel + 2);
        let b_aff = BelId(base_bel + 3);
        let arch = XilinxArch::from_device(&dev);
        let tile_bels = TileBelIndex::build(&dev);

        let mut nl = Netlist::new("us_cs");
        let clk1 = nl.add_net("clk1");
        let clk2 = nl.add_net("clk2");
        let ce1 = nl.add_net("ce1");
        let ce2 = nl.add_net("ce2");
        let f_a = nl.add_cell("f_a", "FDRE");
        let f_a2 = nl.add_cell("f_a2", "FDRE");
        let f_e = nl.add_cell("f_e", "FDRE");
        nl.connect(f_a, "C", PortDir::Input, clk1).unwrap();
        nl.connect(f_a, "CE", PortDir::Input, ce1).unwrap();
        nl.connect(f_a2, "C", PortDir::Input, clk1).unwrap();
        nl.connect(f_a2, "CE", PortDir::Input, ce2).unwrap();
        nl.connect(f_e, "C", PortDir::Input, clk2).unwrap();
        nl.connect(f_e, "CE", PortDir::Input, ce2).unwrap();
        let packed = siloom_physdb::PackedDesign::from_netlist(nl);

        // AFF (clk1, ce1) + AFF2 (clk1, ce2) + EFF (clk2, ce2) in the SAME UltraScale+ site -> LEGAL!
        let mut legal_map = BTreeMap::new();
        legal_map.insert(f_a, b_aff);
        legal_map.insert(f_a2, b_aff2);
        legal_map.insert(f_e, b_eff);
        assert!(
            arch.check_placement_legality(&dev, &packed, &legal_map)
                .is_ok()
        );

        // AFF (clk1, ce1) + BFF (clk1, ce2) share the primary A-D CE group -> ILLEGAL!
        let mut illegal_ce = BTreeMap::new();
        illegal_ce.insert(f_a, b_aff);
        illegal_ce.insert(f_a2, b_bff);
        assert!(
            arch.check_placement_legality(&dev, &packed, &illegal_ce)
                .is_err()
        );

        // Verify incremental check_move_legality agrees with full legality!
        let cell_to_bel = vec![Some(b_aff), Some(b_bff), None];
        let mut bel_to_cell = vec![None; dev.num_bels()];
        bel_to_cell[b_aff.0 as usize] = Some(f_a);
        bel_to_cell[b_bff.0 as usize] = Some(f_a2);
        assert!(
            arch.check_move_legality(
                &dev,
                &packed,
                &cell_to_bel,
                &bel_to_cell,
                &tile_bels,
                &[f_a2]
            )
            .is_err()
        );
    }

    #[test]
    fn packer_rejects_ambiguous_bel_pin_maps_and_end_to_end_upstream_device() {
        // 1. Two permissible LUT6 BELs with different pin names must fail closed during pack.
        let mut dev = InterchangeDevice::synthetic_7series_grid(4, 4);
        let lut_bel = dev.bels.iter_mut().find(|b| b.kind == "LUT6").unwrap();
        let w = *lut_bel.pins.values().next().unwrap();
        lut_bel.pins.clear();
        lut_bel.pins.insert("I0".into(), w);
        lut_bel.pins.insert("O".into(), w);

        let mut amb_nl = Netlist::new("amb");
        let n0 = amb_nl.add_net("n0");
        let n1 = amb_nl.add_net("n1");
        let c0 = amb_nl.add_cell("u0", "LUT6");
        amb_nl.connect(c0, "I0", PortDir::Input, n0).unwrap();
        amb_nl.connect(c0, "O", PortDir::Output, n1).unwrap();
        let packer = InterchangePacker::new(&dev, InterchangeXdc::default());
        assert!(matches!(
            packer.pack(&amb_nl, &dev),
            Err(PackError::Failed(_))
        ));

        // 2. End-to-end: build upstream DeviceResources.capnp -> decode -> pack -> place -> route -> archcheck -> emit .phys -> decode .phys!
        use crate::schema::device_resources as dr;
        let mut mb = MessageBuilder::new();
        let root = mb.init_root(dr::DEVICE_DATA_WORDS, dr::DEVICE_PTR_WORDS);
        mb.set_text(0, root.ptr_word + dr::DEVICE_PTR_NAME, "xc7a35t-e2e");
        let strs = [
            "T_X0Y0",     // 0
            "TT_COMBO",   // 1
            "IOB_X0Y0",   // 2
            "IOB33",      // 3
            "IOB",        // 4
            "O",          // 5
            "I",          // 6
            "SLICE_X0Y0", // 7
            "SLICEL",     // 8
            "A6LUT",      // 9
            "LUT6",       // 10
            "A1",         // 11
            "O6",         // 12
            "SW_IO_O",    // 13
            "SW_IO_I",    // 14
            "SW_A1",      // 15
            "SW_O6",      // 16
            "TW_0",       // 17
            "TW_1",       // 18
            "TW_2",       // 19
            "TW_3",       // 20
            "cpg236",     // 21
            "P1",         // 22
            "P2",         // 23
            "IOB_X0Y1",   // 24
            "I0",         // 25
        ];
        mb.set_text_list(0, root.ptr_word + dr::DEVICE_PTR_STR_LIST, &strs);

        // SiteTypes: 0 = IOB33 (IOB BEL with O, I), 1 = SLICEL (A6LUT BEL with A1, O6)
        let st_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_SITE_TYPE_LIST,
            2,
            dr::SITE_TYPE_DATA_WORDS,
            dr::SITE_TYPE_PTR_WORDS,
        );
        // SiteType 0: IOB33
        mb.set_u32(st_list[0], dr::SITE_TYPE_U32_NAME, 3);
        let io_bps = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_BEL_PINS,
            2,
            dr::BEL_PIN_DATA_WORDS,
            dr::BEL_PIN_PTR_WORDS,
        );
        mb.set_u32(io_bps[0], dr::BEL_PIN_U32_NAME, 5); // O
        mb.set_u16(io_bps[0], dr::BEL_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(io_bps[0], dr::BEL_PIN_U32_BEL, 4);
        mb.set_u32(io_bps[1], dr::BEL_PIN_U32_NAME, 6); // I
        mb.set_u16(io_bps[1], dr::BEL_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(io_bps[1], dr::BEL_PIN_U32_BEL, 4);
        let io_sps = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_PINS,
            2,
            dr::SITE_PIN_DATA_WORDS,
            dr::SITE_PIN_PTR_WORDS,
        );
        mb.set_u32(io_sps[0], dr::SITE_PIN_U32_NAME, 5);
        mb.set_u16(io_sps[0], dr::SITE_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(io_sps[0], dr::SITE_PIN_U32_BELPIN, 0);
        mb.set_u16(io_sps[0], dr::SITE_PIN_U16_MODEL_TAG, 2);
        mb.set_u32(io_sps[1], dr::SITE_PIN_U32_NAME, 6);
        mb.set_u16(io_sps[1], dr::SITE_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(io_sps[1], dr::SITE_PIN_U32_BELPIN, 1);
        mb.set_u16(io_sps[1], dr::SITE_PIN_U16_MODEL_TAG, 2);
        let io_bels = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_BELS,
            1,
            dr::BEL_DATA_WORDS,
            dr::BEL_PTR_WORDS,
        );
        mb.set_u32(io_bels[0], dr::BEL_U32_NAME, 4);
        mb.set_u32(io_bels[0], dr::BEL_U32_TYPE, 4);
        mb.set_u16(io_bels[0], dr::BEL_U16_CATEGORY, dr::BEL_CAT_LOGIC);
        mb.set_u32_list(0, io_bels[0].ptr_word + dr::BEL_PTR_PINS, &[0, 1]);
        let io_sws = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_SITE_WIRES,
            2,
            dr::SITE_WIRE_DATA_WORDS,
            dr::SITE_WIRE_PTR_WORDS,
        );
        mb.set_u32(io_sws[0], dr::SITE_WIRE_U32_NAME, 13);
        mb.set_u32_list(0, io_sws[0].ptr_word + dr::SITE_WIRE_PTR_PINS, &[0]);
        mb.set_u32(io_sws[1], dr::SITE_WIRE_U32_NAME, 14);
        mb.set_u32_list(0, io_sws[1].ptr_word + dr::SITE_WIRE_PTR_PINS, &[1]);

        // SiteType 1: SLICEL
        mb.set_u32(st_list[1], dr::SITE_TYPE_U32_NAME, 8);
        let sl_bps = mb.init_struct_list(
            0,
            st_list[1].ptr_word + dr::SITE_TYPE_PTR_BEL_PINS,
            2,
            dr::BEL_PIN_DATA_WORDS,
            dr::BEL_PIN_PTR_WORDS,
        );
        mb.set_u32(sl_bps[0], dr::BEL_PIN_U32_NAME, 11); // A1
        mb.set_u16(sl_bps[0], dr::BEL_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(sl_bps[0], dr::BEL_PIN_U32_BEL, 9);
        mb.set_u32(sl_bps[1], dr::BEL_PIN_U32_NAME, 12); // O6
        mb.set_u16(sl_bps[1], dr::BEL_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(sl_bps[1], dr::BEL_PIN_U32_BEL, 9);
        let sl_sps = mb.init_struct_list(
            0,
            st_list[1].ptr_word + dr::SITE_TYPE_PTR_PINS,
            2,
            dr::SITE_PIN_DATA_WORDS,
            dr::SITE_PIN_PTR_WORDS,
        );
        mb.set_u32(sl_sps[0], dr::SITE_PIN_U32_NAME, 11);
        mb.set_u16(sl_sps[0], dr::SITE_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(sl_sps[0], dr::SITE_PIN_U32_BELPIN, 0);
        mb.set_u16(sl_sps[0], dr::SITE_PIN_U16_MODEL_TAG, 2);
        mb.set_u32(sl_sps[1], dr::SITE_PIN_U32_NAME, 12);
        mb.set_u16(sl_sps[1], dr::SITE_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(sl_sps[1], dr::SITE_PIN_U32_BELPIN, 1);
        mb.set_u16(sl_sps[1], dr::SITE_PIN_U16_MODEL_TAG, 2);
        let sl_bels = mb.init_struct_list(
            0,
            st_list[1].ptr_word + dr::SITE_TYPE_PTR_BELS,
            1,
            dr::BEL_DATA_WORDS,
            dr::BEL_PTR_WORDS,
        );
        mb.set_u32(sl_bels[0], dr::BEL_U32_NAME, 9);
        mb.set_u32(sl_bels[0], dr::BEL_U32_TYPE, 10);
        mb.set_u16(sl_bels[0], dr::BEL_U16_CATEGORY, dr::BEL_CAT_LOGIC);
        mb.set_u32_list(0, sl_bels[0].ptr_word + dr::BEL_PTR_PINS, &[0, 1]);
        let sl_sws = mb.init_struct_list(
            0,
            st_list[1].ptr_word + dr::SITE_TYPE_PTR_SITE_WIRES,
            2,
            dr::SITE_WIRE_DATA_WORDS,
            dr::SITE_WIRE_PTR_WORDS,
        );
        mb.set_u32(sl_sws[0], dr::SITE_WIRE_U32_NAME, 15);
        mb.set_u32_list(0, sl_sws[0].ptr_word + dr::SITE_WIRE_PTR_PINS, &[0]);
        mb.set_u32(sl_sws[1], dr::SITE_WIRE_U32_NAME, 16);
        mb.set_u32_list(0, sl_sws[1].ptr_word + dr::SITE_WIRE_PTR_PINS, &[1]);

        // TileType 0: 3 sites (IOB_in, IOB_out, SLICEL), 4 tile wires [TW_0..TW_3], 2 PIPs: TW_0->TW_1, TW_2->TW_3
        let tt_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_TILE_TYPE_LIST,
            1,
            dr::TILE_TYPE_DATA_WORDS,
            dr::TILE_TYPE_PTR_WORDS,
        );
        mb.set_u32(tt_list[0], dr::TILE_TYPE_U32_NAME, 1);
        let sit_list = mb.init_struct_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_SITE_TYPES,
            3,
            dr::SITE_IN_TILE_DATA_WORDS,
            dr::SITE_IN_TILE_PTR_WORDS,
        );
        mb.set_u32(sit_list[0], dr::SITE_IN_TILE_U32_PRIMARY_TYPE, 0);
        mb.set_u32_list(
            0,
            sit_list[0].ptr_word + dr::SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES,
            &[17, 20],
        );
        mb.set_u32(sit_list[1], dr::SITE_IN_TILE_U32_PRIMARY_TYPE, 0);
        mb.set_u32_list(
            0,
            sit_list[1].ptr_word + dr::SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES,
            &[17, 20],
        );
        mb.set_u32(sit_list[2], dr::SITE_IN_TILE_U32_PRIMARY_TYPE, 1);
        mb.set_u32_list(
            0,
            sit_list[2].ptr_word + dr::SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES,
            &[18, 19],
        );
        mb.set_u32_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_WIRES,
            &[17, 18, 19, 20],
        );
        let tpip_list = mb.init_struct_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_PIPS,
            2,
            dr::PIP_DATA_WORDS,
            dr::PIP_PTR_WORDS,
        );
        mb.set_u32(tpip_list[0], dr::PIP_U32_WIRE0, 0);
        mb.set_u32(tpip_list[0], dr::PIP_U32_WIRE1, 1);
        mb.set_bool(tpip_list[0], dr::PIP_BIT_DIRECTIONAL, true);
        mb.set_u32(tpip_list[1], dr::PIP_U32_WIRE0, 2);
        mb.set_u32(tpip_list[1], dr::PIP_U32_WIRE1, 3);
        mb.set_bool(tpip_list[1], dr::PIP_BIT_DIRECTIONAL, true);

        let tile_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_TILE_LIST,
            1,
            dr::TILE_DATA_WORDS,
            dr::TILE_PTR_WORDS,
        );
        mb.set_u32(tile_list[0], dr::TILE_U32_NAME, 0);
        mb.set_u32(tile_list[0], dr::TILE_U32_TYPE, 0);
        let tsites = mb.init_struct_list(
            0,
            tile_list[0].ptr_word + dr::TILE_PTR_SITES,
            3,
            dr::SITE_DATA_WORDS,
            dr::SITE_PTR_WORDS,
        );
        mb.set_u32(tsites[0], dr::SITE_U32_NAME, 2);
        mb.set_u32(tsites[0], dr::SITE_U32_TYPE, 0);
        mb.set_u32(tsites[1], dr::SITE_U32_NAME, 24);
        mb.set_u32(tsites[1], dr::SITE_U32_TYPE, 1);
        mb.set_u32(tsites[2], dr::SITE_U32_NAME, 7);
        mb.set_u32(tsites[2], dr::SITE_U32_TYPE, 2);

        let gw_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_WIRES,
            4,
            dr::WIRE_DATA_WORDS,
            dr::WIRE_PTR_WORDS,
        );
        for (idx, w_str) in [17u32, 18, 19, 20].into_iter().enumerate() {
            mb.set_u32(gw_list[idx], dr::WIRE_U32_TILE, 0);
            mb.set_u32(gw_list[idx], dr::WIRE_U32_WIRE, w_str);
        }
        let n_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_NODES,
            4,
            dr::NODE_DATA_WORDS,
            dr::NODE_PTR_WORDS,
        );
        for (idx, nslot) in n_list.iter().enumerate() {
            mb.set_u32_list(0, nslot.ptr_word + dr::NODE_PTR_WIRES, &[idx as u32]);
        }

        // Package pins P1 -> IOB_X0Y0/IOB, P2 -> IOB_X0Y1/IOB
        let pkg_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_PACKAGES,
            1,
            dr::PACKAGE_DATA_WORDS,
            dr::PACKAGE_PTR_WORDS,
        );
        mb.set_u32(pkg_list[0], dr::PACKAGE_U32_NAME, 21);
        let pp_list = mb.init_struct_list(
            0,
            pkg_list[0].ptr_word + dr::PACKAGE_PTR_PINS,
            2,
            dr::PACKAGE_PIN_DATA_WORDS,
            dr::PACKAGE_PIN_PTR_WORDS,
        );
        mb.set_u32(pp_list[0], dr::PACKAGE_PIN_U32_NAME, 22);
        mb.set_u16(pp_list[0], dr::PACKAGE_PIN_U16_SITE_TAG, 1);
        mb.set_u32(pp_list[0], dr::PACKAGE_PIN_U32_SITE, 2);
        mb.set_u16(pp_list[0], dr::PACKAGE_PIN_U16_BEL_TAG, 1);
        mb.set_u32(pp_list[0], dr::PACKAGE_PIN_U32_BEL, 4);
        mb.set_u32(pp_list[1], dr::PACKAGE_PIN_U32_NAME, 23);
        mb.set_u16(pp_list[1], dr::PACKAGE_PIN_U16_SITE_TAG, 1);
        mb.set_u32(pp_list[1], dr::PACKAGE_PIN_U32_SITE, 24);
        mb.set_u16(pp_list[1], dr::PACKAGE_PIN_U16_BEL_TAG, 1);
        mb.set_u32(pp_list[1], dr::PACKAGE_PIN_U32_BEL, 4);

        // CellBelMap for LUT6: I0 -> A1, O -> O6
        let cbm_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_CELL_BEL_MAP,
            1,
            dr::CELL_BEL_MAP_DATA_WORDS,
            dr::CELL_BEL_MAP_PTR_WORDS,
        );
        mb.set_u32(cbm_list[0], dr::CELL_BEL_MAP_U32_CELL, 10);
        let cp_list = mb.init_struct_list(
            0,
            cbm_list[0].ptr_word + dr::CELL_BEL_MAP_PTR_COMMON_PINS,
            1,
            dr::COMMON_PIN_MAPS_DATA_WORDS,
            dr::COMMON_PIN_MAPS_PTR_WORDS,
        );
        let ste_list = mb.init_struct_list(
            0,
            cp_list[0].ptr_word + dr::COMMON_PIN_MAPS_PTR_SITE_TYPES,
            1,
            dr::SITE_TYPE_BEL_ENTRY_DATA_WORDS,
            dr::SITE_TYPE_BEL_ENTRY_PTR_WORDS,
        );
        mb.set_u32(ste_list[0], dr::SITE_TYPE_BEL_ENTRY_U32_SITE_TYPE, 8);
        mb.set_u32_list(
            0,
            ste_list[0].ptr_word + dr::SITE_TYPE_BEL_ENTRY_PTR_BELS,
            &[9],
        );
        let pe_list = mb.init_struct_list(
            0,
            cp_list[0].ptr_word + dr::COMMON_PIN_MAPS_PTR_PINS,
            2,
            dr::CELL_BEL_PIN_ENTRY_DATA_WORDS,
            dr::CELL_BEL_PIN_ENTRY_PTR_WORDS,
        );
        mb.set_u32(pe_list[0], dr::CELL_BEL_PIN_ENTRY_U32_CELL_PIN, 25); // I0
        mb.set_u32(pe_list[0], dr::CELL_BEL_PIN_ENTRY_U32_BEL_PIN, 11); // A1
        mb.set_u32(pe_list[1], dr::CELL_BEL_PIN_ENTRY_U32_CELL_PIN, 5); // O
        mb.set_u32(pe_list[1], dr::CELL_BEL_PIN_ENTRY_U32_BEL_PIN, 12); // O6

        let up_dev =
            InterchangeDevice::from_device_resources_bytes(&mb.to_gzipped_unpacked_bytes(), false)
                .unwrap();
        let up_arch = XilinxArch::from_device(&up_dev);

        let mut nl = Netlist::new("up_top");
        let n_in = nl.add_net("in0");
        let n_out = nl.add_net("out0");
        nl.top_ports.push(siloom_ir::TopPort {
            name: "in0".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_in)],
        });
        nl.top_ports.push(siloom_ir::TopPort {
            name: "out0".into(),
            dir: PortDir::Output,
            bits: vec![Signal::Net(n_out)],
        });
        let c_ib = nl.add_cell("ib0", "IBUF");
        nl.connect(c_ib, "O", PortDir::Output, n_in).unwrap();
        let c_lut = nl.add_cell("lut0", "LUT6");
        nl.connect(c_lut, "I0", PortDir::Input, n_in).unwrap();
        nl.connect(c_lut, "O", PortDir::Output, n_out).unwrap();
        let c_ob = nl.add_cell("ob0", "OBUF");
        nl.connect(c_ob, "I", PortDir::Input, n_out).unwrap();

        let xdc = InterchangeXdc::parse(
            "set_property PACKAGE_PIN P1 [get_ports in0]\n\
             set_property PACKAGE_PIN P2 [get_ports out0]\n",
        )
        .unwrap();
        let up_packer = InterchangePacker::new(&up_dev, xdc);
        let packed = up_packer.pack(&nl, &up_dev).unwrap();
        let state = AnalyticalPlacer::default()
            .place(&up_dev, &up_arch, &packed, 1)
            .unwrap();
        let mut pr = state.to_placed_routed();
        PathFinderRouter::default()
            .route(RouteTarget::new(&up_dev, &up_arch, &packed), &mut pr)
            .unwrap();
        archcheck(&up_dev, &up_arch, &packed, &pr).unwrap();

        let emitter = InterchangeEmitter::new(&up_dev);
        let phys_gz = emitter.emit_phys_capnp(&packed, &pr, true).unwrap();
        let decoded = decode_phys_netlist_capnp(&phys_gz, false).unwrap();
        assert_eq!(decoded.part, "xc7a35t-e2e");
        assert_eq!(decoded.placements.len(), 3);
        assert_eq!(decoded.phys_nets.len(), 2);
        // Verify route tree contains BelPin -> SitePin -> Pip -> SitePin -> BelPin!
        let root_br = &decoded.phys_nets[0].sources[0];
        assert!(matches!(
            root_br.segment,
            DecodedRouteSegment::BelPin { .. }
        ));
        assert!(matches!(
            root_br.branches[0].segment,
            DecodedRouteSegment::SitePin { .. }
        ));
        assert!(matches!(
            root_br.branches[0].branches[0].segment,
            DecodedRouteSegment::Pip { forward: true, .. }
        ));
    }

    #[test]
    fn one_to_many_pin_map_site_pin_carry_pad_io_order_and_sta_pll() {
        use siloom_sta::{SdcConstraints, StaEngine, TimingEngine};

        // 1. One-to-many pin mapping on a single BEL must fail closed (never silently drop 2nd pin).
        let mut dev1 = InterchangeDevice::synthetic_7series_grid(4, 4);
        let mut multi_map = BTreeMap::new();
        multi_map.insert("I0".into(), vec!["A1".into(), "A2".into()]);
        multi_map.insert("O".into(), vec!["O6".into()]);
        dev1.cell_bel_maps.insert(
            "LUT6".into(),
            vec![CellBelPinMap {
                site_type: "SLICEL".into(),
                bels: vec!["A6LUT".into()],
                parameter: None,
                pin_map: multi_map,
            }],
        );
        let mut nl1 = Netlist::new("multi_pin");
        let n_in = nl1.add_net("in0");
        let n_out = nl1.add_net("out0");
        let c_lut = nl1.add_cell("u_lut", "LUT6");
        nl1.connect(c_lut, "I0", PortDir::Input, n_in).unwrap();
        nl1.connect(c_lut, "O", PortDir::Output, n_out).unwrap();
        let p1 = InterchangePacker::new(&dev1, InterchangeXdc::default());
        assert!(matches!(p1.pack(&nl1, &dev1), Err(PackError::Failed(_))));

        // 1b. Two separate common CellBelPinMap records mapping the same port on the same BEL
        //     to different BEL pins (A1 vs A2) must also fail closed!
        let mut dev1b = InterchangeDevice::synthetic_7series_grid(4, 4);
        dev1b.cell_bel_maps.insert(
            "LUT6".into(),
            vec![
                CellBelPinMap {
                    site_type: "SLICEL".into(),
                    bels: vec!["A6LUT".into()],
                    parameter: None,
                    pin_map: BTreeMap::from([
                        ("I0".into(), vec!["A1".into()]),
                        ("O".into(), vec!["O6".into()]),
                    ]),
                },
                CellBelPinMap {
                    site_type: "SLICEL".into(),
                    bels: vec!["A6LUT".into()],
                    parameter: None,
                    pin_map: BTreeMap::from([
                        ("I0".into(), vec!["A2".into()]),
                        ("O".into(), vec!["O6".into()]),
                    ]),
                },
            ],
        );
        let p1b = InterchangePacker::new(&dev1b, InterchangeXdc::default());
        assert!(matches!(p1b.pack(&nl1, &dev1b), Err(PackError::Failed(_))));

        // 2. Decoded two-site CARRY4 via SitePin -> shared tile node -> SitePin detects carry step.
        use crate::schema::device_resources as dr;
        let mut mb = MessageBuilder::new();
        let root = mb.init_root(dr::DEVICE_DATA_WORDS, dr::DEVICE_PTR_WORDS);
        mb.set_text(0, root.ptr_word + dr::DEVICE_PTR_NAME, "xc7-carry-2site");
        let strs = [
            "CLB_X0Y0",   // 0
            "CLB_X0Y1",   // 1
            "CLBLL_L",    // 2
            "SLICE_X0Y0", // 3
            "SLICE_X0Y1", // 4
            "SLICEL",     // 5
            "CARRY4",     // 6
            "CIN",        // 7
            "CO3",        // 8
            "SW_CIN",     // 9
            "SW_CO3",     // 10
            "TW_CIN",     // 11
            "TW_COUT",    // 12
        ];
        mb.set_text_list(0, root.ptr_word + dr::DEVICE_PTR_STR_LIST, &strs);
        let st_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_SITE_TYPE_LIST,
            1,
            dr::SITE_TYPE_DATA_WORDS,
            dr::SITE_TYPE_PTR_WORDS,
        );
        mb.set_u32(st_list[0], dr::SITE_TYPE_U32_NAME, 5);
        let bps = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_BEL_PINS,
            2,
            dr::BEL_PIN_DATA_WORDS,
            dr::BEL_PIN_PTR_WORDS,
        );
        mb.set_u32(bps[0], dr::BEL_PIN_U32_NAME, 7);
        mb.set_u16(bps[0], dr::BEL_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(bps[0], dr::BEL_PIN_U32_BEL, 6);
        mb.set_u32(bps[1], dr::BEL_PIN_U32_NAME, 8);
        mb.set_u16(bps[1], dr::BEL_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(bps[1], dr::BEL_PIN_U32_BEL, 6);
        let sps = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_PINS,
            2,
            dr::SITE_PIN_DATA_WORDS,
            dr::SITE_PIN_PTR_WORDS,
        );
        mb.set_u32(sps[0], dr::SITE_PIN_U32_NAME, 7);
        mb.set_u16(sps[0], dr::SITE_PIN_U16_DIR, dr::DIR_INPUT);
        mb.set_u32(sps[0], dr::SITE_PIN_U32_BELPIN, 0);
        mb.set_u16(sps[0], dr::SITE_PIN_U16_MODEL_TAG, 2);
        mb.set_u32(sps[1], dr::SITE_PIN_U32_NAME, 8);
        mb.set_u16(sps[1], dr::SITE_PIN_U16_DIR, dr::DIR_OUTPUT);
        mb.set_u32(sps[1], dr::SITE_PIN_U32_BELPIN, 1);
        mb.set_u16(sps[1], dr::SITE_PIN_U16_MODEL_TAG, 2);
        let bels = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_BELS,
            1,
            dr::BEL_DATA_WORDS,
            dr::BEL_PTR_WORDS,
        );
        mb.set_u32(bels[0], dr::BEL_U32_NAME, 6);
        mb.set_u32(bels[0], dr::BEL_U32_TYPE, 6);
        mb.set_u16(bels[0], dr::BEL_U16_CATEGORY, dr::BEL_CAT_LOGIC);
        mb.set_u32_list(0, bels[0].ptr_word + dr::BEL_PTR_PINS, &[0, 1]);
        let sws = mb.init_struct_list(
            0,
            st_list[0].ptr_word + dr::SITE_TYPE_PTR_SITE_WIRES,
            2,
            dr::SITE_WIRE_DATA_WORDS,
            dr::SITE_WIRE_PTR_WORDS,
        );
        mb.set_u32(sws[0], dr::SITE_WIRE_U32_NAME, 9);
        mb.set_u32_list(0, sws[0].ptr_word + dr::SITE_WIRE_PTR_PINS, &[0]);
        mb.set_u32(sws[1], dr::SITE_WIRE_U32_NAME, 10);
        mb.set_u32_list(0, sws[1].ptr_word + dr::SITE_WIRE_PTR_PINS, &[1]);

        let tt_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_TILE_TYPE_LIST,
            1,
            dr::TILE_TYPE_DATA_WORDS,
            dr::TILE_TYPE_PTR_WORDS,
        );
        mb.set_u32(tt_list[0], dr::TILE_TYPE_U32_NAME, 2);
        let sit_list = mb.init_struct_list(
            0,
            tt_list[0].ptr_word + dr::TILE_TYPE_PTR_SITE_TYPES,
            1,
            dr::SITE_IN_TILE_DATA_WORDS,
            dr::SITE_IN_TILE_PTR_WORDS,
        );
        mb.set_u32(sit_list[0], dr::SITE_IN_TILE_U32_PRIMARY_TYPE, 0);
        mb.set_u32_list(
            0,
            sit_list[0].ptr_word + dr::SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES,
            &[11, 12],
        );
        mb.set_u32_list(0, tt_list[0].ptr_word + dr::TILE_TYPE_PTR_WIRES, &[11, 12]);

        let tile_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_TILE_LIST,
            2,
            dr::TILE_DATA_WORDS,
            dr::TILE_PTR_WORDS,
        );
        mb.set_u32(tile_list[0], dr::TILE_U32_NAME, 0);
        mb.set_u32(tile_list[0], dr::TILE_U32_TYPE, 0);
        mb.set_u16(tile_list[0], dr::TILE_U16_ROW, 0);
        mb.set_u16(tile_list[0], dr::TILE_U16_COL, 0);
        let s0 = mb.init_struct_list(
            0,
            tile_list[0].ptr_word + dr::TILE_PTR_SITES,
            1,
            dr::SITE_DATA_WORDS,
            dr::SITE_PTR_WORDS,
        );
        mb.set_u32(s0[0], dr::SITE_U32_NAME, 3);
        mb.set_u32(s0[0], dr::SITE_U32_TYPE, 0);

        mb.set_u32(tile_list[1], dr::TILE_U32_NAME, 1);
        mb.set_u32(tile_list[1], dr::TILE_U32_TYPE, 0);
        mb.set_u16(tile_list[1], dr::TILE_U16_ROW, 1);
        mb.set_u16(tile_list[1], dr::TILE_U16_COL, 0);
        let s1 = mb.init_struct_list(
            0,
            tile_list[1].ptr_word + dr::TILE_PTR_SITES,
            1,
            dr::SITE_DATA_WORDS,
            dr::SITE_PTR_WORDS,
        );
        mb.set_u32(s1[0], dr::SITE_U32_NAME, 4);
        mb.set_u32(s1[0], dr::SITE_U32_TYPE, 0);

        // Shared global node connecting (CLB_X0Y0, TW_COUT) and (CLB_X0Y1, TW_CIN)!
        let gw_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_WIRES,
            2,
            dr::WIRE_DATA_WORDS,
            dr::WIRE_PTR_WORDS,
        );
        mb.set_u32(gw_list[0], dr::WIRE_U32_TILE, 0);
        mb.set_u32(gw_list[0], dr::WIRE_U32_WIRE, 12);
        mb.set_u32(gw_list[1], dr::WIRE_U32_TILE, 1);
        mb.set_u32(gw_list[1], dr::WIRE_U32_WIRE, 11);
        let n_list = mb.init_struct_list(
            0,
            root.ptr_word + dr::DEVICE_PTR_NODES,
            1,
            dr::NODE_DATA_WORDS,
            dr::NODE_PTR_WORDS,
        );
        mb.set_u32_list(0, n_list[0].ptr_word + dr::NODE_PTR_WIRES, &[0, 1]);

        let carry_dev =
            InterchangeDevice::from_device_resources_bytes(&mb.to_unpacked_bytes(), false).unwrap();
        let mut cy_nl = Netlist::new("cy_2site");
        let n_co = cy_nl.add_net("co0");
        let cy0 = cy_nl.add_cell("cy0", "CARRY4");
        let cy1 = cy_nl.add_cell("cy1", "CARRY4");
        cy_nl.connect(cy0, "CO[3]", PortDir::Output, n_co).unwrap();
        cy_nl.connect(cy1, "CI", PortDir::Input, n_co).unwrap();
        let cy_packed = InterchangePacker::new(&carry_dev, InterchangeXdc::default())
            .pack(&cy_nl, &carry_dev)
            .unwrap();
        assert_eq!(cy_packed.clusters.len(), 1);
        assert_eq!(cy_packed.clusters[0].root, cy0);
        assert_eq!(cy_packed.clusters[0].members, vec![(cy1, 0, 1, 0)]);

        // 3. PAD package pin on a site with BOTH OUTBUF (first) and INBUF_EN (second):
        //    both IBUF and OBUF must lock to their respective compatible BEL regardless of order!
        let mut io_dev = InterchangeDevice::synthetic_7series_grid(4, 4);
        let coord = siloom_physdb::TileCoord { x: 0, y: 2 };
        let w_io = WireId(0);
        let out_id = BelId(io_dev.bels.len() as u32);
        io_dev.bels.push(InterchangeBel {
            id: out_id,
            tile_name: "LIOB33_X0Y2".into(),
            site_name: "IOB_DUAL_X0Y2".into(),
            site_type: "IOB33".into(),
            bel_name: "OUTBUF".into(),
            kind: "OUTBUF".into(),
            coord,
            z: 10,
            pins: BTreeMap::from([("I".into(), w_io)]),
        });
        let in_id = BelId(io_dev.bels.len() as u32);
        io_dev.bels.push(InterchangeBel {
            id: in_id,
            tile_name: "LIOB33_X0Y2".into(),
            site_name: "IOB_DUAL_X0Y2".into(),
            site_type: "IOB33".into(),
            bel_name: "INBUF_EN".into(),
            kind: "INBUF_EN".into(),
            coord,
            z: 11,
            pins: BTreeMap::from([("O".into(), w_io)]),
        });
        let pad_id = BelId(io_dev.bels.len() as u32);
        io_dev.bels.push(InterchangeBel {
            id: pad_id,
            tile_name: "LIOB33_X0Y2".into(),
            site_name: "IOB_DUAL_X0Y2".into(),
            site_type: "IOB33".into(),
            bel_name: "PAD".into(),
            kind: "PAD".into(),
            coord,
            z: 12,
            pins: BTreeMap::new(),
        });
        io_dev.package_pins.push(PackagePin {
            pin_name: "Z1".into(),
            site_name: "IOB_DUAL_X0Y2".into(),
            bel_id: pad_id,
        });
        // Rebuild internal pin_to_bel index via JSON roundtrip.
        let io_dev = InterchangeDevice::from_json(&io_dev.to_json().unwrap()).unwrap();
        assert_eq!(io_dev.pin_bel_for_cell("Z1", "IBUF").unwrap(), in_id);
        assert_eq!(io_dev.pin_bel_for_cell("Z1", "OBUF").unwrap(), out_id);

        // 4. Verify PLLE3_ADV (CLKIN -> CLKOUT0) and MMCME2_ADV (CLKIN1 -> CLKOUT0) through STA!
        let mut sta_dev = InterchangeDevice::synthetic_7series_grid(4, 4);
        let plle3_bel = BelId(sta_dev.bels.len() as u32);
        sta_dev.bels.push(InterchangeBel {
            id: plle3_bel,
            tile_name: "CMT_X0Y1".into(),
            site_name: "PLL_X0Y1".into(),
            site_type: "PLLE3_ADV".into(),
            bel_name: "PLLE3_ADV".into(),
            kind: "PLLE3_ADV".into(),
            coord: siloom_physdb::TileCoord { x: 0, y: 1 },
            z: 10,
            pins: BTreeMap::from([("CLKIN".into(), WireId(0)), ("CLKOUT0".into(), WireId(1))]),
        });
        let ff_bels: Vec<BelId> = sta_dev
            .bels
            .iter()
            .filter(|b| b.kind == "FDRE")
            .map(|b| b.id)
            .collect();
        let mut pll_nl = Netlist::new("pll_sta");
        let n_in_clk = pll_nl.add_net("clk_in");
        let n_gen_clk = pll_nl.add_net("clk_gen");
        let n_d = pll_nl.add_net("d0");
        pll_nl.top_ports.push(siloom_ir::TopPort {
            name: "clk_in".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_in_clk)],
        });
        let c_pll = pll_nl.add_cell("u_pll", "PLLE3_ADV");
        pll_nl.cells[c_pll.0 as usize]
            .params
            .insert("CLKFBOUT_MULT".into(), "4".into());
        pll_nl.cells[c_pll.0 as usize]
            .params
            .insert("CLKOUT0_DIVIDE".into(), "2".into());
        pll_nl
            .connect(c_pll, "CLKIN", PortDir::Input, n_in_clk)
            .unwrap();
        pll_nl
            .connect(c_pll, "CLKOUT0", PortDir::Output, n_gen_clk)
            .unwrap();
        let c_ff0 = pll_nl.add_cell("ff0", "FDRE");
        let c_ff1 = pll_nl.add_cell("ff1", "FDRE");
        pll_nl
            .connect(c_ff0, "C", PortDir::Input, n_gen_clk)
            .unwrap();
        pll_nl.connect(c_ff0, "Q", PortDir::Output, n_d).unwrap();
        pll_nl
            .connect(c_ff1, "C", PortDir::Input, n_gen_clk)
            .unwrap();
        pll_nl.connect(c_ff1, "D", PortDir::Input, n_d).unwrap();

        let pll_packed = InterchangePacker::new(&sta_dev, InterchangeXdc::default())
            .pack(&pll_nl, &sta_dev)
            .unwrap();
        let mut pr = siloom_physdb::PlacedRouted::default();
        pr.cell_to_bel.insert(c_pll, plle3_bel);
        pr.cell_to_bel.insert(c_ff0, ff_bels[0]);
        pr.cell_to_bel.insert(c_ff1, ff_bels[1]);

        let sdc = SdcConstraints::parse_subset("create_clock -period 10.0 clk_in").unwrap();
        let mut sta = StaEngine::default();
        let res = sta
            .full_analyze(&sta_dev, &InterchangeArch, &pll_packed, &pr, &sdc)
            .unwrap();
        // 10.0 ns * (2 / 4) = 5.0 ns = 5000 ps period; slack = 5000 - (165 + 65) = 4770 ps!
        assert_eq!(res.wns_ps, 4770);

        // 5. Dual-input MMCME2_ADV with wired CLKINSEL tied low (GND) and distinct CLKIN1 (20ns)
        //    vs CLKIN2 (10ns) must derive CLKOUT0 from CLKIN2 through STA!
        let mut mmcm_dev = InterchangeDevice::synthetic_7series_grid(4, 4);
        let mmcm_bel = mmcm_dev
            .bels
            .iter_mut()
            .find(|b| b.kind == "MMCME2_ADV")
            .unwrap();
        mmcm_bel.pins.insert("CLKIN2".into(), WireId(0));
        mmcm_bel.pins.insert("CLKINSEL".into(), WireId(0));
        let mmcm_bel_id = mmcm_bel.id;
        let gnd_bel_id = mmcm_dev.bels.iter().find(|b| b.kind == "GND").unwrap().id;
        let mmcm_ffs: Vec<BelId> = mmcm_dev
            .bels
            .iter()
            .filter(|b| b.kind == "FDRE")
            .map(|b| b.id)
            .collect();

        let mut mmcm_nl = Netlist::new("mmcm_clkinsel_sta");
        let n_clk1 = mmcm_nl.add_net("clk1");
        let n_clk2 = mmcm_nl.add_net("clk2");
        let n_gnd = mmcm_nl.add_net("gnd_sel");
        let n_out_clk = mmcm_nl.add_net("clk_mmcm_out");
        let n_data = mmcm_nl.add_net("d_mmcm");
        mmcm_nl.top_ports.push(siloom_ir::TopPort {
            name: "clk1".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_clk1)],
        });
        mmcm_nl.top_ports.push(siloom_ir::TopPort {
            name: "clk2".into(),
            dir: PortDir::Input,
            bits: vec![Signal::Net(n_clk2)],
        });
        let c_gnd = mmcm_nl.add_cell("u_gnd", "GND");
        mmcm_nl.connect(c_gnd, "G", PortDir::Output, n_gnd).unwrap();
        let c_mmcm = mmcm_nl.add_cell("u_mmcm", "MMCME2_ADV");
        mmcm_nl.cells[c_mmcm.0 as usize]
            .params
            .insert("CLKFBOUT_MULT_F".into(), "4.0".into());
        mmcm_nl.cells[c_mmcm.0 as usize]
            .params
            .insert("CLKOUT0_DIVIDE_F".into(), "2.0".into());
        mmcm_nl
            .connect(c_mmcm, "CLKIN1", PortDir::Input, n_clk1)
            .unwrap();
        mmcm_nl
            .connect(c_mmcm, "CLKIN2", PortDir::Input, n_clk2)
            .unwrap();
        mmcm_nl
            .connect(c_mmcm, "CLKINSEL", PortDir::Input, n_gnd)
            .unwrap();
        mmcm_nl
            .connect(c_mmcm, "CLKOUT0", PortDir::Output, n_out_clk)
            .unwrap();
        let m_ff0 = mmcm_nl.add_cell("m_ff0", "FDRE");
        let m_ff1 = mmcm_nl.add_cell("m_ff1", "FDRE");
        mmcm_nl
            .connect(m_ff0, "C", PortDir::Input, n_out_clk)
            .unwrap();
        mmcm_nl
            .connect(m_ff0, "Q", PortDir::Output, n_data)
            .unwrap();
        mmcm_nl
            .connect(m_ff1, "C", PortDir::Input, n_out_clk)
            .unwrap();
        mmcm_nl.connect(m_ff1, "D", PortDir::Input, n_data).unwrap();

        let mmcm_packed = InterchangePacker::new(&mmcm_dev, InterchangeXdc::default())
            .pack(&mmcm_nl, &mmcm_dev)
            .unwrap();
        let mut mmcm_pr = siloom_physdb::PlacedRouted::default();
        mmcm_pr.cell_to_bel.insert(c_gnd, gnd_bel_id);
        mmcm_pr.cell_to_bel.insert(c_mmcm, mmcm_bel_id);
        mmcm_pr.cell_to_bel.insert(m_ff0, mmcm_ffs[0]);
        mmcm_pr.cell_to_bel.insert(m_ff1, mmcm_ffs[1]);

        let sdc2 = SdcConstraints::parse_subset(
            "create_clock -period 20.0 clk1\ncreate_clock -period 10.0 clk2\n",
        )
        .unwrap();
        let mut sta2 = StaEngine::default();
        let res2 = sta2
            .full_analyze(&mmcm_dev, &InterchangeArch, &mmcm_packed, &mmcm_pr, &sdc2)
            .unwrap();
        // Derived from CLKIN2 (10.0 ns * 2/4 = 5000 ps -> WNS = 4770 ps), NOT CLKIN1 (10000 ps -> 9770 ps)!
        assert_eq!(res2.wns_ps, 4770);

        // With IS_CLKINSEL_INVERTED = 1'b1 and CLKINSEL still tied to GND, hardware XORs to 1 -> CLKIN1 (20ns)!
        let mut mmcm_inv_packed = mmcm_packed;
        mmcm_inv_packed.netlist.cells[c_mmcm.0 as usize]
            .params
            .insert("IS_CLKINSEL_INVERTED".into(), "1'b1".into());
        let mut sta3 = StaEngine::default();
        let res3 = sta3
            .full_analyze(
                &mmcm_dev,
                &InterchangeArch,
                &mmcm_inv_packed,
                &mmcm_pr,
                &sdc2,
            )
            .unwrap();
        // 20.0 ns * (2 / 4) = 10.0 ns = 10000 ps period; slack = 10000 - (165 + 65) = 9770 ps!
        assert_eq!(res3.wns_ps, 9770);
    }
}
