use siloom_ir::{ConstBit, Netlist, PortDir, Signal, TopPort};
use siloom_testkit::devices::{
    find_ice40_chipdb, repo_root, require_real_db, skip_or_fail, tool_in_path,
};
use siloom_verify::ice40::decode::decode_lc_bits;
use siloom_verify::{
    AscFile, BoundaryMap, Ice40BitDb, Ice40Pcf, RoutingCoverage, VerdictOutcome, verify_ice40_asc,
};
use std::fmt::Write as _;

/// Independent IceStorm LC bit positions (from IceStorm documentation, NOT
/// imported from `siloom-verify` internals) so test fixtures independently
/// validate the decoder's permutation table.
const ICESTORM_LC_LUT_BITS: [usize; 16] = [4, 14, 15, 5, 6, 16, 17, 7, 3, 13, 12, 2, 1, 11, 10, 0];

/// Self-contained IceStorm-format mini chipdb with:
/// - IO tiles `(0,0)`, `(1,0)`, `(2,0)` (6 pins `P1..P6`)
/// - Logic tiles `(1,1)` and `(1,2)` (for cross-tile carry chain & ColBufCtrl testing)
/// - `.iolatch`, `.ieren`, `.colbuf`, `.gbufin`, `.pins`, `.net`, `.buffer`
struct MiniChip {
    db: Ice40BitDb,
}

impl MiniChip {
    fn build() -> Self {
        let mut s = String::new();
        writeln!(s, ".device mini 3 3 128").unwrap();
        writeln!(s, ".pins PKG").unwrap();
        writeln!(s, "P1 0 0 0").unwrap();
        writeln!(s, "P2 0 0 1").unwrap();
        writeln!(s, "P3 1 0 0").unwrap();
        writeln!(s, "P4 1 0 1").unwrap();
        writeln!(s, "P5 2 0 0").unwrap();
        writeln!(s, "P6 2 0 1").unwrap();

        writeln!(s, ".io_tile 0 0").unwrap();
        writeln!(s, ".io_tile 1 0").unwrap();
        writeln!(s, ".io_tile 2 0").unwrap();
        writeln!(s, ".logic_tile 1 1").unwrap();
        writeln!(s, ".logic_tile 1 2").unwrap();

        writeln!(s, ".iolatch").unwrap();
        writeln!(s, "0 0").unwrap();

        writeln!(s, ".ieren").unwrap();
        for x in 0..3 {
            for z in 0..2 {
                writeln!(s, "{x} 0 {z} {x} 0 {z}").unwrap();
            }
        }

        // Tile (1, 1) ColBufCtrl is controlled by tile (1, 1) itself.
        writeln!(s, ".colbuf").unwrap();
        writeln!(s, "1 1 1 1").unwrap();
        writeln!(s, "1 1 1 2").unwrap();

        writeln!(s, ".gbufin").unwrap();
        writeln!(s, "1 1 0").unwrap();

        writeln!(s, ".io_tile_bits 18 16").unwrap();
        for z in 0..2 {
            for i in 0..6 {
                writeln!(s, "IOB_{z}.PINTYPE_{i} B{z}[{i}]").unwrap();
            }
        }
        writeln!(s, "IoCtrl.IE_0 B2[0]").unwrap();
        writeln!(s, "IoCtrl.IE_1 B2[1]").unwrap();
        writeln!(s, "IoCtrl.REN_0 B2[2]").unwrap();
        writeln!(s, "IoCtrl.REN_1 B2[3]").unwrap();

        writeln!(s, ".logic_tile_bits 54 16").unwrap();
        for z in 0..8 {
            write!(s, "LC_{z}").unwrap();
            for c in 0..20 {
                write!(s, " B{z}[{c}]").unwrap();
            }
            writeln!(s).unwrap();
        }
        writeln!(s, "NegClk B8[0]").unwrap();
        writeln!(s, "CarryInSet B8[1]").unwrap();
        writeln!(s, "ColBufCtrl.glb_netwk_0 B8[2]").unwrap();

        let mut net_id = 0u32;
        let mut add_net = |s: &mut String, x: u16, y: u16, name: &str| -> u32 {
            let id = net_id;
            net_id += 1;
            writeln!(s, ".net {id}").unwrap();
            writeln!(s, "{x} {y} {name}").unwrap();
            id
        };

        let mut din = Vec::new();
        for x in 0..3 {
            for z in 0..2 {
                din.push(add_net(&mut s, x, 0, &format!("io_{z}/D_IN_0")));
            }
        }
        let mut dout = Vec::new();
        for x in 0..3 {
            for z in 0..2 {
                dout.push(add_net(&mut s, x, 0, &format!("io_{z}/D_OUT_0")));
            }
        }
        let mut lout = Vec::new();
        for z in 0..8 {
            lout.push(add_net(&mut s, 1, 1, &format!("lutff_{z}/out")));
        }
        let mut lcout = Vec::new();
        for z in 0..8 {
            lcout.push(add_net(&mut s, 1, 1, &format!("lutff_{z}/cout")));
        }
        let mut lin = Vec::new();
        for z in 0..8 {
            for i in 0..4 {
                lin.push(add_net(&mut s, 1, 1, &format!("lutff_{z}/in_{i}")));
            }
        }
        let gclk = add_net(&mut s, 1, 1, "lutff_global/clk");
        let gcen = add_net(&mut s, 1, 1, "lutff_global/cen");
        let gsr = add_net(&mut s, 1, 1, "lutff_global/s_r");
        let fabout = add_net(&mut s, 1, 1, "fabout");
        let glb0 = add_net(&mut s, 1, 1, "glb_netwk_0");

        // Tile (1, 2) cross-tile carry nets: carry_in -> carry_in_mux -> LC0 -> lout_t2_0
        let t2_carry_in = add_net(&mut s, 1, 2, "carry_in");
        let t2_carry_in_mux = add_net(&mut s, 1, 2, "carry_in_mux");
        let t2_lout0 = add_net(&mut s, 1, 2, "lutff_0/out");
        let t2_lcout0 = add_net(&mut s, 1, 2, "lutff_0/cout");
        let mut t2_in = Vec::new();
        for i in 0..4 {
            t2_in.push(add_net(&mut s, 1, 2, &format!("lutff_0/in_{i}")));
        }

        let lut_in_sources: [(u8, u32); 12] = [
            (0b0001, din[0]),
            (0b0010, din[1]),
            (0b0011, din[2]),
            (0b0100, lout[0]),
            (0b0101, lout[1]),
            (0b0110, lout[2]),
            (0b0111, lout[3]),
            (0b1000, lcout[0]),
            (0b1001, lcout[1]),
            (0b1010, lcout[2]),
            (0b1011, lout[4]),
            (0b1100, glb0),
        ];

        // Tile (1, 1) LC 0..4 + LC 7 input muxes
        for (row_idx, z) in [0usize, 1, 2, 3, 4].into_iter().enumerate() {
            let row = 9 + row_idx;
            for i in 0..4usize {
                let dst = lin[z * 4 + i];
                let c0 = i * 4;
                writeln!(
                    s,
                    ".buffer 1 1 {dst} B{row}[{c0}] B{row}[{}] B{row}[{}] B{row}[{}]",
                    c0 + 1,
                    c0 + 2,
                    c0 + 3
                )
                .unwrap();
                for &(pat, src) in &lut_in_sources {
                    writeln!(
                        s,
                        "{}{}{}{} {src}",
                        pat & 1,
                        (pat >> 1) & 1,
                        (pat >> 2) & 1,
                        (pat >> 3) & 1
                    )
                    .unwrap();
                }
            }
        }
        // LC 7 inputs on tile (1, 1) row 15 cols 0..16
        for i in 0..4usize {
            let dst = lin[7 * 4 + i];
            let c0 = i * 4;
            writeln!(
                s,
                ".buffer 1 1 {dst} B15[{c0}] B15[{}] B15[{}] B15[{}]",
                c0 + 1,
                c0 + 2,
                c0 + 3
            )
            .unwrap();
            for &(pat, src) in &lut_in_sources {
                writeln!(
                    s,
                    "{}{}{}{} {src}",
                    pat & 1,
                    (pat >> 1) & 1,
                    (pat >> 2) & 1,
                    (pat >> 3) & 1
                )
                .unwrap();
            }
        }

        // Global clk/cen/s_r/fabout muxes on tile (1, 1) row 14 (cols 0..16, 4 bits each)
        for (idx, dst) in [gclk, gcen, gsr, fabout].into_iter().enumerate() {
            let c0 = idx * 4;
            writeln!(
                s,
                ".buffer 1 1 {dst} B14[{c0}] B14[{}] B14[{}] B14[{}]",
                c0 + 1,
                c0 + 2,
                c0 + 3
            )
            .unwrap();
            for &(pat, src) in &lut_in_sources {
                writeln!(
                    s,
                    "{}{}{}{} {src}",
                    pat & 1,
                    (pat >> 1) & 1,
                    (pat >> 2) & 1,
                    (pat >> 3) & 1
                )
                .unwrap();
            }
        }

        // Tile (1, 2) carry_in -> carry_in_mux switch at B8[3] (models real UP5K B1[49])
        writeln!(s, ".buffer 1 2 {t2_carry_in_mux} B8[3]").unwrap();
        writeln!(s, "1 {t2_carry_in}").unwrap();
        // Tile (1, 2) LC0 input muxes on row 9 cols 0..16 (can select P1/P2/P3 or t2_carry_in_mux)
        for (i, &dst) in t2_in.iter().enumerate() {
            let c0 = i * 4;
            writeln!(
                s,
                ".buffer 1 2 {dst} B9[{c0}] B9[{}] B9[{}] B9[{}]",
                c0 + 1,
                c0 + 2,
                c0 + 3
            )
            .unwrap();
            writeln!(s, "1000 {}", din[0]).unwrap();
            writeln!(s, "0100 {}", din[1]).unwrap();
            writeln!(s, "1100 {}", din[2]).unwrap();
            writeln!(s, "0010 {t2_carry_in_mux}").unwrap();
        }

        // IO D_OUT_0 muxes on each IO tile (row 4 for IOB_0, row 5 for IOB_1)
        for x in 0..3usize {
            for z in 0..2usize {
                let dst = dout[x * 2 + z];
                let row = 4 + z;
                writeln!(
                    s,
                    ".buffer {x} 0 {dst} B{row}[0] B{row}[1] B{row}[2] B{row}[3]"
                )
                .unwrap();
                writeln!(s, "1000 {}", lout[0]).unwrap();
                writeln!(s, "0100 {}", lout[1]).unwrap();
                writeln!(s, "1100 {}", lout[2]).unwrap();
                writeln!(s, "0010 {}", lout[3]).unwrap();
                writeln!(s, "1010 {t2_lout0}").unwrap();
                writeln!(s, "0110 {t2_lcout0}").unwrap();
            }
        }

        let db = Ice40BitDb::parse(&s).expect("mini chipdb parses");
        Self { db }
    }
}

struct MiniAsc {
    io: [[[bool; 18]; 16]; 3],
    logic1: [[bool; 54]; 16],
    logic2: [[bool; 54]; 16],
}

impl MiniAsc {
    fn new() -> Self {
        Self {
            io: [[[false; 18]; 16]; 3],
            logic1: [[false; 54]; 16],
            logic2: [[false; 54]; 16],
        }
    }

    fn set_io_input(&mut self, x: usize, z: usize) {
        self.io[x][z][0] = true;
        self.io[x][2][z] = true;
    }

    fn set_io_output(&mut self, x: usize, z: usize, pat: u8) {
        self.io[x][z][3] = true;
        self.io[x][z][4] = true;
        for (b, slot) in self.io[x][4 + z][..4].iter_mut().enumerate() {
            *slot = ((pat >> b) & 1) != 0;
        }
    }

    fn set_lc_in_tile(
        tile: &mut [[bool; 54]; 16],
        z: usize,
        lut_init: u16,
        carry_en: bool,
        dff_en: bool,
        set_noreset: bool,
        async_sr: bool,
    ) {
        for (i, &perm) in ICESTORM_LC_LUT_BITS.iter().enumerate() {
            tile[z][perm] = ((lut_init >> i) & 1) != 0;
        }
        tile[z][8] = carry_en;
        tile[z][9] = dff_en;
        tile[z][18] = set_noreset;
        tile[z][19] = async_sr;
    }

    fn set_lc(
        &mut self,
        z: usize,
        lut_init: u16,
        carry_en: bool,
        dff_en: bool,
        set_noreset: bool,
        async_sr: bool,
    ) {
        Self::set_lc_in_tile(
            &mut self.logic1,
            z,
            lut_init,
            carry_en,
            dff_en,
            set_noreset,
            async_sr,
        );
    }

    fn set_lut_in_mux(&mut self, z: usize, i: usize, pat: u8) {
        let row = if z == 7 { 15 } else { 9 + z };
        let c0 = i * 4;
        for b in 0..4 {
            self.logic1[row][c0 + b] = ((pat >> b) & 1) != 0;
        }
    }

    fn set_global_mux(&mut self, idx: usize, pat: u8) {
        let c0 = idx * 4;
        for b in 0..4 {
            self.logic1[14][c0 + b] = ((pat >> b) & 1) != 0;
        }
    }

    fn to_asc(&self) -> String {
        let mut out = String::new();
        writeln!(out, ".comment mini test").unwrap();
        writeln!(out, ".device mini").unwrap();
        for (x, io_tile) in self.io.iter().enumerate() {
            writeln!(out, ".io_tile {x} 0").unwrap();
            for row in io_tile {
                for &b in row {
                    out.push(if b { '1' } else { '0' });
                }
                out.push('\n');
            }
        }
        writeln!(out, ".logic_tile 1 1").unwrap();
        for row in &self.logic1 {
            for &b in row {
                out.push(if b { '1' } else { '0' });
            }
            out.push('\n');
        }
        writeln!(out, ".logic_tile 1 2").unwrap();
        for row in &self.logic2 {
            for &b in row {
                out.push(if b { '1' } else { '0' });
            }
            out.push('\n');
        }
        out
    }
}

#[test]
fn checked_in_ice40_smoke_asc_fixtures_parse_and_decode_lc_bits() {
    let dir = repo_root().join("benchmarks/ice40_smoke");
    let siloom_asc_txt =
        std::fs::read_to_string(dir.join("inv_and_siloom.asc")).expect("inv_and_siloom.asc");
    let golden_asc_txt =
        std::fs::read_to_string(dir.join("inv_and_golden.asc")).expect("inv_and_golden.asc");
    let ref_json_txt = std::fs::read_to_string(dir.join("inv_and.json")).expect("inv_and.json");
    let pcf_txt = std::fs::read_to_string(dir.join("mch2022.pcf")).expect("mch2022.pcf");

    let siloom_asc = AscFile::parse(&siloom_asc_txt).expect("parse inv_and_siloom.asc");
    let golden_asc = AscFile::parse(&golden_asc_txt).expect("parse inv_and_golden.asc");
    assert_eq!(siloom_asc.device_code, "5k");
    assert_eq!(golden_asc.device_code, "5k");
    assert_eq!(siloom_asc.tiles.len(), golden_asc.tiles.len());

    let ref_nl = Netlist::from_yosys_json(&ref_json_txt, None).expect("parse inv_and.json");
    assert_eq!(ref_nl.top_module, "top");
    let pcf = Ice40Pcf::parse(&pcf_txt, &ref_nl.top_ports).expect("parse mch2022.pcf");
    assert_eq!(pcf.port_to_pin.len(), 3);

    let t11 = siloom_asc.tiles.get(&(1, 1)).expect("logic_tile 1 1");
    assert_eq!((t11.rows(), t11.cols()), (16, 54));

    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let chipdb_txt = std::fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let db = Ice40BitDb::parse(&chipdb_txt).expect("parse chipdb-5k.txt");
    let v_siloom = verify_ice40_asc(&ref_nl, &siloom_asc_txt, &db, &pcf_txt, "sg48", None);
    assert!(
        v_siloom.is_fully_verified(),
        "inv_and_siloom.asc failed: {:?}",
        v_siloom.outcome
    );
    let v_golden = verify_ice40_asc(&ref_nl, &golden_asc_txt, &db, &pcf_txt, "sg48", None);
    assert!(
        v_golden.is_fully_verified(),
        "inv_and_golden.asc failed: {:?}",
        v_golden.outcome
    );
}

/// icepack reads tile rows raw: an indented row programs every bit one column
/// right, and an indented tile header after `.comment` is comment text, so
/// the tile is not programmed. The parser must not read either as written.
#[test]
fn asc_tile_rows_are_read_raw_like_icepack() {
    let asc =
        std::fs::read_to_string(repo_root().join("benchmarks/ice40_smoke/inv_and_siloom.asc"))
            .expect("inv_and_siloom.asc");
    AscFile::parse(&asc).expect("parse inv_and_siloom.asc");
    let header = ".logic_tile 1 1\n";
    let indented = asc.replacen(header, &format!("{header} "), 1);
    assert_ne!(indented, asc);
    assert!(AscFile::parse(&indented).is_err(), "indented row accepted");
    let commented = asc.replacen(header, &format!(".comment\n {header}"), 1);
    let parsed = AscFile::parse(&commented).expect("parse commented tile");
    assert!(!parsed.tiles.contains_key(&(1, 1)), "commented tile read");
}

/// PnR accepts `set_io "a" 6`, so `--verify` must accept the same PCF.
#[test]
fn checked_in_inv_and_verifies_with_quoted_pcf_ports() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    let dir = repo_root().join("benchmarks/ice40_smoke");
    let read = |name: &str| std::fs::read_to_string(dir.join(name)).expect(name);
    let quoted_pcf: String = read("mch2022.pcf")
        .lines()
        .map(
            |line| match line.strip_prefix("set_io ").map(str::split_whitespace) {
                Some(mut args) => {
                    let (port, pin) = (args.next().unwrap(), args.next().unwrap());
                    format!("set_io \"{port}\" {pin}\n")
                }
                None => format!("{line}\n"),
            },
        )
        .collect();
    assert!(quoted_pcf.contains("set_io \"a\" 6"), "{quoted_pcf}");

    let chipdb_txt = std::fs::read_to_string(&chipdb_path).expect("read chipdb-5k.txt");
    let db = Ice40BitDb::parse(&chipdb_txt).expect("parse chipdb-5k.txt");
    let ref_nl = Netlist::from_yosys_json(&read("inv_and.json"), None).expect("inv_and.json");
    let asc = read("inv_and_siloom.asc");
    let verdict = verify_ice40_asc(&ref_nl, &asc, &db, &quoted_pcf, "sg48", None);
    assert!(verdict.is_fully_verified(), "{:?}", verdict.outcome);
}

/// `icepack | iceunpack` writes an all-zero `.ram_data` block for every RAMB
/// tile, used or not. That output verifies, and one set bit in an unused
/// RAM's block fails closed.
#[test]
fn checked_in_inv_and_verifies_after_icepack_iceunpack() {
    let Some(chipdb_path) = find_ice40_chipdb("5k", "SILOOM_ICE40_CHIPDB") else {
        skip_or_fail(require_real_db(), "iCE40 chipdb-5k.txt not found");
        return;
    };
    if !(tool_in_path("icepack") && tool_in_path("iceunpack")) {
        skip_or_fail(require_real_db(), "icepack/iceunpack not in PATH");
        return;
    }
    let dir = repo_root().join("benchmarks/ice40_smoke");
    let read = |name: &str| std::fs::read_to_string(dir.join(name)).expect(name);
    let tmp = std::env::temp_dir().join(format!("siloom_iceunpack_{}", std::process::id()));
    std::fs::create_dir_all(&tmp).unwrap();
    let (bin, unpacked) = (tmp.join("inv_and.bin"), tmp.join("inv_and.asc"));
    for (tool, from, to) in [
        ("icepack", dir.join("inv_and_siloom.asc"), bin.clone()),
        ("iceunpack", bin, unpacked.clone()),
    ] {
        let out = std::process::Command::new(tool)
            .arg(&from)
            .arg(&to)
            .output()
            .expect(tool);
        assert!(
            out.status.success(),
            "{tool}: {}",
            String::from_utf8_lossy(&out.stderr)
        );
    }
    let asc = std::fs::read_to_string(&unpacked).unwrap();
    let _ = std::fs::remove_dir_all(&tmp);

    let db = Ice40BitDb::parse(&std::fs::read_to_string(&chipdb_path).unwrap()).unwrap();
    let ref_nl = Netlist::from_yosys_json(&read("inv_and.json"), None).expect("inv_and.json");
    let pcf = read("mch2022.pcf");
    let verify = |asc: &str| verify_ice40_asc(&ref_nl, asc, &db, &pcf, "sg48", None);
    let verdict = verify(&asc);
    assert!(verdict.is_fully_verified(), "{:?}", verdict.outcome);

    // Set bit 0 of INIT_0 in the unused RAM at (6, 1).
    let header = ".ram_data 6 1\n";
    let row = asc.find(header).expect(header) + header.len();
    let last = row + asc[row..].find('\n').unwrap() - 1;
    assert_eq!(&asc[last..=last], "0");
    let flipped = format!("{}1{}", &asc[..last], &asc[last + 1..]);
    let verdict = verify(&flipped);
    assert!(
        matches!(&verdict.outcome, VerdictOutcome::Inconclusive(m)
            if m.contains(".ram_data 6 1 is non-zero but its block RAM is not powered up")),
        "{:?}",
        verdict.outcome
    );
}

#[test]
fn ice40_inv_and_verifies_including_pintype_011001_and_symmetric_pin_swap() {
    let chip = MiniChip::build();

    let mut ref_nl = Netlist::new("top");
    let a = ref_nl.add_net("a");
    let b = ref_nl.add_net("b");
    let y = ref_nl.add_net("y");
    ref_nl.top_ports.push(TopPort {
        name: "a".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(a)],
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "b".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(b)],
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(y)],
        range: Default::default(),
    });
    let lut = ref_nl.add_cell("u_nand", "SB_LUT4");
    ref_nl.cells[lut]
        .params
        .insert("LUT_INIT".into(), "0000111111111111".into());
    ref_nl
        .connect_signal(lut, "I0", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    ref_nl
        .connect_signal(lut, "I1", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    ref_nl.connect(lut, "I2", PortDir::Input, b).unwrap();
    ref_nl.connect(lut, "I3", PortDir::Input, a).unwrap();
    ref_nl.connect(lut, "O", PortDir::Output, y).unwrap();

    let pcf = "set_io a P1\nset_io b P2\nset_io y P3\n";
    let mut asc = MiniAsc::new();
    asc.set_io_input(0, 0);
    asc.set_io_input(0, 1);
    asc.set_io_output(1, 0, 1); // lout[0]
    asc.set_lc(0, 0x0FFF, false, false, false, false);
    asc.set_lut_in_mux(0, 2, 0b0010);
    asc.set_lut_in_mux(0, 3, 0b0001);

    let verdict = verify_ice40_asc(&ref_nl, &asc.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(verdict.is_fully_verified(), "{verdict:?}");

    // Regression (Sol #7): nextpnr golden output uses PIN_TYPE = 011001 -> must also verify!
    asc.io[1][0][0] = true;
    let v_011001 = verify_ice40_asc(&ref_nl, &asc.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(v_011001.is_fully_verified(), "{v_011001:?}");

    // Symmetric function: swapping a and b in PCF must still verify!
    let pcf_swapped = "set_io a P2\nset_io b P1\nset_io y P3\n";
    let verdict_swap = verify_ice40_asc(&ref_nl, &asc.to_asc(), &chip.db, pcf_swapped, "PKG", None);
    assert!(verdict_swap.is_fully_verified(), "{verdict_swap:?}");
}

#[test]
fn ice40_asymmetric_mutations_caught_with_concrete_witnesses_and_fail_closed() {
    let chip = MiniChip::build();

    // Reference: y = a & ~b
    let mut ref_nl = Netlist::new("top");
    let a = ref_nl.add_net("a");
    let b = ref_nl.add_net("b");
    let y = ref_nl.add_net("y");
    ref_nl.top_ports.push(TopPort {
        name: "a".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(a)],
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "b".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(b)],
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "y".into(),
        dir: PortDir::Output,
        bits: vec![Signal::Net(y)],
        range: Default::default(),
    });
    let lut = ref_nl.add_cell("u_andnot", "SB_LUT4");
    ref_nl.cells[lut]
        .params
        .insert("LUT_INIT".into(), "0000000000000010".into());
    ref_nl.connect(lut, "I0", PortDir::Input, a).unwrap();
    ref_nl.connect(lut, "I1", PortDir::Input, b).unwrap();
    ref_nl
        .connect_signal(lut, "I2", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    ref_nl
        .connect_signal(lut, "I3", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    ref_nl.connect(lut, "O", PortDir::Output, y).unwrap();

    let pcf = "set_io a P1\nset_io b P2\nset_io y P3\n";
    let mut base = MiniAsc::new();
    base.set_io_input(0, 0);
    base.set_io_input(0, 1);
    base.set_io_output(1, 0, 1);
    base.set_lc(0, 0x0002, false, false, false, false);
    base.set_lut_in_mux(0, 0, 0b0001);
    base.set_lut_in_mux(0, 1, 0b0010);

    assert!(
        verify_ice40_asc(&ref_nl, &base.to_asc(), &chip.db, pcf, "PKG", None).is_fully_verified()
    );

    // Mutation 1: Flip LUT INIT bit 1 (row a=1, b=0) -> concrete witness a[0]=1, b[0]=0!
    let mut m_lut = MiniAsc {
        io: base.io,
        logic1: base.logic1,
        logic2: base.logic2,
    };
    m_lut.logic1[0][ICESTORM_LC_LUT_BITS[1]] = !m_lut.logic1[0][ICESTORM_LC_LUT_BITS[1]];
    let v_lut = verify_ice40_asc(&ref_nl, &m_lut.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_lut.outcome, VerdictOutcome::Refuted(ref msg)
            if msg.contains("y[0]") && msg.contains("a[0]=1") && msg.contains("b[0]=0")),
        "expected concrete witness (a=1, b=0) on LUT INIT bit 1 flip, got: {v_lut:?}"
    );

    // Mutation 2: Swap input pins a <-> b in routing -> Counterexample!
    let mut m_swap = MiniAsc {
        io: base.io,
        logic1: base.logic1,
        logic2: base.logic2,
    };
    m_swap.set_lut_in_mux(0, 0, 0b0010);
    m_swap.set_lut_in_mux(0, 1, 0b0001);
    let v_swap = verify_ice40_asc(&ref_nl, &m_swap.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_swap.outcome, VerdictOutcome::Refuted(ref msg) if msg.contains("y[0]")),
        "expected Counterexample on pin swap, got: {v_swap:?}"
    );

    // Mutation 3: Clear active mux bit for in_0 -> Counterexample at a=1, b=0!
    let mut m_open = MiniAsc {
        io: base.io,
        logic1: base.logic1,
        logic2: base.logic2,
    };
    m_open.set_lut_in_mux(0, 0, 0b0000);
    let v_open = verify_ice40_asc(&ref_nl, &m_open.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_open.outcome, VerdictOutcome::Refuted(ref msg)
            if msg.contains("a[0]=1") && msg.contains("b[0]=0")),
        "expected Counterexample (a=1,b=0) on disconnected input, got: {v_open:?}"
    );

    // Mutation 4: Illegal switch pattern -> fail closed NotVerified.
    let mut m_illegal = MiniAsc {
        io: base.io,
        logic1: base.logic1,
        logic2: base.logic2,
    };
    m_illegal.set_lut_in_mux(0, 0, 0b1111);
    let v_illegal = verify_ice40_asc(&ref_nl, &m_illegal.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_illegal.outcome, VerdictOutcome::Inconclusive(_)),
        "expected NotVerified on illegal switch pattern, got: {v_illegal:?}"
    );

    // Mutation 5: Unexplained set config bit in logic tile -> fail closed NotVerified.
    let mut m_unexplained = MiniAsc {
        io: base.io,
        logic1: base.logic1,
        logic2: base.logic2,
    };
    m_unexplained.logic1[15][53] = true;
    let v_unexplained =
        verify_ice40_asc(&ref_nl, &m_unexplained.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_unexplained.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("unexplained")),
        "expected NotVerified on unexplained bit, got: {v_unexplained:?}"
    );

    // Regression (Sol R2 #3): Detached enabled-but-undriven switch (LC4 in_0 <- unconfigured P3 din[2]) -> NotVerified!
    let mut m_detached = MiniAsc {
        io: base.io,
        logic1: base.logic1,
        logic2: base.logic2,
    };
    m_detached.set_lut_in_mux(4, 0, 0b0011); // din[2] (P3) is an unconfigured/undriven IO pad
    let v_detached = verify_ice40_asc(&ref_nl, &m_detached.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_detached.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("no electrical driver")),
        "expected NotVerified on detached enabled-but-undriven switch, got: {v_detached:?}"
    );

    // Regression (Sol R2 #5 & R3 #2): Out-of-bounds `.net 4294967295` and mutated `wire_to_net` return error, never panic!
    let bad_db = ".device mini 2 2 10\n.net 4294967295\n0 0 foo\n";
    assert!(
        Ice40BitDb::parse(bad_db).is_err(),
        "out-of-bounds .net 4294967295 must fail closed"
    );
    let mut corrupted_db = chip.db.clone();
    corrupted_db
        .wire_to_net
        .insert((0, 0, "io_0/D_IN_0".to_owned()), corrupted_db.num_nets);
    let v_corrupt = verify_ice40_asc(&ref_nl, &base.to_asc(), &corrupted_db, pcf, "PKG", None);
    assert!(
        matches!(v_corrupt.outcome, VerdictOutcome::Inconclusive(ref msg) if msg.contains("out of bounds")),
        "expected NotVerified on out-of-range wire_to_net, got: {v_corrupt:?}"
    );
}

#[test]
fn ice40_cross_tile_carry_in_mux_switch_disabling_is_caught() {
    let chip = MiniChip::build();

    // Reference: 2-stage carry across tile (1,1) LC7 -> tile (1,2) carry_in_mux -> LC0 carry out
    // c0 = maj(a, b, 0) = a & b
    // y  = maj(a, 1, c0) = a | (a & b) ... better: y = maj(b, 1, c0) = b | (a & b)...
    // Use y = maj(c, 0, c0) = c & c0 = a & b & c! (depends strictly on c0!)
    let mut ref_nl = Netlist::new("cross_tile_carry");
    let a = ref_nl.add_net("a");
    let b = ref_nl.add_net("b");
    let c = ref_nl.add_net("c");
    let y = ref_nl.add_net("y");
    for (name, dir, net) in [
        ("a", PortDir::Input, a),
        ("b", PortDir::Input, b),
        ("c", PortDir::Input, c),
        ("y", PortDir::Output, y),
    ] {
        ref_nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
            range: Default::default(),
        });
    }
    let c0 = ref_nl.add_net("c0");
    let carry0 = ref_nl.add_cell("u_c0", "SB_CARRY");
    ref_nl.connect(carry0, "I0", PortDir::Input, a).unwrap();
    ref_nl.connect(carry0, "I1", PortDir::Input, b).unwrap();
    ref_nl
        .connect_signal(carry0, "CI", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    ref_nl.connect(carry0, "CO", PortDir::Output, c0).unwrap();

    let carry1 = ref_nl.add_cell("u_c1", "SB_CARRY");
    ref_nl.connect(carry1, "I0", PortDir::Input, c).unwrap();
    ref_nl
        .connect_signal(carry1, "I1", PortDir::Input, Signal::Const(ConstBit::Zero))
        .unwrap();
    ref_nl.connect(carry1, "CI", PortDir::Input, c0).unwrap();
    ref_nl.connect(carry1, "CO", PortDir::Output, y).unwrap();

    let pcf = "set_io a P1\nset_io b P2\nset_io c P3\nset_io y P4\n";
    let mut asc = MiniAsc::new();
    asc.set_io_input(0, 0); // P1 = a
    asc.set_io_input(0, 1); // P2 = b
    asc.set_io_input(1, 0); // P3 = c
    asc.set_io_output(1, 1, 6); // P4 = y <- t2_lcout0 (pat 0110 = 6)

    // Tile (1,1) LC7: carry_en = true, in_1 = a, in_2 = b
    asc.set_lc(7, 0, true, false, false, false);
    asc.set_lut_in_mux(7, 1, 0b0001); // a
    asc.set_lut_in_mux(7, 2, 0b0010); // b

    // Tile (1,2) carry_in -> carry_in_mux switch B8[3] = 1, LC0: carry_en = true, in_1 = c
    asc.logic2[8][3] = true;
    MiniAsc::set_lc_in_tile(&mut asc.logic2, 0, 0, true, false, false, false);
    // Tile (1,2) LC0 in_1 = P3 (c, pat 0011 = 3 -> cols 4..8 on row 9)
    asc.logic2[9][4] = true;
    asc.logic2[9][5] = true;

    assert!(
        verify_ice40_asc(&ref_nl, &asc.to_asc(), &chip.db, pcf, "PKG", None).is_fully_verified()
    );

    // Regression (Sol #6): Disabling carry_in -> carry_in_mux (B8[3] = 0) MUST produce Counterexample!
    let mut m_disabled = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_disabled.logic2[8][3] = false;
    let v_dis = verify_ice40_asc(&ref_nl, &m_disabled.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_dis.outcome, VerdictOutcome::Refuted(ref msg)
            if msg.contains("a[0]=1") && msg.contains("b[0]=1") && msg.contains("c[0]=1")),
        "expected concrete witness (a=1,b=1,c=1) when carry_in_mux disabled, got: {v_dis:?}"
    );
}

#[test]
fn ice40_dff_colbuf_gating_ce_sr_priority_and_mutations_caught() {
    let chip = MiniChip::build();

    // Reference: SB_DFFESR (CE gates synchronous active-high reset: `CE ? (R ? 0 : D) : Q`)
    let mut ref_nl = Netlist::new("dff_esr");
    let clk = ref_nl.add_net("clk");
    let d_in = ref_nl.add_net("d_in");
    let rst = ref_nl.add_net("rst");
    let q_out = ref_nl.add_net("q_out");
    for (name, dir, net) in [
        ("clk", PortDir::Input, clk),
        ("d_in", PortDir::Input, d_in),
        ("rst", PortDir::Input, rst),
        ("q_out", PortDir::Output, q_out),
    ] {
        ref_nl.top_ports.push(TopPort {
            name: name.into(),
            dir,
            bits: vec![Signal::Net(net)],
            range: Default::default(),
        });
    }
    let dff = ref_nl.add_cell("u_ff", "SB_DFFSR");
    ref_nl.connect(dff, "D", PortDir::Input, d_in).unwrap();
    ref_nl.connect(dff, "C", PortDir::Input, clk).unwrap();
    ref_nl.connect(dff, "R", PortDir::Input, rst).unwrap();
    ref_nl.connect(dff, "Q", PortDir::Output, q_out).unwrap();

    // Route clk via fabout -> glb_netwk_0 -> ColBufCtrl.glb_netwk_0 -> lutff_global/clk!
    let pcf = "set_io clk P1\nset_io d_in P2\nset_io rst P3\nset_io q_out P4\n";
    let mut asc = MiniAsc::new();
    asc.set_io_input(0, 0); // P1 = clk
    asc.set_io_input(0, 1); // P2 = d_in
    asc.set_io_input(1, 0); // P3 = rst
    asc.set_io_output(1, 1, 1); // P4 = q_out <- lout[0]

    asc.logic1[8][2] = true; // ColBufCtrl.glb_netwk_0 = 1
    asc.set_global_mux(3, 0b0001); // fabout <- P1 (clk)
    asc.set_global_mux(0, 0b1100); // lutff_global/clk <- glb_netwk_0

    // LC4 buffers rst (0xAAAA), driving lutff_global/s_r
    asc.set_lc(4, 0xAAAA, false, false, false, false);
    asc.set_lut_in_mux(4, 0, 0b0011);
    asc.set_global_mux(2, 0b1011);

    // LC0: DFF with identity LUT on d_in
    asc.set_lc(0, 0xAAAA, false, true, false, false);
    asc.set_lut_in_mux(0, 0, 0b0010);

    let mut bmap = BoundaryMap::new();
    bmap.insert("u_ff", (1, 1, 0));

    let v_ok = verify_ice40_asc(&ref_nl, &asc.to_asc(), &chip.db, pcf, "PKG", Some(&bmap));
    assert!(v_ok.is_fully_verified(), "{v_ok:?}");
    assert_eq!(v_ok.coverage(), Some(RoutingCoverage::Full));

    // Regression (Sol #5): Clearing ColBufCtrl.glb_netwk_0 MUST NOT return Verified!
    let mut m_colbuf = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_colbuf.logic1[8][2] = false;
    let v_colbuf = verify_ice40_asc(
        &ref_nl,
        &m_colbuf.to_asc(),
        &chip.db,
        pcf,
        "PKG",
        Some(&bmap),
    );
    assert!(
        matches!(v_colbuf.outcome, VerdictOutcome::Inconclusive(_)),
        "expected NotVerified when ColBufCtrl.glb_netwk_0 is cleared, got: {v_colbuf:?}"
    );

    // Mutation 1: Flip SET_NORESET (bit 18) -> Counterexample on u_ff.D with rst[0]=1!
    let mut m_set = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_set.logic1[0][18] = true;
    let v_set = verify_ice40_asc(&ref_nl, &m_set.to_asc(), &chip.db, pcf, "PKG", Some(&bmap));
    assert!(
        matches!(v_set.outcome, VerdictOutcome::Refuted(ref msg)
            if msg.contains("u_ff.D") && msg.contains("rst[0]=1")),
        "expected Counterexample on u_ff.D with rst[0]=1 for SET_NORESET flip, got: {v_set:?}"
    );

    // Mutation 2: Flip ASYNC_SR (bit 19) -> Counterexample on u_ff.ARST or u_ff.D!
    let mut m_async = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_async.logic1[0][19] = true;
    let v_async = verify_ice40_asc(
        &ref_nl,
        &m_async.to_asc(),
        &chip.db,
        pcf,
        "PKG",
        Some(&bmap),
    );
    assert!(
        matches!(v_async.outcome, VerdictOutcome::Refuted(ref msg)
            if msg.contains("u_ff.ARST") || msg.contains("u_ff.D")),
        "expected Counterexample for ASYNC_SR flip, got: {v_async:?}"
    );

    // Mutation 3: Flip NegClk (B8[0]) -> Counterexample on u_ff.CLK!
    let mut m_nclk = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_nclk.logic1[8][0] = true;
    let v_nclk = verify_ice40_asc(&ref_nl, &m_nclk.to_asc(), &chip.db, pcf, "PKG", Some(&bmap));
    assert!(
        matches!(v_nclk.outcome, VerdictOutcome::Refuted(ref msg) if msg.contains("u_ff.CLK")),
        "expected Counterexample on u_ff.CLK for NegClk flip, got: {v_nclk:?}"
    );

    // Mutation 4: Invert reset polarity in LC4 (0xAAAA -> 0x5555) -> Counterexample on u_ff.D!
    let mut m_rst_pol = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_rst_pol.set_lc(4, 0x5555, false, false, false, false);
    let v_rst_pol = verify_ice40_asc(
        &ref_nl,
        &m_rst_pol.to_asc(),
        &chip.db,
        pcf,
        "PKG",
        Some(&bmap),
    );
    assert!(
        matches!(v_rst_pol.outcome, VerdictOutcome::Refuted(ref msg) if msg.contains("u_ff.D")),
        "expected Counterexample on u_ff.D for reset polarity inversion, got: {v_rst_pol:?}"
    );
}

#[test]
fn ice40_counter4_carry_chain_verifies_and_catches_carry_and_dff_mutations() {
    let chip = MiniChip::build();

    let mut ref_nl = Netlist::new("counter4");
    let clk = ref_nl.add_net("clk");
    let cnt: Vec<_> = (0..4)
        .map(|i| ref_nl.add_net(format!("cnt[{i}]")))
        .collect();
    ref_nl.top_ports.push(TopPort {
        name: "clk".into(),
        dir: PortDir::Input,
        bits: vec![Signal::Net(clk)],
        range: Default::default(),
    });
    ref_nl.top_ports.push(TopPort {
        name: "cnt".into(),
        dir: PortDir::Output,
        bits: cnt.iter().map(|&n| Signal::Net(n)).collect(),
        range: Default::default(),
    });

    let mut cin = Signal::Const(ConstBit::One);
    for (i, &cnt_i) in cnt.iter().enumerate() {
        let sum = ref_nl.add_net(format!("sum_{i}"));
        let lut = ref_nl.add_cell(format!("u_sum_{i}"), "SB_LUT4");
        let mut tt = 0u16;
        for a in 0..16u16 {
            let b1 = (a >> 1) & 1;
            let b3 = (a >> 3) & 1;
            if (b1 ^ b3) != 0 {
                tt |= 1 << a;
            }
        }
        ref_nl.cells[lut]
            .params
            .insert("LUT_INIT".into(), format!("{tt:016b}"));
        ref_nl
            .connect_signal(lut, "I0", PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
        ref_nl.connect(lut, "I1", PortDir::Input, cnt_i).unwrap();
        ref_nl
            .connect_signal(lut, "I2", PortDir::Input, Signal::Const(ConstBit::Zero))
            .unwrap();
        ref_nl
            .connect_signal(lut, "I3", PortDir::Input, cin)
            .unwrap();
        ref_nl.connect(lut, "O", PortDir::Output, sum).unwrap();

        let dff = ref_nl.add_cell(format!("u_dff_{i}"), "SB_DFF");
        ref_nl.connect(dff, "D", PortDir::Input, sum).unwrap();
        ref_nl.connect(dff, "C", PortDir::Input, clk).unwrap();
        ref_nl.connect(dff, "Q", PortDir::Output, cnt_i).unwrap();

        if i < 3 {
            let cout = ref_nl.add_net(format!("cout_{i}"));
            let carry = ref_nl.add_cell(format!("u_carry_{i}"), "SB_CARRY");
            ref_nl.connect(carry, "I0", PortDir::Input, cnt_i).unwrap();
            ref_nl
                .connect_signal(carry, "I1", PortDir::Input, Signal::Const(ConstBit::Zero))
                .unwrap();
            ref_nl
                .connect_signal(carry, "CI", PortDir::Input, cin)
                .unwrap();
            ref_nl.connect(carry, "CO", PortDir::Output, cout).unwrap();
            cin = Signal::Net(cout);
        }
    }

    let pcf =
        "set_io clk P1\nset_io cnt[0] P2\nset_io cnt[1] P3\nset_io cnt[2] P4\nset_io cnt[3] P5\n";
    let mut asc = MiniAsc::new();
    asc.set_io_input(0, 0);
    asc.set_io_output(0, 1, 1);
    asc.set_io_output(1, 0, 2);
    asc.set_io_output(1, 1, 3);
    asc.set_io_output(2, 0, 4);

    asc.set_global_mux(0, 0b0001);
    asc.logic1[8][1] = true; // CarryInSet = 1

    let mut tt_inv_i1 = 0u16;
    let mut tt_i1_xor_i3 = 0u16;
    for a in 0..16u16 {
        let b1 = (a >> 1) & 1;
        let b3 = (a >> 3) & 1;
        if b1 == 0 {
            tt_inv_i1 |= 1 << a;
        }
        if (b1 ^ b3) != 0 {
            tt_i1_xor_i3 |= 1 << a;
        }
    }
    asc.set_lc(0, tt_inv_i1, true, true, false, false);
    asc.set_lut_in_mux(0, 1, 0b0100);

    for z in 1..4usize {
        asc.set_lc(z, tt_i1_xor_i3, z < 3, true, false, false);
        asc.set_lut_in_mux(z, 1, 0b0100 + z as u8);
        asc.set_lut_in_mux(z, 3, 0b1000 + (z - 1) as u8);
    }

    let v_ok = verify_ice40_asc(&ref_nl, &asc.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(v_ok.is_fully_verified(), "{v_ok:?}");

    // Mutation 1: Flip CarryInSet to 0 -> Counterexample!
    let mut m_cin = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_cin.logic1[8][1] = false;
    let v_cin = verify_ice40_asc(&ref_nl, &m_cin.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_cin.outcome, VerdictOutcome::Refuted(_)),
        "expected Counterexample on CarryInSet flip, got: {v_cin:?}"
    );

    // Mutation 2: Disable CARRY_ENABLE on LC1 -> Counterexample!
    let mut m_carry = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_carry.logic1[1][8] = false;
    let v_carry = verify_ice40_asc(&ref_nl, &m_carry.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_carry.outcome, VerdictOutcome::Refuted(_)),
        "expected Counterexample on CARRY_ENABLE flip, got: {v_carry:?}"
    );

    // Mutation 3: Disable DFF_ENABLE on LC2 -> NotVerified (flop count mismatch)!
    let mut m_dff = MiniAsc {
        io: asc.io,
        logic1: asc.logic1,
        logic2: asc.logic2,
    };
    m_dff.logic1[2][9] = false;
    let v_dff = verify_ice40_asc(&ref_nl, &m_dff.to_asc(), &chip.db, pcf, "PKG", None);
    assert!(
        matches!(v_dff.outcome, VerdictOutcome::Inconclusive(_)),
        "expected NotVerified on DFF_ENABLE flip, got: {v_dff:?}"
    );
}

#[test]
fn decode_lc_bits_roundtrips_all_16_lut_bits_and_flags() {
    for (target_bit, &pos) in ICESTORM_LC_LUT_BITS.iter().enumerate() {
        let mut bits = [false; 20];
        bits[pos] = true;
        let lc = decode_lc_bits(1, 2, 3, &bits, false);
        assert_eq!(lc.lut_init, 1u16 << target_bit);
    }
    let mut flags = [false; 20];
    flags[8] = true;
    flags[9] = true;
    flags[18] = true;
    flags[19] = true;
    let lc = decode_lc_bits(0, 0, 0, &flags, true);
    assert_eq!(lc.lut_init, 0);
    assert!(lc.carry_enable && lc.dff_enable && lc.set_noreset && lc.async_sr && lc.neg_clk);
}
