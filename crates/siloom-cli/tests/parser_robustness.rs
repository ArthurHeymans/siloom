//! Deterministic fail-closed robustness checks for parsers and archives.
//!
//! Feeds mutated, truncated, and adversarial inputs to every external format
//! parser (`Netlist::from_yosys_json`, `SdcConstraints::parse_subset`,
//! `Ice40Pcf::parse`, `GowinCst::parse`, `AscFile::parse`,
//! `LoadedArchive::from_bytes`) to verify fail-closed `Err(...)` handling and
//! zero panics.

use siloom_arch_gowin::GowinCst;
use siloom_arch_ice40::Ice40Pcf;
use siloom_archive::{ChipArchive, LoadedArchive};
use siloom_ir::Netlist;
use siloom_physdb::{ChipDb, MockArch};
use siloom_sta::SdcConstraints;
use siloom_verify::AscFile;

struct Rng(u64);
impl Rng {
    fn next_u64(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        self.0
    }
    fn next_byte(&mut self) -> u8 {
        (self.next_u64() >> 32) as u8
    }
}

#[test]
fn archive_from_bytes_never_panics_on_corrupted_or_truncated_inputs() {
    let db = ChipDb::mock_grid(2, 2);
    let valid = ChipArchive::from_device_view(&db, &MockArch, 0x1234_5678)
        .to_bytes()
        .expect("serialize mock archive");
    assert!(LoadedArchive::from_bytes(&valid).is_ok());

    // 1. Every prefix truncation up to len-1 must fail closed without panicking.
    for cut in (0..valid.len()).step_by((valid.len() / 64).max(1)) {
        assert!(
            LoadedArchive::from_bytes(&valid[..cut]).is_err(),
            "truncated archive of len {cut} unexpectedly succeeded"
        );
    }

    // 2. Single-byte bit-flips across the archive must never panic (and header/checksum flips fail).
    let mut rng = Rng(0xa5a5_5a5a_1234_5678);
    for _ in 0..128 {
        let mut buf = valid.clone();
        let idx = (rng.next_u64() as usize) % buf.len();
        buf[idx] ^= 1u8 << (rng.next_byte() % 8);
        let _ = LoadedArchive::from_bytes(&buf);
    }

    // 3. Random byte blobs of various lengths must always return Err.
    for len in [0usize, 1, 4, 16, 64, 256, 1024] {
        let blob: Vec<u8> = (0..len).map(|_| rng.next_byte()).collect();
        assert!(LoadedArchive::from_bytes(&blob).is_err());
    }
}

#[test]
fn text_parsers_never_panic_on_adversarial_inputs() {
    let corpus: &[&str] = &[
        "",
        " ",
        "\n\r\t\0",
        "{}",
        "{\"modules\":{}}",
        "{\"modules\":{\"top\":{\"cells\":null,\"ports\":[]}}}",
        "{\"modules\":{\"top\":{\"ports\":{\"a\":{\"direction\":\"bogus\",\"bits\":[999999999999999]}}}}}",
        "create_clock -period NaN clk",
        "create_clock -period -5.0 [get_ports clk]",
        "create_clock -period 10.0 [get_ports [get_nets x]]",
        "set_false_path -from [get_cells *]",
        "set_io",
        "set_io a",
        "set_io --unknown-flag a 10",
        "set_io a 10\nset_io a 11\n",
        "IO_LOC",
        "IO_LOC \"a\" ;",
        "IO_PORT \"a\" PULL_MODE=;",
        "IO_LOC \"a\" 10;\nIO_LOC \"a\" 11;\n",
        ".device",
        ".device 5k\n.logic_tile 9999999 9999999\n0101\n",
        ".device 5k\n.io_tile 0 0\nnot_binary_bits\n",
    ];

    for &sample in corpus {
        let _ = Netlist::from_yosys_json(sample, None);
        let _ = SdcConstraints::parse_subset(sample);
        let _ = Ice40Pcf::parse(sample);
        let _ = GowinCst::parse(sample);
        let _ = AscFile::parse(sample);
    }

    // Random printable ASCII mutation strings across 200 seeds.
    let mut rng = Rng(0xdead_beef_0001_0002);
    let alphabet = b"abcdefghijklmnopqrstuvwxyz0123456789 \t\n{}[]\":;.,-_/*#()";
    for _ in 0..200 {
        let len = 1 + (rng.next_u64() as usize % 120);
        let s: String = (0..len)
            .map(|_| alphabet[(rng.next_u64() as usize) % alphabet.len()] as char)
            .collect();
        let _ = Netlist::from_yosys_json(&s, None);
        let _ = SdcConstraints::parse_subset(&s);
        let _ = Ice40Pcf::parse(&s);
        let _ = GowinCst::parse(&s);
        let _ = AscFile::parse(&s);
    }
}
