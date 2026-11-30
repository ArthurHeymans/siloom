use siloom_board::{
    BoardProfile, DiagnosticCode, PinDirection, PinRequest, PreflightOptions, ProfileError,
    UncheckedReason, preflight_gowin_cst, preflight_ice40_pcf, preflight_requests,
};
use std::collections::BTreeMap;

#[test]
fn builtin_profiles_load_and_match_package_counts() {
    let tang = BoardProfile::tang_nano_9k();
    assert_eq!(tang.meta().name, "tangnano9k");
    assert_eq!(tang.meta().part, "GW1NR-LV9QN88PC6/I5");
    assert_eq!(tang.io_pin_count(), 71);
    assert_eq!(tang.non_io_pin_count(), 18); // 17 perimeter non-I/O + pin 89 exposed ground pad
    assert_eq!(tang.io_pin_count() + tang.non_io_pin_count(), 89);
    assert_eq!(tang.bank_for_pin("10").and_then(|b| b.vcco_mv), Some(1800));
    assert_eq!(tang.bank_for_pin("52").and_then(|b| b.vcco_mv), Some(3300));
    assert_eq!(tang.bank_for_pin("25").and_then(|b| b.vcco_mv), Some(3300));
    // Verify RGB LCD pins 41-42, 51, 53-57 are marked as shared peripherals.
    for pin in ["41", "42", "51", "53", "54", "55", "56", "57"] {
        assert!(
            tang.reserved_for_pin(pin).is_some(),
            "expected Tang Nano 9K RGB LCD pin {pin} to be reserved"
        );
    }

    let badge = BoardProfile::mch2022();
    assert_eq!(badge.meta().name, "mch2022");
    assert_eq!(badge.meta().part, "iCE40UP5K-SG48");
    assert_eq!(badge.io_pin_count(), 39);
    assert_eq!(badge.non_io_pin_count(), 10); // 9 perimeter non-I/O + pin 49 exposed ground paddle
    assert_eq!(badge.io_pin_count() + badge.non_io_pin_count(), 49);
    assert_eq!(badge.bank_for_pin("6").and_then(|b| b.vcco_mv), Some(3300));
    assert_eq!(badge.bank_for_pin("35").and_then(|b| b.vcco_mv), Some(3300));
    assert_eq!(badge.bank_for_pin("47").and_then(|b| b.vcco_mv), Some(3300));

    assert_eq!(BoardProfile::builtin("tang-nano-9k"), Some(tang));
    assert_eq!(BoardProfile::builtin("MCH2022"), Some(badge));
    assert_eq!(BoardProfile::builtin("nonexistent"), None);
}

#[test]
fn smoke_benchmark_tangnano9k_cst() {
    let cst = include_str!("../../../benchmarks/gowin_smoke/tangnano9k.cst");
    let board = BoardProfile::tang_nano_9k();
    let report = preflight_gowin_cst(&board, cst, &PreflightOptions::default());

    assert!(report.is_ok(), "unexpected errors: {:?}", report.errors);
    assert!(
        !report.is_strictly_ok(),
        "missing IO_TYPE must be reported in unchecked"
    );
    assert_eq!(report.checked_requests, 3);
    assert_eq!(report.warnings.len(), 3);
    assert!(
        report
            .warnings
            .iter()
            .all(|w| w.code == DiagnosticCode::SharedPeripheralPin)
    );
    assert_eq!(report.unchecked.len(), 3);
    assert!(
        report
            .unchecked
            .iter()
            .all(|u| u.reason == UncheckedReason::MissingIoStandard)
    );
}

#[test]
fn smoke_benchmark_mch2022_pcf() {
    let pcf = include_str!("../../../benchmarks/ice40_smoke/mch2022.pcf");
    let board = BoardProfile::mch2022();
    let report = preflight_ice40_pcf(&board, pcf, &PreflightOptions::default());

    assert!(report.is_ok(), "unexpected errors: {:?}", report.errors);
    assert!(
        !report.is_strictly_ok(),
        "PCF lacks I/O standards and direction on board-driven pin 6"
    );
    assert_eq!(report.checked_requests, 3);
    assert_eq!(report.warnings.len(), 3);
    assert!(
        report
            .warnings
            .iter()
            .all(|w| w.code == DiagnosticCode::SharedPeripheralPin)
    );
    let missing_std_count = report
        .unchecked
        .iter()
        .filter(|u| u.reason == UncheckedReason::MissingIoStandard)
        .count();
    let board_driven_count = report
        .unchecked
        .iter()
        .filter(|u| u.reason == UncheckedReason::BoardDrivenDirectionUnknown)
        .count();
    assert_eq!(missing_std_count, 3);
    assert_eq!(board_driven_count, 1);
}

#[test]
fn tangnano9k_vcco_mismatch_and_valid_18v_and_hdmi_lvds25e() {
    let board = BoardProfile::tang_nano_9k();

    // LVCMOS33 on 1.8V bank 3 (pin 10) and LVCMOS18 on 3.3V bank 2 (pin 25) -> both errors.
    let bad_cst = r#"
        IO_LOC "led0" 10;
        IO_PORT "led0" IO_TYPE=LVCMOS33;
        IO_LOC "gpio" 25;
        IO_PORT "gpio" IO_TYPE=LVCMOS18;
    "#;
    let bad = preflight_gowin_cst(&board, bad_cst, &PreflightOptions::default());
    assert!(!bad.is_ok());
    let mismatches: Vec<_> = bad
        .errors
        .iter()
        .filter(|e| e.code == DiagnosticCode::BankVccoMismatch)
        .collect();
    assert_eq!(mismatches.len(), 2);

    // Valid LVCMOS18 on bank 3 (pin 10) + valid LVCMOS33 on bank 2 (pin 25).
    let good_cst = r#"
        IO_PORT "led0" IO_TYPE = LVCMOS18;
        IO_LOC "led0" 10;
        IO_LOC "gpio" 25;
        IO_PORT "gpio" IO_TYPE=LVCMOS33;
    "#;
    let good = preflight_gowin_cst(
        &board,
        good_cst,
        &PreflightOptions::default().allow_pin("10"),
    );
    assert!(good.is_strictly_ok(), "unexpected report: {good:?}");
    assert_eq!(good.overridden.len(), 1);

    // Canonical Tang Nano 9K HDMI LVDS25E on 3.3V bank 1 -> advisory warning, NOT an error,
    // and pairing/polarity is explicitly reported as unchecked.
    let hdmi_cst = r#"
        IO_LOC "tmds_clk" 69,68;
        IO_PORT "tmds_clk" IO_TYPE=LVDS25E;
    "#;
    let hdmi = preflight_gowin_cst(
        &board,
        hdmi_cst,
        &PreflightOptions::default().allow_shared(),
    );
    assert!(hdmi.is_ok(), "LVDS25E on 3.3V bank must not be an error");
    assert!(!hdmi.is_strictly_ok());
    assert_eq!(
        hdmi.warnings
            .iter()
            .filter(|w| w.code == DiagnosticCode::EmulatedDiffRailAdvisory)
            .count(),
        2
    );
    assert!(
        hdmi.unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::DifferentialPairingUnverified)
    );
}

#[test]
fn duplicate_pin_including_diff_pair_negative_leg_and_duplicate_port() {
    let board = BoardProfile::tang_nano_9k();
    let cst = r#"
        IO_LOC "tmds_clk" 69,68;
        IO_LOC "clash_n" 68;
        IO_LOC "dup_port" 25;
        IO_LOC "dup_port" 26;
    "#;
    let report = preflight_gowin_cst(&board, cst, &PreflightOptions::default());
    assert!(!report.is_ok());
    assert!(
        report
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::DuplicatePin && e.pin.as_deref() == Some("68"))
    );
    assert!(
        report
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::DuplicatePort
                && e.port.as_deref() == Some("dup_port"))
    );
}

#[test]
fn hard_reserved_and_non_io_and_board_driven_contention() {
    let tang = BoardProfile::tang_nano_9k();

    // JTAG TDO pin 8 is hard-reserved (not board-driven): Error even when allow_shared is true.
    let tdo_req = [PinRequest::single(
        "dbg_tdo",
        "8",
        Some("LVCMOS18".into()),
        Some(PinDirection::Output),
    )];
    let r1 = preflight_requests(&tang, &tdo_req, &PreflightOptions::default().allow_shared());
    assert!(!r1.is_ok());
    assert!(
        r1.errors
            .iter()
            .any(|e| e.code == DiagnosticCode::HardReservedPin)
    );

    // Explicitly allowing pin 8 overrides HardReservedPin and records it in `overridden`.
    let r2 = preflight_requests(&tang, &tdo_req, &PreflightOptions::default().allow_pin("8"));
    assert!(r2.is_strictly_ok(), "expected override to succeed: {r2:?}");
    assert_eq!(r2.overridden.len(), 1);

    // JTAG TMS pin 5 IS driven by onboard BL702: FPGA Output MUST fail BoardDrivenContention
    // even when pin 5 is explicitly in allow_reserved_pins.
    let tms_out = [PinRequest::single(
        "dbg_tms",
        "5",
        Some("LVCMOS18".into()),
        Some(PinDirection::Output),
    )];
    let r_tms_out =
        preflight_requests(&tang, &tms_out, &PreflightOptions::default().allow_pin("5"));
    assert!(!r_tms_out.is_ok());
    assert!(
        r_tms_out
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::BoardDrivenContention)
    );

    // Non-I/O pins (CDONE pin 7 and exposed ground paddle pin 49 on MCH2022; exposed pad 89 on Tang)
    // can NEVER be overridden.
    let badge = BoardProfile::mch2022();
    let non_io_reqs = [
        PinRequest::single("bad_cdone", "7", None, None),
        PinRequest::single("bad_gnd_pad", "49", None, None),
    ];
    let r3 = preflight_requests(
        &badge,
        &non_io_reqs,
        &PreflightOptions::default().allow_pin("7").allow_pin("49"),
    );
    assert!(!r3.is_ok());
    assert_eq!(
        r3.errors
            .iter()
            .filter(|e| e.code == DiagnosticCode::NonIoPin)
            .count(),
        2
    );
    assert_eq!(
        r3.warnings
            .iter()
            .filter(|w| w.code == DiagnosticCode::UnusedOverride)
            .count(),
        2
    );

    let tang_pad = [PinRequest::single("bad_pad", "89", None, None)];
    let r_tang_pad = preflight_requests(&tang, &tang_pad, &PreflightOptions::default());
    assert!(
        r_tang_pad
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::NonIoPin)
    );

    // MCH2022 LCD FMARK pin 25 is board-driven: Output fails contention even with allow_shared/allow_pin.
    let fmark_out = [PinRequest::single(
        "fmark",
        "25",
        Some("LVCMOS33".into()),
        Some(PinDirection::Output),
    )];
    let r_fmark = preflight_requests(
        &badge,
        &fmark_out,
        &PreflightOptions::default().allow_pin("25").allow_shared(),
    );
    assert!(!r_fmark.is_ok());
    assert!(
        r_fmark
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::BoardDrivenContention)
    );

    // Driving an FPGA output onto board-driven 27 MHz clock pin 52 -> BoardDrivenContention error.
    let clk_out = [PinRequest::single(
        "clk",
        "52",
        Some("LVCMOS33".into()),
        Some(PinDirection::Output),
    )];
    let r4 = preflight_requests(
        &tang,
        &clk_out,
        &PreflightOptions::default().allow_pin("52"),
    );
    assert!(!r4.is_ok());
    assert!(
        r4.errors
            .iter()
            .any(|e| e.code == DiagnosticCode::BoardDrivenContention)
    );

    // Using pin 52 as an Input is clean when opted in.
    let clk_in = [PinRequest::single(
        "clk",
        "52",
        Some("LVCMOS33".into()),
        Some(PinDirection::Input),
    )];
    let r5 = preflight_requests(&tang, &clk_in, &PreflightOptions::default().allow_pin("52"));
    assert!(r5.is_strictly_ok(), "unexpected: {r5:?}");
}

#[test]
fn structured_request_cardinality_and_differential_bank_mismatch() {
    let tang = BoardProfile::tang_nano_9k();

    // Empty pins vector must fail with MalformedRequest.
    let empty_req = [PinRequest {
        port: "empty".into(),
        pins: vec![],
        io_standard: Some("LVCMOS33".into()),
        direction: None,
        line: None,
        attrs: BTreeMap::new(),
    }];
    let r_empty = preflight_requests(&tang, &empty_req, &PreflightOptions::default());
    assert!(!r_empty.is_ok());
    assert!(
        r_empty
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::MalformedRequest)
    );

    // Cross-bank differential pair (pin 25 in bank 2, pin 50 in bank 1) must fail DifferentialBankMismatch
    // and never pass strict preflight.
    let cross_bank = [PinRequest {
        port: "bad_diff".into(),
        pins: vec!["25".into(), "50".into()],
        io_standard: Some("LVDS25E".into()),
        direction: Some(PinDirection::Output),
        line: None,
        attrs: BTreeMap::new(),
    }];
    let r_cross = preflight_requests(&tang, &cross_bank, &PreflightOptions::default());
    assert!(!r_cross.is_ok());
    assert!(
        r_cross
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::DifferentialBankMismatch)
    );
    assert!(
        r_cross
            .unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::DifferentialPairingUnverified)
    );
}

#[test]
fn custom_toml_unknown_vcco_unmapped_bank_and_cross_port_conflict() {
    let toml_src = r#"
schema_version = 1

[board]
name = "custom-eval"
revision = "revA"
part = "CUSTOM-100"
package = "QFN32"
family = "custom"

[package]
coverage = "partial"
io_pins = ["1", "2", "3"]
non_io_pins = ["4"]

[[banks]]
bank_id = "0"
pins = ["1", "2"]
notes = "Jumper-selectable VCCO (1.8V or 3.3V)"
"#;
    let board = BoardProfile::from_toml_str(toml_src).expect("custom profile should load");

    // Pin 1 (LVCMOS33: {3300}) + Pin 2 (LVDS25: {2500}) on jumper bank 0 (vcco_mv = None):
    // - Both report UnknownBankVcco in unchecked
    // - No common allowed rail -> BankStandardConflict error!
    // Pin 3 is in io_pins but unmapped -> UnmappedBank in unchecked.
    // Pin 99 is not in partial inventory -> PackageInventoryIncomplete in unchecked.
    let reqs = [
        PinRequest::single("p1", "1", Some("LVCMOS33".into()), None),
        PinRequest::single("p2", "2", Some("LVDS25".into()), None),
        PinRequest::single("p3", "3", Some("LVCMOS33".into()), None),
        PinRequest::single("p99", "99", Some("LVCMOS33".into()), None),
    ];
    let report = preflight_requests(&board, &reqs, &PreflightOptions::default());
    assert!(!report.is_ok());
    assert!(
        report
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::BankStandardConflict)
    );
    assert_eq!(
        report
            .unchecked
            .iter()
            .filter(|u| u.reason == UncheckedReason::UnknownBankVcco)
            .count(),
        2
    );
    assert!(
        report
            .unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::UnmappedBank && u.pin.as_deref() == Some("3"))
    );
    assert!(report.unchecked.iter().any(|u| {
        u.reason == UncheckedReason::PackageInventoryIncomplete && u.pin.as_deref() == Some("99")
    }));

    // LVCMOS33 ({3300}) + LVDS25E ({2500, 3300}) share 3300 mV -> NO BankStandardConflict.
    let compat_reqs = [
        PinRequest::single("p1", "1", Some("LVCMOS33".into()), None),
        PinRequest::single("p2", "2", Some("LVDS25E".into()), None),
    ];
    let compat = preflight_requests(&board, &compat_reqs, &PreflightOptions::default());
    assert!(
        compat.is_ok(),
        "LVCMOS33 + LVDS25E should not conflict: {:?}",
        compat.errors
    );
}

#[test]
fn true_diff_and_unknown_io_standard_are_explicitly_unchecked() {
    let board = BoardProfile::tang_nano_9k();
    let reqs = [
        PinRequest::single("rx_diff", "25", Some("LVDS25".into()), None),
        PinRequest::single("mystery", "26", Some("CUSTOM_STD_99".into()), None),
    ];
    let report = preflight_requests(&board, &reqs, &PreflightOptions::default());
    assert!(
        report
            .errors
            .iter()
            .any(|e| e.code == DiagnosticCode::BankVccoMismatch)
    );
    assert!(
        report
            .unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::DifferentialCapabilityUnverified)
    );
    assert!(
        report
            .unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::UnknownIoStandard)
    );
}

#[test]
fn pcf_and_cst_edge_cases_and_malformed_constraints_rejected() {
    let badge = BoardProfile::mch2022();
    let pcf = "\u{feff}# MCH2022 extended PCF\r\n\
        set_frequency clk 12\r\n\
        set_io -nowarn -pullup yes -pullup_resistor 10K pmod[0] 47 # trailing comment\r\n\
        set_io --warn-no-port -pullup_resistor 3P3K pmod[1] 48\r\n";
    let pcf_report = preflight_ice40_pcf(&badge, pcf, &PreflightOptions::default());
    assert!(
        pcf_report.is_ok(),
        "unexpected errors: {:?}",
        pcf_report.errors
    );
    assert_eq!(pcf_report.checked_requests, 2);
    assert!(
        pcf_report
            .unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::IgnoredDirective)
    );

    // Malformed PCF flag values:
    // - `-pullup -nowarn` must not consume `-nowarn` as value
    // - `-pullup_resistor bogus` must fail
    // - `-pullup_resistor " -nowarn"` (quoted whitespace/flag) must fail
    let bad_pcf = "\
        set_io -pullup -nowarn p0 47\n\
        set_io -pullup yes -pullup_resistor bogus p1 48\n\
        set_io -pullup yes -pullup_resistor \" -nowarn\" p2 4\n";
    let bad_pcf_report = preflight_ice40_pcf(&badge, bad_pcf, &PreflightOptions::default());
    assert!(!bad_pcf_report.is_ok());
    assert_eq!(
        bad_pcf_report
            .errors
            .iter()
            .filter(|e| e.code == DiagnosticCode::SyntaxError)
            .count(),
        3
    );

    let tang = BoardProfile::tang_nano_9k();
    let cst = "\u{feff}// Gowin CST edge cases\n\
        CLOCK_LOC \"clk\" BUFG;\n\
        IO_PORT \"unplaced\" IO_TYPE=LVCMOS33;\n\
        IO_LOC \"p\" 25;\n\
        IO_PORT \"p\" IO_TYPE=LVCMOS33 IO_TYPE=LVCMOS33;\n";
    let cst_report = preflight_gowin_cst(&tang, cst, &PreflightOptions::default());
    assert!(
        cst_report.is_ok(),
        "unexpected errors: {:?}",
        cst_report.errors
    );
    assert!(
        cst_report
            .unchecked
            .iter()
            .any(|u| u.reason == UncheckedReason::IgnoredDirective)
    );
    assert_eq!(
        cst_report
            .warnings
            .iter()
            .filter(|w| w.code == DiagnosticCode::ConstraintWarning)
            .count(),
        2
    );

    // Trailing comma in IO_LOC (`25,`) and conflicting IO_TYPE must both produce SyntaxError.
    let bad_cst = r#"
        IO_LOC "trailing_comma" 25,;
        IO_LOC "conflict_port" 26;
        IO_PORT "conflict_port" IO_TYPE=LVCMOS18;
        IO_PORT "conflict_port" IO_TYPE=LVCMOS33;
    "#;
    let bad_cst_report = preflight_gowin_cst(&tang, bad_cst, &PreflightOptions::default());
    assert!(!bad_cst_report.is_ok());
    assert_eq!(
        bad_cst_report
            .errors
            .iter()
            .filter(|e| e.code == DiagnosticCode::SyntaxError)
            .count(),
        2
    );
}

#[test]
fn invalid_board_profiles_are_rejected() {
    let bad_schema = r#"
schema_version = 99
[board]
name = "x"
revision = "1"
part = "p"
package = "pkg"
family = "f"
"#;
    assert!(matches!(
        BoardProfile::from_toml_str(bad_schema),
        Err(ProfileError::UnsupportedSchema(99))
    ));

    let dup_bank_pin = r#"
schema_version = 1
[board]
name = "x"
revision = "1"
part = "p"
package = "pkg"
family = "f"
[package]
coverage = "complete"
io_pins = ["1"]
[[banks]]
bank_id = "0"
pins = ["1"]
[[banks]]
bank_id = "1"
pins = ["1"]
"#;
    assert!(matches!(
        BoardProfile::from_toml_str(dup_bank_pin),
        Err(ProfileError::Invalid(_))
    ));
}
