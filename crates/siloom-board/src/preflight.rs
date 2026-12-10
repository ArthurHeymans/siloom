//! Board-aware electrical & PCB preflight checker with explicit unknown-fact reporting.

use crate::constraints::{
    Ice40PcfError, ParsedConstraints, PinDirection, PinRequest, ReaderDiagnostic,
    ReaderDiagnosticKind, bind_ice40_set_io, parse_gowin_cst, parse_ice40_set_io,
};
use crate::profile::{
    BoardProfile, PackageCoverage, PinClassification, ReservedSeverity, canonical_pin,
};
use crate::standards::{IoStandardClass, lookup_io_standard};
use serde::{Deserialize, Serialize};
use siloom_ir::TopPort;
use std::collections::{BTreeMap, BTreeSet};

/// Options controlling preflight overrides.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PreflightOptions {
    /// Physical pin identifiers explicitly opted in to override reserved-pin diagnostics
    /// (both `Error` hard-reserved pins and `Warning` shared-peripheral pins).
    ///
    /// Never overrides non-I/O pins (power/ground/CDONE/CRESET_B), duplicate pin assignments,
    /// unknown package pins, or VCCO incompatibilities.
    pub allow_reserved_pins: BTreeSet<String>,
    /// If true, waive `Warning`-level shared-peripheral notices (they are still recorded in
    /// [`PreflightReport::overridden`]). Does NOT waive `Error`-level hard-reserved pins.
    pub allow_shared_peripherals: bool,
}

impl PreflightOptions {
    /// Allow a specific reserved pin by physical pin identifier.
    pub fn allow_pin(mut self, pin: impl Into<String>) -> Self {
        self.allow_reserved_pins.insert(canonical_pin(&pin.into()));
        self
    }

    /// Allow all `Warning`-level shared onboard peripherals.
    pub fn allow_shared(mut self) -> Self {
        self.allow_shared_peripherals = true;
        self
    }
}

/// Machine-readable diagnostic code for preflight errors, warnings, and overrides.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DiagnosticCode {
    SyntaxError,
    MalformedRequest,
    ConstraintWarning,
    DuplicatePort,
    DuplicatePin,
    PinNotInPackage,
    NonIoPin,
    HardReservedPin,
    SharedPeripheralPin,
    BoardDrivenContention,
    BankVccoMismatch,
    BankStandardConflict,
    DifferentialBankMismatch,
    EmulatedDiffRailAdvisory,
    UnusedOverride,
    /// A constraint the design's ports reject: an unknown port, or a port bit
    /// or pin bound twice.
    PortBinding,
}

/// A structured preflight error, warning, or overridden diagnostic.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PreflightDiagnostic {
    pub code: DiagnosticCode,
    pub port: Option<String>,
    pub pin: Option<String>,
    pub bank_id: Option<String>,
    pub line: Option<usize>,
    pub message: String,
}

/// Reason a check could not be performed (explicitly reported, never silently passed).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UncheckedReason {
    /// Constraint file contained a recognized directive outside preflight scope.
    IgnoredDirective,
    /// Board profile has `coverage = "partial"` and does not list this pin.
    PackageInventoryIncomplete,
    /// Pin is a valid package I/O pin, but its bank mapping is not present in the profile.
    UnmappedBank,
    /// Pin's bank has `vcco_mv = None` (jumper-selectable or unverified supply rail).
    UnknownBankVcco,
    /// Constraint did not specify an I/O standard (`IO_TYPE`).
    MissingIoStandard,
    /// Requested I/O standard is not in the known standards table.
    UnknownIoStandard,
    /// True differential standard requires per-pin hardware diff-pair verification not in profile.
    DifferentialCapabilityUnverified,
    /// Differential P/N pin pairing and polarity are not modeled in the board profile.
    DifferentialPairingUnverified,
    /// Pin is actively driven by an external onboard device, but port direction was not provided.
    BoardDrivenDirectionUnknown,
    /// Pin is actively driven by an external onboard device and its port is an
    /// inout, which contends only while the design drives it.
    BoardDrivenInout,
    /// Checked without the design, so whether a `--warn-no-port` line binds a
    /// port, and so reserves its pin, is unknown.
    PortUnknown,
}

/// An explicit record of something the preflight checker could NOT verify.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UncheckedItem {
    pub reason: UncheckedReason,
    pub port: Option<String>,
    pub pin: Option<String>,
    pub bank_id: Option<String>,
    pub line: Option<usize>,
    pub message: String,
}

/// Structured output of a board preflight run.
///
/// Every issue is placed into one of `errors`, `warnings`, `unchecked`, or `overridden`
/// so callers never confuse "no errors found" with "fully electrically verified".
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PreflightReport {
    pub board_name: String,
    pub board_revision: String,
    pub checked_requests: usize,
    pub errors: Vec<PreflightDiagnostic>,
    pub warnings: Vec<PreflightDiagnostic>,
    pub unchecked: Vec<UncheckedItem>,
    pub overridden: Vec<PreflightDiagnostic>,
}

impl PreflightReport {
    /// True if there are zero preflight errors.
    ///
    /// Note: warnings and `unchecked` items may still be present; use [`Self::is_strictly_ok`]
    /// to require zero unchecked facts as well.
    pub fn is_ok(&self) -> bool {
        self.errors.is_empty()
    }

    /// True if there are zero errors AND zero unchecked items.
    pub fn is_strictly_ok(&self) -> bool {
        self.errors.is_empty() && self.unchecked.is_empty()
    }

    /// Concise deterministic one-line summary of the preflight outcome.
    pub fn summary(&self) -> String {
        format!(
            "board={} rev={} requests={} errors={} warnings={} unchecked={} overridden={}",
            self.board_name,
            self.board_revision,
            self.checked_requests,
            self.errors.len(),
            self.warnings.len(),
            self.unchecked.len(),
            self.overridden.len(),
        )
    }
}

/// Run board electrical preflight on a slice of structured [`PinRequest`]s.
pub fn preflight_requests(
    board: &BoardProfile,
    requests: &[PinRequest],
    options: &PreflightOptions,
) -> PreflightReport {
    run_preflight(board, requests, &[], options)
}

/// Run board electrical preflight directly on a Gowin `.cst` constraint string.
///
/// With the design's `top_ports`, each `IO_LOC` naming a port bit, as
/// [`TopPort::bit_name`] names it, takes that port's direction.
pub fn preflight_gowin_cst(
    board: &BoardProfile,
    cst_src: &str,
    top_ports: Option<&[TopPort]>,
    options: &PreflightOptions,
) -> PreflightReport {
    let mut parsed = parse_gowin_cst(cst_src);
    if let Some(top_ports) = top_ports {
        let dirs: BTreeMap<String, PinDirection> = top_ports
            .iter()
            .flat_map(|tp| tp.bit_names().map(|(name, _, _)| (name, tp.dir.into())))
            .collect();
        for req in &mut parsed.requests {
            req.direction = dirs.get(&req.port).copied();
        }
    }
    preflight_parsed(board, &parsed, options)
}

/// Run board electrical preflight on an iCE40 `.pcf`, read as PnR reads it
/// ([`parse_ice40_set_io`]).
///
/// With the design's `top_ports`, check the pins [`bind_ice40_set_io`] binds,
/// each with its port's direction: a `--warn-no-port` line that names no port
/// reserves no pin, and a line PnR rejects is an error. Without them, a
/// `--warn-no-port` line may or may not bind, so it is reported unchecked.
pub fn preflight_ice40_pcf(
    board: &BoardProfile,
    pcf_src: &str,
    top_ports: Option<&[TopPort]>,
    options: &PreflightOptions,
) -> PreflightReport {
    let request = |line, port: &str, pin: &str, dir| PinRequest {
        line: Some(line),
        ..PinRequest::single(port, pin, None, dir)
    };
    let reject = |code, e: Ice40PcfError| {
        let mut report = preflight_requests(board, &[], options);
        report.errors.push(PreflightDiagnostic {
            code,
            port: None,
            pin: None,
            bank_id: None,
            line: Some(e.line),
            message: e.to_string(),
        });
        report
    };
    let set_io = match parse_ice40_set_io(pcf_src) {
        Ok(set_io) => set_io,
        Err(e) => return reject(DiagnosticCode::SyntaxError, e),
    };
    let Some(top_ports) = top_ports else {
        let (unknown, bound): (Vec<_>, Vec<_>) = set_io.iter().partition(|io| io.warn_no_port);
        let requests: Vec<_> = bound
            .iter()
            .map(|io| request(io.line, &io.port, &io.pin, None))
            .collect();
        let mut report = preflight_requests(board, &requests, options);
        report.unchecked.extend(unknown.iter().map(|io| UncheckedItem {
            reason: UncheckedReason::PortUnknown,
            port: Some(io.port.clone()),
            pin: Some(io.pin.clone()),
            bank_id: board.bank_for_pin(&io.pin).map(|b| b.bank_id.clone()),
            line: Some(io.line),
            message: format!(
                "`--warn-no-port` pin `{}` is used only if the design has port `{}`; not checked without the design",
                io.pin, io.port
            ),
        }));
        return report;
    };
    let dirs: BTreeMap<&str, PinDirection> = top_ports
        .iter()
        .map(|tp| (tp.name.as_str(), tp.dir.into()))
        .collect();
    match bind_ice40_set_io(&set_io, top_ports.iter().flat_map(TopPort::bit_names)) {
        Ok(bound) => {
            let mut requests: Vec<_> = bound
                .iter()
                .map(|(name, b)| request(b.line, name, &b.pin, Some(dirs[b.port.as_str()])))
                .collect();
            requests.sort_by_key(|r| r.line);
            preflight_requests(board, &requests, options)
        }
        Err(e) => reject(DiagnosticCode::PortBinding, e),
    }
}

/// Run board electrical preflight on pre-parsed [`ParsedConstraints`].
pub fn preflight_parsed(
    board: &BoardProfile,
    parsed: &ParsedConstraints,
    options: &PreflightOptions,
) -> PreflightReport {
    run_preflight(board, &parsed.requests, &parsed.diagnostics, options)
}

fn run_preflight(
    board: &BoardProfile,
    requests: &[PinRequest],
    reader_diags: &[ReaderDiagnostic],
    options: &PreflightOptions,
) -> PreflightReport {
    let mut report = PreflightReport {
        board_name: board.meta().name.clone(),
        board_revision: board.meta().revision.clone(),
        checked_requests: requests.len(),
        errors: Vec::new(),
        warnings: Vec::new(),
        unchecked: Vec::new(),
        overridden: Vec::new(),
    };

    // 1. Forward constraint reader diagnostics.
    for diag in reader_diags {
        match diag.kind {
            ReaderDiagnosticKind::SyntaxError => report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::SyntaxError,
                port: diag.port.clone(),
                pin: None,
                bank_id: None,
                line: Some(diag.line),
                message: diag.message.clone(),
            }),
            ReaderDiagnosticKind::Warning => report.warnings.push(PreflightDiagnostic {
                code: DiagnosticCode::ConstraintWarning,
                port: diag.port.clone(),
                pin: None,
                bank_id: None,
                line: Some(diag.line),
                message: diag.message.clone(),
            }),
            ReaderDiagnosticKind::IgnoredDirective => report.unchecked.push(UncheckedItem {
                reason: UncheckedReason::IgnoredDirective,
                port: diag.port.clone(),
                pin: None,
                bank_id: None,
                line: Some(diag.line),
                message: diag.message.clone(),
            }),
        }
    }

    // Normalize caller-provided override pins.
    let allowed_pins: BTreeSet<String> = options
        .allow_reserved_pins
        .iter()
        .map(|p| canonical_pin(p))
        .collect();
    let mut used_overrides: BTreeSet<String> = BTreeSet::new();

    // 2. Track duplicate port and duplicate physical pin assignments.
    let mut port_occurrences: BTreeMap<String, Vec<(Option<usize>, String)>> = BTreeMap::new();
    let mut pin_occurrences: BTreeMap<String, Vec<(Option<usize>, String)>> = BTreeMap::new();
    for req in requests {
        let pin_summary = req.pins.join(",");
        port_occurrences
            .entry(req.port.clone())
            .or_default()
            .push((req.line, pin_summary));
        for raw_pin in &req.pins {
            let canon = canonical_pin(raw_pin);
            pin_occurrences
                .entry(canon)
                .or_default()
                .push((req.line, req.port.clone()));
        }
    }

    for (port, occs) in &port_occurrences {
        if occs.len() > 1 {
            let details: Vec<String> = occs
                .iter()
                .map(|(line, pins)| match line {
                    Some(l) => format!("pin(s) `{pins}` at line {l}"),
                    None => format!("pin(s) `{pins}`"),
                })
                .collect();
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::DuplicatePort,
                port: Some(port.clone()),
                pin: None,
                bank_id: None,
                line: occs.last().and_then(|(l, _)| *l),
                message: format!(
                    "port `{port}` is assigned multiple times: {}",
                    details.join("; ")
                ),
            });
        }
    }

    for (pin, occs) in &pin_occurrences {
        if occs.len() > 1 {
            let details: Vec<String> = occs
                .iter()
                .map(|(line, port)| match line {
                    Some(l) => format!("port `{port}` at line {l}"),
                    None => format!("port `{port}`"),
                })
                .collect();
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::DuplicatePin,
                port: occs.last().map(|(_, p)| p.clone()),
                pin: Some(pin.clone()),
                bank_id: board.bank_for_pin(pin).map(|b| b.bank_id.clone()),
                line: occs.last().and_then(|(l, _)| *l),
                message: format!(
                    "physical pin `{pin}` is assigned to multiple ports: {}",
                    details.join("; ")
                ),
            });
        }
    }

    // Track allowed VCCO rail sets per bank across all known standards (single-ended and
    // differential) for cross-port consistency checking (works even when `bank.vcco_mv` is `None`).
    struct BankStandardUsage {
        allowed_rails: BTreeSet<u32>,
        port: String,
        pin: String,
        standard: String,
    }
    let mut bank_standard_usages: BTreeMap<String, Vec<BankStandardUsage>> = BTreeMap::new();

    // 3. Per-request, per-pin checks.
    for req in requests {
        // 3.0 Validate structured request cardinality and non-empty pins.
        if req.port.trim().is_empty() {
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::MalformedRequest,
                port: None,
                pin: None,
                bank_id: None,
                line: req.line,
                message: "pin request has an empty port name".into(),
            });
            continue;
        }
        if req.pins.is_empty() || req.pins.len() > 2 {
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::MalformedRequest,
                port: Some(req.port.clone()),
                pin: None,
                bank_id: None,
                line: req.line,
                message: format!(
                    "port `{}` specifies {} pin(s); expected 1 (single-ended) or 2 (differential pair)",
                    req.port,
                    req.pins.len()
                ),
            });
            continue;
        }
        if req.pins.iter().any(|p| p.trim().is_empty()) {
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::MalformedRequest,
                port: Some(req.port.clone()),
                pin: None,
                bank_id: None,
                line: req.line,
                message: format!("port `{}` contains an empty pin identifier", req.port),
            });
            continue;
        }
        if req.pins.len() == 2 && canonical_pin(&req.pins[0]) == canonical_pin(&req.pins[1]) {
            let dup = canonical_pin(&req.pins[0]);
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::MalformedRequest,
                port: Some(req.port.clone()),
                pin: Some(dup.clone()),
                bank_id: board.bank_for_pin(&dup).map(|b| b.bank_id.clone()),
                line: req.line,
                message: format!(
                    "port `{}` pairs pin `{dup}` with itself as a differential pair",
                    req.port
                ),
            });
            continue;
        }

        // Request-level differential topology checks.
        let parsed_spec = req.io_standard.as_deref().and_then(lookup_io_standard);
        if req.pins.len() == 2 {
            if let Some(spec) = parsed_spec
                && spec.class == IoStandardClass::SingleEnded
            {
                report.errors.push(PreflightDiagnostic {
                    code: DiagnosticCode::MalformedRequest,
                    port: Some(req.port.clone()),
                    pin: Some(req.pins.join(",")),
                    bank_id: None,
                    line: req.line,
                    message: format!(
                        "port `{}` binds 2 pins ({}) with single-ended standard `{}`",
                        req.port,
                        req.pins.join(","),
                        spec.name
                    ),
                });
            }
            let b0 = board.bank_for_pin(&req.pins[0]).map(|b| b.bank_id.as_str());
            let b1 = board.bank_for_pin(&req.pins[1]).map(|b| b.bank_id.as_str());
            if let (Some(bank0), Some(bank1)) = (b0, b1)
                && bank0 != bank1
            {
                report.errors.push(PreflightDiagnostic {
                    code: DiagnosticCode::DifferentialBankMismatch,
                    port: Some(req.port.clone()),
                    pin: Some(req.pins.join(",")),
                    bank_id: None,
                    line: req.line,
                    message: format!(
                        "differential port `{}` spans different banks: pin `{}` is in bank `{bank0}` and pin `{}` is in bank `{bank1}`",
                        req.port,
                        canonical_pin(&req.pins[0]),
                        canonical_pin(&req.pins[1]),
                    ),
                });
            }
            report.unchecked.push(UncheckedItem {
                reason: UncheckedReason::DifferentialPairingUnverified,
                port: Some(req.port.clone()),
                pin: Some(req.pins.join(",")),
                bank_id: b0.filter(|b| Some(*b) == b1).map(str::to_owned),
                line: req.line,
                message: format!(
                    "differential pair `{}` ({}) P/N hardware mate and polarity are not modeled in board profile `{}`",
                    req.port,
                    req.pins.join(","),
                    board.meta().name
                ),
            });
        } else if let Some(spec) = parsed_spec
            && spec.class != IoStandardClass::SingleEnded
        {
            report.unchecked.push(UncheckedItem {
                reason: UncheckedReason::DifferentialPairingUnverified,
                port: Some(req.port.clone()),
                pin: Some(canonical_pin(&req.pins[0])),
                bank_id: board.bank_for_pin(&req.pins[0]).map(|b| b.bank_id.clone()),
                line: req.line,
                message: format!(
                    "differential standard `{}` on port `{}` specifies only 1 pin (`{}`); complementary N pin and hardware pairing were not checked",
                    spec.name,
                    req.port,
                    canonical_pin(&req.pins[0])
                ),
            });
        }

        for raw_pin in &req.pins {
            let pin = canonical_pin(raw_pin);
            let bank_opt = match board.classify_pin(&pin) {
                PinClassification::NonIo => {
                    report.errors.push(PreflightDiagnostic {
                        code: DiagnosticCode::NonIoPin,
                        port: Some(req.port.clone()),
                        pin: Some(pin.clone()),
                        bank_id: None,
                        line: req.line,
                        message: format!(
                            "pin `{pin}` (port `{}`) is a non-I/O pin (power, ground, or dedicated configuration) on `{}`",
                            req.port,
                            board.meta().name
                        ),
                    });
                    continue;
                }
                PinClassification::NotInPackage => {
                    match board.package().coverage {
                        PackageCoverage::Complete => {
                            report.errors.push(PreflightDiagnostic {
                                code: DiagnosticCode::PinNotInPackage,
                                port: Some(req.port.clone()),
                                pin: Some(pin.clone()),
                                bank_id: None,
                                line: req.line,
                                message: format!(
                                    "pin `{pin}` (port `{}`) does not exist on package `{}` (`{}`)",
                                    req.port,
                                    board.meta().package,
                                    board.meta().name
                                ),
                            });
                        }
                        PackageCoverage::Partial => {
                            report.unchecked.push(UncheckedItem {
                                reason: UncheckedReason::PackageInventoryIncomplete,
                                port: Some(req.port.clone()),
                                pin: Some(pin.clone()),
                                bank_id: None,
                                line: req.line,
                                message: format!(
                                    "pin `{pin}` (port `{}`) is not listed in partial package profile `{}`",
                                    req.port,
                                    board.meta().name
                                ),
                            });
                        }
                    }
                    continue;
                }
                PinClassification::Io { bank } => bank,
            };

            let bank_id_opt = bank_opt.map(|b| b.bank_id.clone());

            // 3a. Reserved / special pin check.
            if let Some(res) = board.reserved_for_pin(&pin) {
                let explicitly_allowed = allowed_pins.contains(&pin);
                if explicitly_allowed {
                    used_overrides.insert(pin.clone());
                }

                // Board-driven contention check (e.g. FPGA driving output onto oscillator/UART RX/JTAG).
                // Never suppressed by reserved-pin overrides.
                if res.board_drives {
                    match req.direction {
                        // A tristate output is an error too: it is declared to drive.
                        Some(PinDirection::Output) => {
                            report.errors.push(PreflightDiagnostic {
                                code: DiagnosticCode::BoardDrivenContention,
                                port: Some(req.port.clone()),
                                pin: Some(pin.clone()),
                                bank_id: bank_id_opt.clone(),
                                line: req.line,
                                message: format!(
                                    "port `{}` drives pin `{pin}`, which is actively driven by the board ({})",
                                    req.port, res.reason
                                ),
                            });
                        }
                        None => {
                            report.unchecked.push(UncheckedItem {
                                reason: UncheckedReason::BoardDrivenDirectionUnknown,
                                port: Some(req.port.clone()),
                                pin: Some(pin.clone()),
                                bank_id: bank_id_opt.clone(),
                                line: req.line,
                                message: format!(
                                    "pin `{pin}` (port `{}`) is driven by the board ({}), but port direction is unknown so output contention was not checked",
                                    req.port, res.reason
                                ),
                            });
                        }
                        Some(PinDirection::Inout) => {
                            report.unchecked.push(UncheckedItem {
                                reason: UncheckedReason::BoardDrivenInout,
                                port: Some(req.port.clone()),
                                pin: Some(pin.clone()),
                                bank_id: bank_id_opt.clone(),
                                line: req.line,
                                message: format!(
                                    "inout port `{}` on pin `{pin}`, which is driven by the board ({}), contends whenever the design drives it",
                                    req.port, res.reason
                                ),
                            });
                        }
                        Some(PinDirection::Input) => {}
                    }
                }

                match res.severity {
                    ReservedSeverity::Error => {
                        let diag = PreflightDiagnostic {
                            code: DiagnosticCode::HardReservedPin,
                            port: Some(req.port.clone()),
                            pin: Some(pin.clone()),
                            bank_id: bank_id_opt.clone(),
                            line: req.line,
                            message: format!(
                                "pin `{pin}` (port `{}`) is hard-reserved: {}",
                                req.port, res.reason
                            ),
                        };
                        if explicitly_allowed {
                            report.overridden.push(diag);
                        } else {
                            report.errors.push(diag);
                        }
                    }
                    ReservedSeverity::Warning => {
                        let diag = PreflightDiagnostic {
                            code: DiagnosticCode::SharedPeripheralPin,
                            port: Some(req.port.clone()),
                            pin: Some(pin.clone()),
                            bank_id: bank_id_opt.clone(),
                            line: req.line,
                            message: format!(
                                "pin `{pin}` (port `{}`) is connected to shared onboard peripheral: {}",
                                req.port, res.reason
                            ),
                        };
                        if explicitly_allowed || options.allow_shared_peripherals {
                            report.overridden.push(diag);
                        } else {
                            report.warnings.push(diag);
                        }
                    }
                }
            }

            // 3b. Bank mapping & I/O standard / VCCO compatibility check.
            let Some(bank) = bank_opt else {
                report.unchecked.push(UncheckedItem {
                    reason: UncheckedReason::UnmappedBank,
                    port: Some(req.port.clone()),
                    pin: Some(pin.clone()),
                    bank_id: None,
                    line: req.line,
                    message: format!(
                        "pin `{pin}` (port `{}`) has no bank mapping in board profile `{}`",
                        req.port,
                        board.meta().name
                    ),
                });
                continue;
            };

            let Some(raw_std) = req.io_standard.as_deref() else {
                report.unchecked.push(UncheckedItem {
                    reason: UncheckedReason::MissingIoStandard,
                    port: Some(req.port.clone()),
                    pin: Some(pin.clone()),
                    bank_id: Some(bank.bank_id.clone()),
                    line: req.line,
                    message: format!(
                        "port `{}` on pin `{pin}` (bank `{}`) specifies no I/O standard; VCCO compatibility not checked",
                        req.port, bank.bank_id
                    ),
                });
                continue;
            };

            let Some(spec) = lookup_io_standard(raw_std) else {
                report.unchecked.push(UncheckedItem {
                    reason: UncheckedReason::UnknownIoStandard,
                    port: Some(req.port.clone()),
                    pin: Some(pin.clone()),
                    bank_id: Some(bank.bank_id.clone()),
                    line: req.line,
                    message: format!(
                        "port `{}` on pin `{pin}` uses unrecognized I/O standard `{raw_std}`; VCCO compatibility not checked",
                        req.port
                    ),
                });
                continue;
            };

            bank_standard_usages
                .entry(bank.bank_id.clone())
                .or_default()
                .push(BankStandardUsage {
                    allowed_rails: spec.allowed_vcco_mv().into_iter().collect(),
                    port: req.port.clone(),
                    pin: pin.clone(),
                    standard: spec.name.to_owned(),
                });

            let Some(bank_vcco_mv) = bank.vcco_mv else {
                report.unchecked.push(UncheckedItem {
                    reason: UncheckedReason::UnknownBankVcco,
                    port: Some(req.port.clone()),
                    pin: Some(pin.clone()),
                    bank_id: Some(bank.bank_id.clone()),
                    line: req.line,
                    message: format!(
                        "bank `{}` has unknown VCCO voltage; `{}` on pin `{pin}` (port `{}`) was not checked against a board rail",
                        bank.bank_id, spec.name, req.port
                    ),
                });
                continue;
            };

            match spec.class {
                IoStandardClass::SingleEnded => {
                    if spec.vcco_mv != bank_vcco_mv {
                        let diag = PreflightDiagnostic {
                            code: DiagnosticCode::BankVccoMismatch,
                            port: Some(req.port.clone()),
                            pin: Some(pin.clone()),
                            bank_id: Some(bank.bank_id.clone()),
                            line: req.line,
                            message: format!(
                                "port `{}` on pin `{pin}` requests `{}` ({} mV), incompatible with bank `{}` VCCO ({} mV)",
                                req.port, spec.name, spec.vcco_mv, bank.bank_id, bank_vcco_mv
                            ),
                        };
                        if req.direction == Some(PinDirection::Input) && spec.vcco_mv < bank_vcco_mv
                        {
                            report.warnings.push(diag);
                        } else {
                            report.errors.push(diag);
                        }
                    }
                }
                IoStandardClass::EmulatedDifferential => {
                    if spec.vcco_mv == bank_vcco_mv {
                        // Exact nominal rail match.
                    } else if spec.advisory_vcco_mv == Some(bank_vcco_mv) {
                        report.warnings.push(PreflightDiagnostic {
                            code: DiagnosticCode::EmulatedDiffRailAdvisory,
                            port: Some(req.port.clone()),
                            pin: Some(pin.clone()),
                            bank_id: Some(bank.bank_id.clone()),
                            line: req.line,
                            message: format!(
                                "port `{}` on pin `{pin}` uses emulated differential `{}` (nominal {} mV) on bank `{}` ({} mV); verify external resistor network/receiver levels",
                                req.port, spec.name, spec.vcco_mv, bank.bank_id, bank_vcco_mv
                            ),
                        });
                    } else {
                        report.errors.push(PreflightDiagnostic {
                            code: DiagnosticCode::BankVccoMismatch,
                            port: Some(req.port.clone()),
                            pin: Some(pin.clone()),
                            bank_id: Some(bank.bank_id.clone()),
                            line: req.line,
                            message: format!(
                                "port `{}` on pin `{pin}` requests `{}` ({} mV), incompatible with bank `{}` VCCO ({} mV)",
                                req.port, spec.name, spec.vcco_mv, bank.bank_id, bank_vcco_mv
                            ),
                        });
                    }
                }
                IoStandardClass::TrueDifferential => {
                    if spec.vcco_mv != bank_vcco_mv {
                        report.errors.push(PreflightDiagnostic {
                            code: DiagnosticCode::BankVccoMismatch,
                            port: Some(req.port.clone()),
                            pin: Some(pin.clone()),
                            bank_id: Some(bank.bank_id.clone()),
                            line: req.line,
                            message: format!(
                                "port `{}` on pin `{pin}` requests true differential `{}` ({} mV), incompatible with bank `{}` VCCO ({} mV)",
                                req.port, spec.name, spec.vcco_mv, bank.bank_id, bank_vcco_mv
                            ),
                        });
                    }
                    report.unchecked.push(UncheckedItem {
                        reason: UncheckedReason::DifferentialCapabilityUnverified,
                        port: Some(req.port.clone()),
                        pin: Some(pin.clone()),
                        bank_id: Some(bank.bank_id.clone()),
                        line: req.line,
                        message: format!(
                            "true differential `{}` on pin `{pin}` (port `{}`): per-pin hardware differential pair capability is not modeled in board profile `{}`",
                            spec.name,
                            req.port,
                            board.meta().name
                        ),
                    });
                }
            }
        }
    }

    // 4. Cross-port bank VCCO consistency across all standards using allowed rail sets
    // (catches incompatible mixes like LVCMOS33 + LVDS25 even when `bank.vcco_mv` is `None`,
    // without falsely flagging LVCMOS33 + LVDS25E which share 3300 mV).
    for (bank_id, usages) in &bank_standard_usages {
        if usages.len() < 2 {
            continue;
        }
        let mut common_rails = usages[0].allowed_rails.clone();
        for usage in &usages[1..] {
            common_rails.retain(|mv| usage.allowed_rails.contains(mv));
        }
        if common_rails.is_empty() {
            let details: Vec<String> = usages
                .iter()
                .map(|u| {
                    let rails: Vec<String> =
                        u.allowed_rails.iter().map(|mv| format!("{mv}mV")).collect();
                    format!("{}@{}({}: {})", u.port, u.pin, u.standard, rails.join("/"))
                })
                .collect();
            report.errors.push(PreflightDiagnostic {
                code: DiagnosticCode::BankStandardConflict,
                port: None,
                pin: None,
                bank_id: Some(bank_id.clone()),
                line: None,
                message: format!(
                    "bank `{bank_id}` has I/O standards with no common VCCO rail: {}",
                    details.join(", ")
                ),
            });
        }
    }

    // 5. Flag unused explicit reserved-pin overrides so stale waivers don't silently linger.
    for pin in &allowed_pins {
        if !used_overrides.contains(pin) {
            report.warnings.push(PreflightDiagnostic {
                code: DiagnosticCode::UnusedOverride,
                port: None,
                pin: Some(pin.clone()),
                bank_id: board.bank_for_pin(pin).map(|b| b.bank_id.clone()),
                line: None,
                message: format!(
                    "reserved-pin override for pin `{pin}` was not matched by any reserved pin request"
                ),
            });
        }
    }

    report
}
