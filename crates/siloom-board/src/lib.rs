//! Board-aware electrical & PCB preflight checker for `siloom`.
//!
//! `siloom-board` validates pin assignments and electrical I/O standards against
//! physical board profiles (banks, VCCO rails, package pin inventories, and reserved
//! onboard circuits) *before* place-and-route runs.
//!
//! Crucially, the checker never silently implies something was verified: any unknown
//! bank voltage, unmapped bank, missing I/O standard, or unmodeled capability is
//! explicitly listed in [`PreflightReport::unchecked`].

pub mod builtin;
pub mod constraints;
pub mod preflight;
pub mod profile;
pub mod standards;

pub use constraints::{
    ParsedConstraints, PinDirection, PinRequest, ReaderDiagnostic, ReaderDiagnosticKind,
    parse_gowin_cst, parse_ice40_pcf,
};
pub use preflight::{
    DiagnosticCode, PreflightDiagnostic, PreflightOptions, PreflightReport, UncheckedItem,
    UncheckedReason, preflight_gowin_cst, preflight_ice40_pcf, preflight_parsed,
    preflight_requests,
};
pub use profile::{
    BoardMeta, BoardProfile, IoBank, PackageCoverage, PackagePins, PinClassification, ProfileError,
    ReservedPin, ReservedSeverity, SUPPORTED_SCHEMA_VERSION, canonical_pin,
};
pub use standards::{IoStandardClass, IoStandardSpec, lookup_io_standard};
