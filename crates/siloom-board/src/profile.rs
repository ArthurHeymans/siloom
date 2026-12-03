//! Board profile schema, TOML loader, and structural validation.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;
use thiserror::Error;

/// Current supported board profile schema version.
pub const SUPPORTED_SCHEMA_VERSION: u32 = 1;

/// Normalize a physical pin identifier for canonical lookup (trimmed, ASCII uppercase).
pub fn canonical_pin(pin: &str) -> String {
    pin.trim().to_ascii_uppercase()
}

/// Errors returned when loading or validating a [`BoardProfile`].
#[derive(Debug, Error)]
pub enum ProfileError {
    #[error("failed to read board profile `{path}`: {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to parse board profile TOML: {0}")]
    Toml(#[from] toml::de::Error),
    #[error("unsupported board profile schema_version {0} (expected {SUPPORTED_SCHEMA_VERSION})")]
    UnsupportedSchema(u32),
    #[error("board profile validation failed: {0}")]
    Invalid(String),
    #[error("unknown board profile `{0}` (built-ins: {builtins:?}, or pass a .toml file path)", builtins = BoardProfile::builtin_names())]
    Unknown(String),
}

/// Metadata identifying the physical board and FPGA device.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardMeta {
    pub name: String,
    pub revision: String,
    pub part: String,
    pub package: String,
    pub family: String,
    #[serde(default)]
    pub package_aliases: Vec<String>,
}

/// Whether `[package]` lists every pin on the physical package or only a verified subset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PackageCoverage {
    /// `io_pins` and `non_io_pins` cover the complete package; any unlisted pin is an error.
    #[default]
    Complete,
    /// Only a subset of package pins is listed; unlisted pins are reported as unchecked.
    Partial,
}

/// Package-level pin inventory separating user-assignable I/O pins from non-I/O pins.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PackagePins {
    #[serde(default)]
    pub coverage: PackageCoverage,
    #[serde(default)]
    pub io_pins: Vec<String>,
    #[serde(default)]
    pub non_io_pins: Vec<String>,
}

/// An FPGA I/O bank with its board-level supply voltage and member pins.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IoBank {
    pub bank_id: String,
    /// Known supply voltage in millivolts, or `None` if jumper-selectable / unknown.
    #[serde(default)]
    pub vcco_mv: Option<u32>,
    #[serde(default)]
    pub pins: Vec<String>,
    #[serde(default)]
    pub notes: String,
}

/// Severity of a reserved or special-function board pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReservedSeverity {
    /// Hard-reserved pin (e.g. JTAG, `RECONFIG_N`, boot-mode straps): error unless overridden.
    Error,
    /// Shared onboard peripheral (e.g. LED, button, UART, SPI flash): warning unless opted in.
    Warning,
}

/// A pin wired to a special or shared onboard circuit.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReservedPin {
    pub pin: String,
    pub reason: String,
    pub severity: ReservedSeverity,
    /// True if an external device on the board actively drives this pin into the FPGA
    /// (e.g. crystal oscillator, UART RX, SPI master CLK/MOSI). Driving an FPGA output
    /// onto a board-driven pin causes electrical contention.
    #[serde(default)]
    pub board_drives: bool,
}

/// Result of looking up a physical pin in a [`BoardProfile`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinClassification<'a> {
    /// Valid user-assignable I/O pin, with its bank if bank-mapped.
    Io { bank: Option<&'a IoBank> },
    /// Physical package pin that is not user I/O (power, ground, `CDONE`, `CRESET_B`, etc.).
    NonIo,
    /// Pin is not present in the profile's package inventory.
    NotInPackage,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawBoardProfile {
    #[serde(default = "default_schema_version")]
    schema_version: u32,
    board: BoardMeta,
    #[serde(default)]
    package: PackagePins,
    #[serde(default)]
    banks: Vec<IoBank>,
    #[serde(default)]
    reserved: Vec<ReservedPin>,
}

fn default_schema_version() -> u32 {
    SUPPORTED_SCHEMA_VERSION
}

/// Validated board profile with deterministic lookup indices.
///
/// Fields are encapsulated behind read-only accessors so the internal pin-to-bank
/// and pin-to-reservation indices can never drift out of sync with `package`, `banks`,
/// or `reserved`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct BoardProfile {
    schema_version: u32,
    board: BoardMeta,
    package: PackagePins,
    banks: Vec<IoBank>,
    reserved: Vec<ReservedPin>,
    #[serde(skip)]
    io_pin_set: BTreeSet<String>,
    #[serde(skip)]
    non_io_pin_set: BTreeSet<String>,
    #[serde(skip)]
    pin_to_bank_idx: BTreeMap<String, usize>,
    #[serde(skip)]
    pin_to_reserved_idx: BTreeMap<String, usize>,
}

impl BoardProfile {
    /// Parse and validate a board profile from a TOML string.
    pub fn from_toml_str(src: &str) -> Result<Self, ProfileError> {
        let raw: RawBoardProfile = toml::from_str(src)?;
        Self::build(
            raw.schema_version,
            raw.board,
            raw.package,
            raw.banks,
            raw.reserved,
        )
    }

    /// Read, parse, and validate a board profile from a TOML file on disk.
    pub fn from_toml_file(path: impl AsRef<Path>) -> Result<Self, ProfileError> {
        let path_ref = path.as_ref();
        let src = fs::read_to_string(path_ref).map_err(|source| ProfileError::Io {
            path: path_ref.display().to_string(),
            source,
        })?;
        Self::from_toml_str(&src)
    }

    /// Construct and validate a [`BoardProfile`] from structured components.
    pub fn build(
        schema_version: u32,
        board: BoardMeta,
        package: PackagePins,
        banks: Vec<IoBank>,
        reserved: Vec<ReservedPin>,
    ) -> Result<Self, ProfileError> {
        if schema_version != SUPPORTED_SCHEMA_VERSION {
            return Err(ProfileError::UnsupportedSchema(schema_version));
        }
        if board.name.trim().is_empty() {
            return Err(ProfileError::Invalid("board.name must not be empty".into()));
        }

        let mut io_pin_set = BTreeSet::new();
        for raw_pin in &package.io_pins {
            let pin = canonical_pin(raw_pin);
            if pin.is_empty() {
                return Err(ProfileError::Invalid(
                    "empty pin identifier in package.io_pins".into(),
                ));
            }
            if !io_pin_set.insert(pin.clone()) {
                return Err(ProfileError::Invalid(format!(
                    "duplicate pin `{pin}` in package.io_pins"
                )));
            }
        }

        let mut non_io_pin_set = BTreeSet::new();
        for raw_pin in &package.non_io_pins {
            let pin = canonical_pin(raw_pin);
            if pin.is_empty() {
                return Err(ProfileError::Invalid(
                    "empty pin identifier in package.non_io_pins".into(),
                ));
            }
            if !non_io_pin_set.insert(pin.clone()) {
                return Err(ProfileError::Invalid(format!(
                    "duplicate pin `{pin}` in package.non_io_pins"
                )));
            }
            if io_pin_set.contains(&pin) {
                return Err(ProfileError::Invalid(format!(
                    "pin `{pin}` appears in both package.io_pins and package.non_io_pins"
                )));
            }
        }

        // If the profile omitted `[package].io_pins` entirely in a partial profile,
        // treat bank pins as known I/O pins only when package.io_pins is empty AND coverage is Partial.
        // When coverage is Complete, `[package].io_pins` is the authoritative inventory.
        let mut seen_banks = BTreeSet::new();
        let mut pin_to_bank_idx: BTreeMap<String, usize> = BTreeMap::new();
        for (bank_idx, bank) in banks.iter().enumerate() {
            let bid = bank.bank_id.trim();
            if bid.is_empty() {
                return Err(ProfileError::Invalid("bank_id must not be empty".into()));
            }
            if !seen_banks.insert(bid.to_owned()) {
                return Err(ProfileError::Invalid(format!("duplicate bank_id `{bid}`")));
            }
            for raw_pin in &bank.pins {
                let pin = canonical_pin(raw_pin);
                if pin.is_empty() {
                    return Err(ProfileError::Invalid(format!(
                        "empty pin identifier in bank `{bid}`"
                    )));
                }
                if non_io_pin_set.contains(&pin) {
                    return Err(ProfileError::Invalid(format!(
                        "bank `{bid}` lists non-I/O pin `{pin}`"
                    )));
                }
                if package.coverage == PackageCoverage::Complete && !io_pin_set.contains(&pin) {
                    return Err(ProfileError::Invalid(format!(
                        "bank `{bid}` lists pin `{pin}` which is not in package.io_pins"
                    )));
                }
                if let Some(&prev_idx) = pin_to_bank_idx.get(&pin) {
                    return Err(ProfileError::Invalid(format!(
                        "pin `{pin}` assigned to multiple banks (`{}` and `{bid}`)",
                        banks[prev_idx].bank_id
                    )));
                }
                pin_to_bank_idx.insert(pin.clone(), bank_idx);
                if package.coverage == PackageCoverage::Partial {
                    io_pin_set.insert(pin);
                }
            }
        }

        let mut pin_to_reserved_idx = BTreeMap::new();
        for (res_idx, entry) in reserved.iter().enumerate() {
            let pin = canonical_pin(&entry.pin);
            if pin.is_empty() {
                return Err(ProfileError::Invalid(
                    "empty pin identifier in reserved list".into(),
                ));
            }
            if pin_to_reserved_idx.insert(pin.clone(), res_idx).is_some() {
                return Err(ProfileError::Invalid(format!(
                    "duplicate reserved entry for pin `{pin}`"
                )));
            }
            if package.coverage == PackageCoverage::Complete
                && !io_pin_set.contains(&pin)
                && !non_io_pin_set.contains(&pin)
            {
                return Err(ProfileError::Invalid(format!(
                    "reserved pin `{pin}` is not present in package inventory"
                )));
            }
        }

        Ok(Self {
            schema_version,
            board,
            package,
            banks,
            reserved,
            io_pin_set,
            non_io_pin_set,
            pin_to_bank_idx,
            pin_to_reserved_idx,
        })
    }

    /// Schema version of this board profile.
    pub fn schema_version(&self) -> u32 {
        self.schema_version
    }

    /// Board and device metadata.
    pub fn meta(&self) -> &BoardMeta {
        &self.board
    }

    /// Package-level pin inventory.
    pub fn package(&self) -> &PackagePins {
        &self.package
    }

    /// I/O banks defined by this board profile.
    pub fn banks(&self) -> &[IoBank] {
        &self.banks
    }

    /// Reserved and shared-peripheral pins defined by this board profile.
    pub fn reserved(&self) -> &[ReservedPin] {
        &self.reserved
    }

    /// Classify a physical pin in this board's package and bank map.
    pub fn classify_pin(&self, pin: &str) -> PinClassification<'_> {
        let canon = canonical_pin(pin);
        if self.non_io_pin_set.contains(&canon) {
            return PinClassification::NonIo;
        }
        if self.io_pin_set.contains(&canon) {
            let bank = self
                .pin_to_bank_idx
                .get(&canon)
                .map(|&idx| &self.banks[idx]);
            return PinClassification::Io { bank };
        }
        PinClassification::NotInPackage
    }

    /// Look up the [`IoBank`] owning `pin`, if mapped.
    pub fn bank_for_pin(&self, pin: &str) -> Option<&IoBank> {
        let canon = canonical_pin(pin);
        self.pin_to_bank_idx
            .get(&canon)
            .map(|&idx| &self.banks[idx])
    }

    /// Look up a [`ReservedPin`] entry for `pin`, if any.
    pub fn reserved_for_pin(&self, pin: &str) -> Option<&ReservedPin> {
        let canon = canonical_pin(pin);
        self.pin_to_reserved_idx
            .get(&canon)
            .map(|&idx| &self.reserved[idx])
    }

    /// Total number of known user I/O pins in this profile.
    pub fn io_pin_count(&self) -> usize {
        self.io_pin_set.len()
    }

    /// Total number of known non-I/O pins in this profile.
    pub fn non_io_pin_count(&self) -> usize {
        self.non_io_pin_set.len()
    }
}
