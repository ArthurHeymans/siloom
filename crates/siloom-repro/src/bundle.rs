//! Self-contained local failure bundle (`ReproBundle`) with FNV-1a integrity verification.

use crate::anonymize::{RenameMap, anonymize_inputs};
use crate::digest::Digest;
use crate::error::ReproError;
use crate::reduce::ReductionStats;
use crate::signature::FailureSignature;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{ErrorKind, Read};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// Current on-disk bundle manifest schema version.
pub const BUNDLE_SCHEMA_VERSION: u32 = 1;

const MANIFEST_FILE: &str = "manifest.json";
const NETLIST_FILE: &str = "netlist.json";
const SDC_FILE: &str = "constraints.sdc";

/// Non-identifying configuration keys safe to retain when anonymizing a bundle manifest.
const SAFE_CONFIG_KEYS: &[&str] = &[
    "effort",
    "threads",
    "package",
    "opt",
    "verify_opt",
    "phys_remap",
    "auto_bufg",
    "i2c_as_gpio",
    "sspi_as_gpio",
    "ff_d_from_sel",
];

static STAGING_COUNTER: AtomicU64 = AtomicU64::new(0);

/// Pin constraint file format supported by `siloom`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PinFormat {
    /// Lattice iCE40 `.pcf` (`set_io ...`).
    Pcf,
    /// Gowin `.cst` (`IO_LOC ...;`, `IO_PORT ...;`, `CLOCK_LOC ...;`).
    Cst,
}

impl PinFormat {
    /// Fixed bundle-local filename for this pin constraint format.
    pub const fn filename(self) -> &'static str {
        match self {
            Self::Pcf => "pins.pcf",
            Self::Cst => "pins.cst",
        }
    }

    const fn other_filename(self) -> &'static str {
        match self {
            Self::Pcf => "pins.cst",
            Self::Cst => "pins.pcf",
        }
    }
}

/// Pin constraint text paired with its format.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PinConstraints {
    pub format: PinFormat,
    pub text: String,
}

/// Raw design inputs captured in a [`ReproBundle`] and manipulated by [`crate::NetlistReducer`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReproInputs {
    /// Raw Yosys JSON netlist text.
    pub netlist_json: String,
    /// Optional explicit top-module name (matches `Netlist::from_yosys_json(..., top)`).
    pub top: Option<String>,
    /// Optional pin constraint file (`.pcf` or `.cst`).
    pub pins: Option<PinConstraints>,
    /// Optional SDC timing constraints (`.sdc`).
    pub sdc: Option<String>,
}

/// Caller-supplied run metadata used to construct a [`ReproBundle`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BundleMeta {
    pub tool_version: String,
    pub args: Vec<String>,
    pub config: BTreeMap<String, String>,
    pub seed: u64,
    pub family: String,
    pub part: String,
    pub db_digest: Digest,
    pub signature: FailureSignature,
}

/// Structured manifest written to `manifest.json` inside a bundle directory.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BundleManifest {
    pub schema_version: u32,
    pub tool_version: String,
    pub args: Vec<String>,
    pub config: BTreeMap<String, String>,
    pub seed: u64,
    pub family: String,
    pub part: String,
    pub top: Option<String>,
    pub db_digest: Digest,
    pub netlist_digest: Digest,
    pub pins_format: Option<PinFormat>,
    pub pins_digest: Option<Digest>,
    pub sdc_digest: Option<Digest>,
    pub signature: FailureSignature,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reduction: Option<ReductionStats>,
}

/// Self-contained local failure reproducer bundle.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReproBundle {
    pub manifest: BundleManifest,
    pub inputs: ReproInputs,
}

enum MemberPresence {
    Missing,
    RegularFile(fs::Metadata),
    NonRegular,
}

fn inspect_member(path: &Path) -> Result<MemberPresence, ReproError> {
    match fs::symlink_metadata(path) {
        Ok(meta) => {
            if meta.file_type().is_file() {
                Ok(MemberPresence::RegularFile(meta))
            } else {
                Ok(MemberPresence::NonRegular)
            }
        }
        Err(err) if err.kind() == ErrorKind::NotFound => Ok(MemberPresence::Missing),
        Err(err) => Err(ReproError::Io(err)),
    }
}

fn open_regular_nofollow(path: &Path) -> std::io::Result<File> {
    let mut opts = OpenOptions::new();
    opts.read(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        opts.custom_flags(libc::O_NONBLOCK | libc::O_NOFOLLOW);
    }
    opts.open(path)
}

fn is_eloop(err: &std::io::Error) -> bool {
    #[cfg(unix)]
    {
        err.raw_os_error() == Some(libc::ELOOP)
    }
    #[cfg(not(unix))]
    {
        let _ = err;
        false
    }
}

fn read_regular_member(dir: &Path, name: &str) -> Result<String, ReproError> {
    let path = dir.join(name);
    let pre_meta = match inspect_member(&path)? {
        MemberPresence::RegularFile(meta) => meta,
        MemberPresence::Missing => {
            return Err(ReproError::InvalidBundle(format!(
                "missing required bundle member `{name}`"
            )));
        }
        MemberPresence::NonRegular => {
            return Err(ReproError::InvalidBundle(format!(
                "bundle member `{name}` must be a regular file (symlinks and directories are rejected)"
            )));
        }
    };

    let mut file = open_regular_nofollow(&path).map_err(|err| {
        if is_eloop(&err) {
            ReproError::InvalidBundle(format!(
                "bundle member `{name}` is a symlink (refusing to follow)"
            ))
        } else {
            ReproError::Io(err)
        }
    })?;
    let opened_meta = file.metadata()?;
    if !opened_meta.file_type().is_file() {
        return Err(ReproError::InvalidBundle(format!(
            "bundle member `{name}` changed to a non-regular file during open"
        )));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if pre_meta.dev() != opened_meta.dev() || pre_meta.ino() != opened_meta.ino() {
            return Err(ReproError::InvalidBundle(format!(
                "bundle member `{name}` was replaced concurrently during open"
            )));
        }
    }
    #[cfg(not(unix))]
    let _ = pre_meta;

    let mut text = String::new();
    file.read_to_string(&mut text)?;
    Ok(text)
}

fn ensure_member_absent(dir: &Path, name: &str) -> Result<(), ReproError> {
    match inspect_member(&dir.join(name))? {
        MemberPresence::Missing => Ok(()),
        MemberPresence::RegularFile(_) | MemberPresence::NonRegular => {
            Err(ReproError::InvalidBundle(format!(
                "unexpected or contradictory bundle member `{name}` present"
            )))
        }
    }
}

fn make_staging_dir(target: &Path) -> Result<PathBuf, ReproError> {
    let parent = match target.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    fs::create_dir_all(parent)?;
    let pid = std::process::id();
    for _ in 0..64 {
        let seq = STAGING_COUNTER.fetch_add(1, Ordering::Relaxed);
        let candidate = parent.join(format!(".siloom-repro-staging-{pid}-{seq}"));
        match fs::create_dir(&candidate) {
            Ok(()) => return Ok(candidate),
            Err(err) if err.kind() == ErrorKind::AlreadyExists => continue,
            Err(err) => return Err(ReproError::Io(err)),
        }
    }
    Err(ReproError::InvalidBundle(
        "failed to allocate unique staging directory".to_owned(),
    ))
}

impl ReproBundle {
    /// Capture raw inputs and metadata into an in-memory bundle, computing FNV-1a digests.
    pub fn capture(meta: BundleMeta, inputs: ReproInputs) -> Self {
        let netlist_digest = Digest::of_str(&inputs.netlist_json);
        let (pins_format, pins_digest) = match &inputs.pins {
            Some(p) => (Some(p.format), Some(Digest::of_str(&p.text))),
            None => (None, None),
        };
        let sdc_digest = inputs.sdc.as_deref().map(Digest::of_str);
        let manifest = BundleManifest {
            schema_version: BUNDLE_SCHEMA_VERSION,
            tool_version: meta.tool_version,
            args: meta.args,
            config: meta.config,
            seed: meta.seed,
            family: meta.family,
            part: meta.part,
            top: inputs.top.clone(),
            db_digest: meta.db_digest,
            netlist_digest,
            pins_format,
            pins_digest,
            sdc_digest,
            signature: meta.signature,
            reduction: None,
        };
        Self { manifest, inputs }
    }

    /// Replace the bundle's inputs (for example after reduction) and refresh digests.
    pub fn with_updated_inputs(
        mut self,
        inputs: ReproInputs,
        reduction: Option<ReductionStats>,
    ) -> Self {
        self.manifest.top = inputs.top.clone();
        self.manifest.netlist_digest = Digest::of_str(&inputs.netlist_json);
        let (pins_format, pins_digest) = match &inputs.pins {
            Some(p) => (Some(p.format), Some(Digest::of_str(&p.text))),
            None => (None, None),
        };
        self.manifest.pins_format = pins_format;
        self.manifest.pins_digest = pins_digest;
        self.manifest.sdc_digest = inputs.sdc.as_deref().map(Digest::of_str);
        self.manifest.reduction = reduction;
        self.inputs = inputs;
        self
    }

    /// Produce an anonymized copy of the bundle:
    /// - anonymizes design identifiers across netlist and constraints (fail-closed),
    /// - refreshes content digests,
    /// - clears raw CLI `args` and retains only allowlisted non-identifying `config` keys,
    /// - redacts the signature message to its `kind` only (callers that need a specific
    ///   sanitized message pattern should set it explicitly afterwards).
    pub fn anonymize(&self) -> Result<(Self, RenameMap), ReproError> {
        let anon = anonymize_inputs(&self.inputs)?;
        let mut out = self
            .clone()
            .with_updated_inputs(anon.inputs, self.manifest.reduction.clone());
        out.manifest.args.clear();
        out.manifest
            .config
            .retain(|k, _| SAFE_CONFIG_KEYS.contains(&k.as_str()));
        out.manifest.signature = FailureSignature::glob(out.manifest.signature.kind.clone(), "*");
        Ok((out, anon.rename_map))
    }

    /// Verify that all in-memory inputs match the digests and format recorded in the manifest.
    pub fn verify_integrity(&self) -> Result<(), ReproError> {
        if self.manifest.schema_version != BUNDLE_SCHEMA_VERSION {
            return Err(ReproError::UnsupportedSchemaVersion {
                found: self.manifest.schema_version,
                expected: BUNDLE_SCHEMA_VERSION,
            });
        }
        if self.manifest.top != self.inputs.top {
            return Err(ReproError::InvalidBundle(format!(
                "manifest top `{:?}` does not match inputs top `{:?}`",
                self.manifest.top, self.inputs.top
            )));
        }

        let found_netlist = Digest::of_str(&self.inputs.netlist_json);
        if found_netlist != self.manifest.netlist_digest {
            return Err(ReproError::DigestMismatch {
                file: NETLIST_FILE.to_owned(),
                expected: self.manifest.netlist_digest,
                found: found_netlist,
            });
        }

        match (
            self.manifest.pins_format,
            self.manifest.pins_digest,
            &self.inputs.pins,
        ) {
            (None, None, None) => {}
            (Some(fmt), Some(expected), Some(pins)) => {
                if pins.format != fmt {
                    return Err(ReproError::InvalidBundle(format!(
                        "manifest pins format `{fmt:?}` does not match inputs `{:?}`",
                        pins.format
                    )));
                }
                let found = Digest::of_str(&pins.text);
                if found != expected {
                    return Err(ReproError::DigestMismatch {
                        file: fmt.filename().to_owned(),
                        expected,
                        found,
                    });
                }
            }
            _ => {
                return Err(ReproError::InvalidBundle(
                    "contradictory pin constraint presence in manifest vs inputs".to_owned(),
                ));
            }
        }

        match (self.manifest.sdc_digest, &self.inputs.sdc) {
            (None, None) => {}
            (Some(expected), Some(sdc)) => {
                let found = Digest::of_str(sdc);
                if found != expected {
                    return Err(ReproError::DigestMismatch {
                        file: SDC_FILE.to_owned(),
                        expected,
                        found,
                    });
                }
            }
            _ => {
                return Err(ReproError::InvalidBundle(
                    "contradictory SDC constraint presence in manifest vs inputs".to_owned(),
                ));
            }
        }

        Ok(())
    }

    /// Verify that a local device database blob matches the bundle's recorded `db_digest`.
    pub fn verify_db_bytes(&self, db_bytes: &[u8]) -> Result<(), ReproError> {
        let found = Digest::of_bytes(db_bytes);
        if found != self.manifest.db_digest {
            return Err(ReproError::DigestMismatch {
                file: "device_db".to_owned(),
                expected: self.manifest.db_digest,
                found,
            });
        }
        Ok(())
    }

    /// Stage the complete bundle in a unique sibling directory and publish it to `dir` via
    /// `fs::rename`.
    ///
    /// Rejects an already-existing `dir` (`ReproError::DestinationExists`) before staging so
    /// existing non-empty bundles are never overwritten in place and readers never observe
    /// partially written files. (On POSIX, `fs::rename` will also refuse to overwrite a
    /// non-empty directory created concurrently; an externally created empty directory cannot
    /// be excluded without OS-specific `renameat2(RENAME_NOREPLACE)`.)
    pub fn save(&self, dir: &Path) -> Result<(), ReproError> {
        self.verify_integrity()?;
        match fs::symlink_metadata(dir) {
            Ok(_) => return Err(ReproError::DestinationExists(dir.to_path_buf())),
            Err(err) if err.kind() == ErrorKind::NotFound => {}
            Err(err) => return Err(ReproError::Io(err)),
        }

        let staging = make_staging_dir(dir)?;
        let write_result = (|| -> Result<(), ReproError> {
            fs::write(staging.join(NETLIST_FILE), &self.inputs.netlist_json)?;
            if let Some(pins) = &self.inputs.pins {
                fs::write(staging.join(pins.format.filename()), &pins.text)?;
            }
            if let Some(sdc) = &self.inputs.sdc {
                fs::write(staging.join(SDC_FILE), sdc)?;
            }
            let mut manifest_json = serde_json::to_string_pretty(&self.manifest)?;
            manifest_json.push('\n');
            fs::write(staging.join(MANIFEST_FILE), manifest_json)?;
            fs::rename(&staging, dir)?;
            Ok(())
        })();

        if write_result.is_err() {
            let _ = fs::remove_dir_all(&staging);
        }
        write_result
    }

    /// Load a bundle from a local directory, verifying regular-file identity (rejecting
    /// symlinks and concurrent swaps on Unix) and all member FNV-1a digests.
    pub fn load(dir: &Path) -> Result<Self, ReproError> {
        let dir_meta = fs::symlink_metadata(dir)?;
        if !dir_meta.file_type().is_dir() {
            return Err(ReproError::InvalidBundle(format!(
                "bundle path `{}` is not a regular directory",
                dir.display()
            )));
        }

        let manifest_text = read_regular_member(dir, MANIFEST_FILE)?;
        let manifest: BundleManifest = serde_json::from_str(&manifest_text)?;
        if manifest.schema_version != BUNDLE_SCHEMA_VERSION {
            return Err(ReproError::UnsupportedSchemaVersion {
                found: manifest.schema_version,
                expected: BUNDLE_SCHEMA_VERSION,
            });
        }
        if manifest.pins_format.is_some() != manifest.pins_digest.is_some() {
            return Err(ReproError::InvalidBundle(
                "manifest must specify both pins_format and pins_digest or neither".to_owned(),
            ));
        }

        let netlist_json = read_regular_member(dir, NETLIST_FILE)?;

        let pins = match manifest.pins_format {
            Some(fmt) => {
                ensure_member_absent(dir, fmt.other_filename())?;
                let text = read_regular_member(dir, fmt.filename())?;
                Some(PinConstraints { format: fmt, text })
            }
            None => {
                ensure_member_absent(dir, PinFormat::Pcf.filename())?;
                ensure_member_absent(dir, PinFormat::Cst.filename())?;
                None
            }
        };

        let sdc = match manifest.sdc_digest {
            Some(_) => Some(read_regular_member(dir, SDC_FILE)?),
            None => {
                ensure_member_absent(dir, SDC_FILE)?;
                None
            }
        };

        let bundle = Self {
            inputs: ReproInputs {
                netlist_json,
                top: manifest.top.clone(),
                pins,
                sdc,
            },
            manifest,
        };
        bundle.verify_integrity()?;
        Ok(bundle)
    }
}
