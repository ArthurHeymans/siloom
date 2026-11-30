//! Reproducible failure bundles, deterministic Yosys JSON design reduction,
//! and identifier anonymization for `siloom`.

pub mod anonymize;
pub mod bundle;
pub mod constraints;
pub mod digest;
pub mod error;
pub mod reduce;
pub mod signature;
pub mod yosys;

pub use anonymize::{AnonymizedInputs, RenameMap, anonymize_inputs};
pub use bundle::{
    BUNDLE_SCHEMA_VERSION, BundleManifest, BundleMeta, PinConstraints, PinFormat, ReproBundle,
    ReproInputs,
};
pub use digest::{Digest, fnv1a_u64};
pub use error::ReproError;
pub use reduce::{NetlistReducer, ReducerConfig, ReductionResult, ReductionStats};
pub use signature::{FailureSignature, SignatureMatchMode, normalize_message};
