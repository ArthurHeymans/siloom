//! Built-in verified board profiles embedded into `siloom-board`.

use crate::profile::BoardProfile;

const TANG_NANO_9K_TOML: &str = include_str!("../profiles/tangnano9k.toml");
const MCH2022_TOML: &str = include_str!("../profiles/mch2022.toml");

impl BoardProfile {
    /// Built-in profile for the **Sipeed Tang Nano 9K** (`GW1NR-LV9QN88PC6/I5`, QN88P).
    pub fn tang_nano_9k() -> Self {
        Self::from_toml_str(TANG_NANO_9K_TOML)
            .expect("built-in tangnano9k.toml profile must be valid")
    }

    /// Built-in profile for the **MCH2022 Badge** (`iCE40UP5K-SG48`, SG48).
    pub fn mch2022() -> Self {
        Self::from_toml_str(MCH2022_TOML).expect("built-in mch2022.toml profile must be valid")
    }

    /// Look up a built-in board profile by name or common alias (case-insensitive).
    pub fn builtin(name: &str) -> Option<Self> {
        match name.trim().to_ascii_lowercase().as_str() {
            "tangnano9k" | "tang-nano-9k" | "tang_nano_9k" => Some(Self::tang_nano_9k()),
            "mch2022" | "mch2022-badge" | "mch2022_badge" => Some(Self::mch2022()),
            _ => None,
        }
    }

    /// Names of all built-in board profiles.
    pub fn builtin_names() -> &'static [&'static str] {
        &["tangnano9k", "mch2022"]
    }
}
