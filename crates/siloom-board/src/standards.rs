//! Electrical I/O standard specifications and bank VCCO compatibility rules.

/// Electrical signaling class of an I/O standard.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoStandardClass {
    /// Single-ended standard requiring bank VCCO == nominal `vcco_mv`.
    SingleEnded,
    /// Emulated differential standard (e.g. `LVDS25E`, `LVCMOS33D`).
    EmulatedDifferential,
    /// True differential standard (e.g. `LVDS25`, `MIPI`) requiring hardware diff pairs.
    TrueDifferential,
}

/// Electrical specification for a known I/O standard.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoStandardSpec {
    pub name: &'static str,
    pub vcco_mv: u32,
    pub class: IoStandardClass,
    /// Optional alternate bank VCCO (in mV) tolerated with an advisory warning
    /// (e.g. `LVDS25E` on a 3300 mV bank as used for Tang Nano 9K HDMI).
    pub advisory_vcco_mv: Option<u32>,
}

impl IoStandardSpec {
    /// Set of bank VCCO voltages (in mV) permitted by this standard (nominal plus any
    /// advisory rail). Used for cross-port bank rail compatibility checks.
    pub fn allowed_vcco_mv(&self) -> Vec<u32> {
        let mut rails = vec![self.vcco_mv];
        if let Some(adv) = self.advisory_vcco_mv
            && adv != self.vcco_mv
        {
            rails.push(adv);
        }
        rails
    }
}

const KNOWN_STANDARDS: &[IoStandardSpec] = &[
    // 3.3 V single-ended
    IoStandardSpec {
        name: "LVCMOS33",
        vcco_mv: 3300,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "LVTTL33",
        vcco_mv: 3300,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "PCI33",
        vcco_mv: 3300,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    // 2.5 V single-ended
    IoStandardSpec {
        name: "LVCMOS25",
        vcco_mv: 2500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL25_I",
        vcco_mv: 2500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL25_II",
        vcco_mv: 2500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL25_I",
        vcco_mv: 2500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    // 1.8 V single-ended
    IoStandardSpec {
        name: "LVCMOS18",
        vcco_mv: 1800,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL18_I",
        vcco_mv: 1800,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL18_II",
        vcco_mv: 1800,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL18_I",
        vcco_mv: 1800,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL18_II",
        vcco_mv: 1800,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    // 1.5 V single-ended
    IoStandardSpec {
        name: "LVCMOS15",
        vcco_mv: 1500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL15",
        vcco_mv: 1500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL15_I",
        vcco_mv: 1500,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    // 1.2 V single-ended
    IoStandardSpec {
        name: "LVCMOS12",
        vcco_mv: 1200,
        class: IoStandardClass::SingleEnded,
        advisory_vcco_mv: None,
    },
    // Emulated differential
    IoStandardSpec {
        name: "LVCMOS33D",
        vcco_mv: 3300,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "LVCMOS25D",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "LVCMOS18D",
        vcco_mv: 1800,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "LVCMOS15D",
        vcco_mv: 1500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "LVCMOS12D",
        vcco_mv: 1200,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "LVDS25E",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: Some(3300),
    },
    IoStandardSpec {
        name: "BLVDS25E",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: Some(3300),
    },
    IoStandardSpec {
        name: "MLVDS25E",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: Some(3300),
    },
    IoStandardSpec {
        name: "RSDS25E",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: Some(3300),
    },
    IoStandardSpec {
        name: "LVPECL33E",
        vcco_mv: 3300,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL25D_I",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL25D_II",
        vcco_mv: 2500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL18D_I",
        vcco_mv: 1800,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL18D_II",
        vcco_mv: 1800,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "SSTL15D",
        vcco_mv: 1500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL18D_I",
        vcco_mv: 1800,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL18D_II",
        vcco_mv: 1800,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "HSTL15D_I",
        vcco_mv: 1500,
        class: IoStandardClass::EmulatedDifferential,
        advisory_vcco_mv: None,
    },
    // True differential
    IoStandardSpec {
        name: "LVDS25",
        vcco_mv: 2500,
        class: IoStandardClass::TrueDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "RSDS",
        vcco_mv: 2500,
        class: IoStandardClass::TrueDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "MINILVDS",
        vcco_mv: 2500,
        class: IoStandardClass::TrueDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "PPDS",
        vcco_mv: 2500,
        class: IoStandardClass::TrueDifferential,
        advisory_vcco_mv: None,
    },
    IoStandardSpec {
        name: "MIPI",
        vcco_mv: 1200,
        class: IoStandardClass::TrueDifferential,
        advisory_vcco_mv: None,
    },
];

/// Look up an I/O standard specification by name (ASCII case-insensitive).
pub fn lookup_io_standard(raw: &str) -> Option<IoStandardSpec> {
    let norm = raw.trim().to_ascii_uppercase();
    KNOWN_STANDARDS.iter().copied().find(|s| s.name == norm)
}
