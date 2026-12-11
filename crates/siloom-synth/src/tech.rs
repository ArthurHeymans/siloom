//! Data-driven technology library descriptors for architecture-agnostic
//! synthesis, physical pin swapping, and combinational equivalence checking.
//!
//! Architecture crates (e.g. `siloom-arch-ice40`, `siloom-arch-gowin`) supply
//! their own [`TechLibrary`] describing LUT, flip-flop, and combinational
//! primitive schemas so `siloom-synth` stays completely free of device names.

/// Schema for a K-input LUT primitive (`1 <= arity <= 6`, pins `I0..I{arity-1}`).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct LutSpec {
    /// Cell kind name (e.g. `"LUT4"` or `"LUT6"`).
    pub kind: &'static str,
    /// Number of inputs (`1..=6`).
    pub arity: usize,
    /// Output port name (e.g. `"F"` or `"O"`).
    pub output_port: &'static str,
    /// Parameter storing the LSB-first truth table (e.g. `"INIT"`).
    pub init_param: &'static str,
    /// Logical family tag used to pick the matching output LUT when remapping
    /// (e.g. shrink a 2-input cut to `LUT2` in the same family, or keep a
    /// fixed-arity 4-input LUT if that family only defines `arity == 4`).
    pub family: &'static str,
}

/// Schema for a family of flip-flop primitives acting as sequential boundaries.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlopSchema {
    /// Prefix of the cell kind (e.g. `"DFF"`).
    pub kind_prefix: &'static str,
    /// Allowed suffixes after `kind_prefix` (and optional leading `'N'` when
    /// `allow_neg_prefix` is true).
    pub suffixes: &'static [&'static str],
    /// Whether an optional `'N'` (falling-edge) precedes the suffix.
    pub allow_neg_prefix: bool,
    /// Required clock input port name (e.g. `"CLK"`).
    pub clk_port: &'static str,
}

/// Schema for a fixed combinational primitive (buffers, constants, carry cells).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CombCellSpec {
    pub kind: &'static str,
    pub inputs: &'static [&'static str],
    pub output: &'static str,
    pub table: u64,
}

/// Architecture-supplied carry-chain timing model for pre-PnR structural arrival
/// estimation during AIG technology mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CarryChainTiming {
    pub cell_kind: &'static str,
    pub cin_port: &'static str,
    pub cout_port: &'static str,
    pub sum_port: &'static str,
    pub data_to_cout_ps: i32,
    pub cin_to_cout_ps: i32,
    pub data_to_sum_ps: i32,
    pub cin_to_sum_ps: i32,
}

/// Hard wide-mux primitives of a fabric (e.g. Gowin `MUX2_LUT5..8`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HardMuxes {
    /// 5-input mux kind driven by two 4-LUTs (`I0`, `I1`) and a select pin
    /// (`S0`) with output `O`; the only kind the mapper emits.
    pub mux5: &'static str,
    /// Wider hard-mux kinds (e.g. `MUX2_LUT6..8`), never emitted.
    pub wider: &'static [&'static str],
}

/// Whether a fabric has hard wide muxes and whether mapping may emit them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WideMux {
    Absent,
    /// Existing hard muxes keep their LUT data leaves, but the mapper stays
    /// at K=4 (e.g. the flow's K=4 pass).
    Protected(HardMuxes),
    /// The mapper also enumerates K=5 cuts and emits [`HardMuxes::mux5`].
    Enabled(HardMuxes),
}

impl WideMux {
    /// Same muxes, recognized but never emitted.
    pub fn protect_only(self) -> Self {
        match self {
            Self::Enabled(muxes) => Self::Protected(muxes),
            other => other,
        }
    }

    /// The kind the mapper may emit for 5-input cuts.
    pub fn emitted_mux5(self) -> Option<&'static str> {
        match self {
            Self::Enabled(muxes) => Some(muxes.mux5),
            Self::Absent | Self::Protected(_) => None,
        }
    }

    /// Whether `kind` is a hard mux (`mux5` or a `wider` kind). `lut_pack`
    /// and the mapper keep the LUTs on its `I0`/`I1` data pins in place.
    pub fn is_hard_mux(self, kind: &str) -> bool {
        match self {
            Self::Absent => false,
            Self::Protected(muxes) | Self::Enabled(muxes) => {
                muxes.mux5 == kind || muxes.wider.contains(&kind)
            }
        }
    }
}

/// Hardware power-up initial state of generic flip-flops (`DFF*`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DffPowerUp {
    /// Every flip-flop powers up at `0` regardless of `SET`/`PRESET` kind (e.g. iCE40).
    #[default]
    AlwaysZero,
    /// `DFFS`/`DFFSE`/`DFFP`/`DFFPE` power up at `1`; all others power up at `0` (e.g. Gowin).
    MatchesResetValue,
}

/// How unpaired flip-flop `D` pins can be routed on the target fabric.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FfDRouting {
    /// Whether unpaired flip-flops can route `D` directly from general routing
    /// without a passthrough LUT. When `false`, bypassing a D-LUT into a
    /// non-pairable driver would re-spawn a passthrough LUT during packing.
    pub direct_from_routing: bool,
    /// Non-LUT `(cell_kind, output_port)` drivers that can pair directly with a
    /// flip-flop's `D` input in the same slice without a passthrough LUT.
    pub pairable_drivers: Vec<(&'static str, &'static str)>,
}

impl FfDRouting {
    /// Whether `(kind, port)` is a non-LUT driver that pairs directly into a
    /// flip-flop's slice without requiring a passthrough LUT.
    pub fn is_pairable_driver(&self, kind: &str, port: &str) -> bool {
        self.pairable_drivers
            .iter()
            .any(|&(k, p)| k == kind && p == port)
    }
}

/// Whether the target fabric supports combined `CE` + sync/async reset
/// flip-flop variants (`DFFRE`/`DFFSE`/`DFFCE`/`DFFPE`) where reset overrides `CE`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DffControlFactoring {
    /// Combined `CE` + reset variants are unsupported or `CE` gates sync reset (e.g. iCE40).
    #[default]
    Unsupported,
    /// Combined `CE` + reset variants are supported with reset overriding `CE` (e.g. Gowin).
    Supported,
}

impl DffControlFactoring {
    pub const fn is_supported(self) -> bool {
        matches!(self, Self::Supported)
    }
}

/// Architecture-supplied primitive library for `siloom-synth`.
#[derive(Clone, Debug)]
pub struct TechLibrary {
    pub luts: Vec<LutSpec>,
    pub flops: Vec<FlopSchema>,
    pub comb_cells: Vec<CombCellSpec>,
    /// Opaque cell kinds (hard blocks such as block RAM) that the equivalence
    /// oracle treats like flip-flops: matched by name and configuration, with
    /// every output a free input and every input an observed sink.
    pub boxes: Vec<&'static str>,
    /// Combined `CE` + reset flip-flop factoring support (reset-overrides-CE semantics).
    pub dff_control_factoring: DffControlFactoring,
    /// Hardware power-up initial value semantics for generic flip-flops.
    pub dff_power_up: DffPowerUp,
    /// Flip-flop `D`-pin routing and slice-pairing rules.
    pub ff_d_routing: FfDRouting,
    /// Representative single-LUT delay (ps) for arrival-guided technology mapping.
    pub lut_delay_ps: i32,
    /// Estimated clock-to-output arrival times (ps) for slow synchronous hard
    /// blocks (e.g. block RAMs) used to seed pre-PnR arrival-guided mapping.
    pub boundary_output_arrivals_ps: Vec<(&'static str, i32)>,
    /// Optional carry-chain timing descriptor for pre-PnR arrival propagation.
    pub carry_chain_timing: Option<CarryChainTiming>,
    /// Hard wide-mux primitives, and whether the mapper may emit them.
    pub wide_mux: WideMux,
}

impl Default for TechLibrary {
    fn default() -> Self {
        Self::generic()
    }
}

impl TechLibrary {
    /// Generic technology library (`LUT1..4` with `F`/`O` outputs & `INIT`,
    /// `DFF*` with `CLK`, `IBUF`/`OBUF`, `VCC`/`GND`). Contains no device-specific
    /// primitives.
    pub fn generic() -> Self {
        Self {
            luts: vec![
                LutSpec {
                    kind: "LUT1",
                    arity: 1,
                    output_port: "F",
                    init_param: "INIT",
                    family: "generic_f",
                },
                LutSpec {
                    kind: "LUT2",
                    arity: 2,
                    output_port: "F",
                    init_param: "INIT",
                    family: "generic_f",
                },
                LutSpec {
                    kind: "LUT3",
                    arity: 3,
                    output_port: "F",
                    init_param: "INIT",
                    family: "generic_f",
                },
                LutSpec {
                    kind: "LUT4",
                    arity: 4,
                    output_port: "F",
                    init_param: "INIT",
                    family: "generic_f",
                },
                LutSpec {
                    kind: "LUT1",
                    arity: 1,
                    output_port: "O",
                    init_param: "INIT",
                    family: "generic_o",
                },
                LutSpec {
                    kind: "LUT2",
                    arity: 2,
                    output_port: "O",
                    init_param: "INIT",
                    family: "generic_o",
                },
                LutSpec {
                    kind: "LUT3",
                    arity: 3,
                    output_port: "O",
                    init_param: "INIT",
                    family: "generic_o",
                },
                LutSpec {
                    kind: "LUT4",
                    arity: 4,
                    output_port: "O",
                    init_param: "INIT",
                    family: "generic_o",
                },
            ],
            flops: vec![FlopSchema {
                kind_prefix: "DFF",
                suffixes: &["", "E", "R", "RE", "S", "SE", "C", "CE", "P", "PE"],
                allow_neg_prefix: true,
                clk_port: "CLK",
            }],
            comb_cells: vec![
                CombCellSpec {
                    kind: "IBUF",
                    inputs: &["I"],
                    output: "O",
                    table: 0b10,
                },
                CombCellSpec {
                    kind: "OBUF",
                    inputs: &["I"],
                    output: "O",
                    table: 0b10,
                },
                CombCellSpec {
                    kind: "VCC",
                    inputs: &[],
                    output: "V",
                    table: 1,
                },
                CombCellSpec {
                    kind: "GND",
                    inputs: &[],
                    output: "G",
                    table: 0,
                },
            ],
            boxes: Vec::new(),
            dff_control_factoring: DffControlFactoring::Unsupported,
            dff_power_up: DffPowerUp::AlwaysZero,
            ff_d_routing: FfDRouting::default(),
            lut_delay_ps: 600,
            boundary_output_arrivals_ps: Vec::new(),
            carry_chain_timing: None,
            wide_mux: WideMux::Absent,
        }
    }

    /// Whether `(kind, port)` is a non-LUT driver that pairs directly into a
    /// flip-flop's slice without requiring a passthrough LUT.
    pub fn is_ff_d_pairable_driver(&self, kind: &str, port: &str) -> bool {
        self.ff_d_routing.is_pairable_driver(kind, port)
    }

    /// Find the index of the [`LutSpec`] matching a cell's kind and output port.
    pub fn match_lut(&self, kind: &str, has_port: impl Fn(&str) -> bool) -> Option<usize> {
        self.luts
            .iter()
            .position(|spec| spec.kind == kind && has_port(spec.output_port))
            .or_else(|| self.luts.iter().position(|spec| spec.kind == kind))
    }

    /// Pick the smallest [`LutSpec`] in the same family as `origin_idx` whose
    /// `arity >= min_inputs` (or the largest in that family if none match).
    pub fn select_lut(&self, origin_idx: usize, min_inputs: usize) -> &LutSpec {
        let origin = &self.luts[origin_idx];
        let needed = min_inputs.max(1);
        self.luts
            .iter()
            .filter(|s| s.family == origin.family && s.arity >= needed)
            .min_by_key(|s| s.arity)
            .unwrap_or(origin)
    }

    /// If `kind` matches a registered flip-flop schema, return its required clock port name.
    pub fn match_flop_clk(&self, kind: &str) -> Option<&'static str> {
        for flop in &self.flops {
            if let Some(rest) = kind.strip_prefix(flop.kind_prefix) {
                let rest = if flop.allow_neg_prefix {
                    rest.strip_prefix('N').unwrap_or(rest)
                } else {
                    rest
                };
                if flop.suffixes.contains(&rest) {
                    return Some(flop.clk_port);
                }
            }
        }
        None
    }

    /// Look up a fixed combinational primitive by kind.
    pub fn match_comb_cell(&self, kind: &str) -> Option<&CombCellSpec> {
        self.comb_cells.iter().find(|c| c.kind == kind)
    }

    /// Whether `kind` is an opaque boundary cell (see [`Self::boxes`]).
    pub fn is_box_kind(&self, kind: &str) -> bool {
        self.boxes.contains(&kind)
    }

    /// Whether `kind` is any LUT primitive registered in this library.
    pub fn is_lut_kind(&self, kind: &str) -> bool {
        self.luts.iter().any(|s| s.kind == kind)
    }
}
