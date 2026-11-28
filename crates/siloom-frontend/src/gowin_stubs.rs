//! Built-in Verilog black-box declarations for Gowin vendor primitives so
//! [`svlang`] can elaborate designs that instantiate `rPLL`, `PLLVR`, `BUFG`,
//! `OSC*`, or `GSR` directly without external vendor simulation libraries.

/// Return `(module_name, verilog_stub)` pairs for Gowin hard primitives so
/// callers can inject only the stubs actually referenced by a design.
pub fn gowin_primitive_stub_list() -> &'static [(&'static str, &'static str)] {
    &[
        (
            "rPLL",
            r#"module rPLL #(
    parameter FCLKIN = "100.0",
    parameter DYN_IDIV_SEL = "false",
    parameter IDIV_SEL = 0,
    parameter DYN_FBDIV_SEL = "false",
    parameter FBDIV_SEL = 0,
    parameter DYN_ODIV_SEL = "false",
    parameter ODIV_SEL = 8,
    parameter PSDA_SEL = "0000",
    parameter DYN_DA_EN = "false",
    parameter DUTYDA_SEL = "1000",
    parameter CLKOUT_FT_DIR = 1'b1,
    parameter CLKOUTP_FT_DIR = 1'b1,
    parameter CLKOUT_DLY_STEP = 0,
    parameter CLKOUTP_DLY_STEP = 0,
    parameter CLKFB_SEL = "internal",
    parameter CLKOUT_BYPASS = "false",
    parameter CLKOUTP_BYPASS = "false",
    parameter CLKOUTD_BYPASS = "false",
    parameter DYN_SDIV_SEL = 2,
    parameter CLKOUTD_SRC = "CLKOUT",
    parameter CLKOUTD3_SRC = "CLKOUT",
    parameter DEVICE = "GW1N-1"
) (
    output wire CLKOUT,
    output wire LOCK,
    output wire CLKOUTP,
    output wire CLKOUTD,
    output wire CLKOUTD3,
    input wire RESET,
    input wire RESET_P,
    input wire CLKIN,
    input wire CLKFB,
    input wire [5:0] FBDSEL,
    input wire [5:0] IDSEL,
    input wire [5:0] ODSEL,
    input wire [3:0] PSDA,
    input wire [3:0] DUTYDA,
    input wire [3:0] FDLY
);
endmodule
"#,
        ),
        (
            "PLLVR",
            r#"module PLLVR #(
    parameter FCLKIN = "100.0",
    parameter DYN_IDIV_SEL = "false",
    parameter IDIV_SEL = 0,
    parameter DYN_FBDIV_SEL = "false",
    parameter FBDIV_SEL = 0,
    parameter DYN_ODIV_SEL = "false",
    parameter ODIV_SEL = 8,
    parameter PSDA_SEL = "0000",
    parameter DYN_DA_EN = "false",
    parameter DUTYDA_SEL = "1000",
    parameter CLKOUT_FT_DIR = 1'b1,
    parameter CLKOUTP_FT_DIR = 1'b1,
    parameter CLKOUT_DLY_STEP = 0,
    parameter CLKOUTP_DLY_STEP = 0,
    parameter CLKFB_SEL = "internal",
    parameter CLKOUT_BYPASS = "false",
    parameter CLKOUTP_BYPASS = "false",
    parameter CLKOUTD_BYPASS = "false",
    parameter DYN_SDIV_SEL = 2,
    parameter CLKOUTD_SRC = "CLKOUT",
    parameter CLKOUTD3_SRC = "CLKOUT",
    parameter DEVICE = "GW1NSR-4C"
) (
    output wire CLKOUT,
    output wire LOCK,
    output wire CLKOUTP,
    output wire CLKOUTD,
    output wire CLKOUTD3,
    input wire RESET,
    input wire RESET_P,
    input wire CLKIN,
    input wire CLKFB,
    input wire [5:0] FBDSEL,
    input wire [5:0] IDSEL,
    input wire [5:0] ODSEL,
    input wire [3:0] PSDA,
    input wire [3:0] DUTYDA,
    input wire [3:0] FDLY,
    input wire VREN
);
endmodule
"#,
        ),
        ("BUFG", "module BUFG (output wire O, input wire I);\nendmodule\n"),
        ("GSR", "module GSR (input wire GSRI);\nendmodule\n"),
        (
            "OSC",
            "module OSC #(parameter FREQ_DIV = 100, parameter DEVICE = \"GW1N-4\") (output wire OSCOUT);\nendmodule\n",
        ),
        (
            "OSCH",
            "module OSCH #(parameter FREQ_DIV = 100) (output wire OSCOUT);\nendmodule\n",
        ),
        (
            "OSCZ",
            "module OSCZ #(parameter FREQ_DIV = 100) (output wire OSCOUT, input wire OSCEN);\nendmodule\n",
        ),
        (
            "OSCF",
            "module OSCF #(parameter FREQ_DIV = 100) (output wire OSCOUT, input wire OSCEN);\nendmodule\n",
        ),
        (
            "OSCW",
            "module OSCW #(parameter FREQ_DIV = 100) (output wire OSCOUT);\nendmodule\n",
        ),
        (
            "OSCO",
            "module OSCO #(parameter FREQ_DIV = 100) (output wire OSCOUT, input wire OSCEN);\nendmodule\n",
        ),
        (
            "OSCA",
            "module OSCA #(parameter FREQ_DIV = 100) (output wire OSCOUT, input wire OSCEN);\nendmodule\n",
        ),
    ]
}

/// Module names in [`GOWIN_PRIMITIVE_STUBS`] that should be preserved as
/// black-box cells during `svlang` netlist lowering.
pub fn gowin_blackbox_module_names() -> Vec<String> {
    [
        "rPLL", "PLLVR", "BUFG", "GSR", "OSC", "OSCH", "OSCZ", "OSCF", "OSCW", "OSCO", "OSCA",
    ]
    .into_iter()
    .map(str::to_owned)
    .collect()
}
