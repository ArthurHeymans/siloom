//! Built-in Verilog black-box declarations for Gowin vendor primitives so
//! the SystemVerilog frontend can elaborate designs that instantiate `rPLL`,
//! `PLLVR`, `PLLA`, `BUFG`, `OSC*`, or `GSR` directly without external vendor
//! simulation libraries.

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
        (
            "PLLA",
            r#"module PLLA #(
    parameter FCLKIN = "100.0",
    parameter IDIV_SEL = 1,
    parameter FBDIV_SEL = 1,
    parameter CLKFB_SEL = "INTERNAL",
    parameter ODIV0_SEL = 8,
    parameter ODIV0_FRAC_SEL = 0,
    parameter ODIV1_SEL = 8,
    parameter ODIV2_SEL = 8,
    parameter ODIV3_SEL = 8,
    parameter ODIV4_SEL = 8,
    parameter ODIV5_SEL = 8,
    parameter ODIV6_SEL = 8,
    parameter MDIV_SEL = 8,
    parameter MDIV_FRAC_SEL = 0,
    parameter CLKOUT0_EN = "TRUE",
    parameter CLKOUT1_EN = "FALSE",
    parameter CLKOUT2_EN = "FALSE",
    parameter CLKOUT3_EN = "FALSE",
    parameter CLKOUT4_EN = "FALSE",
    parameter CLKOUT5_EN = "FALSE",
    parameter CLKOUT6_EN = "FALSE",
    parameter CLKOUT0_DT_DIR = 1'b1,
    parameter CLKOUT1_DT_DIR = 1'b1,
    parameter CLKOUT2_DT_DIR = 1'b1,
    parameter CLKOUT3_DT_DIR = 1'b1,
    parameter CLK0_IN_SEL = 1'b0,
    parameter CLK0_OUT_SEL = 1'b0,
    parameter CLK1_IN_SEL = 1'b0,
    parameter CLK1_OUT_SEL = 1'b0,
    parameter CLK2_IN_SEL = 1'b0,
    parameter CLK2_OUT_SEL = 1'b0,
    parameter CLK3_IN_SEL = 1'b0,
    parameter CLK3_OUT_SEL = 1'b0,
    parameter CLK4_IN_SEL = 2'b00,
    parameter CLK4_OUT_SEL = 1'b0,
    parameter CLK5_IN_SEL = 1'b0,
    parameter CLK5_OUT_SEL = 1'b0,
    parameter CLK6_IN_SEL = 1'b0,
    parameter CLK6_OUT_SEL = 1'b0,
    parameter CLKOUT0_PE_COARSE = 0,
    parameter CLKOUT0_PE_FINE = 0,
    parameter CLKOUT1_PE_COARSE = 0,
    parameter CLKOUT1_PE_FINE = 0,
    parameter CLKOUT2_PE_COARSE = 0,
    parameter CLKOUT2_PE_FINE = 0,
    parameter CLKOUT3_PE_COARSE = 0,
    parameter CLKOUT3_PE_FINE = 0,
    parameter CLKOUT4_PE_COARSE = 0,
    parameter CLKOUT4_PE_FINE = 0,
    parameter CLKOUT5_PE_COARSE = 0,
    parameter CLKOUT5_PE_FINE = 0,
    parameter CLKOUT6_PE_COARSE = 0,
    parameter CLKOUT6_PE_FINE = 0,
    parameter DE0_EN = "FALSE",
    parameter DE1_EN = "FALSE",
    parameter DE2_EN = "FALSE",
    parameter DE3_EN = "FALSE",
    parameter DE4_EN = "FALSE",
    parameter DE5_EN = "FALSE",
    parameter DE6_EN = "FALSE",
    parameter DYN_DPA_EN = "FALSE",
    parameter DYN_PE0_SEL = "FALSE",
    parameter DYN_PE1_SEL = "FALSE",
    parameter DYN_PE2_SEL = "FALSE",
    parameter DYN_PE3_SEL = "FALSE",
    parameter DYN_PE4_SEL = "FALSE",
    parameter DYN_PE5_SEL = "FALSE",
    parameter DYN_PE6_SEL = "FALSE",
    parameter RESET_I_EN = "FALSE",
    parameter RESET_O_EN = "FALSE",
    parameter ICP_SEL = 6'bXXXXXX,
    parameter LPF_RES = 3'bXXX,
    parameter LPF_CAP = 2'b00,
    parameter SSC_EN = "FALSE",
    parameter CLKOUT0_DT_STEP = 0,
    parameter CLKOUT1_DT_STEP = 0,
    parameter CLKOUT2_DT_STEP = 0,
    parameter CLKOUT3_DT_STEP = 0
) (
    output wire LOCK,
    output wire CLKOUT0,
    output wire CLKOUT1,
    output wire CLKOUT2,
    output wire CLKOUT3,
    output wire CLKOUT4,
    output wire CLKOUT5,
    output wire CLKOUT6,
    output wire CLKFBOUT,
    output wire [7:0] MDRDO,
    input wire CLKIN,
    input wire CLKFB,
    input wire RESET,
    input wire PLLPWD,
    input wire RESET_I,
    input wire RESET_O,
    input wire [2:0] PSSEL,
    input wire PSDIR,
    input wire PSPULSE,
    input wire SSCPOL,
    input wire SSCON,
    input wire [6:0] SSCMDSEL,
    input wire [2:0] SSCMDSEL_FRAC,
    input wire MDCLK,
    input wire [1:0] MDOPC,
    input wire MDAINC,
    input wire [7:0] MDWDI
);
endmodule
"#,
        ),
        (
            "BUFG",
            "module BUFG (output wire O, input wire I);\nendmodule\n",
        ),
        (
            "DHCEN",
            "module DHCEN (output wire CLKOUT, input wire CLKIN, input wire CE);\nendmodule\n",
        ),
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
        (
            "DLL",
            r#"module DLL #(
    parameter DLL_FORCE = 0,
    parameter CODESCAL = "000",
    parameter SCAL_EN = "true",
    parameter DIV_SEL = 0,
    parameter ID = ""
) (
    output wire [7:0] STEP,
    output wire LOCK,
    input wire UPDNCNTL = 1'b0,
    input wire STOP = 1'b0,
    input wire CLKIN = 1'b0,
    input wire RESET = 1'b0
);
endmodule
"#,
        ),
        (
            "DQS",
            r#"module DQS #(
    parameter FIFO_MODE_SEL = 0,
    parameter RD_PNTR = 3'b000,
    parameter DQS_MODE = "X1",
    parameter HWL = "false",
    parameter GSREN = "false",
    parameter ID = ""
) (
    output wire DQSR90,
    output wire DQSW0,
    output wire DQSW270,
    output wire [2:0] RPOINT,
    output wire [2:0] WPOINT,
    output wire RVALID,
    output wire RBURST,
    output wire RFLAG,
    output wire WFLAG,
    input wire DQSIN = 1'b0,
    input wire [7:0] DLLSTEP = 8'b0,
    input wire [7:0] WSTEP = 8'b0,
    input wire [3:0] READ = 4'b0,
    input wire RLOADN = 1'b0,
    input wire RMOVE = 1'b0,
    input wire RDIR = 1'b0,
    input wire WLOADN = 1'b0,
    input wire WMOVE = 1'b0,
    input wire WDIR = 1'b0,
    input wire HOLD = 1'b0,
    input wire [2:0] RCLKSEL = 3'b0,
    input wire PCLK = 1'b0,
    input wire FCLK = 1'b0,
    input wire RESET = 1'b0
);
endmodule
"#,
        ),
        (
            "OSER8",
            r#"module OSER8 #(
    parameter GSREN = "false",
    parameter LSREN = "true",
    parameter HWL = "false",
    parameter TXCLK_POL = 1'b0,
    parameter ID = ""
) (
    output wire Q0,
    output wire Q1,
    input wire D0 = 1'b0,
    input wire D1 = 1'b0,
    input wire D2 = 1'b0,
    input wire D3 = 1'b0,
    input wire D4 = 1'b0,
    input wire D5 = 1'b0,
    input wire D6 = 1'b0,
    input wire D7 = 1'b0,
    input wire TX0 = 1'b0,
    input wire TX1 = 1'b0,
    input wire TX2 = 1'b0,
    input wire TX3 = 1'b0,
    input wire PCLK = 1'b0,
    input wire FCLK = 1'b0,
    input wire RESET = 1'b0
);
endmodule
"#,
        ),
        (
            "IDES8",
            r#"module IDES8 #(
    parameter GSREN = "false",
    parameter LSREN = "true",
    parameter ID = ""
) (
    output wire Q0,
    output wire Q1,
    output wire Q2,
    output wire Q3,
    output wire Q4,
    output wire Q5,
    output wire Q6,
    output wire Q7,
    input wire D = 1'b0,
    input wire CALIB = 1'b0,
    input wire PCLK = 1'b0,
    input wire FCLK = 1'b0,
    input wire RESET = 1'b0
);
endmodule
"#,
        ),
        (
            "OSER8_MEM",
            r#"module OSER8_MEM #(
    parameter GSREN = "false",
    parameter LSREN = "true",
    parameter HWL = "false",
    parameter TCLK_SOURCE = "DQSW0",
    parameter TXCLK_POL = 1'b0,
    parameter ID = ""
) (
    output wire Q0,
    output wire Q1,
    input wire D0 = 1'b0,
    input wire D1 = 1'b0,
    input wire D2 = 1'b0,
    input wire D3 = 1'b0,
    input wire D4 = 1'b0,
    input wire D5 = 1'b0,
    input wire D6 = 1'b0,
    input wire D7 = 1'b0,
    input wire TX0 = 1'b0,
    input wire TX1 = 1'b0,
    input wire TX2 = 1'b0,
    input wire TX3 = 1'b0,
    input wire PCLK = 1'b0,
    input wire FCLK = 1'b0,
    input wire TCLK = 1'b0,
    input wire RESET = 1'b0
);
endmodule
"#,
        ),
        (
            "IDES8_MEM",
            r#"module IDES8_MEM #(
    parameter GSREN = "false",
    parameter LSREN = "true",
    parameter ID = ""
) (
    output wire Q0,
    output wire Q1,
    output wire Q2,
    output wire Q3,
    output wire Q4,
    output wire Q5,
    output wire Q6,
    output wire Q7,
    input wire D = 1'b0,
    input wire [2:0] WADDR = 3'b0,
    input wire [2:0] RADDR = 3'b0,
    input wire CALIB = 1'b0,
    input wire PCLK = 1'b0,
    input wire FCLK = 1'b0,
    input wire ICLK = 1'b0,
    input wire RESET = 1'b0
);
endmodule
"#,
        ),
        (
            "ELVDS_IBUF",
            "module ELVDS_IBUF (output wire O, input wire I, input wire IB);\nendmodule\n",
        ),
        (
            "ELVDS_OBUF",
            "module ELVDS_OBUF (output wire O, output wire OB, input wire I);\nendmodule\n",
        ),
        (
            "ELVDS_TBUF",
            "module ELVDS_TBUF (output wire O, output wire OB, input wire I, input wire OEN);\nendmodule\n",
        ),
        (
            "TLVDS_IBUF",
            "module TLVDS_IBUF (output wire O, input wire I, input wire IB);\nendmodule\n",
        ),
        (
            "TLVDS_OBUF",
            "module TLVDS_OBUF (output wire O, output wire OB, input wire I);\nendmodule\n",
        ),
        (
            "TLVDS_TBUF",
            "module TLVDS_TBUF (output wire O, output wire OB, input wire I, input wire OEN);\nendmodule\n",
        ),
    ]
}

/// Module names in [`gowin_primitive_stub_list`] that should be preserved as
/// black-box cells during `svlang` netlist lowering.
pub fn gowin_blackbox_module_names() -> Vec<String> {
    [
        "rPLL",
        "PLLVR",
        "PLLA",
        "BUFG",
        "DHCEN",
        "GSR",
        "OSC",
        "OSCH",
        "OSCZ",
        "OSCF",
        "OSCW",
        "OSCO",
        "OSCA",
        "DLL",
        "DQS",
        "OSER8",
        "IDES8",
        "OSER8_MEM",
        "IDES8_MEM",
        "ELVDS_IBUF",
        "ELVDS_OBUF",
        "ELVDS_TBUF",
        "TLVDS_IBUF",
        "TLVDS_OBUF",
        "TLVDS_TBUF",
    ]
    .into_iter()
    .map(str::to_owned)
    .collect()
}

/// Explicit Gowin differential IO primitive pad ports `(cell_kind, pad_port, is_input)`
/// for `siloom_frontend::FrontendOptions::explicit_io_pad_ports`.
pub fn gowin_explicit_io_pad_ports() -> Vec<(String, String, bool)> {
    [
        ("ELVDS_IBUF", "I", true),
        ("ELVDS_IBUF", "IB", true),
        ("TLVDS_IBUF", "I", true),
        ("TLVDS_IBUF", "IB", true),
        ("ELVDS_OBUF", "O", false),
        ("ELVDS_OBUF", "OB", false),
        ("TLVDS_OBUF", "O", false),
        ("TLVDS_OBUF", "OB", false),
        ("ELVDS_TBUF", "O", false),
        ("ELVDS_TBUF", "OB", false),
        ("TLVDS_TBUF", "O", false),
        ("TLVDS_TBUF", "OB", false),
    ]
    .into_iter()
    .map(|(k, p, is_in)| (k.to_owned(), p.to_owned(), is_in))
    .collect()
}
