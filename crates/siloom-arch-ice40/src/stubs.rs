//! Built-in Verilog black-box declarations for Lattice iCE40 vendor primitives
//! so the SystemVerilog frontend can elaborate designs that instantiate
//! `SB_IO`, `SB_GB`, `SB_GB_IO`, `SB_RAM40_4K*`, `SB_SPRAM256KA`, `SB_MAC16`,
//! `SB_HFOSC`, `SB_LFOSC`, `SB_PLL40_*`, `SB_RGBA_DRV`, or `SB_WARMBOOT`
//! directly without external vendor simulation libraries.

/// Return `(module_name, verilog_stub)` pairs for Lattice iCE40 hard primitives
/// so callers can inject only the stubs actually referenced by a design.
pub fn ice40_primitive_stub_list() -> &'static [(&'static str, &'static str)] {
    &[
        (
            "SB_IO",
            r#"module SB_IO #(
    parameter [5:0] PIN_TYPE = 6'b000000,
    parameter [0:0] PULLUP = 1'b0,
    parameter [0:0] NEG_TRIGGER = 1'b0,
    parameter IO_STANDARD = "SB_LVCMOS"
) (
    inout wire PACKAGE_PIN,
    input wire LATCH_INPUT_VALUE,
    input wire CLOCK_ENABLE,
    input wire INPUT_CLK,
    input wire OUTPUT_CLK,
    input wire OUTPUT_ENABLE,
    input wire D_OUT_0,
    input wire D_OUT_1,
    output wire D_IN_0,
    output wire D_IN_1
);
endmodule
"#,
        ),
        (
            "SB_GB",
            r#"module SB_GB (
    input wire USER_SIGNAL_TO_GLOBAL_BUFFER,
    output wire GLOBAL_BUFFER_OUTPUT
);
endmodule
"#,
        ),
        (
            "SB_GB_IO",
            r#"module SB_GB_IO #(
    parameter [5:0] PIN_TYPE = 6'b000000,
    parameter [0:0] PULLUP = 1'b0,
    parameter [0:0] NEG_TRIGGER = 1'b0,
    parameter IO_STANDARD = "SB_LVCMOS"
) (
    inout wire PACKAGE_PIN,
    output wire GLOBAL_BUFFER_OUTPUT,
    input wire LATCH_INPUT_VALUE,
    input wire CLOCK_ENABLE,
    input wire INPUT_CLK,
    input wire OUTPUT_CLK,
    input wire OUTPUT_ENABLE,
    input wire D_OUT_0,
    input wire D_OUT_1,
    output wire D_IN_0,
    output wire D_IN_1
);
endmodule
"#,
        ),
        (
            "SB_RAM40_4K",
            r#"module SB_RAM40_4K #(
    parameter integer WRITE_MODE = 0,
    parameter integer READ_MODE = 0,
    parameter [255:0] INIT_0 = 256'h0,
    parameter [255:0] INIT_1 = 256'h0,
    parameter [255:0] INIT_2 = 256'h0,
    parameter [255:0] INIT_3 = 256'h0,
    parameter [255:0] INIT_4 = 256'h0,
    parameter [255:0] INIT_5 = 256'h0,
    parameter [255:0] INIT_6 = 256'h0,
    parameter [255:0] INIT_7 = 256'h0,
    parameter [255:0] INIT_8 = 256'h0,
    parameter [255:0] INIT_9 = 256'h0,
    parameter [255:0] INIT_A = 256'h0,
    parameter [255:0] INIT_B = 256'h0,
    parameter [255:0] INIT_C = 256'h0,
    parameter [255:0] INIT_D = 256'h0,
    parameter [255:0] INIT_E = 256'h0,
    parameter [255:0] INIT_F = 256'h0
) (
    output wire [15:0] RDATA,
    input wire RCLK,
    input wire RCLKE,
    input wire RE,
    input wire [10:0] RADDR,
    input wire WCLK,
    input wire WCLKE,
    input wire WE,
    input wire [10:0] WADDR,
    input wire [15:0] MASK,
    input wire [15:0] WDATA
);
endmodule
"#,
        ),
        (
            "SB_RAM40_4KNR",
            r#"module SB_RAM40_4KNR #(
    parameter integer WRITE_MODE = 0,
    parameter integer READ_MODE = 0,
    parameter [255:0] INIT_0 = 256'h0,
    parameter [255:0] INIT_1 = 256'h0,
    parameter [255:0] INIT_2 = 256'h0,
    parameter [255:0] INIT_3 = 256'h0,
    parameter [255:0] INIT_4 = 256'h0,
    parameter [255:0] INIT_5 = 256'h0,
    parameter [255:0] INIT_6 = 256'h0,
    parameter [255:0] INIT_7 = 256'h0,
    parameter [255:0] INIT_8 = 256'h0,
    parameter [255:0] INIT_9 = 256'h0,
    parameter [255:0] INIT_A = 256'h0,
    parameter [255:0] INIT_B = 256'h0,
    parameter [255:0] INIT_C = 256'h0,
    parameter [255:0] INIT_D = 256'h0,
    parameter [255:0] INIT_E = 256'h0,
    parameter [255:0] INIT_F = 256'h0
) (
    output wire [15:0] RDATA,
    input wire RCLKN,
    input wire RCLKE,
    input wire RE,
    input wire [10:0] RADDR,
    input wire WCLK,
    input wire WCLKE,
    input wire WE,
    input wire [10:0] WADDR,
    input wire [15:0] MASK,
    input wire [15:0] WDATA
);
endmodule
"#,
        ),
        (
            "SB_RAM40_4KNW",
            r#"module SB_RAM40_4KNW #(
    parameter integer WRITE_MODE = 0,
    parameter integer READ_MODE = 0,
    parameter [255:0] INIT_0 = 256'h0,
    parameter [255:0] INIT_1 = 256'h0,
    parameter [255:0] INIT_2 = 256'h0,
    parameter [255:0] INIT_3 = 256'h0,
    parameter [255:0] INIT_4 = 256'h0,
    parameter [255:0] INIT_5 = 256'h0,
    parameter [255:0] INIT_6 = 256'h0,
    parameter [255:0] INIT_7 = 256'h0,
    parameter [255:0] INIT_8 = 256'h0,
    parameter [255:0] INIT_9 = 256'h0,
    parameter [255:0] INIT_A = 256'h0,
    parameter [255:0] INIT_B = 256'h0,
    parameter [255:0] INIT_C = 256'h0,
    parameter [255:0] INIT_D = 256'h0,
    parameter [255:0] INIT_E = 256'h0,
    parameter [255:0] INIT_F = 256'h0
) (
    output wire [15:0] RDATA,
    input wire RCLK,
    input wire RCLKE,
    input wire RE,
    input wire [10:0] RADDR,
    input wire WCLKN,
    input wire WCLKE,
    input wire WE,
    input wire [10:0] WADDR,
    input wire [15:0] MASK,
    input wire [15:0] WDATA
);
endmodule
"#,
        ),
        (
            "SB_RAM40_4KNRNW",
            r#"module SB_RAM40_4KNRNW #(
    parameter integer WRITE_MODE = 0,
    parameter integer READ_MODE = 0,
    parameter [255:0] INIT_0 = 256'h0,
    parameter [255:0] INIT_1 = 256'h0,
    parameter [255:0] INIT_2 = 256'h0,
    parameter [255:0] INIT_3 = 256'h0,
    parameter [255:0] INIT_4 = 256'h0,
    parameter [255:0] INIT_5 = 256'h0,
    parameter [255:0] INIT_6 = 256'h0,
    parameter [255:0] INIT_7 = 256'h0,
    parameter [255:0] INIT_8 = 256'h0,
    parameter [255:0] INIT_9 = 256'h0,
    parameter [255:0] INIT_A = 256'h0,
    parameter [255:0] INIT_B = 256'h0,
    parameter [255:0] INIT_C = 256'h0,
    parameter [255:0] INIT_D = 256'h0,
    parameter [255:0] INIT_E = 256'h0,
    parameter [255:0] INIT_F = 256'h0
) (
    output wire [15:0] RDATA,
    input wire RCLKN,
    input wire RCLKE,
    input wire RE,
    input wire [10:0] RADDR,
    input wire WCLKN,
    input wire WCLKE,
    input wire WE,
    input wire [10:0] WADDR,
    input wire [15:0] MASK,
    input wire [15:0] WDATA
);
endmodule
"#,
        ),
        (
            "SB_SPRAM256KA",
            r#"module SB_SPRAM256KA (
    input wire [13:0] ADDRESS,
    input wire [15:0] DATAIN,
    input wire [3:0] MASKWREN,
    input wire WREN,
    input wire CHIPSELECT,
    input wire CLOCK,
    input wire STANDBY,
    input wire SLEEP,
    input wire POWEROFF,
    output wire [15:0] DATAOUT
);
endmodule
"#,
        ),
        (
            "SB_MAC16",
            r#"module SB_MAC16 #(
    parameter [0:0] NEG_TRIGGER = 1'b0,
    parameter [0:0] C_REG = 1'b0,
    parameter [0:0] A_REG = 1'b0,
    parameter [0:0] B_REG = 1'b0,
    parameter [0:0] D_REG = 1'b0,
    parameter [0:0] TOP_8x8_MULT_REG = 1'b0,
    parameter [0:0] BOT_8x8_MULT_REG = 1'b0,
    parameter [0:0] PIPELINE_16x16_MULT_REG1 = 1'b0,
    parameter [0:0] PIPELINE_16x16_MULT_REG2 = 1'b0,
    parameter [1:0] TOPOUTPUT_SELECT = 2'b00,
    parameter [1:0] TOPADDSUB_LOWERINPUT = 2'b00,
    parameter [0:0] TOPADDSUB_UPPERINPUT = 1'b0,
    parameter [1:0] TOPADDSUB_CARRYSELECT = 2'b00,
    parameter [1:0] BOTOUTPUT_SELECT = 2'b00,
    parameter [1:0] BOTADDSUB_LOWERINPUT = 2'b00,
    parameter [0:0] BOTADDSUB_UPPERINPUT = 1'b0,
    parameter [1:0] BOTADDSUB_CARRYSELECT = 2'b00,
    parameter [0:0] MODE_8x8 = 1'b0,
    parameter [0:0] A_SIGNED = 1'b0,
    parameter [0:0] B_SIGNED = 1'b0
) (
    input wire CLK,
    input wire CE,
    input wire [15:0] C,
    input wire [15:0] A,
    input wire [15:0] B,
    input wire [15:0] D,
    input wire AHOLD,
    input wire BHOLD,
    input wire CHOLD,
    input wire DHOLD,
    input wire IRSTTOP,
    input wire IRSTBOT,
    input wire ORSTTOP,
    input wire ORSTBOT,
    input wire OLOADTOP,
    input wire OLOADBOT,
    input wire ADDSUBTOP,
    input wire ADDSUBBOT,
    input wire OHOLDTOP,
    input wire OHOLDBOT,
    input wire CI,
    input wire ACCUMCI,
    input wire SIGNEXTIN,
    output wire [31:0] O,
    output wire CO,
    output wire ACCUMCO,
    output wire SIGNEXTOUT
);
endmodule
"#,
        ),
        (
            "SB_HFOSC",
            r#"module SB_HFOSC #(
    parameter CLKHF_DIV = "0b00",
    parameter TRIM_EN = "0b0"
) (
    input wire TRIM0,
    input wire TRIM1,
    input wire TRIM2,
    input wire TRIM3,
    input wire TRIM4,
    input wire TRIM5,
    input wire TRIM6,
    input wire TRIM7,
    input wire TRIM8,
    input wire TRIM9,
    input wire CLKHFPU,
    input wire CLKHFEN,
    output wire CLKHF
);
endmodule
"#,
        ),
        (
            "SB_LFOSC",
            r#"module SB_LFOSC (
    input wire CLKLFPU,
    input wire CLKLFEN,
    output wire CLKLF
);
endmodule
"#,
        ),
        (
            "SB_PLL40_CORE",
            r#"module SB_PLL40_CORE #(
    parameter FEEDBACK_PATH = "SIMPLE",
    parameter DELAY_ADJUSTMENT_MODE_FEEDBACK = "FIXED",
    parameter DELAY_ADJUSTMENT_MODE_RELATIVE = "FIXED",
    parameter [1:0] SHIFTREG_DIV_MODE = 2'b00,
    parameter [3:0] FDA_FEEDBACK = 4'b0000,
    parameter [3:0] FDA_RELATIVE = 4'b0000,
    parameter PLLOUT_SELECT = "GENCLK",
    parameter [3:0] DIVR = 4'b0000,
    parameter [6:0] DIVF = 7'b0000000,
    parameter [2:0] DIVQ = 3'b000,
    parameter [2:0] FILTER_RANGE = 3'b000,
    parameter [0:0] ENABLE_ICEGATE = 1'b0,
    parameter [0:0] TEST_MODE = 1'b0,
    parameter integer EXTERNAL_DIVIDE_FACTOR = 1
) (
    input wire REFERENCECLK,
    output wire PLLOUTCORE,
    output wire PLLOUTGLOBAL,
    input wire EXTFEEDBACK,
    input wire [7:0] DYNAMICDELAY,
    output wire LOCK,
    input wire BYPASS,
    input wire RESETB,
    input wire LATCHINPUTVALUE,
    output wire SDO,
    input wire SDI,
    input wire SCLK
);
endmodule
"#,
        ),
        (
            "SB_PLL40_PAD",
            r#"module SB_PLL40_PAD #(
    parameter FEEDBACK_PATH = "SIMPLE",
    parameter DELAY_ADJUSTMENT_MODE_FEEDBACK = "FIXED",
    parameter DELAY_ADJUSTMENT_MODE_RELATIVE = "FIXED",
    parameter [1:0] SHIFTREG_DIV_MODE = 2'b00,
    parameter [3:0] FDA_FEEDBACK = 4'b0000,
    parameter [3:0] FDA_RELATIVE = 4'b0000,
    parameter PLLOUT_SELECT = "GENCLK",
    parameter [3:0] DIVR = 4'b0000,
    parameter [6:0] DIVF = 7'b0000000,
    parameter [2:0] DIVQ = 3'b000,
    parameter [2:0] FILTER_RANGE = 3'b000,
    parameter [0:0] ENABLE_ICEGATE = 1'b0,
    parameter [0:0] TEST_MODE = 1'b0,
    parameter integer EXTERNAL_DIVIDE_FACTOR = 1
) (
    input wire PACKAGEPIN,
    output wire PLLOUTCORE,
    output wire PLLOUTGLOBAL,
    input wire EXTFEEDBACK,
    input wire [7:0] DYNAMICDELAY,
    output wire LOCK,
    input wire BYPASS,
    input wire RESETB,
    input wire LATCHINPUTVALUE,
    output wire SDO,
    input wire SDI,
    input wire SCLK
);
endmodule
"#,
        ),
        (
            "SB_PLL40_2_PAD",
            r#"module SB_PLL40_2_PAD #(
    parameter FEEDBACK_PATH = "SIMPLE",
    parameter DELAY_ADJUSTMENT_MODE_FEEDBACK = "FIXED",
    parameter DELAY_ADJUSTMENT_MODE_RELATIVE = "FIXED",
    parameter [1:0] SHIFTREG_DIV_MODE = 2'b00,
    parameter [3:0] FDA_FEEDBACK = 4'b0000,
    parameter [3:0] FDA_RELATIVE = 4'b0000,
    parameter PLLOUT_SELECT_PORTB = "GENCLK",
    parameter [3:0] DIVR = 4'b0000,
    parameter [6:0] DIVF = 7'b0000000,
    parameter [2:0] DIVQ = 3'b000,
    parameter [2:0] FILTER_RANGE = 3'b000,
    parameter [0:0] ENABLE_ICEGATE_PORTA = 1'b0,
    parameter [0:0] ENABLE_ICEGATE_PORTB = 1'b0,
    parameter [0:0] TEST_MODE = 1'b0,
    parameter integer EXTERNAL_DIVIDE_FACTOR = 1
) (
    input wire PACKAGEPIN,
    output wire PLLOUTCOREA,
    output wire PLLOUTGLOBALA,
    output wire PLLOUTCOREB,
    output wire PLLOUTGLOBALB,
    input wire EXTFEEDBACK,
    input wire [7:0] DYNAMICDELAY,
    output wire LOCK,
    input wire BYPASS,
    input wire RESETB,
    input wire LATCHINPUTVALUE,
    output wire SDO,
    input wire SDI,
    input wire SCLK
);
endmodule
"#,
        ),
        (
            "SB_PLL40_2F_CORE",
            r#"module SB_PLL40_2F_CORE #(
    parameter FEEDBACK_PATH = "SIMPLE",
    parameter DELAY_ADJUSTMENT_MODE_FEEDBACK = "FIXED",
    parameter DELAY_ADJUSTMENT_MODE_RELATIVE = "FIXED",
    parameter [1:0] SHIFTREG_DIV_MODE = 2'b00,
    parameter [3:0] FDA_FEEDBACK = 4'b0000,
    parameter [3:0] FDA_RELATIVE = 4'b0000,
    parameter PLLOUT_SELECT_PORTA = "GENCLK",
    parameter PLLOUT_SELECT_PORTB = "GENCLK",
    parameter [3:0] DIVR = 4'b0000,
    parameter [6:0] DIVF = 7'b0000000,
    parameter [2:0] DIVQ = 3'b000,
    parameter [2:0] FILTER_RANGE = 3'b000,
    parameter [0:0] ENABLE_ICEGATE_PORTA = 1'b0,
    parameter [0:0] ENABLE_ICEGATE_PORTB = 1'b0,
    parameter [0:0] TEST_MODE = 1'b0,
    parameter integer EXTERNAL_DIVIDE_FACTOR = 1
) (
    input wire REFERENCECLK,
    output wire PLLOUTCOREA,
    output wire PLLOUTGLOBALA,
    output wire PLLOUTCOREB,
    output wire PLLOUTGLOBALB,
    input wire EXTFEEDBACK,
    input wire [7:0] DYNAMICDELAY,
    output wire LOCK,
    input wire BYPASS,
    input wire RESETB,
    input wire LATCHINPUTVALUE,
    output wire SDO,
    input wire SDI,
    input wire SCLK
);
endmodule
"#,
        ),
        (
            "SB_PLL40_2F_PAD",
            r#"module SB_PLL40_2F_PAD #(
    parameter FEEDBACK_PATH = "SIMPLE",
    parameter DELAY_ADJUSTMENT_MODE_FEEDBACK = "FIXED",
    parameter DELAY_ADJUSTMENT_MODE_RELATIVE = "FIXED",
    parameter [1:0] SHIFTREG_DIV_MODE = 2'b00,
    parameter [3:0] FDA_FEEDBACK = 4'b0000,
    parameter [3:0] FDA_RELATIVE = 4'b0000,
    parameter PLLOUT_SELECT_PORTA = "GENCLK",
    parameter PLLOUT_SELECT_PORTB = "GENCLK",
    parameter [3:0] DIVR = 4'b0000,
    parameter [6:0] DIVF = 7'b0000000,
    parameter [2:0] DIVQ = 3'b000,
    parameter [2:0] FILTER_RANGE = 3'b000,
    parameter [0:0] ENABLE_ICEGATE_PORTA = 1'b0,
    parameter [0:0] ENABLE_ICEGATE_PORTB = 1'b0,
    parameter [0:0] TEST_MODE = 1'b0,
    parameter integer EXTERNAL_DIVIDE_FACTOR = 1
) (
    input wire PACKAGEPIN,
    output wire PLLOUTCOREA,
    output wire PLLOUTGLOBALA,
    output wire PLLOUTCOREB,
    output wire PLLOUTGLOBALB,
    input wire EXTFEEDBACK,
    input wire [7:0] DYNAMICDELAY,
    output wire LOCK,
    input wire BYPASS,
    input wire RESETB,
    input wire LATCHINPUTVALUE,
    output wire SDO,
    input wire SDI,
    input wire SCLK
);
endmodule
"#,
        ),
        (
            "SB_RGBA_DRV",
            r#"module SB_RGBA_DRV #(
    parameter CURRENT_MODE = "0b0",
    parameter RGB0_CURRENT = "0b000000",
    parameter RGB1_CURRENT = "0b000000",
    parameter RGB2_CURRENT = "0b000000"
) (
    input wire CURREN,
    input wire RGBLEDEN,
    input wire RGB0PWM,
    input wire RGB1PWM,
    input wire RGB2PWM,
    output wire RGB0,
    output wire RGB1,
    output wire RGB2
);
endmodule
"#,
        ),
        (
            "SB_WARMBOOT",
            r#"module SB_WARMBOOT (
    input wire BOOT,
    input wire S1,
    input wire S0
);
endmodule
"#,
        ),
    ]
}

/// Alias for [`ice40_primitive_stub_list`].
pub fn ice40_black_box_stubs() -> &'static [(&'static str, &'static str)] {
    ice40_primitive_stub_list()
}

/// Module names in [`ice40_primitive_stub_list`] that should be preserved as
/// black-box cells during `svlang` netlist lowering.
pub fn ice40_blackbox_module_names() -> Vec<String> {
    ice40_primitive_stub_list()
        .iter()
        .map(|(name, _)| (*name).to_owned())
        .collect()
}
