// GW5A PLL slot and block RAM contents: the PLL clock steps through a table.
module top (
    input logic clk,
    output logic q
);
    logic fast, lock;
    PLLA #(
        .FCLKIN("50"),
        .IDIV_SEL(1),
        .FBDIV_SEL(1),
        .MDIV_SEL(20),
        .ODIV0_SEL(10),
        .CLKOUT0_EN("TRUE")
    ) pll (
        .CLKIN(clk),
        .CLKFB(1'b0),
        .RESET(1'b0),
        .PLLPWD(1'b0),
        .RESET_I(1'b0),
        .RESET_O(1'b0),
        .PSSEL(3'd0),
        .PSDIR(1'b0),
        .PSPULSE(1'b0),
        .SSCPOL(1'b0),
        .SSCON(1'b0),
        .SSCMDSEL(7'd0),
        .SSCMDSEL_FRAC(3'd0),
        .MDCLK(1'b0),
        .MDOPC(2'd0),
        .MDAINC(1'b0),
        .MDWDI(8'd0),
        .CLKOUT0(fast),
        .LOCK(lock)
    );

    reg [7:0] rom [0:2047];
    integer i;
    initial for (i = 0; i < 2048; i = i + 1)
        rom[i] = 8'h5b ^ i[7:0] ^ i[10:3];

    logic [10:0] address = 0;
    logic [7:0] data;
    always_ff @(posedge fast) begin
        address <= address + 1'b1;
        data    <= rom[address];
    end
    assign q = lock & data[address[2:0]];
endmodule
