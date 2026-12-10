// rPLL with internal feedback and `CLKFB` tied low, as the Gowin IP generator
// emits it, clocking a toggle flop on the Tang Nano 9K.
module top (
    input  wire clk,
    output wire led
);
    wire clkout, lock;
    rPLL #(
        .FCLKIN("27"),
        .IDIV_SEL(3),
        .FBDIV_SEL(9),
        .ODIV_SEL(8),
        .DEVICE("GW1NR-9C")
    ) u_pll (
        .CLKIN(clk),
        .CLKFB(1'b0),
        .RESET(1'b0),
        .RESET_P(1'b0),
        .FBDSEL(6'b0),
        .IDSEL(6'b0),
        .ODSEL(6'b0),
        .PSDA(4'b0),
        .DUTYDA(4'b0),
        .FDLY(4'b0),
        .CLKOUT(clkout),
        .LOCK(lock)
    );
    reg q = 1'b0;
    always @(posedge clkout) q <= ~q;
    assign led = q & lock;
endmodule
