// Four iCE40 block RAMs, one per clock-polarity variant and per port width
// (READ_MODE/WRITE_MODE 0..3), each with initial contents. Exercises the
// independent BRAM decode of `siloom ice40 --verify`.
module bram4 (
    input  wire       clk,
    input  wire       we,
    input  wire [3:0] din,
    output wire [3:0] dout
);
    reg [10:0] addr = 11'd0;
    always @(posedge clk) addr <= addr + 11'd1;

    wire [15:0] wdata = {din, ~din, din ^ addr[3:0], din & addr[7:4]};
    wire [15:0] rd0, rd1, rd2, rd3;

    // 256 x 16, byte mask from logic, read clock enable from a pin.
    SB_RAM40_4K #(
        .WRITE_MODE(0),
        .READ_MODE(0),
        .INIT_0(256'h0123456789abcdef_fedcba9876543210_0f1e2d3c4b5a6978_8796a5b4c3d2e1f0),
        .INIT_7(256'hdeadbeef_00000000_cafef00d_00000000_00000000_12345678_00000000_80000001)
    ) ram_pp (
        .RDATA(rd0),
        .RCLK(clk), .RCLKE(din[3]), .RE(1'b1), .RADDR({3'b000, ~addr[7:0]}),
        .WCLK(clk), .WCLKE(1'b1), .WE(we), .WADDR({3'b000, addr[7:0]}),
        .MASK({8'h00, {8{din[0]}}}), .WDATA(wdata)
    );

    // 512 x 8, negative-edge write clock.
    SB_RAM40_4KNW #(
        .WRITE_MODE(1),
        .READ_MODE(1),
        .INIT_3(256'h55aa55aa_00ff00ff_0f0f0f0f_33333333_cccccccc_f0f0f0f0_ff00ff00_aa55aa55)
    ) ram_pn (
        .RDATA(rd1),
        .RCLK(clk), .RCLKE(1'b1), .RE(we), .RADDR({2'b00, addr[8:0]}),
        .WCLKN(clk), .WCLKE(din[1]), .WE(we), .WADDR({2'b00, ~addr[8:0]}),
        .MASK(16'h0000), .WDATA(wdata)
    );

    // 1024 x 4, negative-edge read clock.
    SB_RAM40_4KNR #(
        .WRITE_MODE(2),
        .READ_MODE(2),
        .INIT_F(256'h1)
    ) ram_np (
        .RDATA(rd2),
        .RCLKN(clk), .RCLKE(1'b1), .RE(1'b1), .RADDR({1'b0, addr[9:0]}),
        .WCLK(clk), .WCLKE(1'b1), .WE(~we), .WADDR({1'b0, addr[9:2], din[1:0]}),
        .MASK(16'h0000), .WDATA(wdata)
    );

    // 2048 x 2, both clocks on the negative edge.
    SB_RAM40_4KNRNW #(
        .WRITE_MODE(3),
        .READ_MODE(3),
        .INIT_8(256'h8000000000000000000000000000000000000000000000000000000000000000)
    ) ram_nn (
        .RDATA(rd3),
        .RCLKN(clk), .RCLKE(1'b1), .RE(1'b1), .RADDR(addr),
        .WCLKN(clk), .WCLKE(1'b1), .WE(we & din[2]), .WADDR(~addr),
        .MASK(16'h0000), .WDATA(wdata)
    );

    assign dout[0] = ^rd0;
    assign dout[1] = rd1[14] ^ rd1[12] ^ rd1[10] ^ rd1[8] ^ rd1[6] ^ rd1[4] ^ rd1[2] ^ rd1[0];
    assign dout[2] = rd2[13] ^ rd2[9] ^ rd2[5] ^ rd2[1];
    assign dout[3] = rd3[11] ^ rd3[3];
endmodule
