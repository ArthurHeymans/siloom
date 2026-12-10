// Yosys-inferred 512x8 block RAM without initial contents (synth_ice40
// writes its INIT_* rows as all `x`). Same ports as bram4.sv.
module bram_infer (
    input  wire       clk,
    input  wire       we,
    input  wire [3:0] din,
    output wire [3:0] dout
);
    reg [8:0] wa = 9'd0, ra = 9'd0;
    reg [7:0] mem [0:511];
    reg [7:0] q;
    always @(posedge clk) begin
        wa <= wa + 9'd3;
        ra <= ra + 9'd1;
        if (we) mem[wa] <= {din, ~din};
        q <= mem[ra];
    end
    assign dout = q[7:4] ^ q[3:0];
endmodule
