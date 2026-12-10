// A register declared [4:1]: its Q net top.q[i] is HDL bit q[i].
module top (
    input  wire       clk,
    input  wire [4:1] d,
    output reg  [4:1] q
);
    always_ff @(posedge clk) q <= d;
endmodule
