// Ports whose HDL ranges are not `[N-1:0]`: PCF `a[0]` names HDL bit a[0].
module top (
    input  wire [0:1] a,
    input  wire [4:1] b,
    output wire [1:0] y,
    output wire [0:3] z
);
    assign y = a;
    assign z = b ^ {a, a};
endmodule
