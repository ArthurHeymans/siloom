// Ports whose svlang packed bounds are not one bit per index: Yosys names
// their bits [N-1:0]. A 1-bit [7:7] port keeps its index.
typedef logic [3:0] nib_t;
typedef logic [0:0] bit_t;

module top (
    input  nib_t [0:1] e,
    input  nib_t [4:1] f,
    input  bit_t [0:3] b,
    input  wire  [7:7] g,
    output logic [4:0] o
);
    // Each input bit flips its own nonzero 5-bit pattern, so swapping any
    // two input pins changes o.
    wire [28:0] x = {g, b, f, e};
    always_comb begin
        o = '0;
        for (int i = 0; i < 29; i++) if (x[i]) o = o ^ 5'(i + 1);
    end
endmodule
