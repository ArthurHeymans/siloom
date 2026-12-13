// Exercise all four BSRAM address quadrants and the separate init frames.
module top(input wire clk, output reg [7:0] led);
    reg [10:0] addr;
    reg [7:0] rom [0:2047];
    integer i;
    initial for (i = 0; i < 2048; i = i + 1)
        rom[i] = 8'ha7 ^ i[7:0] ^ i[10:3];
    always @(posedge clk) begin
        addr <= addr + 1'b1;
        led <= rom[addr];
    end
endmodule
