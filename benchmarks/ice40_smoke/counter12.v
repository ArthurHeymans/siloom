module top (
    input  wire clk,
    output reg [11:0] cnt
);
    always @(posedge clk) begin
        cnt <= cnt + 12'd1;
    end
endmodule
