module top (
    input  wire clk,
    output reg [3:0] cnt
);
    always @(posedge clk) begin
        cnt <= cnt + 4'd1;
    end
endmodule
