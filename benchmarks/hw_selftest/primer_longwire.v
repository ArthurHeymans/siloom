// The last stage of the Johnson counter tracks phase[9] delayed one cycle.
// A stuck-high enable shifts twice as fast and latches a failure too.
module top(input clk, output uart_tx);
wire [256:0] x;
wire ce;
reg [9:0] phase = 0;
reg expected = 0, failed = 0;
always @(posedge clk) begin
    phase <= phase + 1'b1;
    expected <= phase[9];
    failed <= failed | (expected ^ x[256]);
end
DFF source (.CLK(clk), .D(phase[0]), .Q(ce));
assign x[0] = ~x[256];
// Hold TX idle for six extra bit times between 115200 8N1 frames.
// A receiver attached mid-stream can otherwise lock onto a data edge.
reg [7:0] divider = 0;
reg [3:0] bit_index = 0;
reg [9:0] frame = 10'h3ff;
always @(posedge clk) begin
    if (divider == 233) begin
        divider <= 0;
        if (bit_index == 15) begin
            bit_index <= 0;
            frame <= {1'b1, failed ? 8'h45 : 8'h4c, 1'b0};
        end else begin
            bit_index <= bit_index + 1'b1;
            frame <= {1'b1, frame[9:1]};
        end
    end else divider <= divider + 1'b1;
end
assign uart_tx = frame[0];
// ENABLE_BANK
endmodule
