// The example of docs/proving.md: a FIFO whose oldest byte is always visible.
//
// The RAM has a registered read port, so a byte written into an empty FIFO,
// or while the last one is read, takes a shortcut around the RAM. Up to
// NUM - 2 entries are used.
`default_nettype none

module fifo #(
    parameter WIDTH = 8,
    parameter NUM = 16
) (
    input wire clk,
    input wire reset,
    output reg space_available,
    input wire [WIDTH-1:0] write_data,
    input wire write_strobe,
    output wire data_available,
    output wire more_available,
    output wire [WIDTH-1:0] read_data,
    input wire read_strobe
);
    localparam BITS = $clog2(NUM);

    reg [WIDTH-1:0] ram [0:NUM-1];
    reg [BITS-1:0] rd_ptr, wr_ptr;
    reg [BITS:0] count;
    reg [WIDTH-1:0] from_ram, shortcut;
    reg use_shortcut;

    wire [BITS-1:0] next_rd_ptr = rd_ptr + {{(BITS-1){1'b0}}, read_strobe};
    wire [BITS:0] next_count = count + {{BITS{1'b0}}, write_strobe} - {{BITS{1'b0}}, read_strobe};

    assign data_available = count != 0;
    assign more_available = count > 1;
    assign read_data = use_shortcut ? shortcut : from_ram;

    always @(posedge clk) begin
        if (reset) begin
            rd_ptr <= 0;
            wr_ptr <= 0;
            count <= 0;
            space_available <= 0;
        end else begin
            if (write_strobe) begin
                ram[wr_ptr] <= write_data;
                wr_ptr <= wr_ptr + 1'b1;
            end
            rd_ptr <= next_rd_ptr;
            count <= next_count;
            space_available <= next_count < NUM - 2;
            from_ram <= ram[next_rd_ptr];
            shortcut <= write_data;
            use_shortcut <= write_strobe && (count == 0 || (count == 1 && read_strobe));
        end
    end
endmodule
