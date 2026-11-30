// Tang Nano 9K (GW1NR-LV9QN88PC6/I5) hardware release-gate self-test.
//
// Exercises:
//   - 27 MHz clock + synchronized active-low button reset (pin 4)
//   - 115200 8N1 UART RX/TX (pins 18/17)
//   - 2048 x 8 synchronous BSRAM (infers Gowin 18Kbit SDPB in siloom-frontend)
//   - Deterministic 4-byte binary challenge-response protocol:
//       PING:  'P' n0   n1  n2  -> 'p' ~n0    ~n1    0x91
//       WR:    'W' ah   al  d   -> 'w' ah&7   al     d
//       RD:    'R' ah   al  00  -> 'r' ah&7   al     mem[{ah[2:0], al}]
//       XOR:   'X' seed b2  b3  -> 'x' seed   b2     rotl8_xor_all(seed)
//       other: op  b1   b2  b3  -> '?' op     b2     b3   (latches err LED)

module tangnano9k_selftest #(
    // 27_000_000 / 115_200 = 234.375 (+0.16% baud error)
    parameter int unsigned CLK_DIV = 234,
    // Partial-frame silence timeout (~195 ms at 27 MHz, overrideable in sim)
    parameter int unsigned IDLE_TIMEOUT_CYCLES = 5_265_000
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       uart_rx,
    output logic       uart_tx,
    output logic [5:0] led
);
    localparam int unsigned HALF_DIV = CLK_DIV / 2;

    // -------------------------------------------------------------------------
    // 2-FF reset synchronizer (active-high internal synchronous reset).
    // Power-on 0s in rst_sync naturally produce a 2-cycle reset pulse.
    // -------------------------------------------------------------------------
    logic [1:0] rst_sync;
    always_ff @(posedge clk) begin
        rst_sync <= {rst_sync[0], rst_n};
    end
    wire rst = ~rst_sync[1];

    // -------------------------------------------------------------------------
    // 2-FF UART RX synchronizer.
    // -------------------------------------------------------------------------
    logic [1:0] rx_sync;
    always_ff @(posedge clk) begin
        if (rst)
            rx_sync <= 2'b11;
        else
            rx_sync <= {rx_sync[0], uart_rx};
    end
    wire rx_in = rx_sync[1];

    // -------------------------------------------------------------------------
    // UART RX (115200 8N1, LSB-first, half-bit start verify, stop-bit check).
    // -------------------------------------------------------------------------
    localparam logic [2:0] RX_IDLE      = 3'd0;
    localparam logic [2:0] RX_START     = 3'd1;
    localparam logic [2:0] RX_DATA      = 3'd2;
    localparam logic [2:0] RX_STOP      = 3'd3;
    localparam logic [2:0] RX_WAIT_HIGH = 3'd4;

    logic [2:0] rx_state;
    logic [7:0] rx_cnt;
    logic [2:0] rx_bit;
    logic [7:0] rx_shift;
    logic [7:0] rx_data;
    logic       rx_valid;

    always_ff @(posedge clk) begin
        if (rst) begin
            rx_state <= RX_IDLE;
            rx_cnt   <= 8'd0;
            rx_bit   <= 3'd0;
            rx_shift <= 8'd0;
            rx_data  <= 8'd0;
            rx_valid <= 1'b0;
        end else begin
            rx_valid <= 1'b0;
            case (rx_state)
                RX_IDLE: begin
                    if (!rx_in) begin
                        rx_state <= RX_START;
                        rx_cnt   <= HALF_DIV[7:0] - 8'd1;
                    end
                end
                RX_START: begin
                    if (rx_cnt == 8'd0) begin
                        if (!rx_in) begin
                            rx_state <= RX_DATA;
                            rx_bit   <= 3'd0;
                            rx_cnt   <= CLK_DIV[7:0] - 8'd1;
                        end else begin
                            rx_state <= RX_IDLE;
                        end
                    end else begin
                        rx_cnt <= rx_cnt - 8'd1;
                    end
                end
                RX_DATA: begin
                    if (rx_cnt == 8'd0) begin
                        rx_shift <= {rx_in, rx_shift[7:1]};
                        rx_cnt   <= CLK_DIV[7:0] - 8'd1;
                        if (rx_bit == 3'd7) begin
                            rx_state <= RX_STOP;
                        end else begin
                            rx_bit <= rx_bit + 3'd1;
                        end
                    end else begin
                        rx_cnt <= rx_cnt - 8'd1;
                    end
                end
                RX_STOP: begin
                    if (rx_cnt == 8'd0) begin
                        if (rx_in) begin
                            rx_data  <= rx_shift;
                            rx_valid <= 1'b1;
                            rx_state <= RX_IDLE;
                        end else begin
                            rx_state <= RX_WAIT_HIGH;
                        end
                    end else begin
                        rx_cnt <= rx_cnt - 8'd1;
                    end
                end
                default: begin // RX_WAIT_HIGH
                    if (rx_in)
                        rx_state <= RX_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // UART TX (115200 8N1, LSB-first, idles high).
    // -------------------------------------------------------------------------
    logic       tx_start;
    logic [7:0] tx_data;
    logic       tx_busy;
    logic [8:0] tx_shift;
    logic [3:0] tx_bit;
    logic [7:0] tx_cnt;

    always_ff @(posedge clk) begin
        if (rst) begin
            uart_tx  <= 1'b1;
            tx_busy  <= 1'b0;
            tx_shift <= 9'h1FF;
            tx_bit   <= 4'd0;
            tx_cnt   <= 8'd0;
        end else if (!tx_busy) begin
            if (tx_start) begin
                uart_tx  <= 1'b0;              // start bit
                tx_shift <= {1'b1, tx_data};   // stop bit + 8 data bits
                tx_bit   <= 4'd9;
                tx_cnt   <= CLK_DIV[7:0] - 8'd1;
                tx_busy  <= 1'b1;
            end
        end else begin
            if (tx_cnt == 8'd0) begin
                if (tx_bit == 4'd0) begin
                    tx_busy <= 1'b0;
                end else begin
                    uart_tx  <= tx_shift[0];
                    tx_shift <= {1'b1, tx_shift[8:1]};
                    tx_bit   <= tx_bit - 4'd1;
                    tx_cnt   <= CLK_DIV[7:0] - 8'd1;
                end
            end else begin
                tx_cnt <= tx_cnt - 8'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2048 x 8 synchronous BSRAM (Gowin 18Kbit SDPB, BIT_WIDTH=8).
    // Depth 2048 > blast_memories_up_to (256), so any inference regression
    // fails elaboration loudly instead of silently blasting to FFs.
    // mem_rdata has no reset and no other assignments so bsram.rs absorbs it.
    // -------------------------------------------------------------------------
    logic [7:0]  mem [0:2047];
    logic [10:0] mem_addr;
    logic [7:0]  mem_wdata;
    logic [7:0]  mem_rdata;
    logic        mem_we;
    logic        mem_re;

    always_ff @(posedge clk) begin
        if (mem_we)
            mem[mem_addr] <= mem_wdata;
    end

    always_ff @(posedge clk) begin
        if (mem_re)
            mem_rdata <= mem[mem_addr];
    end

    // -------------------------------------------------------------------------
    // Challenge-response protocol FSM (8 states, full 3-bit encoding).
    // -------------------------------------------------------------------------
    localparam logic [2:0] S_RECV     = 3'd0;
    localparam logic [2:0] S_EXEC     = 3'd1;
    localparam logic [2:0] S_WR_DONE  = 3'd2;
    localparam logic [2:0] S_RD_WAIT  = 3'd3;
    localparam logic [2:0] S_RD_CAP   = 3'd4;
    localparam logic [2:0] S_XOR_WAIT = 3'd5;
    localparam logic [2:0] S_XOR_STEP = 3'd6;
    localparam logic [2:0] S_TX       = 3'd7;

    logic [2:0]  state;
    logic [1:0]  rx_idx;
    logic [7:0]  cmd0, cmd1, cmd2, cmd3;
    logic [7:0]  resp0, resp1, resp2, resp3;
    logic [1:0]  tx_idx;
    logic        tx_active;
    logic [7:0]  xor_acc;
    logic [22:0] idle_cnt;
    logic [2:0]  cmd_cnt;
    logic        err_flag;
    logic [23:0] heartbeat_cnt;

    wire [7:0] xor_next = {xor_acc[6:0], xor_acc[7]} ^ mem_rdata;

    always_ff @(posedge clk) begin
        if (rst) begin
            state         <= S_RECV;
            rx_idx        <= 2'd0;
            cmd0          <= 8'd0;
            cmd1          <= 8'd0;
            cmd2          <= 8'd0;
            cmd3          <= 8'd0;
            resp0         <= 8'd0;
            resp1         <= 8'd0;
            resp2         <= 8'd0;
            resp3         <= 8'd0;
            tx_idx        <= 2'd0;
            tx_active     <= 1'b0;
            tx_start      <= 1'b0;
            tx_data       <= 8'd0;
            mem_addr      <= 11'd0;
            mem_wdata     <= 8'd0;
            mem_we        <= 1'b0;
            mem_re        <= 1'b0;
            xor_acc       <= 8'd0;
            idle_cnt      <= 23'd0;
            cmd_cnt       <= 3'd0;
            err_flag      <= 1'b0;
            heartbeat_cnt <= 24'd0;
        end else begin
            heartbeat_cnt <= heartbeat_cnt + 24'd1;
            mem_we        <= 1'b0;
            mem_re        <= 1'b0;
            tx_start      <= 1'b0;

            case (state)
                S_RECV: begin
                    if (rx_valid) begin
                        idle_cnt <= 23'd0;
                        case (rx_idx)
                            2'd0: cmd0 <= rx_data;
                            2'd1: cmd1 <= rx_data;
                            2'd2: cmd2 <= rx_data;
                            2'd3: cmd3 <= rx_data;
                        endcase
                        if (rx_idx == 2'd3) begin
                            rx_idx <= 2'd0;
                            state  <= S_EXEC;
                        end else begin
                            rx_idx <= rx_idx + 2'd1;
                        end
                    end else if (rx_idx != 2'd0) begin
                        if (idle_cnt == IDLE_TIMEOUT_CYCLES[22:0] - 23'd1) begin
                            rx_idx   <= 2'd0;
                            idle_cnt <= 23'd0;
                        end else begin
                            idle_cnt <= idle_cnt + 23'd1;
                        end
                    end
                end

                S_EXEC: begin
                    case (cmd0)
                        8'h50: begin // 'P' PING
                            resp0     <= 8'h70; // 'p'
                            resp1     <= ~cmd1;
                            resp2     <= ~cmd2;
                            resp3     <= 8'h91; // protocol version
                            cmd_cnt   <= cmd_cnt + 3'd1;
                            tx_idx    <= 2'd0;
                            tx_active <= 1'b0;
                            state     <= S_TX;
                        end
                        8'h57: begin // 'W' WR
                            mem_addr  <= {cmd1[2:0], cmd2};
                            mem_wdata <= cmd3;
                            mem_we    <= 1'b1;
                            resp0     <= 8'h77; // 'w'
                            resp1     <= {5'd0, cmd1[2:0]};
                            resp2     <= cmd2;
                            resp3     <= cmd3;
                            cmd_cnt   <= cmd_cnt + 3'd1;
                            state     <= S_WR_DONE;
                        end
                        8'h52: begin // 'R' RD
                            mem_addr <= {cmd1[2:0], cmd2};
                            mem_re   <= 1'b1;
                            state    <= S_RD_WAIT;
                        end
                        8'h58: begin // 'X' XOR over all 2048 bytes
                            mem_addr <= 11'd0;
                            mem_re   <= 1'b1;
                            xor_acc  <= cmd1;
                            state    <= S_XOR_WAIT;
                        end
                        default: begin
                            resp0     <= 8'h3F; // '?'
                            resp1     <= cmd0;
                            resp2     <= cmd2;
                            resp3     <= cmd3;
                            err_flag  <= 1'b1;
                            tx_idx    <= 2'd0;
                            tx_active <= 1'b0;
                            state     <= S_TX;
                        end
                    endcase
                end

                S_WR_DONE: begin
                    // mem_we was high during this cycle; write commits at this posedge.
                    tx_idx    <= 2'd0;
                    tx_active <= 1'b0;
                    state     <= S_TX;
                end

                S_RD_WAIT: begin
                    // mem_re was high during this cycle; mem_rdata latches at this posedge.
                    state <= S_RD_CAP;
                end

                S_RD_CAP: begin
                    resp0     <= 8'h72; // 'r'
                    resp1     <= {5'd0, cmd1[2:0]};
                    resp2     <= cmd2;
                    resp3     <= mem_rdata;
                    cmd_cnt   <= cmd_cnt + 3'd1;
                    tx_idx    <= 2'd0;
                    tx_active <= 1'b0;
                    state     <= S_TX;
                end

                S_XOR_WAIT: begin
                    // mem_re was high during this cycle; mem_rdata latches at this posedge.
                    state <= S_XOR_STEP;
                end

                S_XOR_STEP: begin
                    if (mem_addr == 11'd2047) begin
                        resp0     <= 8'h78; // 'x'
                        resp1     <= cmd1;
                        resp2     <= cmd2;
                        resp3     <= xor_next;
                        cmd_cnt   <= cmd_cnt + 3'd1;
                        tx_idx    <= 2'd0;
                        tx_active <= 1'b0;
                        state     <= S_TX;
                    end else begin
                        xor_acc  <= xor_next;
                        mem_addr <= mem_addr + 11'd1;
                        mem_re   <= 1'b1;
                        state    <= S_XOR_WAIT;
                    end
                end

                S_TX: begin
                    if (!tx_active) begin
                        case (tx_idx)
                            2'd0: tx_data <= resp0;
                            2'd1: tx_data <= resp1;
                            2'd2: tx_data <= resp2;
                            2'd3: tx_data <= resp3;
                        endcase
                        tx_start  <= 1'b1;
                        tx_active <= 1'b1;
                    end else if (!tx_start && !tx_busy) begin
                        tx_active <= 1'b0;
                        if (tx_idx == 2'd3) begin
                            state <= S_RECV;
                        end else begin
                            tx_idx <= tx_idx + 2'd1;
                        end
                    end
                end
            endcase
        end
    end

    // Active-low LEDs: {cmd_cnt[2:0], err_flag, uart_busy, heartbeat}
    wire uart_busy = (state != S_RECV) || (rx_idx != 2'd0) || tx_busy;
    assign led = ~{cmd_cnt, err_flag, uart_busy, heartbeat_cnt[23]};
endmodule
