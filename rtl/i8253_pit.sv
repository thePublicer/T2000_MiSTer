//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Intel 8253 Programmable Interval Timer (PIT)
//
//  I/O 0x0040-0x0047 (word-aligned even bytes: A[2:1] = 0..3):
//    Ch 0 (1.0 MHz = 16 MHz / 16): Speaker tone generator (gate = enable[2])
//    Ch 1 (2.0 MHz = 16 MHz / 8) : 8251A internal baud clock (gate = enable[4])
//    Ch 2 (2.0 MHz = 16 MHz / 8) : DRAM refresh pulse (gate = enable[4])
//============================================================================

`default_nettype none

module i8253_pit (
    input  logic       clk,
    input  logic       reset,

    // Host register bus (1-clk strobes)
    input  logic       cs_rd,
    input  logic       cs_wr,
    input  logic [1:0] addr,        // 0=Ch0, 1=Ch1, 2=Ch2, 3=Control
    input  logic [7:0] wdata,
    output logic [7:0] rdata,

    // Per-channel clock enables and gates
    input  logic [2:0] clk_en,
    input  logic [2:0] gate,

    // Channel outputs
    output logic [2:0] out
);

    logic [15:0] cnt       [0:2];
    logic [15:0] reload    [0:2];
    logic [15:0] latch_val [0:2];
    logic [2:0]  latched;
    logic [1:0]  rw_mode   [0:2]; // 1=LSB, 2=MSB, 3=LSB+MSB
    logic [2:0]  mode      [0:2];
    logic [2:0]  bcd;
    logic [2:0]  rd_hi;
    logic [2:0]  wr_hi;
    logic [2:0]  loaded;
    logic [2:0]  running;
    logic [2:0]  gate_prev;
    logic [2:0]  gate_rise_pend;
    logic [2:0]  odd_clk;       // Mode 3 with an odd count: one more clock in the high half
    logic [2:0]  out_r;

    assign out = out_r;

    // Combinational readback
    always_comb begin
        if (addr == 2'd3) begin
            rdata = 8'hFF;
        end else begin
            logic [15:0] val;
            val = latched[addr] ? latch_val[addr] : cnt[addr];
            case (rw_mode[addr])
                2'd1:    rdata = val[7:0];
                2'd2:    rdata = val[15:8];
                default: rdata = rd_hi[addr] ? val[15:8] : val[7:0];
            endcase
        end
    end

    // Helper: decrement counter (binary or BCD)
    function automatic logic [15:0] dec_cnt(input logic [15:0] v, input logic is_bcd);
        if (!is_bcd) begin
            dec_cnt = v - 16'd1;
        end else begin
            logic [3:0] d0, d1, d2, d3;
            d0 = v[3:0];
            d1 = v[7:4];
            d2 = v[11:8];
            d3 = v[15:12];
            if (d0 != 4'd0) begin
                d0 = d0 - 4'd1;
            end else begin
                d0 = 4'd9;
                if (d1 != 4'd0) begin
                    d1 = d1 - 4'd1;
                end else begin
                    d1 = 4'd9;
                    if (d2 != 4'd0) begin
                        d2 = d2 - 4'd1;
                    end else begin
                        d2 = 4'd9;
                        d3 = (d3 != 4'd0) ? (d3 - 4'd1) : 4'd9;
                    end
                end
            end
            dec_cnt = {d3, d2, d1, d0};
        end
    endfunction

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            for (int c = 0; c < 3; c++) begin
                cnt[c]            <= 16'h0000;
                reload[c]         <= 16'h0000;
                latch_val[c]      <= 16'h0000;
                latched[c]        <= 1'b0;
                rw_mode[c]        <= 2'd3;
                mode[c]           <= 3'd0;
                bcd[c]            <= 1'b0;
                rd_hi[c]          <= 1'b0;
                wr_hi[c]          <= 1'b0;
                loaded[c]         <= 1'b0;
                running[c]        <= 1'b0;
                gate_prev[c]      <= 1'b0;
                gate_rise_pend[c] <= 1'b0;
                odd_clk[c]        <= 1'b0;
                out_r[c]          <= 1'b1;
            end
        end else begin
            gate_prev <= gate;

            // Per-channel counting
            for (int c = 0; c < 3; c++) begin
                logic gate_rise;
                gate_rise = gate_rise_pend[c] || (gate[c] && !gate_prev[c]);

                if (gate[c] && !gate_prev[c])
                    gate_rise_pend[c] <= 1'b1;
                else if (!gate[c] || clk_en[c])
                    gate_rise_pend[c] <= 1'b0;

                // Gate low forces OUT=1 in modes 2 and 3
                if (!gate[c] && (mode[c][1:0] == 2'd2 || mode[c][1:0] == 2'd3))
                    out_r[c] <= 1'b1;

                if (clk_en[c] && loaded[c]) begin
                    case (mode[c][1:0])
                        2'd0: begin
                            // Mode 0: Interrupt on Terminal Count
                            if (running[c] && gate[c]) begin
                                logic [15:0] nxt;
                                nxt    = dec_cnt(cnt[c], bcd[c]);
                                cnt[c] <= nxt;
                                if (nxt == 16'd0)
                                    out_r[c] <= 1'b1;
                            end
                        end

                        2'd1: begin
                            // Mode 1: Hardware Retriggerable One-Shot
                            if (gate_rise) begin
                                cnt[c]     <= reload[c];
                                out_r[c]   <= 1'b0;
                                running[c] <= 1'b1;
                            end else if (running[c]) begin
                                logic [15:0] nxt;
                                nxt    = dec_cnt(cnt[c], bcd[c]);
                                cnt[c] <= nxt;
                                if (nxt == 16'd0)
                                    out_r[c] <= 1'b1;
                            end
                        end

                        2'd2: begin
                            // Mode 2: Rate Generator
                            if (gate_rise) begin
                                cnt[c]     <= reload[c];
                                out_r[c]   <= 1'b1;
                                running[c] <= 1'b1;
                            end else if (gate[c] && running[c]) begin
                                if (cnt[c] == 16'd1) begin
                                    cnt[c]   <= reload[c];
                                    out_r[c] <= 1'b1;
                                end else begin
                                    logic [15:0] nxt;
                                    nxt    = dec_cnt(cnt[c], bcd[c]);
                                    cnt[c] <= nxt;
                                    if (nxt == 16'd1)
                                        out_r[c] <= 1'b0;
                                end
                            end
                        end

                        2'd3: begin
                            // Mode 3: Square Wave Generator
                            if (gate_rise) begin
                                cnt[c]     <= {reload[c][15:1], 1'b0};
                                odd_clk[c] <= reload[c][0];
                                out_r[c]   <= 1'b1;
                                running[c] <= 1'b1;
                            end else if (gate[c] && running[c]) begin
                                if (odd_clk[c]) begin
                                    odd_clk[c] <= 1'b0;
                                end else if (cnt[c] <= 16'd2 && cnt[c] != 16'd0) begin
                                    out_r[c]   <= ~out_r[c];
                                    cnt[c]     <= {reload[c][15:1], 1'b0};
                                    odd_clk[c] <= reload[c][0] && !out_r[c];
                                end else begin
                                    cnt[c] <= dec_cnt(dec_cnt(cnt[c], bcd[c]), bcd[c]);
                                end
                            end
                        end
                    endcase
                end
            end

            // Host read side-effects (advance LSB/MSB toggle & clear latch)
            if (cs_rd && addr != 2'd3) begin
                if (rw_mode[addr] == 2'd3) begin
                    if (rd_hi[addr]) begin
                        rd_hi[addr]   <= 1'b0;
                        latched[addr] <= 1'b0;
                    end else begin
                        rd_hi[addr]   <= 1'b1;
                    end
                end else begin
                    latched[addr] <= 1'b0;
                end
            end

            // Host writes
            if (cs_wr) begin
                if (addr == 2'd3) begin
                    // Control word
                    logic [1:0] sc;
                    sc = wdata[7:6];
                    if (sc != 2'd3) begin
                        if (wdata[5:4] == 2'd0) begin
                            // Counter latch command
                            if (!latched[sc]) begin
                                latch_val[sc] <= cnt[sc];
                                latched[sc]   <= 1'b1;
                                rd_hi[sc]     <= 1'b0;
                            end
                        end else begin
                            rw_mode[sc] <= wdata[5:4];
                            mode[sc]    <= wdata[3:1];
                            bcd[sc]     <= wdata[0];
                            rd_hi[sc]   <= 1'b0;
                            wr_hi[sc]   <= 1'b0;
                            latched[sc] <= 1'b0;
                            loaded[sc]  <= 1'b0;
                            running[sc] <= 1'b0;
                            odd_clk[sc] <= 1'b0;
                            out_r[sc]   <= (wdata[3:1] == 3'd0) ? 1'b0 : 1'b1;
                        end
                    end
                end else begin
                    // Channel count load
                    case (rw_mode[addr])
                        2'd1: begin // LSB only
                            reload[addr]  <= {8'h00, wdata};
                            cnt[addr]     <= {8'h00, wdata};
                            loaded[addr]  <= 1'b1;
                            running[addr] <= (mode[addr][1:0] != 2'd1);
                            if (mode[addr][1:0] == 2'd0)
                                out_r[addr] <= 1'b0;
                        end
                        2'd2: begin // MSB only
                            reload[addr]  <= {wdata, 8'h00};
                            cnt[addr]     <= {wdata, 8'h00};
                            loaded[addr]  <= 1'b1;
                            running[addr] <= (mode[addr][1:0] != 2'd1);
                            if (mode[addr][1:0] == 2'd0)
                                out_r[addr] <= 1'b0;
                        end
                        default: begin // LSB then MSB
                            if (!wr_hi[addr]) begin
                                reload[addr][7:0] <= wdata;
                                wr_hi[addr]       <= 1'b1;
                                if (mode[addr][1:0] == 2'd0) begin
                                    running[addr] <= 1'b0;
                                    out_r[addr]   <= 1'b0;
                                end
                            end else begin
                                reload[addr][15:8] <= wdata;
                                cnt[addr]          <= {wdata, reload[addr][7:0]};
                                wr_hi[addr]        <= 1'b0;
                                loaded[addr]       <= 1'b1;
                                running[addr]      <= (mode[addr][1:0] != 2'd1);
                            end
                        end
                    endcase
                end
            end
        end
    end

endmodule
