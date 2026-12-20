//============================================================================
//  1984 / 1986 Mindset Personal Computer - MiSTer FPGA Core
//  DE10-Nano HPS DDR3 System RAM Adapter (64-bit Avalon-MM to 16-bit Bus)
//
//  Maps 1 MB Mindset physical space (0x00000 - 0xFFFFF) to physical DDR3
//  0x3000_0000 - 0x300F_FFFF via MiSTer's sysmem_lite.ram1 (DDRAM_*):
//    - 0x00000 - 0x7FFFF : 512 KB System RAM
//    - 0x80000 - 0x9FFFF : 128 KB Front Cart 1 ROM / pure NVRAM
//    - 0xC0000 - 0xDFFFF : 128 KB Front Cart 2 ROM / pure NVRAM
//  saving M10K BRAM blocks on Cyclone V 5CSEBA6U23I7.
//
//  Features:
//    - Single-clock synchronous operation (DDRAM_CLK = clk_sys)
//    - 1-line (64-bit qword) write-through read cache for 1-cycle hits
//    - Byte-lane writes with 64-bit byte enables + cache write-update
//    - Unconditional DDRAM_DOUT_READY sampling (Avalon-MM compliant even when
//      DDRAM_BUSY is asserted)
//    - Clean in-flight transaction draining on soft/ioctl reset (cpu_reset)
//      with 1-deep post-reset pending request capture
//============================================================================

`default_nettype none

module tandy2k_ddram (
    input  logic        clk,
    input  logic        reset,       // Hard FPGA / Avalon-MM reset
    input  logic        cpu_reset,   // Soft / OSD / ioctl_download reset

    // 16-bit synchronous RAM/Cart port
    input  logic        req,
    input  logic [19:1] addr,        // 1 MB word address (0x00000..0xFFFFF)
    input  logic        wr,
    input  logic [1:0]  be,
    input  logic [15:0] wdata,
    output logic [15:0] rdata,
    output logic        ack,

    // MiSTer HPS DDR3 Avalon-MM interface (64-bit qword-addressed)
    input  logic        DDRAM_BUSY,
    output logic [7:0]  DDRAM_BURSTCNT,
    output logic [28:0] DDRAM_ADDR,
    input  logic [63:0] DDRAM_DOUT,
    input  logic        DDRAM_DOUT_READY,
    output logic        DDRAM_RD,
    output logic [63:0] DDRAM_DIN,
    output logic [7:0]  DDRAM_BE,
    output logic        DDRAM_WE
);

    typedef enum logic [1:0] {
        ST_IDLE     = 2'd0,
        ST_RD_ISSUE = 2'd1,
        ST_WR_ISSUE = 2'd2,
        ST_WAIT_RD  = 2'd3
    } state_t;

    state_t      state;
    logic [16:0] qword_addr_r;
    logic [16:0] op_tag;
    logic [1:0]  op_wsel;
    logic [1:0]  op_be;
    logic [15:0] op_wdata;
    logic        aborted;

    // 1-line (64-bit) write-through read cache
    logic        cache_valid;
    logic [16:0] cache_tag;
    logic [63:0] cache_data;

    // 1-deep pending request captured if cpu_reset deasserts while draining
    logic        pend_valid;
    logic [19:1] pend_addr;
    logic        pend_wr;
    logic [1:0]  pend_be;
    logic [15:0] pend_wdata;

    // Physical DDR3 0x3000_0000..0x300F_FFFF (qword addr 0x0600_0000..0x0601_FFFF)
    assign DDRAM_BURSTCNT = 8'd1;
    assign DDRAM_ADDR     = {4'b0011, 8'd0, qword_addr_r};

    function automatic logic [15:0] pick_word(
        input logic [63:0] d,
        input logic [1:0]  wsel
    );
        case (wsel)
            2'd0:    return d[15:0];
            2'd1:    return d[31:16];
            2'd2:    return d[47:32];
            default: return d[63:48];
        endcase
    endfunction

    function automatic logic [7:0] expand_be(
        input logic [1:0] b,
        input logic [1:0] wsel
    );
        case (wsel)
            2'd0:    return {6'b000000, b};
            2'd1:    return {4'b0000,   b, 2'b00};
            2'd2:    return {2'b00,     b, 4'b0000};
            default: return {b, 6'b000000};
        endcase
    endfunction

    function automatic logic [63:0] update_cache_qword(
        input logic [63:0] cur_q,
        input logic [15:0] wd,
        input logic [1:0]  b,
        input logic [1:0]  wsel
    );
        logic [63:0] next_q;
        next_q = cur_q;
        case (wsel)
            2'd0: begin
                if (b[0]) next_q[7:0]   = wd[7:0];
                if (b[1]) next_q[15:8]  = wd[15:8];
            end
            2'd1: begin
                if (b[0]) next_q[23:16] = wd[7:0];
                if (b[1]) next_q[31:24] = wd[15:8];
            end
            2'd2: begin
                if (b[0]) next_q[39:32] = wd[7:0];
                if (b[1]) next_q[47:40] = wd[15:8];
            end
            default: begin
                if (b[0]) next_q[55:48] = wd[7:0];
                if (b[1]) next_q[63:56] = wd[15:8];
            end
        endcase
        return next_q;
    endfunction

    always_ff @(posedge clk) begin
        if (reset) begin
            state        <= ST_IDLE;
            qword_addr_r <= 17'd0;
            op_tag       <= 17'd0;
            op_wsel      <= 2'd0;
            op_be        <= 2'd0;
            op_wdata     <= 16'h0000;
            aborted      <= 1'b0;
            cache_valid  <= 1'b0;
            cache_tag    <= 17'd0;
            cache_data   <= 64'd0;
            pend_valid   <= 1'b0;
            pend_addr    <= 19'd0;
            pend_wr      <= 1'b0;
            pend_be      <= 2'd0;
            pend_wdata   <= 16'h0000;
            rdata        <= 16'h0000;
            ack          <= 1'b0;
            DDRAM_RD     <= 1'b0;
            DDRAM_WE     <= 1'b0;
            DDRAM_BE     <= 8'h00;
            DDRAM_DIN    <= 64'd0;
        end else begin
            ack <= 1'b0;

            if (cpu_reset) begin
                cache_valid <= 1'b0;
                pend_valid  <= 1'b0;
                if (state != ST_IDLE)
                    aborted <= 1'b1;
            end else if ((state != ST_IDLE) && aborted && !pend_valid && req) begin
                pend_valid <= 1'b1;
                pend_addr  <= addr;
                pend_wr    <= wr;
                pend_be    <= be;
                pend_wdata <= wdata;
            end

            case (state)
                ST_IDLE: begin
                    aborted <= 1'b0;
                    if (!cpu_reset && (pend_valid || req)) begin
                        logic [19:1] eff_addr;
                        logic        eff_wr;
                        logic [1:0]  eff_be;
                        logic [15:0] eff_wdata;

                        if (pend_valid) begin
                            eff_addr   = pend_addr;
                            eff_wr     = pend_wr;
                            eff_be     = pend_be;
                            eff_wdata  = pend_wdata;
                            pend_valid <= 1'b0;
                        end else begin
                            eff_addr   = addr;
                            eff_wr     = wr;
                            eff_be     = be;
                            eff_wdata  = wdata;
                        end

                        if (!eff_wr && cache_valid && (cache_tag == eff_addr[19:3])) begin
                            rdata <= pick_word(cache_data, eff_addr[2:1]);
                            ack   <= 1'b1;
                        end else if (eff_wr) begin
                            qword_addr_r <= eff_addr[19:3];
                            op_tag       <= eff_addr[19:3];
                            op_wsel      <= eff_addr[2:1];
                            op_be        <= eff_be;
                            op_wdata     <= eff_wdata;
                            DDRAM_DIN    <= {4{eff_wdata}};
                            DDRAM_BE     <= expand_be(eff_be, eff_addr[2:1]);
                            DDRAM_WE     <= 1'b1;
                            state        <= ST_WR_ISSUE;
                        end else begin
                            qword_addr_r <= eff_addr[19:3];
                            op_tag       <= eff_addr[19:3];
                            op_wsel      <= eff_addr[2:1];
                            DDRAM_BE     <= 8'hFF;
                            DDRAM_RD     <= 1'b1;
                            state        <= ST_RD_ISSUE;
                        end
                    end
                end

                ST_RD_ISSUE: begin
                    if (!DDRAM_BUSY) begin
                        DDRAM_RD <= 1'b0;
                        state    <= ST_WAIT_RD;
                    end
                end

                ST_WAIT_RD: begin
                    // Do NOT gate DDRAM_DOUT_READY by !DDRAM_BUSY per Avalon-MM spec
                    if (DDRAM_DOUT_READY) begin
                        if (!cpu_reset && !aborted) begin
                            cache_valid <= 1'b1;
                            cache_tag   <= op_tag;
                            cache_data  <= DDRAM_DOUT;
                            rdata       <= pick_word(DDRAM_DOUT, op_wsel);
                            ack         <= 1'b1;
                        end
                        aborted <= 1'b0;
                        state   <= ST_IDLE;
                    end
                end

                ST_WR_ISSUE: begin
                    if (!DDRAM_BUSY) begin
                        DDRAM_WE <= 1'b0;
                        if (!cpu_reset && !aborted) begin
                            if (cache_valid && (cache_tag == op_tag))
                                cache_data <= update_cache_qword(cache_data, op_wdata, op_be, op_wsel);
                            ack <= 1'b1;
                        end
                        aborted <= 1'b0;
                        state   <= ST_IDLE;
                    end
                end
            endcase
        end
    end

endmodule
