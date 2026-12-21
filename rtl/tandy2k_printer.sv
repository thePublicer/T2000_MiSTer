//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Printer port strobe one-shot + virtual Centronics printer
//
//  The board turns the falling edge of 8255A PC7 (OBF* in Mode 1) into a
//  ~1.5 us strobe with a 74LS123 (U24). The virtual printer accepts the byte
//  at the end of the strobe, stays busy for ~50 us and then acknowledges it
//  with a ~5 us low pulse on ACK*.
//
//  Printed bytes go to a mounted file (MiSTer hps_io virtual drive 4). The HPS
//  cannot make a mounted file longer, so the file has a fixed size, starts out
//  as all zeros and is filled from the front:
//    - On mount, the file is searched backwards for the last sector in use, and
//      printing goes on in the sector after it. Nothing is overwritten.
//    - A sector is written when it is full, or padded with zeros once nothing
//      has been printed for FLUSH_CLKS.
//    - A full or read-only file reads as a printer without paper.
//  With no file mounted the printer is always ready and the bytes are dropped.
//============================================================================

`default_nettype none

module tandy2k_printer #(
    parameter int STROBE_CLKS = 84,     // 1.5 us @ 56.000 MHz
    parameter int BUSY_CLKS   = 2800,   // 50 us, including the ACK* pulse
    parameter int ACK_CLKS    = 280,    // 5 us
    parameter int FLUSH_CLKS  = 112000000 // 2 s
) (
    input  logic        clk,
    input  logic        reset,          // Resets the port side only, not the file

    input  logic        pc7,            // 8255A PC7: strobe on the falling edge
    input  logic [7:0]  data,           // Printer data lines

    output logic        ack_n,
    output logic        busy,
    output logic        paper_out,

    output logic        out_valid,      // 1-clk pulse: out_data holds an accepted byte
    output logic [7:0]  out_data,

    // MiSTer hps_io virtual disk 4 (BLKSZ=2 = 512 B sectors)
    input  logic        img_mounted,
    input  logic        img_readonly,
    input  logic [63:0] img_size,
    output logic [31:0] sd_lba,
    output logic        sd_rd,
    output logic        sd_wr,
    input  logic        sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din,
    input  logic        sd_buff_wr
);

    // =========================================================================
    // Port side
    // =========================================================================
    logic        pc7_prev;
    logic [6:0]  strobe_cnt;
    logic [11:0] busy_cnt;
    logic        saving;        // File side is reading or writing a sector
    logic        hold;          // File side cannot take a byte
    wire         in_byte = (strobe_cnt != 7'd0) || (busy_cnt != 12'd0);

    assign busy  = in_byte || hold;
    assign ack_n = !((busy_cnt != 12'd0) && (busy_cnt <= 12'(ACK_CLKS)));

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            pc7_prev   <= 1'b1;
            strobe_cnt <= 7'd0;
            busy_cnt   <= 12'd0;
            out_valid  <= 1'b0;
            out_data   <= 8'h00;
        end else begin
            pc7_prev  <= pc7;
            out_valid <= 1'b0;

            // ACK* waits while the byte's sector is being written
            if ((busy_cnt != 12'd0) && !(saving && (busy_cnt == 12'(ACK_CLKS + 1))))
                busy_cnt <= busy_cnt - 12'd1;

            if (strobe_cnt > 7'd1) begin
                strobe_cnt <= strobe_cnt - 7'd1;
                out_data   <= data;
            end else if (strobe_cnt == 7'd1) begin
                if (!hold) begin
                    strobe_cnt <= 7'd0;
                    out_valid  <= 1'b1;
                    busy_cnt   <= 12'(BUSY_CLKS);
                end
            end else if (pc7_prev && !pc7 && !in_byte) begin
                strobe_cnt <= 7'(STROBE_CLKS);
            end
        end
    end

    // =========================================================================
    // File side (keeps running through a CPU reset)
    // =========================================================================
    typedef enum logic [2:0] {
        ST_IDLE,
        ST_SCAN,        // Start reading the sector before sd_lba
        ST_SCAN_RD,
        ST_WR
    } state_t;

    state_t      state    = ST_IDLE;
    logic        mounted  = 1'b0;
    logic        readonly = 1'b0;
    logic [31:0] sectors  = 32'd0;
    logic [31:0] lba      = 32'd0;
    logic        rd = 1'b0, wr = 1'b0;
    logic        used     = 1'b0;       // Sector read by the scan is not all zeros
    logic [9:0]  fill     = 10'd0;      // Bytes in the sector buffer
    logic        dirty    = 1'b0;
    logic [27:0] idle_cnt = 28'd0;

    assign sd_lba    = lba;
    assign sd_rd     = rd;
    assign sd_wr     = wr;
    assign paper_out = mounted && (state == ST_IDLE) && (readonly || (lba >= sectors));
    // out_valid: the byte that is just arriving may fill the sector
    assign saving    = (state != ST_IDLE) || out_valid;
    assign hold      = saving || paper_out;

    logic [7:0] buffer [0:511];
    logic [7:0] buf_q;
    logic       pad_q;
    always_ff @(posedge clk) begin
        if (out_valid && mounted)
            buffer[fill[8:0]] <= out_data;
        buf_q <= buffer[sd_buff_addr];
        pad_q <= ({1'b0, sd_buff_addr} >= fill);
    end
    assign sd_buff_din = pad_q ? 8'h00 : buf_q;

    always_ff @(posedge clk) begin
        case (state)
            ST_IDLE: begin
                if (out_valid && mounted) begin
                    fill     <= fill + 10'd1;
                    dirty    <= 1'b1;
                    idle_cnt <= 28'(FLUSH_CLKS);
                    if (fill == 10'd511) begin
                        wr    <= 1'b1;
                        state <= ST_WR;
                    end
                end else if (dirty) begin
                    if (idle_cnt != 28'd0) begin
                        idle_cnt <= idle_cnt - 28'd1;
                    end else if (!in_byte) begin // Never while a byte is on its way
                        wr    <= 1'b1;
                        state <= ST_WR;
                    end
                end
            end

            ST_SCAN: begin
                if (lba == 32'd0) begin
                    state <= ST_IDLE;   // Nothing printed yet
                end else if (!sd_ack) begin
                    lba   <= lba - 32'd1;
                    used  <= 1'b0;
                    rd    <= 1'b1;
                    state <= ST_SCAN_RD;
                end
            end

            ST_SCAN_RD: begin
                if (sd_ack) begin
                    rd <= 1'b0;
                    if (sd_buff_wr && (sd_buff_dout != 8'h00))
                        used <= 1'b1;
                end else if (!rd) begin
                    if (used) begin
                        lba   <= lba + 32'd1;
                        state <= ST_IDLE;
                    end else begin
                        state <= ST_SCAN;
                    end
                end
            end

            ST_WR: begin
                if (sd_ack) begin
                    wr <= 1'b0;
                end else if (!wr) begin
                    dirty <= 1'b0;
                    state <= ST_IDLE;
                    if (fill == 10'd512) begin
                        fill <= 10'd0;
                        lba  <= lba + 32'd1;
                    end
                end
            end

            default: state <= ST_IDLE;
        endcase

        if (img_mounted) begin
            mounted  <= (img_size != 64'd0);
            readonly <= img_readonly;
            sectors  <= img_size[40:9];
            lba      <= img_size[40:9];
            fill     <= 10'd0;
            dirty    <= 1'b0;
            rd       <= 1'b0;
            wr       <= 1'b0;
            state    <= (img_size != 64'd0 && !img_readonly) ? ST_SCAN : ST_IDLE;
        end
    end

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = &{1'b0, img_size[63:41]};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule
