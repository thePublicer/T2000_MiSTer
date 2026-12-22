//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Intel 8251A Universal Synchronous/Asynchronous Receiver/Transmitter
//
//  I/O 0x0010-0x0013 (even bytes: A0 = addr[1]):
//    A0=0: TX/RX Data register
//    A0=1: Status (read) / Mode & Command (write)
//  Interrupts: rxrdy || txrdy -> PIC0 IR2 (SERINT02)
//  Asynchronous mode only, from the Intel data sheet in the Technical Reference
//============================================================================

`default_nettype none

module i8251a_uart (
    input  logic       clk,
    input  logic       reset,

    // Host register bus (1-clk strobes)
    input  logic       cs_rd,
    input  logic       cs_wr,
    input  logic       a0,          // 0=Data, 1=Status/Mode/Command
    input  logic [7:0] wdata,
    output logic [7:0] rdata,

    // Baud clock enables (8253 Ch1 OUT when !extclk)
    input  logic       txc_en,      // Falling edge
    input  logic       rxc_en,      // Rising edge

    // RS-232 serial pins
    input  logic       rxd,
    output logic       txd,
    input  logic       dsr_n,       // Active low (0 = ready)
    input  logic       cts_n,       // Active low (0 = clear to send)
    output logic       dtr_n,
    output logic       rts_n,

    // Interrupt outputs
    output logic       rxrdy,
    output logic       txrdy
);

    // Control state
    logic       expect_mode;
    logic [1:0] sync_left;      // Sync characters still to be written after a synchronous mode word
    logic [7:0] mode_reg;
    logic [7:0] cmd_reg;

    // Error flags
    logic       err_pe;
    logic       err_oe;
    logic       err_fe;

    // Transmitter
    logic [7:0] tx_buf;
    logic       tx_buf_full;
    logic       tx_commit;      // tx_buf will be sent even if TxEN or CTS now goes off
    logic [7:0] tx_shift;
    logic       tx_par;
    logic       tx_active;
    logic [3:0] tx_bit_cnt;     // Bits after the start bit that have been put on TxD
    logic [6:0] tx_div_cnt;

    // Receiver
    logic [7:0] rx_buf;
    logic       rx_rdy_r;
    logic [7:0] rx_shift;
    logic       rx_par;
    logic       rx_active;
    logic [3:0] rx_bit_cnt;     // 0 = checking the start bit
    logic [5:0] rx_div_cnt;
    logic       rxd_meta, rxd_sync;
    logic       rx_idle_high;   // RxD has been high since the last character: a low is now a start bit
    logic       rx_seen_high;   // RxD has been high since reset, so a low line is a break
    logic [10:0] brk_cnt;

    // Baud rate factor from mode_reg[1:0]: 01=1x, 10=16x, 11=64x (00 = synchronous mode: not implemented)
    wire is_async = (mode_reg[1:0] != 2'b00);
    logic [5:0] baud_div;
    always_comb begin
        case (mode_reg[1:0])
            2'b01:   baud_div = 6'd0;
            2'b11:   baud_div = 6'd63;
            default: baud_div = 6'd15;
        endcase
    end

    // Character length: mode_reg[3:2] -> 5, 6, 7, 8 bits
    wire [3:0] data_bits = 4'd5 + {2'b00, mode_reg[3:2]};
    wire       parity_en = mode_reg[4];
    wire       parity_odd = !mode_reg[5];
    wire [3:0] last_bit  = data_bits + {3'd0, parity_en};   // Last bit before the stop bit

    // Stop bits (transmitter only): mode_reg[7:6] = 10 -> 1.5, 11 -> 2, otherwise 1
    logic [6:0] stop_div;
    always_comb begin
        case (mode_reg[7:6])
            2'b10:   stop_div = {1'b0, baud_div} + {2'b00, baud_div[5:1]} + {6'd0, baud_div[0]};
            2'b11:   stop_div = {baud_div, 1'b1};
            default: stop_div = {1'b0, baud_div};
        endcase
    end

    // Break: RxD low for two whole characters (start, data, parity and stop bits)
    logic [10:0] brk_len;
    always_comb begin
        brk_len = {6'd0, last_bit + 4'd2, 1'b0};
        case (mode_reg[1:0])
            2'b01:   ;
            2'b11:   brk_len = brk_len << 6;
            default: brk_len = brk_len << 4;
        endcase
    end
    wire brkdet = is_async && (brk_cnt == brk_len);

    wire tx_en = cmd_reg[0] && !cts_n;
    wire rx_en = cmd_reg[2];

    // A character written while TxEN is on is sent even if TxEN is switched off right after it
    // (Tandy's IO.SYS does this for every character), and so is one waiting when CTS goes off
    wire tx_go = is_async && tx_buf_full && (tx_commit || tx_en);

    // High until there is a character that TxEN allows to be sent
    wire tx_empty = !tx_active && !(tx_buf_full && (tx_commit || cmd_reg[0]));

    assign dtr_n = ~cmd_reg[1];
    assign rts_n = ~cmd_reg[5];

    // The TxRDY pin needs TxEN and CTS; the status bit shows only whether the buffer is empty
    assign rxrdy = rx_rdy_r;
    assign txrdy = !tx_buf_full && tx_en;

    wire [7:0] status_byte = {
        ~dsr_n,         // bit 7: DSR (1 = active)
        brkdet,         // bit 6: BRKDET
        err_fe,         // bit 5: framing error
        err_oe,         // bit 4: overrun error
        err_pe,         // bit 3: parity error
        tx_empty,       // bit 2: TxEMPTY
        rx_rdy_r,       // bit 1: RxRDY
        !tx_buf_full    // bit 0: TxRDY
    };

    assign rdata = a0 ? status_byte : rx_buf;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            expect_mode <= 1'b1;
            sync_left   <= 2'd0;
            mode_reg    <= 8'h4E; // 8N1, 16x default
            cmd_reg     <= 8'h00;
            err_pe      <= 1'b0;
            err_oe      <= 1'b0;
            err_fe      <= 1'b0;
            tx_buf      <= 8'h00;
            tx_buf_full <= 1'b0;
            tx_commit   <= 1'b0;
            tx_shift    <= 8'hFF;
            tx_par      <= 1'b0;
            tx_active   <= 1'b0;
            tx_bit_cnt  <= 4'd0;
            tx_div_cnt  <= 7'd0;
            txd         <= 1'b1;
            rx_buf      <= 8'h00;
            rx_rdy_r    <= 1'b0;
            rx_shift    <= 8'h00;
            rx_par      <= 1'b0;
            rx_active   <= 1'b0;
            rx_bit_cnt  <= 4'd0;
            rx_div_cnt  <= 6'd0;
            rxd_meta    <= 1'b1;
            rxd_sync    <= 1'b1;
            rx_idle_high <= 1'b0;
            rx_seen_high <= 1'b0;
            brk_cnt     <= 11'd0;
        end else begin
            rxd_meta <= rxd;
            rxd_sync <= rxd_meta;

            // Transmitter
            tx_commit <= tx_go;
            if (!tx_active)
                txd <= !cmd_reg[3]; // Mark, or a break
            if (txc_en) begin
                if (tx_active && (tx_div_cnt != 7'd0)) begin
                    tx_div_cnt <= tx_div_cnt - 7'd1;
                end else if (tx_active && (tx_bit_cnt <= last_bit)) begin
                    tx_bit_cnt <= tx_bit_cnt + 4'd1;
                    tx_div_cnt <= {1'b0, baud_div};
                    if (tx_bit_cnt < data_bits) begin
                        txd      <= tx_shift[0];
                        tx_par   <= tx_par ^ tx_shift[0];
                        tx_shift <= {1'b1, tx_shift[7:1]};
                    end else if (tx_bit_cnt < last_bit) begin
                        txd <= tx_par;
                    end else begin
                        txd        <= 1'b1; // Stop bit
                        tx_div_cnt <= stop_div;
                    end
                end else begin
                    // Idle, or the end of the stop bit: the next character follows at once
                    tx_active <= tx_go;
                    if (tx_go) begin
                        tx_shift    <= tx_buf;
                        tx_par      <= parity_odd;
                        tx_buf_full <= 1'b0;
                        tx_commit   <= 1'b0;
                        tx_bit_cnt  <= 4'd0;
                        tx_div_cnt  <= {1'b0, baud_div};
                        txd         <= 1'b0; // Start bit
                    end
                end
            end

            // Host read side-effects
            if (cs_rd && !a0)
                rx_rdy_r <= 1'b0;

            // Receiver
            if (rxd_sync) begin
                rx_idle_high <= 1'b1;
                rx_seen_high <= 1'b1;
            end
            if (rxc_en) begin
                if (rxd_sync) begin
                    brk_cnt <= 11'd0;
                end else if (rx_seen_high && !brkdet) begin
                    brk_cnt <= brk_cnt + 11'd1;
                end

                if (!rx_active) begin
                    if (rx_en && is_async && rx_idle_high && !rxd_sync) begin
                        rx_active  <= 1'b1;
                        rx_par     <= parity_odd;
                        rx_shift   <= 8'h00;
                        // Check the start bit again at its center; at 1x the next clock is already the first data bit
                        rx_bit_cnt <= (baud_div == 6'd0) ? 4'd1 : 4'd0;
                        rx_div_cnt <= {1'b0, baud_div[5:1]};
                    end
                end else if (rx_div_cnt != 6'd0) begin
                    rx_div_cnt <= rx_div_cnt - 6'd1;
                end else begin
                    rx_div_cnt <= baud_div;
                    rx_bit_cnt <= rx_bit_cnt + 4'd1;
                    if (rx_bit_cnt == 4'd0) begin
                        if (rxd_sync) rx_active <= 1'b0; // Noise, not a start bit
                    end else if (rx_bit_cnt <= last_bit) begin
                        rx_par <= rx_par ^ rxd_sync;
                        if (rx_bit_cnt <= data_bits)
                            rx_shift <= {rxd_sync, rx_shift[7:1]};
                    end else begin
                        // Stop bit: only one is checked, whatever the transmitter sends
                        rx_active    <= 1'b0;
                        rx_idle_high <= rxd_sync;
                        if (!rxd_sync)            err_fe <= 1'b1;
                        if (parity_en && rx_par)  err_pe <= 1'b1;
                        if (rx_rdy_r)             err_oe <= 1'b1;
                        rx_buf   <= rx_shift >> (4'd8 - data_bits); // Unused high bits read as 0
                        rx_rdy_r <= 1'b1;
                    end
                end
            end
            if (!rx_en) begin
                rx_active <= 1'b0;
                rx_rdy_r  <= 1'b0;
            end

            // Host writes
            if (cs_wr) begin
                if (!a0) begin
                    tx_buf      <= wdata;
                    tx_buf_full <= 1'b1;
                end else if (expect_mode) begin
                    mode_reg    <= wdata;
                    expect_mode <= 1'b0;
                    sync_left   <= (wdata[1:0] != 2'b00) ? 2'd0 : wdata[7] ? 2'd1 : 2'd2;
                end else if (sync_left != 2'd0) begin
                    sync_left <= sync_left - 2'd1;
                end else if (wdata[6]) begin
                    // Internal reset command (IR)
                    expect_mode  <= 1'b1;
                    cmd_reg      <= 8'h00;
                    tx_buf_full  <= 1'b0;
                    tx_commit    <= 1'b0;
                    tx_active    <= 1'b0;
                    txd          <= 1'b1;
                    rx_rdy_r     <= 1'b0;
                    rx_active    <= 1'b0;
                    rx_idle_high <= 1'b0;
                    rx_seen_high <= 1'b0;
                    brk_cnt      <= 11'd0;
                    err_pe       <= 1'b0;
                    err_oe       <= 1'b0;
                    err_fe       <= 1'b0;
                end else begin
                    cmd_reg <= wdata;
                    if (wdata[4]) begin
                        // Error reset (ER)
                        err_pe <= 1'b0;
                        err_oe <= 1'b0;
                        err_fe <= 1'b0;
                    end
                end
            end
        end
    end

endmodule
