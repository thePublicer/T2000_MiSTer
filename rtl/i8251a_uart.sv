//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Intel 8251A Universal Synchronous/Asynchronous Receiver/Transmitter
//
//  I/O 0x0010-0x0013 (even bytes: A0 = addr[1]):
//    A0=0: TX/RX Data register
//    A0=1: Status (read) / Mode & Command (write)
//  Interrupts: rxrdy || txrdy -> PIC0 IR2 (SERINT02)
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

    // Baud clock enables (rising edge of 8253 Ch1 OUT when !extclk)
    input  logic       txc_en,
    input  logic       rxc_en,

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
    logic [7:0] mode_reg;
    logic [7:0] cmd_reg;

    // Status flags
    logic       tx_buf_full;
    logic       tx_empty_r;
    logic       rx_rdy_r;
    logic       err_pe;
    logic       err_oe;
    logic       err_fe;

    // TX shift register
    logic [7:0] tx_buf;
    logic [7:0] tx_shift;
    logic       tx_active;
    logic [3:0] tx_bit_cnt;
    logic [5:0] tx_div_cnt;

    // RX shift register
    logic [7:0] rx_buf;
    logic [7:0] rx_shift;
    logic       rx_active;
    logic [3:0] rx_bit_cnt;
    logic [5:0] rx_div_cnt;
    logic       rxd_sync;

    // Baud rate factor from mode_reg[1:0]: 01=1x, 10=16x, 11=64x
    logic [5:0] baud_div;
    always_comb begin
        case (mode_reg[1:0])
            2'b01:   baud_div = 6'd0;
            2'b10:   baud_div = 6'd15;
            2'b11:   baud_div = 6'd63;
            default: baud_div = 6'd15;
        endcase
    end

    // Character length: mode_reg[3:2] -> 5, 6, 7, 8 bits
    logic [3:0] data_bits;
    assign data_bits = 4'd5 + {2'b00, mode_reg[3:2]};

    // Status outputs
    logic tx_en;
    logic rx_en;
    assign tx_en = cmd_reg[0] && !cts_n;
    assign rx_en = cmd_reg[2];

    assign dtr_n = ~cmd_reg[1];
    assign rts_n = ~cmd_reg[5];

    assign rxrdy = rx_rdy_r;
    assign txrdy = !tx_buf_full && tx_en;

    // Status byte (8251A):
    //   bit 0: TXRDY
    //   bit 1: RXRDY
    //   bit 2: TXEMPTY
    //   bit 3: PE
    //   bit 4: OE
    //   bit 5: FE
    //   bit 6: SYNDET/BRKDET
    //   bit 7: DSR (1 = active)
    wire [7:0] status_byte = {
        ~dsr_n,
        1'b0,
        err_fe,
        err_oe,
        err_pe,
        tx_empty_r,
        rx_rdy_r,
        txrdy
    };

    assign rdata = a0 ? status_byte : rx_buf;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            expect_mode <= 1'b1;
            mode_reg    <= 8'h4E; // 8N1, 16x default
            cmd_reg     <= 8'h00;
            tx_buf_full <= 1'b0;
            tx_empty_r  <= 1'b1;
            rx_rdy_r    <= 1'b0;
            err_pe      <= 1'b0;
            err_oe      <= 1'b0;
            err_fe      <= 1'b0;
            tx_buf      <= 8'h00;
            tx_shift    <= 8'hFF;
            tx_active   <= 1'b0;
            tx_bit_cnt  <= 4'd0;
            tx_div_cnt  <= 6'd0;
            txd         <= 1'b1;
            rx_buf      <= 8'h00;
            rx_shift    <= 8'h00;
            rx_active   <= 1'b0;
            rx_bit_cnt  <= 4'd0;
            rx_div_cnt  <= 6'd0;
            rxd_sync    <= 1'b1;
        end else begin
            rxd_sync <= rxd;

            // Host read side-effects
            if (cs_rd && !a0) begin
                rx_rdy_r <= 1'b0;
            end

            // Host writes
            if (cs_wr) begin
                if (!a0) begin
                    tx_buf      <= wdata;
                    tx_buf_full <= 1'b1;
                    tx_empty_r  <= 1'b0;
                end else begin
                    if (expect_mode) begin
                        mode_reg    <= wdata;
                        expect_mode <= 1'b0;
                    end else begin
                        if (wdata[6]) begin
                            // Internal reset command (IR)
                            expect_mode <= 1'b1;
                            cmd_reg     <= 8'h00;
                            tx_buf_full <= 1'b0;
                            tx_empty_r  <= 1'b1;
                            tx_active   <= 1'b0;
                            txd         <= 1'b1;
                            rx_rdy_r    <= 1'b0;
                            rx_active   <= 1'b0;
                            err_pe      <= 1'b0;
                            err_oe      <= 1'b0;
                            err_fe      <= 1'b0;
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

            // TX engine
            if (txc_en) begin
                if (!tx_active) begin
                    if (tx_buf_full && tx_en) begin
                        tx_shift    <= tx_buf;
                        tx_buf_full <= 1'b0;
                        tx_active   <= 1'b1;
                        tx_bit_cnt  <= 4'd0;
                        tx_div_cnt  <= baud_div;
                        txd         <= 1'b0; // Start bit
                    end else begin
                        txd        <= cmd_reg[3] ? 1'b0 : 1'b1; // Send break or mark
                        tx_empty_r <= !tx_buf_full;
                    end
                end else begin
                    if (tx_div_cnt != 6'd0) begin
                        tx_div_cnt <= tx_div_cnt - 6'd1;
                    end else begin
                        tx_div_cnt <= baud_div;
                        if (tx_bit_cnt < data_bits) begin
                            txd        <= tx_shift[0];
                            tx_shift   <= {1'b1, tx_shift[7:1]};
                            tx_bit_cnt <= tx_bit_cnt + 4'd1;
                        end else if (tx_bit_cnt == data_bits) begin
                            txd        <= 1'b1; // Stop bit
                            tx_bit_cnt <= tx_bit_cnt + 4'd1;
                        end else begin
                            tx_active  <= 1'b0;
                            tx_empty_r <= !tx_buf_full;
                        end
                    end
                end
            end

            // RX engine
            if (rxc_en && rx_en) begin
                if (!rx_active) begin
                    if (!rxd_sync) begin
                        // Start bit detected: wait half bit period
                        rx_active  <= 1'b1;
                        rx_bit_cnt <= 4'd0;
                        rx_div_cnt <= {1'b0, baud_div[5:1]};
                        rx_shift   <= 8'h00;
                    end
                end else begin
                    if (rx_div_cnt != 6'd0) begin
                        rx_div_cnt <= rx_div_cnt - 6'd1;
                    end else begin
                        rx_div_cnt <= baud_div;
                        if (rx_bit_cnt == 4'd0) begin
                            // Verify start bit still low
                            if (rxd_sync)
                                rx_active <= 1'b0;
                            else
                                rx_bit_cnt <= 4'd1;
                        end else if (rx_bit_cnt <= data_bits) begin
                            rx_shift   <= {rxd_sync, rx_shift[7:1]};
                            rx_bit_cnt <= rx_bit_cnt + 4'd1;
                        end else begin
                            // Stop bit
                            rx_active <= 1'b0;
                            if (!rxd_sync)
                                err_fe <= 1'b1;
                            if (rx_rdy_r)
                                err_oe <= 1'b1;
                            rx_buf   <= rx_shift;
                            rx_rdy_r <= 1'b1;
                        end
                    end
                end
            end
        end
    end

endmodule
