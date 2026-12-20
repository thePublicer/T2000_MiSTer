//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Clock / Mouse Adapter (I/O 0x02FC-0x02FF, PIC1 IR2 = RATINT12)
//
//  Matches MAME tandy2k.cpp clkmouse_r/clkmouse_w & SAB3019 RTC:
//    Offset 0 (0x02FC): Data read/write (LIFO response buffer / command bytes)
//    Offset 2 (0x02FE): Status read (bits 5:4 = ~buttons[1:0], bit 0 = data ready)
//                       Command execute write (0x01=Set RTC, 0x02=Read RTC,
//                                              0x08=IRQ cfg, 0x20=40Hz poll)
//    Offset 3 (0x02FF): Reset & clear IRQ
//============================================================================

`default_nettype none

module tandy2k_clkmouse #(
    parameter int CLK_HZ = 56000000
) (
    input  logic        clk,
    input  logic        reset,

    // Host register bus (1-clk strobes)
    input  logic        cs_rd,
    input  logic        cs_wr,
    input  logic [1:0]  addr,       // 0..3 -> 0x02FC..0x02FF
    input  logic [7:0]  wdata,
    output logic [7:0]  rdata,

    // MiSTer PS/2 mouse & BCD RTC
    input  logic [24:0] ps2_mouse,  // [24]=strobe, [23:16]=dy, [15:8]=dx, [5]=sy, [4]=sx, [1:0]=btn
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [64:0] rtc,        // MiSTer hps_io BCD RTC ([55:0]: dow,yr,mon,day,hr,min,sec)
    /* verilator lint_on UNUSEDSIGNAL */

    output logic        mouse_irq   // -> PIC1 IR2 (RATINT12)
);

    localparam int DIV_1MS  = CLK_HZ / 1000;
    localparam int DIV_40HZ = CLK_HZ / 40;
    localparam int DIV_1HZ  = CLK_HZ;

    // Command / response LIFO buffer (matches MAME m_clkmouse_cmd[8])
    logic [7:0]  cmd_buf [0:7];
    logic [3:0]  cmd_cnt;
    logic [1:0]  irq_mask;          // bit 0 = MO_IRQ, bit 1 = BT_IRQ
    logic        poll_40hz_en;
    logic        irq_r;

    // Delayed IRQ timer (1 ms between multi-byte response reads)
    logic        delay_active;
    logic [19:0] delay_cnt;
    logic [21:0] poll_cnt;

    // Mouse accumulator
    logic        mouse_strobe_prev;
    logic [1:0]  mouse_btn;         // [0]=left, [1]=right (active high internally)
    logic [1:0]  mouse_btn_prev;
    logic signed [15:0] dx_acc;
    logic signed [15:0] dy_acc;

    // SAB3019-compatible 4-register RTC (reg0=sec, reg1=min, reg2=hr, reg3=day)
    logic [6:0]  rtc_reg [0:3];
    logic        rtc_toggle_prev;
    logic [25:0] sec_cnt;

    assign mouse_irq = irq_r;

    // Combinational readback
    always_comb begin
        case (addr)
            2'd0: rdata = (cmd_cnt != 4'd0) ? cmd_buf[cmd_cnt - 4'd1] : 8'h00;
            2'd2: rdata = {2'b00, ~mouse_btn[1], ~mouse_btn[0], 3'b000, (cmd_cnt != 4'd0)};
            default: rdata = 8'h00;
        endcase
    end

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            for (int i = 0; i < 8; i++)
                cmd_buf[i] <= 8'h00;
            cmd_cnt           <= 4'd0;
            irq_mask          <= 2'b00;
            poll_40hz_en      <= 1'b0;
            irq_r             <= 1'b0;
            delay_active      <= 1'b0;
            delay_cnt         <= 20'd0;
            poll_cnt          <= 22'd0;
            mouse_strobe_prev <= 1'b0;
            mouse_btn         <= 2'b00;
            mouse_btn_prev    <= 2'b00;
            dx_acc            <= 16'sd0;
            dy_acc            <= 16'sd0;
            rtc_reg[0]        <= 7'h40;
            rtc_reg[1]        <= 7'h00;
            rtc_reg[2]        <= 7'h00;
            rtc_reg[3]        <= 7'h01;
            rtc_toggle_prev   <= 1'b0;
            sec_cnt           <= 26'd0;
        end else begin
            logic mouse_event;
            logic btn_changed;
            logic moved;

            mouse_strobe_prev <= ps2_mouse[24];
            mouse_event        = (ps2_mouse[24] != mouse_strobe_prev);
            btn_changed        = 1'b0;
            moved              = 1'b0;

            // Sync RTC from MiSTer hps_io whenever rtc[64] toggles
            if (rtc[64] != rtc_toggle_prev) begin
                rtc_toggle_prev <= rtc[64];
                rtc_reg[0]      <= {1'b1, rtc[5:0]};   // seconds + running flag
                rtc_reg[1]      <= rtc[14:8];          // minutes
                rtc_reg[2]      <= rtc[22:16];         // hours
                rtc_reg[3]      <= rtc[30:24];         // day
            end else begin
                if (sec_cnt >= (DIV_1HZ - 1)) begin
                    sec_cnt <= 26'd0;
                    if (rtc_reg[0][5:0] == 6'h59)
                        rtc_reg[0][5:0] <= 6'h00;
                    else if (rtc_reg[0][3:0] == 4'h9)
                        rtc_reg[0][5:0] <= {rtc_reg[0][5:4] + 2'd1, 4'h0};
                    else
                        rtc_reg[0][3:0] <= rtc_reg[0][3:0] + 4'd1;
                end else begin
                    sec_cnt <= sec_cnt + 26'd1;
                end
            end

            // Accumulate PS/2 mouse deltas and button changes
            if (mouse_event) begin
                logic signed [15:0] step_x, step_y;
                step_x = {{8{ps2_mouse[4]}}, ps2_mouse[15:8]};
                step_y = -{{8{ps2_mouse[5]}}, ps2_mouse[23:16]}; // PS/2 Y is inverted
                dx_acc         <= dx_acc + step_x;
                dy_acc         <= dy_acc + step_y;
                mouse_btn_prev <= mouse_btn;
                mouse_btn      <= ps2_mouse[1:0];
                btn_changed     = (ps2_mouse[1:0] != mouse_btn);
                moved           = (step_x != 16'sd0) || (step_y != 16'sd0);
            end

            // Multi-byte response 1 ms IRQ delay
            if (delay_active) begin
                if (delay_cnt == 20'd0) begin
                    delay_active <= 1'b0;
                    irq_r        <= 1'b1;
                end else begin
                    delay_cnt <= delay_cnt - 20'd1;
                end
            end

            // 40 Hz periodic mouse packet ('A')
            if (poll_40hz_en) begin
                if (poll_cnt >= (DIV_40HZ - 1)) begin
                    poll_cnt   <= 22'd0;
                    cmd_buf[4] <= 8'h41; // 'A'
                    cmd_buf[3] <= dx_acc[7:0];
                    cmd_buf[2] <= dx_acc[15:8];
                    cmd_buf[1] <= dy_acc[7:0];
                    cmd_buf[0] <= dy_acc[15:8];
                    cmd_cnt    <= 4'd5;
                    dx_acc     <= 16'sd0;
                    dy_acc     <= 16'sd0;
                    irq_r      <= 1'b1;
                end else begin
                    poll_cnt <= poll_cnt + 22'd1;
                end
            end else begin
                poll_cnt <= 22'd0;
            end

            // Event-driven mouse IRQ ('B' or 'M') when idle
            if (mouse_event && (cmd_cnt == 4'd0) && (irq_mask != 2'b00)) begin
                if (irq_mask[1] && btn_changed) begin
                    cmd_buf[0] <= 8'h42; // 'B'
                    cmd_cnt    <= 4'd1;
                    irq_r      <= 1'b1;
                end else if (irq_mask[0] && moved) begin
                    cmd_buf[4] <= 8'h4D; // 'M'
                    cmd_buf[3] <= dx_acc[7:0];
                    cmd_buf[2] <= dx_acc[15:8];
                    cmd_buf[1] <= dy_acc[7:0];
                    cmd_buf[0] <= dy_acc[15:8];
                    cmd_cnt    <= 4'd5;
                    dx_acc     <= 16'sd0;
                    dy_acc     <= 16'sd0;
                    irq_r      <= 1'b1;
                end
            end

            // Host reads
            if (cs_rd && (addr == 2'd0)) begin
                if (cmd_cnt != 4'd0) begin
                    cmd_cnt <= cmd_cnt - 4'd1;
                    irq_r   <= 1'b0;
                    if (cmd_cnt > 4'd1) begin
                        delay_active <= 1'b1;
                        delay_cnt    <= 20'(DIV_1MS);
                    end
                end
            end

            // Host writes
            if (cs_wr) begin
                case (addr)
                    2'd0: begin
                        irq_r <= 1'b0;
                        if (cmd_cnt < 4'd8) begin
                            cmd_buf[cmd_cnt[2:0]] <= wdata;
                            cmd_cnt               <= cmd_cnt + 4'd1;
                        end
                    end

                    2'd2: begin
                        logic [7:0] c0;
                        c0 = (cmd_cnt == 4'd0) ? wdata : cmd_buf[0];
                        if (cmd_cnt < 4'd8)
                            cmd_buf[cmd_cnt[2:0]] <= wdata;

                        case (c0)
                            8'h01: begin // Set RTC
                                rtc_reg[3] <= cmd_buf[1][6:0];
                                rtc_reg[2] <= cmd_buf[2][6:0];
                                rtc_reg[1] <= cmd_buf[3][6:0];
                                rtc_reg[0] <= wdata[6:0] | 7'h40;
                                cmd_cnt    <= 4'd0;
                            end
                            8'h02: begin // Read RTC
                                cmd_buf[4] <= 8'h52; // 'R'
                                cmd_buf[3] <= {1'b0, rtc_reg[3]};
                                cmd_buf[2] <= {1'b0, rtc_reg[2]};
                                cmd_buf[1] <= {1'b0, rtc_reg[1]};
                                cmd_buf[0] <= {1'b0, rtc_reg[0]};
                                cmd_cnt    <= 4'd5;
                            end
                            8'h08: begin // Configure mouse IRQ
                                irq_mask[0] <= (cmd_buf[1] != 8'h00);
                                irq_mask[1] <= (wdata != 8'h00);
                                cmd_cnt     <= 4'd0;
                            end
                            8'h20: begin // Configure 40 Hz polling
                                poll_40hz_en <= (wdata != 8'h00);
                                cmd_cnt      <= 4'd0;
                            end
                            default: begin
                                cmd_cnt <= 4'd0;
                            end
                        endcase
                    end

                    2'd3: begin
                        irq_r        <= 1'b0;
                        delay_active <= 1'b0;
                        cmd_cnt      <= 4'd0;
                        irq_mask     <= 2'b00;
                        poll_40hz_en <= 1'b0;
                        dx_acc       <= 16'sd0;
                        dy_acc       <= 16'sd0;
                    end

                    default: ;
                endcase
            end
        end
    end

endmodule
