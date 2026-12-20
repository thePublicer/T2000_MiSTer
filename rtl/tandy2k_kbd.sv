//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Keyboard Controller (PS/2 Set-2 -> Tandy 2000 HLE Scancode Translator)
//
//  Matches MAME tandy2k.cpp tandy2kb_hle_device:
//    - Translates MiSTer ps2_key[10:0] ({strobe, press, ext, scancode[7:0]})
//      into Tandy 2000 8-bit make/break scancodes (bit 7 = 1 for break)
//    - Enabled by enable_w[0] (KBEN)
//    - Latches scancode into kbdin and raises kbd_irq -> PIC1 IR0 (KBDINT10)
//    - Cleared when CPU reads PPI Port B (0x0052) with pb_sel == KBDINEN (01)
//============================================================================

`default_nettype none

module tandy2k_kbd (
    input  logic        clk,
    input  logic        reset,

    input  logic        kben,           // enable_w[0]: keyboard enable
    input  logic        kbint_clr,      // 1-clk pulse when CPU reads 0x0052 in KBDINEN
    input  logic [10:0] ps2_key,        // MiSTer hps_io ps2_key

    output logic [7:0]  kbdin,          // Current scancode visible on PPI Port B
    output logic        kbd_irq         // -> PIC1 IR0 (KBDINT10)
);

    // 16-entry scancode FIFO
    logic [7:0] fifo [0:15];
    logic [3:0] wr_ptr, rd_ptr;
    logic [4:0] count;

    logic       prev_strobe;
    logic       irq_r;
    logic [7:0] kbdin_r;

    assign kbdin   = kbdin_r;
    assign kbd_irq = irq_r;

    // PS/2 Set-2 to Tandy 2000 scancode lookup (7-bit base; bit 7 = break)
    function automatic logic [7:0] ps2_to_tandy2k(input logic ext, input logic [7:0] sc);
        if (ext) begin
            case (sc)
                8'h75: ps2_to_tandy2k = 8'h29; // Cursor Up
                8'h6B: ps2_to_tandy2k = 8'h2B; // Cursor Left
                8'h72: ps2_to_tandy2k = 8'h4A; // Cursor Down
                8'h74: ps2_to_tandy2k = 8'h4E; // Cursor Right
                8'h6C: ps2_to_tandy2k = 8'h58; // Home
                8'h70: ps2_to_tandy2k = 8'h55; // Insert
                8'h71: ps2_to_tandy2k = 8'h53; // Delete
                8'h7D: ps2_to_tandy2k = 8'h49; // PgUp
                8'h7A: ps2_to_tandy2k = 8'h51; // PgDn
                8'h69: ps2_to_tandy2k = 8'h4F; // End
                8'h5A: ps2_to_tandy2k = 8'h57; // Keypad Enter
                8'h4A: ps2_to_tandy2k = 8'h35; // Keypad /
                8'h14: ps2_to_tandy2k = 8'h1D; // Right Ctrl
                8'h11: ps2_to_tandy2k = 8'h38; // Right Alt
                default: ps2_to_tandy2k = 8'h00;
            endcase
        end else begin
            case (sc)
                8'h76: ps2_to_tandy2k = 8'h01; // Esc
                8'h16: ps2_to_tandy2k = 8'h02; // 1
                8'h1E: ps2_to_tandy2k = 8'h03; // 2
                8'h26: ps2_to_tandy2k = 8'h04; // 3
                8'h25: ps2_to_tandy2k = 8'h05; // 4
                8'h2E: ps2_to_tandy2k = 8'h06; // 5
                8'h36: ps2_to_tandy2k = 8'h07; // 6
                8'h3D: ps2_to_tandy2k = 8'h08; // 7
                8'h3E: ps2_to_tandy2k = 8'h09; // 8
                8'h46: ps2_to_tandy2k = 8'h0A; // 9
                8'h45: ps2_to_tandy2k = 8'h0B; // 0
                8'h4E: ps2_to_tandy2k = 8'h0C; // -
                8'h55: ps2_to_tandy2k = 8'h0D; // =
                8'h66: ps2_to_tandy2k = 8'h0E; // Backspace
                8'h0D: ps2_to_tandy2k = 8'h0F; // Tab
                8'h15: ps2_to_tandy2k = 8'h10; // Q
                8'h1D: ps2_to_tandy2k = 8'h11; // W
                8'h24: ps2_to_tandy2k = 8'h12; // E
                8'h2D: ps2_to_tandy2k = 8'h13; // R
                8'h2C: ps2_to_tandy2k = 8'h14; // T
                8'h35: ps2_to_tandy2k = 8'h15; // Y
                8'h3C: ps2_to_tandy2k = 8'h16; // U
                8'h43: ps2_to_tandy2k = 8'h17; // I
                8'h44: ps2_to_tandy2k = 8'h18; // O
                8'h4D: ps2_to_tandy2k = 8'h19; // P
                8'h54: ps2_to_tandy2k = 8'h1A; // [
                8'h5B: ps2_to_tandy2k = 8'h1B; // ]
                8'h5A: ps2_to_tandy2k = 8'h1C; // Enter
                8'h14: ps2_to_tandy2k = 8'h1D; // Left Ctrl
                8'h1C: ps2_to_tandy2k = 8'h1E; // A
                8'h1B: ps2_to_tandy2k = 8'h1F; // S
                8'h23: ps2_to_tandy2k = 8'h20; // D
                8'h2B: ps2_to_tandy2k = 8'h21; // F
                8'h34: ps2_to_tandy2k = 8'h22; // G
                8'h33: ps2_to_tandy2k = 8'h23; // H
                8'h3B: ps2_to_tandy2k = 8'h24; // J
                8'h42: ps2_to_tandy2k = 8'h25; // K
                8'h4B: ps2_to_tandy2k = 8'h26; // L
                8'h4C: ps2_to_tandy2k = 8'h27; // ;
                8'h52: ps2_to_tandy2k = 8'h28; // '
                8'h12: ps2_to_tandy2k = 8'h2A; // Left Shift
                8'h1A: ps2_to_tandy2k = 8'h2C; // Z
                8'h22: ps2_to_tandy2k = 8'h2D; // X
                8'h21: ps2_to_tandy2k = 8'h2E; // C
                8'h2A: ps2_to_tandy2k = 8'h2F; // V
                8'h32: ps2_to_tandy2k = 8'h30; // B
                8'h31: ps2_to_tandy2k = 8'h31; // N
                8'h3A: ps2_to_tandy2k = 8'h32; // M
                8'h41: ps2_to_tandy2k = 8'h33; // ,
                8'h49: ps2_to_tandy2k = 8'h34; // .
                8'h4A: ps2_to_tandy2k = 8'h35; // /
                8'h59: ps2_to_tandy2k = 8'h36; // Right Shift
                8'h7C: ps2_to_tandy2k = 8'h37; // Keypad *
                8'h11: ps2_to_tandy2k = 8'h38; // Left Alt
                8'h29: ps2_to_tandy2k = 8'h39; // Space
                8'h58: ps2_to_tandy2k = 8'h3A; // Caps Lock
                8'h05: ps2_to_tandy2k = 8'h3B; // F1
                8'h06: ps2_to_tandy2k = 8'h3C; // F2
                8'h04: ps2_to_tandy2k = 8'h3D; // F3
                8'h0C: ps2_to_tandy2k = 8'h3E; // F4
                8'h03: ps2_to_tandy2k = 8'h3F; // F5
                8'h0B: ps2_to_tandy2k = 8'h40; // F6
                8'h83: ps2_to_tandy2k = 8'h41; // F7
                8'h0A: ps2_to_tandy2k = 8'h42; // F8
                8'h01: ps2_to_tandy2k = 8'h43; // F9
                8'h09: ps2_to_tandy2k = 8'h44; // F10
                8'h77: ps2_to_tandy2k = 8'h45; // NumLock
                8'h7E: ps2_to_tandy2k = 8'h46; // Hold (ScrollLock)
                8'h6C: ps2_to_tandy2k = 8'h47; // KP 7
                8'h75: ps2_to_tandy2k = 8'h48; // KP 8
                8'h7D: ps2_to_tandy2k = 8'h49; // KP 9
                8'h6B: ps2_to_tandy2k = 8'h4B; // KP 4
                8'h73: ps2_to_tandy2k = 8'h4C; // KP 5
                8'h74: ps2_to_tandy2k = 8'h4D; // KP 6
                8'h69: ps2_to_tandy2k = 8'h4F; // KP 1
                8'h72: ps2_to_tandy2k = 8'h50; // KP 2
                8'h7A: ps2_to_tandy2k = 8'h51; // KP 3
                8'h70: ps2_to_tandy2k = 8'h52; // KP 0
                8'h7B: ps2_to_tandy2k = 8'h53; // KP -
                8'h79: ps2_to_tandy2k = 8'h55; // KP +
                8'h71: ps2_to_tandy2k = 8'h56; // KP .
                8'h78: ps2_to_tandy2k = 8'h59; // F11
                8'h07: ps2_to_tandy2k = 8'h5A; // F12
                default: ps2_to_tandy2k = 8'h00;
            endcase
        end
    endfunction

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            wr_ptr      <= 4'd0;
            rd_ptr      <= 4'd0;
            count       <= 5'd0;
            prev_strobe <= 1'b0;
            irq_r       <= 1'b0;
            kbdin_r     <= 8'h00;
        end else begin
            logic push_en;
            logic pop_en;
            logic [7:0] base_code;
            logic [7:0] out_code;

            prev_strobe <= ps2_key[10];
            base_code    = ps2_to_tandy2k(ps2_key[8], ps2_key[7:0]);
            out_code     = ps2_key[9] ? base_code : (base_code | 8'h80);

            push_en = kben && (ps2_key[10] != prev_strobe) && (base_code != 8'h00) && (count < 5'd16);
            pop_en  = (!irq_r) && (count != 5'd0);

            if (!kben) begin
                wr_ptr <= 4'd0;
                rd_ptr <= 4'd0;
                count  <= 5'd0;
                irq_r  <= 1'b0;
            end else begin
                if (kbint_clr) begin
                    irq_r <= 1'b0;
                end else if (pop_en) begin
                    kbdin_r <= fifo[rd_ptr];
                    rd_ptr  <= rd_ptr + 4'd1;
                    irq_r   <= 1'b1;
                end

                if (push_en) begin
                    fifo[wr_ptr] <= out_code;
                    wr_ptr       <= wr_ptr + 4'd1;
                end

                case ({push_en, pop_en && !kbint_clr})
                    2'b10:   count <= count + 5'd1;
                    2'b01:   count <= count - 5'd1;
                    default: ;
                endcase
            end
        end
    end

endmodule
