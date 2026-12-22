//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Keyboard Controller (PS/2 Set-2 -> Tandy 2000 HLE Scancode Translator)
//
//  Matches MAME tandy2k.cpp tandy2kb_hle_device:
//    - Translates MiSTer ps2_key[10:0] ({strobe, press, ext, scancode[7:0]})
//      into Tandy 2000 8-bit make/break scancodes (bit 7 = 1 for break)
//  Per Technical Reference 7.6 (Key Code Chart), beyond a 1:1 key translation:
//    - CAPS and NUM LOCK are alternate action: one press sends make, the next sends break
//    - PC Pause/Break sends BREAK (54h), make and break together as PS/2 gives no release
//    - A key held for 1 s repeats about 11 times a second, except SHIFT, CTRL, CAPS, ENTER and
//      NUM LOCK. MiSTer sends no repeats for this core; any that do arrive are ignored
//    - CAPS and NUM LOCK have lights that follow their alternate action state
//    - PC keypad + - * / keys, missing on the Tandy, send the main keys that type the same character
//    - PC \ | ` ~ keys send the keypad 7 4 2 8 codes that carry those symbols
//    - Enabled by enable_w[0] (KBEN)
//    - Latches scancode into kbdin and raises kbd_irq -> PIC1 IR0 (KBDINT10)
//    - Cleared when CPU reads PPI Port B (0x0052) with pb_sel == KBDINEN (01)
//============================================================================

`default_nettype none

module tandy2k_kbd #(
    parameter int CLK_HZ = 56000000
) (
    input  logic        clk,
    input  logic        reset,

    input  logic        kben,           // enable_w[0]: keyboard enable
    input  logic        kbint_clr,      // 1-clk pulse when CPU reads 0x0052 in KBDINEN
    input  logic [10:0] ps2_key,        // MiSTer hps_io ps2_key
    input  logic        osd_open,       // Key releases are not sent while the OSD is open: stop repeating

    output logic [7:0]  kbdin,          // Current scancode visible on PPI Port B
    output logic        kbd_irq,        // -> PIC1 IR0 (KBDINT10)
    output logic        led_caps,
    output logic        led_num
);

    // 32-entry scancode FIFO
    logic [7:0] fifo [0:31];
    logic [4:0] wr_ptr, rd_ptr;
    logic [5:0] count;

    // Scancodes of one key event waiting to enter the FIFO (up to 3, seq[0] first)
    logic [7:0] seq [0:2];
    logic [1:0] seq_n;

    // Key state
    logic       caps_held, num_held;    // Key physically down (to ignore typematic repeats)
    logic       caps_on, num_on;        // Alternate action state (1 = make sent last)
    logic       lshift, rshift;
    logic [7:0] bsl_code, grv_code;     // Code sent for a held \ or ` key (0 = not held)

    localparam int REPEAT_DELAY_CLKS = CLK_HZ;             // 1 s
    localparam int REPEAT_CLKS       = CLK_HZ / 1000 * 88; // 88 ms (specified as 66 to 111 ms)

    // Most recent key pressed and still down: the one that repeats
    logic       last_down;
    logic [8:0] last_key;
    logic [$clog2(REPEAT_DELAY_CLKS + 1)-1:0] rep_cnt;

    logic       prev_strobe;
    logic       irq_r;
    logic [7:0] kbdin_r;

    assign kbdin   = kbdin_r;
    assign kbd_irq = irq_r;
    assign led_caps = caps_on;
    assign led_num  = num_on;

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
                8'h4A: ps2_to_tandy2k = 8'h35; // Keypad / (as main /)
                8'h14: ps2_to_tandy2k = 8'h1D; // Right Ctrl
                8'h11: ps2_to_tandy2k = 8'h38; // Right Alt
                8'h7C: ps2_to_tandy2k = 8'h37; // Print Screen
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
                8'h7C: ps2_to_tandy2k = 8'h09; // Keypad * (as Shift+8)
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
                8'h7B: ps2_to_tandy2k = 8'h0C; // KP - (as main -)
                8'h79: ps2_to_tandy2k = 8'h0D; // KP + (as Shift+=)
                8'h71: ps2_to_tandy2k = 8'h56; // KP .
                8'h78: ps2_to_tandy2k = 8'h59; // F11
                8'h07: ps2_to_tandy2k = 8'h5A; // F12
                default: ps2_to_tandy2k = 8'h00;
            endcase
        end
    endfunction

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            wr_ptr      <= 5'd0;
            rd_ptr      <= 5'd0;
            count       <= 6'd0;
            seq_n       <= 2'd0;
            seq[0]      <= 8'h00;
            seq[1]      <= 8'h00;
            seq[2]      <= 8'h00;
            caps_held   <= 1'b0;
            num_held    <= 1'b0;
            caps_on     <= 1'b0;
            num_on      <= 1'b0;
            lshift      <= 1'b0;
            rshift      <= 1'b0;
            bsl_code    <= 8'h00;
            grv_code    <= 8'h00;
            last_down   <= 1'b0;
            last_key    <= 9'h000;
            rep_cnt     <= '0;
            prev_strobe <= 1'b0;
            irq_r       <= 1'b0;
            kbdin_r     <= 8'h00;
        end else begin
            logic key_ev, accept, push_en, pop_en;
            logic real_ev, rep_ev, repeats;
            logic press, shift, is_sym, is_calc;
            logic [8:0] key;
            logic [7:0] code;

            prev_strobe <= ps2_key[10];
            // A second press of a key that is already down is a repeat from the PC keyboard
            real_ev = (ps2_key[10] != prev_strobe) &&
                      !(ps2_key[9] && last_down && (ps2_key[8:0] == last_key));
            case (last_key)
                9'h012, 9'h059, 9'h014, 9'h114, 9'h058, 9'h077, 9'h05A, 9'h15A: repeats = 1'b0;
                default: repeats = 1'b1;
            endcase
            // Repeat only once the CPU has taken the previous code, so repeats never queue up
            rep_ev = last_down && repeats && (rep_cnt == '0) && !osd_open && !real_ev &&
                     kben && (seq_n == 2'd0) && (count == 6'd0) && !irq_r;
            key_ev = real_ev | rep_ev;
            press  = rep_ev | ps2_key[9];
            key    = rep_ev ? last_key : ps2_key[8:0];
            shift  = lshift | rshift;
            accept = kben && (seq_n == 2'd0) && (count <= 6'd28); // Room for a 3-code event

            push_en = (seq_n != 2'd0);
            pop_en  = (!irq_r) && (count != 6'd0) && !kbint_clr;

            if (push_en) begin
                seq[0] <= seq[1];
                seq[1] <= seq[2];
                seq_n  <= seq_n - 2'd1;
            end

            if (rep_cnt != '0) rep_cnt <= rep_cnt - 1'b1;
            if (rep_ev) rep_cnt <= $bits(rep_cnt)'(REPEAT_CLKS);
            if (osd_open) begin
                last_down <= 1'b0;
            end else if (real_ev && press) begin
                last_down <= (key != 9'h177) && (key != 9'h17E); // Pause has no release on PS/2
                last_key  <= key;
                rep_cnt   <= $bits(rep_cnt)'(REPEAT_DELAY_CLKS);
            end else if (real_ev && (key == last_key)) begin
                last_down <= 1'b0;
            end

            if (key_ev) begin
                is_sym  = 1'b0;
                is_calc = 1'b0;
                code   = ps2_to_tandy2k(key[8], key[7:0]);

                case (key)
                    9'h012: lshift <= press;
                    9'h059: rshift <= press;
                    9'h058: begin // Caps Lock: alternate action
                        caps_held <= press;
                        if (!press || caps_held)
                            code = 8'h00;
                        else if (accept)
                            caps_on <= !caps_on;
                    end
                    9'h077: begin // Num Lock: alternate action
                        num_held <= press;
                        if (!press || num_held)
                            code = 8'h00;
                        else if (accept)
                            num_on <= !num_on;
                    end
                    9'h05D: begin // \ |
                        is_sym   = 1'b1;
                        code     = (bsl_code != 8'h00) ? bsl_code : (shift ? 8'h4B : 8'h47);
                        bsl_code <= press ? code : 8'h00;
                    end
                    9'h00E: begin // ` ~
                        is_sym   = 1'b1;
                        code     = (grv_code != 8'h00) ? grv_code : (shift ? 8'h48 : 8'h50);
                        grv_code <= press ? code : 8'h00;
                    end
                    9'h079, 9'h07B, 9'h07C, 9'h14A: is_calc = 1'b1; // Keypad + - * /
                    default: ;
                endcase

                if (accept) begin
                    if ((key == 9'h177) || (key == 9'h17E)) begin
                        // Pause / Ctrl+Pause -> BREAK
                        if (press) begin
                            seq[0] <= 8'h54;
                            seq[1] <= 8'hD4;
                            seq_n  <= 2'd2;
                        end
                    end else if (is_sym && press && (num_on != shift)) begin
                        // Keypad would give a digit: flip Num Lock around the key to get the symbol
                        seq[0] <= {num_on, 7'h45};
                        seq[1] <= code;
                        seq[2] <= {!num_on, 7'h45};
                        seq_n  <= 2'd3;
                    end else if (is_calc && press && (shift != (key == 9'h079 || key == 9'h07C))) begin
                        // Only + and * need Shift on the main keys: flip it around the key
                        seq[0] <= !shift ? 8'h2A : lshift ? 8'hAA : 8'hB6;
                        seq[1] <= code;
                        seq[2] <= !shift ? 8'hAA : lshift ? 8'h2A : 8'h36;
                        seq_n  <= 2'd3;
                    end else if (code != 8'h00) begin
                        seq[0] <= ((key == 9'h058) ? caps_on : (key == 9'h077) ? num_on : !press)
                                ? (code | 8'h80) : code;
                        seq_n  <= 2'd1;
                    end
                end
            end

            if (!kben) begin
                wr_ptr <= 5'd0;
                rd_ptr <= 5'd0;
                count  <= 6'd0;
                seq_n  <= 2'd0;
                irq_r  <= 1'b0;
            end else begin
                if (kbint_clr) begin
                    irq_r <= 1'b0;
                end else if (pop_en) begin
                    kbdin_r <= fifo[rd_ptr];
                    rd_ptr  <= rd_ptr + 5'd1;
                    irq_r   <= 1'b1;
                end

                if (push_en) begin
                    fifo[wr_ptr] <= seq[0];
                    wr_ptr       <= wr_ptr + 5'd1;
                end

                case ({push_en, pop_en})
                    2'b10:   count <= count + 6'd1;
                    2'b01:   count <= count - 6'd1;
                    default: ;
                endcase
            end
        end
    end

endmodule
