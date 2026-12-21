//============================================================================
//  Tandy 2000 - MiSTer FPGA Core
//  Video Subsystem:
//    - SMC CRT9007 VPAC + Dual CRT9212 Row Buffers + CRT9021B VAC (Text Mode)
//    - 4 KB Programmable Character Generator RAM (CPU 0xF8000-0xFBFFF low byte)
//    - Optional 3-Plane 640x400 8-Color Hi-Res Graphics Board (96 KB VRAM
//      banked into CPU 0xE0000-0xE7FFF via port 0x01A0)
//    - 8-Entry IRGB Color Palette (I/O 0x0180-0x018F)
//    - Address Control Register (I/O 0x0100-0x017F high byte)
//
//  Clocking (from 56.000 MHz clk_sys):
//    - clkspd=0 (640x400, 8 dots/char):  22.400 MHz pixel clock (56 MHz * 2/5)
//    - clkspd=1 (800x400, 10 dots/char): 28.000 MHz pixel clock (56 MHz / 2)
//    - Frame timing: 106 chars/line (80 visible) x 440 scanlines (400 visible)
//============================================================================

`default_nettype none

module tandy2k_video (
    input  logic        clk,            // 56.000 MHz system clock
    input  logic        reset,

    // Monitor: 0 (or 3) = color, 1 = green, 2 = amber
    input  logic [1:0]  monitor_sel,

    // 1 = Hi-Res graphics board fitted. Only changes during reset
    input  logic        hires_board,

    // VPAC (0x0100-0x017F low byte) & Address Control (0x0100-0x017F high byte)
    input  logic        vpac_rd,
    input  logic        vpac_wr,
    input  logic        addr_ctrl_wr,
    input  logic [5:0]  vpac_reg,       // addr[6:1]
    input  logic [7:0]  vpac_wdata,
    input  logic [7:0]  addr_ctrl_wdata,
    output logic [7:0]  vpac_rdata,

    // Palette (0x0180-0x018F) & Hi-Res status (0x0180 R) & Plane select (0x01A0 W)
    input  logic        colpal_wr,
    input  logic [2:0]  colpal_addr,
    input  logic [7:0]  colpal_wdata,
    input  logic        hires_plane_wr,
    input  logic [7:0]  hires_plane_wdata,
    output logic [7:0]  hires_status_rdata,

    // Character Generator RAM CPU port (0xF8000-0xFBFFF, 4 KB, word-aligned low byte)
    input  logic        char_ram_rd,
    input  logic        char_ram_wr,
    input  logic [11:0] char_ram_addr,
    input  logic [7:0]  char_ram_wdata,
    output logic [7:0]  char_ram_rdata,

    // Hi-Res VRAM CPU port (0xE0000-0xE7FFF, 32 KB window into 3x32 KB planes)
    input  logic        hires_req,
    input  logic        hires_wr,
    input  logic [1:0]  hires_be,
    input  logic [14:1] hires_addr,
    input  logic [15:0] hires_wdata,
    output logic [15:0] hires_rdata,
    output logic        hires_ack,

    // Text VRAM DMA fetch port (reads 16-bit char+attr words from main RAM)
    output logic        vram_req,
    output logic [19:1] vram_addr,
    input  logic [15:0] vram_rdata,
    input  logic        vram_ack,

    // Interrupt output -> PIC1 IR1 (VIDINT11)
    output logic        vpac_int,

    // Video output
    output logic        ce_pix,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_hblank,
    output logic        vga_vblank,
    output logic        vga_de
);

    // =========================================================================
    // Constants (matching MAME tandy2k.cpp)
    // =========================================================================
    localparam int CHARS_PER_LINE   = 106;
    localparam int VISIBLE_CHARS    = 80;
    localparam int TOTAL_LINES      = 440;
    localparam int VISIBLE_LINES    = 400;
    localparam int HSYNC_START_CHAR = 86;
    localparam int HSYNC_END_CHAR   = 96;
    localparam int VSYNC_START_LINE = 412;
    localparam int VSYNC_END_LINE   = 416;

    // =========================================================================
    // Address Control, Palette, and Hi-Res Registers
    // =========================================================================
    logic [4:0] vram_base;
    logic       clkspd;     // 0 = 22.4 MHz, 1 = 28.0 MHz
    logic       clkcnt;     // 0 = 10 dots/char, 1 = 8 dots/char
    logic       vidouts;    // Monochrome connector source: 1 = main board text, 0 = expansion card

    logic [3:0] colpal [0:7];
    logic [1:0] hires_bank; // 0,1,2 = plane 0/1/2; 3 = unmapped
    logic [1:0] hires_en;   // 0x01A0 D5:D4. bit 1 (D5) = 1:graphics / 0:9007 text as palette source,
                            // bit 0 (D4) = graphics on/off (off forces plane data to 0 -> palette 08h)

    // Hi-Res status: bit 0=0 (board installed), bit 1=1 (3 planes). Nothing drives the bus without a
    // board, and the boot ROM and MS-DOS take FFh to mean that
    assign hires_status_rdata = hires_board ? 8'h02 : 8'hFF;

    // IRGB -> 8-bit RGB conversion (matches MAME tandy2k_state::IRGB, except color 8)
    // Technical Reference 9.3.3: 1000b (intensity only) is black on the CM-1, which shows 15 colors
    function automatic logic [23:0] irgb_to_rgb24(input logic [3:0] raw);
        logic       i;
        logic [1:0] r2, g2, b2;
        i  = raw[3];
        r2 = {raw[2], i};
        g2 = {raw[1], i};
        b2 = {raw[0], i};
        irgb_to_rgb24 = (raw == 4'h8) ? 24'h000000 : {{4{r2}}, {4{g2}}, {4{b2}}};
    endfunction

    // Brightness of each IRGB color, (77 R + 150 G + 29 B) / 256, for the green and amber monitors
    function automatic logic [7:0] irgb_to_luma(input logic [3:0] raw);
        case (raw)
            4'h0, 4'h8: irgb_to_luma = 8'd0;
            4'h1:       irgb_to_luma = 8'd19;
            4'h2:       irgb_to_luma = 8'd99;
            4'h3:       irgb_to_luma = 8'd118;
            4'h4:       irgb_to_luma = 8'd51;
            4'h5:       irgb_to_luma = 8'd70;
            4'h6:       irgb_to_luma = 8'd150;
            4'h7:       irgb_to_luma = 8'd170;
            4'h9:       irgb_to_luma = 8'd104;
            4'hA:       irgb_to_luma = 8'd184;
            4'hB:       irgb_to_luma = 8'd203;
            4'hC:       irgb_to_luma = 8'd136;
            4'hD:       irgb_to_luma = 8'd155;
            4'hE:       irgb_to_luma = 8'd235;
            default:    irgb_to_luma = 8'd255;
        endcase
    endfunction

    // Palette color as shown by the selected monitor. The tints are sums of shifts, about
    // R:G:B = 0.08:1:0.16 for green and 1:0.69:0.06 for amber
    function automatic logic [23:0] monitor_rgb24(input logic [3:0] raw, input logic [1:0] sel);
        logic [7:0] y;
        y = irgb_to_luma(raw);
        case (sel)
            2'd1:    monitor_rgb24 = {(y >> 4) + (y >> 6), y, (y >> 3) + (y >> 5)};
            2'd2:    monitor_rgb24 = {y, (y >> 1) + (y >> 3) + (y >> 4), y >> 4};
            default: monitor_rgb24 = irgb_to_rgb24(raw);
        endcase
    endfunction

    // =========================================================================
    // CRT9007 VPAC Registers (R00h..R1Ah)
    // =========================================================================
    logic [7:0]  vpac_regs [0:26];
    logic [13:0] table_start;       // {vpac_regs[13][5:0], vpac_regs[12]}
    logic [4:0]  lines_per_row;     // vpac_regs[8][4:0] (default 15 -> 16 lines)
    logic        vpac_started;
    logic        vpac_irq_pend;
    logic        vpac_frame_tmr;
    logic        odd_field;
    logic        in_vretrace;

    wire vpac_ie_vretrace = vpac_regs[26][6]; // R1Ah bit 6: IE_VERTICAL_RETRACE
    wire vpac_ie_frame    = vpac_regs[26][0]; // R1Ah bit 0: IE_FRAME_TIMER
    wire [1:0] addr_mode  = vpac_regs[13][7:6]; // R0Dh[7:6]: 00=Seq, 01=Seq Roll, 10=Contiguous Row Table, 11=Linked List
    wire dma_disable      = vpac_regs[10][7];   // R0Ah[7]: DMA Disable

    assign table_start   = {vpac_regs[13][5:0], vpac_regs[12]};
    assign lines_per_row = (vpac_regs[8][4:0] == 5'd0) ? 5'd15 : vpac_regs[8][4:0];
    assign vpac_int      = vpac_irq_pend;

    // VPAC register readback (matches MAME crt9007.cpp)
    always_comb begin
        case (vpac_reg)
            6'h38:   vpac_rdata = vpac_regs[24]; // VERTICAL_CURSOR (R18h)
            6'h39:   vpac_rdata = vpac_regs[25]; // HORIZONTAL_CURSOR (R19h)
            6'h3A:   vpac_rdata = {vpac_irq_pend, in_vretrace, 3'b000, odd_field, 1'b0, vpac_frame_tmr};
            6'h3B:   vpac_rdata = 8'h00;         // VERTICAL_LIGHT_PEN
            6'h3C:   vpac_rdata = 8'h00;         // HORIZONTAL_LIGHT_PEN
            default: vpac_rdata = (vpac_reg <= 6'd26) ? vpac_regs[vpac_reg[4:0]] : 8'hFF;
        endcase
    end

    // =========================================================================
    // 4 KB Programmable Character Generator RAM (Dual-Port BRAM)
    // =========================================================================
    logic [7:0]  char_ram [0:4095];
    logic [11:0] char_vid_addr;
    logic [7:0]  char_vid_q;
    logic [7:0]  char_cpu_q;

    always_ff @(posedge clk) begin
        if (char_ram_wr)
            char_ram[char_ram_addr] <= char_ram_wdata;
        char_cpu_q <= char_ram[char_ram_addr];
    end

    always_ff @(posedge clk) begin
        char_vid_q <= char_ram[char_vid_addr];
    end

    assign char_ram_rdata = char_cpu_q;

    // =========================================================================
    // 96 KB Hi-Res VRAM (3 x 32 KB planes, 16-bit word-addressed BRAM)
    // =========================================================================
    logic [15:0] hires_plane0 [0:16383];
    logic [15:0] hires_plane1 [0:16383];
    logic [15:0] hires_plane2 [0:16383];

    logic [15:0] hires_cpu_q0, hires_cpu_q1, hires_cpu_q2;
    logic [13:0] hires_vid_waddr;
    logic [15:0] hires_vid_q0, hires_vid_q1, hires_vid_q2;

    always_ff @(posedge clk) begin
        if (hires_req && !hires_ack && hires_wr && (hires_bank == 2'd0)) begin
            if (hires_be[0]) hires_plane0[hires_addr][7:0]  <= hires_wdata[7:0];
            if (hires_be[1]) hires_plane0[hires_addr][15:8] <= hires_wdata[15:8];
        end
        hires_cpu_q0 <= hires_plane0[hires_addr];
    end

    always_ff @(posedge clk) begin
        if (hires_req && !hires_ack && hires_wr && (hires_bank == 2'd1)) begin
            if (hires_be[0]) hires_plane1[hires_addr][7:0]  <= hires_wdata[7:0];
            if (hires_be[1]) hires_plane1[hires_addr][15:8] <= hires_wdata[15:8];
        end
        hires_cpu_q1 <= hires_plane1[hires_addr];
    end

    always_ff @(posedge clk) begin
        if (hires_req && !hires_ack && hires_wr && (hires_bank == 2'd2)) begin
            if (hires_be[0]) hires_plane2[hires_addr][7:0]  <= hires_wdata[7:0];
            if (hires_be[1]) hires_plane2[hires_addr][15:8] <= hires_wdata[15:8];
        end
        hires_cpu_q2 <= hires_plane2[hires_addr];
    end

    always_ff @(posedge clk) begin
        hires_vid_q0 <= hires_plane0[hires_vid_waddr];
        hires_vid_q1 <= hires_plane1[hires_vid_waddr];
        hires_vid_q2 <= hires_plane2[hires_vid_waddr];
    end

    always_comb begin
        case (hires_bank)
            2'd0:    hires_rdata = hires_cpu_q0;
            2'd1:    hires_rdata = hires_cpu_q1;
            2'd2:    hires_rdata = hires_cpu_q2;
            default: hires_rdata = 16'hFFFF;
        endcase
    end

    always_ff @(posedge clk or posedge reset) begin
        if (reset)
            hires_ack <= 1'b0;
        else
            hires_ack <= hires_req && !hires_ack;
    end

    // =========================================================================
    // Dual CRT9212 Row Buffer (80 x 16-bit ping-pong character+attribute buffer)
    // =========================================================================
    logic [15:0] drb_buf0 [0:79];
    logic [15:0] drb_buf1 [0:79];
    logic        drb_read_sel;      // 0 = display reads buf0 (DMA fills buf1), 1 = swapped

    logic        drb_wr_en;
    logic [6:0]  drb_wr_col;
    logic [15:0] drb_wr_data;
    logic [6:0]  drb_rd_col;
    logic [15:0] drb_rd_q0, drb_rd_q1;

    always_ff @(posedge clk) begin
        if (drb_wr_en && drb_read_sel)
            drb_buf0[drb_wr_col] <= drb_wr_data;
        drb_rd_q0 <= drb_buf0[drb_rd_col];
    end

    always_ff @(posedge clk) begin
        if (drb_wr_en && !drb_read_sel)
            drb_buf1[drb_wr_col] <= drb_wr_data;
        drb_rd_q1 <= drb_buf1[drb_rd_col];
    end

    // Row attributes (address bits 15:14 of each data row), kept alongside its row buffer
    localparam logic [1:0] ROW_DH_TOP = 2'd2; // 0 = normal, 1 = double width only
    localparam logic [1:0] ROW_DH_BOT = 2'd3; // Double height rows are always double width too
    logic [1:0]  drb_attr [0:1];
    wire  [1:0]  row_attr = drb_attr[drb_read_sel];
    wire         row_dw   = (row_attr != 2'd0);

    logic [15:0] cur_cell;
    assign cur_cell = drb_read_sel ? drb_rd_q1 : drb_rd_q0;

    // =========================================================================
    // Pixel Clock Enable Generator (from 56.000 MHz)
    //   clkspd=1 -> 28.0 MHz (every 2 clocks)
    //   clkspd=0 -> 22.4 MHz (2 pulses per 5 clocks: phase 0, 2)
    // =========================================================================
    logic [2:0] pix_phase;
    logic       ce_pix_r;

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            pix_phase <= 3'd0;
            ce_pix_r  <= 1'b0;
        end else if (clkspd) begin
            pix_phase <= {2'b00, ~pix_phase[0]};
            ce_pix_r  <= ~pix_phase[0];
        end else begin
            if (pix_phase >= 3'd4)
                pix_phase <= 3'd0;
            else
                pix_phase <= pix_phase + 3'd1;
            ce_pix_r <= (pix_phase == 3'd0) || (pix_phase == 3'd2);
        end
    end
    assign ce_pix = ce_pix_r;

    // =========================================================================
    // Raster Timing & Row Buffer DMA Fetch FSM
    // =========================================================================
    logic [3:0]  dot_cnt;           // 0..7 (clkcnt=1) or 0..9 (clkcnt=0)
    logic [6:0]  char_cnt;          // 0..105
    logic [8:0]  line_cnt;          // 0..439
    logic [4:0]  row_idx;           // 0..24
    logic [4:0]  row_sl;            // 0..15 (scanline within character row)
    logic [4:0]  scroll_ofs;        // Smooth scroll offset in use this frame, 0 = none
    logic [4:0]  frame_cnt;         // Frame counter for cursor/char blink

    wire [3:0] char_dots_max = clkcnt ? 4'd7 : 4'd9;

    // Scan line given to the character generator and the CRT9021. Double height rows advance every other
    // line; the bottom half starts in the middle of the character
    wire [5:0] row_lines = {1'b0, lines_per_row} + 6'd1;
    logic [4:0] glyph_sl;
    always_comb begin
        case (row_attr)
            ROW_DH_TOP: glyph_sl = {1'b0, row_sl[4:1]};
            ROW_DH_BOT: glyph_sl = row_lines[5:1] + {1'b0, row_sl[4:1]};
            default:    glyph_sl = row_sl;
        endcase
    end

    // Smooth scroll (R0Bh bit 6 = 0): row R11h starts at scan line R17h[6:1] instead of 0, so everything
    // below moves up. Row R12h then shows only the lines that made room for, and the rows after it stay
    // in place. An offset past the end of the row (R17h bit 7) needs single row buffers, not fitted here.
    wire [4:0] next_row      = (line_cnt == (TOTAL_LINES - 1)) ? 5'd0 : (row_idx + 5'd1);
    wire       scroll_start  = !vpac_regs[11][6] && ({3'd0, next_row} == vpac_regs[17]) &&
                               (vpac_regs[23][6:1] <= {1'b0, lines_per_row});
    wire [4:0] next_row_sl   = scroll_start ? vpac_regs[23][5:1] : 5'd0;
    wire [4:0] next_scroll   = scroll_start ? next_row_sl :
                               (line_cnt == (TOTAL_LINES - 1)) ? 5'd0 : scroll_ofs;
    wire       scroll_end    = (scroll_ofs != 5'd0) && ({3'd0, row_idx} == vpac_regs[18]);
    wire [4:0] row_last_sl   = scroll_end ? (scroll_ofs - 5'd1) : lines_per_row;

    // Frame timer: the last data row has been read, two data rows before vertical retrace
    wire       last_row_read = ({1'b0, line_cnt} + 10'd1 + {3'd0, row_lines, 1'b0}) >= 10'(VISIBLE_LINES);

    // Row DMA fetch state
    typedef enum logic [2:0] {
        DMA_IDLE     = 3'd0,
        DMA_SETUP    = 3'd1, // Work out the address for dma_row (no memory request)
        DMA_TBL_LO   = 3'd2,
        DMA_TBL_HI   = 3'd3,
        DMA_ROW_DATA = 3'd4
    } dma_state_t;

    dma_state_t  dma_state;
    logic [6:0]  dma_col;
    logic [13:0] dma_row_base;
    logic [13:0] dma_tbl_addr;
    logic [7:0]  dma_ptr_lo;
    logic [4:0]  dma_row;           // Data row being fetched
    logic [13:0] link_next;         // Linked list: address of the next data row's entry

    // Sequential breaks (R10h, R12h): from the given data row on, the screen continues sequentially at
    // Auxiliary Address 1 or 2. Break 1 also ends a row table. R12h is a break only in the sequential
    // modes; with a row table it is the end of the page blank / smooth scroll area.
    wire row_table     = addr_mode[1];
    wire past_break1   = ({3'd0, dma_row} >= vpac_regs[16]);
    wire past_break2   = ({3'd0, dma_row} >= vpac_regs[18]) && !row_table;
    wire use_break2    = past_break2 && (!past_break1 || (vpac_regs[18] >= vpac_regs[16]));
    logic [13:0] seq_start;         // Address of the first row in this sequential area
    logic [4:0]  seq_row;           // Rows since that first row
    logic [1:0]  seq_bits;          // Auxiliary Address bits 15:14
    always_comb begin
        if (use_break2) begin
            seq_start = {vpac_regs[20][5:0], vpac_regs[19]};
            seq_row   = dma_row - vpac_regs[18][4:0];
            seq_bits  = vpac_regs[20][7:6];
        end else if (past_break1) begin
            seq_start = {vpac_regs[15][5:0], vpac_regs[14]};
            seq_row   = dma_row - vpac_regs[16][4:0];
            seq_bits  = vpac_regs[15][7:6];
        end else begin
            seq_start = table_start;
            seq_row   = dma_row;
            seq_bits  = 2'd0;
        end
    end
    // 10 = even rows are top halves and odd rows bottom halves, 11 = the other way round
    wire [1:0]  seq_attr   = seq_bits[1] ? {1'b1, dma_row[0] ^ seq_bits[0]} : seq_bits;
    wire [13:0] seq_offset = {5'd0, seq_row, 4'd0} + {3'd0, seq_row, 6'd0}; // 80 characters per row
    logic       dma_half;           // Double width: fetch 40 characters

    assign vram_req = (dma_state != DMA_IDLE) && (dma_state != DMA_SETUP);
    always_comb begin
        case (dma_state)
            DMA_TBL_LO: vram_addr = {vram_base, dma_tbl_addr};
            DMA_TBL_HI: vram_addr = {vram_base, dma_tbl_addr + 14'd1};
            default:    vram_addr = {vram_base, dma_row_base + {7'd0, dma_col}};
        endcase
    end
    assign drb_wr_en   = (dma_state == DMA_ROW_DATA) && vram_ack;
    assign drb_wr_col  = dma_col;
    assign drb_wr_data = vram_rdata;

    assign in_vretrace = (line_cnt >= VISIBLE_LINES);

    // =========================================================================
    // Character & Hi-Res Scanout Pipeline (2-stage BRAM lookahead)
    // =========================================================================
    logic [6:0]  next_char_col;
    logic [6:0]  lookahead_col;
    logic [6:0]  raw_next_col;
    assign next_char_col = (char_cnt < VISIBLE_CHARS) ? char_cnt : 7'd0;
    assign raw_next_col  = (char_cnt == (CHARS_PER_LINE - 1)) ? 7'd0 : (char_cnt + 7'd1);
    assign lookahead_col = (dot_cnt >= (char_dots_max - 4'd1))
                         ? ((raw_next_col < VISIBLE_CHARS) ? raw_next_col : 7'd0)
                         : next_char_col;
    assign drb_rd_col    = row_dw ? {1'b0, lookahead_col[6:1]} : lookahead_col;

    // Character RAM address for current cell and scanline
    assign char_vid_addr = {cur_cell[7:0], glyph_sl[3:0]};

    // Hi-Res byte address: (y * 80) + sx = (y * 64 + y * 16) + sx
    // Word address = byte_addr[14:1], byte select = byte_addr[0]
    logic [14:0] hires_byte_addr;
    logic [14:0] hires_lookahead_baddr;
    assign hires_byte_addr       = ({line_cnt[8:0], 6'd0} + {2'b00, line_cnt[8:0], 4'd0}) + {8'd0, next_char_col};
    assign hires_lookahead_baddr = ({line_cnt[8:0], 6'd0} + {2'b00, line_cnt[8:0], 4'd0}) + {8'd0, lookahead_col};
    assign hires_vid_waddr       = hires_lookahead_baddr[14:1];

    // Standard CRT9021 display modes (datasheet Tables 2-4, Figures 2-3). d is the character generator
    // byte for this scan line. Returns 10 dots, first dot in bit 9; 8-dot characters drop the last two.
    function automatic logic [9:0] crt9021_dots(input logic [7:0] d, input logic [1:0] ms,
                                                input logic [3:0] sl);
        logic       left, right;
        logic [9:0] dots;
        case (ms) // {MS1, MS0}
            2'b00: begin // Wide graphics: 2 x 4 blocks, D7-D4 on the left and D3-D0 on the right
                if (sl <= 4'd2)      {left, right} = {d[7], d[3]};
                else if (sl <= 4'd5) {left, right} = {d[6], d[2]};
                else if (sl <= 4'd8) {left, right} = {d[5], d[1]};
                else                 {left, right} = {d[4], d[0]};
                dots = {{4{left}}, {6{right}}};
            end
            2'b10: begin // Thin graphics: line segments
                dots = 10'd0;
                if ((sl == 4'd0  && d[4]) || (sl == 4'd11 && d[5])) dots = '1; // Top, bottom
                if (sl == 4'd5 && d[2]) dots[9:5] = '1;                        // Middle, left half
                if (sl == 4'd5 && d[3]) dots[5:0] = '1;                        // Middle, right half
                if (d[7]) dots[9] = 1'b1;                                      // Left edge
                if ((sl <= 4'd5) ? d[0] : d[1]) dots[5] = 1'b1;                // Center, upper / lower
                if (d[6]) dots[1:0] = '1;                                      // Right edge: backfill dots
            end
            default: dots = {d, {2{d[7]}}}; // Characters: backfill repeats the first dot
        endcase
        return dots;
    endfunction

    // Double width: each dot is sent twice, so a character covers an even and an odd column
    wire [9:0] char_dots  = crt9021_dots(char_vid_q, cur_cell[12:11], glyph_sl[3:0]);
    wire [9:0] half_dots  = !next_char_col[0] ? char_dots : clkcnt ? (char_dots << 4) : (char_dots << 5);
    wire [9:0] cell_dots  = !row_dw ? char_dots : {{2{half_dots[9]}}, {2{half_dots[8]}}, {2{half_dots[7]}},
                                                   {2{half_dots[6]}}, {2{half_dots[5]}}};

    // Shift registers loaded at dot_cnt == 0
    logic [9:0]  text_shift;
    logic [7:0]  attr_latch;
    logic        cursor_latch;
    logic [7:0]  hires_sh0, hires_sh1, hires_sh2;

    // Standard CRT9021 blink rates, in frames: cursor 1/16 (50/50 duty), character 1/32 (75/25 duty)
    wire cursor_blink_on = !frame_cnt[3];
    wire char_blink_off  = (frame_cnt[4:3] == 2'b11);

    // Standard CRT9021 underline position (characters and underline cursor): scan line 11
    wire underline_row   = (glyph_sl == 5'd11);

    // Row/column cursor match using CRT9007 R18h (row) and R19h (col)
    // With R0Bh bit 0 = 0, a cursor in the top half of a double height row covers the bottom half as well
    wire [6:0] cursor_col   = row_dw ? {1'b0, next_char_col[6:1]} : next_char_col;
    wire       cursor_match = (cursor_col == vpac_regs[25][6:0]) &&
                              ((row_idx == vpac_regs[24][4:0]) ||
                               (!vpac_regs[11][0] && (row_attr == ROW_DH_BOT) && (row_idx != 5'd0) &&
                                ((row_idx - 5'd1) == vpac_regs[24][4:0])));

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_signals;
    assign unused_signals = char_ram_rd;
    /* verilator lint_on UNUSEDSIGNAL */

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            vram_base      <= 5'd0;
            clkspd         <= 1'b0;
            clkcnt         <= 1'b1; // 640x400 (8 dots/char) out of reset
            vidouts        <= 1'b0;
            hires_bank     <= 2'd0;
            hires_en       <= 2'd0;
            for (int i = 0; i < 8; i++)
                colpal[i] <= 4'd0;
            for (int i = 0; i < 27; i++)
                vpac_regs[i] <= 8'h00;
            vpac_regs[0]   <= 8'd105;
            vpac_regs[1]   <= 8'd79;
            vpac_regs[7]   <= 8'd24;
            vpac_regs[8]   <= 8'd15;
            vpac_regs[16]  <= 8'hFF; // No sequential breaks until programmed
            vpac_regs[18]  <= 8'hFF;
            vpac_started   <= 1'b0;
            vpac_irq_pend  <= 1'b0;
            vpac_frame_tmr <= 1'b0;
            odd_field      <= 1'b0;

            dot_cnt        <= 4'd0;
            char_cnt       <= 7'd0;
            line_cnt       <= 9'd0;
            row_idx        <= 5'd0;
            row_sl         <= 5'd0;
            scroll_ofs     <= 5'd0;
            frame_cnt      <= 5'd0;
            drb_read_sel   <= 1'b0;

            dma_state      <= DMA_IDLE;
            dma_col        <= 7'd0;
            dma_row_base   <= 14'd0;
            dma_tbl_addr   <= 14'd0;
            dma_ptr_lo     <= 8'h00;
            dma_row        <= 5'd0;
            link_next      <= 14'd0;
            dma_half       <= 1'b0;
            drb_attr[0]    <= 2'd0;
            drb_attr[1]    <= 2'd0;

            text_shift     <= 10'h000;
            attr_latch     <= 8'h00;
            cursor_latch   <= 1'b0;
            hires_sh0      <= 8'h00;
            hires_sh1      <= 8'h00;
            hires_sh2      <= 8'h00;

            vga_r          <= 8'h00;
            vga_g          <= 8'h00;
            vga_b          <= 8'h00;
            vga_hs         <= 1'b0;
            vga_vs         <= 1'b0;
            vga_hblank     <= 1'b1;
            vga_vblank     <= 1'b1;
            vga_de         <= 1'b0;
        end else begin
            // -----------------------------------------------------------------
            // Host Register Writes
            // -----------------------------------------------------------------
            if (addr_ctrl_wr) begin
                vram_base <= addr_ctrl_wdata[4:0];
                clkspd    <= addr_ctrl_wdata[5];
                clkcnt    <= addr_ctrl_wdata[6];
                vidouts   <= addr_ctrl_wdata[7];
            end

            if (colpal_wr) begin
                colpal[colpal_addr] <= colpal_wdata[3:0];
            end

            if (hires_plane_wr && hires_board) begin
                case (hires_plane_wdata[2:0])
                    3'b001:  hires_bank <= 2'd0;
                    3'b010:  hires_bank <= 2'd1;
                    3'b100:  hires_bank <= 2'd2;
                    default: hires_bank <= 2'd3;
                endcase
                hires_en <= hires_plane_wdata[5:4];
            end

            if (vpac_wr) begin
                if (vpac_reg <= 6'd26)
                    vpac_regs[vpac_reg[4:0]] <= vpac_wdata;
            end

            // R15h (0x15): Start operation; R16h (0x16): Software reset (triggered on read OR write)
            if (vpac_wr || vpac_rd) begin
                if (vpac_reg == 6'h15) begin
                    vpac_started <= 1'b1;
                end else if (vpac_reg == 6'h16) begin
                    vpac_started   <= 1'b0;
                    vpac_irq_pend  <= 1'b0;
                    vpac_frame_tmr <= 1'b0;
                    dma_state      <= DMA_IDLE;
                end
            end

            // Reading VPAC status register (0x3A / port 0x0174) clears pending interrupt
            if (vpac_rd && (vpac_reg == 6'h3A)) begin
                vpac_irq_pend <= 1'b0;
            end

            // -----------------------------------------------------------------
            // Text Row Buffer DMA Fetch FSM (runs at full 56 MHz)
            // -----------------------------------------------------------------
            if (dma_state == DMA_SETUP) begin
                dma_col <= 7'd0;
                if (row_table && !past_break1) begin
                    dma_state <= DMA_TBL_LO;
                    if (!addr_mode[0])
                        dma_tbl_addr <= table_start + {8'd0, dma_row, 1'b0};
                    else
                        dma_tbl_addr <= (dma_row == 5'd0) ? table_start : link_next;
                end else begin
                    dma_state    <= DMA_ROW_DATA;
                    dma_row_base <= seq_start + ((seq_attr != 2'd0) ? (seq_offset >> 1) : seq_offset);
                    dma_half     <= (seq_attr != 2'd0);
                    drb_attr[!drb_read_sel] <= seq_attr;
                end
            end else if (dma_state != DMA_IDLE && vram_ack) begin
                case (dma_state)
                    DMA_TBL_LO: begin
                        dma_ptr_lo <= vram_rdata[7:0];
                        dma_state  <= DMA_TBL_HI;
                    end
                    DMA_TBL_HI: begin
                        // Contiguous: this entry points to the row's characters. Linked list: it points
                        // to the next row's entry, and this row's characters follow it.
                        link_next    <= {vram_rdata[5:0], dma_ptr_lo};
                        dma_row_base <= addr_mode[0] ? (dma_tbl_addr + 14'd2) : {vram_rdata[5:0], dma_ptr_lo};
                        dma_half     <= (vram_rdata[7:6] != 2'd0);
                        drb_attr[!drb_read_sel] <= vram_rdata[7:6];
                        dma_state    <= DMA_ROW_DATA;
                    end
                    DMA_ROW_DATA: begin
                        if (dma_col == (dma_half ? 7'd39 : 7'd79)) begin
                            dma_state <= DMA_IDLE;
                            dma_col   <= 7'd0;
                        end else begin
                            dma_col <= dma_col + 7'd1;
                        end
                    end
                    default: dma_state <= DMA_IDLE;
                endcase
            end

            // -----------------------------------------------------------------
            // Pixel Clock Raster Engine
            // -----------------------------------------------------------------
            if (ce_pix_r) begin
                logic active;
                active = (char_cnt < VISIBLE_CHARS) && (line_cnt < VISIBLE_LINES);

                vga_hs     <= (char_cnt >= HSYNC_START_CHAR) && (char_cnt < HSYNC_END_CHAR);
                vga_vs     <= (line_cnt >= VSYNC_START_LINE) && (line_cnt < VSYNC_END_LINE);
                vga_hblank <= (char_cnt >= VISIBLE_CHARS);
                vga_vblank <= (line_cnt >= VISIBLE_LINES);
                vga_de     <= active;

                // Load shift registers at dot 0 of each visible character cell
                if (dot_cnt == 4'd0) begin
                    text_shift   <= cell_dots;
                    attr_latch   <= cur_cell[15:8];
                    cursor_latch <= cursor_match;

                    hires_sh0    <= hires_byte_addr[0] ? hires_vid_q0[15:8] : hires_vid_q0[7:0];
                    hires_sh1    <= hires_byte_addr[0] ? hires_vid_q1[15:8] : hires_vid_q1[7:0];
                    hires_sh2    <= hires_byte_addr[0] ? hires_vid_q2[15:8] : hires_vid_q2[7:0];
                end else begin
                    text_shift <= {text_shift[8:0], 1'b0};
                    hires_sh0  <= {hires_sh0[6:0], 1'b0};
                    hires_sh1  <= {hires_sh1[6:0], 1'b0};
                    hires_sh2  <= {hires_sh2[6:0], 1'b0};
                end

                // Compute current pixel color
                if (!active || (!hires_en[1] && !vpac_started) || (!hires_board && !vidouts)) begin
                    vga_r <= 8'h00;
                    vga_g <= 8'h00;
                    vga_b <= 8'h00;
                end else if (hires_en[1]) begin
                    // 3-plane 640x400 8-color Hi-Res mode
                    logic [2:0] hcol;
                    logic [23:0] rgb;
                    if (dot_cnt == 4'd0) begin
                        logic [7:0] b0, b1, b2;
                        b0 = hires_byte_addr[0] ? hires_vid_q0[15:8] : hires_vid_q0[7:0];
                        b1 = hires_byte_addr[0] ? hires_vid_q1[15:8] : hires_vid_q1[7:0];
                        b2 = hires_byte_addr[0] ? hires_vid_q2[15:8] : hires_vid_q2[7:0];
                        hcol = {b2[7], b1[7], b0[7]};
                    end else begin
                        hcol = {hires_sh2[6], hires_sh1[6], hires_sh0[6]};
                    end
                    if (!hires_en[0])
                        hcol = 3'd0; // Graphics off: planes keep their data but are not displayed
                    rgb   = monitor_rgb24(colpal[hcol], monitor_sel);
                    vga_r <= rgb[23:16];
                    vga_g <= rgb[15:8];
                    vga_b <= rgb[7:0];
                end else begin
                    // CRT9007 + CRT9021B Text mode
                    logic       dot_bit;
                    logic [7:0] attr_cur;
                    logic       curs_cur;
                    logic       revid, blink_en, chabl, intens, undln, bkc, blc;
                    logic       curs_on, curs_ul, curs_blk;
                    logic       fg;
                    logic [2:0] pal_idx;
                    logic [23:0] rgb;

                    if (dot_cnt == 4'd0) begin
                        dot_bit  = cell_dots[9];
                        attr_cur = cur_cell[15:8];
                        curs_cur = cursor_match;
                    end else begin
                        dot_bit  = text_shift[8];
                        attr_cur = attr_latch;
                        curs_cur = cursor_latch;
                    end

                    blc      = attr_cur[0];
                    bkc      = attr_cur[1];
                    chabl    = attr_cur[2];
                    undln    = (attr_cur[4:3] == 2'b11); // MS1:MS0
                    blink_en = attr_cur[5];
                    intens   = attr_cur[6];
                    revid    = attr_cur[7];

                    // Cursor style: BKC = 1 reverse block / 0 underline, BLC = 1 steady / 0 blinking
                    curs_on  = curs_cur && (blc || cursor_blink_on);
                    curs_blk = curs_on && bkc;
                    curs_ul  = curs_cur && !bkc && underline_row;

                    // CRT9021 Table 1. A blinking cursor overrides character blink, and an underline
                    // cursor takes precedence over the character underline on the same scan line.
                    fg = dot_bit;
                    if (undln && underline_row && !curs_ul)
                        fg = 1'b1;
                    if (chabl || (blink_en && char_blink_off && !(curs_cur && !blc)))
                        fg = 1'b0;
                    if (curs_ul && curs_on)
                        fg = 1'b1;
                    fg = fg ^ revid ^ curs_blk;

                    // Matches MAME vac_draw_character: pen[4 | (int << 1) | fg]
                    // The palette is on the Hi-Res board. Without it, text goes straight to the
                    // monochrome connector in half or full intensity
                    pal_idx = {1'b1, intens, fg};
                    rgb     = monitor_rgb24(hires_board ? colpal[pal_idx] : {fg && intens, {3{fg}}},
                                            monitor_sel);
                    vga_r  <= rgb[23:16];
                    vga_g  <= rgb[15:8];
                    vga_b  <= rgb[7:0];
                end

                // Advance dot / char / line counters
                if (dot_cnt == char_dots_max) begin
                    dot_cnt <= 4'd0;
                    if (char_cnt == (CHARS_PER_LINE - 1)) begin
                        char_cnt <= 7'd0;

                        if (line_cnt == (TOTAL_LINES - 1)) begin
                            // Start of new frame (line 0)
                            line_cnt       <= 9'd0;
                            row_idx        <= 5'd0;
                            row_sl         <= next_row_sl;
                            scroll_ofs     <= next_scroll;
                            frame_cnt      <= frame_cnt + 5'd1;
                            drb_read_sel   <= ~drb_read_sel;
                            vpac_frame_tmr <= 1'b0;

                            // Pre-fetch row 1 during row 0 display
                            if (vpac_started && !hires_en[1] && !dma_disable) begin
                                dma_state <= DMA_SETUP;
                                dma_row   <= 5'd1;
                            end
                        end else begin
                            line_cnt <= line_cnt + 9'd1;

                            // Trigger vertical retrace interrupt at start of vblank (line 400)
                            if (line_cnt == (VISIBLE_LINES - 1)) begin
                                odd_field <= ~odd_field;
                                if (vpac_ie_vretrace)
                                    vpac_irq_pend <= 1'b1;
                            end

                            // Pre-fetch row 0 on the last blanking line (line 438 -> ready for line 0)
                            if (line_cnt == (TOTAL_LINES - 3)) begin
                                if (vpac_started && !hires_en[1] && !dma_disable) begin
                                    dma_state <= DMA_SETUP;
                                    dma_row   <= 5'd0;
                                end
                            end

                            // Advance character row / scanline within visible area
                            if (line_cnt < (VISIBLE_LINES - 1)) begin
                                if (row_sl == row_last_sl) begin
                                    row_sl       <= next_row_sl;
                                    scroll_ofs   <= next_scroll;
                                    row_idx      <= row_idx + 5'd1;
                                    drb_read_sel <= ~drb_read_sel;

                                    // This boundary reads the last visible data row
                                    if (last_row_read && !vpac_frame_tmr) begin
                                        vpac_frame_tmr <= 1'b1;
                                        if (vpac_ie_frame)
                                            vpac_irq_pend <= 1'b1;
                                    end

                                    // Pre-fetch next row (row_idx + 2) into the now-free row buffer. Smooth
                                    // scroll shows parts of two rows, so it needs one row more
                                    if (vpac_started && !hires_en[1] && !dma_disable &&
                                        (row_idx < ((next_scroll != 5'd0) ? 5'd24 : 5'd23))) begin
                                        dma_state <= DMA_SETUP;
                                        dma_row   <= row_idx + 5'd2;
                                    end
                                end else begin
                                    row_sl <= row_sl + 5'd1;
                                end
                            end
                        end
                    end else begin
                        char_cnt <= char_cnt + 7'd1;
                    end
                end else begin
                    dot_cnt <= dot_cnt + 4'd1;
                end
            end
        end
    end

endmodule
