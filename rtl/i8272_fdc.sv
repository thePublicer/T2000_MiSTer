//============================================================================
//  1984 Mindset Personal Computer - Intel i8272A (uPD765A) Floppy Controller
//  Includes Mindset FDC board registers (0x8050 - 0x8062) & MiSTer sd_* hooks
//
//  Mindset I/O Register Map (matching MAME mindset.cpp):
//    0x8050 (W) : FDC Control — bit 2: 1-shot FDC reset, bit 1: motor, bit 0: drive
//    0x8054 (RW): FDC DMA Data port (decrements DMA count; pulses TC at 0)
//    0x8058 (W) : FDC DMA Terminal Count (16-bit, N-1 transfers before TC)
//    0x805C (R) : Clear latched FDC interrupt (returns 0x0000)
//    0x8060 (R) : i8272A Main Status Register (MSR)
//    0x8062 (RW): i8272A Command / Non-DMA Data / Result FIFO
//
//  Supported PC Floppy Geometries (auto-detected from MiSTer img_size):
//    160 KB (40x1x8), 180 KB (40x1x9), 320 KB (40x2x8), 360 KB (40x2x9),
//    720 KB (80x2x9), 1.2 MB (80x2x15), 1.44 MB (80x2x18)
//============================================================================

`default_nettype none

module i8272_fdc #(
    parameter int RESET_DELAY_CLKS = 5600, // ~100 us @ 56.000 MHz (matches MAME upd765 poll_timer)
    parameter int SEEK_DELAY_CLKS  = 5600, // ~100 us @ 56.000 MHz (prevents instant IRQ race)
    parameter int ID_DELAY_CLKS    = 2800, // ~50 us @ 56.000 MHz
    // Longest wait for the terminal count after the last sector. The data went over in microseconds,
    // but a real drive needs 16 ms for a sector (32 us per byte), and software relies on that.
    parameter int TC_WAIT_CLKS     = 917504,
    parameter int BYTE_CLKS        = 1792,   // 32 us: one byte at 250 kbit/s
    parameter int MS_CLKS          = 56000,
    parameter int MOTOR_TICK_CLKS  = 1792000 // 32 ms: one Head Unload Time step with the 4 MHz FDC clock
) (
    input  logic        clk,
    input  logic        reset,

    // Tandy 2000 FDC host strobes (1-clk pulses on io_start)
    input  logic        fast,           // 1 = no drive delays, 0 = speed of a real 300 rpm drive
    input  logic        fdc_reset_in,   // Active-high FDC reset (from ~enable_w[5])
    input  logic        tc_in,          // 1-clk terminal count pulse (from FLDTC port 0x0004)
    input  logic        dma_rd,         // 0x0080 read
    input  logic        dma_wr,         // 0x0080 write
    input  logic        fifo_rd,        // 0x0032 read
    input  logic        fifo_wr,        // 0x0032 write
    input  logic [15:0] host_wdata,

    // Combinational readback (sampled on io_start edge)
    output logic [7:0]  msr_rdata,
    output logic [7:0]  fifo_rdata,
    output logic [7:0]  dma_rdata,

    // Interrupt & DMA outputs
    output logic        fdc_int,        // Direct INTRQ level -> PIC0 IR4
    output logic        fdc_drq,        // DMA request -> busdmarq[0]
    output logic [1:0]  drive_led,      // Activity LEDs for Drive A & B

    // MiSTer hps_io virtual floppy interface (VDNUM=2, BLKSZ=2 = 512 B sectors)
    input  logic [1:0]  img_mounted,
    input  logic        img_readonly,
    input  logic [63:0] img_size,

    output logic [31:0] sd_lba0,
    output logic [31:0] sd_lba1,
    output logic [1:0]  sd_rd,
    output logic [1:0]  sd_wr,
    input  logic [1:0]  sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din0,
    output logic [7:0]  sd_buff_din1,
    input  logic        sd_buff_wr
);

    // -------------------------------------------------------------------------
    // Drive Mount State & Auto-Detected Geometry (Drives 0 & 1)
    // -------------------------------------------------------------------------
    logic [1:0] mounted        = 2'b00;
    logic [1:0] wp             = 2'b00;
    logic [7:0] drv_cyls       [0:1] = '{8'd80, 8'd80};
    logic [1:0] drv_heads      [0:1] = '{2'd2, 2'd2};
    logic [4:0] drv_spt        [0:1] = '{5'd9, 5'd9};
    logic [1:0] drv_trk0_spt10 = 2'b00;
    logic [1:0] drv_trk40_key  = 2'b00;
    logic [1:0] drv_fs2k       = 2'b00;

    // Mounted images persist across a CPU/OSD reset: the HPS reports a mount only once
    always_ff @(posedge clk) begin
        for (int d = 0; d < 2; d++) begin
            if (img_mounted[d]) begin
                if (img_size == 64'd0) begin
                    mounted[d]        <= 1'b0;
                    wp[d]             <= 1'b0;
                    drv_trk0_spt10[d] <= 1'b0;
                    drv_trk40_key[d]  <= 1'b0;
                    drv_fs2k[d]       <= 1'b0;
                end else begin
                    mounted[d]        <= 1'b1;
                    wp[d]             <= img_readonly;
                    drv_trk0_spt10[d] <= 1'b0;
                    drv_trk40_key[d]  <= 1'b0;
                    drv_fs2k[d]       <= 1'b0;
                    case (img_size[31:0])
                        32'd163840: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd1; drv_spt[d] <= 5'd8;  end // 160 KB (40x1x8)
                        32'd184320: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd1; drv_spt[d] <= 5'd9;  end // 180 KB (40x1x9)
                        32'd161792, // 35x1x9 + T0:10
                        32'd166400, // 36x1x9 + T0:10
                        32'd171008, // 37x1x9 + T0:10
                        32'd175616, // 38x1x9 + T0:10
                        32'd180224, // 39x1x9 + T0:10
                        32'd184832, // 40x1x9 + T0:10 (Mindset Vyper single-sided format)
                        32'd189440: begin drv_cyls[d] <= 8'd42; drv_heads[d] <= 2'd1; drv_spt[d] <= 5'd9; drv_trk0_spt10[d] <= 1'b1; end
                        32'd204800: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd1; drv_spt[d] <= 5'd10; end // 200 KB (40x1x10)
                        32'd327680: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd8;  end // 320 KB (40x2x8)
                        32'd368640: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd9;  end // 360 KB (40x2x9)
                        32'd369664: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd9; drv_trk40_key[d] <= 1'b1; end // 360 KB + Track 40 key (R=0x90, GW-BASIC)
                        32'd409600: begin drv_cyls[d] <= 8'd40; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd5; drv_fs2k[d] <= 1'b1; end // 400 KB MS Flight Simulator 2.12 (T0H0: 8x512, others: 5x1024 R=101..105)
                        32'd737280: begin drv_cyls[d] <= 8'd80; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd9;  end // 720 KB (80x2x9)
                        32'd1228800:begin drv_cyls[d] <= 8'd80; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd15; end // 1.2 MB (80x2x15)
                        32'd1474560:begin drv_cyls[d] <= 8'd80; drv_heads[d] <= 2'd2; drv_spt[d] <= 5'd18; end // 1.44 MB (80x2x18)
                        default: begin
                            // Any raw PC/Mindset image under 256 KB is single-sided
                            if (img_size[31:0] < 32'd262144) begin
                                drv_cyls[d]  <= 8'd42;
                                drv_heads[d] <= 2'd1;
                                drv_spt[d]   <= 5'd9;
                            end else begin
                                drv_cyls[d]  <= 8'd40;
                                drv_heads[d] <= 2'd2;
                                drv_spt[d]   <= 5'd9;
                            end
                        end
                    endcase
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Mindset Board Wrapper: Motor Control (0x8050), DMA Count (0x8058), IRQ Latch
    // -------------------------------------------------------------------------
    // -------------------------------------------------------------------------
    // Tandy 2000 Direct FDC Reset, TC, and Activity LEDs
    // -------------------------------------------------------------------------
    logic        sw_reset;
    logic        tc_pulse;

    assign sw_reset  = fdc_reset_in;
    assign tc_pulse  = tc_in;

    // -------------------------------------------------------------------------
    // 512-Byte Dual-Port Sector Buffer (M10K BRAM)
    // -------------------------------------------------------------------------
    logic [7:0] sec_buf [0:511];
    logic       buf_wr_en;
    logic [8:0] buf_wr_addr;
    logic [7:0] buf_wr_data;
    logic [8:0] buf_rd_addr;
    logic [7:0] buf_rd_q;
    logic [7:0] sd_din_q;

    always_ff @(posedge clk) begin
        if (buf_wr_en)
            sec_buf[buf_wr_addr] <= buf_wr_data;
        buf_rd_q <= sec_buf[buf_rd_addr];
    end

    always_ff @(posedge clk) begin
        sd_din_q <= sec_buf[sd_buff_addr];
    end

    assign sd_buff_din0 = sd_din_q;
    assign sd_buff_din1 = sd_din_q;

    // -------------------------------------------------------------------------
    // i8272A Controller State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE          = 4'd0,
        ST_CMD_ARG       = 4'd1,
        ST_CMD_DISPATCH  = 4'd2,
        ST_SD_RD_REQ     = 4'd3,
        ST_SD_RD_WAIT    = 4'd4,
        ST_EXEC_RD_PRE   = 4'd5,
        ST_EXEC_RD_XFER  = 4'd6,
        ST_EXEC_WR_XFER  = 4'd7,
        ST_EXEC_WR_PAD   = 4'd8,
        ST_SD_WR_REQ     = 4'd9,
        ST_SD_WR_WAIT    = 4'd10,
        ST_FMT_ID_XFER   = 4'd11,
        ST_FMT_FILL      = 4'd12,
        ST_RESULT        = 4'd13,
        ST_ID_WAIT       = 4'd14,
        ST_EXEC_RD_EOT_WAIT = 4'd15
    } fdc_state_t;

    fdc_state_t  state;
    logic        intrq;

    // Tandy 2000 wires 8272A INTRQ directly to 8259A PIC0 IR4
    assign fdc_int   = intrq;

    // Per-drive cylinder, busy flags, pending seek/reset interrupts & completion delays
    logic [7:0]  pcn [0:3];
    logic [3:0]  drive_busy;
    logic [3:0]  seek_int_pend;
    logic [7:0]  seek_st0 [0:3];
    logic        non_dma;

    logic [15:0] reset_irq_cnt;
    logic [3:0]  srt;                   // SPECIFY Step Rate Time: (16 - srt) x 2 ms with the 4 MHz clock
    logic [20:0] seek_cnt   [0:3];      // Clocks left of this step; each drive can seek on its own
    logic [7:0]  seek_steps [0:3];      // Steps left after this one
    logic [7:0]  seek_pcn   [0:3];
    logic [7:0]  seek_end   [0:3];      // ST0 at the end of the seek
    logic [7:0]  head_pos   [0:1];      // Unlike PCN, not cleared by an FDC reset
    wire  [20:0] step_clks  = 21'((5'd16 - {1'b0, srt}) * (2 * MS_CLKS));
    wire         seeking    = (seek_cnt[0] != 0) || (seek_cnt[1] != 0) || (seek_cnt[2] != 0) || (seek_cnt[3] != 0);
    logic [19:0] id_delay_cnt;
    logic [1:0]  id_turns;              // Index holes to pass before a sector counts as not found
    logic [19:0] tc_wait_cnt;
    logic        fdc_seen_cmd;
    logic [1:0]  img_mounted_prev;
    logic [1:0]  media_chg_pend;

    // Drive motor. HDL is high from a read/write command until the programmed Head Unload Time after it.
    // MTRON = HDL or a ~3 s one-shot (74LS123 U132) started when HDL falls; both drives share it. The
    // board wires MTRON to the 8272A two-sided input, so ST3 bit 3 is a motor-on status.
    localparam logic [6:0] MOTOR_OFF_TICKS = 7'd94; // 3 s
    logic [3:0]  hut;           // SPECIFY Head Unload Time (0 = 16 steps)
    logic        cmd_load;      // 1-clk: a read/write command starts and loads the head
    logic        cmd_active;    // ...and has not reached its result phase yet
    logic        hdl;
    logic [6:0]  motor_ticks;   // Ticks left: head unload while hdl = 1, then the one-shot
    logic [20:0] motor_div;
    // Lit while its drive reads, writes, formats or moves the head. cmd_active is only set with a disk in the drive
    assign       drive_led = {(cmd_active && cur_us[0]) || (drive_busy[1] && mounted[1]),
                              (cmd_active && !cur_us[0]) || (drive_busy[0] && mounted[0])};
    wire         motor_on = hdl || (motor_ticks != 7'd0);

    always_comb begin
        cmd_load = 1'b0;
        if (state == ST_CMD_DISPATCH && !cmd_args[0][1] && mounted[cmd_args[0][0]]) begin
            case (cmd_op5)
                5'h05, 5'h06, 5'h09, 5'h0A, 5'h0C, 5'h0D: cmd_load = 1'b1;
                default: ;
            endcase
        end
    end

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            hut         <= 4'd0;
            cmd_active  <= 1'b0;
            hdl         <= 1'b0;
            motor_ticks <= 7'd0;
            motor_div   <= 21'd0;
        end else begin
            motor_div <= (motor_div == 21'(MOTOR_TICK_CLKS - 1)) ? 21'd0 : motor_div + 21'd1;

            if (state == ST_CMD_DISPATCH && cmd_op5 == 5'h03)
                hut <= cmd_args[0][3:0];

            if (sw_reset) begin
                // FDC reset drops HDL at once; the one-shot is outside the FDC and still runs
                cmd_active <= 1'b0;
                hdl        <= 1'b0;
                if (hdl) begin
                    motor_ticks <= MOTOR_OFF_TICKS;
                    motor_div   <= 21'd0;
                end else if (motor_ticks != 7'd0 && motor_div == 21'(MOTOR_TICK_CLKS - 1)) begin
                    motor_ticks <= motor_ticks - 7'd1;
                end
            end else if (cmd_load) begin
                cmd_active <= 1'b1;
                hdl        <= 1'b1;
            end else if (cmd_active) begin
                if (state == ST_RESULT || state == ST_IDLE) begin
                    cmd_active  <= 1'b0;
                    motor_ticks <= {2'b00, hut == 4'd0, hut};
                    motor_div   <= 21'd0;
                end
            end else if (motor_ticks != 7'd0 && motor_div == 21'(MOTOR_TICK_CLKS - 1)) begin
                if (hdl && motor_ticks == 7'd1) begin
                    hdl         <= 1'b0;
                    motor_ticks <= MOTOR_OFF_TICKS;
                end else begin
                    motor_ticks <= motor_ticks - 7'd1;
                end
            end
        end
    end

    // Command / Result buffers
    logic [4:0]  cmd_op5;
    logic        cmd_op_mt;
    logic [7:0]  cmd_args [0:7];
    logic [3:0]  arg_idx;
    logic [3:0]  arg_total;
    logic [7:0]  res_bytes [0:6];
    logic [2:0]  res_idx;
    logic [2:0]  res_total;

    // Active execution registers
    logic        cmd_mt;
    logic [1:0]  cur_us;
    logic        cur_hd;
    logic [7:0]  cur_c;
    logic [7:0]  cur_h;
    logic [7:0]  cur_r;
    logic [7:0]  cur_n;
    logic [7:0]  cur_eot;
    logic [7:0]  fmt_sc;
    logic [7:0]  fmt_fill;
    logic [7:0]  fmt_idx;
    logic [1:0]  fmt_hdr_pos;
    logic        is_format_wr;
    logic [9:0]  sec_len;       // Transfer bytes per sector (128..512)
    logic [9:0]  byte_idx;
    logic        tc_latched;
    logic        sub_blk;       // 2nd 512-byte half of a 1024-byte (N=3) sector
    logic        eot_is_nd;     // 1 when ST_EXEC_RD_EOT_WAIT timeout reports ND (0x04) vs EN (0x80)
    logic [31:0] active_lba;
    logic        sd_ack_seen;

    // Helper: expected parameter count for i8272A command
    function automatic logic [3:0] cmd_arg_count(input logic [4:0] op5);
        case (op5)
            5'h03: return 4'd2; // SPECIFY
            5'h04: return 4'd1; // SENSE DRIVE STATUS
            5'h05: return 4'd8; // WRITE DATA
            5'h06: return 4'd8; // READ DATA
            5'h07: return 4'd1; // RECALIBRATE
            5'h08: return 4'd0; // SENSE INTERRUPT STATUS
            5'h09: return 4'd8; // WRITE DELETED DATA
            5'h0A: return 4'd1; // READ ID
            5'h0C: return 4'd8; // READ DELETED DATA
            5'h0D: return 4'd5; // FORMAT TRACK
            5'h0F: return 4'd2; // SEEK
            default: return 4'd0; // Invalid -> immediate 1-byte ST0=0x80
        endcase
    endfunction

    // Helper: check if (C, H, R) exists on the mounted drive geometry.
    // - Mindset Vyper's single-sided format (drv_trk0_spt10=1) has 10 sectors on
    //   Track 0 numbered 1..9, 12 (0x0C) — with R=12 (or sequential R=10) stored
    //   in the 10th Track-0 slot (LBA 9).
    // - Mindset Odesta Chess 7.0 (160 KB, 40x1x8) formats Track 0 with high-bit
    //   copy-protection sector IDs 0x82..0x83 (slots 2..3 -> LBAs 1..2).
    // - Mindset GW-BASIC master diskette (369,664 B, drv_trk40_key=1) formats an
    //   extra Track 40 (C=0x28, H=0..1) containing only sector ID R=0x90 (LBAs 720..721).
    // - Tandy 2000 MS Flight Simulator 2.12 (409,600 B, drv_fs2k=1) has 8x512 B
    //   (R=1..8) on Track (0,0) and 5x1024 B (R=101..105) on all other tracks.
    function automatic logic is_sec_valid(
        input logic [7:0] c,
        input logic [7:0] h,
        input logic [7:0] r,
        input logic [7:0] c_cnt,
        input logic [1:0] h_cnt,
        input logic [4:0] s_cnt,
        input logic       t0_s10,
        input logic       t40_key,
        input logic       fs2k_en
    );
        logic       t0_c0h0;
        logic       t0_highbit;
        logic [7:0] max_r;
        logic [7:0] r_eff;
        if (fs2k_en) begin
            if ((c >= 8'd40) || (h >= 8'd2))
                return 1'b0;
            if ((c == 8'd0) && (h == 8'd0))
                return (r >= 8'd1) && (r <= 8'd8);
            return (r >= 8'd101) && (r <= 8'd105);
        end
        if (t40_key && (c == 8'd40) && (h < {6'd0, h_cnt}) && (r == 8'h90))
            return 1'b1;
        t0_c0h0    = t0_s10 && (c == 8'd0) && (h == 8'd0);
        t0_highbit = (c == 8'd0) && (h == 8'd0) && (h_cnt == 2'd1) && (s_cnt == 5'd8) && r[7];
        max_r      = t0_c0h0 ? 8'd10 : {3'd0, s_cnt};
        r_eff      = t0_highbit ? {1'b0, r[6:0]} : r;
        if ((c >= c_cnt) || (h >= {6'd0, h_cnt}) || (r_eff == 8'd0))
            return 1'b0;
        if ((r_eff <= max_r) || (t0_c0h0 && (r == 8'd12)))
            return 1'b1;
        return 1'b0;
    endfunction

    // WRITE DATA: no sector follows this one, so the terminal count must come now
    wire wr_track_end = (cur_r == cur_eot)
                      ? !(cmd_mt && (cur_h == 8'd0) && ((cur_us[0] ? drv_heads[1] : drv_heads[0]) == 2'd2))
                      : !is_sec_valid(cur_c, cur_h, cur_r + 8'd1,
                                      cur_us[0] ? drv_cyls[1]       : drv_cyls[0],
                                      cur_us[0] ? drv_heads[1]      : drv_heads[0],
                                      cur_us[0] ? drv_spt[1]        : drv_spt[0],
                                      cur_us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0],
                                      cur_us[0] ? drv_trk40_key[1]  : drv_trk40_key[0],
                                      cur_us[0] ? drv_fs2k[1]       : drv_fs2k[0]);

    // FORMAT TRACK: the sector ID must exist in the image and belong to the track under the head
    wire fmt_fits = is_sec_valid(cur_c, cur_h, cur_r,
                                 cur_us[0] ? drv_cyls[1]       : drv_cyls[0],
                                 cur_us[0] ? drv_heads[1]      : drv_heads[0],
                                 cur_us[0] ? drv_spt[1]        : drv_spt[0],
                                 cur_us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0],
                                 cur_us[0] ? drv_trk40_key[1]  : drv_trk40_key[0],
                                 cur_us[0] ? drv_fs2k[1]       : drv_fs2k[0]) &&
                    (cur_h == {7'd0, cur_hd}) &&
                    ((cur_c == pcn[cur_us]) ||
                     (((cur_us[0] ? drv_cyls[1] : drv_cyls[0]) == 8'd40) && !pcn[cur_us][0] &&
                      ({1'b0, pcn[cur_us][7:1]} == cur_c)));

    // Compute LBA = ((C * heads + H) * spt) + sec_ofs [+ 1 for tracks > 0 when T0 has 10 sectors]
    // On Mindset Vyper (t0_s10=1), Track 0 sectors are numbered 1..9, 12 (0x0C) so R=12 maps to LBA 9.
    // On Mindset Odesta Chess 7.0 (160 KB 40x1x8), Track 0 high-bit IDs (0x82..0x83) map to LBAs 1..2.
    // On Mindset GW-BASIC (t40_key=1), Track 40 (C=0x28, H=0..1, R=0x90) maps to LBAs 720..721.
    // On Tandy 2000 MS Flight Simulator 2.12 (fs2k_en=1), T0H0 is LBAs 0..7 and tracks 1..79 occupy
    // 10 LBAs each (5 x 1024 B sectors R=101..105 -> 2 consecutive 512 B blocks per sector).
    logic [31:0] calc_lba;
    always_comb begin
        logic [15:0] track_idx;
        logic [15:0] sec_linear;
        logic [7:0]  sec_ofs;
        logic [1:0]  h_cnt;
        logic [4:0]  s_cnt;
        logic        t0_s10;
        logic        t40_key;
        logic        fs2k_en;
        logic        t0_highbit;
        logic [7:0]  r_eff;
        h_cnt      = cur_us[0] ? drv_heads[1]      : drv_heads[0];
        s_cnt      = cur_us[0] ? drv_spt[1]        : drv_spt[0];
        t0_s10     = cur_us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0];
        t40_key    = cur_us[0] ? drv_trk40_key[1]  : drv_trk40_key[0];
        fs2k_en    = cur_us[0] ? drv_fs2k[1]       : drv_fs2k[0];
        track_idx  = ({8'd0, cur_c} * {14'd0, h_cnt}) + {8'd0, cur_h};
        t0_highbit = (track_idx == 16'd0) && (h_cnt == 2'd1) && (s_cnt == 5'd8) && cur_r[7];
        r_eff      = t0_highbit ? {1'b0, cur_r[6:0]} : cur_r;
        sec_ofs    = (t0_s10 && (track_idx == 16'd0) && (cur_r == 8'd12)) ? 8'd9 : (r_eff - 8'd1);
        sec_linear = (track_idx * {11'd0, s_cnt}) + {8'd0, sec_ofs};
        if (t0_s10 && (track_idx != 16'd0))
            sec_linear = sec_linear + 16'd1;
        if (fs2k_en) begin
            if (track_idx == 16'd0)
                calc_lba = {24'd0, cur_r - 8'd1};
            else
                calc_lba = {16'd0, (track_idx * 16'd10) + ({8'd0, cur_r - 8'd101} << 1)};
        end else if (t40_key && (cur_c == 8'd40) && (cur_r == 8'h90)) begin
            calc_lba = 32'd720 + {24'd0, cur_h};
        end else begin
            calc_lba = {16'd0, sec_linear};
        end
    end

    // -------------------------------------------------------------------------
    // Disk rotation (fast = 0): 300 rpm, 32 us per byte. A sector passes the head once per turn. If the
    // SD card is late the disk waits for it, so a slow card does not cost a whole turn.
    // -------------------------------------------------------------------------
    localparam logic [13:0] FIRST_DATA = 14'd206;  // Index gap (146) + ID field, gap 2 and data mark (60)
    logic [10:0] rot_div;
    logic [13:0] rot_pos;           // Bytes since the index hole
    logic [10:0] sec_time;          // Bytes since the start of this sector's data (or formatted sector)
    logic        sec_on;            // The sector is under the head
    logic [24:0] head_load_cnt;
    logic [6:0]  hlt;               // SPECIFY Head Load Time (x 4 ms with the 4 MHz clock)
    logic        rot_track0;
    logic        rot_hd;            // 15 and 18 sectors per track: twice the data rate
    logic [10:0] rot_pitch;         // Bytes from one sector to the next
    logic [4:0]  rot_slot;
    logic [13:0] rot_target;
    logic        rot_hold;
    wire [13:0]  rot_last   = rot_hd ? 14'd12499 : 14'd6249;
    wire         byte_tick  = !rot_hold && (rot_div >= (rot_hd ? 11'(BYTE_CLKS / 2 - 1) : 11'(BYTE_CLKS - 1)));
    wire         index_tick = byte_tick && (rot_pos >= rot_last);
    wire         sd_busy    = !sd_ack_seen || (cur_us[0] ? sd_ack[1] : sd_ack[0]);
    wire         fmt_state  = (state == ST_FMT_ID_XFER);
    wire         byte_rdy   = fast || (sec_on && (fmt_state || (sec_time > {1'b0, sub_blk, byte_idx[8:0]})));

    always_comb begin
        logic fs2k_en;
        fs2k_en     = cur_us[0] ? drv_fs2k[1] : drv_fs2k[0];
        rot_track0  = (cur_c == 8'd0) && (cur_h == 8'd0);
        rot_hd      = (cur_us[0] ? drv_spt[1] : drv_spt[0]) > 5'd10;
        // Sectors of 1024 bytes: 5 per track. 512 bytes: gap 3 is 80 bytes, or 36 with 10 per track
        if (is_format_wr ? (cur_n == 8'd3) : (fs2k_en && !rot_track0))
            rot_pitch = 11'd1200;
        else if (is_format_wr ? (fmt_sc == 8'd10)
                              : (((cur_us[0] ? drv_spt[1] : drv_spt[0]) == 5'd10) ||
                                 ((cur_us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0]) && rot_track0)))
            rot_pitch = 11'd610;
        else
            rot_pitch = 11'd654;

        if (cur_r == 8'h90)                                   rot_slot = 5'd0;  // Track 40 key
        else if (cur_r >= 8'd101 && cur_r <= 8'd105)          rot_slot = 5'(cur_r - 8'd101);
        else if (rot_pitch == 11'd610 && cur_r == 8'd12)      rot_slot = 5'd9;
        else                                                  rot_slot = 5'(cur_r[6:0] - 7'd1);
        rot_target  = FIRST_DATA + 14'(rot_slot * rot_pitch);

        case (state)
            ST_SD_RD_REQ, ST_SD_RD_WAIT:               rot_hold = !fast && !sub_blk && (rot_pos == rot_target);
            ST_EXEC_WR_PAD, ST_FMT_FILL, ST_SD_WR_REQ: rot_hold = !fast && (sec_time >= rot_pitch - 11'd4);
            ST_SD_WR_WAIT:                             rot_hold = !fast && (sec_time >= rot_pitch - 11'd4) && sd_busy;
            default:                                   rot_hold = 1'b0;
        endcase
    end

    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            rot_div       <= 11'd0;
            rot_pos       <= 14'd0;
            sec_time      <= 11'd0;
            sec_on        <= 1'b0;
            head_load_cnt <= 25'd0;
            hlt           <= 7'd0;
        end else begin
            if (byte_tick) begin
                rot_div <= 11'd0;
                rot_pos <= index_tick ? 14'd0 : rot_pos + 14'd1;
                if (sec_time != 11'h7FF)
                    sec_time <= sec_time + 11'd1;
            end else if (!rot_hold) begin
                rot_div <= rot_div + 11'd1;
            end

            if (state == ST_CMD_DISPATCH && cmd_op5 == 5'h03)
                hlt <= cmd_args[1][7:1];
            if (cmd_load && !hdl)
                head_load_cnt <= 25'(hlt * (4 * MS_CLKS));
            else if (head_load_cnt != 25'd0)
                head_load_cnt <= head_load_cnt - 25'd1;

            case (state)
                ST_EXEC_RD_XFER, ST_EXEC_WR_XFER:
                    if (!sec_on && byte_tick && (rot_pos == rot_target) && (head_load_cnt == 25'd0)) begin
                        sec_on   <= 1'b1;
                        sec_time <= 11'd0;
                    end
                ST_FMT_ID_XFER:
                    if (!sec_on && ((fmt_idx == 8'd0) ? (index_tick && (head_load_cnt == 25'd0))
                                                      : (byte_tick && (sec_time >= rot_pitch - 11'd1)))) begin
                        sec_on   <= 1'b1;
                        sec_time <= 11'd0;
                    end
                ST_EXEC_RD_PRE, ST_SD_RD_WAIT, ST_EXEC_WR_PAD, ST_SD_WR_REQ: ;
                ST_SD_RD_REQ:  if (!sub_blk) sec_on <= 1'b0;
                ST_SD_WR_WAIT: if (!sd_busy) sec_on <= 1'b0;
                default:       sec_on <= 1'b0;
            endcase
        end
    end

    // Sector buffer write mux: SD read download vs Host DMA/PIO write vs Pad/Format fill
    logic host_exec_wr;
    assign host_exec_wr = ((state == ST_EXEC_WR_XFER) && (non_dma ? (fifo_wr && byte_rdy) : dma_wr));

    always_comb begin
        buf_wr_en   = 1'b0;
        buf_wr_addr = 9'd0;
        buf_wr_data = 8'h00;

        if ((state == ST_SD_RD_REQ || state == ST_SD_RD_WAIT) && sd_buff_wr) begin
            buf_wr_en   = 1'b1;
            buf_wr_addr = sd_buff_addr;
            buf_wr_data = sd_buff_dout;
        end else if (host_exec_wr) begin
            buf_wr_en   = 1'b1;
            buf_wr_addr = byte_idx[8:0];
            buf_wr_data = host_wdata[7:0];
        end else if (state == ST_EXEC_WR_PAD) begin
            buf_wr_en   = 1'b1;
            buf_wr_addr = byte_idx[8:0];
            buf_wr_data = 8'h00;
        end else if (state == ST_FMT_FILL) begin
            buf_wr_en   = 1'b1;
            buf_wr_addr = byte_idx[8:0];
            buf_wr_data = fmt_fill;
        end
    end

    assign buf_rd_addr = byte_idx[8:0];

    // MSR & Data readback muxes
    logic msr_rqm, msr_dio, msr_ndm, msr_cb;
    always_comb begin
        msr_rqm = 1'b0;
        msr_dio = 1'b0;
        msr_ndm = 1'b0;
        msr_cb  = (state != ST_IDLE);
        case (state)
            ST_IDLE, ST_CMD_ARG: begin
                msr_rqm = 1'b1;
                msr_dio = 1'b0;
            end
            ST_EXEC_RD_XFER: begin
                if (non_dma) begin
                    msr_rqm = byte_rdy;
                    msr_dio = 1'b1;
                    msr_ndm = 1'b1;
                end
            end
            ST_EXEC_WR_XFER, ST_FMT_ID_XFER: begin
                if (non_dma) begin
                    msr_rqm = byte_rdy;
                    msr_dio = 1'b0;
                    msr_ndm = 1'b1;
                end
            end
            ST_RESULT: begin
                msr_rqm = 1'b1;
                msr_dio = 1'b1;
            end
            default: ;
        endcase
    end

    assign msr_rdata  = {msr_rqm, msr_dio, msr_ndm, msr_cb, drive_busy};
    assign dma_rdata  = buf_rd_q;
    assign fifo_rdata = (state == ST_RESULT) ? res_bytes[res_idx] : buf_rd_q;

    assign fdc_drq = !non_dma && byte_rdy && (
                         (state == ST_EXEC_RD_XFER) ||
                         (state == ST_EXEC_WR_XFER) ||
                         (state == ST_FMT_ID_XFER)
                     );

    assign sd_lba0 = active_lba;
    assign sd_lba1 = active_lba;

    // -------------------------------------------------------------------------
    // Main Sequential FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or posedge reset) begin
        if (reset) begin
            state          <= ST_IDLE;
            intrq          <= 1'b0;
            non_dma        <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                pcn[i]      <= 8'd0;
                seek_st0[i] <= 8'h00;
            end
            drive_busy     <= 4'b0000;
            seek_int_pend  <= 4'b0000;
            reset_irq_cnt  <= 16'd0;
            srt            <= 4'd0;
            for (int i = 0; i < 4; i++) begin
                seek_cnt[i]   <= 21'd0;
                seek_steps[i] <= 8'd0;
                seek_pcn[i]   <= 8'd0;
                seek_end[i]   <= 8'h00;
            end
            head_pos[0]    <= 8'd0;
            head_pos[1]    <= 8'd0;
            id_delay_cnt   <= 20'd0;
            id_turns       <= 2'd0;
            tc_wait_cnt    <= 20'd0;
            cmd_op5        <= 5'h00;
            cmd_op_mt      <= 1'b0;
            for (int i = 0; i < 8; i++)
                cmd_args[i] <= 8'h00;
            arg_idx        <= 4'd0;
            arg_total      <= 4'd0;
            for (int i = 0; i < 7; i++)
                res_bytes[i] <= 8'h00;
            res_idx        <= 3'd0;
            res_total      <= 3'd0;
            cmd_mt         <= 1'b0;
            cur_us         <= 2'd0;
            cur_hd         <= 1'b0;
            cur_c          <= 8'd0;
            cur_h          <= 8'd0;
            cur_r          <= 8'd1;
            cur_n          <= 8'd2;
            cur_eot        <= 8'd9;
            fmt_sc         <= 8'd9;
            fmt_fill       <= 8'hF6;
            fmt_idx        <= 8'd0;
            fmt_hdr_pos    <= 2'd0;
            is_format_wr   <= 1'b0;
            sec_len        <= 10'd512;
            byte_idx       <= 10'd0;
            tc_latched     <= 1'b0;
            sub_blk        <= 1'b0;
            eot_is_nd      <= 1'b0;
            active_lba     <= 32'd0;
            sd_rd            <= 2'b00;
            sd_wr            <= 2'b00;
            sd_ack_seen      <= 1'b0;
            fdc_seen_cmd     <= 1'b0;
            img_mounted_prev <= 2'b00;
            media_chg_pend   <= 2'b00;
        end else if (sw_reset) begin
            // Software reset via 0x8050 bit 2: drop INTRQ and schedule 4 drive-ready
            // polling interrupts after ~100 us (matches i8272A / MAME upd765.cpp)
            state            <= ST_IDLE;
            intrq            <= 1'b0;
            non_dma          <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                pcn[i]      <= 8'd0;
                seek_st0[i] <= 8'h00;
            end
            drive_busy       <= 4'b0000;
            seek_int_pend    <= 4'b0000;
            reset_irq_cnt    <= 16'(RESET_DELAY_CLKS);
            for (int i = 0; i < 4; i++)
                seek_cnt[i]  <= 21'd0;
            id_delay_cnt     <= 20'd0;
            id_turns         <= 2'd0;
            sd_rd            <= 2'b00;
            sd_wr            <= 2'b00;
            sd_ack_seen      <= 1'b0;
            tc_latched       <= 1'b0;
            sub_blk          <= 1'b0;
            eot_is_nd        <= 1'b0;
            img_mounted_prev <= img_mounted;
            media_chg_pend   <= 2'b00;
        end else begin
            // Track live floppy swaps after the FDC has received at least one command
            img_mounted_prev <= img_mounted;
            for (int d = 0; d < 2; d++) begin
                if (fdc_seen_cmd && img_mounted[d] && !img_mounted_prev[d])
                    media_chg_pend[d] <= 1'b1;
            end

            // Background timers: reset drive-ready polling & RECALIBRATE/SEEK completion
            if (reset_irq_cnt != 16'd0) begin
                if (reset_irq_cnt == 16'd1) begin
                    if (state == ST_IDLE && !fifo_wr) begin
                        reset_irq_cnt <= 16'd0;
                        for (int i = 0; i < 4; i++)
                            seek_st0[i] <= 8'hC0 | i[7:0];
                        seek_int_pend <= 4'b1111;
                        intrq         <= 1'b1;
                    end
                end else begin
                    reset_irq_cnt <= reset_irq_cnt - 16'd1;
                end
            end

            for (int d = 0; d < 4; d++) begin
                if (seek_cnt[d] == 21'd1) begin
                    if (seek_steps[d] != 8'd0) begin
                        seek_steps[d] <= seek_steps[d] - 8'd1;
                        seek_cnt[d]   <= step_clks;
                    end else begin
                        seek_cnt[d]      <= 21'd0;
                        pcn[d]           <= seek_pcn[d];
                        seek_st0[d]      <= seek_end[d];
                        seek_int_pend[d] <= 1'b1;
                        intrq            <= 1'b1;
                        if (d < 2)
                            head_pos[d[0]] <= seek_pcn[d];
                    end
                end else if (seek_cnt[d] != 21'd0) begin
                    seek_cnt[d] <= seek_cnt[d] - 21'd1;
                end
            end

            if (media_chg_pend != 2'b00 && state == ST_IDLE && !fifo_wr &&
                reset_irq_cnt == 16'd0 && !seeking && !intrq) begin
                if (media_chg_pend[0]) begin
                    media_chg_pend[0] <= 1'b0;
                    seek_st0[0]       <= {4'hC, !mounted[0], 3'd0};
                    seek_int_pend[0]  <= 1'b1;
                    intrq             <= 1'b1;
                end else begin
                    media_chg_pend[1] <= 1'b0;
                    seek_st0[1]       <= {4'hC, !mounted[1], 3'd1};
                    seek_int_pend[1]  <= 1'b1;
                    intrq             <= 1'b1;
                end
            end

            // Latch asynchronous terminal count pulse (Tandy 2000 FLDTC*) during execution states
            if (tc_pulse && (
                state == ST_SD_RD_REQ    || state == ST_SD_RD_WAIT   ||
                state == ST_EXEC_RD_PRE  || state == ST_EXEC_RD_XFER ||
                state == ST_EXEC_RD_EOT_WAIT ||
                state == ST_EXEC_WR_XFER || state == ST_EXEC_WR_PAD  ||
                state == ST_SD_WR_REQ    || state == ST_SD_WR_WAIT   ||
                state == ST_FMT_ID_XFER  || state == ST_FMT_FILL
            )) begin
                tc_latched <= 1'b1;
            end

            case (state)
                // -------------------------------------------------------------
                // IDLE: wait for command opcode write on 0x8062
                // -------------------------------------------------------------
                ST_IDLE: begin
                    if (fifo_wr) begin
                        logic [3:0] n_args;
                        fdc_seen_cmd <= 1'b1;
                        cmd_op5      <= host_wdata[4:0];
                        cmd_op_mt    <= host_wdata[7];
                        arg_idx      <= 4'd0;
                        n_args       = cmd_arg_count(host_wdata[4:0]);
                        arg_total    <= n_args;
                        // Any command write (including SENSE INTERRUPT STATUS) drops INTRQ
                        intrq        <= 1'b0;
                        if (n_args == 4'd0)
                            state <= ST_CMD_DISPATCH;
                        else
                            state <= ST_CMD_ARG;
                    end
                end

                // -------------------------------------------------------------
                // Collect Command Parameter Bytes
                // -------------------------------------------------------------
                ST_CMD_ARG: begin
                    if (fifo_wr) begin
                        cmd_args[arg_idx[2:0]] <= host_wdata[7:0];
                        if ((arg_idx + 4'd1) >= arg_total)
                            state <= ST_CMD_DISPATCH;
                        else
                            arg_idx <= arg_idx + 4'd1;
                    end
                end

                // -------------------------------------------------------------
                // Command Dispatch
                // -------------------------------------------------------------
                ST_CMD_DISPATCH: begin
                    logic [1:0] us;
                    logic       hd;
                    logic       drv_ok;
                    logic [7:0] c_cnt;
                    logic [1:0] h_cnt;
                    logic [4:0] s_cnt;
                    logic       t0_s10;
                    logic       t40_key;
                    logic       fs2k_en;
                    logic       cyl_match;
                    logic       drv_wp;

                    id_turns  <= 2'd0;
                    us        = cmd_args[0][1:0];
                    hd        = cmd_args[0][2];
                    drv_ok    = !us[1] && mounted[us[0]];
                    c_cnt     = us[0] ? drv_cyls[1]       : drv_cyls[0];
                    h_cnt     = us[0] ? drv_heads[1]      : drv_heads[0];
                    t0_s10    = us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0];
                    t40_key   = us[0] ? drv_trk40_key[1]  : drv_trk40_key[0];
                    fs2k_en   = us[0] ? drv_fs2k[1]       : drv_fs2k[0];
                    s_cnt     = us[0] ? drv_spt[1]        : drv_spt[0];
                    drv_wp    = !us[1] && wp[us[0]];
                    cyl_match = (cmd_args[1] == pcn[us]) ||
                                ((c_cnt == 8'd40) && !pcn[us][0] && ({1'b0, pcn[us][7:1]} == cmd_args[1]));

                    case (cmd_op5)
                        // SPECIFY (0x03)
                        5'h03: begin
                            non_dma <= cmd_args[1][0];
                            srt     <= cmd_args[0][7:4];
                            state   <= ST_IDLE;
                        end

                        // SENSE DRIVE STATUS (0x04)
                        5'h04: begin
                            res_bytes[0] <= {
                                1'b0,
                                drv_wp,
                                drv_ok,                             // Ready matches mounted drive
                                (!us[1]) && (pcn[us] == 8'd0),      // T0 (drives 0/1 only)
                                motor_on,                           // TS input = MTRON
                                hd,
                                us
                            };
                            res_idx   <= 3'd0;
                            res_total <= 3'd1;
                            state     <= ST_RESULT;
                        end

                        // RECALIBRATE (0x07)
                        5'h07: begin
                            drive_busy[us] <= 1'b1;
                            seek_pcn[us]   <= 8'd0;
                            // Not ready: IC=01, SE=1, NR=1. The boot ROM needs this to go on to the hard disk
                            seek_end[us]   <= drv_ok ? {2'b00, 3'b100, 1'b0, us} : {2'b01, 3'b101, 1'b0, us};
                            if (!fast && drv_ok && ((head_pos[us[0]]) != 8'd0)) begin
                                seek_steps[us] <= (head_pos[us[0]]) - 8'd1;
                                seek_cnt[us]   <= step_clks;
                            end else begin
                                seek_steps[us] <= 8'd0;
                                seek_cnt[us]   <= 21'(SEEK_DELAY_CLKS);
                            end
                            state          <= ST_IDLE;
                        end

                        // SENSE INTERRUPT STATUS (0x08)
                        5'h08: begin
                            intrq <= 1'b0;
                            if (seek_int_pend != 4'b0000) begin
                                logic [1:0] hit_d;
                                logic [3:0] next_pend;
                                if (seek_int_pend[0])      hit_d = 2'd0;
                                else if (seek_int_pend[1]) hit_d = 2'd1;
                                else if (seek_int_pend[2]) hit_d = 2'd2;
                                else                       hit_d = 2'd3;

                                next_pend          = seek_int_pend & ~(4'b0001 << hit_d);
                                seek_int_pend     <= next_pend;
                                drive_busy[hit_d] <= 1'b0;
                                res_bytes[0]      <= seek_st0[hit_d];
                                res_bytes[1]      <= pcn[hit_d];
                                res_idx           <= 3'd0;
                                res_total         <= 3'd2;
                                state             <= ST_RESULT;
                            end else begin
                                res_bytes[0] <= 8'h80; // Invalid command
                                res_idx      <= 3'd0;
                                res_total    <= 3'd1;
                                state        <= ST_RESULT;
                            end
                        end

                        // SEEK (0x0F)
                        5'h0F: begin
                            drive_busy[us] <= 1'b1;
                            seek_pcn[us]   <= drv_ok ? cmd_args[1] : pcn[us];
                            seek_end[us]   <= drv_ok ? {2'b00, 3'b100, hd, us} : {2'b01, 3'b101, hd, us}; // SE=1, or not ready
                            if (!fast && drv_ok && (((cmd_args[1] > pcn[us]) ? (cmd_args[1] - pcn[us]) : (pcn[us] - cmd_args[1])) != 8'd0)) begin
                                seek_steps[us] <= ((cmd_args[1] > pcn[us]) ? (cmd_args[1] - pcn[us]) : (pcn[us] - cmd_args[1])) - 8'd1;
                                seek_cnt[us]   <= step_clks;
                            end else begin
                                seek_steps[us] <= 8'd0;
                                seek_cnt[us]   <= 21'(SEEK_DELAY_CLKS);
                            end
                            state          <= ST_IDLE;
                        end

                        // READ ID (0x0A)
                        5'h0A: begin
                            logic       on_t40_key;
                            logic [7:0] eff_c;
                            // The 80-track drive steps twice per track of a 40-track disk. DOS reads the ID at
                            // cylinder 2 to tell the disks apart: 2 = 80 tracks, 1 = 40 tracks
                            eff_c      = ((c_cnt == 8'd40) && !pcn[us][0]) ? {1'b0, pcn[us][7:1]} : pcn[us];
                            on_t40_key = t40_key && (eff_c == 8'd40);
                            if (!drv_ok || (!on_t40_key && (eff_c >= c_cnt)) || ({1'b0, hd} >= h_cnt)) begin
                                res_bytes[0] <= {2'b01, 2'b00, !drv_ok, hd, us};
                                id_turns     <= drv_ok ? 2'd2 : 2'd0;
                                res_bytes[1] <= drv_ok ? 8'h05 : 8'h00; // ND | MA
                                res_bytes[2] <= 8'h00;
                            end else begin
                                res_bytes[0] <= {2'b00, 3'b000, hd, us};
                                res_bytes[1] <= 8'h00;
                                res_bytes[2] <= 8'h00;
                            end
                            res_bytes[3] <= eff_c;
                            res_bytes[4] <= {7'd0, hd};
                            res_bytes[5] <= fs2k_en ? (((eff_c == 8'd0) && !hd) ? 8'd1 : 8'd101)
                                                    : (on_t40_key ? 8'h90 : 8'd1);
                            res_bytes[6] <= fs2k_en ? (((eff_c == 8'd0) && !hd) ? 8'd2 : 8'd3)
                                                    : 8'd2;
                            res_idx      <= 3'd0;
                            res_total    <= 3'd7;
                            // Half of the 21 ms from one sector ID to the next
                            id_delay_cnt <= fast ? 20'(ID_DELAY_CLKS) : 20'(11 * MS_CLKS);
                            state        <= ST_ID_WAIT;
                        end

                        // READ DATA (0x06) / READ DELETED DATA (0x0C)
                        5'h06, 5'h0C: begin
                            cmd_mt     <= cmd_op_mt;
                            cur_us     <= us;
                            cur_hd     <= hd;
                            cur_c      <= cmd_args[1];
                            cur_h      <= cmd_args[2];
                            cur_r      <= cmd_args[3];
                            cur_n      <= cmd_args[4];
                            cur_eot    <= cmd_args[5];
                            tc_latched <= 1'b0;
                            sub_blk    <= 1'b0;
                            eot_is_nd  <= 1'b0;
                            case (cmd_args[4])
                                8'd0:    sec_len <= 10'd128;
                                8'd1:    sec_len <= 10'd256;
                                default: sec_len <= 10'd512;
                            endcase

                            if (!drv_ok) begin
                                res_bytes[0] <= {2'b01, 3'b001, hd, us}; // NR
                                res_bytes[1] <= 8'h00;
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= cmd_args[1];
                                res_bytes[4] <= cmd_args[2];
                                res_bytes[5] <= cmd_args[3];
                                res_bytes[6] <= cmd_args[4];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else if (!cyl_match ||
                                         !is_sec_valid(cmd_args[1], cmd_args[2], cmd_args[3],
                                                       c_cnt, h_cnt, s_cnt, t0_s10, t40_key, fs2k_en)) begin
                                res_bytes[0] <= {2'b01, 3'b000, hd, us};
                                id_turns     <= 2'd2;
                                res_bytes[1] <= 8'h04; // ND
                                res_bytes[2] <= (!cyl_match) ? 8'h10 : 8'h00; // WC
                                res_bytes[3] <= cmd_args[1];
                                res_bytes[4] <= cmd_args[2];
                                res_bytes[5] <= cmd_args[3];
                                res_bytes[6] <= cmd_args[4];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else begin
                                state <= ST_SD_RD_REQ;
                            end
                        end

                        // WRITE DATA (0x05) / WRITE DELETED DATA (0x09)
                        5'h05, 5'h09: begin
                            cmd_mt       <= cmd_op_mt;
                            cur_us       <= us;
                            cur_hd       <= hd;
                            cur_c        <= cmd_args[1];
                            cur_h        <= cmd_args[2];
                            cur_r        <= cmd_args[3];
                            cur_n        <= cmd_args[4];
                            cur_eot      <= cmd_args[5];
                            is_format_wr <= 1'b0;
                            tc_latched   <= 1'b0;
                            sub_blk      <= 1'b0;
                            eot_is_nd    <= 1'b0;
                            byte_idx     <= 10'd0;
                            case (cmd_args[4])
                                8'd0:    sec_len <= 10'd128;
                                8'd1:    sec_len <= 10'd256;
                                default: sec_len <= 10'd512;
                            endcase

                            if (!drv_ok) begin
                                res_bytes[0] <= {2'b01, 3'b001, hd, us}; // NR
                                res_bytes[1] <= 8'h00;
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= cmd_args[1];
                                res_bytes[4] <= cmd_args[2];
                                res_bytes[5] <= cmd_args[3];
                                res_bytes[6] <= cmd_args[4];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else if (drv_wp) begin
                                res_bytes[0] <= {2'b01, 3'b000, hd, us};
                                res_bytes[1] <= 8'h02; // NW (Not Writable)
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= cmd_args[1];
                                res_bytes[4] <= cmd_args[2];
                                res_bytes[5] <= cmd_args[3];
                                res_bytes[6] <= cmd_args[4];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else if (!cyl_match ||
                                         !is_sec_valid(cmd_args[1], cmd_args[2], cmd_args[3],
                                                       c_cnt, h_cnt, s_cnt, t0_s10, t40_key, fs2k_en)) begin
                                res_bytes[0] <= {2'b01, 3'b000, hd, us};
                                id_turns     <= 2'd2;
                                res_bytes[1] <= 8'h04; // ND
                                res_bytes[2] <= (!cyl_match) ? 8'h10 : 8'h00;
                                res_bytes[3] <= cmd_args[1];
                                res_bytes[4] <= cmd_args[2];
                                res_bytes[5] <= cmd_args[3];
                                res_bytes[6] <= cmd_args[4];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else begin
                                state <= ST_EXEC_WR_XFER;
                            end
                        end

                        // FORMAT TRACK (0x0D)
                        5'h0D: begin
                            cur_us       <= us;
                            cur_hd       <= hd;
                            cur_c        <= pcn[us];
                            cur_h        <= {7'd0, hd};
                            cur_r        <= 8'd1;
                            cur_n        <= cmd_args[1];
                            fmt_sc       <= cmd_args[2];
                            fmt_fill     <= cmd_args[4];
                            fmt_idx      <= 8'd0;
                            fmt_hdr_pos  <= 2'd0;
                            is_format_wr <= 1'b1;
                            tc_latched   <= 1'b0;

                            if (!drv_ok || drv_wp) begin
                                res_bytes[0] <= {2'b01, 2'b00, !drv_ok, hd, us};
                                res_bytes[1] <= drv_ok ? 8'h02 : 8'h00; // NW
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= pcn[us];
                                res_bytes[4] <= {7'd0, hd};
                                res_bytes[5] <= 8'd1;
                                res_bytes[6] <= cmd_args[1];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else if (cmd_args[2] == 8'd0) begin
                                res_bytes[0] <= {2'b00, 3'b000, hd, us};
                                res_bytes[1] <= 8'h00;
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= pcn[us];
                                res_bytes[4] <= {7'd0, hd};
                                res_bytes[5] <= 8'd1;
                                res_bytes[6] <= cmd_args[1];
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else begin
                                state <= ST_FMT_ID_XFER;
                            end
                        end

                        // Invalid opcode -> 1-byte Result ST0 = 0x80 (no IRQ)
                        default: begin
                            res_bytes[0] <= 8'h80;
                            res_idx      <= 3'd0;
                            res_total    <= 3'd1;
                            state        <= ST_RESULT;
                        end
                    endcase
                end

                // -------------------------------------------------------------
                // READ ID / Error Completion Delay (~50 us before INTRQ)
                // -------------------------------------------------------------
                ST_ID_WAIT: begin
                    if (!fast && (head_load_cnt != 25'd0)) begin
                        // Wait for the head
                    end else if (!fast && (id_turns != 2'd0)) begin
                        if (index_tick)
                            id_turns <= id_turns - 2'd1;
                    end else if (id_delay_cnt <= 20'd1) begin
                        id_delay_cnt <= 20'd0;
                        intrq        <= 1'b1;
                        state        <= ST_RESULT;
                    end else begin
                        id_delay_cnt <= id_delay_cnt - 20'd1;
                    end
                end

                // -------------------------------------------------------------
                // SD Sector Read Handshake (512 bytes into sec_buf)
                // -------------------------------------------------------------
                ST_SD_RD_REQ: begin
                    if (tc_latched || tc_pulse) begin
                        res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                        res_bytes[1] <= 8'h00;
                        res_bytes[2] <= 8'h00;
                        res_bytes[3] <= cur_c;
                        res_bytes[4] <= cur_h;
                        res_bytes[5] <= cur_r;
                        res_bytes[6] <= cur_n;
                        res_idx      <= 3'd0;
                        res_total    <= 3'd7;
                        tc_latched   <= 1'b0;
                        sub_blk      <= 1'b0;
                        intrq        <= 1'b1;
                        state        <= ST_RESULT;
                    end else begin
                        active_lba  <= calc_lba + {31'd0, sub_blk};
                        sd_rd       <= cur_us[0] ? 2'b10 : 2'b01;
                        sd_ack_seen <= 1'b0;
                        state       <= ST_SD_RD_WAIT;
                    end
                end

                ST_SD_RD_WAIT: begin
                    logic ack_cur;
                    ack_cur = cur_us[0] ? sd_ack[1] : sd_ack[0];
                    if (ack_cur) begin
                        sd_rd       <= 2'b00;
                        sd_ack_seen <= 1'b1;
                    end else if (sd_ack_seen) begin
                        if (tc_latched || tc_pulse) begin
                            res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                            res_bytes[1] <= 8'h00;
                            res_bytes[2] <= 8'h00;
                            res_bytes[3] <= cur_c;
                            res_bytes[4] <= cur_h;
                            res_bytes[5] <= cur_r;
                            res_bytes[6] <= cur_n;
                            res_idx      <= 3'd0;
                            res_total    <= 3'd7;
                            tc_latched   <= 1'b0;
                            sub_blk      <= 1'b0;
                            intrq        <= 1'b1;
                            state        <= ST_RESULT;
                        end else begin
                            byte_idx <= 10'd0;
                            state    <= ST_EXEC_RD_PRE;
                        end
                    end
                end

                // 1-cycle BRAM prefetch so xfer_byte_reg is valid before DRQ/RQM
                ST_EXEC_RD_PRE: begin
                    if (tc_latched || tc_pulse) begin
                        res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                        res_bytes[1] <= 8'h00;
                        res_bytes[2] <= 8'h00;
                        res_bytes[3] <= cur_c;
                        res_bytes[4] <= cur_h;
                        res_bytes[5] <= cur_r;
                        res_bytes[6] <= cur_n;
                        res_idx      <= 3'd0;
                        res_total    <= 3'd7;
                        tc_latched   <= 1'b0;
                        sub_blk      <= 1'b0;
                        intrq        <= 1'b1;
                        state        <= ST_RESULT;
                    end else begin
                        state <= ST_EXEC_RD_XFER;
                    end
                end

                // -------------------------------------------------------------
                // READ DATA Execution Transfer (DMA or Non-DMA)
                // -------------------------------------------------------------
                ST_EXEC_RD_XFER: begin
                    logic xfer_strobe;
                    xfer_strobe = non_dma ? (fifo_rd && byte_rdy) : dma_rd;
                    if (xfer_strobe) begin
                        logic hit_tc;
                        logic last_byte;
                        hit_tc    = tc_latched || tc_pulse;
                        last_byte = ((byte_idx + 10'd1) >= sec_len);

                        if (!hit_tc && last_byte && (cur_n == 8'd3) && !sub_blk) begin
                            // Fetch 2nd 512-byte half of a 1024-byte (N=3) sector
                            sub_blk <= 1'b1;
                            state   <= ST_SD_RD_REQ;
                        end else if (hit_tc || last_byte) begin
                            // Advance C/H/R at end of sector (matching i8272A / MAME upd765.cpp:
                            // increment R whenever R != EOT, even when R > EOT, and wrap on R == EOT)
                            logic [7:0] next_c, next_h, next_r;
                            logic       hit_eot_no_tc;
                            logic       next_valid;
                            hit_eot_no_tc = 1'b0;
                            sub_blk      <= 1'b0;

                            if (cur_r != cur_eot) begin
                                next_c = cur_c;
                                next_h = cur_h;
                                next_r = cur_r + 8'd1;
                            end else if (cmd_mt && (cur_h == 8'd0) && ((cur_us[0] ? drv_heads[1] : drv_heads[0]) == 2'd2)) begin
                                next_c = cur_c;
                                next_h = 8'd1;
                                next_r = 8'd1;
                            end else begin
                                if (!hit_tc) begin
                                    next_c        = cur_c;
                                    next_h        = cur_h;
                                    next_r        = cur_r;
                                    hit_eot_no_tc = 1'b1;
                                end else begin
                                    next_c = cur_c + 8'd1;
                                    next_h = cmd_mt ? 8'd0 : cur_h;
                                    next_r = 8'd1;
                                end
                            end

                            cur_c <= next_c;
                            cur_h <= next_h;
                            cur_r <= next_r;

                            next_valid = is_sec_valid(
                                next_c, next_h, next_r,
                                cur_us[0] ? drv_cyls[1]       : drv_cyls[0],
                                cur_us[0] ? drv_heads[1]      : drv_heads[0],
                                cur_us[0] ? drv_spt[1]        : drv_spt[0],
                                cur_us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0],
                                cur_us[0] ? drv_trk40_key[1]  : drv_trk40_key[0],
                                cur_us[0] ? drv_fs2k[1]       : drv_fs2k[0]
                            );

                            if (hit_tc) begin
                                res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                                res_bytes[1] <= 8'h00;
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= next_c;
                                res_bytes[4] <= next_h;
                                res_bytes[5] <= next_r;
                                res_bytes[6] <= cur_n;
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                tc_latched   <= 1'b0;
                                intrq        <= 1'b1;
                                state        <= ST_RESULT;
                            end else if (hit_eot_no_tc) begin
                                // Give host DMA0/BIOS as long as a real sector takes (16 ms) to pulse async FLDTC*
                                // after the last byte of the EOT sector before reporting EN error.
                                eot_is_nd    <= 1'b0;
                                tc_wait_cnt  <= 20'(TC_WAIT_CLKS);
                                state        <= ST_EXEC_RD_EOT_WAIT;
                            end else if (!next_valid) begin
                                // Give host DMA0/BIOS 16 ms to pulse async FLDTC* (e.g., R=105 with EOT=5)
                                // before reporting ND error.
                                eot_is_nd    <= 1'b1;
                                tc_wait_cnt  <= 20'(TC_WAIT_CLKS);
                                state        <= ST_EXEC_RD_EOT_WAIT;
                            end else begin
                                // Multi-sector read: fetch next sector
                                state <= ST_SD_RD_REQ;
                            end
                        end else begin
                            byte_idx <= byte_idx + 10'd1;
                            state    <= ST_EXEC_RD_PRE;
                        end
                    end else if (tc_latched || tc_pulse) begin
                        // Asynchronous TC (Tandy 2000 FLDTC* asserted between DMA transfers)
                        logic [7:0] next_c, next_h, next_r;
                        sub_blk <= 1'b0;
                        if ((byte_idx == 10'd0) && !sub_blk) begin
                            next_c = cur_c;
                            next_h = cur_h;
                            next_r = cur_r;
                        end else if (cur_r != cur_eot) begin
                            next_c = cur_c;
                            next_h = cur_h;
                            next_r = cur_r + 8'd1;
                        end else if (cmd_mt && (cur_h == 8'd0) && ((cur_us[0] ? drv_heads[1] : drv_heads[0]) == 2'd2)) begin
                            next_c = cur_c;
                            next_h = 8'd1;
                            next_r = 8'd1;
                        end else begin
                            next_c = cur_c + 8'd1;
                            next_h = cmd_mt ? 8'd0 : cur_h;
                            next_r = 8'd1;
                        end
                        cur_c        <= next_c;
                        cur_h        <= next_h;
                        cur_r        <= next_r;
                        res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                        res_bytes[1] <= 8'h00;
                        res_bytes[2] <= 8'h00;
                        res_bytes[3] <= next_c;
                        res_bytes[4] <= next_h;
                        res_bytes[5] <= next_r;
                        res_bytes[6] <= cur_n;
                        res_idx      <= 3'd0;
                        res_total    <= 3'd7;
                        tc_latched   <= 1'b0;
                        intrq        <= 1'b1;
                        state        <= ST_RESULT;
                    end
                end

                // -------------------------------------------------------------
                // EOT Terminal Count Wait (16 ms window for async FLDTC*)
                // -------------------------------------------------------------
                ST_EXEC_RD_EOT_WAIT: begin
                    if (tc_latched || tc_pulse) begin
                        logic [7:0] next_c, next_h, next_r;
                        if (eot_is_nd) begin
                            next_c = cur_c;
                            next_h = cur_h;
                            next_r = cur_r;
                        end else begin
                            next_c = cur_c + 8'd1;
                            next_h = cmd_mt ? 8'd0 : cur_h;
                            next_r = 8'd1;
                        end
                        cur_c        <= next_c;
                        cur_h        <= next_h;
                        cur_r        <= next_r;
                        res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                        res_bytes[1] <= 8'h00;
                        res_bytes[2] <= 8'h00;
                        res_bytes[3] <= next_c;
                        res_bytes[4] <= next_h;
                        res_bytes[5] <= next_r;
                        res_bytes[6] <= cur_n;
                        res_idx      <= 3'd0;
                        res_total    <= 3'd7;
                        tc_wait_cnt  <= 20'd0;
                        tc_latched   <= 1'b0;
                        eot_is_nd    <= 1'b0;
                        intrq        <= 1'b1;
                        state        <= ST_RESULT;
                    end else if (tc_wait_cnt <= 20'd1) begin
                        res_bytes[0] <= {2'b01, 3'b000, cur_hd, cur_us};
                        res_bytes[1] <= eot_is_nd ? 8'h04 : 8'h80; // ND or EN (without TC)
                        res_bytes[2] <= 8'h00;
                        res_bytes[3] <= cur_c;
                        res_bytes[4] <= cur_h;
                        res_bytes[5] <= cur_r;
                        res_bytes[6] <= cur_n;
                        res_idx      <= 3'd0;
                        res_total    <= 3'd7;
                        tc_wait_cnt  <= 20'd0;
                        eot_is_nd    <= 1'b0;
                        intrq        <= 1'b1;
                        state        <= ST_RESULT;
                    end else begin
                        tc_wait_cnt <= tc_wait_cnt - 20'd1;
                    end
                end

                // -------------------------------------------------------------
                // WRITE DATA Execution Transfer (DMA or Non-DMA)
                // -------------------------------------------------------------
                ST_EXEC_WR_XFER: begin
                    logic xfer_strobe;
                    xfer_strobe = non_dma ? (fifo_wr && byte_rdy) : dma_wr;
                    if (xfer_strobe) begin
                        logic hit_tc;
                        logic last_byte;
                        hit_tc    = tc_latched || tc_pulse;
                        last_byte = ((byte_idx + 10'd1) >= sec_len);
                        if (hit_tc)
                            tc_latched <= 1'b1;

                        if (hit_tc || last_byte) begin
                            if ((byte_idx + 10'd1) < 10'd512) begin
                                byte_idx <= byte_idx + 10'd1;
                                state    <= ST_EXEC_WR_PAD;
                            end else begin
                                state <= ST_SD_WR_REQ;
                            end
                        end else begin
                            byte_idx <= byte_idx + 10'd1;
                        end
                    end else if (tc_latched || tc_pulse) begin
                        if (byte_idx == 10'd0) begin
                            res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                            res_bytes[1] <= 8'h00;
                            res_bytes[2] <= 8'h00;
                            res_bytes[3] <= cur_c;
                            res_bytes[4] <= cur_h;
                            res_bytes[5] <= cur_r;
                            res_bytes[6] <= cur_n;
                            res_idx      <= 3'd0;
                            res_total    <= 3'd7;
                            tc_latched   <= 1'b0;
                            intrq        <= 1'b1;
                            state        <= ST_RESULT;
                        end else begin
                            state <= ST_EXEC_WR_PAD;
                        end
                    end
                end

                // Pad partial sector writes up to 512 bytes before committing to SD
                ST_EXEC_WR_PAD: begin
                    if (byte_idx == 10'd511)
                        state <= ST_SD_WR_REQ;
                    else
                        byte_idx <= byte_idx + 10'd1;
                end

                // -------------------------------------------------------------
                // FORMAT TRACK: Receive 4-byte sector IDs and fill 512-B sector
                // -------------------------------------------------------------
                ST_FMT_ID_XFER: begin
                    logic xfer_strobe;
                    xfer_strobe = non_dma ? (fifo_wr && byte_rdy) : dma_wr;
                    if (xfer_strobe) begin
                        if (tc_pulse)
                            tc_latched <= 1'b1;
                        case (fmt_hdr_pos)
                            2'd0: cur_c <= host_wdata[7:0];
                            2'd1: cur_h <= host_wdata[7:0];
                            2'd2: cur_r <= host_wdata[7:0];
                            2'd3: cur_n <= host_wdata[7:0];
                        endcase
                        if (fmt_hdr_pos == 2'd3) begin
                            fmt_hdr_pos <= 2'd0;
                            byte_idx    <= 10'd0;
                            state       <= ST_FMT_FILL;
                        end else begin
                            fmt_hdr_pos <= fmt_hdr_pos + 2'd1;
                        end
                    end
                end

                ST_FMT_FILL: begin
                    if (byte_idx == 10'd511) begin
                        if (fmt_fits) begin
                            state <= ST_SD_WR_REQ;
                        end else begin
                            // The image has no place for this sector: go on without writing it
                            sd_ack_seen <= 1'b1;
                            state       <= ST_SD_WR_WAIT;
                        end
                    end else
                        byte_idx <= byte_idx + 10'd1;
                end

                // -------------------------------------------------------------
                // SD Sector Write Handshake (commit 512 bytes from sec_buf)
                // -------------------------------------------------------------
                ST_SD_WR_REQ: begin
                    active_lba  <= calc_lba;
                    sd_wr       <= cur_us[0] ? 2'b10 : 2'b01;
                    sd_ack_seen <= 1'b0;
                    tc_wait_cnt <= 20'(TC_WAIT_CLKS);
                    state       <= ST_SD_WR_WAIT;
                end

                ST_SD_WR_WAIT: begin
                    logic ack_cur;
                    ack_cur = cur_us[0] ? sd_ack[1] : sd_ack[0];
                    if (ack_cur) begin
                        sd_wr       <= 2'b00;
                        sd_ack_seen <= 1'b1;
                    end else if (sd_ack_seen && !is_format_wr && wr_track_end && !tc_latched && (tc_wait_cnt != 20'd0)) begin
                        // Last sector: wait for async FLDTC* as in a read
                        tc_wait_cnt <= tc_wait_cnt - 20'd1;
                    end else if (sd_ack_seen) begin
                        if (is_format_wr) begin
                            if (!fast && !index_tick && (tc_latched || ((fmt_idx + 8'd1) >= fmt_sc))) begin
                                // A format ends at the index hole
                            end else if (tc_latched || ((fmt_idx + 8'd1) >= fmt_sc)) begin
                                res_bytes[0] <= {2'b00, 3'b000, cur_hd, cur_us};
                                res_bytes[1] <= 8'h00;
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= cur_c;
                                res_bytes[4] <= cur_h;
                                res_bytes[5] <= cur_r;
                                res_bytes[6] <= cur_n;
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                intrq        <= 1'b1;
                                state        <= ST_RESULT;
                            end else begin
                                fmt_idx <= fmt_idx + 8'd1;
                                state   <= ST_FMT_ID_XFER;
                            end
                        end else begin
                            // Advance C/H/R after WRITE DATA sector commit (matching i8272A / MAME upd765.cpp)
                            logic [7:0] next_c, next_h, next_r;
                            logic       hit_eot_no_tc;
                            logic       next_valid;
                            hit_eot_no_tc = 1'b0;

                            if (cur_r != cur_eot) begin
                                next_c = cur_c;
                                next_h = cur_h;
                                next_r = cur_r + 8'd1;
                            end else if (cmd_mt && (cur_h == 8'd0) && ((cur_us[0] ? drv_heads[1] : drv_heads[0]) == 2'd2)) begin
                                next_c = cur_c;
                                next_h = 8'd1;
                                next_r = 8'd1;
                            end else begin
                                if (!tc_latched) begin
                                    next_c        = cur_c;
                                    next_h        = cur_h;
                                    next_r        = cur_r;
                                    hit_eot_no_tc = 1'b1;
                                end else begin
                                    next_c = cur_c + 8'd1;
                                    next_h = cmd_mt ? 8'd0 : cur_h;
                                    next_r = 8'd1;
                                end
                            end

                            cur_c <= next_c;
                            cur_h <= next_h;
                            cur_r <= next_r;

                            next_valid = is_sec_valid(
                                next_c, next_h, next_r,
                                cur_us[0] ? drv_cyls[1]       : drv_cyls[0],
                                cur_us[0] ? drv_heads[1]      : drv_heads[0],
                                cur_us[0] ? drv_spt[1]        : drv_spt[0],
                                cur_us[0] ? drv_trk0_spt10[1] : drv_trk0_spt10[0],
                                cur_us[0] ? drv_trk40_key[1]  : drv_trk40_key[0],
                                cur_us[0] ? drv_fs2k[1]       : drv_fs2k[0]
                            );

                            if (tc_latched || hit_eot_no_tc) begin
                                res_bytes[0] <= {hit_eot_no_tc ? 2'b01 : 2'b00, 3'b000, cur_hd, cur_us};
                                res_bytes[1] <= hit_eot_no_tc ? 8'h80 : 8'h00;
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= next_c;
                                res_bytes[4] <= next_h;
                                res_bytes[5] <= next_r;
                                res_bytes[6] <= cur_n;
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                intrq        <= 1'b1;
                                state        <= ST_RESULT;
                            end else if (!next_valid) begin
                                res_bytes[0] <= {2'b01, 3'b000, cur_hd, cur_us};
                                res_bytes[1] <= 8'h04; // ND
                                res_bytes[2] <= 8'h00;
                                res_bytes[3] <= next_c;
                                res_bytes[4] <= next_h;
                                res_bytes[5] <= next_r;
                                res_bytes[6] <= cur_n;
                                res_idx      <= 3'd0;
                                res_total    <= 3'd7;
                                id_delay_cnt <= 20'(ID_DELAY_CLKS);
                                state        <= ST_ID_WAIT;
                            end else begin
                                byte_idx <= 10'd0;
                                state    <= ST_EXEC_WR_XFER;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // RESULT Phase: host reads res_total bytes from 0x8062
                // -------------------------------------------------------------
                ST_RESULT: begin
                    if (fifo_rd) begin
                        // First result read clears INTRQ for execution commands
                        if (cmd_op5 != 5'h08)
                            intrq <= 1'b0;
                        if ((res_idx + 3'd1) >= res_total)
                            state <= ST_IDLE;
                        else
                            res_idx <= res_idx + 3'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
