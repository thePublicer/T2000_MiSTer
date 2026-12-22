//============================================================================
//
//  Tandy 2000 / Tandy 2000HD - MiSTer FPGA Core
//
//  Ported from MAME tandy2k.cpp & tandy2k_hdc.cpp, reusing the s80x86 80186
//  CPU core, i80186_pcb, i8272_fdc, and DDRAM adapter from Mindset_MiSTer.
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used in this core /////////

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_SCALER     = 0;
assign VGA_DISABLE    = 0;
assign HDMI_FREEZE    = 0;
assign HDMI_BLACKOUT  = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S   = 1;
assign AUDIO_MIX = 0;
assign VGA_SL    = status[9:8];

assign BUTTONS = 0;

//////////////////////////////////////////////////////////////////

`include "build_id.v"
localparam CONF_STR = {
	"T2000;;",
	"-;",
	"S0,IMGDSK,Mount Floppy A:;",
	"S1,IMGDSK,Mount Floppy B:;",
	"S2,HDVIMG,Mount Hard Disk C:;",
	"S3,HDVIMG,Mount Hard Disk D:;",
	"S4,PRNTXT,Mount Printer Output:;",
	"-;",
	"P1,Hardware;",
	"P1O[14:12],RAM Size,768 KB,128 KB,256 KB,384 KB,512 KB,640 KB,896 KB;",
	"P1O[15],Hard Disk (2000HD),Enabled,Disabled;",
	"P1O[19],Hi-Res Board (at reset),Installed,Removed;",
	"P1O[20],Floppy Speed,Original,Fast;",
	"P2,Audio & Video;",
	"P2O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P2O[6:4],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",
	"P2O[9:8],Scanlines,None,25%,50%,75%;",
	"P2O[18:17],Monitor,Color,Green,Amber,VM-1;",
	"P2O[16],Speaker,Enabled,Muted;",
	"-;",
	"T[0],Reset;",
	"R[0],Reset and close OSD;",
	"v,0;",
	"V,v",`BUILD_DATE
};

wire         forced_scandoubler;
wire   [1:0] buttons;
wire [127:0] status;
wire  [10:0] ps2_key;
wire         led_caps, led_num; // Keyboard lights
wire  [24:0] ps2_mouse;
wire  [21:0] gamma_bus;
wire  [64:0] rtc;

wire         ioctl_download;
wire   [7:0] ioctl_index;
wire  [24:0] ioctl_addr;
wire   [7:0] ioctl_dout;
wire         ioctl_wr;
wire         ioctl_wait;

wire   [4:0] img_mounted;
wire         img_readonly;
wire  [63:0] img_size;
wire  [31:0] sd_lba[5];
wire   [5:0] sd_blk_cnt[5];
assign sd_blk_cnt[0] = 6'd0;
assign sd_blk_cnt[1] = 6'd0;
assign sd_blk_cnt[2] = 6'd0;
assign sd_blk_cnt[3] = 6'd0;
assign sd_blk_cnt[4] = 6'd0;
wire   [4:0] sd_rd;
wire   [4:0] sd_wr;
wire   [4:0] sd_ack;
wire   [8:0] sd_buff_addr;
wire   [7:0] sd_buff_dout;
wire   [7:0] sd_buff_din[5];
wire         sd_buff_wr;

hps_io #(.CONF_STR(CONF_STR), .VDNUM(5), .BLKSZ(2)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(gamma_bus),

	.forced_scandoubler(forced_scandoubler),

	.buttons(buttons),
	.status(status),
	.RTC(rtc),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wr(ioctl_wr),
	.ioctl_wait(ioctl_wait),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba(sd_lba),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),

	.ps2_key(ps2_key),
	.ps2_kbd_led_use(3'b011),
	.ps2_kbd_led_status({1'b0, led_num, led_caps}),
	.ps2_mouse(ps2_mouse)
);

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_sys; // 56.000 MHz
wire pll_locked;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.locked(pll_locked)
);

wire reset = RESET | status[0] | buttons[1] | ~pll_locked;

///////////////////////   RAM SIZE SELECTION   ///////////////////

reg [2:0] ram_size_sel;
always @(*) begin
	case (status[14:12])
		3'd1:    ram_size_sel = 3'd0; // 128 KB
		3'd2:    ram_size_sel = 3'd1; // 256 KB
		3'd3:    ram_size_sel = 3'd2; // 384 KB
		3'd4:    ram_size_sel = 3'd3; // 512 KB
		3'd5:    ram_size_sel = 3'd4; // 640 KB
		3'd6:    ram_size_sel = 3'd6; // 896 KB
		default: ram_size_sel = 3'd5; // 768 KB (default)
	endcase
end

///////////////////////   DDR3 SYSTEM RAM   //////////////////////

wire        ext_ram_req;
wire [19:1] ext_ram_addr;
wire        ext_ram_wr;
wire  [1:0] ext_ram_be;
wire [15:0] ext_ram_wdata;
wire [15:0] ext_ram_rdata;
wire        ext_ram_ack;

wire ddram_hard_reset = RESET | ~pll_locked;
wire ddram_soft_reset = reset | (ioctl_download && (ioctl_index == 8'd0));

assign DDRAM_CLK = clk_sys;

tandy2k_ddram ddram
(
	.clk              (clk_sys),
	.reset            (ddram_hard_reset),
	.cpu_reset        (ddram_soft_reset),

	.req              (ext_ram_req),
	.addr             (ext_ram_addr),
	.wr               (ext_ram_wr),
	.be               (ext_ram_be),
	.wdata            (ext_ram_wdata),
	.rdata            (ext_ram_rdata),
	.ack              (ext_ram_ack),

	.DDRAM_BUSY       (DDRAM_BUSY),
	.DDRAM_BURSTCNT   (DDRAM_BURSTCNT),
	.DDRAM_ADDR       (DDRAM_ADDR),
	.DDRAM_DOUT       (DDRAM_DOUT),
	.DDRAM_DOUT_READY (DDRAM_DOUT_READY),
	.DDRAM_RD         (DDRAM_RD),
	.DDRAM_DIN        (DDRAM_DIN),
	.DDRAM_BE         (DDRAM_BE),
	.DDRAM_WE         (DDRAM_WE)
);

///////////////////////   TANDY 2000 CORE   //////////////////////

wire        ce_pix;
wire        hblank, vblank, hsync, vsync, vga_de_core;
wire  [7:0] vga_r_core, vga_g_core, vga_b_core;
wire [15:0] audio_l, audio_r;
wire        led_fdd0, led_fdd1, led_hd;

tandy2k_top #(.USE_EXT_RAM(1'b1)) tandy2k
(
	.clk_sys          (clk_sys),
	.reset            (reset),

	.ioctl_download   (ioctl_download),
	.ioctl_index      (ioctl_index),
	.ioctl_addr       (ioctl_addr),
	.ioctl_dout       (ioctl_dout),
	.ioctl_wr         (ioctl_wr),
	.ioctl_wait       (ioctl_wait),

	.ps2_key          (ps2_key),
	.osd_open         (OSD_STATUS),
	.led_caps         (led_caps),
	.led_num          (led_num),
	.ps2_mouse        (ps2_mouse),
	.rtc              (rtc),
	.ram_size_sel     (ram_size_sel),
	.hdc_en           (~status[15]),
	.hires_board      (~status[19]),
	.floppy_fast      (status[20]),
	.speaker_mute     (status[16]),
	.monitor_sel      (status[18:17]),

	.ext_ram_req      (ext_ram_req),
	.ext_ram_addr     (ext_ram_addr),
	.ext_ram_wr       (ext_ram_wr),
	.ext_ram_be       (ext_ram_be),
	.ext_ram_wdata    (ext_ram_wdata),
	.ext_ram_rdata    (ext_ram_rdata),
	.ext_ram_ack      (ext_ram_ack),

	.uart_rxd         (UART_RXD),
	.uart_txd         (UART_TXD),
	.uart_cts_n       (UART_CTS),
	.uart_rts_n       (UART_RTS),
	.uart_dsr_n       (UART_DSR),
	.uart_dtr_n       (UART_DTR),
	.uart_ri          (1'b1), // RI* active low: not ringing
	.uart_dcd         (1'b0), // DCD* active low: carrier present

	.img_mounted      (img_mounted),
	.img_readonly     (img_readonly),
	.img_size         (img_size),
	.sd_lba0          (sd_lba[0]),
	.sd_lba1          (sd_lba[1]),
	.sd_lba2          (sd_lba[2]),
	.sd_lba3          (sd_lba[3]),
	.sd_lba4          (sd_lba[4]),
	.sd_rd            (sd_rd),
	.sd_wr            (sd_wr),
	.sd_ack           (sd_ack),
	.sd_buff_addr     (sd_buff_addr),
	.sd_buff_dout     (sd_buff_dout),
	.sd_buff_din0     (sd_buff_din[0]),
	.sd_buff_din1     (sd_buff_din[1]),
	.sd_buff_din2     (sd_buff_din[2]),
	.sd_buff_din3     (sd_buff_din[3]),
	.sd_buff_din4     (sd_buff_din[4]),
	.sd_buff_wr       (sd_buff_wr),

	.ce_pix           (ce_pix),
	.vga_r            (vga_r_core),
	.vga_g            (vga_g_core),
	.vga_b            (vga_b_core),
	.vga_hs           (hsync),
	.vga_vs           (vsync),
	.vga_f1           (VGA_F1),
	.vga_interlace    (),
	.vga_hblank       (hblank),
	.vga_vblank       (vblank),
	.vga_de           (vga_de_core),

	.audio_l          (audio_l),
	.audio_r          (audio_r),

	.led_fdd0         (led_fdd0),
	.led_fdd1         (led_fdd1),
	.led_hd           (led_hd),

	.lpr_valid        (),
	.lpr_data         (),
	.dbg_bus_addr     (),
	.dbg_bus_data     (),
	.dbg_io_wr        (),
	.dbg_io_rd        (),
	.dbg_io_word      (),
	.dbg_mem_wr       (),
	.dbg_last_io_addr (),
	.dbg_last_io_data (),
	.dbg_cpu_halted   ()
);

///////////////////////   VIDEO PIPELINE   ///////////////////////

assign CLK_VIDEO = clk_sys;

wire vga_de_mix;
wire freeze_sync;

video_mixer #(.LINE_LENGTH(800), .HALF_DEPTH(0), .GAMMA(1)) video_mixer
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.ce_pix(ce_pix),

	.scandoubler(1'b0),
	.hq2x(1'b0),

	.gamma_bus(gamma_bus),

	.R(vga_r_core),
	.G(vga_g_core),
	.B(vga_b_core),

	.HSync(hsync),
	.VSync(vsync),
	.HBlank(hblank),
	.VBlank(vblank),

	.HDMI_FREEZE(HDMI_FREEZE),
	.freeze_sync(freeze_sync),

	.VGA_R(VGA_R),
	.VGA_G(VGA_G),
	.VGA_B(VGA_B),
	.VGA_VS(VGA_VS),
	.VGA_HS(VGA_HS),
	.VGA_DE(vga_de_mix)
);

wire [1:0] ar = status[122:121];

video_freak video_freak
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.VGA_VS(VGA_VS),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(VGA_DE),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),

	.VGA_DE_IN(vga_de_mix),
	.ARX((!ar) ? 12'd4 : (ar - 1'd1)),
	.ARY((!ar) ? 12'd3 : 12'd0),
	.CROP_SIZE(12'd0),
	.CROP_OFF(5'd0),
	.SCALE(status[6:4])
);

///////////////////////   AUDIO & LEDS   /////////////////////////

assign AUDIO_L = audio_l;
assign AUDIO_R = audio_r;

assign LED_USER  = ioctl_download;
assign LED_DISK  = {1'b1, led_fdd0 | led_fdd1 | led_hd};
assign LED_POWER = {1'b1, ~reset};

endmodule
