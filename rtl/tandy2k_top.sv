//============================================================================
//  Tandy 2000 / Tandy 2000HD - MiSTer FPGA Core
//  Top-Level System Integration (ported from MAME tandy2k.cpp & tandy2k_hdc.cpp)
//
//  Architecture:
//    - Single 56.000 MHz clock domain + exact subsystem clock enables
//    - s80x86 Intel 80186 CPU core + MemArbiter (8.000 MHz pacing)
//    - Intel 80186 Integrated Peripheral Control Block (PCB) with dual-8259A
//      cascade mode, 3 Timers (2.0 MHz), Chip-Selects, 2-ch Bus-Master DMA
//    - Dual Intel 8259A PICs (PIC0 @ 0x0060 -> INT0, PIC1 @ 0x0070 -> INT1)
//    - Intel 8253 PIT (0x0040-0x0047): Speaker (1 MHz), Baud (2 MHz), Refresh
//    - Intel 8255A PPI (0x0050-0x0057): Centronics, Keyboard mux, PCB rev 0x03
//    - Intel 8251A USART (0x0010-0x0013): RS-232 serial
//    - Intel 8272A FDC (0x0030-0x0033, DMA 0x0080, TC 0x0004): Dual 720 KB QD
//    - WD1010/WD1100-11 HDC (0x026C, 0x0270-0x027F): Optional Tandy 2000HD
//    - SMC CRT9007 VPAC + CRT9212 DRB + CRT9021B VAC + 3-plane 640x400 Hi-Res
//    - HLE PS/2 Keyboard & Clock/Mouse Adapter (0x02FC-0x02FF)
//
//  Memory Map:
//    0x00000 - 0xDFFFF : Configurable System RAM (128K..896K, BRAM or DDR3)
//    0xE0000 - 0xE7FFF : 32 KB banked Hi-Res VRAM (3 x 32 KB planes)
//    0xF8000 - 0xFBFFF : 4 KB Character Generator RAM (low byte)
//    0xFC000 - 0xFFFFF : 8 KB BIOS ROM (mirrored at 0xFC000 & 0xFE000)
//============================================================================

`default_nettype none

module tandy2k_top #(
    parameter bit CPU_8MHZ_PACING = 1'b1,
    parameter bit USE_EXT_RAM     = 1'b0,
    parameter int SIM_RAM_KB      = 128,        // Internal BRAM size when USE_EXT_RAM=0
    parameter int CLK_HZ          = 56000000,
    parameter int FDC_MOTOR_TICK_CLKS = 1792000, // 32 ms floppy motor timing step (shortened by the tests)
    parameter int LPR_FLUSH_CLKS  = 112000000   // 2 s until a part-filled printer sector is written (same)
) (
    input  logic        clk_sys,                // 56.000 MHz
    input  logic        reset,

    // BIOS ROM download interface (hps_io ioctl, index 0 = 8 KB boot.rom)
    input  logic        ioctl_download,
    input  logic [7:0]  ioctl_index,
    input  logic [24:0] ioctl_addr,
    input  logic [7:0]  ioctl_dout,
    input  logic        ioctl_wr,
    output logic        ioctl_wait,

    // HID & OSD Configuration
    input  logic [10:0] ps2_key,
    input  logic        osd_open,
    output logic        led_caps,
    output logic        led_num,
    input  logic [24:0] ps2_mouse,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [64:0] rtc,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [2:0]  ram_size_sel,           // 0=128K,1=256K,2=384K,3=512K,4=640K,5=768K,6=896K
    input  logic        hdc_en,                 // 1 = Tandy 2000HD enabled
    input  logic        hires_board,            // 1 = Hi-Res graphics board fitted (sampled during reset)
    input  logic        floppy_fast,            // 1 = floppy sectors without the delays of a real drive
    input  logic        speaker_mute,
    input  logic [1:0]  monitor_sel,            // 0=Color, 1=Green, 2=Amber, 3=VM-1

    // External System RAM interface (active when USE_EXT_RAM=1, MiSTer DDR3)
    output logic        ext_ram_req,
    output logic [19:1] ext_ram_addr,
    output logic        ext_ram_wr,
    output logic [1:0]  ext_ram_be,
    output logic [15:0] ext_ram_wdata,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [15:0] ext_ram_rdata,
    input  logic        ext_ram_ack,
    /* verilator lint_on UNUSEDSIGNAL */

    // RS-232 Serial pins
    input  logic        uart_rxd,
    output logic        uart_txd,
    input  logic        uart_cts_n,
    output logic        uart_rts_n,
    input  logic        uart_dsr_n,
    output logic        uart_dtr_n,
    input  logic        uart_ri,        // Port 0x0000 R bit 0: RI*  (0 = ringing)
    input  logic        uart_dcd,       // Port 0x0000 R bit 1: DCD* (0 = carrier present)

    // Virtual Drives (MiSTer hps_io VDNUM=5, BLKSZ=2: 0=A:, 1=B:, 2=HD C:, 3=HD D:, 4=printer output)
    input  logic [4:0]  img_mounted,
    input  logic        img_readonly,
    input  logic [63:0] img_size,
    output logic [31:0] sd_lba0,
    output logic [31:0] sd_lba1,
    output logic [31:0] sd_lba2,
    output logic [31:0] sd_lba3,
    output logic [31:0] sd_lba4,
    output logic [4:0]  sd_rd,
    output logic [4:0]  sd_wr,
    input  logic [4:0]  sd_ack,
    input  logic [8:0]  sd_buff_addr,
    input  logic [7:0]  sd_buff_dout,
    output logic [7:0]  sd_buff_din0,
    output logic [7:0]  sd_buff_din1,
    output logic [7:0]  sd_buff_din2,
    output logic [7:0]  sd_buff_din3,
    output logic [7:0]  sd_buff_din4,
    input  logic        sd_buff_wr,

    // Video output
    output logic        ce_pix,
    output logic [7:0]  vga_r,
    output logic [7:0]  vga_g,
    output logic [7:0]  vga_b,
    output logic        vga_hs,
    output logic        vga_vs,
    output logic        vga_f1,
    output logic        vga_interlace,
    output logic        vga_hblank,
    output logic        vga_vblank,
    output logic        vga_de,

    // Audio output (16-bit signed stereo)
    output logic [15:0] audio_l,
    output logic [15:0] audio_r,

    // Status LEDs
    output logic        led_fdd0,
    output logic        led_fdd1,
    output logic        led_hd,

    // Virtual printer: 1-clk pulse per printed byte
    output logic        lpr_valid,
    output logic [7:0]  lpr_data,

    // Debug / simulation observation ports
    output logic [19:0] dbg_bus_addr,
    output logic [15:0] dbg_bus_data,
    output logic        dbg_io_wr,
    output logic        dbg_io_rd,
    output logic        dbg_io_word,            // 1 = 16-bit I/O cycle, 0 = byte
    output logic        dbg_mem_wr,
    output logic [15:0] dbg_last_io_addr,
    output logic [15:0] dbg_last_io_data,
    output logic        dbg_cpu_halted
);

    assign ioctl_wait = 1'b0;

    // Hold CPU in reset while BIOS ROM is downloading
    wire rom_downloading = ioctl_download && (ioctl_index == 8'd0);
    wire cpu_reset       = reset || rom_downloading;

    // The boot ROM looks for the graphics board and sets its palette only at startup, so the board
    // cannot come or go while the machine is running
    logic hires_present;
    always_ff @(posedge clk_sys)
        if (cpu_reset) hires_present <= hires_board;

    // =========================================================================
    // Clocks
    // =========================================================================
    logic ce_8m, ce_2m, ce_1m;
    tandy2k_clocks clocks (
        .clk_sys (clk_sys),
        .reset   (reset),
        .ce_8m   (ce_8m),
        .ce_2m   (ce_2m),
        .ce_1m   (ce_1m)
    );

    // =========================================================================
    // 80186 CPU Core (s80x86) + 8 MHz Execution Pacing
    // =========================================================================
    logic [19:1] instr_m_addr;
    logic [15:0] instr_m_data_in;
    logic        instr_m_access;
    logic        instr_m_ack;

    logic [19:1] data_m_addr;
    logic [15:0] data_m_data_in;
    logic [15:0] data_m_data_out;
    logic        data_m_access;
    logic        data_m_ack;
    logic        data_m_wr_en;
    logic [1:0]  data_m_bytesel;
    logic        d_io;

    logic        pcb_cpu_intr;
    logic [7:0]  pcb_cpu_irq;
    logic        cpu_inta;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        cpu_lock;
    logic        debug_stopped;
    logic [15:0] debug_val;
    /* verilator lint_on UNUSEDSIGNAL */
    logic        cpu_pace_hold;
    logic        cpu_insn_start;
    logic        cpu_branch_flush;
    logic        cpu_rep_next;
    logic        cpu_data_second;
    logic        cpu_fetch_stale;
    logic [4:0]  cpu_cl;
    /* verilator lint_off UNUSEDSIGNAL */
    Instruction  cpu_insn;
    /* verilator lint_on UNUSEDSIGNAL */
    logic        timing_hold;
    logic        timing_fetch_go;
    logic        fetch_access;              // Instruction fetch, once the bus is free for it

    assign cpu_pace_hold = CPU_8MHZ_PACING && timing_hold;
    assign fetch_access  = CPU_8MHZ_PACING ? timing_fetch_go : instr_m_access;

    assign dbg_cpu_halted = debug_stopped;

    Core cpu (
        .clk              (clk_sys),
        .reset            (cpu_reset),
        .nmi              (1'b0),
        .intr             (pcb_cpu_intr),
        .irq              (pcb_cpu_irq),
        .inta             (cpu_inta),
        .instr_m_addr     (instr_m_addr),
        .instr_m_data_in  (instr_m_data_in),
        .instr_m_access   (instr_m_access),
        .instr_m_ack      (instr_m_ack),
        .data_m_addr      (data_m_addr),
        .data_m_data_in   (data_m_data_in),
        .data_m_data_out  (data_m_data_out),
        .data_m_access    (data_m_access),
        .data_m_ack       (data_m_ack),
        .data_m_wr_en     (data_m_wr_en),
        .data_m_bytesel   (data_m_bytesel),
        .d_io             (d_io),
        .lock             (cpu_lock),
        .debug_stopped    (debug_stopped),
        .debug_seize      (1'b0),
        .debug_addr       (8'h00),
        .debug_run        (1'b0),
        .debug_val        (debug_val),
        .debug_wr_val     (16'h0000),
        .debug_wr_en      (1'b0),
        .pace_hold        (cpu_pace_hold),
        .cpu_insn_start   (cpu_insn_start),
        .cpu_insn         (cpu_insn),
        .cpu_cl           (cpu_cl),
        .cpu_rep_next     (cpu_rep_next),
        .cpu_data_second  (cpu_data_second),
        .cpu_fetch_stale  (cpu_fetch_stale),
        .cpu_branch_flush (cpu_branch_flush)
    );

    // =========================================================================
    // System Control Registers (0x0000 Enable, 0x0002 DMA Mux, 0x0004 FLDTC)
    // =========================================================================
    logic [7:0] enable_reg;
    logic [7:0] dma_mux_reg;

    wire        kben      = enable_reg[0];
    wire        extclk    = enable_reg[1];
    wire        spkrgate  = enable_reg[2];
    wire        spkrdata  = enable_reg[3];
    wire        rfrqgate  = enable_reg[4];
    wire        fdc_rst_n = enable_reg[5];
    wire        tmrin0    = enable_reg[6];
    wire        tmrin1    = enable_reg[7];

    // DMA Mux (4 bus DRQ lines -> 80186 DRQ0 / DRQ1) + DME error detection
    logic       fdc_drq;
    logic       hdc_bdrq;
    wire [3:0]  busdmarq = {hdc_bdrq, 1'b0, 1'b0, fdc_drq};

    logic       pcb_drq0, pcb_drq1;
    logic       dme_irq;

    always_comb begin
        int cnt0, cnt1;
        pcb_drq0 = 1'b0;
        pcb_drq1 = 1'b0;
        cnt0     = 0;
        cnt1     = 0;
        for (int i = 0; i < 4; i++) begin
            if (dma_mux_reg[i]) begin
                if (dma_mux_reg[4 + i]) begin
                    pcb_drq1 = pcb_drq1 | busdmarq[i];
                    cnt1++;
                end else begin
                    pcb_drq0 = pcb_drq0 | busdmarq[i];
                    cnt0++;
                end
            end
        end
        dme_irq = (cnt0 > 2) || (cnt1 > 2);
    end

    // =========================================================================
    // Intel 80186 PCB (Relocation, PIC with Dual-8259A Cascade, Timers, DMA)
    // =========================================================================
    logic        reloc_is_mem;
    logic [11:0] reloc_base;

    logic        pcb_io_match;
    logic        pcb_mem_match;
    logic        cpu_pcb_access;
    logic [15:0] pcb_rdata;
    logic        pcb_ack;

    assign pcb_io_match  = !reloc_is_mem && d_io  && (data_m_addr[15:8] == reloc_base[7:0]);
    assign pcb_mem_match =  reloc_is_mem && !d_io && (data_m_addr[19:8] == reloc_base[11:0]);

    logic        dma_req;
    logic        dma_is_io;
    logic [19:1] dma_addr;
    logic        dma_wr_en;
    logic [1:0]  dma_bytesel;
    logic [15:0] dma_wdata;
    logic [15:0] dma_rdata;
    logic        dma_ack;
    logic        dma_unsync_active;

    assign cpu_pcb_access = data_m_access && (pcb_io_match || pcb_mem_match) && !dma_unsync_active;

    logic        pic0_int, pic1_int;
    logic [7:0]  pic0_vec, pic1_vec;
    logic [1:0]  pcb_ext_inta;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [1:0]  pcb_tmrout;
    /* verilator lint_on UNUSEDSIGNAL */

    logic [7:0]  ucs_base;
    logic [1:0]  ucs_waits, pcs_lo_waits, pcs_hi_waits;

    i80186_pcb pcb (
        .clk               (clk_sys),
        .reset             (cpu_reset),
        .ce_cpu            (ce_8m),
        .reg_access        (cpu_pcb_access),
        .reg_wr_en         (data_m_wr_en),
        .reg_bytesel       (data_m_bytesel),
        .reg_addr          (data_m_addr[7:1]),
        .reg_wdata         (data_m_data_out),
        .reg_rdata         (pcb_rdata),
        .reg_ack           (pcb_ack),
        .reloc_is_mem      (reloc_is_mem),
        .reloc_base        (reloc_base),
        .ucs_base          (ucs_base),
        .ucs_waits         (ucs_waits),
        .pcs_lo_waits      (pcs_lo_waits),
        .pcs_hi_waits      (pcs_hi_waits),
        .cpu_intr          (pcb_cpu_intr),
        .cpu_irq           (pcb_cpu_irq),
        .cpu_inta          (cpu_inta),
        .ext_int           ({2'b00, pic1_int, pic0_int}),
        .slave_vec_0       (pic0_vec),
        .slave_vec_1       (pic1_vec),
        .ext_inta          (pcb_ext_inta),
        .tmrin             ({tmrin1, tmrin0}),
        .tmrout            (pcb_tmrout),
        .ext_drq           ({pcb_drq1, pcb_drq0}),
        .dma_req           (dma_req),
        .dma_is_io         (dma_is_io),
        .dma_addr          (dma_addr),
        .dma_wr_en         (dma_wr_en),
        .dma_bytesel       (dma_bytesel),
        .dma_wdata         (dma_wdata),
        .dma_rdata         (dma_rdata),
        .dma_ack           (dma_ack),
        .dma_unsync_active (dma_unsync_active)
    );

    // =========================================================================
    // CPU Instruction/Data Memory Arbiter (s80x86 MemArbiter)
    // =========================================================================
    logic        cpu_mem_access;
    logic        cpu_mem_ack;
    logic [19:1] cpu_mem_addr;
    logic [15:0] cpu_mem_wdata;
    logic [15:0] cpu_mem_rdata;
    logic        cpu_mem_wr_en;
    logic [1:0]  cpu_mem_bytesel;

    wire cpu_data_is_mem = data_m_access && !d_io && !pcb_mem_match && !dma_unsync_active;
    wire cpu_data_is_io  = data_m_access &&  d_io && !pcb_io_match  && !dma_unsync_active;

    logic        cpu_data_mem_ack;
    logic [15:0] cpu_data_mem_rdata;
    logic        cpu_io_ack;
    logic [15:0] cpu_io_rdata;

    MemArbiter mem_arb (
        .clk             (clk_sys),
        .reset           (cpu_reset),
        .a_m_addr        (instr_m_addr),
        .a_m_data_in     (instr_m_data_in),
        .a_m_data_out    (16'h0000),
        .a_m_access      (fetch_access && !dma_unsync_active),
        .a_m_ack         (instr_m_ack),
        .a_m_wr_en       (1'b0),
        .a_m_bytesel     (2'b11),
        .b_m_addr        (data_m_addr),
        .b_m_data_in     (cpu_data_mem_rdata),
        .b_m_data_out    (data_m_data_out),
        .b_m_access      (cpu_data_is_mem),
        .b_m_ack         (cpu_data_mem_ack),
        .b_m_wr_en       (data_m_wr_en),
        .b_m_bytesel     (data_m_bytesel),
        .q_m_addr        (cpu_mem_addr),
        .q_m_data_in     (cpu_mem_rdata),
        .q_m_data_out    (cpu_mem_wdata),
        .q_m_access      (cpu_mem_access),
        .q_m_ack         (cpu_mem_ack),
        .q_m_wr_en       (cpu_mem_wr_en),
        .q_m_bytesel     (cpu_mem_bytesel),
        .q_b             ()
    );

    // Mux CPU data_m_ack and data_m_data_in from mutually-exclusive registered acks
    assign data_m_ack = pcb_ack | cpu_io_ack | cpu_data_mem_ack;
    always_comb begin
        if (pcb_ack)
            data_m_data_in = pcb_rdata;
        else if (cpu_io_ack)
            data_m_data_in = cpu_io_rdata;
        else
            data_m_data_in = cpu_data_mem_rdata;
    end

    // =========================================================================
    // Unified I/O Bus Arbiter (DMA I/O > CPU I/O)
    // =========================================================================
    logic        io_active;
    logic        io_is_dma;
    logic [15:0] io_addr;       // Byte address (even or odd via bytesel)
    logic [15:1] io_waddr;
    logic        io_wr;
    logic [1:0]  io_be;
    logic [15:0] io_wdata;
    logic [15:0] io_rdata_comb;

    wire dma_io_req = dma_req && dma_is_io;

    always_comb begin
        if (dma_io_req) begin
            io_active = 1'b1;
            io_is_dma = 1'b1;
            io_waddr  = dma_addr[15:1];
            io_wr     = dma_wr_en;
            io_be     = dma_bytesel;
            io_wdata  = dma_wdata;
        end else if (cpu_data_is_io) begin
            io_active = 1'b1;
            io_is_dma = 1'b0;
            io_waddr  = data_m_addr[15:1];
            io_wr     = data_m_wr_en;
            io_be     = data_m_bytesel;
            io_wdata  = data_m_data_out;
        end else begin
            io_active = 1'b0;
            io_is_dma = 1'b0;
            io_waddr  = 15'd0;
            io_wr     = 1'b0;
            io_be     = 2'b00;
            io_wdata  = 16'h0000;
        end
        io_addr = {io_waddr, (io_be == 2'b10) ? 1'b1 : 1'b0};
    end

    logic io_ack_r;
    logic io_ack_is_dma;
    logic [15:0] io_rdata_r;

    // Bus timeout (TMOINT01 -> PIC0 IR1), Service Manual 7.1.2.4: when nothing answers a CPU or DMA
    // cycle, a ~100 us one-shot completes it and pulses TMOINT01. The pulse ends with the bus
    // cycle, long before INTA, so the 8259A reports it as a default IR7 (vector 77h), not IR1.
    // The 80186 chip selects ignore external ready, so I/O 0x0000-0x037F (PCS0*-PCS6*) and memory
    // 0xF8000-0xFFFFF (UCS*) never time out.
    localparam logic [12:0] BUS_TIMEOUT_CLKS = 13'd5600; // 100 us at 56 MHz
    logic        io_timeout, mem_timeout;               // 1-clk pulses as the cycle is completed
    logic        io_waiting;
    logic [12:0] io_wait_cnt;
    wire         io_unmapped = (io_waddr[15:7] >= 9'd7);

    wire io_start = io_active && !io_ack_r && !io_waiting;
    wire io_rd_s  = io_start && !io_wr;
    wire io_wr_s  = io_start &&  io_wr;

    // 8-bit byte write data helper (low lane for even ports, high lane for odd)
    wire [7:0] io_wbyte = (io_be == 2'b10) ? io_wdata[15:8] : io_wdata[7:0];

    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset) begin
            io_ack_r      <= 1'b0;
            io_ack_is_dma <= 1'b0;
            io_rdata_r    <= 16'hFFFF;
            io_waiting    <= 1'b0;
            io_wait_cnt   <= 13'd0;
            io_timeout    <= 1'b0;
        end else begin
            io_ack_r   <= io_start && !io_unmapped;
            io_timeout <= 1'b0;
            if (io_start) begin
                io_ack_is_dma <= io_is_dma;
                io_rdata_r    <= io_rdata_comb;
                io_waiting    <= io_unmapped;
                io_wait_cnt   <= BUS_TIMEOUT_CLKS;
            end else if (io_waiting) begin
                // The cycle holds the bus, so a DMA request arriving now waits for it
                io_wait_cnt <= io_wait_cnt - 13'd1;
                if (io_wait_cnt == 13'd1) begin
                    io_waiting <= 1'b0;
                    io_ack_r   <= 1'b1;
                    io_timeout <= 1'b1;
                end
            end
        end
    end

    assign cpu_io_ack   = io_ack_r && !io_ack_is_dma;
    assign cpu_io_rdata = io_rdata_r;

    // =========================================================================
    // I/O Address Decoding (matching MAME tandy2k_io & tandy2k_hd_io)
    // =========================================================================
    // 0x0000 (mirror 0x0008): enable_r / enable_w
    wire sel_enable   = ((io_waddr & 15'h7FFB) == 15'h0000) && io_be[0];
    // 0x0002 (mirror 0x000A): dma_mux_w
    wire sel_dma_mux  = ((io_waddr & 15'h7FFB) == 15'h0001) && io_be[0];
    // 0x0004 (mirror 0x000C): fldtc_r / fldtc_w
    wire sel_fldtc    = ((io_waddr & 15'h7FFB) == 15'h0002) && io_be[0];
    // 0x0010-0x0013 (mirror 0x000C): 8251A UART
    wire sel_uart     = ((io_waddr & 15'h7FF8) == 15'h0008) && io_be[0];
    // 0x0030-0x0033 (mirror 0x000C): 8272A FDC (A0 = io_waddr[0])
    wire sel_fdc      = ((io_waddr & 15'h7FF8) == 15'h0018) && io_be[0];
    // 0x0040-0x0047 (mirror 0x0008): 8253 PIT
    wire sel_pit      = ((io_waddr & 15'h7FF8) == 15'h0020) && io_be[0];
    // 0x0050-0x0057 (mirror 0x0008): 8255A PPI
    wire sel_ppi      = ((io_waddr & 15'h7FF8) == 15'h0028) && io_be[0];
    // 0x0060-0x0063 (mirror 0x000C): 8259A PIC0
    wire sel_pic0     = ((io_waddr & 15'h7FF8) == 15'h0030) && io_be[0];
    // 0x0070-0x0073 (mirror 0x000C): 8259A PIC1
    wire sel_pic1     = ((io_waddr & 15'h7FF8) == 15'h0038) && io_be[0];
    // 0x0080 (mirror 0x001E): 8272A FDC DMA port
    wire sel_fdc_dma  = ((io_waddr & 15'h7FF0) == 15'h0040) && io_be[0];
    // 0x0100-0x017F: CRT9007 VPAC (low byte) & Address Control (high byte)
    wire sel_vpac     = (io_waddr[15:7] == 9'h002) && io_be[0];
    wire sel_addrctrl = (io_waddr[15:7] == 9'h002) && io_be[1];
    // 0x0180-0x018F (mirror 0x0010): Palette W / 0x0180 Hi-Res Status R
    wire sel_colpal   = ((io_waddr & 15'h7FF0) == 15'h00C0) && io_be[0];
    // 0x01A0: Hi-Res Plane Select W
    wire sel_hires_pl = (io_waddr == 15'h00D0) && io_be[0];
    // 0x026C: HDC Reset R/W
    wire sel_hdc_rst  = (io_waddr == 15'h0136) && io_be[0] && hdc_en;
    // 0x0270-0x027F: HDC Task File Registers
    wire sel_hdc      = (io_waddr[15:4] == 12'h027) && io_be[0] && hdc_en;
    // 0x02FC-0x02FF: Clock / Mouse Adapter (byte-addressed!)
    wire sel_clkmouse = (io_waddr[15:2] == 14'h00BF);
    wire [1:0] clkmouse_addr = {io_waddr[1], (io_be == 2'b10) ? 1'b1 : 1'b0};

    // System Enable & DMA Mux writes
    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset) begin
            enable_reg  <= 8'h00;
            dma_mux_reg <= 8'h00;
        end else if (io_wr_s) begin
            if (sel_enable)  enable_reg  <= io_wdata[7:0];
            if (sel_dma_mux) dma_mux_reg <= io_wdata[7:0];
        end
    end

    wire [7:0] enable_rdata = {1'b1, 5'b00000, uart_dcd, uart_ri};

    // =========================================================================
    // Peripheral Instances
    // =========================================================================

    // --- 8253 PIT (0x0040-0x0047) ---
    logic [7:0] pit_rdata;
    logic [2:0] pit_out;
    logic       pit_ch1_prev;

    i8253_pit pit (
        .clk    (clk_sys),
        .reset  (cpu_reset),
        .cs_rd  (io_rd_s && sel_pit),
        .cs_wr  (io_wr_s && sel_pit),
        .addr   (io_waddr[2:1]),
        .wdata  (io_wdata[7:0]),
        .rdata  (pit_rdata),
        .clk_en ({ce_2m, ce_2m, ce_1m}),
        .gate   ({rfrqgate, rfrqgate, spkrgate}),
        .out    (pit_out)
    );

    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset) pit_ch1_prev <= 1'b0;
        else           pit_ch1_prev <= pit_out[1];
    end
    wire uart_rxc_en = !extclk &&  pit_out[1] && !pit_ch1_prev;
    wire uart_txc_en = !extclk && !pit_out[1] &&  pit_ch1_prev;

    // Speaker audio output: level = !(spkrdata & outspkr), AC-coupled (DC blocker)
    wire spkr_level = !(spkrdata && pit_out[0]);
    wire signed [15:0] spkr_raw = spkr_level ? 16'sd6144 : -16'sd6144;
    logic signed [31:0] spkr_dc;
    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset)
            spkr_dc <= 32'sd6144 <<< 14; // Matches idle spkr_level=1 -> exact 0x0000 at rest
        else if (ce_1m)
            spkr_dc <= spkr_dc + ({{16{spkr_raw[15]}}, spkr_raw} - (spkr_dc >>> 14));
    end
    wire signed [16:0] spkr_ac = {spkr_raw[15], spkr_raw} - spkr_dc[30:14];
    wire [15:0] spkr_pcm = speaker_mute ? 16'h0000 : spkr_ac[15:0];
    assign audio_l = spkr_pcm;
    assign audio_r = spkr_pcm;

    // --- 8251A USART (0x0010-0x0013) ---
    logic [7:0] uart_rdata;
    logic       uart_rxrdy, uart_txrdy;

    i8251a_uart uart (
        .clk    (clk_sys),
        .reset  (cpu_reset),
        .cs_rd  (io_rd_s && sel_uart),
        .cs_wr  (io_wr_s && sel_uart),
        .a0     (io_waddr[1]),
        .wdata  (io_wdata[7:0]),
        .rdata  (uart_rdata),
        .txc_en (uart_txc_en),
        .rxc_en (uart_rxc_en),
        .rxd    (uart_rxd),
        .txd    (uart_txd),
        .dsr_n  (uart_dsr_n),
        .cts_n  (uart_cts_n),
        .dtr_n  (uart_dtr_n),
        .rts_n  (uart_rts_n),
        .rxrdy  (uart_rxrdy),
        .txrdy  (uart_txrdy)
    );

    // --- Keyboard (PS/2 -> Tandy 2000 HLE) ---
    logic [7:0] kbdin;
    logic       kbd_irq;
    logic [7:0] ppi_pc_out;
    wire  [1:0] pb_sel    = ppi_pc_out[2:1];
    wire        kbint_clr = io_rd_s && sel_ppi && (io_waddr[2:1] == 2'd1) && (pb_sel == 2'd1);

    tandy2k_kbd #(.CLK_HZ(CLK_HZ)) kbd (
        .clk       (clk_sys),
        .reset     (cpu_reset),
        .kben      (kben),
        .kbint_clr (kbint_clr),
        .ps2_key   (ps2_key),
        .osd_open  (osd_open),
        .led_caps  (led_caps),
        .led_num   (led_num),
        .kbdin     (kbdin),
        .kbd_irq   (kbd_irq)
    );

    // --- 8255A PPI (0x0050-0x0057) ---
    logic [7:0] ppi_rdata;
    logic [7:0] ppi_pb_in;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [7:0] ppi_pa_out, ppi_pb_out;
    /* verilator lint_on UNUSEDSIGNAL */
    logic       lpr_ack_n, lpr_busy, lpr_pe;

    always_comb begin
        case (pb_sel)
            2'd0:    ppi_pb_in = {lpr_busy, lpr_pe, 1'b1, !lpr_pe, lpr_ack_n, 3'b000}; // LPINEN: BUSY, paper out, select, FAULT*, ACK*
            2'd1:    ppi_pb_in = kbdin; // KBDINEN: keyboard scancode
            2'd2:    ppi_pb_in = 8'h03; // PORTINEN: PCB revision 0x03
            default: ppi_pb_in = 8'h00;
        endcase
    end

    i8255a_ppi ppi (
        .clk    (clk_sys),
        .reset  (cpu_reset),
        .cs_rd  (io_rd_s && sel_ppi),
        .cs_wr  (io_wr_s && sel_ppi),
        .addr   (io_waddr[2:1]),
        .wdata  (io_wdata[7:0]),
        .rdata  (ppi_rdata),
        .pa_out (ppi_pa_out),
        .pa_in  (8'h00),
        .pb_in  (ppi_pb_in),
        .pb_out (ppi_pb_out),
        .pc_out (ppi_pc_out),
        .pc_in  ({1'b0, lpr_ack_n, 6'd0})
    );

    // PC0 = 1 turns the bus buffer (U8) towards the printer; otherwise its data lines float high
    tandy2k_printer #(
        .FLUSH_CLKS (LPR_FLUSH_CLKS)
    ) printer (
        .clk       (clk_sys),
        .reset     (cpu_reset),
        .pc7       (ppi_pc_out[7]),
        .data      (ppi_pc_out[0] ? ppi_pa_out : 8'hFF),
        .ack_n     (lpr_ack_n),
        .busy      (lpr_busy),
        .paper_out (lpr_pe),
        .out_valid (lpr_valid),
        .out_data  (lpr_data),
        .img_mounted  (img_mounted[4]),
        .img_readonly (img_readonly),
        .img_size     (img_size),
        .sd_lba       (sd_lba4),
        .sd_rd        (sd_rd[4]),
        .sd_wr        (sd_wr[4]),
        .sd_ack       (sd_ack[4]),
        .sd_buff_addr (sd_buff_addr),
        .sd_buff_dout (sd_buff_dout),
        .sd_buff_din  (sd_buff_din4),
        .sd_buff_wr   (sd_buff_wr)
    );

    // --- Intel 8272A Floppy Disk Controller (0x0030-0x0033, DMA 0x0080, TC 0x0004) ---
    logic [7:0] fdc_msr_rdata;
    logic [7:0] fdc_fifo_rdata;
    logic [7:0] fdc_dma_rdata;
    logic       fdc_int;
    logic [1:0] fdc_led;

    i8272_fdc #(
        .MOTOR_TICK_CLKS (FDC_MOTOR_TICK_CLKS)
    ) fdc (
        .clk          (clk_sys),
        .reset        (cpu_reset),
        .fast         (floppy_fast),
        .fdc_reset_in (!fdc_rst_n),
        .tc_in        (io_start && sel_fldtc),
        .dma_rd       (io_rd_s && sel_fdc_dma),
        .dma_wr       (io_wr_s && sel_fdc_dma),
        .fifo_rd      (io_rd_s && sel_fdc && io_waddr[1]),
        .fifo_wr      (io_wr_s && sel_fdc && io_waddr[1]),
        .host_wdata   (io_wdata),
        .msr_rdata    (fdc_msr_rdata),
        .fifo_rdata   (fdc_fifo_rdata),
        .dma_rdata    (fdc_dma_rdata),
        .fdc_int      (fdc_int),
        .fdc_drq      (fdc_drq),
        .drive_led    (fdc_led),
        .img_mounted  (img_mounted[1:0]),
        .img_readonly (img_readonly),
        .img_size     (img_size),
        .sd_lba0      (sd_lba0),
        .sd_lba1      (sd_lba1),
        .sd_rd        (sd_rd[1:0]),
        .sd_wr        (sd_wr[1:0]),
        .sd_ack       (sd_ack[1:0]),
        .sd_buff_addr (sd_buff_addr),
        .sd_buff_dout (sd_buff_dout),
        .sd_buff_din0 (sd_buff_din0),
        .sd_buff_din1 (sd_buff_din1),
        .sd_buff_wr   (sd_buff_wr)
    );
    assign led_fdd0 = fdc_led[0];
    assign led_fdd1 = fdc_led[1];

    // --- Tandy 2000HD Hard Disk Controller (0x026C, 0x0270-0x027F) ---
    logic [7:0] hdc_rdata;
    logic       hdc_int;

    tandy2k_hdc hdc (
        .clk          (clk_sys),
        .reset        (cpu_reset),
        .hdc_en       (hdc_en),
        .reset_strobe (io_start && sel_hdc_rst),
        .cs_rd        (io_rd_s && sel_hdc),
        .cs_wr        (io_wr_s && sel_hdc),
        .addr         (io_waddr[3:1]),
        .wdata        (io_wdata[7:0]),
        .rdata        (hdc_rdata),
        .hdc_int      (hdc_int),
        .hdc_bdrq     (hdc_bdrq),
        .hd_led       (led_hd),
        .img_mounted  (img_mounted[3:2]),
        .img_readonly (img_readonly),
        .img_size     (img_size),
        .sd_lba       (sd_lba2),
        .sd_rd        (sd_rd[3:2]),
        .sd_wr        (sd_wr[3:2]),
        .sd_ack       (sd_ack[3:2]),
        .sd_buff_addr (sd_buff_addr),
        .sd_buff_dout (sd_buff_dout),
        .sd_buff_din  (sd_buff_din2),
        .sd_buff_wr   (sd_buff_wr)
    );
    assign sd_lba3      = sd_lba2;      // One controller, one sector buffer
    assign sd_buff_din3 = sd_buff_din2;

    // --- Clock / Mouse Adapter (0x02FC-0x02FF) ---
    logic [7:0] clkmouse_rdata;
    logic       mouse_irq;

    tandy2k_clkmouse #(.CLK_HZ(CLK_HZ)) clkmouse (
        .clk       (clk_sys),
        .reset     (cpu_reset),
        .cs_rd     (io_rd_s && sel_clkmouse),
        .cs_wr     (io_wr_s && sel_clkmouse),
        .addr      (clkmouse_addr),
        .wdata     (io_wbyte),
        .rdata     (clkmouse_rdata),
        .ps2_mouse (ps2_mouse),
        .rtc       (rtc),
        .mouse_irq (mouse_irq)
    );

    // --- Video Subsystem (CRT9007 VPAC + 4 KB Char RAM + 96 KB Hi-Res VRAM) ---
    logic [7:0]  vpac_rdata;
    logic [7:0]  hires_status_rdata;
    logic        vpac_int;

    logic        char_ram_rd, char_ram_wr;
    logic [11:0] char_ram_addr;
    logic [7:0]  char_ram_wdata, char_ram_rdata;

    logic        hires_req, hires_wr, hires_ack;
    logic [1:0]  hires_be;
    logic [14:1] hires_addr;
    logic [15:0] hires_wdata, hires_rdata;

    logic        vid_vram_req;
    logic [19:1] vid_vram_addr;
    logic [15:0] vid_vram_rdata;
    logic        vid_vram_ack;

    tandy2k_video video (
        .clk                (clk_sys),
        .reset              (cpu_reset),
        .vpac_rd            (io_rd_s && sel_vpac),
        .vpac_wr            (io_wr_s && sel_vpac),
        .addr_ctrl_wr       (io_wr_s && sel_addrctrl),
        .vpac_reg           (io_waddr[6:1]),
        .vpac_wdata         (io_wdata[7:0]),
        .addr_ctrl_wdata    (io_wdata[15:8]),
        .vpac_rdata         (vpac_rdata),
        .monitor_sel        (monitor_sel),
        .hires_board        (hires_present),
        .colpal_wr          (io_wr_s && sel_colpal),
        .colpal_addr        (io_waddr[3:1]),
        .colpal_wdata       (io_wdata[7:0]),
        .hires_plane_wr     (io_wr_s && sel_hires_pl),
        .hires_plane_wdata  (io_wdata[7:0]),
        .hires_status_rdata (hires_status_rdata),
        .char_ram_rd        (char_ram_rd),
        .char_ram_wr        (char_ram_wr),
        .char_ram_addr      (char_ram_addr),
        .char_ram_wdata     (char_ram_wdata),
        .char_ram_rdata     (char_ram_rdata),
        .hires_req          (hires_req),
        .hires_wr           (hires_wr),
        .hires_be           (hires_be),
        .hires_addr         (hires_addr),
        .hires_wdata        (hires_wdata),
        .hires_rdata        (hires_rdata),
        .hires_ack          (hires_ack),
        .vram_req           (vid_vram_req),
        .vram_addr          (vid_vram_addr),
        .vram_rdata         (vid_vram_rdata),
        .vram_ack           (vid_vram_ack),
        .vpac_int           (vpac_int),
        .ce_pix             (ce_pix),
        .vga_r              (vga_r),
        .vga_g              (vga_g),
        .vga_b              (vga_b),
        .vga_hs             (vga_hs),
        .vga_vs             (vga_vs),
        .vga_f1             (vga_f1),
        .vga_interlace      (vga_interlace),
        .vga_hblank         (vga_hblank),
        .vga_vblank         (vga_vblank),
        .vga_de             (vga_de)
    );

    // --- Dual Intel 8259A PICs (PIC0 @ 0x0060, PIC1 @ 0x0070) ---
    logic [7:0] pic0_rdata, pic1_rdata;

    i8259a pic0 (
        .clk     (clk_sys),
        .reset   (cpu_reset),
        .cs_rd   (io_rd_s && sel_pic0),
        .cs_wr   (io_wr_s && sel_pic0),
        .a0      (io_waddr[1]),
        .wdata   (io_wdata[7:0]),
        .rdata   (pic0_rdata),
        .ir      ({1'b0, hdc_int, 1'b0, fdc_int, 1'b0, (uart_rxrdy || uart_txrdy),
                  (io_timeout || mem_timeout), 1'b0}),
        .int_out (pic0_int),
        .vec_out (pic0_vec),
        .inta    (pcb_ext_inta[0])
    );

    i8259a pic1 (
        .clk     (clk_sys),
        .reset   (cpu_reset),
        .cs_rd   (io_rd_s && sel_pic1),
        .cs_wr   (io_wr_s && sel_pic1),
        .a0      (io_waddr[1]),
        .wdata   (io_wdata[7:0]),
        .rdata   (pic1_rdata),
        .ir      ({1'b0, dme_irq, 2'b00, ppi_pc_out[3], mouse_irq, vpac_int, kbd_irq}),
        .int_out (pic1_int),
        .vec_out (pic1_vec),
        .inta    (pcb_ext_inta[1])
    );

    // =========================================================================
    // I/O Read Data Mux
    // =========================================================================
    always_comb begin
        io_rdata_comb = 16'hFFFF;
        if (sel_enable)
            io_rdata_comb = {8'hFF, enable_rdata};
        else if (sel_fldtc)
            io_rdata_comb = 16'h0000;
        else if (sel_uart)
            io_rdata_comb = {8'hFF, uart_rdata};
        else if (sel_fdc)
            io_rdata_comb = {8'hFF, io_waddr[1] ? fdc_fifo_rdata : fdc_msr_rdata};
        else if (sel_pit)
            io_rdata_comb = {8'hFF, pit_rdata};
        else if (sel_ppi)
            io_rdata_comb = {8'hFF, ppi_rdata};
        else if (sel_pic0)
            io_rdata_comb = {8'hFF, pic0_rdata};
        else if (sel_pic1)
            io_rdata_comb = {8'hFF, pic1_rdata};
        else if (sel_fdc_dma)
            io_rdata_comb = {8'hFF, fdc_dma_rdata};
        else if (sel_vpac)
            io_rdata_comb = {8'hFF, vpac_rdata};
        else if (sel_colpal && (io_waddr[3:1] == 3'd0))
            io_rdata_comb = {8'hFF, hires_status_rdata};
        else if (sel_hdc_rst)
            io_rdata_comb = 16'hFFFF;
        else if (sel_hdc)
            io_rdata_comb = {8'hFF, hdc_rdata};
        else if (sel_clkmouse)
            io_rdata_comb = {clkmouse_rdata, clkmouse_rdata};
    end

    // =========================================================================
    // Unified Multi-Master Memory Bus Arbiter (DMA > Video Row DMA > CPU)
    // =========================================================================
    typedef enum logic [1:0] {
        MEM_NONE = 2'd0,
        MEM_DMA  = 2'd1,
        MEM_VID  = 2'd2,
        MEM_CPU  = 2'd3
    } mem_owner_t;

    mem_owner_t  mem_owner_r;
    mem_owner_t  mem_grant;
    logic        mem_req;
    logic [19:1] mem_addr;
    logic        mem_wr;
    logic [1:0]  mem_be;
    logic [15:0] mem_wdata;
    logic [15:0] mem_rdata;
    logic        mem_ack;

    wire dma_mem_req = dma_req && !dma_is_io;

    always_comb begin
        if (mem_owner_r != MEM_NONE) begin
            mem_grant = mem_owner_r;
        end else if (dma_mem_req) begin
            mem_grant = MEM_DMA;
        end else if (vid_vram_req) begin
            mem_grant = MEM_VID;
        end else if (cpu_mem_access) begin
            mem_grant = MEM_CPU;
        end else begin
            mem_grant = MEM_NONE;
        end

        case (mem_grant)
            MEM_DMA: begin
                mem_req   = dma_mem_req;
                mem_addr  = dma_addr;
                mem_wr    = dma_wr_en;
                mem_be    = dma_bytesel;
                mem_wdata = dma_wdata;
            end
            MEM_VID: begin
                mem_req   = vid_vram_req;
                mem_addr  = vid_vram_addr;
                mem_wr    = 1'b0;
                mem_be    = 2'b11;
                mem_wdata = 16'h0000;
            end
            MEM_CPU: begin
                mem_req   = cpu_mem_access;
                mem_addr  = cpu_mem_addr;
                mem_wr    = cpu_mem_wr_en;
                mem_be    = cpu_mem_bytesel;
                mem_wdata = cpu_mem_wdata;
            end
            default: begin
                mem_req   = 1'b0;
                mem_addr  = 19'd0;
                mem_wr    = 1'b0;
                mem_be    = 2'b00;
                mem_wdata = 16'h0000;
            end
        endcase
    end

    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset) begin
            mem_owner_r <= MEM_NONE;
        end else if (mem_ack) begin
            mem_owner_r <= MEM_NONE;
        end else if ((mem_owner_r == MEM_NONE) && mem_req) begin
            mem_owner_r <= mem_grant;
        end
    end

    assign cpu_mem_ack    = mem_ack && (mem_owner_r == MEM_CPU);
    assign cpu_mem_rdata  = mem_rdata;
    assign vid_vram_ack   = mem_ack && (mem_owner_r == MEM_VID);
    assign vid_vram_rdata = mem_rdata;

    assign dma_ack   = (io_ack_r && io_ack_is_dma) || (mem_ack && (mem_owner_r == MEM_DMA));
    assign dma_rdata = (io_ack_r && io_ack_is_dma) ? io_rdata_r : mem_rdata;

    // =========================================================================
    // 80186 Instruction and Bus Timing
    // =========================================================================
    function automatic logic [1:0] mem_waits(input logic [19:1] a);
        return (a[19:18] == 2'b11 && a[17:10] >= ucs_base) ? ucs_waits : 2'd0;
    endfunction
    function automatic logic [1:0] io_waits(input logic [15:1] a);
        return (a[15:9] == 7'd0)                    ? pcs_lo_waits
             : (a[15:9] == 7'd1 && a[8:7] != 2'b11) ? pcs_hi_waits : 2'd0;
    endfunction

    i80186_timing cpu_timing (
        .clk          (clk_sys),
        .reset        (cpu_reset),
        .ce_cpu       (ce_8m),
        .insn_start   (cpu_insn_start),
        .opcode       (cpu_insn.opcode),
        .modrm        (cpu_insn.mod_rm),
        .rep          (cpu_insn.rep != REP_PREFIX_NONE),
        .prefix       (cpu_insn.has_segment_override),
        .lock         (cpu_insn.lock),
        .imm_count    (cpu_insn.immediates[0][4:0]),
        .enter_level  (cpu_insn.immediates[1][4:0]),
        .cl           (cpu_cl),
        .rep_next     (cpu_rep_next),
        .flush        (cpu_branch_flush),
        .inta         (cpu_inta),
        .inta_ext     (cpu_inta && |pcb_ext_inta),
        .data_ack     (data_m_ack),
        .data_second  (cpu_data_second),
        .data_waits   (pcb_ack ? 2'd0 : d_io ? io_waits(data_m_addr[15:1]) : mem_waits(data_m_addr)),
        .data_ram     (!d_io && !pcb_ack && data_m_addr[19:18] == 2'b00),
        .dma_ack      (dma_ack),
        .dma_waits    (dma_is_io ? io_waits(dma_addr[15:1]) : mem_waits(dma_addr)),
        .vid_ack      (vid_vram_ack),
        .fetch_req    (instr_m_access),
        .fetch_stale  (cpu_fetch_stale),
        .fetch_ack    (instr_m_ack),
        .fetch_waits  (mem_waits(instr_m_addr)),
        .fetch_ram    (instr_m_addr[19:18] == 2'b00),
        .fetch_go     (timing_fetch_go),
        .hold         (timing_hold)
    );

    // =========================================================================
    // Memory Address Decoding
    //   0x00000 - (ram_limit-1) : System RAM (128K..896K)
    //   0xE0000 - 0xE7FFF       : Hi-Res VRAM 32 KB bank (with the graphics board)
    //   0xF8000 - 0xFBFFF       : 4 KB Character Generator RAM (low byte)
    //   0xFC000 - 0xFFFFF       : 8 KB BIOS ROM (mirrored 0xFC000 & 0xFE000)
    //   Anything else           : no response -> bus timeout, reads 0xFFFF
    // =========================================================================
    logic [19:0] ram_sel_limit;
    logic [19:0] ram_limit;
    always_comb begin
        case (ram_size_sel)
            3'd0:    ram_sel_limit = 20'h20000; // 128 KB
            3'd1:    ram_sel_limit = 20'h40000; // 256 KB
            3'd2:    ram_sel_limit = 20'h60000; // 384 KB
            3'd3:    ram_sel_limit = 20'h80000; // 512 KB
            3'd4:    ram_sel_limit = 20'hA0000; // 640 KB
            3'd5:    ram_sel_limit = 20'hC0000; // 768 KB
            default: ram_sel_limit = 20'hE0000; // 896 KB
        endcase
        if (USE_EXT_RAM) begin
            ram_limit = ram_sel_limit;
        end else begin
            ram_limit = (ram_sel_limit <= 20'(SIM_RAM_KB * 1024))
                      ? ram_sel_limit
                      : 20'(SIM_RAM_KB * 1024);
        end
    end

    wire [19:0] mem_byte_addr = {mem_addr, 1'b0};
    wire sel_sys_ram  = (mem_byte_addr < ram_limit);
    wire sel_hires    = hires_present && (mem_byte_addr >= 20'hE0000) && (mem_byte_addr < 20'hE8000);
    wire sel_char_ram = (mem_byte_addr >= 20'hF8000) && (mem_byte_addr < 20'hFC000);
    wire sel_bios_rom = (mem_byte_addr >= 20'hFC000);

    // =========================================================================
    // 8 KB BIOS ROM (4K x 16-bit BRAM, loaded via ioctl index 0)
    // =========================================================================
    logic [15:0] bios_rom [0:4095];
    logic [15:0] bios_q;

    always_ff @(posedge clk_sys) begin
        if (rom_downloading && ioctl_wr && (ioctl_addr[24:13] == 12'd0)) begin
            if (!ioctl_addr[0])
                bios_rom[ioctl_addr[12:1]][7:0]  <= ioctl_dout;
            else
                bios_rom[ioctl_addr[12:1]][15:8] <= ioctl_dout;
        end
        bios_q <= bios_rom[mem_addr[12:1]];
    end

    // 896 KB support for boot ROM 02.00.00. It sizes and uses 896 KB, but its table of display pages
    // (port 0x0101) ends at 768 KB, so the screen would show page 0xB8000 while DOS writes at 0xDEC00.
    // With 896 KB selected, and only if the loaded ROM holds exactly this table, reads return:
    //   0x1F9A: highest bank count 0x0C -> 0x0E
    //   0x1FAA: new entry for 0x0E banks: page 0xD8000 (0xDB) and system control 0x10
    //   0x1FAC: balance for the ROM's own even/odd checksums
    localparam int ROM_TBL_LEN = 20;
    localparam logic [12:0] ROM_TBL_ADDR = 13'h1F9A;
    localparam logic [ROM_TBL_LEN*8-1:0] ROM_TBL = // First byte is the most significant
        160'h030C_3FF8_C310_C710_CB10_CF10_D310_D710_0000_0000;
    logic        rom_tbl_ok;
    logic        bios_fix;
    logic [15:0] bios_fix_word;

    wire [12:0] rom_tbl_idx = ioctl_addr[12:0] - ROM_TBL_ADDR;

    always_ff @(posedge clk_sys) begin
        if (rom_downloading && ioctl_wr && (ioctl_addr[24:13] == 12'd0) &&
            (rom_tbl_idx < 13'(ROM_TBL_LEN))) begin
            rom_tbl_ok <= (rom_tbl_ok || (rom_tbl_idx == 13'd0)) &&
                          (ioctl_dout == ROM_TBL[(ROM_TBL_LEN - 1 - int'(rom_tbl_idx)) * 8 +: 8]);
        end

        bios_fix      <= 1'b0;
        bios_fix_word <= 16'h0000;
        if (rom_tbl_ok && (ram_size_sel >= 3'd6)) begin
            case ({mem_addr[12:1], 1'b0})
                13'h1F9A: begin bios_fix <= 1'b1; bios_fix_word <= 16'h0E03; end
                13'h1FAA: begin bios_fix <= 1'b1; bios_fix_word <= 16'h10DB; end
                13'h1FAC: begin bios_fix <= 1'b1; bios_fix_word <= 16'hEE25; end
                default: ;
            endcase
        end
    end

    // =========================================================================
    // System RAM (Internal BRAM for simulation, or MiSTer DDR3 when USE_EXT_RAM=1)
    // =========================================================================
    logic [15:0] sim_ram_rdata;
    logic        sim_ram_ack;

    generate
        if (USE_EXT_RAM) begin : gen_ext_ram
            assign ext_ram_req   = mem_req && sel_sys_ram;
            assign ext_ram_addr  = mem_addr;
            assign ext_ram_wr    = mem_wr;
            assign ext_ram_be    = mem_be;
            assign ext_ram_wdata = mem_wdata;
            assign sim_ram_rdata = ext_ram_rdata;
            assign sim_ram_ack   = ext_ram_ack;
        end else begin : gen_sim_ram
            localparam int SIM_WORDS = (SIM_RAM_KB * 1024) / 2;
            localparam int SIM_AW    = $clog2(SIM_WORDS);

            logic [15:0] sys_ram [0:SIM_WORDS-1];
            logic [15:0] ram_q;
            logic        ram_ack_r;

            always_ff @(posedge clk_sys) begin
                if (mem_req && sel_sys_ram && !ram_ack_r && mem_wr) begin
                    if (mem_be[0]) sys_ram[mem_addr[SIM_AW:1]][7:0]  <= mem_wdata[7:0];
                    if (mem_be[1]) sys_ram[mem_addr[SIM_AW:1]][15:8] <= mem_wdata[15:8];
                end
                if (sel_sys_ram)
                    ram_q <= sys_ram[mem_addr[SIM_AW:1]];
            end

            always_ff @(posedge clk_sys or posedge cpu_reset) begin
                if (cpu_reset) ram_ack_r <= 1'b0;
                else           ram_ack_r <= mem_req && sel_sys_ram && !ram_ack_r;
            end

            assign ext_ram_req   = 1'b0;
            assign ext_ram_addr  = 19'd0;
            assign ext_ram_wr    = 1'b0;
            assign ext_ram_be    = 2'b00;
            assign ext_ram_wdata = 16'h0000;
            assign sim_ram_rdata = ram_q;
            assign sim_ram_ack   = ram_ack_r;
        end
    endgenerate

    // Connect Hi-Res VRAM & Char RAM ports
    assign hires_req   = mem_req && sel_hires;
    assign hires_wr    = mem_wr;
    assign hires_be    = mem_be;
    assign hires_addr  = mem_addr[14:1];
    assign hires_wdata = mem_wdata;

    // Video row fetches are CRT9007 bus cycles, which do not wait for ready and cannot time out
    wire mem_unmapped = !sel_sys_ram && !sel_hires && !sel_char_ram && !sel_bios_rom &&
                        (mem_grant != MEM_VID);
    logic        mem_waiting;
    logic [12:0] mem_wait_cnt;

    logic fast_ack_r;
    logic sel_char_ram_r;
    logic sel_bios_rom_r;
    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset) begin
            fast_ack_r     <= 1'b0;
            sel_char_ram_r <= 1'b0;
            sel_bios_rom_r <= 1'b0;
            mem_waiting    <= 1'b0;
            mem_wait_cnt   <= 13'd0;
            mem_timeout    <= 1'b0;
        end else begin
            fast_ack_r  <= 1'b0;
            mem_timeout <= 1'b0;
            if (mem_waiting) begin
                mem_wait_cnt <= mem_wait_cnt - 13'd1;
                if (mem_wait_cnt == 13'd1) begin
                    mem_waiting <= 1'b0;
                    fast_ack_r  <= 1'b1;
                    mem_timeout <= 1'b1;
                end
            end else if (mem_req && !sel_sys_ram && !sel_hires && !fast_ack_r) begin
                sel_char_ram_r <= sel_char_ram;
                sel_bios_rom_r <= sel_bios_rom;
                fast_ack_r     <= !mem_unmapped;
                mem_waiting    <= mem_unmapped;
                mem_wait_cnt   <= BUS_TIMEOUT_CLKS;
            end
        end
    end

    assign char_ram_rd    = mem_req && sel_char_ram && !fast_ack_r && !mem_wr;
    assign char_ram_wr    = mem_req && sel_char_ram && !fast_ack_r &&  mem_wr && mem_be[0];
    assign char_ram_addr  = mem_addr[12:1];
    assign char_ram_wdata = mem_wdata[7:0];

    assign mem_ack = sim_ram_ack | hires_ack | fast_ack_r;
    always_comb begin
        if (sim_ram_ack)
            mem_rdata = sim_ram_rdata;
        else if (hires_ack)
            mem_rdata = hires_rdata;
        else if (sel_char_ram_r)
            mem_rdata = {8'hFF, char_ram_rdata};
        else if (sel_bios_rom_r)
            mem_rdata = bios_fix ? bios_fix_word : bios_q;
        else
            mem_rdata = 16'hFFFF;
    end

    // =========================================================================
    // Debug Observation Ports
    // =========================================================================
    // I/O cycles (CPU or DMA): the byte address and the data of that cycle, a byte in bits 7:0
    wire [15:0] dbg_io_lanes = io_wr ? io_wdata : io_rdata_comb;
    assign dbg_io_word  = (io_be == 2'b11);
    assign dbg_bus_addr = io_active ? {4'd0, io_addr} : {data_m_addr, 1'b0};
    assign dbg_bus_data = !io_active          ? (data_m_wr_en ? data_m_data_out : data_m_data_in)
                        : dbg_io_word         ? dbg_io_lanes
                        : (io_be == 2'b10)    ? {8'h00, dbg_io_lanes[15:8]}
                        :                       {8'h00, dbg_io_lanes[7:0]};
    assign dbg_io_wr    = io_wr_s;
    assign dbg_io_rd    = io_rd_s;
    assign dbg_mem_wr   = mem_req && mem_wr && mem_ack;

    always_ff @(posedge clk_sys or posedge cpu_reset) begin
        if (cpu_reset) begin
            dbg_last_io_addr <= 16'h0000;
            dbg_last_io_data <= 16'h0000;
        end else if (io_wr_s) begin
            dbg_last_io_addr <= io_addr;
            dbg_last_io_data <= dbg_bus_data;
        end
    end

endmodule
