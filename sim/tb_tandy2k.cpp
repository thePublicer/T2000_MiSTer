//============================================================================
//  Tandy 2000 / Tandy 2000HD - Verilator Full-System Verification Testbench
//
//  Loads a synthetic 8 KB 80186 BIOS test ROM via ioctl_download and verifies:
//    1. 80186 boot from 0xFFFF0 (mirrored 8 KB BIOS at 0xFC000-0xFFFFF)
//    2. System RAM read/write
//    3. 8255A PPI Port B mux -> PCB Revision 0x03
//    4. 8253 PIT Ch0 square wave -> speaker PCM toggle
//    5. Dual 8259A PIC1 cascaded through 80186 PCB INT1 -> PS/2 Keyboard ISR
//    6. Hi-Res 3-plane VRAM + IRGB palette -> active white VGA pixels
//    7. Clock/Mouse adapter RTC read ('R' header)
//    8. Tandy 2000HD WD1010 HDC sector read via MiSTer sd_* virtual disk
//============================================================================

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vtandy2k_top.h"
#include "verilated.h"

static void emit8(std::vector<uint8_t>& buf, size_t& pc, uint8_t v) {
    buf[pc++] = v;
}
static void emit16(std::vector<uint8_t>& buf, size_t& pc, uint16_t v) {
    buf[pc++] = v & 0xFF;
    buf[pc++] = (v >> 8) & 0xFF;
}

// Helper x86 encoders (16-bit real mode)
static void mov_ax_imm(std::vector<uint8_t>& b, size_t& p, uint16_t v) { emit8(b, p, 0xB8); emit16(b, p, v); }
static void mov_dx_imm(std::vector<uint8_t>& b, size_t& p, uint16_t v) { emit8(b, p, 0xBA); emit16(b, p, v); }
static void mov_bx_imm(std::vector<uint8_t>& b, size_t& p, uint16_t v) { emit8(b, p, 0xBB); emit16(b, p, v); }
static void mov_cx_imm(std::vector<uint8_t>& b, size_t& p, uint16_t v) { emit8(b, p, 0xB9); emit16(b, p, v); }
static void mov_ds_ax (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0x8E); emit8(b, p, 0xD8); }
static void mov_ss_ax (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0x8E); emit8(b, p, 0xD0); }
static void mov_es_ax (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0x8E); emit8(b, p, 0xC0); }
static void mov_sp_imm(std::vector<uint8_t>& b, size_t& p, uint16_t v) { emit8(b, p, 0xBC); emit16(b, p, v); }
static void out_dx_al (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xEE); }
static void out_dx_ax (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xEF); }
static void in_al_dx  (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xEC); }
static void out_imm_al(std::vector<uint8_t>& b, size_t& p, uint8_t port) { emit8(b, p, 0xE6); emit8(b, p, port); }
static void in_al_imm (std::vector<uint8_t>& b, size_t& p, uint8_t port) { emit8(b, p, 0xE4); emit8(b, p, port); }
static void cli       (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xFA); }
static void sti       (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xFB); }
static void hlt       (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xF4); }
static void iret      (std::vector<uint8_t>& b, size_t& p) { emit8(b, p, 0xCF); }
static void mov_mem_ax(std::vector<uint8_t>& b, size_t& p, uint16_t addr) { emit8(b, p, 0xA3); emit16(b, p, addr); }
static void mov_ax_mem(std::vector<uint8_t>& b, size_t& p, uint16_t addr) { emit8(b, p, 0xA1); emit16(b, p, addr); }

// Report checkpoint to unmapped I/O port 0x03F0 (captured by dbg_last_io_addr/data)
static void report_checkpoint(std::vector<uint8_t>& b, size_t& p, uint16_t code) {
    mov_dx_imm(b, p, 0x03F0);
    mov_ax_imm(b, p, code);
    out_dx_ax(b, p);
}

// Report value in AX to debug port 0x03F2
static void report_ax(std::vector<uint8_t>& b, size_t& p) {
    mov_dx_imm(b, p, 0x03F2);
    out_dx_ax(b, p);
}

// Build 8 KB synthetic BIOS ROM (mapped at 0xFC000-0xFDFFF and mirrored at 0xFE000-0xFFFFF)
// CS=0xFE00 at offset 0x0000 -> physical 0xFE000; reset vector at 0x1FF0 -> physical 0xFFFF0.
static std::vector<uint8_t> build_test_bios() {
    std::vector<uint8_t> rom(8192, 0x90); // NOP fill

    // --- Keyboard ISR at 0xFE00:0x0400 (vector 0x48 from cascaded PIC1 IR0) ---
    size_t isr = 0x0400;
    // Read keyboard scancode from PPI Port B (0x0052) in KBDINEN mode
    in_al_imm(rom, isr, 0x52);
    emit8(rom, isr, 0xB4); emit8(rom, isr, 0x00); // mov ah, 0
    // Store received scancode into RAM [0x0510]
    mov_mem_ax(rom, isr, 0x0510);
    // Report scancode to debug port 0x03F4
    mov_dx_imm(rom, isr, 0x03F4);
    out_dx_ax(rom, isr);
    // Send Non-Specific EOI (0x20) to PIC1 (0x0070)
    mov_ax_imm(rom, isr, 0x0020);
    out_imm_al(rom, isr, 0x70);
    // Send Non-Specific EOI (0x8000) to 80186 PCB EOI (0xFF22)
    mov_dx_imm(rom, isr, 0xFF22);
    mov_ax_imm(rom, isr, 0x8000);
    out_dx_ax(rom, isr);
    iret(rom, isr);

    // --- Main BIOS entry at 0xFE00:0x0000 ---
    size_t pc = 0x0000;
    cli(rom, pc);

    // Setup DS=SS=0x0000, SP=0x1000
    mov_ax_imm(rom, pc, 0x0000);
    mov_ds_ax(rom, pc);
    mov_ss_ax(rom, pc);
    mov_sp_imm(rom, pc, 0x1000);

    // Checkpoint 1: Booted!
    report_checkpoint(rom, pc, 0x0001);

    // Test 1: System RAM write/readback at 0x0000:0x0500
    mov_ax_imm(rom, pc, 0xA55A);
    mov_mem_ax(rom, pc, 0x0500);
    mov_ax_imm(rom, pc, 0x0000);
    mov_ax_mem(rom, pc, 0x0500);
    report_ax(rom, pc); // Expect 0xA55A
    report_checkpoint(rom, pc, 0x0002);

    // Test 2: 8255A PPI Mode 0 (PA out, PB in, PC out = 0x82) + PCB rev (pb_sel=2 -> PC=0x04)
    mov_ax_imm(rom, pc, 0x0082);
    out_imm_al(rom, pc, 0x56);
    mov_ax_imm(rom, pc, 0x0004); // pb_sel = 2 (PORTINEN)
    out_imm_al(rom, pc, 0x54);
    in_al_imm(rom, pc, 0x52);
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00); // mov ah, 0
    report_ax(rom, pc); // Expect 0x0003
    report_checkpoint(rom, pc, 0x0003);

    // Test 3: 8253 PIT Ch0 Mode 3 square wave (divisor 20) + Enable speaker (0x0000 = 0x0D: KBEN|SPKRGATE|SPKRDATA)
    mov_ax_imm(rom, pc, 0x0036); // Ch0, LSB+MSB, Mode 3
    out_imm_al(rom, pc, 0x46);
    mov_ax_imm(rom, pc, 0x0014); // LSB = 20
    out_imm_al(rom, pc, 0x40);
    mov_ax_imm(rom, pc, 0x0000); // MSB = 0
    out_imm_al(rom, pc, 0x40);
    mov_ax_imm(rom, pc, 0x002D); // KBEN | SPKRGATE | SPKRDATA | FDCRESET*
    out_imm_al(rom, pc, 0x00);
    report_checkpoint(rom, pc, 0x0004);

    // Test 4: Hi-Res Video status (0x0180 R = 0x02), Palette[7]=0x0F, 3 planes @ 0xE000:0x0000
    mov_dx_imm(rom, pc, 0x0180);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00);
    report_ax(rom, pc); // Expect 0x0002

    // Palette[7] (port 0x018E) = 0x0F (bright white)
    mov_dx_imm(rom, pc, 0x018E);
    mov_ax_imm(rom, pc, 0x000F);
    out_dx_al(rom, pc);

    // Write 0xFFFF to 0xE000:0x0000 on planes 0, 1, 2 (enable Hi-Res bit 5 = 0x20)
    mov_ax_imm(rom, pc, 0xE000);
    mov_es_ax(rom, pc);
    for (int plane = 0; plane < 3; plane++) {
        mov_dx_imm(rom, pc, 0x01A0);
        mov_ax_imm(rom, pc, 0x0020 | (1 << plane));
        out_dx_al(rom, pc);
        // mov word ptr es:[0], 0xFFFF
        emit8(rom, pc, 0x26); emit8(rom, pc, 0xC7); emit8(rom, pc, 0x06);
        emit16(rom, pc, 0x0000); emit16(rom, pc, 0xFFFF);
    }
    report_checkpoint(rom, pc, 0x0005);

    // Test 5: Clock/Mouse Adapter Read RTC (write 0x02 to 0x02FE, read 'R' from 0x02FC)
    mov_dx_imm(rom, pc, 0x02FE);
    mov_ax_imm(rom, pc, 0x0002);
    out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x02FC);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00);
    report_ax(rom, pc); // Expect 0x0052 ('R')
    report_checkpoint(rom, pc, 0x0006);

    // Test 6: Tandy 2000HD WD1010 Read Sector (LBA 0)
    mov_dx_imm(rom, pc, 0x0274); mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc); // seccnt=1
    mov_dx_imm(rom, pc, 0x0276); mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc); // secnum=1
    mov_dx_imm(rom, pc, 0x0278); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc); // cyllo=0
    mov_dx_imm(rom, pc, 0x027A); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc); // cylhi=0
    mov_dx_imm(rom, pc, 0x027C); mov_ax_imm(rom, pc, 0x0020); out_dx_al(rom, pc); // sdh=drive 0, head 0
    mov_dx_imm(rom, pc, 0x027E); mov_ax_imm(rom, pc, 0x0020); out_dx_al(rom, pc); // cmd=Read Sector
    // Poll status (0x027E) until DRQ (bit 3 = 0x08) is set
    size_t poll_hdc = pc;
    mov_dx_imm(rom, pc, 0x027E);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0xA8); emit8(rom, pc, 0x08); // test al, 0x08
    emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(poll_hdc - (pc + 1))); // jz poll_hdc
    // Read first two bytes from sector buffer (0x0270) -> AX
    mov_dx_imm(rom, pc, 0x0270);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC3); // mov bl, al
    in_al_dx(rom, pc);
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC4); // mov ah, al
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xD8); // mov al, bl
    report_ax(rom, pc); // Expect 0xAA55
    report_checkpoint(rom, pc, 0x0007);

    // Test 7: Dual-8259A Cascaded Keyboard Interrupt via 80186 PCB INT1
    // Install IVT[0x48] = 0xFE00:0x0400 at 0x0000:0x0120
    mov_ax_imm(rom, pc, 0x0400); mov_mem_ax(rom, pc, 0x0120);
    mov_ax_imm(rom, pc, 0xFE00); mov_mem_ax(rom, pc, 0x0122);
    // Clear RAM [0x0510]
    mov_ax_imm(rom, pc, 0x0000); mov_mem_ax(rom, pc, 0x0510);
    // Select KBDINEN on PPI Port C (pb_sel=1 -> PC=0x02)
    mov_ax_imm(rom, pc, 0x0002);
    out_imm_al(rom, pc, 0x54);
    // Initialize PIC1 (0x0070/0x0072): ICW1=0x13 (single, edge, ICW4), ICW2=0x48, ICW4=0x01, IMR=0xFE (unmask IR0)
    mov_ax_imm(rom, pc, 0x0013); out_imm_al(rom, pc, 0x70);
    mov_ax_imm(rom, pc, 0x0048); out_imm_al(rom, pc, 0x72);
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x72);
    mov_ax_imm(rom, pc, 0x00FE); out_imm_al(rom, pc, 0x72);
    // Configure 80186 PCB INT1CON (0xFF3A) = 0x0021 (Cascade C=1, unmasked, prio 1)
    mov_dx_imm(rom, pc, 0xFF3A);
    mov_ax_imm(rom, pc, 0x0021);
    out_dx_ax(rom, pc);

    report_checkpoint(rom, pc, 0x0008); // Ready for keyboard IRQ!
    sti(rom, pc);

    // Wait until ISR writes non-zero to [0x0510]
    size_t wait_kbd = pc;
    mov_ax_mem(rom, pc, 0x0510);
    emit8(rom, pc, 0x85); emit8(rom, pc, 0xC0); // test ax, ax
    emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(wait_kbd - (pc + 1))); // jz wait_kbd

    report_checkpoint(rom, pc, 0x0009); // ALL DONE!
    hlt(rom, pc);

    // --- Reset vector at 0x1FF0 (physical 0xFFFF0): JMP FAR 0xFE00:0x0000 ---
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA);
    emit16(rom, rv, 0x0000);
    emit16(rom, rv, 0xFE00);

    return rom;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtandy2k_top* dut = new Vtandy2k_top;

    auto tick = [&]() {
        dut->clk_sys = 0;
        dut->eval();
        dut->clk_sys = 1;
        dut->eval();
    };

    // Initialize inputs
    dut->reset          = 1;
    dut->ioctl_download = 0;
    dut->ioctl_index    = 0;
    dut->ioctl_addr     = 0;
    dut->ioctl_dout     = 0;
    dut->ioctl_wr       = 0;
    dut->ps2_key        = 0;
    dut->ps2_mouse      = 0;
    dut->rtc[0] = 0; dut->rtc[1] = 0; dut->rtc[2] = 0;
    dut->ram_size_sel   = 0;
    dut->hdc_en         = 1;
    dut->speaker_mute   = 0;
    dut->ext_ram_rdata  = 0;
    dut->ext_ram_ack    = 0;
    dut->uart_rxd       = 1;
    dut->uart_cts_n     = 0;
    dut->uart_dsr_n     = 0;
    dut->uart_ri        = 0;
    dut->uart_dcd       = 0;
    dut->img_mounted    = 0;
    dut->img_readonly   = 0;
    dut->img_size       = 0;
    dut->sd_ack         = 0;
    dut->sd_buff_addr   = 0;
    dut->sd_buff_dout   = 0;
    dut->sd_buff_wr     = 0;

    for (int i = 0; i < 10; i++) tick();
    dut->reset = 0;

    // 1. Download 8 KB test BIOS via ioctl index 0
    std::vector<uint8_t> bios = build_test_bios();
    dut->ioctl_download = 1;
    dut->ioctl_index    = 0;
    for (size_t i = 0; i < bios.size(); i++) {
        dut->ioctl_addr = i;
        dut->ioctl_dout = bios[i];
        dut->ioctl_wr   = 1;
        tick();
        dut->ioctl_wr   = 0;
        tick();
    }
    dut->ioctl_download = 0;

    // 2. Mount a 10 MB virtual hard disk on drive 2 (for Tandy 2000HD test)
    dut->img_size    = 10485760ULL;
    dut->img_mounted = 0x4;
    tick();
    dut->img_mounted = 0;

    // Virtual HD sector 0 data: starts with 0x55, 0xAA (little-endian 0xAA55)
    uint8_t hd_sec0[512];
    memset(hd_sec0, 0x33, sizeof(hd_sec0));
    hd_sec0[0] = 0x55;
    hd_sec0[1] = 0xAA;

    // Tracking test results
    uint16_t last_cp       = 0;
    uint16_t val_ram       = 0;
    uint16_t val_ppi_rev   = 0;
    uint16_t val_hires_st  = 0;
    uint16_t val_rtc_hdr   = 0;
    uint16_t val_hdc_sig   = 0;
    uint16_t val_kbd_isr   = 0;
    bool     spkr_hi       = false;
    bool     spkr_lo       = false;
    bool     vga_white_pix = false;
    bool     kbd_injected  = false;
    int      sd_serving    = 0;
    int      sd_byte_idx   = 0;

    const int MAX_CYCLES = 1200000;
    for (int cyc = 0; cyc < MAX_CYCLES; cyc++) {
        tick();

        // Virtual SD card handler for HDC (drive 2)
        if (!sd_serving && (dut->sd_rd & 0x4)) {
            sd_serving  = 1;
            sd_byte_idx = 0;
            dut->sd_ack = 0x4;
        } else if (sd_serving) {
            if (sd_byte_idx < 512) {
                dut->sd_buff_addr = sd_byte_idx;
                dut->sd_buff_dout = hd_sec0[sd_byte_idx];
                dut->sd_buff_wr   = 1;
                sd_byte_idx++;
            } else {
                dut->sd_buff_wr = 0;
                dut->sd_ack     = 0;
                sd_serving      = 0;
            }
        }

        // Observe speaker PCM toggle
        if (dut->audio_l == 0x1800) spkr_hi = true;
        if (dut->audio_l == 0xE800) spkr_lo = true;

        // Observe Hi-Res white pixel output
        if (dut->ce_pix && dut->vga_de &&
            dut->vga_r == 0xFF && dut->vga_g == 0xFF && dut->vga_b == 0xFF) {
            vga_white_pix = true;
        }

        // Observe debug I/O writes from test BIOS
        if (dut->dbg_io_wr) {
            uint16_t port = dut->dbg_bus_addr & 0xFFFF;
            uint16_t data = dut->dbg_bus_data;
            if (port == 0x03F0) {
                last_cp = data;
                printf("[cyc %6d] Checkpoint 0x%04X\n", cyc, data);
                if (data == 0x0008 && !kbd_injected) {
                    // Inject PS/2 key press 'A' (Set-2 0x1C -> Tandy 2000 0x1E)
                    dut->ps2_key = (1 << 10) | (1 << 9) | 0x1C;
                    kbd_injected = true;
                }
            } else if (port == 0x03F2) {
                switch (last_cp) {
                    case 0x0001: val_ram      = data; break;
                    case 0x0002: val_ppi_rev  = data; break;
                    case 0x0004: val_hires_st = data; break;
                    case 0x0005: val_rtc_hdr  = data; break;
                    case 0x0006: val_hdc_sig  = data; break;
                    default: break;
                }
            } else if (port == 0x03F4) {
                val_kbd_isr = data;
                printf("[cyc %6d] Keyboard ISR received scancode 0x%02X\n", cyc, data & 0xFF);
            }
        }

        if (last_cp == 0x0009 && spkr_hi && spkr_lo && vga_white_pix) {
            break;
        }
    }

    int fails = 0;
    auto check = [&](const char* name, bool ok, uint32_t got, uint32_t exp) {
        printf("  %-36s : %s (got=0x%X, exp=0x%X)\n", name, ok ? "PASS" : "FAIL", got, exp);
        if (!ok) fails++;
    };

    printf("\n=== Tandy 2000 Full-System Simulation Results ===\n");
    check("BIOS boot & final checkpoint",     last_cp == 0x0009,      last_cp,      0x0009);
    check("System RAM R/W (0xA55A)",          val_ram == 0xA55A,      val_ram,      0xA55A);
    check("8255A PPI PCB rev (0x03)",         val_ppi_rev == 0x0003,  val_ppi_rev,  0x0003);
    check("8253 PIT speaker PCM toggle",      spkr_hi && spkr_lo,     spkr_hi && spkr_lo, 1);
    check("Hi-Res board status (0x02)",       val_hires_st == 0x0002, val_hires_st, 0x0002);
    check("Hi-Res 3-plane white VGA pixel",   vga_white_pix,          vga_white_pix, 1);
    check("Clock/Mouse RTC header ('R')",     val_rtc_hdr == 0x0052,  val_rtc_hdr,  0x0052);
    check("WD1010 HDC sector 0 read (0xAA55)",val_hdc_sig == 0xAA55,  val_hdc_sig,  0xAA55);
    check("Cascaded PIC1 KBD ISR (0x1E)",     val_kbd_isr == 0x001E,  val_kbd_isr,  0x001E);

    delete dut;
    if (fails == 0) {
        printf("\nALL 9 FULL-SYSTEM TESTS PASSED!\n");
        return 0;
    } else {
        printf("\n%d TEST(S) FAILED!\n", fails);
        return 1;
    }
}
