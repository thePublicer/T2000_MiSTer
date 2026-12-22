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
//    9. 80186 Timer 0/1 counting gated by TMRIN level (port 0x0000 bits 6/7)
//   10. Hi-Res graphics on/off bit (0x01A0 D4) blanks planes to palette entry 08h
//   11. IRGB color 8 (intensity only) is black, as on the CM-1 monitor
//   12. Keyboard: CAPS/NUM LOCK alternate action, BREAK, and \ | ` ~ from the PC keys
//   13. CRT9021 text attributes: underline, reverse, blank, blink, and the four cursor styles
//   14. Bus timeout: ~100 us wait and an interrupt when no memory or port responds. TMOINT01 is
//       a pulse, so the 8259A must report its default IR7 (vector 0x77) and set no ISR bit
//
//   15. Boot ROM 02.00.00 display-page table: 896 KB entry added only when 896 KB is selected
//   16. CRT9021 wide and thin graphics modes and backfill dots, with 8 and 10 dots per character
//   17. Floppy motor-on status (ST3 bit 3): off at start, on after a read, off HUT + 3 s later
//   18. Printer port: 8255A Mode 1 handshake by interrupt and by polling, and a Mode 0 software strobe
//   19. Second hard disk (SDH drive 1): not ready, then its own image, geometry, reads and writes
//   20. Bus observation ports: odd byte ports, read data, and DMA I/O cycles
//   21. Printer output file: appending after used sectors, idle save, full sectors, paper out, new file
//   22. Monitor setting: all 16 IRGB colors in color, green and amber
//   23. Hi-Res board removed or installed: status, memory, text without a palette, change only at reset
//       The CM-1 and VM-1 pictures for each setting of the graphics/text and VIDOUTS switches
//   24. Mounted floppies, write protection and geometry survive a ROM download and a reset
//       An empty floppy drive answers every command with Not Ready
//   32. Whole Hi-Res pictures: every pixel of three planes, drawing by byte and read-modify-write, read back
//   31. Hard disk formatted, given a boot sector and system file, then booted twice with drive A empty
//   30. Serial port with a loopback plug: data, bit times from the 8253, interrupts, modem lines
//   29. Mouse 40 Hz reports and button interrupts
//   28. Hard disk geometry for each supported image size
//   27. Floppy format and write: data, sector order, IDs that do not fit the disk, write protection
//   26. WD1010 DMA and multi-sector reads and writes: data, registers, end of track, interrupts and BUSY
//
//  The ROM reports through debug ports 0x034C-0x037E (unused PCS6* range, so they never time out)
//============================================================================

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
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
static void emit_wait_vretrace(std::vector<uint8_t>& b, size_t& p, bool level) { // Poll CRT9007 status (0x0174) bit 6
    size_t poll = p;
    mov_dx_imm(b, p, 0x0174);
    in_al_dx(b, p);
    emit8(b, p, 0xA8); emit8(b, p, 0x40);           // test al, 0x40
    emit8(b, p, level ? 0x74 : 0x75);               // jz / jnz poll
    emit8(b, p, static_cast<uint8_t>(poll - (p + 1)));
}
static void mov_mem_ax(std::vector<uint8_t>& b, size_t& p, uint16_t addr) { emit8(b, p, 0xA3); emit16(b, p, addr); }
static void mov_ax_mem(std::vector<uint8_t>& b, size_t& p, uint16_t addr) { emit8(b, p, 0xA1); emit16(b, p, addr); }

// Report checkpoint to unmapped I/O port 0x0370 (captured by dbg_last_io_addr/data)
constexpr uint16_t MONITOR_HOLD = 600; // Test 22: LOOP count per color

static void report_checkpoint(std::vector<uint8_t>& b, size_t& p, uint16_t code) {
    mov_dx_imm(b, p, 0x0370);
    mov_ax_imm(b, p, code);
    out_dx_ax(b, p);
}

// Report value in AX to debug port 0x0372
static void report_ax(std::vector<uint8_t>& b, size_t& p) {
    mov_dx_imm(b, p, 0x0372);
    out_dx_ax(b, p);
}

// Helper: send byte `val` to 8272A FDC data port (0x0032), polling MSR (0x0030) for RQM=1, DIO=0
static void fdc_send(std::vector<uint8_t>& b, size_t& p, uint8_t val) {
    size_t poll = p;
    in_al_imm(b, p, 0x30);
    emit8(b, p, 0x24); emit8(b, p, 0xC0); // and al, 0xC0
    emit8(b, p, 0x3C); emit8(b, p, 0x80); // cmp al, 0x80
    emit8(b, p, 0x75); emit8(b, p, static_cast<uint8_t>(poll - (p + 1))); // jne poll
    emit8(b, p, 0xB0); emit8(b, p, val);  // mov al, val
    out_imm_al(b, p, 0x32);
}

// Helper: receive byte from 8272A FDC data port (0x0032) into AL, polling MSR (0x0030) for RQM=1, DIO=1
static void fdc_recv(std::vector<uint8_t>& b, size_t& p) {
    size_t poll = p;
    in_al_imm(b, p, 0x30);
    emit8(b, p, 0x24); emit8(b, p, 0xC0); // and al, 0xC0
    emit8(b, p, 0x3C); emit8(b, p, 0xC0); // cmp al, 0xC0
    emit8(b, p, 0x75); emit8(b, p, static_cast<uint8_t>(poll - (p + 1))); // jne poll
    in_al_imm(b, p, 0x32);
}

// Build 8 KB synthetic BIOS ROM (mapped at 0xFC000-0xFDFFF and mirrored at 0xFE000-0xFFFFF)
// CS=0xFE00 at offset 0x0000 -> physical 0xFE000; reset vector at 0x1FF0 -> physical 0xFFFF0.
// Row 0 for the CRT9021 graphics test: each data bit alone as wide then thin graphics, then a reversed
// wide block, a blanked thin line, and a normal character whose first dot is lit
static std::vector<uint16_t> shape_cells() {
    std::vector<uint16_t> cells;
    for (uint16_t attr : {0x0300, 0x1300})
        for (uint16_t bit = 0; bit < 8; bit++) cells.push_back(attr | (2 + bit));
    cells.push_back(0x8309);
    cells.push_back(0x1706);
    cells.push_back(0x0B09);
    return cells;
}

static std::vector<uint8_t> build_test_bios() {
    std::vector<uint8_t> rom(8192, 0x90); // NOP fill

    // --- Keyboard ISR at 0xFE00:0x1E00 (vector 0x48 from cascaded PIC1 IR0) ---
    size_t isr = 0x1E00;
    emit8(rom, isr, 0x50); // push ax
    emit8(rom, isr, 0x52); // push dx
    // Read keyboard scancode from PPI Port B (0x0052) in KBDINEN mode
    in_al_imm(rom, isr, 0x52);
    emit8(rom, isr, 0xB4); emit8(rom, isr, 0x00); // mov ah, 0
    // Store received scancode into RAM [0x0510]
    mov_mem_ax(rom, isr, 0x0510);
    // Report scancode to debug port 0x0374
    mov_dx_imm(rom, isr, 0x0374);
    out_dx_ax(rom, isr);
    // Send Non-Specific EOI (0x20) to PIC1 (0x0070)
    mov_ax_imm(rom, isr, 0x0020);
    out_imm_al(rom, isr, 0x70);
    // Send Non-Specific EOI (0x8000) to 80186 PCB EOI (0xFF22)
    mov_dx_imm(rom, isr, 0xFF22);
    mov_ax_imm(rom, isr, 0x8000);
    out_dx_ax(rom, isr);
    emit8(rom, isr, 0x5A); // pop dx
    emit8(rom, isr, 0x58); // pop ax
    iret(rom, isr);

    // --- FDC ISR at 0xFE00:0x1E80 (vector 0x74 from cascaded PIC0 IR4) ---
    size_t fisr = 0x1E80;
    emit8(rom, fisr, 0x50); // push ax
    emit8(rom, fisr, 0x52); // push dx
    mov_ax_imm(rom, fisr, 0x0001);
    mov_mem_ax(rom, fisr, 0x0512);
    // Send Non-Specific EOI (0x20) to PIC0 (0x0060)
    mov_ax_imm(rom, fisr, 0x0020);
    out_imm_al(rom, fisr, 0x60);
    // Send Non-Specific EOI (0x8000) to 80186 PCB EOI (0xFF22)
    mov_dx_imm(rom, fisr, 0xFF22);
    mov_ax_imm(rom, fisr, 0x8000);
    out_dx_ax(rom, fisr);
    emit8(rom, fisr, 0x5A); // pop dx
    emit8(rom, fisr, 0x58); // pop ax
    iret(rom, fisr);

    // --- Bus timeout ISR at 0xFE00:0x1EC0 (vector 0x77, PIC0 default IR7): counts in [0x0514] ---
    // Adds PIC0's in-service register too, which a default IR7 leaves at 0
    size_t tisr = 0x1EC0;
    emit8(rom, tisr, 0x50); // push ax
    emit8(rom, tisr, 0x52); // push dx
    mov_ax_imm(rom, tisr, 0x000B);
    out_imm_al(rom, tisr, 0x60);                   // OCW3: read ISR
    mov_ax_imm(rom, tisr, 0x0000);
    in_al_imm(rom, tisr, 0x60);
    emit8(rom, tisr, 0x40);                        // inc ax
    emit8(rom, tisr, 0x01); emit8(rom, tisr, 0x06); emit16(rom, tisr, 0x0514); // add [0x0514], ax
    mov_dx_imm(rom, tisr, 0xFF22);
    mov_ax_imm(rom, tisr, 0x8000);
    out_dx_ax(rom, tisr);
    emit8(rom, tisr, 0x5A); // pop dx
    emit8(rom, tisr, 0x58); // pop ax
    iret(rom, tisr);

    // --- Printer ISR at 0xFE00:0x1F00 (vector 0x4B from cascaded PIC1 IR3): counts in [0x0516] and sends
    // the next byte of the string at cs:[0x0518], or disables the 8255A interrupt at its end ---
    size_t pisr = 0x1F00;
    emit8(rom, pisr, 0x50); // push ax
    emit8(rom, pisr, 0x52); // push dx
    emit8(rom, pisr, 0x56); // push si
    emit8(rom, pisr, 0xFF); emit8(rom, pisr, 0x06); emit16(rom, pisr, 0x0516); // inc word [0x0516]
    emit8(rom, pisr, 0x8B); emit8(rom, pisr, 0x36); emit16(rom, pisr, 0x0518); // mov si, [0x0518]
    emit8(rom, pisr, 0x2E); emit8(rom, pisr, 0xAC);                            // lodsb cs:[si]
    emit8(rom, pisr, 0x89); emit8(rom, pisr, 0x36); emit16(rom, pisr, 0x0518); // mov [0x0518], si
    emit8(rom, pisr, 0x84); emit8(rom, pisr, 0xC0);                            // test al, al
    emit8(rom, pisr, 0x74); emit8(rom, pisr, 0x04);                            // jz +4
    out_imm_al(rom, pisr, 0x50);
    emit8(rom, pisr, 0xEB); emit8(rom, pisr, 0x04);                            // jmp +4
    emit8(rom, pisr, 0xB0); emit8(rom, pisr, 0x0C);                            // mov al, 0x0C (reset PC6 = INTE)
    out_imm_al(rom, pisr, 0x56);
    mov_ax_imm(rom, pisr, 0x0020);
    out_imm_al(rom, pisr, 0x70);
    mov_dx_imm(rom, pisr, 0xFF22);
    mov_ax_imm(rom, pisr, 0x8000);
    out_dx_ax(rom, pisr);
    emit8(rom, pisr, 0x5E); // pop si
    emit8(rom, pisr, 0x5A); // pop dx
    emit8(rom, pisr, 0x58); // pop ax
    iret(rom, pisr);
    size_t pstr = 0x1F60;
    for (char c : std::string("Hi!\n")) emit8(rom, pstr, static_cast<uint8_t>(c));
    emit8(rom, pstr, 0);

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

    // Test 3: 8253 PIT Ch0 Mode 3 square wave (divisor 20) + Enable speaker (0x0000 = 0x2D)
    mov_ax_imm(rom, pc, 0x0036); // Ch0, LSB+MSB, Mode 3
    out_imm_al(rom, pc, 0x46);
    mov_ax_imm(rom, pc, 0x0014); // LSB = 20
    out_imm_al(rom, pc, 0x40);
    mov_ax_imm(rom, pc, 0x0000); // MSB = 0
    out_imm_al(rom, pc, 0x40);
    mov_ax_imm(rom, pc, 0x002D); // KBEN | SPKRGATE | SPKRDATA | FDCRESET*
    out_imm_al(rom, pc, 0x00);
    report_checkpoint(rom, pc, 0x0004);

    // Test 3b: 80186 Timer 0/1 TMRIN level gate (EXT=0, RTG=0: high = count, low = hold)
    // Port 0x0000 bit 6 = TMRIN0, bit 7 = TMRIN1 (both low after Test 3). For each timer, report
    // three counts to 0x0366: held low from start, after a high pulse, and after a further low delay.
    for (int t = 0; t < 2; t++) {
        const uint16_t base = 0xFF50 + t * 8; // CNT=+0, MAXA=+2, CON=+6
        auto delay = [&]() {
            mov_cx_imm(rom, pc, 200);
            emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE); // loop $
        };
        auto report_count = [&]() {
            mov_dx_imm(rom, pc, base);
            emit8(rom, pc, 0xED); // in ax, dx
            mov_dx_imm(rom, pc, 0x0366);
            out_dx_ax(rom, pc);
        };
        mov_dx_imm(rom, pc, base + 0); mov_ax_imm(rom, pc, 0x0000); out_dx_ax(rom, pc);
        mov_dx_imm(rom, pc, base + 2); mov_ax_imm(rom, pc, 0xFFFF); out_dx_ax(rom, pc);
        mov_dx_imm(rom, pc, base + 6); mov_ax_imm(rom, pc, 0xC001); out_dx_ax(rom, pc); // EN|INH|CONT, no INT
        delay();
        report_count(); // Expect 0
        mov_ax_imm(rom, pc, 0x002D | (0x40 << t)); // This timer's TMRIN high, the other stays low
        out_imm_al(rom, pc, 0x00);
        delay();
        mov_ax_imm(rom, pc, 0x002D); // TMRIN low again
        out_imm_al(rom, pc, 0x00);
        report_count(); // Expect > 0
        delay();
        report_count(); // Expect unchanged
        mov_dx_imm(rom, pc, base + 6); mov_ax_imm(rom, pc, 0x4000); out_dx_ax(rom, pc); // Stop timer
    }

    // Test 4: Hi-Res Video status (0x0180 R = 0x02), Palette[7]=0x0F, 3 planes @ 0xE000:0x0000
    mov_dx_imm(rom, pc, 0x0180);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00);
    report_ax(rom, pc); // Expect 0x0002

    // Palette[7] (port 0x018E) = 0x0F (bright white)
    mov_dx_imm(rom, pc, 0x018E);
    mov_ax_imm(rom, pc, 0x000F);
    out_dx_al(rom, pc);

    // Write 0xFFFF to 0xE000:0x0000 on planes 0, 1, 2 (D5 = graphics source, D4 = graphics on)
    mov_ax_imm(rom, pc, 0xE000);
    mov_es_ax(rom, pc);
    for (int plane = 0; plane < 3; plane++) {
        mov_dx_imm(rom, pc, 0x01A0);
        mov_ax_imm(rom, pc, 0x0030 | (1 << plane));
        out_dx_al(rom, pc);
        // mov word ptr es:[0], 0xFFFF
        emit8(rom, pc, 0x26); emit8(rom, pc, 0xC7); emit8(rom, pc, 0x06);
        emit16(rom, pc, 0x0000); emit16(rom, pc, 0xFFFF);
    }
    report_checkpoint(rom, pc, 0x0005);

    // Test 5: Clock/Mouse Adapter idle status, Set/Read RTC, and motion packet ('M')
    // 5a: Read idle status from 0x02FE -> 0x037A (expect 0x0070)
    mov_dx_imm(rom, pc, 0x02FE);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00); // mov ah, 0
    mov_dx_imm(rom, pc, 0x037A);
    emit8(rom, pc, 0xEF); // out dx, ax

    // 5b: Set RTC (0x01: min=0x30, hr=0x14, day=0x20, mon=0x07)
    mov_dx_imm(rom, pc, 0x02FC);
    mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc);
    mov_ax_imm(rom, pc, 0x0030); out_dx_al(rom, pc); // min
    mov_ax_imm(rom, pc, 0x0014); out_dx_al(rom, pc); // hr
    mov_ax_imm(rom, pc, 0x0020); out_dx_al(rom, pc); // day
    mov_dx_imm(rom, pc, 0x02FE);
    mov_ax_imm(rom, pc, 0x0007); out_dx_al(rom, pc); // mon (execute)

    // Read RTC (0x02) -> LIFO returns 'R', min, hr, day, mon
    mov_dx_imm(rom, pc, 0x02FE);
    mov_ax_imm(rom, pc, 0x0002);
    out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x02FC);
    in_al_dx(rom, pc); // 'R'
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00);
    report_ax(rom, pc); // Expect 0x0052 ('R') -> val_rtc_hdr

    mov_dx_imm(rom, pc, 0x02FC);
    in_al_dx(rom, pc); // min (0x30)
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC3); // mov bl, al
    in_al_dx(rom, pc); // hr (0x14)
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC4); // mov ah, al
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xD8); // mov al, bl
    mov_dx_imm(rom, pc, 0x037C);
    emit8(rom, pc, 0xEF); // out dx, ax -> val_rtc_hm (expect 0x1430)

    mov_dx_imm(rom, pc, 0x02FC);
    in_al_dx(rom, pc); // day (0x20)
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC3); // mov bl, al
    in_al_dx(rom, pc); // mon (0x07)
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC4); // mov ah, al
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xD8); // mov al, bl
    mov_dx_imm(rom, pc, 0x037E);
    emit8(rom, pc, 0xEF); // out dx, ax -> val_rtc_md (expect 0x0720)

    // 5c: Reset adapter, enable motion+button IRQ (0x08, 0x01, 0x01), trigger mouse injection
    mov_dx_imm(rom, pc, 0x02FF); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x02FC); mov_ax_imm(rom, pc, 0x0008); out_dx_al(rom, pc);
    mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x02FE); mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x0364); mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc); // inject mouse

    // Poll 0x02FE bit 0 until data ready
    size_t poll_mouse = pc;
    mov_dx_imm(rom, pc, 0x02FE);
    in_al_dx(rom, pc);
    emit8(rom, pc, 0xA8); emit8(rom, pc, 0x01);
    emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(poll_mouse - (pc + 1)));

    // Read 5 bytes: 'M', dx_lo, dx_hi, dy_lo, dy_hi
    mov_dx_imm(rom, pc, 0x02FC);
    in_al_dx(rom, pc); // 'M'
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00);
    mov_dx_imm(rom, pc, 0x0360);
    emit8(rom, pc, 0xEF); // val_mouse_hdr (expect 0x004D)

    mov_dx_imm(rom, pc, 0x02FC);
    in_al_dx(rom, pc); // dx_lo
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC7); // mov bh, al
    in_al_dx(rom, pc); // dx_hi (ignored)
    in_al_dx(rom, pc); // dy_lo
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC3); // mov bl, al
    in_al_dx(rom, pc); // dy_hi (ignored)
    emit8(rom, pc, 0x89); emit8(rom, pc, 0xD8); // mov ax, bx
    mov_dx_imm(rom, pc, 0x0362);
    emit8(rom, pc, 0xEF); // val_mouse_dxy (expect 0x0A05)

    // Reset Clock/Mouse adapter so PIC1 IR2 is clean for KBD ISR test
    mov_dx_imm(rom, pc, 0x02FF); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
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

    // Test 6b: WD1010 Master Reset (0x026C) resets SDH to Drive 0 (DRDY=1, SC=1, ERR=0 -> 0x50)
    // Mirrors MS-DOS 2.11 IO.SYS probing Drive 1 (SDH=0x28) then calling INT 13h AH=00
    mov_dx_imm(rom, pc, 0x027C); mov_ax_imm(rom, pc, 0x0028); out_dx_al(rom, pc); // sdh=drive 1
    mov_dx_imm(rom, pc, 0x027E); mov_ax_imm(rom, pc, 0x0010); out_dx_al(rom, pc); // cmd=Restore (not ready)
    mov_dx_imm(rom, pc, 0x026C); in_al_dx(rom, pc);                               // master reset strobe
    mov_dx_imm(rom, pc, 0x027E); in_al_dx(rom, pc);                               // status immediately after reset
    mov_dx_imm(rom, pc, 0x0378); out_dx_al(rom, pc);                              // report status byte

    // Test 19: second hard disk. Results go to port 0x0354; port 0x0352 has the bench mount a 20 MB image as drive 1.
    auto hdc_reg = [&](uint16_t port, uint8_t v) {
        mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc);
    };
    auto hdc_report = [&](uint16_t port) {
        mov_dx_imm(rom, pc, port); in_al_dx(rom, pc);
        mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
    };
    auto hdc_wait = [&](uint8_t mask, bool set) { // Gives up after 65536 reads
        mov_dx_imm(rom, pc, 0x027E);
        mov_cx_imm(rom, pc, 0);
        size_t poll = pc;
        in_al_dx(rom, pc);
        emit8(rom, pc, 0xA8); emit8(rom, pc, mask);  // test al, mask
        emit8(rom, pc, set ? 0xE1 : 0xE0); emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1))); // loope/loopne
    };
    auto hdc_cmd = [&](uint8_t sdh, uint16_t cyl, uint8_t sec, uint8_t cmd) {
        hdc_reg(0x0274, 1); hdc_reg(0x0276, sec);
        hdc_reg(0x0278, cyl & 0xFF); hdc_reg(0x027A, cyl >> 8);
        hdc_reg(0x027C, sdh); hdc_reg(0x027E, cmd);
    };
    hdc_cmd(0x28, 0, 1, 0x10); hdc_report(0x027E);     // Restore, no drive 1
    hdc_reg(0x0352, 1);                                // Mount drive 1
    hdc_cmd(0x28, 0, 1, 0x10); hdc_report(0x027E);     // Restore
    hdc_cmd(0x29, 400, 2, 0x20);                       // Read cylinder 400, head 1, sector 2
    hdc_wait(0x08, true);
    hdc_report(0x0270);
    mov_cx_imm(rom, pc, 511);
    mov_dx_imm(rom, pc, 0x0270);
    emit8(rom, pc, 0xEC); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFD); // in al, dx; loop
    hdc_cmd(0x21, 400, 2, 0x20); hdc_report(0x027E); hdc_report(0x0272); // Drive 0 has no cylinder 400
    hdc_cmd(0x38, 0, 1, 0x10); hdc_report(0x027E);     // Drive 3 does not exist
    hdc_cmd(0x28, 5, 3, 0x30);                         // Write cylinder 5, head 0, sector 3
    hdc_wait(0x08, true);
    mov_cx_imm(rom, pc, 512);
    mov_dx_imm(rom, pc, 0x0270);
    mov_ax_imm(rom, pc, 0x00C3);
    emit8(rom, pc, 0xEE); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFD); // out dx, al; loop
    hdc_wait(0x88, false);                             // Neither BUSY nor DRQ
    hdc_report(0x027E);

    // Test 20: bus observation ports
    mov_dx_imm(rom, pc, 0x0351); mov_ax_imm(rom, pc, 0x125A); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x0350); emit8(rom, pc, 0xEF); // out dx, ax
    mov_dx_imm(rom, pc, 0x027C); in_al_dx(rom, pc);
    mov_dx_imm(rom, pc, 0x026C); in_al_dx(rom, pc);

    // Test 7: Dual-8259A Cascaded Keyboard Interrupt via 80186 PCB INT1
    // Install IVT[0x48] = 0xFE00:0x1E00 at 0x0000:0x0120
    mov_ax_imm(rom, pc, 0x1E00); mov_mem_ax(rom, pc, 0x0120);
    mov_ax_imm(rom, pc, 0xFE00); mov_mem_ax(rom, pc, 0x0122);
    // Clear RAM [0x0510]
    mov_ax_imm(rom, pc, 0x0000); mov_mem_ax(rom, pc, 0x0510);
    // Select KBDINEN on PPI Port C (pb_sel=1 -> PC=0x02)
    mov_ax_imm(rom, pc, 0x0002);
    out_imm_al(rom, pc, 0x54);
    // Initialize PIC1 (0x0070/0x0072): ICW1=0x13, ICW2=0x48, ICW4=0x01, IMR=0xFE (unmask IR0)
    mov_ax_imm(rom, pc, 0x0013); out_imm_al(rom, pc, 0x70);
    mov_ax_imm(rom, pc, 0x0048); out_imm_al(rom, pc, 0x72);
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x72);
    mov_ax_imm(rom, pc, 0x00FE); out_imm_al(rom, pc, 0x72);
    // Configure 80186 PCB INT1CON (0xFF3A) = 0x0065 (SFNM, Cascade C=1, unmasked, prio 5)
    mov_dx_imm(rom, pc, 0xFF3A);
    mov_ax_imm(rom, pc, 0x0065);
    out_dx_ax(rom, pc);

    report_checkpoint(rom, pc, 0x0008); // Ready for keyboard IRQ!
    sti(rom, pc);

    // Wait until ISR writes non-zero to [0x0510]
    size_t wait_kbd = pc;
    mov_ax_mem(rom, pc, 0x0510);
    emit8(rom, pc, 0x85); emit8(rom, pc, 0xC0); // test ax, ax
    emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(wait_kbd - (pc + 1))); // jz wait_kbd

    report_checkpoint(rom, pc, 0x0009); // KBD test done

    // Test 10: 8272A FDC READ DATA via 80186 DMA0 + async FLDTC* + cascaded PIC0 IR4
    // Install IVT[0x74] = 0xFE00:0x1E80 at 0x0000:0x01D0
    mov_ax_imm(rom, pc, 0x1E80); mov_mem_ax(rom, pc, 0x01D0);
    mov_ax_imm(rom, pc, 0xFE00); mov_mem_ax(rom, pc, 0x01D2);
    mov_ax_imm(rom, pc, 0x0000); mov_mem_ax(rom, pc, 0x0512);
    // Initialize PIC0 (0x0060/0x0062): ICW1=0x13, ICW2=0x70, ICW4=0x01, IMR=0xEF (unmask IR4)
    mov_ax_imm(rom, pc, 0x0013); out_imm_al(rom, pc, 0x60);
    mov_ax_imm(rom, pc, 0x0070); out_imm_al(rom, pc, 0x62);
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x62);
    mov_ax_imm(rom, pc, 0x00EF); out_imm_al(rom, pc, 0x62);
    // Configure 80186 PCB INT0CON (0xFF38) = 0x0060 (SFNM, Cascade C=1, unmasked, prio 0)
    mov_dx_imm(rom, pc, 0xFF38);
    mov_ax_imm(rom, pc, 0x0060);
    out_dx_ax(rom, pc);
    // Setup DMA0: SRC=IO 0x0080, DST=MEM 0x1B000, TC=512, CON=0xA266
    mov_dx_imm(rom, pc, 0xFFC0); mov_ax_imm(rom, pc, 0x0080); out_dx_ax(rom, pc);
    mov_dx_imm(rom, pc, 0xFFC2); mov_ax_imm(rom, pc, 0x0000); out_dx_ax(rom, pc);
    mov_dx_imm(rom, pc, 0xFFC4); mov_ax_imm(rom, pc, 0xB000); out_dx_ax(rom, pc);
    mov_dx_imm(rom, pc, 0xFFC6); mov_ax_imm(rom, pc, 0x0001); out_dx_ax(rom, pc);
    mov_dx_imm(rom, pc, 0xFFC8); mov_ax_imm(rom, pc, 0x0200); out_dx_ax(rom, pc);
    mov_dx_imm(rom, pc, 0xFFCA); mov_ax_imm(rom, pc, 0xA266); out_dx_ax(rom, pc);
    // DMA mux (0x0002) = 0x01 (enable ch0 -> DRQ0)
    mov_ax_imm(rom, pc, 0x0001);
    out_imm_al(rom, pc, 0x02);
    // SENSE DRIVE STATUS -> port 0x035C
    auto report_st3 = [&](uint8_t drive) {
        fdc_send(rom, pc, 0x04);
        fdc_send(rom, pc, drive);
        fdc_recv(rom, pc);
        mov_dx_imm(rom, pc, 0x035C); out_dx_al(rom, pc);
    };
    report_st3(0); // Motor not started yet
    // Issue FDC SPECIFY (0x03, 0xE0, 0x8C) (DMA mode)
    fdc_send(rom, pc, 0x03);
    fdc_send(rom, pc, 0xE0);
    fdc_send(rom, pc, 0x8C);
    // Issue FDC READ DATA (0x66, 0, 0, 0, 1, 2, 9, 0x2A, 0xFF)
    fdc_send(rom, pc, 0x66);
    fdc_send(rom, pc, 0x00);
    fdc_send(rom, pc, 0x00);
    fdc_send(rom, pc, 0x00);
    fdc_send(rom, pc, 0x01);
    fdc_send(rom, pc, 0x02);
    fdc_send(rom, pc, 0x09);
    fdc_send(rom, pc, 0x2A);
    fdc_send(rom, pc, 0xFF);
    // Wait until DMA0 TC stops (CON[1] == 0)
    size_t wait_dma = pc;
    mov_dx_imm(rom, pc, 0xFFCA);
    emit8(rom, pc, 0xED); // in ax, dx
    emit8(rom, pc, 0xA8); emit8(rom, pc, 0x02); // test al, 0x02
    emit8(rom, pc, 0x75); emit8(rom, pc, static_cast<uint8_t>(wait_dma - (pc + 1))); // jnz wait_dma
    // Pulse async FLDTC* by reading port 0x0004
    in_al_imm(rom, pc, 0x04);
    // Wait for FDC ISR (PIC0 IR4, vector 0x74) to set [0x0512]
    size_t wait_fdc_irq = pc;
    mov_ax_mem(rom, pc, 0x0512);
    emit8(rom, pc, 0x85); emit8(rom, pc, 0xC0); // test ax, ax
    emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(wait_fdc_irq - (pc + 1))); // jz wait_fdc_irq
    // Read 7 result bytes: capture ST0 (res[0] -> BL) and R (res[5] -> BH)
    fdc_recv(rom, pc); emit8(rom, pc, 0x88); emit8(rom, pc, 0xC3); // mov bl, al (ST0)
    fdc_recv(rom, pc); // ST1
    fdc_recv(rom, pc); // ST2
    fdc_recv(rom, pc); // C
    fdc_recv(rom, pc); // H
    fdc_recv(rom, pc); emit8(rom, pc, 0x88); emit8(rom, pc, 0xC7); // mov bh, al (R)
    fdc_recv(rom, pc); // N
    emit8(rom, pc, 0x89); emit8(rom, pc, 0xD8); // mov ax, bx
    report_ax(rom, pc); // Expect 0x0200 (R=2, ST0=0x00)
    report_checkpoint(rom, pc, 0x000A);

    // Read DMA'd sector word at 0x1B00:0000 (expect 0x9942)
    mov_ax_imm(rom, pc, 0x1B00);
    mov_es_ax(rom, pc);
    emit8(rom, pc, 0x26); emit8(rom, pc, 0xA1); emit16(rom, pc, 0x0000); // mov ax, es:[0]
    report_ax(rom, pc); // Expect 0x9942
    // Verify last byte at 0x1B00:01FF (expect 0x77)
    emit8(rom, pc, 0x26); emit8(rom, pc, 0xA0); emit16(rom, pc, 0x01FF); // mov al, es:[01FFh]
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00); // mov ah, 0
    mov_dx_imm(rom, pc, 0x0376);
    out_dx_ax(rom, pc); // Expect 0x0077

    // Floppy motor: still on after the read. Then for three Head Unload Times, READ ID and time how long
    // the motor-on status lasts (port 0x035E marks start and end)
    report_st3(0);
    report_st3(1); // No disk in drive 1, but both drives share the motor line
    for (uint8_t hut : {1, 15, 0}) {
        fdc_send(rom, pc, 0x03); fdc_send(rom, pc, 0xE0 | hut); fdc_send(rom, pc, 0x8C);
        fdc_send(rom, pc, 0x4A); fdc_send(rom, pc, 0x00);
        fdc_recv(rom, pc);
        mov_dx_imm(rom, pc, 0x035E); out_dx_al(rom, pc);
        for (int i = 0; i < 6; i++) fdc_recv(rom, pc);
        size_t motor_poll = pc;
        fdc_send(rom, pc, 0x04); fdc_send(rom, pc, 0x00);
        fdc_recv(rom, pc);
        emit8(rom, pc, 0xA8); emit8(rom, pc, 0x08);           // test al, 0x08
        emit8(rom, pc, 0x75); emit8(rom, pc, static_cast<uint8_t>(motor_poll - (pc + 1))); // jnz motor_poll
        mov_dx_imm(rom, pc, 0x035E); out_dx_al(rom, pc);
    }

    // Motor one-shot during an FDC reset (port 0x0000 bit 5 = 0): READ ID, hold reset past 3 s, check status
    fdc_send(rom, pc, 0x4A); fdc_send(rom, pc, 0x00);
    for (int i = 0; i < 7; i++) fdc_recv(rom, pc);
    mov_ax_imm(rom, pc, 0x0000); mov_mem_ax(rom, pc, 0x0512);
    mov_ax_imm(rom, pc, 0x000D); out_imm_al(rom, pc, 0x00);   // FDCRESET* low
    mov_cx_imm(rom, pc, 20000);
    emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE);               // loop $
    mov_ax_imm(rom, pc, 0x002D); out_imm_al(rom, pc, 0x00);
    size_t wait_reset_irq = pc;                               // Answer the FDC's four reset interrupts
    mov_ax_mem(rom, pc, 0x0512);
    emit8(rom, pc, 0x85); emit8(rom, pc, 0xC0);               // test ax, ax
    emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(wait_reset_irq - (pc + 1))); // jz wait_reset_irq
    for (int i = 0; i < 4; i++) {
        fdc_send(rom, pc, 0x08);
        fdc_recv(rom, pc); fdc_recv(rom, pc);
    }
    report_st3(0);

    // Printer port. Port reads go to port 0x0356
    auto report_in = [&](uint8_t port) {
        in_al_imm(rom, pc, port);
        mov_dx_imm(rom, pc, 0x0356); out_dx_al(rom, pc);
    };
    auto wait_printer = [&]() { // Until not BUSY
        size_t poll = pc;
        in_al_imm(rom, pc, 0x52);
        emit8(rom, pc, 0xA8); emit8(rom, pc, 0x80);           // test al, 0x80
        emit8(rom, pc, 0x75); emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1))); // jnz poll
    };
    mov_ax_imm(rom, pc, 0x1F00); mov_mem_ax(rom, pc, 0x012C); // IVT[0x4B]
    mov_ax_imm(rom, pc, 0xFE00); mov_mem_ax(rom, pc, 0x012E);
    mov_ax_imm(rom, pc, 0x0000); mov_mem_ax(rom, pc, 0x0516);
    mov_ax_imm(rom, pc, 0x1F60); mov_mem_ax(rom, pc, 0x0518);
    mov_ax_imm(rom, pc, 0x00F6); out_imm_al(rom, pc, 0x72);   // Unmask PIC1 IR0 and IR3
    mov_ax_imm(rom, pc, 0x00AA); out_imm_al(rom, pc, 0x56);   // Mode 1 output, as DOS programs it
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x54);   // Data buffer outwards, printer status on Port B
    report_in(0x54);                                          // OBF* high, INTE off
    report_in(0x52);                                          // Printer ready
    mov_ax_imm(rom, pc, 0x000D); out_imm_al(rom, pc, 0x56);   // INTE on: the interrupt chain prints the string
    mov_cx_imm(rom, pc, 6000);
    emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE);               // loop $
    mov_ax_mem(rom, pc, 0x0516);
    mov_dx_imm(rom, pc, 0x0356); out_dx_ax(rom, pc);          // Interrupts: one per byte and one at the end
    mov_ax_imm(rom, pc, 0x0050); out_imm_al(rom, pc, 0x50);   // 'P', polled
    report_in(0x54);                                          // OBF* low
    report_in(0x52);                                          // BUSY
    wait_printer();
    report_in(0x54);                                          // OBF* high again
    mov_ax_imm(rom, pc, 0x0082); out_imm_al(rom, pc, 0x56);   // Mode 0: PC7 falls with the buffer inwards
    wait_printer();
    mov_ax_imm(rom, pc, 0x0081); out_imm_al(rom, pc, 0x54);
    mov_ax_imm(rom, pc, 0x0051); out_imm_al(rom, pc, 0x50);   // 'Q'
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x54);   // Software strobe
    wait_printer();

    // Test 21: printer output file. Port 0x034C mounts bench file n (3 sectors), port 0x034E reports Port B
    auto lpr_file = [&](uint8_t n) {
        mov_dx_imm(rom, pc, 0x034C); mov_ax_imm(rom, pc, n); out_dx_al(rom, pc);
    };
    auto lpr_status = [&]() {
        in_al_imm(rom, pc, 0x52);
        mov_dx_imm(rom, pc, 0x034E); out_dx_al(rom, pc);
    };
    auto lpr_print = [&](uint8_t c, uint16_t count) { // Polls BUSY after every byte but the last
        mov_cx_imm(rom, pc, count);
        size_t next = pc;
        in_al_imm(rom, pc, 0x52);
        emit8(rom, pc, 0xA8); emit8(rom, pc, 0x80);
        emit8(rom, pc, 0x75); emit8(rom, pc, static_cast<uint8_t>(next - (pc + 1)));
        emit8(rom, pc, 0xB0); emit8(rom, pc, c);
        out_imm_al(rom, pc, 0x50);
        emit8(rom, pc, 0xE2); emit8(rom, pc, static_cast<uint8_t>(next - (pc + 1)));
    };
    auto lpr_pause = [&]() { // Longer than the shortened idle time
        mov_cx_imm(rom, pc, 3000);
        emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE);
    };
    mov_ax_imm(rom, pc, 0x00AA); out_imm_al(rom, pc, 0x56); // Mode 1 output
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x54);
    lpr_file(1);                                       // First sector in use
    lpr_status();                                      // Busy while the file is searched
    lpr_print('A', 3);
    lpr_pause();                                       // Idle save
    lpr_print('B', 509);                               // Fills the second sector
    lpr_print('C', 512);                               // Fills the third and last sector
    lpr_pause(); lpr_pause();
    lpr_status();                                      // Paper out
    mov_ax_imm(rom, pc, 'D'); out_imm_al(rom, pc, 0x50); // Waits for a new file
    lpr_pause();
    lpr_file(2);                                       // Empty file
    lpr_print('E', 1);
    lpr_pause(); lpr_pause();
    lpr_status();                                      // Ready again
    lpr_file(3);                                       // Read-only file
    lpr_pause();
    lpr_status();                                      // Paper out
    lpr_file(0);                                       // Eject
    lpr_pause();
    lpr_status();                                      // Ready, no file

    mov_ax_imm(rom, pc, 0x0002); out_imm_al(rom, pc, 0x54);   // Back to the keyboard
    mov_ax_imm(rom, pc, 0x00FE); out_imm_al(rom, pc, 0x72);

    // Bus timeout: six accesses, each reported as start (0x0368), data (0x036A), IRQ count (0x036C)
    mov_ax_imm(rom, pc, 0x1EC0); mov_mem_ax(rom, pc, 0x01DC); // IVT[0x77]
    mov_ax_imm(rom, pc, 0xFE00); mov_mem_ax(rom, pc, 0x01DE);
    mov_ax_imm(rom, pc, 0x0000); mov_mem_ax(rom, pc, 0x0514);
    mov_ax_imm(rom, pc, 0x00ED); out_imm_al(rom, pc, 0x62);   // Unmask PIC0 IR1 and IR4
    auto timeout_probe = [&](bool io, bool wr, uint16_t where) { // where = port, or segment (offset 0)
        mov_ax_imm(rom, pc, where);
        if (!io) mov_es_ax(rom, pc);
        mov_dx_imm(rom, pc, 0x0368); out_dx_ax(rom, pc);
        mov_ax_imm(rom, pc, 0x5AA5);
        if (io) {
            mov_dx_imm(rom, pc, where);
            emit8(rom, pc, wr ? 0xEF : 0xED);                 // out dx, ax / in ax, dx
        } else {
            emit8(rom, pc, 0x26); emit8(rom, pc, wr ? 0xA3 : 0xA1); emit16(rom, pc, 0x0000); // mov es:[0], ax / ax, es:[0]
        }
        mov_dx_imm(rom, pc, 0x036A); out_dx_ax(rom, pc);
        mov_cx_imm(rom, pc, 40);
        emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE);           // loop $ (let the interrupt in)
        mov_ax_mem(rom, pc, 0x0514);
        mov_dx_imm(rom, pc, 0x036C); out_dx_ax(rom, pc);
    };
    timeout_probe(false, false, 0x3000); // Memory above the 128 KB fitted: read
    timeout_probe(false, true,  0x3000); // ...and write
    timeout_probe(true,  false, 0x0400); // Port beyond the chip selects: read
    timeout_probe(true,  true,  0x0400); // ...and write
    timeout_probe(true,  false, 0x0340); // Empty port inside PCS6*: no timeout
    timeout_probe(false, true,  0x1D00); // Fitted RAM: no timeout

    // Boot ROM display-page table: port 0x0358 sets the bench's RAM size, port 0x035A reports ROM words
    static const uint8_t page_table[20] = {0x03, 0x0C, 0x3F, 0xF8, 0xC3, 0x10, 0xC7, 0x10, 0xCB, 0x10,
                                           0xCF, 0x10, 0xD3, 0x10, 0xD7, 0x10, 0x00, 0x00, 0x00, 0x00};
    std::copy(page_table, page_table + 20, rom.begin() + 0x1F9A);
    for (uint16_t sel : {5, 6, 0}) {
        mov_ax_imm(rom, pc, sel);
        mov_dx_imm(rom, pc, 0x0358); out_dx_ax(rom, pc);
        if (sel == 0) break; // Back to the 128 KB the other tests use
        for (uint16_t a : {0x1F9A, 0x1FA8, 0x1FAA, 0x1FAC}) {
            emit8(rom, pc, 0x2E); emit8(rom, pc, 0xA1); emit16(rom, pc, a); // mov ax, cs:[a]
            mov_dx_imm(rom, pc, 0x035A); out_dx_ax(rom, pc);
        }
    }
    report_checkpoint(rom, pc, 0x000B);

    // Test 11: CRT9007 R16h reset, R15h start, R18h/R19h cursor readback, 0x0174 status, text glyph scanout
    // Disable Hi-Res board (0x01A0 = 0x00)
    mov_dx_imm(rom, pc, 0x01A0); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
    // Reset CRT9007 (R16h = 0x012C)
    mov_dx_imm(rom, pc, 0x012C); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
    // Program VRAM base = 3 (0x18000) via 0x0101 = 0xC3
    mov_dx_imm(rom, pc, 0x0101); mov_ax_imm(rom, pc, 0x00C3); out_dx_al(rom, pc);
    // Program R0Ch = 0x00, R0Dh = 0x36 (table_start = 0x3600 -> 0x18000 + 0x6C00 = 0x1EC00)
    mov_dx_imm(rom, pc, 0x0118); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x011A); mov_ax_imm(rom, pc, 0x0036); out_dx_al(rom, pc);
    // Program cursor row R18h (0x0130) = 0x05, col R19h (0x0132) = 0x12
    mov_dx_imm(rom, pc, 0x0130); mov_ax_imm(rom, pc, 0x0005); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x0132); mov_ax_imm(rom, pc, 0x0012); out_dx_al(rom, pc);
    // Start CRT9007 (R15h = 0x012A)
    mov_dx_imm(rom, pc, 0x012A); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
    // Fill char RAM 0xF800:0000..001E (char 0x00) with solid 0xFF (16 rows, low bytes)
    mov_ax_imm(rom, pc, 0xF800);
    mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 16);
    emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF); // xor di, di
    size_t fill_chr = pc;
    emit8(rom, pc, 0xB0); emit8(rom, pc, 0xFF); // mov al, 0xFF
    emit8(rom, pc, 0x26); emit8(rom, pc, 0x88); emit8(rom, pc, 0x05); // mov es:[di], al
    emit8(rom, pc, 0x83); emit8(rom, pc, 0xC7); emit8(rom, pc, 0x02); // add di, 2
    emit8(rom, pc, 0xE2); emit8(rom, pc, static_cast<uint8_t>(fill_chr - (pc + 1))); // loop fill_chr
    // Set palette[5] (0x018A) = 0x0F (white)
    mov_dx_imm(rom, pc, 0x018A); mov_ax_imm(rom, pc, 0x000F); out_dx_al(rom, pc);
    // Write char 0x00 attr 0x00 to VRAM 0x1EC0:0000..009E
    mov_ax_imm(rom, pc, 0x1EC0);
    mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 80);
    emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF); // xor di, di
    mov_ax_imm(rom, pc, 0x0000);
    emit8(rom, pc, 0xF3); emit8(rom, pc, 0xAB); // rep stosw
    // Read back cursor row (0x0170) -> BL, col (0x0172) -> BH
    mov_dx_imm(rom, pc, 0x0170); in_al_dx(rom, pc); emit8(rom, pc, 0x88); emit8(rom, pc, 0xC3);
    mov_dx_imm(rom, pc, 0x0172); in_al_dx(rom, pc); emit8(rom, pc, 0x88); emit8(rom, pc, 0xC7);
    emit8(rom, pc, 0x89); emit8(rom, pc, 0xD8); // mov ax, bx
    report_ax(rom, pc); // Expect 0x1205 (col=0x12, row=0x05)
    report_checkpoint(rom, pc, 0x000C);

    // Test 12: Hi-Res graphics on/off (0x01A0 D4). With D5=1, D4=0 the planes (still holding the white
    // word from Test 4) must not be displayed; every pixel shows palette entry 08h (port 0x0190/0x0180).
    auto wait_vretrace = [&](bool level) { emit_wait_vretrace(rom, pc, level); };
    wait_vretrace(true); wait_vretrace(false); wait_vretrace(true); // Text frame scanned out for Test 11
    mov_dx_imm(rom, pc, 0x0190); mov_ax_imm(rom, pc, 0x000C); out_dx_al(rom, pc); // Bright red
    mov_dx_imm(rom, pc, 0x01A0); mov_ax_imm(rom, pc, 0x0020); out_dx_al(rom, pc);
    report_checkpoint(rom, pc, 0x000D);
    wait_vretrace(false); wait_vretrace(true); // One full frame with graphics off

    // Test 13: IRGB color 8 is black. Still in vertical retrace with graphics off, so palette 08h fills the frame.
    mov_dx_imm(rom, pc, 0x0190); mov_ax_imm(rom, pc, 0x0008); out_dx_al(rom, pc);
    report_checkpoint(rom, pc, 0x000E);
    wait_vretrace(false); wait_vretrace(true);
    report_checkpoint(rom, pc, 0x000F);

    // Test 14: CRT9021 attributes. Row 0 holds char 0x01 (a vertical bar, 0x10 on every scan line) with
    // different attributes; the cell under the cursor cycles through the four cursor styles, one per frame.
    mov_dx_imm(rom, pc, 0x01A0); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc); // Text mode
    mov_dx_imm(rom, pc, 0x0188); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc); // palette[4] black
    mov_dx_imm(rom, pc, 0x0130); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc); // Cursor row 0
    mov_dx_imm(rom, pc, 0x0132); mov_ax_imm(rom, pc, 0x0006); out_dx_al(rom, pc); // Cursor col 6
    mov_ax_imm(rom, pc, 0xF800); mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 16);
    emit8(rom, pc, 0xBF); emit16(rom, pc, 0x0020);  // mov di, 0x0020 (char 0x01)
    mov_ax_imm(rom, pc, 0x0010);
    emit8(rom, pc, 0xF3); emit8(rom, pc, 0xAB);     // rep stosw
    mov_ax_imm(rom, pc, 0x1EC0); mov_es_ax(rom, pc);
    emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF);     // xor di, di
    // Normal, underline, reverse underline, blank underline, blink, blink underline, cursor cell
    for (uint8_t attr : {0x0B, 0x1B, 0x9B, 0x1F, 0x2B, 0x3B, 0x28}) {
        mov_ax_imm(rom, pc, static_cast<uint16_t>((attr << 8) | 0x01));
        emit8(rom, pc, 0xAB);                       // stosw
    }
    report_checkpoint(rom, pc, 0x0010);
    mov_cx_imm(rom, pc, 0);
    size_t style_loop = pc;
    emit8(rom, pc, 0x88); emit8(rom, pc, 0xC8);     // mov al, cl
    emit8(rom, pc, 0x24); emit8(rom, pc, 0x03);     // and al, 3 (BKC:BLC)
    emit8(rom, pc, 0x0C); emit8(rom, pc, 0x28);     // or al, 0x28 (normal character, blink)
    emit8(rom, pc, 0x26); emit8(rom, pc, 0xA2); emit16(rom, pc, 0x000D); // mov es:[0x000D], al
    wait_vretrace(false); wait_vretrace(true);
    emit8(rom, pc, 0x41);                           // inc cx
    emit8(rom, pc, 0x83); emit8(rom, pc, 0xF9); emit8(rom, pc, 32); // cmp cx, 32
    emit8(rom, pc, 0x72); emit8(rom, pc, static_cast<uint8_t>(style_loop - (pc + 1))); // jb style_loop
    report_checkpoint(rom, pc, 0x0011);

    // Test 16: CRT9021 graphics modes. Chars 0x02-0x09 hold 0x01, 0x02 ... 0x80 on every scan line.
    mov_dx_imm(rom, pc, 0x0130); mov_ax_imm(rom, pc, 0x0005); out_dx_al(rom, pc); // Cursor out of row 0
    mov_ax_imm(rom, pc, 0xF800); mov_es_ax(rom, pc);
    emit8(rom, pc, 0xBF); emit16(rom, pc, 0x0040);  // mov di, 0x0040 (char 0x02)
    for (int bit = 0; bit < 8; bit++) {
        mov_cx_imm(rom, pc, 16);
        mov_ax_imm(rom, pc, static_cast<uint16_t>(1 << bit));
        emit8(rom, pc, 0xF3); emit8(rom, pc, 0xAB); // rep stosw
    }
    mov_ax_imm(rom, pc, 0x1EC0); mov_es_ax(rom, pc);
    emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF);     // xor di, di
    for (uint16_t cell : shape_cells()) {
        mov_ax_imm(rom, pc, cell);
        emit8(rom, pc, 0xAB);                       // stosw
    }
    wait_vretrace(false); wait_vretrace(true);
    report_checkpoint(rom, pc, 0x0012);             // One frame with 8 dots per character
    wait_vretrace(false); wait_vretrace(true);
    mov_dx_imm(rom, pc, 0x0101); mov_ax_imm(rom, pc, 0x0083); out_dx_al(rom, pc); // CLKCNT = 0
    report_checkpoint(rom, pc, 0x0013);             // One frame with 10 dots per character
    wait_vretrace(false); wait_vretrace(true);

    // Test 22: fill the screen with each IRGB color in turn, by turning graphics off and changing
    // palette entry 08h, all within one frame. The testbench switches monitors meanwhile.
    mov_dx_imm(rom, pc, 0x01A0); mov_ax_imm(rom, pc, 0x0020); out_dx_al(rom, pc);
    wait_vretrace(false);
    report_checkpoint(rom, pc, 0x0014);
    mov_bx_imm(rom, pc, 0);
    size_t color_loop = pc;
    emit8(rom, pc, 0x89); emit8(rom, pc, 0xD8);     // mov ax, bx
    mov_dx_imm(rom, pc, 0x0190); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x036E); out_dx_ax(rom, pc);
    mov_cx_imm(rom, pc, MONITOR_HOLD);
    emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE);     // loop $
    emit8(rom, pc, 0x43);                           // inc bx
    emit8(rom, pc, 0x83); emit8(rom, pc, 0xFB); emit8(rom, pc, 16); // cmp bx, 16
    emit8(rom, pc, 0x72); emit8(rom, pc, static_cast<uint8_t>(color_loop - (pc + 1))); // jb color_loop
    report_checkpoint(rom, pc, 0x0015); // ALL DONE!
    hlt(rom, pc);
    hlt(rom, pc);

    if (pc > 0x1E00) { // The interrupt handlers start here
        fprintf(stderr, "Test ROM too large: code ends at 0x%04zX\n", pc);
        exit(1);
    }

    // --- Reset vector at 0x1FF0 (physical 0xFFFF0): JMP FAR 0xFE00:0x0000 ---
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA);
    emit16(rom, rv, 0x0000);
    emit16(rom, rv, 0xFE00);

    return rom;
}

// Test 23: a second, short ROM, run without and then with the Hi-Res graphics board. It reports the board
// status (0x0372), the time and data of a read at E0000h (0x0368, 0x036A), then shows three frames,
// each starting with a checkpoint: Hi-Res mode selected, text mode, and VIDOUTS = 0. With the board, also
// graphics and graphics off with VIDOUTS = 0. Planes 0-2 hold 8 dots each of 101b and 110b in turn.
static std::vector<uint8_t> build_board_bios(bool board) {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8 = [&](uint16_t port, uint8_t v) {
        mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc);
    };
    auto next_frame = [&]() { emit_wait_vretrace(rom, pc, false); emit_wait_vretrace(rom, pc, true); };
    cli(rom, pc);
    emit8(rom, pc, 0xFC);                           // cld
    mov_dx_imm(rom, pc, 0x0180); in_al_dx(rom, pc);
    emit8(rom, pc, 0xB4); emit8(rom, pc, 0x00);     // mov ah, 0
    mov_dx_imm(rom, pc, 0x0372); out_dx_ax(rom, pc);
    mov_ax_imm(rom, pc, 0xE000); mov_es_ax(rom, pc);
    out8(0x01A0, 0x01);                             // Plane 0
    mov_ax_imm(rom, pc, 0xA55A);
    emit8(rom, pc, 0x26); mov_mem_ax(rom, pc, 0x0000); // mov es:[0], ax
    mov_dx_imm(rom, pc, 0x0368); out_dx_ax(rom, pc);
    emit8(rom, pc, 0x26); mov_ax_mem(rom, pc, 0x0000); // mov ax, es:[0]
    mov_dx_imm(rom, pc, 0x036A); out_dx_ax(rom, pc);
    // Text page at 18000h + 6C00h, as in Test 11, with a palette that no monochrome screen would match
    out8(0x012C, 0x00); out8(0x0101, 0xC3); out8(0x0118, 0x00); out8(0x011A, 0x36);
    out8(0x0130, 0x05); out8(0x0132, 0x12); out8(0x012A, 0x00);
    out8(0x0188, 0x01); out8(0x018A, 0x0C); out8(0x018C, 0x02); out8(0x018E, 0x0E);
    mov_ax_imm(rom, pc, 0xF800); mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 16);
    emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF);     // xor di, di
    mov_ax_imm(rom, pc, 0x00FF);
    emit8(rom, pc, 0xF3); emit8(rom, pc, 0xAB);     // rep stosw (char 0x00 solid)
    mov_ax_imm(rom, pc, 0x1EC0); mov_es_ax(rom, pc);
    emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF);     // xor di, di
    for (uint8_t attr : {0x08, 0x48, 0x88, 0xC8}) { // Half, full, and both in reverse video
        mov_ax_imm(rom, pc, static_cast<uint16_t>(attr << 8));
        emit8(rom, pc, 0xAB);                       // stosw
    }
    if (board) {                                    // Without it, each write would time out
        const uint16_t words[3] = {0x00FF, 0xFF00, 0xFFFF};
        mov_ax_imm(rom, pc, 0xE000); mov_es_ax(rom, pc);
        for (int plane = 0; plane < 3; plane++) {
            out8(0x01A0, static_cast<uint8_t>(1 << plane));
            mov_ax_imm(rom, pc, words[plane]);
            mov_cx_imm(rom, pc, 640);               // 16 lines
            emit8(rom, pc, 0x31); emit8(rom, pc, 0xFF); // xor di, di
            emit8(rom, pc, 0xF3); emit8(rom, pc, 0xAB); // rep stosw
        }
    }
    out8(0x0180, 0x01);                             // Shown on the CM-1 with graphics off
    out8(0x01A0, 0x30);
    next_frame();
    report_checkpoint(rom, pc, 1); next_frame();
    out8(0x01A0, 0x00);
    report_checkpoint(rom, pc, 2); next_frame();
    out8(0x0101, 0x43);
    report_checkpoint(rom, pc, 3); next_frame();
    out8(0x01A0, 0x30);
    report_checkpoint(rom, pc, 4); next_frame();
    out8(0x01A0, 0x20);
    report_checkpoint(rom, pc, 5); next_frame();
    report_checkpoint(rom, pc, 6);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 24: reports ST3 for both floppy drives (0x035C), then starts a read of drive B: C 0, H 0, R 15,
// a sector that only exists if the drive still knows it holds a 1.2 MB disk.
static std::vector<uint8_t> build_floppy_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    cli(rom, pc);
    mov_ax_imm(rom, pc, 0x0020); out_imm_al(rom, pc, 0x00); // FDCRESET* high
    for (uint8_t drive = 0; drive < 2; drive++) {
        fdc_send(rom, pc, 0x04);
        fdc_send(rom, pc, drive);
        fdc_recv(rom, pc);
        mov_dx_imm(rom, pc, 0x035C); out_dx_al(rom, pc);
    }
    for (uint8_t v : {0x46, 0x01, 0x00, 0x00, 0x0F, 0x02, 0x0F, 0x1B, 0xFF}) fdc_send(rom, pc, v);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 24b: drive A holds a disk and drive B is empty. Reports each result byte to 0x035C: RECALIBRATE and SEEK
// on both drives, then READ ID, READ, WRITE and FORMAT on the empty one, then the next two disk changes.
static std::vector<uint8_t> build_empty_drive_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto report = [&]() { fdc_recv(rom, pc); mov_dx_imm(rom, pc, 0x035C); out_dx_al(rom, pc); };
    auto pause  = [&]() { mov_cx_imm(rom, pc, 3000); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE); }; // loop $
    cli(rom, pc);
    mov_ax_imm(rom, pc, 0x0020); out_imm_al(rom, pc, 0x00); // FDCRESET* high
    pause();
    for (int i = 0; i < 4; i++) { fdc_send(rom, pc, 0x08); fdc_recv(rom, pc); fdc_recv(rom, pc); } // Reset interrupts
    for (const std::vector<uint8_t>& cmd : std::vector<std::vector<uint8_t>>{{0x07, 0x00}, {0x07, 0x01},
                                                                            {0x0F, 0x00, 0x05}, {0x0F, 0x01, 0x05}}) {
        for (uint8_t v : cmd) fdc_send(rom, pc, v);
        pause();
        fdc_send(rom, pc, 0x08);
        report(); report();
    }
    for (const std::vector<uint8_t>& cmd : std::vector<std::vector<uint8_t>>{
             {0x4A, 0x01}, {0x46, 0x01, 0x00, 0x00, 0x01, 0x02, 0x09, 0x1B, 0xFF},
             {0x45, 0x01, 0x00, 0x00, 0x01, 0x02, 0x09, 0x1B, 0xFF}, {0x4D, 0x01, 0x02, 0x09, 0x1B, 0xF6}}) {
        for (uint8_t v : cmd) fdc_send(rom, pc, v);
        report(); report();
        for (int i = 0; i < 5; i++) fdc_recv(rom, pc);
    }
    for (int i = 0; i < 2; i++) {
        size_t poll = pc;
        fdc_send(rom, pc, 0x08);
        fdc_recv(rom, pc);
        emit8(rom, pc, 0x3C); emit8(rom, pc, 0x80);         // cmp al, 0x80 (no interrupt)
        emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1))); // je poll
        mov_dx_imm(rom, pc, 0x035C); out_dx_al(rom, pc);
        fdc_recv(rom, pc);
    }
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 27: floppy FORMAT TRACK and WRITE DATA by DMA on drive B. Port 0x0352 has the bench change
// the disk: 1 = write-protected 720 KB, 2 = 360 KB (40 tracks, so the 80-track drive steps twice per track). Each command reports its 7 result bytes to 0x0354.
struct FlopCase {
    const char* name;
    uint8_t seek;                                   // Physical cylinder
    std::vector<uint8_t> cmd;
    std::vector<uint8_t> ids;                       // FORMAT: sector numbers in physical order. Empty = WRITE
    uint8_t id_c, id_h;
    uint16_t bytes;                                 // WRITE: length, ended by terminal count
    std::vector<uint8_t> want;                      // ST0, ST1, ST2 (READ ID: also C, H, R, N)
    std::vector<int> lbas;                          // Sectors that must be written, in order
    uint8_t disk = 0;                               // Disk to mount first (port 0x0352), 0 = keep
};
static const std::vector<FlopCase>& flop_cases() {
    static const std::vector<FlopCase> cases = {
        {"Floppy format, interleaved track", 5, {0x4D, 0x05, 0x02, 0x09, 0x54, 0xF6}, {1, 6, 2, 7, 3, 8, 4, 9, 5}, 5, 1, 0,
         {0x05, 0x00, 0x00}, {99, 104, 100, 105, 101, 106, 102, 107, 103}},
        {"Floppy format, sector 10 of 9",    5, {0x4D, 0x01, 0x02, 0x0A, 0x54, 0xF6}, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10}, 5, 0, 0,
         {0x01, 0x00, 0x00}, {90, 91, 92, 93, 94, 95, 96, 97, 98}},
        {"Floppy format past the last track", 80, {0x4D, 0x01, 0x02, 0x09, 0x54, 0xF6}, {1, 2, 3, 4, 5, 6, 7, 8, 9}, 80, 0, 0,
         {0x01, 0x00, 0x00}, {}},
        {"READ ID, 720 KB, cylinder 2",      2, {0x4A, 0x01}, {}, 0, 0, 0, {0x01, 0x00, 0x00, 0x02, 0x00, 0x01, 0x02}, {}},
        {"Floppy write, 1 sector",           0, {0x45, 0x01, 0x00, 0x00, 0x01, 0x02, 0x09, 0x1B, 0xFF}, {}, 0, 0, 512,
         {0x01, 0x00, 0x00}, {0}},
        {"Floppy write, both sides",         79, {0xC5, 0x01, 0x4F, 0x00, 0x08, 0x02, 0x09, 0x1B, 0xFF}, {}, 0, 0, 2048,
         {0x01, 0x00, 0x00}, {1429, 1430, 1431, 1432}},
        {"Floppy write, disk protected",     0, {0x45, 0x01, 0x00, 0x00, 0x01, 0x02, 0x09, 0x1B, 0xFF}, {}, 0, 0, 0,
         {0x41, 0x02, 0x00}, {}, 1},
        {"Floppy format, disk protected",    0, {0x4D, 0x01, 0x02, 0x09, 0x54, 0xF6}, {}, 0, 0, 0,
         {0x41, 0x02, 0x00}, {}},
        {"Floppy format, 360 KB disk",       10, {0x4D, 0x05, 0x02, 0x09, 0x54, 0xF6}, {1, 2, 3, 4, 5, 6, 7, 8, 9}, 5, 1, 0,
         {0x05, 0x00, 0x00}, {99, 100, 101, 102, 103, 104, 105, 106, 107}, 2},
        {"Floppy format, 360 KB, track 40",  80, {0x4D, 0x01, 0x02, 0x09, 0x54, 0xF6}, {1, 2, 3, 4, 5, 6, 7, 8, 9}, 40, 0, 0,
         {0x01, 0x00, 0x00}, {}},
        {"Floppy write, 360 KB disk",        78, {0xC5, 0x01, 0x27, 0x00, 0x08, 0x02, 0x09, 0x1B, 0xFF}, {}, 0, 0, 2048,
         {0x01, 0x00, 0x00}, {709, 710, 711, 712}},
        {"READ ID, 360 KB, cylinder 2",      2, {0x4A, 0x01}, {}, 0, 0, 0, {0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x02}, {}},
        {"READ ID, 360 KB, cylinder 78",     78, {0x4A, 0x01}, {}, 0, 0, 0, {0x01, 0x00, 0x00, 0x27, 0x00, 0x01, 0x02}, {}},
        {"READ ID, 360 KB, cylinder 80",     80, {0x4A, 0x01}, {}, 0, 0, 0, {0x41, 0x05, 0x00}, {}},
    };
    return cases;
}

static uint8_t flop_data(int i) { const int v = (i * 29) & 0xFFFF; return static_cast<uint8_t>(v + (v >> 8)); }

static std::vector<uint8_t> build_flop_wr_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t b : v) emit8(rom, pc, b); };
    auto out16 = [&](uint16_t port, uint16_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_ax(rom, pc); };
    auto pause = [&]() { mov_cx_imm(rom, pc, 3000); bytes({0xE2, 0xFE}); }; // loop $
    cli(rom, pc);
    mov_ax_imm(rom, pc, 0x0020); out_imm_al(rom, pc, 0x00); // FDCRESET* high
    pause();
    for (int i = 0; i < 4; i++) { fdc_send(rom, pc, 0x08); fdc_recv(rom, pc); fdc_recv(rom, pc); }
    for (uint8_t v : {0x03, 0xE0, 0x8C}) fdc_send(rom, pc, v);
    mov_ax_imm(rom, pc, 0x1000); mov_es_ax(rom, pc); mov_ds_ax(rom, pc);
    bytes({0x31, 0xFF}); mov_cx_imm(rom, pc, 2048);         // xor di, di
    const size_t fill = pc;
    bytes({0x8B, 0xC7, 0x6B, 0xC0, 0x1D, 0x02, 0xC4, 0xAA}); // mov ax, di; imul ax, 29; add al, ah; stosb
    bytes({0xE2, static_cast<uint8_t>(fill - (pc + 2))});   // loop fill
    mov_ax_imm(rom, pc, 0x0001); out_imm_al(rom, pc, 0x02); // DMA mux: channel 0 to DRQ0
    for (const FlopCase& c : flop_cases()) {
        if (c.disk) out16(0x0352, c.disk);
        for (uint8_t v : {uint8_t(0x0F), uint8_t(0x01), c.seek}) fdc_send(rom, pc, v);
        pause();
        fdc_send(rom, pc, 0x08); fdc_recv(rom, pc); fdc_recv(rom, pc);
        for (size_t i = 0; i < c.ids.size(); i++) {
            mov_ax_imm(rom, pc, c.id_h << 8 | c.id_c); mov_mem_ax(rom, pc, 0x0800 + i * 4);
            mov_ax_imm(rom, pc, 0x0200 | c.ids[i]);    mov_mem_ax(rom, pc, 0x0802 + i * 4);
        }
        const uint16_t len = c.ids.empty() ? c.bytes : static_cast<uint16_t>(c.ids.size() * 4);
        out16(0xFFC0, c.ids.empty() ? 0x0000 : 0x0800); out16(0xFFC2, 0x0001);
        out16(0xFFC4, 0x0080); out16(0xFFC6, 0x0000);
        out16(0xFFC8, len);
        out16(0xFFCA, len ? 0x16A6 : 0x0004);               // Memory to port, bytes, stop at terminal count
        for (uint8_t v : c.cmd) fdc_send(rom, pc, v);
        if (c.bytes) {                                      // Wait for the DMA to end, then strobe FLDTC*
            const size_t poll = pc;
            mov_dx_imm(rom, pc, 0xFFC8);
            bytes({0xED, 0x85, 0xC0});                      // in ax, dx; test ax, ax
            bytes({0x75, static_cast<uint8_t>(poll - (pc + 2))}); // jnz poll
            in_al_imm(rom, pc, 0x04);
        }
        for (int i = 0; i < 7; i++) { fdc_recv(rom, pc); mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc); }
    }
    report_checkpoint(rom, pc, 1);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 26: WD1010 DMA (channel 3 of the DMA mux, to 80186 DMA channel 1) and multi-sector transfers on drive 0.
// Read commands with bit 3 set interrupt after the last byte has been transferred, not when it is ready.
struct HdcCase {
    const char* name;
    uint8_t  cmd;
    uint16_t cyl;
    uint8_t  head, sec, cnt;
    uint16_t tc;                                    // Bytes the DMA channel may move
    uint8_t  sts, err, end_cnt, end_sec;            // Expected registers; head and cylinder never change
    uint16_t end_tc;
};
static const HdcCase HDC_CASES[] = {
    {"HDC DMA read, 4 sectors",          0x2C, 2, 1, 3,  4, 2048,   0x50, 0x00, 0x00, 7,  0},
    {"HDC DMA write, 4 sectors",         0x34, 3, 2, 5,  4, 2048,   0x50, 0x00, 0x00, 9,  0},
    {"HDC DMA read, count ends first",   0x2C, 0, 0, 1,  3, 2048,   0x50, 0x00, 0x00, 4,  512},
    {"HDC DMA read past end of track",   0x2C, 5, 0, 16, 4, 4096,   0x51, 0x10, 0x02, 18, 3072},
    {"HDC DMA write past end of track",  0x34, 6, 3, 16, 3, 4096,   0x51, 0x10, 0x01, 18, 2560},
    {"HDC count 0 is 256 sectors",       0x2C, 7, 1, 1,  0, 0xFFFF, 0x51, 0x10, 0xEF, 18, 0xFFFF - 17 * 512},
    {"HDC DMA read, 1 sector",           0x28, 8, 0, 2,  1, 512,    0x50, 0x00, 0x00, 2,  0},
    {"HDC read of sector 18",            0x2C, 0, 0, 18, 1, 512,    0x51, 0x10, 0x01, 18, 512},
    {"HDC write of sector 18",           0x34, 0, 0, 18, 1, 512,    0x51, 0x10, 0x01, 18, 0},
};
constexpr int HDC_CASE_COUNT = sizeof(HDC_CASES) / sizeof(HDC_CASES[0]);

static std::vector<uint8_t> build_hdc_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8  = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    auto out16 = [&](uint16_t port, uint16_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_ax(rom, pc); };
    auto report = [&](uint16_t port) {
        mov_dx_imm(rom, pc, port); in_al_dx(rom, pc);
        mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
    };
    auto pause = [&]() { mov_cx_imm(rom, pc, 3000); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE); }; // loop $
    auto regs = [&](uint8_t cmd, uint16_t cyl, uint8_t head, uint8_t sec, uint8_t cnt) {
        out8(0x0274, cnt); out8(0x0276, sec); out8(0x0278, cyl & 0xFF); out8(0x027A, cyl >> 8);
        out8(0x027C, 0x20 | head); out8(0x027E, cmd);
    };
    cli(rom, pc);
    out8(0x0060, 0x1B); out8(0x0062, 0x40); out8(0x0062, 0x01); out8(0x0062, 0xFF); // PIC0 level mode: IRR follows INTRQ
    out8(0x0002, 0x88);                             // DMA mux: channel 3 to DRQ1
    for (const HdcCase& c : HDC_CASES) {
        const bool wr = (c.cmd & 0xF0) == 0x30;
        out8(0x026C, 0);
        out16(wr ? 0xFFD0 : 0xFFD4, 0x0000); out16(wr ? 0xFFD2 : 0xFFD6, 0x0001); // Memory at 10000h
        out16(wr ? 0xFFD4 : 0xFFD0, 0x0270); out16(wr ? 0xFFD6 : 0xFFD2, 0x0000);
        out16(0xFFD8, c.tc);
        out16(0xFFDA, wr ? 0x16A6 : 0xA266);        // Bytes, synchronized, stop at terminal count
        regs(c.cmd, c.cyl, c.head, c.sec, c.cnt);
        mov_cx_imm(rom, pc, 0);                     // Wait for the interrupt, up to 65536 reads
        size_t poll = pc;
        in_al_imm(rom, pc, 0x60);
        emit8(rom, pc, 0xA8); emit8(rom, pc, 0x40); // test al, 0x40
        emit8(rom, pc, 0xE1); emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1))); // loope poll
        for (uint16_t port : {0x027E, 0x0272, 0x0274, 0x0276, 0x027C, 0x0278}) report(port);
        mov_dx_imm(rom, pc, 0xFFD8); emit8(rom, pc, 0xED);                           // in ax, dx
        mov_dx_imm(rom, pc, 0x0356); out_dx_ax(rom, pc);
        out16(0xFFDA, 0x0004);                      // Stop the channel
    }
    out8(0x0002, 0x00);
    // Programmed I/O: the interrupt and status when each sector is ready, then after the last one
    for (int i = 0; i < 4; i++) {
        static const uint8_t cmds[4] = {0x20, 0x28, 0x24, 0x2C};
        out8(0x026C, 0);
        regs(cmds[i], 1, 0, 1, 2);
        for (int n = 0; n < (i < 2 ? 1 : 2); n++) {
            pause();
            report(0x0060); report(0x027E);
            mov_cx_imm(rom, pc, 512);
            mov_dx_imm(rom, pc, 0x0270);
            emit8(rom, pc, 0xEC); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFD); // in al, dx; loop
        }
        pause();
        report(0x0060); report(0x027E);
    }
    out8(0x026C, 0);
    regs(0x34, 1, 0, 1, 2);                         // Write of 2 sectors stays busy until the end
    for (int n = 0; n < 2; n++) {
        pause();
        report(0x0060); report(0x027E);
        mov_cx_imm(rom, pc, 512);
        mov_dx_imm(rom, pc, 0x0270);
        emit8(rom, pc, 0xEE); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFD); // out dx, al; loop
    }
    pause();
    report(0x0060); report(0x027E);
    report_checkpoint(rom, pc, 1);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 28: hard disk geometry from the image size. Port 0x0352 has the bench mount the case. Read the drive's last
// sector, then the sector one head and one cylinder further, and report the error register after each.
struct HdGeo { const char* name; uint64_t size; uint16_t cyls; uint8_t heads; };
static const HdGeo HD_GEOS[] = {
    {"HDC geometry, 5 MB",             5326848,  306, 2},
    {"HDC geometry, 15 MB",            15980544, 306, 6},
    {"HDC geometry, 20 MB, 8 heads",   21307392, 306, 8},
    {"HDC geometry, 30 MB",            32117760, 615, 6},
    {"HDC geometry, 20 MB",            21411840, 615, 4},
    {"HDC geometry, other small size", 12000000, 306, 4},
    {"HDC geometry, 10 MB",            10653696, 306, 4}, // Last: stays mounted
};
constexpr int HD_GEO_COUNT = sizeof(HD_GEOS) / sizeof(HD_GEOS[0]);

static std::vector<uint8_t> build_hd_geo_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8 = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    cli(rom, pc);
    for (int i = 0; i < HD_GEO_COUNT; i++) {
        const HdGeo& g = HD_GEOS[i];
        out8(0x0352, i);
        for (int n = 0; n < 3; n++) {
            const uint16_t cyl  = g.cyls - (n < 2);
            const uint8_t  head = (n == 1) ? g.heads : g.heads - 1;
            if (head > 7) continue;                 // SDH has three head bits
            out8(0x026C, 0);
            out8(0x0274, 1); out8(0x0276, 17); out8(0x0278, cyl & 0xFF); out8(0x027A, cyl >> 8);
            out8(0x027C, 0x20 | head); out8(0x027E, 0x20);
            mov_cx_imm(rom, pc, 3000); emit8(rom, pc, 0xE2); emit8(rom, pc, 0xFE); // loop $
            mov_dx_imm(rom, pc, 0x0272); in_al_dx(rom, pc);
            mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
        }
    }
    out8(0x026C, 0);
    report_checkpoint(rom, pc, 1);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 30: serial port with a loopback plug, driven as IO.SYS does it: for each character switch TxEN on, wait for
// the interrupt request, write the byte, switch TxEN off. For each setting (8253 divisor, 8251A mode) the reports are:
// status and port 0x0000 bits 1:0 with DTR and RTS off, with RTS on and with both on, then each character read back.
// The plug is the one Tandy's diagnostics ask for: DB-25 pins 2-3, 4-5 and 6-8-20-22.
struct SerialCase { uint16_t divisor; uint8_t mode; };
static const std::vector<SerialCase> serial_cases = {
    {13, 0x4E},     // 9600 baud, 8 data bits, no parity, 1 stop bit
    {104, 0xFA},    // 1200 baud, 7 data bits, even parity, 2 stop bits
    {833, 0x5D},    // 2400 baud at 1x: 8 data bits, odd parity, 1 stop bit
};
static const uint8_t serial_text[3] = {0x55, 0x32, 0x0F};
static std::vector<uint8_t> build_serial_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8 = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    auto report = [&](uint16_t port, uint8_t mask) {
        mov_dx_imm(rom, pc, port); in_al_dx(rom, pc);
        emit8(rom, pc, 0x24); emit8(rom, pc, mask);             // and al, mask
        mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
    };
    auto wait_irq = [&]() {
        const size_t poll = pc;
        in_al_imm(rom, pc, 0x60);
        emit8(rom, pc, 0xA8); emit8(rom, pc, 0x04);             // test al, 0x04
        emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1))); // jz poll
    };
    cli(rom, pc);
    out8(0x0060, 0x1B); out8(0x0062, 0x40); out8(0x0062, 0x01); out8(0x0062, 0xFF); // PIC0 level mode: IRR follows IRQ
    out8(0x0000, 0x10);                                         // Baud clock on
    for (size_t n = 0; n < serial_cases.size(); n++) {
        const SerialCase& c = serial_cases[n];
        out8(0x0352, n);
        out8(0x0046, 0x76); out8(0x0042, c.divisor & 0xFF); out8(0x0042, c.divisor >> 8);
        for (uint8_t v : {0x00, 0x00, 0x00, 0x40}) out8(0x0012, v);
        out8(0x0012, c.mode);
        out8(0x0012, 0x14); report(0x0012, 0xFF); report(0x0000, 0x03);
        out8(0x0012, 0x34); report(0x0012, 0xFF); report(0x0000, 0x03);
        out8(0x0012, 0x36); report(0x0012, 0xFF); report(0x0000, 0x03);
        for (uint8_t v : serial_text) {
            out8(0x0012, 0x27); wait_irq();                     // TxRDY
            out8(0x0010, v);    out8(0x0012, 0x36);
            wait_irq();                                         // RxRDY
            report(0x0012, 0x3A); report(0x0010, 0xFF);
        }
    }
    report_checkpoint(rom, pc, 1);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 29: mouse reports as MOUSE.SYS uses them, one interrupt per byte. First four of the 40 Hz reports: status,
// 'A', interrupt request just after it (0), dx and dy, low bytes first. Then button interrupts: status and 'B'.
// After each report, port 0x0352 has the bench move the mouse or change its buttons.
static std::vector<uint8_t> build_mouse_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8 = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    auto report = [&](uint16_t port) {
        mov_dx_imm(rom, pc, port); in_al_dx(rom, pc);
        mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
    };
    auto wait_irq = [&]() {
        const size_t poll = pc;
        in_al_imm(rom, pc, 0x70);
        emit8(rom, pc, 0xA8); emit8(rom, pc, 0x04); // test al, 0x04
        emit8(rom, pc, 0x74); emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1))); // jz poll
    };
    cli(rom, pc);
    out8(0x0070, 0x1B); out8(0x0072, 0x78); out8(0x0072, 0x01); out8(0x0072, 0xFF); // PIC1 level mode: IRR follows IRQ
    out8(0x02FF, 0);
    out8(0x02FC, 0x20); out8(0x02FE, 0xFF);         // 40 Hz reports on
    for (int n = 0; n < 4; n++) {
        wait_irq();
        report(0x02FE); report(0x02FC);
        in_al_imm(rom, pc, 0x70); emit8(rom, pc, 0x24); emit8(rom, pc, 0x04); // and al, 0x04
        mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
        for (int i = 0; i < 4; i++) { wait_irq(); report(0x02FC); }
        out8(0x0352, n);
    }
    out8(0x02FF, 0);
    out8(0x02FC, 0x08); out8(0x02FC, 0x00); out8(0x02FE, 0xFF); // Button interrupts only
    for (int n = 0; n < 2; n++) {
        out8(0x0352, 4 + n);
        wait_irq();
        report(0x02FE); report(0x02FC);
    }
    out8(0x02FF, 0);
    report_checkpoint(rom, pc, 1);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 25: CRT9007 video addressing. Each data row shows its number, as solid cells for 1 bits, in its first
// and last 8 cells; the rest of the 16K video memory is solid, so a wrong address reads as a different number.
//   1000h, 2000h, 0800h: 25 sequential rows each, numbered from 00h, 20h and 40h
//   link_cell(n): 25 scattered linked list rows (2-cell pointer, 80 characters) numbered from 60h
//   0100h: contiguous row table that lists the linked list rows' characters in reverse order
struct AddrCase {
    const char* name;
    uint16_t table;                                 // Table Start with the address mode in bits 15:14
    int brk1, brk2;                                 // Sequential breaks, -1 = register not written
    uint8_t (*row)(int);                            // Expected number of each data row
};
static const AddrCase ADDR_CASES[] = {              // Auxiliary Address 1 is 2000h, 2 is 0800h
    {"sequential, breaks unset",  0x1000, -1,  -1,   [](int r) -> uint8_t { return r; }},
    {"sequential, two breaks",    0x1000, 3,   6,    [](int r) -> uint8_t { return r < 3 ? r : r < 6 ? 0x20 + r - 3 : 0x40 + r - 6; }},
    {"sequential, breaks swapped", 0x1000, 24, 2,    [](int r) -> uint8_t { return r < 2 ? r : r < 24 ? 0x40 + r - 2 : 0x20; }},
    {"sequential, break at row 0", 0x1000, 0,  0xFE, [](int r) -> uint8_t { return 0x20 + r; }},
    {"roll, no breaks",           0x5000, 0xFE, 0xFE, [](int r) -> uint8_t { return r; }},
    {"roll, two breaks",          0x5000, 3,   6,    [](int r) -> uint8_t { return r < 3 ? r : r < 6 ? 0x20 + r - 3 : 0x40 + r - 6; }},
    {"row table, R12h is no break", 0x8100, 0xFE, 5, [](int r) -> uint8_t { return 0x60 + 24 - r; }},
    {"row table, break 1",        0x8100, 20,  5,    [](int r) -> uint8_t { return r < 20 ? 0x60 + 24 - r : 0x20 + r - 20; }},
    {"linked list",               0xE800, 0xFE, 5,   [](int r) -> uint8_t { return 0x60 + r; }},
    {"linked list, break 1",      0xE800, 1,   5,    [](int r) -> uint8_t { return r < 1 ? 0x60 : 0x20 + r - 1; }},
};
constexpr int ADDR_CASE_COUNT = sizeof(ADDR_CASES) / sizeof(ADDR_CASES[0]);

static std::vector<uint8_t> build_addr_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8 = [&](uint16_t port, uint8_t v) {
        mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc);
    };
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t b : v) emit8(rom, pc, b); };
    auto link_cell = [](int n) -> uint16_t { return n == 9 ? 0x3FE0 : 0x2800 + 0x60 * ((n * 7) % 25); }; // Row 9 wraps to 0
    cli(rom, pc);
    emit8(rom, pc, 0xFC);                           // cld
    mov_ax_imm(rom, pc, 0x0000); mov_ss_ax(rom, pc); mov_sp_imm(rom, pc, 0x7000);
    out8(0x012C, 0x00); out8(0x0101, 0xC3);
    out8(0x0130, 0xFF); out8(0x012A, 0x00);         // Cursor off screen, start
    out8(0x0188, 0x00); out8(0x018A, 0x0F);
    out8(0x01A0, 0x00);
    mov_ax_imm(rom, pc, 0xF800); mov_es_ax(rom, pc);
    bytes({0x31, 0xFF});                            // xor di, di
    for (uint16_t glyph : {0x0000, 0x00FF}) {       // Character 0 blank, 1 solid
        mov_cx_imm(rom, pc, 16); mov_ax_imm(rom, pc, glyph);
        bytes({0xF3, 0xAB});                        // rep stosw
    }
    mov_ax_imm(rom, pc, 0x1800); mov_es_ax(rom, pc);
    bytes({0x31, 0xFF});
    mov_cx_imm(rom, pc, 0x4000); mov_ax_imm(rom, pc, 0x0801);
    bytes({0xF3, 0xAB});

    bytes({0xEB, 0x25});                            // jmp over the row routine
    const size_t draw = pc;                         // Draw AL at cell DI/2 and again 72 cells later
    bytes({0xB2, 0x02});                            // mov dl, 2
    bytes({0xB9, 0x08, 0x00});                      // pass: mov cx, 8
    bytes({0xBB, 0x00, 0x08});                      // bit: mov bx, 0800h
    bytes({0xD0, 0xC0, 0x80, 0xD3, 0x00});          // rol al, 1; adc bl, 0
    bytes({0x26, 0x89, 0x1D, 0x83, 0xC7, 0x02});    // mov es:[di], bx; add di, 2
    bytes({0x81, 0xE7, 0xFF, 0x7F, 0xE2, 0xEC});    // and di, 7FFFh; loop bit
    bytes({0x81, 0xC7, 0x80, 0x00});                // add di, 128
    bytes({0x81, 0xE7, 0xFF, 0x7F});                // and di, 7FFFh
    bytes({0xFE, 0xCA, 0x75, 0xDD, 0xC3});          // dec dl; jnz pass; ret
    rom[draw - 1] = static_cast<uint8_t>(pc - draw);
    auto row = [&](uint16_t cell, uint8_t id) {
        emit8(rom, pc, 0xBF); emit16(rom, pc, (cell & 0x3FFF) * 2);                  // mov di, imm
        bytes({0xB0, id, 0xE8}); emit16(rom, pc, static_cast<uint16_t>(draw - (pc + 2))); // mov al, id; call draw
    };
    auto pointer = [&](uint16_t cell, uint16_t v) { // Low byte first, one byte per cell
        for (int i = 0; i < 2; i++) {
            bytes({0x26, 0xC7, 0x06});              // mov word es:[cell], byte
            emit16(rom, pc, (cell + i) * 2); emit16(rom, pc, (v >> (8 * i)) & 0xFF);
        }
    };
    for (int n = 0; n < 25; n++) {
        row(0x1000 + 80 * n, n);
        row(0x2000 + 80 * n, 0x20 + n);
        row(0x0800 + 80 * n, 0x40 + n);
        row(link_cell(n) + 2, 0x60 + n);
        pointer(link_cell(n), n < 24 ? link_cell(n + 1) : 0x1000);
        pointer(0x0100 + 2 * n, (link_cell(24 - n) + 2) & 0x3FFF);
    }
    out8(0x011C, 0x00); out8(0x011E, 0x20);         // Auxiliary Address 1
    out8(0x0126, 0x00); out8(0x0128, 0x08);         // Auxiliary Address 2
    auto next_frame = [&]() { emit_wait_vretrace(rom, pc, false); emit_wait_vretrace(rom, pc, true); };
    next_frame();
    for (int i = 0; i < ADDR_CASE_COUNT; i++) {
        const AddrCase& c = ADDR_CASES[i];
        out8(0x0118, c.table & 0xFF); out8(0x011A, c.table >> 8);
        if (c.brk1 >= 0) out8(0x0120, c.brk1);
        if (c.brk2 >= 0) out8(0x0124, c.brk2);
        report_checkpoint(rom, pc, i + 1);
        next_frame();
    }
    report_checkpoint(rom, pc, ADDR_CASE_COUNT + 1);
    hlt(rom, pc);
    if (pc > 0x1FF0) { printf("ERROR: addressing test ROM is too large\n"); exit(1); }
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 26: double height/width rows and smooth scroll. Characters and glyphs are pseudo-random, and every pixel
// is compared with a model of the screen. Row addresses are 27 rows of 80 characters from 1000h, listed
// in a contiguous row table at 0100h or (from 0200h, attributes included) as a linked list from 2800h.
// Test 27 uses the same model for programmed screen timing, page blank and Hi-Res graphics, and test 28 for
// interlaced display.
struct Timing {                                     // In characters and lines, as the picture should come out
    int chars, cols, hs_lead, hs_width, vs_width, vs_lead, rows, row_lines, lines;
};
static const Timing TIMINGS[] = {
    {106, 80,  16, 8,  8, 32, 25, 16, 440},         // Normal
    {101, 64,  12, 5,  3, 20, 30, 10, 340},
    {160, 135, 14, 9,  5, 12, 20, 11, 260},
    {106, 110, 16, 8,  8, 32, 25, 16, 440},         // Impossible: no horizontal blanking
    {106, 80,  16, 8,  8, 32, 28, 16, 440},         // Impossible: more text than lines
    {106, 80,  16, 8,  8, 32, 50, 16, 440},         // Both fields of a normal interlaced picture
    {106, 80,  16, 8,  8, 32, 40, 10, 300},
};
struct RowCase {
    const char* name;
    uint8_t  dots;                                  // 8 or 10 per character
    uint8_t  ctl;                                   // R0Bh: 0x02 double, 0x03 single height cursor
    uint16_t table;                                 // Table Start with the address mode in bits 15:14
    uint16_t aux1, aux2;
    uint8_t  brk1, start, end, offset;              // R10h, R11h, R12h, R17h[6:1]
    uint8_t  cur_row, cur_col;
    int      timing = 0;                            // Programmed
    int      shows = 0;                             // Expected
    bool     hires = false;
};
static const RowCase ROW_CASES[] = {
    {"row table, all sizes",          8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  5},
    {"single height cursor",          8, 0x03, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  39},
    {"cursor in bottom half",         8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  3,  0},
    {"10-dot characters",            10, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  1,  7},
    {"linked list, all sizes",        8, 0x02, 0xE800, 0, 0,           0xFE, 0xFE, 0xFE, 0,  0,  79},
    {"break, even rows on top",       8, 0x02, 0x1000, 0xA000, 0,      4,    0xFE, 0xFE, 0,  4,  9},
    {"breaks, odd on top and wide",   8, 0x02, 0x1000, 0x6000, 0xC800, 3,    0xFE, 9,    0,  9,  1},
    {"scroll part of the screen",     8, 0x02, 0x8100, 0, 0,           0xFE, 3,    20,   5,  20, 3},
    {"scroll the whole screen",       8, 0x02, 0x8100, 0, 0,           0xFE, 0,    25,   15, 1,  2},
    {"scroll one row",                8, 0x02, 0x8100, 0, 0,           0xFE, 10,   11,   1,  10, 4},
    {"scroll the last row",           8, 0x02, 0x8100, 0, 0,           0xFE, 24,   25,   9,  24, 4},
    {"scroll offset 0",               8, 0x02, 0x8100, 0, 0,           0xFE, 3,    20,   0,  3,  4},
    {"scroll double height rows",     8, 0x02, 0x8180, 0, 0,           0xFE, 2,    11,   7,  2,  4},
    // Test 27
    {"blank rows 5 to 8",             8, 0x42, 0x8180, 0, 0,           0xFE, 5,    9,    3,  5,  4},
    {"Hi-Res, blank rows 5 to 8",     8, 0x42, 0x8100, 0, 0,           0xFE, 5,    9,    0,  4,  4,  0, 0, true},
    {"blank from row 20 down",        8, 0x42, 0x8100, 0, 0,           0xFE, 20,   0,    0,  2,  4},
    {"blank all but rows 3 to 6",     8, 0x42, 0x8100, 0, 0,           0xFE, 7,    3,    0,  4,  4},
    {"64 x 30 text",                  8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  29, 6,  1, 1},
    {"64 x 30 sequential, scrolling", 8, 0x02, 0x8100, 0, 0,           6,    2,    30,   4,  9,  63, 1, 1},
    {"64 column Hi-Res",              8, 0x02, 0x8100, 0, 0,           0xFE, 0xFE, 0xFE, 0,  4,  4,  1, 1, true},
    {"135 x 20 text",                 8, 0x02, 0x1000, 0x6000, 0xC800, 3,    0xFE, 9,    0,  0,  134, 2, 2},
    {"back to 80 x 25",               8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  5},
    {"no horizontal blank: ignored",  8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  5,  3, 0},
    {"too many rows: ignored",        8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  5,  4, 0},
    // Test 28. R0Bh bits 5:4 = 10: all lines in both fields, 11: even and odd lines in separate fields
    {"enhanced interlace, 80 x 25",   8, 0x22, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  5},
    {"normal interlace, 80 x 50",     8, 0x32, 0x8180, 0x9000, 0,      25,   0xFE, 0xFE, 0,  30, 5,  5, 5},
    {"normal interlace, scrolling",   8, 0x32, 0x8180, 0x1000, 0,      25,   3,    20,   6,  20, 7,  5, 5},
    {"normal interlace, 80 x 40",     8, 0x32, 0x8100, 0x1000, 0,      25,   39,   40,   4,  39, 7,  6, 6},
    {"back from interlace",           8, 0x02, 0x8180, 0, 0,           0xFE, 0xFE, 0xFE, 0,  2,  5},
};
constexpr int ROW_CASE_COUNT = sizeof(ROW_CASES) / sizeof(ROW_CASES[0]);
constexpr uint8_t ROW_SIZES[4] = {0, 1, 2, 3};      // Attributes of the rows at 0180h and 2800h, repeating
static uint16_t row_random(uint16_t v) { return static_cast<uint16_t>(v * 25173 + 13849); }

struct RowMemory {                                  // What the ROM below leaves in memory
    std::vector<uint8_t> glyphs = std::vector<uint8_t>(4096);
    std::vector<uint8_t> cells  = std::vector<uint8_t>(0x4000);
    std::vector<uint8_t> plane  = std::vector<uint8_t>(0x8000);
    std::vector<std::pair<uint16_t, uint16_t>> pointers; // Cell, value
    RowMemory() {
        uint16_t v = 0;
        for (auto& g : glyphs) { v = row_random(v); g = v >> 8; }
        for (auto& c : cells)  { v = row_random(v); c = v >> 8; }
        for (size_t i = 0; i < plane.size(); i += 2) {
            v = row_random(v);
            plane[i] = v & 0xFF; plane[i + 1] = v >> 8;
        }
        for (int n = 0; n < 27; n++) {
            const uint16_t text = 0x1000 + 80 * n, size = ROW_SIZES[n % 4] << 14;
            pointers.push_back({0x0100 + 2 * n, text});
            pointers.push_back({0x0180 + 2 * n, text | size});
            pointers.push_back({0x2800 + 96 * n, (0x2800 + 96 * (n + 1)) | size});
        }
        for (auto& p : pointers) { cells[p.first] = p.second & 0xFF; cells[p.first + 1] = p.second >> 8; }
    }
};

static std::vector<uint8_t> build_row_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8 = [&](uint16_t port, uint8_t v) {
        emit8(rom, pc, 0xB2); emit8(rom, pc, port & 0xFF);                           // mov dl, low port
        emit8(rom, pc, 0xB0); emit8(rom, pc, v); out_dx_al(rom, pc);                 // mov al, v; out dx, al
    };
    auto vpac = [&](uint8_t reg, uint8_t v) { out8(0x0100 + 2 * reg, v); };
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t b : v) emit8(rom, pc, b); };
    auto next_frame = [&]() { emit_wait_vretrace(rom, pc, false); emit_wait_vretrace(rom, pc, true); };
    cli(rom, pc);
    mov_dx_imm(rom, pc, 0x0100);
    vpac(0x16, 0x00); out8(0x0101, 0xC3);
    out8(0x0188, 0x00); out8(0x018A, 0x0F);
    out8(0x01A0, 0x00);
    mov_bx_imm(rom, pc, 25173);
    mov_ax_imm(rom, pc, 0xF800); mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 4096);
    bytes({0x31, 0xFF, 0x31, 0xC0});                // xor di, di; xor ax, ax
    bytes({0xF7, 0xE3, 0x05}); emit16(rom, pc, 13849); // next: mul bx; add ax, 13849
    bytes({0x26, 0x88, 0x25, 0x83, 0xC7, 0x02});    // mov es:[di], ah; add di, 2 (one byte per word)
    bytes({0xE2, 0xF3});                            // loop next
    bytes({0x89, 0xC5});                            // mov bp, ax
    mov_ax_imm(rom, pc, 0x1800); mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 0x4000);
    bytes({0x31, 0xFF, 0x89, 0xE8});                // xor di, di; mov ax, bp
    bytes({0xF7, 0xE3, 0x05}); emit16(rom, pc, 13849); // next: mul bx; add ax, 13849
    bytes({0x26, 0x88, 0x25});                      // mov es:[di], ah
    bytes({0x26, 0xC6, 0x45, 0x01, 0x0B});          // mov byte es:[di+1], 0Bh (steady block cursor)
    bytes({0x83, 0xC7, 0x02, 0xE2, 0xEE});          // add di, 2; loop next
    bytes({0x89, 0xC5});                            // Hi-Res plane 0: mov bp, ax
    mov_dx_imm(rom, pc, 0x01A0); mov_ax_imm(rom, pc, 0x0001); out_dx_al(rom, pc);
    mov_ax_imm(rom, pc, 0xE000); mov_es_ax(rom, pc);
    mov_cx_imm(rom, pc, 0x4000);
    bytes({0x31, 0xFF, 0x89, 0xE8});                // xor di, di; mov ax, bp
    bytes({0xF7, 0xE3, 0x05}); emit16(rom, pc, 13849); // next: mul bx; add ax, 13849
    bytes({0xAB, 0xE2, 0xF8});                      // stosw; loop next
    mov_dx_imm(rom, pc, 0x01A0); mov_ax_imm(rom, pc, 0x0000); out_dx_al(rom, pc);
    mov_ax_imm(rom, pc, 0x1800); mov_es_ax(rom, pc);
    mov_dx_imm(rom, pc, 0x0100);
    for (int i = 0; i < 8; i++) out8(0x0180 + 2 * i, (i & 1) ? 0x0F : 0x00); // Show plane 0 only
    for (auto& p : RowMemory().pointers) {
        for (int i = 0; i < 2; i++) {
            bytes({0x26, 0xC6, 0x06});              // mov byte es:[cell], byte
            emit16(rom, pc, (p.first + i) * 2); emit8(rom, pc, (p.second >> (8 * i)) & 0xFF);
        }
    }
    // Frame timer: report when it is set, then when vertical retrace begins
    next_frame(); emit_wait_vretrace(rom, pc, false);
    size_t poll = pc;
    bytes({0xB2, 0x74, 0xEC, 0xA8, 0x01, 0x74});    // mov dl, 74h; in al, dx; test al, 1; jz poll
    emit8(rom, pc, static_cast<uint8_t>(poll - (pc + 1)));
    mov_dx_imm(rom, pc, 0x0372); out_dx_al(rom, pc);
    mov_dx_imm(rom, pc, 0x0100);
    vpac(0x15, 0x00);
    next_frame();
    for (int i = 0; i < ROW_CASE_COUNT; i++) {
        const RowCase& c = ROW_CASES[i];
        mov_dx_imm(rom, pc, 0x0100);
        out8(0x0101, c.dots == 8 ? 0xC3 : 0x83);
        vpac(0x0B, c.ctl);
        vpac(0x0C, c.table & 0xFF); vpac(0x0D, c.table >> 8);
        vpac(0x0E, c.aux1 & 0xFF);  vpac(0x0F, c.aux1 >> 8);
        vpac(0x13, c.aux2 & 0xFF);  vpac(0x14, c.aux2 >> 8);
        vpac(0x10, c.brk1); vpac(0x11, c.start); vpac(0x12, c.end); vpac(0x17, c.offset << 1);
        vpac(0x18, c.cur_row); vpac(0x19, c.cur_col);
        const Timing& t = TIMINGS[c.timing];
        vpac(0x00, t.chars);    vpac(0x01, t.cols - 1);     vpac(0x02, t.hs_lead);
        vpac(0x03, t.hs_width); vpac(0x04, t.vs_width);     vpac(0x05, t.vs_lead + 1);
        vpac(0x07, t.rows - 1); vpac(0x08, (t.lines >> 8) << 5 | (t.row_lines - 1)); vpac(0x09, t.lines & 0xFF);
        out8(0x01A0, c.hires ? 0x30 : 0x00);
        report_checkpoint(rom, pc, i + 1);
        next_frame();
        if (c.timing || (c.ctl & 0x20)) { next_frame(); next_frame(); } // Two whole frames, to measure the sync pulses
    }
    report_checkpoint(rom, pc, ROW_CASE_COUNT + 1);
    hlt(rom, pc);
    if (pc > 0x1FF0) { printf("ERROR: row test ROM is too large\n"); exit(1); }
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// The screen a RowCase should give
static std::vector<uint8_t> model_rows(const RowCase& c, const RowMemory& m) {
    const Timing& t = TIMINGS[c.shows];
    const size_t width = t.cols * c.dots, size_all = width * t.rows * t.row_lines;
    std::vector<uint8_t> out;
    uint16_t text = c.table & 0x3FFF, entry = text;
    int size = 0, area = 0, size_bits = 0;          // area: sequential screen in use
    bool blank = (c.ctl & 0x40) && c.end && c.start > c.end; // Carried over from the frame before
    unsigned count = 0;                             // Hi-Res board's address counter, in bytes
    for (int row = 0; out.size() < size_all; row++) {
        if (row == c.end) blank = false;
        else if (row == c.start) blank = (c.ctl & 0x40) != 0;
        const bool table = (c.table & 0x8000) && row < c.brk1;
        if (table) {
            const uint16_t v = m.cells[entry] | m.cells[entry + 1] << 8;
            size = v >> 14;
            if (c.table & 0x4000) { text = entry + 2; entry = v & 0x3FFF; }
            else                  { text = v & 0x3FFF; entry += 2; }
        } else {
            if (row == c.brk1)                              { area = 1; text = c.aux1 & 0x3FFF; size_bits = c.aux1 >> 14; }
            else if (row == c.end && !(c.table & 0x8000))   { area = 2; text = c.aux2 & 0x3FFF; size_bits = c.aux2 >> 14; }
            if (!area)               size = 0;
            else if (size_bits == 2) size = (row % 2) ? 3 : 2;
            else if (size_bits == 3) size = (row % 2) ? 2 : 3;
            else                     size = size_bits;
        }
        const bool scrolls = (c.table & 0x8000) && c.offset && !(c.ctl & 0x40);
        const int first = (scrolls && row == c.start) ? c.offset : 0;
        const int last  = (scrolls && row == c.end) ? c.offset : t.row_lines;
        const bool cursor = (row == c.cur_row) || (row == c.cur_row + 1 && size == 3 && !(c.ctl & 1));
        for (int line = first; line < last; line++) {
            const int sl = size == 2 ? line / 2 : size == 3 ? t.row_lines / 2 + line / 2 : line;
            for (int x = 0; x < int(width); x++) {
                if (blank || c.hires) {
                    out.push_back(!blank && (m.plane[(count + x / 8) & 0x7FFF] >> (7 - x % 8) & 1));
                    continue;
                }
                const int dot = size ? x / 2 : x, col = dot / c.dots, bit = dot % c.dots;
                const uint8_t g = m.glyphs[m.cells[(text + col) & 0x3FFF] * 16 + sl];
                const bool on = bit < 8 ? (g >> (7 - bit)) & 1 : g >> 7; // Dots 9 and 10 repeat the first
                out.push_back(on != (cursor && col == c.cur_col));
            }
            if (!blank) count += t.cols;
        }
        if (!table) text += size ? (t.cols + 1) / 2 : t.cols;
    }
    out.resize(size_all);
    return out;
}

// Test 31: format a blank hard disk and boot from it. The first ROM formats three tracks, then writes a boot
// sector and a 40 sector "system file" after it, which spans both heads and two cylinders. The second does
// what boot ROM 02.00.00 does: it finds drive A empty, tests and restores the hard disk, reads its first
// sector, checks the signature and runs it. The boot sector loads and runs the file, which reports its own
// checksum (0x0372), adds 1 to a count in its last word, writes that sector back and reports the count.
constexpr int      BOOT_FILE = 40;                  // Sectors
constexpr uint64_t BOOT_HD   = 5326848;             // 306 cylinders, 2 heads, 17 sectors

// Transfers sector AX: reads to ES:DI, or writes from DS:SI. Uses AX, BX, CX and DX
static void emit_hd_xfer(std::vector<uint8_t>& b, size_t& p, bool write) {
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t x : v) emit8(b, p, x); };
    auto wait  = [&](uint8_t mask, bool set) {      // Never ends if the disk fails, so the test stops there
        bytes({0xB2, 0x7E, 0xEC, 0xA8, mask, static_cast<uint8_t>(set ? 0x74 : 0x75), 0xFB});
    };
    bytes({0x31, 0xD2});                            // xor dx, dx
    mov_bx_imm(b, p, 17);
    bytes({0xF7, 0xF3, 0x42});                      // div bx; inc dx (sector)
    bytes({0xD1, 0xE8, 0x18, 0xDB});                // shr ax, 1 (cylinder); sbb bl, bl (head)
    bytes({0x80, 0xE3, 0x01, 0x80, 0xCB, 0x20});    // and bl, 1; or bl, 20h
    bytes({0x89, 0xC1, 0x88, 0xD0});                // mov cx, ax; mov al, dl
    mov_dx_imm(b, p, 0x0276); out_dx_al(b, p);
    bytes({0xB2, 0x78, 0x88, 0xC8, 0xEE});          // Cylinder, low then high
    bytes({0xB2, 0x7A, 0x88, 0xE8, 0xEE});
    bytes({0xB2, 0x7C, 0x88, 0xD8, 0xEE});          // Drive and head
    bytes({0xB2, 0x74, 0xB0, 0x01, 0xEE});
    bytes({0xB2, 0x7E, 0xB0, static_cast<uint8_t>(write ? 0x30 : 0x20), 0xEE});
    wait(0x08, true);
    mov_cx_imm(b, p, 512);
    bytes({0xB2, 0x70});
    if (write) { bytes({0xAC, 0xEE, 0xE2, 0xFC}); wait(0x80, false); } // lodsb; out dx, al; loop
    else         bytes({0xEC, 0xAA, 0xE2, 0xFC});                      // in al, dx; stosb; loop
}

static std::vector<uint8_t> build_boot_sector() {
    std::vector<uint8_t> b(512, 0);
    size_t p = 0;
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t x : v) emit8(b, p, x); };
    mov_ax_imm(b, p, 0x1000); mov_es_ax(b, p);
    bytes({0x31, 0xFF, 0xBE, 0x01, 0x00});          // xor di, di; mov si, 1
    const size_t next = p;
    bytes({0x89, 0xF0});                            // mov ax, si
    emit_hd_xfer(b, p, false);
    bytes({0x46, 0x83, 0xFE, BOOT_FILE + 1, 0x75}); // inc si; cmp si, 41; jne next
    emit8(b, p, static_cast<uint8_t>(next - (p + 1)));
    emit8(b, p, 0xEA); emit16(b, p, 0x0000); emit16(b, p, 0x1000);
    b[510] = 'T'; b[511] = 'B';                     // As HFORMAT marks its boot sector
    return b;
}

static std::vector<uint8_t> build_boot_file() {
    std::vector<uint8_t> b(BOOT_FILE * 512);
    uint16_t v = 0x2000;
    for (auto& x : b) { v = row_random(v); x = v >> 8; }
    const uint16_t count = BOOT_FILE * 512 - 2;
    b[count] = b[count + 1] = 0;
    size_t p = 0;
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t x : v) emit8(b, p, x); };
    bytes({0x8C, 0xC8}); mov_ds_ax(b, p);           // mov ax, cs
    bytes({0x31, 0xF6, 0x31, 0xDB});                // xor si, si; xor bx, bx
    mov_cx_imm(b, p, BOOT_FILE * 256);
    bytes({0xAD, 0xD1, 0xC3, 0x01, 0xC3, 0xE2, 0xF9}); // lodsw; rol bx, 1; add bx, ax; loop
    bytes({0x89, 0xD8}); report_ax(b, p);           // mov ax, bx
    bytes({0xFF, 0x06}); emit16(b, p, count);       // inc word [count]
    mov_ax_imm(b, p, BOOT_FILE);
    emit8(b, p, 0xBE); emit16(b, p, count - 510);   // mov si, last sector
    emit_hd_xfer(b, p, true);
    mov_ax_mem(b, p, count); report_ax(b, p);
    report_checkpoint(b, p, 1);
    hlt(b, p);
    return b;
}

static std::vector<uint8_t> build_hd_format_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8  = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t x : v) emit8(rom, pc, x); };
    auto status = [&]() {
        for (uint16_t port : {0x027E, 0x0272}) {
            mov_dx_imm(rom, pc, port); in_al_dx(rom, pc);
            mov_dx_imm(rom, pc, 0x0354); out_dx_al(rom, pc);
        }
    };
    // The start of the file holds its code; the rest is made here, as build_boot_file does it
    const std::vector<uint8_t> file = build_boot_file(), boot = build_boot_sector();
    constexpr size_t CODE = 256, TABLES = 0x1000;
    std::copy(file.begin(), file.begin() + CODE, rom.begin() + TABLES);
    std::copy(boot.begin(), boot.end(), rom.begin() + TABLES + CODE);
    for (int i = 0; i < 17; i++) { rom[TABLES + 0x400 + 2 * i] = 0; rom[TABLES + 0x401 + 2 * i] = i * 4 % 17 + 1; }
    cli(rom, pc);
    bytes({0xFC});                                  // cld
    mov_ax_imm(rom, pc, 0x1000); mov_es_ax(rom, pc);
    mov_ax_imm(rom, pc, 0x2000); mov_bx_imm(rom, pc, 25173);
    mov_cx_imm(rom, pc, BOOT_FILE * 512 - 2);
    bytes({0x31, 0xFF, 0xF7, 0xE3, 0x05}); emit16(rom, pc, 13849); // xor di, di; next: mul bx; add ax, 13849
    bytes({0x86, 0xC4, 0xAA, 0x86, 0xC4, 0xE2, 0xF4}); // xchg al, ah; stosb; xchg al, ah; loop next
    bytes({0x31, 0xC0, 0xAB});                      // xor ax, ax; stosw
    mov_ax_imm(rom, pc, 0xFE00); mov_ds_ax(rom, pc);
    bytes({0xBE}); emit16(rom, pc, TABLES);         // mov si, code
    bytes({0x31, 0xFF}); mov_cx_imm(rom, pc, CODE); bytes({0xF3, 0xA4}); // xor di, di; rep movsb
    out8(0x026C, 0);
    for (int track = 0; track < 3; track++) {
        out8(0x0274, 17); out8(0x0276, 30); out8(0x0278, track / 2); out8(0x027A, 0);
        out8(0x027C, 0x20 | (track & 1)); out8(0x027E, 0x50);
        bytes({0xBE}); emit16(rom, pc, TABLES + 0x400);
        mov_cx_imm(rom, pc, 512); mov_dx_imm(rom, pc, 0x0270);
        bytes({0xAC, 0xEE, 0xE2, 0xFC});            // lodsb; out dx, al; loop
        status();
    }
    bytes({0xBE}); emit16(rom, pc, TABLES + CODE);
    mov_ax_imm(rom, pc, 0);
    emit_hd_xfer(rom, pc, true);
    status();
    mov_ax_imm(rom, pc, 0x1000); mov_ds_ax(rom, pc);
    bytes({0x31, 0xF6, 0xBF, 0x01, 0x00});          // xor si, si; mov di, 1
    const size_t next = pc;
    bytes({0x89, 0xF8});                            // mov ax, di
    emit_hd_xfer(rom, pc, true);
    bytes({0x47, 0x83, 0xFF, BOOT_FILE + 1, 0x75}); // inc di; cmp di, 41; jne next
    emit8(rom, pc, static_cast<uint8_t>(next - (pc + 1)));
    status();
    report_checkpoint(rom, pc, 1);
    hlt(rom, pc);
    if (pc > TABLES) { printf("ERROR: hard disk format ROM is too large\n"); exit(1); }
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

static std::vector<uint8_t> build_hd_boot_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8  = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t x : v) emit8(rom, pc, x); };
    auto pause = [&]() { mov_cx_imm(rom, pc, 3000); bytes({0xE2, 0xFE}); };
    auto stop_if = [&](uint8_t jcc) { bytes({static_cast<uint8_t>(jcc ^ 1), 0x01, 0xF4}); }; // skip the hlt
    cli(rom, pc);
    bytes({0xFC});                                  // cld
    mov_ax_imm(rom, pc, 0x1000); mov_es_ax(rom, pc); // Nothing may be left in memory from the run before
    bytes({0x31, 0xC0, 0x31, 0xFF}); mov_cx_imm(rom, pc, BOOT_FILE * 256); bytes({0xF3, 0xAB}); // rep stosw
    mov_es_ax(rom, pc); mov_ds_ax(rom, pc);
    mov_ax_imm(rom, pc, 0x0020); out_imm_al(rom, pc, 0x00); // FDCRESET* high
    pause();
    for (int i = 0; i < 4; i++) { fdc_send(rom, pc, 0x08); fdc_recv(rom, pc); fdc_recv(rom, pc); }
    fdc_send(rom, pc, 0x07); fdc_send(rom, pc, 0x00);
    pause();
    fdc_send(rom, pc, 0x08); fdc_recv(rom, pc);
    bytes({0x50}); fdc_recv(rom, pc); bytes({0x58}); // push ax; pop ax: ST0
    bytes({0xA8, 0x08}); stop_if(0x74);             // Not ready: go on to the hard disk
    for (uint8_t v : {0xAA, 0x55}) {
        out8(0x0278, v); in_al_dx(rom, pc);
        bytes({0x3C, v}); stop_if(0x75);
    }
    mov_dx_imm(rom, pc, 0x026C); in_al_dx(rom, pc);
    out8(0x027C, 0x20); out8(0x0272, 0x20);
    for (uint8_t cmd : {0x10, 0x70, 0x10}) {        // Restore, seek to cylinder 5, restore
        out8(0x0274, 1); out8(0x0276, 1); out8(0x0278, cmd == 0x70 ? 5 : 0); out8(0x027A, 0);
        out8(0x027C, 0x20); out8(0x027E, cmd);
        in_al_dx(rom, pc);
        bytes({0x3C, 0x50}); stop_if(0x75);         // Ready, seek complete, no error
    }
    bytes({0xBF}); emit16(rom, pc, 0x7C00);         // mov di, 7C00h
    mov_ax_imm(rom, pc, 0);
    emit_hd_xfer(rom, pc, false);
    bytes({0x81, 0x3E}); emit16(rom, pc, 0x7DFE); emit16(rom, pc, 0x4254); // cmp word [7DFEh], "TB"
    stop_if(0x75);
    emit8(rom, pc, 0xEA); emit16(rom, pc, 0x7C00); emit16(rom, pc, 0x0000);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

// Test 32: whole Hi-Res pictures, all three planes and eight colors. The first is three planes of different
// noise. For the second, a part of each plane is changed with byte and read-modify-write cycles at even and
// odd addresses, as drawing software does, and the palette is changed. Then a checksum of each plane as the
// CPU reads it.
static const uint8_t HIRES_PALETTE[2][8] = {{0x0, 0x9, 0x2, 0xB, 0x4, 0xD, 0x6, 0xF}, {0xC, 0x1, 0xA, 0x3, 0xE, 0x5, 0x7, 0x0}};
static const uint8_t HIRES_FILL[3] = {0x3C, 0xA5, 0x81};
constexpr int HIRES_LINES = 150;                    // Changed lines, from line 100 + 30 for each plane

static std::vector<uint8_t> build_hires_bios() {
    std::vector<uint8_t> rom(8192, 0xFF);
    size_t pc = 0;
    auto out8  = [&](uint16_t port, uint8_t v) { mov_dx_imm(rom, pc, port); mov_ax_imm(rom, pc, v); out_dx_al(rom, pc); };
    auto bytes = [&](std::initializer_list<uint8_t> v) { for (uint8_t x : v) emit8(rom, pc, x); };
    auto next_frame = [&]() { emit_wait_vretrace(rom, pc, false); emit_wait_vretrace(rom, pc, true); };
    auto palette = [&](int n) { for (int i = 0; i < 8; i++) out8(0x0180 + 2 * i, HIRES_PALETTE[n][i]); };
    cli(rom, pc);
    bytes({0xFC});                                  // cld
    out8(0x012C, 0x00); out8(0x0101, 0xC3); out8(0x012A, 0x00);
    mov_ax_imm(rom, pc, 0xE000); mov_es_ax(rom, pc); mov_ds_ax(rom, pc);
    bytes({0x31, 0xED});                            // xor bp, bp
    mov_bx_imm(rom, pc, 25173);
    for (int plane = 0; plane < 3; plane++) {
        out8(0x01A0, 0x30 | 1 << plane);
        mov_cx_imm(rom, pc, 0x4000);
        bytes({0x31, 0xFF, 0x89, 0xE8});            // xor di, di; mov ax, bp
        bytes({0xF7, 0xE3, 0x05}); emit16(rom, pc, 13849); // next: mul bx; add ax, 13849
        bytes({0xAB, 0xE2, 0xF8, 0x89, 0xC5});      // stosw; loop next; mov bp, ax
    }
    next_frame();
    palette(0);
    report_checkpoint(rom, pc, 1); next_frame();
    report_checkpoint(rom, pc, 0);
    for (int plane = 0; plane < 3; plane++) {
        out8(0x01A0, 0x30 | 1 << plane);
        bytes({0xBF}); emit16(rom, pc, (100 + 30 * plane) * 80 + 10 + plane); // mov di, first byte
        mov_cx_imm(rom, pc, HIRES_LINES);
        const size_t line = pc;
        bytes({0xC6, 0x05, HIRES_FILL[plane]});     // mov byte [di], fill
        bytes({0xF6, 0x55, 0x01});                  // not byte [di+1]
        bytes({0x80, 0x4D, 0x05, 0x18});            // or byte [di+5], 18h
        bytes({0x80, 0x65, 0x08, 0xE7});            // and byte [di+8], E7h
        bytes({0x81, 0x75, 0x0B, 0x0F, 0xF1});      // xor word [di+11], F10Fh
        bytes({0x83, 0xC7, 0x50, 0xE2}); emit8(rom, pc, static_cast<uint8_t>(line - (pc + 1))); // add di, 80; loop line
    }
    next_frame();
    palette(1);
    report_checkpoint(rom, pc, 2); next_frame();
    report_checkpoint(rom, pc, 0);
    for (int plane = 0; plane < 3; plane++) {
        out8(0x01A0, 0x30 | 1 << plane);
        mov_cx_imm(rom, pc, 0x4000);
        bytes({0x31, 0xF6, 0x31, 0xDB});            // xor si, si; xor bx, bx
        bytes({0xAD, 0xD1, 0xC3, 0x01, 0xC3, 0xE2, 0xF9}); // lodsw; rol bx, 1; add bx, ax; loop
        bytes({0x89, 0xD8}); report_ax(rom, pc);
    }
    report_checkpoint(rom, pc, 3);
    hlt(rom, pc);
    size_t rv = 0x1FF0;
    emit8(rom, rv, 0xEA); emit16(rom, rv, 0x0000); emit16(rom, rv, 0xFE00);
    return rom;
}

static uint16_t rol_sum(const uint8_t* p, size_t size) { // Checksum the ROMs above report
    uint16_t sum = 0;
    for (size_t i = 0; i < size; i += 2) sum = uint16_t((sum << 1 | sum >> 15) + (p[i] | p[i + 1] << 8));
    return sum;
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
    dut->hires_board    = 1;
    dut->floppy_fast    = 1;
    dut->speaker_mute   = 0;
    dut->monitor_sel    = 0;
    dut->ext_ram_rdata  = 0;
    dut->ext_ram_ack    = 0;
    dut->uart_rxd       = 1;
    dut->uart_cts_n     = 0;
    dut->uart_dsr_n     = 0;
    dut->uart_ri        = 1; // RI* inactive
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
    auto download = [&](const std::vector<uint8_t>& bios) {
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
    };
    download(build_test_bios());

    // 2. Mount a 10 MB virtual hard disk on drive 2 (for Tandy 2000HD test)
    dut->img_size    = 10485760ULL;
    dut->img_mounted = 0x4;
    tick();
    dut->img_mounted = 0;

    // 3. Mount a 720 KB (80x2x9x512) virtual floppy on drive 0
    dut->img_size    = 737280ULL;
    dut->img_mounted = 0x1;
    tick();
    dut->img_mounted = 0;

    // Virtual HD sector 0 data: starts with 0x55, 0xAA (little-endian 0xAA55)
    uint8_t hd_sec0[512];
    memset(hd_sec0, 0x33, sizeof(hd_sec0));
    hd_sec0[0] = 0x55;
    hd_sec0[1] = 0xAA;

    // Virtual Floppy A sector 0 data: starts with 0x42, 0x99 (little-endian 0x9942), ends with 0x77
    uint8_t fd_sec0[512];
    for (int i = 0; i < 512; i++) fd_sec0[i] = static_cast<uint8_t>(i & 0xFF);
    fd_sec0[0]   = 0x42;
    fd_sec0[1]   = 0x99;
    fd_sec0[511] = 0x77;

    // Tracking test results
    uint16_t last_cp        = 0;
    uint16_t val_ram        = 0;
    uint16_t val_ppi_rev    = 0;
    uint16_t val_hires_st   = 0;
    uint16_t val_cm_idle    = 0;
    uint16_t val_rtc_hdr    = 0;
    uint16_t val_rtc_hm     = 0;
    uint16_t val_rtc_md     = 0;
    uint16_t val_mouse_hdr  = 0;
    uint16_t val_mouse_dxy  = 0;
    uint16_t val_hdc_sig    = 0;
    uint16_t val_hdc_mr_sts = 0;
    uint16_t val_kbd_isr    = 0;
    uint16_t val_fdc_res    = 0;
    uint16_t val_fdc_word   = 0;
    uint16_t val_fdc_last   = 0;
    uint16_t val_crt_cur    = 0;
    uint16_t val_tmr[6]     = {}; // Timer 0 then Timer 1: {held low, after high, held low again}
    int      tmr_reports    = 0;
    bool     spkr_hi        = false;
    bool     spkr_lo        = false;
    bool     vga_white_pix  = false;
    bool     text_white_pix = false;
    bool     hires_off_red  = false; // Palette 08h seen with graphics off
    bool     color8_seen    = false; // Visible pixels scanned out while palette 08h = color 8
    bool     color8_lit     = false; // ...and any of them was not black
    struct MonSample { uint32_t rgb = 0; int pixels = 0; bool steady = true; };
    MonSample mon[4][16];           // Test 22: picture for each monitor setting and IRGB color
    int      mon_color      = -1;
    int      mon_start      = 0;
    bool     hires_off_leak = false; // Any other visible color seen with graphics off
    // Test 14: for 32 frames, scan lines 5 and 11 of the first 7 text cells as {line 5, line 11}
    constexpr int ATTR_CELLS = 7, ATTR_FRAMES = 32;
    std::vector<std::vector<uint16_t>> attr_frames;
    std::vector<uint16_t> attr_cells(ATTR_CELLS, 0);
    int      pix_x = 0, pix_y = 0;
    // Test 16: lit dots of each cell and scan line, first dot in bit 9, for 8 and 10 dots per character
    constexpr int SHAPE_CELLS = 19;
    static uint16_t shape_lit[2][SHAPE_CELLS][16] = {};
    int      shape_x = 0, shape_y = 0, shape_cp = -1;
    struct TimeoutProbe { int start, end; uint16_t data, irqs; };
    std::vector<TimeoutProbe> tmo;
    std::vector<uint16_t> rom_words;
    std::vector<uint8_t>  st3, printed;
    std::vector<uint16_t> lpr_reads;
    std::vector<int>      motor_marks;
    bool     kbd_injected   = false;
    bool     mouse_injected = false;
    // Keyboard event script, injected during the video tests after checkpoint 0x000B
    struct KeyEv { bool press; uint16_t key; }; // key = {ext, PS/2 set-2 code}
    const std::vector<KeyEv> kbd_script = {
        {false, 0x01C},                                                 // A up
        {true, 0x058}, {true, 0x058}, {false, 0x058},                   // Caps tapped, with a typematic repeat
        {true, 0x058}, {false, 0x058},                                  // Caps tapped again
        {true, 0x077}, {false, 0x077},                                  // Num Lock on
        {true, 0x05D}, {false, 0x05D},                                  // \ with Num Lock on
        {true, 0x012}, {true, 0x05D}, {false, 0x012}, {false, 0x05D},   // | with Shift released first
        {true, 0x077}, {false, 0x077},                                  // Num Lock off
        {true, 0x00E}, {false, 0x00E},                                  // `
        {true, 0x059}, {true, 0x00E}, {false, 0x00E}, {false, 0x059},   // ~ with Num Lock off
        {true, 0x177},                                                  // Pause (PS/2 sends no release)
    };
    const std::vector<uint8_t> exp_locks = {0x9E, 0x3A, 0xBA, 0x45};
    const std::vector<uint8_t> exp_syms  = {0xC5, 0x47, 0x45, 0xC7, 0x2A, 0x4B, 0xAA, 0xCB, 0xC5,
                                            0x50, 0xD0, 0x36, 0x45, 0x48, 0xC5, 0xC8, 0xB6};
    const std::vector<uint8_t> exp_break = {0x54, 0xD4};
    std::vector<uint8_t> kbd_codes; // Everything the ISR read after the first 'A'
    size_t   kbd_next       = 0;
    int      kbd_next_cyc   = 0;
    int      sd_serving     = 0; // bitmask 1=fd0, 4=hd2, 8=hd3
    bool     sd_writing     = false, sd_sample = false;
    size_t   sd_base        = 0;
    std::vector<uint32_t> hd2_log;           // Drive 1 transfers: LBA, bit 31 = write
    std::vector<uint8_t>  hd2_sts;
    int      hd2_wr_bytes   = 0, hd2_wr_bad = 0, hd1_writes = 0;
    int      hd2_mount      = 0;
    // Printer output files, 3 sectors each: [0] = file 1, [1] = file 2, [2] = file 3 (read-only)
    std::vector<uint8_t> lpr_files[3];
    for (auto& f : lpr_files) f.assign(1536, 0);
    lpr_files[0][5] = 'x';
    int      lpr_mounted = 0, lpr_mount = -1;
    std::vector<int>     lpr_writes;         // File * 16 + sector
    std::vector<uint8_t> lpr_sts;
    bool     obs_odd = false, obs_word = false;
    int      obs_rd = -1, obs_dma = 0;
    int      sd_byte_idx    = 0;

    const int MAX_CYCLES = 300000000;
    for (int cyc = 0; cyc < MAX_CYCLES; cyc++) {
        tick();

        // Virtual SD card handler for Floppy A (drive 0) and HDC (drives 2 and 3)
        if (!sd_serving && (dut->sd_rd & 0x1)) {
            sd_serving  = 0x1;
            sd_byte_idx = 0;
            dut->sd_ack = 0x1;
        } else if (!sd_serving && (dut->sd_rd & 0x4)) {
            sd_serving  = 0x4;
            sd_byte_idx = 0;
            dut->sd_ack = 0x4;
        } else if (!sd_serving && ((dut->sd_rd | dut->sd_wr) & 0x8)) {
            sd_serving  = 0x8;
            sd_byte_idx = 0;
            sd_writing  = (dut->sd_wr & 0x8) != 0;
            sd_sample   = false;
            hd2_log.push_back(dut->sd_lba3 | (sd_writing ? 0x80000000U : 0));
            dut->sd_ack = 0x8;
        } else if (sd_serving == 0x8 && sd_writing) {
            if (sd_byte_idx == 512) {
                dut->sd_ack = 0;
                sd_serving  = 0;
            } else if (!sd_sample) {
                dut->sd_buff_addr = sd_byte_idx;
                sd_sample = true;
            } else {
                hd2_wr_bytes++;
                if (dut->sd_buff_din3 != 0xC3) hd2_wr_bad++;
                sd_byte_idx++;
                sd_sample = false;
            }
        } else if (!sd_serving && lpr_mounted && ((dut->sd_rd | dut->sd_wr) & 0x10)) {
            sd_serving  = 0x10;
            sd_byte_idx = 0;
            sd_writing  = (dut->sd_wr & 0x10) != 0;
            sd_sample   = false;
            sd_base     = dut->sd_lba4 * 512;
            if (sd_writing) lpr_writes.push_back(lpr_mounted * 16 + static_cast<int>(dut->sd_lba4));
            dut->sd_ack = 0x10;
        } else if (sd_serving == 0x10 && sd_writing) {
            if (sd_byte_idx == 512) {
                dut->sd_ack = 0;
                sd_serving  = 0;
            } else if (!sd_sample) {
                dut->sd_buff_addr = sd_byte_idx;
                sd_sample = true;
            } else {
                if (sd_base + sd_byte_idx < 1536) lpr_files[lpr_mounted - 1][sd_base + sd_byte_idx] = dut->sd_buff_din4;
                sd_byte_idx++;
                sd_sample = false;
            }
        } else if (sd_serving) {
            if (sd_byte_idx < 512) {
                dut->sd_buff_addr = sd_byte_idx;
                dut->sd_buff_dout = (sd_serving == 0x1) ? fd_sec0[sd_byte_idx]
                                  : (sd_serving == 0x8) ? 0xD5
                                  : (sd_serving == 0x10) ? lpr_files[lpr_mounted - 1][(sd_base + sd_byte_idx) % 1536] : hd_sec0[sd_byte_idx];
                dut->sd_buff_wr   = 1;
                sd_byte_idx++;
            } else {
                dut->sd_buff_wr = 0;
                dut->sd_ack     = 0;
                sd_serving      = 0;
            }
        }

        if (last_cp >= 0x000B && kbd_next < kbd_script.size() && cyc >= kbd_next_cyc) {
            const KeyEv& ev = kbd_script[kbd_next++];
            dut->ps2_key = ((dut->ps2_key ^ (1 << 10)) & (1 << 10)) | (ev.press ? (1 << 9) : 0) | ev.key;
            kbd_next_cyc = cyc + 8000;
        }

        // Observe AC-coupled speaker PCM toggle
        if (dut->lpr_valid) printed.push_back(dut->lpr_data);

        int16_t pcm_s = static_cast<int16_t>(dut->audio_l);
        if (pcm_s > 0) spkr_hi = true;
        if (pcm_s < 0) spkr_lo = true;

        // Observe Hi-Res white pixel output (before checkpoint 0x000C) and Text-mode white pixel output (after 0x000C)
        if (dut->ce_pix && dut->vga_de &&
            dut->vga_r == 0xFF && dut->vga_g == 0xFF && dut->vga_b == 0xFF) {
            if (last_cp < 0x000C)
                vga_white_pix = true;
            else if (last_cp == 0x000C)
                text_white_pix = true;
        }
        if (last_cp == 0x000D && dut->ce_pix && dut->vga_de) {
            if (dut->vga_r == 0xFF && dut->vga_g == 0x55 && dut->vga_b == 0x55)
                hires_off_red = true;
            else
                hires_off_leak = true;
        }
        if (last_cp == 0x000E && dut->ce_pix && dut->vga_de) {
            color8_seen = true;
            if (dut->vga_r || dut->vga_g || dut->vga_b)
                color8_lit = true;
        }

        if (dut->ce_pix && last_cp == 0x0010) {
            if (dut->vga_de) {
                const int cell = pix_x / 8;
                if ((pix_y == 5 || pix_y == 11) && cell < ATTR_CELLS && dut->vga_r)
                    attr_cells[cell] |= static_cast<uint16_t>(0x80 >> (pix_x % 8)) << (pix_y == 5 ? 8 : 0);
                pix_x++;
            } else if (pix_x) {
                pix_x = 0;
                pix_y++;
            } else if (dut->vga_vblank && pix_y) {
                attr_frames.push_back(attr_cells);
                attr_cells.assign(ATTR_CELLS, 0);
                pix_y = 0;
            }
        }

        if (last_cp != shape_cp) { shape_cp = last_cp; shape_x = shape_y = 0; }
        if (dut->ce_pix && (last_cp == 0x0012 || last_cp == 0x0013)) {
            const int wide = (last_cp == 0x0013), dots = wide ? 10 : 8;
            if (dut->vga_de) {
                if (shape_y < 16 && shape_x < SHAPE_CELLS * dots && dut->vga_r)
                    shape_lit[wide][shape_x / dots][shape_y] |= 0x200 >> (shape_x % dots);
                shape_x++;
            } else if (shape_x) {
                shape_x = 0;
                shape_y++;
            }
        }

        // Test 22: 1,000 clocks per monitor setting, ignoring the first 50 after each change. The palette
        // is written just before the port 0x036E report, so only the first pass is sampled
        if (mon_color >= 0) {
            const int t = cyc - mon_start;
            if (last_cp == 0x0014 && dut->ce_pix && dut->vga_de && t < 3000 && t % 1000 >= 50) {
                const uint32_t rgb = (dut->vga_r << 16) | (dut->vga_g << 8) | dut->vga_b;
                MonSample& m = mon[dut->monitor_sel][mon_color];
                if (m.pixels++ == 0) m.rgb = rgb;
                else if (m.rgb != rgb) m.steady = false;
            }
            dut->monitor_sel = (last_cp == 0x0014) ? (t / 1000) % 3 : 0;
        }

        if (dut->sd_wr & 0x4) hd1_writes++;
        dut->img_mounted = 0;
        if (hd2_mount) {
            hd2_mount        = 0;
            dut->img_size    = 21411840ULL;
            dut->img_mounted = 0x8;
        }
        if (lpr_mount >= 0) {
            lpr_mounted       = lpr_mount;
            lpr_mount         = -1;
            dut->img_size     = lpr_mounted ? 1536 : 0;
            dut->img_readonly = (lpr_mounted == 3);
            dut->img_mounted  = 0x10;
        }
        if (dut->dbg_io_rd) {
            if ((dut->dbg_bus_addr & 0xFFFF) == 0x027C) obs_rd = dut->dbg_bus_data;
            if ((dut->dbg_bus_addr & 0xFFFF) == 0x0080) obs_dma++;
        }

        // Observe debug I/O writes from test BIOS
        if (dut->dbg_io_wr) {
            uint16_t port = dut->dbg_bus_addr & 0xFFFF;
            uint16_t data = dut->dbg_bus_data;
            if (port == 0x0370) {
                last_cp = data;
                printf("[cyc %6d] Checkpoint 0x%04X\n", cyc, data);
                if (data == 0x0008 && !kbd_injected) {
                    // Inject PS/2 key press 'A' (Set-2 0x1C -> Tandy 2000 0x1E)
                    dut->ps2_key = (1 << 10) | (1 << 9) | 0x1C;
                    kbd_injected = true;
                }
            } else if (port == 0x0372) {
                switch (last_cp) {
                    case 0x0001: val_ram      = data; break;
                    case 0x0002: val_ppi_rev  = data; break;
                    case 0x0004: val_hires_st = data; break;
                    case 0x0005: val_rtc_hdr  = data; break;
                    case 0x0006: val_hdc_sig  = data; break;
                    case 0x0009: val_fdc_res  = data; break;
                    case 0x000A: val_fdc_word = data; break;
                    case 0x000B: val_crt_cur  = data; break;
                    default: break;
                }
            } else if (port == 0x0374) {
                if (last_cp < 0x000B)
                    val_kbd_isr = data;
                else
                    kbd_codes.push_back(data & 0xFF);
                printf("[cyc %6d] Keyboard ISR received scancode 0x%02X\n", cyc, data & 0xFF);
            } else if (port == 0x0376) {
                val_fdc_last = data;
            } else if (port == 0x0378) {
                val_hdc_mr_sts = data & 0xFF;
            } else if (port == 0x037A) {
                val_cm_idle = data;
            } else if (port == 0x037C) {
                val_rtc_hm = data;
            } else if (port == 0x037E) {
                val_rtc_md = data;
            } else if (port == 0x0360) {
                val_mouse_hdr = data;
            } else if (port == 0x0362) {
                val_mouse_dxy = data;
            } else if (port == 0x034C) {
                lpr_mount = data & 0xFF;
            } else if (port == 0x034E) {
                lpr_sts.push_back(data & 0xFF);
            } else if (port == 0x0350) {
                obs_word = dut->dbg_io_word && data == 0x125A;
            } else if (port == 0x0351) {
                obs_odd = !dut->dbg_io_word && data == 0x005A;
            } else if (port == 0x0352) {
                hd2_mount = 1;
            } else if (port == 0x0354) {
                hd2_sts.push_back(data & 0xFF);
            } else if (port == 0x0356) {
                lpr_reads.push_back(data);
            } else if (port == 0x035C) {
                st3.push_back(data & 0xFF);
            } else if (port == 0x035E) {
                motor_marks.push_back(cyc);
            } else if (port == 0x0358) {
                dut->ram_size_sel = data & 7;
            } else if (port == 0x035A) {
                rom_words.push_back(data);
            } else if (port == 0x0368) {
                tmo.push_back({cyc, 0, 0, 0});
            } else if (port == 0x036A && !tmo.empty()) {
                tmo.back().end  = cyc;
                tmo.back().data = data;
            } else if (port == 0x036C && !tmo.empty()) {
                tmo.back().irqs = data;
            } else if (port == 0x036E) {
                mon_color = data & 0xF;
                mon_start = cyc;
            } else if (port == 0x0366) {
                if (tmr_reports < 6) val_tmr[tmr_reports] = data;
                tmr_reports++;
            } else if (port == 0x0364 && !mouse_injected) {
                // Inject PS/2 mouse motion: dx=+10, ps2_dy=-5 (Tandy dy=+5), buttons=0
                dut->ps2_mouse = (1U << 24) | (0xFBU << 16) | (0x0AU << 8) | (1U << 5);
                mouse_injected = true;
            }
        }

        if (last_cp == 0x0015) {
            break;
        }
    }

    int fails = 0;
    auto check = [&](const char* name, bool ok, uint32_t got, uint32_t exp) {
        printf("  %-38s : %s (got=0x%X, exp=0x%X)\n", name, ok ? "PASS" : "FAIL", got, exp);
        if (!ok) fails++;
    };

    printf("\n=== Tandy 2000 Full-System Simulation Results ===\n");
    check("BIOS boot & final checkpoint",       last_cp == 0x0015,      last_cp,      0x0015);
    check("System RAM R/W (0xA55A)",            val_ram == 0xA55A,      val_ram,      0xA55A);
    check("8255A PPI PCB rev (0x03)",           val_ppi_rev == 0x0003,  val_ppi_rev,  0x0003);
    check("8253 PIT speaker PCM toggle",        spkr_hi && spkr_lo,     spkr_hi && spkr_lo, 1);
    for (int t = 0; t < 2; t++) {
        const uint16_t* v = &val_tmr[t * 3];
        const bool reported = (tmr_reports == 6);
        check(t ? "80186 Timer 1 held while TMRIN1 low" : "80186 Timer 0 held while TMRIN0 low",
              reported && v[0] == 0, v[0], 0);
        check(t ? "80186 Timer 1 counts, then holds" : "80186 Timer 0 counts, then holds",
              reported && v[1] > v[0] && v[2] == v[1], v[2], v[1]);
    }
    check("Hi-Res board status (0x02)",         val_hires_st == 0x0002, val_hires_st, 0x0002);
    check("Hi-Res 3-plane white VGA pixel",     vga_white_pix,          vga_white_pix, 1);
    check("Clock/Mouse idle status (0x70)",     val_cm_idle == 0x0070,  val_cm_idle,  0x0070);
    check("Clock/Mouse RTC header ('R')",       val_rtc_hdr == 0x0052,  val_rtc_hdr,  0x0052);
    check("Clock/Mouse RTC HR:MIN (0x1430)",    val_rtc_hm == 0x1430,   val_rtc_hm,   0x1430);
    check("Clock/Mouse RTC MON:DAY (0x0720)",   val_rtc_md == 0x0720,   val_rtc_md,   0x0720);
    check("Clock/Mouse motion header ('M')",    val_mouse_hdr == 0x004D, val_mouse_hdr, 0x004D);
    check("Clock/Mouse motion dx/dy (0x0A05)",  val_mouse_dxy == 0x0A05, val_mouse_dxy, 0x0A05);
    check("WD1010 HDC sector 0 read (0xAA55)",  val_hdc_sig == 0xAA55,  val_hdc_sig,  0xAA55);
    check("WD1010 HDC master reset (0x50)",     val_hdc_mr_sts == 0x0050, val_hdc_mr_sts, 0x0050);
    check("Cascaded PIC1 KBD ISR (0x1E)",       val_kbd_isr == 0x001E,  val_kbd_isr,  0x001E);
    check("8272A FDC DMA0+FLDTC result (0x0200)", val_fdc_res == 0x0200, val_fdc_res, 0x0200);
    check("8272A FDC DMA0 word 0 (0x9942)",     val_fdc_word == 0x9942, val_fdc_word, 0x9942);
    check("8272A FDC DMA0 byte 511 (0x77)",     val_fdc_last == 0x0077, val_fdc_last, 0x0077);
    check("CRT9007 cursor R18/R19 (0x1205)",    val_crt_cur == 0x1205,  val_crt_cur,  0x1205);
    check("CRT9007 text glyph white VGA pixel", text_white_pix,         text_white_pix, 1);
    check("Hi-Res graphics off -> palette 08h",  hires_off_red && !hires_off_leak, hires_off_red && !hires_off_leak, 1);
    check("IRGB color 8 is black",               color8_seen && !color8_lit, color8_seen && !color8_lit, 1);


    // Each access must take the expected time and raise the expected number of interrupts so far
#ifdef PACED
    const int ISR_US = 30; // The interrupt handler runs within the measured time: about 200 clocks at 8 MHz
    const int RUN_US = 5;  // Fetching the instructions around the access from the ROM, 3 wait states
#else
    const int ISR_US = 0;
    const int RUN_US = 3;
#endif
    auto tmo_check = [&](const char* name, size_t i, bool timed_out, uint16_t data, uint16_t irqs) {
        const TimeoutProbe p = (i < tmo.size()) ? tmo[i] : TimeoutProbe{0, 0, 0, 0xFFFF};
        const int us = (p.end - p.start) / 56;
        const bool ok = (timed_out ? (us >= 99 && us <= 103 + ISR_US) : (us >= 0 && us <= RUN_US)) &&
                        p.data == data && p.irqs == irqs && tmo.size() == 6;
        check(name, ok, us, timed_out ? 100 : 0);
        if (!ok) printf("    data 0x%04X (exp 0x%04X), interrupts %u (exp %u)\n", p.data, data, p.irqs, irqs);
    };
    tmo_check("Bus timeout: empty memory read (us)",  0, true,  0xFFFF, 1);
    tmo_check("Bus timeout: empty memory write (us)", 1, true,  0x5AA5, 2);
    tmo_check("Bus timeout: empty port read (us)",    2, true,  0xFFFF, 3);
    tmo_check("Bus timeout: empty port write (us)",   3, true,  0x5AA5, 4);
    tmo_check("No timeout in PCS6* port range",       4, false, 0xFFFF, 4);
    tmo_check("No timeout in fitted RAM",             5, false, 0x5AA5, 4);

    // The added words must also keep the ROM's even/odd byte checksums unchanged
    const std::vector<uint16_t> rom_768 = {0x0C03, 0x10D7, 0x0000, 0x0000};
    const std::vector<uint16_t> rom_896 = {0x0E03, 0x10D7, 0x10DB, 0xEE25};
    const bool got8 = (rom_words.size() == 8);
    check("Boot ROM page table unchanged at 768 KB",
          got8 && std::equal(rom_768.begin(), rom_768.end(), rom_words.begin()), got8 ? rom_words[0] : 0, rom_768[0]);
    check("Boot ROM page table extended at 896 KB",
          got8 && std::equal(rom_896.begin(), rom_896.end(), rom_words.begin() + 4), got8 ? rom_words[6] : 0, rom_896[2]);
    int sum_even = 0, sum_odd = 0;
    for (size_t i = 0; got8 && i < 4; i++) {
        sum_even += (rom_words[4 + i] & 0xFF) - (rom_words[i] & 0xFF);
        sum_odd  += (rom_words[4 + i] >> 8) - (rom_words[i] >> 8);
    }
    check("Boot ROM checksum unchanged at 896 KB", got8 && !(sum_even & 0xFF) && !(sum_odd & 0xFF), sum_even & 0xFF, 0);

    // ST3 = {FT, WP, RDY, T0, motor on, HD, US}. The test build shortens the 32 ms motor step to 2000 clocks.
    const bool got_st3 = (st3.size() == 4), got_marks = (motor_marks.size() == 6);
    check("Floppy motor off before first command", got_st3 && st3[0] == 0x30, got_st3 ? st3[0] : 0, 0x30);
    check("Floppy motor on after a read",          got_st3 && st3[1] == 0x38, got_st3 ? st3[1] : 0, 0x38);
    check("Floppy motor on seen from drive 1",     got_st3 && st3[2] == 0x19, got_st3 ? st3[2] : 0, 0x19);
    check("Floppy motor stops during FDC reset",   got_st3 && st3[3] == 0x30, got_st3 ? st3[3] : 0, 0x30);
    static const int motor_steps[3] = {1 + 94, 15 + 94, 16 + 94}; // Head Unload Time + 3 s
    static const char* const motor_names[3] = {"Floppy motor run-on, HUT 1 (steps)", "Floppy motor run-on, HUT 15 (steps)",
                                               "Floppy motor run-on, HUT 0 (steps)"};
    for (int i = 0; i < 3; i++) {
        const int steps = got_marks ? (motor_marks[2 * i + 1] - motor_marks[2 * i]) / 2000 : 0;
        check(motor_names[i], steps >= motor_steps[i] - 1 && steps <= motor_steps[i] + 1, steps, motor_steps[i]);
    }

    const uint8_t hd2_exp[7] = {0x11, 0x50, 0xD5, 0x51, 0x10, 0x11, 0x50};
    static const char* const hd2_names[7] = {"No second hard disk: not ready", "Second hard disk ready",
                                             "Second hard disk read data", "Drive 0 keeps its own geometry",
                                             "Drive 0 error: ID not found", "Drive 3 is never ready",
                                             "Second hard disk write status"};
    for (size_t i = 0; i < 7; i++) {
        int got = (hd2_sts.size() == 7) ? hd2_sts[i] : -1;
        check(hd2_names[i], got == hd2_exp[i], got, hd2_exp[i]);
    }
    const std::vector<uint32_t> hd2_lbas = {(400 * 4 + 1) * 17 + 1, 0x80000000U | (5 * 4 * 17 + 2)};
    check("Second hard disk sectors accessed", hd2_log == hd2_lbas, static_cast<int>(hd2_log.size()), 2);
    check("Second hard disk bytes written", hd2_wr_bytes == 512 && hd2_wr_bad == 0 && hd1_writes == 0,
          hd2_wr_bytes - hd2_wr_bad, 512);
    check("Bus log: odd byte port", obs_odd, obs_odd, 1);
    check("Bus log: 16-bit write", obs_word, obs_word, 1);
    check("Bus log: read data", obs_rd == 0x28, obs_rd, 0x28);
    check("Bus log: DMA port cycles", obs_dma == 512, obs_dma, 512);

    // Printer port reads: Port C, Port B, interrupt count, then Port C, Port B, Port C around a polled byte.
    // The very first byte is the strobe from Test 2 selecting Mode 0, 0xFF the one from selecting it again.
    const std::vector<uint16_t> lpr_exp = {0x81, 0x38, 5, 0x01, 0xB8, 0x81};
    static const char* const lpr_names[6] = {"8255A Mode 1 status, buffer empty", "Printer ready",
                                             "Printer interrupts for 4 bytes", "8255A Mode 1 status, buffer full",
                                             "Printer busy", "8255A Mode 1 status, acknowledged"};
    for (size_t i = 0; i < 6; i++) {
        int got = (lpr_reads.size() == 6) ? lpr_reads[i] : 0xFFFF;
        if (i != 2) got &= 0xFF;
        check(lpr_names[i], lpr_reads.size() == 6 && got == lpr_exp[i], got, lpr_exp[i]);
    }
    if (printed.size() > 8) printed.resize(8); // Test 21 prints more
    const std::vector<uint8_t> print_exp = {0xFF, 'H', 'i', '!', '\n', 'P', 0xFF, 'Q'};
    check("Printed bytes (count)", printed == print_exp, static_cast<int>(printed.size()), static_cast<int>(print_exp.size()));
    if (printed != print_exp) {
        printf("    printed:");
        for (uint8_t c : printed) printf(" %02X", c);
        printf("\n");
    }

    // Printer output file
    const uint8_t lpr_sts_exp[5] = {0xB8, 0xE8, 0x38, 0xE8, 0x38};
    static const char* const lpr_sts_names[5] = {"Printer busy while file is searched", "Printer file full: paper out",
                                                 "Printer ready with a new file", "Printer file read-only: paper out",
                                                 "Printer ready without a file"};
    for (size_t i = 0; i < 5; i++) {
        int got = (lpr_sts.size() == 5) ? lpr_sts[i] : -1;
        check(lpr_sts_names[i], got == lpr_sts_exp[i], got, lpr_sts_exp[i]);
    }
    std::string file1(1536, '\0'), file2(1536, '\0');
    file1[5] = 'x';
    file1.replace(512, 3, 3, 'A'); file1.replace(515, 509, 509, 'B'); file1.replace(1024, 512, 512, 'C');
    file2[0] = 'D'; file2[1] = 'E';
    bool file1_ok = std::string(lpr_files[0].begin(), lpr_files[0].end()) == file1;
    bool file2_ok = std::string(lpr_files[1].begin(), lpr_files[1].end()) == file2;
    check("Printer file 1 contents",            file1_ok, file1_ok, 1);
    check("Printer file 2 contents",            file2_ok, file2_ok, 1);
    if (!file2_ok) {
        printf("    file 2 starts:");
        for (int i = 0; i < 8; i++) printf(" %02X", lpr_files[1][i]);
        printf("\n");
    }
    // Idle save of sector 1, sectors 1 and 2 when full, then the new file
    const std::vector<int> lpr_writes_exp = {0x11, 0x11, 0x12, 0x20};
    check("Printer file sector writes", lpr_writes == lpr_writes_exp, static_cast<int>(lpr_writes.size()), 4);

    // Every frame of a cell must show 'on' or 'off', and 'off' must appear exactly n_off times
    auto attr_check = [&](const char* name, int cell, int style, uint16_t on, uint16_t off, int n_off) {
        int bad = (static_cast<int>(attr_frames.size()) == ATTR_FRAMES) ? 0 : 1, offs = 0;
        for (size_t f = 0; f < attr_frames.size(); f++) {
            if (style >= 0 && static_cast<int>(f % 4) != style) continue;
            const uint16_t v = attr_frames[f][cell];
            if (v == on) continue;
            if (v == off) offs++; else bad++;
        }
        check(name, !bad && offs == n_off, offs, n_off);
    };
    attr_check("CRT9021 normal character",            0, -1, 0x1010, 0x1010, 0);
    attr_check("CRT9021 underline (scan line 11)",    1, -1, 0x10FF, 0x10FF, 0);
    attr_check("CRT9021 reverse underline",           2, -1, 0xEF00, 0xEF00, 0);
    attr_check("CRT9021 blank hides underline",       3, -1, 0x0000, 0x0000, 0);
    attr_check("CRT9021 blink (off 8 of 32)",         4, -1, 0x1010, 0x0000, 8);
    attr_check("CRT9021 blink underline",             5, -1, 0x10FF, 0x0000, 8);
    // Cursor cell also has BLINK set: ignored under a blinking cursor, active under a steady one
    attr_check("CRT9021 cursor: blinking underline",  6,  0, 0x10FF, 0x1010, 4);
    attr_check("CRT9021 cursor: steady underline",    6,  1, 0x10FF, 0x00FF, 2);
    attr_check("CRT9021 cursor: blinking block",      6,  2, 0xEFEF, 0x1010, 4);
    attr_check("CRT9021 cursor: steady block",        6,  3, 0xEFEF, 0xFFFF, 2);

    // Datasheet Tables 2 and 3 as {first line, last line, first dot, last dot}; dots 8-9 are backfill
    static const int shapes[2][8][4] = {
        {{9, 15, 4, 9}, {6, 8, 4, 9}, {3, 5, 4, 9}, {0, 2, 4, 9},   // Wide D0-D3
         {9, 15, 0, 3}, {6, 8, 0, 3}, {3, 5, 0, 3}, {0, 2, 0, 3}},  // Wide D4-D7
        {{0, 5, 4, 4}, {6, 15, 4, 4}, {5, 5, 0, 4}, {5, 5, 4, 9},   // Thin D0-D3
         {0, 0, 0, 9}, {11, 11, 0, 9}, {0, 15, 8, 9}, {0, 15, 0, 0}}}; // Thin D4-D7
    auto shape_bad = [&](int wide, int cell, const int* box, bool reverse) { // Wrong scan lines in a cell
        const uint16_t all = wide ? 0x3FF : 0x3FC;
        int bad = 0;
        for (int y = 0; y < 16; y++) {
            uint16_t want = 0;
            for (int x = 0; box && x < 10; x++)
                if (y >= box[0] && y <= box[1] && x >= box[2] && x <= box[3]) want |= 0x200 >> x;
            if (reverse) want = ~want;
            if (shape_lit[wide][cell][y] != (want & all)) bad++;
        }
        return bad;
    };
    for (int wide = 0; wide < 2; wide++) {
        int bad_wide = 0, bad_thin = 0, bad_char = 0;
        for (int bit = 0; bit < 8; bit++) {
            bad_wide += shape_bad(wide, bit, shapes[0][bit], false);
            bad_thin += shape_bad(wide, 8 + bit, shapes[1][bit], false);
        }
        const int bad_attr = shape_bad(wide, 16, shapes[0][7], true) + shape_bad(wide, 17, nullptr, false);
        for (int y = 0; y < 16; y++)
            if (shape_lit[wide][18][y] != (wide ? 0x203 : 0x200)) bad_char++;
        check(wide ? "CRT9021 wide graphics, 10 dots" : "CRT9021 wide graphics, 8 dots", !bad_wide, bad_wide, 0);
        check(wide ? "CRT9021 thin graphics, 10 dots" : "CRT9021 thin graphics, 8 dots", !bad_thin, bad_thin, 0);
        check(wide ? "CRT9021 graphics attributes, 10 dots" : "CRT9021 graphics attributes, 8 dots", !bad_attr, bad_attr, 0);
        check(wide ? "CRT9021 character backfill, 10 dots" : "CRT9021 character, 8 dots", !bad_char, bad_char, 0);
    }

    std::vector<uint8_t> kbd_exp = exp_locks;
    kbd_exp.insert(kbd_exp.end(), exp_syms.begin(), exp_syms.end());
    kbd_exp.insert(kbd_exp.end(), exp_break.begin(), exp_break.end());
    auto kbd_section = [&](size_t at, size_t n) { // Codes at..at+n-1 match the expected list
        for (size_t i = at; i < at + n; i++)
            if (i >= kbd_codes.size() || kbd_codes[i] != kbd_exp[i]) return false;
        return true;
    };
    const bool ok_locks = kbd_section(0, exp_locks.size());
    const bool ok_syms  = kbd_section(exp_locks.size(), exp_syms.size());
    const bool ok_break = kbd_section(exp_locks.size() + exp_syms.size(), exp_break.size()) &&
                          kbd_codes.size() == kbd_exp.size();
    check("Keyboard CAPS/NUM LOCK latch",        ok_locks, ok_locks, 1);
    check("Keyboard \\ | ` ~ keys",              ok_syms,  ok_syms,  1);
    check("Keyboard BREAK make + break",         ok_break, ok_break, 1);
    if (!ok_locks || !ok_syms || !ok_break) {
        printf("    codes:");
        for (uint8_t c : kbd_codes) printf(" %02X", c);
        printf("\n");
    }

    // Expected colors, worked out here from the IRGB value; the tints may be off by rounding
    const char* mon_names[3] = {"Monitor: color", "Monitor: green", "Monitor: amber"};
    for (int sel = 0; sel < 3; sel++) {
        int good = 0;
        for (int c = 0; c < 16; c++) {
            const double half = (c & 8) ? 85 : 0;
            double rgb[3] = {((c & 4) ? 170 : 0) + half, ((c & 2) ? 170 : 0) + half, ((c & 1) ? 170 : 0) + half};
            if (c == 8) rgb[0] = rgb[1] = rgb[2] = 0;
            const double y = 0.30 * rgb[0] + 0.586 * rgb[1] + 0.114 * rgb[2];
            if (sel == 1) { rgb[0] = y * 0.078; rgb[1] = y; rgb[2] = y * 0.157; }
            if (sel == 2) { rgb[0] = y; rgb[1] = y * 0.69; rgb[2] = y * 0.0627; }
            const MonSample& m = mon[sel][c];
            bool ok = m.pixels >= 100 && m.steady;
            for (int i = 0; i < 3; i++) {
                const double off = rgb[i] - ((m.rgb >> (16 - 8 * i)) & 0xFF);
                if (off > 4 || off < -4 || (sel == 0 && off != 0)) ok = false;
            }
            if (ok) good++;
            else printf("    monitor %d color %X: %06X, %d pixels, steady=%d\n", sel, c, m.rgb, m.pixels, m.steady);
        }
        check(mon_names[sel], good == 16, good, 16);
    }

    // Test 23: Hi-Res board removed (pass 0) and installed (pass 1)
    // on the CM-1, then again on the VM-1
    for (int run = 0; run < 4; run++) {
        const int  board = run & 1;
        const bool vm1   = run >= 2;
        const uint32_t MIXED = 0xFFFFFFFF;
        uint32_t color[8][4] = {};
        uint32_t status = 0xDEAD, data = 0xDEAD;
        int cp = 0, start = 0, wait = 0, x = 0, y = 0;
        dut->monitor_sel = vm1 ? 3 : 0;
        dut->hires_board = board;
        download(build_board_bios(board != 0));
        for (int cyc = 0; cyc < 120000000 && cp < 6; cyc++) {
            tick();
            if (dut->ce_pix && dut->vga_de) {
                if (y < 16 && x < 32) {
                    const uint32_t rgb = (dut->vga_r << 16) | (dut->vga_g << 8) | dut->vga_b;
                    uint32_t& c = color[cp][x / 8];
                    if (x % 8 == 0 && y == 0) c = rgb;
                    else if (c != rgb) c = MIXED;
                }
                x++;
            } else if (dut->ce_pix && x) {
                x = 0;
                y++;
            }
            if (!dut->dbg_io_wr) continue;
            switch (dut->dbg_bus_addr & 0xFFFF) {
                case 0x0370: cp = dut->dbg_bus_data & 7; x = y = 0; break;
                case 0x0372: status = dut->dbg_bus_data; break;
                case 0x0368: start = cyc; break;
                case 0x036A: wait = cyc - start; data = dut->dbg_bus_data; break;
                default: break;
            }
            if (cp == 1) dut->hires_board = !board; // Must have no effect until the next reset
        }
        const std::string who = std::string(vm1 ? "VM-1, " : "") + (board ? "Hi-Res board in: " : "Hi-Res board out: ");
        auto cells = [&](const char* name, int f, std::vector<uint32_t> want) {
            int good = 0;
            for (int i = 0; i < 4; i++) good += (color[f][i] == want[i]);
            check((who + name).c_str(), cp == 6 && good == 4, good, 4);
            if (good != 4) printf("    %06X %06X %06X %06X\n", color[f][0], color[f][1], color[f][2], color[f][3]);
        };
        if (vm1) {
            // Text in half and full intensity, whatever the palette holds. Plane 0 in half intensity
            const uint32_t HALF = 0x0CAA1A, FULL = 0x12FF26;
            if (board) {
                cells("text beside graphics",     1, {HALF, FULL, 0, 0});
                cells("text on both",             2, {HALF, FULL, 0, 0});
                cells("text from expansion bus",  3, {HALF, FULL, 0, 0});
                cells("graphics is plane 0",      4, {HALF, 0, HALF, 0});
                cells("graphics off",             5, {0, 0, 0, 0});
            } else {
                cells("text",                     2, {HALF, FULL, 0, 0});
                cells("VIDOUTS=0 is blank",       3, {0, 0, 0, 0});
            }
            continue;
        }
        check((who + "status").c_str(), status == (board ? 0x02u : 0xFFu), status, board ? 0x02 : 0xFF);
        check((who + "E0000h memory").c_str(),
              data == (board ? 0xA55Au : 0xFFFFu) && (wait > 5000) == !board, data, board ? 0xA55A : 0xFFFF);
        if (board) {
            cells("graphics, no text",  1, {0xFF5555, 0x00AA00, 0xFF5555, 0x00AA00});
            cells("graphics, VIDOUTS=0", 4, {0xFF5555, 0x00AA00, 0xFF5555, 0x00AA00});
            cells("graphics off",       5, {0x0000AA, 0x0000AA, 0x0000AA, 0x0000AA});
            cells("palette text",       2, {0xFF5555, 0xFFFF55, 0x0000AA, 0x00AA00});
            cells("VIDOUTS no effect",  3, {0xFF5555, 0xFFFF55, 0x0000AA, 0x00AA00});
        } else {
            cells("01A0h ignored",      1, {0xAAAAAA, 0xFFFFFF, 0, 0});
            cells("half/full text",     2, {0xAAAAAA, 0xFFFFFF, 0, 0});
            cells("VIDOUTS=0 is blank", 3, {0, 0, 0, 0});
        }
    }
    dut->monitor_sel = 0;

    // Test 24: A: is the 720 KB disk mounted at the start of the run, before several resets
    auto mount_b = [&](uint64_t size) {
        dut->img_size     = size;
        dut->img_readonly = 1;
        dut->img_mounted  = 0x2;
        tick();
        dut->img_mounted  = 0;
        tick();
    };
    auto run_floppy = [&](const char* name, uint32_t want_a, uint32_t want_b, bool want_read) {
        std::vector<uint32_t> sts;
        bool read = false;
        for (int cyc = 0; cyc < 200000 && !read; cyc++) {
            tick();
            if (dut->dbg_io_wr && (dut->dbg_bus_addr & 0xFFFF) == 0x035C) sts.push_back(dut->dbg_bus_data & 0x60);
            if ((dut->sd_rd & 0x2) && dut->sd_lba1 == 14) read = true;
        }
        const uint32_t got = (sts.size() == 2) ? (sts[0] << 8 | sts[1]) : 0xDEAD;
        check(name, got == (want_a << 8 | want_b) && read == want_read, got, want_a << 8 | want_b);
    };
    mount_b(1228800);
    download(build_floppy_bios());                  // As when MiSTer sends boot.rom
    run_floppy("Floppies kept: ROM download", 0x20, 0x60, true);
    dut->reset = 1;                                 // As for Reset in the OSD
    for (int i = 0; i < 10; i++) tick();
    dut->reset = 0;
    run_floppy("Floppies kept: reset", 0x20, 0x60, true);
    dut->reset = 1;
    for (int i = 0; i < 10; i++) tick();
    mount_b(0);                                     // Ejected while the machine is held in reset
    dut->reset = 0;
    run_floppy("Floppy ejected during reset", 0x20, 0x00, false);

    // Test 24b: the empty drive answers not ready, which is what sends the boot ROM on to the hard disk
    {
        std::vector<uint8_t> got;
        auto mount_a = [&](uint64_t size) {
            dut->img_size    = size;
            dut->img_mounted = 0x1;
            tick();
            dut->img_mounted = 0;
        };
        download(build_empty_drive_bios());
        size_t changes = 0;
        for (int cyc = 0; cyc < 200000000 && got.size() < 18; cyc++) {
            tick();
            if (dut->dbg_io_wr && (dut->dbg_bus_addr & 0xFFFF) == 0x035C) got.push_back(dut->dbg_bus_data & 0xFF);
            if (got.size() == 16 && changes == 0) { mount_a(0); changes++; }
            if (got.size() == 17 && changes == 1) { mount_a(737280); changes++; }
        }
        got.resize(18, 0xEE);
        auto pair = [&](const char* name, int i, uint8_t a, uint8_t b) {
            check(name, got[i] == a && got[i + 1] == b, got[i] << 8 | got[i + 1], a << 8 | b);
        };
        pair("Recalibrate, disk in drive",       0, 0x20, 0x00); // ST0, cylinder
        pair("Recalibrate, empty drive",         2, 0x69, 0x00);
        pair("Seek, disk in drive",              4, 0x20, 0x05);
        pair("Seek, empty drive",                6, 0x69, 0x00);
        pair("Read ID, empty drive",             8, 0x49, 0x00); // ST0, ST1
        pair("Read, empty drive",               10, 0x49, 0x00);
        pair("Write, empty drive",              12, 0x49, 0x00);
        pair("Format, empty drive",             14, 0x49, 0x00);
        pair("Floppy removed, then inserted",   16, 0xC8, 0xC0);
    }

    // Test 26: WD1010 DMA and multi-sector transfers. Every byte on the disk depends on its sector and position
    {
        auto lba  = [](int c, int h, int sec) { return (c * 4 + h) * 17 + sec - 1; };
        auto data = [](uint32_t l, int i) { return static_cast<uint8_t>(l * 7 + i * 3 + (i >> 8) * 5); };
        std::vector<uint8_t> got;
        std::vector<uint16_t> tcs;
        std::vector<std::pair<uint32_t, std::vector<uint8_t>>> writes;
        int  idx = -1;
        bool wr = false, sample = false, done = false;
        uint32_t cur = 0;
        download(build_hdc_bios());
        for (int cyc = 0; cyc < 600000000 && !done; cyc++) {
            tick();
            if (dut->dbg_io_wr) {
                const uint32_t port = dut->dbg_bus_addr & 0xFFFF;
                if (port == 0x0354) got.push_back(dut->dbg_bus_data & 0xFF);
                if (port == 0x0356) tcs.push_back(dut->dbg_bus_data & 0xFFFF);
                if (port == 0x0370) done = true;
            }
            if (idx < 0) {
                if (!((dut->sd_rd | dut->sd_wr) & 0x4)) continue;
                wr = dut->sd_wr & 0x4;
                cur = dut->sd_lba2;
                idx = 0;
                sample = false;
                dut->sd_ack = 0x4;
                if (wr) writes.push_back({cur, {}});
            } else if (idx == 512) {
                dut->sd_buff_wr = 0;
                dut->sd_ack = 0;
                idx = -1;
            } else if (!wr) {
                dut->sd_buff_addr = idx;
                dut->sd_buff_dout = data(cur, idx++);
                dut->sd_buff_wr = 1;
            } else {
                dut->sd_buff_addr = idx;
                if (sample) { writes.back().second.push_back(dut->sd_buff_din2); idx++; }
                sample = !sample;
            }
        }
        const size_t pio = HDC_CASE_COUNT * 6;
        const bool ok = done && got.size() == pio + 26 && tcs.size() == size_t(HDC_CASE_COUNT);
        got.resize(pio + 26, 0xEE);
        tcs.resize(HDC_CASE_COUNT, 0xEEEE);
        for (int i = 0; i < HDC_CASE_COUNT; i++) {
            const HdcCase& c = HDC_CASES[i];
            const uint8_t want[6] = {c.sts, c.err, c.end_cnt, c.end_sec, uint8_t(0x20 | c.head), uint8_t(c.cyl)};
            const uint8_t* g = &got[i * 6];
            const bool good = ok && std::equal(want, want + 6, g) && tcs[i] == c.end_tc;
            check(c.name, good, g[0] << 8 | g[1], c.sts << 8 | c.err);
            if (!good) printf("    count %02X (%02X), sector %d (%d), SDH %02X (%02X), cylinder %d (%d), DMA left %d (%d)\n",
                              g[2], want[2], g[3], want[3], g[4], want[4], g[5], want[5], tcs[i], c.end_tc);
        }
        // The first write repeats the 4 sectors read before it, the second the 2 read from the end of a track
        const std::vector<std::pair<int, int>> moves = {
            {lba(2, 1, 3), lba(3, 2, 5)}, {lba(2, 1, 4), lba(3, 2, 6)}, {lba(2, 1, 5), lba(3, 2, 7)},
            {lba(2, 1, 6), lba(3, 2, 8)}, {lba(5, 0, 16), lba(6, 3, 16)}, {lba(5, 0, 17), lba(6, 3, 17)}};
        int right = 0;
        for (size_t i = 0; i < moves.size() && i < writes.size(); i++) {
            bool same = writes[i].first == uint32_t(moves[i].second) && writes[i].second.size() == 512;
            for (int b = 0; same && b < 512; b++) same = writes[i].second[b] == data(moves[i].first, b);
            right += same;
        }
        check("HDC DMA data and sector order", right == 6 && writes.size() == 8, right, 6);
        // Pairs of interrupt request and status. DRQ = 08h, BUSY = 80h; the last pair is after the transfer
        auto seq = [&](const char* name, size_t at, std::vector<uint8_t> want) {
            size_t good = 0;
            for (size_t i = 0; i < want.size(); i++) good += (got[pio + at + i] & (i % 2 ? 0xF9 : 0x40)) == want[i];
            check(name, ok && good == want.size(), good, want.size());
            if (good != want.size()) {
                for (size_t i = 0; i < want.size(); i++) printf("    %02X (%02X)", got[pio + at + i], want[i]);
                printf("\n");
            }
        };
        seq("HDC read interrupt, 1 sector",       0,  {0x40, 0x58, 0x00, 0x50});
        seq("HDC DMA mode interrupt, 1 sector",   4,  {0x00, 0x58, 0x40, 0x50});
        seq("HDC read interrupt, 2 sectors",      8,  {0x40, 0x58, 0x40, 0x58, 0x00, 0x50});
        seq("HDC DMA mode interrupt, 2 sectors",  14, {0x00, 0x58, 0x00, 0x58, 0x40, 0x50});
        seq("HDC write of 2 sectors stays busy",  20, {0x00, 0xD8, 0x00, 0xD8, 0x40, 0x50});
    }

    // Test 30: serial loopback
    {
        std::vector<uint8_t> got;
        std::vector<std::vector<int>> edges(serial_cases.size());   // Clocks at which TxD changed
        size_t cur = 0;
        bool done = false, line = true;
        download(build_serial_bios());
        for (int cyc = 0; cyc < 200000000 && !done; cyc++) {
            dut->uart_rxd   = dut->uart_txd;
            dut->uart_cts_n = dut->uart_rts_n;
            dut->uart_dsr_n = dut->uart_dcd = dut->uart_ri = dut->uart_dtr_n;
            tick();
            if (bool(dut->uart_txd) != line) { line = dut->uart_txd; edges[cur].push_back(cyc); }
            if (!dut->dbg_io_wr) continue;
            const uint32_t port = dut->dbg_bus_addr & 0xFFFF;
            if (port == 0x0354) got.push_back(dut->dbg_bus_data & 0xFF);
            if (port == 0x0352) cur = std::min<size_t>(dut->dbg_bus_data & 0xFF, serial_cases.size() - 1);
            if (port == 0x0370) done = true;
        }
        dut->uart_rxd = 1; dut->uart_cts_n = 0; dut->uart_dcd = 0; dut->uart_dsr_n = 0; dut->uart_ri = 1;
        const bool ok = done && got.size() == 12 * serial_cases.size();
        got.resize(12 * serial_cases.size(), 0xEE);
        bool lines_ok = ok;
        for (size_t n = 0; n < serial_cases.size(); n++) {
            const SerialCase& c = serial_cases[n];
            const uint8_t* g = &got[12 * n];
            const uint8_t want_lines[6] = {0x05, 0x03, 0x05, 0x03, 0x85, 0x00}; // Status with DSR; DCD* and RI*
            if (!std::equal(want_lines, want_lines + 6, g)) lines_ok = false;
            bool data_ok = ok;
            for (int i = 0; i < 3; i++) if (g[6 + 2 * i] != 0x02 || g[7 + 2 * i] != serial_text[i]) data_ok = false;
            const int baud = 2000000 / c.divisor / ((c.mode & 3) == 1 ? 1 : 16);
            const std::string name = "Serial loopback, " + std::to_string(baud) + " baud";
            check((name + " data").c_str(), data_ok, g[7], serial_text[0]);
            // 55h changes the line at every bit: its first 7 data bits span exactly 7 bit times
            const int bit = 28 * c.divisor * ((c.mode & 3) == 1 ? 1 : 16);
            const int span = edges[n].size() > 8 ? edges[n][7] - edges[n][0] : 0;
            check((name + " bit time").c_str(), span == 7 * bit, span / 7, bit);
            if (!data_ok) { for (int i = 0; i < 12; i++) printf(" %02X", g[i]); printf("\n"); }
        }
        check("Serial DTR to DSR, DCD and RI", lines_ok, got[0], 0x05);
    }

    // Test 29: mouse reports and button interrupts
    {
        std::vector<uint8_t> got;
        std::vector<int> heads;                             // Clock of each 40 Hz report's status read
        bool done = false;
        auto move = [&](int dx, int dy, int buttons) {      // PS/2 packet: dy is positive upwards
            const uint32_t strobe = ~dut->ps2_mouse & (1U << 24);
            dut->ps2_mouse = strobe | (dy & 0xFF) << 16 | (dx & 0xFF) << 8 | (dy < 0) << 5 | (dx < 0) << 4 | buttons;
            for (int i = 0; i < 4; i++) tick();
        };
        download(build_mouse_bios());
        for (int cyc = 0; cyc < 200000000 && !done; cyc++) {
            tick();
            if (!dut->dbg_io_wr) continue;
            const uint32_t port = dut->dbg_bus_addr & 0xFFFF;
            if (port == 0x0354) {
                if (got.size() < 28 && got.size() % 7 == 0) heads.push_back(cyc);
                got.push_back(dut->dbg_bus_data & 0xFF);
            }
            if (port == 0x0352) {
                switch (dut->dbg_bus_data & 0xFF) {
                    case 0: move(200, -5, 0); move(100, 0, 1); break;
                    case 1: move(-3, 10, 2); break;
                    case 2: move(0, 0, 4); break;
                    case 3: move(0, 0, 0); break;
                    case 4: move(7, 7, 1); break;           // The movement must not interrupt
                    case 5: move(0, 0, 0); break;
                }
            }
            if (port == 0x0370) done = true;
        }
        const bool ok = done && got.size() == 32;
        got.resize(32, 0xEE);
        auto pkt = [&](const char* name, size_t at, std::vector<uint8_t> want) {
            const bool good = ok && std::equal(want.begin(), want.end(), got.begin() + at);
            check(name, good, got[at] << 8 | got[at + 1], want[0] << 8 | want[1]);
            if (!good) {
                for (size_t i = 0; i < want.size(); i++) printf("    %02X (%02X)", got[at + i], want[i]);
                printf("\n");
            }
        };
        pkt("Mouse report, no movement",        0,  {0x71, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00});
        pkt("Mouse report, 300 right 5 down",   7,  {0x61, 0x41, 0x00, 0x2C, 0x01, 0x05, 0x00});
        pkt("Mouse report, 3 left 10 up",       14, {0x51, 0x41, 0x00, 0xFD, 0xFF, 0xF6, 0xFF});
        pkt("Mouse report, middle button",      21, {0x31, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00});
        const int period = (heads.size() == 4) ? (heads[3] - heads[0]) / 3 : 0;
        check("Mouse reports 40 times a second", std::abs(period - 1400000) < 2000, period, 1400000);
        pkt("Mouse button interrupt, press",    28, {0x61, 0x42});
        pkt("Mouse button interrupt, release",  30, {0x71, 0x42});
    }

    // Test 28: hard disk geometry from the image size
    {
        std::vector<std::vector<uint8_t>>  errs(HD_GEO_COUNT);
        std::vector<std::vector<uint32_t>> reads(HD_GEO_COUNT);
        int  at = -1, ack = 0;
        bool done = false;
        download(build_hd_geo_bios());
        for (int cyc = 0; cyc < 300000000 && !done; cyc++) {
            tick();
            if (dut->dbg_io_wr) {
                const uint32_t port = dut->dbg_bus_addr & 0xFFFF;
                if (port == 0x0352) {
                    at = (dut->dbg_bus_data & 0xFF) % HD_GEO_COUNT;
                    dut->img_size     = HD_GEOS[at].size;
                    dut->img_readonly = 0;
                    dut->img_mounted  = 0x4;
                    tick();
                    dut->img_mounted  = 0;
                }
                if (port == 0x0354 && at >= 0) errs[at].push_back(dut->dbg_bus_data & 0xFF);
                if (port == 0x0370) done = true;
            }
            if (ack > 0) {
                if (--ack == 0) dut->sd_ack = 0;
            } else if ((dut->sd_rd & 0x4) && at >= 0) {
                reads[at].push_back(dut->sd_lba2);
                dut->sd_ack = 0x4;
                ack = 16;
            }
        }
        for (int i = 0; i < HD_GEO_COUNT; i++) {
            const HdGeo& g = HD_GEOS[i];
            const uint32_t last = g.cyls * g.heads * 17 - 1, got = reads[i].empty() ? 0 : reads[i][0];
            const std::vector<uint8_t> want = (g.heads == 8) ? std::vector<uint8_t>{0x00, 0x10}
                                                             : std::vector<uint8_t>{0x00, 0x10, 0x10};
            check(g.name, done && errs[i] == want && reads[i].size() == 1 && got == last, got, last);
        }
    }

    // Test 27: floppy format and write
    {
        std::vector<uint8_t> got;
        std::vector<std::pair<int, std::vector<uint8_t>>> writes;
        std::vector<size_t> first;                          // Number of writes before each command's result
        int  idx = -1;
        bool sample = false, done = false;
        auto mount_b = [&](uint64_t size, bool ro) {
            dut->img_size     = size;
            dut->img_readonly = ro;
            dut->img_mounted  = 0x2;
            tick();
            dut->img_mounted  = 0;
            tick();
        };
        mount_b(737280, false);
        download(build_flop_wr_bios());
        for (int cyc = 0; cyc < 300000000 && !done; cyc++) {
            tick();
            if (dut->dbg_io_wr) {
                const uint32_t port = dut->dbg_bus_addr & 0xFFFF;
                if (port == 0x0354) {
                    if (got.size() % 7 == 0) first.push_back(writes.size());
                    got.push_back(dut->dbg_bus_data & 0xFF);
                }
                if (port == 0x0352) (dut->dbg_bus_data & 0xFF) == 1 ? mount_b(737280, true) : mount_b(368640, false);
                if (port == 0x0370) done = true;
            }
            if (idx < 0) {
                if (!(dut->sd_wr & 0x2)) continue;
                writes.push_back({static_cast<int>(dut->sd_lba1), {}});
                idx = 0;
                sample = false;
                dut->sd_ack = 0x2;
            } else if (idx == 512) {
                dut->sd_ack = 0;
                idx = -1;
            } else {
                dut->sd_buff_addr = idx;
                if (sample) { writes.back().second.push_back(dut->sd_buff_din1); idx++; }
                sample = !sample;
            }
        }
        const auto& cases = flop_cases();
        const bool ok = done && got.size() == cases.size() * 7;
        got.resize(cases.size() * 7, 0xEE);
        first.resize(cases.size(), 0);
        size_t from = 0;
        for (size_t i = 0; i < cases.size(); i++) {
            const FlopCase& c = cases[i];
            const uint8_t* g = &got[i * 7];
            bool good = ok && std::equal(c.want.begin(), c.want.end(), g) && first[i] - from == c.lbas.size();
            for (size_t w = from; good && w < first[i]; w++) {
                good = writes[w].first == c.lbas[w - from] && writes[w].second.size() == 512;
                for (int b = 0; good && b < 512; b++)
                    good = writes[w].second[b] == (c.ids.empty() ? flop_data((w - from) * 512 + b) : 0xF6);
            }
            check(c.name, good, g[0] << 8 | g[1], c.want[0] << 8 | c.want[1]);
            if (!good) {
                printf("    ST2 %02X, C %02X, sectors written:", g[2], g[3]);
                for (size_t w = from; w < first[i]; w++) printf(" %d", writes[w].first);
                printf("\n");
            }
            from = first[i];
        }
    }

    // Test 25: CRT9007 addressing modes and sequential breaks
    {
        uint8_t shown[ADDR_CASE_COUNT + 2][25][2] = {};
        int cp = 0, x = 0, y = 0;
        download(build_addr_bios());
        for (int cyc = 0; cyc < 200000000 && cp <= ADDR_CASE_COUNT; cyc++) {
            tick();
            if (dut->ce_pix && dut->vga_de) {
                const int cell = x / 8;
                if (y < 400 && y % 16 == 8 && x % 8 == 4 && (cell < 8 || cell >= 72)) {
                    uint8_t& v = shown[cp][y / 16][cell >= 72];
                    v = static_cast<uint8_t>(v << 1 | (dut->vga_g != 0));
                }
                x++;
            } else if (dut->ce_pix && x) {
                x = 0;
                y++;
            }
            if (dut->dbg_io_wr && (dut->dbg_bus_addr & 0xFFFF) == 0x0370) {
                cp = dut->dbg_bus_data & 0xF;
                x = y = 0;
            }
        }
        for (int i = 0; i < ADDR_CASE_COUNT; i++) {
            const AddrCase& c = ADDR_CASES[i];
            int good = 0;
            for (int r = 0; r < 25; r++)
                good += (shown[i + 1][r][0] == c.row(r) && shown[i + 1][r][1] == c.row(r));
            check((std::string("CRT9007 ") + c.name).c_str(), cp == ADDR_CASE_COUNT + 1 && good == 25, good, 25);
            if (good != 25) {
                printf("    rows:");
                for (int r = 0; r < 25; r++) printf(" %02X", shown[i + 1][r][0]);
                printf("\n");
            }
        }
    }

    // Test 26: double height/width rows, smooth scroll, and the time of the frame timer
    // Test 27: programmed screen timing and page blank
    {
        const RowMemory mem;
        std::vector<std::vector<uint8_t>> shown(ROW_CASE_COUNT + 2);
        int cp = 0, line = -1, timer_line = -1;
        bool in_line = false, hs = false, vs = false;
        Timing seen[ROW_CASE_COUNT + 2] = {}, now = {};  // Horizontal values in pixels
        bool done[ROW_CASE_COUNT + 2] = {}, line_start = false;
        // Interlaced: each field's picture, and its vertical sync, in pixels
        struct Field { std::vector<uint8_t> pix; int f1 = -1, lead = 0, period = 0; };
        std::vector<std::vector<Field>> fields(ROW_CASE_COUNT + 2);
        int since_vs = 0, period = 0;
        bool field_open = false;
        int hs_age = 0, vs_age = 0;                 // Pixels and lines since sync began
        dut->hires_board = 1;
        download(build_row_bios());
        for (int cyc = 0; cyc < 500000000 && cp <= ROW_CASE_COUNT; cyc++) {
            tick();
            if (dut->ce_pix) {
                if (dut->vga_vs) line = -1;
                if (dut->vga_de && !in_line) line++;
                in_line = dut->vga_de;
                hs_age++;
                since_vs++;
                if (dut->vga_vs && !vs) { period = since_vs; since_vs = 0; field_open = false; }
                if (dut->vga_de && cp && dut->vga_interlace) {
                    if (!field_open) {
                        fields[cp].emplace_back();
                        fields[cp].back().f1     = dut->vga_f1;
                        fields[cp].back().lead   = since_vs;
                        fields[cp].back().period = period;
                        field_open = true;
                    }
                    fields[cp].back().pix.push_back(dut->vga_g != 0);
                }
                if (dut->vga_hs && !hs) { now.chars = hs_age; hs_age = 0; }
                if (!dut->vga_hs && hs) now.hs_width = hs_age;
                if (dut->vga_hblank == 0 && line_start) { now.hs_lead = hs_age; vs_age++; }
                if (dut->vga_vs && !vs) { now.lines = vs_age; vs_age = 0; if (cp) seen[cp] = now; }
                if (!dut->vga_vs && vs) now.vs_width = vs_age;
                if (dut->vga_de && line == 0 && line_start) now.vs_lead = vs_age;
                line_start = dut->vga_hblank;
                hs = dut->vga_hs; vs = dut->vga_vs;
                if (vs && cp && !shown[cp].empty()) done[cp] = true;
                if (dut->vga_de && cp && !done[cp]) shown[cp].push_back(dut->vga_g != 0);
            }
            if (!dut->dbg_io_wr) continue;
            if ((dut->dbg_bus_addr & 0xFFFF) == 0x0370) cp = dut->dbg_bus_data & 0x3F;
            if ((dut->dbg_bus_addr & 0xFFFF) == 0x0372) timer_line = line;
        }
        check("CRT9007 frame timer at line 368", timer_line == 368 || timer_line == 369, timer_line, 368);
        for (int i = 0; i < ROW_CASE_COUNT; i++) {
            const RowCase& c = ROW_CASES[i];
            if (c.ctl & 0x20) continue;
            const std::vector<uint8_t> want = model_rows(c, mem), &got = shown[i + 1];
            size_t bad = (got.size() == want.size()) ? 0 : want.size(), first = 0;
            for (size_t p = 0; p < want.size() && p < got.size(); p++)
                if (got[p] != want[p] && !bad++) first = p;
            check((std::string("Rows: ") + c.name).c_str(), cp == ROW_CASE_COUNT + 1 && !bad, bad, 0);
            if (bad)
                printf("    %zu of %zu pixels captured, first difference x=%zu y=%zu\n", got.size(), want.size(),
                       first % (TIMINGS[c.shows].cols * c.dots), first / (TIMINGS[c.shows].cols * c.dots));
        }
        // Video leaves the CRT9212 and CRT9021 two characters after the CRT9007 asks for it
        for (int i = 0; i < ROW_CASE_COUNT; i++) {
            const RowCase& c = ROW_CASES[i];
            if (!c.timing || (c.ctl & 0x20)) continue;
            const Timing& t = TIMINGS[c.shows];
            const Timing& g = seen[i + 1];
            const bool ok = g.chars == t.chars * c.dots && g.hs_width == t.hs_width * c.dots &&
                            g.hs_lead == (t.hs_lead + 2) * c.dots && g.lines == t.lines &&
                            g.vs_width == t.vs_width && g.vs_lead == t.vs_lead;
            check((std::string("Sync: ") + c.name).c_str(), ok, g.chars, t.chars * c.dots);
            if (!ok)
                printf("    line %d, hsync %d lead %d; frame %d, vsync %d lead %d\n", g.chars, g.hs_width, g.hs_lead,
                       g.lines, g.vs_width, g.vs_lead);
        }
        // Test 28: three fields of each interlaced picture; the first one's sync may be from before
        for (int i = 0; i < ROW_CASE_COUNT; i++) {
            const RowCase& c = ROW_CASES[i];
            if (!(c.ctl & 0x20)) continue;
            const Timing& t = TIMINGS[c.shows];
            const std::vector<uint8_t> all = model_rows(c, mem);
            const std::vector<Field>& f = fields[i + 1];
            const size_t width = t.cols * c.dots, line = t.chars * c.dots;
            const bool halves = (c.ctl & 0x10) != 0;
            size_t bad = 0;
            bool sync = (f.size() == 3);
            for (size_t n = 0; n < f.size(); n++) {
                std::vector<uint8_t> want;
                for (size_t y = halves ? f[n].f1 : 0; y < all.size() / width; y += halves ? 2 : 1)
                    want.insert(want.end(), all.begin() + y * width, all.begin() + (y + 1) * width);
                if (f[n].pix.size() != want.size()) { bad += want.size(); continue; }
                for (size_t p = 0; p < want.size(); p++) bad += (f[n].pix[p] != want[p]);
                if (!n) continue;
                // The odd field starts half a line later after its vertical sync, and is seen lower
                sync = sync && f[n].f1 != f[n - 1].f1 &&
                       size_t(f[n].lead) == t.vs_lead * line + (f[n].f1 ? line / 2 : 0);
                if (n == 2) sync = sync && size_t(f[n].period) == t.lines * line + line / 2;
            }
            check((std::string("Fields: ") + c.name).c_str(), f.size() == 3 && !bad, bad, 0);
            check((std::string("Field sync: ") + c.name).c_str(), sync, f.size(), 3);
            if (bad || !sync)
                for (auto& x : f) printf("    field %d, %zu pixels, lead %d, period %d\n", x.f1, x.pix.size(), x.lead, x.period);
        }
    }

    // Test 31: format a hard disk, then boot from it twice
    {
        std::vector<uint8_t> disk(BOOT_HD, 0xE5), sts;
        std::vector<uint32_t> reads, writes;
        std::vector<uint16_t> told;
        auto mount = [&](int drive, uint64_t size) {
            dut->img_size     = size;
            dut->img_readonly = 0;
            dut->img_mounted  = 1 << drive;
            tick();
            dut->img_mounted  = 0;
            tick();
        };
        auto run = [&]() {                          // Until checkpoint 1, with the disk image as the SD card
            int    idx = -1;
            bool   wr = false, sample = false;
            size_t base = 0;
            sts.clear(); reads.clear(); writes.clear(); told.clear();
            for (int cyc = 0; cyc < 100000000; cyc++) {
                tick();
                if (dut->dbg_io_wr) {
                    const uint32_t port = dut->dbg_bus_addr & 0xFFFF;
                    if (port == 0x0354) sts.push_back(dut->dbg_bus_data & 0xFF);
                    if (port == 0x0372) told.push_back(dut->dbg_bus_data & 0xFFFF);
                    if (port == 0x0370) return true;
                }
                if (idx < 0) {
                    if (!((dut->sd_rd | dut->sd_wr) & 0x4)) continue;
                    wr   = dut->sd_wr & 0x4;
                    (wr ? writes : reads).push_back(dut->sd_lba2);
                    base = size_t(dut->sd_lba2) * 512;
                    if (base >= disk.size()) return false;
                    idx = 0;
                    sample = false;
                    dut->sd_ack = 0x4;
                } else if (idx == 512) {
                    dut->sd_buff_wr = 0;
                    dut->sd_ack = 0;
                    idx = -1;
                } else {
                    dut->sd_buff_addr = idx;
                    if (!wr) {
                        dut->sd_buff_dout = disk[base + idx++];
                        dut->sd_buff_wr = 1;
                    } else {
                        if (sample) disk[base + idx++] = dut->sd_buff_din2;
                        sample = !sample;
                    }
                }
            }
            return false;
        };
        std::vector<uint32_t> all(BOOT_FILE + 1);
        for (size_t i = 0; i < all.size(); i++) all[i] = i;
        mount(0, 0);
        mount(2, BOOT_HD);
        download(build_hd_format_bios());
        bool ok = run();
        const std::vector<uint8_t> good_sts = {0x50, 0, 0x50, 0, 0x50, 0, 0x50, 0, 0x50, 0};
        check("Hard disk format: status", ok && sts == good_sts, sts.size(), good_sts.size());
        std::vector<uint8_t> want = build_boot_sector(), file = build_boot_file();
        want.insert(want.end(), file.begin(), file.end());
        want.resize(disk.size(), 0xE5);
        size_t bad = 0;
        for (size_t i = 0; i < disk.size(); i++) bad += disk[i] != want[i];
        check("Hard disk format: system written", ok && !bad && writes == all, bad, 0);
        download(build_hd_boot_bios());
        for (int n = 1; n <= 2; n++) {              // The second time with a reset only, as from the OSD
            if (n == 2) {
                dut->reset = 1;
                for (int i = 0; i < 10; i++) tick();
                dut->reset = 0;
            }
            const uint16_t sum = rol_sum(&disk[512], BOOT_FILE * 512);
            ok = run();
            told.resize(2, 0xDEAD);
            const std::string who = n == 1 ? "Boot from hard disk" : "Boot again after a reset";
            check((who + ": system loaded").c_str(), told[0] == sum && reads == all, told[0], sum);
            check((who + ": disk written").c_str(),
                  ok && told[1] == n && disk[(BOOT_FILE + 1) * 512 - 2] == n && writes == std::vector<uint32_t>{BOOT_FILE},
                  told[1], n);
        }
    }

    // Test 32: whole Hi-Res pictures
    {
        std::vector<uint8_t> planes[3];
        uint16_t v = 0;
        for (auto& p : planes) {
            p.resize(0x8000);
            for (size_t i = 0; i < p.size(); i += 2) { v = row_random(v); p[i] = v & 0xFF; p[i + 1] = v >> 8; }
        }
        std::vector<uint32_t> shown[2];
        std::vector<uint16_t> sums;
        int cp = 0;
        dut->hires_board = 1;
        dut->monitor_sel = 0;
        download(build_hires_bios());
        for (int cyc = 0; cyc < 200000000 && cp != 3; cyc++) {
            tick();
            if (dut->ce_pix && dut->vga_de && (cp == 1 || cp == 2))
                shown[cp - 1].push_back(dut->vga_r << 16 | dut->vga_g << 8 | dut->vga_b);
            if (!dut->dbg_io_wr) continue;
            if ((dut->dbg_bus_addr & 0xFFFF) == 0x0370) cp = dut->dbg_bus_data & 3;
            if ((dut->dbg_bus_addr & 0xFFFF) == 0x0372) sums.push_back(dut->dbg_bus_data & 0xFFFF);
        }
        auto compare = [&](const char* name, int n) {
            size_t bad = 0, first = 0;
            for (size_t i = 0; i < 640 * 400; i++) {
                int c = 0;
                for (int p = 0; p < 3; p++) c |= (planes[p][i / 8] >> (7 - i % 8) & 1) << p;
                const int irgb = HIRES_PALETTE[n][c], half = irgb & 8 ? 0x55 : 0;
                const uint32_t want = ((irgb & 4 ? 0xAA : 0) + half) << 16 | ((irgb & 2 ? 0xAA : 0) + half) << 8 |
                                      ((irgb & 1 ? 0xAA : 0) + half);
                if ((i >= shown[n].size() || shown[n][i] != want) && !bad++) first = i;
            }
            check(name, cp == 3 && !bad && shown[n].size() == 640 * 400, bad, 0);
            if (bad) printf("    %zu pixels captured, first difference x=%zu y=%zu\n", shown[n].size(), first % 640, first / 640);
        };
        compare("Hi-Res picture, 3 planes", 0);
        for (int p = 0; p < 3; p++) {
            for (int line = 0; line < HIRES_LINES; line++) {
                uint8_t* b = &planes[p][(100 + 30 * p + line) * 80 + 10 + p];
                b[0] = HIRES_FILL[p]; b[1] = ~b[1]; b[5] |= 0x18; b[8] &= 0xE7; b[11] ^= 0x0F; b[12] ^= 0xF1;
            }
        }
        compare("Hi-Res picture, drawn on", 1);
        int right = 0;
        sums.resize(3);
        for (int p = 0; p < 3; p++) right += sums[p] == rol_sum(planes[p].data(), 0x8000);
        check("Hi-Res planes read back", right == 3, right, 3);
    }

    delete dut;
    if (fails == 0) {
        printf("\nALL 234 FULL-SYSTEM TESTS PASSED!\n");
        return 0;
    } else {
        printf("\n%d TEST(S) FAILED!\n", fails);
        return 1;
    }
}
