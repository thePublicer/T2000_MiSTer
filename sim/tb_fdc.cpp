//============================================================================
//  8272A floppy controller test (rtl/i8272_fdc.sv alone): late terminal count
//
//  The controller hands over a sector in microseconds, but software written
//  for a real drive (16 ms per sector) may take its time before it ends the
//  transfer. The terminal count must still count, in reads and in writes.
//============================================================================
#include "Vi8272_fdc.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static const int MS = 56000;            // Clocks per millisecond
static Vi8272_fdc *dut;
static std::vector<uint8_t> disk(737280);
static long now = 0;
static int passed = 0, failed = 0;
static int sd_left = 0, sd_pos = 0;     // Sector transfer with the MiSTer side
static bool sd_write = false;

static void clk() {
    dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); now++;
    if (!sd_left && ((dut->sd_rd | dut->sd_wr) & 1)) { sd_write = dut->sd_wr & 1; sd_left = 4 * 512; sd_pos = 0; dut->sd_ack = 1; }
    else if (sd_left) {                 // Four clocks per byte
        const size_t at = dut->sd_lba0 * 512 + sd_pos;
        const int phase = 3 - (sd_left - 1) % 4;
        dut->sd_buff_addr = sd_pos; dut->sd_buff_wr = 0;
        if (phase == 0 && !sd_write) { dut->sd_buff_dout = disk[at]; dut->sd_buff_wr = 1; }
        if (phase == 3) { if (sd_write) disk[at] = dut->sd_buff_din0; sd_pos++; }
        if (!--sd_left) { dut->sd_ack = 0; dut->sd_buff_wr = 0; }
    }
}
static void idle(int n) { while (n-- > 0) clk(); }
static void out(uint8_t v) {
    for (int i = 0; i < MS && (dut->msr_rdata & 0xC0) != 0x80; i++) clk();
    dut->host_wdata = v; dut->fifo_wr = 1; clk(); dut->fifo_wr = 0; idle(20);
}
static void check(const char *name, bool ok, int st0, int st1, double ms) {
    printf("  %-52s : %s (ST0=%02X ST1=%02X after %.1f ms)\n", name, ok ? "PASS" : "FAIL", st0, st1, ms);
    (ok ? passed : failed)++;
}

// Transfer sectors first to 9 or fewer by DMA, then give the terminal count after tc_ms (or never)
static void transfer(const char *name, bool write, int first, int count, int eot, double tc_ms, int want0, int want1) {
    const size_t base = (first - 1) * 512, len = count * 512;
    std::vector<uint8_t> data(len);
    for (size_t i = 0; i < len; i++) { data[i] = uint8_t(i * 7 + first + i / 256 + (write ? 0x55 : 0)); if (!write) disk[base + i] = data[i]; }
    const std::vector<uint8_t> after(disk.begin() + base + len, disk.begin() + base + len + 512);
    for (int v : {write ? 0x45 : 0x46, 0, 0, 0, first, 2, eot, 0x2A, 0xFF}) out(uint8_t(v));
    bool same = true;
    size_t n = 0;
    for (int i = 0; i < 5 * MS && n < len; i++) {
        if (dut->fdc_drq) {
            if (write) { dut->host_wdata = data[n]; dut->dma_wr = 1; }
            else       { same &= dut->dma_rdata == data[n]; dut->dma_rd = 1; }
            n++;
            clk(); dut->dma_wr = 0; dut->dma_rd = 0; idle(4);
        } else clk();
    }
    const long end = now;
    if (tc_ms >= 0) {
        while (now - end < long(tc_ms * MS)) clk();
        dut->tc_in = 1; clk(); dut->tc_in = 0;
    }
    for (int i = 0; i < 40 * MS && !dut->fdc_int; i++) clk();
    const double ms = double(now - end) / MS;
    uint8_t st[7] = {};
    for (int i = 0; i < 7 && (dut->msr_rdata & 0xC0) == 0xC0; i++) { st[i] = dut->fifo_rdata; dut->fifo_rd = 1; clk(); dut->fifo_rd = 0; idle(20); }
    if (write) for (size_t i = 0; i < len; i++) same &= disk[base + i] == data[i];
    if (write) for (size_t i = 0; i < 512; i++) same &= disk[base + len + i] == after[i];
    const bool on_time = tc_ms >= 0 ? ms < tc_ms + 1 : (ms > 15 && ms < 20);
    check(name, n == len && same && on_time && st[0] == want0 && st[1] == want1 && !(dut->msr_rdata & 0x10), st[0], st[1], ms);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vi8272_fdc;
    dut->reset = 1; idle(10); dut->reset = 0; idle(10);
    dut->img_size = disk.size(); dut->img_mounted = 1; clk(); dut->img_mounted = 0; idle(MS);
    for (int v : {0x03, 0xE0, 0x8C}) out(uint8_t(v));

    transfer("Read to the end of the track, stop at once",      false, 8, 2, 9, 0,    0x00, 0x00);
    transfer("Read to the end of the track, stop after 0.5 ms", false, 8, 2, 9, 0.5,  0x00, 0x00);
    transfer("Read to the end of the track, stop after 10 ms",  false, 8, 2, 9, 10,   0x00, 0x00);
    transfer("Read to the end of the track, never stopped",     false, 8, 2, 9, -1,   0x40, 0x80);
    transfer("Read one sector, stop after 0.5 ms",              false, 3, 1, 9, 0.5,  0x00, 0x00);
    transfer("Write to the end of the track, stop at once",     true,  8, 2, 9, 0,    0x00, 0x00);
    transfer("Write to the end of the track, stop after 0.5 ms", true, 8, 2, 9, 0.5,  0x00, 0x00);
    transfer("Write to the end of the track, stop after 10 ms", true,  8, 2, 9, 10,   0x00, 0x00);
    transfer("Write to the end of the track, never stopped",    true,  8, 2, 9, -1,   0x40, 0x80);
    transfer("Write one sector, stop after 0.5 ms",             true,  3, 1, 9, 0.5,  0x00, 0x00);

    printf("%s: %d passed, %d failed\n", failed ? "FLOPPY CONTROLLER TESTS FAILED" : "ALL FLOPPY CONTROLLER TESTS PASSED!", passed, failed);
    delete dut;
    return failed != 0;
}
