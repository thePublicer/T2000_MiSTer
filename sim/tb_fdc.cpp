//============================================================================
//  8272A floppy controller test (rtl/i8272_fdc.sv alone)
//
//  1. Late terminal count, without drive delays (fast = 1)
//  2. Speed of a real drive (fast = 0): rotation, stepping, head load, format
//
//  3. Drive lights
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
static int sd_late = 0;                 // Clocks before the card answers
static bool sd_write = false;
static int lit_read = 0;                // Drive lights seen in transfers on drive A

static void clk() {
    dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); now++;
    static int wait = 0;
    if (!sd_left && ((dut->sd_rd | dut->sd_wr) & 1) && wait < sd_late) wait++;
    else if (!sd_left && ((dut->sd_rd | dut->sd_wr) & 1)) { wait = 0; sd_write = dut->sd_wr & 1; sd_left = 4 * 512; sd_pos = 0; dut->sd_ack = 1; }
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
            lit_read |= dut->drive_led;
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

// --- Speed of a real drive ---
static void range(const char *name, double ms, double lo, double hi, bool ok = true) {
    ok &= ms >= lo && ms <= hi;
    printf("  %-52s : %s (%.1f ms, expected %.0f to %.0f)\n", name, ok ? "PASS" : "FAIL", ms, lo, hi);
    (ok ? passed : failed)++;
}
static uint8_t st[7];
static void results() {
    for (int i = 0; i < 7; i++) st[i] = 0;
    for (int i = 0; i < 7 && (dut->msr_rdata & 0xC0) == 0xC0; i++) { st[i] = dut->fifo_rdata; dut->fifo_rd = 1; clk(); dut->fifo_rd = 0; idle(20); }
}
static double wait_int(int max_ms) {
    const long t = now;
    for (long i = 0; i < long(max_ms) * MS && !dut->fdc_int; i++) clk();
    return double(now - t) / MS;
}
// Command to interrupt in ms, with DMA and the terminal count at the last byte
static double timed(bool write, int first, int count, bool &good) {
    const size_t base = (first - 1) * 512, len = count * 512;
    std::vector<uint8_t> data(len);
    for (size_t i = 0; i < len; i++) { data[i] = uint8_t(i * 5 + i / 256 + first + write); if (!write) disk[base + i] = data[i]; }
    for (int v : {write ? 0x45 : 0x46, 0, 0, 0, first, 2, 9, 0x2A, 0xFF}) out(uint8_t(v));
    const long t = now;
    long prev = 0; size_t n = 0; good = true;
    for (long i = 0; i < 2000L * MS && !dut->fdc_int; i++) {
        if (dut->fdc_drq && n < len) {
            if (n % 512 && (now - prev < 1700 || now - prev > 1900)) good = false; // 32 us per byte
            prev = now;
            if (write) { dut->host_wdata = data[n]; dut->dma_wr = 1; }
            else       { good &= dut->dma_rdata == data[n]; dut->dma_rd = 1; }
            clk(); dut->dma_wr = 0; dut->dma_rd = 0;
            if (++n == len) { idle(500); dut->tc_in = 1; clk(); dut->tc_in = 0; }
        } else clk();
    }
    const double ms = double(now - t) / MS;
    results();
    good &= n == len && st[0] == 0 && st[1] == 0;
    if (write) for (size_t i = 0; i < len; i++) good &= disk[base + i] == data[i];
    return ms;
}
static void sense() { out(0x08); idle(20); results(); }

static void real_speed() {
    bool ok;
    dut->fast = 0;
    for (int v : {0x03, 0xE0, 0x10}) out(uint8_t(v));       // As the BIOS: 4 ms steps, 32 ms head load
    idle(700 * MS);                                         // Head unloads
    out(0x46); for (int v : {0, 0, 0, 1, 2, 9, 0x2A, 0xFF}) out(uint8_t(v));
    long t = now;
    while (!dut->fdc_drq && now - t < 500L * MS) clk();
    range("First byte after the head loads", double(now - t) / MS, 32, 240);
    dut->tc_in = 1; clk(); dut->tc_in = 0; wait_int(20); results();

    timed(false, 1, 1, ok);
    range("The same sector again: one turn", timed(false, 1, 1, ok), 198, 201, ok);
    timed(false, 1, 1, ok);
    range("The next sector: 21 ms", timed(false, 2, 1, ok), 20, 22, ok);
    timed(false, 9, 1, ok);
    range("Nine sectors in one command, read", timed(false, 1, 9, ok), 185, 205, ok);
    timed(false, 9, 1, ok);
    range("Nine sectors in one command, written", timed(true, 1, 9, ok), 185, 210, ok);
    sd_late = 10 * MS;
    timed(false, 9, 1, ok);
    range("Nine sectors from a slow SD card, no lost turns", timed(false, 1, 9, ok), 185, 290, ok);
    timed(false, 9, 1, ok);
    range("Nine sectors to a slow SD card, no lost turns", timed(true, 1, 9, ok), 185, 300, ok);
    sd_late = 0;

    out(0x46); for (int v : {0, 0, 0, 12, 2, 12, 0x2A, 0xFF}) out(uint8_t(v));
    double ms = wait_int(900); results();
    range("Missing sector: two index holes", ms, 200, 401, st[0] == 0x40 && st[1] == 0x04);

    out(0x0F); out(0); out(20); ms = wait_int(900); sense();
    range("Seek of 20 tracks", ms, 79, 81, st[0] == 0x20 && st[1] == 20);
    out(0x07); out(0); idle(10 * MS); out(0x0F); out(1); out(5);
    ms = wait_int(900); sense();
    range("Overlapped seeks: drive B, 5 tracks", ms, 19, 21, st[0] == 0x21 && st[1] == 5);
    ms = wait_int(900); sense();
    range("Overlapped seeks: drive A, back to track 0", ms, 48, 51, st[0] == 0x20 && st[1] == 0);

    std::vector<uint8_t> ids; for (int r = 1; r <= 9; r++) for (int v : {0, 0, r, 2}) ids.push_back(uint8_t(v));
    out(0x4D); for (int v : {0, 2, 9, 0x50, 0xE5}) out(uint8_t(v));
    t = now; size_t n = 0; long first = 0;
    for (long i = 0; i < 900L * MS && !dut->fdc_int; i++) {
        if (dut->fdc_drq && n < ids.size()) {
            if (!n) first = now;
            dut->host_wdata = ids[n++]; dut->dma_wr = 1; clk(); dut->dma_wr = 0; idle(4);
            if (n == ids.size()) { dut->tc_in = 1; clk(); dut->tc_in = 0; }
        } else clk();
    }
    ms = double(now - first) / MS; results();
    ok = n == ids.size() && st[0] == 0 && st[1] == 0;
    for (int i = 0; i < 9 * 512; i++) ok &= disk[i] == 0xE5;
    range("Format a track: one turn, index to index", ms, 199, 201, ok);
}

// Each drive's light must show only its own work. Leaves a read of drive B waiting for the SD card, so it runs last
static void lights() {
    int seen[4] = {};
    auto watch = [&](int ms) { int lit = 0; for (int i = 0; i < ms * MS; i++) { clk(); lit |= dut->drive_led; } return lit; };
    dut->fast = 0;
    seen[0] = watch(20);
    for (int v : {0x0F, 0x01, 0x05}) out(uint8_t(v));   // Seek on drive B
    seen[1] = watch(10);
    watch(60);
    out(0x08);                                          // Sense its end: no drive is used
    for (int i = 0; i < 2; i++) { dut->fifo_rd = 1; clk(); dut->fifo_rd = 0; idle(20); }
    seen[2] = watch(1);
    for (int v : {0x46, 0x01, 0x05, 0x00, 0x01, 0x02, 0x09, 0x2A, 0xFF}) out(uint8_t(v));
    seen[3] = watch(100);
    const bool ok = !seen[0] && seen[1] == 2 && !seen[2] && seen[3] == 2 && lit_read == 1;
    printf("  %-52s : %s (%d %d %d %d, drive A %d)\n", "Drive lights", ok ? "PASS" : "FAIL", seen[0], seen[1], seen[2], seen[3], lit_read);
    (ok ? passed : failed)++;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vi8272_fdc;
    dut->fast = 1;
    dut->reset = 1; idle(10); dut->reset = 0; idle(10);
    dut->img_size = disk.size(); dut->img_mounted = 3; clk(); dut->img_mounted = 0; idle(MS);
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
    real_speed();
    lights();

    printf("%s: %d passed, %d failed\n", failed ? "FLOPPY CONTROLLER TESTS FAILED" : "ALL FLOPPY CONTROLLER TESTS PASSED!", passed, failed);
    delete dut;
    return failed != 0;
}
