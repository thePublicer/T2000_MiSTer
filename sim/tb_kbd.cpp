//============================================================================
//  Tandy 2000 keyboard test (rtl/tandy2k_kbd.sv alone, with a 5.6 MHz clock for speed)
//
//  Checks every PC key against the Key Code Chart (Technical Reference 7.6.2),
//  key repeat against 7.6.1, the CAPS / NUM LOCK lights, and the keypad + - * /
//============================================================================
#include "Vtandy2k_kbd.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <vector>

static Vtandy2k_kbd *dut;
static long now = 0;
static bool reading = true;                 // The CPU takes each code as it arrives
static std::vector<uint8_t> codes;
static std::vector<long> times;
static int passed = 0, failed = 0;

static void run(long clocks) {
    while (clocks-- > 0) {
        dut->kbint_clr = reading && dut->kbd_irq;
        if (dut->kbint_clr) { codes.push_back(dut->kbdin); times.push_back(now); }
        dut->clk = 0; dut->eval();
        dut->clk = 1; dut->eval();
        now++;
    }
}
static void key(uint16_t k, bool press) {   // k = {ext, PS/2 set-2 code}
    dut->ps2_key = (~dut->ps2_key & 0x400) | (press ? 0x200 : 0) | k;
    run(40);
}
static void clear() { run(40); codes.clear(); times.clear(); }
static void check(const char *name, bool ok) {
    printf("  %-52s : %s\n", name, ok ? "PASS" : "FAIL");
    if (!ok) {
        printf("    got");
        for (uint8_t c : codes) printf(" %02X", c);
        printf("\n");
    }
    (ok ? passed : failed)++;
}
static bool got(std::initializer_list<int> want) {
    if (codes.size() != want.size()) return false;
    size_t i = 0;
    for (int w : want) if (codes[i++] != w) return false;
    return true;
}

static const long MS = 5600;

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vtandy2k_kbd;
    dut->reset = 1; run(4);
    dut->reset = 0; dut->kben = 1; clear();

    // Every code in the chart except CAPS (3A), NUM LOCK (45) and BREAK (54), which are not make/break pairs
    const struct { uint16_t key; uint8_t code; } chart[] = {
        {0x005, 0x3B}, {0x006, 0x3C}, {0x004, 0x3D}, {0x00C, 0x3E}, {0x003, 0x3F}, {0x00B, 0x40}, // F1-F6
        {0x083, 0x41}, {0x00A, 0x42}, {0x001, 0x43}, {0x009, 0x44}, {0x078, 0x59}, {0x007, 0x5A}, // F7-F12
        {0x170, 0x55}, {0x171, 0x53}, {0x076, 0x01}, {0x16C, 0x58},                               // INSERT DELETE ESC HOME
        {0x17C, 0x37}, {0x07E, 0x46},                                                             // PRINT HOLD
        {0x016, 0x02}, {0x01E, 0x03}, {0x026, 0x04}, {0x025, 0x05}, {0x02E, 0x06}, {0x036, 0x07}, // 1-6
        {0x03D, 0x08}, {0x03E, 0x09}, {0x046, 0x0A}, {0x045, 0x0B}, {0x04E, 0x0C}, {0x055, 0x0D}, // 7-0 - =
        {0x066, 0x0E}, {0x00D, 0x0F}, {0x054, 0x1A}, {0x05B, 0x1B}, {0x05A, 0x1C}, {0x029, 0x39}, // BKSP TAB [ ] ENTER SPACE
        {0x015, 0x10}, {0x01D, 0x11}, {0x024, 0x12}, {0x02D, 0x13}, {0x02C, 0x14},                // QWERT
        {0x035, 0x15}, {0x03C, 0x16}, {0x043, 0x17}, {0x044, 0x18}, {0x04D, 0x19},                // YUIOP
        {0x01C, 0x1E}, {0x01B, 0x1F}, {0x023, 0x20}, {0x02B, 0x21}, {0x034, 0x22},                // ASDFG
        {0x033, 0x23}, {0x03B, 0x24}, {0x042, 0x25}, {0x04B, 0x26}, {0x04C, 0x27}, {0x052, 0x28}, // HJKL;'
        {0x01A, 0x2C}, {0x022, 0x2D}, {0x021, 0x2E}, {0x02A, 0x2F}, {0x032, 0x30},                // ZXCVB
        {0x031, 0x31}, {0x03A, 0x32}, {0x041, 0x33}, {0x049, 0x34}, {0x04A, 0x35},                // NM,./
        {0x012, 0x2A}, {0x059, 0x36}, {0x014, 0x1D}, {0x114, 0x1D}, {0x011, 0x38}, {0x111, 0x38}, // SHIFT CTRL ALT
        {0x175, 0x29}, {0x16B, 0x2B}, {0x172, 0x4A}, {0x174, 0x4E},                               // Up Left Down Right
        {0x06C, 0x47}, {0x075, 0x48}, {0x07D, 0x49}, {0x06B, 0x4B}, {0x073, 0x4C}, {0x074, 0x4D}, // Keypad 7 8 9 4 5 6
        {0x069, 0x4F}, {0x072, 0x50}, {0x07A, 0x51}, {0x070, 0x52}, {0x071, 0x56}, {0x15A, 0x57}, // Keypad 1 2 3 0 . ENTER
        {0x169, 0x4F}, {0x17D, 0x49}, {0x17A, 0x51},                                              // End PgUp PgDn: keypad
    };
    bool ok = true, seen[128] = {};
    for (const auto &k : chart) {
        clear();
        key(k.key, true); key(k.key, false);
        seen[k.code] = true;
        if (!got({k.code, k.code | 0x80})) { ok = false; printf("    PC key %03X:", k.key); for (uint8_t c : codes) printf(" %02X", c); printf("\n"); }
    }
    seen[0x3A] = seen[0x45] = seen[0x54] = true;
    for (int c = 0x01; c <= 0x5A; c++) if (!seen[c]) { ok = false; printf("    code %02X not covered\n", c); }
    check("Key codes match the chart", ok);

    clear(); key(0x014, true); key(0x011, true); key(0x171, true);
    check("Ctrl+Alt+Del", got({0x1D, 0x38, 0x53}));
    key(0x171, false); key(0x011, false); key(0x014, false);

    // Keypad + - * /
    clear(); key(0x079, true); key(0x079, false);
    check("Keypad + types Shift+=", got({0x2A, 0x0D, 0xAA, 0x8D}));
    clear(); key(0x07C, true); key(0x07C, false);
    check("Keypad * types Shift+8", got({0x2A, 0x09, 0xAA, 0x89}));
    clear(); key(0x07B, true); key(0x07B, false); key(0x14A, true); key(0x14A, false);
    check("Keypad - and / type the main keys", got({0x0C, 0x8C, 0x35, 0xB5}));
    clear(); key(0x059, true); key(0x07B, true); key(0x07B, false); key(0x079, true); key(0x079, false); key(0x059, false);
    check("Keypad - and + with Shift held", got({0x36, 0xB6, 0x0C, 0x36, 0x8C, 0x0D, 0x8D, 0xB6}));

    // Lights
    ok = !dut->led_caps && !dut->led_num;
    key(0x058, true); ok &= dut->led_caps && !dut->led_num;
    key(0x058, false); key(0x077, true); key(0x077, false); ok &= dut->led_caps && dut->led_num;
    key(0x058, true); key(0x058, false); ok &= !dut->led_caps && dut->led_num;
    key(0x077, true); key(0x077, false); ok &= !dut->led_caps && !dut->led_num;
    check("CAPS and NUM LOCK lights", ok);

    // Repeat
    clear();
    const long start = now;
    key(0x01C, true); run(1400 * MS);
    ok = codes.size() == 6 && times[0] - start < 40;
    for (uint8_t c : codes) ok &= (c == 0x1E);
    if (ok) {
        ok = times[1] - start >= 1000 * MS && times[1] - start < 1001 * MS;
        for (size_t i = 2; i < times.size(); i++) ok &= times[i] - times[i - 1] >= 66 * MS && times[i] - times[i - 1] <= 111 * MS;
    }
    check("Repeat after 1 s, then every 66 to 111 ms", ok);
    key(0x01C, false); clear(); run(300 * MS);
    check("Repeat stops on release", got({}));

    clear(); key(0x01C, true);
    for (int i = 0; i < 20; i++) { run(30 * MS); key(0x01C, true); }
    check("Repeats from the PC keyboard are ignored", got({0x1E}));
    key(0x032, true); run(900 * MS); // B while A is down: only B repeats, 1 s after it went down
    ok = got({0x1E, 0x30});
    run(200 * MS);
    check("Only the last key pressed repeats", ok && codes.size() == 4 && codes[2] == 0x30 && codes[3] == 0x30);
    key(0x01C, false); clear(); run(100 * MS);
    check("Releasing another key does not stop it", got({0x30}));
    key(0x032, false);

    clear();
    for (uint16_t k : {0x012, 0x059, 0x014, 0x114, 0x05A, 0x15A}) { key(k, true); run(1100 * MS); key(k, false); }
    check("SHIFT, CTRL and ENTER do not repeat",
          got({0x2A, 0xAA, 0x36, 0xB6, 0x1D, 0x9D, 0x1D, 0x9D, 0x1C, 0x9C, 0x57, 0xD7}));
    clear(); key(0x058, true); run(1100 * MS); key(0x058, false); key(0x077, true); run(1100 * MS); key(0x077, false);
    check("CAPS and NUM LOCK do not repeat", got({0x3A, 0x45}));
    clear(); key(0x05D, true); run(1010 * MS); key(0x05D, false);
    check("\\ repeats with NUM LOCK flipped each time", got({0xC5, 0x47, 0x45, 0xC5, 0x47, 0x45, 0xC7}));
    clear(); key(0x177, true); run(1100 * MS);
    check("BREAK (no release on PS/2) does not repeat", got({0x54, 0xD4}));

    clear(); reading = false; key(0x01C, true); run(1500 * MS); reading = true; run(1000);
    ok = got({0x1E, 0x1E});
    check("Repeats do not pile up while the CPU is busy", ok);
    dut->osd_open = 1; run(200 * MS); dut->osd_open = 0; clear(); run(1200 * MS);
    ok = got({});
    key(0x01C, true); // Its release was never sent
    check("Opening the MiSTer menu stops the repeat", ok && got({0x1E}));

    printf("%s: %d passed, %d failed\n", failed ? "KEYBOARD TESTS FAILED" : "ALL KEYBOARD TESTS PASSED!", passed, failed);
    delete dut;
    return failed != 0;
}
