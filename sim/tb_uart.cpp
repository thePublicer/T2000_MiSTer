//============================================================================
//  8251A serial chip test (rtl/i8251a_uart.sv alone)
//
//  Checks the asynchronous mode against the Intel data sheet in the Technical
//  Reference: every character format in both directions against lines worked
//  out here, then transmitter control, receive errors, and breaks.
//============================================================================
#include "Vi8251a_uart.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

static Vi8251a_uart *dut;
static int passed = 0, failed = 0;
static std::string tx_line;             // TxD during each baud clock

enum { TXRDY = 0x01, RXRDY = 0x02, TXE = 0x04, PE = 0x08, OE = 0x10, FE = 0x20, BRK = 0x40, DSR = 0x80 };

static void clk() { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
static void idle(int n) { while (n-- > 0) clk(); }
static void wr(int a0, uint8_t v) { dut->a0 = a0; dut->wdata = v; dut->cs_wr = 1; clk(); dut->cs_wr = 0; clk(); }
static uint8_t status() { dut->a0 = 1; dut->eval(); return dut->rdata; }
static uint8_t data() {
    dut->a0 = 0; dut->eval();
    const uint8_t v = dut->rdata;
    dut->cs_rd = 1; clk(); dut->cs_rd = 0; clk();
    return v;
}
// One baud clock: TxC falls (TxD changes), then RxC rises (RxD is sampled)
static void baud(int n = 1) {
    while (n-- > 0) {
        dut->txc_en = 1; clk(); dut->txc_en = 0; idle(3);
        tx_line += dut->txd ? '1' : '0';
        dut->rxc_en = 1; clk(); dut->rxc_en = 0; idle(3);
    }
}
static void rx(const std::string &line) { for (char c : line) { dut->rxd = (c == '1'); baud(); } }
static void start(uint8_t mode, uint8_t cmd) {
    dut->rxd = 1; dut->cts_n = 0;
    wr(1, 0x00); wr(1, 0x00); wr(1, 0x00); wr(1, 0x40); // As IO.SYS does
    wr(1, mode); wr(1, cmd);
    baud(4);
    tx_line.clear();
}
static int factor(uint8_t mode) { return (mode & 3) == 1 ? 1 : (mode & 3) == 2 ? 16 : 64; }

// The line for one character: start bit, data, parity and stop bits
static std::string frame(uint8_t mode, uint8_t ch, bool flip_parity = false) {
    const int n = factor(mode), bits = 5 + (mode >> 2 & 3);
    std::string s(n, '0');
    int ones = 0;
    for (int i = 0; i < bits; i++) { ones += ch >> i & 1; s += std::string(n, (ch >> i & 1) ? '1' : '0'); }
    if (mode & 0x10) s += std::string(n, (((ones & 1) != 0) == ((mode & 0x20) != 0)) != flip_parity ? '1' : '0');
    const int stop = mode >> 6;
    return s + std::string(stop == 3 ? 2 * n : stop == 2 ? n + n / 2 : n, '1');
}
static void check(const char *name, bool ok) {
    printf("  %-60s : %s\n", name, ok ? "PASS" : "FAIL");
    (ok ? passed : failed)++;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vi8251a_uart;
    dut->reset = 1; dut->rxd = 1; dut->cts_n = 0; dut->dsr_n = 0;
    idle(4); dut->reset = 0; idle(4);

    // Every format, back to back: length, parity, stop bits, clock factor
    bool tx_ok = true, rx_ok = true;
    int formats = 0;
    for (int m = 0; m < 256; m++) {
        if ((m & 3) == 0 || (m >> 6) == 0) continue;        // Synchronous, or no valid stop bit
        if ((m & 0x30) == 0x20) continue;                   // Even parity selected but parity off
        if ((m & 3) == 1 && (m >> 6) == 2) continue;        // 1.5 stop bits needs 16x or 64x
        formats++;
        const uint8_t mask = 0xFF >> (3 - (m >> 2 & 3));
        const uint8_t text[3] = {0x55, 0x00, 0xB7};
        std::string want;
        start(m, 0x37);
        for (uint8_t c : text) {
            for (int i = 0; i < 1000 && !dut->txrdy; i++) baud();
            wr(0, c);
            want += frame(m, c);
        }
        baud(40 * factor(m));
        const size_t at = tx_line.find('0');
        want += "1111";
        if (at == std::string::npos || tx_line.compare(at, want.size(), want) != 0) { tx_ok = false; printf("    transmit, mode %02X\n", m); }

        start(m, 0x36);
        for (uint8_t c : text) {
            rx(frame(m, c));
            const uint8_t st = status(), got = data();
            if ((st & (RXRDY | PE | OE | FE | BRK)) != RXRDY || got != (c & mask)) {
                rx_ok = false; printf("    receive, mode %02X: %02X status %02X\n", m, got, st);
            }
        }
    }
    printf("  (%d formats)\n", formats);
    check("Transmits every format, characters back to back", tx_ok);
    check("Receives every format, unused high bits 0", rx_ok);

    const uint8_t M = 0x4E; // 8N1, 16x
    bool ok;

    // Transmitter control
    start(M, 0x37); wr(0, 0xA5); wr(1, 0x36); baud(200);
    check("TxEN off right after a write: character still sent", tx_line.find(frame(M, 0xA5)) != std::string::npos);
    start(M, 0x37); wr(0, 0xA5); baud(2); wr(0, 0x3C); idle(4); dut->cts_n = 1; baud(400);
    check("CTS off: characters already written still sent", tx_line.find(frame(M, 0xA5) + frame(M, 0x3C)) != std::string::npos);
    start(M, 0x36); wr(0, 0x5A); baud(200);
    ok = tx_line.find('0') == std::string::npos && status() == (DSR | TXE);
    wr(1, 0x37); ok &= !(status() & TXE); baud(200);
    check("Written with TxEN off: waits for TxEN", ok && tx_line.find(frame(M, 0x5A)) != std::string::npos);
    dut->cts_n = 1; start(M, 0x37); dut->cts_n = 1; idle(2);
    ok = !dut->txrdy && (status() & TXRDY); dut->cts_n = 0; idle(2); ok &= dut->txrdy;
    wr(1, 0x36); ok &= !dut->txrdy && (status() & TXRDY);
    check("TxRDY pin needs TxEN and CTS, status bit does not", ok);
    start(M, 0x37); ok = status() == (DSR | TXE | TXRDY); wr(0, 0x11); ok &= status() == DSR;
    baud(2); ok &= status() == (DSR | TXRDY); wr(0, 0x22); ok &= status() == DSR;
    baud(170); ok &= status() == (DSR | TXRDY); baud(170); ok &= status() == (DSR | TXE | TXRDY);
    check("TxRDY and TxEMPTY through two characters", ok);

    // Receiver
    start(M, 0x36); rx(frame(M, 0x41)); rx(frame(M, 0x42));
    ok = (status() & OE) && data() == 0x42 && !(status() & RXRDY) && (status() & OE);
    wr(1, 0x36); check("Overrun: new character kept, error held until reset", ok && !(status() & OE));
    start(0x7E, 0x36); rx(frame(0x7E, 0x31, true)); ok = (status() & PE) && data() == 0x31;
    wr(1, 0x36); rx(frame(0x7E, 0x32)); check("Parity error", ok && !(status() & PE) && data() == 0x32);
    start(M, 0x36);
    { std::string f = frame(M, 0x81); for (int i = 144; i < 160; i++) f[i] = '0'; rx(f); }
    ok = (status() & FE) && data() == 0x81; wr(1, 0x36); rx(std::string(20, '1') + frame(M, 0x7E));
    check("Framing error, then a good character", ok && !(status() & FE) && data() == 0x7E);
    start(M, 0x36); rx(std::string(5, '0') + std::string(200, '1'));
    check("A pulse shorter than half a bit is ignored", !(status() & RXRDY));
    start(M, 0x32); rx(frame(M, 0x41)); ok = !(status() & RXRDY); wr(1, 0x36); rx(frame(M, 0x42));
    ok &= (status() & RXRDY) != 0; wr(1, 0x32); check("RxEN off holds RxRDY off", ok && !(status() & RXRDY));

    ok = true;
    for (uint8_t m : {0x4E, 0x5D, 0x7F}) { // Loopback of a character sent before the first baud clock after setup
        start(m, 0x36); wr(1, 0x40); wr(1, m); idle(4); wr(1, 0x37); wr(0, 0x55); idle(4);
        for (int i = 0; i < 12 * factor(m); i++) {
            dut->txc_en = 1; clk(); dut->txc_en = 0; dut->rxd = dut->txd; idle(3);
            dut->rxc_en = 1; clk(); dut->rxc_en = 0; idle(3);
        }
        ok &= (status() & (RXRDY | PE | FE)) == RXRDY && data() == 0x55;
    }
    check("Loopback of the first character after setup", ok);

    // Breaks
    start(M, 0x36); rx(std::string(160, '0')); ok = (status() & (RXRDY | FE | BRK)) == (RXRDY | FE) && data() == 0x00;
    rx(std::string(159, '0')); ok &= !(status() & BRK); rx(std::string(2, '0')); ok &= (status() & BRK) != 0;
    rx(std::string(500, '0')); ok &= (status() & BRK) && !(status() & RXRDY);
    rx("11"); ok &= !(status() & BRK); wr(1, 0x36); rx(std::string(20, '1') + frame(M, 0x55)); ok &= data() == 0x55;
    check("Break: one 00h, BRKDET after two characters, recovery", ok);
    start(M, 0x36); dut->rxd = 0; idle(4); wr(1, 0x40); wr(1, M); wr(1, 0x36); rx(std::string(700, '0')); ok = !(status() & (RXRDY | BRK));
    rx(std::string(20, '1') + frame(M, 0x55)); check("Line low since reset (disconnected) is ignored", ok && data() == 0x55);
    start(M, 0x37); wr(1, 0x3F); baud(50); ok = tx_line.find('1') == std::string::npos;
    wr(1, 0x37); tx_line.clear(); baud(5); check("Send break", ok && tx_line == "11111");

    ok = !dut->dtr_n && !dut->rts_n; wr(1, 0x15); ok &= dut->dtr_n && dut->rts_n;
    dut->dsr_n = 1; ok &= !(status() & DSR); dut->dsr_n = 0; check("DTR, RTS and DSR", ok && (status() & DSR));

    printf("%s: %d passed, %d failed\n", failed ? "SERIAL CHIP TESTS FAILED" : "ALL SERIAL CHIP TESTS PASSED!", passed, failed);
    delete dut;
    return failed != 0;
}
