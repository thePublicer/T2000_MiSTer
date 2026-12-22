//============================================================================
//  80186 speed test: the full system with 8 MHz pacing switched on
//
//  Runs each instruction many times in a row from zero-wait-state RAM and
//  compares the time with the Intel iAPX 186 data sheet (Technical Reference).
//  The time expected for a run is the larger of
//    - the data sheet clocks, and
//    - what the bus needs: 4 clocks per word fetched, read or written.
//============================================================================
#include "Vtandy2k_top.h"
#include "verilated.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

typedef std::vector<uint8_t> Bytes;
static Vtandy2k_top *dut;
static long now = 0;

static void clk() { dut->clk_sys = 0; dut->eval(); dut->clk_sys = 1; dut->eval(); now++; }

static const int STUB = 0x0F00;         // RET, RETF and IRET, in the RAM copy

struct Test {
    const char *name;
    Bytes setup, body;
    double clocks;                      // Data sheet, for the whole body
    int data_words;                     // Data bus cycles in the body
    int call = 0;                       // 1: the body starts with a CALL to the RET stub
    double limit = 0.05;                // Allowed error
};

// Clocks at 8 MHz for n copies of the body, between two OUTs to port 0
static double run(const Test &t, int n) {
    Bytes code = {0x31, 0xC0, 0x8E, 0xD8, 0x8E, 0xD0, 0xBC, 0x00, 0x60,         // ds=ss=0, sp=6000
                  0xC7, 0x06, 0x80, 0x01, 0x02, 0x0F, 0xC7, 0x06, 0x82, 0x01, 0x00, 0x01, // INT 60h
                  0x8E, 0xC0, 0xBE, 0x00, 0x50, 0xBF, 0x00, 0x58, 0xBB, 0x00, 0x54, 0xBD, 0x00, 0x54, 0xFC};
    code.insert(code.end(), t.setup.begin(), t.setup.end());
    if (code.size() & 1) code.push_back(0x90);
    code.insert(code.end(), {0xE7, 0x00});
    for (int i = 0; i < n; i++) {
        const int at = (int)code.size();
        code.insert(code.end(), t.body.begin(), t.body.end());
        if (t.call) { const int rel = STUB - (at + 3); code[at + 1] = rel & 0xFF; code[at + 2] = rel >> 8 & 0xFF; }
    }
    code.insert(code.end(), {0xE7, 0x00, 0xEB, 0xFE});
    if (code.size() > STUB) { printf("test too long: %s\n", t.name); exit(1); }

    Bytes rom(8192, 0x90);
    std::copy(code.begin(), code.end(), rom.begin());
    rom[STUB] = 0xC3; rom[STUB + 1] = 0xCB; rom[STUB + 2] = 0xCF;
    // At FF00:0: copy the first 4 KB to 0100:0 and jump there
    const Bytes boot = {0xFA, 0xFC, 0xB8, 0x00, 0xFE, 0x8E, 0xD8, 0xB8, 0x00, 0x01, 0x8E, 0xC0, 0x31, 0xF6, 0x31, 0xFF,
                        0xB9, 0x00, 0x08, 0xF3, 0xA5, 0xEA, 0x00, 0x00, 0x00, 0x01};
    std::copy(boot.begin(), boot.end(), rom.begin() + 0x1000);
    const Bytes vec = {0xEA, 0x00, 0x00, 0x00, 0xFF};
    std::copy(vec.begin(), vec.end(), rom.begin() + 0x1FF0);

    dut->reset = 1; for (int i = 0; i < 8; i++) clk();
    dut->reset = 0;
    dut->ioctl_download = 1; dut->ioctl_index = 0;
    for (int i = 0; i < 8192; i++) {
        dut->ioctl_addr = i; dut->ioctl_dout = rom[i];
        dut->ioctl_wr = 1; clk(); dut->ioctl_wr = 0; clk();
    }
    dut->ioctl_download = 0;
    long first = -1;
    for (long i = 0; i < 6000000; i++) {
        clk();
        if (dut->dbg_io_wr && dut->dbg_bus_addr == 0) {
            if (first < 0) first = now;
            else return (now - first) / 7.0;
        }
    }
    printf("test never ended: %s\n", t.name);
    return NAN;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    dut = new Vtandy2k_top;
    dut->hires_board = 1; dut->floppy_fast = 1; dut->uart_rxd = 1; dut->uart_ri = 1;

    const std::vector<Test> tests = {
        {"NOP",                    {}, {0x90}, 3, 0},
        {"MOV reg,reg",            {}, {0x89, 0xC3}, 2, 0},
        {"MOV reg,imm16",          {}, {0xB8, 0x34, 0x12}, 4, 0},
        {"MOV reg,[bx]",           {}, {0x8B, 0x07}, 9, 1},
        {"MOV [bx],reg",           {}, {0x89, 0x07}, 12, 1},
        {"MOV ax,[addr]",          {}, {0xA1, 0x00, 0x54}, 9, 1},
        {"MOV [addr],ax",          {}, {0xA3, 0x00, 0x54}, 8, 1},
        {"MOV word [bx],imm16",    {}, {0xC7, 0x07, 1, 2}, 13, 1},
        {"MOV byte [bx],imm8",     {}, {0xC6, 0x07, 1}, 12, 1},
        {"MOV reg,[bx+1] odd",     {}, {0x8B, 0x47, 1}, 13, 2},
        {"MOV es,ax",              {}, {0x8E, 0xC0}, 2, 0},
        {"PUSH reg",               {}, {0x50}, 10, 1},
        {"POP reg",                {}, {0x58}, 10, 1},
        {"PUSHA + POPA",           {}, {0x60, 0x61}, 36 + 51, 16},
        {"PUSHF",                  {}, {0x9C}, 9, 1},
        {"XCHG reg,reg",           {}, {0x87, 0xD1}, 4, 0},
        {"XCHG reg,[bx]",          {}, {0x87, 0x07}, 17, 2},
        {"IN al,port",             {}, {0xE4, 0x50}, 10, 1},
        {"IN al,dx",               {0xBA, 0x50, 0x00}, {0xEC}, 8, 1},
        {"XLAT",                   {}, {0xD7}, 11, 1},
        {"LEA",                    {}, {0x8D, 0x47, 4}, 6, 0},
        {"LES di,[bx]",            {}, {0xC4, 0x3F}, 18, 2},
        {"LAHF",                   {}, {0x9F}, 2, 0},
        {"SAHF",                   {}, {0x9E}, 3, 0},
        {"ADD reg,reg",            {}, {0x01, 0xC8}, 3, 0},
        {"ADD reg,[bx]",           {}, {0x03, 0x07}, 10, 1},
        {"ADD [bx],reg",           {}, {0x01, 0x07}, 10, 2},
        {"ADD reg,imm8",           {}, {0x83, 0xC1, 5}, 4, 0},
        {"ADD word [bx],imm8",     {}, {0x83, 0x07, 5}, 16, 2},
        {"CMP reg,[bx]",           {}, {0x3B, 0x07}, 10, 1},
        {"CMP word [bx],imm8",     {}, {0x83, 0x3F, 5}, 10, 1},
        {"INC reg",                {}, {0x40}, 3, 0},
        {"INC word [bx]",          {}, {0xFF, 0x07}, 15, 2},
        {"NEG reg",                {}, {0xF7, 0xD8}, 3, 0},
        {"TEST [bx],imm8",         {}, {0xF6, 0x07, 1}, 10, 1},
        {"DAA",                    {}, {0x27}, 4, 0},
        {"AAA",                    {}, {0x37}, 8, 0},
        {"AAM",                    {}, {0xD4, 0x0A}, 19, 0},
        {"AAD",                    {}, {0xD5, 0x0A}, 15, 0},
        {"CBW",                    {}, {0x98}, 2, 0},
        {"CWD",                    {}, {0x99}, 4, 0},
        {"MUL byte reg",           {}, {0xF6, 0xE1}, 27, 0},
        {"MUL word reg",           {}, {0xF7, 0xE1}, 36, 0},
        {"MUL word [bx]",          {}, {0xF7, 0x27}, 42, 1},
        {"IMUL word reg",          {}, {0xF7, 0xE9}, 35.5, 0},
        {"IMUL reg,reg,imm8",      {}, {0x6B, 0xC1, 3}, 23.5, 0},
        {"IMUL reg,reg,imm16",     {}, {0x69, 0xC1, 3, 1}, 30.5, 0},
        {"DIV byte reg",           {0xB8, 0x05, 0x00, 0xB9, 0x01, 0x00}, {0xF6, 0xF1}, 29, 0},
        {"DIV word reg",           {0x31, 0xD2, 0xB9, 0x01, 0x00}, {0xF7, 0xF1}, 38, 0},
        {"IDIV word reg",          {0x31, 0xD2, 0x31, 0xC0, 0xB9, 0x01, 0x00}, {0xF7, 0xF9}, 57, 0},
        {"SHL reg,1",              {}, {0xD1, 0xE0}, 2, 0},
        {"SHL word [bx],1",        {}, {0xD1, 0x27}, 15, 2},
        {"SHL reg,cl (4)",         {0xB9, 4, 0}, {0xD3, 0xE0}, 9, 0},
        {"SHL reg,cl (15)",        {0xB9, 15, 0}, {0xD3, 0xE0}, 20, 0},
        {"SHR word [bx],cl (4)",   {0xB9, 4, 0}, {0xD3, 0x2F}, 21, 2},
        {"SHL reg,imm (8)",        {}, {0xC1, 0xE0, 8}, 13, 0},
        {"NOT reg",                {}, {0xF7, 0xD0}, 3, 0},
        {"MOVSW",                  {}, {0xA5}, 14, 2},
        {"CMPSW",                  {}, {0xA7}, 22, 2},
        {"SCASW",                  {}, {0xAF}, 15, 1},
        {"LODSW",                  {}, {0xAD}, 12, 1},
        {"STOSW",                  {}, {0xAB}, 10, 1},
        {"MOV cx + REP MOVSW 50",  {}, {0xB9, 50, 0, 0xF3, 0xA5}, 4 + 8 + 8 * 50, 100},
        {"MOV cx + REP MOVSB 50",  {}, {0xB9, 50, 0, 0xF3, 0xA4}, 4 + 8 + 8 * 50, 100},
        {"MOV cx + REP STOSW 50",  {}, {0xB9, 50, 0, 0xF3, 0xAB}, 4 + 6 + 9 * 50, 50},
        {"MOV cx + REPE CMPSW 30", {0xBF, 0, 0x50}, {0xB9, 30, 0, 0xF3, 0xA7}, 4 + 5 + 22 * 30, 60},
        {"MOV cx + REPNE SCASB 50", {0xB0, 0x77}, {0xB9, 50, 0, 0xF2, 0xAE}, 4 + 5 + 15 * 50, 50},
        {"MOV cx + REP LODSW 50",  {}, {0xB9, 50, 0, 0xF3, 0xAD}, 4 + 6 + 11 * 50, 50},
        {"JMP short",              {}, {0xEB, 0x00}, 13, 0},
        {"JMP near",               {}, {0xE9, 0x00, 0x00}, 13, 0, 0, 0.07},
        {"JZ taken",               {0x31, 0xC0}, {0x74, 0x00}, 13, 0},
        {"JZ not taken",           {0x40}, {0x74, 0x00}, 4, 0},
        {"JCXZ not taken",         {0xB9, 1, 0}, {0xE3, 0x00}, 5, 0},
        {"LOOP taken",             {0xB9, 0, 0x40}, {0xE2, 0x00}, 16, 0},
        {"MOV cx,1 + LOOP not taken", {}, {0xB9, 1, 0, 0xE2, 0x00}, 4 + 6, 0},
        {"CALL + RET",             {}, {0xE8, 0, 0}, 14 + 16, 2, 1},
        {"CALL FAR + RETF",        {}, {0x9A, 0x01, 0x0F, 0x00, 0x01}, 23 + 22, 4, 0, 0.12},
        {"INT 60h + IRET",         {}, {0xCD, 0x60}, 47 + 28, 8},
        {"ENTER 4,0 + LEAVE",      {}, {0xC8, 4, 0, 0, 0xC9}, 15 + 8, 2},
        {"CLC",                    {}, {0xF8}, 2, 0},
        {"CLI",                    {}, {0xFA}, 2, 0},
        {"ES: MOV ax,[bx]",        {}, {0x26, 0x8B, 0x07}, 9 + 2, 1},
        // Wait states, set up as the BIOS does: 2 for I/O, 3 for the ROM area
        {"IN al,port, 2 waits",    {0xBA, 0xA4, 0xFF, 0xB8, 0x3E, 0x00, 0xEF}, {0xE4, 0x50}, 12, 1},
        {"ADD reg,[bx] in ROM, 3 waits", {0xBA, 0xA0, 0xFF, 0xB8, 0x3F, 0xE0, 0xEF, 0xB8, 0x00, 0xFA, 0x8E, 0xD8}, {0x03, 0x07}, 13, 1},
        // Typical mixtures
        {"Copy loop (LODSB STOSB LOOP)", {0xB9, 0, 0x40}, {0xAC, 0xAA, 0xE2, 0x00}, 12 + 10 + 16, 2},
        {"Add/shift/compare/branch", {}, {0x03, 0x07, 0xD1, 0xE0, 0x3D, 0, 0x80, 0x89, 0x47, 2, 0xEB, 0}, 10 + 2 + 4 + 12 + 13, 2},
    };

    printf("80186 speed, 8 MHz clocks per run of the instruction(s)\n");
    printf("  %-30s %8s %8s %8s\n", "", "want", "got", "error");
    int failed = 0;
    double log_sum = 0;
    for (const Test &t : tests) {
        const int n = t.body.size() * 48 > 700 || t.clocks > 300 ? 6 : 24;
        const double got = (run(t, 2 * n) - run(t, n)) / n;
        const double want = std::max(t.clocks, 2.0 * t.body.size() + 4.0 * t.data_words);
        const double err = got / want - 1;
        const bool ok = std::fabs(got - want) <= std::max(0.25, want * t.limit);
        log_sum += std::log(got / want);
        failed += !ok;
        printf("  %-30s %8.1f %8.1f %+7.0f%%  %s\n", t.name, want, got, err * 100, ok ? "PASS" : "FAIL");
    }
    printf("Average time against the data sheet: %.0f%%\n", 100 * std::exp(log_sum / tests.size()));
    if (failed) printf("%d of %zu CPU SPEED TESTS FAILED\n", failed, tests.size());
    else        printf("ALL %zu CPU SPEED TESTS PASSED!\n", tests.size());
    delete dut;
    return failed != 0;
}
