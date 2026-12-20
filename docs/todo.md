# Tandy 2000 / 2000HD MiSTer Core — TODO & Roadmap

Living checklist of completed baseline features and planned work across FPGA hardware verification, RTL accuracy, storage, peripherals, simulator tooling, and documentation.

## 1. Baseline (Completed)

- [x] `rtl/s80x86/` + `rtl/i80186_pcb.sv`: Intel 80186 CPU core paced at 8.000 MHz (from 56.000 MHz `clk_sys`), relocatable PCB (`0xFF00`), 3 timers, 2-channel bus-master DMA, and dual-8259A cascade mode (`INT0`/`INT1`).
- [x] `rtl/i8259a.sv`: Dual Intel 8259A PICs (`PIC0` at `0x0060-0x0063`, `PIC1` at `0x0070-0x0073`).
- [x] `rtl/i8253_pit.sv` + `rtl/tandy2k_top.sv`: 8253 PIT (Ch0 1 MHz speaker with `gate_rise_pend` latching, Ch1 2 MHz baud clock, Ch2 2 MHz refresh) and AC-coupled DC-blocking speaker filter.
- [x] `rtl/i8255a_ppi.sv`: 8255A PPI (Centronics Port A, muxed Port B with printer status / keyboard scancode / PCB rev `0x03`, Port C control).
- [x] `rtl/i8251a_uart.sv`: Intel 8251A USART (`0x0010-0x0013`).
- [x] `rtl/i8272_fdc.sv`: Intel 8272A FDC (`0x0030-0x0033`, DMA `0x0080`, `FLDTC` `0x0004`) for dual 720 KB QD floppy drives.
- [x] `rtl/tandy2k_hdc.sv`: WD1010/WD1100-11 HDC (`0x026C`, `0x0270-0x027F`) with 10 MB/20 MB geometry selection, `CMD_WRITE_FORMAT` interleave-table handling, multi-sector CHS wrap, bounds/not-ready checks, master-reset `reg_sdh <= 8'h20` fix, and mount persistence across CPU/OSD reset.
- [x] `rtl/tandy2k_video.sv`: CRT9007 VPAC + dual CRT9212 DRB + CRT9021B VAC text mode (power-on blanking, Sequential & Contiguous Row Table DMA modes) + 3-plane 640×400 8-color Hi-Res board (`0xE0000-0xE7FFF`, palette `0x0180-0x018F`, plane select `0x01A0`).
- [x] `rtl/tandy2k_kbd.sv`: PS/2 Set-2 → Tandy 2000 HLE scancode translator (`PIC1 IR0`).
- [x] `rtl/tandy2k_clkmouse.sv`: SAB3019-compatible RTC (synced from MiSTer `RTC`) + PS/2 mouse adapter (`0x02FC-0x02FF`, `PIC1 IR2`).
- [x] `rtl/tandy2k_ddram.sv`: Configurable 128 KB–896 KB system RAM in MiSTer DDR3.
- [x] `sim/`: Cross-platform SDL2 + Dear ImGui Verilator simulator (`Vtandy2k_sim`), `.IMD`/raw disk loading, screenshot/WAV capture, and 15/15 passing full-system regression tests in `sim/tb_tandy2k.cpp`.

## 2. MiSTer FPGA Build & Hardware Verification

- [ ] Compile `T2000.qpf` in **Intel Quartus Prime 17.0.2**; verify 56.000 MHz timing closure against `T2000.sdc`, check ALM/BRAM utilization, and generate a release `.rbf`.
- [ ] Run end-to-end hardware testing on DE10-Nano:
  - `boot.rom` loading from `/media/fat/games/T2000/`.
  - DDR3 system RAM across all OSD sizes (128 KB–896 KB).
  - `640×400` / `800×400` HDMI and analog VGA output, aspect ratio, and scanlines.
  - Floppy A:/B: and Hard Disk C: mounting, reads, writes, and persistence to SD card.
  - USB/PS/2 keyboard and mouse input.
  - Speaker audio output and OSD mute toggle.
  - User Port RS-232 serial connectivity (`UART_RXD`/`UART_TXD` + flow control).
- [ ] Add monochrome monitor palette option (**Color / Green / Amber**) to the MiSTer OSD in `T2000.sv`.
- [ ] Add a Hi-Res graphics board install/disable toggle to the MiSTer OSD (currently `hires_status_rdata` in `rtl/tandy2k_video.sv` is hardcoded to `8'h02`).
- [ ] Audit `rtl/i8272_fdc.sv` mount persistence across OSD soft resets to match `rtl/tandy2k_hdc.sv`.

## 3. Video Subsystem (`rtl/tandy2k_video.sv`)

- [ ] Support remaining CRT9007 VPAC addressing modes (`addr_mode` `2'b01` and `2'b11`) in addition to Sequential (`2'b00`) and Contiguous Row Table (`2'b10`).
- [ ] Implement remaining CRT9021B VAC text attributes (underline, strike-through, double-height/double-width, smooth scroll) and honor programmable VPAC timing and cursor scanline registers instead of fixed constants.
- [ ] Verify and implement simultaneous Hi-Res + Text overlay (`vidouts` mixing) against the Tandy 2000 schematics and Technical Reference Manual.
- [ ] Run compatibility testing with graphical Tandy 2000 software (Windows 1.0x, DeskMate, GW-BASIC graphics, Lotus 1-2-3, Flight Simulator).

## 4. Storage: Hard Disk (`rtl/tandy2k_hdc.sv`) & Floppy (`rtl/i8272_fdc.sv`)

- [ ] Run end-to-end tests of `HFORMAT /S /B` on blank 10 MB and 20 MB WD1010 images, direct boot from Drive C:, `CHKDSK C:`, and write-back persistence.
- [ ] Verify WD1010 DMA channel 3 (`hdc_bdrq` → `busdmarq[3]`) transfers and multi-sector reads/writes across head and cylinder boundaries (including `reg_seccnt == 0` → 256 sectors).
- [ ] Investigate optional Drive 1 (`SDH=0x28`) support and MS-DOS 2.11 `IO.SYS` Drive 1 probe timeout behavior (~41M cycles polling `0x027E` when only Drive 0 is mounted).
- [ ] Evaluate support for additional WD1010 drive geometries beyond 10 MB (`306 × 4 × 17`) and 20 MB (`615 × 4 × 17`).
- [ ] Verify floppy write and format (`FORMAT TRACK`) operations along with `.IMD` / raw `.IMG` write-back workflows.

## 5. Peripherals & System Accuracy

- [ ] `rtl/tandy2k_clkmouse.sv`: Implement full BCD minute/hour/day rollover in the internal 1 Hz clock fallback (between `hps_io` RTC syncs) and test `CLOCKGET`, `CLOCKSET`, and `MOUSE.SYS` in MS-DOS 2.11 and Windows 1.x.
- [ ] `rtl/tandy2k_kbd.sv`: Verify full Tandy 2000 special key mappings (`HOLD`, `PRINT`, `F1`–`F12`, numeric keypad, `Ctrl+Alt+Del`), typematic repeat, and keyboard LED handling.
- [ ] `rtl/i8251a_uart.sv` & `rtl/i8255a_ppi.sv`: Add regression tests for 8251A TX/RX loopback with the 8253 Ch1 baud clock and 8255A Centronics printer handshake.
- [ ] Audit `s80x86` 80186 instruction timing and 8.000 MHz pacing accuracy against real Tandy 2000 hardware.

## 6. Verilator Simulator & Documentation (`sim/`, `Readme.md`)

- [ ] Expand automated tests (`sim/tb_tandy2k.cpp` and headless runs) to cover formatted HD boot, Hi-Res frame rendering, mouse IRQ packets (`'M'`, `'B'`, `'A'`), and UART loopback.
- [ ] Add Dear ImGui enhancements:
  - Drive activity indicators (`led_fdd0`, `led_fdd1`, `led_hd`).
  - In-app blank 10 MB / 20 MB HD image creation.
  - Optional serial / I/O log pane.
- [ ] Keep `Readme.md` synchronized with codebase updates (e.g., update the automated regression test count from `14` to `15`).
