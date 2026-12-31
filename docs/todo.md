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
- [x] `rtl/tandy2k_video.sv`: CRT9007 VPAC + dual CRT9212 DRB + CRT9021B VAC text mode (power-on blanking, Sequential, Sequential Roll, Contiguous Row Table & Linked List DMA modes with sequential breaks) + 3-plane 640×400 8-color Hi-Res board (`0xE0000-0xE7FFF`, palette `0x0180-0x018F`, plane select `0x01A0`).
- [x] `rtl/tandy2k_kbd.sv`: PS/2 Set-2 → Tandy 2000 HLE scancode translator (`PIC1 IR0`).
- [x] `rtl/tandy2k_clkmouse.sv`: SAB3019-compatible 4-register BCD RTC (Month/Date/Hours/Minutes with full rollover and masked readback, synced from MiSTer `RTC`) + 3-button PS/2 mouse adapter (`0x02FC-0x02FF`, `PIC1 IR2`).
- [x] `rtl/tandy2k_ddram.sv`: Configurable 128 KB–896 KB system RAM in MiSTer DDR3.
- [x] `sim/`: Cross-platform SDL2 + Dear ImGui Verilator simulator (`Vtandy2k_sim`), `.IMD`/raw disk loading, screenshot/WAV capture, `--keys`/`--mouse` scripting, and 234/234 passing full-system regression tests in `sim/tb_tandy2k.cpp`, plus 18/18 keyboard tests in `sim/tb_kbd.cpp`, 17/17 serial chip tests in `sim/tb_uart.cpp`, 23/23 floppy controller tests in `sim/tb_fdc.cpp` and 86/86 CPU speed tests in `sim/tb_cpu.cpp`.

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
- [x] Add monochrome monitor palette option (**Color / Green / Amber**) to the MiSTer OSD in `T2000.sv`. These tint the color picture; the fourth setting, **VM-1**, shows the monochrome connector instead (see Section 3).
- [x] Add a Hi-Res graphics board install/remove toggle to the MiSTer OSD, applied at reset. Removed: status port reads `FFh`, `E0000h` times out, and text shows in half/full intensity without the palette. MS-DOS works; Flight Simulator does not check for the board and shows a blank screen.
- [x] Audit `rtl/i8272_fdc.sv` mount persistence across OSD soft resets to match `rtl/tandy2k_hdc.sv`. Floppies used to be lost on every reset; they now stay mounted, with their write protection and geometry.

## 3. Video Subsystem (`rtl/tandy2k_video.sv`)

- [x] Support all four CRT9007 VPAC addressing modes (Sequential, Sequential Roll, Contiguous Row Table, Linked List Row Table) and the two sequential breaks (R10h, R12h). The datasheet describes Sequential Roll the same way as Sequential, so both behave alike.
- [x] Implement CRT9021B underline, the four BKC/BLC cursor styles, and datasheet blink rates.
- [x] Implement CRT9021B wide and thin graphics modes.
- [x] Implement double-height/double-width rows, smooth scroll (as used by DOS; the flag at `0:048E` turns it on), and the CRT9007 frame timer two data rows before vertical retrace.
- [x] Take the screen timing from VPAC registers R00h-R09h, between frames. Combinations with no room for blanking or sync are ignored, so that MiSTer always gets a picture. The cursor and blank skew bits (R06h) are assumed to match the hardware delay of two characters, as the boot ROM sets them.
- [x] Implement page blank (R0Bh bit 6 = 1). It also blanks Hi-Res graphics and stops the board's address counter, as in the schematic.
- [x] Implement the interlaced display modes (R0Bh bits 5:4): enhanced (`10`, every line in both fields) and normal (`11`, even and odd lines in separate fields, twice the rows). Vertical sync moves by half a line every other field, and `VGA_F1` tells the MiSTer scaler which field it is. No known Tandy 2000 software uses them. Not covered: an odd number of scan lines per row in normal interlace is rounded up to even.
- [x] Check how Hi-Res graphics and text combine, against the schematics and Technical Reference 9.3.5-9.3.6: they are never overlaid. The CM-1 shows one or the other (`01A0h` bit 5). The VM-1 has its own switch (`0101h` bit 7): main board text, or the expansion bus, which carries Hi-Res plane 0 in half intensity (`AINT` is grounded on the board) or, in text mode, the same text. The `VM-1` monitor setting shows this, including text on the VM-1 while the CM-1 shows graphics. MS-DOS sets the switch itself.
- [x] Run compatibility testing with graphical Tandy 2000 software: BASIC, Lotus 1-2-3, Flight Simulator, DeskMate II and Windows 1.01 all draw correctly (see Section 8). No core changes were needed for BASIC or Lotus.

## 4. Storage: Hard Disk (`rtl/tandy2k_hdc.sv`) & Floppy (`rtl/i8272_fdc.sv`)

- [x] `HFORMAT /S /B` on blank 10 MB and 20 MB (`/P`, 615 cylinders) images, booting from Drive C: with no floppy, `CHKDSK`, and write-back persistence, all verified in MS-DOS 2.11.02. Booting from C: needed a fix: an empty floppy drive now answers Recalibrate and Seek with Not Ready (ST0 `0x68`) as an 8272A does. Boot ROM 02.00.00 goes on to the hard disk only when the drive reset fails; its ten-try read limit does not work, because it counts down through the wrong segment (`ES` = `1B00h`).
- [x] WD1010 DMA channel 3 (`hdc_bdrq` → `busdmarq[3]`) and multi-sector reads/writes, checked against the WD1010 data sheet and MAME: data, registers, interrupts and `BUSY`. Fixed: a multi-sector command advances only the sector number, so it ends with ID not found after sector 17 instead of moving to the next head or cylinder (a Sector Count of 0 is 256); reads with command bit 3 set interrupt after the last byte instead of at `DRQ`; writes and formats stay `BUSY` until they end; sector numbers outside 1-17 are not found. MS-DOS 2.11 and the boot ROM use single-sector programmed I/O only.
- [x] Second hard disk (Drive 1, `SDH=0x28`): OSD `Mount Hard Disk D:` / simulator `--hdd2`, with its own geometry and write-protect. `HFORMAT D:` and file copies verified in MS-DOS 2.11. 20 MB images need `HFORMAT C:/P` with 615 cylinders (full size verified in 2.11.02 and 2.11.03); plain `HFORMAT` always formats 10 MB. The ~41M-cycle `0x027E` poll when only Drive 0 is mounted is `IO.SYS`'s own timeout (16 x 65,536 polls for `DRDY`+`SC`), so it is left as is.
- [x] More WD1010 drive geometries, chosen by the exact image size: 5 MB (`306 × 2 × 17`), 15 MB (`306 × 6 × 17`), 20 MB with 8 heads (`306 × 8 × 17`) and 30 MB (`615 × 6 × 17`). Other sizes still give 10 MB (up to 12,000,000 bytes) or 20 MB. In MS-DOS 2.11.02 the 5, 15 and 30 MB disks were formatted with `HFORMAT C:/S/B/P`, booted with no floppy and written to; the 8-head disk is covered by the regression tests only. `HFORMAT` accepts at most 33 MB.
  - After `HFORMAT`, the last 8 KB cluster of a 30 MB disk looks used: `HFORMAT` clears the FAT one byte short, which leaves part of its test pattern in that entry. Harmless, and not caused by the core.
- [x] Floppy write and format on 720 KB raw `.img` disks, with write-back to the host file, in MS-DOS 2.11.02: `FORMAT B:/S`, `DISKCOPY`, `COMPDUPE/D` onto a blank disk (both copies identical to the source), `COPY *.*`, `DEL` and `CHKDSK`. Fixed: `FORMAT TRACK` did not check the sector IDs against the disk, so a tenth sector on a 9-sector track overwrote the next track and a track past the last one was written beyond the end of the image. Such sectors are now skipped. `FORMAT B:/S` was repeated with the fix and is still correct; the other DOS runs above were made before it.
  - `.IMD` files are always read-only in the simulator, so originals are never overwritten. Use a raw `.img` to keep changes.
  - Writing to a protected disk shows "Disk error", not "Write protect error". The core reports write protect correctly (ST3 and ST1); the message appears to come from the error handling in Tandy's `IO.SYS`.
- [x] 360 KB floppy format: DOS `FORMAT` only makes 720 KB disks; `PCMAKER B:` makes 40-track ones, stepping the 80-track drive twice per track. On a blank 360 KB (368,640 byte) `.img` it formats all 40 tracks without errors, and a file copied to the disk reads back identical from the image. `PCMAKER` writes no boot sector.
  - Use a 360 KB image with `PCMAKER`. On a 720 KB image it reports success, but only track 0 is written, because the other tracks do not line up with that image's layout.
- [x] Booting from floppies made by `FORMAT /S` and `DISKCOPY` (720 KB raw `.img`), in MS-DOS 2.11.02. Files copied to and deleted from the boot disk are saved correctly, and a file written to the `FORMAT /S` disk was still there after a restart. `CHKDSK` finds no problems on the `DISKCOPY` disk.
- [x] `READ ID` on a 40-track disk now returns the disk's track number (1 at cylinder 2) instead of the drive's cylinder. MS-DOS uses this after a disk change to tell 40-track disks from 80-track ones, and now steps the drive twice per track. A PC-format 360 KB disk was read and written correctly in B: from power-on and swapped into A: after boot.
  - Mindset 360 KB disks have a hidden-sector count of 1 in the boot sector. Tandy's `IO.SYS` adds it to every sector number, so DOS reads the wrong sectors ("File allocation table bad") and writing can damage files. This comes from the disk and the DOS driver, not the core. The disk above was a scratch copy with that byte set to 0.

## 5. Peripherals & System Accuracy

- [x] `CLOCKGET`, `CLOCKSET` and `MOUSE.SYS` (from `DOS211.IMD`) work in MS-DOS 2.11.02; no core changes were needed. A date and time saved with `CLOCKSET` came back with `CLOCKGET` after DOS had been set to another date. The board does not store the year or seconds: the year is kept in `YEAR.DAT` in the current directory, and without that file `CLOCKGET` uses 1984. A small `INT 33h` test program read the right position, movement counts, button states and click counts from `MOUSE.SYS`, which uses the 40 Hz reports.
  - When a `CONFIG.SYS` driver is missing, DOS prints garbled text instead of "Bad or missing". This is a fault in Tandy's `IO.SYS` (the address of the message is 0 in the file), not in the core.
- [x] `rtl/tandy2k_kbd.sv`: every key code matches the chart in the Technical Reference (7.6.2). In MS-DOS 2.11.02, `HOLD` (Scroll Lock) pauses and resumes a listing and `Ctrl+Alt+Del` restarts the machine.
  - Held keys now repeat after 1 second, about 11 times a second, as in the Technical Reference (7.6.1). Before, held keys did not repeat on MiSTer, which leaves key repeat to the core.
  - The keypad `+`, `-`, `*` and `/` keys, which the Tandy keyboard does not have, type those characters. Before, `+` was `INSERT`, `-` was `DELETE` and `*` was `PRINT`.
  - The Caps Lock and Num Lock lights of the MiSTer keyboard follow the Tandy's. *(Not yet tried on a MiSTer.)*
  - `F12` opens the MiSTer menu, so programs cannot receive it there. Setting `F12KEYMOD=1` on `hps_io` would pass it on and open the menu with `Win+F12` instead.
- [x] `rtl/i8251a_uart.sv`: serial loopback tests added for the chip alone (`sim/tb_uart.cpp`: all 96 asynchronous formats, transmitter control, errors and breaks) and for the whole system with the 8253 baud clock. In MS-DOS 2.11.02 a line sent to `AUX` at 9600 baud with `--serial-loopback` came back complete. The tests led to these fixes:
  - A character written just before the transmitter is switched off is now sent. Tandy's `IO.SYS` does this for every character, so the last one sent from DOS stayed in the chip.
  - 9600 baud ran 8% fast: `rtl/i8253_pit.sv` rounded odd divisors (13) down in square wave mode.
  - Added parity, 1.5 and 2 stop bits, break detection, and 1x clock reception. Characters of 5 to 7 bits are now received in the right bit positions, and characters sent back to back no longer have a gap of one clock.
  - Synchronous mode is not implemented. It needs clocks from the remote device, which MiSTer does not provide.
- [x] `rtl/tandy2k_printer.sv`: Printed bytes go to a fixed-size file mounted in the OSD (`Mount Printer Output:`) or with `--printer-img`; a full or read-only file reads as paper out.
- [x] `rtl/i80186_timing.sv`: instruction speed checked against the iAPX 186 data sheet in the Technical Reference (`sim/tb_cpu.cpp`, `make -C sim test-cpu`: 86 instructions and short sequences timed from RAM). The old pacing gave every instruction 5 clocks plus 4 per memory access and 10 per jump: multiply, divide and repeated string instructions ran 3 to 11 times too fast, and the shortest instructions took 2.5 times too long. Now:
  - Every instruction takes its data sheet clocks, including shift counts, `REP` rounds, jumps taken or not, and words at odd addresses. A repeated string instruction waits between rounds, so interrupts still get in.
  - Instruction fetches take 4 clocks per word and share the bus with data, DMA, screen reads and RAM refresh. Wait states come from the 80186 chip-select registers (the BIOS sets 2 for I/O and 3 for the ROM).
  - `rtl/i8272_fdc.sv` waits up to 16 ms, the time a real drive needs for a sector, for the terminal count after the last sector of a track. Reads used to wait 50 us and writes did not wait at all, which was too short for the BIOS at real speed: DOS did not start, and `COPY` and `FORMAT /S` stopped with "Sector not found". Tested by `sim/tb_fdc.cpp` (`make -C sim test-fdc`).
  - Run at real speed: `COPY` and `FORMAT B: /S` (all files compared byte for byte), and Flight Simulator up to the runway view.
  - Hard disk at real speed, no changes needed: `HFORMAT C:/S/B/P` of a 5 MB disk (about 40 s; same image as without pacing, byte for byte), and booting from C: with no floppy, `COPY`, `DEL` and `CHKDSK` on 10 and 20 MB disks. With one hard disk fitted, `IO.SYS` spends 7.7 s waiting for the second (the `0x027E` timeout in section 4), with a blank screen when booting from C:. Not compared with a real Tandy 2000.
  - `make -C sim test-paced` runs the full-system tests with the CPU held to 8 MHz, as on MiSTer. Before this, all tests ran without pacing.
  - Estimated, not measured: the cost of a refresh (3 clocks every 15 us) and of each screen word read by the CRT 9007 (3 clocks), and interrupt entry (42 clocks, 55 through the 8259As, from Intel's later 80C186 manual).
- [x] Floppy drives at the speed of real ones (`Floppy Speed` under `Hardware` in the MiSTer OSD: `Original`, the default, or `Fast`; `--real-floppy` in the simulator, which is fast unless told otherwise). `rtl/i8272_fdc.sv` used to hand over a sector in microseconds. With `Original`:
  - The disk turns at 300 rpm and passes 32 us per byte. A sector is read or written when it comes round, and a format takes one turn from index hole to index hole.
  - Step rate and head load time come from the SPECIFY command (the BIOS asks for 4 ms and 32 ms), and a missing sector is reported after two index holes. Each drive has its own seek timer, so overlapped seeks work; the shared one lost the first seek.
  - If the SD card is late, the disk waits for it, so a slow card does not cost a whole turn.
  - Simplified: sectors lie in number order with standard gaps (disk images do not keep the real layout), `READ ID` always takes 11 ms and returns the first sector, a command ends at the terminal count instead of at the end of the sector, and there are no overruns. 1.2 MB and 1.44 MB images, which a real Tandy 2000 cannot read, run at twice the data rate.
  - Run in the simulator with the processor and floppies both at real speed: DOS starts (about 12 s, 7 s with fast floppies), `COPY` and a 720 KB `FORMAT B: /S` (all files compared byte for byte), and Flight Simulator up to the runway view. Not tried on a MiSTer or compared with a real Tandy 2000.
- [ ] Compare the speed with a real Tandy 2000 (for example a timed BASIC or DOS loop).

## 6. Verilator Simulator & Documentation (`sim/`, `Readme.md`)

- [x] Live control (`--control <folder>`, `sim/simctl.sh`): keys, mouse, disk changes and pictures while the simulator runs, and copies of a running machine. `sim/test_control.sh` checks it (23 checks, no boot ROM needed).
- [x] Expand automated tests (`sim/tb_tandy2k.cpp` and headless runs) to cover formatted HD boot and Hi-Res frame rendering *(serial loopback, mouse packets `'M'`, `'A'` and `'B'`, idle status `0x70`, and SAB3019 Set/Read RTC round-trip added earlier)*.
  - Hard disk boot: one test ROM formats three tracks of a 5 MB disk and writes a boot sector and a 20 KB system file across both heads and two cylinders. A second does the steps boot ROM 02.00.00 takes with drive A empty, and boots from it; the loaded file changes a sector on the disk, which must still be changed after a reset and a second boot. Tandy's own ROM and DOS are not in the project, so the tests use their own code.
  - `sim/test_hdboot.sh` does the same with the real boot ROM and MS-DOS 2.11.02, if you have them: `HFORMAT C:/S/B/P`, boot from C:, `COPY` and `DIR`, checked through the printer output.
  - Hi-Res: every pixel of two 640x400 pictures in eight colors, from noise in all three planes, then drawn on with byte and read-modify-write cycles, plus a checksum of each plane read back.
- [x] Add Dear ImGui enhancements:
  - Drive activity lights for A: to D:, green in use and red writing, each held for 0.12 s so that short accesses show. `rtl/i8272_fdc.sv` lit both floppy lights whenever the controller was busy; each now follows its own drive's reads, writes, formats and seeks. This changes nothing visible on MiSTer except that its disk light no longer flickers for commands that use no drive.
  - Blank 5, 10, 15, 20 and 30 MB hard disk images from `Windows > Drives & Media`, mounted at once. A file that exists is never replaced.
  - `Windows > Serial & I/O Log`: serial bytes sent and read, and I/O port accesses by device.
- [x] Keep `Readme.md` synchronized with codebase updates (automated regression test count updated to `20`).

## 7. Diagnostic Test Findings (`T2KDIAG.IMD`)

Tested in Verilator (`Vtandy2k_sim --headless`, Rev 2 BIOS, 256 KB RAM) using `DOS02113.IMD` (Drive A:) and `T2KDIAG.IMD` (Drive B:), plus a `"TANDY2.0"`-seeded 10 MB WD1010 image for HD diagnostics. (Note: MS-DOS 2.11 `COMMAND.COM` requires `B:` + `CD \DIAG` + `<exe>` rather than `B:\DIAG\<exe>`.)

### Passing / Working
- [x] `PVER.EXE`: Reports `New style processor being used`.
- [x] `PITT.OBJ` (8253-5 PIT Test v.09, Auto Mode): Program Test passed (`COUNTER_0` LSB/MSB, `COUNTER_1` LSB/MSB, `COUNTER_2` LSB; MSB not used). Output Test generated `COUNTER_0` sound bursts and, at real CPU speed with `--serial-loopback`, passed `COUNTER_1` (`OUTPUT GENERATED`, `OUTPUT RECEIVED`).
- [x] `HIRES.EXE` (v2.02.00): Detected board (`Revport is 02`), `A - Color Bars` rendered 8-color 640×400 vertical bars with live palette rotation across all 3 planes, and `B - Memory Test` (`A` all planes, `S` short modified-address test) ran cleanly with no errors reported.
- [x] `V9007.OBJ` (CRT9007 Video Test V2.0, Auto Mode): Passed Full Screen, Character Font Memory Test, Alpha/Numeric Characters Test, and switched cleanly to **800×400** 10-dot/char mode with reverse video.
- [x] `DIAG2000.OBJ` (I/O Test Program Rev F1.0a): Interrupt Test passed FDC stage (`FDC int. test in progress...: good .`); Port R/W Test (`P → A`) passed `ICC0 (8259) FF/FF Good`, `ICC1 (8259) FF/FF Good`, `PIT (8253) FF/FF Good`, and `PIO (8255) Outputting to Port-A = 55`.
- [x] `HDDIAG.EXE` (7/27/84, 10 MB HD): `Task Register test in progress` → `Test passes`, entered menu cleanly (literal ANSI escapes because `ANSI.SYS` was not loaded in the minimal boot image).
- [x] `JHDSYS.EXE` (Apr 2, 1984, 10 MB HD): Passed banner, Drive C selection, `RESTORING THE SELECTED DRIVE TO CYL 0`, Seek prompt (`000 - 305`), and Task Register Single Test (`TASK REGISTER TEST PASSES.`).
- [x] `MOUSE.EXE` (v1.0): **Full interactive pass** after `rtl/tandy2k_clkmouse.sv` fixes (SAB3019 Month/Date/Hours/Minutes register mapping & masked readback, active-low Button 3 status bit `0x70`, `dx_acc`/`dy_acc` race fix, delayed IRQ cleanup, and `0x02` Read RTC IRQ). Set Date/Time (`07/20`, `14.30`) verified cleanly as `Date: Jul 20  Time: 14:30` with `Battery is GOOD`, `Button Pressed:` blank when idle and `1` on left button press, and `<M>` Motion Sensor Test displaying `X counter: 00080`, `Y counter: 00015` with `+` crosshair tracking injected `(+50,+25)` + `(+30,-10)` motion deltas.
- [x] `MEMTST.EXE` (v1.1): Passed Character Generator RAM (`F800`), reported BIOS ROM checksums (`Even = 4A00`, `Odd = 4600`), `<F3>` detected `256 KB` RAM + Hi-Res VRAM (`GRA`), and `<F1>` Checkerboard passed System RAM + Hi-Res VRAM Banks 0–2 with 0 errors. *(Note: no RTL bug — launching via `AUTOEXEC.BAT` with zero prior keystrokes leaves PPI Port C `0x0054 = 0x01` (`LPINEN`) from `IO.SYS`'s boot printer probe (`0x3db5`), matching real hardware; any prior keystroke triggers `IO.SYS`'s keyboard ISR (`0x0df6`) to set `0x0054 = 0x03` (`KBDINEN`).)*

### Open Issues / Follow-Ups Discovered
- [x] **Interactive diagnostic passes**: run at 256 KB with MS-DOS 2.11.02. `DIAG2000.OBJ` and `PITT.OBJ` are raw images that copy themselves over DOS, so start them as Tandy's menu does, with `DEBUG DIAG2000.OBJ <GEE.TXT`. Renamed to `.COM`, they run with interrupts on and crash when a clock tick lands in the copy.
  - `DIAG2000.OBJ` keyboard: every key shows in its place, and CAPS and NUM LOCK show as on. Keyboard interrupts give the right press and release codes; the floppy interrupt is `good`.
  - `DIAG2000.OBJ` memory: 2 passes of the data test, and part of a pass of the long and short address tests, with 0 errors.
  - `DIAG2000.OBJ` beeper: both rising tone sweeps play (from the 8253 and direct from the CPU).
  - `DIAG2000.OBJ` floppy formatted all of a blank 720 KB disk, wrote 38 of its 80 cylinders, and the read test verified the first cylinders, with 0 errors. Printer: the character pattern arrived complete.
  - `DIAG2000.OBJ` RS-232, at real CPU speed (`PACING=1`; the unpaced simulator runs out the program's wait loops): polling passed all 256 characters at 300 to 9600 baud. Interrupt mode stops with `DSR line is not ready` when all of the plug it asks for is fitted: the program leaves DTR off after the line test passes and then checks DSR. With pin 22 left open the line test reports RI, DTR stays on, and interrupt mode works at 1200 baud.
  - `HDDIAG.EXE` (10 MB): format, and the sequential, slew and random reads and writes, 0 errors. `JHDSYS.EXE`: format, seek, read, continuous read and continuous write & read, all with status `50`. Each ran for part of the disk only.
  - `--serial-loopback` had DCD on RTS and RI open. It is now the plug the programs ask for: pins 2-3, 4-5 and 6-8-20-22. `--keys` also takes `rshift`, `kp0` to `kp9` and `kpdot`.
- [x] **I/O port logging**: `--log-io` shows the exact byte port (odd ports included), 2-digit byte or 4-digit word data, the real data of port reads, and the port address of DMA cycles.

## 8. Software Compatibility Findings

Tested in Verilator (`Vtandy2k_sim --headless`, Rev 2 BIOS) using disk images from `Tandy2K/Tandy2000`.

### DeskMate (`26-5316`, `Version 01.01.00`, `DESKMATE.IMD`)
- [x] **Boots to password prompt**: 720 KB `TANDY2.1` disk boots cleanly to `Enter Password:` (`01/01/80 12:00am`) and exits cleanly back to `B>` on blank Enter. Password protection is embedded directly inside `DESK.EXE` on the archived image (deleting `ALARM.ARM` does not clear it; no core/RTL bug).

### DeskMate II (`26-25-1164`, `Version 01.00.00`, `DMII1OF3–3OF3.IMD`)
- [x] **Desktop (`DMII2OF3.IMD`)**: 720 KB `TANDY2.1` disk boots cleanly into the **640×400 4-color** desktop (`Text`, `Worksheet`, `Filer`, `Telecom`, `Calendar`, `Mail`, `[F1]–[F10]`).
- [x] **Worksheet**: Keyboard navigation (`Right` + `Enter`) launches the full **640×400** spreadsheet (`R 1 C 1`, `Free Memory 59478`) cleanly. *(Note: `DMII1OF3.IMD` and `DMII3OF3.IMD` are 360 KB `Tandy557` disks containing system/sample files.)*

### Microsoft Windows 1.01 for Tandy 2000 (`WIN101D1–D5.IMD` + `WINDRVT.IMD`)
- The `Tandy2K/Tandy2000` archive ships Heath/Zenith Windows 1.01 with the `WINDRVT.IMD` Tandy 2000 drivers already integrated (`SETUP.EXE` == `SETUPT20.EXE`, `T20COLOR.DRV`, `T20MONO.DRV`, `TANKEYBD.DRV`, `TANMOUSE.DRV`, `TANSYSTM.DRV`, `TANSOUND.DRV`, `T20COMM.DRV`, `TANOLDAP.MOD`).
- [x] **`SETUP.EXE` install to 10 MB WD1010 HD (`C:\WINDOWS`)**: Runs cleanly and builds `WIN.COM` (`4,909` B), `WIN100.BIN` (`181,408` B without mouse; `182,448` B with Digi-Mouse), `WIN100.OVL` (`219,056` B / `219,088` B), `WINOLDAP.MOD` (`20,112` B), `WINOLDAP.GRB` (`1,133` B), `SPOOLER.EXE` (`13,216` B), and `WIN.INI` (`1,857` B).
- [x] **MS-DOS Executive (`WIN`)**: Boots cleanly at `768 KB` RAM in full **640×400 8-color Hi-Res** mode (blue title bar, yellow menu bar, crisp file listing, dithered bright-green icon tray, drives `A/B/C/D C:\WINDOWS`).
- [x] **`CLOCK.EXE` (`WIN CLOCK`)**: Renders analog clock cleanly at 640×400 8-color; second hand ticks forward live between frame 165 and frame 185 (verifying timer IRQs and live GDI repainting).
- [x] **`REVERSI.EXE` (`WIN REVERSI`)**: Renders 8-color dithered 3D checkerboard, red/blue pieces, menu bar, cursor, and minimized MS-DOS Executive icon with zero glitches.
- [x] **Digi-Mouse (`TANMOUSE.DRV`)**: After fixing `0x02FE` bit 6 (`~mouse_btn[2]`) so idle reads `0x70`, `TANMOUSE.DRV` detects the Digi-Mouse (`0x02FE & 0x70 == 0x70`), renders the arrow cursor at center screen in MS-DOS Executive (`768 KB` RAM, 640×400 8-color), and tracks injected `--mouse` motion deltas smoothly down-right via 40 Hz `'A'` polling packets.
- [x] **Mouse buttons**: clicks, double-clicks, dragging through menus and drawing in Paint with the button held all work. With `Left/right mouse buttons swapped` set in the Control Panel, the right button does the left one's job, which also covers status bit 5. Windows doubles moves of more than 2 counts per packet, so scripted `--mouse` moves go twice as far unless they are small. Moving and clicking were also checked at real CPU speed (`PACING=1`, color), where Windows started both from floppy and from C: with no floppy.
- [x] **Monochrome (`T20MONO.DRV`)**: installs with `SETUP` and boots from C: in 640×400 black and white. MS-DOS Executive, Control Panel and Reversi draw correctly, also with `--monitor vm1`, and `End Session` returns to the DOS prompt.
- `SETUP` adds `MPI-350=MPI` to `[fonts]` in `WIN.INI` even with no printer chosen. No `MPI.FON` is on the disks, so Windows asks for it at every start: choose Cancel or remove the line. Paint shows its menu names with a literal `&`. Neither is a core problem.

### Tandy 2000 BASIC (`BASIC.EXE` on `DOS02112.IMD`)
- [x] **Graphics modes**: a test program drew with `LINE`, `CIRCLE`, `PAINT`, `DRAW`, `GET`/`PUT` and `PALETTE` in `SCREEN` 1 (320×200), 2 (640×200), 3 (640×400 color) and 4 (640×400 monochrome), and read points back with `POINT`: no errors. The default colors of modes 1 and 3 match palette 1 in the BASIC manual, and `SCREEN 0` returns to colored text. This version has no line style parameter for `LINE`.
- [x] **`GRAPHICS.BAS`** (Tandy's demo): the function plots (sine wave, parabola, polar flower) are correct. Its bar, line and pie charts were not reached.

### Lotus 1-2-3 Release 1A (`26-5300`)
- The archive has no 1-2-3 **System Disk** (its readme reports imaging errors), so the program itself is untested.
- [x] **Tutorial (`L123TUTO.IMD`, `TUTOR.EXE`)**: runs under its own MS-DOS 2.00, with the same graphics driver (`GD.DRV`) as the PrintGraph disk. The graphing lesson draws bar, stacked bar, line, XY and pie graphs, with hatching, color, titles and legends; the values checked match the worksheet. Bar graphs also show on the `VM-1` monitor setting.
- [x] **PrintGraph (`L123PRTG.IMD`, `GRAPH.EXE`)**: starts and shows its menu. Printing is untested, as no `.PIC` files are on the disks.

### AutoCAD 2.18 (`Incoming/ACAD2KD1–D5.IMD`)
Copied to `C:\ACAD` and run under MS-DOS 2.11.02. No core changes were needed.
- [x] **Setup and drawing**: `ACAD.EXE` has its own Tandy 2000 display driver. The `COLUMBIA` sample (the space shuttle) draws completely in 640×400 color. It takes a while, as all the floating-point math is done in software.
- [x] **Digi-Mouse**: the crosshair follows the mouse and clicks pick points. It needs `DEVICE=MOUSE.SYS` in `CONFIG.SYS` (from `DOS211.IMD`), otherwise AutoCAD says `Mouse is not installed.` The crosshair stays at the bottom edge for the first small moves up; the mouse reports are right, so this is AutoCAD's own driver.
- [x] **Printing and saving**: `PRPLOT` to an Epson gives the same picture as the screen, with a round circle (120 × 72 dots per inch), and `END` writes the drawing to C:.

### VersaCAD Entry Level (`26-5282`, `VERSACAD.IMD`)
- [x] Lines, rectangles, circles and all seven colors draw correctly, and the drawing is still there after leaving and restarting. No core changes were needed. Start it from MS-DOS with `VCAD10`: `IO.SYS` and `MSDOS.SYS` on the disk are only placeholders, so it does not boot by itself.
- It takes its pointer from a drawing tablet on the serial port, not from the Digi-Mouse. Without one, press `F1` and choose `Absolute` to type coordinates.

### Office Programs
No core changes were needed. The Multiplan, SuperCalc3 and MultiMate disks boot by themselves, with MS-DOS 02.00.00, 02.00.03 and 02.00.02. Run in the unpaced simulator only.
- [x] **Microsoft Word** (`26-5314`, `WORD2K.IMD`): loads `EXAMPLE.DOC`, shows bold, underline and italics on screen, saves under a new name, and prints with the DMP-430 driver (`WORDUTIL.IMD`). Its `IO.SYS` is only a placeholder, so start it from MS-DOS. The Digi-Mouse was not tried in Word.
- [x] **Multiplan** (`26-5311`, `MULTIPLA.IMD`): formulas, saving, reloading and printing.
- [x] **SuperCalc3** (`26-5302`, `SUPRCAL3.IMD`): the payroll sheet, line, bar, pie and high-low graphs in monochrome, and printing a sheet (checked to row 34 of 36, when the simulator was closed). Printing a graph was not tried.
- [x] **MultiMate** (`26-5330`, `MMATE.IMD`, version 03.20.00): typing with word wrap, saving to B: and printing. It says `General disk failure` if drive B is empty when creating a document. The other version on `MMBOOT.IMD` was not tried.

### Open Follow-Ups
- [ ] Test the Lotus 1-2-3 System Disk if a good image is found, and PrintGraph output to the printer.
- [ ] Test Windows 1.03 / 1.04 Tandy 2000 builds (not present in `Tandy2K/Tandy2000`) and an unlocked DeskMate 1 (`26-5316`) disk image if sourced.
