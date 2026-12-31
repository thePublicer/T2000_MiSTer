# Tandy 2000 / Tandy 2000HD for MiSTer FPGA

MiSTer FPGA core for the **1983 Tandy TRS-80 Model 2000 / 2000HD** personal computer, ported from MAME (`tandy2k.cpp`, `tandy2k_hdc.cpp`) and reusing the `s80x86` Intel 80186 CPU core, `i80186_pcb` Peripheral Control Block, `i8272_fdc` Floppy Controller, and `tandy2k_ddram` DDR3 adapter from [`Mindset_MiSTer`](https://github.com/thePublicer/Mindset_MiSTer).

## Architecture

| Subsystem | Module | Description |
|-----------|--------|-------------|
| CPU | `rtl/s80x86/` | Intel 80186 ISA core paced at 8.000 MHz (from 56.000 MHz `clk_sys`) |
| 80186 timing | `rtl/i80186_timing.sv` | Data sheet clocks for every instruction, bus cycles for fetches, wait states, DMA and refresh |
| 80186 PCB | `rtl/i80186_pcb.sv` | Relocatable PCB (default `0xFF00`), 3 timers (2.0 MHz), 2-ch bus-master DMA, PIC with external dual-8259A cascade mode (`INT0`/`INT1`) |
| Dual PIC | `rtl/i8259a.sv` | `PIC0` (`0x0060-0x0063` → `INT0`) and `PIC1` (`0x0070-0x0073` → `INT1`) |
| Timer / Speaker | `rtl/i8253_pit.sv` | `0x0040-0x0047`: Ch0 1.0 MHz speaker, Ch1 2.0 MHz UART baud clock, Ch2 2.0 MHz refresh |
| Parallel / KBD Mux | `rtl/i8255a_ppi.sv`, `rtl/tandy2k_printer.sv` | `0x0050-0x0057`: Centronics Port A with Mode 1 handshake (`PIC1 IR3`) to a virtual printer that prints to a mounted file, muxed Port B (printer status / keyboard scancode / PCB rev `0x03`), Port C control |
| Serial | `rtl/i8251a_uart.sv` | `0x0010-0x0013`: Intel 8251A USART, asynchronous mode (`rxrdy \|\| txrdy` → `PIC0 IR2`) |
| Floppy Controller | `rtl/i8272_fdc.sv` | `0x0030-0x0033` (MSR/FIFO), `0x0080` (DMA), `0x0004` (`FLDTC`): Intel 8272A dual 720 KB QD floppy drives |
| Hard Disk (2000HD) | `rtl/tandy2k_hdc.sv` | `0x026C` (reset), `0x0270-0x027F`: WD1010/WD1100-11 HDC (`PIC0 IR6`, DMA ch 3), two drives (`C:`, `D:`) |
| Video | `rtl/tandy2k_video.sv` | SMC CRT9007 VPAC (`0x0100-0x017F` low) + Address Control (`0x0100-0x017F` high) + dual CRT9212 DRB + CRT9021B VAC text mode (80x25, 4 KB char RAM at `0xF8000`) + 3-plane 640x400 8-color Hi-Res board (`0xE0000-0xE7FFF`, palette `0x0180-0x018F`, plane select `0x01A0`) |
| Keyboard | `rtl/tandy2k_kbd.sv` | PS/2 Set-2 → Tandy 2000 HLE scancode translator (`PIC1 IR0`), key repeat, Caps/Num Lock lights |
| Clock / Mouse | `rtl/tandy2k_clkmouse.sv` | `0x02FC-0x02FF`: SAB3019-compatible RTC (synced from MiSTer `RTC`) + PS/2 mouse (`PIC1 IR2`) |
| System RAM | `rtl/tandy2k_ddram.sv` | 128 KB–896 KB configurable system RAM in MiSTer DDR3 (`0x00000-0xDFFFF`) |

## BIOS ROM Setup

Place an 8 KB interleaved BIOS image named `boot.rom` in `/media/fat/games/T2000/` on your MiSTer SD card. It is formed by byte-interleaving the two 4 KB MAME Tandy 2000 EPROMs (`484a00.u48` even bytes, `474600.u47` odd bytes):

```bash
python3 -c '
e = open("484a00.u48", "rb").read()
o = open("474600.u47", "rb").read()
open("boot.rom", "wb").write(bytes(b for pair in zip(e, o) for b in pair))
'
```

## Creating a Blank WD1010 Hard Disk Image (Tandy 2000HD)

The WD1010/WD1100-11 hard disk controller (`rtl/tandy2k_hdc.sv`) uses raw 512-byte sector images (`.img` or `.hdv`) and auto-selects geometry from file size:

| Capacity | Drive Profile | Geometry (C × H × S) | Sectors | Exact Size (bytes) |
|----------|---------------|----------------------|---------|--------------------|
| 5 MB | Exact size only | `306 × 2 × 17` | `10,404` | `5,326,848` |
| 10 MB | Tandon TM502 (≤ 12 MB) | `306 × 4 × 17` | `20,808` | `10,653,696` |
| 15 MB | Exact size only | `306 × 6 × 17` | `31,212` | `15,980,544` |
| 20 MB, 8 heads | Exact size only | `306 × 8 × 17` | `41,616` | `21,307,392` |
| 20 MB | 20 MB MFM (> 12 MB) | `615 × 4 × 17` | `41,820` | `21,411,840` |
| 30 MB | Exact size only | `615 × 6 × 17` | `62,730` | `32,117,760` |

To make one of the other sizes, use its sector count or exact size in the commands below.

### In the Simulator

`Windows > Drives & Media` makes blank images of 5, 10, 15, 20 (4 heads) and 30 MB and mounts them as `C:` or `D:`. It never replaces a file that exists. Reset the machine afterwards.

### Linux / macOS

```bash
# 10 MB blank WD1010 image (Tandon TM502: 306x4x17x512 = 10,653,696 bytes)
dd if=/dev/zero of=hd10m.img bs=512 count=20808

# 20 MB blank WD1010 image (615x4x17x512 = 21,411,840 bytes)
dd if=/dev/zero of=hd20m.img bs=512 count=41820
```

### Cross-Platform (Python 3 — Linux / macOS / Windows)

```bash
# 10 MB
python3 -c 'open("hd10m.img", "wb").truncate(306 * 4 * 17 * 512)'

# 20 MB
python3 -c 'open("hd20m.img", "wb").truncate(615 * 4 * 17 * 512)'
```

### Windows (PowerShell / Command Prompt)

```powershell
# 10 MB
fsutil file createnew hd10m.img 10653696

# 20 MB
fsutil file createnew hd20m.img 21411840
```

### Preparing the Blank Image in Tandy 2000 MS-DOS

1. Mount a Tandy 2000 MS-DOS 2.11 system disk containing `HFORMAT.COM` in Drive A: and the blank `.img`/`.hdv` in Hard Disk C: (on MiSTer OSD under `Mount Hard Disk C:`, or in the simulator via `--fdd0 dos211_hd.imd --hdd hd10m.img`).
2. Boot from Floppy A:, then run Tandy's hard disk utility (`HFORMAT /S /B`, as used by `CONFIGHD.BAT`) to low-level format, partition, and install MS-DOS onto Drive C:. At the bad track prompt press Enter, then press any key to start formatting. (Note: Tandy 2000 MS-DOS 2.11 uses `HFORMAT` rather than IBM `FDISK`, and a blank unformatted image will return `Bad unit error reading drive C` if accessed before `HFORMAT` initializes it.)
3. For any size other than 10 MB, add `/P`: plain `HFORMAT` always formats 10 MB. Enter `HFORMAT C:/P`, press Enter for the interleave factor, type the number of heads and then the number of cylinders from the table above (`4` and `615` for 20 MB), then press Enter at the bad track prompt. Add `/S/B` to make the disk bootable.
4. For a second hard disk, mount another image as Hard Disk D: (`--hdd2` in the simulator) and format it with `HFORMAT D:`. With only one disk, MS-DOS waits out a timeout for the missing drive while booting (about 0.7 s on this core).
5. To boot from Drive C:, start the machine with no disk in Floppy A:.
6. On exit in the Verilator simulator (or on eject in the ImGui Drives window), any writes to a writable raw `.img`/`.hdv` file are automatically flushed back to disk.

## Printing to a File

MiSTer cannot make a mounted file longer, so create a file of zeros first, for example 1 MB, with a `.prn` or `.txt` name:

```bash
dd if=/dev/zero of=printer.txt bs=1024 count=1024
```

1. Copy it to the SD card and mount it in the OSD under `Mount Printer Output:` (or use `--printer-img printer.txt` in the simulator).
2. Print from the Tandy 2000. A part-filled 512-byte block is saved after 2 seconds without printing, so wait a moment before you eject the file or switch off.
3. Mounting a file that already holds output adds to it, starting at the next 512-byte block. When the file is full or read-only, MS-DOS reports `No paper`. Without a mounted file, the printer is ready and its output is dropped.

The file holds exactly what software sent. MS-DOS ends lines with a carriage return only, so convert it for a modern text editor:

```bash
tr -d '\000' < printer.txt | tr '\r' '\n' > listing.txt
```

## Simulation & Verification

Requires `verilator` and `g++`. For the interactive SDL2 GUI simulator, install `libsdl2-dev` (and optionally `libpng-dev` and `pkg-config`):

```bash
# Run the 18 keyboard, 17 serial chip, 23 floppy controller, 86 CPU speed and 234 automated full-system hardware regression tests
make -C sim test

# Run the full-system tests with the CPU at its real 8 MHz speed, as on MiSTer
make -C sim test-paced

# Format a hard disk with MS-DOS and boot from it (needs the simulator below, and your own boot ROM and
# MS-DOS 2.11.02 system disk; takes about 8 minutes)
sim/test_hdboot.sh boot.rom dos211.imd

# Build the interactive SDL2 + Dear ImGui Verilator simulator
make -C sim sim

# The same with the CPU held to its real 8 MHz speed, as on MiSTer (the default build runs it unpaced)
make -C sim sim PACING=1 BUILD_DIR=build_paced
```

### Running the SDL2 GUI Simulator

```bash
# Boot with an 8 KB interleaved BIOS ROM and a 720 KB raw or ImageDisk (.IMD) floppy
./sim/build/Vtandy2k_sim --bios boot.rom --fdd0 DOS211.IMD

# Or auto-interleave split 4 KB EPROMs (U48 even, U47 odd) + mount a WD1010 HD image
./sim/build/Vtandy2k_sim --rom-lo 484a00.u48 --rom-hi 474600.u47 --hdd hd10m.img --ram 768

# Headless batch run with PNG screenshot
./sim/build/Vtandy2k_sim --headless --bios boot.rom --fdd0 dos211.img --frames 10 --screenshot out.png
```

Notable CLI options: `--bios`, `--rom-lo`/`--rom-hi`, `--fdd0`, `--fdd1`, `--hdd`, `--hdd2`, `--fdd0-ro`, `--fdd1-ro`, `--hdd-ro`, `--hdd2-ro`, `--ram <128..896>`, `--no-hdc`, `--no-hires` (same as `Hi-Res Board` under `Hardware` in the MiSTer OSD; graphics programs need the board), `--real-floppy` (same as `Floppy Speed: Original` under `Hardware` in the MiSTer OSD; the simulator runs floppies without delays unless you give it), `--serial-loopback`, `--gui`/`--headless`, `--no-imgui`, `--no-audio`, `--scale <N>`, `--monitor <color|green|amber|vm1>` (same as `Monitor` under `Audio & Video` in the MiSTer OSD; `vm1` shows what a VM-1 on the monochrome connector would: text, or Hi-Res plane 0 only), `--scanlines`, `--cycles <N>`, `--frames <N>`, `--reset-at <frame>`, `--screenshot <out.png>`, `--wav <out.wav>`, `--printer <out.bin>`, `--printer-img <file>`, `--control`, `--log-io`, `--log-fdc`, `--log-hdc`, `--log-vpac`.

### GUI Windows

- **Drive lights**, in the menu bar: one for each of `A:` to `D:`, green while the drive is in use and red while it writes.
- **Windows > Drives & Media**: mount, eject and swap disks, and make blank hard disk images.
- **Windows > Serial & I/O Log**: bytes sent (`TX`) and read (`RX`) by software on the serial port, and floppy, hard disk, video or all I/O port accesses while the window is open, with the time in the Tandy's milliseconds. `Copy All` puts the log on the clipboard.

### Live control

`--control <folder>` (with `--headless`) lets you drive a running simulator, so a long start-up only has to happen once. It runs the commands added to `<folder>/in`, one per line, and writes each to `<folder>/log` with the frame it ran at. While there is nothing to do, the machine stands still. `sim/simctl.sh` sends commands and waits until they are done:

```bash
mkdir /tmp/t2k
sim/build/Vtandy2k_sim --headless --bios boot.rom --fdd0 dos.imd --control /tmp/t2k &
sim/simctl.sh /tmp/t2k 'wait 90' 'keys enter' 'wait 10' 'keys enter' 'wait 10' 'type dir' 'keys enter' 'wait 30' 'shot dir'
```

| Command | What it does |
|---|---|
| `keys enter f1 +shift a -shift` | Press keys, with the names used by `--keys` (`+` only down, `-` only up) |
| `type dir a:` | Type the rest of the line |
| `mouse 5:-3:0 0:0:1 0:0:0` | One `<right>:<down>:<buttons>` report per frame |
| `wait 30` | Run for 30 frames |
| `shot name` | Save the picture as `<folder>/name.png` |
| `mount a disk.img` / `eject a` | Change the disk in drive `a` to `d` (`:ro` after the file name for read-only) |
| `save c copy.img` | Write a drive's contents to another file |
| `reset`, `log on`, `log off` | Reset the machine; list I/O port accesses in the simulator's output |
| `fork folder2` | Make a copy of the running machine, controlled from `folder2`, which must exist. The copy never changes your disk images: use `save` to keep a disk. Not on Windows |
| `quit` | Save changed disks and stop |

Empty the folder before using it again, or the old commands run again. `sim/test_control.sh` checks all this without a boot ROM.

### GUI Hotkeys

All `F1`–`F12` keys pass directly through to the Tandy 2000; simulator controls use `Ctrl+Shift`:

- **Left-click screen** / **Right Ctrl** (`Ctrl+Shift+G`): Capture / release mouse
- **Ctrl+Shift+O**: Toggle Dear ImGui menu bar & windows
- **Ctrl+Shift+P**: Pause / Resume
- **Ctrl+Shift+R**: Hard Reset
- **Ctrl+Shift+S**: Save PNG screenshot (`tandy2k_screenshot_NNN.png`)
- **Ctrl+Shift+X**: Swap Floppy A: ↔ B:
- **Ctrl+Shift+M**: Mute / Unmute speaker
- **Ctrl+Shift+F**: Toggle fullscreen
- **Ctrl+Shift+Q**: Quit

## FPGA Build

Open `T2000.qpf` in **Intel Quartus Prime 17.0.2** and compile to generate the MiSTer `.rbf` bitstream.
