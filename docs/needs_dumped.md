# Tandy 2000 chips that need dumping

ROMs and logic chips from the Tandy 2000 that may never have been dumped. If you own a machine, a dump of any of these would help preservation, and some would help this core.

"No dump" means the MAME `tandy2k` driver source used for this project (`tandy2k.cpp`) lists the chip as `NO_DUMP` or names it as missing, or that the chip is in the Technical Reference parts list and no dump is known to this project. The current MAME source was checked in December 2026. Check it again before you start, in case one has turned up since.

## Known boot ROMs

The boot ROM is two 4 KB chips (U48 = even bytes, U47 = odd bytes). Two versions are known, both in the [Tandy2K/Tandy2000](https://github.com/Tandy2K/Tandy2000) archive. The first four digits of each checksum also appear on the chip label (`484A00` = U48, checksum `4A00`).

| Version | U48 (even) CRC32 / checksum | U47 (odd) CRC32 / checksum | Notes |
|---|---|---|---|
| Revision 1 | `ab5de1ef` / `A400` | `28d9e52c` / `8600` | |
| Revision 2 | `a5ee3e90` / `4A00` | `345701c5` / `4600` | Used by this core and MAME |

A machine with any other checksum has an unknown version, so please dump it.

### Dumping the boot ROM without opening the machine

Boot MS-DOS from a spare, writable floppy and enter:

```
debug
m fc00:0 1fff 100
n boot.rom
r cx
2000
w
q
```

This writes the 8 KB ROM to `BOOT.ROM`, with the even and odd bytes already interleaved, ready for `--bios`. Tried in the simulator only: the file matched the ROM exactly.

## Chips with no known dump

### Microcontrollers (most useful for this core)

The core imitates both of these without their original code.

| Chip | Location | Notes |
|---|---|---|
| Keyboard controller ROM | Inside the keyboard | MAME notes that it should be the same as in early Tandy 1000 keyboards |
| 8041 clock/mouse controller ROM | Clock/mouse card | MAME notes that it is probably the same as on the Tandy 1000 ISA clock/mouse card |

Their ROMs are inside the chip. Some types can be read with a suitable programmer or adapter; others need a specialist.

### Main logic board

| Chip | Location | Function (from MAME) |
|---|---|---|
| 82S153 | U62 | Interrupt/DMA |
| 82S153 | U68 | Video |
| 82S153 or PAL16L8A | U95 | Memory timing (MAME lists an 82S153, the Technical Reference parts list a PAL16L8A) |
| PAL10L8 | U82 | Video |
| PAL16L8A | U102 | Bus interface |
| PAL16L8A, or PAL20L8 on some boards | U103 | Bus interface |

### Hard disk controller

| Chip | Location | Function |
|---|---|---|
| PAL16R6A | U16 | Data separator and write precompensation |

### Hi-Res graphics board (26-5140, with 26-5141 color upgrade)

Listed in the Technical Reference, not mentioned by MAME.

| Chip | Location | Notes |
|---|---|---|
| PAL16L8A | U55 | Two versions: the color upgrade replaces the monochrome one, so both are wanted |
| 82S153 | U69 | "IFL Decode" |

### External RAM board (26-5161)

Listed in the Technical Reference, not mentioned by MAME.

| Chip | Location |
|---|---|
| PAL12L6 | U30 |
| PAL12L6 | U31 |
| PAL16R4 | U42 |
| PAL14L4 | U71 |

PALs and 82S153s need a programmer that supports them. If the security fuse is blown, the chip will not read back correctly. The registered parts (PAL16R4, PAL16R6A) are also harder to recover from a locked chip than the others.

## Before you remove a chip

- Photograph both sides of the board and every chip label, and note the board revision.
- Work with the power off and unplugged, and use anti-static precautions.
- Remove socketed chips only. Do not desolder a chip from a working machine just to dump it.
- Read each chip at least twice and compare the results. Keep the checksums with the files.

## Disks

Floppies fade, so image these first. The Tandy2K archive has MS-DOS 2.11.02 and 2.11.03 and many applications; anything that is not there is worth imaging. Images that keep the original sector layout, such as ImageDisk `.IMD` files, are best.
