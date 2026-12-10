# Tamagotchi Smart bring-up tools (work in progress)

The Smart runs on a GeneralPlus GPL951 with a u'nSP 2.0 CPU. `src/unsp.c` is a
C conversion of MAME's u'nSP interpreter (GPL-2.0-or-later), not wired into the
core yet.

- `probe.c`: standalone runner for a Smart SPI flash dump, with the SoC
  peripherals worked out so far (SPI flash controller, RTC, system DMA,
  timers, timebase, interrupt lines, TFT frame interrupt, sprite DMA).
  Build: `gcc -O2 -I../../src -o probe probe.c ../../src/unsp.c ../../src/gpl_ppu.c`; `FRAMES=60` writes a PPM of the PPU output every 60 frames.
- `udasm_main.cpp`: a u'nSP disassembler built from MAME's
  `src/devices/cpu/unsp/unspdasm*.cpp` with `udasm_shim.h` standing in for
  `emu.h`.

The boot ROM is not needed: the flash's own vectors at word 0xFFF0 (byte
0xDFE0) start the firmware.
- `src/gpl_ppu.c`: the GeneralPlus PPU (tilemaps, sprites, palettes), converted to C from MAME's `gpl_renderer.cpp` (BSD-3-Clause). On the GPL951 the PPU reads graphics from the SPI flash linearly (word address minus 0x9000), not through the CPU's 22-bit window.
