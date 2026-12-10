# Tamagotchi Smart bring-up tools (work in progress)

The Smart runs on a GeneralPlus GPL951 with a u'nSP 2.0 CPU. `src/unsp.c` is a
C conversion of MAME's u'nSP interpreter (GPL-2.0-or-later), not wired into the
core yet.

- `probe.c`: standalone runner for a Smart SPI flash dump, with the SoC
  peripherals worked out so far (SPI flash controller, RTC, system DMA,
  timers, timebase, interrupt lines, TFT frame interrupt, sprite DMA).
  Build: `gcc -O2 -I../../src -o probe probe.c ../../src/unsp.c`
- `udasm_main.cpp`: a u'nSP disassembler built from MAME's
  `src/devices/cpu/unsp/unspdasm*.cpp` with `udasm_shim.h` standing in for
  `emu.h`.

The boot ROM is not needed: the flash's own vectors at word 0xFFF0 (byte
0xDFE0) start the firmware.
