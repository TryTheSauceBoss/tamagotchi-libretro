# Tamagotchi Pix bring-up notes

Status: the firmware boots, the sprite engine is rendered and the three
buttons work: continue/reset menu, clock check, the pet scene and the status
screen all show. No sound, camera or touch yet; affine (rotated or scaled)
sprites and any background layers are not modelled.

What was needed so far:

- SRAM 512 KB (was 128 KB) and 8 MB PSRAM at 0x3000_0000 (heap at 0x3010_0000, 6 MB).
- XIP window preset from the load table (the Pix calls XIP code before
  programming the XIP controller).
- CPU: SVC, PendSV, PSP-aware exception return, NVIC/SHPR priorities with
  BASEPRI masking (FreeRTOS), and a Thumb LDM fix (no write-back when the base
  is in the register list; this corrupted the firmware heap).
- I2C controller at 0x4001_1000 (CTRL 0x00: 0x20 start, 0x10 stop, 0x04/0x02
  read with ACK/NACK; STATUS 0x04: bit5 done, bit4 start, bit2 NACK, bit1 ACK,
  bit0 RX; TX 0x08; RX 0x0C) with a PCF8563 RTC at 0x51.
- LCD controller at 0x4005_0000: panel byte port 0xC0/0xC8 (ST7735-style
  128x128 RGB565 init), panel TE on 0xB4 bit 1.
- IRQ 4 is a 1 ms tick (handler at 0x37CE runs timer callbacks). For now it
  comes from Capybara's test tick: SONIX_TIC=4:96000. The real source is not
  identified yet.

Display engine (as far as known, see `PixBoard::render`):

- Sprite table, 256 x 8 bytes at 0x4005_6800 (the game copies a shadow from
  0x1801_002C each frame); affine parameters follow (64 x 16 bytes, unused yet).
- Palettes at 0x4005_4800: 16-colour banks of BGR555, bit 15 = transparent.
- Character RAM at the address in register 0x4C (0x1801_8000), sprite data
  linear, LSB-first, at number x sprite size in bytes.
- Entry: w0 number; w1 X from centre (sign in w3 bit 6); w2 Y upward from
  centre, width code bits 10-12, height code bits 13-15 (8 << code);
  w3 depth bits 0-1 (2/4/8 bpp), palette bits 8-11, visible bit 15.

Buttons: GPIO port 2 pins 0-2, read through bit-band, high while pressed.

Next: sound, touch, affine sprites, the real 1 ms tick source, register 0x6C
(probably fade level) and 0x74 (effects).

Tool: `paradise/examples/pix.rs` traces the boot (STOPAT, WATCH, LOGPAGE,
FORCE, DUMP, HEAPWALK, RAWDUMP environment variables).
