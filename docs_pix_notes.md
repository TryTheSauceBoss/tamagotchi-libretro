# Tamagotchi Pix bring-up notes

Status: the Pix firmware (`25q64.u5`, unencrypted Sonix SNC7320 load table)
boots through its RTOS start-up and reaches the FreeRTOS idle loop on
Capybara's Cortex-M model. Nothing is shown yet: the picture comes from a
display compositor that is not modelled.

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

Next: the display compositor (0x4005_0000 registers, LUTs at 0x4005_1000 and
0x4005_1400, layer/sprite memory at 0x4005_4000-0x4005_7FFF, frame size
0x80 x 0x80 at 0x80/0x84) and the touch/buttons.

Tool: `paradise/examples/pix.rs` traces the boot (STOPAT, WATCH, LOGPAGE,
FORCE, DUMP, HEAPWALK, RAWDUMP environment variables).
