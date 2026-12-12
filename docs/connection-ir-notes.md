# Connection v3 infrared

How the Connection V3 talks over infrared, as worked out for this core.

## Hardware

- Transmit: port $0B bit 2 drives the IR LED (with $2B bit 2 set as output).
  The firmware toggles it in a software loop (bank 0 $926C, about 26 cycles a
  period) to make the carrier.
- Receive: port $0A bit 2 is the demodulator output, low while a carrier is
  seen ($2A bit 2 clear = input). The firmware polls it in counted loops
  (bank 0 $8FE4-$91A0).
- No interrupts are involved; everything is cycle-counted at the nominal
  4 MHz.

## Framing (bank 0 $91A3 transmit, $8FE4 receive)

- Start: two long marks (about 9600 cycles), then a space of about 2350 cycles.
- Each byte, LSB first: a 468-cycle mark, then a 700-cycle space for 0 or a
  1288-cycle space for 1. The first byte is the negated length.
- The receive thresholds come from RAM $016C-$016F, computed at boot from a
  clock calibration (fixed bank $DC03 calling bank 2 $AD4D). That routine
  counts the tone timer ($10/$11, counting at CPU/64) across one tick of the
  level-2 voltage detector and expects about 31250, giving 1000 in
  $03A4/$03A5 and thresholds $7A/$B8/$DF/$D4.

## Emulation

- `src/conn.c` holds two consoles; `cn_run_pair` runs them to the same link
  time in 24-cycle slices. A receiver sees a carrier while the other console's
  LED lit within the last 96 cycles.
- The tone timer reads back its count, so a fresh boot calibrates correctly.
  Saves from before that have zero thresholds; loading one puts in the
  nominal values.

## Factory test program

The fixed bank also holds a factory test program at $C000 that exercises a
UART-style block at $19-$1F, a second tone channel at $14-$17 and an SPI-like
block at $30-$36. The game itself never uses them.

## Menus

Connection icon = the sixth icon ($70 = 6). B opens PLAYMATE? (VER.3 /
OTHERS), then GAME / PRESENT / VISIT, then STAND BY. The pet is refused if
$6C bit 0 is set (needs care) or other state flags are set.
