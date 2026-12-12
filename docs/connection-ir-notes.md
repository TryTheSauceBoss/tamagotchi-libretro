# Connection v3 infrared: research notes

Work in progress. Nothing here is wired into the core yet.

## What the firmware's factory test code shows

The fixed bank holds a factory test program at $C000 (reset at $C000, IRQ at $C03C,
dispatch on the value read from port $08). Its tests name hardware the game itself
never seems to touch:

- $19-$1F look like a serial (UART-style) block: $19 control (write $20 to reset,
  then $C0 to enable), $1A status (bit 0 ready, bit 7 byte received), $1E/$1F baud
  divisor (table at $C3FE/$C408, normal init $004B), $1B data. Test $C3AE sends
  $50..$FF and checks each byte comes back (loopback).
- IRQ flag bit 6 = serial TX ready, bit 7 = serial RX (from the test IRQ handler).
- $14-$17 is a second tone/timer channel (same layout as $10-$13); test $C4FE runs it
  as a carrier together with the serial block, which is what an IR transmitter needs.
- $30-$36 is another serial block (SPI-like, test $C430).

## What the game does

- The game only ever enables IRQ mask $2C (bits 5, 3, 2). It never enables bits 6/7.
- No game code found that reads or writes $19-$1F or $30-$36 (zero-page or absolute).
- Connection menu: icon 10 = FRIEND/PRESENT/POINT/FAMILY list; icon 14 (heart) = connect.
  Heart + B shows the stand-by face; B again returns to the main screen in under
  two seconds with no I/O beyond the usual timer/LCD/EEPROM registers.
- FRIEND needs $04FE/$04FF != 0 (set by bank 0 $9328/$933B).

## Next things to try

- Emulate the $19-$1F block (with loopback between two instances) and see whether the
  heart stand-by path changes once the status register reports ready.
- Trace the heart icon's second B press on a pet that is old enough (the manual says
  both must be past baby/child) — the child save used so far may be refused silently.
