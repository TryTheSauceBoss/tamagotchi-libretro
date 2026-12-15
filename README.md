# Bandai - Tamagotchi (multi-model libretro core)

One RetroArch core for several Tamagotchi generations. It looks at the ROM and
picks the right emulator:

| ROM | Size | Emulator inside the core |
|---|---|---|
| Tamagotchi P1, P2 | 12 KB | [TamaLIB](https://github.com/jcrona/tamalib) (Epson E0C6S46) |
| Tamagotchi Angel, Mothra, other E0C6S48 devices | 16 KB | TamaLIB (E0C6S48 mode) |
| TamaTown Tama-Go | 640 KB | This core's own 6502 + GeneralPlus hardware model (LCD, buttons, clock, sound, EEPROM) |
| Tamagotchi iD, iD L, P's, 4U / 4U+ (experimental) | 8 MB flash dump, or 4 MB firmware image | This core's own Epson S1C33 CPU + board model (colour LCD, buttons, clock, beeps and melodies, flash saves) |
| Tamagotchi m!x (experimental) | 8 MB `mx29lv640et.u4` flash dump (MAME's `tamamixm.zip` works as is) | The same S1C33 CPU + a model of the m!x's S1C33L27 chip (its timers, interrupt controller, real-time clock, battery check, buttons, piezo melodies, flash saves) |
| Tamagotchi Meets / On (experimental) | 8 MB `fw_tg18_*.bin` firmware (all EN and JP versions) | This core's own ARMv5TE CPU + GeneralPlus board model (colour LCD, buttons, real-time clock, sleep/wake, piezo sound, flash saves). Like the real toy, the screen goes dark when it sleeps: press any button to wake it |
| Tamagotchi Smart (experimental) | 16 MB SPI flash dump (`GP-SPIF-HEADER` at the start; ENG and JP firmware) | This core's own u'nSP 2.0 CPU (from MAME) + GeneralPlus GPL951 board model (sprite PPU, 4-corner touch screen, home button, real-time clock, sleep/wake, sample sound, flash saves) |
| Tamagotchi Connection V3 (US/EU) | 512 KB | This core's own 6502 + Connection hardware model (LCD, buzzer, EEPROM, clock) |
| Tamagotchi Pix (experimental) | 8 MB (`tamapix.zip` / `25q64.u5`) | Capybara's ARM model + this core's Pix board and sprite-engine model (beeps; no camera or touch yet) |
| Tamagotchi Paradise (all shells), My Lab Tamagotchi | 16 MB flash dump | [Capybara](https://github.com/infinition/capybara) SNC73410 models |

Not supported yet: Uni (its ESP32 firmware is encrypted per device), the Smart's step counter, the 4U's NFC touch spots and phone app,
and
Connection versions other than V3 have not been tested (other 512 KB
Connection dumps with the same chip may work). The core tells you if it can't
run a ROM.

A ROM that is really a ZIP archive with a `.bin` name (RetroArch only unpacks
`.zip` files) is opened too: the core loads the ROM inside it.

## Folder layout

Nothing goes in the BIOS folder; no BIOS is needed.

```
RetroArch/
├── cores/
│   └── tamagotchi_libretro_android.so      (installed via Load Core > Install or Restore a Core)
├── info/
│   └── tamagotchi_libretro.info            (optional: gives the core its display name)
├── system/
│   └── tamagotchi/
│       ├── keys/<id>.key                   (created automatically, Paradise/My Lab only)
│       └── link/<partner rom>.bin          (optional: the second console for linking, see below)
└── saves/
    ├── <rom name>.tama                     (classic models)
    ├── <rom name>.tgo                      (Tama-Go, includes its EEPROM)
    ├── <rom name>.cnv                      (Connection, includes its EEPROM)
    ├── <rom name>.colsav                   (iD / iD L / P's / 4U / m!x: the flash sectors the game rewrote)
    ├── <rom name>.mtsav                    (Meets / On: the flash sectors the game rewrote + clock offset)
    ├── <rom name>.smsav                    (Smart: the flash sectors the game rewrote + clock)
    ├── <rom name>.pdzsav                   (Paradise / My Lab)
    ├── <partner rom>.pdzsav                (the linked console's own save)
    ├── <rom name>.link.pdzsav              (the linked console, when both are the same ROM)
    ├── <partner rom>.cnv                   (a linked Connection's own save)
    ├── <partner rom>.colsav                (a linked iD / iD L / P's / 4U's own save)
    ├── <rom name>.link.colsav              (the same, when both are the same ROM)
    ├── <partner rom>.mtsav                 (a linked Meets / On's own save)
    ├── <partner rom>.smsav                 (a linked Smart's own save)
    ├── <rom name>.link.smsav               (the same, when both are the same ROM)
    ├── <rom name>.link.mtsav               (the same, when both are the same ROM)
    └── <rom name>.link.cnv                 (a linked Connection, when both are the same ROM)

ROMs/Tamagotchi/                            (anywhere you like)
├── tama.bin
├── TamagotchiP2.bin
├── TamagotchiAngel.bin
├── tamamot.bin
├── tamago.bin
├── Tamagotchi_v3_us_eu.bin
├── fw_tg14_en_v53_2012_04_30_iDLE.bin
├── tamamixm.zip                            (m!x; or the unzipped mx29lv640et.u4)
├── Tamagotchi_P_ENG_Patch.bin
├── tamapix.zip                             (MAME-style zip works as is)
├── Tamagotchi_Paradise_Water.bin
├── Tamagotchi_Paradise_Water.bin.key       (optional, see below)
└── ...
```

## Paradise and My Lab device keys

Paradise dumps are encrypted with a key that lives in the chip, not in the
dump. The first time you load a dump, the core searches for it (a progress bar
shows on screen, a few minutes on a phone) and saves it in
`system/tamagotchi/keys/`. Every later boot is instant.

If you already know a dump's key (Capybara's desktop app finds the same key),
you can skip the search by putting it next to the ROM as `<rom file>.key`,
containing the 8 hex digits, e.g. `5aaf34fb`.

The dumps carry a "low battery" flag from when they were read; the core clears
it, as if you put a fresh battery in.

## Linking two consoles (Paradise playdates, gifts, My Lab, Connection, colour and Meets / On infrared, Smart sound)

The core can run a second Paradise or a My Lab next to the first, with their
prongs connected, so playdates (and breeding), gifts and downloads work like
two toys docked together.

1. Load the partner ROM on its own once, so its key is found and cached.
2. Put a copy of the partner ROM (`.bin` or `.zip`) in
   `system/tamagotchi/link/`. Only one file goes there; the first one by name
   is used. It can be another shell (Land with Water) or the same ROM again
   (a second pet).
3. Quick Menu > Core Options > **Link a second console** >
   enabled, then Close Content and load your main ROM again.

Both screens show side by side. **Select** switches which console the buttons
drive; the pink bar under a screen shows which one has them. Sound from both
plays, each leaning to its own side.

For a playdate: on each console, zoom out to space, open the menu with A,
choose CONNECTION, then PLAYDATE. When both say "connect two devices", press
B on either. Babies can't connect yet ("STILL CAN'T USE!"); from the kid
stage they can.

Tropical and Glacier also have two-player games: CONNECTION > MINI GAMES >
HOCKEY or SHOOTING on both, the same way. Both were tested with two
Tropicals and with two Glaciers: in HOCKEY the puck crosses from one screen to the other and both
keep score; in SHOOTING both count down together, play, and show the result.
The "connect two devices" screen gives up after a while, so set up the second
console quickly once the first is waiting.

**My Lab** goes in the link folder the same way. Its CONNECTION menu is on
the lab computer (the middle spot in the lab's home room). What a My Lab
connection can do depends on the Paradise firmware. Tested with Neon Planets:

- **Sending a pet to the lab:** on the Paradise, CONNECTION > RELEASE; on the
  lab, CONNECTION > LAB INVITE. The Paradise pet flies over and lives in the
  lab's garden from then on, and the Paradise gets a new egg. It needs an
  adult pet.
- **Playdate with a garden pet:** on the lab, CONNECTION > PLAYDATE, pick the
  garden pet and say YES; on the Paradise, CONNECTION > PLAYDATE. Press B on
  the lab when both say to connect. The Paradise pet visits the lab garden.
  The lab needs at least one pet in its garden first.
- SPECIALFOOD on the Paradise goes with the lab's SEND FOOD, which first needs
  a pet saved in the lab's SIMULATION. SEND ITEM needs things made in the
  CRAFT ROOM.

The lab's PLAYDATE also works with the other shells: a Land pet (kid stage)
visited the lab garden in testing, and Water, Sky, Jade Forest, Tropical and
Glacier carry the same lab playdate code. RELEASE and SPECIALFOOD exist only
on Neon Planets; the earlier shells have no code for sending a pet or food to
the lab, so the lab's LAB INVITE and SEND FOOD can't work with them (the toys
behave the same way). As on the toys, RELEASE and SPECIALFOOD need an adult ("STILL
CAN'T USE!" otherwise). A Paradise doesn't open its menus while its pet is
sick or its field is full of poop: cure it at the cell zoom level and clean the
field first.

**Meets / On** link by infrared too. Put a second Meets / On firmware (8 MB
`fw_tg18_*.bin`; the same file is fine) in `system/tamagotchi/link/`, turn
the option on and reload. On both consoles open CONNECTION (the heart icon,
the fourth one: press A, RetroPad Y, four times), pick TAMAGOTCHI and then the
same activity (PLAYDATE, GIFT, MARRY). When both say WAITING, press B on one
of them. The transfer takes about ten seconds, then the visit plays out: one
pet goes over ("I'M OUT") and comes back home afterwards. PLAYDATE was tested
between two Wonder Garden Ons; MARRY needs two adults of opposite sex.
The partner keeps its own save, `<partner rom>.mtsav`, or
`<rom name>.link.mtsav` when both are the same file.

**Connection** links by infrared, like two toys pointed at each other. Put a
second Connection ROM (512 KB, the same dump is fine) in
`system/tamagotchi/link/`, turn the option on and reload. On each console pick
the connection icon (the sixth one: press A, RetroPad Y, five times from the
main screen), then B, choose VER.3 (or OTHERS) and then GAME, PRESENT or
VISIT. When both say STAND BY, press B on one of them. The pet can't be sick, hungry, asleep or
needing attention, or the toy just beeps.

**iD L and P's** (and probably the iD and 4U, not tried yet) link by infrared
too, with each other or across models (a P's visits an iD L). Put the partner's dump (any size, zipped is
fine) in `system/tamagotchi/link/`, turn the option on and reload. On both,
pick the heart icon (the fifth), then B, the partner's model (iDL, or TAMA
iDL on the P's) and an activity (PLAY, TAKE PHOTO...). Let one of them wait on STAND BY and press
B on the other: it calls, the one on stand-by answers. Babies, sleeping or
sick pets can't connect. SWAP ITEM was tested between two iD Ls: one picks
TAKE (STAND BY), the other GIVE > ITEM > the item, then B again on its own
STAND BY to call; the pet walks over with a gift box and the item moves from
one chest to the other. To have something to give, buy it at TAMASHOP (go out,
second page). Medicine on the iD L is the clover icon (the ninth), not the cap.

**m!x** links by infrared with another m!x (the same dump is fine). Put it in
`system/tamagotchi/link/` on its own (an iD L dump there would be picked
first), turn the option on and reload. On both, pick the heart icon (the
fourth, つうしん・パスワード), then B, たまごっちm!x and the same activity
(あそぶ play, うらない, アイテムこうかん swap items, プロポーズ propose). When
both say つうしんたいき (stand by), press B on one of them. Tested with あそぶ:
the bar fills, one pet goes out (おでかけちゅう) and the other hosts a game.
The pets must be awake.

**4U / 4U+** link by NFC: put the other 4U's dump in `system/tamagotchi/link/`
and turn the option on, the same way. Leave one 4U on its main screen (that
one answers), and on the other open the touch icon (the second one), then
GREETING or 4U LINK (LINKGAME, PHOTO...) and OK/GO. Tested: GREETING (both
get FRIENDS UPDATED!) and LINKGAME, where one pet visits the other's screen
for the game. Sick pets can't connect. Touch spots and the phone app aren't
there.

**Smart** links by sound, like two toys held next to each other: put the
other Smart's dump in `system/tamagotchi/link/` and turn the option on, the
same way. Both screens show side by side; Select switches which one your
touches go to (its bar lights up). On each, open the menu, d-pad up, then
CONNECTION > TAMAGOTCHI SMART. Press LISTEN on one, then within a second or
two SPEAK on the other. SEARCHING turns into CONNECTING, the bar fills slowly
(the toys whistle at 17-18 kHz, about a minute for the whole visit) and then
one pet visits the other. The pets must be awake. The partner's save is
`saves/<partner rom>.smsav` (`<rom name>.link.smsav` for the same dump).

The partner keeps its own save (`saves/<partner rom>.pdzsav`, or
`<rom name>.link.pdzsav` when it is the same ROM as the main one), so you can
also load it on its own later. Two consoles take twice the work; the core runs
them on two CPU cores at once.

## Controls

| RetroPad | Classic, Tama-Go, Connection | Paradise / My Lab |
|---|---|---|
| Y | A (left) | A (left) |
| B | B (middle) | B (middle) |
| A | C (right) | C (right) |
| X or Start | - | Press the dial |
| L / R, or d-pad left/right | (d-pad = A/B/C) | Turn the dial (hold to keep turning) |

### Tamagotchi Smart

The Smart's screen is touched in its four corners, and the home button sits
below the screen.

| RetroPad | Smart |
|---|---|
| Y / X | Touch upper left / upper right (the arrows) |
| B / A | Touch lower left / lower right (usually SET / GO BACK) |
| d-pad left / right | Swipe along the top (right: the clock) |
| d-pad up | Swipe up the right side: the second page of the menu (wardrobe, apps, going out, CONNECTION) |
| d-pad down | Swipe down the right side |
| Touch screen / mouse | Touch that corner |
| Start, Select, L or R | Home button (opens the menu; also wakes the screen) |

From the room, Start opens the menu's first page; d-pad up turns to the
second. A touch is held for at least 12 frames, because the Smart scans its
pads in turn and would miss a quicker one.

A Smart dump whose boot checksum doesn't match won't start (the core tells
you). The Niziu dump that circulates is one: it is missing 4 bytes in every
2 KB. The `SmacardVer` dump, which has 1 KB in front of the image, works.

### Tamagotchi m!x, iD, P's, 4U and Meets / On

Y, B and A are the toy's left, middle and right buttons (d-pad left, down and
right do the same).

## Saves and time

The pet is saved automatically: classic models, the Tama-Go and the Connection
once a minute and on exit, Paradise whenever the game writes its own save.
RetroArch save states also work for classic models, the Tama-Go and the
Connection.

A fresh Connection starts like a toy with its tab just pulled: press B (middle)
to set the date and time (A changes the value, B moves on), then the birthday,
your user name and, after the egg hatches, the pet's name.

On a fresh 4U / 4U+, the name screen only offers DONE once all 8 letters are
filled: Y scrolls the letters, B adds one. Press B on DONE and pick OK. The
4U then asks to TOUCH a phone or touch spot: press A to skip it.

A Paradise that wakes from its screen-off sleep takes a few seconds before it
answers the buttons again, and it does the same after a long time away while
it catches up.

Core option **Keep time running while closed** (on by default): when you come
back, the time you were away is applied, like a real toy sitting on a shelf
(capped at 7 days for classic models, the Tama-Go, the Connection and the m!x;
a long absence takes a little while to catch up, shown on screen). The iD,
P's, 4U, Meets / On, Smart and Paradise read a real-time clock that keeps
going by itself. Turn it off if you want time to stop
when RetroArch is closed.

## Building

GitHub Actions builds Android arm64, Windows x64 and Linux x64 on every push
(see `.github/workflows/build.yml`). Each push to main leaves a draft release
(`Build <commit>`) that only the maintainer can see; it becomes downloadable on
the [releases](../../releases) page once published. Locally: `make` (needs a C compiler and Rust).

## Credits and licences

- TamaLIB, Copyright (C) 2021 Jean-Christophe Rona, GPLv2 or later (`deps/tamalib`)
- Capybara, Copyright (C) 2026 infinition, GPLv3 (`third_party/capybara`, unmodified)
- 6502 CPU, Tama-Go and Connection hardware models (`src/m6502.c`,
  `src/tamago.c`, `src/conn.c`): written for this core, GPLv3. The Connection
  model was worked out by tracing its firmware.
- u'nSP CPU (`src/unsp.c`), GeneralPlus PPU (`src/gpl_ppu.c`) and SPU
  (`src/gpl_spu.c`): converted to C from MAME (GPL-2.0+ and BSD-3-Clause;
  see the file headers). The Smart board model (`src/smart.c`) was worked out
  by tracing its firmware, GPLv3.
- Epson S1C33 CPU and iD/P's/m!x board models (`src/s1c33.c`, `src/colour.c`):
  written for this core from Epson's public core manuals and by tracing the
  firmware, GPLv3. The 6502 passes Klaus Dormann's functional test. The
  Tama-Go register behaviour follows Sprite_tm's TamaEmu research; none of
  TamaEmu's code is used.
- This core: GPLv3. No ROMs, keys or Bandai assets are included.
