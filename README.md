# Odyssey

![Odyssey](bin/renders/hero.png)

![Left half, three-quarter view](bin/renders/three_quarter_L.png)

![Display window and thumb cluster](bin/renders/closeup_L.png)

![Left half, exploded](bin/renders/exploded_L_labelled.png)

Odyssey is a wireless split keyboard with 37 keys per half: 32 in a curved key well and 5 in a thumb cluster. In the key
well the columns are staggered, curved and tilted towards your hand. Every key takes an MX-style switch in a hot-swap
socket (no soldering of switches) and has its own RGB LED. Each half runs [ZMK](https://zmk.dev), an open-source
keyboard firmware, on a nice!nano controller. It charges through a USB-C port in the back wall and has a window for an
optional 0.91" OLED display. The case is resin-printed and has a palm rest.

3D models of the left half, viewable on GitHub:

- [assembled](bin/case/odyssey_assembled_L.glb)
- [exploded](bin/case/odyssey_exploded_L.glb)

## What you need

Quantities are for the whole keyboard, both halves together. "Open" marks a detail that isn't settled yet.

### Boards to order

Each half has three boards: the key-well board, the thumb board and the controller board. The left and right boards
differ, so you order six designs. See [Order the boards](#order-the-boards).

| Board                            | Qty    | Carries                      | File                                                           |
| -------------------------------- | ------ | ---------------------------- | -------------------------------------------------------------- |
| Key-well board, left and right   | 1 each | the 32 key-well keys         | `bin/pcb/well_L_gerbers.zip`, `well_R_gerbers.zip`             |
| Thumb board, left and right      | 1 each | the 5 thumb keys             | `bin/pcb/thumbs_L_gerbers.zip`, `thumbs_R_gerbers.zip`         |
| Controller board, left and right | 1 each | nice!nano, power, connectors | `bin/pcb/controller_L_gerbers.zip`, `controller_R_gerbers.zip` |

### Parts to print

| Part                                | Qty                  | File                                                  |
| ----------------------------------- | -------------------- | ----------------------------------------------------- |
| Case                                | 1 per half           | `bin/case/case_L.3mf`, `case_R.3mf`                   |
| Palm rest                           | 1 per half           | `bin/case/palm_L.3mf`, `palm_R.3mf`                   |
| Case cover                          | 1 per half           | `bin/case/cover_case_L.3mf`, `cover_case_R.3mf`       |
| Palm-rest cover                     | 1 per half           | `bin/case/cover_palm_L.3mf`, `cover_palm_R.3mf`       |
| Logo plate (instead of the display) | 1 per half, optional | `bin/case/display_plate_L.3mf`, `display_plate_R.3mf` |

### Bill of materials

The flat cables (FFC: flexible flat cable, 1.0 mm pitch) connect the key-well and thumb boards to the controller board.

| Part                                | Qty                         | Model                                                                | Store                                                                                                                                                                                          | Notes                                                                           |
| ----------------------------------- | --------------------------- | -------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| MX-compatible switch                | 74 (37 per half)            | any MX, 3-pin or 5-pin                                               | [splitkb](https://splitkb.com/collections/switches)                                                                                                                                            |                                                                                 |
| Keycap                              | 74: 68 x 1u, 6 x 1.25u      | any MX-stem set                                                      | [splitkb](https://splitkb.com/collections/keycaps); 1.25u: [SP Keyboards](https://spkeyboards.com/products/dsa-1-25-space)                                                                     | The 1.25u caps go on the three lower thumb keys; other sizes: `thumb_key_size`  |
| Hot-swap socket                     | 74                          | Kailh CPG151101S11 (MX)                                              | [splitkb](https://splitkb.com/products/kailh-hotswap-sockets)                                                                                                                                  | Take the MX type, not Choc                                                      |
| RGB LED                             | 74                          | Opsco SK6812MINI-E                                                   | [LCSC](https://www.lcsc.com/product-detail/C5149201.html)                                                                                                                                      | Reverse mount: it shines through the board                                      |
| Diode                               | 74                          | 1N4148W, SOD-123                                                     | [LCSC](https://www.lcsc.com/product-detail/Switching-Diode_Diodes-Incorporated-1N4148W-7-F_C83528.html)                                                                                        |                                                                                 |
| Capacitor                           | 74                          | 100 nF, 50 V, X7R, 1206, for example Samsung CL31B104KBCNNNC         | [LCSC](https://www.lcsc.com/product-detail/C24497.html)                                                                                                                                        |                                                                                 |
| Flat-cable connector, 16-pin        | 4                           | HDGC 1.0-B-16P                                                       | [LCSC](https://lcsc.com/product-detail/FFC-FPC-Flat-Flexible-Connector-Assemblies_HDGC-1-0-B-16P_C2915479.html)                                                                                | Must be the through-hole type: 1.0-B-16PB and -16PWB don't fit                  |
| Flat-cable connector, 10-pin        | 4                           | HDGC 1.0-B-10P                                                       | [LCSC search](https://www.lcsc.com/search?q=HDGC%201.0-B-10P)                                                                                                                                  |                                                                                 |
| Flat-cable connector, 8-pin         | 2 (optional)                | HDGC 1.0-B-8P                                                        | [LCSC search](https://www.lcsc.com/search?q=HDGC%201.0-B-8P)                                                                                                                                   | Add-on port; not needed for the keyboard or the display                         |
| Flat cable, 16-pin                  | 2                           | any 1.0 mm pitch FFC, 200 mm                                         | [LCSC](https://www.lcsc.com/product-detail/C12157.html)                                                                                                                                        | Key-well board to controller board                                              |
| Flat cable, 10-pin                  | 2                           | any 1.0 mm pitch FFC, 150 mm                                         | [LCSC](https://www.lcsc.com/product-detail/ffc-cable-flexible-flat-cable_shou-han-ffc-1-0-10p-150mm_C6936403.html)                                                                             | Thumb board to controller board                                                 |
| Pin header, 2x40                    | 1 (2 for hand wiring)       | any 2.54 mm header                                                   | [LCSC](https://www.lcsc.com/product-detail/C2333.html)                                                                                                                                         | Break off a 2x4 piece for each display                                          |
| JST PH 2-pin socket, vertical       | 4                           | JST B2B-PH-K                                                         | [LCSC](https://www.lcsc.com/product-detail/C131337.html)                                                                                                                                       |                                                                                 |
| JST PH 2-pin lead, pre-crimped      | 2                           | any, with a JST PHR-2 plug; 26 AWG, 200 mm                           | [BerryBase](https://www.berrybase.de/en/cable-lipo-compatible-with-2-pin-jst-ph-2.0mm-connector-awg26-20cm)                                                                                    | Back-wall power switch to controller board; trim to length                      |
| Controller                          | 2                           | nice!nano v2                                                         | [splitkb](https://splitkb.com/products/nice-nano), [Typeractive](https://typeractive.xyz/products/nice-nano)                                                                                   |                                                                                 |
| Controller socket                   | 4 (2 per controller)        | any 1x12 female header, 2.54 mm, 8.5 mm tall                         | [LCSC](https://www.lcsc.com/product-detail/C2905419.html)                                                                                                                                      | Not the low-profile type: the case has the controller's USB port at this height |
| Reset button                        | 2                           | Alps Alpine SKQGABE010                                               | [LCSC](https://www.lcsc.com/product-detail/C115351.html)                                                                                                                                       |                                                                                 |
| Slide switch, back wall             | 2                           | G-Switch SS-12F13-G070                                               | [LCSC](https://www.lcsc.com/product-detail/C2848930.html)                                                                                                                                      | The wall cutout is sized for it                                                 |
| USB-C panel extender                | 2                           | CoolGear CG-U3CMCF-PM                                                | [CoolGear](https://www.coolgear.com/?p=11118), [DigiKey](https://www.digikey.com/en/products/detail/coolgear/CG-U3CMCF-PM/13561470)                                                            | The wall cutout is sized for it                                                 |
| LiPo battery                        | 2                           | any 503450 size with a JST PH plug                                   | [Eckstein](https://eckstein-shop.de/V-TEC-Battery-EN)                                                                                                                                          | **At most 6 mm thick and 40 mm wide. Check the plug's polarity**                |
| OLED display                        | 2 (optional)                | any 0.91 in 128x32 I2C module, SSD1306                               | [TinyTronics](https://www.tinytronics.nl/en/displays/oled/0.91-inch-oled-display-128*32-pixels-white-i2c), [AZ-Delivery](https://www.az-delivery.de/en/products/0-91-zoll-i2c-oled-display)    | Its circuit board must be 38 x 12 mm                                            |
| Dupont jumper wire, female-female   | 8 (optional, 4 per display) | any, 200 mm                                                          | [TinyTronics](https://www.tinytronics.nl/en/cables-and-connectors/cables-and-adapters/prototyping-wires/dupont-compatible-and-jumper/dupont-jumper-wire-female-female-20cm-10-wires)           |                                                                                 |
| M3 heat-set insert                  | 16                          | any 5.7 mm long, 4.6 mm outer diameter, for example ruthex RX-M3x5.7 | [3DJake](https://www.3djake.com/ruthex/threaded-insert-m3-100-pieces)                                                                                                                          | For another size, see [Change the case](#change-the-case)                       |
| M3 countersunk screw, bottom covers | 16                          | M3 x 8 mm, ISO 10642                                                 | [Accu](https://accu-components.com/us/countersunk-socket-head-screws/5423-SSK-M3-8-A2)                                                                                                         | Not longer: a 10 mm screw hits the end of the hole                              |
| M3 countersunk screw, palm rest     | 4                           | M3 x 10 mm, ISO 10642                                                | [Accu](https://accu-components.com/us/countersunk-socket-head-screws/5424-SSK-M3-10-A2)                                                                                                        |                                                                                 |
| M3 hex nut, palm rest               | 4                           | 5.5 mm across flats (ISO 4032)                                       | [Accu](https://accu-components.com/us/hexagon-nuts/7888-HPN-M3-A2)                                                                                                                             |                                                                                 |
| #4-40 screw and nut, USB-C extender | 4 each                      | #4-40 x 3/8 in (9.5 mm) pan head                                     | DigiKey: [screw](https://www.digikey.com/en/products/detail/b-f-fastener-supply/PMS-440-0038-PH/274992), [nut](https://www.digikey.com/en/products/detail/keystone-electronics/7248-3/2746551) |                                                                                 |

### Tools

- Soldering iron with a fine tip, solder, flux and tweezers
- A heat-set insert tip for the iron, or two-part epoxy
- A 2 mm hex key for the M3 countersunk screws
- Flush cutters
- A multimeter
- A JST PH crimp tool, only if you make your own leads

## Order the boards

Upload each of the six zip files in `bin/pcb/` to JLCPCB as its own design, with these options:

| Board                   | Size             | Material and thickness |
| ----------------------- | ---------------- | ---------------------- |
| Key-well board (L, R)   | 160.6 x 138.6 mm | FR4, 2 layers, 0.6 mm  |
| Thumb board (L, R)      | 58.9 x 61.9 mm   | FR4, 2 layers, 0.6 mm  |
| Controller board (L, R) | 45.1 x 86.1 mm   | FR4, 2 layers, 1.6 mm  |

- Change the thickness to 0.6 mm for the key-well and thumb boards. They are standard FR4, not flex boards. Slots cut
  each board into one island per key, joined by narrow bridges, so it bends to follow the curved key well.
- Any surface finish (lead-free HASL or ENIG) and any colour.
- Order bare boards. There are no assembly files; you solder the parts yourself.
- JLCPCB's minimum of 5 boards per design leaves you spares.

## Print the case

Upload the eight files from [Parts to print](#parts-to-print) to a resin (SLA) printing service such as JLC3DP: one each
of `case`, `palm`, `cover_case` and `cover_palm`, left and right. If you don't fit displays, add the logo plates.

- Material: a tough or ABS-like resin in black or grey, for example JLC3DP black resin. Standard brittle resin cracks at
  the clips, hooks and screw posts. White and clear resins turn yellow in UV light.
- Scale 100 %. Ask for supports on the hidden faces only (inside and underneath), not on the top.
- To check the fit before you print both halves, order the left set first.
- Resin parts can distort up to 0.2 mm in the 3 to 7 days after printing. Wait before you fit the covers. If a cover is
  tight, sand its edge; do not rescale the part.

## Flash the firmware

Flash each controller before you close the case, while you can reach the reset button on the controller board. The files
are in `bin/firmware/`. They are for the nice!nano; for a Puchi-BLE controller use the files of the same name that start
with `odyssey-puchi-` instead, for example `odyssey-puchi-left.uf2`:

| File                                              | Goes on                                               |
| ------------------------------------------------- | ----------------------------------------------------- |
| `odyssey-settings_reset.uf2`                      | both halves, first (clears old settings and pairings) |
| `odyssey-left.uf2`                                | left half                                             |
| `odyssey-right.uf2`                               | right half                                            |
| `odyssey-left_oled.uf2`, `odyssey-right_oled.uf2` | instead of the two above, if you fit displays         |

To flash a half, connect it over USB and double-tap its reset button. A drive appears (`NICENANO` on a nice!nano). Copy
the `.uf2` file onto it. The half restarts when the copy is done.

1. Flash `odyssey-settings_reset.uf2` to both halves.
2. Flash the left file to the left half and the right file to the right half.
3. Reset both halves at the same time. The right half pairs with the left half on its own.
4. Pair your computer with the Bluetooth device "Odyssey".

The left half connects to the computer. The right half connects only to the left half.

Once the case is closed, use keys instead of the reset button. Hold the top inner key of the right half (the Mod key)
and press the inner key of the second row, on the half you want to flash. Both halves must be on and connected to each
other.

To change the keymap or the display, see [Change the keymap](#change-the-keymap) and
[Display options](#display-options).

## Assemble

Do each step for both halves.

1. Solder the key-well and thumb boards. Each key gets a hot-swap socket, an LED, a diode and a capacitor. The marks
   printed on the back of the board show which way round they go:
    - Diode: the printed bar is the cathode. Put the end of the diode with the stripe on it.
    - LED: an L-shaped corner line with a small triangle marks the ground pad (pin 3). Put the LED's cut corner there.
      The other pins follow the datasheet: 1 power (VCC), 2 data out, 3 ground, 4 data in. Before you solder, a
      multimeter shows the marked pad connected to ground: pin 2 of the board's header (see
      [Connector and header pins](#connector-and-header-pins)).

    Solder the flat-cable connector. Its legs come through the top of the board: cut them to about 1 mm, or the case
    will not fit.

2. Solder the controller board: the nice!nano socket, the reset button, the two JST sockets J7 (battery) and J8 (power
   switch), and the 16-pin J3 and 10-pin J5 flat-cable connectors. Leave the slide switch place marked `PWR` empty: the
   back-wall switch does that job. If you fit the display, add a 2x4 header on J2. Put the nice!nano in its socket and
   [flash it](#flash-the-firmware).
3. Press the M3 inserts into the 4 posts in the case and the 4 posts in the palm rest. Set the iron to its lowest
   setting (about 200 °C) and press slowly: resin softens fast. Epoxy works too.
4. Lay the key-well and thumb boards into the case from below. The bridges bend so each key island sits under its key
   opening. Put the key-well board in back end first, then snap its front edge over the clips. The thumb board has two
   clips in front and two stiff hooks at its back corners. Slide its lower row (three keys) forward onto the clips.
   Gently squeeze the two rows together, with the narrow bridge between them bowed down toward you; forced flat, it can
   crack. Push the back corners up past the hooks and let go: the board springs back over them. Push the switches in
   from the top, through the case and into the sockets. Hold the board from behind as you press.
5. Optional: fit the display. The glass goes up into the window in the flat shelf next to the inner keys, with the
   module board in the pocket under it. Wire the module to controller header J2 with four jumpers: GND to pin 2, VCC to
   pin 3, SDA to pin 7, SCL to pin 6. Pin 1 has the square pad and a printed "1". Go by the labels on the module. No
   display? Glue the logo plate, `bin/case/display_plate_L.3mf` or `_R.3mf`, into the window from below instead.
6. Push the USB-C extender through the slot in the back wall. Fix it with the two #4-40 screws from outside, nuts on the
   inside.
7. Put the back-wall power switch in its recess on the inside of the back wall, lever through the slot. Solder the
   pre-crimped lead to it and plug it into controller J8 (pin 1, marked `+`, is battery +).
8. Lay the battery in the slot on the case cover, under the rails.
9. Slide the controller board into the rails on the case cover from the back, over the battery. Check the battery plug's
   polarity before you plug it into J7: pin 1 is battery +, and JST battery plugs are not all wired the same way. Plug
   the USB-C extender's cable into the nice!nano.
10. Connect the flat cables: key-well board to controller J3 (16-pin), thumb board to controller J5 (10-pin). Read
    [Which way round the flat cables go](#which-way-round-the-flat-cables-go) first: a cable the wrong way round sends
    power to the wrong pins.
11. Bolt the palm rest to the case with 2 M3 countersunk screws, nuts in the pockets from below. Screw on both covers
    with 4 M3 countersunk screws each.
12. Fit the keycaps. The three 1.25u caps go on the lower thumb row (the row nearest you).

### Which way round the flat cables go

Each signal must meet the same signal at the other end: LED data to LED data, ground to ground, power to power. Either
face of the cable can be up, because the connectors have contacts on both sides. What matters is which end of one
connector meets which end of the other.

Every connector has a square pad and a printed "1" at pin 1. **Pin 1 is LED data on every board, so pin 1 goes to
pin 1.** Pin 2 is ground and pin 3 is power.

Directions below are for the boards mounted in the case, seen from above.

- **Thumb cable:** runs straight from the controller to the thumb board. Do not twist it.
- **Key-well cable:** turns a corner, and a fold can swap its edges. Mark one edge with a pen. Put the marked edge at
  pin 1 of both connectors: the back end of J3, and the outer end of the key-well connector (the little-finger side).

Before you connect the battery or USB, use a multimeter to check that pins 1, 2 and 3 of each connector reach pins 1, 2
and 3 of the other. If they don't, the cable is reversed: turn one end over and check again.
[`firmware/CROSSCHECK.md`](firmware/CROSSCHECK.md) lists every pin.

To wire by hand instead of using flat cables, use the 2.54 mm headers next to the connectors. Connect pin 1 to pin 1,
pin 2 to pin 2, and so on.

### Connector and header pins

The key-well board has a 2x8 header and a 16-pin flat-cable connector; the thumb board has a 2x5 header and a 10-pin
connector. On each board, header pin k is wired to connector pin k. Pin 1 of each has a square pad and a printed "1".

The header's pins are in two rows. Pin 1 is the square pad at one end. Pin 2 is straight across from it, in the other
row. The odd pins carry on along pin 1's row, the even pins along pin 2's row. This holds from either side of the board.

```text
  square pad, printed "1"
  |
  1   3   5   7   9  11  13  15     <- odd pins: the row of the square pad
  2   4   6   8  10  12  14  16     <- even pins: across from them

  thumb board: the same, pins 1 to 10
```

The flat-cable connector's pins zigzag between two rows 1 mm apart, in the same order: pin 1 at one end, then 2, 3, 4
along it.

On the key-well board, pin 1 of the header is at its outer end (the little-finger side), on both halves.

| Pin | Key-well board                                     | Thumb board                               |
| --- | -------------------------------------------------- | ----------------------------------------- |
| 1   | LED data in, from the controller                   | LED data in, from the controller          |
| 2   | ground (GND)                                       | ground (GND)                              |
| 3   | power (VCC)                                        | power (VCC)                               |
| 4   | LED data back to the controller, from the last LED | LED data back to the controller           |
| 5   | outer column                                       | not connected                             |
| 6   | Q column (P on the right half)                     | upper thumb row: U2, U3                   |
| 7   | W column (O)                                       | lower thumb row: T3, T2, N                |
| 8   | bottom row                                         | column of N and U3 (with the E/I column)  |
| 9   | Z row                                              | column of T2 and U2 (with the R/U column) |
| 10  | A row                                              | column of T3 (with the T/Y column)        |
| 11  | Q row                                              |                                           |
| 12  | number row                                         |                                           |
| 13  | E column (I)                                       |                                           |
| 14  | R column (U)                                       |                                           |
| 15  | T column (Y)                                       |                                           |
| 16  | inner column                                       |                                           |

A key joins its row to its column through its diode. Pins 2 and 3 should beep to every LED's ground and power pads, and
never to each other.

## Test

1. Open a key tester on your computer and press every key on each half. The inner column and the two Fn keys type
   nothing (see [Usage](#usage)). If you tapped Kp, tap it again. A dead row or column usually means a flat cable that
   is not fully seated.
2. Unplug USB. The right half must still type through the left, and both halves must work on battery.
3. All 37 LEDs on each half light up at start. If they stop at one key, check that key's LED. The LEDs of a half switch
   off after 30 seconds idle. The right half counts only its own keys.
4. With displays: each half shows its status. Left: connection, battery, layer. Right: battery and link to the left
   half.
5. Your computer shows the battery level. The keyboard sends that of both halves, but many computers show only the left
   one. If you paired before updating the firmware, pair again.

## Usage

Each table shows one half from above; the first column of the left table and the last column of the right table are the
outer column.

Base layer, left half:

| Row            | Outer |     |      |      |       |     | Inner    |
| -------------- | ----- | --- | ---- | ---- | ----- | --- | -------- |
| 1 (number row) | =     | 1   | 2    | 3    | 4     | 5   | Kp layer |
| 2              | Tab   | Q   | W    | E    | R     | T   | (free)   |
| 3 (home row)   | Esc   | A   | S    | D    | F     | G   | (free)   |
| 4              | Shift | Z   | X    | C    | V     | B   |          |
| 5 (bottom row) | Fn    | `   | Caps | Left | Right |     |          |

Base layer, right half:

| Row            | Inner     |     |     |      |     |     | Outer |
| -------------- | --------- | --- | --- | ---- | --- | --- | ----- |
| 1 (number row) | Mod layer | 6   | 7   | 8    | 9   | 0   | -     |
| 2              | (free)    | Y   | U   | I    | O   | P   | \     |
| 3 (home row)   | (free)    | H   | J   | K    | L   | ;   | '     |
| 4              |           | N   | M   | ,    | .   | /   | Shift |
| 5 (bottom row) |           |     | Up  | Down | [   | ]   | Fn    |

Thumb keys (the upper row is the one furthest from you, outer means nearest the key well):

| Key               | Left half | Right half              |
| ----------------- | --------- | ----------------------- |
| upper row, outer  | Ctrl      | Ctrl                    |
| upper row, inner  | Alt       | GUI (Windows / Cmd key) |
| lower row, outer  | Backspace | Space                   |
| lower row, middle | Delete    | Enter                   |
| lower row, inner  | Home      | Page Up                 |

A layer gives the keys another set of functions:

| Layer | How to reach it                                               | Contents                        |
| ----- | ------------------------------------------------------------- | ------------------------------- |
| Kp    | tap the top inner key of the left half; tap it again to leave | number pad on the right half    |
| Fn    | hold the bottom outer key of either half                      | F1 to F12 on the number row     |
| Mod   | hold the top inner key of the right half                      | Bluetooth, lighting, bootloader |

Kp layer, right half (Space types 0; the other keys stay as on the base layer):

| Row | Inner     |     |          |      |     |       | Outer |
| --- | --------- | --- | -------- | ---- | --- | ----- | ----- |
| 1   | Mod layer | 6   | Num Lock | =    | /   | \*    | -     |
| 2   | (free)    | Y   | 7        | 8    | 9   | -     | \     |
| 3   | (free)    | H   | 4        | 5    | 6   | +     | '     |
| 4   |           | N   | 1        | 2    | 3   | Enter | Shift |
| 5   |           |     | Up       | Down | .   | ]     | Fn    |

The number pad types digits only while Num Lock is on. On Windows and Linux, with Num Lock off, 1 is End and 3 is Page
Down.

Mod layer (hold the Mod key, then press):

| Key                                    | What it does                                                          |
| -------------------------------------- | --------------------------------------------------------------------- |
| 1, 2, 3, 4, 5                          | choose Bluetooth computer 1 to 5                                      |
| GUI                                    | forget the pairing of the current Bluetooth computer                  |
| Space, T, Right                        | lighting on / off                                                     |
| Enter, G, Left                         | next lighting effect                                                  |
| Up, Down                               | brightness down, up (capped at 35 % to save the battery)              |
| Q, W, E, R and A, S, D, F              | effect speed, saturation, hue, brightness: up on the Q row, down on A |
| Y to P, H to ;, N to /                 | a colour, as on the Glove80 (`firmware/config/colors.dtsi`)           |
| inner key of row 2, left or right half | bootloader: that half restarts, ready to [flash](#flash-the-firmware) |
| V                                      | type the firmware version                                             |
| Esc                                    | unlock ZMK Studio                                                     |

To pair another computer, choose a free number and pair with "Odyssey" on that computer.

### Change the keymap

Edit `firmware/config/odyssey.keymap`: each layer is drawn like the keyboard, and the comment at the top explains the
bindings. Key names are in the [ZMK documentation](https://zmk.dev/docs/keymaps/list-of-keycodes). Then build the
firmware and flash the left half (the keymap runs there):

- On GitHub: fork this repository, edit the keymap and push. The "Odyssey firmware" workflow in GitHub Actions builds
  the five files. Download them from the run's page; they are named `odyssey_left`, `odyssey_right` and so on.
- On your computer, with Docker or Podman: run `make` in `firmware/`. The files go to `bin/firmware/`.

ZMK Studio (a keymap editor that works over USB) is built into the left half, so you can also change keys without
building: connect the left half over USB, open ZMK Studio and, when it asks, hold the Mod key and press Esc.

### Display options

For these you build the firmware yourself.

- Flip turns the picture upside down. In `firmware/build.yaml`, add `odyssey_oled_flip` after `odyssey_oled`, then build
  on GitHub.
- Portrait turns the picture by a quarter, so that its lines run across the short side of the window. Add
  `CONFIG_ODYSSEY_OLED_PORTRAIT=y` to `firmware/config/odyssey_left.conf` and `odyssey_right.conf`. Then build on GitHub
  or run `make oled` in `firmware/`.
- Boot logo: each display shows the Odyssey logo for 2 seconds at start. To change the time, set
  `CONFIG_ODYSSEY_BOOT_LOGO_MS=2000` (milliseconds) in the same two files. `CONFIG_ODYSSEY_BOOT_LOGO=n` turns it off.

`make variants` in `firmware/` builds four common choices on your computer: the left half flipped, portrait for the left
and for the right half, and the right half in flipped portrait. Add `CONTROLLER=puchi_ble` to any `make` in `firmware/`
to build for the Puchi-BLE controller.

The builds apply the fixes in `firmware/config/patches/zmk/` to ZMK until ZMK has them: one keeps the lighting's on /
off apart from its idle auto-off, which ZMK would save as your own choice, so the LEDs stayed off after idle.

## Change the case

The case is generated from the settings in [`odyssey.toml`](odyssey.toml). Every value in it is the default: delete a
line to go back to it. To keep several versions, copy the file and build with `--config FILE`. A value outside its range
is refused before anything is built. An extreme value inside it can still make the build stop; the message names the
setting to change.

The build runs on Linux. It needs Python 3.14 and [Flatpak](https://flatpak.org), which installs Blender:

```sh
python3.14 -m venv .venv
.venv/bin/pip install -r requirements.txt
flatpak install flathub org.blender.Blender
.venv/bin/python -m odyssey build case
```

The new parts go to `bin/case/`. The build takes about 5 minutes and up to 6 GB of memory. With `--low-memory` (Linux
with systemd only), a build that needs more is stopped before it can freeze your computer.

### Case settings

These are under `[case]`. They change only the printed parts, never the boards. Lengths are in mm.

#### Output

Under `[output]`.

| Setting  | Default      | What it does                                                                                        | Usage                                          |
| -------- | ------------ | --------------------------------------------------------------------------------------------------- | ---------------------------------------------- |
| `format` | `"3mf"`      | The parts are always written as 3MF. `"stl"`, `"obj"` or `"ply"` writes them in that format as well | Slicers or print services that do not take 3MF |
| `halves` | `["L", "R"]` | Which halves to write: `["L"]`, `["R"]` or both                                                     | Printing or testing one half at a time         |

#### Keys and lips

A plate is the surface a switch clips into. A lip is the edge of the case around the keys.

| Setting         | Default | What it does                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             | Usage                                                                                      |
| --------------- | ------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `key_clearance` | 1.0     | Gap between each keycap and the edge of its opening, 0.5 to 1.1. The case between the thumb openings and the key-well openings must stay at least 0.4 wide: `python tools/assets.py inputs` places the thumb keys for this `key_clearance` and `keycap_height`, a little further out where they need it (long or rolled thumb keys, a large `key_clearance`). Above what the keys were placed for, the build stops, says the most, and asks for `inputs` again. A large `well_column_gap` needs more: see below                                                                          | Keycaps wider than standard MX caps                                                        |
| `keycap_height` | 16.0    | Height of the space kept free above each thumb key's plate for its keycap, 10 to 18. Raise it for tall keycaps. The key-well keycaps take theirs from `well_keycap_profile` (`[layout]`)                                                                                                                                                                                                                                                                                                                                                                                                 | Tall keycap profiles such as SA or MT3                                                     |
| `rim_side`      | 6.5     | How high the left and right sides of the case stand above the plates, 0 to 10.5 and below `keycap_height`. They are always smooth: one arch beside the little finger, and one slope past the thumb keys that the shelf tilts up to meet. Up to 4.5 this is the height of the lip beside each key; the rest is a smooth rise on top of it. Beside the thumb keys the side stands at least about 1.3 above that lip, to stay smooth. Higher sides hide more of the switches                                                                                                                | Hiding more of the switches at the sides, or leaving the outer columns open to the fingers |
| `rim_front`     | 5.0     | How high the lip in front of the bottom row stands above the plates, 0 to 6.5 and below `keycap_height`. Up to 3.0 this is the height of the lip in front of each key; the rest is a smooth rise from the front pinky corner to the thumb keys, which fades out up the pinky side and into the thumbs' lip, never above it. A higher front hides more of the bottom row's switches                                                                                                                                                                                                       | Fingers that pull far back for the bottom row and brush the front edge                     |
| `rim_back`      | 5.0     | Height of the lip behind the number row, 0 to 8, and at least what the steps between the columns allow, 3.15 with the default layout and `opening_edge_round` (each mm of `opening_edge_round` needs a mm more): the steps go on back under this lip, and its round must stay above them. Less, the build stops and says the least                                                                                                                                                                                                                                                       | Long fingers that reach past the number row, or hiding more of the switches behind it      |
| `rim_thumb`     | 4.5     | How high the lip around the thumb keys stands above their plates, all around them, 0 to 6.0: higher, the top behind the thumbs dips behind it on its way up to the shelf. The lip stands beside their keycaps, `key_clearance` outside each cap's outline (the real cap, see below), so a pressed cap never comes down on it. Where the case around them is higher, that sets it. In front of the thumbs the top rolls over from the lip and falls to the palm rest in one smooth curve, all within the case (`split_offset`), meeting it without a crease. The palm rest stays as it is | Thumbs that slide across the cluster from key to key                                       |

#### Outline

| Setting              | Default | What it does                                                                                                                                | Usage                                                                 |
| -------------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------- |
| `back_margin`        | 9.0     | Width of the case behind the number-row keycaps, where it is narrowest, 7 to 30                                                             | A shorter case, or a wider strip behind the number row for looks      |
| `pinky_margin`       | 11.0    | Width of the case beside the outer pinky column, 3 to 30                                                                                    | A narrower case, or a wider edge beside the pinky column for looks    |
| `thumb_margin`       | 10.0    | Width of the case outside the thumb keys, 8 to 13. More makes a second hump on the palm rest                                                | A tighter outline around the thumb cluster                            |
| `corner_radius`      | 20.0    | Radius of the two back corners, 1 to 38. Above about 25 the back moves out to keep room for the controller                                  | A rounder or a squarer back, for looks                                |
| `palm_corner_radius` | 25.0    | Radius of the palm rest's front corner on the pinky side, 1 to 40. The inner front corner is 1.25 times this                                | Rounder front corners under the wrist, or more support at the corners |
| `top_edge_round`     | 2.5     | Radius of the round on the outer top edge, 0 to 6                                                                                           | A softer outer edge to hold and rest against                          |
| `opening_edge_round` | 1.5     | Radius of the round on the edges of the key openings, 0.5 to 2.5. Along the thumb keys up to 4, as wide as the top there allows, same depth | Softer edges around the keys under the fingertips                     |

The case beside the key openings is at least 2.5 mm wide, or as wide as `top_edge_round` and `opening_edge_round` need
together where that is more (up to 5.9 mm), and the boards under the keys keep `wall_thickness` + 0.5 mm from the
outside. With a small `pinky_margin` or a large `corner_radius`, the back pinky corner would cut into either beside the
pinky keys: it is then made just small enough to keep both. The pinky side moves out when `pinky_margin` is less than
that width, the back on the pinky side moves out when the keys turned on their columns come closer to it than that, and
the inner back corner is made smaller when `corner_radius` leaves the controller no room. The build says so each time.

#### Palm rest

The heights are measured on the finished top surface. The front heights are from the key datum: the desk, when the keys
are not lifted. A thicker cover lifts the keys (see `cover_thickness`), and the palm rest rises with them. The apex is
measured from the edge of the thumb opening behind it, so it follows the thumb keys.

| Setting                   | Default | What it does                                                                                                                                                                                                                                                                    | Usage                                                                                         |
| ------------------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------- |
| `palm_length`             | 85.0    | How far the palm rest reaches in front of the lowest key, 70 to 100                                                                                                                                                                                                             | Large or small hands, or a shallow desk                                                       |
| `palm_apex_height`        | 1.4     | Height of the highest point, in front of the main thumb key, above the edge of the thumb opening there, 0 to 3.9. It stops below the thumb keycaps                                                                                                                              | Hands that want more or less support right in front of the thumb keys                         |
| `palm_apex_offset`        | -9.5    | Where that highest point is, sideways: how far to the inner side of the main thumb key's middle, -25 to 10. Below 0 it moves towards the pinky. The ridge runs from it to the front edge                                                                                        | Putting the highest point under the fleshy part of your palm, which differs from hand to hand |
| `palm_inner_slope`        | 8.0     | How steeply, in degrees, the front half of the palm rest falls from the ridge to the inner side, 3 to 12. Nearer to the thumbs it follows the edge of their opening                                                                                                             | Hands that rest on the thumb side of the palm, or need room there                             |
| `palm_front_height`       | 28.7    | Height at the front edge, below the ridge, 20 to 40                                                                                                                                                                                                                             | Matching the rest to your wrist height                                                        |
| `palm_front_pinky_height` | 20.4    | Height at the front corner on the pinky side, 12 to 40                                                                                                                                                                                                                          | Hands that roll towards the pinky side and need support there                                 |
| `split_offset`            | 7.0     | Distance from the key openings forward to the seam between case and palm rest, at least, 0 to 20. The seam moves further forward where a cover screw needs the room. The top in front of the thumb keys falls from their lip to the palm rest within this distance (at least 6) | Keeping the seam out from under your hand, or a print bed too short for one of the two parts  |
| `split_chamfer`           | 0.8     | 45 degree chamfer on both visible edges of the seam, 0 to 2                                                                                                                                                                                                                     | A softer seam where the hand rests on it                                                      |
| `nut_width`               | 5.7     | Width of the pockets for the palm rest's M3 nuts: 5.5 across flats plus 0.2 clearance. 5.5 to 5.95: wider, the nut turns in its pocket                                                                                                                                          | Nuts that are not standard M3 size                                                            |

#### Shell

| Setting           | Default | What it does                                                                                                                                                                                                                                                                                                 | Usage                                                                |
| ----------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | -------------------------------------------------------------------- |
| `top_skin`        | 3.0     | Thickness of the top of the case, 2 to 3.5                                                                                                                                                                                                                                                                   | Weaker or stiffer resins, or saving resin                            |
| `skin_min`        | 1.2     | Where the boards need room, the top gets thinner, but never thinner than this. 0.8 to 1.3, and `skin_min` + `board_clearance` at most what the steps between columns allow, 1.4 with the default layout (the boards are cut back beside the steps for the defaults): more, the build stops and says the most | Brittle resins that crack where the top is thin                      |
| `board_clearance` | 0.2     | Gap between the boards and the inside of the top, 0 to 1, and with `skin_min` at most 1.4 with the default layout (see `skin_min`). The boards' outlines are made to within 0.2 mm, and the switches hold the boards in place. Where a board bends, the gap is its flex room, 0.5                            | Resins that shrink or distort, so the boards still fit under the top |
| `wall_thickness`  | 3.0     | Thickness of the outer wall, 2 to 3                                                                                                                                                                                                                                                                          | Weaker resins, or saving resin and weight                            |

#### Bottom covers and inserts

Each cover is held by M3 countersunk screws in heat-set inserts.

| Setting               | Default | What it does                                                                                                                                                                                                                                                                                                   | Usage                                                                           |
| --------------------- | ------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| `cover_thickness`     | 3.0     | Thickness of the cover plates. A thicker cover lifts the keys, so that the parts under them stay 1 mm above it: after a change, run `python tools/assets.py inputs` (the build stops until you do). 2.2 to 4.75: thinner, the screw heads go through; thicker, the M3 x 8 screws grip less than 3 mm of thread | A heavier, stiffer base, or keys lower on the desk                              |
| `cover_clearance`     | 0.2     | Gap around each cover in its recess, and between the case cover and the palm-rest cover, 0.05 to 1                                                                                                                                                                                                             | Printers or services whose parts come out larger or smaller than designed       |
| `cover_ledge`         | 2.5     | Width of the ledge the cover rests on, 1.5 to 4                                                                                                                                                                                                                                                                | A lower USB-C port, or more support at the cover's edge                         |
| `insert_diameter`     | 4.6     | Outer diameter of your heat-set inserts, 3.15 to 6                                                                                                                                                                                                                                                             | Heat-set inserts of another brand or size                                       |
| `insert_length`       | 5.7     | Length of your heat-set inserts, 3 to 8. The holes for them follow both settings: `insert_diameter` - 0.15 wide and `insert_length` + 1.0 deep, deeper where a thin cover lets the screws reach further (set `INSERT_HOLE` or `INS_DEEP` under `[case.advanced]` to choose them yourself)                      | Heat-set inserts of another length                                              |
| `ear_diameter`        | 11.0    | Diameter of the posts that hold the inserts, 9.05 to 11                                                                                                                                                                                                                                                        | Narrow inserts, which need less post around them                                |
| `screw_hole`          | 3.4     | Diameter of the screw holes in the covers, 3.05 to 3.6                                                                                                                                                                                                                                                         | Printers that make small holes tight or loose                                   |
| `screw_head_diameter` | 6.9     | Width of the countersink for the screw heads, 6.82 to 7.0. An ISO 10642 M3 head is at most 6.72                                                                                                                                                                                                                | Printers that make the countersink too small or too large for flush screw heads |

#### Back wall and controller

| Setting                 | Default | What it does                                                                                                                                                                                                                                 | Usage                                                                                        |
| ----------------------- | ------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------- |
| `usb_port_height`       | 13.0    | Height of the middle of the USB-C port above the desk, 9 to 24. A lower value is raised to the least that clears the ledge of the bottom cover: 10.8, more with a thicker cover or a wider ledge                                             | USB-C cables with a large plug or boot that would touch the desk                             |
| `usb_port_offset`       | 20.0    | Sideways distance from the controller board's USB-C socket to the middle of the USB-C port, toward the pinky side, 16 to 30. Where the back wall curves into the corner (a large `corner_radius`), the port moves on to where it is straight | Routing the cable out of the back where it suits your desk                                   |
| `switch_offset`         | 4.3     | Gap along the back wall from the USB-C port's plate to the power switch, which is on the pinky side of the port, 0.8 to 30                                                                                                                   | Cable plugs with a wide boot that would cover or crowd the power switch                      |
| `switch_clearance`      | 0.35    | Gap around the power switch's lever, 0 to 1.65                                                                                                                                                                                               | Printers that make the lever's slot tight                                                    |
| `battery_slot`          | 6.0     | Height of the slot for the battery under the controller board, 5 to 8                                                                                                                                                                        | Thicker batteries with more capacity                                                         |
| `rail_clearance`        | 0.35    | Gap between the controller board and the rails over it, 0.1 to 1                                                                                                                                                                             | Resins that print tight, so the controller board still slides in                             |
| `reserve_header_space`  | true    | Keeps room for pin headers on the boards' 2x8 and 2x5 positions, for hand wiring                                                                                                                                                             | Hand wiring with pin headers instead of flat cables; `false` can free room with some layouts |
| `usb_cable_bend_radius` | 10.0    | How tightly the USB cable from the back wall to the controller may bend, 5 to 15. A larger radius, for a stiffer cable, moves the board forward                                                                                              | Stiff USB-C extender cables that cannot bend tightly                                         |

#### Display

| Setting               | Default | What it does                                                                                                         | Usage                                                 |
| --------------------- | ------- | -------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------- |
| `display_window`      | true    | A window for the 0.91 in 128x32 OLED display. `false` leaves it out: then print the logo plates                      | Builds that will never have a display                 |
| `display_wall_margin` | 12.6    | Distance from the outer face of the inner side wall to the window, 6 to 14. Ignored when `display_window` is `false` | Placing the display where your hand does not cover it |

#### Build

| Setting              | Default | What it does                                                                                   | Usage                                                                     |
| -------------------- | ------- | ---------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------- |
| `surface_resolution` | 0.3     | Grid step of the top surface, 0.15 to 0.5. Smaller is finer and slower                         | Quick test builds, or a smoother top for the final print                  |
| `skin_map`           | true    | Writes `skin_map.png`, a picture of how thick the top of the case is                           | Checking for thin spots in the top after changing the shell or the layout |
| `flex_renders`       | true    | Writes `flexcav_sections.png` and `flexcav_bottom.png`, pictures of the boards inside the case | Checking that the boards sit right in the case after moving keys          |

#### Any other setting

Every number in `case/generator/stages/` that is read with `setting('NAME', default)` can be set under
`[case.advanced]`, by that name. The checks of the settings above use these values too; nothing else checks them.

### Move the keys

The settings under `[layout]` move keys. Moved keys need new key-well and thumb boards, and a new case: boards made for
another layout don't fit. The controller board stays the same. Lengths are in mm.

#### Columns

The columns are `c0` and `c1` (little finger), `c2` (ring finger), `c3` (middle finger), `c4` and `c5` (index finger)
and `c6`, the short column on the inner side. Each column is an arc of keys, number row at the back. Angles are in
degrees.

| Setting                 | Default | Range             | What it does                                                                                                                                                                                                                                                                                                                                                                                           | Usage                                                                                     |
| ----------------------- | ------- | ----------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------- |
| `curl_c0_c1`            | 12.5    | 5 to 20           | How much further the top two keys of `c0` and `c1` curl up towards you, on top of the arc. Half of it is between rows 2 and 1, half between rows 1 and 0                                                                                                                                                                                                                                               | Short pinkies, or pinkies that curl a lot to reach the top keys                           |
| `curl_c2_c3`            | 5       | 0 to 10           | The same for `c2` and `c3`                                                                                                                                                                                                                                                                                                                                                                             | Ring and middle fingers that curl to reach the top keys                                   |
| `curl_c4`               | 7.5     | 0 to 14           | The same for `c4`. More would put its number-row key over `c3`                                                                                                                                                                                                                                                                                                                                         | Index fingers that curl to reach the top keys of `c4`                                     |
| `curl_c5`               | 12.5    | 0 to 14           | The same for `c5` and `c6`                                                                                                                                                                                                                                                                                                                                                                             | Index fingers that curl to reach the top keys of `c5` and `c6`                            |
| `roll_c4`               | 5       | 0 to 8            | How far `c4` tilts sideways into the well: its inner edge rises. `c5` and `c6` tilt with it. Where the step between `c3` and `c4` then has too little room, `c4` moves away from `c3` until it has                                                                                                                                                                                                     | Index fingers that meet the inner columns at an angle                                     |
| `roll_c5`               | 10      | 4 to 14           | How far `c5` tilts into the well in total. More, with a large `curl_c5`, makes the keys of `c5` and `c6` touch: `tools/assets.py inputs` stops then                                                                                                                                                                                                                                                    | Index fingers that stretch far inwards to reach `c5`                                      |
| `c6_counter_roll`       | 10      | 8 to 20           | How much of `c5`'s tilt `c6` takes back, so that it is flatter than `c5`. The case needs a step of at least 1 mm between the two: `tools/assets.py inputs` stops with less                                                                                                                                                                                                                             | A flatter inner column for the index finger                                               |
| `pinky_stagger`         | 0       | -2 to 6           | How much further, in mm, `c0` and `c1` sit towards you, along their arc. Below 0 they move away from you                                                                                                                                                                                                                                                                                               | Short pinkies (keys nearer) or long ones (below 0)                                        |
| `pinky_number_row_back` | 0       | 0 to 21.88        | How far, in mm, the number-row keys of `c0` and `c1` move straight back, keeping their tilt and height. At most until one of them is level with `c2r0`, and less with a small `well_row_gap`, or where the step beside `c2` would cut into the board of `c1r0`. With the default well gaps that needs `pinky_stagger`: 0 allows none, 2 up to 2.9, 4 up to 3.4, 6 up to 4.4. The layout says the limit | For pressing the number-row keys of the pinky columns with the ring finger                |
| `well_keycap_profile`   | "oem"   | "oem" or "cherry" | The keycaps of the key well, by row: the keys keep them apart and the case leaves room for them. The thumb keys are not affected: see below                                                                                                                                                                                                                                                            | Keycap sets in the Cherry profile                                                         |
| `well_row_gap`          | 0.6     | 0, or 0.3 to 1.2  | 0 keeps the measured spacing. Otherwise the least gap, in mm, between two keycaps of the same column: its rows move together (or apart) until it is reached. The columns stay. Its least value is the profile's (0.3 for both); a layout that cannot move its rows that far apart is refused. New key-well boards: see below                                                                           | Short fingers that want the rows closer together, or fingertips that catch the next row   |
| `well_column_gap`       | 0.6     | 0, or 0.3 to 2.2  | 0 keeps the measured spacing. Otherwise the least gap, in mm, between two keycaps of neighbouring columns: the columns move sideways together (or apart) until it is reached, where nothing holds them first. Its least value is the profile's. It needs a `key_clearance` of about half of it. New key-well boards: see below                                                                         | Narrow hands that want the columns closer together, or fingers that catch the next column |

#### Keycaps and key spacing

The key well is spaced for real keycaps, as measured from the makers' 3D models (Keychron's OEM and Cherry sets):
`well_keycap_profile`. Each row gets its own cap, as on any board. OEM numbers its rows from the bottom up: the number
row is R4, the QWERTY row R3, the ASDF row R2, and the ZXCV and bottom rows R1. Cherry numbers them from the top down,
R1 to R4. The case leaves room for a cap fitted to every point of its 3D model, so it holds all of the real cap, rounded
skirt edge included. A cap stands on the switch's slider, 6.6 mm above the plate when not pressed and 4.0 mm lower when
pressed (Cherry MX datasheet); its stem ends 1.2 mm (OEM) or 0.5 mm (Cherry) above the bottom of its skirt. The case
leaves `key_clearance` around these caps, pressed or not. Two keys are kept apart by their real caps, the hull of each
3D model (`case/source/layout/keycap_hulls.py` makes them from it): the gap between two caps is the real one, pressed or
not, and at least the profile's least gap: 0.3 mm for both, for the caps' tolerances. The thumb keys have the same caps,
of the bottom row: neighbouring thumb caps are `thumb_spacing` apart where they come closest, pressed or not, as curved
and tilted. The case leaves each of them the footprint of the profile's bottom-row cap, as long as the key (a 1.25u cap
is 4.75 mm longer), up to `keycap_height`, with `key_clearance` around it.

With `well_row_gap` 0 the keys stay where the measured layout puts them. Otherwise, after the curls and rolls, the rows
of each column move along it towards the home row, each keeping its tilt, until the nearest two keycaps of the column
are `well_row_gap` apart. The columns stay where they are (`well_column_gap` moves them). Something else may stop a row
first, and `tools/assets.py inputs` shows what held each one: the keys of the next column (their keycaps, at least the
profile's least gap apart, and the switches and holders below the plates, 0.3 mm apart), the key-well board (its necks
and bridges bend no tighter than elsewhere on it, its bridges and loops keep a slot from the other keys' islands, and
its connectors stay on its strip), or a step between two columns (mostly `c3` and `c4`), which needs room for its rim
around the higher key's switch and for the case over its board. Where the measured layout is already tighter than one of
these, the rows keep at least the room it has. Values below the profile's least gap are refused, and so are gaps that
the rows cannot move apart to: the message says the most that the rest of `[layout]` allows. At the default layout up to
1.1 works: the step between `c5` and `c6` keeps `c6r0` from moving further back. Rows closer together leave the board
less room to bend up to the number row of `c0` and `c1`, so `pinky_number_row_back` allows less: `inputs` says which
values work.

With `well_column_gap` 0 the columns stay where the measured layout puts them, unless a step between two columns would
have too little room: then the outer one moves away until it has, as far as it must. Otherwise, after the rows, the
columns move sideways, each keeping its tilt, until the nearest two keycaps of two neighbouring columns, in any rows,
are `well_column_gap` apart. `c3` stays. `c2` moves with `c1` and `c0` towards it or away from it, then `c1` with `c0`
towards `c2`, then `c0` towards `c1`; on the other side `c4` moves with `c5` and `c6`, then `c5` with `c6`, then `c6`
towards `c5`, in `c5`'s plane. Then the rows move again, and the columns, until nothing moves. The same limits as for
the rows may hold a column first, and `inputs` shows which: at the default layout with a `well_row_gap` of 0.3, `c1`
comes no nearer to `c2` than about 1.7 (the step between them, where the case runs over the board), `c5` no nearer to
`c4` than about 0.5 (the board's bridge between them bends as far as it may), `c4` closes only 0.1 mm towards `c3` (the
step between them), and `c6` hardly at all towards `c5` (the step between them). Values below the profile's least gap
are refused. The case's opening is one: the opening of each column, its keycaps with `key_clearance` around them, has to
meet the next column's. `c0` and `c1` stand side by side at the same height, so a gap needs a `key_clearance` of about
half of it, and the build says the least that works: 0.89 for 2, 0.99 for 2.2, the most. Two caps keep the gap however
far either is pressed; at a step, where one column stands higher, they are further apart when both are up.

Changing `well_row_gap` or `well_column_gap`, or `well_keycap_profile` while a gap is above 0, moves the keys of the
well. The key-well boards then have to be made again (`tools/assets.py inputs`, then `build pcb`, about 2 hours, routes
them again) and ordered again, from `bin/pcb/`. Boards made or ordered for another spacing do not fit. The thumb boards
stay the same: the thumb keys only move along with `c4`.

#### Thumb keys

There are five: `T3`, `T2` and `N` in the lower row, from the key well inwards, and `U2` and `U3` behind `T2` and `N`.

| Setting              | Default | Range          | What it does                                                                                                                                                                                                                     | Usage                                                                      |
| -------------------- | ------- | -------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------- |
| `thumb_distance`     | 0       | 0 to 10        | How much further, in mm, the thumb keys sit from the key well. 0 is as close as they fit                                                                                                                                         | Long thumbs, or large hands whose thumbs rest further from the key well    |
| `thumb_key_size`     | 1.25    | 1, 1.25 or 1.5 | Length of the three lower thumb keys, in keyboard units. Buy six keycaps of that size instead of 1.25u. 1.5 builds with `well_row_gap` 0 and `well_column_gap` 0: with the default gaps the board of `B` comes too close to `U2` | A bigger target for the thumb (1.5), or a keycap set with only 1u keys (1) |
| `thumb_spacing`      | 0.3     | 0.3 to 4       | Least gap, in mm, between the keycaps of neighbouring thumb keys, pressed or not, as curved and tilted. See below                                                                                                                | Thumbs that press two keys at once                                         |
| `thumb_curve`        | 0       | 0 to 8         | How much more each of those three keys slopes down to the inner side than the one before, in degrees. 0 is a flat row                                                                                                            | Thumbs that roll onto their side as they move inwards                      |
| `upper_thumb_tilt`   | 4       | 0 to 15        | How far `U2` and `U3` tilt towards you, in degrees                                                                                                                                                                               | Short thumbs that reach back steeply to `U2` and `U3`                      |
| `upper_thumb_height` | 3       | 0 to 4         | How much higher, in mm, `U2` and `U3` are than the keys in front of them. The least that builds depends on `thumb_spacing` and `thumb_curve`: 2.6 at the defaults. The layout says it when it refuses                            | Finding the upper row by feel, without catching it from the lower row      |

`thumb_spacing` is measured like the key-well gaps: between the real caps, in 3D, where they come closest at any key
travel, after `thumb_curve`, `upper_thumb_tilt` and `upper_thumb_height`. 0 would be caps that just touch. `N` stays
where the measured layout puts it; `T2` and `T3` move along the row to it or away, and `U2` and `U3` with their lower
keys. Where `T3` would come too close to the key well, the whole cluster moves out, as little as it needs.

`thumb_spacing` is the least gap: where the parts below hold two caps farther apart, they stay farther apart. At the
default 0.3, the switches hold `T3`, `T2` and `N` 0.43 apart where they curve (0.75 with `thumb_curve` 8), `U2` and `U3`
follow them (0.47), and the case wall beside `T2` holds `T2` to `U2` at 1.1 and `N` to `U3` at 1.5. A different spacing
needs a new thumb board: run all three steps below.

`U2` and `U3` sit behind `T2` and `N`, which curve apart, so the lower they are, the closer they come: that is why
`upper_thumb_height` has a least.

#### Apply a layout

Change the values in `odyssey.toml`, then run these in order:

```sh
.venv/bin/python tools/assets.py inputs
.venv/bin/python -m odyssey build pcb
.venv/bin/python -m odyssey build case
```

1. `tools/assets.py inputs` works out the new key positions and switch holders. It stops if two keys come too close, if
   the key-well board could not bend to them, or if `c5` and `c6` would stand less than a step (1 mm) apart.
2. `build pcb` makes the new boards with their copper tracks and checks them in KiCad. It takes about 2 hours and needs
   everything listed in [How the code is organised](#how-the-code-is-organised).
3. `build case` builds the case around the new keys and boards. It stops if the boards would not fit or could not be put
   in.

Until all three have run, `build case` warns that the layout is not applied, or stops because the boards belong to other
keys. Then order the new boards from `bin/pcb/` and print the new case. The board sizes in
[Order the boards](#order-the-boards) are those of the default layout. To go back to it, undo the change in
`odyssey.toml` and run `git restore case/generator/data pcb bin/pcb`.

## How the code is organised

`.venv/bin/python -m odyssey build all` makes everything in `bin/`, in this order:

| Step       | What it does                                                       | Code                                  |
| ---------- | ------------------------------------------------------------------ | ------------------------------------- |
| `case`     | computes the case's shape, checks it and writes the files to print | `case/generator/`, `case/checks/`     |
| `pcb`      | makes the circuit boards in KiCad, with their copper tracks        | `pcb/well/`, `thumbs/`, `controller/` |
| `firmware` | compiles the ZMK firmware in a container                           | `firmware/`                           |
| `renders`  | makes the pictures at the top of this page, in Blender             | `tools/render/`                       |

You can also run one step, for example `.venv/bin/python -m odyssey build pcb`. The command is in `odyssey.py`. Logs and
half-finished files go to `out/`. `case`, `pcb` and `renders` also remake the 3D models in `bin/case/`.

`case` and `renders` need only the setup in [Change the case](#change-the-case). `pcb` takes about 2 hours and replaces
the finished boards in `pcb/`. It also needs KiCad 10 (`flatpak install flathub org.kicad.KiCad`), gcc, ImageMagick and
zip. `firmware` needs make, and Docker or Podman. If something is missing, the build says so before it starts.

- `case/generator/generator.py` runs the numbered files in `case/generator/stages/` one after another, as if they were
  one long script.
- `case/source/` makes the key layout: where each key sits and how it tilts. The result is saved in
  `case/generator/data/`, and both the case and the boards are built around it. `tools/assets.py` runs it. You need it
  only to move keys.
- `components/` holds 3D models of switches, keycaps and other bought parts, for the pictures.

The code calls keys by column and row. `c0r0` is in the outer column and the number row; `c6` is the inner column. The
thumb keys are `U2` and `U3` (upper row) and `T3`, `T2` and `N` (lower row), from the key well inwards.

## Licence

Odyssey is licensed under [CC BY-NC-SA 4.0](LICENSE):

- You may build it, change it and share it, but not for commercial use.
- You must credit Odyssey by asmodeus812, link to this repository and the license, and say what you changed.
- If you share a changed version, it must have the same license.

Some parts are by others and keep their own licences. The controller boards are based on a CC BY 4.0 design. See
[`pcb/controller/LICENSE`](pcb/controller/LICENSE). The hot-swap socket footprint of the key-well boards is from
[daprice/keyswitches.pretty](https://github.com/daprice/keyswitches.pretty) (CC BY-SA 4.0).
