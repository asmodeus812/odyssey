# Odyssey

![Odyssey](bin/renders/hero.png)

![Left half, three-quarter view](bin/renders/three_quarter_L.png)

![Display window and thumb cluster](bin/renders/closeup_L.png)

![Left half, exploded](bin/renders/exploded_L_labelled.png)

Odyssey is a wireless split keyboard with 34 keys per half: 29 in a curved key well and 5 in a thumb cluster. A setting
adds an inner column of 3 more. In the key well the columns are staggered, curved and tilted towards your hand. Every
key takes an MX-style switch in a hot-swap socket (no soldering of switches) and has its own RGB LED. Each half runs
[ZMK](https://zmk.dev), an open-source keyboard firmware, on a nice!nano controller. It charges through a USB-C port in
the back wall and has a window for an optional 0.91" OLED display. The case is resin-printed and has a palm rest.

3D models of the left half, viewable on GitHub:

- [assembled](bin/case/odyssey_assembled_L.glb)
- [exploded](bin/case/odyssey_exploded_L.glb)

They keep every triangle of the printed parts and are Draco-compressed: a viewer needs the `KHR_draco_mesh_compression`
extension, as Blender, three.js and most viewers have.

## What you need

Quantities are for the whole keyboard, both halves together. "Open" marks a detail that isn't settled yet.

### Boards to order

Each half has three boards: the key-well board, the thumb board and the controller board. The left and right boards
differ, so you order six designs. See [Order the boards](#order-the-boards).

| Board                            | Qty    | Carries                      | File                                                           |
| -------------------------------- | ------ | ---------------------------- | -------------------------------------------------------------- |
| Key-well board, left and right   | 1 each | the 29 key-well keys         | `bin/pcb/well_L_gerbers.zip`, `well_R_gerbers.zip`             |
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

| Part                                | Qty                         | Model                                                                | Store                                                                                                                                                                                          | Notes                                                                                                                                                                                               |
| ----------------------------------- | --------------------------- | -------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| MX-compatible switch                | 68 (34 per half)            | any MX, 3-pin or 5-pin                                               | [splitkb](https://splitkb.com/collections/switches)                                                                                                                                            |                                                                                                                                                                                                     |
| Keycap                              | 68: 58 of 1u, 10 of 1.25u   | any MX-stem set                                                      | [splitkb](https://splitkb.com/collections/keycaps); 1.25u: [SP Keyboards](https://spkeyboards.com/products/dsa-1-25-space)                                                                     | The 1.25u ones go on the outer column: per half, one for each of its five rows. 1u ones there: `outer_key_size`. Six 1u ones go on the lower thumb keys; 1.25u or 1.5u ones there: `thumb_key_size` |
| Hot-swap socket                     | 68                          | HanElectricity CPG151101S11-16 (MX)                                  | [LCSC](https://www.lcsc.com/product-detail/C41430893.html)                                                                                                                                     | Kailh's CPG151101S11 fits too. Take the MX type, not Choc                                                                                                                                           |
| RGB LED                             | 68                          | Opsco SK6812MINI-E                                                   | [LCSC](https://www.lcsc.com/product-detail/C5149201.html)                                                                                                                                      | Reverse mount: it shines through the board                                                                                                                                                          |
| Diode                               | 68                          | 1N4148W, SOD-123                                                     | [LCSC](https://www.lcsc.com/product-detail/C81598.html)                                                                                                                                        |                                                                                                                                                                                                     |
| Capacitor                           | 68                          | 100 nF, 50 V, X7R, 1206, for example Samsung CL31B104KBCNNNC         | [LCSC](https://www.lcsc.com/product-detail/C24497.html)                                                                                                                                        |                                                                                                                                                                                                     |
| Flat-cable connector, 16-pin        | 4                           | HDGC 1.0-B-16P                                                       | [LCSC](https://www.lcsc.com/product-detail/C2915479.html)                                                                                                                                      | Must be the through-hole type: 1.0-B-16PB and -16PWB don't fit                                                                                                                                      |
| Flat-cable connector, 10-pin        | 4                           | HDGC 1.0-B-10P                                                       | [LCSC](https://www.lcsc.com/product-detail/C2915475.html)                                                                                                                                      |                                                                                                                                                                                                     |
| Flat-cable connector, 8-pin         | 2 (optional)                | HDGC 1.0-B-8P                                                        | [LCSC](https://www.lcsc.com/product-detail/C2915473.html)                                                                                                                                      | Add-on port; not needed for the keyboard or the display                                                                                                                                             |
| Flat cable, 16-pin                  | 2                           | any 1.0 mm pitch FFC, 200 mm                                         | [LCSC](https://www.lcsc.com/product-detail/C12157.html)                                                                                                                                        | Key-well board to controller board                                                                                                                                                                  |
| Flat cable, 10-pin                  | 2                           | any 1.0 mm pitch FFC, 150 mm                                         | [LCSC](https://www.lcsc.com/product-detail/ffc-cable-flexible-flat-cable_shou-han-ffc-1-0-10p-150mm_C6936403.html)                                                                             | Thumb board to controller board                                                                                                                                                                     |
| Pin header, 2x40                    | 1 (2 for hand wiring)       | any 2.54 mm header                                                   | [LCSC](https://www.lcsc.com/product-detail/C2333.html)                                                                                                                                         | Break off a 2x4 piece for each display                                                                                                                                                              |
| JST PH 2-pin socket, vertical       | 4                           | JST B2B-PH-K-S                                                       | [LCSC](https://www.lcsc.com/product-detail/C131337.html)                                                                                                                                       |                                                                                                                                                                                                     |
| JST PH 2-pin lead, pre-crimped      | 2                           | any, with a JST PHR-2 plug; 26 AWG, 200 mm                           | [BerryBase](https://www.berrybase.de/en/cable-lipo-compatible-with-2-pin-jst-ph-2.0mm-connector-awg26-20cm)                                                                                    | Back-wall power switch to controller board; trim to length                                                                                                                                          |
| Controller                          | 2                           | nice!nano v2                                                         | [splitkb](https://splitkb.com/products/nice-nano), [Typeractive](https://typeractive.xyz/products/nice-nano)                                                                                   |                                                                                                                                                                                                     |
| Controller socket                   | 4 (2 per controller)        | any 1x12 female header, 2.54 mm, 8.5 mm tall                         | [LCSC](https://www.lcsc.com/product-detail/C2905419.html)                                                                                                                                      | Not the low-profile type: the case has the controller's USB port at this height                                                                                                                     |
| Reset button                        | 2                           | XUNPU TS-1002-04326                                                  | [LCSC](https://www.lcsc.com/product-detail/C455089.html)                                                                                                                                       | 6 x 6 mm, 4.3 mm high, with legs through the board                                                                                                                                                  |
| Slide switch, back wall             | 2                           | G-Switch SS-12F13-G070                                               | [LCSC](https://www.lcsc.com/product-detail/C2848930.html)                                                                                                                                      | The wall cutout is sized for it                                                                                                                                                                     |
| Slide switch, controller board      | 2 (optional)                | SS-12F44-G5                                                          | [LCSC](https://www.lcsc.com/product-detail/C2998807.html)                                                                                                                                      | A spare on the board, with legs to solder. Leave it out if you fit the back-wall switch                                                                                                             |
| USB-C panel extender                | 2                           | CoolGear CG-U3CMCF-PM                                                | [CoolGear](https://www.coolgear.com/?p=11118), [DigiKey](https://www.digikey.com/en/products/detail/coolgear/CG-U3CMCF-PM/13561470)                                                            | The wall cutout is sized for it                                                                                                                                                                     |
| LiPo battery                        | 2                           | any 503450 size with a JST PH plug                                   | [Eckstein](https://eckstein-shop.de/V-TEC-Battery-EN)                                                                                                                                          | **At most 6 mm thick and 34.5 mm wide. Check the plug's polarity**                                                                                                                                  |
| OLED display                        | 2 (optional)                | any 0.91 in 128x32 I2C module, SSD1306                               | [TinyTronics](https://www.tinytronics.nl/en/displays/oled/0.91-inch-oled-display-128*32-pixels-white-i2c), [AZ-Delivery](https://www.az-delivery.de/en/products/0-91-zoll-i2c-oled-display)    | Its circuit board must be 38 x 12 mm                                                                                                                                                                |
| Dupont jumper wire, female-female   | 8 (optional, 4 per display) | any, 200 mm                                                          | [TinyTronics](https://www.tinytronics.nl/en/cables-and-connectors/cables-and-adapters/prototyping-wires/dupont-compatible-and-jumper/dupont-jumper-wire-female-female-20cm-10-wires)           |                                                                                                                                                                                                     |
| M3 heat-set insert                  | 16                          | any 5.7 mm long, 4.6 mm outer diameter, for example ruthex RX-M3x5.7 | [3DJake](https://www.3djake.com/ruthex/threaded-insert-m3-100-pieces)                                                                                                                          | For another size, see [Inserts, screws and covers](#inserts-screws-and-covers)                                                                                                                      |
| M3 countersunk screw, bottom covers | 16                          | M3 x 8 mm, ISO 10642                                                 | [Accu](https://accu-components.com/us/countersunk-socket-head-screws/5423-SSK-M3-8-A2)                                                                                                         | Not longer: a 10 mm screw hits the end of the hole                                                                                                                                                  |
| M3 countersunk screw, palm rest     | 4                           | M3 x 10 mm, ISO 10642                                                | [Accu](https://accu-components.com/us/countersunk-socket-head-screws/5424-SSK-M3-10-A2)                                                                                                        |                                                                                                                                                                                                     |
| M3 hex nut, palm rest               | 4                           | 5.5 mm across flats (ISO 4032)                                       | [Accu](https://accu-components.com/us/hexagon-nuts/7888-HPN-M3-A2)                                                                                                                             |                                                                                                                                                                                                     |
| #4-40 screw and nut, USB-C extender | 4 each                      | #4-40 x 3/8 in (9.5 mm) pan head                                     | DigiKey: [screw](https://www.digikey.com/en/products/detail/b-f-fastener-supply/PMS-440-0038-PH/274992), [nut](https://www.digikey.com/en/products/detail/keystone-electronics/7248-3/2746551) |                                                                                                                                                                                                     |

### Tools

- Soldering iron with a fine tip, solder, flux and tweezers
- A heat-set insert tip for the iron, or two-part epoxy
- A 2 mm hex key for the M3 countersunk screws
- Flush cutters
- A multimeter
- A JST PH crimp tool, only if you make your own leads

## Make it yours

Choose the layout and the case before you order the boards or print: moved keys need new boards and a new case. Both are
set in [`odyssey.toml`](odyssey.toml). Every value in it is the default: delete a line to go back to it. To keep several
versions, copy the file and build with `--config FILE`. A value outside its range is refused. An extreme value inside it
can still stop the build; the message names the setting to change.

### Set up the build

The build runs on Linux. It needs Python 3.14 and [Flatpak](https://flatpak.org), which installs Blender:

```sh
python3.14 -m venv .venv
.venv/bin/pip install -r requirements.txt
flatpak install flathub org.blender.Blender
.venv/bin/python -m odyssey build case
```

The parts go to `bin/case/`. A build takes about 5 minutes and up to 10 GB of memory. `--low-memory` (Linux with
systemd) stops it at 12 GB, before it can freeze your computer.

```sh
.venv/bin/python -m odyssey build rig
```

This makes a [test rig](#try-a-layout-on-a-test-rig) to try the layout with real switches and keycaps: printed arches
that hold the keys, and a stand. The parts go to `bin/rig/`, in about a minute; `--config FILE` makes it for another
settings file; if its keys sit elsewhere, placing them first takes 10 to 20 minutes more, or up to twice that if the
boards bend less with other links between the columns.

### Move the keys

The settings under `[layout]` move the keys. Moved keys need new boards and a new case: see
[Apply a layout](#apply-a-layout). The controller board stays the same. Angles are in degrees, lengths in mm.

#### Keys and keycaps

To leave out the outer column or add the inner one, see [Columns](#columns) in the case settings.

| Setting               | Default | Range                    | What it does                                                                                                                                                                                                                                                                                           | Usage                                       |
| --------------------- | ------- | ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------- |
| `well_keycap_profile` | "oem"   | "oem", "cherry" or "dsa" | Keycap profile of the key well. The keys are spaced for it and the case leaves room for it. It also sets the default and the least `well_column_gap`                                                                                                                                                   | Keycap sets in the Cherry or DSA profile    |
| `thumb_key_size`      | 1       | 1, 1.25 or 1.5           | Length of the three lower thumb keys, in keyboard units: buy six keycaps of that size. 1.5 needs `well_row_gap` and `well_column_gap` at 0, so it does not go with "dsa". At 1 their switches sit as on every other key, LED to the back; a longer key's switch lies along it, LED toward the key well | A bigger target for the thumb (1.25 or 1.5) |
| `outer_key_size`      | 1.25    | 1 or 1.25                | Width of the outer column's keycaps, in keyboard units: buy ten of that size, one for each of its five rows and half. The switches sit in the middle of the caps. At 1.25 the case and the palm rest are 4.75 mm wider on that side than at 1; the other keys stay where they are                      | One keycap size for the whole key well (1)  |

#### Key well

In the setting names, `c0` is the outer pinky column, `c1` to `c5` are the Q to T columns and `c6` is the short inner
column. The curve settings name theirs by letter: `ps` both pinky columns (the outer one and Q), `we` the W and E
columns, `rt` the R, T and inner columns. Their angles are those of each row to the home row of its column.

| Setting                 | Default             | Range                                | What it does                                                                                                                                                                                                                                                                                                                                                                                                     | Usage                                                                |
| ----------------------- | ------------------- | ------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------- |
| `curve_ps`              | 50, 25, 16, 32      | 25 to 50, 5 to 30, 0 to 25, 10 to 40 | How far the keys of both pinky columns tilt up toward the home row, row by row: `[number row, Q row, Z row, bottom row]`. Each number turns only its own row; the keys beyond it turn with it and keep their gap to it. The board joins the Q column's Z-row key to the W column's bottom-row key, so those rows of `curve_ps` and `curve_we` must stay alike: `inputs` says which row to change when they don't | Pinkies that curl                                                    |
| `curve_we`              | 46, 24, 14.1, 27.93 | as `curve_ps`                        | The same for the W and E columns                                                                                                                                                                                                                                                                                                                                                                                 | Ring and middle fingers that curl                                    |
| `curve_rt`              | 48, 24, 14.1, 28.58 | as `curve_ps`                        | The same for the R, T and inner columns. T has no bottom-row key, the inner column only the number, Q and home rows. `roll_c4` and `roll_c5` then tilt them into the well, which takes up to 1.1 off the T column's tilts                                                                                                                                                                                        | Index fingers that curl                                              |
| `roll_c4`               | 5                   | 0 to 8                               | How far the R column tilts sideways, inner edge up. The T and inner columns tilt with it                                                                                                                                                                                                                                                                                                                         | Index fingers that meet the inner columns at an angle                |
| `roll_c5`               | 10                  | 4 to 14                              | How far the T column tilts in total. With a large `curve_rt` the T and inner columns can touch, and the layout stops                                                                                                                                                                                                                                                                                             | Index fingers that reach far in to the T column                      |
| `c6_counter_roll`       | 0                   | -2 to 15                             | How far the inner column tilts back towards level. At 0 its keys stand to 5, T and G as those stand to 4, R and F: tilted by the same angle again and turned the same way. More makes it flatter                                                                                                                                                                                                                 |
| `pinky_stagger`         | 4                   | -2 to 6                              | How far the outer pinky and Q columns move towards you, without turning. They rise as they come closer, about 0.3 mm per mm. Below 0 they move away and down                                                                                                                                                                                                                                                     | Short pinkies, or long ones (below 0)                                |
| `pinky_number_row_back` | 0                   | 0 to 21.88                           | How far the number-row keys of the outer pinky and Q columns move straight back. With the defaults at most 7.2; `inputs` says the limit for other settings                                                                                                                                                                                                                                                       | Pressing the pinky columns' number-row keys with the ring finger     |
| `well_row_gap`          | 0.6                 | 0, or 0.3 to 1.2                     | Least gap between keycaps in a column; the rows move to it. 0 keeps the measured spacing. If it is too much for the other settings, `inputs` says what to change                                                                                                                                                                                                                                     | Short fingers (rows closer), or fingertips that catch the next row   |
| `well_column_gap`       | 0.6, 0.9 for "dsa"  | 0, or 0.3 ("dsa": 0.9) to 2.2        | Least gap between keycaps of neighbouring columns; the columns move sideways to it. 0 keeps the measured spacing. Needs a `key_clearance` of at least about half of it; the build says the least                                                                                                                                                                                                                 | Narrow hands (columns closer), or fingers that catch the next column |

#### Thumb keys

The lower row is `T3`, `T2` and `N`, from the key well inwards; `U2` and `U3` sit behind `T2` and `N`, as close as the
case between their keycap openings and the thumb board below them allow, with room for the board to go into the case, at
every `thumb_key_size`.

| Setting              | Default | Range    | What it does                                                                                                                                                                                                                                                            | Usage                                                                 |
| -------------------- | ------- | -------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------- |
| `thumb_distance`     | 0       | 0 to 10  | How much further the thumb keys sit from the key well. 0 is as close as they fit                                                                                                                                                                                        | Long thumbs, or thumbs that rest further from the key well            |
| `thumb_turn`         | 3       | -8 to 15 | How far the thumb keys turn, seen from above, about the back corner of `T3`. Above 0 the inner end comes towards you, below 0 it moves back. The case's side beside them stays straight and moves out as far as they need, so the case and palm rest get a little wider | Thumbs that rest at another angle to the key well                     |
| `thumb_curve`        | 0       | 0 to 8   | How much more each lower thumb key slopes down to the inner side than the one before. 0 is a flat row                                                                                                                                                                   | Thumbs that roll onto their side as they move inwards                 |
| `thumb_spacing`      | 0.3     | 0.3 to 4 | Least gap between the keycaps of neighbouring thumb keys                                                                                                                                                                                                                | Thumbs that press two keys at once                                    |
| `upper_thumb_tilt`   | 4       | 0 to 15  | How far `U2` and `U3` tilt towards you                                                                                                                                                                                                                                  | Short thumbs that reach back steeply to `U2` and `U3`                 |
| `upper_thumb_height` | 3       | 0 to 4   | How much higher `U2` and `U3` are than the keys in front of them. At least 2.6 at the defaults; the build says the least                                                                                                                                                | Finding the upper row by feel, without catching it from the lower row |

#### Apply a layout

Change the values in `odyssey.toml`, then run these in order:

```sh
.venv/bin/python tools/assets.py inputs
.venv/bin/python -m odyssey build pcb
.venv/bin/python -m odyssey build case
```

`inputs` and `build case` stop and say why if the layout can't be built. `build pcb` takes about half an hour and needs
everything in [How the code is organised](#how-the-code-is-organised). Then order the new boards from `bin/pcb/`: the
sizes in [Order the boards](#order-the-boards) are for the default layout. To go back to it, undo the change and run
`git restore case/generator/data pcb bin/pcb`.

#### Try a layout on a test rig

Before you order boards or print the case, you can try a layout by feel on a test rig: the case's own switch holders on
thin printed arches, one per column, two pieces for the thumb keys, and a stand that holds them where the case would, at
the same height above the desk. Clip in switches and keycaps and type on it.

```sh
.venv/bin/python -m odyssey build rig
.venv/bin/python -m odyssey build rig --config my_layout.toml
```

It puts the keys where your settings put them, so you can try a change of `[layout]` before you run
`tools/assets.py inputs`: if the layout in `case/generator/data/` was made with other settings, it makes one for these
in `out/rig/` and leaves the repo's layout, case and boards as they are. It writes the halves of `[output] halves` to
`bin/rig/` (`--out` for another folder), as STL and 3MF, each part lying as it prints. `build all` leaves it out.

| File                                       | Part                                                                                      |
| ------------------------------------------ | ----------------------------------------------------------------------------------------- |
| `rig_L_arch_<column>`                      | One per column: outer, Q, W, E, R, T and inner. Its switch holders on a fin with a tongue |
| `rig_L_thumbs_lower`, `rig_L_thumbs_upper` | The lower thumb keys (`T3`, `T2`, `N`) and the upper ones (`U2`, `U3`), the same way      |
| `rig_L_stand`                              | The stand, with a pocket for each tongue                                                  |

- Print in PLA or resin, flat side down as the files lie, without supports. On a Bambu Lab A1 with 0.2 mm layers, one
  half takes about 3 hours: 2 for the arches and thumb pieces on one plate, 1 for the stand. One arch takes 20 minutes.
- Clip the switches in, then push each tongue down into its pocket, from the outer column inwards, then the thumb
  pieces. Put the keycaps on last.
- `tools/rig.py` makes the rig by itself, for a key layout file of your own (`--keys`), with these options:
    - A tongue that is loose or tight in its pocket: make the stand again with a smaller or larger `--fit` (default 0.1
      mm).
    - A stand holds the parts of the layout it was made for. To print only new arches for a changed layout, check first
      that your stand still holds them: `--stand-of bin/rig/rig.json` (the `rig.json` written with your stand).

### Case settings

These are under `[case]` and change the printed parts; the two columns change the key layout and the key-well board too,
and `board_bend` only how tightly the boards may bend. Lengths are in mm.

#### Columns

| Setting        | Default | Range             | What it does                                                                                                                                                                                                                                                                                                                                                                                         | Usage                                                            |
| -------------- | ------- | ----------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------- |
| `outer_column` | true    | true or false     | The keys outside the Q column (Tab, Shift). `false` leaves them out: the Q column is then the outermost, and the case is narrower. The other keys no longer make room for them, and the key-well board is made without them: run `inputs`, then `build pcb`                                                                                                                                          | Hands that never use the outer column                            |
| `inner_column` | false   | true or false     | The three keys beside 5, T and G. `true` adds them, and the case behind the thumb keys is higher. The other keys make room for them, and the key-well board is made with them: run `inputs`, then `build pcb`                                                                                                                                                                                        | More keys for the index finger                                   |
| `board_bend`   | "tight" | "safe" or "tight" | How tightly the boards may bend between two keys. "tight": to a radius of 9.5 mm, what a printed board has been bent to, and it works. "safe": to 16.7 mm. The default layout needs "tight": its tightest strip, between the Z-row keys of the R and T columns, bends to 16.4 mm. `inputs` and `build pcb` name the tightest strip, and stop if one bends tighter than this allows. It moves no keys | "safe": to be cautious, with a layout that bends the boards less |

#### Palm rest

| Setting                   | Default | Range     | What it does                                                                                                                                                                                          | Usage                                                                   |
| ------------------------- | ------- | --------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------- |
| `palm_length`             | 85.0    | 70 to 100 | How far the palm rest reaches in front of the lowest thumb key                                                                                                                                        | Hand size, or a shallow desk                                            |
| `palm_front_height`       | 28.7    | 20 to 40  | Height of the front edge, below the ridge                                                                                                                                                             | Wrist height                                                            |
| `palm_front_pinky_height` | 20.4    | 12 to 40  | Height of the front corner on the pinky side, where a case with 1u outer caps and `pinky_stagger` 0 has it. A wider case runs the same slope on to its own corner: with 1.25u caps about 0.6 mm lower | Palm fit on the pinky side                                              |
| `palm_apex_height`        | 1.4     | 0 to 3.9  | How high the ridge starts, above the edge of the thumb opening and below the thumb keycaps. In front of `T3` the top comes down to the keys, so the highest spot is beside it                         | Palm fit at the thumb                                                   |
| `palm_apex_offset`        | -9.5    | -25 to 10 | Sideways position of the start of the ridge from the middle of `T3`: above 0 inwards, below 0 towards the pinky. It runs from there to the front edge                                                 | Moving the highest point under your palm                                |
| `palm_inner_slope`        | 8.0     | 3 to 12   | Slope, in degrees, of the front half from the ridge down to the inner side                                                                                                                            | Palm fit on the thumb side                                              |
| `split_offset`            | 8.0     | 0 to 20   | Distance from the thumb openings forward to the seam between case and palm rest. The default layout needs at least 5.8. Moves only the cut                                                            | Where the seam falls, or a print bed too short for one of the two parts |
| `split_chamfer`           | 0.8     | 0 to 2    | 45 degree chamfer on both edges of the seam                                                                                                                                                           | Looks                                                                   |
| `palm_corner_radius`      | 25.0    | 1 to 40   | Radius of the palm rest's front corner on the pinky side. The inner front corner is 1.25 times this                                                                                                   | Looks                                                                   |

#### Inserts, screws and covers

| Setting               | Default | Range       | What it does                                                                                                                                                 | Usage                                                   |
| --------------------- | ------- | ----------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------- |
| `insert_diameter`     | 4.6     | 3.15 to 6   | Outer diameter of your heat-set inserts                                                                                                                      | Heat-set inserts of another brand or size               |
| `insert_length`       | 5.7     | 3 to 8      | Length of your heat-set inserts                                                                                                                              | Heat-set inserts of another length                      |
| `ear_diameter`        | 11.0    | 9.05 to 11  | Diameter of the posts that hold the inserts                                                                                                                  | Smaller posts for narrow inserts                        |
| `screw_hole`          | 3.4     | 3.05 to 3.6 | Diameter of the screw holes in the covers                                                                                                                    | Tight or loose screw holes                              |
| `screw_head_diameter` | 6.9     | 6.82 to 7   | Width of the countersink for the screw heads                                                                                                                 | Screw heads that don't sit flush                        |
| `nut_width`           | 5.7     | 5.5 to 5.95 | Width of the pockets for the palm rest's M3 nuts                                                                                                             | Tight or loose nut pockets                              |
| `cover_thickness`     | 3.0     | 2.2 to 4.75 | Thickness of the covers. A thicker cover lifts the keys and the palm rest. After a change, run `python tools/assets.py inputs`; the build stops until you do | A stiffer base, or keys higher or lower on the desk     |
| `cover_ledge`         | 2.5     | 1.5 to 4    | Width of the ledge the cover rests on                                                                                                                        | A lower USB-C port, or more support at the cover's edge |
| `cover_clearance`     | 0.2     | 0.05 to 1   | Gap around each cover in its recess, and between the two covers                                                                                              | Covers that fit tight or loose                          |

#### Back wall and controller

| Setting                 | Default | Range         | What it does                                                                                                                    | Usage                                               |
| ----------------------- | ------- | ------------- | ------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------- |
| `usb_port_height`       | 13.0    | 9 to 24       | Height of the middle of the USB-C port above the desk. A lower value is raised to clear the cover's ledge: 10.8 at the defaults | Plug boots large enough to touch the desk           |
| `usb_port_offset`       | 20.0    | 16 to 30      | Distance sideways from the controller's USB-C socket to the USB-C port, toward the pinky side                                   | Where the cable leaves the back                     |
| `switch_offset`         | 4.3     | 0.8 to 30     | Gap along the back wall from the USB-C port to the power switch, on the pinky side                                              | Wide plug boots that crowd the power switch         |
| `switch_clearance`      | 0.35    | 0 to 1.65     | Gap around the power switch's lever                                                                                             | A tight switch lever                                |
| `battery_slot`          | 6.0     | 5 to 8        | Height of the battery slot under the controller board                                                                           | Thicker batteries                                   |
| `rail_clearance`        | 0.35    | 0.1 to 1      | Gap between the controller board and the rails over it                                                                          | A controller board that doesn't slide in            |
| `usb_cable_bend_radius` | 10.0    | 5 to 15       | Bend radius of the USB cable from the back wall to the controller. Larger moves the controller board forward                    | Stiff USB-C extender cables                         |
| `reserve_header_space`  | true    | true or false | Keeps room for pin headers on the boards' 2x8 and 2x5 positions                                                                 | Hand wiring with pin headers instead of flat cables |

#### Display window

| Setting               | Default | Range         | What it does                                                                                                                                                     | Usage                              |
| --------------------- | ------- | ------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------- |
| `display_window`      | true    | true or false | A window for the 0.91 in 128x32 OLED display. Its glass sits under a lip, so no light from inside the case shows around it. `false`: no window and no logo plate | Builds without a display           |
| `display_wall_margin` | 12.6    | 6 to 14       | Distance from the outer face of the inner side wall to the window                                                                                                | Where the display sits on the case |

#### Edges around the keys

| Setting         | Default | Range                            | What it does                                                                                                                                       | Usage                                 |
| --------------- | ------- | -------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------- |
| `key_clearance` | 1.0     | 0.5 to 1.1                       | Gap between each keycap and the edge of its opening. If the thumb keys must move for it, the build asks you to run `python tools/assets.py inputs` | Keycaps wider than OEM or Cherry      |
| `rim_side`      | 6.5     | 0 to 10.5, below `keycap_height` | Height of the left and right sides of the case above the plates                                                                                    | Looks                                 |
| `rim_front`     | 5.0     | 0 to 6.5, below `keycap_height`  | Height of the edge in front of the bottom row above the plates                                                                                     | Looks                                 |
| `rim_back`      | 5.0     | 0 to 8, below `keycap_height`    | Height of the edge behind the number row above the plates. At least 3.15 at the default layout; the build says the least                           | Looks                                 |
| `rim_thumb`     | 4.5     | 0 to 6, below `keycap_height`    | Height of the edge around the thumb keys above their plates. Its front corner outside `N` stays at one height, whatever you set                    | Looks                                 |
| `keycap_height` | 16.0    | 10 to 18                         | Space kept free above each thumb key's plate for its keycap                                                                                        | Tall thumb keycaps, such as SA or MT3 |

#### Outline

| Setting              | Default | Range      | What it does                                                                            | Usage |
| -------------------- | ------- | ---------- | --------------------------------------------------------------------------------------- | ----- |
| `back_margin`        | 12.0    | 7 to 30    | Width of the case behind the number-row keycaps, where it is narrowest                  | Looks |
| `pinky_margin`       | 11.0    | 3 to 30    | Width of the case beside the outer pinky column                                         | Looks |
| `thumb_margin`       | 10.0    | 8 to 13    | Width of the case outside the thumb keys                                                | Looks |
| `corner_radius`      | 20.0    | 1 to 38    | Radius of the two back corners. Above about 25 the back moves out to fit the controller | Looks |
| `top_edge_round`     | 2.5     | 0 to 6     | Radius of the round on the outer top edge                                               | Looks |
| `opening_edge_round` | 1.5     | 0.5 to 2.5 | Radius of the round on the edges of the key openings                                    | Looks |

#### Shell

| Setting           | Default | Range      | What it does                                                                                                                                                                                                                                                                                                                                              | Usage                                            |
| ----------------- | ------- | ---------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------ |
| `top_skin`        | 3.0     | 2 to 3.5   | Thickness of the top of the case, around the key well                                                                                                                                                                                                                                                                                                     | Weaker or stiffer resins, or saving resin        |
| `wall_thickness`  | 3.0     | 2 to 3     | Thickness of the outer wall                                                                                                                                                                                                                                                                                                                               | Weaker resins, or saving resin and weight        |
| `skin_min`        | 1.2     | 0.8 to 1.3 | Least thickness of the top where it thins over the boards, of the key well's floor and walls, and of the lip over the display's glass. The key well is 1.2 thick, or `skin_min` if that is more, and thinner only where a board is close to it. Plus `board_clearance`, 1.29 to 1.4 at the default layout: 1.09 to 1.2 with the default `board_clearance` | Brittle resins that crack where the case is thin |
| `board_clearance` | 0.2     | 0 to 1     | Gap between the boards and the case: over them, and beside and below their edges                                                                                                                                                                                                                                                                          | Boards that don't fit under the top              |

#### Build

| Setting              | Default | Range         | What it does                                                                                   | Usage                                                     |
| -------------------- | ------- | ------------- | ---------------------------------------------------------------------------------------------- | --------------------------------------------------------- |
| `surface_resolution` | 0.3     | 0.15 to 0.5   | Grid step of the top surface. Smaller is finer and slower                                      | Quick test builds, or a smoother top for the final print  |
| `skin_map`           | true    | true or false | Writes `skin_map.png`, a picture of how thick the top of the case is                           | Finding thin spots after changing the shell or the layout |
| `flex_renders`       | true    | true or false | Writes `flexcav_sections.png` and `flexcav_bottom.png`, pictures of the boards inside the case | Checking the boards' fit after moving keys                |

#### Any other setting

Any number read with `setting('NAME', default)` in `case/generator/stages/` can be set by that name under
`[case.advanced]`. Nothing checks its range.

### Output

These are under `[output]`.

| Setting       | Default                      | Range                                    | What it does                                                | Usage                                               |
| ------------- | ---------------------------- | ---------------------------------------- | ----------------------------------------------------------- | --------------------------------------------------- |
| `halves`      | `["L", "R"]`                 | `["L"]`, `["R"]` or both                 | Which halves to write                                       | Printing or testing one half at a time              |
| `format`      | `"3mf"`                      | `"stl"`, `"obj"` or `"ply"`              | Also writes the parts in this format; 3MF is always written | Slicers or print services that don't take 3MF       |
| `controllers` | `["nice_nano", "puchi_ble"]` | `["nice_nano"]`, `["puchi_ble"]` or both | Which controllers `build firmware` makes the files for      | A faster firmware build for the controller you have |

## Order the boards

Upload each of the six zip files in `bin/pcb/` to JLCPCB as its own design, with these options:

| Board                   | Size             | Material and thickness |
| ----------------------- | ---------------- | ---------------------- |
| Key-well board (L, R)   | 142.6 x 142.8 mm | FR4, 2 layers, 0.6 mm  |
| Thumb board (L)         | 58.7 x 56.8 mm   | FR4, 2 layers, 0.6 mm  |
| Thumb board (R)         | 59.3 x 56.8 mm   | FR4, 2 layers, 0.6 mm  |
| Controller board (L, R) | 32.1 x 70.7 mm   | FR4, 2 layers, 1.6 mm  |

- Change the thickness to 0.6 mm for the key-well and thumb boards. They are standard FR4, not flex boards. Slots cut
  each board into one island per key, joined by narrow bridges, so it bends to follow the curved key well. Which keys
  the bridges between the columns join depends on the layout: those where the board bends least.
- Any surface finish (lead-free HASL or ENIG) and any colour.
- JLCPCB's minimum of 5 boards per design leaves you spares.

### Have JLCPCB solder the parts

Order bare boards to solder the parts yourself, or turn on PCB Assembly and upload the two lists of each board from
`bin/pcb/`: `<board>_bom.csv` (the parts) and `<board>_cpl.csv` (where they go).

- Assembly side: bottom, for all six boards. All parts are on that side.
- Controller boards: Economic assembly. It needs no edge rails. JLCPCB drills two or three 1.15 mm holes near the
  corners to hold the board; they touch nothing.
- Key-well and thumb boards: Standard assembly. Economic doesn't take 0.6 mm boards or these LEDs.
- Order each of them as a single board, and leave the edge rails, fiducials and tooling holes to JLCPCB ("Added by
  JLCPCB"). Standard assembly needs them, and JLCPCB adds 5 mm break-off rails on two sides with the marks and holes on
  them. The thumb boards are under Standard's 70 x 70 mm minimum; JLCPCB then picks how to join the rails, often with
  mouse bites. Don't choose "Panel by JLCPCB": it only takes rectangular or round boards.
- The boards come with the rails on. Snap them off, and file any nubs from mouse bites flush with the edge.
- Look at the preview before you pay: each part lies on its pads, the stripe of each diode is at the printed bar and the
  cut corner of each LED is at its printed mark.
- You still solder the controller's two sockets, the pin headers you want and the back-wall switch. They aren't in the
  lists.

To write the lists again from the boards in `pcb/`, run `.venv/bin/python -m odyssey build assembly --replace`.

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

Once the case is closed, use keys instead of the reset button. Hold the Mod key (the lower inner thumb key of the right
half) and press Tab for the left half, or \ for the right half. Both halves must be on and connected to each other.
These keys are in the outer column: without it (`outer_column = false`), move them before you close the case, see
[Change the keymap](#change-the-keymap).

To change the keymap, see [Change the keymap](#change-the-keymap).

### Display options

For these you build the firmware yourself.

- Flip turns the picture upside down. In `firmware/build.yaml`, add `odyssey_oled_flip` after `odyssey_oled`, then build
  on GitHub.
- Portrait turns the picture by a quarter, so that its lines run across the short side of the window. Add
  `CONFIG_ODYSSEY_OLED_PORTRAIT=y` to `firmware/config/odyssey_left.conf` and `odyssey_right.conf`. Then build on GitHub
  or run `make oled` in `firmware/`. A line holds 4 letters, so keep each layer's `display-name` in
  `firmware/config/odyssey.keymap` to 4 letters or fewer: longer names wrap onto more lines.
- Boot logo: each display shows the Odyssey logo for 2 seconds at start. To change the time, set
  `CONFIG_ODYSSEY_BOOT_LOGO_MS=2000` (milliseconds) in the same two files. `CONFIG_ODYSSEY_BOOT_LOGO=n` turns it off.

`make variants` in `firmware/` builds four common choices on your computer: the left half flipped, portrait for the left
and for the right half, and the right half in flipped portrait. Add `CONTROLLER=puchi_ble` to any `make` in `firmware/`
to build for the Puchi-BLE controller.

The builds apply the fixes in `firmware/config/patches/zmk/` to ZMK until ZMK has them: one keeps the lighting's on /
off apart from its idle auto-off, which ZMK would save as your own choice, so the LEDs stayed off after idle.

## Assemble

Do each step for both halves.

1. Solder the key-well and thumb boards. Each key gets a hot-swap socket, an LED, a diode and a capacitor. The marks
   printed on the back of the board show which way round they go:
    - Diode: the printed bar is the cathode. Put the end of the diode with the stripe on it.
    - LED: an L-shaped corner line with a small triangle marks the ground pad (pin 3). Put the LED's cut corner there.
      The other pins follow the datasheet: 1 power (VCC), 2 data out, 3 ground, 4 data in. Before you solder, a
      multimeter shows the marked pad connected to ground: pin 2 of the board's header (see
      [Connector and header pins](#connector-and-header-pins)).

    Put the flat-cable connector on the back too, in its two rows of round pads; either way round is right. Solder its
    legs on the other side of the board, the side of the keys, and cut them there to about 1 mm: the case keeps 1.2 mm
    free for them.

    If JLCPCB soldered the parts, only check the connector's legs: cut any that stick out more than 1 mm.

2. Solder what is still missing on the controller board: the nice!nano socket, the reset button, the two JST sockets J7
   (battery, marked `BAT`) and J8 (power switch, marked `BTN`), and the 16-pin J3 and 10-pin J5 flat-cable connectors.
   Solder the short parts first, the nice!nano socket last. Cut the reset button's legs to about 1 mm. Leave the slide
   switch place marked `PWR` empty: the back-wall switch does that job. If you fit the display, add a 2x4 header on J2.
   Put the nice!nano in its socket and [flash it](#flash-the-firmware).
3. Press the M3 inserts into the 4 posts in the case and the 4 posts in the palm rest. Set the iron to its lowest
   setting (about 200 °C) and press slowly: resin softens fast. Epoxy works too.
4. Lay the key-well and thumb boards into the case from below. The bridges bend so each key island sits under its key
   opening. Put the key-well board in back end first, then snap its front edge over the clips. The thumb board has two
   clips in front and two stiff hooks at its back corners. Slide its lower row (three keys) forward onto the clips.
   Gently squeeze the two rows together, with the narrow bridge between them bowed down toward you; forced flat, it can
   crack. Push the back corners up past the hooks and let go: the board springs back over them. Push the switches in
   from the top, through the case and into the sockets. Hold the board from behind as you press.
5. Optional: fit the display. The glass goes up into the window in the flat shelf next to the inner keys, under the lip
   around the window, with the module board in the pocket under it. Hold the glass against the lip and put a drop of
   glue at each end of the board, where it meets the pocket's wall. Wire the module to controller header J2 with four
   jumpers: GND to pin 2, VCC to pin 3, SDA to pin 7, SCL to pin 6. Pin 1 has the square pad and a printed "1". Go by
   the labels on the module. No display? Glue the logo plate, `bin/case/display_plate_L.3mf` or `_R.3mf`, into the
   window from below instead.
6. Push the USB-C extender through the slot in the back wall. Fix it with the two #4-40 screws from outside, nuts on the
   inside.
7. Put the back-wall power switch in its recess on the inside of the back wall, lever through the slot. Solder the
   pre-crimped lead to it and plug it into controller J8 (pin 1, marked `+`, is battery +).
8. Slide the battery in from the back, flat on the case cover, between the feet of the two rails and under their
   shelves.
9. Slide the controller board into the rails on the case cover from the back, over the battery. Check the battery plug's
   polarity before you plug it into J7: pin 1 is battery +, and JST battery plugs are not all wired the same way. Plug
   the USB-C extender's cable into the nice!nano.
10. Connect the flat cables: key-well board to controller J3 (16-pin), thumb board to controller J5 (10-pin). Read
    [Which way round the flat cables go](#which-way-round-the-flat-cables-go) first: a cable the wrong way round sends
    power to the wrong pins.
11. Bolt the palm rest to the case with 2 M3 countersunk screws, nuts in the pockets from below. Screw on both covers
    with 4 M3 countersunk screws each.
12. Fit the keycaps. The outer column takes the 1.25u ones, each in its row, or the size of `outer_key_size`. The lower
    thumb row (the row nearest you) takes 1u caps, or the size of `thumb_key_size`.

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

To wire by hand instead of using flat cables, use the 2.54 mm headers next to the connectors. On the controller board
they are in line with them. Connect pin 1 to pin 1, pin 2 to pin 2, and so on.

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

The flat-cable connector's pins zigzag between two rows, in the same order: pin 1 at one end, then 2, 3, 4 along it,
every 1 mm.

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
3. All LEDs on each half light up at start: 34, or 37 with the inner column, and 5 fewer without the outer one. If they
   stop at one key, check that key's LED. The LEDs of a half switch off after 30 seconds idle. The right half counts
   only its own keys.
4. With displays: each half shows its status. Left: connection, battery, layer. Right: battery and link to the left
   half.
5. Your computer shows the battery level. The keyboard sends that of both halves, but many computers show only the left
   one. If you paired before updating the firmware, pair again.

## Usage

Each table shows one half from above; the first column of the left table and the last column of the right table are the
outer column.

### Layers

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
| lower row, inner  | Kp layer  | Mod layer               |

A layer gives the keys another set of functions:

| Layer | How to reach it                                                                            | Contents                        |
| ----- | ------------------------------------------------------------------------------------------ | ------------------------------- |
| Kp    | tap the top inner key or the lower inner thumb key of the left half; tap it again to leave | number pad on the right half    |
| Fn    | hold the bottom outer key of either half                                                   | F1 to F12 on the number row     |
| Mod   | hold the top inner key or the lower inner thumb key of the right half                      | Bluetooth, lighting, bootloader |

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

| Key                       | What it does                                                          |
| ------------------------- | --------------------------------------------------------------------- |
| 1, 2, 3, 4, 5             | choose Bluetooth computer 1 to 5                                      |
| GUI, = (left), - (right)  | forget the pairing of the current Bluetooth computer                  |
| Space, T, Right           | lighting on / off                                                     |
| Enter, G, Left            | next lighting effect                                                  |
| Up, Down                  | brightness down, up (capped at 35 % to save the battery)              |
| Q, W, E, R and A, S, D, F | effect speed, saturation, hue, brightness: up on the Q row, down on A |
| Y to P, H to ;, N to /    | a colour, as on the Glove80 (`firmware/config/colors.dtsi`)           |
| Tab (left), \ (right)     | bootloader: that half restarts, ready to [flash](#flash-the-firmware) |
| Esc (left), ' (right)     | restart that half                                                     |
| V                         | type the firmware version                                             |
| left Shift                | unlock ZMK Studio                                                     |

To pair another computer, choose a free number and pair with "Odyssey" on that computer.

### Keys of the inner column

The inner column is left out by default (`inner_column`), but the keymap still has keys there. The Mod and number pad
keys are also on the lower inner thumb keys, so you reach them without the column.

### Change the keymap

Edit `firmware/config/odyssey.keymap`: each layer is drawn like the keyboard, and the comment at the top explains the
bindings. Key names are in the [ZMK documentation](https://zmk.dev/docs/keymaps/list-of-keycodes). Then build the
firmware and flash the left half (the keymap runs there):

- On GitHub: fork this repository, edit the keymap and push. The "Odyssey firmware" workflow in GitHub Actions builds
  the five files. Download them from the run's page; they are named `odyssey_left`, `odyssey_right` and so on.
- On your computer, with Docker or Podman: run `make` in `firmware/`. The files go to `bin/firmware/`.

ZMK Studio (a keymap editor that works over USB) is built into the left half, so you can also change keys without
building: connect the left half over USB, open ZMK Studio and, when it asks, hold the Mod key and press left Shift.

## How the code is organised

`.venv/bin/python -m odyssey build all` makes everything in `bin/`, in this order:

| Step       | What it does                                                                             | Code                                  |
| ---------- | ---------------------------------------------------------------------------------------- | ------------------------------------- |
| `pcb`      | makes the circuit boards in KiCad, with their copper tracks                              | `pcb/well/`, `thumbs/`, `controller/` |
| `case`     | computes the case's shape around the boards in `pcb/`, checks it, writes files to print  | `case/generator/`, `case/checks/`     |
| `assembly` | writes the parts lists for JLCPCB; `pcb` does it too                                     | `pcb/assembly.py`, `pcb/lib/parts.py` |
| `firmware` | compiles the ZMK firmware in a container, for each controller                            | `firmware/`                           |
| `renders`  | makes the pictures at the top of this page, in Blender                                   | `tools/render/`                       |
| `rig`      | the [test rig](#try-a-layout-on-a-test-rig); only when you ask for it, not part of `all` | `tools/rig.py`                        |

You can also run one step, for example `.venv/bin/python -m odyssey build pcb`. The command is in `odyssey.py`. Logs and
half-finished files go to `out/`. `pcb`, `case` and `renders` also remake the 3D models in `bin/case/`.

`case` and `renders` need only the setup in [Set up the build](#set-up-the-build). `case` stops if the boards in `pcb/`
are for another key layout, or for another controller board than `pcb/controller/controller_layout.py` describes: run
`pcb` first. `pcb` takes about half an hour and replaces the finished boards in `pcb/`. It also needs KiCad 10
(`flatpak install flathub org.kicad.KiCad`), gcc, ImageMagick and zip; `assembly` needs only KiCad. `firmware` needs
make, and Docker or Podman. If something is missing, the build says so before it starts.

- `case/generator/generator.py` runs the numbered files in `case/generator/stages/` one after another, as if they were
  one long script.
- `case/source/` makes the key layout: where each key sits and how it tilts. The result is saved in
  `case/generator/data/`, and both the case and the boards are built around it. `tools/assets.py` runs it. You need it
  only to move keys.
- `components/` holds 3D models of switches, keycaps and other bought parts, for the pictures.
- `tools/rig.py` makes the test rig for `build rig`, from the case's switch holders (`case/source/holders/`).

The code calls keys by column and row. `c0r0` is in the outer column and the number row; `c6` is the inner column. The
thumb keys are `U2` and `U3` (upper row) and `T3`, `T2` and `N` (lower row), from the key well inwards.

## Licence

Odyssey is licensed under [CC BY-NC-SA 4.0](LICENSE):

- You may build it, change it and share it, but not for commercial use.
- You must credit Odyssey by asmodeus812, link to this repository and the license, and say what you changed.
- If you share a changed version, it must have the same license.

Some parts are by others and keep their own licences. The controller boards are based on a CC BY 4.0 design. See
[`pcb/controller/LICENSE`](pcb/controller/LICENSE). The 3D models in `pcb/lib/parts.3dshapes/` are from LCSC's library.
