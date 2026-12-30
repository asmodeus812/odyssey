# Changelog

## 1.5.0 - 2026-12-30

The key well is set column by column. The keys move: you need new key-well boards and a new case.

### Changed

- A new section `[well]` sets the key well: `tent` for the whole well, and each column's `curve`, `tilt`, `roll`,
  `splay`, `offset`, `height`, `row_gap` and `column_gap`. `roll` is how a column leans against the others; `tent` tilts
  them all alike. Each value says where the column is. The defaults are the key well of the Advantage 360, measured. One
  thing differs: the inner column is flat, its keycaps 1 mm from the T column's, as the switch holders below them need.
- The key-well board replaces the old front loops, floating connector strip, and `Q`–`W` bridge with a solid flat root
  carrier below the W and E columns (holding stacked `J1` and `J2` connectors), a flexing R-column landing tab, and a
  direct straight bridge off the `` ` `` key aligned with the root and held high by front clips.
- The key-well board is measured from the parts that hold it flat, at the length each neck and bridge really gets, and
  the arm to the inner column is checked too.
- `inputs` checks the whole key-well board, as `build pcb` does: also the board in front of the bottom row, and parts of
  the board that would come too close.
- The thumb keys and the palm rest stay where 1.4.2 has them. The `[well]` settings don't move them, unless a column
  comes so close to the thumb keys that they must move away.
- The gaps are always between the real keycaps of `well_keycap_profile`, from its least gap up.
- Without the inner column, the display shelf balances between the thumbs and the T column, and the slope between the B
  key and the upper thumb keys adapts cleanly when B sits high above them, checking real clearance over B's board.
- The outer pinky lip follows the outer column's edge as it leans, and the front crest bridges the outer and Q columns
  along one smooth line.
- Tall or protruding bottom-row keys can slightly extend the front of the palm rest to keep a rounded crest, ease tall
  front lips down toward the palm while keeping switch plates covered, and keep the rim and arch behind the upper thumb
  keys smooth.

### Removed

- `[hand]` (`tightness` and the finger sizes) and `build fit`.
- In `[layout]`: `roll_c4`, `roll_c5`, `c6_counter_roll`, `pinky_stagger`, `pinky_number_row_back`, `well_row_gap` and
  `well_column_gap`. Delete them from your `odyssey.toml`.
- The case between the pinky columns' number row and Q row, which only `pinky_number_row_back` made.

## 1.4.2 - 2026-12-25

Nothing to print or order again: with the settings in `odyssey.toml` the keys stay where 1.4.1 puts them.

### Changed

- `well_row_gap` and `well_column_gap` work the same way. Each is the gap the rows or columns move to, or as close to it
  as they get; the build then says how close. It used to stop when a row could not get its gap. Left out or 0, the
  spacing stays as measured, for both. The keycap profile sets only the least each can be.
- Columns no longer move further apart than `well_column_gap` to give a row its gap.

## 1.4.1 - 2026-12-25

Don't print the case of 1.4.0 and don't order its key-well boards: you need the new ones. The palm rest, the thumb and
controller boards and the firmware are those of 1.4.0.

### Fixed

- The key-well board bends gently between the bottom keys and its connectors, as in 1.3.2. In 1.4.0 it bent too tightly
  in front of the R column.
- The two clips that hold the connectors are shorter and stronger.

## 1.4.0 - 2026-12-24

The keys moved: you need new key-well boards, a new case and a new palm rest. The thumb and controller boards and the
firmware are those of 1.3.2. The settings `curve_ps`, `curve_we` and `curve_rt` are gone: delete them from your
`odyssey.toml`.

### Added

- `[hand]`: the size of your fingers and a `tightness`. The curve of every column comes from them. The defaults are the
  maker's hand: measure your own, as the README says.
- `build fit`: a Blender scene of your hand on the keys, `bin/fit/fit.blend`, in 18 positions with the room that each
  finger has.

### Changed

- `pinky_stagger` is 5 by default, was 4, and goes up to 10. The height of the two pinky columns now follows from the
  board, so that it bends less.
- Two columns move further apart than `well_column_gap` where a row could not get its `well_row_gap` otherwise.
- For wiring by hand, the key-well board's 2x8 header must be an angled one: a straight one with its plug no longer fits
  over the bottom cover.

### Removed

- `curve_ps`, `curve_we` and `curve_rt` in `[layout]`.

## 1.3.2 - 2026-12-24

The boards, the palm rest and the firmware are those of 1.3.1. A case printed from 1.3.1 needs no replacement.

### Fixed

- The key well's floor is smooth beside the 1.25u keycaps of the outer column.

## 1.3.1 - 2026-12-24

The keys moved: you need new key-well boards and a new case. To keep the keys of 1.3.0, set `outer_key_size = 1`,
`pinky_stagger = 0` and `curve_we = [46.0, 23.0, 14.1, 27.93]`.

### Added

- `outer_key_size` in `[layout]`: how wide the keycaps of the outer column are, 1.25u (the default) or 1u.

### Changed

- The outer column takes 1.25u keycaps, as on the Kinesis Advantage 2: five per half, one for each row. The case and the
  palm rest are 4.75 mm wider on that side.
- `pinky_stagger` is 4 by default, was 0: the outer and Q columns sit 4 mm closer to you and 1.3 mm higher. It now moves
  them without tilting them.
- The Q-row keys of the W and E columns tilt 24 degrees, were 23 (`curve_we`).
- `palm_front_pinky_height` is the height that the palm's front corner has with 1u caps and `pinky_stagger` 0. A wider
  case runs the same slope on to its own corner.
- `palm_length` is measured from the lowest thumb key, was from the lowest key of all.
- The case's edge beside the outer column follows its keys from the number row to the bottom row, and runs onto the palm
  rest in one wide turn. The lip in front of the bottom keys of the outer and Q columns runs straight along them.
- The links between the columns of the key-well board join the keys where the board bends least. If your layout needs
  other links than the default one, placing its keys takes up to twice as long.

### Fixed

- `build all` makes the boards before the case, so that the case fits the controller board of the same build. The case
  of 1.3.0 holds that board 1.2 mm too far back. `build case` alone stops if the controller board's 3D model is out of
  date, and names the command that makes it.
- The slope of the back wall comes from the keys nearest to it. With some layouts the wall, the controller and the USB
  port were out of place.
- Layouts are no longer refused for a bend that the board does not have.

## 1.3.0 - 2026-12-23

The keys and the controller board changed: you need new boards and a new case.

### Added

- `thumb_turn` turns the thumb keys, seen from above, about the back corner of `T3` beside the key well. The case and
  the palm rest get a little wider to make room.
- `build rig`: a test rig to try a layout with real switches and keycaps before you build it. The case's switch holders
  on printed arches, one per column, and two thumb pieces, on a stand that holds them where the case would. Both halves,
  ready to print, are in `bin/rig/`. `--config` makes it for other settings, `tools/rig.py --keys` for any key layout
  file.
- `board_bend` in `[case]`: how tightly the boards may bend between two keys. "tight", the default, allows a radius of
  9.5 mm, which a printed board takes. "safe" allows 16.7 mm; the default layout needs "tight".

### Changed

- The default lower thumb keys are 1u, and the thumb cluster turns 3°.
- Default keymap: the Mod layer has forget pairing, bootloader and restart on the outer column's number, Q and A row
  keys of both halves, so a closed case can be flashed without the inner column. The bootloader keys left the inner
  column, and unlocking ZMK Studio moved from Esc to left Shift.
- `curve_ps`, `curve_we` and `curve_rt` replace `curl_c0_c1`, `curl_c2_c3`, `curl_c4` and `curl_c5`. Each sets the tilt
  of every row of its columns to the home row: `[number row, Q row, Z row, bottom row]`, in degrees. A number turns only
  its own row.
- New default key angles: the number and Q rows turn in even steps from the home row, so their keys sit closer to the
  fingertip and face it more. The number row's keys move 2 to 3.5 mm toward you and up to 2.8 mm up. The Z and bottom
  rows of both pinky columns are steeper and sit a little higher.
- The default `back_margin` is 12 mm, was 9. It keeps the case's back where it was, with room for the controller.
- A column left out (`outer_column`, `inner_column`) no longer holds the other keys back. So the layout depends on them
  now: after changing one, run `inputs`, then `build pcb`.
- With `thumb_key_size = 1` the lower thumb keys' switches, sockets and LEDs sit as on every other key, LED to the back,
  and `U2` and `U3` sit 2.2 mm closer behind them. 1.25 and 1.5 stay as they were.
- An upper thumb key that comes too close to the key well moves the thumb keys away from it, instead of stopping the
  layout.
- The portrait display screen spreads its lines evenly over the whole height. The caps lock line takes its space only
  while caps lock is on.
- The slope from the innermost column's keys up to the shelf is one even arch, with or without the inner column.
- The strips under the key-well plates are gone. Nothing in the case touches the board's pads.
- The floor and walls of the key well are 1.2 mm thick all over, or `skin_min` if that is more, without the thick blocks
  underneath. The left case is 26 cm³ (14 %) lighter.
- The inner column carries on from the T column: each of its keys stands to 5, T and G as those stand to 4, R and F.
  Before, it lay flatter than T and was turned against it. The case beside it is higher, by up to 5.6 mm at the back.
- `c6_counter_roll` is how far the inner column tilts back from there: default 0, from -2 to 15. It was 10 (8 to 20),
  measured from the old layout. Leave it out of your settings, or set it to 0.
- The controller board is smaller: 32 x 70.6 mm, was 45 x 86. The connectors and headers have new places, but the same
  pin numbers and signals. It has one hole for an M3 screw, in the back corner across from the reset button.
- The controller board's reset button is XUNPU TS-1002-04326 (LCSC C455089), with legs through the board, was XKB
  TS-1187A-B-A-B. It is at the back edge, beside the USB plug.
- The controller board sits square to the back wall. The USB-C port and the power switch are 8.3 mm further toward the
  pinky side in the default case. `usb_port_offset` works as before.
- The rails on the case cover fit the smaller controller board. The battery goes in from the back and can be at most
  34.5 mm wide, was 40. That is the widest a 503450 battery gets.
- The case's top falls from the lip around the lower thumb keys to the palm rest in one even slope. The highest spot of
  the palm rest is beside `T3`, no longer in front of it.
- The lip in front of the thumb keys stands `rim_thumb` above their plates all along. Its corner outside `N` has the
  same height whatever `rim_thumb` is.
- `split_offset` is the exact distance from the thumb openings to the seam between case and palm rest, 8 mm by default.
  It was the least distance, 7 mm by default. If a cover screw has no room beside the seam, the build stops and says the
  least: 5.8 mm with the default layout, 6.0 mm with the inner column.
- A case build needs up to 10 GB of memory, was 6, and `--low-memory` stops one at 12 GB, was 10.

### Fixed

- The flat-cable connectors are the through-hole ones again, HDGC 1.0-B-16P, 1.0-B-10P and 1.0-B-8P (LCSC C2915479,
  C2915475 and C2915473), as before 1.2.0. 1.2.0 had pads for the surface-mount 1.0-B-16PB, 1.0-B-10PB and 1.0-B-8PB
  (C2914032, C2914027 and C2914025): boards ordered from 1.2.0 need those. Their pins and cables are the same.
- README, ordering with assembly: order the key-well and thumb boards one board each, with JLCPCB's edge rails, instead
  of putting the thumb boards in a panel. "Panel by JLCPCB" only takes rectangular or round boards.
- The case keeps `board_clearance` beside and below the boards and their sockets, as it does over them. It touched the
  boards in a few places.
- The thumb board's strip from `U3` down to `N` has the length that bends it least. It was too short, and bent much more
  tightly.
- `inputs` and `build pcb` measure the bend of the bridges between columns with the length that is really free. A
  changed layout that bends one tighter than 9.5 mm, which could pass before, is refused.
- `inputs` and `build pcb` no longer refuse `inner_column = true` at the default layout, nor steeper Z and bottom rows
  of the Q column. The case builds with `thumb_key_size = 1`.
- The Q column's Z-row and bottom-row keys keep `well_row_gap`. They could stop up to 0.8 mm short of it.
- `tools/assets.py inputs` no longer stops after 10 minutes while it places the keys: a curled layout on a busy computer
  takes longer.
- `build case --out DIR` (and `pcb`, `renders`) uses the controller board of DIR for the 3D models, not that of
  `bin/case/`.
- The build stops where the flat board models don't belong to the key layout, and names the command that makes them. The
  3D model could show a board in the wrong place.
- The rounded edges of the case run into the top without a visible line, and the corner between B, G and the inner
  column has no creases or pits.
- The pictures and 3D models show the boards in one piece, bent as they really bend, and each switch turned as on its
  board.
- The 3D models keep the case's full detail; walls no longer show stripes. They are Draco-compressed now, which a viewer
  must support.

### Settings

| Setting                                          | Default             | Range                                | Note                                    |
| ------------------------------------------------ | ------------------- | ------------------------------------ | --------------------------------------- |
| `board_bend`                                     | "tight"             | "safe" or "tight"                    | Added, in `[case]`                      |
| `thumb_turn`                                     | 3                   | -8 to 15                             | Added                                   |
| `thumb_key_size`                                 | 1.25 → 1            | 1, 1.25 or 1.5                       |                                         |
| `curve_ps`                                       | 50, 25, 16, 32      | 25 to 50, 5 to 30, 0 to 25, 10 to 40 | Added, replaces `curl_c0_c1`            |
| `curve_we`                                       | 46, 23, 14.1, 27.93 | as `curve_ps`                        | Added, replaces `curl_c2_c3`            |
| `curve_rt`                                       | 48, 24, 14.1, 28.58 | as `curve_ps`                        | Added, replaces `curl_c4` and `curl_c5` |
| `back_margin`                                    | 9 → 12              | 7 to 30                              |                                         |
| `split_offset`                                   | 7 → 8               | 0 to 20                              | The exact place of the seam now         |
| `c6_counter_roll`                                | 10 → 0              | -2 to 15, was 8 to 20                | From the new inner column               |
| `curl_c0_c1`, `curl_c2_c3`, `curl_c4`, `curl_c5` | 12.5, 5, 7.5, 12.5  |                                      | Removed                                 |

## 1.2.0 - 2026-12-21

### Added

- `inner_column` and `outer_column`: build the case and the key-well boards with or without the 3 keys beside 5, T and
  G, and the keys outside the Q column. The wiring, the connectors and the firmware stay the same.
- DSA keycaps for the key well (`well_keycap_profile = "dsa"`). The profile sets the default and the least
  `well_column_gap`.
- The boards use parts that JLCPCB can solder, and `build assembly` writes the parts and placement lists to order them
  with.
- The display glass sits under a lip, so no light from inside the case shows around it.
- `build firmware` makes the files for both controllers, the nice!nano and the Puchi-BLE. `controllers` in `[output]`
  picks one.

### Changed

- The inner column is left out by default: 34 keys per half. Set `inner_column = true` for the old layout, and run
  `build pcb`. The default keymap still has the bootloader keys there: without the column, move them before you close
  the case.
- In the default keymap the lower inner thumb keys are the number pad key (left) and the Mod key (right), in place of
  Home and Page Up, so both work without the inner column. They stay in the inner column too.
- New default key angles: steeper curls, and a flat row of lower thumb keys (`thumb_curve` is 0).
- New boards: those of 1.1.0 don't fit this case, nor do the new ones fit the old case.
- Strips under the key-well plates hold the board, so that it no longer pushes the switches up.
- The pictures and 3D models show the real keycaps of `well_keycap_profile`.
- `build pcb` takes about half an hour, not two hours. Every computer still makes the same boards.
- The thumb boards keep track crossings off the parts that bend, as the key-well boards do.

### Fixed

- In the 3D model the boards no longer look torn in two between the keys.
- In the pictures, the two upper thumb keys have number-row caps.
- The edge behind the upper thumb keys is one arch, and the top behind it no longer waves.
- The joint to the inner column bends and twists less, and has no vias.
- The walls of the switch holes have no thin films, and a pressed keycap doesn't touch the floor between the keys.
- The switch holders keep clear of the way the upper thumb board goes in.
- The step behind the number row hangs from the edge of the key opening, so it leaves no wall beside the 2 key.
- Beside the thumb keys the top falls all the way to the outline around the outer corner, with no second lip.
- The key-well boards come out the same on a slow computer.
- The strips of board between the keys have the length that bends them the least. Some were too long, and bent about
  twice as tightly as the checks said.
- After the keys move, `build pcb` no longer stops before it has made the new boards.
- The key layout keeps every strip of both boards within the bend limit, and stops with what to change if the settings
  would bend one more.

### Settings

| Setting               | Default                      | Range                          | Note                                                  |
| --------------------- | ---------------------------- | ------------------------------ | ----------------------------------------------------- |
| `inner_column`        | false                        | true or false                  | Added. 1.1.0 had the column                           |
| `outer_column`        | true                         | true or false                  | Added                                                 |
| `controllers`         | `["nice_nano", "puchi_ble"]` | either or both                 | Added, in `[output]`                                  |
| `well_keycap_profile` | `"oem"`                      | `"oem"`, `"cherry"` or `"dsa"` | `"dsa"` added                                         |
| `well_column_gap`     | 0.6                          | 0, or 0.3 to 2.2               | From the profile: 0.6 for OEM and Cherry, 0.9 for DSA |
| `curl_c0_c1`          | 10 → 12.5                    | 5 to 20                        |                                                       |
| `curl_c2_c3`          | 0 → 5                        | 0 to 10                        |                                                       |
| `curl_c4`             | 5 → 7.5                      | 0 to 14                        |                                                       |
| `curl_c5`             | 10 → 12.5                    | 0 to 14                        |                                                       |
| `thumb_curve`         | 5 → 0                        | 0 to 8                         |                                                       |

## 1.1.0 - 2026-12-20

### Added

- Puchi-BLE controller support, with the same keymap and config as the nice!nano: `make CONTROLLER=puchi_ble` builds
  `odyssey-puchi-*.uf2`.
- The Mod layer has the Glove80's full lighting controls and colour presets.
- `well_keycap_profile`: the key well is spaced for real OEM or Cherry keycaps.
- `well_row_gap` and `well_column_gap`: the gap between key-well keycaps.
- The steps between columns have their own faces, and the lips follow the real keycaps.
- When `upper_thumb_height`, `thumb_key_size`, the steps between columns or the pin-header room can't be built, the
  build stops and says what to change.

### Changed

- The key-well keys sit closer together by default, so each half is narrower and shorter.
- The thumb keycaps sit closer together by default. `thumb_spacing` sets the gap between the keycaps, not the holders.
- Higher front and thumb edges by default. `rim_side` takes in `side_lift`.
- Less room between the boards and the top by default.
- `pinky_number_row_back` stops before the step beside the W column cuts into the board. At the default key gaps that
  leaves little room, and none without a `pinky_stagger`.
- In front of the thumb keys, the case falls to the palm rest in one curve from a round crest.
- The boards are routed from scratch: each diode's anode sits at its switch, and the LED ground pin is marked.
- The LED capacitors are 1206 (LCSC C24497), easier to solder by hand.
- Controller board: the thumb connector is at the board edge and the battery socket is clear of it. The case's USB-C
  passage lines up with the middle of the controller's socket.
- A case build needs less memory, and the finest `surface_resolution` is coarser so that it fits.

### Removed

- `side_lift`: set `rim_side` instead.

### Fixed

- The LEDs come back on after idle: the idle auto-off no longer saves "off" as your choice.
- No thin fins on the key-well floor.
- The boards fit at the ends of the ranges of `key_clearance`, `thumb_key_size`, `upper_thumb_height`, `cover_thickness`
  and `pinky_margin`, at a large `corner_radius`, and at a large `pinky_stagger` with `pinky_number_row_back`.
- `rim_back` goes down to the least the layout allows.
- Board notes and pin marks stay clear of board edges and slots.

### Settings

| Setting                 | Default   | Range                    | Note                                                                                  |
| ----------------------- | --------- | ------------------------ | ------------------------------------------------------------------------------------- |
| `well_keycap_profile`   | `"oem"`   | `"oem"` or `"cherry"`    | Added                                                                                 |
| `well_row_gap`          | 0.6       | 0, or 0.3 to 1.2         | Added                                                                                 |
| `well_column_gap`       | 0.6       | 0, or 0.3 to 2.2         | Added                                                                                 |
| `side_lift`             | 2.0       | 0 to 6                   | Removed: `rim_side` takes it in                                                       |
| `rim_side`              | 4.5 → 6.5 | 0 to 8 → 0 to 10.5       | Includes the old `side_lift`                                                          |
| `rim_front`             | 3.0 → 5.0 | 0 to 3.5 → 0 to 6.5      | Above 3.0, the front rises from the pinky corner to the thumbs                        |
| `rim_thumb`             | 2.5 → 4.5 | 0 to 8 → 0 to 6          |                                                                                       |
| `board_clearance`       | 0.5 → 0.2 | 0 to 1                   |                                                                                       |
| `thumb_spacing`         | 1.0 → 0.3 | 1 to 4 → 0.3 to 4        | Gap between the keycaps, not the holders                                              |
| `surface_resolution`    | 0.3       | 0.1 to 0.5 → 0.15 to 0.5 |                                                                                       |
| `key_clearance`         | 1.0       | 0.5 to 1.1               | The thumb keys move with it                                                           |
| `pinky_number_row_back` | 0         | 0 to 21.88               | At the default key gaps, at most 0, 2.9, 3.4 and 4.4 at `pinky_stagger` 0, 2, 4 and 6 |

## 1.0.0 - 2026-12-14

Changes since the original layout

### Added

- `pinky_number_row_back`: moves the number-row keys of the outer pinky and Q columns back, for the ring finger. The
  case between them and the Q row becomes a bridge.
- `usb_port_offset`: where the USB-C port sits on the back wall, measured from the controller's socket.

### Changed

- Every `[case]` setting's range is the span that builds. A combination that can't be built stops before the build, with
  a message that names the setting to change.
- A thicker cover lifts the keys and the palm rest, so the parts under the keys stay clear of it. After changing
  `cover_thickness`, run `tools/assets.py inputs`.
- `palm_apex_height`, `switch_offset` and `display_wall_margin` are measured from new points.
- At a large `corner_radius`, the back pinky corner gets smaller to keep case beside the pinky keys.

### Removed

- `usb_port_x`: set `usb_port_offset` instead.
- `insert_hole` and `insert_hole_depth`: the holes follow `insert_diameter` and `insert_length`.
- The gerbers of the boards ordered earlier, in `bin/pcb/ordered/`.

### Settings

| Setting                      | Default                     | Range                            | Note                                                             |
| ---------------------------- | --------------------------- | -------------------------------- | ---------------------------------------------------------------- |
| `pinky_number_row_back`      | 0                           | 0 to 21.88                       | Added                                                            |
| `usb_port_offset`            | 20.0                        | 16 to 30                         | Added, replaces `usb_port_x`                                     |
| `usb_port_x`                 | from the controller's place | -200 to 200                      | Removed                                                          |
| `insert_hole`                | `insert_diameter` - 0.15    | 0.5 to 20                        | Removed                                                          |
| `insert_hole_depth`          | `insert_length` + 1.0       | 0.5 to 40                        | Removed                                                          |
| `palm_apex_height`           | 45.3 → 1.4                  | 1 to 150 → 0 to 3.9              | Measured from the edge of the thumb opening                      |
| `switch_offset`              | 31.9 → 4.3                  | -200 to 200 → 0.8 to 30          | Gap from the USB-C port's plate, not distance from the port      |
| `display_wall_margin`        | 10.1 → 12.6                 | 0 to 100 → 6 to 14               | From the outer face of the inner side wall, not its rounded edge |
| Every other `[case]` setting |                             | Narrowed to the span that builds | See the README                                                   |

## 0.0.1 - 2026-12-09

The first published layout (40a96f8).

### Added

- A wireless split keyboard with 37 keys per half: 32 in a curved key well, with staggered, curled and tilted columns,
  and 5 in a thumb cluster.
- MX-style switches in hot-swap sockets, with an RGB LED per key.
- Three boards per half: the key-well and thumb boards (flexible, bent to the key well) and the controller board, joined
  by flat cables.
- ZMK firmware on a nice!nano, with a battery, a power switch and a USB-C port in the back wall (CoolGear panel
  extender).
- A window for an optional 0.91" OLED display, or a logo plate instead.
- A resin-printed case with a palm rest and screwed-on bottom covers.
- `odyssey.toml`: `[case]` settings shape the case, and `[layout]` settings move the keys, which needs new boards.

### Settings

| Setting              | Default |
| -------------------- | ------- |
| `curl_c0_c1`         | 10      |
| `curl_c2_c3`         | 0       |
| `curl_c4`            | 5       |
| `curl_c5`            | 10      |
| `roll_c4`            | 5       |
| `roll_c5`            | 10      |
| `c6_counter_roll`    | 10      |
| `pinky_stagger`      | 0       |
| `thumb_key_size`     | 1.25    |
| `thumb_spacing`      | 1.0     |
| `thumb_curve`        | 5       |
| `upper_thumb_tilt`   | 4       |
| `upper_thumb_height` | 3       |
| `thumb_distance`     | 0       |
| `key_clearance`      | 1.0     |
| `rim_side`           | 4.5     |
| `side_lift`          | 2.0     |
| `rim_front`          | 3.0     |
| `rim_back`           | 5.0     |
| `rim_thumb`          | 2.5     |
| `board_clearance`    | 0.5     |
| `palm_length`        | 85      |
| `cover_thickness`    | 3.0     |
