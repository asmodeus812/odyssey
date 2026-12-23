# Changelog

## 1.3.1 - 2026-12-24

The new key places need new key-well boards and a new case. `outer_key_size = 1`, `pinky_stagger = 0` and
`curve_we = [46.0, 23.0, 14.1, 27.93]` keep the keys of 1.3.0.

### Added

- `outer_key_size` in `[layout]`: how wide the keycaps of the outer column are, 1.25u (the default) or 1u.

### Changed

- The outer column takes 1.25u keycaps, as on the Kinesis Advantage 2: five per half, one for each row. Its switches sit
  2.4 mm further out, in the middle of the wider caps, and the case and the palm rest are 4.75 mm wider on that side.
- The outer and Q columns sit 4 mm closer to you and 1.3 mm higher: `pinky_stagger` is 4, was 0. It now moves them
  without turning them; in 1.3.0 it slid them along the Q column's arc, which tilted them too. The number and Q-row keys
  of the W column move about 0.5 mm away from you, which the case between the W and Q columns needs.
- The Q-row keys of the W and E columns tilt 24 degrees, as those of R and T do: `curve_we` is 46, 24, 14.1, 27.93, was
  46, 23, 14.1, 27.93.
- The palm rest stays where it was. Its slope is laid from a fixed place, not from the case's pinky side, and runs on to
  the wider side: `palm_front_pinky_height` is its height where 1u caps and `pinky_stagger` 0 put the front corner.
  `palm_length` is measured from the lowest thumb key, was from the lowest key of all.
- The outer side's edge follows the keys of the outer column from the number row to the bottom row, so the tops of their
  switches show the same all along. It stood 2 mm higher beside the Z row and 5 mm higher beside the bottom key, fell
  steeply to the home row and had a ledge in front. Now it runs onto the palm rest in one wide turn.
- The lip in front of the bottom keys of the outer and Q columns runs straight along them, about 5 mm in front of their
  opening. It lay up to 3 mm further out, slanted toward the palm rest.
- The links between two columns of the key-well board (outer and Q, Q and W, R and T) join the two keys where they bend
  least, anywhere along the side of the key. Where another pair of keys than the usual one bends clearly less, the link
  joins those, and the keys are placed again with it, which takes up to twice as long. The default layout keeps the
  usual pairs.
- No via lies where a link between two columns of the key-well board bends, nor in a strip between two keys of a column
  that bends tighter than a radius of 16.7 mm.

### Fixed

- `build all` makes the boards before the case. The case takes the controller board's shape from its 3D model, which
  only `build pcb` makes, so a case built first was made for the controller board of the build before: that of 1.3.0
  holds it 1.2 mm too far back. `build case` alone stops if the model is not of the board that
  `pcb/controller/controller_layout.py` describes, and names the command that makes it.
- The slope of the back wall comes from the keys nearest to it, whichever they are. It was tied to two keys by name, so
  with other key places the wall, its round corner, the controller and the USB port moved.
- The step between the Q and W columns turned 3.26 degrees every 0.5 mm where its top drops under the back lip, more
  than the 3 the case allows. The drop now starts as gently as that needs.
- The least bend of a strip of board was sometimes that of a longer, bowed strip, two to three times too tight: a layout
  could be held back or refused for a bend that the board does not have. The keys of 1.3.0's settings move by less than
  0.001 mm.

## 1.3.0 - 2026-12-23

### Added

- `thumb_turn` turns the thumb keys, seen from above, about the back corner of `T3` beside the key well. The case's side
  beside the thumbs and the palm rest stays straight and runs as it does unturned, moved out as far as needed to keep at
  least `thumb_margin` where the thumbs come closest: the case and the palm rest get a little wider, and the palm rest
  moves forward or back with the thumbs' front. The thumb boards keep their shape.
- `build rig`: a test rig to try a layout with real switches and keycaps before you build it. The case's switch holders
  on printed arches, one per column, and two thumb pieces, on a stand that holds them where the case would. Both halves,
  ready to print, in `bin/rig/`. It takes `--config`, and makes the layout for those settings if it isn't the one in
  `case/generator/data/`. `tools/rig.py --keys` makes one for any key layout file.
- `board_bend` in `[case]`: how tightly the boards may bend between two keys. "tight", the default, allows a radius of
  9.5 mm, what a printed board has been bent to, and it works. "safe" keeps 16.7 mm, to be cautious; the default layout
  is refused with it, and the message says to set "tight". `inputs` and `build pcb` name the tightest strip in one line.

### Changed

- The default lower thumb keys are 1u, and the thumb cluster turns 3°.
- Default keymap: the Mod layer has forget pairing, bootloader and restart on the outer column's number, Q and A row
  keys of both halves, so a closed case can be flashed without the inner column. The bootloader keys left the inner
  column, and unlocking ZMK Studio moved from Esc to left Shift.
- `curve_ps`, `curve_we` and `curve_rt` replace `curl_c0_c1`, `curl_c2_c3`, `curl_c4` and `curl_c5`. Each sets the tilt
  of every row of its columns to the home row: `[number row, Q row, Z row, bottom row]`, in degrees. A number turns only
  its own row. By default the number and Q rows now turn in even steps from the home row, each column on one circle, so
  their keys sit closer to the fingertip and face it more: 25 degrees a step for both pinky columns (`[50, 25, ...]`),
  23 for W and E, 24 for R, T and the inner column. The number row's keys move 2 to 3.5 mm toward you and up to 2.8 mm
  up. Below the home row both pinky columns turn 16 degrees a step (`[..., 16, 32]`), were 14: the Z row's keys sit 0.35
  mm higher, the bottom row's 1.4 mm. The other columns keep the 1.2.0 angles there, but the E column's bottom-row key
  tilts 0.7 degrees less, like the W column's: in 1.2.0 they differed. The number row's range is 25 to 50. New boards
  are needed.
- The default `back_margin` is 12 mm, was 9: the steeper number row ends further forward, and 12 keeps the case's back
  where it was, with room for the controller.
- A column left out (`outer_column`, `inner_column`) no longer holds the other keys back, nor stops the layout. So the
  layout depends on them now: after changing one, run `inputs`, then `build pcb`.
- With `thumb_key_size = 1` the three lower thumb keys' switches, sockets and LEDs sit as on every other key, LED to the
  back. 1.25 and 1.5 keep theirs along the long keycap, as before.
- `U2` and `U3` sit as close behind the lower thumb keys as the case between their keycap openings and the thumb board
  allow. With `thumb_key_size = 1` they are 2.2 mm closer than before, with about the same gap between the keycaps as at
  1.25 and 1.5, which stay as they were.
- An upper thumb key that comes too close to the key well moves the thumb keys away from it, as a lower one does,
  instead of stopping the layout.
- The case's inner side keeps the outer wall and its clearance off the thumb board where it curves onto the thumbs' side
  too, and keeps its margin from the controller.
- The portrait display screen spreads its lines over the whole height, with the same space above, between and below
  them, instead of packing them at the top. The caps lock line takes its space only while caps lock is on.
- The slope from the innermost column's keys up to the shelf rounds over onto it in one even arch, the same all along
  the lip, with or without the inner column. It is also one width beside the innermost column, with or without the inner
  column: at most 13.1 mm from the openings' edge to the shelf, levelling off about 12.3 mm from the edge, and narrower
  where the display window comes close. It was about 16 mm without the inner column, and up to 16.3 mm beside the inner
  column's number key.
- The strips under the key-well plates that held the board 0.15 mm lower outside the home row are gone. Nothing in the
  case touches the board's pads: every key's board sits at its own height again, with the switch on it and the holder
  0.3 mm above it, as in 1.1.0.
- The underside of the key well follows what you see from above: its floor, the walls between the columns, its sides and
  the floor round the thumb keys are all 1.2 mm thick, measured square to them, or `skin_min` if that is more. They were
  up to 4.7 mm, with ledges, steps and thick blocks beside the columns and round the switch holders. The two sides of a
  switch holder without a clip are 1.2 mm thick, were 2. The left case is 26 cm³ (14 %) lighter. The outside of the case
  is unchanged.
- The inner column carries on from the T column: each of its keys stands to 5, T and G as those stand to 4, R and F,
  tilted by the same angle again and turned the same way. Before, it lay flatter than T and was turned against it, by 8
  degrees at its number key. Its rows are 0.6 mm apart, as in the other columns, its board bends to a radius of 18 mm at
  the tightest, and no other key moves for it. The case joins it to the T column as it joins T to R. The middles of its
  keys are 2.6 to 2.7 mm higher, and the case's edge and shelf beside them rise with them, by up to 5.6 mm at the back.
  New boards are needed for `inner_column = true`.
- `c6_counter_roll` is how far the inner column tilts back from there: default 0, from -2 to 15. It was 10 (8 to 20),
  measured from the old layout. Leave it out of your settings, or set it to 0.
- The controller board is smaller: 32 x 70.6 mm, was 45 x 86. Down the edge where the cables leave come the add-on
  connector, its pins, the key-well connector and its pins, in one line. The thumb connector and its pins are across the
  front. The power switch and the battery and case-switch sockets stay in front of the controller module. Pin numbers,
  signals and where pin 1 is on each connector and header are the same.
- The controller board's reset button is XUNPU TS-1002-04326 (LCSC C455089), with legs through the board, was XKB
  TS-1187A-B-A-B. It is at the back edge, beside the USB plug.
- The controller board has one hole for an M3 screw, in the back corner across from the reset button, with room for a
  head 6.9 mm wide on both faces. The hole near the add-on connector is gone.
- The controller board, its rails and the USB-C port moved. The board is square to the back wall now and as close to the
  inner side as the bottom cover's ledge allows, was turned 9 degrees from that. The USB-C port and the power switch are
  8.3 mm further toward the pinky side in the default case. `usb_port_offset` works as before.
- The rails on the case cover fit the smaller controller board. The battery is wider than the board now, so the rails
  stand 35.5 mm apart beside it and hold the board on shelves 1.75 mm thick that reach in over it. The rails are 4 mm
  thick, as before. `battery_slot` is the same. The battery goes in from the back and can be at most 34.5 mm wide,
  was 40. That is the widest a 503450 battery gets.
- The case generator takes the controller board's size and the places of its parts from
  `pcb/controller/controller_layout.py`, which the board is made from.
- The controller boards' tracks are drawn by the router of the other boards, in about 10 seconds each.
- The case's top around the lower thumb keys is one even slope: beside `T3`, in front of all three, round `N`'s front
  outer corner and beside `N`, from their lip to the palm rest, the case's side and the shelf. It leaves the lip level.
  It replaces the fall that was steepest near the lip, stood up as a bump at `T3`'s front corner and left a dent in
  front of `N` with the inner column. The crest of the palm rest comes down to the thumb keys from beside `T3` on, so
  the highest spot is there, no longer in front of `T3`.
- In front of the thumb keys their lip stands `rim_thumb` above their plates. The case behind them no longer lifts it
  there: it did so in a wave between `T3` and `T2`, the more the smaller `rim_thumb` was. The lip's corner outside `N`
  has the same height whatever `rim_thumb` is: at the default the lip comes down to it by 1.1 mm, a low lip climbs to
  it. From there it rises along `N` in one curve.
- `split_offset` is the distance from the thumb openings to the seam between case and palm rest, 8 mm by default. It was
  the least distance, 7 mm by default, and the seam moved forward where a cover screw beside it needed room. Now the
  seam is always exactly there. Below 5.8 mm with the default layout, 6.0 mm with the inner column, a cover screw has no
  room beside it: the build stops and says the least. The case gets the millimetre that the palm rest gives up: together
  they keep their size and shape.
- A case build needs up to 10 GB of memory, was 6, and `--low-memory` stops one at 12 GB, was 10.

### Fixed

- The flat-cable connectors are the through-hole ones again, HDGC 1.0-B-16P, 1.0-B-10P and 1.0-B-8P (LCSC C2915479,
  C2915475 and C2915473), as before 1.2.0. 1.2.0 had pads for the surface-mount 1.0-B-16PB, 1.0-B-10PB and 1.0-B-8PB
  (C2914032, C2914027 and C2914025): boards ordered from 1.2.0 need those. Their pins, places and cables are the same.
- README, ordering with assembly: order the key-well and thumb boards one board each, with JLCPCB's edge rails, instead
  of putting the thumb boards in a panel. "Panel by JLCPCB" only takes rectangular or round boards.
- `build case --out DIR` (and `pcb`, `renders`) bends the boards into the case with the controller board of DIR, not
  that of `bin/case/`: it failed when `bin/case/` had none, or used an older build's.
- The build stops where the flat board models don't belong to the key layout, and names the command that makes them.
  Without boards built for the layout, it took the ones in `bin/pcb/`, of another layout, and bent those into the case:
  the 3D model showed a board in the wrong place.
- The 3D model's thumb board arm, the strip past `U3`'s outer side down to `N`, bends in an S along the curve that bends
  it the least, as the key-well board's strips do. It was drawn flat with `U3` and broke off at `N`'s piece, up to 2.2
  mm from where the board runs. The edges along the sides of every strip, on both boards, bend with the strip too,
  instead of staying with the nearest key (up to 0.7 mm off on the key-well board). The boards are unchanged.
- The 3D model's boards are in one piece: they were torn in front of the W, E and R columns' bottom keys, at the clips'
  lips and beside the strips' ends, by up to 3 mm. What neither a key nor a clip holds flat now bends evenly between the
  parts that it hangs on, and the parts on the boards no longer bend with it. The boards are unchanged.
- The thumb board's arm, the strip past `U3`'s outer side down to `N`, is laid out and checked as the key-well board's
  strips and the thumb board's other strips are: as long on the flat board as bends it the least, and its bend along
  that curve, with its twist, against its own limit, still a radius of 30 mm. A rough estimate made it 0.03 mm too short
  and set `N` 0.01 to 0.02 mm to the side of it: at that length the default arm bends to a radius of 18 to 19 mm, where
  a rougher formula read 55 to 58 mm. Now it bends to 46.5 mm; `N`, `T2` and `T3` move 0.03 mm along the arm on the flat
  board, and up to 0.02 mm across. Every strip on the thumb board is checked at its length on the flat board.
- The rounded edges of the case's top end on the top without a line: their bend now grows from nothing there, as the
  crest's does, instead of starting all at once. It showed most where the round along the back of the upper thumb keys
  is narrow, beside B without the inner column. The rounds keep their width and depth; the tight ones (the outer edge,
  the key openings' edges) come out a little fuller.
- The pictures and 3D models show each switch turned as on its board, with its pins at the socket.
- `thumb_key_size = 1` builds: the case stopped where the thumb board came to exactly the clearance from its outer wall.
- The controller board keeps the front stop of its rails off the bottom cover's ledge too, not only their sides.
- The step between the Q and W columns no longer leaves a sliver where it comes out from under the lip behind the Q
  column's number-row key, which stopped some builds' checks (`thumb_turn = 3` with 1.25u thumb keys): the round on its
  top edge now grows in from nothing where the edge leaves the lip, instead of starting at full size at once.
- `thumb_turn` no longer changes the case's top behind the key well: the grids the top is solved and sampled on were
  laid from the case's outline, so turning the thumbs, which moves the outline's front and side, shifted them and
  changed the top everywhere by up to half a mm. They now sit on fixed positions. The top of every build moves by up to
  0.4 mm once, on the outer side and in front of the key well, as it is solved on the new grid.
- `tools/assets.py inputs` no longer stops after 10 minutes while it places the keys: a curled layout on a busy computer
  takes longer.
- The Q column's Z-row and bottom-row keys could stop short of `well_row_gap`, up to 0.8 mm, and leave W and 2 further
  back: they were placed while the board joined them to the W column's bottom-row key, which had yet to move. They now
  move once more after it. Layouts where this did not happen are the same as before.
- The strip of board between the Q column's Z-row key and the W column's bottom-row key had a fixed place, chosen for
  the 1.2.0 angles. Now it sits where it bends least, worked out from the keys: at the default layout it bends to 17 mm,
  was 10, and steeper Z and bottom rows are no longer refused for it.
- The build's check of the pads near a board's edge measures as KiCad's does, from the pad's real shape and with the
  board's own clearance of 0.3 mm. It used 0.2 mm and looked at five points of each pad.
- `inner_column = true` was refused by `inputs` and `build pcb` at the default layout: the column's board bent to 10.2
  and 13.0 mm.
- The corner between B, G and the inner column's home-row key has no creases or pits: one even surface runs between the
  slope beside B, the keys' plates and the wall in front of the inner column.
- The case's slope beside B, toward the thumb keys, no longer has a dent up to 0.09 mm deep about halfway down B's side,
  with or without the inner column.
- The bend of the bridges between columns is measured with the length that is really free at each end, up to the solder
  pads that hold it. It was taken as free for 1.6 mm into both keys' pieces, though a pad holds it at 1.33 mm at one end
  and at the very edge at the other. So a bridge could bend tighter than the build said. The columns are spaced by the
  same rule as before. A changed layout that bends a bridge tighter than 9.5 mm, which could pass before, is refused.
- The 3D models keep the case's full detail; walls no longer show stripes. They are no longer simplified to stay under
  50 MB, but keep every triangle of the case, the palm rest and the boards, and are Draco-compressed instead.
- The left key-well board routes at the default layout: the number-row line and ground no longer both squeeze into the
  narrow gap beside the Q column's Z-row diode. The router worked out the connections that overlapped each other at the
  same time, so they kept leaving that gap together and coming back together; now they take turns, and both key-well
  boards settle without leftover overlaps to fix.
- On the key-well boards the capacitor beside every key's LED sits 0.4 mm closer to the LED, so its pads keep the
  boards' 0.3 mm from the edge at the notches beside the bridges between columns. On the left board the notch behind the
  W column's bottom key, beside its bridge to Z, touched a capacitor pad.
- The key-well boards no longer have notches that do little or nothing beside the bridges between columns: 9 of the 11
  are gone. A notch is cut only where it lets more of the bridge bend, which is where it cuts the bridge off from a
  solder pad beside it. That leaves one on each board, at the bridge between the outer column and the Q column. The
  notch right beside a capacitor, behind the W column's bottom key on the left board, is one of those gone: by estimate,
  it bent the board under the capacitor up to three times as much. The keys, the parts and the bridges stay in place.
- The room inside the case's top over the boards is measured from the boards' exact heights. It was measured from random
  points on them, drawn anew whenever anything changed: raising one key's board 0.15 mm moved hidden inside faces all
  over the case by up to 0.3 mm, and two builds of the same layout differed as much. The outside is unchanged.
- The case keeps `board_clearance` beside and below every edge of the boards and their sockets, as it does over them.
  Beside an edge, the inside of the case followed the grid of the top (`surface_resolution`), so the default 0.2 mm gap
  came out anywhere from 0.07 to 0.3 mm: 0.07 to 0.13 mm at the tab on the side of the pads of the Q column's number and
  Q keys, which carries a socket pad, and 0.09 to 0.17 mm at the tabs of the R column on the right half. The case
  touched the right board at the back corner of the W column's number key. Now every edge keeps at least 0.2 mm; the
  case's top and everything away from the boards are unchanged.
- The case takes the boards' place from one description, the one that the 3D model bends them along, for the room it
  leaves around them and for its checks. Before, a board counted as flat with the nearest key wherever it wasn't held,
  and only some of the strips between two keys had their curve. The plate in front of the W, E and R columns' bottom
  keys, which joins them to the connectors, touched the case on both halves, by up to 0.07 mm. The bridge from the W
  column's bottom key to Z rises by the edge of Z's switch holder, and touched it on the left half. The bridges between
  columns now bend along the curve that their real free length gives them, up to 0.23 mm from the one taken before. Now
  the case and the switch holders keep `board_clearance` to the boards all along. The boards and the outside of the case
  are unchanged.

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

### Known

- The wall between the Q and W columns bends slightly, by about 6 degrees, behind the number row, where its top starts
  to drop under the back lip. A flat wall would take room from the cap of the W column's number key.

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
- Strips under the key-well plates hold the board, 0.15 mm lower outside the home row, so that it no longer pushes the
  switches up.
- The pictures and 3D models show the real keycaps of `well_keycap_profile`.
- `build pcb` makes the boards at the same time, and routes the key-well boards several connections at a time on the
  computer's cores: it takes about half an hour, not two hours. Every computer still makes the same boards.
- The key-well and thumb boards share one router. The thumb boards now keep track crossings off the parts that bend, as
  the key-well boards do, and both merge vias of one net that end up too close together.

### Fixed

- The 3D model of the bent boards bends the strips between the keys along their curve, as the bend checks measure it,
  and twists them: they no longer look torn in two between the keys.
- In the pictures, the two upper thumb keys have number-row caps.
- The edge behind the upper thumb keys is one arch, and the top behind it no longer waves.
- The joint to the inner column bends and twists less, and has no vias.
- The walls of the switch holes have no thin films, and a pressed keycap doesn't touch the floor between the keys.
- The switch holders keep clear of the way the upper thumb board goes in.
- The step behind the number row hangs from the edge of the key opening, so it leaves no wall beside the 2 key.
- Beside the thumb keys the top falls all the way to the outline around the outer corner, with no second lip.
- The key-well boards come out the same on a slow computer.
- No track end hangs loose where it meets the middle of another track of its net: KiCad sees them joined.
- The strips of board between the keys have the length that bends them the least. The switches hold each key's piece of
  board flat, so a strip a little too long bows, and the boards had strips up to 0.07 mm too long, bent about twice as
  tightly as the checks said.
- A step between two key columns that only just fits no longer comes out a different shape, or is refused, by rounding:
  the case build and the key layout now agree on it.
- After the keys move, the build checks the steps between the columns against the new boards, trimmed where a step needs
  it, not the old ones: `build pcb` no longer stops before it has made them.
- The board bend checks measure how a strip held flat at both ends really bends, with its twist, on both boards. The key
  layout keeps every strip within the limit, and stops with what to change if the settings would bend one more.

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
- The walls of the hollow under the top are smooth, without stair-step teeth.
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
