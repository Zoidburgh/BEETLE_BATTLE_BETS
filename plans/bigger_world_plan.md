# Bigger world: wider, taller, and cameras that fit (plan, 2027-01-01)

User: "lets get bigger world plan. if we can increase vertical space that is good too, we also need to adapt camera to bigger/smaller
boards, and 3rd person needs to scale with height". Status: steps 1 and 2 DONE 2027-01-01 (`camera_rules.py`), (user: "everything seems fine"), step 3 dropped, steps 4 and 5 DONE (192 wide), next = step 6 (taller).

## What it is today (looked up in the code)

| | today | why |
|---|---|---|
| World, sideways | 128 x 128, a board can reach 62 from the middle | the grid; drawing stops at cell 2 and 126 |
| Ground height | -2 to +24 | `TERRAIN_MIN_H`, `TERRAIN_MAX_H`, and only rows 30 to 60 are cleaned at an arena switch. NOT the grid |
| Free height | the grid goes up to +94, drawing stops at +66 | 128 rows, the floor is row 33 |
| Below the floor | 33 rows, a fall is over at -25 | enough |
| 3rd person camera | always 46 above the FLAT floor, 60 behind | it never looks at how high the beetle is |
| Fixed camera | never looks at the board's size | shows boards up to 56 toward the camera (distance 5), 74 at distance 8 |
| Moving camera | takes every board for a circle of 32 (only BALL BOWL has its own number), follows beetles 1 and 2 only | `ARENA_RADIUS` |

3rd person, where your beetle is on the screen (distance 5; 0 % = middle, 100 % = top edge):
flat floor -27 %, +10 = 0 %, +16 (funnel rim) = 19 %, +24 (king of the hill) = 47 %, +37 = gone off the top.
On the hill the camera is only 22 above you instead of 46: you look at it from the side instead of from above.

**So height is mostly there already.** Mountains twice as high (+48) need no bigger grid. What stops them today is the camera,
the cleaning of rows, and drawing that ends at +66.

## Goal

1. Cameras that fit any board, small or big, flat or high. No number per arena.
2. World 192 wide: boards can reach 94 instead of 62 (2.3 x the area).
3. Ground up to +48.
4. Boards of today: same size, same feel, same fights.

## Order

Cameras FIRST: they help the boards of today at once (hill, funnel, star), and no big board can be judged without them.

### Step 1: 3rd person follows the height (DONE 2027-01-01, user to play it)
Checked: flat boards exactly the same camera in 1530 of 1530 pictures; on the slopes the beetle stays between -42 % and -2 % of the screen (was -39 to +44; +20 only while
falling into the funnel), no bigger jerks than before. `_third_person_view`; tune in `camera_rules.py`: AIR_ROOM, SEE_OVER.
- The camera's height = the GROUND under your beetle (made smooth) + 46, same distance, same angle. So it looks the same on a hill as on the flat.
- Ground, not the beetle itself: small hops and bumps must not shake the picture. In the air it goes along slowly, only as
  far as needed to keep you on the screen (thrown high). Falling off the board: it stays up, as today.
- Camera inside a hill: it stays a few voxels above the ground where IT is, and if ground is between it and you, it goes up until it
  sees you (the ground under that line is looked up, ~12 spots, next to no cost).
- Respawn: the same rule for the spot you come back at.
- Flat boards: exactly today's picture (check: camera position the same to the last digit).
- Distance stays the user's own setting, it does NOT grow with the board: your beetle keeps its size on the screen.

### Step 2: fixed camera fits the board (DONE 2027-01-01)
As built it never comes CLOSER than the distance setting, only goes back when a board does not fit: today BALL BOWL 15, king of the hill and lip yin-yang 3,
all others exactly as before. `_fixed_view`.
- After a board is built, its outline and heights are known (`floor_height_np`). The camera goes back just far enough that all of it is on the
  screen, with room for a beetle on top: worked out exactly from the outline, the angle and the screen's shape. No list of arenas.
- Small boards: it also comes CLOSER. Set so that the normal circle looks as today; the distance setting 1 to 8 zooms from there.

### Step 3: moving camera: OUT (user 2027-01-01: "we can cut the moving camera for now we dont need it")
Code, button and menu entry removed; the C key switches 3rd person / fixed. Last version with it: `da92e20`. For a new one: frame ALL living players, as close as it can.

### Step 4: names instead of numbers, world still 128 (DONE 2027-01-01, nothing to see)
The size is in `grid.py` only. Proof: old and new program compared with the values put back (~3500 pieces the same, 6 lines read by hand + the training loader);
flat 19, slopes 14, 40 training fights, bot fights all exactly the same.
- Left for later on purpose: row 33 (the floor stays there), rows 30..41 / 41..61 / 1..100 and the digits' height (step 6), background rings 65..110 (step 7).
- Old check scripts in `plans/combat_audit_tools` that load the game's code by themselves need `from grid import *` before they run again.
- `GRID_W` (sideways), `GRID_H` (up), the middle and the edges worked out from them, in ONE place. About 500 lines name 128, 127, 126, 64, 63.5,
  33 or `n_grid`; each one is looked at (some 64s are something else: a key bit, a buffer size).
- Also: `i * 128 + k` look-ups, the edge map (257 = 2 x 128 + 1), floor glitter, the bots' 32 x 32 map (4 x 4 voxel fields), the training world.
- CHECK, strict: all fights must be exactly the same (flat 19, slopes 14, 40 training fights, bot fights) and the picture too.

### Step 5: 192 wide (DONE 2027-01-01)
- First start: 3.5 minutes with the rebuild. FPS: no difference (flat 9.8 - 10.2 ms a frame, was 10.4 - 11.2; funnel 11.6 - 12.7, was 11.9).
- Fights: flat 19, 40 training fights, bot fights exactly the same; slopes 12 of 14 the same or a last digit off; the two funnel fights drift apart, and
  they do that in the old world too when the start is moved by 0.00001.
- Found on the way: `(i | k) < 128` as "both in the grid" is only right for 128, 256 ... (three places, feet thought there was no board); the score
  digits' and the title's wiping had fixed corners (old digits stayed: solid blocks).
- Not tested: online, a release build. Both players need the same version.
- One number changes. Boards of today stay as they are, in the middle.
- ONE full rebuild at the first start (last one: 104 s, this one may take longer). Needs a seed in the release build.
- Fights: should come out the same; a last digit can differ now and then (positions are counted from another corner). Then I look at each.
- CHECK: fps before / after on today's boards. Grid memory 8 -> 19 MB (192 x 128 x 192). If that costs speed: one byte per cell instead of four
  (there are 78 kinds of voxels) = 4.7 MB, less than today.
- Fixes by itself: the ladybug cut off at BALL BOWL.

### Step 6: taller
- Ground up to +48 (`TERRAIN_MAX_H` 24 -> 48), rows cleaned up to there, drawing up to the top of the grid.
- Things at a fixed height have to know the ground: score digits (+20, already INSIDE the hill's top at +24), referee, comet and bomb
  start, throws that go higher than the top. The UFO already does.
- Slope limit stays 68 deg: a +48 mountain is at least 20 wide on each side.

### Step 7: two test boards, 4 players, real numbers
- BIG FLAT (circle, reach 80) and BIG MOUNTAIN (reach 80, top +48).
- Measure: fps, and how it plays. Background things that start 55 to 110 from the middle (fireflies, clouds, trees) have to move out.
- Then the user decides which boards get bigger. After that: 6 players.

## Biggest risk: drawing big SLOPED boards
Flat boards are cheap (the floor is merged into big pieces, only the edge counts). Slopes are not: about one piece per voxel of ground, all of
it sent to the graphics side every frame. Today's boards: 1 300 (flat) to 7 900 pieces. A sloped board with reach 80 = 20 000 voxels of ground, so up to ~24 000
pieces; the limit is 12 000 and it would cost maybe 5 to 9 ms a frame (1.75 ms at 4 800 now; estimate, not measured).
- So step 7 builds the mountain early and measures before anything depends on it.
- Ways out: merge nearly flat pieces on gentle slopes (2 x 2 voxels, most of a big board); send it only when it changes, if the
  library can do it (today it can not).
- And hazards that change a sloped floor every frame (hole, ice, break) cost ~2 ms now, 2.3 x more at 192 unless only the piece around the hole is redone.

Long walks: full walking speed is 12.5 voxels/s, so across a board with reach 80 takes ~13 s, today's circle ~5 s. Fine for 4 to 6 players, too
empty for 2. Big boards are for many players (or for charging up).

## Not in this plan
Zones, doors, moving camera borders, more than 192. Arrows at the screen's edge for players you can't see: idea, ask the user when big boards exist.

## Online
Positions are sent as full numbers, nothing to change there. New boards need their number in the options and a new PROTOCOL_VERSION.
