# Arena Rework Plan — "no tiny holes" (2026-12-19)

Status: PLANNED (user decisions below). Builds on plans/arena_sizing_plan.md
(the ARENAS table in simulation.py is the single source of truth for sizes).

## Why
Small holes and gaps don't work with this game's beetles and physics: a
beetle is ~30 voxels nose-to-tail (rhino), reaches up to 22 from its pivot
(giraffe neck), and edge tipping/falling is decided by its weight vs the
floor under it. A hole narrower than a beetle produces half-supported
states (straddle, hang, horn on the rim, pop) instead of a clean fall. The
edge work of 2026-12-18/19 kept hitting exactly these cases. User:
"we can't have tiny holes, it just doesn't work."

## THE RULE
Every hole / gap / pit a beetle can reach must be either
- **BIG**: narrowest width >= MIN_HOLE (start: 32 voxels = a beetle length
  plus margin) so a beetle falls in cleanly, or
- **gone** (filled in, or the arena removed).
No in-between widths. Checked by a script (phase 0), not by eye.

## Decisions (user, 2026-12-19)
- **REMOVE from the arena rotation now:** `squiggle`, `cut_square`,
  `square_bridge`. (Hidden from the arena menu/cycle; builder code and table
  entries stay so they can be revisited.)
- **REWORK — bigger holes, wider overall:** `figure8`, `donut`, `yinyang`.
- **Moving hole hazard:** a little bigger.
- **"Cut arena"** gets an update too (see open question 1).
- **Camera:** fine for now; user tunes it later.
- Possibly more render space — only if needed (see "Grid / render space").

## Proposed sizes (starting points; tune in play)
| Arena | Now | Proposed | Hole width now -> proposed | Reach now -> proposed |
|---|---|---|---|---|
| donut | r 36, inner 14 | r 44, inner 20 | 28 -> 40 | 36 -> 44 |
| figure8 | off 20, circle_r 20, half_w 7 | off 26, circle_r 26, half_w 8 | ~26 -> ~36 | 47 -> 60 (axis) — see below |
| yinyang | outer 38, inner 26, bridge 5 | outer ~48, inner ~34, bridge 6 + crescent tips fixed | tips taper to 0 -> >= 32 everywhere | 38 -> ~48 |
| moving hole | HOLE_RADIUS 11 | 14 | 22 -> 28 | — |

Ring/path widths (the floor you fight on) stay about what they are today
(donut ring ~22-24, figure-8 path 14-16, yin-yang ring ~12-14) — the arenas
grow outward so the holes can grow without thinning the floor.

### figure8 needs a layout decision
Along the X axis the proposed figure-8 reaches 60 from center; the grid only
has 64, leaving no room for beetles hanging off the far ends. Options:
- **A (recommended): run it DIAGONALLY** (loops at +-45 deg). The grid has
  ~90 of room on the diagonal; the same loops then reach only ~49 along X/Z.
  Cost: the builder, renderer edge SDF and the tipping kernel's figure-8
  test all take a rotation (one place each, from the table).
- B: smaller loops (hole ~32, reach ~55) along X — tight but fits.

### yinyang: fix the crescent TIPS, not just the size
Its two holes are crescents that TAPER TO A POINT where the S-bridge meets the
ring — those tips are tiny gaps no matter how big the arena is. Rework: end
the S-bridge into the ring with a fillet (or round the crescent tips) so the
narrowest hole width stays >= MIN_HOLE. Exact shape decided with the phase 0
measuring script.

## Grid / render space
- Grid stays **128** unless measurement says otherwise. Max safe reach ~52
  along X/Z (falling/hanging beetles need ~10 of margin to stay inside the
  grid and visible), ~85 along diagonals.
- Growing the grid (e.g. 160) is a BIG, risky change: hard-coded 64/128
  offsets across physics, renderer, masks and floor caches; voxel grid
  2.1M -> 4.1M cells (full-scan extract ~2x). Only if a must-have arena
  can't fit any other way.
- Perf of bigger arenas: more floor quads. The SMALL floor draw tier caps
  at 1700 quads (circle 1286); bigger arenas drop to the BIG tier (slightly
  more upload per frame, measured small). Phase 0 reports each arena's quad
  count; the perf log shows the real cost after.

## What changes automatically vs by hand
Automatic from the ARENAS table (arena_sizing_plan Phase 1): builder kernels,
renderer edge SDF, edge-tipping constants, hazard ranges (UFO / tornado /
comets / ice / hole wander / bomb / board-break ring scale with
extent / ARENA_REF_EXTENT — keep the refs so hazards stretch over bigger
arenas). By hand: the figure-8 diagonal rotation, the yin-yang tip fillet,
2P/4P spawn points per reworked arena (the 4P donut respawn-in-the-hole bug
goes away if spawns are re-picked), the arena menu/cycle list, and the
HOLE_RADIUS (+ HOLE_FLOOR_DROP_RADIUS) hazard constants.

## Phases (each: build -> user plays -> commit)
0. **Measure first (no game changes).** Script: build each arena's floor
   mask from the table (headless, same math as the builders), report per
   arena: narrowest hole/gap width, reach along X/Z and diagonal, floor quad
   estimate, and PASS/FAIL against MIN_HOLE and the grid margin. Run it on
   today's arenas (confirms which fail and why) and on every proposal.
1. **Remove** squiggle / cut_square / square_bridge from the rotation.
2. **Donut** resize (simplest: two numbers) + spawns. Play.
3. **Moving hole** radius 11 -> 14 (+ its floor-drop radius). Play.
4. **Figure-8** (diagonal layout if chosen) + spawns. Play.
5. **Yin-yang** size + tip fix + spawns. Play.
6. **"Cut arena"** update (once defined).
7. Perf check on the biggest arena (perf log), camera pass by the user.

## Decisions round 2 (user, 2026-12-19)
- Figure-8: **32 per hole** (diameter; hole radius 16), **DIAGONAL** layout.
- Moving hole hazard: **32** across (HOLE_RADIUS 16).
- Board-break hazard ("cut arena"): fix LATER.
- Yin-yang: the rounded-tip (fillet) idea — yes.

## Progress 2026-12-19 (uncommitted, untested in game)
- plans/arena_measure.py (phase 0): builds every arena with the REAL builder
  kernels and checks THE RULE. Baseline findings: yin-yang crescents only 20
  across; TRI-PAD middle pit 22 across (FAIL — not on the user's list, ask);
  STAR reach 58 > grid-safe 52 (flag); squiggle has no ENCLOSED holes (its
  gaps open to the outside — the script only measures enclosed holes).
- DONE: square_bridge / cut_square / squiggle removed from ARENA_MODES (menu).
- DONE: donut r44 / inner 20 -> PASS (hole 40 across, reach 44).
- DONE: figure-8 24/24.0/8.0 at angle 45 (builder, renderer SDF mode 9,
  tipping kernel, both spawn sites via figure8_spawn) -> PASS (holes 32.0
  across, reach 49). Builder +0.05 tolerance closed two single-voxel waist
  pinholes (loops' outer edges cross exactly at half_width).
- DONE: moving hole HOLE_RADIUS 11 -> 16 (32 across), floor-drop 4 -> 6.
- DONE: players 3/4 ring spawn slides outward to solid floor (the fixed
  16/8 ring landed inside the new donut hole).
- YIN-YANG: builder has an optional `tip_fill` (junction discs; table
  default 0 = unchanged). Sweep within the grid (inner up to 40): widest
  33-34 across but 24-45% of each crescent still narrower than 32 — a
  crescent has a long thin TAIL, not just a tip. Crescent holes cannot meet
  THE RULE inside the 128 grid. Options for the user: (a) straight/gently
  curved split = two D-shaped holes (passes easily, analytic), (b) 'rounded'
  holes = fill everything a 32 disc can't reach (needs grid-truth edges in
  the tipping kernel + renderer SDF), (c) drop yin-yang like squiggle.

- 2026-12-19 user: "yinyang bigger, tripad bigger, x bigger". Applied the
  biggest sizes the grid allows (measured):
  - x_stage r 36 -> 46, arm half 14 -> 16 (arms 32 wide): PASS, reach 46.
  - yinyang 50/40/5/0.7, tip_fill 0 (fill measured WORSE: 23.5% vs 19.5%
    narrow): holes 20 -> 34.2 across at their widest; ~20% of each crescent
    (the tail) still under 32. Known/accepted for now.
  - tripad pad_r 15 / pad_dist 37: middle pit 22 -> 27.2 across, reach 52.
    A straight-bridge triangle pit can't reach 32 inside the grid; would
    need BOWED (arc) bridges — floor = pads + ring at pad_dist — whose pit
    is then a disc (~36 across). Offered to the user, not built.
  Hazard ranges stretch automatically (refs unchanged): x_stage 1.44,
  yinyang 1.32, tripad 1.44.

## Round 3 (planned 2026-12-19): TRI-STAR + big SQUARE BRIDGE back
User: "a 3 prong shape like star but 3, same diameter (so they can be long
and thick)" + "bring back the rectangle cut horizontally, as big as can
comfortably fit so holes are big enough".

### A. TRI-STAR (new arena `tristar`)
- Reuse the star builder: `num_points` becomes a parameter (today a literal
  5 in the builder, the renderer star SDF (mode 12) and the tipping kernel's
  star branch) — tri-star = the same straight-edge star math with 3 points.
- Size: star tips are at 58 (already past the grid-comfortable 52). Three
  prongs 120 deg apart can't all dodge the axes: best rotation (a prong at
  45 deg) still puts two tips at ~0.966 x tip radius along an axis.
  - Option 1 (recommended): tip radius **54** -> axis reach ~52, comfortable.
  - Option 2: tip radius **58** (= star exactly) -> axis reach ~56, same as
    the star today (falling beetles off those tips can be cut by the grid).
- Thickness: valley radius ~**26** -> each prong ~45 wide at its base,
  tapering to the tip (5-point star valley is 23; fewer prongs = room for
  thicker ones). No enclosed holes; the notches between prongs open wide
  (120 deg), so THE RULE is met by construction (measure to confirm).
- Spawns: 2P on two prongs (partway out, facing center); 3P/4P ring spawn
  (already slides to floor). Hazard ref extent = tip radius.
- Menu: new `TRI-STAR` button; network: a new game-options byte -> PROTOCOL
  bump (like tri-pad).

### B. SQUARE BRIDGE, big (bring `square_bridge` back to the menu)
Shape stays: a rectangular frame around a hole, split by a straight bridge
running the long way (along X). Each hole = the strip between the bridge
and the frame: height = inner_z - bridge, length = 2 x inner_x.
- Today: outer 38 x 25, hole 28 x 15, bridge 5 -> holes only **10** tall.
- Proposed: outer **52 x 50**, hole **40 x 38**, bridge half **6** (12 wide):
  holes **32 tall x 80 long**, frame 12 wide, reach 52 along X (fits).
- Bridge half-width becomes a float (like yin-yang) if we want odd widths.
- Spawns: the two bridge ends or opposite frame sides — decide in play.

### Steps
1. Generalize star points (builder + SDF + tipping kernel), add `tristar`
   to ARENAS + menu + options byte + PROTOCOL bump, spawns. Measure. Play.
2. Square bridge: new sizes, back into ARENA_MODES, spawns. Measure. Play.

### Questions
- Tri-star tip radius 54 (comfortable) or 58 (same as star)?
- Tri-star orientation: one prong pointing at the camera's default view, or
  the 45 deg rotation that fits the grid best?
- Square bridge: frame 12 / bridge 12 wide OK, or thicker paths (smaller
  holes but still >= 32)?

### Round 3 BUILT 2026-12-19 (uncommitted, untested in game)
User: tri-star 54, no prong at the neutral camera, square-bridge paths
slightly thicker.
- TRI-STAR = a variant of the star arena (not a new mode): ARENAS 'tristar'
  outer 54 / inner 26 / points 3 / tip_deg -45 (the builder's vertex sits
  half a sector after tip_deg -> tips measured at 15/135/255 deg; the neutral
  camera looks from -X = a VALLEY). Star got explicit points 5 / tip_deg -90
  (identical to before). Builder, renderer SDF mode 12 and the tipping
  kernel take N + rotation (tipping uses a runtime `star_params` field,
  set_star_params()). STAR_VARIANT + menu 'TRI-STAR' + legacy STAR button
  forces 'star'. Network: star byte 0/1/2 via _star_net() in all 25
  send_game_options calls, parse -> star_variant, guest applies it;
  PROTOCOL_VERSION 9. Measured: reach 52 (axes), tips 54, no holes: PASS.
- SQUARE BRIDGE back in the menu: 52 x 52, frame 13, bridge 14 (half 7):
  holes 32 tall x 78 long. Measured: widest 32.0; the 5.4% 'narrow' cells
  are the rectangle's CORNERS (a 32 disc can't fill a 32-tall rectangle's
  corners) — not slivers; accepted.

- Round 3 revision (user): TRI-STAR = "a circle with the triangles pointing
  out" -> floor = disc (circle_r 32) UNION the 3-point star (builder,
  renderer SDF mode 12 via p4, tipping kernel via star_params[5]); triangles
  ~22 long, ~24 wide at the circle; tips 54 at 15/135/255; PASS. Plain star
  circle_r 0 = unchanged. SQUARE BRIDGE "too wide, length fine" -> user chose
  SMALLER HOLES: outer_z 52 -> 44, holes 24 tall x 78 long (FAILS the 32
  rule by the user's explicit choice — watch for bridging/hanging there).

- Revision 2 (user): square bridge 20% narrower, proportional -> outer_z
  35, frame 10, holes ~20 tall (measured), bridge 12 wide (half 6). Tri-star
  circle 32 -> 28 (tips stay 54) -> triangles 22 -> 26 long; PASS.

- Revision 3 (user): square bridge 20% shorter -> outer_x 42 (inner_x 32),
  holes ~20 x 64. Tri-star longer + thinner points, smaller circle: outer
  56 / inner (valley) 18 / circle 24 -> tips measured 55, triangles ~32
  past the circle, ~41 wide at the circle tapering to ~11 at mid-length.
  Axis reach 53 = 1 over the comfortable 52 (tips back to 54 if beetles
  falling off the tips get clipped at the grid edge).

## MIN PATH WIDTH = 12 (user 2026-12-19: "spots slightly too thin ... make 12 the min")
- square_bridge 44 x 40 (frame 12, bridge half 7 = 15 wide), inner 32 x 28:
  holes IDENTICAL (1365 cells, 22 across).
- barbell bridge half 6 -> 7 (15 wide). yinyang outer 51 -> 52 (ring 12),
  S-bridge half 6.0 (12). tripad bridge half 6.0 (12) -> pit 27 -> 25 across
  (pads already at the grid limit).
- Note: a CENTERED STRAIGHT path on the integer grid can only grow 1 cell per
  side (half 6 already draws 13 cells; 6.5 draws the same); curved/diagonal
  paths (continuous distance) can grow by exactly 1.
- Verified with a thinnest-floor check (12-wide disc opening of the floor):
  every path >= 12 in every menu arena; only pointy CORNERS flag (square /
  square_bridge outer corners, hourglass ends, star + tri-star tips).

## Open questions (original)
1. **"Cut arena"** — which one is it? The board-break hazard (it cuts holes
   into the floor: those holes must follow THE RULE too), `x_stage` (cut
   corners), or something else?
2. MIN_HOLE: start at 32 and tune in play?
3. Figure-8: diagonal (A) or smaller along X (B)?
4. Anything to ADD to the rotation to replace the three removed arenas
   (later)?
