# Arena Sizing, New Arenas & 4-Player Spawns Plan (2026-12-18)

Status: PLANNED (user request 2026-12-18) — not started.
Goals:
1. Changing an arena's size = changing ONE number (today: 2-3 files must
   agree by hand).
2. Adding a new arena = one table entry + one shape function, not a hunt.
3. Spawns that make sense for 2-4 players (and teams) on EVERY arena.
User wants first: hourglass ("two triangles"), donut, and the other smaller
arenas a bit bigger. Keep flat (mesh) floor — it is the fast path.

## Today (audit 2026-12-18)
Each arena's size lives in up to THREE places that must match:
1. **Builder kernel** — simulation.py `init_<name>_arena()`; e.g. circle
   `arena_radius = 32`; donut `32` / `inner_radius = 13`; hourglass
   `arena_length = 32, waist_width = 6, tip_width = 24`.
2. **Edge SDF** — renderer.py `precompute_sdf(mode)` repeats the numbers
   (donut `dist - 32.0, 13.0 - dist`; hourglass `abs(x) - 32.0`,
   `6.0 + 0.5625 * abs(x)`). Mismatch = floor exists but its smooth edge is
   drawn at the old outline.
3. **beetle_physics.py constants** — `ARENA_RADIUS = 32` (18 uses: camera
   framing, ball bowl width, ...), `DONUT_INNER/OUTER_RADIUS`, `YINYANG_*`,
   `BARBELL_*_CENTER_X`, hard-coded spawns (figure8 ±36, ...).

Adapts automatically (reads the real floor): physics floor/edge tipping/
deaths, floor_height_np + probe_floor_height/has_floor_at, bomb landing
spots (floor scan), render floor mesh (rebuilt from voxels).

Needs per-arena checking (fixed numbers found by grep, audit each in
Phase 2): UFO path, tornado, comet spots, moving hole, board-break
patterns/edges, mine spawn spots, camera framing, bot edge awareness, ball
mode bowl/goals.

Limits: grid 128 wide -> max radius ~55 with margin (+25% = 40 fine).
Floor SMALL draw tier caps at 1700 quads (circle today 1286) — bigger arenas
may fall to the BIG tier automatically (works, slightly more upload).

KNOWN BUG (fix in Phase 3): players 3-4 use ONE fixed ring for every arena
(match start dist 16, respawn dist 8) — on the donut (hole radius 13) a 4P
respawn at 8 lands IN THE HOLE.

## Design

### 1. One arena table (single source of truth)
`simulation.py`:
```python
ARENAS = {
  'circle':    dict(shape='disc',      r=32),
  'donut':     dict(shape='ring',      r=32, inner=13),
  'hourglass': dict(shape='hourglass', half_len=32, waist=6, tip=24),
  ...                          # every arena, incl. ball / square / star ...
}
```
- Builder kernels read their numbers from the table (passed as kernel args
  so a size change never needs a code edit; kernels stay per-shape).
- `precompute_sdf` reads the SAME entry (one shape function used by both
  where possible — the SDF *is* the shape definition).
- beetle_physics derives `ARENA_RADIUS`-style values (bounding radius,
  ring mid-radius, lobe centers) from the active entry instead of literals.
- Optional later: a dev slider "ARENA SCALE" per arena for live tuning
  (rebuild arena + floor cache on change).

### 2. New-arena recipe (what adding one takes after this)
1. Table entry (shape + params).
2. Shape function (SDF: inside < 0) if it's a new shape family; builder +
   SDF both use it.
3. Spawn set (below) — or let the auto-generator propose one.
4. Run the spawn/hazard validator (Phase 4) -> fix anything it flags.
5. Menu button + network option (PROTOCOL bump, all send_game_options sites).

### 3. Spawns for 2-4 players (and teams)
Principles:
- Every spawn is ON floor with an EDGE MARGIN (>= ~6 voxels from any edge
  or hole), facing the action (center / nearest enemy).
- Match start: spread players evenly over the arena's PLAYABLE area — not a
  fixed ring (ring breaks on donut holes, figure-8 lobes, hourglass waist).
- Teams: teammates start side by side, teams on opposite sides.
- Respawn: pick the SAFEST candidate — max distance from living enemies,
  not on/near an active hazard (comet target, hole, UFO beam, mine), not in
  a spot someone else just respawned at; spawn immunity stays (3s).

Data model per arena:
```python
'spawns': {
   'start_2p': [(x,z,face), (x,z,face)],          # today's historical 2P spots
   'start_4p': [(x,z,face)] * 4,                   # hand-placed per arena
   'start_teams': {'blue': [..2..], 'red': [..2..]},
   'respawn_candidates': [(x,z)] * ~8-12,          # scored at respawn time
}
```
- **Auto-generate first, hand-tune after**: a generator samples the arena's
  floor (floor_height_np + SDF margin), picks N well-separated points
  (farthest-point sampling), and writes a proposed spawn set; the user
  adjusts per arena in a dev overlay that SHOWS spawn markers on the floor.
- Respawn scoring (host-only decision — host-authoritative; guests get the
  position in the existing respawn path): `score = min dist to enemies
  - hazard penalty - recent-use penalty`; ties random (seeded).

## Phases (each = change -> 2-PC/bot test -> commit)
1. **Arena table + builders + SDF read it** — sizes unchanged (pure
   refactor; verify byte-identical floor voxels per arena via a headless
   grid diff, same as earlier equivalence tests).
   **DONE 2026-12-18 (uncommitted):** `simulation.ARENAS` (+ CURRENT_ARENA);
   builder kernels `_build_<name>_arena(params)` behind the unchanged
   `init_<name>_arena()` wrappers (loop bounds derived from the shape,
   clamped to the grid); renderer `sdf_params` field filled by
   `load_sdf_params()` in set_arena_snap (mode 8 ball bowl untouched); 56
   beetle_physics constants (CPU + *_GPU) derived from the table — it was
   FOUR copies, not three. Verified headless: 12/12 arena floors
   voxel-identical, 11/13 SDFs bit-identical, yinyang + star SDFs differ
   <= 7.6e-6 voxel (float folding order; edge-render only, invisible);
   24/24 gameplay constants identical in value and type.
   NOTE: *_GPU constants are compile-time in edge-tipping kernels -> a
   table change needs a game restart (fine; live tuning = later fields).
2. **Hazard/camera audit** — each fixed-range system derives from the table
   or is confirmed floor-reading. List results in this doc.
   **DONE 2026-12-18 (uncommitted; camera deferred — user tunes later):**
   `simulation.arena_hazard_scale()` = current extent / ARENA_REF_EXTENT
   (each arena's extent at today's sizes) -> EXACTLY 1.0 for every arena
   today (verified), so zero behavior change until a table entry changes.
   Scaled POSITIONS/RANGES only (sizes, forces, counts unchanged — user:
   "hazards stay similar, just roam the space"):
   - Tornado: path bounds + both wobble amplitudes
   - UFO: orbit bounds, target radius, orbit wobble
   - Comets: field wander, strip length, stagger, ring radius, cluster spread
     (same RNG call sequence -> host/guest determinism intact)
   - Ice patches: wander bounds (both code paths)
   - Moving hole: wander range
   - Bomb + mines: landing zone radius 26 (window derived, clamped) — mines
     use the same spot list
   - Bomb portal: distance (stays at the board edge)
   - Board break: ring radii (strip/cross/wedge already span the arena)
   Already floor-reading / arena-agnostic: sandstorm (global gust, no
   positions), edge tipping, bomb/mine floor validation.
   NOT scaled (revisit if needed): UFO abduct carry distance (26, fixed),
   ladybug referee + bowl + camera (`ARENA_RADIUS` uses — circle/ball only,
   user keeps those), hazard SIZES (tornado/ice/hole radius).
3. **Spawn system** — per-arena spawn sets (auto-generated + hand-tuned),
   4P start, team start, scored respawn. Fixes the donut-hole 4P respawn.
   **ATTEMPTED + REVERTED 2026-12-18** (user: "not what we need, figure out 4P
   spawns later"). The attempt (per-arena hand-placed 3-4P layouts x hazard scale,
   2P kept identical) is NOT in the code. Revisit with the user's own spawn ideas.
4. **Validator** (dev tool, user-triggered only): for every arena, every
   spawn has floor + margin; every hazard range stays on the floor; prints
   a report. Run after any size change.
5. **Resize pass** (user's ask): hourglass, donut, other small arenas — tune
   numbers in the table, validator, bot matches, feel check.
   **FIRST PASS APPLIED 2026-12-18 (uncommitted, awaiting feel test):**
   floor voxels (circle reference 3209): hourglass 1973 -> 3105
   (half_len 32->40, waist 6->8, tip 24->30), figure8 2457 -> 3197
   (center_off/circle_r 18->20, half_width 6->7), x_stage 2481 -> 3209
   (r 32->36, arm 12->14), barbell 2577 -> 3369 (center_off 22->25,
   circle_r 20->23), donut 2680 -> 3524 (r 32->36, inner 13 kept).
   Hazard scales 1.12-1.25. Figure-8 2P spawn now derived (loop center +
   radius = 40; was hard-coded 36 = only 3 voxels inside the new path).
   All resized arenas' 2P spawns verified on floor (+-4 voxels, 100%).
   Unchanged: circle, ball, yinyang, square, square bridge, cut square,
   star, squiggle.
6. Optional: ARENA SCALE dev slider; new arenas via the recipe.

## New arena: TRI-PAD (2026-12-18, uncommitted, awaiting play test)
Three round pads (r16) at 90/210/330 deg, 32 from center, joined pairwise by
bridges (half-width 5); pit in the middle. Floor 3132 voxels (~circle).
Wired via the old per-arena pattern (tripad_mode / tripad_mode_active,
mirroring star_mode): builder + SDF mode 13 + edge-tipping block, overlay
menu entry 'TRI-PAD' + legacy imgui button, every other arena turns it off,
network game options byte (PROTOCOL v8, 27 bytes, all 25 send sites),
guest apply block, 2P spawns on the two south pads facing each other,
respawn hover (pit), boot warmup. Hazard ref extent 36 -> scale 1.33 so
hazards roam out over the pads. Headless checks: SDF sign matches floor
10914/10914; spawns 100% floor +-4; edge-tipping analytic vs built floor:
38 boundary-cell differences (float rounding at the rim). Shape picture:
scratchpad tripad.png. LESSON: adding an arena via the per-mode-boolean
pattern touches ~40 sites (wired by a counted-regex patch script) — a
single `arena_mode` selector refactor would make the next one trivial.

## Decisions (user, 2026-12-18)
- **Circle + ball mode: KEEP as they are** (user: "great"). A bigger circle
  would be its OWN new arena ("big circle"), not a resize.
- **Per-arena sizes**: some bigger, some same, some maybe smaller — so the
  table holds per-arena values, no global scale.
- **Thicknesses** (ring widths, bridges, arms) may change too -> every shape
  dimension is a table parameter, not just the outer size.
- **Hazards**: stay similar in count on bigger arenas, BUT must actually
  roam the whole space (e.g. the UFO must travel over the bigger area) ->
  Phase 2 derives hazard ranges from the arena, not old literals.
- **Safest-spot respawn**: later (nice-to-have), not part of the first
  spawn pass.

## Open questions
1. Exact numbers per arena (decided in Phase 5 with live tuning).
