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
4. **Validator** (dev tool, user-triggered only): for every arena, every
   spawn has floor + margin; every hazard range stays on the floor; prints
   a report. Run after any size change.
5. **Resize pass** (user's ask): hourglass, donut, other small arenas — tune
   numbers in the table, validator, bot matches, feel check.
6. Optional: ARENA SCALE dev slider; new arenas via the recipe.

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
