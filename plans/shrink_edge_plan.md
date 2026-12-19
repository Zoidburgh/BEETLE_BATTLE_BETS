# Shrinking Edge Hazard Plan (2026-12-18)

Status: DESIGN AGREED (user, 2026-12-18) — not started.
Goal: an optional HAZARD (toggle like the others) that closes a circle in
from the arena's outer reach, removing the outermost floor **1 voxel per
step** until someone dies, then the arena restores and the cycle restarts.
Ends stalemates (esp. 3-4P). Circle vs non-round arenas = clips corners /
star points / Tri-Pad outer pad edges first — intended (user's idea).

## Rules
- **Start radius R0** = the arena's own outer reach, MEASURED from its floor
  (max distance from center of any floor cell, via floor_height_np) — works
  on every arena, incl. new ones and resized ones. No per-arena constants.
- **Grace** after a (re)start: nothing happens for SHRINK_GRACE (default
  20s, live slider).
- **Step**: every SHRINK_STEP_INTERVAL (default 2.5s, live slider) the
  radius drops by **exactly 1 voxel** (user decision); every floor cell with
  center distance > R is removed.
- **Minimum** radius SHRINK_MIN_R (default 10, slider) — a center always
  remains; the shrink just holds there.
- **Reset**: a death restores all removed floor and restarts the grace
  timer (exact trigger = open question 1).
- Pace at the defaults: circle (R0 ~32) reaches the minimum ~20s grace +
  22 steps x 2.5s = ~75s.

## Warning (visible, discrete — physics feel compass)
- SHRINK_WARN_TIME (default 1.5s) before each step, the cells of the next
  ring glow/crack using the board-break TELEGRAPH particle kernels.
- Removal itself uses the board-break crumble/debris visuals.

## Mechanism: reuse the board-break "removed floor" path
Already proven by board break (audited 2026-12-18):
- `renderer.board_break_mask[i, k] == 1` -> floor cell not drawn (render
  paths 1072/1118/1228/1653), edge tipping treats it as edge
  (beetle_physics ~14319), beetles + balls fall through it (floor_y forced
  to -1000 in the floor-collision paths ~29363 / ~29598).
- Plan: keep TWO numpy masks — `board_break_np` (board break's own) and
  `shrink_np` (this hazard) — and upload their OR as `board_break_mask`.
  Board break regrowing its cells then never restores floor the shrink took.
  NOTE: the floor/tipping/render checks are gated on `board_break_active` /
  `board_break_mask_active` -> generalize to "removed-floor mask active"
  (board break OR shrink) so the shrink works with board break OFF.
- Floor render cache: invalidate only on a STEP / RESET (not per frame) —
  a few rebuilds per minute, ~free. (Board break today bypasses the cache
  while active; the shrink must NOT do that permanently.)

## Networking (host-authoritative, like mines / UFO)
- Host decides steps and resets; new MSG_HAZARD_EVENT subtypes:
  `HZ_SHRINK_STEP (radius)` and `HZ_SHRINK_RESET`. Reliable, tiny.
- Guests apply the radius -> rebuild their shrink mask; no timer of their
  own (no drift). Late joiner: host re-announces the current radius
  periodically (like mine re-announce).
- Toggle: new game-options byte `shrink_mode` -> PROTOCOL bump (v9), all
  send_game_options call sites (same counted-regex patch approach used for
  Tri-Pad).

## Interactions
- **Board break**: masks OR-combined (above).
- **Bomb / mines**: landing spots exclude removed cells (filter the spot
  list by the mask at pick time; mines already on a removed cell detonate
  or vanish — decide in Phase 3, default: defuse silently).
- **Moving hole / ice / comets / UFO / tornado**: unaffected (they roam the
  arena; falling off the shrunk edge is the point).
- **Respawn**: the reset fires on the death, before the respawn lands ->
  respawns always see a full arena.
- **Ball mode**: NO (decision 2) — hazard inactive while ball mode is on.

## Phase 1 status: BUILT 2026-12-18 (uncommitted, awaiting play test)
- Constants SHRINK_GRACE 15 / STEP_INTERVAL 2.5 / MIN_R 10 / WARN 1.5 /
  REGROW 0.5 + live sliders (legacy panel, shown when the hazard is on).
- State + helpers: shrink_mask_np, bb_mask_np, SHRINK_DIST (cell->center),
  upload_removed_floor_mask() (shrink=2 OR board-break=1 while its gap is
  active), shrink_measure_r0() (max floor-cell distance), shrink_set_radius(),
  shrink_full_reset().
- Tick (physics hazards, after board break): offline + not ball mode; any
  death (respawn_timers rising edge) -> regrow (or grace restart if no step
  yet); regrow sweeps radius back out over 0.5s (smoothstep), re-baking only
  when a ring returns, 6-particle shimmer at the edge; steps = 1 voxel per
  interval after the grace; 18-cell debris on each dropped ring; warning
  glow on the next ring for 1.5s; mines on a dropped ring defuse; arena
  rebuilt underneath -> clean restart.
- Physics: beetles + balls/bomb fall through shrink cells (numpy lookup, NO
  spawn immunity); edge tipping: mask 2 always edge, mask 1 keeps board
  break's immunity. Renderer treats any non-zero mask cell as removed (12
  checks `== 1` -> `!= 0`).
- Board break routed through the combined upload (telegraph keeps its
  pattern in bb_mask_np; break/respawn/toggle-off/reset re-upload so shrink
  cells survive). reset_match restarts the shrink.
- Bomb + mines pick landing spots inside the remaining radius (-4 margin).
- Toggle: overlay hazard 'SHRINK EDGE' + legacy button. Offline only until
  Phase 3 (no game-options byte yet).

## Regrow v2 (2026-12-18, uncommitted, awaiting play test)
User: more satisfying + smooth, good perf; concern = two near-simultaneous
deaths (restored floor hitting a beetle still falling).
- PENDING: a death only flags the regrow; it STARTS once no beetle is in a
  death fall / below the floor (alive edge beetles don't block it).
- On start the PHYSICS floor is back instantly (fair, zero physics risk
  during the animation); the removed cells become mask value 3 = hidden but
  solid (renderer hides any non-zero; tipping only acts on 1/2; fall-through
  reads shrink_mask_np, which is cleared).
- 6 BANDS over SHRINK_REGROW_TIME (0.75s): stage k reveals band k-1 and
  launches band k's tiles -> 7 floor re-bakes total (was ~22, one per ring).
- TILES: spawn_floor_tiles_batch (one launch per band, <=36 tiles) — floor-
  colored, no glow burst, rise from 3 below and land exactly as their band
  appears (flight time = band time, v solved for debris gravity 10). One soft
  10-puff dust ring at the end. Kernel + board_color accessor warmed at boot.

## Regrow v3 (2026-12-18) — replaces v2's bands
User: v2 (6 bands) "more choppy, less smooth"; and physics SHOULD match the
visual rebuild ("feels more fair"). So:
- Ring-by-ring again (smoothstep sweep, ~22 rings in 0.75s, each ring solid
  the moment it appears — physics + visual together). Value-3 "hidden but
  solid" path no longer used (machinery left in place, always empty).
- KEPT from v2: the PENDING wait (no regrow while a beetle is mid death-fall)
  and the rising tiles — now a continuous wave: tiles launch
  SHRINK_TILE_LEAD (0.15s) ahead of the expanding edge, <=10 per frame, so
  each ring's tiles land as it appears.
- Perf: ~22 floor re-bakes per regrow again (as v1). If the mini hitches,
  make the re-bake cheaper (partial floor rebuild) rather than going back to
  bands.

## Regrow v3.1 (2026-12-18): REVERSE RUBBLE instead of flat tiles
User: "we need the reverse of the rubble falling off animation". The break
rubble (spawn_board_break_debris, upward=-1: 5 grey chunks/cell, +-4
sideways, falling 3-9, gravity 10) is played backwards by
spawn_rubble_rebuild_batch: time-reversed ballistic motion under constant
gravity is ballistic under the SAME gravity, so each chunk starts where a
falling chunk would be after T with its velocity flipped and arcs back onto
its cell. T = SHRINK_TILE_LEAD 0.3s (launched that far ahead of the edge),
5 cells/frame x 4 chunks (~20 particles/frame). Simulated landing miss with
the real drag + 60Hz stepping: <= 0.35 voxel over 2000 chunks.

## Regrow v3.2 (2026-12-18): RUBBLE LEADS, per-cell timing
User: v3.1 chunks "floated outside", didn't go INTO the board. Cause: the
floor sweep and the launches started together, so early cells appeared
before their rubble could arrive; 5 cells/frame was patchy. Now the chunks
launch from t=0 and the floor sweep starts SHRINK_TILE_LEAD (0.3s) later;
each cell launches exactly LEAD before it re-appears (re-appear radius =
ceil(distance), matching the whole-voxel re-bakes -> SHRINK_CEIL_DIST);
40% of each ring's cells (<=24/frame) x 3 chunks. Simulated over 2768
cells: floor appears on average 9 ms before the chunks land, worst 50 ms
(3 frames, at the slow end of the ease), never late. Total regrow ~1.05s.

## Regrow v3.3 (2026-12-18): 30% faster + VISIBLE assembly
User: rebuild ~30% faster; chunks only visible at the very end. Cause: a
reversed fall starts BELOW the floor with random sideways drift — mostly
under the already-rebuilt floor, hidden from the camera. Now the reversed
chunks "fell outward" (radial 6-12 + side +-1.5, down 4-10), so they start
1.3-2.5 voxels OUTSIDE the edge in open air and fly in + up onto their cell;
lighter grey (0.48-0.65), radius 0.38, 4 per cell. Timing: SHRINK_REGROW_TIME
0.75 -> 0.525, SHRINK_TILE_LEAD 0.3 -> 0.21 (total 1.05 -> 0.73s). Simulated
alignment: floor appears mean 11 ms before the chunks land (worst 43 ms
early / 7 ms late).

## Regrow v4 (2026-12-18): NEW visual language — seam + settling tiles
User: reversed rubble still "just outside the edge, not actively moving
into it" -> asked for a different language. Reversed falls inherently
start under/beside the floor (hidden, short, detached). v4 puts everything
ON the floor surface at the growing edge (spawn_rebuild_fx_batch, one
launch per frame, rows = (x, z, kind)):
- TILES (kind 0): one floor-colored slab (r0.5) per returning cell (50% of
  cells, <=60/frame) rising 0.55 voxel straight up on its own cell, settling
  flush exactly as its ring appears (rise time SHRINK_TILE_LEAD 0.09s =
  launch lead, same per-cell ceil-distance timing as v3.2).
- SEAM (kind 1): <=40/frame short-lived (0.08-0.13s) soft glow points on the
  visible edge, floor color blended 65% toward white, tiny lift.
Total regrow 0.09 + 0.525 = ~0.62s. Rubble kernel removed.

## Fix 2026-12-18: beetles floating over the removed ring
User: at rest some beetles hover over the void (angle-dependent), fall when
tapped. Cause: shrink support checked only the PIVOT cell (b.x, b.z) — the
body/horn could hang far out while that one cell stayed solid. Now, for
supported beetles whose pivot is within SHRINK_COG_CHECK_BAND (14) of the
shrink edge, every 2nd substep the tipping kernel's voxel COG pass runs
(new output edge_tip_cog); COG cell removed -> shrink_cog_void[slot] ->
the floor override treats the floor as gone -> normal tipping/fall path.
Cost: 1 kernel launch + 1 small read per near-edge beetle per 2 substeps,
only while the shrink is active.

## Phases (each: build -> user plays -> commit)
1. **Offline rule** — measure R0, grace/step/min timers, 1-voxel steps,
   shrink mask OR'd into board_break_mask, generalized mask-active gating,
   reset on death, floor cache invalidation per step, sliders, toggle in
   the hazard menu (overlay + legacy). Bomb/mine spot filtering.
2. **Warnings** — telegraph glow on the next ring, crumble on removal,
   regrow effect on reset (quick reverse-extend, quiet — decision 3).
3. **Networking** — game-options byte (PROTOCOL v9), HZ_SHRINK_STEP /
   RESET events, guest apply, re-announce; 2-PC test.
4. **Tune** — pace sliders -> defaults, 4P feel.

## Decisions (user, 2026-12-18)
1. **Reset trigger: ANY death** restores the arena and restarts the cycle.
2. **Ball mode: NO** — the shrink hazard is unavailable/ignored in ball mode.
3. **Regrow: animated, quick, satisfying, NOT noisy** — like the shrink in
   REVERSE, fast: rings re-extend outward from the current radius back to
   R0 in well under a second (e.g. ~1 ring per frame-ish, ~0.5s total),
   with a light edge shimmer only — no big debris/particle bursts.
4. **No grace on removal: normal physics.** Floor removed under a beetle is
   just gone — it falls/tips like any edge (NO immunity, unlike board
   break's spawn_immunity / bb_tip_immune gates). The shrink's floor-drop
   and tipping checks must not inherit those board-break immunity gates.
   (Interpretation — confirm: "no grace" may also mean the shrink starts
   IMMEDIATELY after a reset instead of the 20s pre-shrink grace. If so,
   SHRINK_GRACE default -> 0 and keep the slider.)

5. **Pre-shrink grace: 15s** after every (re)start (user). Pace for testing:
   1 voxel every 2.5s, minimum radius 10 (sliders; tune after play).
