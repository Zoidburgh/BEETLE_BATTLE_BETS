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
