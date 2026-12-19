# Edge Contact Model — first-principles redesign of edge tipping (2026-12-19)

Status: ABANDONED 2026-12-19 (user, after playing phase 2: "NOT working at
all, it's screwing even normal play up. let's just use the old way and tune
it in a way I can actually interact with it"). Code reverted to `7a72f1d`
(the layered system + EDGE TUNING window); the contact-model code is NOT in
the repo (scratchpad backup only). Kept from that session: the Taichi GGUI
dangling-VBO fix (arena flicker root cause) and the debris_radius
compaction-leak fix. The offline sim (plans/edge_contact_sim.py) targets the
removed functions and no longer runs. Original status: PLANNED (user: "go
back to first principles ... this is a nightmare").
Replaces the layered edge system. Read edge_death_retrospective.md for the
history; this plan is the "ONE system" its rework section asked for.

## Why
Today's edge behavior is 7 layers, each patching the last, plus the
standing physics that keeps running underneath and fights them:

| # | Layer | Where (beetle_physics.py) | Patched |
|---|-------|---------------------------|---------|
| 1 | Support decision (pivot 7x7 / weight COG 3x3) | floor override block, `_edge_near`, `_cog_floor_height`, `cog_floor_y` | pivot asymmetry |
| 2 | Tip push from over-edge voxels | `calculate_edge_tipping_kernel` (per-arena analytic edge shapes!) | — |
| 3 | Extra downward pull | same kernel, `total_vy` | "snap" |
| 4 | Edge-lip hinge | `_edge_lip_hinge`, `lip_point_kernels` | horn clipping |
| 5 | Straddle softening | `_straddle_score` | hinge butt-pop in gaps |
| 6 | Scramble grip | `edge_scramble_mult` | accidental full grip |
| 7 | Point of no return | `EDGE_NO_RETURN_Y` | — |
| + | Standing physics during falls | `update_physics`: restoring springs (~3442), ground tilt wall (~3572), tilt caps (~3548), floor rest clamp, sticky `on_ground` | fights all of the above |

Every bug this session (pop-ups, flat sinks, slow curve falls, clipping,
wrong-axis tips) was two of these disagreeing.

## First principles
A real beetle at an edge needs three rules:
1. **Gravity** pulls down at the center of mass (COG).
2. **The floor pushes up only at points that touch floor**, and only enough
   to keep them out of it.
3. **Grip comes from the legs that touch.**

Everything else EMERGES:

| Behavior | Emerges as |
|---|---|
| When you lose the floor | COG passes beyond the touching contacts -> gravity torque rotates you over them |
| Which way you tip | about whatever still touches (correct in every direction, every facing) |
| Horn clipping when backing off | the horn touches floor -> floor pushes it up |
| Gaps / bridging | contacts touch on both sides -> both hold you |
| Corners / curves / holes / shrink ring | just "is there floor under this point" — no per-arena shapes |
| Recovering at the edge | grip from legs still touching |
| Butt pop | impossible by construction: contacts only push, damped, capped |

## The model

### Contact points (per beetle type, fixed in body frame)
~12-16 points sampled from the type's geometry caches (`beetle_geo[slot]`):
- 6 (spider/scorpion: 8) LEG TIPS — the lowest voxel of each leg tip cache
- 4 BELLY corners — front-left/right, rear-left/right of the lowest body layer
- ABDOMEN tip, HEAD tip, HORN tip (lowest-forward horn voxel, current horn pitch)
Rebuilt when geometry changes (type pick, horn sizer, rebuild_*_beetle).
Each point carries a role: LEG (gives grip) or BODY (support only).

### Per substep (edge mode only, see gate)
1. ONE batched kernel for all beetles: transform every contact point with the
   EXACT placement math (yaw, then pitch about world Z, then roll about world
   X), look up floor under it (`floor_height_cache` + removed-floor mask:
   shrink 2, board break 1 when not immune, moving hole circle), write
   (world x, y, z, floor_h, touching) per point. One readback for all.
2. For each point over floor with penetration `pen = floor_top - y > 0`:
   normal force `F = K * pen - C * v_point_y`, clamped to `[0, F_MAX]`
   (push only, never pull; damped by the point's own vertical speed).
3. Sum on the body:
   - linear: `vy += (sum F) / m * dt`
   - angular (WORLD-frame tilts, linearized `dy = x*dpitch - z*droll` with
     (x, z) = point offset from the COG): `pitch_v += (sum x*F) / I_p * dt`,
     `roll_v -= (sum z*F) / I_r * dt`
4. Gravity: `vy -= g * dt` at the COG (existing gravity, unchanged).
5. Grip: drive force + speed cap x `min(1, legs_touching / LEGS_FULL)`.
   (Friction-cone per contact is a possible later refinement; not v1.)

### Edge-mode gate (keeps combat feel untouched)
- **Normal mode** (all contacts over floor): today's standing physics runs
  exactly as now — rest clamp, restoring springs, tilt wall, combat code.
- **Edge mode** (>= 1 contact over void AND the beetle is near an edge, or
  already in edge mode): the contact model owns vy/pitch/roll; restoring
  springs, ground tilt wall, grounded tilt caps and the floor rest clamp are
  OFF for that beetle; `on_ground` cleared while no contact touches.
- Exit: all contacts back over floor and touching for ~0.1s -> normal mode.
- Hysteresis on enter/exit so a beetle on an edge doesn't flicker modes.

### Death rule (one rule)
COG below `floor - DEATH_DEPTH` OR no contact touching for `DEATH_AIR_TIME`
while over void -> `is_falling` (controls lock, existing death pipeline).

### Knobs (EDGE TUNING window, replaces today's 12)
| Knob | Meaning |
|---|---|
| Contact Stiffness K | how hard the floor pushes back (too high = jitter) |
| Contact Damping C | kills bounce |
| Rotational Weight | scales I_p / I_r — how fast beetles rotate over an edge |
| Legs For Full Grip | recovery window |
| (+ Death Depth, kept) | point of no return |

## Build phases (branch `edge_contacts`; master toggle EDGE MODEL: NEW / OLD)
Each phase: build -> user plays -> commit. Old model stays playable until
phase 5.

0. **Baseline + harness.** Commit the current state. Master toggle (default
   OLD). Contact trace CSV (`contact_trace.csv`, logs folder): per edge-mode
   substep — slot, mode, per-point touching/pen/force, sums, pitch/roll/vy.
1. **Contact points + overlay (no behavior change).** Per-type point
   extraction + the batched kernel. DEBUG OVERLAY: small markers at every
   contact point, green = touching floor, red = over void, so we SEE what the
   beetle thinks touches. Acceptance: markers sit on the feet/belly/horn for
   every type, in every pose, on every arena.
2. **Forces in edge mode.** Contact forces + gravity + the gate; old layers
   1-7 bypassed when NEW. Acceptance tests (trace + play):
   walk off forward / backward / sideways; diagonal; X-stage corner; donut
   curve + hole; squiggle gap at speed; stand at the side of a hole;
   shrink ring dropping under a still beetle. Every test: no clip, no pop,
   tip direction toward the void, no hang > 0.3s.
3. **Grip + death rule.** Leg-contact grip; unified death rule; recovery
   window tuning.
4. **Tuning pass** with the 4 knobs + SAVE to edge_tuning.json.
5. **Delete the old layers** (tipping kernel + per-arena edge shapes, hinge,
   straddle, scramble, COG support, `_edge_near`), keep the toggle code
   path out. Network check: host-authoritative, guests get the result via
   state sync — verify guest prediction of its OWN beetle near edges.

## Progress log
- 2026-12-19 Phase 0: baseline committed `7a72f1d` (arena_mods), branch
  `edge_contacts` created.
- 2026-12-19 Phase 1 BUILT (untested in game): `extract_contact_points`
  (called from `_rebuild_beetle_impl`): leg tips (lowest, then outermost
  voxel per leg) + belly corners FL/FR/RL/RR of the lowest layer + abdomen
  / chin (centered, lowest) + horn tip (frontmost, default horn pose).
  `contact_world` = exact placement math in numpy; `contact_floor` = floor
  cache + shrink / board break / moving hole as void. Overlay: EDGE TUNING
  window -> CONTACT OVERLAY (or --contactoverlay); debris-pipeline markers
  (green touching / yellow lifted / red void), no new draw call. Synthetic
  test beetle: 13 points, sensible touching + rim results. Phase 1 decided
  in numpy (not a kernel) — 4 x <=16 points, no GPU round trip; revisit
  only if phase 2 profiling says so. To CALIBRATE in game: touching
  tolerance CONTACT_TOUCH_GAP (1.0) vs the real standing height.

- 2026-12-19 Phase 1 bug: overlay showed "0 contacts" in game. Slots 0/1
  get their BOOT geometry from the legacy BLUE_*/RED_* module globals, never
  via rebuild_beetle, so the rebuild hook never fired for them (slots 2/3
  are rebuilt at boot). Fix: `ensure_contacts(slot)` re-extracts whenever
  the slot's body-list object changes, reading BLUE_*/RED_* for 0/1 and
  beetle_geo_lists for 2/3. Extraction itself verified on the REAL
  generate_beetle_geometry output (scratchpad geo_probe.py): rhino 13,
  giraffe 11, stag 12, scorpion 14, spider 13 points. Lesson for phase 2:
  never assume one entry point sets per-slot geometry — key off the data.

- 2026-12-19 Phase 1 DONE (user: "it looks right"): posed HORN contact
  (`_horn_contact_point`: lowest horn voxel in the CURRENT horn pose, exact
  per-type placement transform), fixed body points kept OFF horn voxels
  (the 'chin' had landed on the horn base and floated).
- 2026-12-19 Phase 2 BUILT, offline-verified, untested in game. OFF by
  default (EDGE MODEL button / --edgenew). `_edge_contact_step` from the
  floor block: edge mode while any contact is unsupported; standing physics
  gated off (rest clamp, ground spin damp -> EDGE_SPIN_DAMP, both leveling
  springs, grounded tilt cap, tilt wall); old layers bypassed. Solver =
  sequential push-only impulses, levers from the COM. Offline sim
  (plans/edge_contact_sim.py: real geometry, game substep order) found and
  fixed FIVE design bugs before any play:
  1. game rotates about the PIVOT (feet), not the COM -> a tipping body hung
     at pivot height and flipped/climbed. FIX: COM-preserving rotation (the
     pivot is shifted so the COM only moves with real translation).
  2. points swung UNDER the slab were pushed up (props from below) ->
     EDGE_MAX_PEN 1.5 band.
  3. a body hanging below the rim counted as 'on floor' and left edge mode
     -> under-slab points count as unsupported.
  4. vertical-only contacts made the lip a hinge PIN (pendulum, 250 deg
     tumbles) -> EDGE_COMMIT_TILT 55: past it the lip lets go (TEETER ->
     COMMIT, as the retrospective recommended).
  5. a leg re-entering a floor column from the void while below the top hit
     the slab's SIDE, was treated as top contact -> +1.7 pop. FIX: side
     entry deeper than 0.3 is not a contact (per-point memory).
  + per-slot edge memory cleared on every early exit (respawn safety).
  Result: monotonic, physically consistent thresholds — a beetle tips when
  its COM passes its outermost supporting contact, ~90-100 deg tip, falls
  in 0.5-0.9s, for rhino fwd/back/side, giraffe, scorpion. Known borderline:
  giraffe fwd teeters at 54 deg on its neck (+0.5 rise) — Commit Tilt knob.

- 2026-12-19 user play of phase 2: "really buggy — beetles knocked up ON the
  board fall through" + "giant wind/spawn particles". Fixes:
  6. FALL-THROUGH: the side-entry memory was 'touching last step', so every
     fast LANDING (not touching the step before) was rejected as a side
     entry. Now: a point is legit on top if last step it was an accepted
     contact OR above the floor top over a column; side / under-slab
     entries stay rejected until they rise above the surface. Sim now has a
     knock-up suite (vy 15/30/50, + spin, + roll, scorpion): all land.
  7. GIANT PARTICLES (pre-existing leak, exposed by the big overlay
     markers): cleanup_dead_debris cleared glow/vortex of vacated slots but
     NOT debris_radius -> spawners relying on radius 0 (default) inherited
     a moved particle's custom size. Now cleared.
  LESSON: the offline sim must include every motion the game produces
  (knock-ups, spins, landings), not just walk-offs — the landing bug was
  invisible to the walk-off sweep.

## Risks
- **Spring jitter** if K too high for 60 Hz substeps: start soft, damping
  from day one, cap F; the trace shows oscillation immediately.
- **World-frame tilt representation** (yaw first, then world-axis pitch/
  roll): exact for small tilts, increasingly approximate in big tumbles
  while still touching. Fine for tipping off; watch long rolls in the trace.
- **Mode flicker** at the edge -> hysteresis + minimum time in mode.
- **Combat at edges** (getting shoved off): shoves still come from the
  existing collision code; the contact model only owns support. Test
  rams near edges explicitly.
- **Perf**: one batched kernel + one readback per substep for all beetles in
  edge mode (~0.2-0.3 ms). Zero cost when nobody is near an edge.

## Open questions (decide during phase 2)
- Should BODY contacts (belly/horn) give a little grip (scrabbling on the
  chin) or none?
- Moving hole + board break: same contact model (likely — they are just
  "no floor under this point"), or keep their special rules?
- Ball mode goal pits: same model.
