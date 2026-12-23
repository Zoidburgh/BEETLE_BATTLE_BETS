# Terrain / slopes plan (2026-12-22)

Goal: slopes, hills, dips, raised edges, pillars and moving floors that fight
well, stay consistent, and cost little — built as a few fundamentals, not a
pile of tuning knobs. Flat arenas must stay byte-identical in behavior.

## Where we are (shipped in the working tree)

- **Height map**: terrain arenas define a smooth per-cell height
  (`simulation.terrain_height_grid`); physics samples it bilinearly
  (`terrain_sample`), voxels draw it as stairs (one top voxel per column).
- **Feet support** (`terrain_support`): ground at the 4 leg corners + belly ->
  tilt target + rest height; bridges dips; works at the board edge (feet over
  the void ignored; the edge system still owns falls).
- **Tilt**: the ground level-spring aims at the slope (0 on flat).
- **Downhill pull**: sliders Slope Gravity / Slope Ball Gravity (0 = old feel).
- **Combat**: horn lift + collision push use height above each beetle's own floor.
- **Horn vs ground** (`horn_terrain_contact`): horn rests on slopes, rears the
  beetle up to a cap, past it the slope is a wall.
- **Renderer terrain path**: column-based neighbors, risers, merged tops (fits
  the 4000-quad cap: slope test ~3300).
- **SLOPE TEST arena**: hexagon r50 — north ramp/plateau, south EDGE ramp
  (highest at the drop), bump, dip, flat middle spawns.
- **Temporary slope trace** (`slope_trace.csv` + perf-log summary).

## Trace findings (11:41 session, 3790 steps)

- Floor pushes on slopes (~15-21% of steps, ~0.2 each) = normal climbing.
- Ground/air flips mostly at the plateau crest / steep descents = natural.
- **Root problem: tilt LAG** — actual tilt trails the slope by ~8-10 deg avg,
  up to ~19 deg (p95) while moving/turning -> uphill legs/horn clip into the
  ground. Cause: the slope tilt rides the slow, heavily damped level-spring
  meant for combat recovery.

## Progress (2026-12-22 evening)

- **Step 1 DONE**: tilt follows the ground; feet = each type's real stance
  (_leg_strut_capsules); terrain settings 10 -> 3.
- Fixes found by the trace:
  - horn check measured from the REST height (live y bobbed -> rear-up flicker);
  - EXACT lowest point on terrain (the lowest-point kernel starts from int(y):
    a resting beetle free-fell unseen until it crossed a voxel row = the old
    flat sawtooth the rest clamp masked; rest clamp off on terrain);
  - draw offset +1.0 on terrain (double rounding: int(y) + round(offset) vs
    rounded stairs; measured: deep leg sinks 50% -> ~12%, ~13% hover).
  - TRIED + REVERTED: smoothing/snap band-aids (made it worse); a body-end
    check at guessed underside points (rear-ups flickered ~every step).
- **Step 2 DONE**: solid on planes/ramps/dips. **Design rule**: convex
  features must be much wider than a stance (~22 wide) - a dome the size of
  a beetle pops (feet straddle the crest, the deciding foot keeps switching);
  steepness alone is fine on planes, concave bowls are stable.

## Steps

1. **Tilt follows the ground directly** (fixes the lag/clipping at the root):
   each step the slope target's CHANGE is added straight to pitch/roll; the
   spring only handles the extra (combat) tilt. Same step: settings cleanup —
   derive the footprint (L/W) and belly from each beetle's body size, fix the
   horn gap at half a voxel, delete the horn nudge and the old foot radius.
   Terrain settings: 10 -> 3 (Slope Gravity, Slope Ball Gravity, horn max tilt).
2. **Re-walk the slope test with the trace**; confirm tilt lag ~0, no clipping.
   Then remove the trace.
3. **DROPPED (2026-12-22, user)**: no in-arena walls / pillars / cliffs. Cliffs exist only at the\r
   board EDGE (off the arena), where the edge system already works as intended. A walls\r
   prototype (steepness-based, face-direction blocking) worked in sim but was reverted -\r
   not worth it. Next: TUNE the current terrain.
   (old text) **Step-height limit (walls)**: ground under the LEADING feet more than ~2
   above the stance = a wall (block motion into it), not an instant pop-up.
   Prerequisite for cliffs, plateaus and pillars.
4. **Moving heights**: animate cells of the height map from the shared clock
   (both PCs match); redraw a column only when its rounded height changes.
   Rising under you carries you up, rising beside you is a wall (step 3).
   First test: a pillar on the slope test.
5. **Fall heights relative to the floor**: the point-of-no-return / explosion
   / re-support latch use absolute y (assume floor 0); make them relative to
   the last floor height so falls from raised edges behave like flat ones.
6. **Hazards on terrain** (as needed per arena): mine trigger height + blast
   origin, comet impact height, bomb lob target, geyser save math.
7. **Arenas**: bowl-with-a-hole mode, plateaus with ramps, pillar arenas.

## Rules

- One targeted change per problem; no stacked smoothing/snap band-aids.
- Flat arenas unchanged (slope 0, floor height 0).
- Perf: terrain sampling stays well under 0.5 ms/frame; batch lookups if needed.

## Horn underside profiles (2026-12-22) - TRIED, REVERTED

Result: transform port was exact (1e-5 voxel vs the GPU), but the profile took
EVERY voxel ahead of the horn pivot (the drawing's rotate zone) - that includes
the front of the HEAD at ground level (profile points at y 0) -> 576 rear-ups in
1618 steps + 162 wall stops (5-sample lines: 268 in a 7200-step match). Back on
the 5-samples-per-line check (works well). If revisited: keep only voxels that
are really horn (above the head / past the face), not the whole rotate zone.

Original plan:

Problem: the horn-vs-ground check samples straight base->tip lines (the
COMBAT collision segments). Curved/thick horns (Hercules bottom jaw) sag
below the line -> clipping. Tried + reverted: a GPU every-horn-voxel pass
(felt jittery). Plan:
1. **Profile per beetle**, built from its own voxels on every geometry change
   (type, horn/body size, slider rebuilds, remote configs): horn voxels by the
   drawing's own per-type rules, split into arms (stag L/R, Hercules jaws,
   rhino prongs, Atlas cephalic vs fixed, scorpion claws, giraffe chain), the
   LOWEST voxel per slice base->tip, thinned to ~10 points per arm.
2. **Per step**: numpy port of the drawing's horn transform (per-type pivots
   and rotations + body yaw/pitch/roll), all points at once.
3. **Offline proof**: every type, random poses, numpy transform vs the real GPU
   transform must agree to a fraction of a voxel before it ships.
4. **Use** in horn_terrain_contact (rest height, target tilt, same rear-up +
   28 deg cap). Combat collision segments untouched.
5. In-game test (Hercules turning/pitching, stag, giraffe, scorpion) + trace.
Perf: ~20-30 points/beetle/step vectorized ~40-60us, terrain arenas only;
profile build only on geometry change.

## Per-voxel ground clearance (2026-12-22) - DONE, works

Result (log 22:44): body + legs feel great, tilt error 2.2 -> 1.3 deg, the SMALL MOUND no
longer pops (big pushes 3% of steps) -> small mounds ARE fine now (the old 'convex features
must be wider than a stance' rule is obsolete). Remaining: horn clips on curved ground (a dome
is all 'corners'; 5 samples per horn line leave ~3-voxel gaps) -> 9 samples.

Original plan:

**Gap:** floor contact = the beetle's real lowest voxel (body + legs + leg tips,
rotated) vs ONE floor height. Exact on flat boards; on terrain the ground differs
under each part, so every terrain fix so far patched one part (feet plane, horn
samples) while legs over higher ground, the abdomen, head and leg middles still
sink. Log 22:36: floor push on 70% of steps, horn rear-ups 19% of steps.

**Fix:** measure each voxel's clearance above the ground DIRECTLY UNDER IT and
rest the beetle so the worst one sits on its ground. Height only - tilt keeps
the feet plane + follow (driving tilt from voxels was what made the horn voxel
pass jittery). Horn zone excluded (the 5-sample rear-up owns the horn, so a
horn on a slope can't lift the whole body).

Steps:
1. **Kernel**: extend the existing lowest-point batch pass (same voxels, same
   launch). Per voxel also compute its world x/z, bilinear ground height from
   floor_height_cache (4 reads; voxels over the void skipped - the edge system
   owns falls), clearance = voxel y - ground. Output per slot: old lowest y AND
   min clearance + which part decided it (body/leg/tip). Terrain arenas use the
   batch pass even for a single beetle (no change to the per-slot kernels).
2. **Contact**: on terrain, penetration = 0.5 - min clearance (same push, same
   1.2 cap, same exact-height measurement). floor_y stays as the void/edge
   presence signal. rest_y for the horn check = y + 0.5 - min clearance.
3. **Keep**: feet plane tilt + tilt-follow, horn 5-sample rear-up, edge system,
   rest-clamp-off on terrain. Flat arenas: the old path, byte-identical.
4. **Offline proof** (before any in-game test): real geometry for every type,
   Python reference vs kernel clearance must match; cases: flat (= old result),
   ramp, dip (bridged on the walls), bump straddle (belly), backing into a rise
   (abdomen), edge ramp at the drop.
5. **Trace**: clearance + deciding part per step; perf: fl_beetles timing.
6. **Then simplify** if it holds: the feet-plane "contact" (lowest modeled
   foot) becomes unused for height; keep it for tilt only.

Risks: animated legs vs the static leg cache (small); a deciding voxel switching
between parts on bumpy ground (height-only + the 1.2 cap keeps it a push, not a
pop). Perf: same pass + 4 reads per voxel, measured in the log.

## Interior cliffs (2026-12-23, DESIGN - user wants to test them after all)

Test feature: SLOPE TEST north plateau (+6) now ends in a sheer cliff at x = 20
over open floor (x 20..35). Climb the ramp to walk/charge off it; approach the
face from the floor side.

**Today (baseline)**: walking off = you hang on while ANY leg/body voxel is over
the top (edge tipping only knows void), then drop straight down and land fine
(fall_ref follows the ground under you, so it's not a death fall). Walking in
from below = popped up the cliff (floor push up to 1.2/step) unless a long
horn hits the face first (rear-up cap 28 deg -> horn wall).

**A. Stopping - steep faces push SIDEWAYS** (do first):
- Build a per-cell "too steep" mask + slope-direction field with the height map
  (Taichi fields, terrain arenas only; > 45 deg = steep).
- In the clearance pass: a body/leg/tip voxel that is in the ground over a
  STEEP cell whose ground is clearly above the beetle's support is a FACE
  contact: it does not count toward the vertical push; instead it adds a
  horizontal push-out along the face's downhill direction (depth-weighted).
- Python: remove velocity into the face + a capped positional nudge out.
- Horns stay out (rear-up owns them; a long horn poking a face is acceptable).
- Result: bump into cliffs from any angle, slide along them; gentle slopes
  unaffected (no steep cells).

**B. Falling off - big drops act like the board edge** (after A is tested):
- The edge system (edge-near, COG support, lip scans, tipping kernel shape
  fallback) treats "void" as floor <= -100. Generalize per beetle: ground more
  than ~2 below the ground it stands on (fall_ref) counts as an edge.
- Result: walking off a cliff tips you over it like the board edge (same tuned
  timing/hinge), then you land on the floor below instead of dying.
- Risk: touches the most-tuned system; flat arenas must stay byte-identical.

Perf: A adds 1 field read per voxel in the existing pass; B reuses the edge
system's scans with a per-beetle reference height.

## ARENA DESIGN RULES for terrain (user, 2026-12-23 - after testing)

- **Interior slopes: max 2.5 height per voxel (~68 deg).** Climbable, hard but
  worth it, reads naturally (tested: the plateau sides + the steep drop).
  Interior sheer cliffs / walls / pillars: NOT used (a 20-high sheer face popped
  you up from below; the sideways-push "cliff face" system was built + reverted).
- **Sides facing OFF the board edge can be fully vertical** (falling off works;
  deaths only start over the void, burst/removal at fixed levels).
- Small domes/bumps are fine (per-voxel clearance fixed the pop).
- Tall terrain: up to +24 (cleanup on arena switch covers rows 41-60); floor
  quads cap 4800 - a 68 deg face costs a riser per cell, check the count.