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
3. **Step-height limit (walls)**: ground under the LEADING feet more than ~2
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
