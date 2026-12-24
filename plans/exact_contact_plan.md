# Exact contact (no ghost pushes) — plan (2026-12-24)

## Problem (measured)
User: walking a horn into the dummy pushes it ~1 voxel before the horn visibly touches.
Offline emulation of the game's own grid contact rule (two rhinos closing, 12 random
sub-voxel starts each):

| approach | drawn gap when the grid first says "contact" |
|---|---|
| head-on, horns meet | median +0.49, max +1.09 |
| horn into the side of the head | median +0.87, max +1.25 |
| 20 deg angle | median +0.65, max +1.11 |

The analytic layers (leg cage, body-spine push) did NOT fire in these approaches.

## Cause
1. Beetles are DRAWN at their exact position, but STAMPED into the grid at whole
   cells (int() of the center; the dropped fraction is added back only when
   drawing: renderer.owner_frac_offset, + the quantized-yaw residual). Two beetles'
   grid copies can be up to ~1 voxel closer than what is drawn.
2. Grid "contact" = neighbouring cells (8 neighbours incl. diagonals, +-1 row);
   drawn voxels are balls of radius 0.41 -> neighbours show 0.19 daylight,
   diagonals 0.6.

## Design (grid detects, exact voxels measure)
The drawn position of every beetle voxel is EXACTLY derivable from the grid:
`cell - 64 + owner frac offset (+ owner rotation residual about its pivot)` —
the per-voxel rounding is baked into both the stamp and the drawing. So:

- `_column_pair_contact` keeps its rule as the CANDIDATE test (nothing new is ever
  asserted by approximate shapes — the rule from the 3 failed analytic attempts).
- When a column says contact (beetle-beetle pairs only), confirm it: look at the
  two beetles' voxels in that 3x3 column neighbourhood (+-1 cell in every axis —
  touching drawn balls can never be further apart, since the fraction difference
  is < 1) and compute their DRAWN distance. Contact only if some pair of drawn
  balls touches (distance <= 2 x drawn radius).
- Uses the same frac/residual the renderer used for the stamp the grid holds
  (both come from the last render frame), so it measures exactly what is on screen.
- Ball pairs unchanged (they have their own analytic manifold + +-2 row rules).
- Leg-tip-only tolerance (-2) unchanged; the new check only removes false
  positives, never adds contacts.
- Kill switch: physics slider/toggle "Exact Contact" (1 = new, 0 = old rule) for
  live A/B (the old-feel end, per the physics-feel compass).

Cost: the confirm only runs in columns the old rule already flagged (a handful
around the contact) -> a few thousand cell reads per colliding pair per step.

## Known limits / risks
- Contact starts later by up to ~1 voxel: a very fast ram can get a fraction of a
  voxel deeper before the response — the anti-clip layers (shaft, body-sep, cross
  detector) already handle depth. Watch: deep-clip counts in the perf log.
- Cells shared by both beetles hold only one owner (known grid gotcha); deep
  overlap still has many neighbouring pairs, so it stays detected.
- Diagonal-vertical touches the old rule already misses stay missed (no regression).
- Kernel change -> one recompile on the next boot.

## Testing
Claude (offline, before handing over):
1. Emulation harness (same as the measurement): drawn gap at first contact should
   drop to ~0 (no daylight), across head-on / side / angled / several types.
2. Same harness pushed INTO overlap: contact must still be detected at every depth
   (no misses introduced).
3. py_compile; then commit locally.

User (in game):
1. Dummy: walk the horn into the dummy head-on, at an angle, into the side of its
   head, and into its horn. The push should start when things visibly touch.
   Toggle "Exact Contact" off/on to compare.
2. A few minutes of bot fights: shoving, horn grinds, tip battles, flips — does
   anything feel weaker/softer, or clip more?
3. Save a perf log after a fight (Exact Contact on); one more with it off if
   anything feels different — Claude compares the collision stats (deep clips,
   horn crossings, contact counts).
No auto canaries (user rule) — a bot canary only if the user asks.

## Offline results (built 2026-12-24)
Drawn position = grid cell + owner frac (+ residual) — i.e. the per-voxel rounding IS
on screen (an earlier measurement using exact offsets was wrong; redone).
- First contact, OLD rule: +0.51 / +0.94 / +1.17 median daylight (head-on / side /
  20 deg), max +1.42. NEW: first step the drawn balls touch (-0.02..-0.08), 0 misses.
- Overlap sweep with realistic shared cells (one owner per cell): 0/85 missed. This
  needed the TANGLE rule: rows INTERLEAVED in one column = contact without confirm
  (shared cells can't be measured); only ADJACENT rows / neighbour columns confirm.
- Neighbour-column candidates take +-1 row when exact is on (every possible touching
  pair is a candidate; the confirm decides) — the old rule missed diagonal-vertical.
- Real Taichi functions compiled in a test kernel: 2.2s compile, matches the
  emulation 520/520 (exact on and off). LESSON: the first version unrolled the
  3x3 x 27 neighbour loops with ti.static -> compile ballooned to 13 GB; plain
  loops now.
