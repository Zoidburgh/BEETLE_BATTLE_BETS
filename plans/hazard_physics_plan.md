# All hazards on the new physics (agreed 2026-12-27, built while the user sleeps)

Goal: comet, sandstorm, tornado, geyser and UFO push beetles, balls and the bomb by the same rules as hits, bomb, mines and landing wind.
Only behind HIT SYSTEM / BALL SYSTEM = 1; the old code stays for 0 (removed later with the other old rules).

## Rules for every hazard
1. A push lands on the SPOT it reaches. Sliding, hopping, tipping and turning come out of that one push. No separate made-up shove / lift / tip / spin amounts,
   no aftershove (`comet_shove_effects`), no turning a beetle by writing its rotation.
2. Weight counts. Balls and the bomb react by the same rule, no special 2.2 x / 3 x.
3. WIND: nothing gets faster than the air. The body catches air over all its voxels (no "horn tip counts as the rim" tricks).
4. No band-aids. If one seems needed: leave that hazard on the old rule, write down why, go on with the next.
5. First version = about as strong as today (typical distance, height, tilt measured old against new), without the crazy outliers. The user tunes afterwards: 1-3 named numbers per hazard.
6. Looks, timing, paths and warnings stay as they are.

## What each one does today -> new
| Hazard | Today | New |
|---|---|---|
| Comet | floor impact: already the mine's blast (new rule). Direct hit: fixed kick + pop + tip + 0.4 s shove; ball 3 x | direct hit = one hit at the touched spot, along the comet's fall |
| Sandstorm | push, lift, tip and yaw wobble added every step, no speed limit, ball 3 x | moving air along the wind (`_wind_push` made general), wall = faster air |
| Tornado | suction, swirl, lift, tip, direct turning; "horn counts"; outward fling flips on at height 14 | moving air that circles, sucks in and rises, per body part; the turning comes from the air; thrown out where the air at the top blows out |
| Geyser | fling with aimed direction, spin, righting, stronger when tumbling | a real jet of water: pushes what is in it; the jet itself leans toward the board (still tends to save), nothing turns anyone upright |
| UFO laser | huge push every step + 0.7 s shove | one bang where the beam hits |
| UFO beam | all physics, no spring, no single victim: a moving column of rising air that sucks in; while it moves it also picks up everyone it moves into; heavy ones hang lower or resist |

## Order (one local commit each, undo one without the others)
1. General wind function (landing wind must stay exactly the same: checked with spawn_wind_even_check.py)
2. Comet  3. Sandstorm  4. Tornado  5. Geyser  6. UFO laser + beam
7. Report: table old / new per hazard, the tuning numbers, what was not checked

## User's decisions
- Slopes LATER: the user thinks about changing the hard limit on the slope angle first.
- Short runs of the real game allowed while the user sleeps, only for crashes / errors.
- Easy to undo in parts: one commit per hazard, commits that make sense, a clear test plan at the end. Few numbers per hazard, all with a real meaning (air speed, reach, ...).

## Checks per hazard (simulator, real game functions)
All 8 types + ball + bomb, several distances and facings: distance, top speed, height, tilt, turn; outliers = far above their neighbours; nobody faster than the air; NaN / errors.
