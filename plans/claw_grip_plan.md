# CLAW GRIP: feet hold on to what they touch, up to a limit (planned 2026-12-29; S1 slopes + S2 edges BUILT, user tests; S3 per type next. CLAW_GRIP 1.32, user: better)

User: one rule for slopes and board edges, one universal value now, a per-type value (identity) later.

## The rule
    grip = CLAW_GRIP x (type's own, 1.0 for now) / (type's weight) x share of the feet that touch x how well they hold right now      (1.0 = carries its own weight)
Feet only HOLD. They cancel gravity's pull up to the grip, what is left over still pulls. They never push: walking stays the legs' drive.
WEIGHT COUNTS (user 2026-12-29): claws have a strength of their own, a heavier beetle has more to hold up. Same as walking (drive / weight, ACCEL_MASS_LINK).
Share of the feet = weighted like the stance (`_stand_on`), so 6 or 8 legs makes no difference by itself.

Why not a limit on all leg force: walking pushes 1.07 weights, a full charge 2.7 (MOVE_FORCE 120 x 2.5 against gravity 112). Any limit that
matters on a slope would break charging on flat ground.

How well they hold (all exists already, no new numbers):
- in the air / thrown up: 0
- after a real hit: 0, comes back over the same fade as KNOCK SLIDE (`slip_timer`), so hits still push down slopes and off edges
- venom / spray sliding (`drop_slide`), on ice: 0
- body tipped by a hit: same fade as the drive and Bracing (TILT_DRIVE_START)
- standing on another beetle: 0 (shells are smooth)

## Slopes
Pull along a slope = sin(angle): 10 deg 0.17, 20 deg 0.34, 45 deg 0.71, 53 deg 0.80, 68 deg 0.93.
- No key, or pressing uphill but being dragged down: feet hold. Below the limit: stands still. Above it: only the rest pulls.
- Walking up: legs are busy walking, full pull, same speeds as now. When it gets too steep it stops and holds instead of sliding back (if the grip is enough).
- Crossing a slope: the feet hold against slipping down sideways (user asked about facing 2026-12-29). Walking down, charging: as now.
- Horn leaning on a wall, no key: the nose's weight pushed the body back up to 8 voxels/s; the claws hold that too (`_nose_shove`).
- Bobbing + drifting at standstill (user 2026-12-29): a nose nothing holds circled round level for ever (now falls straight back), and a resting horn nudged the body along (`_claws_hold`: the nose gives instead). Left: a beetle lying right on the board edge hops as a part goes on / off the board = S2. `claw_still_check.py`.
- Horn lowered onto a higher slope / the ball bowl rim pushed the beetle away (user 2026-12-29): the horn now grips the wall it leans on (HORN_GRIP, was only for sideways rocking), claws hold the rest. No keys pressed only. `horn_down_check.py`. Left: hercules / atlas right up against 60+ deg walls still give 0.5-2 voxels.
- Turned a bit, the leaning horn swept down the wall and turned the body, up to 58 deg (user 2026-12-29, "like a wiper"): the claws hold sliding and twisting together with one strength. No keys only. `horn_wiper_check.py`.
- A foot counts as touching as far down as its leg bends (LEG_BEND_REACH).
- Flat ground, flat arenas: pull is 0, so exactly as now.

## Edges
- Only when the player presses toward the board (forward or backward, whichever way that is). No key = tips exactly as now, same as the slope peak
  (user: "no extra grip on edge, keep it the same").
- Feet that touch count: on top of the board, or on its side within leg reach below the top.
- They pull the body back around the edge: grip x how far those feet are inside the edge, against weight x how far the weight is outside.
  Strong enough = it comes back up and in. Not = it still falls, slower.
- Barely over: saved. Far over, few feet left, or just hit: not. No timer, no cooldown.
- BUILT: `_edge_claws`, used in `_edge_fall`. Saved with the weight about 2 voxels over, nose out (back feet well inside); back end out: hardly, all feet are
  past the edge then, only the front claws hold the rim. Just hit: about 1 less. `edge_save_check.py`. NOT done: a beetle lying right on the edge still hops (a part goes on / off the board).
- Below the no-return line (5 under the board) nothing changes: gone.
- `_edge_clear` stays: a part never comes up through the board.

## The number
Start CLAW_GRIP 0.8 = a rhino (weight 1) stands still up to about 53 degrees with all feet down and slips slowly on the steepest walls (68).
With the user's weights of 2026-12-29: spider (0.78) + bombardier (0.81) hold on every wall, giraffe 49 deg, stag 42, atlas 36, hercules + scorpion 33.
Higher = parking on walls + more saves at the edge. 0 = off (as now).

## Steps (each its own commit; user tests after S1 and after S2)
- Bracing keeps its own weight rule (grip against the OTHER one's weight, `_hit_brace`).
- S0 Measure today: standing drift per angle, walking up / down, hit slide on slopes, how often each type can save itself at an edge (now: only while feet are on top).
- S1 Slopes: `_claw_grip(b)` + used where SLOPE_PULL is applied. Slider "Claw Grip (0 off)" next to "Slope Pull".
  Check: no drift below the limit, flat exactly the same, hits on slopes slide as far as before, climbing speeds the same, no shaking around standstill.
- S2 Edges: same function in `_edge_fall` + `_edge_lean`. Check: no key = same falls as now; saves by how far over; no hanging for long; no clipping
  (edge_fall_check, edge_death_check, edge_bridge_check, edge_shake_check).
- S3 Per type: key `grip` in BEETLE_TYPE_STATS (1.0), slider in BEETLE TUNING, saved in beetle_tuning.json (files without it = 1.0). User tunes.
- S4 Clean up: old SLOPE_GRAVITY and the 0-switches, once the user is happy.

## Watch
- Fewer ring-outs. Beetles sitting still on steep ground. Bots: do not see steep ground and do not know how to claw back (they press toward their target).
- Wind (storm, tornado, spawn wind) keeps its own rules; grip only answers gravity.

## Open, user decides later
- Should a type with strong claws also be harder to push (Bracing)? Fits, but is a second effect of one number. Not in S1-S3.
