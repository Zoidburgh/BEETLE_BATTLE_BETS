# BOTS (2026-12-30)
User: good, but no crazy key jitter; people think of more than one thing at a time; horn low and to the side of other horns, then sweep in + up + turn in ONE motion; adapt to the
situation, edges, horn shapes; a moving horn beats a still one; be mindful of slopes.

## DONE, waits for the user's test
- Feet: `_bot_way_out`, `_bot_way_round`, `_bot_turn`, `_bot_fingers` (no flipping on narrow boards). Check: `bot_keys_check.py`.
- Horn: `_bot_side` (which side to come from: where it is already, where there is floor, rather the one that shoves the enemy at a drop), `_bot_horn_keys` (weave low, sweep just before the
  touch, a step back when stuck), `_bot_horn` (lowest / highest / reach / swing direction read from the drawn shape: the same key swings a rhino's horn left and a hercules' right).
- Sweep tests, enemy turned / tipped: rhino head-on lift 1 / 73 deg, far out + in + up + body turn 66 / 59. Hercules, atlas, giraffe: horn nearly straight, body turns in (46 / 73, 56 / 33, 60 / 62).
- New against old brain, same beetle (`bot_duel_check.py`, 20 s fights; per minute, gives : takes): bridge falls 6.6 : 2.8, s tipped 7.8 : 1.9; crater tipped 8.4 : 1.9; flat 7.9 : 2.2.
- SPIDER (user 2026-12-30: lob patches onto bare ground, walk on them, web players, save silk for clear shots): `_bot_spider`, `_bot_heading` (bends its way over silk when that is quicker),
  `_bot_web` (map of floor silk, `floor_silk_map_kernel`). Slow lob = patches (never below 45 of 100 silk), fast shot = players: turns its back 20-50 voxels off, walks away while it shoots, then
  charges the slowed one. Simulated (`bot_silk_check.py`, 40 s fights): silk off the board 61-92% -> 0-13%, hits the player 0-2% -> 14-64%, their speed x0.97 -> x0.61-0.77, spider x1.03 -> x1.11.
  Left: on silk only ~1/8 of the time (lobs land 23+ behind it, fights are closer than that); other bots do not avoid silk.
- Scorpion / bombardier shots 2026-12-30 (`_bot_shot`, `_bot_shoot`, `bot_shots_check.py`): real flight path, leading, height (body tilt / tail), hills, drop behind the target, patience. Drops that hit: venom 56 -> 83%, spray 47 -> 64%. User tests.
- Left: the bombardier does nothing but shoot and push. 0.2 ms per bot and step (was 0.11).

## SLOPES 2026-12-30, part 1 done, waits for the user's test
- MEASURED (`slope_climb_check.py`): every beetle walks up everything (68 deg too), nobody slips. Speed uphill at the steepest: hercules, scorpion, giraffe about 60-65%, rhino 87%, the others full.
  So no "too steep", no run-up, no going round a hill: dropped from the plan.
- High ground gives no steady advantage in a clash (thrown up, higher : lower; crater and halfpipe 4 : 1.5, saddle, tilt and funnel 1.5 : 3, koth even): "stand above them" dropped too.
- REAL faults found (`bot_slopes_check.py`), none about one arena: (1) tilt was measured from level, so on a hill over 29 deg a bot took itself for knocked over and stopped walking;
  (2) no way round a hole, only rays: now the walking distance over the real floor (`_bot_far`, `_bot_path`), only when the straight way is blocked; (3) it backed off from an edge with nobody
  touching it, and any small drift near an edge counted as danger (`BOT_EDGE_AHEAD`).
- Seconds a minute standing stuck, before -> now: koth 53 -> 4, funnel 38 -> 4, figure 8 14 -> 2, square bridge 14 -> 1.5, ring 9 -> 1.5, donut 7 -> 1, ridge 5 -> 2; flat, bridge, crater, x stage as before.
  Falls about even against the old brain. In the funnel they fall in more (2.4 a minute): they fight there now instead of standing around. 0.17-0.27 ms per bot and step, worst 2.9.
## LEFT: part 2, after the user's test
- HORN: low means low over the ground AHEAD: uphill the lowest pose may dig into the hill, downhill reach lower. Enemy above: go under. Enemy below: sweep sideways. Measure first if it matters.
