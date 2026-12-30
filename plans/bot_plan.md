# BOTS (2026-12-30)
User: good, but no crazy key jitter; people think of more than one thing at a time; horn low and to the side of other horns, then sweep in + up + turn in ONE motion; adapt to the
situation, edges, horn shapes; a moving horn beats a still one; be mindful of slopes.

## DONE, waits for the user's test
- Feet: `_bot_way_out`, `_bot_way_round`, `_bot_turn`, `_bot_fingers` (no flipping on narrow boards). Check: `bot_keys_check.py`.
- Horn: `_bot_side` (which side to come from: where it is already, where there is floor, rather the one that shoves the enemy at a drop), `_bot_horn_keys` (weave low, sweep just before the
  touch, a step back when stuck), `_bot_horn` (lowest / highest / reach / swing direction read from the drawn shape: the same key swings a rhino's horn left and a hercules' right).
- Sweep tests, enemy turned / tipped: rhino head-on lift 1 / 73 deg, far out + in + up + body turn 66 / 59. Hercules, atlas, giraffe: horn nearly straight, body turns in (46 / 73, 56 / 33, 60 / 62).
- New against old brain, same beetle (`bot_duel_check.py`, 20 s fights; per minute, gives : takes): bridge falls 6.6 : 2.8, s tipped 7.8 : 1.9; crater tipped 8.4 : 1.9; flat 7.9 : 2.2.
- Left: spider still moves its abdomen / silk at random; bombardier only aims shots; ring fights are rare (they circle the hole). 0.2 ms per bot and step (was 0.11).

## PLAN: SLOPES (not built; user wants the plan first)
Today a bot knows only "floor" or "no floor". A steep hill looks like flat ground to it.
1. MEASURE (few minutes): how steep each beetle still walks up from standing and with a run-up, how fast it slides down. These numbers, not guesses, decide "too steep".
2. SEE: the floor probe also reads the height every voxel out: steepest rise, steepest fall and height difference on the way, in the same 16 directions. A slope is never a drop; a drop is only no floor.
3. WALK: `_bot_way_round` / `_bot_way_out` get a cost for each direction: too steep up = blocked (go round, or take a run-up if that is enough), steep = slower, sideways on steep = slides.
   Slipping: nose uphill and walk, so the claws hold.
4. FIGHT: prefers standing above the enemy; charges down, does not charge up something it cannot get over; does not back off downhill toward an edge; shoves the enemy downhill or into the funnel.
5. HORN: low means low over the ground AHEAD (uphill the lowest pose digs into the hill and pushes the beetle itself off); downhill reach lower. Enemy above: go under. Enemy below: sweep sideways, not up.
6. CHECK: duels on the 8 sloped arenas against today's brain, falls into the funnel by itself, time stuck on a hillside, key jitter.
Order: 1-3 first, user plays, then 4-5.
