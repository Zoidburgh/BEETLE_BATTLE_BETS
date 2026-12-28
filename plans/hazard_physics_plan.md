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

## RESULT (built 2026-12-27, user tests next)
Simulator, rhino, old -> new. Every hazard on its own commit.
| Hazard | Commit | Old -> new | Numbers to tune (top of `beetle_physics.py` or near the function) |
|---|---|---|---|
| (shared air) | 382abb3, fbf07f6 | - | `AIR_GRIP` 6 (how hard air grabs), `AIR_ON_BALL` 0.5 |
| Sandstorm | 834fc54 | one storm, standing: moved 31-37 -> 33-36, tilt 55-57 -> 20-33 | `SANDSTORM_AIR` (between walls, wall), `SANDSTORM_RISE` |
| Tornado | 3f7adfa | tilt 76-93 -> 18-47, turned 600-980 -> 90-190 deg, ends 10-19 -> 5-25 away | `TORNADO_AIR` (whirl, suck, rise), `TORNADO_CORE`, `TORNADO_TOP` |
| Comet | feda09b | direct hit moved 14-54 -> 27-42 | `COMET_WEIGHT`, `COMET_BLAST_MULT` |
| UFO laser | 36bbd50 | moved about 20 -> 17-26, tilt 53-98 -> 9-29 | `UFO_LASER_POWER` (times a bomb right next to you) |
| UFO beam | 0d5cbf6 | one victim -> everyone in it, also on the move | `UFO_BEAM_AIR` (toward the middle, up), `UFO_BEAM_REACH` |
| Geyser | 1bb4eba | standing with horn over it: moved 22-28 -> 4-8, up 19-24 -> 8-14; falling: moved 21-44 -> 17-36, tumbling | `GEYSER_WATER` (up, toward the board), `WATER_GRIP` |

Undo one: put its name in `OLD_HAZARDS` (near `_new_rule_for`), e.g. `OLD_HAZARDS = ('tornado',)`: exactly the old numbers again, checked for all six. `git revert` only goes
cleanly for tornado and geyser (the others touch neighbouring lines).

Real game: bot runs with every hazard on (all 8 types), no crash, no broken numbers.
Not checked: how it feels; ball or bomb in hazards in the real game (only simulator; geysers are off while the BALL is on, as before); sloped arenas; board edges with wind; online (hazards use the old rule there).
Landing wind: unchanged, still its own code (`_wind_push`); could move onto the shared air.

## After the user's first test (2026-12-27)
Geyser "pretty good", bomb with ball fine for now (maybe tune later).
- Tornado too calm -> `TORNADO_AIR` (45, 22, 60) -> (50, 52, 85). Faster whirl alone made it calmer (threw them out before they turned or rose): suction holds them in, then they rise.
- Then "less throw, more lift" -> (25, 40, 110, 10), `TORNADO_TOP` 14 -> 16. The outward wind at the top was the suction number turned round; it is now its own 4th number (the throw). Rhino passing over: moved 29-42 -> 15-24, up to 21.5 high every time (was 4-18).
- Then "more lift, a bit more spin" -> (35, 70, 105, 0), `TORNADO_TOP` 16 -> 20. More rise or swirl alone does not spin them more (out of the top sooner); more suction holds them in. Averages, rhino: height 19.5 -> 24, turned 117 -> 186 deg, moved 17.5 -> 16.7.
- Then "about 25% more lift" -> (35, 70, 120, 0), `TORNADO_TOP` 20 -> 25. Averages: rhino 24 -> 30 high, hercules 22.5 -> 29; spin and distance about the same.
- Then "predictable: suck in, up, round, spit out, no crazy tilt" (2026-12-28) -> new funnel: turns like one solid piece, rises alike everywhere (the narrow rising core, `TORNADO_CORE`, lifted one end first = the tilt), slow air with a firm grip `TORNADO_GRIP`; `TORNADO_AIR` (55, 60, 30, 28), `TORNADO_TOP` 22. Check: `tornado_ride_check.py`.
- Then stronger at the base, weaker spit-out (twice) -> `TORNADO_AIR` (55, 85, 40, 20), whirl slows to half at the top: the whirl is most of the throw (throw 28 -> 14 alone took off only 5%). Rhino leaves at 44 -> 25.
- Then "upside down and stuck in the middle" (2026-12-29) -> the top blows out from the very middle (full speed 3 from it); a beetle rights itself in moving air as in still air (`_carried_by_air` removed, all moving air: tornado tilt 48 -> 22, UFO beam 45 -> 12, geyser and storm about the same). Check: `tornado_stuck_check.py`.
- The real cause of "upside down" (user: "its edge i think"): over a hole / past the edge the tipping push of the edge (5 x gravity, no height limit) went on while the tornado carried you: 30 of 36 rhino rides upside down, now 0. Off while moving air carries it (`_carried_by_air`), and leveling is on then. Check: `tornado_edge_check.py`. STILL SO after a hit throws someone over the edge high up: the push starts at once, not only at floor height.
- "Does not spin enough" -> `TORNADO_AIR` (110, 120, 35, 20), whirl a quarter at the top: turned about 200 -> 330 deg, thrown out the same.
- "100% more spin on you" (2026-12-29) -> a longer ride, not faster air (that tilts them past 90 again and gives only +50%): lift 60 at the ground, 20 from 10 high on (new number in `TORNADO_AIR`), `TORNADO_TOP` 25. Rhino turns 330 -> 600 deg, ride 1.3 -> 2.1 s.
- "Spits out too slowly, stronger push, lower" (2026-12-29) -> throw 20 -> 40 over 5 of height instead of 10, `TORNADO_TOP` 22, climb 20 -> 17 to keep the turns. Rhino: 1.4 -> 0.6 s up at the top, leaves at 27 -> 38 (44 was too strong), 6 lower.
- "50% more power" -> throw 40 -> 72 (they leave about 40-50% faster; the number alone +50% gave +30%).
- "Throwing me too far" -> throw 72 -> 52 (between 40 = not powerful enough and 72 = too far).
- "50% weaker" -> throw 52 -> 26 and whirl a tenth at the top (was a quarter): rhino leaves at 45 -> 23, lands 49 -> 36 away.
- "Cut too much spin at the top" -> whirl a quarter at the top again, throw 26 -> 20 so they land as far as before: turns 68 -> 108 deg up there (rhino), leaves at 23 -> 28. A tighter whirl at the top did not help.
- "Suck radius at the bottom 20% too big" -> `TORNADO_FOOT` 0.8: the air reaches 16 out at the ground (was 20), 20 at the top as before; everyone is caught about 4 nearer, the ride is the same.
- Comet sweet spot (between legs and floor): any touch, even a toe, gave the full burst (36-41 far), 2 voxels beside it 14-25. Now the burst counts the distance to every outer voxel: direct typical 16, at most 27.
- Comet on the back felt like a mine under you: its burst used the mine rule (always up). Now it pushes every outer voxel away from the comet (`COMET_BURST`), from where the comet really is (the reported spot was a corner of the 7 wide box, up to 3 too deep). Floor hits unchanged.
  Open: a standing beetle hit dead center on the back barely reacts (the floor takes all of a push straight down, legs do not spring).
- Laser: same burst as the comet (`_burst_hit`), where the beam first touches you: from the top down and away, sideways when you walk into it. `UFO_LASER_POWER` 230 (now in the unit of `COMET_BURST`), `UFO_LASER_REACH` 18.
- Proposed, not decided: bomb and mines on `_burst_hit` too (a bomb bursting right above a rhino now shoves it 44-53 sideways as if it lay beside it), and springy legs (one number) so a push straight down gives a squash and a small hop.
- Laser too weak -> `UFO_LASER_POWER` 0.8 -> 1.6.
- NEW APPROACH (user 2026-12-28): explosions are moving air too (`air_burst`): a short dense puff that spreads from the spot, and its echo off the floor (pressed down, then lifted). One event for whoever is near, no "who was touched", pushed per body part by `_air_push`. Comet `COMET_BURST`, laser `UFO_LASER_BURST` = (reach, air speed); shared `BURST_WAVE`, `BURST_TIME`, `BURST_GRIP`. The laser also explodes on the floor if it touched nobody. Springy legs, `_burst_hit`, `COMET_WEIGHT` are gone. Check: `burst_check.py`.
  Next: landing wind on the shared air, then bomb + mines on `air_burst` (match how they feel now).
- Comet on the horn did not press it down: the rock hits again with its own weight first (`comet_hit`, `COMET_WEIGHT` 1.0), the floor holds against hazards only at the feet (`_on_its_feet`), tips run free until level (`tipped_free`). Same feet rule for beetle hits was tried: lifts got weaker, not used. Rhino horn tip: 8 deg / 2.4 voxels down; hercules none (lower horn stands on the floor); stag nose goes UP.
- REPLACED (2026-12-28): the puff left dead spots (on the back / horn 0-5 voxels, a near miss 20-30: the sideways pushes cancel, the floor eats the rest). Now an explosion is ONE hit (`_burst_hit`): how hard = only how near (`BURST_TOUCH`), which way = away from it in 3D, dead center = the way it flew, `BURST_BOUNCE` = what the floor gives back. No puff, echo, `comet_hit`, `COMET_WEIGHT`. `COMET_BURST` / `UFO_LASER_BURST` = (reach, speed for a rhino). 76 direct hits: all 14-31 voxels. Tornado, beam, sandstorm, geyser: air push as before.
- Comet on top of the horn still only slid the beetle: the push went from the spot to the middle of the body = mostly backwards. Now down / up comes from the side of the part it touches (on top of a horn = down), and the floor gives back through the feet on the OTHER side, so the side that was hit goes down. Horn tip hit: rhino nose 47 deg down (tip 10.7 -> 2.7 high), atlas / giraffe 62, stag 16, hercules 13 (lower horn on the floor). Direct hits slide less: 7-29.
- User: pushed too long, slides too far. The hit is instant, but the feet slipped 0.7 s after it (KNOCKBACK_GRACE, made for fights). Explosions have their own `BURST_SLIP` 0.3 s: same kick and tilt, rhino slides up to about a third less (max 31 -> 20).
- Explosion visual (user: match the timing, round instead of flat): `spawn_burst`, started by `air_burst` itself = same spot, same moment. Bright shell = the wave (`BURST_WAVE`, reach + `BURST_TOUCH`), fire behind it, smoke gone after 0.25-0.45 s. Comet orange, laser green (`BURST_COLOR`). Old rule keeps its old effects (`_burst_shown`).
- User: a bit longer, with the smoke layers from before, in all directions. `spawn_burst` now: shell 0.1 s (= the hit), fire 0.2-0.4, embers 0.35-0.7, outer smoke 0.5-0.85, inner smoke 0.6-1.0 (250 particles per explosion, was 170; the old flat one about 125).
- User: comet 25% harder (`COMET_BURST` power 55 -> 69), smoke less far out (outer 20 -> at most 13 voxels, inner 10 -> 8). Ball flies up to 94 voxels from a comet on its side now: watch.
- User: hit reaches clearly past the animation. The hit went to 20 voxels, the fire you see mostly to about 11. Comet + laser reach 14 -> 8 (+ `BURST_TOUCH` 6 = 14 in all), the fire now fills 50-100% of that, smoke stays the size it was. Direct hits as strong as before.
- User: many comets feel much weaker than others, floor bounce? Cause: the bounce only came when the beetle stood; about 2 voxels off the floor (hop, just hit by another comet) it was slammed down and the floor swallowed it (body rose 1.5 instead of 4). Now the slam is remembered (`slammed`) and given back when it reaches the floor (`_slam_bounce`, both places that stop a fall). `BURST_BOUNCE` 0.5 -> 0.75: body rises 7 (rhino, on the back), standing or in a hop. Laser too.
- Laser share (user: feels like 20%, not 40): the order came from the attack number alone, so every match began with 6 beams, 26% lasers in the first 60. Now `_ufo_beams`: of every 5 attacks 2 are the laser, order new each match (`ufo_order_seed`; online the shared `hazard_seed`). Found: offline `hazard_seed` is always 42, so comets, board break and geysers get the same order every offline match (not changed).
- User: all hazards different each match. One `hazard_seed`, new in every `reset_match` (`_new_hazard_seed`; it was 42 offline, bot-match restarts kept theirs), a real guest still gets the host's. Comet strip direction / place and the saucer's spots came from the attack number alone: they start at `_match_turn` now. Geysers already were new each match. `ufo_order_seed` is gone.
- BOMB on the explosion rule too (`BOMB_BURST` reach, power; from its underside; `BOMB_BURST_RISE` = what the floor throws back up; `BOMB_BURST_BALL` = share for a ball), look = `spawn_burst` with 2 x the sparks. Matched to the old bomb on the floor (`plans/combat_audit_tools/bomb_check.py`: rhino 12-20 off about as far, tilt a bit more); on the back / horn / over it: slams down and bounces instead of 40-50 sideways. A ball right under it bounces 15 up (did nothing before). Mines stay as they were (user: they feel good). Next: drop / landing wind.
- User: bomb 30% stronger, same range (`BOMB_BURST` power 105 -> 136, ball too), look less messy: `spawn_burst(..., tidy=1)` = clean layers one after the other (double white shell, fire red / orange / yellow from outside in, even smoke that starts inside, no loose embers). Comet and laser keep the loose look.
- User: the last layers stay too close in. Bomb: fire steps end at 0.94 / 0.81 / 0.68 of the reach (were 0.86 / 0.66 / 0.46), smoke at about 0.9 and 0.65 (were 0.6 and 0.3).
- User: a satisfying 3D smoke swirl in the middle of the bomb, last to fade. `spawn_smoke_swirl` + `stir_smoke` (`SMOKE_SWIRL` = radius, seconds, roll, spin): 240 puffs in light and dark arms, moved by the flow of a smoke ring (up in the middle, out over the top, down outside) that also turns. Ends after about 2.3 s. Bomb only.
- User: swirl rises too much, voxels too big, lasts too long. Now flat (`SMOKE_SWIRL_TALL` 0.5) and does not climb, puffs 0.32-0.44 (were 0.5-0.86), over after 0.95 s (rest of the blast: about 0.7), turns and rolls faster to still be seen.
- User: swirl a bit wider, fade a bit earlier. `SMOKE_SWIRL` radius 15 -> 20 (same height), 0.95 -> 0.8 s.
- User: swirl more organized and really spherical. Smoke ring flow is out: now 4 ribbons (light / dark) wind from the top around a ball of radius 19, 4 more around a half as big one inside, all turning together (`spawn_smoke_swirl`, `stir_smoke`, `SMOKE_SWIRL` = radius, seconds, spin). On the floor the upper half, in the air the whole ball. No random scatter, 288 puffs, 0.8 s, fades from the lower ends to the top.
- User: the swirl must open up as far as the blast hits. Its size is the reach of the explosion now (38.4 for the bomb, follows `BOMB_BURST`), never ahead of the shell; 480 puffs so the ribbons stay closed. `SMOKE_SWIRL` = seconds, spin.
- User: too far out, back to just a bit wider than before (19). Swirl = 0.62 of the reach = 24 (third number of `SMOKE_SWIRL`), 360 puffs.
- User: bomb hits too far compared with what you see. Reach 38 -> 30 voxels from the nearest part (`BOMB_BURST` 32.4 -> 24 + `BURST_TOUCH` 6), close up as strong as before; the look keeps its size (`BOMB_BURST_LOOK` 38.4). Mines are still set off by it within 32.
- LASER is a beam, not an explosion (user 2026-12-28: "like you stepped on a mine"): it pushes the part it touches level away from the beam (`_burst_hit(beam=True)`), so it spins you; never up; its tip presses down with only `UFO_LASER_PRESS` 0.3. Power 65 -> 97.5. Rhino hit on the back: high 8.5 -> 1.5, head turned 57 -> 177 degrees. `laser_check.py`. Comet and bomb unchanged.
- LASER touch (user 2026-12-28: hits feel late, explosion in the middle of the beam): `_laser_touch` looks at the exact voxels against the drawn beam (`UFO_LASER_WIDE` 2.5), not at the voxels of the last picture; the explosion is drawn where it touches; one shot = one full hit in all (`ufo_zapped`): a weak push from beside no longer uses up the real one. Pushed where it is hit, so a hit on the horn tips it back; the legs on the far side bend (no feet in `_hit_answer`), so the floor does not throw it up: tilt 20-38, no more throws 3 times as far (`laser_spread_check.py`). Same idea could help other hits that lift beetles off the floor by tipping them.
