# OPEN LIST: everything skipped, postponed or promised (started 2026-12-26)
One place so nothing gets lost. Tick off or delete when done. Details: `hit_system_plan.md`, `ball_hit_plan.md`, `terrain_arenas_plan.md`.

## 0. ROUGH ORDER (agreed with user 2026-12-26; a guide, can change any time)
**NEXT STEPS (agreed with user 2027-01-01):** (1) s1 stag done, fights today's stag. (2) Parity check training <-> real game, and only MEASURE speed: what takes the time inside a training fight, fresh fps baseline of the game.
(3) GHOST (between the steps): copying our bot works (train_your_beetle_plan.md, RESULT OF THE GHOST TEST), recorder is in the game (window LEARNED FIGHTER, "Record how I play"). WAITS FOR THE USER: ~10 min as rhino against a rhino of level 3-5, then make the ghost, train that level against it (and one without the ghost), blind test. (3) Test "does teaching make different beetles": explain the plan to the user first, they want to learn the machine learning behind it. DONE 2027-01-01: they get better but hardly specialise (train_your_beetle_plan.md, RESULT OF TEST 1). (4) Old edge code out: DONE 2027-01-01. (5) The 8 on/off switches out: DONE 2027-01-01. (6) Old BALL arena out: DONE 2027-01-01.
(7) One fight step: DONE 2027-01-01, game and training call the same functions (`fight_step_plan.md`; part B, a file of its own, still open). Next: stats per beetle. (8) Speed.

1. **Finish beetle physics:** butt / side lifts weak (start here), jitter when walking + turning into someone, small jumps on another's back,
   giraffe neck pinching the ball (seen only in the simulator), horn rear-up on steep slopes. (Details in 1, 2, 4.)
2. **Skipped checks** (section 3): simulator first, user plays only where feel matters. Bomb onto the new ball physics (B6).
3. **User's tuning pass** (section 5), mostly 1v1 so low fps doesn't blur the feel. Claude gives a short list of the few sliders that matter.
4. ~~Remove the old hit rules~~ DONE 2026-12-31 (beetles, ball, hazards). The old edge code is gone too (2027-01-01).
5. **Optimize**, old vs new must give the same hits. Start: beetle-on-beetle hits (`bc_response`: 3.1 ms average, 6-15 ms in most of the slowest frames),
   **BEFORE IT: old ways out.** (1) OLD EDGE CODE: OUT 2027-01-01 (about 1 600 lines, 21 functions and kernels; ten offline check scripts in plans/combat_audit_tools still name it, adapt them when they are needed; window EDGE TUNING, slider Edge System; 40 training fights bit for bit the same, real game checked). The user's OK (2027-01-01: "they feel good overall, but we might need more tuning at some point"). Tuning stays: Tip Speed, Grip (all + per type), lip steepness per arena.
   (2) Pure on/off switches: OUT 2027-01-01 (about 1 300 lines, the hand-written horn / leg shapes too): Exact Contact, Real Shapes, Slope Fixes, Tip Over Edges, Spin About Weight, Ground Hits, Wall Push, Horn Follows Tilt. Old audit scripts that set them compare nothing any more. SEEN, small: the perf log counters pairs_checked, voxel_collisions, max_contact_cluster, body_sep_pushes, horn_crossing... stay at 0 (what fed them went out with the old hit rules): take the dead lines out or feed them again. (3) Old BALL arena: OUT 2027-01-01 (about 1 000 lines: rim, ice ring, goal pits, 27 ball settings nothing read any more; protocol v22). SEEN, small: the camera keeps following somebody off the classic ring only left and right of it, a leftover of the old goals (`_in_goal_lane`); on bigger boards it should follow everywhere over the board.
   STAY, these are strengths to tune even if 0 says "old": Slope Pull, Slope Momentum, Slope Speed, Slope Leg Strength, Allowance Along Slope, Charge From Running, venom / hazard tip, wind-up, running out, slides. Must play the same.
   **FIRST STEP, before any speeding up (user 2027-01-01): ONE FIGHT STEP for the game and the training**, DONE 2027-01-01 (`fight_step_plan.md`). Now every speedup counts for both.
   then drawing, then the slow full rebuild. Baseline: perf_20261226_213524_4p (BALL BOWL, 4 rhinos, 3 balls): 45 fps, ~24.5 ms a frame,
   physics 7.5, scene 7.1, present 3.0, beetles 2.5, gui 1.8. 60 fps = save ~8 ms. If fps gets in the way of tuning, do the hit speedup before 3.
6. **Wider world**, sideways only: 128 -> 192 (idea, not decided). Fixes the ladybug being cut off in BALL BOWL (only the middle 124 is drawn, the bowl uses ~116).
   Work: 128 and its middle 64 are written into several hundred places, each needs checking. Forces a full rebuild, so fix the slow one first.
7. **One big test arena** with 4 players, check fps.
8. **6 players / 3v3:** colliding pairs 6 -> 15; colors, spawns, lives, menus, camera, online are built for 4. Local with bots first, online last.
0. **THE FIGHT PLAYER (priority, but WAIT for the user's go, 2027-01-01)**, recorded fights played back in the game + finding the fun ones by surprise: `fight_player_plan.md`. For progress videos, the trailer, later the dreams.
0. **NEW EYES for the learned fighter** (own shape first, then slopes, hazards, weapons): `ml_fighter_plan.md` "NEW EYES". Before the next big training.
9. **TRAIN YOUR BEETLE** (user's vision 2027-01-01: players spend a training budget, beetles auto-battle; plan soon): the vision `game_vision.md`, building it `train_your_beetle_plan.md`. First a test whether specialising works
   (about an hour of laptop time), and the brain storage: old brains take new inputs, each brain file says run + physics version, a list per beetle, best brains copied into the repo.

## 1. User is testing now
- [ ] Weevil neck goes 20 deg further out (Pitch Up Max 15 -> 35, user 2026-12-30). Reach up to 28, so the distance beyond which a pair is skipped is one number now, `PAIR_REACH` 60 (was 52 and 45). User play-tests.
- [ ] Weevil neck 2 voxels shorter at every shaft length, its end part stops 1 voxel above the floor by its real shape (`_pitch_limits`); default shape fully down: end 1 high straight ahead, 5 all the way to the side (was 3 and 7). User play-tests. The training world bent its neck at a made-up joint before 2026-12-30: older weevil numbers are wrong.
- [ ] Spider standing on a webbed beetle gets the floor-silk boost from the strands under its own feet (`silk_under_feet_kernel`), user play-tests.
- [x] TRIED AND TAKEN BACK (user 2026-12-30: it was fine before): feet hold on another beetle's back by Grip (commit 394a553). Backs stay smooth: quick to walk on, hardly any braking, not carried along.
- [ ] Beetle resting on another one trembled (2026-12-30): a drawn voxel clicks a whole place further at a tiny tilt and the beetle was popped up a voxel at once. Now only what they really moved into each other is undone at once, the click is eased out (`_move_apart`, moved). 123 resting spots, 2 s each: 365 -> 28 jumps, 49 -> 27 bobbing. LEFT: single voxels blinking and slow bobbing in some spots, because the tilt settles right where a voxel clicks. Real cure = the voxel shape only changes once the tilt really changed (drawing AND physics); ask the user first.
- [ ] TUNING PASS (2026-12-30): BEETLE TUNING shows only 11 knobs (`GAME_KNOBS`), rest behind SHOW ADVANCED; TYPE IDENTITY got Grip x and, for scorpion / bombardier / spider, Weapon Strength x. SAVE ALL TUNING writes game_tuning.json (goes over the values in the code) + beetle_tuning.json. After the user's tuning: plan baselines together. First suspects: atlas pushes 2 x as far as the rest, giraffe weak (full charge only after 3.6 s), bombardier full after 0.8 s.
- [ ] Before release: bake game_tuning.json AND beetle_tuning.json into the code or ship them (the .spec files name neither); TYPE IDENTITY + BEETLE TUNING closed on load again.
- [ ] Turning on the spot is 30% faster than on the walk: after letting go that now comes as the beetle really slows down (`_stand_turn`), not at once (tap off forward in full charge = whip around). Holding forward / back and turning on the spot are unchanged.
- [ ] Throw Sideways (2026-12-30, slider "New: Throw Sideways", THROW_SIDE, 1 = as before, user set 0.5 for now): how much of what Throw Height adds also goes level. User tunes the swipe launches with it; then fix the number and drop the slider.
- [ ] Running out (2026-12-30, slider "New: Running Out", 0.14 s x weight to half speed, 0 = old): letting go no longer wipes the charge and cuts a full charge to walking speed in one step; the charge fades with the speed (`_coast`, `_charge_fades`). Hits and shoves unchanged.
- [ ] Air levelling (slider "New: Air Levelling", AIR_LEVEL, 1 = as always): user set 0.5; the spin brake in the air (AIRBORNE_DAMPING 0.95) stays for now, maybe tune later. Bots, 48 fights each: usual tilt on landing 22 deg at 1, 28 at 0.6, 39 at 0.3, 51 at 0; landing over 90 deg 1 / 0 / 1 / 9 %.
- [ ] Wind-up (2026-12-30): horn / tail / aim 0.12 s, turning 0.08 s to full speed, x weight, braking 0.04 s (`_windup`). Sliders right under "New: Slide After Hard Hit". Walking was already right. Once it stays: retrain the learned fighter (with human-like fingers and the fight going on after a win); level 7 won 26 of 30 with it, 30 of 30 before.
- [ ] SPIDER BOT'S SILK (user 2026-12-30), confirm in play: patches, webbing players, is the slowing too much with several spiders? `bot_plan.md`.
- [ ] BOTS' HORN (user 2026-12-30), confirm in play: low + from the side, then in + up + turn in one motion. NEXT, planned only: bots on slopes. `bot_plan.md`.
- [ ] BOTS JITTER (user 2026-12-30: "just jittering on narrow bridges, wasn't a huge issue"), confirm in play. Flipped because: the way out was the average of all directions (the two ends of a
      bridge cancel out), every limit was one number judged 60 times a second, and "go to them" and "edge" took turns with a hole in between. Now `_bot_way_out`, `_bot_way_round` (walks round a
      hole), `_bot_turn`, `_bot_fingers` (keys held a moment). Mock fights, narrow boards: worst second 45-60 key changes -> 9-16, falls 5 -> 8 in 40 min of bot time, twice as much contact.
      `bot_keys_check.py`. Not run in the real game. Not in this: watching everybody, not only the nearest (idea, ask first).
- [ ] BALL BOWL: look, goals, camera (3rd person not checked), goal holes (beetles fall in: yes, user; made 50% bigger 2026-12-26), beetles near the top edge,
      Bowl Ball Roll. Never run in the real game by Claude, only simulator + offline pictures.
- [ ] Edge, tipping (logs 2026-12-26 22:32 / 22:33), confirm in play: (1) SPAZZING = the floor lifted a tipped beetle onto its end hanging beside the board (y 1.8 -> 16 in 2 steps):
      now it holds only parts above the board (`_hangs_below`), tipped over 40 deg with an end hanging = keeps falling. (2) WHIPLASH for the one next to it: the edge's made-up
      tipping speed no longer counts as a swing in hits (`_made_up_speed`), and the tipping one makes the room. Terrain arenas: (1) had its own check already, (2) applies too.
- [ ] Venom / bombardier (user 2026-12-27: some venom hits knock way further), confirm in play: the long slide (KNOCK_SLIDE) and spin (Turn Slip) now belong to real hits only
      (`slip_timer`). Weapons and hazards opened the same window without a direction, so they slid along the victim's LAST hit, 2-3 x too far. Venom spin +50% (user), bombardier spin
      about the same, shots landing beside the head / butt now turn them a little. `splash_turn_check.py`. Bombs, geysers, comets: same slide fix, not measured.
- [ ] Venom / bombardier smooth (user 2026-12-27: jerky on hit), confirm in play: with HIT SYSTEM on each drop is a small real push (`_drop_hit`, numbers VENOM_DROP / SPRAY_DROP), so the
      burst builds up. Weight counts now: a hercules tips far less from venom than a rhino (it was equal). Drops landing on the ground still use the old splash push (already smooth).
      `spray_feel_check.py`.
- [ ] VENOM SPIN smoother (user 2026-12-27: still too sudden), confirm in play: while drops hit (+0.4 s) the feet hold a turn only as hard as they hold the slide (`drop_slide`, 12% per
      step instead of 35%), and the drops' extra spin went from 13 x to 3.3 x (bombardier 2 x to 0.5 x). `venom_spin_check.py`.
- [ ] Venom +50% (user 2026-12-27) and no more "too fresh to hit" rule for shots on beetles (19% of venom flew through a thin part point blank, now 0): confirm in play. `shot_hits_check.py`.
- [ ] Shots on a BALL are on the ball's new hit math (2026-12-27), confirm in play: a drop has a little weight and its own speed and splats on the round surface (`_drop_on_ball`,
      weight from VENOM_DROP / SPRAY_DROP; splash = the same drops, weaker). Before: one venom drop = +39 speed, any weight, any spot, from 2 voxels away. `shot_ball_check.py`.
      Venom also bursts upward and takes the ball along (VENOM_ON_BALL), bombardier drops count 1.5 x (SPRAY_ON_BALL): user 2026-12-27.
- [ ] BOMB on the ball's physics (B6, 2026-12-27), confirm in play: same flight, floor, beetle, ball and shot rules, own numbers in `BOMB_KIND` (weight 0.6 = 2 balls, bounce 0.25, lift 2, roll
      drag 0.4), radius 5 (`BOMB_RADIUS`) and a bigger portal. Same throw as before but a bit slower (normal gravity). Balls of different weight share a hit by weight. `bomb_ball_check.py`.
      Not checked: BALL BOWL with the bomb, sloped arenas (it rests as on flat ground there, as before), a mine or geyser throwing it, old BALL arena (bomb is 4 there, one shared shape).
- [ ] AIR DRAG off beetles too (2026-12-28, user; was 1.5% per step): same as the ball, confirm in play, Hit Strength maybe a bit down. Also gone: the older drag on up / down speed, the walking speed limit in mid-air (came back 0.7 s after a hit), the 5% cut right after a hit. Left on purpose: tumble brake, turn slip, self-leveling in the air (they bring beetles back on their feet), speed limits.
- [ ] BALL BOUNCE keeps its level speed (2026-12-28, user saw it stop after 1-2 bounces): Roll Drag only counts for the part of a landing that stays down. Balls hit into the air go 2-3 times as far; confirm in play (bomb too), then maybe Lift / Bounce down. Check: `ball_bounce_check.py`.
- [ ] MINE TRIGGER = real touch of drawn voxels (`_touches_mine`, 2026-12-28, `mine_touch_check.py`), confirm in play. Its blast counts from the nearest part too now (`MINE_REACH`, power 2.0 -> 1.6, `mine_reach_check.py`): a leg tip on it gets the full push, bystanders are hit from farther off. `mine_hit_flag` is unused now: take it out with the next field change.
- [ ] EXPLOSIONS (bomb + mines) on the new hit rule (2026-12-27), confirm in play: one push on the side that faces the blast (`_blast_hit`, BLAST_HIT / BLAST_BALL), so it turns you and ball weight
      counts; no separate shove afterwards. Matched to the old distances, then bomb +30%, mines +100% (user, `BOMB_POWER` / `MINE_POWER`); user 2026-12-27: "things are good". A blast on the floor no longer presses you down. `blast_check.py`, `blast_ball_check.py`. Other hazards: section 2.
- [ ] COMING BACK after dying (user 2026-12-27), confirm in play: once assembled it just falls with gravity, full control like any beetle in the air, no pin; landing on somebody is fine and
      uses the normal back landing (user: that was fine, leave it). The wind is moving air on the new rule (`_wind_push`, `SPAWN_WIND...`, reach 16):
      starts 1.2 s before it is let go, gust 0.25 s before, push and dust all over 0.25 s AFTER it is let go (it never feels its own wind); gets under the near side: they lean ~25 deg; it is real moving air: nothing gets faster than it (52 x strength), on the ground or in the air, equally fast in the inner half; strength = averaged over the whole body (it was the nearest bit: horn in the middle = thrown twice as hard), `spawn_wind_even_check.py`; feet slip in the gust; dust = rings along the floor with the same number (`_spawn_wind_step`, `spawn_wind_ring`). TRIED AND REJECTED: nothing may lift it / who is in the way moves aside = slammed to the floor. Left in the simulator: landing half on someone it can still come up 1-5
      voxels: it tips, its low side reaches the floor, nothing stops the tipping there and it levers itself up. A floor that holds that side brought it to ~1, but changes ALL back
      landings (stays up there longer), so not in; only if the user still sees it. `spawn_drop_check.py`. Seen on the way: TRI-PAD's ghost forms at the landing spot, but the beetle
      then flies in from the middle (`_hover_arena` lacks it).
- [ ] TWO COMING BACK at about the same time (user 2026-12-27: the 2nd one's wind blew the 1st off the board), confirm in play: no protection for the one that just came back (was a band-aid, taken out): the wind
      itself can no longer throw anyone far, in the air it moves them less than on the ground. They may land on each other. SPAWN POINTS stay as each arena has them (user: good for consistent testing, maybe change some per arena later); picking a free spot
      for the 2nd one was built and taken out again.
- [ ] On the scorpion's back, jumping through the tail (log 22:34): push-apart went UP first by up to 8 voxels, now only over bumps up to 1.5 (`_way_out`). Confirm in play.
- [ ] Beetle shaking / thrown up to y 30 at a goal's upper corner (log 2026-12-26 17:23): fixed in `_down_a_goal` + `_bowl_lip`, confirm in play.
- [ ] Bowl rim steeper + a bit higher at the end, so it LOOKS like nobody can get out (built 2026-12-26: confirm look, camera, FPS - its floor needs the LARGE drawing tier now).
- [ ] Beetles climbing the bowl's rim with leg tips over the edge (`_over_the_lip`): fights and big hits up there, look from the near side.
- [ ] Pulsing at the bowl's rim (logs 2026-12-26 17:41): fixed in the simulator (`_foot_ground`, `rim_holds_r2`, `_over_the_lip`; check `bowl_pulse_check.py`), confirm in play. Left: small pulses for stag / spider charging at a slant.
- [x] SHADOW PAST AN EDGE (user 2026-12-28), FIXED, user: fine for now: it went out as soon as its middle was past the edge (half or nothing); now the part over the board stays (`build_shadow_discs`: the fan starts at the board's nearest spot).
- [ ] HAZARDS ON SLOPES, BUILT 2026-12-28 in 4 commits (undo one = revert it), NOT play-tested. (1) mines, comets, bomb, laser use the real ground, mines lie where it is not steep; (2) tornado stands on the ground, the saucer flies over hills (`_ufo_y`), geysers shoot from the rim next to them;
      (3) moving hole, board break, shrinking edge cut out of the sloped floor as real edges (`mark_open_columns`, `_rim_sd`; `_floor_gone`, `_ground_now`); (4) storm wind and sand follow the ground (`SANDSTORM_HUGS`). Checks: `hazard_slope_check.py`, `floor_cut_check.py`, `storm_slope_check.py`. Flat boards identical (`hazard_check.py`, `hit_clip_check.py`).
      Left: the storm throws higher on steep sides (koth: 13 at most, flat 2), tune if it annoys; bots do not see steep ground; the old rules (online) still count from height 0. Perf: ice, hole, break rebuild the whole floor every frame.
- [x] SHADOW CUTOUTS where slopes meet (user 2026-12-28), FIXED, user: fine for now: discs have 8 rings of points now and follow the ground (renderer `SHADOW_DISC_RINGS`; hidden part dunes 26% -> 0, koth 18% -> 2%). `shadow_drape_check.py`. Perf sprint: +71 KB mesh upload a frame, fewer rings if needed.
- [x] HORN JITTER of a standing beetle in the BALL BOWL (user 2026-12-28), FIXED, user: fine for now: the horn check forgot that rearing up also lifts the beetle over its far feet, so it reared up, was clear, dropped, every step; and it zeroed small rear-ups that were still needed. All sloped arenas (`horn_terrain_contact`): nose kicks about halved (0.56 -> 0.25 a second, biggest 22 -> 10 deg), horn as clear of the ground as before. `ball_rest_check.py`, `horn_slope_check.py`. Left: 1 of 144, a ball pressed hard into the horn tip.
- [ ] Ridge behind the bowl's goals (2026-12-26, `bowl_ridge_check.py`): confirm in play. To tune: `ridge_slope` (0.5; higher = you slide in sooner), `ridge_up`. Goals moved 2 in for it: more shots score than before (aimed test 66 -> 111 of 150).
- [ ] Popping up on the goal ridge (user 2026-12-26): fixed in the simulator (lean over the hole in `terrain_support`, top of the ridge curved), confirm in play. Left: now and then one bump for hercules / scorpion / spider or when walking.

## 2. Next builds
- [ ] Ball on the new hit system: B0-B5 built 2026-12-26 (BALL SYSTEM slider, default on for now), NOT play-tested. To try: every type, 3-4 beetles on one ball, claws, ball on a back, 3 balls.
- [ ] Ball size: BALL BOWL has radius 5 (`ball_r`, user tried 6).
- [x] Ball rolling, floor, slopes, ball against ball on real physics (2026-12-26, user: "conform to physics properly"). NOT play-tested. Watch: floatier (gravity now as for beetles, was x1.8),
      silk and ice circles under the ball never tried.
- [ ] SLOW FULL REBUILD (user: later, 2026-12-26): one start step, "P2j floor merge + ice" (4 terrain drawing kernels in renderer.py: merge_terrain_smooth, emit_terrain_rim,
      merge_terrain_rects, emit_terrain_underlay), takes 219 of 289 s when everything is rebuilt, and ~5.5 s of every normal start. Time each, split / simplify the slow one, same look.
      Rebuild of everything happens when a Taichi field is added / removed / changes shape, or the cache is lost: warn the user before such a change.
- [ ] Giraffe: ball pinched under its neck; the beetles' own balance rule holds the neck down, so the ball is squeezed out by position (beetle side, not the ball's).
- [ ] B4b ball's numbers from the arena (size, weight, bounce, look), (B6 bomb: done, see 1).
- [ ] HAZARDS on the new physics (built 2026-12-27): sandstorm, tornado, comet, UFO laser + beam, geyser. User tests + tunes: `hazard_physics_plan.md`, RESULT. `OLD_HAZARDS` puts one back.
- [ ] LANDING WIND again (user 2026-12-27: "not terrible for now"): tune or rework it together with the other hazards, one kind of wind for all of them.
  - REWORKED 2026-12-28 as a cushion of air under the beetle (`_spawn_air_push`, on `_air_push`; `SPAWN_AIR` speed + reach, `SPAWN_AIR_GRIP`, `SPAWN_AIR_PUFF`; look `spawn_rotor_dust` + `stir_rotor_dust` (dust under a landing helicopter; rings, a loose cloud and a neat dome were all disliked); checks `spawn_air_check.py`, `spawn_drop_check.py`): goes along with the beetle as it drops and steers, last puff when it touches down. User play-tests. OPEN: it can still push somebody off where the board is narrower than about 25-30 around the spot (barbell, tri-pad, hourglass, donut, figure 8, yin-yang, bridges, squiggle, bubbles, lily): user 2026-12-28: leave it.
  - 2026-12-29 (user: second spawn in a row threw the first way out from under it): the air slows to nothing over its last 8 voxels (`SPAWN_AIR_SLOWS`). Rhino right under it: in the air 35 -> 22 fast, ends 27-35 -> 20-25 away; standing 23-28 -> 19-24.
  - 2026-12-29 (user: push radius too big, past the animation): it ends where the dust is drawn, 15-18 -> 13-15.6, last puff 23.4 -> 18.1; slows over the last 6 (was 8).
  - FIXED 2026-12-28: stutter when a horn was inside a beetle that turns solid (shoved out up to 3.8 voxels in one step; anti-clip glide smooths only 1.5). It floats up on its cushion while it comes together (`_spawn_rise_step`, `spawn_horn_check.py`). Air around the whole beetle or stronger air did not help: the camper leans back and its horn comes up higher.
- [x] CHARGE + LIFT (user 2026-12-27: lifted ones land on the lifter's back too often, not pushed back enough), user: "working well for now": Throw Height now also strengthens the
      level part of a lift. Simulator (charge_lift_check.py): back speed 15 -> 23, height 4.2 -> 3.6. Landing on the back SOMETIMES is wanted.
- [ ] SCRAPE FIX (2026-12-27), confirm in play: Throw Height only strengthens the push of the lift itself, not the shells' grip on a tumbling victim. Worst hit of 336 (all 8 types,
      `eight_types_check.py`) 143 -> 76; height and landings on the back the same.
- [ ] WEIGHT when charged (user 2026-12-27 tries "option 2"), confirm in play: Bracing counts the weight difference (`_hit_brace(against=)`): against a heavier one the feet slip more,
      against a lighter one less, same weight as before. Simulator: bombardier throws heavy ones 21 -> 15 voxels, rhino 15 -> 14. Too little? "Option 3" = the weight difference squared.
- [ ] LEG TIPS CUT OFF (user 2026-12-27, flat ground, while turning), confirm in play: on a slight lean the drawn tilt (3 deg steps) rounded a standing foot into the floor's grid row,
      and those voxels are left out. Now it is stamped one row up and drawn that much lower (`_stamp_row`). Simulator: 16% of the steps at a lean of 0.5-5 deg -> 0. Slopes: not done.
- [ ] BALL SYSTEM default back / decide before release, like HIT SYSTEM.

## 3. Checks we skipped (new hit system)
- [ ] (simulator done 2026-12-27, `eight_types_check.py`: no dead hits, no sinking in) ALL 8 TYPES against each other, in real play: rhino, stag, hercules, scorpion, atlas, giraffe, spider, bombardier. Smoke test runs all 8 without
      errors, but most tuning fights used only a few. Look at: scorpion tail (counts as a horn, upside down), spider and bombardier bodies, stag claws.
- [x] 3-4 beetles at once (simulator 2026-12-27, `pile_check.py`): fine, most inside each other 0.05 s, no harder hits than with 2. SPEED for the optimize step: 4 squeezed together cost
      ~8 ms per step for the hits, 1% of steps 21 ms.
- [ ] (simulator 2026-12-27, `slope_fights_check.py`, 7 of 8 arenas: throws and overlap like flat. OPEN: funnel not tested, the bots fall in the hole at once; after hard throws parts were up to
      13 voxels in the ground on halfpipe, 9 koth, ~1% of the time: real or only the simulator? look in play) Moving fights on the real sloped arenas (only single hits on slopes were simulated; user: "feels pretty good").
- [ ] Hazards + new hits: geysers, bomb, tornado, shrinking edge, broken board, moving hole.
- [ ] FPS on the slower mini PC, with the new hits.

## 4. Known weak spots (fix as part of the whole system, no band-aids)
- [ ] Butt and side lifts are weak. MAIN CAUSE FIXED 2026-12-26 (`_drawn_touch`, user to test): the grid saw a touch at 0.9 between voxel middles, the push-apart keeps
      cubes 1.0 apart, so walking square into a butt / side was often no hit at all, only slid along. Now what is drawn decides, same hit math.
      Simulator (Strength 2, Throw 4.2, Lift Tip 8), feet up / tilt: rhino butt 0 / 0 -> 1.0 / 23, side 0 / 0 -> 1.6 / 32. Stag + hercules butt 0 in that test, but the user CAN lift with them in play (angle, timing): fine, leave it.
      Also: stutter when turning into someone 21 -> 1-3% of steps; hits at Throw Height 3 throw higher than before (most 11 -> 19 voxels), watch for too strong.
- [ ] On another beetle's back: small hops, about one voxel straight up (2-3% of steps). Cause: a tilting body's voxels click over to the next height. Easing it out (2026-12-27) made
      fewer hops but looked jerkier on screen (it sinks in and comes up again), so not in. Instead only the DRAWING glides the whole lift (`_hit_glide_step`, 2026-12-27): strong jerks
      7.0 -> 3.4% of steps in a copy of the glide math, not yet run through the real function; confirm in play. Barely noticed by the user: good enough unless they say so.
- [ ] Jitter when walking + turning into someone: FIXED 2026-12-27 in the simulator (`LEG_BEND` in `_move_apart`; user's idea: it is the legs), confirm in play. One leg voxel clicking over to the
      next grid place shoved both beetles; legs now give and ease apart, body and horn stay solid. Stutter 16 -> 5% (them), 11 -> 1.5% (you). `leg_bend_check.py`.

## 5. TUNING, the user's big pass (still lots to do)
Best after 2 and 3, so it doesn't have to be done twice. Claude owes: short instructions, which slider does what, in which order, only the few that matter.
- [ ] Main ones: Hit Strength (0.67, was 1.1; user 2026-12-28, after the air brake was removed), Throw Height (4.35), Lift Tip (17, was 13.6; user 2026-12-28; both "working well for now": how much a lift tips instead of throws), Bracing (0.85, same day).
      User likes turning from hits: leave Turn Slip 0.99 / Bracing 0.85 / Lift Tip 17 / Spin unless they ask.
- [ ] Per beetle type (weight, speed, horns): user does it, saved in `beetle_tuning.json`. Never overwrite it.
- [ ] Ball after its rework: Ball Weight, Ball Bounce, Ball Lift.
- [ ] Afterwards: fix the rest in code and drop the sliders nobody needs.

## 6. Before release
- [ ] Learned fighter in the built game: add `brains/` and `ml/brain.py` to the .spec files (missing = the window just does not show).
- [ ] Undo the temporary defaults: BEETLE TUNING window open on load; SPAWN_ANIM 0 (no spawn animation while testing, user 2026-12-30) back to 1. HIT SYSTEM default on: decide with the online switch.
- [ ] New hits ONLINE: today they turn off when a real human is connected (bots are fine). Needs syncing + a protocol bump + a test with 2 PCs.
- [ ] BALL BOWL online: needs both sides on protocol 19, never tested.
- [x] Old hit, ball and hazard rules removed 2026-12-31: `beetle_collision`, 67 settings with their sliders, 11 kernels, 45 931 -> 40 174 lines. Last version with them: git tag `before_old_rules_removed`. Checked: same program as before with the switches on (compared by script), 72 bot fights + 711 ball touches the same to the last digit, real game 45 s with 4 bots, ball, bomb, mines, hazards.
- [ ] ONLINE with a real person now runs the new physics too (it was off there), NEVER TESTED: play one match. Both need this version (PROTOCOL_VERSION 21) and the same `game_tuning.json` / `beetle_tuning.json`, the numbers are not sent.
- [ ] With the next change that rebuilds everything anyway: 7 unused fields can go (`beetle1_occupied_x/z/count`, `beetle2_occupied_x/z/count`, `collision_spatial_hash`).
- [ ] Frozen game copies of older training runs (`ml_runs/m2_rhino`, `m3_rhino`) no longer load in today's `ml/world.py`; retraining makes a new copy.
- [ ] Remove the temporary clip trace (CLIP_TRACE) once terrain is confirmed done.
- [x] Old BALL arena: dropped (user, 2027-01-01).

## 7. Ideas (not decided, not started)
- [ ] LOOSE OBJECTS to hit around (user 2026-12-27: "hilarious to just spawn bananas", maybe an exploding banana). Fits the plan: the hit rule only needs a touched spot, a speed and a weight.
      What is there: ball and bomb already share one physics with their own numbers (`BOMB_KIND`), and the explosion can be reused. What is missing: that physics only knows ROUND things
      of one shared size. A banana needs its own voxel shape, its touch taken from those voxels, and real tumbling (long way / short way turn differently). So build it once as "any voxel
      object", then banana, exploding banana and later ones are just a shape + numbers. Also needs: how many at once (fps, so after the optimize step), online sync, and probably new Taichi
      fields = one slow full rebuild.

## 8. Parked
- [ ] SLOPES: limit DECIDED 2026-12-28 (user: "our max is fine"): stays 2.5 per voxel (~68 deg), no walls. Horn rear-up and parts in the ground after hard throws DONE 2026-12-29 (confirm in play: wall at the open edge of slope_test). Next: bots on steep ground, funnel, then sandstorm, moving hole and the other hazards on slopes.
- [ ] Terrain: hazards and bots on slopes (see terrain notes).
- [ ] Speed work: `perf_testing.md`.
- [ ] Pair check by REAL reach (user 2026-12-30): skip a pair when farther apart than what the two can reach (drawn shape: horn length, pose; `_drawn_shape_key` is already cached) instead of the fixed `PAIR_REACH`. Counts most with 6 players or many in one spot (15 pairs instead of 6); there also check by direction, not only distance.
- [ ] Before release: raise `PROTOCOL_VERSION`. Saucer order / spots and comet strips are worked out from the seed in a new way (2026-12-28), an old and a new version together would see different ones.
- [ ] User 2026-12-28 felt rhino vs rhino sliding more than before; cause not found (hit rule and sliders unchanged since the push), fine for them after the fading slip. If it comes back: compare touches with / without the leg tip fix (`_stamp_row`, 0bf4d3d), a leaning beetle sits one grid row higher.
- [ ] EDGE SPAZZ, FIXED 2026-12-28, confirm in play: after a tumble the tilt angles went on counting (nose -230 = +130; nose 180 + side 180 = back on its feet), so leveling turned it the long way round against the edge that tipped it the right way: up and down at the rim. Now every pose is kept with its smallest angles (`_shortest_tilt`, new hits only; also in the middle of the board: tumbled beetles no longer roll over once more). 3rd person camera waits until it is on its feet, then swings round (`_camera_lag`). `edge_side_check.py`. Left: about 1 in 100 random tumbles bobs twice or more, a beetle on its back whose legs or horn catch the rim (`+rimland`). Before it goes online: a guest blends the angles between two states, a half turn there must not show.
- [ ] Lifts tip by themselves (root of the lift kick back, 2026-12-28): rework so Lift Tip / Throw Height are near 1, then `lift_extra` / `_driving_in` can go. Bigger job, lift feel must be tuned again: ask the user.

- [ ] SLOPE TEST corner jerks (user 2026-12-29): horn push + lean past the edge fixed, user to confirm. Rare leftover: holding a turn into a cliff while hanging on the horn shakes. If the 3rd person camera still jerks: it follows turn and position with no smoothing.
- [ ] Shadow torn + too bright on steep corners (user 2026-12-29): FIXED, user to confirm. Torn part koth worst 8.3 -> 0.3%, lighter than its ground 39 -> 0% (slope_test). `shadow_fold_check.py`.
- [ ] LEGS BEND TO THE GROUND on slopes (user 2026-12-29), confirm in play: look of all types (bombardier!), bumping legs on slopes. Switch LEGS_BEND. Not done on purpose: body sitting lower on bent legs.

## Wobble on low slopes (slope_test): main cause fixed 2026-12-29, user to test
- Found by the user: horn down, resting on a low slope, the beetle rocked on the horn's spot and a back leg. The horn had no friction on the ground: standing still the nose swung ~5 deg side to side for ever. Now it grips (HORN_GRIP); standing is still, driving wobbles less.
- Left: TURNING on a shallow ridge still rocks nearly as before (also with the horn up), with short gaps under the feet and up to ~.3 sunk in. Tried in the simulator, no use: more horn points (worse), softer creases (a little), the ground's speed on contact counting turning too (no change). Idea, not proven: the body leans slower and the bending legs take up the rest; a feel change on every slope, only with the user's yes.

## Foot tips missing near the shallow crater of slope_test (user 2026-12-29, picture 12:29): NOT found yet
- Whole dark tip of a middle leg gone, only at some angles, several slopes around (may be shallow). Offline no foot ever vanished: ~120,000 feet standing, ~380,000 walking / turning around the crater (-30, -14), every tip followed through the real stamp and drawing for ~130 poses a type; heights agree with the game's logs.
- Ruled out: tips left out of the stamp (fixed earlier the same day), the draw window, merged floor pieces (.04-.08 accurate), score digits and other wipes, too few or other beetle shape.
- Fixed on the way: a leg bent until the MIDDLE of its foot touched, the tip went into rising ground (_foot_ends).
- Next: a saved log now holds the exact pose and the tips' cells (_log_feet, TEMPORARY, remove once found). Needs one log saved WHILE a tip is missing.
- Seen on the way, not changed: the ground is drawn half a voxel (x and z) beside where the physics has it (cell i at i-64 against i-63.5); beetles are drawn at their true place, only dust makes up for it. Mean .2 height difference, up to 1.4 on steep walls. One frame for both would be right, but it moves every slope and edge: own step, ask first.

## Tipping over an edge onto flat ground (user 2026-12-29): built, user play-tests
- The body stands on legs that push (more the further they are pressed in, LEGS_GIVE 1 voxel) and never pull, a foot that does not reach hangs (_stand_on, _lean_at_rest); it gets there by falling (_tip_over). Old: best fit through all feet (switch STAND_ON_WEIGHT 0, remove with the old rules).
- The scorpion gains little: its weight sits right over its second pair of legs, the four behind carry it for longer.
- Costs ~80 us more per beetle and step (39 -> ~120): a point for the perf sprint.
- Legs a little more often half a voxel in the ground on bumps (e.g. dunes turning 30 -> 40%).
- Going DOWN over an edge it was late (one point as belly, fell too slowly): belly as drawn (_underside), TIP_FALL 14 (7 = weight alone). 2 of 64 spots on slope_test: a standing beetle trembles by .15 deg, not visible.

## Legs drape over what is under them (user 2026-12-29, upper legs in the high mound): built, user play-tests
- Each piece of a leg goes down only until it is on the ground (_leg_room). Maybe also the missing tips near the shallow crater, not proven: watch for it.
- Costs ~130 us more per beetle and step while legs bend (~85 -> ~215): a point for the perf sprint.

## Edge rework (user 2026-12-29: "long overdue"), step 1 = measured, nothing changed in the game yet
- Plan: at the edge stand like on slopes (feet and belly push, no board = no push) -> weight past what holds it: gravity turns it about the board's edge -> free fall, one rule: no part through the board -> grip from the feet still on it. Behind a switch, only near edges; old patches (28 settings) go only once the user likes it better.
- Today (edge_fall_baseline.txt): straight edge 0.15-0.29 s to the no-return line (faster than free fall, ~0.33 s), turning ~600 deg/s, weight 3.4-4.3 out when walking, ~1-3 standing. Uneven: outer corner 0.2 to 2.9 s, some tip back onto the board.
- User: need not match today, has to feel natural, like the top cliff of slope_test.
- BUILT, waits for the user's test. Switch "Edge System (1 new, 0 old)" (EDGE_SYSTEM). User: same as fighting on the slope_test peak, lean gradually, no extra grip, ONE tuning for both. So: `_edge_lean` = the peak's own rule (`_lean_at_rest` + `_tip_over`), past the board's edge the ground is just 20 deeper (EDGE_DROP) = a 90 deg drop; `_edge_fall` takes over once the weight is past what it rests on; `_edge_clear` = no part through the board. Tuning: slider "Tip Speed, slopes + edges" (TIP_FALL 14, 7 = weight alone).
- Tests: walking off 0.35-0.65 s for most types (scorpion backward 1.0-2.7), leaning first. 240 tumbles: >1 voxel in the board 1.2% of steps (old 4.5), pops >4: 5 (old 7), up again 2+ times 6 (old 3), 2 still at the rim after 3 s (old 0), 40 of 106 falls take over 1.5 s (old 2 of 55).
- Watch: tips earlier than the first version (standing backward, weight still 2-6 voxels inside; with one side's feet over the edge it lies 15 deg on its belly); walking backward parts up to 3.5 deep for a moment. Not checked: real game, moving hole, shrink ring, board break, hits at the edge, cost in the game.
- Shaking at the rim (user 2026-12-29, log 15:27, flat round board): heights were measured in whole voxel rows (every small lean = a hop) and a foot was on or off at each step of the round rim. Now exact heights near an edge (`_leans`, `_lean_low`) and a foot counts by how much of it is on the board (`_board_share`). edge_shake_check.py: hops along the rim up to 6.6 per s -> 0, turning 5 -> ~0.3.
- Scorpion wound itself under the board as it died (user 2026-12-29, log 15:49). Three causes: off the rim it turned about its middle, not its weight (6 voxels off, tail) -> `_turn_about_weight`; ground friction kept braking it in mid-air (`_falls_free`); a part coming up into the board from below could be pushed up through it. edge_death_check.py = the whole fall. The scorpion walking off BACKWARD still swings ~10 under it (others 4-6), without going through. Thrown beetles in the middle of the board still turn about their middle: same fix possible, ask first (changes throws).
- Tipped too early on the cut square's bridges (user 2026-12-29): a foot past the edge counted as gone, so the rest pushed the body over with its weight well on the board. Now it is put down on the last board towards the weight (`_edge_stance`). edge_bridge_check.py. Along a 16 wide bridge, middle 7 / 4 / 2 voxels from the side: lean 15 / 15 / 17 -> 1 / 5 / 9 degrees; falls with the weight 0.5-1 voxel inside the side. Costs more at the rim: 0.37 -> 0.55 ms per beetle and step (perf sprint).
- Turning next to a steep wall threw the butt up (user 2026-12-29, logs 20:26 + 20:30): the ground only answered straight up. Now the part in the wall gets ONE push square to the ground: lifts, shoves away, turns back (`_wall_push`, WALL_PUSH, slider "Wall Push (1 new, 0 old)"). wall_turn_check.py: fastest rise 50-70 -> 26-41 voxels/s, usual height 8-13 -> 6-7, shoved 1-3 -> 3-6 voxels. Still up to 11-15 high at worst. Tried and taken out: turning legs with a real strength (turns stalled at 5-9%, hardly lower). Not checked: fights at a wall (slope_fights_check has its own floor code), ball bowl. Open: hercules drive + turn into a wall could not back out 3 of 10 (was 0), scorpion 0 (was 7-8).
- PHYSICS AUDIT (user 2026-12-29), 4 steps, each its own commit + slider, user tests one by one: (1) GROUND_HITS, on: falling / thrown into terrain the ground pushes square to its surface (`_meets_ground`, ground_hit_check.py). (2) SLOPE_PULL, on at 1 since the user asked (2026-12-29): downhill pull of the real shape; at 1 a standing beetle slides 2.7-5/s on 10-20 degrees, 2 x the old: feet that hold still on gentle slopes are missing (idea, not built). (3) SPIN_WEIGHT, on since the user asked (2026-12-29): in the air it spins about its weight (`_spin_about_weight`, air_spin_check.py), all arenas. (4) No turning in the air: user wants them to turn there, taken out. After the test: drop the losers and the switches. Not touched: the springs that level a beetle in the air (AIR_RESTORING, WEAK_RESTORING), tuning pass.
- CLAW GRIP planned (user 2026-12-29): feet hold against gravity up to a limit, one rule for slopes and edges, per type later. `claw_grip_plan.md`. S1 slopes + S2 edges built (slider Claw Grip, 0.88), user tests; S3 per type next. Bots do not know how to claw back; hop of a beetle lying right on an edge still open.
- GIRAFFE'S NECK GIVES built 2026-12-30 (`neck_give_plan.md`, slider "New: Neck Gives, giraffe (0 stiff)"): lifts under its neck tip it 54 -> 31 deg. User tests. Later maybe all horns.
- MOVING HOLE / BOARD BREAK / SHRINK on the new edges, checked 2026-12-30 (`hazard_edge_check.py`, flat arenas): same edge code, same falls. Two bugs fixed (6 up in a step when floor comes back under a leg; half turn in a step at 90 deg). Left: floor closing around a hanging beetle pushes it up to 7 in 0.1 s (5 of 100). Not run: sloped arenas, real game.
- BOMBARDIER LEGS follow its aim 2026-12-30 (`_leg_aim`, `bombardier_legs_check.py`): hip goes with the body, foot stays. User tests. If the body itself still looks steppy: let it glide too (needs a renderer change).
- ROUNDED RIM for straight edges: DROPPED 2026-12-30 (user). Two kinds of edge: straight, and the real lip you can see (never rounded physics under a straight look). Each arena can get its own lip steepness and width (`lip_slope`, `lip` in simulation.ARENAS, today 1.5 = 56 deg over 5-6 voxels); user picks which arenas during the tuning pass.
- LOW HORN POPS over the yin-yang lip holes (user 2026-12-30): nose lift counted twice when held again, horn measured at the ground's tilt instead of the body's, body tipping on although its horn carried it (`_horn_props`), landing on the far lip all turned into lift (now shared with the spin). `hole_horn_check.py`, 125 runs: hard pops 30 -> 5, biggest turn in a step 57 -> 6 deg. LEFT: stag 3 / hercules 2 of 25 still pop when wedged steeply (> 45 deg) in the tip (stag was 1 before).
- SPEED AND TURNING LOST WHEN FALLING (user 2026-12-29): over an edge the full ground brakes stayed on and the speed limit shrank with the feet (12.5 -> 0 in 0.1 s), turn keys were cut at the no-return line. Now brakes = only the feet that hold (`_feet_hold`), speed kept as in the air, turning works while falling. `edge_speed_check.py`. Confirm in play.
- STUCK UPSIDE DOWN / SUDDEN FLIPS at lips and sloped edges (user 2026-12-29, log 23:28): legs of a beetle on its back were still asked how it stands (lean 89 deg, 'ground' at height 55). Now `_off_its_feet` (legs hold only within 60 deg of the ground), no balance = no made-up lean (`_no_rest`, STEEPEST), a tumbling body is not turned along with the ground. Offline 120 shoves (`lip_stuck_check.py`): flips over 12 deg in a step 102 -> 20, pops 117 -> 58. LEFT: jammed across a narrow hole tail it rocks between carried / falling (~50-100 switches), 3 of 120 still not settled after 6 s.
- LIP TEST ARENAS BUILT 2026-12-29 (`lip_circle`, `lip_yinyang`, terrain 'lip': last 5-6 voxels bend 0 -> 56 deg, any outline via `_outline_np` / `_edge_dist`), user tests. If liked: give every arena a lip, then the grip at sheer edges matters less (user wanted it a lot stronger there). Checked: `lip_save_check.py`. Protocol v20.
- Idea (user): boards curve down at the rim so you can climb back. One test arena first (outside the flat part, 0 -> 55-60 deg over 5-6 voxels), after the tipping feels right.
- It stayed: the old edge code and its 28 settings are out (2027-01-01). The numbers of today's edges are constants at `EDGE_THICK` in beetle_physics.py; sliders left: Tip Speed, Grip.

## OLD RULES LOOKED AT AGAIN (2026-12-30)
- [x] Ledges no longer wipe the charge / leg grip / backward charge / turning bonus: only being THROWN up does (`thrown_vy`). charge_ledge_check.py.
- [ ] CHARGE FROM RUNNING, slider "New: Charge From Running (0 old)", default 1, new hit system only: user tests. charge_run_check.py. If it stays: remove the old way.
- [ ] SLIDE AFTER A HIT goes with its strength, no cap (user), slider "New: Slide After Hard Hit, s (0 old)" 0.9 for a full rhino charge (25), new hit system only: user tests. hit_slide_check.py. Under 6 the feet still hold (shoving gives 1-2 a step). If it stays: remove the old way.
- [ ] Ideas, not agreed: the spring that levels beetles in the air (AIR_RESTORING); letting go of forward wipes the whole charge at once.
- [ ] LATER (user 2026-12-30: "we fix last"): SCORPION STUCK AT TALL STEEP WALLS, walking in from flat (6 high from 60 deg, 8 high from 55 deg; up to 5 high or 45 deg fine; the others get over all).
      Why: the wall pushes on what touches it first; its pincers reach only 8 forward (rhino 18), so 46% of that push lifts the nose (rhino 77%, hercules 65%), the rest shoves it back, and its legs are
      weak for its weight (91 against 120). Real fix: the FRONT LEGS grab the wall and pull the body up, for every type (now only the horn reacts to a wall). Stopgap, ask first: scorpion accel x1.2.

## VIDEO PLAYBACK: PRIORITY since 2027-01-01, plan `fight_player_plan.md` (user 2026-12-30: "your plan is great", also for trailer shots with a free camera)
- Recordings exist: every training stage plays the same 6 fights, both beetles' poses 60 x a second (`BBBB/ml_runs/*/fights/*.npz`). Poses, not keys: they stay the same when the physics change. Keep that folder safe (not in git).
- In the game: physics off, beetles put where the recording says, normal graphics, camera free to move, filmed with any screen recorder.
- Small window: stage, fight, play / pause, slow motion. Text on screen "after 8 minutes of practice". "Play all stages": the same fight from the first stage to the last = the progress video.
- To solve: legs worked out from the movement, dust / hit effects set off again at touches, let the loser fall on for a moment (the recording stops at the fall).
- Wider use: record any real match the same way = replays for trailers.

## LEARNING FIGHTER (user 2026-12-30)
- plans/ml_fighter_plan.md. PyTorch installed in ../ml_env. Next: M1 (simulator checked against the real game).

## Goal nets (2026-12-31)
- BALL BOWL goals have nets (simulation.goal_net_out, renderer.goal_net_cords, _past_net / _ball_in_net). Not built: the net moving when hit, catching at the bottom.
- The hole may get a bit bigger at the front and sides if still needed (user OK, not the upper ledge): goal_x0, goal_z.
- DONE 2026-12-31: what a falling beetle hits (board edge, net) now also TURNS it (_bump). Parts under a goal's ledge are no longer 'in the ground' (_under_goal), a body lying on a high ledge with one leg end leans down from there (_edge_look 'ledge' -> _edge_stance), parts on top of the board around a hole stay on top.
- Left: the biggest scorpion still clips when it goes into a goal slanted backwards (about 950 parts x steps, 13 deep). Beetles getting stuck in a goal is OK for the user as long as they do not clip a lot.
- A tipped body that keeps turning on the ground climbs over its own tail / horn without losing its turn (scorpion at a goal's ledge: 14 up in a second, upside down; random tumbles: 1-2 of 120 jump 10+ up, old and new legs alike). Its weight should slow the turn while it is lifted (_edge_fall 'rests').
- **DO THIS when we get to beetle-on-beetle hits for speed (user 2026-12-31), own step + own commit:** scorpion propped up on a standing beetle can pulse: up 1/4 voxel and down again about 5 times a second (user 2026-12-31: "wasn't bad", fine to leave). Real game, two beetles, nobody driving, let go at the spot from the log (5 / 15 away, 40 facings): 6 stay propped up, 1 pulses more than 10% of the time, 1 just under. Seen: it sinks slowly while it leans, then gets lifted 0.1-0.15 in one step, falls back, again. Why it is lifted: not looked into. Driving on from the floor (12 ways) never got it up there; it came from the quick spawn (animation off), which drops you at the middle of the arena even when somebody stands there.
- **ONE GROUND RULE FOR HORNS, flat and slopes (user 2026-12-31: no special rule for the weevil; a tilted beetle that moves its horn into a flat floor should act as on a slope). DONE 2026-12-31: step 1 flat boards `dadc45c` (user: feels natural), step 2 slopes on the exact voxels (the rough horn line + its thickness tables are gone; tumbling on slopes the horn counts where it really is). Left: user tries slopes; a test of beetles thrown on a FLAT board with their horn swung down / sideways. Undo: tag before_horn_ground_rule.** Flat ground = a slope of 0 deg: `horn_terrain_contact` (the ground pushes the horn out: nose up, body tips, turn stops) runs on flat arenas too, for all types. It takes the place of the weevil's own stop when YOU press the prong down (`_neck_low`, `_neck_off_ground`; dragged over a board's edge its neck still gives) and of the flat floor lifting a tilted beetle by its horn's RESTING angle. First: measure with the exact voxels, not the rough horn line (a rhino's horn base is at foot level: it would twitch), touching is no push. Check: level beetles unchanged, then flips / landings / time to get up before and after, jitter with the key held. Own commits: 1 flat ground, 2 slopes on the exact voxels.
- DONE 2026-12-31: scorpion legs like a real one (scorpion_legs): all 8 on the front body behind the claws, knee up, only the feet down; checked for 486 sizes of the menu.
