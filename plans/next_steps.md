# Next steps (written 2026-12-24, after the combat audit + edge fixes)

Order = suggested. One at a time, user tests each in game, slider or toggle with the old feel.
Details and numbers: plans/combat_audit_findings.md. Test scripts: plans/combat_audit_tools/.

## START HERE (2026-12-25 evening; older sections below stay as background)
**>>> NOW (2026-12-26): ONE HIT RULE for beetle fights: read plans/hit_system_plan.md, start at its step S0.**
Build it in the SIMULATOR first; beetle_physics.py stays as it is until the user has seen old against new and says yes.
Venom / spray / bomb / hazard tips (item 6): user says "fine for now". Everything else below is background or parked.
**2026-12-26: speed work PARKED (user: "move onto other tunings now").** Typical frame 20.6 -> ~14 ms. How to test and what is left:
plans/perf_testing.md. Now: items 6, 7, 9 below (feel). One at a time, slider with the old feel.
Done and user tested: cheaper webs, shots + webs on real ground, landing bursts + splash (WEAPON_SPLASH 0.25), Slope Momentum 1.0.
Log 155555 (2 beetles, 350 shots + 500 webs in the pool): 22.5 ms per frame (~44 fps), particles 1.8 ms, no crash.
1. Network stall: FIXED (asking Steam for the lobby members froze 9-21 ms every 5 s; gone in log 210346).
   Also FIXED: leaving a lobby really leaves it (the call missed the lobby id; tested against real Steam, not yet with a friend).
   Suspect, not verified (needs 2 PCs): _on_lobby_changed reads args[2] as the change type, the library passes
   (lobby, user, changer, state) = a guest whose game crashes in a 3-4P match may never be removed.
2. Edge tipping (fl_tipping): DONE (log 214434, falls felt fine). ~1.6-2.1 -> ~0.5 ms per tipping beetle per step (tip_ab.py).
   Cause: field.to_numpy() costs ~0.2 ms however small the field (wakes all threads); read_small() ~0.1. Also used for the
   floor / clash readbacks every step. from_numpy() uploads of small fields: not looked at yet, probably the same.
3. Slope ground check (fl_beetles): DONE (log 220147: 1.35 -> 0.66 ms average on Saddle).
   Which beetles touch (bc_batch): DONE (log 220721: 1.15 -> 0.26 ms average, touch_ab.py).
4. Big clashes (bc_response): DONE (log 213259, 4 rhinos: worst pair 0.48 ms, was 11.7; worst frame 3.5, was 16.4). Contact measuring 0.8 -> 0.5 ms per touching pair, horn-crossing check
   worst case about halved, 7.4 -> 3.5 ms in 400 random cases (clash_ab.py). Left: ~0.4 ms Python per touching pair.
5. Drawing, the largest part of a frame (log 220147: frame 18.4 + present 2.5 ms, physics only 3.6). Read-only review, nothing built or
   timed yet. All of these keep the picture the same; do in this order:
   a. Settings overlay: DONE (log 221328: sr_post 2.1 -> 0.8 ms average). Only the vertices in use are sent: 2.14 -> 1.06 ms offline, 9 pictures
      pixel-identical. The other ~1 ms is Taichi's fixed price for ANY canvas.triangles call (3 vertices cost the same): only gone
      if the overlay isn't drawn while its panels are closed (hides the tab bar: user said maybe later).
   b. Unnamed time: DONE (1.9 -> ~0.9 ms per frame, log 224743). Offline, same blocks and values: score digits 0.86 -> 0.35 ms,
      owner transforms 0.61 -> 0.21 ms; score flash written only on change. Still unnamed: roughly 1 ms, not located yet.
   c. Placing beetles (br_stamp): DONE (log 231205: 1.33 ms with 4 beetles, before 1.45 with 3), stamp_ab.py.
      Ball: DONE (log 231803: busy 3-ball frame 23.0 -> 19.1 ms typical, 3 beetles alive instead of 4), ball_ab.py.
      Venom / shadows / cleanup: DONE (log 232351: 16.4 ms typical, 3 beetles, 3 balls, venom). Hit check 0.48 -> 0.13 ms per step, tracked-voxel cleanup 0.22 -> 0.08,
      shadows sent in one go, ball squash written only on change; same results (fx_ab.py).
      gui 1.2 ms per frame = the big SETTINGS panel; its HIDE PANEL button already removes it (then PANEL brings it back).
      NEXT: fl_tipping up to 2.8 ms and bc_response up to 4 ms on slow frames, debris 0.3, br_ladybug 0.4, animation (leg dust),
      unnamed ~1.2 ms. Also open: net_prologue 21 ms blip (seen twice).
      Freezes: the 100-290 ms ones are match start / arena switch (board rebuild). One 254 ms ball hit (log 232351) could NOT be
      reproduced, also not with an empty kernel cache (so not a first-time compile): only look again if it recurs.
      Two ~100 ms "present" freezes early in log 234742 fit the user resizing the window: ignore.
      Hard hits / edge tipping: DONE 2026-12-25 (log 20261226_000241: smooth, 14 ms typical at the end). One launch for all touching pairs (contact_pairs_kernel) and for
      all near-edge weights (beetle_weights_kernel). Slow steps, bots: tipping 1.29 -> 0.88 ms, hits 1.28 -> 0.68 (4 rhinos).
      One ~14 ms hit step per run with rhino/scorpion/giraffe/stag, same before this change: cause not looked at yet.
      FIRST-USE FREEZES: BUILT 2026-12-26, awaiting a log. Taichi compiles on Python's first read / write of each field; the ones
      loading missed are now prepared there. Test copy: first sloped arena 96 -> 11 ms, first match reset 90 -> 21, first giraffe
      11 -> 1 plus 10 -> 0 on first touch (in the user's match it was 151 + 75: confirm there). Tool: cold_fields.py.
      Still open: the ~260 ms START MATCH click itself.
      START MATCH keeps the picked arena since 2026-12-25 (host + guest; guest side untested with a real second PC).
   d. scene.particles 1.5 + scene.mesh 1.4 + present 2.5: Taichi / GPU cost, only smaller buffers help. Look last.
6. Venom DIRECT hits: BUILT 2026-12-26, awaiting user test. Tipped 90 deg off course on average (up to straight at the shooter),
   depending on the victim's facing; now always away from the shot, same strength (venom_tip.py). Slider Venom Tip, 0 = old.
   Bombardier spray + bomb, mine, comet, tornado, sandstorm, UFO, respawn wind: BUILT 2026-12-26 too, awaiting user test. Same fault,
   same fix (_tip_away); same tilt strength in the sim (hazard_tip.py). Tornado scaled by TORNADO_TIP_SHARE 0.55 to keep its old tilt
   (beetles ride ~2-3 voxels lower in the sim). Sliders: Venom / Spray Tip, Bomb / Hazard Tip, 0 = old. UFO not seen hitting in a bot run yet.
7. User 2026-12-26: Horn Push stickiness no issue now, Hercules spin not so bad now, grip after a hit ok unless a clear bug shows up.
   Left for later: edges (front floating when backing over an edge), feet sinking on Saddle.
8. Look of the splats on slopes (step 4 of weapon_ground_plan.md): only if the user sees a problem.
9. Remove the old ram pop code. Later: juice (hit pause, camera shake).

## 0. New from the 2026-12-25 playtest (user: "felt much better")
**A. Feet / body parts sink into the ground on Saddle.** Not fixed, cause unknown. clip_trace of log 003846: 118 rows, ~45 moments,
where a part was still > 1 voxel deeper than its rest height after the ground push (max 1.2 per step); a few 5-7 deep, mostly one step.
Mostly part = leg tip; many with hit tilt ~0, so not from hits. Examples (slot 2): steps 1158, 1202, 1236, 1293: y 3-5, ground 1.7-2.8, vy -2 to -11.
- First: are the FEET really in the drawn ground there, or is the check reading a wrong column (rim, steep side)? Replay those poses offline.
- Suspects: slope tilt target jumping between feet-fit and center slope; ground push capped at 1.2 per step while the tilt turns faster.
- User has not said they SEE it: ask, and get a long-legged and a rhino log on Saddle.
**B. Hercules "spun in some jerks"** (user guess: horn shape). NOT reproduced: spin_by_type.py, spin_attacker.py: Hercules is spun the
least, hit or attacking (jumps > 1 rad/s in 0-6% of contact steps, rhino/stag 0-29%). Not in the sims: opening/closing the horns, two enemies
at once, slopes, turning slowed by contact (turn_nerf). Lead for all types: the glancing-contact spin (pending_yaw += angular_impulse, horn
branch) is the largest spin source in most runs and HIT_SPIN does not limit it. Next: ask what they were doing; try horn yaw in the sim.

**C. Slopes: rules that still assume a flat floor** (found by reading the code 2026-12-25; numbers calculated, not tested in game).
Already fine on slopes: height off the ground (per voxel), Air Grip (only after going UP), touchdown.
C1. BUILT 2026-12-25, awaiting user test (SLOPE_LEGS 1, 0 = old; slope_legs.py: flat identical, rhino uphill at 45 deg
    1.4 -> 6.9 u/s, full charge 15 -> 29). Was: Slope counts as body tilt. TILT DRIVE NERF (input block) and the NERF_SPEED_CUT tilt part (update_physics) read the full
    pitch/roll, slope included: push left ~62% on 45 deg, ~31% on 68 deg, though standing normally.
    Fix: use hit tilt only = pitch/roll minus slope_pitch/slope_roll. Flat arenas must stay identical. Climbing gets easier:
    SLOPE_GRAVITY (existing slider) is the counterweight.
C2. Vertical speed does not follow the slope: vy is zeroed at each ground contact, so fast downhill = tiny hops. When
    speed x slope > ~16 u/s (rhino: normal speed ~13 = 52 deg+, full charge ~31 = 27 deg+; C1 makes this easier to reach) the gap can pass 1.2: airborne_h = grip, speed boost lost.
    Same reason: no launch when charging over a crest (whether we WANT that is a feel question for the user).

**ORDER for section 0:** 1) C1 DONE, kept (user: "much faster pace which is good")  2) plans/slope_physics_plan.md steps 1-4 (C2 = its step 4)
3) A Saddle feet (user 2026-12-25: maybe acceptable, not that noticeable; re-measure after 2)  4) B Hercules spin (needs what the user was doing)
5) remove the old ram pop code (RAM_POP, RAM_POP_CAP: only used when HIT_POP = 0; Hit Pop is kept).

## 1. Smooth hit visuals: DONE 2026-12-24 (in, on by default 0.6, loads normally)

## 2. Slow frames / spikes
Sloped arenas ~21-24 ms per frame, spikes 47-98 ms. Extra physics steps in slow frames multiply every cost.
- Edge tipping (fl_tipping): 8-13 ms in spikes, on every arena. Start here; should not change feel.
- Ground under beetles on slopes (fl_beetles): ~2-2.3 ms vs 0.5 flat.
- Spray / silk / particles: 2.5 ms average, up to 15 ms.
- One-off hitches 60-98 ms (fl_beetles 71, sr_post 71, present 52, net_prologue 20): cause unknown.

## 3. Clipping on Tilt, and spider -> bombardier
Tilt 9-10% of contacts vs 4-5% elsewhere (log 2026-12-24 21:11-21:15, before the edge fixes; giraffe, stag, atlas).
Re-measure on a new log FIRST, the spazzing may have caused it. Spider -> bombardier: 30 of 79 deep clips in one log.

## 4. Leftovers from the edge work
- A second source of low-precision (float32) positions exists besides geysers; not found. The slope fit no longer cares.
- ~32 one-step tilt jumps with 4+ feet on the board, mostly halfpipe: unexplained. Check for them in new logs.
- Crater: rare 33 deg slope jump when one foot crosses the rim (3 of 1500 spots).
- Remove the temporary CLIP_TRACE once terrain is confirmed done (it found the edge spaz, so not before).

## 5. Rest of the combat audit
- Highest launches doubled in the sims after the horn push fix (10 -> ~20 voxels): watch, then lift-tilt limit (#5).
- Horn push out of bodies travels ~2x the shortest way out: use the surface direction there too.
- Light shoves are weaker than before the audit; user 2026-12-24: "fine for now".
- Venom / hazard tips use the old tilt directions; calculate_horn_damping uses the untilted horn tip.
- Layer / band-aid inventory (Phase F of combat_feel_audit_plan.md).
- Log counters add up over a whole game run instead of per match: reset or print per match.

## 6. Later
Hazards, bots and player 3/4 spawns on slopes; network test rungs (bots / simlag / departure / 3+ humans).
