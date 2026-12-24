# Combat audit findings (2026-12-24)

User symptoms: mostly SPINS, and being knocked nose up / nose down very fast.
Method: the REAL beetle_collision + update_physics run headless on real voxel shapes, no
game edits (plans/combat_audit_tools; run from the repo root, e.g.
`python plans/combat_audit_tools/heading_test.py plans/combat_audit_tools`).
Limits: simplified flat floor, no leg swing, default sizes, rhino/stag/hercules, scripted
drivers. NOT yet confirmed in live play.

## 1. Tilt is computed in the wrong frame (nose up / nose down) - PROVEN offline
- Drawing applies yaw, THEN pitch about world Z, THEN roll about world X. So pitch/roll are
  WORLD-axis tilts: dy = dx*pitch - dz*roll. Terrain, lip hinge, geyser and back landing
  code already use that.
- Combat (natural tilt, lift branches, horn tip, body tilt) adds BEETLE-LOCAL levers.
- Same head-on scoop, 0.3 s after touch, only the victim's facing changed (nose / right side):
  0: -3/-84, 45: -48/-41, 90: -62/+1, 135: -47/+42, 180: -3/+82, 225: +33/+32,
  270: +54/+1, 315: +32/-32 degrees. Only 270 is right. 2P spawns (0 and 180) roll sideways.
- July's TUMBLE_AXIS_FIX (8d022f7, reverted) swapped the LOCAL axes, so it was right at
  heading 0 and backwards at 180. It never tested the correct mapping.
- FIX: lift torque with world levers, pitch += dx*f, roll -= dz*f (each site's sign derived
  from what its force does). Same strengths. Slider "Tilt Direction", 0 = old.
- Same local-frame pattern outside combat: venom, UFO/tornado/other hazard tip sites.
- Related, not measured: tilt stays fixed in the world while the beetle yaws, so a nose-up
  beetle spun 180 becomes nose-down. Terrain slope tilt must stay world-fixed; only the
  hit-tilt part would turn with the body. Separate step.

## 2. Off-center hits create spin from nothing (spins) - PROVEN offline
- The hit is sized as if it struck dead center, then full torque is added on top
  (angular_velocity += r x J / I * TORQUE_MULTIPLIER). No (r x n)^2/I term.
- 10 u/s hit, 10 voxels off center: 7.6 rad/s spin, struck point leaves at 83 u/s. Rigid
  body: about 0.6 rad/s and 8 u/s. Effective yaw inertia 9.4 vs 55-73 from the voxels.
- 297 random fights: this line caused 133 of 134 one-step spin jumps over 2 rad/s.
- Full realism would be dull (almost no spin). Direction: size spin by the hit's real
  energy with a strength dial; NOT a cap (July's caps were reverted).

## 3. Hit direction is center-to-center - SUPPORTED (surface normal is an estimate)
- Off from the struck surface by 27 deg median, 60 deg at p90.
- Yaw push went the opposite way to the real surface in 145 of 457 contact steps (32%).
  "Away from attacker" bias and the 2x shaft spin bias were added to cover this.
- In 21% of contact steps the beetles share no grid column, so the contact point falls back
  to the midpoint between the two centers.

## 4. Horn-crossing shove - SUSPECT, small sample
- 9 fires in synthetic horn swings; the drawn horns touched in 0 of 9. Median closest gap
  2.0 voxels between centers (touching = 0.82). Shove 2.3-3.0 voxels between the beetles.
- CROSSING_RANGE 4.0 accepts horns passing over/under each other. Needs more cases.

## 5. Lift tilt far above the limit - PARTLY MEASURED
- One lift step can queue ~24 rad/s of tilt; limit is 8 grounded / 10 airborne. Peak was
  436-465 deg/s at every heading, i.e. pinned at the limit. Revisit after fix 1.

## Order
1 (tilt frame), then 3 + 2 (direction, then spin size), then 4. One slider and one commit
each, user test between. Phases still open: live trace, full layer inventory, decisiveness.

## Status log
- 2026-12-24 Fix 1 BUILT, awaiting user test: slider "Tilt Direction (0 old, 1 true)" in COMBAT
  FEEL, default 1. Helper _add_lift_tilt at all pending-tilt combat sites, plus yaw-grind tilt
  (it always tipped toward the same arena axis). Offline: same direction at all 8 headings;
  slider 0 gives identical numbers to the old code in 9 scripted fights. AMOUNT still differs in
  the scoop test (28-30 deg on the grid axes vs 51-54 on diagonals); cause not checked.
  Hazards/venom tips not changed yet.
- NEXT after the user's verdict: fix 3 + 2 (hit direction, then spin size).
- 2026-12-24 Fix 1 user verdict: "i think its better". Log perf_20261224_102855_4p (mixed types;
  the log does not record the slider): rhino-vs-rhino deep clips 38 of 398 contacts (9.5%) vs
  13/874, 17/749, 31/805 (1.5-3.9%) that morning. Offline A/B, 72 rhino fights each: 5.0% off,
  4.8% on, no real horn voxels in the body core either way. Not reproduced, one log: watch it.

## 6. Horn position math ignores body tilt - PROVEN offline
- horn_collision_segments / calculate_horn_tip_position use yaw + horn angles only, never
  pitch/roll. For a tilted beetle the calculated horn stays level while the drawn one tips:
  tip error up to 14-17 voxels in the A/B fights.
- Those segments drive shaft push-out, shaft-vs-shaft, crossing un-cross and leg cage, so a
  tilted beetle can be shoved by a horn that is not there. Likely part of #4.
- deep_clip_events also uses them, and measures XZ distance only (a horn passing above or
  below counts), so it is unreliable for tilted beetles.
- FIX: put the segments through the same yaw/pitch/roll as the drawing. Slider, 0 = old.
- 2026-12-24 Fix 1 kept by the user (clipping "maybe a bit more", "weird stuff when tilting").
- 2026-12-24 Fix for #6 BUILT, awaiting user test: slider "Horn Follows Tilt (0 old, 1 on)",
  COMBAT FEEL, default 1. _pair_horn_segments / _body_tilt_segs put horn, body-spine and
  leg shapes through the drawing's tilt, beetle-vs-beetle only. Ball and terrain paths
  untouched; calculate_horn_damping still uses the level tip.
  Calculated horn vs nearest drawn voxel at 46-80 deg tilt: median 6.5 -> 0.7 (level: 0.7).
  Slider 0 = identical numbers in 9 scripted fights. 78 fights against a tilted airborne
  beetle, off -> on: steps with a horn in the body core 17 -> 11, crossing fires 3 -> 0,
  shaft-vs-shaft 3 -> 22 (horns now meet where they are drawn), contact steps 381 -> 378.

## 7. Shoves without contact - LEAD, not analysed
- In those 78 fights the victim was still moved in ~940 of 3120 steps with no contact. The
  shaft cylinder push acts within 7 voxels of a horn and leg cage / body-sep also run without
  contact. Live log 102855: 4424 shaft_cylinder_pushes in 3805 frames vs 2177 contacts.
- 2026-12-24 Fix for #6: user says "seems to be improving for now" (kept). Log 103840 (2 players
  left at the end: stag, rhino): deep clips 57/1478 contacts (3.9%), rhino->rhino 33/500 (6.6%);
  before it, log 102855: 4.7% and 9.5%. Different fights and types, so only a hint.
- 2026-12-24 #7 ghost pushes: main source in the sim was the LEG CAGE (not the shaft cylinder):
  fat straight leg rods, median 0.9 voxels of daylight, up to ~2, slowing/shoving both beetles.
  Fix BUILT, awaiting user test: slider "Push Only On Touch (0 old, 1 on)", default 1. Predictive
  tips, shaft cylinder, body-sep and leg cage now need the grid's exact contact this step.
  162 sim fights, off -> on: no-contact steps that moved the victim 709 -> 0 (position),
  864 -> 0 (velocity). Contact steps 341 -> 377. Worst cell overlap 7 -> 8; deep_clip_events
  4 -> 8 (tiny counts: WATCH in live logs). Slider 0 = identical in the scripted fights.
  Sim has rhino/stag/hercules only and does not model the real grid kernel.
  Perf logs now print the combat slider values.
- STILL A GHOST SOURCE: horn-crossing detector (#4). 561 no-contact fires in synthetic sweeps:
  drawn beetles really touched mid-step in 202 (36%), 360 (64%) within 0.5 voxel, p90 1.6 voxels of
  daylight. Each fire moves BOTH beetles 1-1.5 voxels and halves spin; live 40 fires in 2371 steps.
  Next: confirm the fire against the drawn voxels mid-step, instead of the centre-line shapes.
- 2026-12-24 #7 Push Only On Touch: KEPT ("feels decent overall, I think you improved ghost"; "maybe a
  bit more clipping, mostly shallow, maybe a couple big ones"). Log 113204 (4 rhinos): deep clips
  21/794 contacts = 2.6%; this morning's 4p logs ranged 1.5-3.9%. Per step: leg cage 0.18 -> 0.08,
  shaft cylinder 0.22 -> 0.06 (vs 092455). WATCH clipping.
- 2026-12-24 #4 horn crossing BUILT, awaiting user test: slider "Real Horn Crossings Only (0 old,
  1 on)", default 1. On a suspected crossing (~1/s) the drawn voxels around it are read from the grid
  and swept through the step along the beetle's own segments; no pair meets = no shove.
  Synthetic sweeps through the real function, incl. between-step drawing: 140 fires, 39 real:
  35 kept, 4 lost; 101 ghosts: 89 removed, the 12 left had at most 0.41 voxels of daylight.
  Tried first and REJECTED: "are there voxels at the centre-line crossing point" lost 59 of 69 real
  ones (centre lines sit too far from the voxels). Cost ~0.7 ms sweep + ~0.7 ms grid read per
  suspected crossing. Grid read matches a numpy emulation exactly. Log line horn_crossing_ghosts.
  Tested on rhino/stag/hercules only.
- 2026-12-24 #4 crossing confirm: user "seems ok, visually making better contact, maybe shallow
  clipping but acceptable" (kept). Log 114424: 17 of 24 suspected crossings were ghosts. Old deep-clip
  counter 41/695 (5.9%), rhino->rhino 25/168 (14.9%, highest of the day; mixed types, small sample).
- 2026-12-24 Clip counter: new log lines body_clip_steps + 5 deepest clips (types, depth, step, tilt,
  air). 700 posed overlaps, 126 with >=4 horn voxels in the body: old counter caught 91 and fired 118
  times with no voxel in the body; new caught 115, false 60. Better, not exact. Log only.
- 2026-12-24 #2 spin BUILT, awaiting user test: slider "Hit Spin (1 real, 20 old)", default 4.
  _hit_spin adds the missing lever^2 term; struck point gains at most HIT_SPIN x the hit's speed.
  Beetle-vs-beetle only (ball keeps the old rule). 20 = identical to old in the scripted fights.
  23 sim fights, old -> 4: one-step spin jumps >4 rad/s 5 -> 0, >2 18 -> 13, max 7.9 -> 3.7; turn
  1/3 s after the hit median 6 -> 6 deg, p90 17 -> 12; knockback 4.4 -> 4.7. At 1 (rigid) p90 9 deg.
  Note: ground friction removes ~40% of spin per step, so full realism turns beetles very little.
- 2026-12-24 CORRECTION: the per-type percentages above (rhino->rhino 9.5%, 6.6%, 14.9%) are WRONG: they
  divided by the "rhinoXrhino" log lines, which count horn-near-horn events, not contacts. Use
  deep_clip_events / voxel_collisions: 102855 4.7%, 103840 3.9%, 113204 2.6%, 114424 5.9%,
  115418 5.0%, 120058 3.7% (4 rhinos, all sliders on, 68/1853; body_clip_steps also 68).
- Log 120058: 5 deepest body clips 2.3-2.7 of 3.0; victim tilted 22-69 deg in 4, attacker tilted 45 in
  the other. 40 of 59 suspected crossings were ghosts. User: mostly little clips at the prong, maybe 1
  bad shaft one. A/B log with CROSSING_CONFIRM=0 pending.
- 2026-12-24 Crossing-confirm A/B (logs 120058 on / 120347 off): deep_clip 68/1853 = 3.7% vs 32/919 =
  3.5%; body_clip_steps 3.7% vs 5.7%. The check is NOT the cause of clipping. Kept on.
- 2026-12-24 TESTED AND REJECTED: "tilted beetles clip because the shaft push-out aims from the
  foot-level center". 210 posed overlaps: distance the push needs to clear the body p50 5 voxels
  level, 5.5 at 20-45 deg, 5 at 45-80 deg (shortest way out 2-3). Aiming from the drawn, tilted
  spine is no better (4.5 / 5 / 5). No code change. In all three groups the push direction is about
  twice as long as the best way out, same root as #3 (hit direction). The tilted victims in the
  clip log may just reflect that struck beetles are usually tilted (base rate not measured).
- 2026-12-24 #2 Hit Spin: KEPT at 4 ("spins feel ok").
- 2026-12-24 #3 hit direction BUILT, OFF by default (slider "Hit Direction (0 old, 1 surface)"), awaiting
  user A/B. contact_surface_kernel_row reads the touching drawn voxels; direction = difference of the
  two beetles' voxel centers within 4 voxels of the touch. Matches numpy exactly; ~1.3 ms per touching
  pair incl. readback, only when the slider is above 0. Also gives the ~1/5 contacts without a shared
  column a real contact point. HIT_GRIP 0.5 (no slider) passes on part of the sliding motion.
  Posed contacts (56, vs brute-force separation direction): wrong-way turn 41% -> 15%, angle off 44 -> 28.
  44 sim fights each (old | dir 1 grip 0 | dir 1 grip .5 | dir 1 grip .5 spin 2 | dir .5 grip .5 spin 2):
  wrong-way turns 5/27 | 2/33 | 4/33 | 4/32 | 5/32; spin jumps >2: 22 | 29 | 38 | 16 | 16;
  knockback mean 4.07 | 2.66 | 3.03 | 3.05 | 3.49; contact steps 150 | 85 | 105 | 113 | 119.
  Reading: right in isolation, but beetles glance off sooner, so hits carry less. Not a clear win.
- 2026-12-24 #3 user A/B: "they both felt p good from normal" (1 first, then .5; Hit Spin 2 in both).
  LOG GOTCHA: collision_stats is never reset between matches, only physics_frame is. So log 122123
  (.53) also contains 122012 (1.0). Separated: dir 1: deep 54/1406 = 3.8%, body 58 = 4.1%;
  dir .53: deep 37/966 = 3.8%, body 30 = 3.1%. No change in clipping either way.
- User saw a beetle move at .5 when only pitching its horn against another horn. Reproduced (6 posed
  contacts): happens at 0 too (p50 0.8 voxels, 0.6 at .53, 0.5 at 1). Source: the fixed "mini_sep"
  push applied on every horn-contact step, strongest when nobody drives. With Hit Direction the push
  goes more sideways, which may be why it stood out.
- 2026-12-24 Defaults changed on user OK: HIT_DIRECTION 0.5, HIT_SPIN 2.
- 2026-12-24 ## 8. Fixed horn push ("mini_sep") - BUILT, awaiting user test: slider "Horn Push Apart
  (0 old, 1 overlap)", default 1. Old: each touch moved EACH beetle up to 0.6 voxels whatever the
  overlap, most with nobody moving. New: they move apart by the measured overlap of the drawn voxels
  (contact_surface_pack[7], matches numpy exactly), same pusher/pushed split.
  Horn-pitch only (4 posed contacts): pitching beetle moves p50 0.6 -> 0.2 voxels. 44 sim fights, 0 | .5 | 1:
  contact steps 119 | 125 | 184; spin jumps >2 16 | 16 | 13; knockback mean 3.49 | 3.05 | 2.83;
  height mean 1.79 | 1.69 | 2.02, max 9.5 | 9.3 | 13.3; shared cells mean 1.13 | .92 | .87.
  WATCH: knockback is now ~30% below the pre-#3 sim value (4.07); part of the old knockback was this
  position shove. If hits feel weak, raise the real impulse (IMPULSE_MULTIPLIER), not the shove.
- 2026-12-24 #8 Horn Push Apart: KEPT ("better overall") but "too hard to kill". Log 123349: deep 113/2058 =
  5.5%, body 86 = 4.2% (upper end of the day's range; WATCH).
- 2026-12-24 ## 9. Ground grip eats hits - PROVEN: FRICTION 0.88 per step, so a hit's speed carries only
  speed x 0.14 voxels (7.6 u/s -> ~1). Doubling the hit alone: knockback 2.83 -> 2.81, snaps 13 -> 47.
  BUILT, awaiting user test: "Knock Slide (0.88 old)" 0.97 = along a real hit (>6 u/s) the victim keeps
  sliding during KNOCKBACK_GRACE; "Hit Power (1 old)" 1.8 = victim push only (not attacker recoil/spin).
  65 sim fights, 0.7 s after contact, orig (before #3) | before this | power 1.4 | power 1.8:
  knockback mean 6.57 | 4.85 | 5.75 | 5.98, p90 10.3 | 8.8 | 10.1 | 10.6; spin jumps >2 44 | 21 | 14 | 15;
  fights without a real hit 5.33 | 3.36 | 2.87 | 2.65 (light shoves are still weaker than before);
  highest height 10.5 | 19.1 | 19.1 | 20.3 (from #8's longer contact, not from this: WATCH).
- Two-spot contacts without a surface direction now keep the old horn push (was: no push).
- 2026-12-24 #9 KEPT ("felt pretty good"); user pick HIT_POWER 1.9.
  Log 124447 (4 rhinos): deep 158/3375 = 4.7%, body 108 = 3.2%. Log 124548 is the SAME run (cumulative);
  its mixed-type part alone: deep 79/984 = 8.0% (30 of them spider->bombardier), body 40 = 4.1%.
- PERF, log 124548 (saddle arena, rhino/spider/bombardier): 22 ms p50 frames vs 15.8 on the flat arena.
  Average cost up: floor under beetles 0.5 -> 2.3 ms, particles/spray/silk to 2.5 ms. Spikes 47-74 ms =
  edge tipping 8-13 + particles 7-15 + collisions 9-17, multiplied because slow frames run extra
  physics steps. Part was ours: the surface scan (~0.35 ms per touching pair + 0.26 ms readback per
  step). Readback now shared with the cluster pack (cluster_batch_pack cols 9-16), same numbers.
  OPEN: fl_tipping spikes, terrain floor cost, particle cost - not from the combat audit.
- 2026-12-24 HIT_POWER 2.2 (user pick, tested live).
- User asks for smoother visuals when knocked back/up fast. Measured (36 sim fights, 1944 steps, power 2.2):
  victim moves >0.5 voxel in ONE step 47 times (max 1.4), 20 of them mostly direct position pushes (shaft
  push-out, horn push, shaft-vs-shaft, crossing), not speed. Idea, not built: DRAW-ONLY offset that
  spreads those jumps over ~4 frames. Must NOT go through owner_frac_offset / the stamp: the collision
  grid and exact contact read those. Frame spikes (22 -> 50+ ms) are the other half.
- 2026-12-24 HIT_POWER 2.1 (user pick after playing 2.2); slow pushing "fine for now". Hit glide (draw-only smoothing) parked in plans/hit_glide_wip.patch: game stuck at 10% loading with it, cause not yet known.
- 2026-12-24 ## 10. Hit glide BUILT, awaiting user test: "Smooth Hit Visuals (0 off)" 0.6. Draw-only:
  position pushes beyond the beetle's own speed are glided out over ~4 steps (renderer.owner_glide_np ->
  owner_frac_offset rows 10-19; collision reads rows 0-9). 81 sim fights: physics identical on/off; drawn
  steps >0.8 voxel 36 -> 17, >0.5 104 -> 68; lag >0.1 voxel on ~2% of steps, max 1.3. Cost ~0.01 ms/step,
  draw time unchanged (sum done once per frame; a second read per voxel cost 0.1-0.3 ms).
  The "stuck at 10%" load = extract_voxels recompiling: 62-80 s once, 2 s after. ANY edit to
  _emit_nonfloor_voxel / extract_voxels triggers it: warm the cache before handing over.
- 2026-12-24 hit glide BACKED OUT again (code in commit 7b267e0): full game sat >3 min "Not Responding" on first load, 1 core busy. Suspect (unproven): resizing owner_frac_offset changed the shared field layout, so far more kernels than extract recompile. Prove in an isolated copy incl. a full boot before handing over.
- 2026-12-24 ## 11. EDGE SPAZ on sloped arenas - ROOT CAUSE FOUND + FIXED, awaiting user test. clip_trace of the
  user's 2-player session: tilt jumped up to 296 deg in ONE step, copying the slope target's jump. Along an
  edge exactly the 3 feet of one side are on the board = a straight line = no plane; the determinant check
  (1e-6) only caught that in float64. With a float32 position (seen: geyser flings, res[s,0] unconverted)
  rounding noise passed it: 2595/3000 fits wrong by >5 deg (float64: 0). 317 of the 349 one-step jumps >30 deg
  had exactly 3 feet on. FIX: _fit_feet_plane tests the feet's spread (< 1 voxel rms across = a line -> existing
  center-slope / keep-last fallback) and works in centered float64; geyser values float()ed.
  edge_feet_check.py, 8 arenas, float32: worst jump for a 0.01 voxel move 327 -> 33 deg (rest = float64 behavior).
  OPEN: geysers ended before frame 48534 but jumps went on -> another float32 source exists, not found (combat,
  spawns ruled out). ~32 jumps with 4+ feet (mostly halfpipe) unexplained. Crater 3/1500 cases still 33 deg.
- 2026-12-24 #11 edge spaz fix: user confirms "its not spazzing" (log 223817 halfpipe: one-step jumps >30 deg = 0, was 349).
- 2026-12-24 ## 12. "climb my body too far past a ramp before i fall" (halfpipe). Not from #11 (old = new angles over the
  lip); probably masked by the spaz. The weight allowance (3 voxels) was measured across the map: at the 59 deg lip = 5.8
  along the body. BUILT, awaiting user test: EDGE_SLOPE_ALLOW 1 ("Allowance Along Slope (0 old)", EDGE TUNING) measures it
  along the wall climbed: 3.1. Only climbing OUT over a lip, only ever removes support. Halfpipe 56 of 436 overhang spots
  change, other 7 arenas 0-3 each; slider 0 == old. The extended height map is flat past the halfpipe lip: use the wall inside.
- 2026-12-24 #12 slope allowance: user "idk if you helped" (log 224423: one fall, halfpipe low side). It was the smaller half.
  ## 12b. ROOT CAUSE of climbing past a ramp's top: center over the void = the floor was ONE height (the lip's) for every
  part, so inner legs hanging over LOWER ground were held at lip height. tip_trace step 5213: still held with the lowest part
  4.6 above the ground, 0 legs on. BUILT, awaiting user test: EDGE_REAL_GROUND (EDGE TUNING button "Slope lip floor: REAL
  GROUND / FLAT (old)") = the per-voxel clearance alone decides there. lip_float.py, lift removed: halfpipe walls mean 3-4
  max 7.3, saddle/koth up to 3, tilt/dunes up to 2, crater 0, funnel 0 (hole 1.1). Flat arenas not touched.
- 2026-12-24 #12b real ground: user "a bit better but still too much, most of my body goes up above on the steep edge".
  ## 12c. The weight was checked straight DOWN THE MAP; on a wall the body leans back over the board, so it kept counting as
  on. BUILT, awaiting user test: _weight_over_feet = the weight's spot on the slope under the beetle must have floor too
  (both checks; can only end support earlier). Same slider EDGE_SLOPE_ALLOW (0 = old). lip_overhang.py, rhino, body along the
  wall past the lip, facing out / sideways / backing: halfpipe high 10.9/11.2/9.3 -> 5.4/3.7/3.7, low 6.0/4.9/4.9 ->
  3.6/2.4/2.4; flat rim (crater) 4/2/3; other arenas within ~1. The tipping motion itself was not simulated.
- 2026-12-24 #12 / 12b / 12c: KEPT (user "ok its good"). Next work: plans/next_steps.md.
- 2026-12-24 HIT GLIDE rebuilt without touching renderer.py or any kernel/field (0 of 240 changed, so nothing to recompile):
  the offsets are uploaded with the glide right before renderer.render() and restored right after (~0.3 ms, only while
  something glides). Sims: hit_glide_check.py, physics identical on/off. Slider "Smooth Hit Visuals (0 off)", default 0.6.
  Awaiting user test; full game NOT booted by Claude.
- 2026-12-24 Hit glide: loads normally (21 s to main loop), user "1 bad clipping but rest was ok" BUT "combat feels stale and too
  sticky now". Log 231915 (4 rhinos, 74 s): touching 32.5% of steps, inside the pre-audit 24-36%, so live data does NOT prove it.
  ## 13. STICKY: suspect = HORN_PUSH_OVERLAP 1 (#8). sticky.py, both drive, 86 fights over 3 seeds, one change reverted at a time
  (1 seed): only this one matters. Touching / longest lock, 3 seeds: now 14-17% / .19-.24 s; 0.75 10-12%; 0.5 8-10% /
  .13-.18 s; 0 (old) 6-7% / .10-.13 s; all changes old 7-8%. Max height 14-15 now, 6-10 at 0.5.
  Moving apart by exactly the overlap leaves the horns touching, hits do not bounce (RESTITUTION .025), driving closes the gap.
  RESTITUTION .2 no clear help; .4 little help and doubles spin snaps; PUSH_SMOOTH_SPEED 0 nothing. Cost of 0.5: half the old
  push that moved beetles on horn pitch alone. Second suspect, not measurable offline: the glide softening hits visually.
  No code changed; user to try the sliders live: Horn Push Apart 0.5 first, then Smooth Hit Visuals 0.
- 2026-12-24 Sticky: user "things are actually ok, just need to hit harder" -> sliders of ## 13 left alone. HIT_POWER 2.5
  (user pick, now that the glide hides pops). Sims, 48 fights: knockback mean 6.28 -> 6.51 (+4% only), spin snaps 17 -> 19.
  Same fights at 2.5 with KNOCK_SLIDE .98 / .99: 6.67 / 7.02, snaps 19 / 21. Next lever if 2.5 is not enough (user to try).
- 2026-12-24 New hit defaults (user picks, awaiting test): HIT_POWER 2.2, KNOCK_SLIDE .99, KNOCKBACK_GRACE .7 (was .5),
  RAM_POP .4 / RAM_POP_CAP 7 (were .2 / 3.5). Sims, 48 fights: knockback mean 7.25 vs 7.33 at power 2.5 / grace .5 and 6.81
  at 2.5 / slide .97; snaps 18 / 21 / 19. The sim shows NO effect from ram pop, so launch height is untested. Grace is
  shared by hazard, spray, bomb and back-landing knocks: they slide longer too. The perf log now prints grace and ram pop.
  Log 235018: deep clips 4.3%, body 4.5% (WATCH). Hit juice (pause, shake, burst, sound): user "later", physics feel first.
- 2026-12-25 Log 000244 (4p, giraffe/rhino, the new hit defaults): deep clips 4.1%, body 3.1% = normal. User: "felt not bad" but
  "fast snapbacks when i should maybe be popped up a bit".
  ## 14. RAM POP NEVER LEAVES THE GROUND - PROVEN. pending_lift drains 20% per step; gravity 112 takes 1.87 u/s per step.
  A pop of 7 adds 1.4 on its first step and less after, so vy is reset to 0 on the floor: it needs > 9.3 queued to lift at all
  (slider cap max 8). Any pop alone is dead; it only helps when horn lift is queued too. Suspect since the gravity raise (60 -> 112).
  Sideways speed is NOT spread: a real hit gives 12-13 u/s in ONE step (p90 21, max 27) = the snapback.
  Also: only a hit with no open knock window pops; repeats (about half of the big hits) never do, and grace .7 keeps it open longer.
  snapback.py, ~40-47 hits per setting, 1 seed: fresh hits rise 0.21 voxels now; upward speed given AT ONCE = share x sideways
  speed gained: .5 -> 0.78 (5 of 18 over 1 voxel), .8 -> 1.12 (12 of 21). Distance moved unchanged (5.5 / 5.6 / 5.6).
  PROPOSED, not built (user to OK): slider "Hit Pop (0 old)" doing that, replacing the dead ram pop.
- 2026-12-25 ## 14 follow-up: plan in plans/hit_pop_plan.md (strength x measured up/down direction, one slider, no timer). Not built.
- 2026-12-25 ## 14 HIT POP BUILT, awaiting user test: "Hit Pop (0 old)" 0.9 in COMBAT FEEL; Ram Pop / Ram Pop Cap sliders removed
  (values kept for slider 0). Slider 0 = old code step for step (36 sim fights). 0 -> .9, real code: highest per fight mean
  1.6 -> 2.05, max 9.0 -> 7.1; spin snaps 8 -> 7; victim moved 11.9 -> 11.6; steps with a beetle above y 1: ~2% -> ~28% (WATCH
  floaty: airborne = no traction). No GPU code changed (240 of 240 same). Full game not booted by Claude.
- 2026-12-25 Hit Pop .9: user "not bad", but a beetle in the air is hard to keep pushing, "should be able to finish them but you cant".
  ## 15. Causes: (a) drive is 100% up to air_gap 1.0 (whole voxels on flat ground) and fades to 0 only at 2.5 (AIR_GRACE_LIFT /
  AIR_DEAD_LIFT): a beetle in the air keeps ~88% of its push. Old rule, exposed by Hit Pop. (b) Hit Pop also pops the ATTACKER from
  its own recoil (NEW, ours): horn on top = "surface under you" for the attacker, so it gets the bonus. chase.py, both drive, 5 seeds
  x 24 fights: attacker off the ground 1% -> 19% of steps, victim 10% -> 41%. Victim pushed back at the end: pop off 8.7, now 9.0,
  no self-pop 8.8, no air grip 9.0, BOTH 10.5 (up in all 5 seeds; either alone does nothing measurable).
  PROPOSED, not built: pop only from the speed the OTHER beetle brought (as HIT_POWER does), and drive fades 0.1 -> 0.6 voxels of
  exact lift (one slider "Air Grip", old end kept).
- 2026-12-25 ## 16. POPPED BEETLES NEVER LANDED on flat arenas - ROOT CAUSE, PROVEN with the real update_physics: air_gap is measured
  from int(y), so it reads "standing" anywhere in the last voxel row, and the floor rest clamp stopped the fall right there: a pop of
  14 left the beetle hanging at y 1.74 for good, with full grip. Old bug, exposed by Hit Pop. The "in the air 19% / 41%" of ## 15 was
  mostly this, and its 10.5 came from hanging beetles losing grip forever: do NOT expect it.
  BUILT, awaiting user test (user OK for the other two): LAND_FULLY (no slider; terrain has exact heights, untouched);
  AIR_GRIP slider "Air Grip (1 old)" default 0 = drive fades out 0.1 -> 0.6 voxels up, only after being LAUNCHED (walking downhill
  keeps grip); Hit Pop only from the speed the OTHER beetle brought. All at the old end = old code step for step.
  chase.py, 5 seeds x 24 fights, before -> now: attacker off the ground 19% -> 1%, victim 41% -> 14%; victim drive while up 88% ->
  44%; victim pushed back 9.0 -> 9.4 (within the noise). No GPU code changed. Slopes: only the grip rule checked, on made-up slopes.
- 2026-12-25 Log 003846 (4p; 2 flat rounds, then saddle; pop .9, grip 0, land 1): ~30 falls in 149 s, 2 of them the user's. Deep clips
  84/1826 = 4.6%, body 61 = 3.3% = normal. 8 of 12 falls on the flat arena began with the beetle's y at 7-15, but tumbling, NOT
  flying: from tilt and shape its lowest part was 0-2.6 voxels over the floor (assumes rhino). Whether hits or the bots' own
  driving caused the falls is not in the log.
- 2026-12-25 ## 14-16 KEPT (Hit Pop .9, Air Grip 0, landing fix, attacker not self-popped): user "it felt much better". High tumbles at
  the edge are intended (kills are set up near the edge). Open: Saddle feet, Hercules spin jerks -> plans/next_steps.md section 0.
