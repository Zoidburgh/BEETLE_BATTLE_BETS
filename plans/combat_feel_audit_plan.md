# Combat feel audit — handoff + plan (written 2026-12-24)

Start here in a fresh session. Read this file, then the "must read first" docs below,
BEFORE touching code. The user asked for a DETAILED AUDIT, NO CHANGES: find what can
remove "consistent crazy jerks (visually too)" and make combat feel better, while
keeping fights decisive (no stalemates — "someone should die"). The user says combat
is "actually pretty good" right now, so this is polish, not a rescue.

---------------------------------------------------------------------------------
## 1. What the 2026-12-23/24 session did (branch arena_mods)

Pushed to GitHub up to `4211a50`. Local, NOT pushed: `eeabc9f` (exact contact).

Terrain arenas (sloped boards: crater, koth, tilt, dunes, ridge, saddle, funnel, halfpipe):
- `ea49e6a` rim heights = the arena's ground CONTINUED past the edge
  (terrain_height_grid(extended=True), floor_height_ext / renderer.terrain_h_ext) +
  formulas evaluated in the outline's frame (cell i at i-64). Funnel hole rim now level.
- `aefe00b` edge slope shading uses continued ground (no light fans); skirt pieces
  colored per end (no stripes).
- `2c2c566` TEMPORARY clip trace (clip_trace.csv, CLIP_TRACE = True,
  lowest_horn_clear field) — STILL IN THE CODE. Remove it once terrain clipping is
  confirmed done (user was happy with the funnel at the end of the session).
- `f5bb6e6` beetles seated on terrain at arena switch; while the old edge system owns
  a beetle (center over void), the per-voxel ground clearance still counts.
- `66cbab7` edge-owned tilt target = plane through the real feet (terrain_feet_tilt).
- `fc123f5` tilt-follow only while the target keeps the same source (no one-step
  -40 -> 0 deg snap at the funnel hole); feet can't tell -> keep last target.
- `5434134`, `4211a50` leg animation: airborne paddle minimum 9 -> 4, only after
  0.25 s on the latched airborne flag (was raw air_gap > 1 -> legs stuttered on slopes).

Combat:
- `eeabc9f` EXACT CONTACT (plans/exact_contact_plan.md): grid still detects; near-miss
  candidates confirmed on the DRAWN voxels (drawn = grid cell + owner frac + yaw
  residual). Removed ghost pushes (contact used to fire with 0.5-1.4 voxels of daylight).
  Slider "Exact Contact (0 old, 1 on)" (PHYSICS TUNING, under Leg Cage Push).
  A/B in 4-bot fights (user logs perf_20261224_0923*): clipping metrics equal or
  better with it on (deep clips 0.81 off vs 0.46-1.04 on, pass-throughs same, body-sep
  pushes 3.58 -> 0.64 per 100 frames). User: "its better ur right".
  Known: frequent MINOR clips exist with it on AND off (pre-existing).
  Known: horn sank into the flat floor once during a low tumble — most likely the
  existing NO-POGO rule (_is_pole_support: a tilted beetle is not held up by its horn).

Still open from earlier (not combat): hazards on terrain, bot slope awareness,
player 3/4 spawns on terrain, scorpion/bombardier projectiles exploding on terrain.

---------------------------------------------------------------------------------
## 2. User rules that govern this audit (non-negotiable)

- Questions are not change requests. This is an AUDIT: report, propose, then wait.
- NO BAND-AIDS (memory no-physics-bandaids): no cap/threshold/smoothing/snap tweaks as
  "fixes". State what the code computes vs what the geometry/physics requires, prove it
  with numbers (offline sim with real voxels, or log data), propose ONE root-cause fix.
- FEEL COMPASS (memory physics-feel-compass): the user keeps DISCRETE impact-event
  mechanics (one-shot on real hits, impulse>6 gate) and asymmetric redistribution of
  existing forces; REVERTS continuous forces, resistances, damping scales and
  per-substep delivery caps ("super floaty and slow"). Every feel change ships with a
  slider whose one end = the old feel. Expect ~50% reverts; keep each change one commit.
- Grid detects, analytics only measure (memory collision-system-notes): analytic shapes
  must never ASSERT contact — failed 3 times (ghost pushes).
- No auto canaries / background runs; the user tests in game. Never run heavy scripts
  while the user plays. Compile-test new Taichi funcs offline with a timeout
  (ti.static unrolling of neighbour loops ballooned a compile to 13 GB).
- Flat (normal) fighting must not get worse. Fights must stay decisive.
- Local commits after verified steps are fine; push only when told.

## 3. Must read first (prior attempts — do not re-propose what failed)
- plans/jerk_fix_plan.md — measured spike diagnosis; per-substep delivery caps REVERTED.
- plans/combat_smoothing_retrospective.md + plans/combat_smoothing_attempt.patch
- plans/smoothness_audit_2026-07-20.md (backlog), plans/smoothness_plan.md
- plans/bvb_combat_consistency_plan.md, plans/collision_consistency_plan.md
- plans/horn_collision_plan.md, plans/horn_tunneling_plan.md, plans/exact_contact_plan.md
- plans/air_feel_notes.md, plans/air_nerf_plan.md, plans/soft_juggle_plan.md (soft juggle stays OUT)
- memory: collision-system-notes (LOCAL-FRAME LABELS IN beetle_collision LIE — crossed
  torque mapping is an ACCEPTED quirk, do not "fix"; pitch/roll sign conventions).
- COMBAT FEEL panel values shipped with combat smoothing v2 (memory project-history).

---------------------------------------------------------------------------------
## 4. Audit plan

GOAL: a beetle only moves suddenly when the player can SEE what hit it. Big hits stay
big and sudden; what goes away is motion with no visible cause (snaps, one-frame
spins, pops). NOT the goal: smoother/softer combat overall (July's smoothing pile was
rewound because the user couldn't tell what was hitting them).

Two outputs, both reports, no fixes until the user picks:
1. A ranked list of root causes of visible jerks, each with evidence (code path +
   numbers), a root-cause fix shaped to the compass, its slider, risk to decisiveness,
   and how the user will test it.
2. Phase F: which old design decisions / band-aids are holding combat back.

ORDER: A (map) + F1 (layer inventory) together, offline horn-crossing check, then B
(trace, user plays), then C / D / F2, then E (one report covering both outputs).

### Phase A — map every place a beetle's DRAWN pose can change discontinuously
For position (x, y, z) and rotation (yaw, pitch, roll), list every writer between two
rendered frames and whether it is a velocity (smooth) or a direct POSITION/ANGLE write
(teleport). In beetle_physics.py look at (non-exhaustive):
- beetle_collision response: shaft penetration push-out, shaft-vs-shaft separation,
  body-spine separation, leg cage, horn crossing un-cross (1.0-1.5 voxels per beetle / step),
  ball paths; impulse + torque sites (nine torque sites), pending drains, lift/yaw-lift.
- floor push (MAX_FLOOR_CORRECTION 1.2/step), edge tipping, terrain tilt-follow,
  horn rear-up (horn_terrain_contact), restoring springs + close-enough finish.
- render side: interpolation (prev/alpha), VISUAL_TILT_STEP slew limiter (10 deg/frame,
  0.5 rad lag clamp), quantized stamp (0.05 rad) + residual glide, per-voxel rounding
  (lattice shimmer while rotating), net_vis_offset decay (guests), terrain render_y +1.0.
For each: max size per step, how often it fires in a real fight, and whether the render
hides or amplifies it.

### Phase B — measure (needs the user)
Rules for the trace (added 2026-12-24):
- READ-ONLY. July's --jerktrace edited hot physics paths and was itself suspected of
  changing the feel (jerk_fix_plan.md; still in git stash - do NOT pop it). Prove it:
  same seed/inputs with the trace on and off must give identical positions.
- Rank on DRAWN motion, not raw forces. Raw spin spikes of 21.5 rad/s were measured in
  July, but spin is clamped to 8, so the spike was never fully visible.
- Tag every jerk "real hit" (impulse > 6 gate, visible contact) or "no visible cause".
  Rank the second group. Plain frequency x size would put the best hits on the fix list.
- Log match length and kills: neither was found in the perf logs, and Phase D needs both.
- Remove the terrain clip trace (CLIP_TRACE) first, once the user confirms terrain
  clipping is done: one trace at a time.

Add ONE temporary trace (user dislikes tracker churn: one trace, removed after), e.g.
jerk_trace.csv: per beetle per frame, drawn-pose deltas (position, angles) and per
physics step the contribution of each writer from Phase A tagged by cause; rows only
when a frame's change exceeds what velocity alone explains. User plays normal 2-player
and 4-bot fights (flat arena first), saves perf logs. Rank causes by
(frequency x visible size, "no visible cause" group first). Also capture time-to-kill / match length to watch
decisiveness.

### Phase C — root-cause each top jerk class
For each top cause: what it computes vs what the physics requires, offline repro with
real voxels where possible, ONE fix in compass shape (event-shaped, or convert a
teleport into the momentum/velocity it represents, or fix the geometry that makes the
push large). No caps or smoothing as fixes. Slider with old-feel end.

### Phase D — decisiveness check
Make sure nothing proposed adds resistance that creates stalemates. Measure match
length / kills per minute in bot fights before vs after each change (the user runs
these). Candidates to look at only if data shows stalemates: grinding equilibrium when
both push head-on (does contact produce a decisive winner or a frozen shove?).

### Phase E — report to the user (covers A-D and F)
Plain-language ranked list (simple explanations — user preference): what they see,
why it happens, the proposed fix, risk, slider, how to test. Plus the Phase F verdict: the 1-3 foundations worth changing
(if any), which patches each would make unnecessary, and what to leave alone. Then wait
for picks.
Implement picks one commit each; user tests each in game.

### Leads already known (verify, don't assume)
- Minor clips every few seconds in fights (on/off exact contact alike): response
  separates over several steps after real touch. Check how push-out vs velocity
  response is split; a contact that starts AT touch may want its first-step push-out to
  match the actual overlap (measure first).
- Horn into the floor in low tumbles: NO-POGO rule (_is_pole_support) — audit whether
  the horn should stop at the floor surface without holding the beetle up (supporting
  vs blocking are different things).
- FIRST SUSPECT: horn crossing un-cross. It moves each beetle 1.0-1.5 voxels in one step
  (up to 3 between them); walking is ~0.2 voxels/step at FORWARD_SPEED 12.5. Fired 55
  times in 2824 physics frames (~47 s) in perf_20261224_092455_4p. Rate per 100 frames:
  1.9 Exact Contact off, 1.4-2.1 on, so exact contact did not clearly change it. It fires
  ONLY when the grid sees no contact, using straight-line horn segments, so some fires may
  be false alarms (compare "analytics never assert contact"). Check offline with real
  voxels: did the drawn horns really pass through each other?
- Lift-advantage flip (audit 1c, still open): ADVANTAGE_THRESHOLD 0.5 has no hysteresis;
  crossing it swaps to a branch with ~3x the lift and different pitch torque.
- Already shipped, don't re-propose from the July backlog: tip/shaft leverage smoothing
  (TIP_SMOOTH), airborne hysteresis (airborne_h), per-type weight + 3-axis inertia.

### Phase F — is something we built holding the game back? (user ask, 2026-12-24)
Question: starting from first principles, which past decisions would we not make again,
and which patches only exist to cover for them? Look for ONE wrong foundation that
explains several patches, not a list of ugly code.

What a contact should be: two surfaces touch at real points; each point pushes along the
surface that was hit; the push is as hard as the closing speed and weight; overlap is
rare and small because fast motion is caught before it gets deep.

F1. Inventory. beetle_collision is ~3,160 lines (ball code included) with ~55 direct
position writes, ~80 velocity writes, ~50 spin/tilt writes and 78 tuning params (rough
grep counts). For every response layer record: the problem it was added for (git log /
plans), what it assumes, which other layers can act on the SAME contact in the same
step, and what would break without it. Verdict: FOUNDATION / HONEST FEATURE / PATCH
(name the root cause it covers) / DEAD.

F2. Suspected foundations, to prove or clear with numbers:
1. HIT DIRECTION. Beetle-vs-beetle impulses push along the line between body CENTERS,
   then smoothed over time, wherever the horn actually struck. The ball had the same
   flaw and got a true surface normal (BALL_SURFACE_NORMAL); beetles never did.
   Measure: angle between the center line and the real struck surface, per hit.
2. ONE AVERAGED CONTACT POINT per pair for the main impulse. Two horns touching in two
   places average to a point that may be on neither. The ball got independent
   multi-contact; beetles did not.
3. THE GRID STORES ONE OWNER PER CELL, so deep overlap ERASES contact and the response
   weakens as clipping deepens. Body-sep, shaft and crossing layers may exist mostly to
   cover this. Measure: contact count vs true overlap depth.
4. SEVERAL LAYERS ANSWER ONE CONTACT (impulse, shaft push, shaft-vs-shaft, leg cage,
   body-sep, mini-separation). Measure: layers firing per pair per step and their sum
   vs the push the real overlap needs.
5. POSITION TELEPORTS instead of velocity: they carry no momentum, so they look causeless.
6. 60 HZ, ONE STEP: fast horn sweeps skip through; the crossing detector is the patch.
   Measure: horn tip travel per step in real fights. Finer steps cost CPU.
7. CLAMPS HIDING OVERSIZED FORCES: spin/tilt clamps cut spikes, so strong and medium
   hits can end up looking the same. Measure: how often hits land on a clamp.

F3. Guardrails:
- Being a patch is not a reason to remove it. It must cause something the player feels,
  or block a fix that would help.
- Accepted quirks (crossed torque axes) and abandoned rebuilds (edge contact model,
  analytic detection, soft juggle, delivery caps) may be NAMED as costs, with their
  history. Do not quietly re-propose them.
- No big rewrite. The edge contact model rebuild broke ordinary play and was dropped.
  A foundation fix goes in as one slider-gated step (0 = old feel); patches it makes
  unnecessary are removed only AFTER the user likes it, one per commit.
- "Nothing here is holding us back" is a valid result.
