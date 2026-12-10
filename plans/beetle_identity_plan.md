# Beetle Identity Tuning Plan (2026-12-10)

Companion to plans/beetle_identity_levers.md (the full lever catalog). This is
the concrete plan: which per-type parameters to add, where each hooks in, the
GGUI layout, and the live-tuning workflow. Target: every parameter tunable
per-type from the BEETLE TUNING panel while a match runs, saved to
beetle_tuning.json.

## Design rules (constraints this plan obeys)

1. **Physics consistency — everything must read visually.** Every knob is
   expressed through motion the eye can attribute: acceleration shows as
   wind-up, weight shows as "budges less in EVERY channel at once". No knob
   may scale one received channel and not the others (selective resistance
   reads as rubber/cheating). This is why weight is ONE knob feeding all
   received responses, not separate lift/push/spin resistances.
2. **Old feel at default** (feel compass): every new key defaults to the
   current global behavior (multiplier 1.0 / current constant), so an
   untouched type plays byte-identical to today.
3. **Same infrastructure as the existing table**: new keys live in
   `BEETLE_TYPE_STATS` (beetle_physics.py:1105), get a slider in BEETLE
   TUNING (:30336), persist via the existing save/load (the per-key JSON
   merge means old beetle_tuning.json files are safe).

---

## Phase 1 — the per-type parameter set

### Already in the table (no work)

`fwd`, `back` (top-speed caps), `turn`, `tilt`, `yaw` (horn speeds),
`pitch_up/dn`, `yaw_max/min` (horn ranges).

### NEW must-have keys

| key | slider label | range (default) | hooks in at | what you'll see/feel |
|---|---|---|---|---|
| `accel` | Accel x | 0.3–2.5 (1.0) | force mults :22720/:22727 (MOVE_FORCE 120 / BACKWARD 85) | wind-up. Low = lumbering start even with a high cap; high = darts off the line. The missing half of `fwd` (which only moves the ceiling). |
| `charge` | Charge Bonus | 0.0–2.5 (1.5) | replaces hardcoded 1.50 at :22684; **ALSO the turn-penalty normalization :22598-22602 must read it** (else fast-charge types get wrong steering penalty) | how much faster a held run gets than base. 0 = flat speed (spider?), 2.0+ = freight-train charge (hercules?). Backward bonus stays global 0.8. |
| `ramp_time` | Ramp Time x | 0.25–3.0 (1.0) | multiplies SPEED_RAMP_TIME at :22683 | how LONG the run-up takes. Short ramp + small charge = nimble; long ramp + big charge = committed charger. |
| `weight` | Weight x | 0.5–2.5 (1.0) | three hooks, see below | shoved less, lifted less, tumbled/spun less, all proportionally — reads as mass. Attacker side untouched (hitting a heavy feels like hitting a wall; a heavy hitting you feels unchanged from its side — both visually coherent). |

### Weight: the three hooks (all central, no scattered edits)

Everything received routes through exactly three places, so one knob stays
consistent across channels:

1. **Linear push** — the single beetle-beetle impulse site already has
   per-side received scales `_b1_scale`/`_b2_scale` (:19080, the
   BALL_BEETLE_RECOIL / LIFT_RECOIL pattern). Divide each side's scale by its
   own weight. CAVEAT: the smooth-push velocity-matching branch (:19120+,
   PUSH_SMOOTH_SPEED) converges both beetles equally — weight the match too
   (light one moves toward the heavy one's velocity more than vice versa) or
   slow bulldozing ignores weight while pops respect it (visible
   inconsistency at the threshold).
2. **Vertical lift** — all `pending_lift +=` sites drain at ONE place
   (:2448-2453, `self.vy += drain`). Apply `drain / weight` there. Optionally
   also scale the per-hit caps (LIFT_CAP, AIR_NUDGE_CAP, KNOCKBACK_CAP floor)
   by 1/weight — aerial contacts are cap-dominated, so without this a heavy
   still juggles like a light once airborne. Recommended: yes, same knob.
3. **Angular (pitch/roll/yaw)** — every torque site already divides by the
   per-beetle `moment_of_inertia` / `pitch_inertia` / `roll_inertia` fields
   (:2282-2287, currently 18.4 for all). Set them to `18.4 * weight` and the
   whole angular channel follows for free. Do this at spawn/type-change AND
   from the slider (fields are cached on the object — needs an
   `apply_weight_to_beetles()` refresh, same pattern as
   `rebuild_horn_limit_tables()`). **While here, fix the audit 5a bug**: the
   advanced Inertia slider writes only yaw inertia on beetles[0..1]
   (~:29457/:29522) — route it through the same refresh.
   - Optional garnish: multiply `_brace` (:2483) by weight so heavies brace
     harder if STANCE_BRACE is ever turned back on. One line.

NOT in phase 1: true momentum-conserving mass-ratio impulse split. The
received-side scaling above is the LIFT_RECOIL/BALL recoil pattern the game
already uses and reads correctly; full mass math can replace it later without
changing the knob's meaning.

### Phase 2 — nice-to-haves (same 3-edit pattern, add when wanted)

| key | what | caution |
|---|---|---|
| `grip` | FRICTION 0.88 multiplier — drifty vs planted stops | interacts with ice (×2 cap) |
| `air_ctrl` | per-type AIR_CONTROL floor — acrobat vs ballistic brick | |
| `restore` | RESTORING_STRENGTH/WEAK_RESTORING mult — self-rights fast vs stays tipped | edge/death tipping has 7 known bugs (plans/edge_death_retrospective.md) — test near edges |
| `pivot` | the hardcoded 1.3 stationary-turn bonus | |
| `turn_ramp` | TURN_RAMP_BONUS/TIME per type | spider already has flat `turn` 1.35; pick one identity mechanism to avoid double-dipping |

---

## GGUI plan: NEW standalone "TYPE IDENTITY" window (user call 2026-12-10)

A separate box holding ALL per-type speed/identity sliders. Horn RANGES stay
in the old BEETLE TUNING panel (already tuned, user: leave them); COMBAT FEEL
globals stay there too. The per-type SPEED sliders (fwd/back/turn/tilt/yaw)
MOVE out of the old panel into this one — never two sliders writing one key.

- Toggle button in the settings panel next to the BEETLE TUNING toggle
  (`show_type_identity` flag, same pattern as :28114).
- Position: `window.GUI.begin("TYPE IDENTITY", 0.64, 0.15, 0.24, 0.80)` —
  RIGHT of BEETLE TUNING and below the LIVES band. (First placement at
  x=0.10 was invisible: the SETTINGS panel owns x 0.01-0.36 and covered it —
  same reason BEETLE TUNING sits at 0.37.)
- **Shares `beetle_tuning_sel`** with the old panel: scrubbing Type in either
  window switches both — one selected type everywhere.

```
┌─ TYPE IDENTITY ─────────────────────────┐
│ Type        [==|------] 3               │  slider_int 0-7, shared sel
│ >>> SCORPION <<<                        │
│ note: yaw slider inert (tail type)      │  per-type caveat line
│ --- Movement (x global base) ---        │
│ Fwd Speed x      [0.72]   0.3-1.5       │
│ Back Speed x     [0.86]   0.3-1.5       │
│ Accel x          [1.00]   0.3-2.5   NEW │
│ Charge Bonus     [1.50]   0.0-2.5   NEW │
│ Ramp Time x      [1.00]   0.25-3.0  NEW │
│ Turn Speed x     [1.00]   0.5-2.0       │
│  = 9.0 u/s, 22.5 charged, ramp 2.0s     │  computed readout
│ --- Body ---                            │
│ Weight x         [1.00]   0.5-2.5   NEW │
│ --- Horn Speed (x global base) ---      │
│ Pitch Speed x    [0.92]   0.3-2.5       │
│ Yaw Speed x      [1.00]   0.3-2.5       │
│ ---                                     │
│ [ SAVE TUNING TO FILE ]                 │
│ [ RELOAD TUNING FILE ]                  │
│ [ RESET THIS TYPE TO CODE DEFAULTS ]    │
│ [ SHOW ALL TYPES: OFF ]                 │
│ (status line)                           │
└─────────────────────────────────────────┘
```

Details:
- **Per-type caveat line** (GGUI can't grey sliders, so say it): bombardier
  "no horn: pitch/yaw sliders inert (spray)"; scorpion "yaw inert (tail)";
  spider "fangs fixed: pitch/yaw aim silk only"; giraffe "neck: pitch/yaw
  speeds are swapped by design".
- **Readout line**: base u/s (FORWARD_SPEED × fwd), full-charge u/s
  (× (1+charge)), ramp seconds (SPEED_RAMP_TIME × ramp_time). Numbers + feel.
- **RESET THIS TYPE**: restores the selected row to code defaults — needs a
  deep copy `BEETLE_TYPE_DEFAULTS` snapshot taken at startup BEFORE
  load_beetle_tuning() merges the json.
- **SHOW ALL TYPES toggle**: appends 8 compact read-only text rows
  (`spider  f.64 b.86 t1.35 a1.0 c1.5 r1.0 w0.7`) — side-by-side balance
  view while tuning, no extra windows.
- Weight slider edit triggers `apply_weight_to_beetles()`; SAVE/RELOAD
  buttons reuse the existing whole-table JSON functions (new keys included
  automatically).
- Old BEETLE TUNING panel after the move: Type (shared) → Horn Range (4
  sliders + rebuild call) → COMBAT FEEL — and it gains back the rows the
  speed sliders used.

## Live-apply audit (why each knob works mid-match)

- `accel`, `charge`, `ramp_time`: read per-substep from the table at the
  input block — live instantly. (`charge` also read in the cap at :2718 via
  forward_bonus — bonus recomputes every substep, so live.)
- `weight` linear/lift hooks: read at collision/drain time — live. Inertia
  fields: cached — live only via the refresh call (slider + spawn + type
  change + RESTART BOT MATCH path).
- No Taichi kernels involved anywhere in these paths (all Python-side beetle
  state) — no recompile spikes, no field-write costs.

## Persistence / net / bots

- beetle_tuning.json: new keys merge safely over old files. REMEMBER the
  working tree already has an untracked beetle_tuning.json — after settling
  new code defaults, re-save or delete it so stale values don't shadow them.
- Multiplayer: host-authoritative — host's table is truth; guest mispredicts
  between 20Hz syncs if files differ. Acceptable now; syncing the table =
  PROTOCOL_VERSION bump later if wanted.
- Bots drive the same input path — all knobs apply to bots automatically.
  With BOT TYPES FIXED (310c0ec) you can spar the exact type you're tuning.

## Tuning workflow (per type, ~5 min each)

1. Solo match vs ONE fixed bot of the type you're tuning (BOT TYPES FIXED +
   RESTART BOT MATCH), BEETLE TUNING open, Type slider on that type.
2. Movement pass (watch the bot do it too): Accel first (off-the-line feel),
   then Charge Bonus + Ramp Time together (the readout shows charged u/s and
   time-to-cap), Turn last (it fights the speed-bonus turn penalty — test
   turning mid-charge).
3. Weight pass: ram the tuned type with a rhino, horn-lift it, watch: shove
   distance, lift height, tumble — all three should shrink together as
   Weight rises. If one channel doesn't follow, a hook is missed (that's the
   visual-consistency acceptance test).
4. SAVE TUNING TO FILE after each type; RELOAD to A/B against the last save.

## Suggested starting identities (just a seed — your call)

| type | accel | charge | ramp_time | weight | existing |
|---|---|---|---|---|---|
| rhino | 1.0 | 1.5 | 1.0 | 1.0 | baseline |
| stag | 1.1 | 1.2 | 0.8 | 1.0 | snappy pincers |
| hercules | 0.7 | 2.2 | 1.6 | 1.6 | slow freight train, big jaws |
| scorpion | 0.9 | 1.0 | 1.0 | 1.2 | already slower cap; planted |
| atlas | 0.8 | 1.8 | 1.3 | 1.4 | low scooper, hard to budge |
| bombardier | 1.4 | 1.2 | 0.6 | 0.7 | light skirmisher |
| spider | 1.5 | 0.6 | 0.5 | 0.7 | agile: instant speed, flat top, flies when hit |
| giraffe | 0.9 | 1.4 | 1.2 | 0.9 | reach; a bit tippy |

## Implementation order

1. Table keys + sliders + accel/charge/ramp_time hooks (incl. turn-penalty
   normalization fix) — compile-check, you tune.
2. Weight: inertia refresh (+ fix 3-axis Inertia slider bug) → drain divisor
   → collision `_b*_scale` + weighted smooth-push → cap scaling. Each step
   playable on its own; the acceptance test is workflow step 3.
3. Phase 2 knobs only after phase 1 identities feel right.
