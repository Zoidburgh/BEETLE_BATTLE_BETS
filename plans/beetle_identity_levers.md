# Beetle Type Identity — Lever Catalog (design doc, 2026-12-10)

Goal: give each beetle type a distinct movement/physics identity (spider already
turns faster) as a balance tool. This doc maps (1) what is ALREADY per-type,
(2) every global knob that could become per-type, with current values and where
it's applied, and (3) implementation/infrastructure notes. No changes made.

---

## 1. What is already per-type

### 1a. The live-tunable stats table — `BEETLE_TYPE_STATS` (beetle_physics.py:1105)

One dict per type, indexed by `horn_type_id` (rhino 0, stag 1, hercules 2,
scorpion 3, atlas 4, bombardier 5, spider 6, giraffe 7). Edited live in the
BEETLE TUNING panel (beetle_physics.py:30336), persisted to `beetle_tuning.json`
(saved via button, auto-loads at startup and overrides code defaults per-key).

| key | what it multiplies | applied at | current spread |
|---|---|---|---|
| `fwd` | FORWARD_SPEED **cap** (12.5) | beetle_physics.py:2695 | scorpion 0.72, spider 0.64, rest 1.0 |
| `back` | BACKWARD_SPEED **cap** (7.0) | beetle_physics.py:2696 | scorpion/spider 0.857, rest 1.0 |
| `turn` | ROTATION_SPEED (2.5) | beetle_physics.py:22611 | spider 1.35, rest 1.0 |
| `tilt` | HORN_TILT_SPEED (2.0) | beetle_physics.py:22825 | stag 1.15, atlas 1.187, scorpion 0.92, giraffe swapped |
| `yaw` | HORN_YAW_SPEED (1.15) | beetle_physics.py:22894, 22936 | stag 1.393, hercules 1.386, rhino/atlas 1.258 |
| `pitch_up/dn` | horn pitch range (degrees) | via `rebuild_horn_limit_tables()` :1126 | all differ |
| `yaw_max/min` | horn yaw range (degrees) | same | stag +53/-14.4, giraffe ±55, etc. |

**KEY SUBTLETY:** `fwd`/`back` scale only the speed **cap**, not the drive
force. MOVE_FORCE (120) is global, so a slow type (spider) reaches its lower
cap *sooner* — same shove, lower top. Acceleration is NOT currently a per-type
dial (see §2A).

### 1b. Hardcoded per-type physics/mechanics

- **Default horn pose**: `HORN_DEFAULT_PITCH_*` constants (:1061-1065) — not in
  the stats table, not slider-tunable.
- **Specials** (each with its own constants, none in the tuning table):
  - Bombardier spray: 3 charges, SPRAY_COOLDOWN 0.4 (:3753), burst size, aim.
  - Scorpion venom: VENOM_MAX_CHARGES 3, 4s recharge, speed 28 (:3848-3853);
    tail: TAIL_ROTATION_SPEED 50 / return 35, range +20/-25° (hardcoded :22847).
  - Spider silk: SILK_MAX_CHARGE 100, regen 3.9/s, two shot types R/Y
    (:3803-3821). Floor silk gives **spider +5%/particle speed boost**, others
    -1% slow; body silk -1% universally (:22630-22641).
  - Giraffe neck: pitch runs at yaw speed and vice versa (stats table trick),
    two-segment collision model, pivot at shaft tip (:8899).
- **Geometry = implicit identity**: horn length/shape sets reach, collision
  footprint, and the LIFT_LEVER payoff (contact farther forward of pivot moves
  faster → scores + delivers more lift, LIFT_LEVER 0.5 :20767). Leg count/gait
  (spider/scorpion 8-leg quadrupod) is visual + leg-cage collision.
- **Controller mappings** differ per type (:1318-1419).

---

## 2. Global knobs that could become per-type (the lever catalog)

Everything below is one value for all 8 types today. Grouped by the identity
axis it would express. "Cheap" = pure multiplier on an existing read site,
same pattern as `turn`; "Structural" = touches many sites or has known bugs.

### A. Acceleration & run-up (the "rate of run increase" ask) — all cheap

| lever | current | where | identity it expresses |
|---|---|---|---|
| Drive force (accel) | MOVE_FORCE 120 / BACKWARD_MOVE_FORCE 85 | applied :22721/:22728 | sluggish-but-fast (heavy charger) vs instant-but-slow (darter). Distinct from the cap multiplier — this is the missing half. |
| Hold-speed ramp time | SPEED_RAMP_TIME 2.0s | ramp :22683-22685 | how long a run-up takes to reach the bonus |
| Hold-speed bonus cap | +150% fwd / +80% back (hardcoded 1.50/0.80 :22684-22685) | caps read :2718 | how BIG the top-end charge is (hercules huge, spider flat) |
| Ground friction | FRICTION 0.88 | | glide/drift vs grippy stop |
| Air friction | AIR_FRICTION 0.985 (:20780) | | keeps launch momentum or not |

**Gotcha if bonus caps go per-type:** the turn penalty normalizes by the
hardcoded 1.50/0.80 (:22598-22602) — it must read the same per-type cap or
fast-ramp types get the wrong steering penalty.

**Feel note:** memory/physics-feel-compass — ramps that reset on pop-up/knock
are already the established pattern; per-type ramp fits it.

### B. Turning (beyond the existing `turn` multiplier) — cheap

| lever | current | identity |
|---|---|---|
| Stationary pivot bonus | 1.3 hardcoded (:22609) | pivots-in-place well vs must-be-moving |
| Turn penalty at speed | floor 0.70, scales with speed bonus (:22602) | can steer a charge vs committed when charging |
| Pure-pivot turn ramp | TURN_RAMP_BONUS 0.4 / TURN_RAMP_TIME 2.0 | spider-style wind-up agility |
| MAX_ANGULAR_SPEED 8.0 / ANGULAR_FRICTION 0.65 | knocked-spin, not controlled turn | how much hits spin you |

### C. Mass / collision weight — THE big untapped axis — structural

All beetles are **equal mass**; impulse code splits 50/50 and the lift-recoil
fix (:19077 comment) exists because of it. Shared globals:
IMPULSE_MULTIPLIER 0.7, TORQUE_MULTIPLIER 1.95.

- **Moment of inertia**: every type gets BEETLE_RADIUS × 1.15 = 18.4 on all
  3 axes (:2282-2287). plans/smoothness_audit_2026-07-20.md item **5a** already
  calls per-type inertia "mass legibility" and documents a **known bug**: the
  advanced Inertia slider writes only yaw `moment_of_inertia` on beetles[0..1];
  `pitch_inertia`/`roll_inertia` never update (~:29457/:29522). Fix the slider
  when doing this.
- Per-type **mass** proper would need an impulse-split term at every
  beetle-beetle impulse site (equal-mass assumptions are scattered; e.g. the
  0.5 split pattern). Heavier = shoves more, gets shoved/lifted/tumbled less —
  the single strongest identity lever, and the most invasive.
- **Cheap near-equivalents** that fake mass without touching impulse math:
  - STANCE_BRACE / STANCE_BRACE_CHARGE (:20761-20762) — grounded torque
    absorption, mechanism verified working (--bracetrace), currently 0 by user
    call. A per-type brace = "planted heavy" without mass math.
  - Victim-side launch susceptibility: TUMBLE_MULTIPLIER 6.2, AIR_NUDGE_CAP
    8.25, KNOCKBACK_CAP 12 — per-type victim multipliers.
  - Attacker-side: HORN_LIFT_STRENGTH 1.36, LIFT_CAP 12, RAM_POP 0.2,
    LIFT_RECOIL 0.18.

### D. Stability / tipping — cheap, pairs with C

| lever | current | identity |
|---|---|---|
| GROUND_TILT_ANGLE | 92° | how far it can be tipped while grounded |
| RESTORING_STRENGTH / WEAK_RESTORING | 35 / 25 | rights itself fast (low atlas) vs stays tipped (tall giraffe) |
| GROUND_TILT_SPEED / AIRBORNE_TILT_SPEED | 8 / 10 | how violently it rocks/tumbles |

CAUTION: edge/death tipping has 7 known bugs (plans/edge_death_retrospective.md)
— per-type restoring/tilt will interact with that area; read it first if going
here.

### E. Air game — cheap

AIR_CONTROL 0.0 (drive floor while airborne), NERF_SPEED_CUT 0.26,
AIR_POP_SLOW 0.30, AIR_FRICTION 0.985. Per-type AIR_CONTROL = acrobat
(bombardier/spider keep some steering aloft) vs brick (hercules ballistic).

### F. Horn/weapon feel (mostly covered already)

Not yet per-type: HORN_DAMPING_CAP 0.9, HORN_LOCK_TURN_FACTOR 0.35 (who wins
a horn-lock grind), YAW_GRIND_PUSH/LIFT/TILT 75/80/0.03 (stag identity
natural fit), TIP_BONUS (currently 0 globally — could return as a per-type
tip-fighter trait), default horn pose (§1b).

### G. Ball handling — a whole separate identity dimension

BALL_LIFT_STRENGTH (Scoop Lift 7.8), SCOOP_REFLECT 0.5, SCOOP_FLICK_WINDOW
0.05, BALL_CARRY_SPEED 15, BALL_LOFT 1.35 — all global. Per-type scoop/carry
would create striker/defender roles in ball mode. Ball-path-only changes are
verifiably beetle-combat-neutral (the a206795 precedent).

### H. Specials' numbers (already unique mechanics, fixed tuning)

Spray cooldown/charges, venom charges/recharge, silk regen/costs, tail speeds
— none are in the stats table or on sliders. Adding them per-type-tunable is
really "make the special tunable" (each only applies to its one type anyway).

---

## 3. Infrastructure notes (when implementing)

- **Pattern to extend**: add key to each `BEETLE_TYPE_STATS` row (:1105) →
  slider in BEETLE TUNING panel (:30336) → multiply at the apply site. The
  JSON loader merges per-key (:1160-1164), so old `beetle_tuning.json` files
  keep code defaults for new keys — safe.
- **JSON override trap**: a saved `beetle_tuning.json` silently overrides
  later code-default retunes for keys it contains. The working tree has one
  now (untracked). When shipping new code defaults, re-save or delete it.
- **Multiplayer**: physics is host-authoritative; the host's table is truth.
  BEETLE_TYPE_STATS is NOT in `send_game_options` — a guest with a different
  json mispredicts slightly between syncs (corrected at 20Hz). Fine offline/
  casual; if it matters, syncing the table = new option → PROTOCOL_VERSION
  bump (network.py) + update all `send_game_options` call sites.
- **Bots** use the same input→movement path, so per-type movement applies to
  them automatically (bot-type variety from 310c0ec makes this visible fast).
- **Feel compass** (memory): keep every new slider's old feel reachable
  (1.0-multiplier default), prefer discrete/event mechanics over continuous
  resistances.

## 4. Rough effort ranking

1. **Cheap multipliers, big identity payoff**: accel force, ramp time + bonus
   cap, air control, stance brace, restoring strength, tilt caps, grind
   strength, victim-launch multipliers. Each is ~3 small edits in the
   established pattern.
2. **Medium**: per-type ball handling (several ball sites), default horn pose
   into the table, specials' numbers onto sliders.
3. **Structural**: true per-type mass/inertia (many impulse sites, plus the
   3-axis inertia slider bug from the 07-20 audit must be fixed en route).
