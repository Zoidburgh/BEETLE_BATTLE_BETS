# Player Customization: Geometry-Derived Stats ("The Weigh-In")

Design doc, 2026-12-10. Status: PITCH ACCEPTED IN PRINCIPLE, details open —
sections marked **[ASSUMPTION]** are my guesses and the places to revise.
Companion docs: plans/beetle_identity_plan.md (the per-type stat system this
builds on), plans/beetle_identity_levers.md (lever catalog).

## 1. Core concept

Players never edit numbers. They pick a TYPE, shape its body in a garage
editor, and the game MEASURES the result like a physics object. Stats derive
from the measurement. The budget is physical — everything added costs mass
somewhere, everything stretched moves balance — so tradeoffs are automatic
and readable from the silhouette.

### The stat stack

```
final stat = global base        (physics sliders: FORWARD_SPEED, ROTATION_SPEED...)
           x type center        (BEETLE_TYPE_STATS — the user's hand-tune, THE SOUL)
           x geometry modifier  (weigh-in, normalized to the type's STOCK body)
```

- **Type center**: the TYPE IDENTITY tuning the user is doing now. Geometry
  never overwrites it. Picking a type = picking a center.
- **Normalization**: each type's STOCK body is measured once; a player build
  is measured RELATIVE to it. Stock build => every modifier = 1.0 => plays
  exactly like the tuned center. No calibration problem: the user's tuning
  survives any formula change by construction.
- **Sensitivity exponent per stat**: `geo_mod = (stock_measure / build_measure) ^ k`
  - k = 0: geometry never touches this stat (pure type identity)
  - k = 1: full physics
  - The k values are the designer dials for "how much does the body matter";
    they can be tuned per stat without touching anything else.
- **Clamps**: every modifier clamped (proposed 0.7–1.4 **[ASSUMPTION]**) so no
  build leaves its type's lane or breaks the sim.

## 2. What the weigh-in measures

All measurable from the voxel build at edit/spawn time (one pass over the
voxel list; stock references computed once at startup per type):

| measurement | how |
|---|---|
| mass `M` | voxel count **[ASSUMPTION: all voxels weigh the same — could weight shell > leg later]** |
| yaw inertia `I_yaw` | Σ m·(dx²+dz²) about the COG |
| pitch/roll inertia | Σ m·(appropriate axes) about the COG |
| COG height `H` | mass-weighted mean y |
| footprint `F` | stance extents of leg-tip positions (x and z spread) |
| horn reach `R` | max forward extent of horn voxels from horn pivot |
| horn moment `I_horn` | Σ m·r² of horn voxels about the horn pivot |
| ride height / leg length `L` | body underside height above ground |
| bounding box | overall dims (for garage limits, not stats) |

## 3. Geometry -> stat map (the heart — REVISE HERE)

Per existing stat key. "k" column = proposed starting exponent, ALL
**[ASSUMPTION]** — the explicit design intent is that the user re-decides
these, especially which stats are pure identity (k=0).

| stat key | influenced by | direction | proposed k | rationale |
|---|---|---|---|---|
| `weight` | mass M | more voxels = heavier | 1.0 | the honest one — mass IS mass. **THE ONLY STAT MASS MAY SET** (see Single-Source Rule below) |
| `accel` | — (identity only: "muscle") | — | 0 | **CHANGED 2026-12-10**: mass->accel cost is computed AT RUNTIME (drive force / weight^ACCEL_MASS_LINK, live slider, shipped). The weigh-in must NOT also derive accel from mass — that would double-count. Geometry leaves accel alone |
| `fwd` (top speed) | mass M | heavier = lower top speed | 0.5–1.0 | **momentum budget**: M x v_max ≈ constant => every build's full charge hits in the same class => no build pair is unable to kill (see §6). k picks how strictly the budget binds |
| `ramp_time` | mass M | heavier = longer wind-up | 0.5 | big things take runway |
| `charge` | — (identity only) | — | 0 | **[ASSUMPTION]** keep the charge CAP as pure type character; mass already slows reaching it via ramp_time. Alternative: light builds get bigger charge (momentum budget via charge instead of fwd) — user's call |
| `turn` | yaw inertia I_yaw | spread-out mass = slower turning | 0.7 | long horns/wide bodies genuinely cost turning; the flanking counter to tanks |
| `turn_nerf` | — (identity only) | — | 0 | commitment-at-speed is type character, not physics |
| `tilt` (horn pitch spd) | horn moment I_horn | heavier/longer horn = slower swing | 0.5 | a mast swings slower than a dagger. **USER FLAGGED: horn speeds may need to stay type-centered — if so set k=0 and horn mass costs nothing here** |
| `yaw` (horn yaw spd) | horn moment I_horn | same | 0.5 | same flag as tilt |
| horn ranges (pitch_up/dn, yaw_max/min) | — (identity only) | — | 0 | stays in BEETLE TUNING panel, already tuned |
| `back` | mass M | track fwd proportionally | same as fwd | no reason to diverge **[ASSUMPTION]** |

### SINGLE-SOURCE RULE (anti-entanglement, decided 2026-12-10)

Mass lives in exactly ONE number: the `weight` stat. Every consequence of
mass is computed at RUNTIME from weight, never baked into other stats:

- received-impulse resistance: /weight at the collision site + lift drain
- hitting harder: x attacker weight^WEIGHT_PUNCH at the collision site (shipped)
- slower accel: drive force / weight^ACCEL_MASS_LINK (shipped)
- 3-axis inertia: apply_weight_to_beetles(), every frame

So the weigh-in later derives ONLY `weight` from measured mass, and all of
the above follow automatically with zero double-counting. Corollary: no
other stat's geometry formula may use mass M as an input. (Other
measurements — yaw inertia, COG, reach — are fair game for their stats;
they are not mass, even though they correlate with it.)

### Stats that DON'T have per-type keys yet (new work if geometry should drive them)

| would-be stat | influenced by | direction | note |
|---|---|---|---|
| stability / self-righting | COG height H + footprint F | low & wide = stable, tall & narrow = tippy | RESTORING_STRENGTH / GROUND_TILT_ANGLE are GLOBAL today — needs a per-beetle key first (phase-2 item in beetle_identity_plan). The most VISIBLE geometry payoff after mass; recommend adding |
| lever / reach payoff | horn reach R | longer = more lift leverage | ALREADY WORKS — LIFT_LEVER measures real contact distance at runtime, no key needed. Reach also = range, its own reward |
| ride height | leg length L | taller legs = harder to scoop under? | speculative, skip in v1 **[ASSUMPTION]** |

## 4. Editor: parameterized morphs first, free voxels later

**Phase order matters for a collision-system reason**: the stack is "grid
detects, analytics measure" — the analytic layer (spine capsule, leg cage,
horn footprint, per-type motion channels) assumes shapes it knows. Morphing
the EXISTING generator's parameters keeps the analytics valid (they can read
the same parameters); free voxel placement breaks their assumptions and is a
much bigger project.

- **Phase A — weigh-in function + stock references.** Measure all 8 stock
  bodies, print the reference table. No gameplay change; verifies the
  measurement code. (Cheap: the voxel lists already exist at generation.)
- **Phase B — garage sliders.** Expose generator parameters per type (body
  length/width/height, leg length/stance, horn length — exact set TBD from
  what generate_beetle_geometry actually parameterizes **[ASSUMPTION: it is
  parameterized enough; genetics test files suggest yes]**). Live derived-stat
  bars while dragging + one-click test-drive vs a bot. TYPE IDENTITY window
  gains a read-only "derived" display mode for player builds.
- **Phase C — breeding** (2026-12-17: promoted to a potential main hook —
  full plan in plans/breeding_plan.md: fleet, solo + friend breeding,
  hatching, shape-only genes). Genome = the garage
  parameter set. Crossover + mutation -> body -> weigh-in -> fight. Builds on
  the existing beetle_genetics_test_v2 / horn_genetics_test prototypes. Zero
  new physics.
- **Phase D — netcode.** Build parameters ride game-option sync (new option
  => PROTOCOL_VERSION bump + all send_game_options call sites). Host
  physics authoritative => weigh-in can't be spoofed.
- **Phase E (maybe never) — free voxel editing**, only if the analytic layer
  gets a generalization pass.

## 5. Garage constraints

- Bounding box + voxel count min/max (protects sim + collision footprint
  windows).
- Legs must reach ground, horn must attach in the type's mount zone.
- Auto-mirror symmetry (option to break it later?) **[ASSUMPTION]**.
- Modifier clamps are the real guardrail: a legal build can be WEIRD but its
  stats stay in 0.7–1.4 of center.

## 6. Balance architecture (why no matchup goes dead)

1. **Momentum budget** (§3 fwd row): every build's peak hit is the same
   class — kills are POSSIBLE in every pairing by construction.
2. **Multiple kill channels**: shove-out, scoop/lift-toss, hazard
   positioning. A build should be weak to at least one channel; heavy
   resists lift force but tall+heavy = high COG = tips big once moved.
3. **Sudden death backstop**: after N seconds without a knockdown, escalate
   an existing hazard (board break from rim / wandering hole). Hard
   guarantee no match runs forever, whatever the math misses. Discrete and
   visible (feel compass) — NOT a creeping fatigue force.
4. **Empirical grid**: bot-vs-bot harness across archetype builds logging
   win rate, avg time-to-kill, TIMEOUT RATE per pair. Timeout pairs = dead
   matchups found before players find them. (Harness built only on user
   request — no auto test runs.)

## 7. Known assumptions to revisit (the shortcut list)

1. Mass = raw voxel count (no per-part density).
2. Clamp range 0.7–1.4 for all modifiers (could differ per stat).
3. Which stats are k=0 pure identity — ESPECIALLY horn tilt/yaw speed
   (user leaning identity-centered) and charge.
4. Momentum budget implemented via fwd (top speed) rather than via charge.
5. Morph-parameter set = whatever the generator exposes today.
6. Symmetry enforced.
7. Stability keys worth adding (my recommendation, not yet agreed).
8. Exponent starting values in §3 are all uncalibrated guesses.

## 8. What this reuses (why it's cheap)

Weigh-in emits a BEETLE_TYPE_STATS-format row -> existing physics consumes
it unchanged. TYPE IDENTITY window = dev override + player readout. Identity
tuning the user does NOW = the centers forever. Fixed-type bots = test
drivers. Genetics prototypes = breeding starter. Hazards = sudden death.
