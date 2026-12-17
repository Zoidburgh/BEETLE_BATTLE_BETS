# Beetle Fleet + Breeding Plan (2026-12-17)

Status: DIRECTION AGREED (user, 2026-12-17) — not started. User sees this as
a potential BIG HOOK "if done right"; it must feel special and smooth.
Builds on plans/customization_design.md (the "weigh-in": stats derived from
measured shape, clamped to 0.7-1.4 of each type's tuned center) and the
older GENETICS_SYSTEM.md (diploid allele model — reused for SHAPE genes only).

## Decisions so far
| Topic | Decision |
|---|---|
| Starting point | Starter fleet = the 8 stock beetles (one per type), genes at today's tuned centers = plays exactly like the current game |
| Solo breeding | YES — you can breed your own beetles |
| Friend breeding | YES — in the lobby, both consent, both get an egg |
| What genes control | SHAPE (+ color/cosmetics) ONLY. Never raw stats. Stats come from the weigh-in of the shape, clamped. (Drops GENETICS_SYSTEM.md's stat genes: no grind-to-win, user's type tuning stays the center, collision analytics stay valid) |
| Cross-type breeding | Same-type only at first; hybrids = maybe later, ultra-rare (big project: horn systems differ per type) |
| Hook level | Aim for a real hook — design for discovery and attachment from the start |

## What makes it special (the pillars)
1. **Hatching is a moment** — egg cracks, the existing ASSEMBLY ANIMATION
   builds the new beetle voxel by voxel; extra glow for a rare trait.
2. **Hatch by playing** — eggs hatch after 1-3 matches in your fleet. No
   real-time timers / energy. Breeding feeds the fighting loop.
3. **Readable inheritance** — breed screen shows both parents' genes as bars
   + the child's likely range ("horn length 12-15, small chance 16"). Players
   plan pairings; never a blind number roll.
4. **Extremes take generations** (ARK-style) — child genes land between the
   parents'; a small mutation chance pushes ONE gene one step past the parent
   range; stacking many generations (often crossing a friend's line pushed
   the same way) reaches the extremes; a per-line mutation cap prevents
   infinite stacking. Hard limits = the generator's safe parameter ranges.
5. **Rare hidden traits** — recessive cosmetic genes that only show when
   both copies match (e.g. gold shell) — makes "breed with the right friend"
   matter. Cosmetic or tiny effect only.
6. **Discovery log ("beetledex")** — per type: shapes/morphs/rare traits
   found vs ???; "first discovered by" credit within the friend group.
7. **Lineage** — every beetle has a name, generation number, parents, a
   small family tree; lines carry the breeder's name ("descendant of Mike's
   line"). Attachment to LINES, not just individuals.
8. **2-click smooth** — garage: pick two -> preview -> BREED -> egg in fleet.
   Lobby: "Breed with friend" -> each picks one -> both accept -> both get
   an egg. Fleet cap (e.g. 20) + RELEASE; "suggest a good pair" helper.

## Avoid
- Stat number grinding (genes are shape only — decided).
- Real-time waits, energy systems, mobile-game feel.
- Menu sprawl — ONE breeding screen.

## Technical design
- **Genome** = per-type set of the beetle GENERATOR's shape parameters
  (body length/width/height, leg length/stance, horn length/shape... exact
  list TBD by what generate/rebuild_beetle parameterizes) + color genes +
  rare-trait genes. Diploid (2 alleles per gene), phenotype = average
  (rounded for voxel counts) — GENETICS_SYSTEM.md core model.
- **Safe ranges**: every gene clamped to what the generator AND the
  collision analytic layer handle ("grid detects, analytics measure" —
  morphing generator params keeps analytics valid; free voxel editing does
  NOT, see customization_design.md §4 Phase E).
- **Stats** = weigh-in of the phenotype body (customization_design.md),
  single-source mass rule, clamps 0.7-1.4.
- **Fleet save**: local JSON in %LOCALAPPDATA%\BeetleBattle (Steam Cloud
  later). Local saves are editable — fine for friends/casual; anything
  ranked later needs a server (out of scope).
- **Network**: a beetle = its genome (tiny). Lobby/game already relays
  beetle configs -> extend with the genome. Friend breeding = exchange
  genomes + a shared random seed so both PCs compute the same egg.
- **Bots** can field random bred beetles — shows off variety.

## Phases (each playable before the next)
1. **Fleet + solo breeding + hatching (offline)** — starter fleet, save
   file, breed screen with preview, egg -> hatch after matches with the
   assembly animation, pick fleet beetle for a match. THE FUN TEST: if
   breeding/hatching your own beetles feels good, build the rest.
2. **Weigh-in** (customization_design.md Phases A-B) — shape drives stats,
   live stat bars, test-drive vs bot. Balance harness (bot-vs-bot across
   extreme builds) per that doc.
3. **Friend breeding in the lobby** (+ fleet beetle selection online,
   genome relay; PROTOCOL bump).
4. **Discovery log, rare recessive traits, lineage tree, names.**
5. Later/maybe: trading, cross-type hybrids, Steam Cloud fleet sync.

## Open questions
1. Exact gene list per type = which generator parameters are safe to vary
   (audit generate/rebuild_beetle + collision analytics before Phase 1).
2. Hatch cost: 1, 2 or 3 matches? Does a loss count?
3. Fleet cap size; can you release starters?
4. How rare is a mutation (target: a noticeable push every ~5-10 breeds)?
5. Rare traits: purely cosmetic, or tiny gameplay effect?
6. Ordering vs multiplayer_session_plan.md: recommend the session/lobby
   work FIRST (friends playtest needs rematch/lobby), breeding Phase 1 next.
