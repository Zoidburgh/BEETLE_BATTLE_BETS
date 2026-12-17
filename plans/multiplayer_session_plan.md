# Multiplayer Session Plan: Modes, Scoring, Teams, Lobby, Choices (2026-12-17)

Status: DESIGN AGREED IN PRINCIPLE (user, 2026-12-17) — not started.
Goal: 2-4 players (humans + bots) can set up, play, rematch and remix a
session without anyone disconnecting, and everyone has a say in the fun
choices. Replaces the standalone "online rematch" fix (it is Phase 5 here).

## Starting point (what exists today)
- Netcode HOST-AUTHORITATIVE; protocol v5 ALREADY reserves game_mode /
  team_of_slot / lives_per_player fields -> mostly UI + rules work, not
  protocol design. Any new message/field = PROTOCOL_VERSION bump.
- FFA lives exist (lives[4], eliminations, last-standing win, lives HUD).
  No kill attribution, by user decision — ring-outs give NO credit.
- Online after a lives win the banner just stays up (no rematch protocol);
  solo bot matches auto-rematch. Friends would have to rebuild the lobby
  after every match — the #1 thing to fix.
- Bots are launch flags (--bots N); --lanhost auto-opens the lobby (dev).
- Beetle config relay exists (each player's type/shape/colors reach everyone).

## Decisions
| Topic | Decision | Status |
|---|---|---|
| Beetle Ball scoring | Score counts UP, first team to X goals wins | DECIDED (user) |
| 3-4 player Brawl | Lives, last standing wins (no kill credit) | agreed in principle |
| Choice governance | Hybrid (below): host = structure, players = their own picks + the fun content | agreed in principle ("your instincts are right") |
| 1v1 Brawl | LIVES, same as bigger matches | DECIDED (user) |
| Team Brawl friendly fire | YES — teammates collide/shove/knock off normally | DECIDED (user: "ofc") |
| Between-round content pick | LOSER PICKS the hazards (+ RANDOM button) | DECIDED (user) |
| Lives display | diegetic, readable, NOT in the way; one display per player in FFA (up to 4) | direction DECIDED, design below, pick a concept |

## Modes (v1)
1. **Brawl (FFA)** — 2-4 players incl. bots. Lives (default 3), last beetle
   standing wins.
2. **Team Brawl** — 2v2 / 2v1 (+bot). Per-player lives; a team wins when
   the other team has no beetle left. Team tint (blue / red) on beetles.
3. **Beetle Ball** — always 2 teams (the two goals + blue/red score digits
   already fit). Death = respawn, no lives. First team to X goals (default
   5). 1v1, 2v1, 2v2.
Later candidates: timed modes, king-of-the-hill, shared team-lives pool.

## Lives display (diegetic, one per player)
Today: a text lives HUD (A7). Want: in-world, glanceable, never blocking the
fight. Candidates (recommended combo first):
1. **Lives scoreboard** (RECOMMENDED primary) — at the spot where the voxel
   score digits already render (players already look there): one column of
   glowing lanterns per player in their color; one goes dark per death; all
   dark = eliminated (column crumbles = elimination moment). Same for 2-4
   players. (Rejected 2026-12-17: per-player rim lanterns "on your side" —
   user: players don't have sides; spawn direction means nothing mid-fight.)
2. **Respawn pips** (RECOMMENDED secondary) — on respawn, N small life pips
   pop above the beetle for ~2s then fade. Info when you care, gone when you
   fight.
3. Shell spots — lives as glowing spots on the beetle's back (camera sees
   backs). Most diegetic, zero extra space; risk: small/hard to read in a
   4-beetle scrum.
4. Reuse the voxel score digits as per-player life counters at the rim
   (cheapest; least charming).
Beetle Ball keeps the existing blue/red score digits (team score counts up).
Constraints: voxel/particle budget (render-bound game — reuse existing
stamp/debris paths), must also read on the mini PC at 30 FPS.

## Who decides what (governance)
Host-authoritative networking still holds: every choice is a tiny reliable
message TO the host; the host tallies/validates and broadcasts the result
(same as inputs today). No sync risk from democracy.

| Choice | Who | Why |
|---|---|---|
| Mode + target (lives / goals) | Host | shapes the whole session; constant re-votes get old |
| Own team | Each player clicks own team | friends pick partners; host keeps SHUFFLE + AUTO-BALANCE to break deadlocks |
| Own beetle (type/shape/colors, later fleet pick) | Each player | already works |
| Arena + hazards | Players, BETWEEN rounds (loser-picks or vote) | the "what next" fun — where people want a say |
| Bots, kick, start | Host | structure; someone must be able to move things along |
| Mid-match changes | Nobody (host at most) | past sync bugs came from mid-match toggles; also unfair mid-fight |

## Lobby screen (one screen does everything)
```
 MODE:  [ Brawl ]  [ Team Brawl ]  [ Beetle Ball ]     LIVES: 3 / GOALS: 5
 ──────────────────────────────────────────────────────────────────
 1  Mike (host)   Rhino     [BLUE]   READY
 2  Friend1       Stag      [RED]    ...
 3  Bot           random    [BLUE]   [remove]
 4  (empty)                          [+ ADD BOT]
 ──────────────────────────────────────────────────────────────────
 [ SHUFFLE TEAMS ] [ AUTO-BALANCE ] [ INVITE FRIEND ]   [ READY ] [ START ]
```
- Team buttons hidden in Brawl. Bots added/removed in the lobby (replaces
  --bots for players; flag stays for dev).
- READY-UP: match starts when all humans are ready; host can FORCE START.

## Between rounds
- Results banner -> **REMATCH** (same setup) or **BACK TO LOBBY** (everyone
  stays connected; change mode/teams/bots; START again).
- Content pick (DECIDED: loser picks): the loser picks the next hazards from
  a short list or hits RANDOM. Quick vote dropped from v1.
  TEAMS: BOTH players of the losing team pick together (user 2026-12-17).
  No conflict: each pick is a request to the host using SET semantics
  ("comet = ON", never "toggle") so simultaneous clicks agree instead of
  cancelling; the list shows who set what ("comet (Mike)"); picking ends
  when both press DONE or a short timer runs out.
- Late join: a new player joins the LOBBY between rounds (not mid-match).
- Departure: slot frees, match continues (existing A8 departure handling).

## Phases (each = build -> 2-PC test -> commit)
1. **Session protocol**: lobby state message (mode, target, slot->team,
   bots, ready flags) host->all; small player->host requests (my team,
   ready, my pick). PROTOCOL bump. Host owns state, guests render it.
2. **Lobby screen** (UI above) incl. add/remove bots in-lobby.
3. **Modes + scoring rules**: Brawl lives, Team Brawl team-elimination,
   Beetle Ball first-to-X (+ win detection per mode, team tint).
4. **Ready-up + START flow** (host force start).
5. **Rematch / Back to lobby** (fixes the stuck banner; reuses solo-bot
   auto-rematch reset path).
6. **Between-round content pick** (loser picks + random; vote option).
7. Polish: results screen per mode, team score HUD for 2v2 ball.

## Test gates
Each phase on the 2-PC rig (+ bots): both screens agree on mode/teams/
scores/winner; rematch x3 without anyone reconnecting; leave/rejoin between
rounds; then a 3-human session (Rung 4) before wide friend playtests.
