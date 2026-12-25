# How to test performance (written 2026-12-26, after the combat / drawing speed work)

## Which test for which question
| Question | Use | Why |
|---|---|---|
| Is it really faster, does it feel right? | The user's own match + saved log | Only this has the real mix of players, arena, panel, window |
| What should I work on? | The user's log: averages, then the slow-frame list | Shows the real cost, not what we expect |
| What inside that section is slow? | Bot run of a scratch copy with timers (section_profile.py) | Counts and times every launch, splits off the Python part |
| Did my change alter any result? | Offline old vs new (the *_ab.py tools) | Same input to both, compares every number. Seconds, no window |
| How much faster is this one piece? | The same *_ab.py tool | Steady. A whole frame varies too much between runs |
| Why one single freeze? | Match it to the frame BEFORE it and the log's arena events, then trigger that event in a copy | Averages hide it |
| Does loading miss something? | cold_fields_list.py + cold_fields.py | Finds first-use freezes without having to trigger them |

A bot canary is good for "does it crash" and for timing inside a section. It is bad for judging fps (runs differ by
~10 fps on the same scene) and for feel. Ask or announce it first, keep it under ~2 minutes, never while the user plays.

## Order that worked
1. User plays and saves a log. 2. Pick the biggest cost. 3. Time inside it (copy + bots). 4. Change it.
5. Old vs new offline: 0 values may differ, or explain why (parallel blocks can differ from run to run: compare old vs old too).
6. Short bot run with DIFFERENT beetle types, not only rhinos. 7. Local commit. 8. User plays, saves a log.

## Reading a log
- Averages cover only the last 120 frames before saving: save DURING the busy moment, not after the match.
- The slow-frame list keeps the 20 newest slow frames of the whole session. Real frame time = frame_total + present.
- Look at p50 / p95, then the list. Compare logs only with the same arena, number of living beetles, and panel open / closed.
- "Resolution: 1920x1080" is the start size, not the size after resizing the window. "present" freezes = resize / driver, not the game.
- A freeze is charged to whatever section was running: "all_particles 104 ms" was the arena switch, not particles.

## What things cost here (CPU backend)
- Kernel launch 0.05-0.09 ms; ~0.008 ms per Python argument; to_numpy / from_numpy 0.15-0.2 ms however small; read_small ~0.1.
- canvas.triangles / scene.mesh / scene.particles: ~1-2 ms fixed per call.
- First Python read of a field, and separately the first write: 10-30 ms (compile). New field used from Python = prepare it at loading.
- Best pattern: ONE launch for all beetles / pairs, ONE numpy array in and out, ti.loop_config(serialize=True) for small scans.

## Mistakes to avoid
- Guessing the cause. Wrong this time: "first ball hit compiles" (nothing over 15 ms), "measuring a beetle's shape" (0.5 ms). Time it first.
- Testing one beetle type only. Finding callers by memory: grep ALL callers after changing a function's arguments.
- Names in the measuring code that the game also uses (`_ok` was overwritten by the game and looked like a game crash).
- Copies of the game write logs too: turn save_perf_log off in the copy, use --cachedir + --noseed for cold-start tests, delete the copy.

## Parked: speed work for later
Worth it if the user notices it:
- START MATCH click: ~260 ms in gui, then ~165 ms (should be shorter since 3a67537, no log yet).
- First giraffe switch: confirm the 175 + 107 ms freezes are gone (test copy only showed ~20 ms, so maybe not the whole cause).
- One ~14 ms hit step per bot run with rhino / scorpion / giraffe / stag: cause unknown.
- net_prologue 5-21 ms blip (cause unknown). 254 ms ball hit (log 232351, once): only if it comes back.
Small, steady: tab bar not drawn while panels are closed (~1 ms, changes the look), present + particles + mesh (~5 ms, Taichi's own
cost), unnamed ~1 ms, br_ladybug 0.4, debris 0.3, leg-dust animation.
Window size: 1080p vs 900p made no difference in July 2026; LARGER than 1080p was never measured.
