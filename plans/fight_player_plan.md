# FIGHT PLAYER + FINDING THE FUN FIGHTS (priority, user 2027-01-01)
Recorded fights played back in the real game, with a free camera and slow motion. One tool for three things: "watch it learn" videos, trailer shots, later the dreams of `train_your_beetle_plan.md`.

## CHECKED 2027-01-01
- SURPRISE WORKS (`python -m ml.surprise_check`, 78 fights of level 7 against itself): the trainer's second net (`v` in every brain file) names the winner 3 s before the fall in 76%, 2 s in 81%, 1 s in 99%.
  Size of a comeback = how far behind it once saw the later winner: usual 0.14, top tenth 0.63 and more (1 = lost for sure). A blunder is the same thing seen from the other side.
- Spectacle works by numbers (`python -m ml.fun_fights`, 198 recorded fights): height, tumbling, saves at the edge. Nobody has LOOKED at the picks yet: that is what the player is for.
- 6 fights per training stage are already recorded (x y z, turn, tilts, horn, speeds, 60 a second), rhino and stag, from knowing nothing to today.
- The game draws beetles only from `beetles[slot]` and its previous step (`render_x` ... in the main loop). So playback = skip the fight's physics, write the recorded pose there; drawing, legs, shadows,
  smooth motion between steps stay the game's own. The recording is steps, so slow motion is simply feeding time in slower.

## STEPS (each usable by itself, own commit)
- [ ] F1 THE PLAYER. A fight from ../ml_runs on the round board. Window FIGHT PLAYER: run, stage, fight, play / pause, step, speed 0.1-2, from the start, off. Free camera (the training has no player to follow).
      `ml/record.py` reads the files, `play_step()` is called where the physics steps are. Off = the match goes on as if nothing was.
      Legs: from the movement, as for a bot; in the air they scramble if it pressed something (old recordings do not say: from being off the floor).
      Pass: a recorded fight looks the same as when it was fought (positions identical), nothing of the match changes after "off", no new full rebuild of the game.
- [ ] F2 RECORD THE BEST. New format: also keys, in the air or not, both second-net guesses, types, body sizes, colors, arena, seed, brain and stage, physics version, and 1.5 s after the fall. The trainer scores
      every practice fight and keeps per stage: 3 great, 3 surprising, 3 dumb (0.3 MB together). Exam fights stay as they are: the same six in every stage = the progress video.
      Cost: poses of a running fight are kept in memory only, the second net runs once per decision. Pass: training not more than 5% slower.
- [ ] F3 FIND AND SHOW. A list of the best with why ("comeback 0.86", "thrown 26 high"), a small line of who is winning, jump to the moment it turned, slow motion by itself at the throw.
- [ ] F4 FILMING. Hide every window and text (one key), slow camera flight around the fight, any colors and arena look, text "after 8 minutes of practice", PLAY ALL STAGES in a row = the finished progress video.
      Recorded with OBS or similar; the game writes no video itself for now.
- [ ] F5 REAL MATCHES. The same recorder in the game: last 30 seconds always in memory, a key saves them. Then hazards, ball and dust need to be recorded or set off again: later.

## CAREFUL
- Hits have dust and sound that come from the physics, which is off: F1 without, F4 sets them off again at touches.
- An impossible speed in a recording (a beetle jumping several voxels in a step) is probably a hole in the physics: look at those first when the player works, they are a bug list for free.
- Training stops while the game is open: build and test the player after a run, not during one.
- ../ml_runs is not in git. What gets used in a video is copied to `brains/library/RUN/fights/`.
