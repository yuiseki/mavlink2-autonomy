# Self-review against proved mathematics, 2026-12-31

Reviewed: commit `853c598`. The mathematics: [LeanControlTheory](https://github.com/yuiseki/LeanControlTheory) (Ctl),
[LeanStateEstimation](https://github.com/yuiseki/LeanStateEstimation) (Est) and
[LeanGeometricEstimation](https://github.com/yuiseki/LeanGeometricEstimation) (Geo). Reviewed by the coding agent that wrote the
program, so this is not an independent review.

A theorem is about the mathematics, not about the program. **Reproduced** means that the reviewed program did it, with made-up
input. Nothing here was tried with a real aircraft. The numbers in "Rests on" are what the conclusions stand or fall with.

## Found and changed

| | Reproduced | Mathematics | Now |
|---|---|---|---|
| 1 | **Flies on until it is above the person.** Up high, a person looks smaller again the nearer the aircraft is, and "too small" means "go nearer". From 0.9 m to the side of a person at 3 m height, 1.5 m at 5 m, 2.4 m at 8 m: ends right above them | Not in the libraries, elementary: the size goes as `x / (x² + h²)`, which turns round at `x = h` | goes no nearer to anybody seen more than 40 degrees from above, or when the tilt of the camera is not known (`follow.py`) |
| 2 | **Something 0.4 m away, 35 to 50 degrees off its way, did not count**: 0.2 to 0.3 m beside the path of its middle | Ctl `Passable`: what matters is the distance from the path, not an angle | whatever is less than 1 m beside the way counts too |
| 3 | **Went at full speed up to 3 m, then stopped.** From 1 m/s with 1.5 s to react that ends 1 m before the wall, with 2 s 0.5 m | Ctl `stop_safe_iff`, `kick_limit_iff` | slows down so that it can always come to rest 2 m before it |
| 4 | **Distances 0.95 s old were used as new.** At 30 degrees/s they are off by 28 degrees, all of the 30 that were looked at | Est `time_error_le`: wrong by at most rate times delay | 0.5 s at most, and 45 degrees to both sides, 15 of them for the turn |
| 5 | **A distance that no longer changes was believed for ever.** | Est `recoverable_iff_determines`: a wall that stays and news that stopped look the same, so no program can tell them apart by looking | moving does tell: after 0.5 m towards something whose distance stays the same, it stands still |

## Found and not changed

- **Somebody who crouches or sits looks far away**, and so does a child. Geo `size_confusion`: a size half as big at half the distance gives the
  same picture, exactly. No single picture tells them apart. With `--size` it then goes to half the distance. Only the distances of the
  aircraft's sensors stop it, 2 m before. With `--lookout`, or without sensors, nothing here does.
- **"Nothing in sight" cannot be checked like 5.** In the open it stays the same because it is true. If the news stops there, nobody notices.
- **It does not know its real speed**, only what it asked for. Wind that pushes it is the `ev` of `stop_safe_iff`, and it is not in the sum. Neither is
  somebody walking towards it.
- **The sign to stop was judged by the film it was made with.** "Both arms out wide" was added after seeing that film. 1,250 sightings with no false
  stop are pictures of the same few minutes of the same person, so they count for much less than 1,250 (Est `overconfidence_unbounded`).

## Looked at, and sound

- Following has no integral, so nothing winds up (Ctl `clamped_unwind` is about those that have one). All times are measured, none assumed
  (Ctl `fixed_step_error`).
- Only the newest picture is used, and its age counts from its arrival. How late it is on arrival is not known to the program.
- `one.py` predicts by constant speed and corrects by 0.6 of the place and 0.18 of the speed, which is stable, and no worse than late for somebody who
  walks evenly.
- Turning asks for 0.6 of the angle per second. That gets unstable with a delay of 2.6 s and begins to overshoot at 0.6 s (elementary, not in the libraries).

## Rests on

| | value | from |
|---|---|---|
| time until the aircraft begins to brake | 1.2 s | 0.5 s greatest age of the distances, 0.25 s of the aircraft (below), 0.45 s for all between, **a guess** |
| braking | 1 m/s² | three stops of a real Mini 4 Pro on 2026-12-30, from 0.4, 0.4 and 0.5 m/s: 0.16, 0.18 and 0.24 m, standing after 0.5 s, counted from the order. 0.25 s and 1 m/s² give 0.18, 0.18 and 0.25 m. **Never measured faster than that**; the program may ask for 1 m/s |
| the distances themselves | right | **never seen in flight** |
