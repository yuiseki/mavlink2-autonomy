# Reviews against proved mathematics, 2026-12-31

Two: by the coding agent that wrote the program, and the day's second by another agent, which found four things the first had missed.

## The first, by the writer

Reviewed: commit `853c598`. The mathematics: [LeanControlTheory](https://github.com/yuiseki/LeanControlTheory) (Ctl),
[LeanStateEstimation](https://github.com/yuiseki/LeanStateEstimation) (Est) and
[LeanGeometricEstimation](https://github.com/yuiseki/LeanGeometricEstimation) (Geo). Reviewed by the coding agent that wrote the
program, so this one is not independent.

A theorem is about the mathematics, not about the program. **Reproduced** means that the reviewed program did it, with made-up
input. Nothing here was tried with a real aircraft. The numbers in "Rests on" are what the conclusions stand or fall with.

### Found and changed

| | Reproduced | Mathematics | Now |
|---|---|---|---|
| 1 | **Flies on until it is above the person.** Up high, a person looks smaller again the nearer the aircraft is, and "too small" means "go nearer". From 0.9 m to the side of a person at 3 m height, 1.5 m at 5 m, 2.4 m at 8 m: ends right above them | Not in the libraries, elementary: the size goes as `x / (x² + h²)`, which turns round at `x = h` | goes no nearer to anybody seen more than 40 degrees from above, or when the tilt of the camera is not known (`follow.py`) |
| 2 | **Something 0.4 m away, 35 to 50 degrees off its way, did not count**: 0.2 to 0.3 m beside the path of its middle | Ctl `Passable`: what matters is the distance from the path, not an angle | whatever is less than 1 m beside the way counts too |
| 3 | **Went at full speed up to 3 m, then stopped.** From 1 m/s with 1.5 s to react that ends 1 m before the wall, with 2 s 0.5 m | Ctl `stop_safe_iff`, `kick_limit_iff` | slows down so that it can always come to rest 2 m before it |
| 4 | **Distances 0.95 s old were used as new.** At 30 degrees/s they are off by 28 degrees, all of the 30 that were looked at | Est `time_error_le`: wrong by at most rate times delay | 0.5 s at most, and 45 degrees to both sides, 15 of them for the turn |
| 5 | **A distance that no longer changes was believed for ever.** | Est `recoverable_iff_determines`: a wall that stays and news that stopped look the same, so no program can tell them apart by looking | moving does tell: after 0.5 m towards something whose distance stays the same, it stands still |

### Found and not changed

- **Somebody who crouches or sits looks far away**, and so does a child. Geo `size_confusion`: a size half as big at half the distance gives the
  same picture, exactly. No single picture tells them apart. With `--size` it then goes to half the distance. Only the distances of the
  aircraft's sensors stop it, 2 m before. With `--lookout`, or without sensors, nothing here does.
- **"Nothing in sight" cannot be checked like 5.** In the open it stays the same because it is true. If the news stops there, nobody notices.
- **It does not know its real speed**, only what it asked for. Wind that pushes it by more than 0.1 m/s is not in the sum, and
  neither is somebody walking towards it.
- **The sign to stop was judged by the film it was made with.** "Both arms out wide" was added after seeing that film. 1,250 sightings with no false
  stop are pictures of the same few minutes of the same person, so they count for much less than 1,250 (Est `overconfidence_unbounded`).

### Looked at, and sound

- Following has no integral, so nothing winds up (Ctl `clamped_unwind` is about those that have one). All times are measured, none assumed
  (Ctl `fixed_step_error`).
- Only the newest picture is used, and its age counts from its arrival. How late it is on arrival is not known to the program.
- `one.py` predicts by constant speed and corrects by 0.6 of the place and 0.18 of the speed, which is stable, and no worse than late for somebody who
  walks evenly.
- Turning asks for 0.6 of the angle per second. That gets unstable with a delay of 2.6 s and begins to overshoot at 0.6 s (elementary, not in the libraries).

## The second, by another agent

Of commit `ac692de`. All four were reproduced again before they were changed, and each has a test now.

| | Reproduced | Mathematics | Now |
|---|---|---|---|
| 6 | **In doubt between two people it went on** with the last velocity, up to 0.5 s. This file and the README said that it stops | Est `recoverable_iff_determines`: when the picture does not tell which, the last picture is no answer | stands still at once, until one is seen for certain |
| 7 | **With `--lookout`, something 0.8 m ahead no longer held it back once the news of it was 0.51 s old** | Est `time_error_le`: old means less certain, not gone | what was near stays there until it is seen that it is gone. The same when a sensor goes off, or sees less far |
| 8 | **A sensor that reaches 1 m and sees nothing set no limit** | Ctl `stop_safe_iff`: only what is seen can be `c` | "nothing" counts as far as the sensor reaches. The bridge says 12 m, which is far enough for any speed here |
| 9 | **Somebody cut off by the edge of the picture still had a size**, because the smoothed box was not at the edge yet | Geo `size_confusion`, and here it is not even the whole person | the box as the model saw it decides |

It also said that `stop_safe_iff` was used with no errors at all. Now they are in it: 0.1 m/s and 0.2 m. What it proposed as the property to keep is
a test: **whatever goes missing, the speed allowed never grows** (`test_knowing_less_never_makes_it_faster`, 3,000 random cases. That is a test, not
a proof). There is one exception to stopping: with `--lookout` it does go where the sensors see nothing, if nothing within 4.1 m was there before.

## What the simulations found after that

[57 trials](SIMULATION_RESULTS.ja.md) (Japanese) were planned by another agent and run on the same day. **The 2 m of number 3 were not true when both errors were against it:
1.75 m were left.** `stop_safe_iff` is about one speed, held until it brakes. This program slows down little by little, and for 1.2 s what it was told
before, which was faster, is still to come. Now that is taken as it was (`Vehicle.coming`), and 2.01 m are left. Also: a distance ahead that stays the same was
believed as long as any other distance changed, and a try to get control that ended unclear did not say so.

## Rests on

| | value | from |
|---|---|---|
| time until the aircraft begins to brake | 1.2 s | 0.5 s greatest age of the distances, 0.25 s of the aircraft (below), 0.45 s for all between, **a guess** |
| braking | 1 m/s² | three stops of a real Mini 4 Pro on 2026-12-30, from 0.4, 0.4 and 0.5 m/s: 0.16, 0.18 and 0.24 m, standing after 0.5 s, counted from the order. 0.25 s and 1 m/s² give 0.18, 0.18 and 0.25 m. **Never measured faster than that**; the program may ask for 1 m/s |
| its speed is what it was asked for, up to | 0.1 m/s | 87 moments of steady flight on 2026-12-30, at up to 0.5 m/s in hardly any wind: 0.1 at most, and DJI tells it in steps of 0.1. **Not true in wind** |
| the distances are right up to | 0.2 m | **a guess** |
| the distances themselves | right | **never seen in flight** |
