# mavlink2-autonomy

[日本語](README.ja.md)

Sees people in the live picture of a drone, and steers after one of them, by standard MAVLink 2.

**State: early. It has never steered a real vehicle.**

| vehicle | steering tried with | a real one |
|---|---|---|
| DJI Mini 4 Pro, through [dji-mini4pro-mavlink2](https://github.com/yuiseki/dji-mini4pro-mavlink2) | the bridge's made-up aircraft | allowed, not tried yet |
| PX4 1.18.0, multicopter | its own simulator (SIH) | **refused** |
| ArduPilot Copter 4.7.3 | its own simulator (SITL) | **refused** |
| anything else | nothing | **refused** |

Finding people was tried with films of real flights of the Mini 4 Pro. In the simulators the person is made up: they have no camera.

The velocities are the same standard message for all. The rest is not:

| | gets to steer by | when this program dies | limits of height and distance |
|---|---|---|---|
| dji-mini4pro-mavlink2 | `NAV_GUIDED_ENABLE` | hovers after 0.4 s, gives the sticks back after 3 s | in the phone app |
| PX4 | velocities for a second, then Offboard mode | **started to fly home** (Return), after about a second. With its default settings, and without a remote controller | none here; its own geofence |
| ArduPilot | Guided mode | stood still, stayed in Guided | none here; its own fence |

An older program of ours, with the same way of finding and following but without MAVLink, followed a person with a real Mini 4 Pro on 2026-12-30.

## With a DJI Mini 4 Pro

| dji-mini4pro-mavlink2 | this |
|---|---|
| the app on the phone, DJI to MAVLink 2 and back | finds people, their joints, the sign to stop |
| limits of speed, height and distance; the remote controller always wins | decides where to go, and when to stop. Has a limit of speed of its own |
| **tells**: state and live picture | **asks**: velocities |

Nothing here knows DJI's SDK.

## What it does

- **Keeps to one person.** Not the nearest or the biggest of each picture: when two could be the one, it stops.
- **Turns to them**, and with `--size` keeps the distance.
- **Stops when they hold a hand up high, or both arms out wide**, for half a second. There is no other sign, because a sign misread must never do more than stop. In 75 minutes of film of a real flying day, it read the one time a person waved both arms at the aircraft, about 1.7 s after they began and in spite of a stuttering network, and nothing else: not touching the hair or a hat, not holding a remote controller (1,250 sightings of people). A single raised hand was not in that film. The rule for both arms was made after seeing it, so another day has still to show how good it is.

- **Comes to rest at least 2 m before anything in its way**, and slows down before that, when the vehicle tells distances (`OBSTACLE_DISTANCE`). In its way is what is within 45 degrees of where it goes, or less than 1 m beside it. It goes on turning to the person, who counts as an obstacle too. Up and down are not looked at. Where the sensors do not work it does not move either, unless `--lookout` says that a person looks out instead, and nothing near was seen before they stopped. Tried with the bridge's made-up aircraft only: **what a real Mini 4 Pro tells in flight is not known yet.** A vehicle that tells no distances is not held back, and the program says so before it starts.
- **Goes no nearer to somebody it sees from more than 40 degrees above.** From there, nearer looks smaller.

## What it does not do

- **It never takes off and never lands.** A person does, with the remote controller. It steers an aircraft that hovers already.
- **It does not fly around obstacles.** It only does not move towards them, see above. Trees with thin branches, wires and glass are hard to see for any such sensor. Fly it where there are none.
- **It does not know who crouches from who is far away**, nor a child from an adult. With `--size` it would go nearer to them. Keep the person standing.
- **It does not notice a frozen picture** that keeps coming as if it were new: it is not told when a picture was taken. Then it goes on as if the person stood still.
- It does not search. When the person is gone, it ends.
- **It does not limit height or distance**, only speed. The app of dji-mini4pro-mavlink2 does.
- It holds no position. Standing still means a velocity of zero, and PX4's small simulator, whose estimates are off, really went 4 m in 11 s with that. ArduPilot's moved 2 cm.

It ends, with the aircraft hovering and the sticks given back, when: the sign to stop, the person is gone, somebody touches the remote controller, the aircraft says nothing for a second, the model fails, or the time is up. It never begins again by itself. Without a fresh picture it stands still.

## Using it

```sh
git clone https://github.com/yuiseki/mavlink2-autonomy && cd mavlink2-autonomy
uv sync
```

A model, as ONNX. They are not in this repository:

| | finds | sign to stop |
|---|---|---|
| [YOLOX-s](https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx) (Apache-2.0) | people | no |
| [LibreYOLO26s-pose](https://github.com/LibreYOLO/libreyolo26) (Apache-2.0) | people and their joints | **yes** |

The second has to be made once, in an environment of its own:

```sh
uv run --no-project --with "libreyolo[onnx]" python -c 'from libreyolo import LibreYOLO; LibreYOLO("LibreYOLO26s-pose.pt").export(format="onnx", imgsz=640)'
```

Then, in this order:

```sh
mavlink2-autonomy replay FILM.mp4 --model MODEL.onnx --out seen.mp4   # a film, no aircraft
mavlink2-autonomy watch --model MODEL.onnx                            # the live picture, sends nothing
mavlink2-autonomy follow --model MODEL.onnx --seconds 30              # steers. Asks before it does
```

(with `uv run` before each).

`--size` is about 1.25 divided by the distance in metres, for somebody 1.7 m tall: 0.25 for 5 m, 0.4 for 3 m. More than 0.5 is never reached, because it stops before.

`watch` and `follow` need the bridge running with `--video`, `follow` also with `--commands`. The bridge talks to one program: QGroundControl cannot listen on the same ports at the same time.

## Trying it with PX4 and ArduPilot

Their own simulators, in Docker, without a screen or a GPU. The first run downloads about 50 MB.

```sh
uv run pytest -n 4       # a minute or two, no Docker
uv run pytest -m sitl    # seven minutes: takes off, follows, is taken over, lands. Add -k PX4 or -k ArduPilot for one of them
```

PX4's ports are fixed (14540, 14550), so close QGroundControl first. GitHub runs all of it at every push.

`follow --simulator` steers them by hand. **It says that nothing real is at the other end. Do not use it to get around the refusal.**

## Before it moves a real aircraft

The aircraft's own simulator first (see the bridge's HOWTO). Then an open place without other people, and somebody with the remote controller in their hands who watches the aircraft, not the screen. The laws of the place apply.

How two reviews against proved mathematics changed it, and what it rests on: [docs/SELF_REVIEW.md](docs/SELF_REVIEW.md).

MIT. An independent project, not made, approved or supported by DJI.
