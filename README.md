# mavlink2-autonomy

[日本語](README.ja.md)

Sees people in the live picture of a drone, and steers after one of them, by standard MAVLink 2.

**State: early. It steers one kind of vehicle, and has never steered a real one.**

| vehicle | seeing | steering |
|---|---|---|
| DJI Mini 4 Pro, through [dji-mini4pro-mavlink2](https://github.com/yuiseki/dji-mini4pro-mavlink2) | with films of real flights | with the bridge's made-up aircraft only |
| PX4, ArduPilot, others | not tried | **refused**: not tried |

The messages are standard, so others can follow. But how a program gets to steer, what the vehicle does when the program falls silent, and who limits height and distance are not the same everywhere. Each has to be made and tried in a simulator first.

An older program of ours, with the same way of finding and following but without MAVLink, followed a person with a real Mini 4 Pro on 2026-12-30.

## With a DJI Mini 4 Pro

| dji-mini4pro-mavlink2 | this |
|---|---|
| the app on the phone, DJI to MAVLink 2 and back | finds people, their joints, a sign of the hand |
| limits of speed, height and distance; the remote controller always wins | decides where to go, and when to stop. Has a limit of speed of its own |
| **tells**: state and live picture | **asks**: velocities |

Nothing here knows DJI's SDK.

## What it does

- **Keeps to one person.** Not the nearest or the biggest of each picture: when two could be the one, it stops.
- **Turns to them**, and with `--size` keeps the distance.
- **Stops when they hold a hand up high**, for half a second. That is the only sign, because a sign misread must never do more than stop. Not yet tried with a film of a real raised hand; in films of a person walking it never stopped by mistake.

## What it does not do

- **It never takes off and never lands.** A person does, with the remote controller. It steers an aircraft that hovers already.
- **It does not avoid obstacles.** Fly it where there are none.
- It does not search. When the person is gone, it ends.
- It does not limit height or distance. The bridge's app does.

It ends, with the aircraft hovering and the sticks given back, when: a hand is up, the person is gone, somebody touches the remote controller, the aircraft says nothing for a second, the model fails, or the time is up. It never begins again by itself. Without a fresh picture it stands still.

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

(with `uv run` before each). `watch` and `follow` need the bridge running with `--video`, `follow` also with `--commands`. The bridge talks to one program: QGroundControl cannot listen on the same ports at the same time.

## Before it moves a real aircraft

The aircraft's own simulator first (see the bridge's HOWTO). Then an open place without other people, and somebody with the remote controller in their hands who watches the aircraft, not the screen. The laws of the place apply.

MIT. An independent project, not made, approved or supported by DJI.
