from __future__ import annotations

import argparse
import json
import sys

import cv2

from .detect import load
from .picture import Live, film
from .pilot import Mind, steer
from .vehicle import Vehicle

BONES = (5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12), (11, 13), (13, 15), (12, 14), (14, 16)


def draw(picture, mind: Mind):
    for t in mind.one.seen:
        mine = t is mind.one.thing
        x0, y0, x1, y1 = map(int, t.box)
        cv2.rectangle(picture, (x0, y0), (x1, y1), (0, 200, 255) if mine else (160, 160, 160), 3 if mine else 1)
        if t.joints is not None and mine:
            for a, b in BONES:
                if min(t.joints[a, 2], t.joints[b, 2]) >= 0.5:
                    cv2.line(picture, *(tuple(map(int, t.joints[i, :2])) for i in (a, b)), (0, 255, 255), 2)
    if mind.stop:
        cv2.putText(picture, "STOP", (40, 120), cv2.FONT_HERSHEY_SIMPLEX, 4, (0, 0, 255), 10)
    return picture


def line(mind: Mind, at: float):
    r = lambda v: v and [x if x is None else round(float(x), 4) for x in v]
    return json.dumps({"at": round(at, 3), "sees": len(mind.one.seen), "person": r(mind.sighting), "why": mind.one.why, "velocity": r(mind.velocity(at)), "stop": mind.stop})


def replay(a):
    mind, out = Mind(load(a.model), a.size), None
    for n, (at, picture) in enumerate(film(a.film, a.rate)):
        if n % a.every:
            continue
        mind.see(picture, at)
        print(line(mind, at))
        if a.out:
            if out is None:
                out = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"mp4v"), (a.rate or 30) / a.every, picture.shape[1::-1])
            out.write(draw(picture, mind))
    if out:
        out.release()


def watch(a):
    live, mind, n = Live(a.video_port), Mind(load(a.model), a.size), 0
    try:
        while True:
            if got := live.next(n):
                n, picture, at = got
                mind.see(picture, at)
                print(line(mind, at), flush=True)
            else:
                print("no picture", file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        live.close()


def follow(a):
    detector = load(a.model)
    vehicle, live = Vehicle(a.connect, simulator=a.simulator, lookout=a.lookout), Live(a.video_port)
    try:
        if not (got := live.next(0, 10)):
            sys.exit("Not started: no picture.")
        detector.find(got[1])  # the first time takes longer
        if why := vehicle.not_ready():
            sys.exit(f"Not started: {why}.")
        if vehicle.around is None:
            print("It tells no distances to obstacles. Nothing but you will stop it before one.")
        if input("The aircraft will move by itself. Is the remote controller in somebody's hands, and nobody near? Type follow: ").strip() != "follow":
            sys.exit("Not started.")
        print("Ended:", steer(vehicle, live, Mind(detector, a.size), a.seconds))
        print("It hovers. Land it with the remote controller.")
    finally:
        live.close()
        vehicle.close()


def main():
    p = argparse.ArgumentParser(prog="mavlink2-autonomy", description="Sees people in the live picture and steers after one of them.")
    sub = p.add_subparsers(required=True)
    for name, does, text in (("replay", replay, "a film instead of an aircraft"), ("watch", watch, "the live picture; sends nothing"),
                             ("follow", follow, "steers an aircraft that hovers already")):
        q = sub.add_parser(name, help=text, description=text)
        q.set_defaults(does=does)
        q.add_argument("--model", required=True, help="YOLOX or LibreYOLO26 as ONNX; the sign to stop needs a LibreYOLO26 -pose model")
        q.add_argument("--size", type=float, help="how high the person shall be, in parts of the picture's width: sets the distance. Without it, it only turns")
        if name == "replay":
            q.add_argument("film")
            q.add_argument("--every", type=int, default=3, help="look at every Nth picture (3)")
            q.add_argument("--rate", type=float, help="pictures a second, for a bare .h264")
            q.add_argument("--out", help="write a film with what was seen")
        else:
            q.add_argument("--video-port", type=int, default=5600)
        if name == "follow":
            q.add_argument("--connect", default="udpin:127.0.0.1:14550", help="as pymavlink writes it")
            q.add_argument("--simulator", action="store_true", help="nothing real is at the other end: steers PX4 and ArduPilot too")
            q.add_argument("--lookout", action="store_true", help="moves also where the aircraft's sensors are off, because a person looks out. What they see still stops it")
            q.add_argument("--seconds", type=float, default=30, help="at most (30)")
    a = p.parse_args()
    a.does(a)


if __name__ == "__main__":
    main()
