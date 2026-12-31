"""PX4 and ArduPilot themselves, in their own simulators, in containers. And the person with the remote controller."""
from __future__ import annotations

import math
import pathlib
import socket
import subprocess
import sys
import threading
import time
import uuid

from pymavlink import mavutil
from pymavlink.dialects.v20 import development as m

from mavlink2_autonomy.vehicle import px4

ROOT = pathlib.Path(__file__).resolve().parents[2]
PX4_IMAGE = "px4io/px4-sitl:v1.18.0@sha256:2d6aedd3dd89f238b08afc64bcbbcba9150e579549f342e405a8279a4a175c13"
ARDUPILOT_IMAGE = "mavlink2-autonomy/ardupilot-sitl:4.7.3"
LIMITS = "--rm", "-d", "--memory", "512m", "--cpus", "2"


def docker(*a) -> str:
    r = subprocess.run(["docker", *map(str, a)], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"docker {a[0]}: {r.stderr.strip()}")
    return r.stdout.strip()


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def answering(connect, seconds=30):
    """A connection on which something was heard. Docker takes a connection before the simulator listens, and drops it again."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link = None
        try:
            link = mavutil.mavlink_connection(connect, source_system=254, dialect="development", autoreconnect=False)
            if link.recv_match(type="HEARTBEAT", blocking=True, timeout=3):
                return link
        except OSError:
            pass
        if link:
            link.close()
        time.sleep(0.3)
    raise TimeoutError(f"nothing answers at {connect}")


class Pilot:
    """The person who flies it into the air, holds the sticks in the middle, and takes over. A ground station of its own to the vehicle."""

    def __init__(self, connect):
        self.link = mavutil.mavlink_connection(connect, source_system=255, source_component=m.MAV_COMP_ID_MISSIONPLANNER, dialect="development", retries=60)
        self.mode = self.armed = self.landed = None
        self.north = self.east = self.up = self.yaw = self.speed = math.nan
        self.ahead = self.aside = 0.0  # m gone along the nose and to its right, wherever it pointed at the time
        self.wanted = []  # (forward, right) in m/s as the vehicle itself understood what it was asked for, where it tells
        self.texts, self.acks, self.running, self.sticks = [], {}, True, None
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        self.thread.join(2)
        self.link.close()

    def _run(self):
        beat = 0.0
        while self.running:
            now = time.monotonic()
            if now - beat > 0.1:
                beat = now
                with self.lock:
                    self.link.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE)
                    if self.sticks:
                        self.link.mav.rc_channels_override_send(1, 1, *self.sticks, 0, 0, 0, 0)
            q = self.link.recv_match(blocking=True, timeout=0.05)
            if q is None or q.get_srcSystem() != 1:
                continue
            kind = q.get_type()
            if kind == "HEARTBEAT" and q.get_srcComponent() == 1:
                self.mode, self.armed = q.custom_mode, bool(q.base_mode & m.MAV_MODE_FLAG_SAFETY_ARMED)
            elif kind == "CURRENT_MODE":
                self.mode = q.custom_mode
            elif kind == "LOCAL_POSITION_NED":
                if math.isfinite(self.north + self.yaw):
                    n, e, a = q.x - self.north, q.y - self.east, math.radians(self.yaw)
                    self.ahead, self.aside = self.ahead + n * math.cos(a) + e * math.sin(a), self.aside + e * math.cos(a) - n * math.sin(a)
                self.north, self.east, self.up, self.speed = q.x, q.y, -q.z, math.hypot(q.vx, q.vy)
            elif kind == "POSITION_TARGET_LOCAL_NED" and math.isfinite(self.yaw):
                a = math.radians(self.yaw)
                self.wanted.append((q.vx * math.cos(a) + q.vy * math.sin(a), q.vy * math.cos(a) - q.vx * math.sin(a)))
            elif kind == "ATTITUDE":
                self.yaw = math.degrees(q.yaw)
            elif kind == "EXTENDED_SYS_STATE":
                self.landed = q.landed_state
            elif kind == "COMMAND_ACK":
                self.acks[q.command] = q.result
            elif kind == "STATUSTEXT":
                self.texts.append(q.text)

    def until(self, test, seconds, what, again=lambda: None):
        end = time.monotonic() + seconds
        while not test():
            if time.monotonic() > end:
                raise TimeoutError(f"{what}. mode {self.mode}, armed {self.armed}, up {self.up}, said {self.texts[-8:]}")
            again()
            time.sleep(0.2)

    def send(self, command, *p):
        with self.lock:
            self.link.mav.command_long_send(1, 1, command, 0, *p, *[0] * (7 - len(p)))

    def param(self, name, value):
        with self.lock:
            self.link.mav.param_set_send(1, 1, name.encode(), value, m.MAV_PARAM_TYPE_REAL32)


class ArduPilot:
    name, HOLD, LAND, STEERED = "ArduPilot", 5, 9, 4  # Loiter, Land, Guided
    ALONE = 4  # when the program is silent: still Guided, standing still
    calm, steady = 0.2, True  # m/s when it stands still

    def __init__(self):
        docker("build", "-q", "-t", ARDUPILOT_IMAGE, ROOT / "sitl/ardupilot")
        mine, pilots = free_port(), free_port()
        self.box = docker("run", *LIMITS, "-p", f"127.0.0.1:{mine}:5760", "-p", f"127.0.0.1:{pilots}:5762", ARDUPILOT_IMAGE)
        # It waits for somebody on its first port before it starts at all.
        self.connect = f"tcp:127.0.0.1:{mine}"
        first = answering(self.connect)
        answering(f"tcp:127.0.0.1:{pilots}").close()
        self.pilot = Pilot(f"tcp:127.0.0.1:{pilots}")
        first.close()

    def mode(self, mode):
        self.pilot.send(m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)

    def fly(self):
        p = self.pilot
        p.until(lambda: p.mode is not None, 30, "no heartbeat")
        for message, hz in (m.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (m.MAVLINK_MSG_ID_ATTITUDE, 20), (m.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5):
            p.send(m.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1e6 / hz)
        p.sticks = 1500, 1500, 1000, 1500

        def start():  # the first word of the remote controller sets the mode of its switch, so Guided may be lost once
            if p.mode != 4:
                self.mode(4)
            elif not p.armed:
                p.send(m.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            else:
                p.send(m.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 10)
            time.sleep(0.6)

        p.until(lambda: p.up > 1, 120, "no take-off", start)
        p.until(lambda: p.up > 9, 30, "not up")
        self.hold()

    def hold(self):
        """As a person does: throttle in the middle, then the switch."""
        p = self.pilot
        p.sticks = 1500, 1500, 1500, 1500
        time.sleep(0.3)
        p.until(lambda: p.mode == self.HOLD and p.speed < self.calm, 20, "no hold", lambda: p.mode != self.HOLD and self.mode(self.HOLD))

    def land(self):
        self.mode(self.LAND)

    def close(self):
        self.pilot.close()
        docker("stop", "-t", 0, self.box)


class PX4:
    name, HOLD, LAND, STEERED = "PX4", px4(4, 3), px4(4, 6), px4(6)
    ALONE = px4(4, 5)  # Return
    # Its small simulator believes in a heading up to 25 degrees and a speed up to 0.4 m/s wrong, by its own truth (HIL_STATE_QUATERNION on
    # port 19410), without wind, in PX4's own Hold too, and in two versions before. Told to go at 0 m/s it really went 4 m in 11 s. 2026-12-31.
    # So where it gets to says little about us. What it understood does: that was right to 0.1 m/s.
    calm, steady = 0.5, False

    def __init__(self):
        # Its ports are fixed: 14550 for the person, 14540 for a program. On a Mac or Windows the container has to be told where we are.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.bind(("0.0.0.0", 18570))
            except OSError:
                raise RuntimeError("another PX4 simulator is running: their ports are the same, and two would be taken for one") from None
        network = ("--network", "host") if sys.platform == "linux" else ("--add-host", "host.docker.internal:host-gateway")
        self.box = docker("run", *LIMITS, "--name", f"px4-{uuid.uuid4().hex[:8]}", *network, PX4_IMAGE, "-d")
        any_ = "127.0.0.1" if sys.platform == "linux" else "0.0.0.0"
        self.connect = f"udpin:{any_}:14540"
        self.pilot = Pilot(f"udpin:{any_}:14550")
        self.pilot.until(lambda: self.pilot.mode is not None, 30, "no heartbeat")

    def mode(self, mode):
        self.pilot.send(m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode >> 16 & 0xFF, mode >> 24)

    def fly(self):
        p = self.pilot
        p.until(lambda: p.mode is not None, 30, "no heartbeat")
        p.param("MIS_TAKEOFF_ALT", 10)  # it would stay at 2.5 m, where its wandering brings it near the ground
        p.until(lambda: p.armed, 60, "not armed", lambda: (p.send(m.MAV_CMD_NAV_TAKEOFF, math.nan, 0, 0, math.nan, math.nan, math.nan, math.nan), time.sleep(0.5),
                                                              p.send(m.MAV_CMD_COMPONENT_ARM_DISARM, 1), time.sleep(0.5)))
        p.until(lambda: p.up > 7 and p.mode == self.HOLD, 40, "not up")
        self.hold()

    def hold(self):
        p = self.pilot
        p.until(lambda: p.mode == self.HOLD and p.speed < self.calm, 20, "no hold", lambda: p.mode != self.HOLD and self.mode(self.HOLD))

    def land(self):
        self.mode(self.LAND)

    def close(self):
        self.pilot.close()
        docker("stop", "-t", 0, self.box)
