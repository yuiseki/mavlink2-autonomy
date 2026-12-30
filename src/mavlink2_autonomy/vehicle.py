"""The aircraft over MAVLink 2: what it says, and velocities to it. It must be in the air already: nothing here takes off or lands.

How a program gets to steer is not the same everywhere, so only a vehicle that was tried is steered: the one of dji-mini4pro-mavlink2.
"""
from __future__ import annotations

import math
import threading
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import development as m  # common.xml, and CURRENT_MODE, which pymavlink 2.4.50 has only there

VELOCITY_ONLY = (m.POSITION_TARGET_TYPEMASK_X_IGNORE | m.POSITION_TARGET_TYPEMASK_Y_IGNORE | m.POSITION_TARGET_TYPEMASK_Z_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_AX_IGNORE | m.POSITION_TARGET_TYPEMASK_AY_IGNORE | m.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_YAW_IGNORE)
HOVERS, STEERED = 106, 117  # custom_mode of the bridge: "P-GPS" and "App control"
OLD_S = 1.0  # telemetry older than this is no telemetry
MAX_SPEED, MAX_TURN = 1.0, 30.0  # m/s and degrees/s, whatever a policy asks for. The phone has limits of its own


class Ended(Exception):
    """Steering is over, and why. It is never taken up again by itself."""


class Vehicle:
    def __init__(self, connect="udpin:127.0.0.1:14550", wait_s=10.0):
        self.link = mavutil.mavlink_connection(connect, source_system=245, source_component=m.MAV_COMP_ID_ONBOARD_COMPUTER, dialect="development")
        self.lock = threading.Lock()  # one writer at a time
        self.system = self.component = self.autopilot = None
        self.mode = self.landed = self.height = self.battery = None
        self.at = {}  # message -> when it came
        self.acks, self.texts, self.running = {}, [], True
        self.steering = False
        self.first = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        if not self.first.wait(wait_s):
            self.close()
            raise TimeoutError(f"no vehicle at {connect}")
        for message, hz in (m.MAVLINK_MSG_ID_CURRENT_MODE, 10), (m.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5):
            self._send(m.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1e6 / hz)

    def close(self):
        self.running = False
        self.thread.join(2)
        self.link.close()

    # What it says

    def _read(self):
        beat = 0.0
        while self.running:
            now = time.monotonic()
            if now - beat > 1 and self.system:
                beat = now
                with self.lock:
                    self.link.mav.heartbeat_send(m.MAV_TYPE_ONBOARD_CONTROLLER, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE)
            q = self.link.recv_match(blocking=True, timeout=0.2)
            if q is None or q.get_type() == "BAD_DATA":
                continue
            kind = q.get_type()
            if self.system is None:
                if kind != "HEARTBEAT" or q.get_srcComponent() != m.MAV_COMP_ID_AUTOPILOT1:
                    continue
                self.system, self.component, self.autopilot = q.get_srcSystem(), q.get_srcComponent(), q.autopilot
                self.link.target_system, self.link.target_component = self.system, self.component
            if q.get_srcSystem() != self.system:
                continue
            if kind in ("HEARTBEAT", "CURRENT_MODE") and q.get_srcComponent() == self.component:
                self.mode = q.custom_mode
            elif kind == "EXTENDED_SYS_STATE":
                self.landed = q.landed_state
            elif kind == "GLOBAL_POSITION_INT":
                self.height = q.relative_alt / 1000
            elif kind == "BATTERY_STATUS":
                self.battery = None if q.battery_remaining < 0 else q.battery_remaining
            elif kind == "COMMAND_ACK":
                self.acks[q.command] = q.result
            elif kind == "STATUSTEXT":
                self.texts.append(q.text)
            self.at[kind] = time.monotonic()
            if kind == "HEARTBEAT":
                self.first.set()

    @property
    def age(self) -> float:
        """Seconds since its state was last told."""
        return time.monotonic() - self.at.get("EXTENDED_SYS_STATE", -math.inf)

    @property
    def last_words(self) -> str:
        return self.texts[-1] if self.texts else "it gave no reason"

    # What is asked of it

    def _send(self, command, *p):
        with self.lock:
            self.link.mav.command_long_send(self.system, self.component, command, 0, *p, *[0] * (7 - len(p)))

    def command(self, command, *p, timeout_s=5.0) -> int | None:
        """The result, or None when no answer came."""
        self.acks.pop(command, None)
        self._send(command, *p)
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if self.acks.get(command) not in (None, m.MAV_RESULT_IN_PROGRESS):
                return self.acks[command]
            time.sleep(0.02)
        return None

    def velocity(self, forward, right, up, turn):
        """m/s and degrees/s, seen from the aircraft. Without a new one for 0.4 s it hovers."""
        if not all(map(math.isfinite, (forward, right, up, turn))):
            forward = right = up = turn = 0.0
        speed = math.sqrt(forward ** 2 + right ** 2 + up ** 2)
        k = min(1.0, MAX_SPEED / speed) if speed else 1.0
        turn = max(-MAX_TURN, min(MAX_TURN, turn))
        with self.lock:
            self.link.mav.set_position_target_local_ned_send(0, self.system, self.component, m.MAV_FRAME_BODY_NED, VELOCITY_ONLY,
                                                             0, 0, 0, forward * k, right * k, -up * k, 0, 0, 0, 0, math.radians(turn))

    def not_ready(self) -> str | None:
        """Why it may not be steered now."""
        if self.autopilot != m.MAV_AUTOPILOT_GENERIC:
            return "steering was never tried with this autopilot"
        if self.age > OLD_S:
            return "its state is not known"
        if self.landed != m.MAV_LANDED_STATE_IN_AIR:
            return "it is not in the air. Take off with the remote controller first"
        if self.mode != HOVERS:
            return "it is not hovering by itself (remote controller in N, nothing else under way)"
        return None

    def take(self, timeout_s=4.0):
        """Gets to steer, and stands still. Raises Ended when it does not."""
        if why := self.not_ready():
            raise Ended(why)
        if self.command(m.MAV_CMD_NAV_GUIDED_ENABLE, 1) != m.MAV_RESULT_ACCEPTED:
            raise Ended(f"no control: {self.last_words}")
        self.steering = True
        end = time.monotonic() + timeout_s
        while self.mode != STEERED:
            if time.monotonic() > end:
                self.give_back()
                raise Ended(f"no control: {self.last_words}")
            self.velocity(0, 0, 0, 0)
            time.sleep(0.1)

    def check(self):
        """While steering, before every velocity. Raises Ended when somebody else has it now, or nothing is known."""
        if self.age > OLD_S:
            raise Ended("its state is not known any more")
        if self.landed != m.MAV_LANDED_STATE_IN_AIR:
            raise Ended("it is not in the air any more")
        if self.mode != STEERED:
            raise Ended("the remote controller or the aircraft took over")

    def give_back(self):
        """Stops, and leaves it hovering to the person with the remote controller."""
        if self.steering:
            self.steering = False
            self.velocity(0, 0, 0, 0)
            return self.command(m.MAV_CMD_NAV_GUIDED_ENABLE, 0) == m.MAV_RESULT_ACCEPTED
        return True
