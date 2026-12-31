"""The aircraft over MAVLink 2: what it says, and velocities to it. It must be in the air already: nothing here takes off or lands.

The velocities are the same for all. How a program gets to steer, and gives it back, is not: that is in KINDS, and whoever is not
there is not steered. Those tried in a simulator only are steered in a simulator only.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass

from pymavlink import mavutil
from pymavlink.dialects.v20 import development as m  # common.xml, and CURRENT_MODE, which pymavlink 2.4.50 has only there

VELOCITY_ONLY = (m.POSITION_TARGET_TYPEMASK_X_IGNORE | m.POSITION_TARGET_TYPEMASK_Y_IGNORE | m.POSITION_TARGET_TYPEMASK_Z_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_AX_IGNORE | m.POSITION_TARGET_TYPEMASK_AY_IGNORE | m.POSITION_TARGET_TYPEMASK_AZ_IGNORE
                 | m.POSITION_TARGET_TYPEMASK_YAW_IGNORE)
OLD_S, MODE_OLD_S = 1.0, 1.7  # what is older than this is not known
MAX_SPEED, MAX_TURN = 1.0, 30.0  # m/s and degrees/s, whatever a policy asks for. The phone has limits of its own
STOP_M = 2.0  # comes to rest no nearer than this to anything in its way
# From something being there to the aircraft beginning to brake: AROUND_OLD_S, 0.45 s for DJI, the phone, the bridge and this program (a guess),
# and 0.25 s that a real Mini 4 Pro took on 2026-12-30. It then braked with 1 m/s^2 or more: from 0.4 to 0.5 m/s it went 0.16 to 0.24 m farther.
AROUND_OLD_S, REACT_S, BRAKE = 0.5, 1.2, 1.0
CORRIDOR, BESIDE_M = 45.0, 1.0  # in its way: within so many degrees of where it goes, 15 of them for MAX_TURN in AROUND_OLD_S; or so near beside it
SPEED_ERR = 0.1  # m/s faster than it was asked to go: the most of 87 moments of 2026-12-30, at up to 0.5 m/s in hardly any wind
DISTANCE_ERR_M = 0.2  # a guess
NEAR_M = STOP_M + DISTANCE_ERR_M + (MAX_SPEED + SPEED_ERR) * REACT_S + (MAX_SPEED + SPEED_ERR) ** 2 / (2 * BRAKE)  # from here on it goes slower
STUCK_M, STRAIGHT = 0.5, 15.0  # after so much way the distance to something within so many degrees of straight ahead must have changed
AGAIN_M = 0.3  # so much farther away it has to be before it moves again after a stop


COPTERS = {m.MAV_TYPE_QUADROTOR, m.MAV_TYPE_TRICOPTER, m.MAV_TYPE_HEXAROTOR, m.MAV_TYPE_OCTOROTOR, m.MAV_TYPE_DODECAROTOR, m.MAV_TYPE_DECAROTOR}


@dataclass(frozen=True)
class Kind:
    name: str
    hovers: frozenset  # modes, as custom_mode, in which it stands still by itself with the sticks let go
    steered: int  # the mode in which it takes velocities
    real: bool = False  # may a real one be steered
    lead_s: float = 0.0  # it wants velocities for this long before it lets a program in


def px4(main, sub=0):
    return main << 16 | sub << 24


# There is no way to tell by MAVLink that the bridge is behind a "generic" autopilot, but no other has these mode numbers.
BRIDGE = Kind("dji-mini4pro-mavlink2", frozenset({106}), 117, real=True)  # "P-GPS", "App control"
KINDS = {
    m.MAV_AUTOPILOT_GENERIC: BRIDGE,
    m.MAV_AUTOPILOT_PX4: Kind("PX4", frozenset({px4(3), px4(4, 3)}), px4(6), lead_s=1.0),  # Position, Hold; Offboard
    m.MAV_AUTOPILOT_ARDUPILOTMEGA: Kind("ArduPilot", frozenset({5, 16, 17}), 4),  # Loiter, PosHold, Brake; Guided
}


def able_to_stop(d: float, coming: float = 0.0) -> float:
    """m/s at most, with something `d` metres away and `coming` metres still to go from what was asked for already. No limit from
    where it is none for MAX_SPEED."""
    if d >= NEAR_M:
        return math.inf
    left = max(0.0, d - DISTANCE_ERR_M - STOP_M)
    steady = BRAKE * (math.sqrt(REACT_S ** 2 + 2 * left / BRAKE) - REACT_S)
    return max(0.0, min(steady, math.sqrt(2 * BRAKE * max(0.0, left - coming))) - SPEED_ERR)


class Ended(Exception):
    """Steering is over, and why. It is never taken up again by itself."""


class Vehicle:
    def __init__(self, connect="udpin:127.0.0.1:14550", wait_s=10.0, simulator=False, lookout=False):
        """simulator: the caller knows that nothing real is at the other end. lookout: where the vehicle's sensors see nothing
        because they are off, a person looks instead. What they do see stops it all the same."""
        self.lookout = lookout
        self.reset()
        self.link = mavutil.mavlink_connection(connect, source_system=245, source_component=m.MAV_COMP_ID_ONBOARD_COMPUTER, dialect="development")
        self.lock = threading.Lock()  # one writer at a time
        self.simulator, self.system, self.component, self.autopilot, self.type = simulator, None, None, None, None
        self.mode = self.landed = self.height = self.battery = None
        self.at, self.modes = {}, 0  # message -> when it came; how often the mode was told since it was asked for
        self.acks, self.texts, self.running = {}, [], True
        self.steering, self.before = False, None
        self.first = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        if not self.first.wait(wait_s):
            self.close()
            raise TimeoutError(f"no vehicle at {connect}")
        self.kind = KINDS.get(self.autopilot) if self.type in COPTERS else None
        for n in range(10):  # a request can get lost
            if n and not self.silent and (self.modes >= 3 or n > 2):
                break
            self.modes = 0
            # Not every one has CURRENT_MODE, and not every one lets its heartbeat be changed.
            for message, hz in (m.MAVLINK_MSG_ID_CURRENT_MODE, 10), (m.MAVLINK_MSG_ID_HEARTBEAT, 10), (m.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5):
                self._send(m.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1e6 / hz)
            time.sleep(0.5)

    def reset(self):
        """Nothing known of what is around, nothing asked for yet."""
        self.around, self.blocked = None, None
        self.orders = deque()  # (when, m/s along the ground) of what was asked for lately
        self.way, self.changed = 0.0, (0.0,) * 72  # m asked for in all, and how much it was when each distance was last a new one
        self.stood = None  # how near it was when it had to stop
        self.last = (math.inf,) * 72  # m, by direction: what was there when that was last known
        self.tilt = None  # of the camera, degrees above the horizon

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
                self.type, self.autopilot, self.component, self.system = q.type, q.autopilot, q.get_srcComponent(), q.get_srcSystem()
                self.link.target_system, self.link.target_component = self.system, self.component
            if q.get_srcSystem() != self.system:
                continue
            if kind in ("HEARTBEAT", "CURRENT_MODE") and q.get_srcComponent() == self.component:
                self.mode = q.custom_mode
                self.at["mode"], self.modes = time.monotonic(), self.modes + 1
            elif kind == "EXTENDED_SYS_STATE":
                self.landed = q.landed_state
            elif kind == "OBSTACLE_DISTANCE":
                self.see_around(q)
            elif kind == "GIMBAL_DEVICE_ATTITUDE_STATUS":
                w, x, y, z = q.q
                self.tilt = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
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
    def silent(self) -> str | None:
        """What was not told lately, or None. PX4 tells its mode only twice a second, so one that got lost is forgiven."""
        now = time.monotonic()
        late = [f"{k} {now - self.at[k]:.1f} s ago" if k in self.at else f"no {k}" for k, limit in (("mode", MODE_OLD_S), ("EXTENDED_SYS_STATE", OLD_S))
                if now - self.at.get(k, -math.inf) > limit]
        return ", ".join(late) or None

    @property
    def camera_tilt(self) -> float | None:
        """Degrees above the horizon, None when it is not known. PX4 and ArduPilot have no camera in the simulators here: level."""
        if self.kind is BRIDGE:
            return self.tilt if time.monotonic() - self.at.get("GIMBAL_DEVICE_ATTITUDE_STATUS", -math.inf) <= OLD_S else None
        return 0.0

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

    def see_around(self, q):
        """Not knowing, or not seeing as far, does not take away what was there. Only seeing that it is gone does."""
        old = [None] * 72 if self.around is None else self.around.distances
        self.changed = tuple(was if a == b else self.way for a, b, was in zip(q.distances, old, self.changed))
        reach = q.max_distance / 100
        self.last = tuple(d / 100 if d <= q.max_distance else was if d == 0xFFFF or was > reach else math.inf for d, was in zip(q.distances, self.last))
        self.around = q

    def coming(self) -> float:
        """How far it still goes at most because of what it was asked for in the last REACT_S."""
        now, far, until = time.monotonic(), 0.0, time.monotonic()
        for at, speed in reversed(self.orders):
            far += speed * max(0.0, until - max(at, now - REACT_S))
            until = at
        return far + SPEED_ERR * REACT_S

    def room(self, forward, right) -> tuple[float, str | None]:
        """How fast it may go that way, and why not faster. A vehicle that never told a distance has no such sensors, as far as we know.

        In the way is what is nearly ahead, and what it would brush against. The speed is the greatest at which it still comes to rest
        STOP_M before it, with both errors against it: d - DISTANCE_ERR_M - STOP_M = v REACT_S + v^2 / (2 BRAKE) for v + SPEED_ERR
        (stop_safe_iff and kick_limit_iff in LeanControlTheory). While it slows down, what it was told REACT_S ago was more than v, so
        that is taken as it was. Whoever knows less never goes faster.
        """
        q = self.around
        if q is None or not (forward or right):
            return math.inf, None
        there, step, reach = math.degrees(math.atan2(right, forward)), q.increment_f or q.increment, q.max_distance / 100
        fresh = time.monotonic() - self.at["OBSTACLE_DISTANCE"] <= AROUND_OLD_S
        near, stuck, blind = math.inf, False, not (fresh and step and q.frame == m.MAV_FRAME_BODY_FRD)
        if not blind:
            ahead = 0
            for i, d in enumerate(q.distances):
                off = max(0.0, abs((q.angle_offset + i * step - there + 180) % 360 - 180) - abs(step) / 2)
                if off <= CORRIDOR:
                    ahead += 1
                    blind |= d == 0xFFFF
                if d <= q.max_distance and (off <= CORRIDOR or off < 90 and d / 100 * math.sin(math.radians(off)) <= BESIDE_M):
                    near = min(near, d / 100)
                    stuck |= (off <= STRAIGHT and d / 100 < NEAR_M) and self.way - self.changed[i] > STUCK_M
            stuck |= near < math.inf and self.way - max(self.changed) > STUCK_M
            blind |= ahead * abs(step) < 2 * CORRIDOR
        coming = self.coming()
        if (limit := able_to_stop(near, coming)) == 0 or self.stood is not None and near < self.stood + AGAIN_M:
            self.stood = near if self.stood is None else self.stood
            return 0.0, f"something is {near:.1f} m away"
        if not blind:
            self.stood = None
        if stuck:
            return 0.0, "the distances stay the same though it moves"
        if blind or reach < NEAR_M:
            # Which way it was then says little about now, so any direction counts.
            if (was := min(self.last)) < NEAR_M:
                return 0.0, f"something was {was:.1f} m away, and nobody saw it go"
            if blind and not self.lookout:
                return 0.0, "its sensors do not see that way"
            if not self.lookout and able_to_stop(reach, coming) < limit:
                return able_to_stop(reach, coming), f"its sensors see no farther than {reach:.1f} m"
        return limit, None if near == math.inf else f"something is {near:.1f} m away"

    def velocity(self, forward, right, up, turn):
        """m/s and degrees/s, seen from the aircraft. Send them often: when they stop, each kind does something else.

        Slower towards something near. Up close, or where nobody can tell, it only turns, and `blocked` says why."""
        if not all(map(math.isfinite, (forward, right, up, turn))):
            forward = right = up = turn = 0.0
        speed = math.sqrt(forward ** 2 + right ** 2 + up ** 2)
        k = min(1.0, MAX_SPEED / speed) if speed else 1.0
        turn = max(-MAX_TURN, min(MAX_TURN, turn))
        level = math.hypot(forward, right) * k
        limit, why = self.room(forward, right)
        self.blocked = why if limit == 0 else None
        slower = min(1.0, limit / level) if level else 1.0
        now = time.monotonic()
        self.way += self.orders[-1][1] * min(now - self.orders[-1][0], 0.4) if self.orders else 0.0
        self.orders.append((now, level * slower))
        while len(self.orders) > 1 and self.orders[1][0] < now - REACT_S:
            self.orders.popleft()
        with self.lock:
            self.link.mav.set_position_target_local_ned_send(0, self.system, self.component, m.MAV_FRAME_BODY_NED, VELOCITY_ONLY,
                                                             0, 0, 0, forward * k * slower, right * k * slower, -up * k, 0, 0, 0, 0, math.radians(turn))

    def not_ready(self) -> str | None:
        """Why it may not be steered now."""
        if self.kind is None:
            return "steering was never tried with this kind of vehicle"
        if not (self.kind.real or self.simulator):
            return f"steering {self.kind.name} was tried in its simulator only"
        if self.silent:
            return f"its state is not known: {self.silent}"
        if self.landed != m.MAV_LANDED_STATE_IN_AIR:
            return "it is not in the air. Take off with the remote controller first"
        if self.mode not in self.kind.hovers:
            return "it is not in a mode in which it hovers by itself"
        return None

    def _ask(self, steer: bool):
        if self.kind is BRIDGE:
            return m.MAV_CMD_NAV_GUIDED_ENABLE, steer
        mode = self.kind.steered if steer else self.before
        return (m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                *((mode >> 16 & 0xFF, mode >> 24) if self.autopilot == m.MAV_AUTOPILOT_PX4 else (mode,)))

    def take(self, timeout_s=5.0):
        """Gets to steer, and stands still. Raises Ended when it does not."""
        if why := self.not_ready():
            raise Ended(why)
        began, asked, ask = time.monotonic(), False, self._ask(True)
        self.before = self.mode
        self.acks.pop(ask[0], None)
        while self.mode != self.kind.steered:
            now, answer = time.monotonic(), self.acks.get(ask[0])
            if now - began > timeout_s or answer not in (None, m.MAV_RESULT_ACCEPTED, m.MAV_RESULT_IN_PROGRESS):
                back = self.give_back()
                raise Ended(f"no control: {self.last_words}" + ("" if back else ". NOT given back for certain. Use the remote controller"))
            if self.mode not in self.kind.hovers or self.landed != m.MAV_LANDED_STATE_IN_AIR:
                self.steering = False  # not ours to give back
                raise Ended("the pilot or the aircraft did something else")
            if not asked and now - began >= self.kind.lead_s:
                asked = self.steering = True
                self._send(*ask)
            if self.kind.lead_s or answer == m.MAV_RESULT_ACCEPTED:
                self.velocity(0, 0, 0, 0)
            time.sleep(0.1)

    def check(self):
        """While steering, before every velocity. Raises Ended when somebody else has it now, or nothing is known."""
        if silent := self.silent:
            raise Ended(f"its state is not known any more: {silent}")
        if self.landed != m.MAV_LANDED_STATE_IN_AIR:
            raise Ended("it is not in the air any more")
        if self.mode != self.kind.steered:
            raise Ended("the remote controller or the aircraft took over")

    def give_back(self) -> bool:
        """Stops, and leaves it hovering to the person with the remote controller. False when that is not certain."""
        if not self.steering:
            return True
        self.steering = False
        if self.kind is BRIDGE:
            self.velocity(0, 0, 0, 0)
            return self.command(*self._ask(False)) == m.MAV_RESULT_ACCEPTED
        # Whoever changed the mode wants the new one: putting the old one back would take it from them, a landing too. What was
        # told last can be older than their hand on the switch, so it stands still until it has been told anew.
        asked, end = time.monotonic(), time.monotonic() + MODE_OLD_S
        while self.at.get("mode", -math.inf) <= asked:
            if self.landed != m.MAV_LANDED_STATE_IN_AIR:
                return True
            if time.monotonic() > end:
                return False
            self.velocity(0, 0, 0, 0)
            time.sleep(0.05)
        if self.mode != self.kind.steered or self.landed != m.MAV_LANDED_STATE_IN_AIR:
            return True
        self._send(*self._ask(False))
        end = time.monotonic() + MODE_OLD_S
        while self.mode == self.kind.steered:
            if time.monotonic() > end:
                return False
            self.velocity(0, 0, 0, 0)  # until the other mode has it
            time.sleep(0.05)
        return True
