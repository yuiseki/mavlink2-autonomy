# For coding agents, and for people who change the code

What it is: [README.md](README.md).

- **Never steer a real aircraft unless a person has said yes to that one flight**, holds the remote controller and is watching.
- Order of trying: `replay`, the bridge's `MockAircraft` (`tests/test_flight.py`), PX4 and ArduPilot (`tests/sitl/`, `pytest -m sitl`), the aircraft's own simulator, then a person decides.
- `real=True` in `KINDS` is for a person to set, after real flights. Never use `--simulator` with anything real.
- A new kind of vehicle comes with its simulator in `tests/sitl/simulators.py`, and passes the same tests as the others.
- A tolerance in a test is measured, with its date, not widened until it passes.
- The aircraft is reached by MAVLink 2 only. What is missing there is added to dji-mini4pro-mavlink2, not worked around here.
- No take-off, no landing, no taking the sticks back after somebody else had them. A sign only stops.
- Unknown is not free, not near, not fine: it means standing still.
- Do not commit models, films, or places. Write the test first: `uv run pytest -n 4`. The numbers of `docs/SIMULATION_PLAN.ja.md` are the names of its tests.
- Do not call anything tested that was not, and say with what it was.

| file | knows |
|---|---|
| `detect.py` | models: a picture in, things with boxes and joints out |
| `one.py` | which of them is the one |
| `gesture.py` | the sign to stop |
| `follow.py` | from where the person is to a velocity |
| `vehicle.py` | MAVLink: the state, the seat, the limits |
| `picture.py` | the live picture, and films |
| `pilot.py` | all of it together, and every way it ends |
