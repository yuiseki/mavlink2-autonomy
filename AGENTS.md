# For coding agents, and for people who change the code

What it is: [README.md](README.md).

- **Never steer a real aircraft unless a person has said yes to that one flight**, holds the remote controller and is watching.
- Order of trying: `replay`, the bridge's `MockAircraft` (`tests/test_flight.py`), the aircraft's own simulator, then a person decides.
- The aircraft is reached by MAVLink 2 only. What is missing there is added to dji-mini4pro-mavlink2, not worked around here.
- No take-off, no landing, no taking the sticks back after somebody else had them. A sign of the hand only stops.
- Unknown is not free, not near, not fine: it means standing still.
- Do not commit models, films, or places. Write the test first: `uv run pytest`.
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
