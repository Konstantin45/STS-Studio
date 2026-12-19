# Mirror motion

Studio 0.1.95 keeps a common signed working angle for mirrored mountings.
Aim each servo **separately** using ordinary control, then use **Set reference = 0**
for that servo. Select both IDs and enable **Mirror motion**. Their independently
saved measured positions become their centers. A servo may already have moved
away from its zero: opening Mirror does not recapture or move it.

Under **Centers and directions**, choose **+ Offset** or **− Offset** so a positive
offset moves both beams upward. The editable centers are native output angles,
independent of the ordinary display scale. Without a saved reference, a center
initially uses the measured position. Editing centers, directions, units or mode
sends no motion. The offset starts at zero, never at the old absolute draft.
References remain saved by Set reference; manual center and direction overrides
last for this page session and clear on disconnection.

**Draft** is editable. **Target** keeps the requested angle while the goal register matches.
**Sent** uses the goal register relative to the saved command. **Actual** uses the measured
position relative to the captured output. **Error** is the native tracking error signed in
the working direction, including the holding error at capture. Opposite encoder directions therefore have
the same working signs. Feedback is signed around zero, not shown as 355° when
it means −5°. Stale feedback shows a dash. Small signed errors are retained;
no error is forced to zero just because it is within a tolerance. These working
readouts do not rewrite raw samples or ordinary chart references.

**Enable** holds the current positions. **Move**, or Enter in the offset field,
sends the targets in one addressed STS SYNC_WRITE. **Return to zero** commands
the centers. With **Shortest** checked (the default), 360° is equivalent to 0°.
For native centers away from native zero, factory and source servos support
0 → +5 → −5 → 0: requested travel is 5°, 10°, then 5°, subject to native encoder
quantization. A prior ordinary Set reference = 0 does not block negative offsets.

## Native routing limits

- Source firmware 0.5.27 automatically chooses the short arc in native position
  mode with the full 0–4095 range. It also supports crossing native zero.
  The native group packet cannot force a long scale route in that mode.
- The factory servo's ordinary group packet has no verified circular-routing
  selector. It supports short local moves whenever the numeric native route is
  also the short arc. If a requested short move crosses native zero, Studio
  reports this capability limit before sending either servo's target. It never
  silently sends a nearly full-turn scale move as “Shortest”. Unchecking Shortest
  requests the native scale path where available; this can be long.
- Configured native position limits remain in force. A short arc crossing an
  excluded part of the range is unavailable. No settings, modes, physical limits,
  calibration data or firmware are changed to make a route available.

Source routing is implemented in
[`board_native_apply`](../research/servoproject_runtime/board_control.c), and the
existing single-servo UI distinguishes source Shortest from factory Scale.
The common command checks fresh native positions and targets before its single
broadcast; existing speed, identity, mode, health, ownership, readback and Stop
behavior remain. One broadcast does not guarantee identical physical start times
or equal tracking error.

The UI requires capability version 3 and uses `group_mirror_move_v3`. An older
backend cannot reinterpret native centers as display-relative centers; the UI
refuses and never falls back to another movement command.

## Running and offline verification

Restart the Studio backend with `python host/studio.py` and refresh its page to
use the new source. This implementation did **not** restart running Studio, open
a serial port, move hardware, or change firmware. No joint zeroing step is needed.

Tests: `python -m unittest test_multi_servo test_angle_reference` from `host`, and
`node --test host/tests/overview_controls.test.cjs` from the repository root.
They cover separate zeroing with one servo already displaced, signed feedback
and errors, 0/±5/360° targets, mixed native routes, limits, one broadcast,
readback failure/Stop, ownership, and old-backend refusal.

`node host/tests/overview_mirror_browser.cjs PATH_TO_PLAYWRIGHT_CORE` exercises
the actual DOM with two separate mocked Set reference operations. It intercepts
all requests and never connects to Studio. Desktop/mobile screenshots and mock
requests are saved under `build/group-mirror-preview`.
