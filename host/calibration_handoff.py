"""Observe the released shafts at a wizard handoff without commanding the servo."""
import struct

import drive_range


def idle_guard(run):
    status = run.arm().read(0xa5, 32)
    if len(status) != 32 or status[:3] != b"SM\1" or status[10] not in (0, 4):
        raise ValueError("An idle calibration motion guard is required for released-shaft verification.")
    return status


def released_shafts(run, label, detail, *, area=None, positioning=None):
    from released_condition import stationary_window

    detail["state"] = "checking"
    lower, upper = run.lo, run.hi
    try:
        before = idle_guard(run)
        if positioning is not None:
            status = positioning.release_receipt
            if (not status or len(status) != 32 or status[:4] != b"SM\1\0"
                    or struct.unpack_from("<IH", status, 4) != (positioning.token, positioning.seq)
                    or status[10:12] != bytes((4, 1))):
                raise ValueError("The preceding positioning lease did not confirm its own STOP.")
            if before[4:12] != status[4:12] or before[24:28] != status[24:28]:
                raise ValueError("The positioning STOP changed before the released-shaft check.")
            detail.update(token=positioning.token, sequence=positioning.seq,
                          stop_tick=int.from_bytes(status[24:28], "little"))
        # These are read-only observations, including a load changed by hand.
        # Positioning and subsequent A/B commands retain their own local limits.
        if area is None:
            run.lo, run.hi = run.native_limits
        noise = drive_range.start_noise_limit(run.metrics)
        rows, points = stationary_window(run, label, detail, noise)
        if positioning is not None:
            # A packet read just after STOP can carry either axis's previous acquisition.
            # Keep an uninterrupted capture, then measure duration only on post-STOP samples.
            stop = detail["stop_tick"]
            for attempt in range(2):
                post = [r for r in rows if all(drive_range.delta(r[k], stop) >= 0 for k in ("motor_tick","output_tick"))]
                if post and all(drive_range.delta(post[-1][k], post[0][k]) >= 2_400_000
                                for k in ("motor_tick","output_tick")):
                    detail["first_post_stop"] = {k: post[0][k] for k in ("motor_tick","output_tick")}
                    break
                if attempt:
                    raise ValueError("Both axes require 400 ms of quiet readings after the positioning STOP.")
                rows, points = stationary_window(run, label+"-post-stop", detail, noise, rows[-1])
        after = idle_guard(run)
        if (before[4:12] != after[4:12] or before[24:28] != after[24:28] or
                drive_range.delta(int.from_bytes(after[12:16],"little"), rows[-1]["tick"]) < 0 or
                drive_range.delta(rows[0]["tick"], int.from_bytes(before[12:16],"little")) < 0):
            raise ValueError("The idle motion guard or device clock changed during the released-shaft check.")
        if positioning is not None:
            if positioning.errors is not None and any(rows[0][key] != value
                    for key, value in positioning.errors.items()):
                raise ValueError("An encoder acquisition error occurred after the positioning STOP.")
        if area is not None and not area[0] <= min(points) <= max(points) <= area[1]:
            raise ValueError(f"The released shaft at {min(points)} to {max(points)} is outside "
                             f"the next starting area {area[0]} to {area[1]}.")
        detail.update(state="verified", observed_counts=[min(points), max(points)])
    except Exception as error:
        detail.update(state="unverified", reason=str(error))
        raise
    finally:
        run.lo, run.hi = lower, upper
