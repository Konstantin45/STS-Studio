"""Progress and outcomes for the unloaded STS3215 commissioning sequence."""
import time


# Approximate wall times from the 1 Mbps bench, including the optional map comparison.
STEPS = (
    ("preflight", "Verify servo and travel limits", 2),
    ("encoders", "Check both shaft encoders", 7),
    ("output_filter", "Compare output sensor hysteresis", 24),
    ("drive", "Identify motor and calculate controller gains", 145),
    ("rotor", "Build corrections and compare profiles", 82),
    ("returns", "Check bidirectional returns", 20),
    ("verify", "Verify stored profile", 2),
)


def validate_request(args, uid):
    if args.get("ready") is not True:
        raise ValueError("Confirm the unloaded, freely moving shaft before starting")
    if args.get("uid") != uid or not uid:
        raise ValueError("The prepared servo identity changed. Open calibration again")
    if set(args) - {"guided", "id", "uid", "ready", "request_id", "max_minutes", "full_turn_output"}:
        raise ValueError("Guided calibration selects its own fixture, stages and travel")
    if type(args.get("full_turn_output", False)) is not bool:
        raise ValueError("Full-turn output calibration requires an explicit checkbox selection")
    if "max_minutes" in args:
        value = args["max_minutes"]
        if type(value) is not int or not 1 <= value <= 60:
            raise ValueError("Choose a time limit of 1–60 whole minutes or leave it open")


def working_arc(position, minimum, maximum):
    minimum, maximum = max(0, minimum), min(4095, maximum)
    radius = min(32, (maximum - minimum) // 2)
    if radius < 12 or not minimum <= position <= maximum:
        raise ValueError("The configured single-turn range has insufficient space for guided calibration")
    center = max(minimum + radius, min(maximum - radius, position))
    return center, radius


class Guide:
    def __init__(self, max_minutes, full_turn_output=False):
        self.started = time.monotonic()
        self.max_minutes = max_minutes
        self.deadline = self.started + max_minutes * 60 if max_minutes else None
        self.steps = {key: dict(id=key, label=label, state="pending", detail="") for key, label, _ in STEPS}
        self.index = 0
        self.fraction = 0.0
        self.stage_start = self.started
        self.ended = None
        self.output_map_seconds = 360 if full_turn_output else 0
        self.durations = [seconds + (self.output_map_seconds if key == "rotor" else 0)
                          for key, _, seconds in STEPS]

    def begin(self, key):
        self.index = next(i for i, step in enumerate(STEPS) if step[0] == key)
        self.stage_start = time.monotonic()
        self.fraction = 0.0
        self.steps[key]["state"] = "running"

    def update(self, phase, step, total):
        fraction = step / total
        rotor_seconds = 82 + self.output_map_seconds
        if phase == "rotor":
            fraction *= 59 / rotor_seconds
        elif phase == "output_map":
            fraction = (59 + self.output_map_seconds * fraction) / rotor_seconds
        elif phase == "compare":
            fraction = (59 + self.output_map_seconds + 23 * fraction) / rotor_seconds
        self.fraction = min(0.99, max(self.fraction, fraction))

    def end_step(self, key, metrics):
        state = "completed"
        if key == "preflight":
            detail = "Servo identity, travel limits and torque release verified."
        elif key == "encoders":
            detail = metrics["encoder_health"]["reason"]
            if metrics["encoder_health"]["state"] in ("warning","inconclusive"):
                state = metrics["encoder_health"]["state"]
        elif key == "output_filter":
            result = metrics["as5600"]
            detail = result["reason"]
            if result["state"] in ("skipped","retained","inconclusive"):
                state = result["state"]
        elif key == "drive":
            fit = metrics["motor_model"]
            if fit["status"] == "rejected":
                state, detail = "rejected", fit["reason"]
            else:
                detail = f"Model beat the baseline at {fit['improved']} of {fit['levels']} PWM levels."
        elif key == "rotor":
            detail = metrics.get("profile_decision", "Candidate passed the matched return comparison.")
            if "profile_decision" in metrics:
                state = "retained"
        elif key == "returns":
            detail = f"Worst settled encoder gap: {metrics['returns']['worst_gap_deg']:.4f}°."
        else:
            saved = metrics["device_readback"]
            detail = f"Generation {saved['generation']}, rotor map {saved['map_percent']}%. Torque released."
        self.steps[key].update(state=state, detail=detail)
        self.fraction = 1.0

    def close(self, state, message):
        self.ended = time.monotonic()
        for step in self.steps.values():
            if step["state"] == "running":
                step.update(state=state, detail=message)
            elif step["state"] == "pending":
                step["state"] = "skipped"

    def snapshot(self):
        now = self.ended or time.monotonic()
        elapsed = now - self.started
        nominal = self.durations[self.index]
        done = sum(self.durations[:self.index]) + nominal * self.fraction
        total = sum(self.durations)
        # Use measured stage speed once enough of the current stage has run.
        duration = (now - self.stage_start) / self.fraction if self.fraction >= .15 else nominal
        remaining = duration * (1 - self.fraction) + sum(self.durations[self.index+1:])
        return dict(guided=True, max_minutes=self.max_minutes, elapsed_s=round(elapsed),
                    remaining_s=0 if self.ended else round(remaining), progress=done / total,
                    steps=[dict(step) for step in self.steps.values()])
