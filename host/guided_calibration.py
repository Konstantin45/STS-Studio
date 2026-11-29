"""Progress and outcomes for the unloaded STS3215 commissioning sequence."""
import time


# Approximate wall times from the 1 Mbps bench, including the optional map comparison.
STAGES = {
    "preflight": ("Preflight", "Verify servo and travel limits", 2,
                  "Match the servo UID, verify native limits, release torque and check for alarms."),
    "encoders": ("Encoders", "Check both shaft encoders", 7,
                 "Check fresh readings at rest and signed movement on both encoders in both directions."),
    "output_filter": ("Hysteresis", "Compare output sensor hysteresis", 24,
                      "Accept a trial only if both rest windows improve and both small reversals qualify."),
    "range": ("PWM range", "Measure the working PWM range", 28,
              "Sustain motion in both directions on repeated probes at the range limits; cover at least six duty levels."),
    "drive": ("Motor model", "Identify the motor model", 145,
              "Confirm sample rates and stable dynamics. Beat the directional speed baseline in all three held-out duty bands."),
    "controller": ("Gains", "Qualify gains and compare controllers", 25,
                   "Require stable sampled poles. Trial changed settings on matched returns and verify the selected profile."),
    "rotor": ("Rotor map", "Measure rotor torque and friction", 82,
              "Improve held-out effort error in both directions in every fold. Compare a qualifying map on physical returns."),
    "output_map": ("Output map", "Qualify the AS5600 correction", 383,
                   "Improve centered RMS both ways, then check for repeatable local regression at four targets."),
    "returns": ("Returns", "Measure bidirectional returns", 20,
                "Record three settled return pairs using encoder feedback. Mechanical accuracy requires an external reference."),
    "verify": ("Readback", "Verify the stored profile", 2,
               "Read back the selected profile and generation with torque released, settings locked and no alarm."),
}


def validate_request(args, uid):
    if args.get("ready") is not True:
        raise ValueError("Confirm the unloaded, freely moving shaft before starting")
    if args.get("uid") != uid or not uid:
        raise ValueError("The prepared servo identity changed. Open calibration again")
    if set(args) - {"guided", "id", "uid", "ready", "request_id", "max_minutes", "full_turn_output","output_only","keep_sensor_settings","resume_drive_run","return_gap_target_deg","loaded_output","load_mass_g","pulley_radius_mm","release_supported"}:
        raise ValueError("Guided calibration selects its own fixture, stages and travel")
    if type(args.get("loaded_output",False)) is not bool:
        raise ValueError("Select a supported output calibration fixture.")
    if args.get("loaded_output"):
        from loaded_output import fixture
        fixture(args)
    elif any(k in args for k in ("load_mass_g","pulley_radius_mm","release_supported")):
        raise ValueError("Load geometry requires the constant-torque output wizard.")
    if "resume_drive_run" in args:
        from drive_resume import RUN_ID
        key=args["resume_drive_run"]
        if (not isinstance(key,str) or not RUN_ID.fullmatch(key) or args.get("output_only") or
                args.get("keep_sensor_settings") is not True):
            raise ValueError("Resume requires a full wizard, original sensor settings and an exact motor recording ID.")
    if type(args.get("keep_sensor_settings",False)) is not bool:
        raise ValueError("Select whether to keep the current sensor settings.")
    if type(args.get("full_turn_output", False)) is not bool:
        raise ValueError("Full-turn output calibration requires an explicit checkbox selection")
    if type(args.get("output_only",False)) is not bool or (args.get("output_only") and not args.get("full_turn_output")):
        raise ValueError("AS5600-only calibration requires explicit full-turn clearance")
    if "max_minutes" in args:
        value = args["max_minutes"]
        if type(value) is not int or not 1 <= value <= 60:
            raise ValueError("Choose a time limit of 1–60 whole minutes or leave it open")
    if "return_gap_target_deg" in args:
        target=args["return_gap_target_deg"]
        if args.get("output_only") or type(target) not in (int,float) or not 0 < target <= 180:
            raise ValueError("Choose an encoder return gap above 0° and at most 180° for the complete calibration.")


def working_arc(position, minimum, maximum):
    minimum, maximum = max(0, minimum), min(4095, maximum)
    radius = min(32, (maximum - minimum) // 2)
    if radius < 12 or not minimum <= position <= maximum:
        raise ValueError("The configured single-turn range has insufficient space for guided calibration")
    center = max(minimum + radius, min(maximum - radius, position))
    return center, radius


def planned_steps(full_turn_output=False,output_only=False):
    order=(("preflight","output_map","verify") if output_only else
           [key for key in STAGES if key!="output_map" or full_turn_output])
    return {key:dict(id=key,short=STAGES[key][0],label=STAGES[key][1],criterion=STAGES[key][3],
                     state="pending",detail="",fraction=0.) for key in order}


class Guide:
    def __init__(self, max_minutes, full_turn_output=False,output_only=False):
        self.started = time.monotonic()
        self.max_minutes = max_minutes
        self.deadline = self.started + max_minutes * 60 if max_minutes else None
        self.steps = planned_steps(full_turn_output,output_only)
        self.plan = list(self.steps)
        self.index = 0
        self.fraction = 0.0
        self.stage_start = self.started
        self.ended = None
        self.durations = [STAGES[key][2] for key in self.plan]

    def begin(self, key):
        self.index = self.plan.index(key)
        self.stage_start = time.monotonic()
        self.fraction = 0.0
        self.steps[key]["state"] = "running"

    def update(self, phase, step, total):
        fraction = step / total if total else 0.
        current = self.plan[self.index]
        if current in ("rotor","output_map"):
            fraction = .7+.3*fraction if phase=="compare" else .7*fraction
        self.fraction = min(0.99, max(self.fraction, fraction))
        self.steps[current]["fraction"]=self.fraction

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
            elif result["state"] == "qualified":
                state = "candidate"
        elif key == "range":
            data = metrics.get("drive_range",{})
            if data.get("working_pwm"):
                low,high=data["working_pwm"]
                action="Restored validated recording" if metrics.get("resumed_drive") else "Both directions qualified"
                detail=f"{action} at {low}–{high} PWM."
            else:
                state="rejected" if data.get("state")=="rejected" else "inconclusive"
                detail=data.get("reason") or "No qualified PWM interval recorded."
        elif key == "drive":
            fit = metrics["motor_model"]
            if fit["status"] == "rejected":
                state, detail = "rejected", fit["reason"]
            else:
                detail = f"Model beat the baseline at {fit['improved']} of {fit['levels']} PWM levels."
        elif key in ("controller","rotor"):
            checked=metrics.get("commissioning",{}).get(key)
            if checked:
                state="completed" if checked["accepted"] else "retained"
                detail=checked.get("reason") or ("Candidate accepted." if checked["accepted"] else "Active settings retained.")
                detail+=f" Readback generation {checked['generation']}."
            else:
                tuning=metrics.get("controller_tuning",{}) if key=="controller" else {}
                state="retained"
                detail=tuning.get("reason") or metrics.get("profile_decision") or "Active settings retained; no candidate was staged."
        elif key == "output_map":
            fit=metrics["output_correction"]
            state=fit["state"] if fit["state"] in ("skipped","retained","inconclusive","candidate") else "completed"
            detail=metrics.get("profile_decision",fit["reason"])
        elif key == "returns":
            returns=metrics["returns"]
            detail=f"Worst settled encoder gap: {returns['worst_gap_deg']:.4f}°."
            if "feedback_goal_met" in returns:
                if not returns["feedback_goal_met"]:
                    state="warning"
                detail+=f" Requested maximum {returns['target_deg']:g}°."
        else:
            saved = metrics["device_readback"]
            detail = f"Generation {saved['generation']}, rotor map {saved['map_percent']}%. Torque released."
            for stage,metric in (("output_filter","as5600"),("output_map","output_correction")):
                decision=metrics.get(metric,{})
                if stage in self.steps and self.steps[stage]["state"]=="candidate" and decision.get("state") in ("applied","verified","retained"):
                    self.steps[stage].update(state="retained" if decision["state"]=="retained" else "verified",
                                             detail=decision["reason"])
        self.steps[key].update(state=state, detail=detail,fraction=1.,retry=False)
        self.fraction = 1.0

    def close(self, state, message):
        self.ended = time.monotonic()
        for step in self.steps.values():
            if step["state"] == "running":
                step.update(state=state, detail=message,retry=False)
            elif step["state"] == "pending":
                step.update(state="not_run",detail="The run ended before this stage.")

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
                    current_stage=self.plan[self.index],stage_progress=self.fraction,
                    remaining_s=0 if self.ended else round(remaining), progress=done / total,
                    steps=[dict(step) for step in self.steps.values()])
