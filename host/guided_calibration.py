"""Progress and outcomes for the unloaded STS3215 commissioning sequence."""
import math
import time

PRECISION_STAGES=("observer","trajectory_feedforward","backlash")


def record_recovery(metrics, stage, reason, recovery):
    """Record a discarded observation only after its replacement passed."""
    metrics.setdefault("measurement_retries", {}).setdefault(stage, []).append(
        dict(reason=str(reason), recovery=recovery))


def classify_recovery(entry):
    """Keep replaced sampling delays as diagnostics, including records made before classification."""
    if not isinstance(entry, dict) or not entry.get("recovery") or entry.get("kind"):
        return entry
    reason = str(entry.get("reason", "")).lower()
    timing = ("clock did not advance continuously", "acquisition gap", "sample gap", "sample expired",
              "sample interval from rest", "lost its continuous", "did not cover all three parts",
              "no advancing output clock", "no distinct output acquisitions", "observations with gaps",
              "a bounded pair of device-time", "surrounding output observations", "snapshot gap")
    if ("motor_gap_ms" in entry and "output_gap_ms" in entry) or any(s in reason for s in timing):
        return dict(entry, kind="recovered_sampling")
    return entry


def measurement_note(entry):
    """One isolated map-effort outlier is a measurement note, including older receipts."""
    if not isinstance(entry,dict) or entry.get('metric') not in ('moving_rms','holding_rms'):
        return False
    values=entry.get('candidate_pwm',[])
    ceiling,allowance=entry.get('envelope_upper_pwm'),entry.get('allowance_pwm')
    return (isinstance(values,list) and len(values)==2 and
            all(type(v) in (int,float) and math.isfinite(v) for v in [*values,ceiling,allowance]) and
            sum(v>ceiling+allowance for v in values)==1)


def stage_warnings(metrics, stage):
    return [*(classify_recovery(e) for e in metrics.get("measurement_retries",{}).get(stage,[])),
            *(e for e in metrics.get("map_effort_warnings",{}).get(stage,[]) if not measurement_note(e))]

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
    "observer": ("Observer", "Estimate motor speed and disturbance", 32,
                 "Check the estimator against independent motor samples and compare both directions on the servo."),
    "trajectory_feedforward": ("Feedforward", "Compensate commanded acceleration", 32,
                               "Predict the drive needed for changing speed, then verify tracking on repeated accelerations and reversals."),
    # At an arc of 48 counts: 32 released legs at 6/8/10/6 counts per second,
    # plus settling, profile readback and matched trials for a qualified map.
    "rotor": ("Rotor map", "Measure rotor torque and friction", 280,
              "Improve held-out effort error in both directions in every fold. Compare a qualifying map on physical returns."),
    # Four slow traversals and their positioning, followed by sixteen matched
    # pairs across four targets. Actual time depends on the initial position.
    "output_map": ("Output map", "Qualify the AS5600 correction", 630,
                   "Improve centered RMS both ways, then check for repeatable local regression at four targets."),
    "backlash": ("Backlash", "Compensate output reversal", 32,
                 "Measure both sides of the gear clearance under known opposing loads, then verify the correction on independent reversals."),
    "fixed_output": ("Fixed output", "Measure clamped shaft travel", 25,
                     "Record three opposing pulse pairs per tested drive level with at most two output counts of travel from the clamped position."),
    "returns": ("Returns", "Measure bidirectional returns", 20,
                "Record three settled return pairs using encoder feedback. Mechanical accuracy requires an external reference."),
    "verify": ("Readback", "Verify the stored profile", 2,
               "Read back the selected profile and generation with torque released, settings locked and no alarm."),
}

TEST_PLANS = {
    "preflight": (), "verify": (), "encoders": ("encoders",),
    "output_filter": ("output_filter",), "range": ("range",),
    "drive": ("drive",), "controller": ("controller",),
    "rotor": ("rotor",), "returns": ("returns",), "fixed_output": ("fixed_output",),
    "observer": ("observer",), "trajectory_feedforward": ("trajectory_feedforward",), "backlash": ("backlash",),
}

# Loaded backlash and clamped-shaft measurements need separate manual fixtures.
# They remain available as local tests, never as part of the free-shaft sequence.
SEQUENCE = tuple(key for key in STAGES if key not in ("backlash", "fixed_output"))
ROTOR_FIRST_SEQUENCE=(*SEQUENCE[:SEQUENCE.index("controller")],"rotor",
                      *(k for k in SEQUENCE[SEQUENCE.index("controller"):] if k!="rotor"))

TEST_HELP = {
    "preflight": ("Checks which servo is connected and how far it may turn.",
                  "The test must use the right servo and stay inside its travel limits.",
                  "Studio reads the ID, saved settings and alarms. It checks that the motor is released before any test movement."),
    "encoders": ("Checks the sensors on the motor and output shaft.",
                 "Both sensors need to see small movements in the correct direction.",
                 "Studio records both shafts at rest, moves a short distance each way and checks the readings."),
    "output_filter": ("Checks whether the output sensor gives a steadier reading at rest.",
                      "A quieter reading is useful only if small real movements still show up.",
                      "Studio compares the current setting with a one-count filter setting at rest and during small reversals."),
    "range": ("Finds the lowest motor drive that starts reliable movement in each direction.",
              "The motor model needs recordings where the shaft keeps turning.",
              "Studio applies short pulses from rest in both directions and measures the movement with the motor encoder."),
    "drive": ("Measures how the motor accelerates at different drive levels.",
              "This gives the controller a measured basis for choosing its gains.",
              "Studio pulses the free shaft both ways. It builds a model from one pass and predicts the speed in a separate pass."),
    "controller": ("Compares the current controller settings with a proposed set.",
                   "The motor should follow the target closely with reasonable drive effort.",
                   "The servo repeats the same small moves with both settings. Studio compares tracking, settling and PWM before saving a change."),
    "observer": ("Estimates motor speed and the extra effort needed when the shaft falls behind.",
                 "The controller can react to a disturbance between encoder samples.",
                 "Studio checks the estimate on an independent recording, then compares the saved and proposed settings on the same movements."),
    "trajectory_feedforward": ("Estimates the extra motor drive needed when requested speed changes.",
                               "This can help the shaft follow an accelerating or slowing target.",
                               "Studio checks the motor model and compares repeated accelerations and reversals before saving the correction."),
    "rotor": ("Checks whether the motor needs more drive at some angles than at others.",
              "A good correction can make slow turns smoother in both directions.",
              "The free shaft moves back and forth. Studio groups the drive readings by motor angle and checks the proposed map on separate recordings."),
    "compare": ("Compares a proposed setting with the setting already in the servo.",
                "A useful change must hold up when the servo actually moves.",
                "Studio switches between the two settings and repeats the same movements. It compares both approach directions."),
    "output_map": ("Checks how the output angle lines up with the geared motor angle over a turn.",
                   "A correction can reduce errors that recur at the same output angles.",
                   "The servo turns both ways, then checks the map on other passes and at several targets. The load option prompts you when to change the load."),
    "fixed_output": ("Measures how far the motor can turn while the output is clamped.",
                     "This shows how much motion can come from gear play and flex under a small load.",
                     "With the output fixed in both directions, the servo applies brief, low drive pulses and records both encoders."),
    "backlash": ("Measures the delay when the gears take up clearance after a reversal.",
                 "The output shaft can lag while the motor changes direction.",
                 "Studio checks both load directions on independent records and verifies a candidate on matched returns before saving."),
    "returns": ("Measures the difference between two stops at the same target.",
                "The output can settle at a different angle when the approach direction changes.",
                "The shaft approaches from each side three times. Studio reads the output after it settles and reports the difference in degrees."),
    "verify": ("Checks which calibration the servo has stored.",
               "This confirms which settings you will use after calibration.",
               "Studio reads the saved profile, torque and alarm flags from the selected servo. This check does not move the shaft."),
}


OPERATOR = {
    "preflight": "Secure the housing. Support any attached load before starting a wizard that releases torque.",
    "encoders": "Remove the lever and load. For midpoint preparation, clear the full native travel. Studio moves near the middle, waits for both shafts to settle and then checks the short reversals. Keep hands clear until the run ends.",
    "output_filter": "Leave the shaft free. Do not press or guide it while Studio measures small reversals.",
    "range": "Remove the lever and load. Keep the shaft clear as the motor starts briefly in both directions.",
    "drive": "Keep the bare shaft free throughout both passes. Let the motor start and stop on its own.",
    "controller": "Leave the same bare shaft and load conditions in place for both settings. Keep hands clear.",
    "observer": "Leave the bare shaft free during the comparison.",
    "trajectory_feedforward": "Remove the lever and load before the repeated changes of speed.",
    "backlash": "Requires calibrated opposing loads at two magnitudes. The output must rotate under each load; do not clamp it. Start unloaded and change the load only when prompted.",
    "rotor": "Remove the lever, clamps and load. Keep hands clear until the back-and-forth movements finish.",
    "compare": "Keep the same fixture and load throughout the comparison. Let each move finish without touching the shaft.",
    "output_map": "For a bare test, remove the lever and clear the full turn. For a preload test, support the fixture and change the load only when prompted.",
    "fixed_output": "Secure the housing and clamp the output in both directions. Remove your hands before the low-drive pulses.",
    "returns": "Keep the setup the same on every approach. Do not push the shaft or use a caliper during automatic moves.",
    "verify": "No movement is required. Leave the servo connected until the readback finishes.",
}


def description(key):
    if key not in TEST_HELP:
        return {}
    return dict(zip(("what","why","how"),TEST_HELP[key]),operator=OPERATOR[key])


def completion_message(result):
    """Summarize the executed wizard stages after final readback, including older recordings."""
    if not result.get("guided") or result.get("state") != "completed":
        return None
    steps = {row["id"]: row for row in result.get("execution_steps", result.get("steps")) or []
             if isinstance(row, dict) and row.get("id") in STAGES}
    metrics = result.get("metrics") or {}
    readback = metrics.get("device_readback") or {}
    if (steps.get("verify", {}).get("state") not in ("completed", "verified") or
            readback.get("purpose") not in (None, "final") or type(readback.get("generation")) is not int or
            (readback.get("torque"), readback.get("lock"), readback.get("alarm")) != (0, 1, 0) or
            any(row.get("state") in ("rejected", "failed", "stopped") for row in steps.values())):
        return None

    scope = result.get("test_stage") or result.get("stage")
    title = f"{STAGES[scope][0]} test complete." if scope in STAGES and not result.get("start_stage") else "Calibration complete."
    parts = [title, f"Verified profile generation {readback['generation']}."]
    saved, kept, warnings = [], [], []
    trials = metrics.get("commissioning") or {}
    for key, row in steps.items():
        label = STAGES[key][0].lower()
        trial = trials.get("output" if key == "output_map" else key) or {}
        if (any(not w.get("recovery") and not measurement_note(w) and classify_recovery(w).get("kind")!="recovered_sampling" for w in row.get("warnings",[]) if isinstance(w,dict))
                or row.get("state") == "warning" or any(not measurement_note(w) for w in trial.get("effort_warnings",[]))):
            warnings.append(STAGES[key][0])
        if row.get("state") == "retained":
            kept.append(label)
        elif (trial.get("accepted") is True or
              (key == "output_filter" and (metrics.get("as5600") or {}).get("state") == "applied") or
              (key == "output_map" and (metrics.get("output_correction") or {}).get("state") == "verified")):
            if key == "controller":
                tuning = metrics.get("controller_tuning") or {}
                gains = tuning.get("stored_gains") or {}
                fields = ("position_gain", "velocity_kp", "velocity_ki")
                if all(type(gains.get(field)) is int for field in fields):
                    label = "controller gains " + "/".join(str(gains[field]) for field in fields)
                if (metrics.get("controller_planner_velocity") or {}).get("stored") is True:
                    label += " with planner velocity enabled"
            saved.append(label)
    if saved:
        parts.append("Saved " + ", ".join(saved) + ".")
    if kept:
        parts.append("Kept existing settings for " + ", ".join(kept) + ".")
    if warnings:
        parts.append("Warnings on " + ", ".join(warnings) + ".")
    if result.get("display_warning"):
        parts.append(result["display_warning"])
    return " ".join(parts)


def stage_failure(key, metrics):
    """An unsuccessful prerequisite stops the next measurement; final readback is always allowed."""
    if key in PRECISION_STAGES:
        data=metrics.get(key,{})
        if data.get("state") not in ("verified","retained","skipped"):
            return data.get("reason") or "The precision trial has no verified outcome."
    if key=="encoders":
        data=metrics.get("encoder_health",{})
        from encoder_health import incompatible_gear_ratio
        geometry=incompatible_gear_ratio(data.get("moves",[]))
        if geometry:
            return geometry
        if data.get("state") not in ("ok","warning"):
            return data.get("reason") or "The encoders did not qualify for motion."
    if key=="range":
        data=metrics.get("drive_range",{})
        if data.get("state")!="qualified" or not data.get("working_pwm"):
            return data.get("reason") or "No repeatable motor drive interval was found."
    if key=="drive":
        data=metrics.get("motor_model",{})
        if data.get("qualified_for_control") is not True or data.get("status")=="rejected":
            return data.get("reason") or "The motor model failed independent validation."
    if key=="rotor":
        if metrics.get("rotor_prerequisite"):
            return metrics["rotor_prerequisite"]
        coverage=metrics.get("rotor_coverage",{})
        if coverage.get("passed") is not True:
            return coverage.get("reason") or "Rotor phase coverage has not been verified."
        if metrics.get("rotor_fit_error"):
            return metrics["rotor_fit_error"]
    if key=="output_map":
        data=metrics.get("output_correction",{})
        if data.get("state") not in ("retained","candidate","verified","applied"):
            return data.get("reason") or "The output map could not be assessed."
    return None


def validate_request(args, uid):
    if args.get("ready") is not True:
        raise ValueError("Confirm the fixture preparation for the selected test before starting")
    if args.get("uid") != uid or not uid:
        raise ValueError("The prepared servo identity changed. Open calibration again")
    selected = args.get("test_stage", args.get("start_stage"))
    fixture_fields = {"fixture","radius_counts","supported_load","center_counts"} if selected=="returns" else set()
    if set(args) - fixture_fields - {"guided", "id", "uid", "ready", "request_id", "max_minutes", "full_turn_output","center_bare_shaft","output_only","keep_sensor_settings","resume_drive_run","return_gap_target_deg","loaded_output","loaded_backlash","load_mass_g","pulley_radius_mm","release_supported","test_stage","start_stage","step_mode","chain_id"}:
        raise ValueError("Guided calibration selects its own fixture, stages and travel")
    if "chain_id" in args and (not isinstance(args["chain_id"],str) or len(args["chain_id"])!=32
                              or any(c not in "0123456789abcdef" for c in args["chain_id"])):
        raise ValueError("Select a calibration chain recorded for this servo.")
    center=args.get("center_bare_shaft",False)
    if type(center) is not bool or (center and (args.get("fixture","bare")!="bare" or args.get("loaded_output")
            or args.get("loaded_backlash") or args.get("resume_drive_run") or selected=="fixed_output"
            or args.get("test_stage") in ("preflight","verify") or args.get("start_stage")=="verify")):
        raise ValueError("Midpoint positioning requires an unloaded free shaft and a new moving calibration.")
    if "start_stage" in args:
        first = args["start_stage"]
        if first not in SEQUENCE or "test_stage" in args or args.get("output_only") or args.get("loaded_output"):
            raise ValueError("Select one starting stage for the free-shaft sequence or run a separate fixture test.")
        if first=="output_map" and args.get("full_turn_output") is not True:
            raise ValueError("Confirm full-turn clearance before starting at Output map.")
        if first in ("backlash","returns","verify") and args.get("full_turn_output"):
            raise ValueError("Full-turn mapping is outside the selected sequence.")
        if first in (*PRECISION_STAGES,"rotor","output_map","returns","verify") and args.get("resume_drive_run"):
            raise ValueError("A motor recording is only used for a sequence that includes motor identification.")
    if selected=="returns":
        if "center_counts" in args and (type(args["center_counts"]) is not int or not 0<=args["center_counts"]<=4095):
            raise ValueError("Returns center must be an integer native count from 0 to 4095.")
        fixture=args.get("fixture","bare")
        if fixture not in ("bare","mounted") or (fixture=="bare" and "supported_load" in args):
            raise ValueError("Select a free shaft or a supported mounted joint for returns.")
        if fixture=="mounted" and (args.get("supported_load") is not True or "radius_counts" not in args):
            raise ValueError("Confirm support for the mounted load and select its travel radius.")
    if args.get("step_mode","automatic") not in ("automatic","manual"):
        raise ValueError("Choose automatic or step-by-step operation.")
    if "test_stage" in args and (not isinstance(args["test_stage"],str) or args["test_stage"] not in TEST_PLANS or args.get("full_turn_output") or
            args.get("output_only") or args.get("loaded_output") or
            (args.get("resume_drive_run") and args["test_stage"] not in ("drive","controller"))):
        raise ValueError("Choose an available individual calibration test and its applicable prerequisites.")
    if type(args.get("loaded_output",False)) is not bool:
        raise ValueError("Select a supported output calibration fixture.")
    if type(args.get("loaded_backlash",False)) is not bool or (args.get("loaded_backlash") and
            (args.get("test_stage")!="backlash" or args.get("loaded_output") or args.get("full_turn_output"))):
        raise ValueError("Use the calibrated backlash fixture only for the individual Backlash test.")
    if args.get("loaded_output") or args.get("loaded_backlash"):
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


def planned_steps(full_turn_output=False,output_only=False,test_stage=None,start_stage=None,*,
                  sequence=SEQUENCE,resume_motor=False):
    if test_stage is not None:
        order=("preflight",*TEST_PLANS[test_stage],"verify")
        if test_stage=="controller" and resume_motor:
            # Explicit recovery replays the named recording before testing gains.
            order=("preflight","range","drive","controller","verify")
    elif output_only:
        order=("preflight","output_map","verify")
    else:
        sequence=[key for key in sequence if key!="output_map" or full_turn_output]
        # Continue from the chosen stage. Its earlier measurements must pass
        # require_prerequisites instead of silently running them again.
        first=start_stage or "preflight"
        required=first
        if first=="controller" and resume_motor:
            # Replay the named motor acquisition without adding unrelated earlier measurements.
            sequence=["range","drive",*sequence[sequence.index(first):]]
            required="range"
        order=dict.fromkeys(["preflight",*sequence[sequence.index(required):]])
    return {key:dict(id=key,short=STAGES[key][0],label=STAGES[key][1],criterion=STAGES[key][3],**description(key),
                     state="pending",detail="",fraction=0.) for key in order}


class Guide:
    def __init__(self, max_minutes, full_turn_output=False,output_only=False,test_stage=None,start_stage=None,*,resume_motor=False):
        self.started = time.monotonic()
        self.max_minutes = max_minutes
        self.deadline = self.started + max_minutes * 60 if max_minutes else None
        self.test_stage=test_stage
        self.local_stage=test_stage or ("output_map" if output_only else None)
        self.start_stage=start_stage
        self.plan_args=(full_turn_output,output_only,test_stage,start_stage)
        self.resume_motor=resume_motor
        self.sequence=SEQUENCE
        self.steps = planned_steps(*self.plan_args,resume_motor=resume_motor)
        self.plan = list(self.steps)
        self.index = 0
        self.fraction = 0.0
        self.stage_start = self.started
        self.ended = None
        self.outcome = None
        self.message = ""
        self.durations = [STAGES[key][2] for key in self.plan]

    @property
    def visible_plan(self):
        """A local test owns its preparation and finalization; neither is another test."""
        return [self.local_stage] if self.local_stage else list(self.plan)

    def use_rotor_first(self):
        """Select the motor-only path after reading the servo identity during preflight."""
        self.sequence=ROTOR_FIRST_SEQUENCE
        plan=planned_steps(*self.plan_args,sequence=self.sequence,resume_motor=self.resume_motor)
        self.steps={key:self.steps.get(key,step) for key,step in plan.items()}
        self.plan=list(self.steps)
        self.durations=[STAGES[key][2] for key in self.plan]

    def begin(self, key):
        self.index = self.plan.index(key)
        self.stage_start = time.monotonic()
        self.fraction = 0.0
        self.steps[key]["state"] = "running"
        self.steps[key].pop("warnings", None)

    def update(self, phase, step, total):
        fraction = step / total if total else 0.
        current = self.plan[self.index]
        if current in ("rotor","output_map"):
            fraction = .7+.3*fraction if phase=="compare" else .7*fraction
        self.fraction = min(0.99, max(self.fraction, fraction))
        self.steps[current]["fraction"]=self.fraction

    def end_step(self, key, metrics):
        state = "completed"
        if key in PRECISION_STAGES:
            result=metrics[key]
            state,detail=result["state"],result["reason"]
        elif key == "preflight":
            detail = "Servo identity, travel limits and torque release verified."
        elif key == "encoders":
            detail = metrics["encoder_health"]["reason"]
            if metrics["encoder_health"]["state"] in ("warning","inconclusive"):
                state = metrics["encoder_health"]["state"]
        elif key == "output_filter":
            result = metrics["as5600"]
            detail = result["reason"]
            if result["state"] in ("skipped","retained","inconclusive","verified"):
                state = result["state"]
            elif result["state"] == "qualified":
                state = "candidate"
        elif key == "range":
            data = metrics.get("drive_range",{})
            if data.get("working_pwm"):
                low,high=data["working_pwm"]
                action="Restored validated recording" if metrics.get("resumed_drive") else "Both directions qualified"
                detail=f"{action} at {low/10:g}–{high/10:g}% PWM."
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
                standing=metrics.get("controller_standing",{}) if key=="controller" else {}
                if standing.get("state")=="verified":
                    state,detail="completed",standing["reason"]
        elif key == "output_map":
            fit=metrics["output_correction"]
            state=fit["state"] if fit["state"] in ("skipped","retained","inconclusive","candidate") else "completed"
            detail=metrics.get("profile_decision",fit["reason"])
        elif key == "fixed_output":
            levels=metrics["fixed_output"]["levels"]
            pairs=sum(len(level["pairs_motor_counts"]) for level in levels)
            detail=f"Recorded {pairs} opposing pulse pairs at {len(levels)} drive levels with the output clamped."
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
        warnings = stage_warnings(metrics,key)
        if warnings and state not in ("skipped","rejected","inconclusive"):
            self.steps[key]["warnings"] = list(warnings)
        self.fraction = 1.0

    def close(self, state, message):
        self.ended = time.monotonic()
        self.outcome, self.message = state, message
        stopped_at = self.steps[self.plan[self.index]]
        for step in self.steps.values():
            if step["state"] == "running":
                step.update(state=state, detail=message,retry=False)
            elif step["state"] == "pending":
                step.update(state="not_run",detail=f"Stopped at {stopped_at['short']}. {message}")

    def snapshot(self):
        now = self.ended or time.monotonic()
        elapsed = now - self.started
        nominal = self.durations[self.index]
        done = sum(self.durations[:self.index]) + nominal * self.fraction
        total = sum(self.durations)
        # Use measured stage speed once enough of the current stage has run.
        duration = (now - self.stage_start) / self.fraction if self.fraction >= .15 else nominal
        remaining = duration * (1 - self.fraction) + sum(self.durations[self.index+1:])
        result = dict(guided=True, test_stage=self.test_stage, start_stage=self.start_stage, max_minutes=self.max_minutes, elapsed_s=round(elapsed),
                    current_stage=self.plan[self.index],stage_progress=self.fraction,sequence=list(self.sequence),
                    remaining_s=0 if self.ended else round(remaining), progress=done / total,
                    steps=[dict(step) for step in self.steps.values()])
        if self.local_stage:
            current=self.plan[self.index]
            selected=dict(self.steps[self.local_stage])
            internal=current if current!=self.local_stage else None
            if internal and not self.ended:
                selected.update(state="running", fraction=min(.99, done/total), internalCheck=internal,
                                detail="Verifying saved settings and torque release." if current=="verify"
                                else "Checking the servo and saved measurements.")
            elif self.ended and self.outcome in ("failed","rejected","stopped"):
                selected.update(state=self.outcome,detail=self.message,retry=False)
            result.update(local_stage=self.local_stage, execution_stage=current, execution_steps=result["steps"],
                          current_stage=self.local_stage, internal_check=internal, steps=[selected],
                          stage_progress=selected.get("fraction",0.))
        return result
