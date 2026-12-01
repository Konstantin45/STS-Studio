"""MCP stdio entry point for the running STS Studio workspace."""

import json
import sys
from urllib.error import HTTPError
from studio import STUDIO_VERSION, call_session
from guided_calibration import SEQUENCE, TEST_PLANS

INTEGER = {"type": "integer"}
STRING = {"type": "string"}
SPECS = {
    "state": ("Read the selected device, telemetry and the displayed trace.", {}, []),
    "view": (
        "Show a view in the user-visible Studio window. The legacy control name opens Devices.",
        {"name": {"type": "string", "enum": ["monitor", "devices", "control", "calibration", "maintenance"]}},
        ["name"],
    ),
    "ports": ("List local serial ports.", {}, []),
    "connect": (
        "Connect to a reported serial port. Only addressed reads are sent.",
        {"port": STRING, "baud": INTEGER, "id": INTEGER},
        ["port"],
    ),
    "scan": ("Discover responding servo IDs in an inclusive range.", {"first": INTEGER, "last": INTEGER}, []),
    "select": ("Select a discovered servo for monitoring.", {"id": INTEGER}, ["id"]),
    "servo_id_set": ("Assign a free bus address and verify the servo and EEPROM lock at its new ID.",
                     {"id": INTEGER, "new_id": INTEGER, "isolated":{"type":"boolean"}}, ["id", "new_id"]),
    "disconnect": ("Close the live port and retain its trace.", {}, []),
    "demo": ("Open the bundled recorded demonstration in the visible workspace.", {}, []),
    "import": (
        "Open a timed dual-encoder CSV in the visible workspace.",
        {"name": STRING, "csv": STRING},
        ["name", "csv"],
    ),
    "export": ("Export retained raw device samples as CSV.", {}, []),
    "profile_read": ("Read the active profile on the selected physical servo.", {"id": INTEGER}, ["id"]),
    "calibration_reset": (
        "Back up and reset the released servo's calibration to initial Dual gains and empty maps/models. "
        "Preserve native geometry and sensor settings; verify exact device readback before clearing the active wizard. "
        "Read profile_read first, then reuse the same request UUID if the reply is lost.",
        {"id": INTEGER, "uid": STRING, "expected_generation": INTEGER, "expected_crc32": INTEGER,
         "request_id": {"type":"string", "format":"uuid"}},
        ["id", "uid", "expected_generation", "expected_crc32", "request_id"],
    ),
    "profile_apply": (
        "Apply a complete profile and verify readback. An explicit target_schema of 1 strips schema 2 precision settings.",
        {"id": INTEGER, "uid": STRING, "expected_generation": INTEGER, "payload_hex": STRING,
         "target_schema": {"type": "integer", "enum": [1, 2, 3, 4]}, "archive_crc32": INTEGER},
        ["id", "uid", "expected_generation", "payload_hex"],
    ),
    "profile_rollback": (
        "Restore the previous profile generation on the identified servo.",
        {"id": INTEGER, "uid": STRING, "expected_generation": INTEGER},
        ["id", "uid", "expected_generation"],
    ),
    "registers": ("Read the native STS registers of the selected servo.", {"id": INTEGER}, ["id"]),
    "controller_status": ("Inspect runtime controller selection, torque, native gains, supported features and saved profile without changing device settings.", {"id": INTEGER}, ["id"]),
    "encoder_status": ("Read both timestamped encoders and available AS5600 field, angle and configuration registers without moving the shafts.", {"id": INTEGER}, ["id"]),
    "overview_status": ("Read operating mode, torque enable and live electrical and mechanical feedback.", {"id":INTEGER}, ["id"]),
    "operating_mode_set": ("Change native operating mode on a released supported servo. Verify readback and EEPROM lock.",
                           {"id":INTEGER,"uid":STRING,"expected":INTEGER,"value":INTEGER}, ["id","uid","expected","value"]),
    "control_loop_set": ("Switch the runtime position controller on a released servo while preserving its gains.",
                         {"id":INTEGER,"uid":STRING,"expected":INTEGER,"value":INTEGER}, ["id","uid","expected","value"]),
    "drive_arm": ("Enable the selected non-position mode with a zero setpoint.", {"id":INTEGER,"uid":STRING,"mode":INTEGER}, ["id","uid","mode"]),
    "drive_set": ("Set native directional speed, PWM, relative steps or current ADC counts. Release stops the drive. Give each relative step a unique request_id.",
                  {"id":INTEGER,"uid":STRING,"mode":INTEGER,"value":INTEGER,"speed":INTEGER,"request_id":STRING}, ["id","uid","mode","value"]),
    "register_set": (
        "Edit one allowed field, compare its previous value and verify the result.",
        {"id": INTEGER, "address": INTEGER, "value": INTEGER, "expected": INTEGER},
        ["id", "address", "value", "expected"],
    ),
    "hold": (
        "Enable torque at the current single-turn position. Native hold persists until Release.",
        {"id": INTEGER, "speed": INTEGER},
        ["id", "speed"],
    ),
    "move": (
        "Move one enabled servo to the specified position in native counts.",
        {"id": INTEGER, "position": INTEGER, "speed": INTEGER},
        ["id", "position", "speed"],
    ),
    "move_routed": (
        "Move one held position servo. Scale follows the numbered scale. Shortest takes the shorter arc. "
        "Turns adds the signed number of full output revolutions from the current position, then reaches the target "
        "in the same direction. For turns, supply a unique request UUID per intended move and reuse it on retries.",
        {"id": INTEGER, "uid": STRING, "position": INTEGER, "speed": INTEGER,
         "route": {"type": "string", "enum": ["scale", "shortest", "turns"]},
         "turns": {"type": "integer", "minimum": -2047, "maximum": 2047, "not": {"const": 0}},
         "request_id": {"type": "string", "format": "uuid"}},
        ["id", "position", "speed", "route"],
    ),
    "release": ("Release torque and read back the torque register.", {"id": INTEGER}, ["id"]),
    "calibrate": (
        "Start calibration after the operator confirms the fixture for the selected test. A guided run may release an existing hold.",
        {
            "id": INTEGER,
            "uid": STRING,
            "guided": {"type":"boolean"},
            "chain_id": {"type":"string","pattern":"^[0-9a-f]{32}$","description":"Continue or locally retest within this calibration chain. Use the chain_id returned by its full Start or local Preflight; only accepted prerequisites from that chain are reused."},
            "step_mode": {"type":"string","enum":["automatic","manual"],"description":"Pause with torque released after each stage for inspection and an explicit decision."},
            "resume_drive_run": {"type":"string","pattern":"^[0-9a-f]{32}$","description":"Reuse a complete direct-PWM recording from an interrupted recent full wizard on this bare servo. Requires keep_sensor_settings and preparation confirmation."},
            "output_only": {"type":"boolean","description":"Run only the AS5600 output correction in the guided wizard. Requires full_turn_output and ready."},
            "loaded_output": {"type":"boolean","description":"Optional output-only sweep with a constant tangential torque fixture. Each load direction and its removal require separate operator confirmation."},
            "loaded_backlash": {"type":"boolean","description":"Run the Backlash test with the constant-radius pulley and a measured load. Confirm each physical load change in Studio."},
            "load_mass_g": {"type":"number","exclusiveMinimum":0},
            "pulley_radius_mm": {"type":"number","exclusiveMinimum":0},
            "release_supported": {"type":"boolean","description":"The fixture supports the load during every torque-off interval."},
            "keep_sensor_settings": {"type":"boolean","description":"Check both encoders and keep the existing AS5600 settings during guided calibration."},
            "full_turn_output": {"type":"boolean","description":"Confirm full-turn clearance for the bare-shaft sequence, including motor identification and output mapping. Each direct-PWM block keeps its own bounded travel window."},
            "center_bare_shaft": {"type":"boolean","description":"Confirm the shaft is unloaded and free across its native travel. Before testing, move it to the midpoint with bounded movements and verify both shafts have stopped. An explicit Returns radius bounds the measurement around this midpoint."},
            "test_stage": {"type":"string","enum":list(TEST_PLANS),"description":"Run a single test. For fixed_output secure the shaft in both directions. For mounted returns provide fixture, radius_counts and supported_load."},
            "start_stage": {"type":"string","enum":list(SEQUENCE),"description":"Begin the sequence at this stage and continue in order. Studio includes its required measurements and checks the stored profile. Confirm full_turn_output to begin at Output map."},
            "low_duty_capture": {"type":"string","enum":["standard","extended"],"description":"Advanced motor identification. Extended records longer constant low-duty plateaus."},
            "ready": {"type":"boolean","description":"The operator has confirmed the guided preparation for this physical servo."},
            "max_minutes": {"type":"integer","minimum":1,"maximum":60,
                            "description":"Optional time limit. Completed and verified stages retain their results."},
            "return_gap_target_deg": {"type":"number","exclusiveMinimum":0,"maximum":180,
                            "description":"Optional maximum internal encoder gap between opposite approaches in the complete wizard, in degrees."},
            "stage": STRING,
            "fixture": STRING,
            "radius_counts": INTEGER,
            "center_counts": {"type":"integer","minimum":0,"maximum":4095,
                              "description":"Optional fixed target for matched bidirectional return trials."},
            "request_id": STRING,
            "supported_load": {"type": "boolean"},
        },
        ["id", "request_id"],
    ),
    "calibration_stop": ("Stop the active calibration run.", {"id": INTEGER}, ["id"]),
    "calibrate_step": ("Continue after a completed calibration stage or repeat its measurement from its verified original profile.",
        {"id":INTEGER,"uid":STRING,"run_id":STRING,"stage":STRING,"token":STRING,
         "attempt":INTEGER,"action":{"type":"string","enum":["continue","repeat"]}},
        ["id","uid","run_id","stage","token","action"]),
    "calibrate_load_confirm": ("Confirm the displayed physical fixture change on this UID. Complete it before acknowledging the single-use token.",
        {"id":INTEGER,"uid":STRING,"run_id":STRING,"token":STRING,"ready":{"type":"boolean","const":True}},["id","uid","run_id","token","ready"]),
    "calibration_status": ("Read calibration progress and results.", {"id": INTEGER}, ["id"]),
    "archive_list": ("List recorded calibration runs for the selected unit, or all units while disconnected.", {}, []),
    "archive_open": ("Show a saved calibration and its measured graphs in the shared Calibration view.",
                     {"run_id": STRING, "pwm_level": INTEGER, "segment": INTEGER}, ["run_id"]),
    "analysis_import": (
        "Analyse uploaded CSV recordings on the host and display results in Studio.",
        {
            "method": STRING,
            "options": {"type": "object"},
            "files": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {"name": STRING, "csv": STRING},
                    "required": ["name", "csv"],
                },
            },
        },
        ["method", "files"],
    ),
    "analysis_demo": (
        "Analyse a bundled demonstration recording without moving a servo.",
        {"method": STRING},
        [],
    ),
    "joint_status": ("Read the host-side joint references for a servo.", {"id": INTEGER}, ["id"]),
    "joint_reset": ("Clear unsaved captured poses for the selected physical unit.", {"id": INTEGER}, ["id"]),
    "joint_capture": (
        "Capture the physical joint reference or the native travel limit without moving the axis.",
        {
            "id": INTEGER,
            "role": STRING,
            "angle_deg": {"type": "number"},
            "supported_load": {"type": "boolean"},
        },
        ["id", "role", "supported_load"],
    ),
    "joint_save": (
        "Save a host-side joint profile bound to the physical unit.",
        {"id": INTEGER, "name": STRING, "payload_kg": {"type": "number"}, "margin_counts": INTEGER},
        ["id", "name", "payload_kg", "margin_counts"],
    ),
    "servo_update": (
        "Install the supplied encoded servo firmware on one physically isolated unit.",
        {
            "id": INTEGER,
            "board": STRING,
            "physically_isolated": {"type": "boolean"},
            "image_base64": STRING,
            "sha256": STRING,
            "build_id": STRING,
            "archived_generation": INTEGER,
            "archived_crc32": INTEGER,
        },
        ["id", "board", "physically_isolated", "image_base64", "sha256", "build_id"],
    ),
    "adapter_info": ("Inspect the local maintenance interface on the selected port.", {}, []),
    "adapter_update": (
        "Install a compatible adapter image through its maintenance interface.",
        {"id": INTEGER, "target": STRING, "image_base64": STRING, "sha256": STRING, "version": STRING},
        ["target", "image_base64", "sha256", "version"],
    ),
}


def serve(reader, writer):
    supported = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")
    initialized = ready = False
    for line in reader:
        identity = None
        try:
            message = json.loads(line)
            if (
                not isinstance(message, dict)
                or message.get("jsonrpc") != "2.0"
                or not isinstance(message.get("method"), str)
            ):
                raise ValueError("Invalid JSON-RPC request")
            method = message["method"]
            params = message.get("params", {})
            if "id" not in message:
                if method == "notifications/initialized" and initialized:
                    ready = True
                continue
            identity = message["id"]
            response = {"jsonrpc": "2.0", "id": identity}
            if method == "initialize":
                version = params.get("protocolVersion")
                result = dict(
                    protocolVersion=version if version in supported else supported[0],
                    serverInfo=dict(name="sts-studio", version=STUDIO_VERSION),
                    capabilities={"tools": {}},
                )
                initialized = True
            elif method == "ping":
                result = {}
            elif not ready:
                raise ValueError("Initialize the MCP session first")
            elif method == "tools/list":
                result = {
                    "tools": [
                        dict(
                            name=name,
                            description=spec[0],
                            inputSchema=dict(
                                type="object",
                                properties=spec[1],
                                required=spec[2],
                                additionalProperties=False,
                                **({"oneOf": [
                                    {"required":["uid","guided","ready"],
                                     "properties":{"guided":{"const":True},"ready":{"const":True}}},
                                    {"required":["stage","fixture","radius_counts"],
                                     "properties":{"guided":{"const":False}}}
                                ]} if name == "calibrate" else {}),
                            ),
                        )
                        for name, spec in SPECS.items()
                    ]
                }
            elif method == "tools/call":
                name = params.get("name")
                if name not in SPECS:
                    raise ValueError("Unknown tool")
                args = params.get("arguments", {})
                _, fields, required = SPECS[name]
                if not isinstance(args, dict) or set(args) - fields.keys() or set(required) - args.keys():
                    raise ValueError("Invalid tool arguments")
                if name == "calibrate" and args.get("guided") is not True and not {"stage","fixture","radius_counts"} <= args.keys():
                    raise ValueError("Manual calibration requires a stage, fixture and radius")
                try:
                    data = call_session(name, args)
                    result = {"content": [{"type": "text", "text": json.dumps(data, separators=(",", ":"))}]}
                except (OSError, ValueError, KeyError) as error:
                    msg = str(error)
                    if isinstance(error, HTTPError):
                        msg = json.loads(error.read()).get("error", msg)
                    result = {"isError": True, "content": [{"type": "text", "text": msg}]}
            else:
                response["error"] = {"code": -32601, "message": "Method not found"}
                result = None
            if "error" not in response:
                response["result"] = result
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            code = -32700 if isinstance(error, json.JSONDecodeError) else -32602
            response = {"jsonrpc": "2.0", "id": identity, "error": {"code": code, "message": str(error)}}
        writer.write(json.dumps(response, ensure_ascii=True) + "\n")
        writer.flush()


if __name__ == "__main__":
    serve(sys.stdin, sys.stdout)
