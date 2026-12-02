"""STS Studio local workspace. Start with python host/studio.py."""

import argparse
import json
import logging
import os
import secrets
import threading
import time
import uuid
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

import device
import controls
import overview
import report_selection
from traces import Trace, load_trace

HOST = Path(__file__).resolve().parent
STUDIO_VERSION = "0.1.41"
STUDIO_BUILD = STUDIO_VERSION
DEMO = HOST.parent / "demo" / "return-trace.csv"


def calibration():
    try:
        import calibration_workflow
    except ModuleNotFoundError as exc:
        if exc.name != "calibration_workflow":
            raise
        return None
    return calibration_workflow


def session_file():
    root = (
        os.environ.get("STS_STUDIO_HOME")
        or os.environ.get("LOCALAPPDATA")
        or Path.home() / ".local" / "share"
    )
    return Path(root) / "sts-studio" / "session.json"


def call_session(command, arguments=None):
    info = json.loads(session_file().read_text(encoding="utf8"))
    base = f"http://127.0.0.1:{int(info['port'])}"
    payload = json.dumps({"command": command, "arguments": arguments or {}}).encode()
    request = Request(
        base + "/api", data=payload, headers={"Content-Type": "application/json", "X-Studio-Key": info["key"]}
    )
    with urlopen(request, timeout=8) as response:
        return json.load(response)


def integer(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{name} must be an integer from {low} to {high}.")
    return value


class Session:
    def __init__(self):
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.serial = None
        self.port_name = ""
        self.baud = None
        self.devices = {}
        self.seen_ids = set()
        self.selected = None
        self.scanning = []
        self.error = ""
        self.details = {}
        self.output_sample = None
        self.source, self.name = "empty", ""
        self.trace = Trace(2048)
        self.revision = 0
        self.view = "monitor"
        self.failures = 0
        self.profile = None
        self.registers = None
        self.overview = {}
        self.next_overview = 0
        self.analysis = {}
        self.report_selection = report_selection.load(session_file().with_name("selected-report.json"))
        self.last_charted_run = self.report_selection.get("run_id") if self.report_selection.get("state") == "reset" else None
        self.joint = None
        self.maintenance = {"state": "idle"}
        self.relative_requests = set()
        self.updater = None
        if DEMO.is_file():
            self.recording("demo", DEMO.name, DEMO.read_text(encoding="utf8"))
        report_selection.restore(self, session_file().parent / "calibrations")
        self.worker = threading.Thread(target=self.poll, daemon=True)
        self.worker.start()

    def save_report_selection(self, value):
        report_selection.save(session_file().with_name("selected-report.json"), value)
        self.report_selection = value

    def remember_report(self, record, args):
        report_selection.remember(self, record, args)

    def recording(self, source, name, text):
        if self.serial:
            raise ValueError("Disconnect the live port before opening a recording.")
        trace = load_trace(text)
        self.source, self.name, self.trace = source, name, trace
        self.details, self.error = {}, ""
        self.revision += 1

    def disconnect(self):
        if self.serial:
            self.serial.close()
        self.serial = None
        self.port_name = ""
        self.baud = None
        self.devices.clear()
        self.seen_ids.clear()
        self.overview = {}
        self.next_overview = 0
        self.details = {}
        self.output_sample = None
        self.error = ""
        self.profile = None
        self.registers = None
        self.joint = None
        self.selected = None
        self.scanning.clear()
        if self.source == "live":
            self.source = "capture" if self.trace.count else "empty"
        self.revision += 1

    def close(self):
        self.closed.set()
        flow = calibration()
        if flow and flow.busy(self):
            worker = flow.cancel(self)
            if worker is not None:
                worker.join()
        if self.updater and self.updater.is_alive():
            self.updater.join()
        self.worker.join(timeout=2)
        with self.lock:
            self.disconnect()

    def poll(self):
        while not self.closed.wait(0.012 if self.scanning else 0.1):
            with self.lock:
                flow = calibration()
                if (
                    self.serial is None
                    or self.maintenance["state"] == "running"
                    or (flow and flow.busy(self))
                ):
                    continue
                try:
                    if self.scanning:
                        node = self.scanning.pop(0)
                        try:
                            self.devices[node] = device.probe(self.serial, node)
                            self.seen_ids.add(node)
                            if self.selected is None:
                                self.selected = node
                            self.revision += 1
                        except TimeoutError:
                            continue
                    elif self.selected is not None and self.failures < 3:
                        dev = self.devices[self.selected]
                        identity_changed = (self.overview.get("id") != dev["id"] or
                                            self.overview.get("uid") not in (None, dev.get("uid")))
                        if dev.get("model") == "9.3" and (identity_changed or
                                self.view == "monitor" and time.monotonic() >= self.next_overview):
                            self.refresh_overview()
                        row, self.details = device.sample(self.serial, dev)
                        if row is not None:
                            motion = self.details.get("kinematics", False if "kinematics_error" in self.details else None)
                            self.trace.append(row, native_motion=motion, output_zero=self.overview.get("output_zero"))
                        self.output_sample = (self.trace.capture_id, self.selected, time.monotonic())
                        self.failures = 0
                        self.error = ""
                except (OSError, ValueError) as exc:
                    self.error = str(exc)
                    self.failures += 1

    def refresh_overview(self):
        try:
            self.overview = overview.read(self.serial, self.devices[self.selected])
        except (ValueError, OSError) as exc:
            self.overview = {"id": self.selected, "error": str(exc)}
        self.next_overview = time.monotonic() + .65

    def actual_output_turns(self):
        if self.source != "live" or self.error or not self.output_sample:
            return None
        capture, node, sampled_at = self.output_sample
        if (capture != self.trace.capture_id or node != self.selected or node != self.overview.get("id")
                or time.monotonic() - sampled_at >= 2):
            return None
        axis = self.details.get("kinematics", {}).get("output", {})
        zero = self.overview.get("output_zero")
        phase, counts = axis.get("phase"), axis.get("counts")
        if zero is None or phase is None or counts is None or axis["epoch"] != 1:
            return None
        # The servo counts displacement from its first sample. Recover its
        # calibrated startup angle from a phase measured at exactly this count.
        startup = (phase - counts - zero) % 4096
        return (startup + counts) / 4096

    def update_progress(self, sent, total):
        with self.lock:
            self.maintenance.update(sent=sent, total=total)

    def start_update(self, command, args):
        if command == "servo_update":
            import servo_update as updater
        else:
            import adapter_update as updater
        job = uuid.uuid4().hex
        self.maintenance = {
            "state": "running",
            "job": job,
            "command": command,
            "target": args.get("id", args.get("port", "")),
        }

        def work():
            try:
                result = updater.execute(self, args)
            except Exception as error:
                with self.lock:
                    self.maintenance.update(state="interrupted", error=str(error))
            else:
                with self.lock:
                    self.maintenance.update(state="complete", result=result)
                    self.profile = self.registers = None

        self.updater = threading.Thread(target=work, daemon=False)
        self.updater.start()
        return {"job": job}

    def state(self, args):
        flow = calibration()
        run = flow.status(self) if flow else {"state":"unavailable"}
        with self.lock:
            finished = run.get("state") in ("completed","rejected","failed","stopped")
            if (finished and self.view=="calibration" and run.get("run_id") and
                    not (flow and flow.busy(self)) and
                    self.last_charted_run!=run["run_id"] and self.analysis.get("state")!="running" and
                    (self.selected is None or self.devices.get(self.selected,{}).get("uid")==run.get("uid"))):
                import calibration_replay
                try:
                    calibration_replay.execute(self,"archive_open",{"run_id":run["run_id"]},session_file().parent/"calibrations")
                except ValueError:
                    pass  # A run that stopped before writing a result has no archive.
                self.last_charted_run=run["run_id"]
            analysis = self.analysis
            selected_uid = self.devices.get(self.selected, {}).get("uid")
            if analysis.get("archive") and self.selected is not None and analysis["archive"].get("uid") != selected_uid:
                analysis = {}  # A saved report is evidence for its physical UID only.
            token = [analysis.get("run_id"), analysis.get("state")]
            live = self.view=="calibration" and flow and flow.busy(self)
            if analysis and (args.get("known_analysis")==token or (live and not args.get("include_analysis"))):
                analysis = {k:analysis[k] for k in ("run_id","state","method","error","archive","restoring") if k in analysis}
                analysis["deferred"] = True
            if live and args.get("compact"):
                run = {k:v for k,v in run.items() if k!="metrics"}
            trace = self.trace.snapshot()
            telemetry_fresh = bool(self.serial is not None and self.source == 'live' and not self.error and
                self.output_sample and self.output_sample[:2] == (self.trace.capture_id, self.selected) and
                time.monotonic() - self.output_sample[2] < 2)
            result = dict(
                source=self.source,
                telemetry_fresh=telemetry_fresh,
                routed_moves=True,
                actual_output_turns=self.actual_output_turns(),
                relative_turn_moves=True,
                name=self.name,
                view=self.view,
                port=self.port_name,
                baud=self.baud,
                devices=list(self.devices.values()),
                selected=self.selected,
                scanning=len(self.scanning),
                error=self.error,
                details=self.details,
                revision=self.revision,
                profile=self.profile,
                registers=self.registers,
                overview=self.overview if self.overview.get("id")==self.selected else {},
                joint=self.joint,
                maintenance=self.maintenance,
                analysis=analysis,
                report_selection=self.report_selection,
                calibration=run,
            )
        # Chart reduction may examine every retained sample. It must not hold
        # the same lock used to renew an active device command.
        result["trace"] = trace.view(0 if live and args.get("compact") else 2048,
                                     last_seconds=30 if args.get("chart_window") else None)
        return result

    def run(self, command, args):
        if command == "state":
            return self.state(args)
        if command == "ports":
            # Opening the workspace refreshes OS discovery even during calibration.
            # Listing port names does not use the selected serial connection.
            return {"ports": device.ports()}
        if command in ("calibration_stop", "calibration_status","calibrate_load_confirm","calibrate_step"):
            flow = calibration()
            if flow is None:
                raise ValueError("Calibration workspace unavailable.")
            # Cancellation must reach the worker even while a bounded serial
            # transaction holds the port. The worker confirms torque release.
            return flow.execute(self, command, args)
        if command == "archive_list":
            from calibration_archive import list_runs
            with self.lock:
                node = self.selected
                uid = self.devices.get(node, {}).get("uid")
            return {"runs": list_runs(session_file().parent/"calibrations", node, uid,
                                      include_stage_results=True)}
        if command == "export":
            with self.lock:
                trace = self.trace.snapshot()
            return {"csv": trace.csv()}
        with self.lock:
            flow = calibration()
            if command == "view":
                name = args.get("name")
                if name == "control":
                    name = "devices"
                if name not in ("monitor", "devices", "calibration", "maintenance"):
                    raise ValueError("Choose a workspace view.")
                self.view = name
                return {"view": name}
            if command == "archive_reset":
                if flow and flow.busy(self):
                    raise ValueError("Wait for the current calibration to finish before resetting its view.")
                uid = self.devices.get(self.selected, {}).get("uid") if self.selected is not None else (
                    self.analysis.get("archive", {}).get("uid") or self.report_selection.get("uid"))
                if not uid or uid != args.get("uid"):
                    raise ValueError("Reset must identify the selected physical servo or offline report.")
                current = flow.status(self) if flow else {}
                run_id = current.get("run_id") if current.get("uid") == uid else None
                self.save_report_selection(dict(version=1, state="reset", uid=uid, run_id=run_id))
                self.analysis = {}
                self.last_charted_run = run_id
                self.revision += 1
                return self.report_selection
            if command == "archive_open":
                import calibration_replay
                if flow and flow.busy(self):
                    raise ValueError("Wait for the current calibration to finish before analyzing another recording.")
                result = calibration_replay.execute(self, command, args, session_file().parent/"calibrations")
                current = flow.status(self) if flow else {}
                if current.get("state") in ("completed","rejected","failed","stopped"):
                    self.last_charted_run=current.get("run_id")
                self.view = "calibration"
                return result
            if self.maintenance["state"] == "running":
                raise ValueError("Firmware update owns this port.")
            if (
                flow
                and flow.busy(self)
                and command not in ("calibration_status", "calibration_stop", "calibrate")
            ):
                raise ValueError("A calibration is active. Stop it before changing the device or session.")
            if flow and command in flow.COMMANDS:
                result = flow.execute(self, command, args)
                self.view = "calibration"
                if command.startswith("joint_"):
                    self.joint = flow.execute(self, "joint_status", {"id": args["id"]})
                return result
            if command == "calibration_reset":
                if self.devices.get(self.selected,{}).get('source_firmware'):
                    import servoproject_calibration
                    result=servoproject_calibration.execute(self,'calibration_reset',args)
                    self.view='calibration'
                    return result  # The worker reports completion only after the real neutral profile readback.
                from calibration_reset import execute
                result=execute(self,args,session_file().parent/"calibration-resets")
                # A disconnected or ambiguous transaction preserves the old
                # report. Only exact device readback starts a fresh UI chain.
                self.profile=result["profile"]
                current=flow.status(self) if flow else {}
                run_id=current.get("run_id") if current.get("uid")==args["uid"] else None
                self.save_report_selection(dict(version=1,state="reset",uid=args["uid"],run_id=run_id))
                self.analysis={}
                self.last_charted_run=run_id
                self.revision+=1
                self.view="calibration"
                return result
            if command in ("analysis_import", "analysis_demo"):
                import calibration_replay

                result = calibration_replay.execute(self, command, args)
                self.save_report_selection({})
                current = flow.status(self) if flow else {}
                if current.get("state") in ("completed","rejected","failed","stopped"):
                    self.last_charted_run=current.get("run_id")
                self.view = "calibration"
                return result
            if command == "controller_status":
                import controller_settings
                return controller_settings.read(self, args.get("id"))
            if command == "encoder_status":
                node = integer(args.get("id"), 0, 253, "ID")
                selected = self.devices.get(node, {})
                if (self.serial is None or self.scanning or node != self.selected
                        or selected.get("timed") != 2):
                    raise ValueError("Select a servo with timestamped dual-encoder feedback.")
                from as5600_trial import PACKET, decode, fresh
                diagnostic = None
                if selected.get("as5600_diagnostics"):
                    deadline = time.monotonic() + .25
                    while True:
                        diagnostic = decode(device.read_registers(self.serial, node, 0xAB, PACKET.size))
                        if fresh(diagnostic) or time.monotonic() >= deadline:
                            break
                        time.sleep(.004)
                    diagnostic["fresh"] = bool(fresh(diagnostic))
                raw = device.read_registers(self.serial, node, 0xA1, 70)
                (now, motor_tick, rotor, output_tick, angle), errors = device.decode_snapshot(raw)
                return dict(id=node, uid=selected.get("uid"), tick=now, motor_tick=motor_tick, motor_unwrapped=rotor,
                            output_tick=output_tick, output_raw=angle, as5600=diagnostic, **errors)
            relative_turns = command == "move_routed" and args.get("route") == "turns"
            if relative_turns or (command == "drive_set" and args.get("mode") == 3):
                key = args.get("request_id")
                if not isinstance(key, str) or not 8 <= len(key) <= 128:
                    raise ValueError("Give each relative move a unique request ID.")
                if relative_turns:
                    try:
                        key = uuid.UUID(key)
                    except ValueError:
                        raise ValueError("Give each turns command a unique request UUID.") from None
                if key in self.relative_requests:
                    raise ValueError("This relative move was already requested. Read its state before issuing another.")
                # A failed reply can follow an accepted physical move. Consume the ID before writing.
                self.relative_requests.add(key)
            if command in ("overview_status","operating_mode_set","control_loop_set","drive_arm","drive_set"):
                try:
                    result = overview.execute(self, command, args)
                except (OSError, ValueError) as exc:
                    if self.selected == args.get("id"):
                        self.overview = {"id": self.selected, "error": str(exc)}
                        self.next_overview = 0
                    raise
                if command in ("drive_arm", "drive_set"):
                    self.refresh_overview()
                else:
                    self.overview = result
                    self.next_overview = time.monotonic() + .65
                self.revision+=1
                return result
            if command in controls.COMMANDS:
                try:
                    result = controls.execute(self, command, args)
                except (OSError, ValueError) as exc:
                    if self.selected == args.get("id") and command != "registers":
                        self.registers = None
                        self.overview = {"id": self.selected, "error": str(exc)}
                        self.next_overview = 0
                    raise
                if args.get("keep_view") is not True:
                    self.view = "devices" if command in ("registers", "register_set") else "monitor"
                if command == "registers":
                    self.registers = result
                elif self.view == "monitor":
                    self.registers = None
                    self.refresh_overview()
                else:
                    if command == "register_set":
                        self.overview = {}  # Re-read the coordinate frame before the next sample.
                    self.registers = controls.execute(self, "registers", {"id": args["id"]})
                self.revision += 1
                return result
            if command == "servo_id_set":
                result=controls.change_servo_id(self,args)
                self.view="devices"
                return result
            if command in ("servo_update", "adapter_update"):
                self.view = "maintenance"
                return self.start_update(command, args)
            if command == "adapter_info":
                import adapter_update

                return adapter_update.info(self, args)
            if command == "disconnect":
                self.disconnect()
            elif command == "connect":
                if self.serial:
                    raise ValueError("Disconnect the current port first.")
                baud = integer(args.get("baud", 1_000_000), 9600, 3_000_000, "Baud")
                node = integer(args.get("id", 1), 0, 253, "ID")
                name = args.get("port")
                self.serial = device.open_port(name, baud)
                self.port_name, self.baud = name, baud
                self.devices.clear()
                self.profile = None
                self.registers = None
                self.selected, self.scanning = None, [node]
                self.trace, self.details = Trace(2048), {}
                self.source, self.name, self.error, self.failures = "live", "Live capture", "", 0
            elif command == "scan":
                if not self.serial:
                    raise ValueError("Connect a serial port first.")
                first = integer(args.get("first", 0), 0, 253, "First ID")
                last = integer(args.get("last", 253), first, 253, "Last ID")
                self.scanning = list(range(first, last + 1))
                self.devices.clear()
                self.profile = None
                self.registers = None
                self.joint = None
                self.selected, self.trace, self.details = None, Trace(2048), {}
                self.overview = {}
                self.error, self.failures = "", 0
            elif command == "select":
                node = integer(args.get("id"), 0, 253, "ID")
                if node not in self.devices:
                    raise ValueError("Select a detected ID.")
                if node != self.selected:
                    self.trace, self.details = Trace(2048), {}
                    self.profile = None
                    self.registers = None
                    self.joint = None
                self.selected, self.error, self.failures = node, "", 0
            elif command == "demo":
                self.recording("demo", DEMO.name, DEMO.read_text(encoding="utf8"))
                self.view = "monitor"
            elif command == "import":
                name, value = args.get("name"), args.get("csv")
                if not isinstance(name, str) or not 1 <= len(name) <= 255 or not isinstance(value, str):
                    raise ValueError("Provide a file name and CSV text.")
                self.recording("file", Path(name).name, value)
                self.view = "monitor"
            elif isinstance(command, str) and command.startswith("profile_"):
                import profile_transactions

                if command not in profile_transactions.COMMANDS:
                    raise ValueError("Unknown profile operation.")
                self.profile = profile_transactions.execute(self, command, args)
                self.view = "calibration"
                self.revision += 1
                return self.profile
            else:
                raise ValueError("Unknown workspace command.")
            self.revision += 1
            return {"ok": True}


class StudioHTTPServer(ThreadingHTTPServer):
    # Browsers open several sockets at once for scripts, styles and polling.
    # The five-slot default on Windows can refuse an asset during a refresh.
    request_queue_size = 64


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, status, data, content="application/json"):
        body = (
            data
            if isinstance(data, bytes)
            else json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        )
        self.send_response(status)
        self.send_header("Content-Type", content)
        self.send_header("Content-Length", len(body))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; connect-src 'self'; object-src 'none'; frame-ancestors 'none'",
        )
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def local(self):
        address = f"127.0.0.1:{self.server.server_port}"
        return (
            self.headers.get("Host") == address
            and self.headers.get("Origin", "http://" + address) == "http://" + address
        )

    def do_GET(self):
        if not self.local():
            return self.reply(403, {"error": "Local workspace required."})
        path = urlsplit(self.path).path
        if path.startswith('/calibration-plots/'):
            if not secrets.compare_digest(self.headers.get('X-Studio-Key', ''), self.server.key):
                return self.reply(403, {'error': 'Open the workspace using its local launcher.'})
            from calibration_plot_artifacts import read_bytes
            try:
                body = read_bytes(path.removeprefix('/calibration-plots/'),
                                  root=getattr(self.server, 'plot_artifact_root', None))
            except FileNotFoundError:
                return self.reply(404, {'error': 'Recorded plots are unavailable.'})
            except (ValueError, OSError):
                return self.reply(400, {'error': 'Recorded plots could not be verified.'})
            # Already encoded by the analysis process. No session.run(),
            # device lock, JSON decoding or expensive re-encoding here.
            return self.reply(200, body)
        files = {
            "/": ("index.html", "text/html; charset=utf-8"),
            "/studio.css": ("studio.css", "text/css"),
            "/studio.js": ("studio.js", "text/javascript"),
            "/workspace.css": ("workspace.css", "text/css"),
            "/workspace.js": ("workspace.js", "text/javascript"),
            "/calibration-guide.js": ("calibration-guide.js", "text/javascript"),
            "/shaft-chart.js": ("shaft-chart.js", "text/javascript"),
            "/overview.js": ("overview.js", "text/javascript"),
            "/overview.css": ("overview.css", "text/css"),
            "/controller-settings.js": ("controller-settings.js", "text/javascript"),
            "/assets/servoproject/cascade-control-loop.png": ("assets/servoproject/cascade-control-loop.png", "image/png"),
            "/assets/servoproject/full-control-loop.png": ("assets/servoproject/full-control-loop.png", "image/png"),
            "/assets/fixture-drum.svg": ("assets/fixture-drum.svg", "image/svg+xml"),
            "/assets/fixture-lever.svg": ("assets/fixture-lever.svg", "image/svg+xml"),
            "/assets/fixture-clamped.svg": ("assets/fixture-clamped.svg", "image/svg+xml"),
        }
        item = files.get(urlsplit(self.path).path)
        if not item:
            return self.reply(404, {"error": "Missing resource."})
        content = (HOST / "static" / item[0]).read_bytes()
        if item[0] == "index.html":
            content = content.replace(b"{{STUDIO_BUILD}}", STUDIO_BUILD.encode("utf-8"))
        self.reply(200, content, item[1])

    def do_POST(self):
        if (
            not self.local()
            or self.path != "/api"
            or not secrets.compare_digest(self.headers.get("X-Studio-Key", ""), self.server.key)
        ):
            return self.reply(403, {"error": "Open the workspace using its local launcher."})
        try:
            size = int(self.headers.get("Content-Length", "-1"))
            if not 0 <= size <= 7 * 1024 * 1024:
                return self.reply(413, {"error": "Request too large."})
            request = json.loads(self.rfile.read(size))
            if not isinstance(request, dict) or not isinstance(request.get("arguments", {}), dict):
                raise ValueError("Invalid command arguments.")
            value = self.server.session.run(request.get("command"), request.get("arguments", {}))
        except (ValueError, OSError, TypeError) as error:
            return self.reply(400, {"error": str(error)})
        except Exception:
            logging.exception("Studio could not finish its local API request")
            return self.reply(500, {"error": "Studio could not finish the request. Check the current device state."})
        try:
            body = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
        except (ValueError, TypeError, OverflowError):
            logging.exception("Studio could not encode its local API response")
            return self.reply(500, {"error": "Studio could not display the current data. Check the calibration report."})
        self.reply(200, body)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    path = session_file()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    try:
        running = json.loads(path.read_text(encoding="utf8"))
        call_session("ports")
    except (OSError, ValueError, KeyError):
        running = None
    if running:
        if not args.no_browser:
            webbrowser.open(f"http://127.0.0.1:{running['port']}/#{running['key']}")
        print("The workspace is already running.", flush=True)
        return
    server = StudioHTTPServer(("127.0.0.1", args.port), Handler)
    server.key = secrets.token_urlsafe()
    server.session = Session()
    info = dict(port=server.server_port, key=server.key)
    tmp = path.with_name(f"session-{os.getpid()}.tmp")
    with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
        json.dump(info, f)
    tmp.replace(path)
    try:
        if not args.no_browser:
            webbrowser.open(f"http://127.0.0.1:{server.server_port}/#{server.key}")
        print(f"STS Studio listening on 127.0.0.1:{server.server_port}", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        server.session.close()
        if path.exists() and json.loads(path.read_text()) == info:
            path.unlink()


if __name__ == "__main__":
    main()
