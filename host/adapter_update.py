"""Explicit local adapter maintenance on an otherwise transparent serial port."""
import base64
from contextlib import contextmanager
import hashlib
import re
import time

from device import read_registers

BAUD = 1_000_000
INFO = b"STS-ADAPTER-INFO\n"
IDENTITY = re.compile(rb"STS-ADAPTER ([A-Za-z0-9_.-]+) ([A-Za-z0-9_.+-]+) ([0-9A-Fa-f]{64})")


def _released(session):
    if session.serial is None or session.scanning:
        raise ValueError("Connect the adapter and let discovery finish before maintenance.")
    nodes = sorted(set(session.devices) | set(getattr(session, "seen_ids", ())))
    for node in nodes:
        if read_registers(session.serial, node, 40, 1) != b"\x00":
            raise ValueError(f"Release torque on servo {node} before adapter maintenance.")
    return nodes


@contextmanager
def _maintenance_port(port):
    baud, timeout = port.baudrate, port.timeout
    try:
        port.baudrate = BAUD
        port.timeout = 1.0
        yield port
    finally:
        port.baudrate, port.timeout = baud, timeout


def _send(port, data):
    if port.write(data) != len(data):
        raise OSError("Incomplete adapter maintenance request.")
    port.flush()


def _identity(port):
    port.reset_input_buffer()
    _send(port, INFO)
    line = port.read_until(b"\n", 200)
    match = IDENTITY.fullmatch(line.rstrip(b"\r\n")) if line.endswith(b"\n") else None
    if not match:
        raise ValueError("The selected port did not report a supported adapter identity.")
    target, version, digest = (value.decode("ascii") for value in match.groups())
    return dict(target=target, version=version, sha256=digest.lower())


def info(session, args):
    _released(session)
    with _maintenance_port(session.serial) as port:
        return _identity(port)


def execute(session, args):
    if args.get("target") != "usb-ttl-v1" or not isinstance(args.get("version"), str) or not re.fullmatch(
            r"[A-Za-z0-9_.+-]{1,64}", args["version"]):
        raise ValueError("Select the target adapter and its release version.")
    image = base64.b64decode(args.get("image_base64", ""), validate=True)
    digest = hashlib.sha256(image).hexdigest()
    if not image or args.get("sha256") != digest:
        raise ValueError("Adapter image does not match its release SHA-256.")
    expected = dict(target=args["target"], version=args["version"], sha256=digest)
    nodes = _released(session)
    with _maintenance_port(session.serial) as port:
        before = _identity(port)
        if before["target"] != expected["target"]:
            raise ValueError("The connected adapter does not match the selected firmware target.")
        if before == expected:
            return dict(**before, transferred_bytes=0, released_servos=nodes)
        port.timeout = 8.0
        _send(port, f"STS-ADAPTER-UPDATE {len(image)} {digest}\n".encode("ascii"))
        if port.read_until(b"\n", 120) not in (b"READY\n", b"READY\r\n"):
            raise OSError("The adapter did not enter update mode.")
        for offset in range(0, len(image), 1024):
            part = image[offset:offset + 1024]
            _send(port, part)
            if port.read(1) != b"\x06":
                raise OSError(f"Adapter acknowledgement lost after {offset} confirmed bytes. Transfer stopped.")
            session.update_progress(offset + len(part), len(image))
        if port.read_until(b"\n", 120) not in (b"VERIFIED\n", b"VERIFIED\r\n"):
            raise OSError("Adapter completion status missing. Reconnect and inspect its identity before retrying.")
        port.timeout = .35
        deadline = time.monotonic() + 14.0
        while time.monotonic() < deadline:
            try:
                after = _identity(port)
            except (OSError, ValueError):
                time.sleep(.15)
                continue
            if after == expected:
                break
            if after != before:
                raise ValueError("Adapter target, version or digest differs after restart.")
            time.sleep(.15)
        else:
            raise OSError("Adapter image transfer ended. Installed version and digest could not be confirmed.")
    _released(session)
    return dict(**after, transferred_bytes=len(image), released_servos=nodes)
