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


def _control(port, *, optional=False):
    """BREAK selects adapter management without interpreting servo bytes."""
    if not hasattr(port, 'send_break'):
        if optional:return False
        raise OSError('This port cannot enter streaming adapter control.')
    port.reset_input_buffer()
    timeout=port.timeout
    try:
        port.timeout=.15
        line=b''
        if not getattr(port,'sts_synthetic_break',False):
            port.send_break(.002)
            line=port.read_until(b'\n',120)
        if not line and getattr(port,'baudrate',None)==BAUD:
            # Some CP210x drivers accept SetCommBreak without driving TX low.
            # One slow zero makes a real BREAK at the adapter's fixed 1 Mbps.
            try:
                port.baudrate=9600
                _send(port,b'\0')
                port.flush()  # Finish the slow byte before restoring the UART clock.
            finally:port.baudrate=BAUD
            port.timeout=.4
            line=port.read_until(b'\n',120)
            if line.rstrip(b'\r\n')==b'STS-CONTROL':port.sts_synthetic_break=True
    finally:port.timeout=timeout
    if line.rstrip(b'\r\n')==b'STS-CONTROL':return True
    if optional and not line:return False
    raise OSError('Adapter control was not accepted: '+repr(line))


def _management_send(port,data):
    if getattr(port,'sts_stream_adapter',False):_control(port)
    _send(port,data)


def set_bus_baud(port,baud):
    if baud not in (500000,1000000) or not getattr(port,'sts_stream_adapter',False):
        raise ValueError('Explicit bus speed requires the streaming adapter.')
    timeout=port.timeout
    try:
        port.timeout=.3
        _management_send(port,f'STS-ADAPTER-BAUD {baud}\n'.encode('ascii'))
        if port.read_until(b'\n',120).rstrip(b'\r\n')!=f'STS-BAUD {baud}'.encode('ascii'):
            raise OSError('Adapter bus speed was not confirmed.')
    finally:port.timeout=timeout


def _identity(port):
    port.reset_input_buffer()
    stream=getattr(port,'sts_stream_adapter',None)
    if stream is None:stream=_control(port,optional=True)
    elif stream:_control(port)
    port.sts_stream_adapter=stream
    _send(port, INFO)
    line = port.read_until(b"\n", 200)
    match = IDENTITY.fullmatch(line.rstrip(b"\r\n")) if line.endswith(b"\n") else None
    if not match:
        raise ValueError("The selected port did not report a supported adapter identity.")
    target, version, digest = (value.decode("ascii") for value in match.groups())
    if stream != (target=='stream-v1'):
        raise ValueError('Adapter identity and control transport disagree.')
    port.sts_stream_adapter=stream
    return dict(target=target, version=version, sha256=digest.lower())


def info(session, args):
    _released(session)
    with _maintenance_port(session.serial) as port:
        return _identity(port)


def execute(session, args):
    if args.get("target") not in ("usb-ttl-v1","stream-v1") or not isinstance(args.get("version"), str) or not re.fullmatch(
            r"[A-Za-z0-9_.+-]{1,64}", args["version"]):
        raise ValueError("Select the target adapter and its release version.")
    if args['target']=='stream-v1' and getattr(session.serial,'baudrate',None)!=BAUD:
        raise ValueError('Connect at 1 Mbps before installing the streaming adapter.')
    image = base64.b64decode(args.get("image_base64", ""), validate=True)
    digest = hashlib.sha256(image).hexdigest()
    if not image or args.get("sha256") != digest:
        raise ValueError("Adapter image does not match its release SHA-256.")
    expected = dict(target=args["target"], version=args["version"], sha256=digest)
    nodes = _released(session)
    with _maintenance_port(session.serial) as port:
        before = _identity(port)
        if before["target"] not in ("usb-ttl-v1","stream-v1"):
            raise ValueError("The connected adapter does not match the selected firmware target.")
        if before == expected:
            return dict(**before, transferred_bytes=0, released_servos=nodes)
        port.timeout = 8.0
        _management_send(port, f"STS-ADAPTER-UPDATE {len(image)} {digest}\n".encode("ascii"))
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
        port.sts_stream_adapter=expected['target']=='stream-v1'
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
