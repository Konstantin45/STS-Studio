"""Update one physically isolated GD32F130F6 servo over a native TTL port."""
import base64
import binascii
import hashlib
import json
import sys
import time
from pathlib import Path

try:
    from .device import probe, read_registers
except ImportError:
    from device import probe, read_registers


class MissingFinalAck(OSError):
    """The last complete block reached the port, but its reply was lost."""
    def __init__(self, acknowledged):
        super().__init__("Missing final loader acknowledgement.")
        self.acknowledged = acknowledged


class LoaderEntryFailed(OSError):
    """RESET/preamble failed; BEGIN was never sent and the handoff is quiet."""
    phase = 'loader_entry'
    begin_sent = False
    erase_started = False
    quiet_seconds = 10.1

    def __init__(self, cause, *, quiet=True):
        self.quiet_seconds=10.1 if quiet else 0
        handoff=('Completed 10.1 seconds without host traffic for the adapter handoff. ' if quiet else
                 'Streaming adapter bus-speed restoration was requested. ')
        super().__init__('Loader entry failed before BEGIN; no erase or programming command was sent. '
                         +handoff+'MCU identity remains unverified; no RESET or install was replayed. '+str(cause))


def _quiet_handoff():
    # C3 Magic mode exits only after 10 s without host bytes, not after restoring the PC baud.
    deadline = time.monotonic()+LoaderEntryFailed.quiet_seconds
    while (remaining := deadline-time.monotonic()) > 0:
        try:time.sleep(remaining)
        except KeyboardInterrupt:pass  # Complete port cleanup before propagating the failure.


def _persistent(port, node):
    return {start+i: value for start, size in ((4, 36), (78, 9))
            for i, value in enumerate(read_registers(port, node, start, size))}


def _check_target_profile(build_id, digest, archive):
    ledger = Path(__file__).resolve().parents[1] / "firmware" / "released-identities.json"
    releases = json.loads(ledger.read_text(encoding="utf8"))
    target = None
    for entry in releases:
        encoded = entry["artifacts"]["sts3215-f6p6.enc"]
        if entry["build_id"] == build_id or encoded == digest:
            if entry["build_id"] != build_id or encoded != digest:
                raise ValueError("Use the encoded .enc image and build ID from the same firmware release.")
            target = entry
            break
    if not archive:
        return
    payload = bytes.fromhex(archive["payload_hex"])
    schema = payload[0]
    if target is None:
        if schema >= 3:
            raise ValueError(f"Target support for the active schema {schema} is unknown. Choose a registered build "
                             "or save the profile and explicitly convert it to a compatible schema first.")
        return
    maximum = target["max_profile_schema"]
    if schema > maximum:
        raise ValueError(f"Firmware {target['version']} supports profiles through schema {maximum}. "
                         f"Save the active schema {schema} profile, then restore it as schema {maximum}.")
    if schema >= 2 and payload[269] and not target.get("as5600_hyst1"):
        raise ValueError("This firmware cannot load the active AS5600 hysteresis preference. "
                         "Save the profile and disable that preference before installation.")


def frames(image):
    if not image or len(image) > 0x6800 or len(image) % 16:
        raise ValueError("Image does not fit the STS3215 F6 application partition.")
    for offset in range(0, len(image), 64):
        seq = (offset // 64 + 1) & 255
        data = bytes((seq, seq ^ 255, 1)) + image[offset:offset+64].ljust(64, b'\xff')
        yield data + binascii.crc_hqx(data[:64], 0).to_bytes(2, 'big') + bytes(
            (4 if offset+64 >= len(image) else 6,))


def transfer(port, node, image, progress=None):
    """Exclusive port owner until success or completed pre-BEGIN quiet handoff.

    Streaming adapters receive explicit local bus-speed commands. Other ports
    retain the legacy quiet handoff. A sent BEGIN remains an uncertain write.
    """
    context=dict(phase='validation',begin_sent=False,acknowledged_blocks=0,total_blocks=None,block=None,reply_hex='')
    try:return _transfer(port,node,image,progress,context)
    except BaseException as error:
        error.transfer_context=dict(context)
        error.add_note('Loader transfer: '+', '.join(f'{key}={value!r}' for key,value in context.items()))
        raise


def _transfer(port,node,image,progress,context):
    packets = list(frames(image))
    context.update(phase='adapter_discovery',total_blocks=len(packets))
    from adapter_update import _identity, _maintenance_port, set_bus_baud
    if hasattr(port,'send_break') and getattr(port,'sts_stream_adapter',None) is None:
        with _maintenance_port(port):
            try:_identity(port)
            except ValueError:
                if getattr(port,'sts_stream_adapter',False):raise
                port.sts_stream_adapter=False
    stream=getattr(port,'sts_stream_adapter',False)
    if stream and port.baudrate!=1000000:
        raise ValueError('The streaming adapter host link stays at 1 Mbps.')
    old_baud, old_timeout = port.baudrate, port.timeout
    reset_attempted = begin_sent = False

    def send(data):
        if port.write(data) != len(data):
            raise OSError("Incomplete firmware frame.")

    echo = None
    def reply_bytes(count):
        raw=port.read(count)
        context['reply_hex']+=raw.hex()
        return raw

    def ack(data, final=False):
        nonlocal echo
        for _ in range(4):
            context['reply_hex']=''
            port.reset_input_buffer()
            send(data)
            reply = reply_bytes(1)
            if echo is None:
                # The first preamble byte cannot be an ACK or NAK. Discover
                # echo here, before block sequence 6 can masquerade as an ACK.
                echo = reply == data[:1]
            if echo:
                if reply != data[:1] or reply_bytes(len(data)-1) != data[1:]:
                    if final:
                        raise MissingFinalAck(len(packets)-1)
                    raise OSError("Loader transmit echo is incomplete. Keep the servo isolated.")
                reply = reply_bytes(1)
            if reply == b'\x06':
                return
            if reply != b'\x15':
                if final:
                    raise MissingFinalAck(len(packets)-1)
                raise OSError("Loader acknowledgement lost. Keep the servo isolated.")
        raise OSError("The loader rejected a firmware frame four times.")

    try:
        context['phase']='reset'
        port.timeout = .025
        body = bytes((node, 2, 8))
        reset_attempted = True
        send(b'\xff\xff' + body + bytes((~sum(body) & 255,)))
        reset_sent = time.monotonic()
        # New images ACK RESET; old images reset silently. Drain either ACK/echo
        # without spending the old 200 ms delay before this loader's preamble.
        reply_bytes(12)
        time.sleep(max(0, .030 - (time.monotonic() - reset_sent)))
        context.update(phase='loader_baud',reply_hex='')
        if stream:set_bus_baud(port,500000)
        else:port.baudrate = 500000
        time.sleep(.010)
        port.timeout = .7
        context['phase']='preamble'
        ack(b'1fBVA')
        begin_sent = True
        context.update(phase='begin',begin_sent=True)
        ack(b'\x01')
        for index, packet in enumerate(packets,1):
            context.update(phase='block',block=index)
            ack(packet, final=index==len(packets))
            context['acknowledged_blocks']=index
            if progress:
                context['phase']='progress'
                progress(index,len(packets))
            time.sleep(.002)
    except BaseException as error:
        if reset_attempted and not begin_sent:
            if not stream:_quiet_handoff()
            if isinstance(error, Exception):
                raise LoaderEntryFailed(error,quiet=not stream) from error
        raise
    finally:
        if sys.exception() is None:context['phase']='restore'
        try:
            if stream and reset_attempted:
                original=sys.exception()
                try:set_bus_baud(port,1000000)
                except Exception as restore:
                    if original is None:raise
                    original.add_note('Adapter bus-speed restoration failed: '+str(restore))
        finally:port.baudrate, port.timeout = old_baud, old_timeout
    return len(packets)


def execute(session, args):
    node = args.get("id")
    if (type(node) is not int or session.selected != node or session.serial is None or
            args.get("physically_isolated") is not True or set(session.devices) != {node} or session.scanning):
        raise ValueError("Connect one physically isolated servo and select its ID.")
    if args.get("board") != "STS3215-GD32F130F6":
        raise ValueError("Confirm the target board and MCU before updating.")
    old = probe(session.serial, node)
    if old["model"] != "9.3" or old.get("board", 1) != 1:
        raise ValueError("Unexpected model or board.")
    if read_registers(session.serial, node, 40, 1) != b"\x00":
        raise ValueError("Release torque before firmware installation.")
    if session.devices[node].get("uid") and session.devices[node]["uid"] != old.get("uid"):
        raise ValueError("Selected servo UID changed since discovery.")
    if old.get("caps") and (old["flash_kib"],old["ram_kib"])!=(32,4):
        raise ValueError("Servo memory does not match the selected 32 KiB / 4 KiB target.")
    image = base64.b64decode(args.get("image_base64", ""), validate=True)
    digest = hashlib.sha256(image).hexdigest()
    if args.get("sha256") != digest:
        raise ValueError("Image SHA-256 does not match the release manifest.")
    build_id = args.get("build_id","")
    if len(build_id) != 32 or any(c not in "0123456789abcdef" for c in build_id):
        raise ValueError("Select the release manifest containing its 128-bit build identifier.")
    previous_settings = _persistent(session.serial, node)
    if old.get("caps"):
        try:
            installed = read_registers(session.serial, node, 0xA6, 32)
        except (ValueError, TimeoutError):
            installed = b""
        if installed[:4] == b'SF\x01\0' and installed[16:].hex() == build_id:
            return dict(id=node, acknowledged_blocks=0, build_id=build_id, device=old,
                        already_installed=True, torque_released=True)
    archive = None
    if old.get("caps", 0) & 2:
        from profile_transactions import execute as profile
        archive = profile(session, "profile_read", {"id": node})
        if args.get("archived_generation") != archive["generation"] or args.get("archived_crc32") != archive["crc32"]:
            raise ValueError("Save the active profile before replacing the servo firmware.")
    _check_target_profile(build_id, digest, archive)
    confirmed_final = True
    try:
        blocks = transfer(session.serial, node, image, getattr(session, "update_progress", None))
    except MissingFinalAck as lost:
        blocks = lost.acknowledged
        confirmed_final = False
    deadline = time.monotonic()+5
    while True:
        try:
            new = probe(session.serial, node)
            installed = read_registers(session.serial, node, 0xA6, 32)
            if installed[:4] == b'SF\x01\0' and installed[16:].hex() == build_id:
                break
            raise ValueError("Firmware build ID mismatch.")
        except (ValueError, OSError):
            if time.monotonic() >= deadline:
                raise OSError("Servo firmware build and identity could not be verified after transfer. Keep the target isolated.")
            time.sleep(.1)
    if (new['model'] != old['model'] or (old.get('uid') and old['uid'] != new.get('uid')) or
            read_registers(session.serial, node, 40, 1) != b'\x00'):
        raise ValueError("Post-update identity or torque-release verification failed.")
    if new.get("board") != 1 or (new.get("flash_kib"),new.get("ram_kib")) != (32,4):
        raise ValueError("Updated firmware did not report the expected board and memory.")
    after_settings = _persistent(session.serial, node)
    changed = [str(i) for i in previous_settings if previous_settings[i] != after_settings[i]]
    if changed:
        raise ValueError("Firmware installed. Persistent STS settings differ at registers " + ", ".join(changed))
    session.devices[node] = new
    session.failures = 0
    session.revision += 1
    profile_ok = None
    if archive and new.get("caps", 0) & 2:
        after = profile(session, "profile_read", {"id":node})
        profile_ok = archive["payload_hex"] == after["payload_hex"]
    if archive and not profile_ok:
        raise ValueError("Firmware installed. Active calibration did not match the pre-update archive.")
    return dict(id=node, acknowledged_blocks=blocks, transmitted_sha256=digest, build_id=build_id, device=new,
                final_acknowledged=confirmed_final, persistent_bytes_verified=len(after_settings),
                torque_released=True, previous_profile_preserved=profile_ok)
