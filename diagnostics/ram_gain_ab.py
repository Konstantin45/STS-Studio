"""Released-only RAM gain override for the shared bounded holding collector."""
from contextlib import contextmanager
import struct
import zlib

import device
import measurement_profile
import profile_transactions as profiles

BASELINE = bytes((1, 6, 12, 5, 12, 100))
CANDIDATE = bytes((1, 6, 24, 5, 12, 100))


def verify_runtime(run, read, settings):
    """Saved profile identity and live override are deliberately separate."""
    px = read(0xA7, 16)
    df = read(0xA0, 40)
    mp = read(0xA8, 24)
    if (len(px) != 16 or px[:4] != b'PX\1\0'
            or struct.unpack_from('<I', px, 4)[0] != zlib.crc32(run.expected_profile)
            or struct.unpack_from('<I', px, 12)[0] != run.active['generation']
            or len(df) != 40 or df[:3] != b'DF\1' or df[9]
            or df[4:9]+df[36:37] != settings
            or len(mp) != 24 or mp[:4] != b'MP\1\0' or mp[4] != run.expected_profile[7]):
        raise ValueError('Saved profile or live RAM gain condition differs from the diagnostic.')
    return dict(profile_status_hex=px.hex(), controller_status_hex=df.hex(), precision_status_hex=mp.hex())


def set_runtime(run, settings, label):
    if settings not in (BASELINE, CANDIDATE):
        raise ValueError('Only the screened6/12/5 and6/24/5 RAM conditions are permitted.')
    event = dict(operation=label, settings=list(settings), state='incomplete')
    run.report.setdefault('runtime_events', []).append(event)
    port, node = run.session.serial, run.node
    read = lambda address, size: device.read_registers(port, node, address, size)
    try:
        with run.session.lock:
            uid, _ = profiles._identity(port, node)
            status = profiles._status(port, node)
            regs = read(0, 71)
            df = read(0xA0, 40)
            lease = read(0xA5, 32)
            event.update(before_regs_hex=regs.hex(), before_controller_hex=df.hex(), before_lease_hex=lease.hex(), profile=status)
            if (uid.hex() != run.uid or status['generation'] != run.active['generation']
                    or status['crc32'] != run.active['crc32'] or status['flags'] & 8):
                raise ValueError('UID, saved profile or preview changed before RAM settings write.')
            # A0 clears a latched Dual fault. Never use restoration to hide one.
            if (len(regs) != 71 or regs[40] or regs[33] or regs[18] != 12
                    or regs[55] != 1 or regs[64] or regs[65]
                    or len(df) != 40 or df[:3] != b'DF\1' or df[9]
                    or len(lease) != 32 or lease[:3] != b'SM\1' or lease[10] not in (0,4)):
                raise ValueError('RAM settings require released, idle and fault-free state; protection faults are preserved.')
            device.send_write(port, node, 0xA0, b'D\1'+settings)
            event.update(verify_runtime(run, read, settings), state='verified')
    except BaseException as exc:
        event['error'] = f'{type(exc).__name__}: {exc}'
        raise
    run.runtime_settings = settings


@contextmanager
def runtime_condition(run, settings, name):
    try:
        # Even an unsuccessful write can have reached the servo before its
        # acknowledgement failed. Restoration therefore encloses the write.
        set_runtime(run, settings, name+'-apply')
        yield
    except BaseException as exc:
        run.report.setdefault('runtime_failures', []).append(dict(condition=name, error=f'{type(exc).__name__}: {exc}'))
        raise
    finally:
        set_runtime(run, BASELINE, name+'-restore')


def collect_pair(run, collect, *, reverse=False):
    if run.center != 2527 or (run.lo, run.hi, run.cap) != (2515, 2539, 120):
        raise ValueError('The RAM comparison requires the approved goal2527, radius12 and120PWM cap.')
    if run.expected_profile[1:7] != BASELINE or run.expected_profile[7] != 133:
        raise ValueError('The saved profile is not the specified6/12/5 baseline with unchanged maps/features.')
    read = lambda address, size: device.read_registers(run.session.serial, run.node, address, size)
    measurement_profile._verify_live(read, run.expected_profile, run.active['generation'])
    run.report['gain_experiment'] = dict(baseline=list(BASELINE), candidate=list(CANDIDATE),
        selected='none', durable_write=False, outer_bias='normal', seconds_per_lease=8,
        note='One pair tests a damping hypothesis. Qualified moving-domain poles do not prove static holding or justify accepting gains.')
    order = (('kp12', BASELINE), ('kp24', CANDIDATE))
    first = None
    try:
        for name, settings in reversed(order) if reverse else order:
            with runtime_condition(run, settings, name):
                origin = collect(run, False, 8, first, name=name)
            if first is None:
                first = origin
    finally:
        set_runtime(run, BASELINE, 'final-restore')
        measurement_profile._verify_live(read, run.expected_profile, run.active['generation'])
        run.runtime_settings = None
        run.report['gain_experiment']['original_restored'] = True
