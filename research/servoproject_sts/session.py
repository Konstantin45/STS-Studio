"""Selected STS transport for the unmodified ServoProject host/capture code.

The caller supplies an already exclusively owned port and drives each cycle.
There is no port opener, background sampler, protocol autodetection, grouped
execution or host-arrival substitution for acquisition timestamps.
"""
from dataclasses import asdict
import hashlib
import importlib.util
from pathlib import Path
import struct
from types import SimpleNamespace

from host import device
from host.servoproject_endpoint import STSProfileEndpoint
from .adapter import CAPABILITIES, CAP_STS_ONLY, DESCRIPTOR, Capabilities, DeviceClock, STSReferenceBus

METHOD = 'servoproject_7a80c914_sts_banks_v1'
SOURCE_SHA256 = 'ccdb74978a41d1d3db90cb949ce503468aa36f945e20fd1eb79d2f6526746212'
ARM = struct.Struct('<4s12sIIiiiiIIIH')


def arm_sts(port, node, *, expected_uid, generation, max_lease_ticks, motor_limits,
            output_limits, current_max_native, sensor_age_ticks, current_age_ticks, pwm_max):
    """Prepare one released 0.5 STS session; never replay an ambiguous ARM.

    Position limits are unwrapped raw MT14/AS12 counts. Current is native ADC
    units, PWM is physical 0..1000, and all durations use the board's 6 MHz
    clock. This establishes an envelope, not motion or calibration acceptance.
    """
    def integer(value, low, high, name):
        if type(value) is not int or not low <= value <= high:
            raise ValueError(f'{name} must be an integer in [{low}, {high}].')
        return value

    integer(node, 0, 253, 'node')
    if not isinstance(expected_uid, str) or len(expected_uid) != 24:
        raise ValueError('Supply the physical 12-byte UID as 24 hexadecimal digits.')
    try:
        uid = bytes.fromhex(expected_uid)
    except ValueError as error:
        raise ValueError('Supply the physical 12-byte UID as 24 hexadecimal digits.') from error
    if len(uid) != 12:
        raise ValueError('Supply the physical 12-byte UID as 24 hexadecimal digits.')
    expected_uid = uid.hex()
    integer(generation, 1, 0xffffffff, 'generation')
    integer(max_lease_ticks, 1, 6_000_000, 'max_lease_ticks')
    integer(current_max_native, 1, 4095, 'current_max_native')
    integer(sensor_age_ticks, 1, 300_000, 'sensor_age_ticks')
    integer(current_age_ticks, 1, 300_000, 'current_age_ticks')
    integer(pwm_max, 1, 1000, 'pwm_max')
    for name, bounds in (('motor_limits', motor_limits), ('output_limits', output_limits)):
        if not isinstance(bounds, (tuple, list)) or len(bounds) != 2:
            raise ValueError(name + ' requires two unwrapped count limits.')
        for value in bounds:
            integer(value, -2**31, 2**31-1, name)
        if bounds[0] >= bounds[1]:
            raise ValueError(name + ' requires an increasing interval.')
    payload = ARM.pack(b'ARM1', uid, generation, max_lease_ticks, *motor_limits,
                       *output_limits, current_max_native, sensor_age_ticks, current_age_ticks, pwm_max)
    # AD exists only after the first successful ARM. A0/A1 identify this
    # firmware and its valid source profile without a legacy fallback.
    identity = device.read_registers(port, node, 0xa0, 44, allow_alarm_status=True)
    if (len(identity) != 44 or identity[:4] != b'FW1\0' or identity[4:16] != uid
            or not identity[32:].split(b'\0', 1)[0].startswith(b'0.5.')):
        raise ValueError('Expected the selected UID running the 0.5 source firmware.')
    endpoint = STSProfileEndpoint(port, node, expected_uid)
    status = endpoint.status()
    if not status.valid or status.updating or status.generation != generation:
        raise ValueError('ARM requires the selected valid, committed profile generation.')
    endpoint.assert_released()
    raw_cap = device.read_registers(port, node, 48, 2, allow_alarm_status=True)
    if len(raw_cap) != 2 or pwm_max > int.from_bytes(raw_cap, 'little'):
        raise ValueError('ARM PWM limit exceeds the current native output cap.')
    # ARM constructs the source model/observer before replying; no motion lease
    # is running yet, and a late reply must never cause a second ARM.
    device.send_write_ack(port, node, 0xa4, payload, timeout=1.0)
    capabilities = Capabilities.decode(device.read_registers(port, node, CAPABILITIES,
                                                            DESCRIPTOR.size), expected_uid)
    if (capabilities.generation != generation or capabilities.clock_hz != 6_000_000
            or capabilities.max_lease_ticks != max_lease_ticks or not capabilities.flags & CAP_STS_ONLY):
        raise ValueError('ARM capability readback differs from the requested source session.')
    endpoint.assert_released()
    return capabilities


def source_communication():
    path = Path(__file__).with_name('upstream') / 'Communication.py'
    text = path.read_text(encoding='utf-8')
    if hashlib.sha256(text.encode()).hexdigest() != SOURCE_SHA256:
        raise ValueError('The original ServoProject communicator source changed.')
    spec = importlib.util.spec_from_file_location('servoproject_original_sts', path)
    source = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(source)
    return source


class SourceSession:
    def __init__(self, port, node, capabilities, *, lease_ticks, recipe=None, first_sequence=None):
        self.clock = DeviceClock(capabilities.clock_hz)
        recipe_clock = getattr(recipe, 'clock', None)
        if recipe_clock is not None and recipe_clock.hz != capabilities.clock_hz:
            raise ValueError('The recipe clock rate must match the selected device capabilities.')
        self._source_time = 0.0
        self.observations = []
        self.bus = STSReferenceBus(port, node, capabilities, lease_ticks=lease_ticks,
                                   first_sequence=first_sequence, on_receipt=self._observe)
        self.source = source_communication()
        # Dependency injection, not a rewrite of the upstream time estimator.
        # This module is private to this servo. Its estimator AND fallback see
        # validated device bank-capture time, never USB arrival or wall time.
        self.source.time = SimpleNamespace(time=lambda: self._source_time)
        self.servo = self.source.DCServoCommunicator(node, self.bus)
        self.recipe = recipe
        self.failed = False
        self.bound = False
        self.provenance = dict(method=METHOD, transport='STSReferenceBus', node=node,
            uid=capabilities.uid, generation=capabilities.generation,
            communicator_sha256=SOURCE_SHA256, capabilities=asdict(capabilities),
            clock_domain=capabilities.uid,
            source_time='Original getTime equations with time.time dependency supplied by this UID AF cycle_tick; no host-wall fallback.',
            applied_sequence_meaning='Last accepted reference load; not proof of the current physical PWM.',
            timed_or_group_execution=False, accepted_for_hardware=False)
        if recipe is not None:
            recipe.configure(self.servo)
            recipe.provenance['transport'] = dict(self.provenance)

    def _observe(self, receipt):
        elapsed = self.clock.observe(receipt.cycle_tick)
        self._source_time = elapsed
        self.observations.append(dict(receipt=asdict(receipt),
                                      device_cycle_time_s=elapsed,
                                      clock_domain=self.bus.capabilities.uid))
        return receipt

    def initialize_cycle(self):
        """One unchanged source handshake cycle; the owner controls cadence."""
        if self.failed or self.bound or self.servo.isInitComplete():
            raise ValueError('This source handshake is not awaiting another cycle.')
        try:
            self.servo.run()
            if self.servo.isInitComplete() and self.recipe is not None:
                self.recipe.bind(self.servo)
                self.bound = True
        except Exception:
            self.failed = True
            raise

    def cycle(self):
        """Original send -> original run -> original read, one atomic AE bundle."""
        if self.failed or not self.bound or self.recipe is None:
            raise ValueError('Initialize and bind an uninterrupted source recipe first.')
        try:
            self.recipe.send()
            self.servo.run()
            receipt = self.bus.last_receipt
            self.recipe.read(receipt)
            return receipt
        except Exception:
            self.failed = True
            self.recipe.failed = True
            raise


def select_sts(port, node, *, expected_uid, lease_ticks, recipe=None, first_sequence=None):
    """Read-only capability/UID selection, then construct the source session.

    No fallback to native STS angle/speed, old profiles, or raw ServoProject
    framing. Unsupported deployed firmware must fail before source commands.
    """
    raw = device.read_registers(port, node, CAPABILITIES, DESCRIPTOR.size)
    capabilities = Capabilities.decode(raw, expected_uid)
    if not capabilities.flags & CAP_STS_ONLY:
        raise ValueError('The selected firmware does not advertise the STS-only source transport.')
    return SourceSession(port, node, capabilities, lease_ticks=lease_ticks,
                         recipe=recipe, first_sequence=first_sequence)
