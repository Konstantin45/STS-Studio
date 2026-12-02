"""Pure SP4 save artifacts. No serial transport or implicit deployment."""
from dataclasses import dataclass
import hashlib
import struct

try:
    from . import servoproject_profile as profile, servoproject_slot as slot
except ImportError:
    import servoproject_profile as profile
    import servoproject_slot as slot

APP_BYTES = 0x6400
IMAGE_BYTES = APP_BYTES + slot.SLOT_BYTES


@dataclass(frozen=True)
class Application:
    image: bytes
    build_id: str
    model_bytes: int

    def __post_init__(self):
        if (not isinstance(self.image, bytes) or not 8 <= len(self.image) <= APP_BYTES
                or type(self.model_bytes) is not int or self.model_bytes not in slot.MODEL_BYTES
                or not isinstance(self.build_id, str) or len(self.build_id) != 32
                or len(bytes.fromhex(self.build_id)) != 16):
            raise ValueError('Expected a source application, exact build ID and explicit model size.')
        stack, entry = struct.unpack_from('<II', self.image)
        if not 0x20000000 < stack <= 0x20001000 or stack % 8 or not entry & 1 or not (
                0x08000008 <= entry - 1 < 0x08000000 + len(self.image)):
            raise ValueError('Application vectors do not target the supported flash/RAM bounds.')
        object.__setattr__(self, 'build_id', self.build_id.lower())

    @property
    def padded(self):
        return self.image.ljust(APP_BYTES, b'\xff')


def validate_native(native49):
    """Match the ordinary native configuration parser, without claiming motion safety."""
    slot._bytes(native49, 49, 'native settings')
    low, high = struct.unpack_from('<HH', native49, 9)
    torque, = struct.unpack_from('<H', native49, 16)
    if (native49[0] != 3 or native49[3:5] != b'\x09\x03' or native49[5] >= 254
            or native49[6] >= 8 or native49[8] > 2 or low > 4095 or high > 4095
            or (low > high if native49[33] else low >= high) or torque > 1000 or native49[33] > 4):
        raise ValueError('Invalid native configuration for the supported STS board.')
    return native49


def validate_model(body, setup_calculator=None):
    if not isinstance(body, bytes) or len(body) not in slot.MODEL_BYTES:
        raise ValueError('Expected a 4844-byte source model or explicit 4892-byte loaded model.')
    decoded = profile.validate(body[:profile.BODY_BYTES])
    if len(body) != profile.BODY_BYTES:
        if setup_calculator is None:
            raise ValueError('A loaded model requires the pinned ARM setup calculator.')
        expected = setup_calculator(body[:profile.BODY_BYTES])
        if not isinstance(expected, bytes) or len(expected) != 48 or expected != body[profile.BODY_BYTES:]:
            raise ValueError('Loaded setup differs from the exact source ARM calculation.')
    return decoded


@dataclass(frozen=True)
class SaveBundle:
    application: Application
    raw_slot: bytes

    @property
    def image(self):
        return self.application.padded + self.raw_slot

    @property
    def bulk_image(self):
        return self.image[:-2] + b'\xff\xff'

    @property
    def sha256(self):
        return hashlib.sha256(self.image).hexdigest()


def prepare_bundle(application, body, *, native49, generation, setup_calculator=None):
    """Validate everything before device I/O; never generate missing setup coefficients."""
    if not isinstance(application, Application):
        raise ValueError('An explicit source application artifact is required.')
    validate_model(body, setup_calculator)
    validate_native(native49)
    if len(body) != application.model_bytes:
        raise ValueError('Application and model sizes differ.')
    return SaveBundle(application, slot.encode(body, native49=native49, generation=generation))
