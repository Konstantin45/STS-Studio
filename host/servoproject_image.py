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


def validate_boot(image):
    """Resident loader starts at 0x7800 and enters the application at 0xCC."""
    if (not isinstance(image,bytes) or len(image)<0xd4
            or struct.unpack_from('<II',image)!=(0x20001000,0x08007801)):
        raise ValueError('Expected the STS resident-loader vectors and application entry at 0xCC.')
    offset=0xcc
    if struct.unpack_from('<H',image,offset)[0]==0xb672:offset+=2  # PV1 gates interrupts before startup.
    load,move=struct.unpack_from('<HH',image,offset)
    literal=((offset+4)&~3)+(load&255)*4
    if (load&0xff00!=0x4800 or move!=0x4685 or literal+4>len(image)
            or struct.unpack_from('<I',image,literal)[0]!=0x20001000):
        raise ValueError('Unsupported startup/stack initialization at application entry 0xCC.')


@dataclass(frozen=True)
class Application:
    image: bytes
    build_id: str
    model_bytes: int

    def __post_init__(self):
        if (not isinstance(self.image, bytes) or not 0xd4 <= len(self.image) <= APP_BYTES
                or type(self.model_bytes) is not int or self.model_bytes not in slot.MODEL_BYTES
                or not isinstance(self.build_id, str) or len(self.build_id) != 32
                or len(bytes.fromhex(self.build_id)) != 16):
            raise ValueError('Expected a source application, exact build ID and explicit model size.')
        validate_boot(self.image)
        object.__setattr__(self, 'build_id', self.build_id.lower())

    @property
    def padded(self):
        return self.image.ljust(APP_BYTES, b'\xff')


def validate_native(native49):
    """Match the ordinary native configuration parser, without claiming motion safety."""
    slot._bytes(native49, 49, 'native settings')
    if native49[6]!=0:
        raise ValueError('Source firmware uses a fixed 1 Mbps application bus; native baud index must be zero.')
    low, high = struct.unpack_from('<HH', native49, 9)
    torque, = struct.unpack_from('<H', native49, 16)
    if (native49[0] != 3 or native49[3:5] != b'\x09\x03' or native49[5] >= 254
            or native49[8] > 2 or low > 4095 or high > 4095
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
