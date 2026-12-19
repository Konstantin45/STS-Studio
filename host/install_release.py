"""Offline release check and opt-in STS3215 installer. Never sends a motion command."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import uuid

if __package__:
    from . import device, servoproject_archive as archive, servoproject_image as image
    from . import servoproject_profile as codec, servoproject_setup as setup, servoproject_slot as slot
    from .servoproject_endpoint import STSProfileEndpoint, await_identity
    from .servoproject_provisioner import transfer_once
else:
    import device, servoproject_archive as archive, servoproject_image as image
    import servoproject_profile as codec, servoproject_setup as setup, servoproject_slot as slot
    from servoproject_endpoint import STSProfileEndpoint, await_identity
    from servoproject_provisioner import transfer_once

HOST = Path(__file__).resolve().parent
BUILD = '4e6d688da68e756e7521d08cd5ddc122'
BIN = '58d651d4dca155d661b76953956aacccee1845b4fbe69ab03178cd2857877e91'
ENC = '2ef411586f96c86cc720f08a14ee6032bc096ba4386863c3a626062d405e2090'
PRESET = '6d08ff0916a1979d3e2867b56d980cf9ef94defdb85547c03c9534ce30386a2d'


def checked(path, digest, *, text=False):
    raw = path.read_bytes()
    if text:
        raw = raw.replace(b'\r\n', b'\n')
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError('Release file changed: ' + path.name)
    return raw


def starter(chain):
    """No donor UID, zero, native registers, rotor phase, encoder map or stage history."""
    values = json.loads(checked(HOST/'presets/sts3215-345.json', PRESET, text=True))
    values.update(force=[0]*512, friction=[0]*512, output=[0]*1025,
                  provenance=dict(stage_mask=0, method_revision=1, chain_id=chain))
    base = codec.encode(values)
    codec.validate(base)
    return base


def load_release(directory):
    calc = setup.calculator(directory/'setup')
    manifest = json.loads((directory/'manifest.json').read_bytes())
    if (manifest['version'], manifest['build_id'], manifest['target'], manifest['profile_body_bytes']) != (
            '0.5.29', BUILD, 'sts3215-gd32f130f6p6', 4892):
        raise ValueError('Wrong firmware manifest.')
    app = image.Application(checked(directory/'sts3215-reference.bin', BIN), BUILD, 4892)
    encoded = checked(directory/'sts3215-reference.enc', ENC)
    base = starter(uuid.uuid4().hex)
    body = base + calc(base)
    image.validate_model(body, calc)
    return app, encoded, body, calc


def native_for_position(native):
    """Retain this target's own limits. Decline recovery settings or another board."""
    n = image.validate_native(native)
    if (n[5] != 1 or n[8] != 1 or n[33] != 0 or n[18] & ~0x81 != 0x0c or
            not any(n[28:30]) or n[15] >= n[14] or not n[13] or not any(n[16:18]) or
            not n[47] or not n[48]):
        raise ValueError('Need STS3215 ID 1, position mode, valid protection and acceleration settings.')
    return n


def released(port):
    if device.read_registers(port, 1, 40, 1) != b'\0':
        raise ValueError('Release torque and remove the load before installation.')


def read_native(port):
    return device.read_registers(port, 1, 0, 40) + device.read_registers(port, 1, 78, 9)


def verify_app(endpoint, app):
    info = await_identity(endpoint.identity)
    if info['build_id'] != BUILD or info['version'] != '0.5.29':
        raise ValueError('Unexpected running firmware.')
    endpoint.assert_released()
    if endpoint.read_application() != app.padded:
        raise ValueError('Application readback differs from the released binary.')


def install(port, payload, mode, folder):
    app, encoded, body, calc = payload
    old = device.probe(port, 1)
    if old['model'] != '9.3' or old.get('caps') or old.get('chip'):
        raise ValueError('Expected the supported dual-encoder STS3215 board.')
    released(port)
    source = old.get('source_firmware')
    if mode == 'factory':
        if source or old.get('uid'):
            raise ValueError('Source or legacy firmware detected. Do not use factory mode.')
        native = native_for_position(read_native(port))
        if read_native(port) != native:
            raise ValueError('Target settings changed.')
        intended = image.prepare_bundle(app, body, native49=native, generation=1,
                                        setup_calculator=calc).raw_slot
        uid = None
    else:
        if not source or source['version'] not in ('0.5.27', '0.5.28', '0.5.29'):
            raise ValueError('Upgrade requires installed 0.5.27 to 0.5.29 with a valid SP4 profile.')
        uid = source['uid']
        endpoint = STSProfileEndpoint(port, 1, uid)
        if endpoint.identity() != source:
            raise ValueError('Target changed.')
        status, intended, native = archive.snapshot(endpoint, uid)
        if not status.valid or status.model_bytes != app.model_bytes:
            raise ValueError('No compatible committed SP4 model. No changes made.')
        record = slot.decode(intended)
        image.validate_model(record['body'], calc)
        if record['native49'] != native or native[5] != 1:
            raise ValueError('Live settings differ from the stored record. Resolve before upgrading.')
        archive.durable_bytes(folder/'previous-application.bin', endpoint.read_application())
        archive.durable_bytes(folder/'previous-slot.bin', intended)
    archive.durable_bytes(folder/'native.bin', native)
    archive.durable_bytes(folder/'expected-slot.bin', intended)
    archive.durable_json(folder/'before.json', dict(mode=mode, source=source, build=BUILD))
    released(port)
    if read_native(port) != native:
        raise ValueError('Settings changed before transfer.')
    if not source or source['build_id'] != BUILD:
        print('Writing 0.5.29. Keep power connected.', flush=True)
        transfer_once(port, 1, encoded)
    # Only identity reads may be retried, never uncertain writes.
    def current():
        return device.read_registers(port, 1, 0xa0, 44, allow_alarm_status=True)
    try:
        from .servoproject_discovery import decode_identity
    except ImportError:
        from servoproject_discovery import decode_identity
    found = await_identity(lambda: decode_identity(current()))
    if uid and found['uid'] != uid:
        raise ValueError('Target changed after restart.')
    endpoint = STSProfileEndpoint(port, 1, found['uid'])
    verify_app(endpoint, app)
    if mode == 'factory':
        if endpoint.status().valid:
            raise ValueError('Existing SP4 record found. Preset was not written.')
        archive.durable_json(folder/'installed.json', found)
        print('Writing 345:1 starter profile with local settings.', flush=True)
        endpoint.write_slot(intended)
        verify_app(endpoint, app)
    status, raw, actual = archive.snapshot(endpoint, found['uid'])
    if not status.valid or raw != intended or actual != native:
        raise ValueError('SP4 or native settings failed readback. Keep the servo isolated.')
    endpoint.assert_released()
    archive.durable_json(folder/'verified.json', dict(identity=found, generation=status.generation,
                         slot_sha256=hashlib.sha256(raw).hexdigest()))
    print('Verified 0.5.29 application, profile and native settings. Torque remains off.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, default=HOST.parent/'release')
    parser.add_argument('--install', choices=['factory', 'upgrade'])
    parser.add_argument('--port')
    parser.add_argument('--interactive', action='store_true')
    args = parser.parse_args(argv)
    payload = load_release(args.bundle)
    print('Release OK. 0.5.29 / STS3215 345:1 / velocity 96 / inertia 2.5.')
    if args.interactive:
        print('1 = first installation on factory firmware. 2 = preserve an existing 0.5.27-29 profile.')
        args.install = {'1':'factory','2':'upgrade'}.get(input('Selection (Enter cancels): ').strip())
        if not args.install:
            return
        print('Available ports:', ', '.join(device.ports()))
        args.port = input('Port: ').strip()
    if not args.install:
        print('Offline check only. No port opened.')
        return
    if not args.port:
        parser.error('Installation needs --port.')
    print('Only one isolated ID 1 at 1 Mbps, shunt PCB GD32F130F6P6, 345:1, AS5600 and MT6701.')
    print('Check sensor direction and motor polarity against docs/quick-start.md. Remove the load.')
    if args.install == 'factory':
        print('This replaces factory firmware. The register backup cannot restore factory firmware.')
    if input('Type INSTALL to confirm this hardware and write flash: ').strip() != 'INSTALL':
        return
    folder = (Path(os.getenv('LOCALAPPDATA') or Path.home()/'.local/share')/'sts-studio'/
              'installations'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]))
    folder.mkdir(parents=True)
    print('Local backup and verification:', folder, flush=True)
    with device.open_port(args.port, 1_000_000) as port:
        install(port, payload, args.install, folder)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, RuntimeError, KeyError) as error:
        print('Stopped:', error, file=sys.stderr)
        sys.exit(1)
