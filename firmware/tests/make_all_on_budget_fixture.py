"""Build NON-DEPLOYABLE timing inputs from an archived real calibration.

Usage: python THIS RUN_DIRECTORY PINNED_SETUP_CALCULATOR OUTPUT_DIRECTORY
The output/backlash vectors are synthetic workload, never physical calibration.
"""
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'host'))
import servoproject_profile as profile
from servoproject_setup import calculator
from servoproject_slot import encode

run, calculator_directory, output = map(Path, sys.argv[1:4])
result = json.loads((run / 'result.json').read_text())
metrics = result['metrics']
saved = metrics['profile_saves']['completed-stages']
rotor = metrics['servoproject_parameters']['rotor']['calculated']['body_hex']
model = profile.decode(bytes.fromhex(rotor))
model['provenance'] = profile.decode(bytes.fromhex(saved['intended_profile_hex'])[:profile.BODY_BYTES])['provenance']
model['initial_gains'].update(inertia=2.0, outer_speed=2, outer_velocity_gain=1, backlash_size=8)
model['output'] = [(i % 32 if i % 32 <= 16 else 32-i % 32)-8 for i in range(1025)]
body = profile.encode(model)
setup = calculator(calculator_directory)(body)
extended = body + setup
slot = encode(extended, native49=bytes.fromhex(saved['native49_hex']), generation=52)
output.mkdir(parents=True, exist_ok=True)
artifacts = {'PERFORMANCE_ONLY-body4892.bin': extended, 'PERFORMANCE_ONLY-slot5120.bin': slot}
for name, value in artifacts.items():
    (output / name).write_bytes(value)
(output / 'fixture.json').write_text(json.dumps(dict(
    scope='Synthetic all-on performance fixture ONLY. Never flash. Actual archived plant/PWM '
          'and fitted rotor; uncalibrated periodic output correction +/-8 and backlash8.',
    source_run=str(run), gains=model['initial_gains'], flags=model['flags'], setup_hex=setup.hex(),
    hashes={name: hashlib.sha256(value).hexdigest() for name, value in artifacts.items()}), indent=2)+'\n')
print(hashlib.sha256(slot).hexdigest())
