"""Create the firmware identity before compilation and its artifact manifest afterwards."""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent
upstream = sys.argv[1]
version = (root / "VERSION").read_text().strip()
compiler = subprocess.check_output(["arm-none-eabi-gcc", "-dumpfullversion"], text=True).strip()
digest = hashlib.sha256((upstream + "\n" + compiler + "\n").encode())
for file in sorted([root / "build.sh", root / "build_identity.py", root / "VERSION",
                    *root.glob("*.patch"), *(root / "src").glob("*.[ch]")]):
    digest.update(file.relative_to(root).as_posix().encode() + b"\0")
    digest.update(file.read_bytes().replace(b"\r\n", b"\n") + b"\0")
build_id = digest.digest()[:16]
path = Path(sys.argv[2])
if path.suffix == ".h":
    encoded = version.encode("ascii")
    if not 0 < len(encoded) < 12:
        raise ValueError("Firmware version must fit the device identity")
    identity = b"SF\1\0" + encoded.ljust(12, b"\0") + build_id
    path.write_text("#define BUILD_IDENTITY {" + ",".join(map(str, identity)) + "}\n")
else:
    manifest = dict(schema=1, target="sts3215-gd32f130f6p6", version=version, build_id=build_id.hex(),
                    upstream=upstream, compiler=compiler, app_limit=0x6800, artifacts={})
    for filename in ("sts3215-f6p6.bin", "sts3215-f6p6.enc"):
        data = (path.parent / filename).read_bytes()
        if not 0 < len(data) <= manifest["app_limit"]:
            raise ValueError("Image outside application partition")
        manifest["artifacts"][filename] = dict(size=len(data), sha256=hashlib.sha256(data).hexdigest())
    path.write_text(json.dumps(manifest, indent=2) + "\n")
