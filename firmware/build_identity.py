"""Identify the complete firmware source tree and verify published release images."""
import hashlib
import json
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parent
version = (root / "VERSION").read_text().strip()
compiler = subprocess.check_output(["arm-none-eabi-gcc", "-dumpfullversion"], text=True).strip()
source_hash = hashlib.sha256()
for pattern in ("VERSION", "Makefile", "build_identity.py", "build.sh", "src/*", "lib/**/*", "linker/*", "tools/*.py"):
    for file in sorted(root.glob(pattern)):
        if file.is_file():
            source_hash.update(file.relative_to(root).as_posix().encode() + b"\0")
            source_hash.update(file.read_bytes().replace(b"\r\n", b"\n") + b"\0")
source_digest = source_hash.hexdigest()
releases = json.loads((root / "released-identities.json").read_text())
matching = next((row for row in releases if row["source_sha256"] == source_digest
                 and row["compiler"] == compiler and row["version"] == version), None)
build_id = bytes.fromhex(matching["build_id"]) if matching else hashlib.sha256(
    (source_digest + "\n" + compiler + "\n").encode()).digest()[:16]
path = Path(sys.argv[1])
if path.suffix == ".h":
    encoded = version.encode("ascii")
    if not 0 < len(encoded) < 12:
        raise ValueError("Firmware version must fit the device identity")
    identity = b"SF\1\0" + encoded.ljust(12, b"\0") + build_id
    code = "#define BUILD_IDENTITY {" + ",".join(map(str, identity)) + "}\n"
    if not path.exists() or path.read_text() != code:
        path.write_text(code)
else:
    manifest = dict(schema=1, target="sts3215-gd32f130f6p6", version=version, build_id=build_id.hex(),
                    upstream="24ba15ba80bfe8213684c6bb4523a7d7ee079998", compiler=compiler,
                    source_sha256=source_digest, app_limit=0x6800, artifacts={})
    for filename in ("sts3215-f6p6.bin", "sts3215-f6p6.enc"):
        data = (path.parent / filename).read_bytes()
        if not 0 < len(data) <= manifest["app_limit"]:
            raise ValueError("Image outside application partition")
        digest = hashlib.sha256(data).hexdigest()
        if matching and digest != matching["artifacts"][filename]:
            raise ValueError(f"{filename} differs from the published build with this identity")
        manifest["artifacts"][filename] = dict(size=len(data), sha256=digest)
    path.write_text(json.dumps(manifest, indent=2) + "\n")
