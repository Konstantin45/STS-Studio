#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-"$here/../build/firmware"}
mkdir -p "$out"
out=$(cd "$out" && pwd)
source_repo=${STS_UPSTREAM:-"$out/upstream"}
revision=24ba15ba80bfe8213684c6bb4523a7d7ee079998
if ! git -C "$source_repo" cat-file -e "$revision^{commit}" 2>/dev/null; then
    git clone https://github.com/0o8o0-blip/sts3215-firmware.git "$source_repo"
fi
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
git -C "$source_repo" archive "$revision" | tar -x -C "$work"
(
    cd "$work"
    git apply "$here/base.patch"
    git apply "$here/studio.patch"
    cp "$here"/src/*.[ch] firmware/src/
    python3 "$here/build_identity.py" "$revision" firmware/src/build_identity.h
    make -s -C firmware -j4
    for ext in bin elf map; do cp "firmware/build/sts3215-f6p6-diag.$ext" "$out/sts3215-f6p6.$ext"; done
    "${PYTHON:-python3}" tools/encrypt.py "$out/sts3215-f6p6.bin" -o "$out/sts3215-f6p6.enc"
)
(cd "$out" && sha256sum sts3215-f6p6.{bin,enc} > SHA256SUMS)
python3 "$here/build_identity.py" "$revision" "$out/manifest.json"
