#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-"$here/../build/firmware"}
mkdir -p "$out"
out=$(cd "$out" && pwd)
work=$(mktemp -d /tmp/sts-firmware.XXXXXXXX)
trap 'rm -rf -- "$work"' EXIT
make -s -C "$here" -j4 OUT="$work"
"${PYTHON:-python3}" "$here/tools/encrypt.py" "$work/sts3215-f6p6.bin" -o "$work/sts3215-f6p6.enc"
python3 "$here/build_identity.py" "$work/manifest.json"
(cd "$work" && sha256sum sts3215-f6p6.{bin,enc} > SHA256SUMS)
for file in sts3215-f6p6.{bin,elf,map,enc} manifest.json SHA256SUMS; do
    cp "$work/$file" "$out/$file"
done
