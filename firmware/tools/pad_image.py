"""Trim the file to initialized flash data, then pad complete loader blocks."""
import subprocess
import sys
from pathlib import Path

elf, image = map(Path, sys.argv[1:])
symbols = {}
for line in subprocess.check_output(["arm-none-eabi-nm", str(elf)], text=True).splitlines():
    fields = line.split()
    if len(fields) == 3:
        symbols[fields[2]] = int(fields[0], 16)
end = symbols["_sidata"] + symbols["_edata"] - symbols["_sdata"] - 0x08000000
data = image.read_bytes()
if not 0 < end <= len(data) or end > 0x6800:
    raise ValueError("Invalid application length")
image.write_bytes(data[:end] + b"\xff" * (-end % 64))
