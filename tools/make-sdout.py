#!/usr/bin/env python3
"""Build sdout.zip: emummc.kipm and sdbench.nro in their SD card folders.

Run from the repository root after building both:
    make && python3 tools/package-build.py && make -C tools/sdbench
    python3 tools/make-sdout.py
"""
import sys
import zipfile
from pathlib import Path

FILES = {
    'emummc.kipm': 'bootloader/sys/emummc.kipm',
    'tools/sdbench/sdbench.nro': 'switch/sdbench.nro',
}

missing = [src for src in FILES if not Path(src).is_file()]
if missing:
    sys.exit(f'missing build output: {", ".join(missing)}')
with zipfile.ZipFile('sdout.zip', 'w', zipfile.ZIP_DEFLATED) as zf:
    for src, dest in FILES.items():
        zf.write(src, dest)
print('sdout.zip: ' + ', '.join(FILES.values()))
