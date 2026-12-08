#!/usr/bin/env python3
from pathlib import Path
import re
base = Path(__file__).resolve().parent.parent
lib = base / 'deps/root/usr/lib/x86_64-linux-gnu'
for path in lib.glob('*.so'):
    if path.is_symlink() and not path.exists():
        system = Path('/usr/lib/x86_64-linux-gnu') / path.readlink().name
        if system.exists():
            path.unlink()
            path.symlink_to(system)
libc = lib / 'libc.so'
if libc.exists():
    # Match the complete path token: repeated builds must not prefix it again.
    libc.write_text(re.sub(r'/[^\s()]*libc_nonshared\.a',
                           lambda _: str(lib / 'libc_nonshared.a'), libc.read_text()))
