#!/usr/bin/env python3
"""Download apt's resolved package list and extract locally; never install system packages."""
import concurrent.futures
import hashlib
from pathlib import Path
import shlex
import subprocess
import urllib.request

base = Path(__file__).resolve().parent.parent
(base / 'deps/debs').mkdir(parents=True, exist_ok=True)
(base / 'deps/root').mkdir(parents=True, exist_ok=True)

def fetch(line):
    url, name, size, digest = shlex.split(line)
    dest = base / 'deps/debs' / name
    expected = digest.split(':', 1)[1]
    if not dest.exists() or hashlib.md5(dest.read_bytes()).hexdigest() != expected:
        url = url.replace('http://', 'https://', 1)
        with urllib.request.urlopen(url, timeout=90) as response:
            data = response.read()
        if len(data) != int(size) or hashlib.md5(data).hexdigest() != expected:
            raise RuntimeError(f'Checksum/size mismatch: {name}')
        dest.write_bytes(data)
    print(name, flush=True)
    return dest

lines = [line for line in (base / 'deps/packages.txt').read_text().splitlines() if line.startswith("'")]
with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
    paths = list(pool.map(fetch, lines))
for path in paths:
    subprocess.run(['dpkg-deb', '-x', str(path), str(base / 'deps/root')], check=True)
print(f'Extracted {len(paths)} packages into deps/root')
