#!/usr/bin/env python3
"""Build a native, no-install AutoCalib archive on Windows or Ubuntu."""
import hashlib
from importlib.metadata import distribution
import os
from pathlib import Path
import platform
import shlex
import shutil
import subprocess
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
DIST = ROOT / "dist"
WORK = ROOT / "build" / "desktop"
LINUX = sys.platform.startswith("linux")
WINDOWS = sys.platform == "win32"


def linux_cursor():
    # Qt 6 xcb needs libxcb-cursor; Ubuntu 22.04 desktops do not always ship it.
    ld = subprocess.check_output(["ldconfig", "-p"], text=True)
    for line in ld.splitlines():
        if "libxcb-cursor.so.0 " in line and "x86-64" in line:
            return Path(line.rsplit(" => ", 1)[-1].strip()), Path("/usr/share/doc/libxcb-cursor0/copyright")
    dest = WORK / "ubuntu-debs"
    dest.mkdir(parents=True, exist_ok=True)
    extract = dest / "root"
    deb = next(dest.glob("libxcb-cursor0_*_amd64.deb"), None)
    if not deb:
        subprocess.run(["apt-get", "download", "libxcb-cursor0"], cwd=dest, check=True)
        deb = next(dest.glob("libxcb-cursor0_*_amd64.deb"))
    subprocess.run(["dpkg-deb", "-x", deb, extract], check=True)
    return next(extract.glob("usr/lib/*/libxcb-cursor.so.0")), extract / "usr/share/doc/libxcb-cursor0/copyright"


def package_environment():
    env = os.environ.copy()
    if not LINUX:
        return env
    tools = WORK / "tools"
    deps = ROOT / "deps/root/usr"
    for tool in ("objdump", "objcopy"):
        if shutil.which(tool):
            continue
        source = deps / "bin" / tool
        if not source.exists():
            raise SystemExit(f"需要 {tool}；请在打包机安装 binutils（不影响最终用户的免安装运行）。")
        tools.mkdir(exist_ok=True)
        wrapper = tools / tool
        lib = shlex.quote(str(deps / "lib/x86_64-linux-gnu"))
        wrapper.write_text(f'#!/bin/sh\nLD_LIBRARY_PATH={lib} exec {shlex.quote(str(source))} "$@"\n')
        wrapper.chmod(0o755)
    env["PATH"] = str(tools) + os.pathsep + env["PATH"]
    return env


def copy_notices(app):
    notices = app / "third-party"
    notices.mkdir(exist_ok=True)
    shutil.copyfile(ROOT / "THIRD_PARTY.md", notices / "THIRD_PARTY.md")
    for name in ("numpy", "opencv-python-headless", "PySide6-Essentials", "shiboken6", "pyserial", "PyInstaller"):
        package = distribution(name)
        for file in package.files or ():
            if "dist-info" in str(file) and file.name.upper().startswith(("LICENSE", "COPYING", "NOTICE")):
                path = package.locate_file(file)
                if path.is_file():
                    shutil.copyfile(path, notices / f"{name}-{file.name}")


def main():
    if not (LINUX or WINDOWS) or platform.machine().lower() not in ("x86_64", "amd64"):
        raise SystemExit("The portable build currently targets x86-64 Ubuntu or Windows.")
    WORK.mkdir(parents=True, exist_ok=True)
    platform_name = "ubuntu-x86_64" if LINUX else "windows-x86_64"
    native = DIST / platform_name
    args = [sys.executable, "-m", "PyInstaller", "--noconfirm", "--clean", "--onedir", "--name", "AutoCalib",
            "--distpath", str(native), "--workpath", str(WORK / "pyinstaller"),
            "--specpath", str(WORK), "--paths", str(ROOT)]
    license_file = None
    if WINDOWS:
        args.append("--windowed")
    else:
        lib, license_file = linux_cursor()
        # Passing a symlink to PyInstaller may lose its SONAME on some versions.
        vendored = WORK / lib.name
        shutil.copyfile(lib, vendored)
        args += ["--add-binary", f"{vendored}{os.pathsep}."]
    subprocess.run([*args, str(ROOT / "desktop.py")], cwd=ROOT, check=True, env=package_environment())
    app = native / "AutoCalib"
    shutil.copyfile(ROOT / "DESKTOP.md", app / "使用说明.md")
    copy_notices(app)
    if license_file and license_file.is_file():
        shutil.copyfile(license_file, app / "libxcb-cursor0.copyright")
    # Verify the frozen executable, not just python desktop.py, before archiving.
    exe = app / ("AutoCalib.exe" if WINDOWS else "AutoCalib")
    subprocess.run([str(exe), "--smoke-test"], check=True, timeout=30,
                   env={**os.environ, "QT_QPA_PLATFORM": "offscreen"})
    base = DIST / f"AutoCalib-{platform_name}"
    if LINUX:
        archive = Path(str(base) + ".tar.gz")
        with tarfile.open(archive, "w:gz", compresslevel=6) as output:
            output.add(app, arcname="AutoCalib")
    else:
        archive = Path(shutil.make_archive(str(base), "zip", root_dir=native, base_dir="AutoCalib"))
    with archive.open("rb") as f:
        checksum = hashlib.sha256()
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            checksum.update(chunk)
    Path(str(archive)+".sha256").write_text(f"{checksum.hexdigest()}  {archive.name}\n", encoding="utf-8")
    print(f"Portable archive: {archive}")


if __name__ == "__main__":
    main()
