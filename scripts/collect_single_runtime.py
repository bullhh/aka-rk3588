#!/usr/bin/env python3
"""Collect a natively built single-guest runtime on the RK3588 board."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess


PROJECT = Path(__file__).resolve().parents[1]
LIBRARIES = {
    "librknnrt.so", "libuvc.so.0", "libusb-1.0.so.0", "libturbojpeg.so.0",
    "libjpeg.so.8", "libudev.so.1",
}


def collect(args):
    if platform.machine() != "aarch64":
        raise ValueError("collect the native build and libraries on the AArch64 board")
    if not re.fullmatch(r"[0-9a-f]{40}", args.source_commit):
        raise ValueError("--source-commit must be the complete source commit")
    source = args.source_dir.resolve()
    build = args.build_dir.resolve() if args.build_dir else source / "build"
    cache = (build / "CMakeCache.txt").read_text()
    if "NATIVE_BUILD:BOOL=ON" not in cache:
        raise ValueError("build directory must contain a NATIVE_BUILD=ON build")
    if f"CMAKE_HOME_DIRECTORY:INTERNAL={source}\n" not in cache:
        raise ValueError("build directory belongs to a different source directory")
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = str(source / "3rd/rknpu2/Linux/aarch64")
    dependencies = subprocess.check_output(["ldd", str(build / "tennis")], env=env, text=True)
    if "not found" in dependencies:
        raise ValueError("unresolved native dependencies:\n" + dependencies)
    resolved = dict(re.findall(r"^\s*(\S+) => (/\S+)", dependencies, re.MULTILINE))
    if not LIBRARIES.issubset(resolved):
        raise ValueError("missing native runtime libraries: " + ", ".join(sorted(LIBRARIES - resolved.keys())))
    files = {
        "bin/tennis": build / "tennis",
        "models/tennis.rknn": source / "models/tennis.rknn",
        "config/lekiwi_calibration.json": source / "config/lekiwi_calibration.json",
        "config/lekiwi_pick_config.txt": source / "config/lekiwi_pick_config.txt",
        "config/lekiwi_pick_once_offsets.txt": source / "config/lekiwi_pick_once_offsets.txt",
        "config/lekiwi_pick_ci_config.txt": source / "config/lekiwi_pick_ci_config.txt",
        "config/lekiwi_pick_park_config.txt": source / "config/lekiwi_pick_park_config.txt",
    }
    for name in ("run_single_pick.sh", "run_single_pick_ci_once.sh",
                 "run_single_pick_demo_once.sh", "run_single_vision_once.sh"):
        files[name] = source / name
    for name in sorted(LIBRARIES):
        files["lib/" + name] = Path(resolved[name])
    packages = ("libuvc0", "libusb-1.0-0", "libturbojpeg", "libjpeg-turbo8", "libudev1")
    versions = {}
    for name in packages:
        files[f"licenses/{name}.copyright"] = Path(f"/usr/share/doc/{name}/copyright")
        versions[name] = subprocess.check_output(
            ["dpkg-query", "-W", "-f=${Version}", name], text=True,
        )
    for name in ("LGPL-2.1", "GPL-2"):
        files["licenses/" + name] = Path("/usr/share/common-licenses") / name
    for name, path in files.items():
        if not path.is_file() or path.stat().st_size == 0:
            raise ValueError(f"missing or empty runtime input: {name} ({path})")
    # Exclusive directory creation preserves previous staged builds.
    root = args.output_dir.resolve()
    root.mkdir(parents=True, exist_ok=False)
    hashes = {}
    for name, path in sorted(files.items()):
        target = root / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
        target.chmod(0o755 if name.startswith("bin/") or name.endswith(".sh") else 0o644)
        hashes[name] = hashlib.sha256(target.read_bytes()).hexdigest()
    compiler = re.search(r"^CMAKE_CXX_COMPILER:FILEPATH=(.+)$", cache, re.MULTILINE)
    if not compiler:
        raise ValueError("CMake cache does not record the native C++ compiler")
    manifest = {
        "schema_version": 1,
        "architecture": "aarch64",
        "aka": {"branch": "tripod", "commit": args.source_commit},
        "source_identity": "source commit supplied for the board source checkout or export",
        "artifact_origin": "board-native-build",
        "compiler": subprocess.check_output([compiler.group(1), "--version"], text=True).splitlines()[0],
        "build_flags": {key: value for key, value in re.findall(
            r"^(CMAKE_BUILD_TYPE|NATIVE_BUILD|LOG_LEVEL):[^=]+=(.*)$", cache, re.MULTILINE)},
        "runtime_source": {"distribution": platform.freedesktop_os_release().get("PRETTY_NAME"),
                           "packages": versions},
        "files": hashes,
    }
    (root / "package-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Native runtime: {root}\nFiles: {len(hashes)}\nCompiler: {manifest['compiler']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=PROJECT)
    parser.add_argument("--build-dir", type=Path)
    parser.add_argument("--source-commit", required=True, help="commit of the source used for this native build")
    parser.add_argument("--output-dir", required=True, type=Path)
    args = parser.parse_args()
    try:
        collect(args)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
