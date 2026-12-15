#!/usr/bin/env python3
"""Package an existing board runtime without compiling or executing its binaries."""

import argparse
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import shutil
import struct
import subprocess
import tarfile
import tempfile


PROJECT = Path(__file__).resolve().parents[1]
REQUIRED = {
    "bin/tennis",
    "lib/librknnrt.so",
    "lib/libuvc.so.0",
    "lib/libusb-1.0.so.0",
    "lib/libturbojpeg.so.0",
    "lib/libjpeg.so.8",
    "lib/libudev.so.1",
    "models/tennis.rknn",
    "config/lekiwi_calibration.json",
    "config/lekiwi_pick_config.txt",
    "run_single_pick.sh",
    "run_single_pick_ci_once.sh",
    "run_single_vision_once.sh",
}
SYSTEM_LIBRARIES = {
    "libc.so.6", "libm.so.6", "libpthread.so.0", "libdl.so.2",
    "librt.so.1", "libstdc++.so.6", "libgcc_s.so.1", "ld-linux-aarch64.so.1",
}
DEMO_LAUNCHER = "run_single_pick_demo_once.sh"
PICK_OFFSETS = "config/lekiwi_pick_once_offsets.txt"
CI_PICK_CONFIG = "config/lekiwi_pick_ci_config.txt"


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def source_file(root, name):
    relative = PurePosixPath(name)
    if relative.is_absolute() or ".." in relative.parts or str(relative) != name:
        raise ValueError(f"invalid manifest path: {name}")
    path = root / name
    if not path.resolve().is_relative_to(root):
        raise ValueError(f"file points outside runtime directory: {name}")
    if not path.is_file() or path.stat().st_size == 0:
        raise ValueError(f"missing or empty runtime file: {name}")
    return path


def inspect_elf(path, *, executable):
    with path.open("rb") as stream:
        header = stream.read(20)
    if (len(header) != 20 or header[:6] != b"\x7fELF\x02\x01"
            or struct.unpack_from("<H", header, 18)[0] != 183):
        raise ValueError(f"expected a 64-bit little-endian AArch64 ELF: {path.name}")
    elf_type = struct.unpack_from("<H", header, 16)[0]
    # ET_REL (compiler object files) cannot be installed as programs or libraries.
    if executable:
        if elf_type not in {2, 3}:  # ET_EXEC or ET_DYN (PIE)
            raise ValueError(f"expected an executable ELF (ET_EXEC or PIE): {path.name}")
    elif elf_type != 3:  # ET_DYN
        raise ValueError(f"expected a shared-library ELF (ET_DYN): {path.name}")
    dynamic = subprocess.check_output(["readelf", "-d", str(path)], text=True)
    if elf_type == 3:
        # Shared libraries also use ET_DYN; require a PIE flag or interpreter.
        is_pie = re.search(r"\(FLAGS_1\).*\bPIE\b", dynamic)
        if not is_pie:
            segments = subprocess.check_output(["readelf", "-l", str(path)], text=True)
            is_pie = re.search(r"^\s*INTERP\s", segments, re.MULTILINE)
        if executable and not is_pie:
            raise ValueError(f"expected a PIE executable, not a shared library: {path.name}")
        if not executable and is_pie:
            raise ValueError(f"expected a shared library, not a PIE executable: {path.name}")
    return set(re.findall(r"\(NEEDED\).*?\[(.*?)\]", dynamic))


def collect_runtime(root):
    original_manifest = source_file(root, "package-manifest.json").read_bytes()
    manifest = json.loads(original_manifest)
    if manifest.get("architecture") != "aarch64":
        raise ValueError("source manifest must describe an aarch64 runtime")
    commit = manifest.get("aka", {}).get("commit", "")
    if not re.fullmatch(r"[0-9a-f]{40}", commit):
        raise ValueError("source manifest must record the original AKA commit")
    hashes = manifest.get("files", {})
    if not isinstance(hashes, dict) or not REQUIRED.issubset(hashes):
        raise ValueError("source manifest does not cover the complete single runtime")
    if not any(name.startswith("licenses/") for name in hashes):
        raise ValueError("source manifest does not include third-party licenses")

    payload = {}
    for name, expected in sorted(hashes.items()):
        if (PurePosixPath(name).parts[0] not in {"bin", "lib", "models", "config", "licenses"}
                and name not in REQUIRED and name != DEMO_LAUNCHER):
            raise ValueError(f"unexpected file in runtime manifest: {name}")
        path = source_file(root, name)
        data = path.read_bytes()
        if sha256(data) != expected:
            raise ValueError(f"source manifest checksum mismatch: {name}")
        executable = name.startswith("bin/") or name.endswith(".sh")
        if executable and not path.stat().st_mode & 0o111:
            raise ValueError(f"runtime entry is not executable: {name}")
        payload[name] = (data, 0o755 if executable else 0o644)

    needed = set()
    for name in hashes:
        if name.startswith(("bin/", "lib/")):
            needed.update(inspect_elf(root / name, executable=name.startswith("bin/")))
    provided = {PurePosixPath(name).name for name in hashes if name.startswith("lib/")}
    missing = needed - provided - SYSTEM_LIBRARIES
    if missing:
        raise ValueError("unbundled application dependencies: " + ", ".join(sorted(missing)))
    payload["package-manifest.json"] = (original_manifest, 0o644)
    return payload, manifest, sorted(needed - provided)


def add_member(archive, name, data, mode):
    member = tarfile.TarInfo("aka/" + name)
    member.size = len(data)
    member.mode = mode
    member.mtime = 0
    member.uid = member.gid = 0
    member.uname = member.gname = "root"
    archive.addfile(member, io.BytesIO(data))


def runtime_readme(version, includes_demo, includes_pick_offsets, includes_ci_pick_config):
    demo = ""
    if includes_demo:
        demo = """架空车轮并将网球放在摄像头视野内，运行一次完整演示：

```bash
./run_single_pick_demo_once.sh
```

演示要求实际识球，抓放阶段使用模拟条件。首轮执行失败且恢复到 CARRY 后重试一次。

"""
    pick_offsets = ""
    if includes_ci_pick_config:
        pick_offsets = """完整 CI 读取 config/lekiwi_pick_ci_config.txt，演示使用本机抓取配置。
短 CI 优先读取单双客户机共用的 ../config/lekiwi_pick_park_config.txt，独立安装时读取本目录的 config/lekiwi_pick_park_config.txt。
短流程在模拟夹取和收臂后停车退出。姿态检查不驱动电机：

```bash
./run_single_pick_ci_once.sh --pick-park 28.0
LD_LIBRARY_PATH="$PWD/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  ./bin/tennis test-new-arm auto config-check --pick-park config/lekiwi_pick_park_config.txt
```

"""
    elif includes_pick_offsets:
        pick_offsets = """单轮演示和单轮 CI 读取 config/lekiwi_pick_once_offsets.txt，将三项夹取
偏移叠加到本机原抓球配置上。可先检查抓取轨迹范围，检查过程不驱动电机：

```bash
LD_LIBRARY_PATH="$PWD/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  ./bin/tennis test-new-arm auto config-check config/lekiwi_pick_once_offsets.txt
```

调整偏移后，重新启动单轮测试生效。

"""
    return f"""# AKA 单客户机运行包 {version}

包含 AArch64 bin/tennis、实际运行库、模型、参考配置与免编译启动脚本。
适用于 RK3588 上的配套 StarryOS 或 Linux；相机为 UVC，电机通过 Feetech
USB 控制板（1a86:55d3）连接。Linux 下需 root 或相应 USB 设备权限。

首次安装可将 aka/ 放到 /opt/aka。更新前停止程序、保留旧目录，沿用本机
config/ 标定与抓取参数。包内配置只作参考，不应覆盖本机实际标定。

在包目录执行：

```bash
sha256sum -c SHA256SUMS
./run_single_vision_once.sh
./run_single_pick.sh
```

视觉检查仅使用相机/NPU。run_single_pick.sh 会驱动底盘和机械臂，运行前确认
车轮架空或现场活动区域安全。Ctrl+C 停止程序。

{demo}架空有限功能检查（统计两段推理窗口的综合帧率，执行模拟夹放）：

```bash
./run_single_pick_ci_once.sh 28.0
```

{pick_offsets}Linux 下使用 sudo 运行需要访问 USB 的命令。发布来源和构建信息见
package-manifest.json 与 runtime-package.json；配置可修改，不纳入 SHA256SUMS。
系统需提供兼容的 AArch64 基础运行时，本包不包含操作系统内核。
""".encode()


def package(args):
    if not shutil.which("readelf"):
        raise ValueError("readelf is required to check runtime dependencies")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", args.version):
        raise ValueError("version may only contain letters, digits, dots, underscores and hyphens")
    root = args.runtime_dir.resolve()
    payload, original, system_libraries = collect_runtime(root)
    payload["README.md"] = (
        runtime_readme(args.version, DEMO_LAUNCHER in payload, PICK_OFFSETS in payload,
                       CI_PICK_CONFIG in payload), 0o644,
    )
    metadata = {
        "schema_version": 1,
        "package": "aka-rk3588-single-aarch64",
        "version": args.version,
        "artifact_origin": original.get("artifact_origin", "existing-runtime-copy"),
        "recompiled": original.get("source_identity", {}).get("artifact_rebuilt_for_release", False),
        "aka": original["aka"],
        "source_manifest_sha256": sha256(payload["package-manifest.json"][0]),
        "system_libraries": system_libraries,
        "entrypoint": "./run_single_pick.sh",
        "guest_install_path": "/opt/aka",
        "mutable_configuration": "config/",
        "requires": "Compatible StarryOS or Linux on RK3588, UVC camera and Feetech USB controller 1a86:55d3",
    }
    payload["runtime-package.json"] = (
        (json.dumps(metadata, ensure_ascii=False, indent=2) + "\n").encode(), 0o644,
    )
    checksums = "".join(
        f"{sha256(data)}  {name}\n"
        for name, (data, _) in sorted(payload.items()) if not name.startswith("config/")
    )
    payload["SHA256SUMS"] = (checksums.encode(), 0o644)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    name = f"aka-rk3588-single-aarch64-{args.version}.tar.xz"
    destination = args.output_dir / name
    checksum_file = args.output_dir / (name + ".sha256")
    if destination.exists() or checksum_file.exists():
        raise ValueError(f"output already exists; choose a new version or output directory: {name}")
    with tempfile.TemporaryDirectory(prefix="aka-single-package-") as temporary:
        archive_path = Path(temporary) / name
        with tarfile.open(archive_path, "w:xz", format=tarfile.PAX_FORMAT) as archive:
            directory = tarfile.TarInfo("aka")
            directory.type = tarfile.DIRTYPE
            directory.mode = 0o755
            archive.addfile(directory)
            for member_name, (data, mode) in sorted(payload.items()):
                add_member(archive, member_name, data, mode)
        digest = sha256(archive_path.read_bytes())
        # Exclusive creation keeps existing versioned artifacts intact.
        with destination.open("xb") as target, archive_path.open("rb") as source:
            shutil.copyfileobj(source, target)
    with checksum_file.open("x") as target:
        target.write(f"{digest}  {name}\n")
    print(f"Runtime package: {destination}")
    print(f"SHA256: {digest}")
    print(f"Original AKA commit: {original['aka']['commit']}")
    print("Copied existing runtime files; no compilation or robot execution performed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime-dir", required=True, type=Path,
                        help="complete runtime copied from the board, including package-manifest.json")
    parser.add_argument("--version", required=True, help="release version or original source revision")
    parser.add_argument("--output-dir", type=Path, default=PROJECT / "packages")
    args = parser.parse_args()
    try:
        package(args)
    except (ValueError, OSError, KeyError, TypeError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
