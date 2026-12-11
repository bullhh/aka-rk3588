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
    "bin/tennis-perception",
    "lib/librknnrt.so",
    "lib/libuvc.so.0",
    "lib/libusb-1.0.so.0",
    "lib/libturbojpeg.so.0",
    "lib/libjpeg.so.8",
    "lib/libudev.so.1",
    "models/tennis.rknn",
    "config/lekiwi_calibration.json",
    "config/lekiwi_pick_config.txt",
    "run_dual_pick.sh",
    "run_dual_pick_ci_once.sh",
}
SYSTEM_LIBRARIES = {
    "libc.so.6", "libm.so.6", "libpthread.so.0", "libdl.so.2",
    "librt.so.1", "libstdc++.so.6", "libgcc_s.so.1", "ld-linux-aarch64.so.1",
}
LAUNCHERS = {"run_dual_pick.sh", "run_dual_pick_ci_once.sh", "run_dual_pick_demo_once.sh"}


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
        raise ValueError("source manifest does not cover the complete dual runtime")
    if not any(name.startswith("licenses/") for name in hashes):
        raise ValueError("source manifest does not include third-party licenses")

    payload = {}
    for name, expected in sorted(hashes.items()):
        if (PurePosixPath(name).parts[0] not in {"bin", "lib", "models", "config", "licenses"}
                and name not in LAUNCHERS):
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


def runtime_readme(version):
    return f"""# AKA 双客户机运行包 {version}

此包包含从已有运行目录复制的 AArch64 感知程序、真实运行库、模型、配置与启动
脚本，未重新编译。原始源码版本和编译信息见 package-manifest.json，打包信息见
runtime-package.json。系统需提供兼容的 AArch64 Jammy 基础运行时。

将本目录放在感知客户机内部的 /opt/aka。独立 StarryOS 根盘需要在客户机关闭时
安装到根盘内部；仅放在板端 Linux 的 /opt/aka 或 /guest/aka 不会安装到客户机。
已有安装应保留旧版本和本机 config/，包内配置仅供参考，不能代替实际标定。

按现有配置启动 AxVisor 和两台客户机。在已经内置 AKA 的 Zephyr 控制台执行：

```text
aka run
aka status
```

看到 ZEPHYR_IVSHMEM_READY peer=0 后，在 StarryOS 控制台执行：

```bash
cd /opt/aka
./run_dual_pick.sh
```

配置通信成功时可看到 ROBOT_CONFIG_APPLIED 和 IVSHMEM_BIDIRECTIONAL_PASS，
随后持续输出识别状态。按 Ctrl+C 结束感知。

在运行目录中选择 Demo 或短 CI。机械动作前架空车轮并留出机械臂活动范围。
Demo 需要摄像头识别网球，短 CI 使用兼容 V2 协议的 Zephyr 控制端。

```bash
./run_dual_pick_demo_once.sh
./run_dual_pick_ci_once.sh --pick-park --min-fps 28
```

可在本目录执行 sha256sum -c SHA256SUMS 校验不可变文件；config/ 不纳入此校验。
使用现有的 AxVisor、StarryOS 和 Zephyr 环境。Linux 感知客户机使用其内核提供的匹配模块。
""".encode()


def package(args):
    if not shutil.which("readelf"):
        raise ValueError("readelf is required to check runtime dependencies")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", args.version):
        raise ValueError("version may only contain letters, digits, dots, underscores and hyphens")
    root = args.runtime_dir.resolve()
    payload, original, system_libraries = collect_runtime(root)
    payload["README.md"] = (runtime_readme(args.version), 0o644)
    metadata = {
        "schema_version": 1,
        "package": "aka-rk3588-dual-aarch64",
        "version": args.version,
        "artifact_origin": "existing-runtime-copy",
        "recompiled": False,
        "aka": original["aka"],
        "ivc_sdk": original.get("ivc_sdk"),
        "transport": original.get("transport"),
        "source_manifest_sha256": sha256(payload["package-manifest.json"][0]),
        "system_libraries": system_libraries,
        "entrypoint": "./run_dual_pick.sh",
        "guest_install_path": "/opt/aka",
        "mutable_configuration": "config/",
        "requires": "Compatible StarryOS or Linux guest and Zephyr with AKA control over IVC",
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
    name = f"aka-rk3588-dual-aarch64-{args.version}.tar.xz"
    destination = args.output_dir / name
    checksum_file = args.output_dir / (name + ".sha256")
    if destination.exists() or checksum_file.exists():
        raise ValueError(f"output already exists; choose a new version or output directory: {name}")
    with tempfile.TemporaryDirectory(prefix="aka-dual-package-") as temporary:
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
