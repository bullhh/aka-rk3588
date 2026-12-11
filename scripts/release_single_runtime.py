#!/usr/bin/env python3
"""Publish an existing single-guest runtime package with GitHub CLI."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import tarfile
import tempfile
from urllib.parse import quote


PROJECT = Path(__file__).resolve().parents[1]


def command(*args):
    return subprocess.run(args, cwd=PROJECT, text=True, capture_output=True, check=True).stdout.strip()


def api(endpoint, *, missing_ok=False):
    result = subprocess.run(
        ["gh", "api", "--hostname", "github.com", "--method", "GET", endpoint],
        cwd=PROJECT, text=True, capture_output=True,
    )
    if result.returncode:
        if missing_ok and "(HTTP 404)" in result.stderr:
            return None
        raise ValueError(result.stderr.strip() or result.stdout.strip() or "GitHub API request failed")
    return json.loads(result.stdout)


def inspect_package(path):
    checksum = Path(str(path) + ".sha256")
    expected = checksum.read_text().strip()
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if expected != f"{digest}  {path.name}":
        raise ValueError(f"invalid or mismatched SHA256 file: {checksum}")
    with tarfile.open(path, "r:xz") as archive:
        with archive.extractfile("aka/runtime-package.json") as stream:
            metadata = json.load(stream)
    if metadata.get("package") != "aka-rk3588-single-aarch64":
        raise ValueError("archive is not an AKA single-guest AArch64 runtime package")
    return checksum, digest, metadata


def release_notes(tag, repo, path, digest, metadata):
    source = metadata["aka"]["commit"]
    instructions = f"https://github.com/{repo}/blob/{quote(tag, safe='')}/packages/README.md"
    return f"""AArch64 robot runtime exported from the accepted BallPick-Robot-Real StarryOS single-guest deployment.

Includes the perception program, RKNN/UVC/USB/JPEG/udev libraries, model, reference configuration and launch scripts. No compilation is needed for installation.

- AKA source: `{source}`
- Install inside the perception guest at `/opt/aka`. Preserve the robot's existing `config/` when upgrading.
- Includes separate Demo, full CI and pickup-and-park launchers.
- Requires the matching RK3588 system environment, UVC camera and Feetech USB controller (1a86:55d3).
- The shared StarryOS guest disk and boot configuration are available in the companion [dual-guest release](https://github.com/{repo}/releases/tag/{quote(tag.removeprefix("single-"), safe='')}).
- [Installation and usage]({instructions})

Download `{path.name}` and `{path.name}.sha256`, then verify:

```bash
sha256sum -c {path.name}.sha256
```

SHA256: `{digest}`
"""


def publish(args):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", args.tag):
        raise ValueError("tag may only contain letters, digits, dots, underscores and hyphens")
    command("git", "check-ref-format", "refs/tags/" + args.tag)
    if args.package is None:
        packages = sorted((PROJECT / "packages").glob("aka-rk3588-single-aarch64-*.tar.xz"))
        if len(packages) != 1:
            raise ValueError("expected exactly one runtime package; select one with --package")
        path = packages[0]
    else:
        path = args.package.resolve()
    if not path.resolve().is_relative_to(PROJECT):
        raise ValueError("release package must be inside this repository and committed")
    checksum, digest, metadata = inspect_package(path)
    head = command("git", "rev-parse", "HEAD")
    branch = command("git", "symbolic-ref", "--quiet", "--short", "HEAD")
    remote = command("git", "remote", "get-url", "origin")
    match = re.fullmatch(
        r"(?:git@github\.com:|https://github\.com/|ssh://git@github\.com/)"
        r"([A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+?)(?:\.git)?/?", remote,
    )
    if not match:
        raise ValueError("origin must be a github.com SSH or HTTPS repository URL")
    repo = match.group(1)
    title = f"AKA Single-Guest AArch64 Runtime Package {args.tag}"
    notes = release_notes(args.tag, repo, path, digest, metadata)
    dirty = command("git", "status", "--porcelain")
    print(f"Repository: {repo}\nTarget: {branch} ({head})\nTitle: {title}")
    print(f"Assets: {path.name}, {checksum.name}\nSHA256: {digest}", flush=True)
    if args.dry_run:
        if dirty:
            print("Before publishing, commit the local changes and push the branch to origin.")
        print("Dry run: local checks only; GitHub login, remote branch and tag are not checked.")
        print("No release or tag created.\n\nRelease notes:\n" + notes)
        return
    if dirty:
        raise ValueError("commit local changes and push the branch before publishing")
    command("git", "ls-files", "--error-unmatch", "--", str(path.relative_to(PROJECT)),
            str(checksum.relative_to(PROJECT)))
    if not shutil.which("gh"):
        raise ValueError("GitHub CLI is required; install gh and run gh auth login")
    prefix = f"repos/{repo}"
    remote_branch = api(f"{prefix}/git/ref/heads/{quote(branch, safe='')}")
    if remote_branch["object"]["sha"] != head:
        raise ValueError(f"origin/{branch} does not match HEAD; push the intended commit first")
    if api(f"{prefix}/releases/tags/{args.tag}", missing_ok=True) is not None:
        raise ValueError(f"release {args.tag} already exists; existing releases are not overwritten")
    tag = api(f"{prefix}/git/ref/tags/{args.tag}", missing_ok=True)
    if tag is not None:
        commit = api(f"{prefix}/commits/{args.tag}")
        if commit["sha"] != head:
            raise ValueError(f"existing tag {args.tag} points to a different commit")
    # Upload to a draft first, so a failed asset upload cannot publish a partial release.
    url = f"https://github.com/{repo}/releases/tag/{args.tag}"
    with tempfile.TemporaryDirectory(prefix="aka-release-") as temporary:
        notes_file = Path(temporary) / "notes.md"
        notes_file.write_text(notes)
        try:
            created_url = command(
                "gh", "release", "create", args.tag, str(path), str(checksum),
                "--repo", "github.com/" + repo, "--target", head, "--title", title,
                "--notes-file", str(notes_file), "--draft",
            )
            if not args.draft:
                command("gh", "release", "edit", args.tag,
                        "--repo", "github.com/" + repo, "--draft=false")
        except subprocess.CalledProcessError as error:
            raise ValueError(
                f"release operation failed: {error.stderr.strip()}\n"
                f"A draft may remain at https://github.com/{repo}/releases; inspect it before retrying."
            ) from error
    print(f"Draft created: {created_url}" if args.draft else f"Published: {url}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tag", help="release tag, for example v0.1.0")
    parser.add_argument("--package", type=Path, help="archive to upload; defaults to the only package")
    parser.add_argument("--dry-run", action="store_true", help="validate locally and preview without GitHub access")
    parser.add_argument("--draft", action="store_true", help="upload as a draft without publishing")
    args = parser.parse_args()
    try:
        publish(args)
    except subprocess.CalledProcessError as error:
        parser.exit(1, f"ERROR: {error.stderr.strip() or str(error)}\n")
    except (ValueError, OSError, KeyError, TypeError, tarfile.TarError) as error:
        parser.exit(1, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
