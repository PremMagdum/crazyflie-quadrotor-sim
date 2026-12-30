"""The step 7 freeze check (results.md D0).

Before any evaluation run, the evaluation and Monte Carlo runners call check_freeze(). It
recomputes the SHA-256 of every frozen controller file and refuses to go on if any differs
from the value recorded in results.md D0, so the controllers that are evaluated are exactly
the ones that were frozen.

Text files are hashed with their line endings turned into LF first: that is the content git
stores. (On Windows with core.autocrlf, git writes CRLF to disk, which would change a plain
file hash without changing the file.) Binary files (.npz) are hashed as they are.

    python -m tools.freeze          # print each file's hash and whether it matches
"""

import hashlib
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# results.md D0. Copied by hand; a test checks that results.md has the same values.
FROZEN = {
    "config/pid_gains.yaml":
        "f4279ec41de23cc4160f7f7f35f9996d40e1c8ed7cf1bbe4e50cdc28edf874ad",
    "config/lqr_weights.yaml":
        "a5318057b9561ded4757e1a991e6d485e36b4fed1c532105229f3fa639eeef23",
    "matlab/lqr_design.npz":
        "b06137f90527233d21fb120c62f810a582ddd55289ebfa6a423fccdbc2f58c66",
    "quadsim/controllers/cascade.py":
        "fe65a9f174f8a4538b32af85e194cff34f98c1eec719050810738a228ca5038b",
    "quadsim/controllers/lqr.py":
        "39318e4596f7677a0596aa7693ea4fc226b02a265c184007709d7407123d4831",
    "quadsim/controllers/pid.py":
        "a1ed2613c48aaea0d28a36678d1001483436b545b10e5aeaee569b9160c5cc21",
}
BINARY_SUFFIXES = {".npz"}


def file_hash(path) -> str:
    """SHA-256 of a file as hex; text files with CRLF turned into LF first."""
    path = Path(path)
    data = path.read_bytes()
    if path.suffix not in BINARY_SUFFIXES:
        data = data.replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def freeze_report(root=ROOT, frozen=None) -> list:
    """One (file, expected, actual, matches) tuple per frozen file."""
    frozen = FROZEN if frozen is None else frozen
    rows = []
    for name, expected in frozen.items():
        path = Path(root) / name
        actual = file_hash(path) if path.exists() else "missing"
        rows.append((name, expected, actual, actual == expected))
    return rows


def check_freeze(root=ROOT, frozen=None) -> None:
    """Raise RuntimeError, naming the files, if any frozen file differs from results.md D0."""
    bad = [name for name, _, _, ok in freeze_report(root, frozen) if not ok]
    if bad:
        raise RuntimeError(
            "frozen controller files changed since results.md D0: " + ", ".join(bad)
            + ". The evaluation only runs the frozen controllers; a run after a change must "
            "be labelled post-decision (see results.md) and needs a new freeze record.")


def git_state(root=ROOT) -> str:
    """The current commit, with ' (uncommitted changes)' if the working tree is not clean;
    'unknown' if git is not available. Written into every evaluation output."""
    try:
        commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=root, capture_output=True,
                                text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain"], cwd=root,
                               capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"
    return commit + (" (uncommitted changes)" if dirty else "")


def main() -> int:
    ok = True
    for name, expected, actual, matches in freeze_report():
        print(f"{'ok  ' if matches else 'DIFF'} {name}  {actual}")
        ok = ok and matches
    print("all frozen files match results.md D0" if ok else "some files differ from D0")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
