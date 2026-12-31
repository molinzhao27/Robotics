"""Portable first-party Landlock confinement helper (Linux only, no host-specific paths).

Usage: confine.py WRITABLE_DIR [--ro PATH]... -- COMMAND...

Applies Linux Landlock (ABI >= 3) read-only access to standard system paths plus explicit
--ro paths, read/write access to safe /dev/* null/random devices and WRITABLE_DIR only,
sets PR_SET_NO_NEW_PRIVS, and writes WRITABLE_DIR/exit.json with return code or signal.
Network denial (RestrictAddressFamilies=AF_UNIX) and cgroup CPU/RAM/Nice caps are applied
by the caller via systemd-run --user.
"""
from __future__ import annotations

import ctypes
import json
import os
import signal
import subprocess
import sys

LIBC = ctypes.CDLL(None, use_errno=True)
READ = (1 << 0) | (1 << 2) | (1 << 3)  # execute, read file, read directory
DEVICE = (1 << 1) | (1 << 2)  # write, read
FULL = (1 << 15) - 1  # filesystem rights up to Landlock ABI 3
SYSTEM = ["/usr", "/lib", "/lib64", "/bin", "/etc", "/proc", "/sys/devices/system", "/run/systemd/resolve"]
DEVICES = ["/dev/null", "/dev/zero", "/dev/full", "/dev/urandom", "/dev/random"]

# Linux x86_64/arm64 syscall numbers for landlock_{create_ruleset,add_rule,restrict_self}
SYS_LANDLOCK_CREATE_RULESET = 444
SYS_LANDLOCK_ADD_RULE = 445
SYS_LANDLOCK_RESTRICT_SELF = 446
PR_SET_NO_NEW_PRIVS = 38


class Ruleset(ctypes.Structure):
    _fields_ = [("fs", ctypes.c_uint64)]


class PathRule(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("allowed", ctypes.c_uint64), ("fd", ctypes.c_int32)]


def _check(value: int, what: str) -> int:
    if value < 0:
        raise OSError(ctypes.get_errno(), what)
    return value


def confine(writable: str, readable: list[str]) -> None:
    if sys.platform != "linux":
        raise RuntimeError("confine.py is Linux-only (requires Landlock)")
    rules = _check(
        LIBC.syscall(SYS_LANDLOCK_CREATE_RULESET, ctypes.byref(Ruleset(FULL)), 8, 0),
        "landlock_create_ruleset",
    )
    for paths, access in ((SYSTEM + readable, READ), (DEVICES, DEVICE), ([writable], FULL)):
        for path in paths:
            if not os.path.exists(path):
                continue
            allowed = access if os.path.isdir(path) or access == DEVICE else access & ~(1 << 3)
            fd = os.open(path, os.O_PATH | os.O_CLOEXEC)
            try:
                _check(
                    LIBC.syscall(SYS_LANDLOCK_ADD_RULE, rules, 1, ctypes.byref(PathRule(allowed, fd)), 0),
                    path,
                )
            finally:
                os.close(fd)
    _check(LIBC.prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), "no_new_privs")
    _check(LIBC.syscall(SYS_LANDLOCK_RESTRICT_SELF, rules, 0), "landlock_restrict_self")


def main() -> int:
    split = sys.argv.index("--")
    writable, *rest = sys.argv[1:split]
    readable = rest[1::2]
    if not all(flag == "--ro" for flag in rest[::2]):
        raise SystemExit("expected --ro PATH pairs before --")
    confine(writable, readable)
    code = subprocess.run(sys.argv[split + 1 :], cwd=writable).returncode
    result = {"returncode": code, "signal": signal.Signals(-code).name if code < 0 else None}
    with open(os.path.join(writable, "exit.json"), "w", encoding="utf-8") as out:
        json.dump(result, out)
    return 128 - code if code < 0 else code


if __name__ == "__main__":
    raise SystemExit(main())
