#!/usr/bin/env python3
"""
Is everything of ours invisible on the network? Run before every field day, with the
mission running:

    python3 tools/check_ros_isolation.py

Lists each running program that has a ROS variable or has loaded the ROS library,
with its ROS domain and discovery range as it was STARTED (/proc/<pid>/environ).
Exit code 0: every program in ROS is on LOCALHOST, and the guest export publisher,
if it runs, is in domain 40 on SUBNET. Exit code 1: something is not; its line says
what. Plain shells that only have ROS sourced are counted, never an error (a program
started from one would be, if the shell is not on LOCALHOST: they are listed then).

Standard library only.
"""

import os
import sys

PUBLISHER = "guest_export_publisher.py"
GUEST_DOMAIN, GUEST_RANGE = 40, "SUBNET"
LIBRARIES = ("/librcl.so", "/librmw_implementation.so")


def read(path):
    with open(path, "rb") as f:
        return f.read()


def processes(proc="/proc"):
    """(pid, argv, env, joined) of every process we may read; joined: the ROS library
    is loaded, so it is (or is about to be) in a ROS graph."""
    for name in sorted((n for n in os.listdir(proc) if n.isdigit()), key=int):
        base = os.path.join(proc, name)
        try:
            argv = [a.decode("utf-8", "replace") for a in read(os.path.join(base, "cmdline")).split(b"\0") if a]
            env = dict(e.decode("utf-8", "replace").split("=", 1)
                       for e in read(os.path.join(base, "environ")).split(b"\0") if b"=" in e)
            maps = read(os.path.join(base, "maps")).decode("utf-8", "replace")
        except OSError:                 # gone, or another user's
            continue
        yield int(name), argv, env, any(lib in maps for lib in LIBRARIES)


def is_publisher(argv):
    """The program itself, not a `ros2 run` that started it."""
    return any(os.path.basename(a) == PUBLISHER for a in argv[:2])


def judge(argv, env, joined):
    """('ok' | 'note' | 'bad', why) of one process, or None when it has nothing of ROS."""
    ros = joined or any(k.startswith("ROS_") for k in env)
    if not ros:
        return None
    domain = env.get("ROS_DOMAIN_ID") or "0"
    rng = env.get("ROS_AUTOMATIC_DISCOVERY_RANGE") or ""
    peers = env.get("ROS_STATIC_PEERS")
    if is_publisher(argv):
        if domain != str(GUEST_DOMAIN) or rng != GUEST_RANGE:
            return "bad", f"the export publisher must be in domain {GUEST_DOMAIN} on {GUEST_RANGE}"
        return "ok", "the export publisher"
    if not joined:
        return ("ok", "shell") if rng == "LOCALHOST" else ("note", "not in ROS, but what it starts may not be on LOCALHOST")
    if rng != "LOCALHOST":
        return "bad", "not on LOCALHOST: stop it and start it again from a shell on LOCALHOST"
    if peers:
        return "bad", f"ROS_STATIC_PEERS is set ({peers})"
    return "ok", ""


def main(proc="/proc"):
    counts = {"ok": 0, "note": 0, "bad": 0}
    joined_domains = set()
    print(f"{'':5}{'pid':>8}  {'domain':>6}  {'range':<10}  program")
    for pid, argv, env, joined in processes(proc):
        verdict = None if pid == os.getpid() else judge(argv, env, joined)
        if verdict is None:
            continue
        level, why = verdict
        if level == "ok" and why == "shell":
            continue
        counts[level] += 1
        domain = env.get("ROS_DOMAIN_ID") or "0"
        if joined and not is_publisher(argv):
            joined_domains.add(domain)
        mark = {"ok": "ok", "note": "note", "bad": "BAD"}[level]
        print(f"{mark:<5}{pid:>8}  {domain:>6}  {env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') or 'not set':<10}  "
              f"{' '.join(argv)[:90]}" + (f"   <- {why}" if why else ""))
    print(f"\n{counts['ok']} ok, {counts['bad']} bad, {counts['note']} notes; "
          f"our ROS domain: {', '.join(sorted(joined_domains)) or 'nothing of ours is running'}")
    print("ISOLATED" if not counts["bad"] else "NOT ISOLATED")
    return 1 if counts["bad"] else 0


if __name__ == "__main__":
    sys.exit(main())
