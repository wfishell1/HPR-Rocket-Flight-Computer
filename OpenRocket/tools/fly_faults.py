#!/usr/bin/env python3
"""Fly every fault case (inject_faults.py) through the original C++, the Rust flight loop and the
strangelove driver tasks, and print when each one fired its parachute charges.

    python3 fly_faults.py
"""
import csv
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
FAULTS = os.path.join(REPO, "OpenRocket", "faults")
INO = os.path.join(REPO, "rust", "fake_chips", "ino_board")
sys.path.insert(0, HERE)
from inject_faults import CASES  # noqa: E402


def run(cmd, cwd, ok=(0,)):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if r.returncode not in ok:
        sys.exit(f"{' '.join(cmd)} failed ({r.returncode}):\n{r.stdout[-2000:]}{r.stderr[-2000:]}")
    return r


def charges(path):
    """'drogue 9.40, main 33.21' from a list of fire pin changes."""
    on, off = {}, set()
    with open(path) as f:
        for r in csv.DictReader(f):
            ch = int(r["channel"])
            if r["level"] == "1":
                on.setdefault(ch, float(r["time_s"]))
            elif ch in on:
                off.add(ch)
    text = []
    for ch, name in ((3, "drogue"), (4, "main")):
        stuck = " PIN STUCK ON" if ch in on and ch not in off else ""
        text.append(f"{name} {on[ch]:.2f}{stuck}" if ch in on else f"no {name}")
    return ", ".join(text)


def main():
    print(run([sys.executable, os.path.join(HERE, "inject_faults.py")], HERE).stdout)
    run(["make", "ino_board"], INO)
    run(["cargo", "build", "--release", "-p", "sim"], os.path.join(REPO, "rust"))
    run(["cargo", "build", "--release"], os.path.join(REPO, "rust", "driver_tasks"))
    for name in CASES:
        flight = os.path.join(FAULTS, name + ".csv")
        out = os.path.join(FAULTS, name)
        cpp = run(["./ino_board", flight, "--profile", "S", "--out", out + "_cpp"], INO, ok=(0, 3))
        hung = [line.split("at flight time ")[1] for line in cpp.stderr.splitlines() if "HUNG" in line]
        run(["cargo", "run", "-q", "--release", "-p", "sim", "--", flight, "--drivers"], os.path.join(REPO, "rust"))
        run(["cargo", "run", "-q", "--release", "--", flight, out + "_tasks_pyro.csv"], os.path.join(REPO, "rust", "driver_tasks"))
        print(name)
        print(f"  C++           {charges(out + '_cpp_pyro.csv')}{'   HUNG at ' + hung[0] if hung else ''}")
        print(f"  Rust loop     {charges(out + '_rust_drivers_pyro.csv')}")
        print(f"  Driver tasks  {charges(out + '_tasks_pyro.csv')}", flush=True)


if __name__ == "__main__":
    main()
