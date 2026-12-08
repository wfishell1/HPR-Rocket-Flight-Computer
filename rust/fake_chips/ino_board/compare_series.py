#!/usr/bin/env python3
"""Fly a series of OpenRocket flights through BOTH flight computers on the fake chips and
compare what they did.

For every OpenRocket export (OpenRocket/series/*.csv plus the two original exports):
  1. Parser/openrocket_to_test.py turns it into sensor data (fixed noise seed)
  2. ./ino_board        runs the ORIGINAL firmware (Main Code/*.ino, unchanged)
  3. rust sim --drivers runs the Rust port (real Rust drivers), both on the same fake chips
  4. events, pyro firings, radio packets and the SD log are collected and compared

Writes out/series/results.json.

usage: python3 compare_series.py      (after `make ino_board` and `cargo build --release -p sim`)
"""

import csv
import glob
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "../../.."))
OPENROCKET = os.path.join(REPO, "OpenRocket")
PARSER = os.path.join(REPO, "Parser/openrocket_to_test.py")
RUST_SIM = os.path.join(REPO, "rust/target/release/sim")
INO = os.path.join(HERE, "ino_board")
OUT = os.path.join(HERE, "out/series")

# radio event codes (declarations.h / flight::settings::RadioEvent)
NAMES = ["Preflight", "Liftoff", "Booster_Burnout", "Apogee", "Fire_Apogee", "Separation", "Fire_Mains",
         "Under_Chute", "Eject_Booster", "Fire_Sustainer", "Sustainer_Ignition", "Sustainer_Burnout",
         "Fire_Airstart1", "Airstart1_Ignition", "Airstart1_Burnout", "Fire_Airstart2", "Airstart2_Ignition",
         "Airstart2_Burnout", "NoFire_Rotn_Limit", "NoFire_Alt_Limit", "NoFire_RotnAlt_Limit", "Booster_Apogee",
         "Fire_Booster_Apogee", "Booster_Separation", "Fire_Booster_Mains", "Booster_Under_Chute", "Time_Limit",
         "Touchdown"]


def name(code):
    return NAMES[code] if 0 <= code < len(NAMES) else str(code)


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.stderr.write(" ".join(cmd) + "\n" + r.stdout[-2000:] + r.stderr[-2000:])
        raise SystemExit(1)
    return r.stdout + r.stderr


def openrocket_info(path):
    """Conditions and OpenRocket's own flight events from the export's comments."""
    events, sim, rows, header = [], None, [], None
    for line in open(path, encoding="utf-8"):
        if line.startswith("#"):
            m = re.match(r"#\s*Event (\w+) occurred at t=([\d.eE+-]+)", line)
            if m:
                events.append((m.group(1), float(m.group(2))))
            elif sim is None and line.strip("# \n"):
                sim = line.strip("# \n")
            elif "Time (s)" in line:
                header = [h.strip() for h in line.lstrip("# ").split(",")]
            continue
        rows.append(line.strip().split(","))
    col = {h: i for i, h in enumerate(header)}

    def series(h):
        out = []
        for r in rows:
            try:
                out.append(float(r[col[h]]))
            except (ValueError, IndexError):
                out.append(float("nan"))
        return out

    alt = series("Altitude (m)")
    thrust = series("Thrust (N)")
    t = series("Time (s)")
    wind = series("Wind velocity (m/s)")
    impulse = sum((thrust[i] + thrust[i + 1]) / 2 * (t[i + 1] - t[i]) for i in range(len(t) - 1)
                  if thrust[i] == thrust[i] and thrust[i + 1] == thrust[i + 1])
    return {
        "events": events,
        "apogee_m": max(a for a in alt if a == a),
        "total_impulse_ns": impulse,
        "wind_mps": sum(w for w in wind if w == w) / max(1, sum(1 for w in wind if w == w)),
        "ref_diameter_cm": series("Reference length (cm)")[0],
        "liftoff_mass_g": series("Mass (g)")[0],
    }


def read_events_ino(path):
    out = []
    for r in csv.DictReader(open(path)):
        t, c = float(r["flight_time_s"]), int(r["code"])
        if c == 0 and t < 0:
            continue  # power-on Preflight
        out.append({"t": round(t, 4), "name": name(c)})
    return out


def read_events_rust(path):
    return [{"t": round(float(r["time_s"]), 4), "name": r["name"]} for r in csv.DictReader(open(path))]


def read_pyro(path):
    return [{"t": round(float(r["time_s"]), 4), "ch": int(r["channel"]), "on": r["level"] == "1"}
            for r in csv.DictReader(open(path))]


def read_radio(path):
    rows = list(csv.DictReader(open(path)))
    modems = sorted({(int(r["sf"]), int(r["bw_hz"]), r["implicit"] == "1") for r in rows})
    return {
        "packets": len(rows),
        "modem": [{"sf": m[0], "bw_hz": m[1], "implicit": m[2]} for m in modems],
        "freq_hz": sorted({int(r["freq_hz"]) for r in rows}),
        "power_dbm": sorted({int(r["power_dbm"]) for r in rows}),
        "airtime_ms": sorted({float(r["airtime_ms"]) for r in rows}),
    }


def sd_lines(path):
    if not os.path.exists(path):
        return None
    with open(path, "rb") as f:
        return f.read().count(b"\n")


def compare(a, b):
    """Event-by-event comparison of two event lists."""
    same_sequence = [e["name"] for e in a] == [e["name"] for e in b]
    deltas = [round(y["t"] - x["t"], 4) for x, y in zip(a, b)] if same_sequence else []
    return same_sequence, deltas


def fly(label, csv_path, profile, rocket, conditions, mask=None):
    os.makedirs(OUT, exist_ok=True)
    sensors = os.path.join(OUT, label + "_sensors.csv")
    run(["python3", PARSER, csv_path, "-o", sensors])
    ino_prefix = os.path.join(OUT, label + "_ino")
    cmd = [INO, sensors, "--profile", profile, "--out", ino_prefix]
    if mask is not None:
        cmd += ["--ematches", str(mask)]
    run(cmd)
    cmd = [RUST_SIM, sensors, "--profile", profile, "--drivers", "--gyro"]
    if mask is not None:
        cmd += ["--ematches", str(mask)]
    run(cmd)
    stem = sensors[:-4]

    ino = {
        "events": read_events_ino(ino_prefix + "_events.csv"),
        "pyro": read_pyro(ino_prefix + "_pyro.csv"),
        "radio": read_radio(ino_prefix + "_radio.csv"),
        "sd_lines": sd_lines(ino_prefix + "_sd_FLIGHT01.txt"),
    }
    rust = {
        "events": read_events_rust(stem + "_rust_drivers_events.csv"),
        "pyro": read_pyro(stem + "_rust_drivers_pyro.csv"),
        "radio": read_radio(stem + "_rust_drivers_radio.csv"),
        "sd_lines": sd_lines(stem + "_rust_drivers_sdcard_FLIGHT01.txt"),
    }
    same_seq, deltas = compare(ino["events"], rust["events"])
    fires = lambda p: [(x["ch"]) for x in p if x["on"]]
    pyro_same = fires(ino["pyro"]) == fires(rust["pyro"])
    pyro_deltas = [round(y["t"] - x["t"], 4) for x, y in zip([p for p in ino["pyro"] if p["on"]], [p for p in rust["pyro"] if p["on"]])] if pyro_same else []
    result = {
        "label": label,
        "rocket": rocket,
        "profile": profile,
        "conditions": conditions,
        "ematch_mask": mask,
        "openrocket": openrocket_info(csv_path),
        "source": os.path.relpath(csv_path, REPO),
        "ino": ino,
        "rust": rust,
        "same_event_sequence": same_seq,
        "event_deltas_s": deltas,
        "same_pyro_channels": pyro_same,
        "pyro_deltas_s": pyro_deltas,
    }
    worst = max([abs(d) for d in deltas + pyro_deltas] or [float("nan")])
    print(f"{label:38s} events {'SAME' if same_seq else 'DIFF'}  pyro {'SAME' if pyro_same else 'DIFF'}  worst dt {worst:.3f} s")
    return result


def main():
    flights = []
    for path in sorted(glob.glob(os.path.join(OPENROCKET, "series", "*.csv"))):
        base = os.path.basename(path)[:-4]
        two = base.startswith("2_Stage")
        m = re.search(r"wind(\d+)_rod(\d+)", base)
        cond = {"wind_mps": float(m.group(1)), "rod_angle_deg": float(m.group(2))} if m else {"wind_mps": 0.0, "rod_angle_deg": 0.0}
        motor = "I59WN" if "I59" in base else ("H148R + H148R" if two else "H148R")
        flights.append((base, path, "2" if two else "S", ("Two stage HPR" if two else "Single stage HPR") + f" ({motor})", cond, None))
    # the two original exports
    flights.append(("original_2_Stage", os.path.join(OPENROCKET, "2_Stage_High_Powered_Rocket_Test.csv"), "2",
                    "Two stage HPR (original export)", {"wind_mps": 2.0, "rod_angle_deg": 0.0}, None))
    flights.append(("original_Single_Stage_model", os.path.join(OPENROCKET, "Single_Stage_High_Powered_Rocket_Test.csv"), "S",
                    "Single stage model rocket (original export)", {"wind_mps": 2.0, "rod_angle_deg": 0.0}, None))
    # failure cases: an e-match missing
    flights.append(("2_Stage_HPR_no_sustainer_ematch", os.path.join(OPENROCKET, "series", "2_Stage_HPR_wind2_rod0.csv"), "2",
                    "Two stage HPR (H148R + H148R)", {"wind_mps": 2.0, "rod_angle_deg": 0.0, "fault": "no e-match on pyro 2 (sustainer)"}, 0b1101))
    flights.append(("Single_Stage_HPR_no_main_ematch", os.path.join(OPENROCKET, "series", "Single_Stage_HPR_wind2_rod0.csv"), "S",
                    "Single stage HPR (H148R)", {"wind_mps": 2.0, "rod_angle_deg": 0.0, "fault": "no e-match on pyro 4 (main)"}, 0b0100))

    results = [fly(*f) for f in flights]
    with open(os.path.join(OUT, "results.json"), "w") as f:
        json.dump(results, f, indent=1)
    print("wrote", os.path.join(OUT, "results.json"))


if __name__ == "__main__":
    main()
