#!/usr/bin/env python3
"""Make copies of an OpenRocket flight with a hardware fault added to each.

    python3 inject_faults.py [sensors.csv] [--out DIR]

The flight itself isn't touched: every sensor value stays as OpenRocket gave it. Each copy gets one
extra column, `fault`, saying what is broken at that millisecond. The fake chips act on it, so the
C++ and Rust flight computers meet the same failure at the same moment.
"""
import argparse
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT = os.path.join(HERE, "..", "Single_Stage_High_Powered_Rocket_Test_sensors.csv")
END = float("inf")

# name: (fault, from s, to s), in OpenRocket time. Motor burns until about 3.8 s, drogue fires at
# about 9.4 s for 0.5 s.
CASES = {
    "0_no_fault": ("", 0, 0),
    "1_glitch_as_drogue_fires": ("i2c_silent", 9.5, 9.51),
    "2_bus_dropout_in_boost": ("i2c_silent", 2.5, 2.7),
    "3_magnetometer_comes_loose": ("mag_silent", 2.5, END),
    "4_voltage_dip_resets_imu": ("imu_reset", 2.5, 2.501),
}


def main():
    a = argparse.ArgumentParser()
    a.add_argument("flight", nargs="?", default=DEFAULT)
    a.add_argument("--out", default=os.path.join(HERE, "..", "faults"))
    a = a.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(a.flight) as f:
        header, *rows = f.read().splitlines()
    time = header.split(",").index("time_us")
    times = [int(r.split(",")[time]) for r in rows]

    for name, (fault, start, end) in CASES.items():
        hit = 0
        path = os.path.join(a.out, name + ".csv")
        with open(path, "w") as f:
            f.write(header + ",fault\n")
            for t, row in zip(times, rows):
                broken = start * 1e6 <= t < end * 1e6
                hit += broken
                f.write(f"{row},{fault if broken else ''}\n")
        print(f"{name}: {hit} of {len(rows)} rows marked {fault or '(none)'}")


if __name__ == "__main__":
    main()
