"""Compare aligned horizontal tracks and quantify missing IMU prediction time.

Usage: python3 scripts/audit_drive_position.py session.csv gps.csv
Prints only aggregate values. Requires a single recorded boot.
"""
import argparse
import csv
import math
import statistics


def rows(path):
    with open(path, newline="") as stream:
        return [r for r in csv.DictReader(stream) if r["synthetic"] == "0"]


def audit(session, gps):
    fixes = [r for r in session if r["gps_valid"] == "1" and r["gps_age_ms"]
             and float(r["gps_age_ms"]) < 500 and all(r[k] for k in
             ("ekf_x", "ekf_y", "gps_lat", "gps_lon"))]
    if not fixes or len({r["gps_boot_id"] for r in fixes}) != 1:
        raise ValueError("expected paired positions from one boot")
    if {r["boot_id"] for r in gps} != {fixes[0]["gps_boot_id"]}:
        raise ValueError("receiver log does not match session boot")
    first = fixes[0]
    scale = 111320 * math.cos(math.radians(float(first["gps_lat"])))
    errors = []
    for r in fixes:
        east = scale * (float(r["gps_lon"]) - float(first["gps_lon"]))
        north = 111320 * (float(r["gps_lat"]) - float(first["gps_lat"]))
        errors.append(math.hypot(east - (float(r["ekf_x"]) - float(first["ekf_x"])),
                                 north - (float(r["ekf_y"]) - float(first["ekf_y"]))))
    print(f"Aligned pairs {len(errors)}, separation in m: median {statistics.median(errors):.1f}, "
          f"p95 {sorted(errors)[round(.95*(len(errors)-1))]:.1f}, maximum {max(errors):.1f}")
    elapsed = (int(gps[-1]["host_parse_us"]) - int(gps[0]["host_parse_us"])) / 1e6
    integrated = sum(float(r["imu_integrated_s"] or 0) for r in gps[1:])
    # Signed interval differences retain batch timing compensation across adjacent rows.
    # This measures a timing hypothesis; it does not replay the Kalman updates.
    missing = complex(0)
    for a, b in zip(gps, gps[1:]):
        dt = (int(b["host_parse_us"]) - int(a["host_parse_us"])) / 1e6
        if 0 <= dt < 1 and a["ekf_post_east_mps"] and a["ekf_post_north_mps"]:
            missing += (dt - float(b["imu_integrated_s"] or 0)) * complex(
                float(a["ekf_post_east_mps"]), float(a["ekf_post_north_mps"]))
    print(f"Host elapsed {elapsed:.2f} s, integrated {integrated:.2f} s ({integrated/elapsed:.1%})")
    print(f"Prior velocity times missing interval: east {missing.real:.0f} m, north {missing.imag:.0f} m")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session")
    parser.add_argument("gps")
    args = parser.parse_args()
    audit(rows(args.session), rows(args.gps))
