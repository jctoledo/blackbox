"""Score beta.3 GPS CSV forecasts on matched fixes, with errors in km/h."""
import argparse
import csv
import math
from collections import defaultdict
from statistics import mean


def score(path):
    groups = defaultdict(list)
    active = 0
    with open(path, newline="", encoding="utf-8-sig") as source:
        rows = csv.DictReader(source)
        if "shadow_next_guard" not in (rows.fieldnames or []):
            raise ValueError(f"{path} has no beta.3 forecast columns")
        for row in rows:
            if row["rmc_active"] == "1":
                active += 1
            if not row["shadow_at_us"]:
                continue
            if int(row["shadow_at_us"]) > int(row["host_parse_us"]):
                raise ValueError("forecast time follows target parse")
            for scope in ("next", "probe"):
                prefix = f"shadow_{scope}_"
                if not row[prefix + "age_us"]:
                    continue
                age = int(row[prefix + "age_us"]) / 1e6
                anchor = int(row[prefix + "anchor_seq"])
                delta = int(row["rmc_seq"]) - anchor
                if delta <= 0 or (scope == "next" and delta != 1) or age <= 0:
                    continue
                hold = float(row[prefix + "hold"])
                target = float(row["speed_mps"])
                acceleration = (target - hold) / age
                maneuver = "braking" if acceleration < -0.5 else "accelerating" if acceleration > 0.5 else "steady"
                horizon = scope if scope == "next" else row[prefix + "checkpoint_ms"] + "ms"
                for model in ("hold", "guard", "imu", "blend"):
                    err = 3.6 * abs(float(row[prefix + model]) - target)
                    for bucket in ("all", maneuver):
                        groups[horizon, bucket, model].append(err)
    print(f"{path} | {active} active receiver rows")
    print("horizon group model n RMSE p95 max above_0.3_pct")
    for (horizon, group, model), errors in sorted(groups.items()):
        n = len(errors)
        p95 = sorted(errors)[math.ceil(.95 * n) - 1]
        print(horizon, group, model, n, f"{math.sqrt(mean(e*e for e in errors)):.3f}",
              f"{p95:.3f}", f"{max(errors):.3f}", f"{100*sum(e > .3 for e in errors)/n:.1f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+")
    for filename in parser.parse_args().csv:
        score(filename)
