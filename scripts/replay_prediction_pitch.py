"""Compare pitch compensation using the last prediction sample in each GPS window.

Run with one GPS CSV per drive. No coordinates are printed. Gyro rotation and
measured integration time are totals over each window. Firmware updates each
measured interval. The comparison freezes logged yaw and EKF bias.
"""
import argparse
import csv
import math
import statistics


def read_number(row, key):
    return float(row[key] or "nan")


def replay(path, continuous_only=False):
    with open(path, newline="") as stream:
        rows = list(csv.DictReader(stream))
    if len({r["boot_id"] for r in rows}) != 1:
        raise ValueError("split recording at boot boundaries")
    pitch = previous = previous_reported = None
    posterior_delta = 0j
    speed_errors = {"acceleration": [], "braking": [], "steady": []}
    groups = {"acceleration": [], "braking": [], "steady": []}
    for i, row in enumerate(rows):
        def val(key):
            return read_number(row, key)

        if row["ekf_outcome"] == "2":
            posterior_delta = 0j
        at = val("imu_sample_host_us")
        measured = val("imu_integrated_s")
        reported = math.radians(val("imu_sample_pitch_deg"))
        rotation = val("imu_gyro_pitch_delta_rad")
        if (not all(map(math.isfinite, (at, measured, reported, rotation)))
                or measured <= 0 or at == previous):
            if row["ekf_outcome"] == "1":
                kx, ky = val("ekf_gain_east"), val("ekf_gain_north")
                if math.isfinite(kx) and math.isfinite(ky):
                    posterior_delta = complex((1-kx)*posterior_delta.real,
                                              (1-ky)*posterior_delta.imag)
            continue
        if previous is None or not 0 < at - previous <= 200_000:
            pitch = reported
        else:
            # The export cannot locate a skip within the window. Where
            # measured time leaves a gap, approximate its angle change from
            # the two reported attitudes spanning that window.
            gap = (at - previous) * 1e-6 - measured
            predicted = pitch + (reported - previous_reported if gap > .000025 else rotation)
            pitch = predicted + measured / (5.0 + measured) * (reported - predicted)
        previous, previous_reported = at, reported
        course = math.atan2(val("ekf_gps_north_mps"), val("ekf_gps_east_mps"))
        yaw = val("imu_sample_yaw_rad")
        roll = math.radians(val("imu_sample_roll_deg"))
        x, y, z = [val(f"imu_sample_cal_body_{axis}_mps2") for axis in "xyz"]
        up = math.sin(roll)*y + math.cos(roll)*z
        left = math.cos(roll)*y - math.sin(roll)*z
        bias = (val("imu_sample_ekf_bias_east_mps2")*math.cos(course)
                + val("imu_sample_ekf_bias_north_mps2")*math.sin(course))
        def project(angle, bearing=yaw):
            level_x = math.cos(angle)*x + math.sin(angle)*up
            forward = level_x*math.cos(bearing-course) - left*math.sin(bearing-course) - bias
            return level_x, forward
        old_x, old_fwd = project(reported)
        new_x, new_fwd = project(pitch)
        # Compare baseline reconstruction to the device's logged rotated acceleration.
        actual = (val("imu_sample_rotated_east_mps2")*math.cos(course)
                  + val("imu_sample_rotated_north_mps2")*math.sin(course) - bias)
        delta_level = new_x - old_x
        prior_delta = posterior_delta + measured * delta_level * complex(math.cos(yaw), math.sin(yaw))
        pred = complex(val("ekf_pred_east_mps"), val("ekf_pred_north_mps"))
        gains = (val("ekf_gain_east"), val("ekf_gain_north"))
        if row["ekf_outcome"] == "1" and all(map(math.isfinite, gains)):
            posterior_delta = complex((1-gains[0])*prior_delta.real, (1-gains[1])*prior_delta.imag)
        elif row["ekf_outcome"] == "2":
            posterior_delta = 0j
        else:
            posterior_delta = prior_delta
        if i < 6 or i + 6 >= len(rows) or row["ekf_outcome"] != "1":
            continue
        before, after = rows[i-6], rows[i+6]
        if any(r["fix_accepted"] != "1" for r in rows[i-6:i+7]):
            continue
        if continuous_only:
            epochs = [read_number(r, "receiver_utc_us_of_day") for r in rows[i-6:i+7]]
            if any(not 0 < newer-older <= 120_000 for older, newer in zip(epochs, epochs[1:])):
                continue
        span = (read_number(after, "receiver_utc_us_of_day") -
                read_number(before, "receiver_utc_us_of_day")) / 1e6
        if not 0 < span < .8 or val("speed_mps") <= 2 or val("imu_skip_dt") != 0:
            continue
        reference = (read_number(after, "speed_mps") - read_number(before, "speed_mps")) / span
        if not all(map(math.isfinite, (reference, actual, old_fwd, new_fwd))):
            continue
        if abs(old_fwd-actual) > 0.001:
            raise ValueError("recorded baseline transform differs from replay")
        group = ("acceleration" if reference > 1 else "braking" if reference < -1
                 else "steady" if abs(reference) < .15 else None)
        if group:
            speed = val("speed_mps")
            if math.isfinite(abs(pred + prior_delta)):
                speed_errors[group].append(((abs(pred) - speed)*3.6,
                                            (abs(pred + prior_delta) - speed)*3.6))
            align = val("imu_sample_aligned_course_rad")
            mount = val("imu_sample_mount_rad")
            bearing = (math.pi/2-align-(mount if math.isfinite(mount) else 0)
                       if math.isfinite(align) else yaw)
            projected_bias = (val("imu_sample_ekf_bias_east_mps2")*math.cos(course-(bearing-yaw))
                              + val("imu_sample_ekf_bias_north_mps2")*math.sin(course-(bearing-yaw)))
            both = project(pitch, bearing)[1] + bias - projected_bias
            groups[group].append((reference, old_x, new_x, old_fwd, new_fwd, both))
    print(path.name, "overlapping receiver windows; accelerations in m/s²")
    for name, items in groups.items():
        if items:
            means = [statistics.mean(c) for c in zip(*items)]
            rms = [math.sqrt(statistics.mean((r[j]-r[0])**2 for r in items)) for j in (3,4,5)]
            print(name, len(items), "GPS, leveled device X old/new, forward old/pitch/pitch+aligned:",
                  *(round(x,3) for x in means), "forward RMSE:", *(round(x,3) for x in rms))
            errors = speed_errors[name]
            print("  pre-fix speed RMSE, km/h, recorded and pitch-only replay:",
                  *(round(math.sqrt(statistics.mean(x*x for x in col)), 3)
                    for col in zip(*errors)))


if __name__ == "__main__":
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gps", type=Path, nargs="+")
    parser.add_argument("--continuous-only", action="store_true")
    args = parser.parse_args()
    for filename in args.gps:
        replay(filename, args.continuous_only)
