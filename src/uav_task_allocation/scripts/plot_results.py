#!/usr/bin/env python3
import argparse
import csv
import os
from statistics import mean

import yaml


def read_csv(path):
    with open(path, "r") as stream:
        return list(csv.DictReader(stream))


def floats(rows, field):
    values = []
    for row in rows:
        value = row.get(field, "")
        values.append(float(value) if value not in ("", None) else None)
    return values


def compact(values):
    return [value for value in values if value is not None]


def load_experiment(path, name):
    if not path or not os.path.exists(path):
        return {}
    with open(path, "r") as stream:
        config = yaml.safe_load(stream) or {}
    return config.get("experiments", {}).get(name, {})


def recovery_time(rows, experiment, region_id=1, tolerance=0.5):
    events = experiment.get("events", [])
    event_times = [float(event.get("time", 0.0)) for event in events if event.get("region", region_id) == region_id]
    if not event_times:
        return None
    event_start = min(event_times)
    event_end = event_start
    for event in events:
        if event.get("region", region_id) == region_id and "duration" in event:
            event_end = max(event_end, float(event.get("time", 0.0)) + float(event.get("duration", 0.0)))

    q_field = "q_%d" % region_id
    baseline_samples = [
        float(row[q_field]) for row in rows
        if row.get(q_field) not in ("", None) and event_start - 40.0 <= float(row["time"]) < event_start
    ]
    if not baseline_samples:
        return None
    baseline = mean(baseline_samples)
    for row in rows:
        t = float(row["time"])
        if t < event_end:
            continue
        value = row.get(q_field, "")
        if value not in ("", None) and float(value) <= baseline + tolerance:
            return t - event_start
    return None


def write_summary(path, rows, experiment, uav_ids):
    with open(path, "w") as stream:
        stream.write("Experiment summary\n")
        stream.write("==================\n")
        if not rows:
            stream.write("No samples.\n")
            return
        stream.write("duration_s: %.2f\n" % float(rows[-1]["time"]))
        min_distances = compact(floats(rows, "min_inter_uav_distance"))
        if min_distances:
            stream.write("minimum_inter_uav_distance_m: %.3f\n" % min(min_distances))
        total_switches = 0
        for uav_id in uav_ids:
            switch_field = "%s_switch_count" % uav_id
            distance_field = "%s_total_distance" % uav_id
            switches = int(float(rows[-1].get(switch_field, 0) or 0))
            distance = float(rows[-1].get(distance_field, 0.0) or 0.0)
            total_switches += switches
            stream.write("%s_switch_count: %d\n" % (uav_id, switches))
            stream.write("%s_total_distance_m: %.3f\n" % (uav_id, distance))
        stream.write("total_switch_count: %d\n" % total_switches)
        rec = recovery_time(rows, experiment)
        stream.write("region1_recovery_time_s: %s\n" % ("n/a" if rec is None else "%.3f" % rec))


def main():
    parser = argparse.ArgumentParser(description="Plot UAV task allocation experiment results.")
    parser.add_argument("--results-dir", default=os.path.join(os.getcwd(), "src", "uav_task_allocation", "results"))
    parser.add_argument("--prefix", default="uniform")
    parser.add_argument("--experiment", default="uniform")
    parser.add_argument("--experiments-config", default="")
    parser.add_argument("--uavs", default="uav1,uav2,uav3")
    parser.add_argument("--regions", default="1,2,3,4")
    args = parser.parse_args()

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise SystemExit("matplotlib is required for plotting: %s" % exc)

    rows = read_csv(os.path.join(args.results_dir, "%s_timeseries.csv" % args.prefix))
    times = [float(row["time"]) for row in rows]
    region_ids = [int(value) for value in args.regions.split(",") if value]
    uav_ids = [value for value in args.uavs.split(",") if value]
    experiment = load_experiment(args.experiments_config, args.experiment)

    plt.figure(figsize=(10, 5))
    for rid in region_ids:
        plt.plot(times, floats(rows, "q_%d" % rid), label="q_%d" % rid)
    plt.xlabel("time [s]")
    plt.ylabel("region risk q")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(args.results_dir, "%s_region_risk.png" % args.prefix), dpi=160)

    plt.figure(figsize=(10, 5))
    for rid in region_ids:
        plt.plot(times, floats(rows, "x_%d" % rid), label="x_%d" % rid)
    plt.xlabel("time [s]")
    plt.ylabel("available UAV fraction x")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(args.results_dir, "%s_population_fraction.png" % args.prefix), dpi=160)

    plt.figure(figsize=(10, 5))
    for uav_id in uav_ids:
        plt.plot(times, floats(rows, "%s_total_distance" % uav_id), label="%s distance" % uav_id)
    plt.plot(times, floats(rows, "min_inter_uav_distance"), label="min inter-UAV distance", linewidth=2.0)
    plt.xlabel("time [s]")
    plt.ylabel("distance [m]")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(args.results_dir, "%s_distance_metrics.png" % args.prefix), dpi=160)

    plt.figure(figsize=(8, 4))
    switch_counts = [int(float(rows[-1].get("%s_switch_count" % uav_id, 0) or 0)) for uav_id in uav_ids]
    plt.bar(uav_ids, switch_counts)
    plt.ylabel("switch count")
    plt.grid(True, axis="y")
    plt.tight_layout()
    plt.savefig(os.path.join(args.results_dir, "%s_switch_counts.png" % args.prefix), dpi=160)

    write_summary(os.path.join(args.results_dir, "%s_summary.txt" % args.prefix), rows, experiment, uav_ids)
    print("Saved plots and summary to %s" % args.results_dir)


if __name__ == "__main__":
    main()
