#!/usr/bin/env python3
"""Sample navigation process CPU/RSS without touching ROS topics or bag files.

Example:
  python3 scripts/record_navigation_resources.py \
    --output results/navigation_benchmark/old_chain_01.csv --duration 300
  python3 scripts/record_navigation_resources.py \
    --output results/navigation_benchmark/simulation.csv --duration 30 --domain 186
"""

import argparse
import csv
import json
import os
import signal
import time
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import psutil


EXECUTABLES = {
    "livox_lidar_publisher": "driver",
    "livox_ros_driver2_node": "driver",
    "pointlio_mapping": "mapping",
    "terrainAnalysis": "perception",
    "terrainAnalysisExt": "perception",
    "far_planner": "planning",
    "far_pcd_terrain_adapter_node": "planning",
    "local_route_repair_node": "planning",
    "localPlanner": "planning",
    "pathFollower": "control",
    "online_mapping_health_monitor": "safety",
    "online_map_recorder": "mapping",
    "localization_command_gate": "safety",
    "rviz2": "visualization",
    # Names reserved for the alternative planner; absence in old runs is normal.
    "go2_grid_mapper": "perception",
    "go2_grid_planner": "planning",
    "go2_grid_controller": "control",
    "go2_sport_command_gate": "safety",
    "go2_map_goal_bridge": "planning",
    "pcd_navigation_interactive_sim.py": "simulation",
    "pcd_sim_obstacles.py": "simulation",
    "pcd_far_sim_bridge.py": "simulation",
}


def classify_process(name, command):
    candidates = [name]
    candidates.extend(Path(part).name for part in command[:3])
    for candidate in candidates:
        if candidate in EXECUTABLES:
            return candidate, EXECUTABLES[candidate]
    return None


def discover_processes(cache, domain=None):
    found = {}
    for process in psutil.process_iter(attrs=["name", "cmdline"]):
        try:
            if process.pid == os.getpid():
                continue
            match = classify_process(
                process.info.get("name") or "", process.info.get("cmdline") or []
            )
            if match is None:
                continue
            if domain is not None:
                # ROS uses domain 0 when no ROS_DOMAIN_ID is set. Filtering the
                # process environment is read-only and needs no ROS discovery.
                process_domain = process.environ().get("ROS_DOMAIN_ID", "0")
                try:
                    if int(process_domain) != domain:
                        continue
                except ValueError:
                    continue
            cached = cache.get(process.pid)
            if cached is None or cached.create_time() != process.create_time():
                process.cpu_percent(interval=None)  # Prime per-process CPU delta.
                cache[process.pid] = process
                cached = process
            # cpu_percent(None) keeps its previous CPU timestamp on this
            # instance. Sampling a fresh Process instead reports 0 every time.
            # create_time above also prevents reusing deltas after PID reuse.
            found[process.pid] = (cached, *match)
        except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
            continue
    for pid in list(cache):
        if pid not in found:
            cache.pop(pid)
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New CSV path")
    parser.add_argument("--duration", type=float, default=300.0, help="Seconds; 0 until Ctrl-C")
    parser.add_argument("--interval", type=float, default=1.0, help="Sample period in seconds")
    parser.add_argument("--domain", type=int, default=None,
                        help="Only processes with this ROS_DOMAIN_ID (unset means domain 0)")
    args = parser.parse_args()
    if args.duration < 0 or args.interval <= 0:
        parser.error("duration must be nonnegative and interval positive")
    if args.domain is not None and args.domain < 0:
        parser.error("domain must be nonnegative")
    output = args.output.resolve()
    summary_path = output.with_suffix(output.suffix + ".summary.json")
    if output.exists() or summary_path.exists():
        parser.error("output or summary already exists; refusing to overwrite")
    if not output.parent.is_dir():
        parser.error("output parent directory does not exist")

    stop = False

    def request_stop(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    process_cache = {}
    statistics = defaultdict(lambda: {"samples": 0, "cpu_total": 0.0, "cpu_peak": 0.0,
                                      "rss_peak_mib": 0.0})
    psutil.cpu_percent(interval=None)
    discover_processes(process_cache, args.domain)
    started = time.monotonic()
    wall_start = datetime.now(timezone.utc).isoformat()
    sample_count = 0
    fieldnames = ["utc", "elapsed_s", "pid", "executable", "category", "cpu_percent_one_core_100",
                  "rss_mib", "host_cpu_percent", "host_memory_available_mib"]

    with output.open("x", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
        writer.writeheader()
        while not stop and (args.duration == 0 or time.monotonic() - started < args.duration):
            time.sleep(args.interval)
            if stop:
                break
            now = datetime.now(timezone.utc).isoformat()
            elapsed = time.monotonic() - started
            host_cpu = psutil.cpu_percent(interval=None)
            available = psutil.virtual_memory().available / 1024 ** 2
            for pid, (process, executable, category) in discover_processes(
                    process_cache, args.domain).items():
                try:
                    cpu = process.cpu_percent(interval=None)
                    rss = process.memory_info().rss / 1024 ** 2
                except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
                    continue
                writer.writerow({"utc": now, "elapsed_s": round(elapsed, 3), "pid": pid,
                                 "executable": executable, "category": category,
                                 "cpu_percent_one_core_100": round(cpu, 2),
                                 "rss_mib": round(rss, 2),
                                 "host_cpu_percent": round(host_cpu, 2),
                                 "host_memory_available_mib": round(available, 2)})
                data = statistics[executable]
                data["samples"] += 1
                data["cpu_total"] += cpu
                data["cpu_peak"] = max(data["cpu_peak"], cpu)
                data["rss_peak_mib"] = max(data["rss_peak_mib"], rss)
            sample_count += 1
            csv_file.flush()

    summary = {
        "started_utc": wall_start,
        "finished_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": round(time.monotonic() - started, 3),
        "interval_s": args.interval,
        "sample_intervals": sample_count,
        "ros_domain_id": args.domain,
        "cpu_percent_definition": "100 means one logical CPU fully occupied; may exceed 100",
        "processes": {
            name: {"samples": item["samples"],
                   "mean_cpu_percent": round(item["cpu_total"] / item["samples"], 2),
                   "peak_cpu_percent": round(item["cpu_peak"], 2),
                   "peak_rss_mib": round(item["rss_peak_mib"], 2)}
            for name, item in sorted(statistics.items())
        },
    }
    with summary_path.open("x", encoding="utf-8") as summary_file:
        json.dump(summary, summary_file, ensure_ascii=False, indent=2)
        summary_file.write("\n")
    print("Recorded {} intervals to {}; summary: {}".format(sample_count, output, summary_path))
    if not summary["processes"]:
        print("Warning: no recognized navigation processes were running during the capture")


if __name__ == "__main__":
    main()
