#!/usr/bin/env python3
"""Reproducible headless experiment harness for TRSA Lab 3 (E1, E2, E3, cancellation trace)."""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


def cleanup_processes():
    for pattern in (
        "mission_runner",
        "verify_tables.py",
        "gz sim",
        "ruby.*gz",
        "parameter_bridge",
        "controller_server",
        "planner_server",
        "bt_navigator",
        "behavior_server",
        "smoother_server",
        "waypoint_follower",
        "velocity_smoother",
        "collision_monitor",
        "docking_server",
        "lifecycle_manager",
        "amcl",
        "map_server",
        "ekf_node",
        "robot_state_publisher",
        "sensor_adapter",
        "wheel_odom_interface",
    ):
        subprocess.run(["pkill", "-9", "-f", pattern], stderr=subprocess.DEVNULL)


def wait_for_nav2_ready(root: Path, timeout_s: float = 90.0) -> bool:
    t0 = time.time()
    cmd = f"cd {root} && source env.sh && ros2 action list 2>/dev/null"
    while time.time() - t0 < timeout_s:
        out = subprocess.run(["bash", "-lc", cmd], capture_output=True, text=True)
        if "/navigate_to_pose" in out.stdout:
            # Also check lifecycle / published_footprint is alive
            chk = subprocess.run(
                ["bash", "-lc", f"cd {root} && source env.sh && ros2 topic info /global_costmap/published_footprint 2>/dev/null"],
                capture_output=True, text=True,
            )
            if "Publisher count: 1" in chk.stdout:
                time.sleep(3.0)  # allow AMCL & costmaps to settle
                return True
        time.sleep(2.0)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--name", required=True, help="Experiment directory name under data/lab3_results/")
    ap.add_argument("--mission", choices=["single_table", "four_tables"], required=True)
    ap.add_argument("--nav-profile", choices=["config_a", "config_b"], default="config_a")
    ap.add_argument("--use-ekf", default="true")
    ap.add_argument("--odometry-source", default="ekf")
    ap.add_argument("--gui", default="false")
    ap.add_argument("--rviz", default="false")
    ap.add_argument("--timeout", type=float, default=600.0, help="Wall-clock timeout for mission")
    ap.add_argument("--cancel-after", type=float, default=0.0, help="If >0, send SIGINT to mission_runner after N seconds to capture cancellation trace")
    args = ap.parse_args()

    root = Path.home() / "TSA_Lab3"
    run_dir = root / "data" / "lab3_results" / args.name
    run_dir.mkdir(parents=True, exist_ok=True)

    jobs_count = 1 if args.mission == "single_table" else 4
    mission_yaml = root / "ros2_ws/install/trsa_lab3/share/trsa_lab3/config/mission.yaml"

    cleanup_processes()
    time.sleep(1.0)

    bringup_log = open(run_dir / "bringup.log", "w")
    mission_log = open(run_dir / "mission.log", "w")
    verify_log = open(run_dir / "verify.log", "w")

    bringup_cmd = (
        f"cd {root} && source env.sh && "
        f"exec ros2 launch trsa_lab3 bringup.launch.py "
        f"nav_profile:={args.nav_profile} use_ekf:={args.use_ekf} "
        f"odometry_source:={args.odometry_source} gui:={args.gui} rviz:={args.rviz}"
    )
    print(f"[{args.name}] Launching bringup ({args.nav_profile})...", flush=True)
    bringup = subprocess.Popen(
        ["bash", "-lc", bringup_cmd],
        stdout=bringup_log, stderr=subprocess.STDOUT, start_new_session=True,
    )

    watcher = None
    mission = None
    rc = 1
    try:
        if not wait_for_nav2_ready(root, timeout_s=100.0):
            print(f"[{args.name}] ERROR: Nav2 did not become ready within timeout!", flush=True)
            return 1
        print(f"[{args.name}] Nav2 ready! Starting physical verification watcher + BT mission ({args.mission})...", flush=True)

        watch_cmd = (
            f"cd {root} && source env.sh && "
            f"exec ros2 run trsa_lab3 verify_tables.py "
            f"--mission-config {mission_yaml} --jobs {jobs_count} "
            f"--output {run_dir / 'physical_verification.json'} --watch --interval 1.0"
        )
        watcher = subprocess.Popen(
            ["bash", "-lc", watch_cmd],
            stdout=verify_log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        time.sleep(2.0)

        mission_cmd = (
            f"cd {root} && source env.sh && "
            f"exec ros2 launch trsa_lab3 mission.launch.py "
            f"mission:={args.mission} nav_profile:={args.nav_profile} "
            f"run_dir:={run_dir} enable_groot2:=false"
        )
        mission = subprocess.Popen(
            ["bash", "-lc", mission_cmd],
            stdout=mission_log, stderr=subprocess.STDOUT, start_new_session=True,
        )

        if args.cancel_after > 0.0:
            time.sleep(args.cancel_after)
            print(f"[{args.name}] Injecting clean SIGINT cancellation at {args.cancel_after}s...", flush=True)
            os.killpg(mission.pid, signal.SIGINT)
            rc = mission.wait(timeout=20.0)
        else:
            rc = mission.wait(timeout=args.timeout)

        print(f"[{args.name}] Mission process exited with code {rc}", flush=True)
        time.sleep(2.0)
    except subprocess.TimeoutExpired:
        print(f"[{args.name}] Mission wall-clock timeout ({args.timeout}s)! Sending SIGINT...", flush=True)
        if mission:
            try:
                os.killpg(mission.pid, signal.SIGINT)
                mission.wait(timeout=15.0)
            except Exception:
                pass
    finally:
        if watcher and watcher.poll() is None:
            try:
                os.killpg(watcher.pid, signal.SIGINT)
                watcher.wait(timeout=10.0)
            except Exception:
                pass
        if bringup.poll() is None:
            try:
                os.killpg(bringup.pid, signal.SIGTERM)
                bringup.wait(timeout=10.0)
            except Exception:
                pass
        cleanup_processes()
        bringup_log.close()
        mission_log.close()
        verify_log.close()

    # Print summary of both records
    for fname in ("mission_result.json", "physical_verification.json"):
        p = run_dir / fname
        if p.exists():
            print(f"=== {args.name}/{fname} ===", flush=True)
            data = json.loads(p.read_text(encoding="utf-8"))
            if fname == "mission_result.json":
                print(json.dumps({
                    "mission_status": data.get("mission_status"),
                    "mission_duration_s": round(data.get("mission_duration_s", 0.0), 2),
                    "completed_ids": data.get("completed_ids"),
                    "slot_states": data.get("slot_states"),
                    "home_reached": data.get("home_reached"),
                    "failure_reason": data.get("failure_reason"),
                }, indent=2), flush=True)
            else:
                print(json.dumps({
                    "all_tables_physically_valid": data.get("all_tables_physically_valid"),
                    "zone_table_counts": data.get("zone_table_counts"),
                    "min_pairwise_clearance_m": data.get("min_pairwise_clearance_m"),
                    "robot_home_position_error_m": data.get("robot_home_position_error_m"),
                    "tables": [
                        {
                            "table_id": t["table_id"],
                            "slot_id": t["slot_id"],
                            "inside_inner": t.get("inside_inner_border"),
                            "inside_outer": t.get("inside_outer_border"),
                            "min_inner_margin_m": t.get("min_inner_margin_m"),
                            "on_floor": t.get("on_floor_upright"),
                            "center_err_m": t.get("dropoff_center_error_m"),
                        } for t in data.get("tables", [])
                    ],
                }, indent=2), flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
