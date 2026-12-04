#!/usr/bin/env python3
"""Physical verification tool (independent from BT completion record).

Queries Gazebo Harmonic dynamic_pose/info to inspect actual physical poses of all tables
and the robot, verifies full horizontal 4-corner table outlines against Z1/Z2 inner and outer
yellow borders, verifies non-overlapping clearance between delivered tables, and optionally
records a continuous physical trajectory trace during a mission run.
"""
import argparse
import json
import math
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
import yaml

POSE_BLOCK_RE = re.compile(
    r'name:\s*"([^"]+)".*?position\s*\{(.*?)\}.*?orientation\s*\{(.*?)\}',
    re.S,
)

def _extract_field(block: str, key: str, default: float = 0.0) -> float:
    m = re.search(rf'\b{key}:\s*([-+0-9.eE]+)', block)
    return float(m.group(1)) if m else default

def query_gazebo_poses(timeout_s: float = 6.0) -> dict:
    out = subprocess.check_output(
        ["gz", "topic", "-e", "-n", "1", "-t", "/world/amazon_warehouse/dynamic_pose/info"],
        text=True, timeout=timeout_s
    )
    poses = {}
    for block in out.split("pose {")[1:]:
        m = POSE_BLOCK_RE.search(block)
        if not m:
            continue
        name, pos_s, ori_s = m.group(1), m.group(2), m.group(3)
        x = _extract_field(pos_s, "x")
        y = _extract_field(pos_s, "y")
        z = _extract_field(pos_s, "z")
        qx = _extract_field(ori_s, "x")
        qy = _extract_field(ori_s, "y")
        qz = _extract_field(ori_s, "z")
        qw = _extract_field(ori_s, "w", 1.0)
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
        poses[name] = {
            "x": round(x, 4), "y": round(y, 4), "z": round(z, 4),
            "yaw": round(yaw, 4), "roll": round(roll, 4), "pitch": round(pitch, 4),
        }
    return poses

def table_corners(pose: dict, length_x: float = 2.02, width_y: float = 0.84):
    # In Gazebo rack model local frame: length 2.02m along X, width 0.84m along Y
    hx, hy = 0.5 * length_x, 0.5 * width_y
    c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    corners = []
    for lx, ly in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)):
        corners.append((pose["x"] + c * lx - s * ly, pose["y"] + s * lx + c * ly))
    return corners

def verify_snapshot(cfg: dict, poses: dict, active_jobs: int) -> dict:
    zones = {z["id"]: z for z in cfg["zones"]}
    tlen = cfg["table_dimensions"]["length_m"]
    twid = cfg["table_dimensions"]["width_m"]
    results = []
    zone_counts = {z_id: 0 for z_id in zones}
    aabbs = []

    for job in cfg["jobs"][:active_jobs]:
        model = job["gazebo_model"]
        z_id = job["zone_id"]
        z = zones[z_id]
        p = poses.get(model)
        if p is None:
            results.append({"table_id": job["table_id"], "gazebo_model": model, "present": False})
            continue
        corners = table_corners(p, tlen, twid)
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)

        in_inner = (
            x0 >= z["inner"]["x_min"] and x1 <= z["inner"]["x_max"]
            and y0 >= z["inner"]["y_min"] and y1 <= z["inner"]["y_max"]
        )
        in_outer = (
            x0 >= z["outer"]["x_min"] and x1 <= z["outer"]["x_max"]
            and y0 >= z["outer"]["y_min"] and y1 <= z["outer"]["y_max"]
        )
        min_inner_margin = min(
            x0 - z["inner"]["x_min"], z["inner"]["x_max"] - x1,
            y0 - z["inner"]["y_min"], z["inner"]["y_max"] - y1,
        )
        on_floor = abs(p["z"]) < 0.03 and abs(p["roll"]) < 0.08 and abs(p["pitch"]) < 0.08
        dx_err = p["x"] - job["dropoff_pose"]["x"]
        dy_err = p["y"] - job["dropoff_pose"]["y"]
        pos_err = math.hypot(dx_err, dy_err)

        if in_outer and on_floor:
            zone_counts[z_id] += 1
        aabbs.append((job["table_id"], job["slot_id"], x0, x1, y0, y1))
        results.append({
            "table_id": job["table_id"],
            "gazebo_model": model,
            "slot_id": job["slot_id"],
            "zone_id": z_id,
            "pose": p,
            "outline_aabb": {"x_min": round(x0, 4), "x_max": round(x1, 4), "y_min": round(y0, 4), "y_max": round(y1, 4)},
            "inside_inner_border": in_inner,
            "inside_outer_border": in_outer,
            "min_inner_margin_m": round(min_inner_margin, 4),
            "on_floor_upright": on_floor,
            "dropoff_center_error_m": round(pos_err, 4),
        })

    clearances = []
    min_clearance = 999.0
    for i in range(len(aabbs)):
        for j in range(i + 1, len(aabbs)):
            t1, s1, ax0, ax1, ay0, ay1 = aabbs[i]
            t2, s2, bx0, bx1, by0, by1 = aabbs[j]
            gx = max(0.0, max(ax0 - bx1, bx0 - ax1))
            gy = max(0.0, max(ay0 - by1, by0 - ay1))
            gap = math.hypot(gx, gy)
            min_clearance = min(min_clearance, gap)
            clearances.append({"pair": f"{t1}({s1})<->{t2}({s2})", "clearance_m": round(gap, 4)})

    robot_pose = poses.get("logistic_robot")
    home = cfg["home_pose"]
    robot_home_err = None
    if robot_pose:
        robot_home_err = round(math.hypot(robot_pose["x"] - home["x"], robot_pose["y"] - home["y"]), 4)

    all_valid = (
        len(results) == active_jobs
        and all(r.get("inside_outer_border") and r.get("on_floor_upright") for r in results)
        and (len(aabbs) < 2 or min_clearance > 0.05)
    )
    return {
        "record_type": "physical_verification_gazebo_ground_truth",
        "active_jobs_checked": active_jobs,
        "all_tables_physically_valid": all_valid,
        "zone_table_counts": zone_counts,
        "min_pairwise_clearance_m": round(min_clearance, 4) if len(aabbs) >= 2 else None,
        "robot_pose": robot_pose,
        "robot_home_position_error_m": robot_home_err,
        "tables": results,
        "pairwise_clearances": clearances,
    }

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mission-config", required=True, help="Path to mission.yaml")
    ap.add_argument("--jobs", type=int, default=4, help="Number of active jobs (1 for E1, 4 for E2/E3)")
    ap.add_argument("--output", required=True, help="Output JSON path (e.g. run_dir/physical_verification.json)")
    ap.add_argument("--watch", action="store_true", help="Continuously sample table motion until SIGINT/SIGTERM, then save final verification + motion trace")
    ap.add_argument("--interval", type=float, default=1.0, help="Sampling interval in seconds in --watch mode")
    args = ap.parse_args()

    cfg = yaml.safe_load(Path(args.mission_config).read_text(encoding="utf-8"))
    tracked_models = [j["gazebo_model"] for j in cfg["jobs"][:args.jobs]] + ["logistic_robot"]
    trace = []

    if args.watch:
        stop = {"flag": False}
        def _sig(_s, _f):
            stop["flag"] = True
        signal.signal(signal.SIGINT, _sig)
        signal.signal(signal.SIGTERM, _sig)
        t0 = time.time()
        last_poses = {}
        while not stop["flag"]:
            try:
                poses = query_gazebo_poses(timeout_s=4.0)
                last_poses = poses
                sample = {"wall_s": round(time.time() - t0, 2)}
                for m in tracked_models:
                    if m in poses:
                        sample[m] = poses[m]
                trace.append(sample)
            except Exception:
                pass
            time.sleep(args.interval)
        poses = last_poses or query_gazebo_poses(timeout_s=6.0)
    else:
        poses = query_gazebo_poses(timeout_s=6.0)

    report = verify_snapshot(cfg, poses, args.jobs)
    if trace:
        # Summarize max lifted height and total displacement per tracked table
        motion_summary = {}
        for j in cfg["jobs"][:args.jobs]:
            m = j["gazebo_model"]
            pts = [s[m] for s in trace if m in s]
            if pts:
                max_z = max(p["z"] for p in pts)
                disp = math.hypot(pts[-1]["x"] - pts[0]["x"], pts[-1]["y"] - pts[0]["y"])
                max_tilt = max(max(abs(p["roll"]), abs(p["pitch"])) for p in pts)
                motion_summary[j["table_id"]] = {
                    "gazebo_model": m,
                    "samples": len(pts),
                    "initial_pose": pts[0],
                    "final_pose": pts[-1],
                    "max_lifted_z_m": round(max_z, 4),
                    "total_xy_displacement_m": round(disp, 4),
                    "max_tilt_rad": round(max_tilt, 4),
                }
        report["physical_motion_summary"] = motion_summary
        report["trajectory_samples_count"] = len(trace)

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "all_tables_physically_valid": report["all_tables_physically_valid"],
        "zone_table_counts": report["zone_table_counts"],
        "min_pairwise_clearance_m": report["min_pairwise_clearance_m"],
        "robot_home_position_error_m": report["robot_home_position_error_m"],
    }, indent=2))
    return 0 if report["all_tables_physically_valid"] else 2

if __name__ == "__main__":
    sys.exit(main())
