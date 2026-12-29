#!/usr/bin/env python3
"""Week5 任务1/2：读取 week5_stop.bag，做现场成功门槛与连续停稳判定。

运行前需要 ROS Noetic 环境：
    source /opt/ros/noetic/setup.bash
    python3 task2_field.py
"""

import argparse
import bisect
import csv
import math
import statistics
from pathlib import Path

import rosbag

from task1_association import ActionEvent, Dispatch, GoalTracker, LocEvent, OdomEvent
from week5_common import CODE_DIR, NS_PER_SEC, WEEK5_ROOT, wrap_angle_deg


BAG_PATH = WEEK5_ROOT / "week5_stop.bag"
TARGET_X = -5.322054696
TARGET_Y = 12.450762265
TARGET_YAW_DEG = 89.353505
MAP_ID = "p3_map"
FRAME_ID = "map"
GOAL_ID = "week5_stop_01"
POINT_NAME = "p3_stop"
RUN_ID = "W5R-FIELD-001"
DEFAULT_SUCCESS_REL_S = 40.2

DEFAULT_LOC_MAX_AGE_S = 4.0
DEFAULT_POSE_MAX_AGE_S = 1.0
DEFAULT_V_MAX = 0.02
DEFAULT_WZ_MAX = 0.02
DEFAULT_MAX_GAP_S = 0.1
DEFAULT_STOP_S = 2.0


def ns_from_time(value):
    return int(value.to_nsec())


def yaw_from_quat(q):
    return math.degrees(2.0 * math.atan2(q.z, q.w))


def compose_2d(map_odom, odom_pose):
    """map->odom 与 odom->base_link 的二维合成。"""
    mx, my, myaw = map_odom["x"], map_odom["y"], math.radians(map_odom["yaw_deg"])
    ox, oy, oyaw = odom_pose["x"], odom_pose["y"], math.radians(odom_pose["yaw_deg"])
    x = mx + math.cos(myaw) * ox - math.sin(myaw) * oy
    y = my + math.sin(myaw) * ox + math.cos(myaw) * oy
    yaw = math.degrees((myaw + oyaw + math.pi) % (2.0 * math.pi) - math.pi)
    return x, y, yaw


def read_bag(bag_path):
    bag = rosbag.Bag(str(bag_path), "r")
    amcl = []
    odom = []
    tf_map_odom = []
    tf_edges = {}
    images = []
    topic_ranges = {}

    def touch_topic(topic, bag_ns, stamp_ns, frame):
        item = topic_ranges.setdefault(
            topic,
            {
                "topic": topic,
                "count": 0,
                "first_bag_ns": bag_ns,
                "last_bag_ns": bag_ns,
                "first_stamp_ns": stamp_ns,
                "last_stamp_ns": stamp_ns,
                "frames": set(),
            },
        )
        item["count"] += 1
        item["first_bag_ns"] = min(item["first_bag_ns"], bag_ns)
        item["last_bag_ns"] = max(item["last_bag_ns"], bag_ns)
        if stamp_ns is not None:
            if item["first_stamp_ns"] is None:
                item["first_stamp_ns"] = stamp_ns
            if item["last_stamp_ns"] is None:
                item["last_stamp_ns"] = stamp_ns
            item["first_stamp_ns"] = min(item["first_stamp_ns"], stamp_ns)
            item["last_stamp_ns"] = max(item["last_stamp_ns"], stamp_ns)
        if frame:
            item["frames"].add(frame)

    for topic, msg, t in bag.read_messages():
        bag_ns = ns_from_time(t)
        if topic == "/amcl_pose":
            stamp_ns = ns_from_time(msg.header.stamp)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            amcl.append(
                {
                    "bag_ns": bag_ns,
                    "stamp_ns": stamp_ns,
                    "frame_id": msg.header.frame_id,
                    "x": float(p.x),
                    "y": float(p.y),
                    "yaw_deg": yaw_from_quat(q),
                    "cov_xx": float(msg.pose.covariance[0]),
                }
            )
            touch_topic(topic, bag_ns, stamp_ns, msg.header.frame_id)
        elif topic == "/odom":
            stamp_ns = ns_from_time(msg.header.stamp)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            odom.append(
                {
                    "bag_ns": bag_ns,
                    "stamp_ns": stamp_ns,
                    "frame_id": msg.header.frame_id,
                    "child_frame_id": msg.child_frame_id,
                    "x": float(p.x),
                    "y": float(p.y),
                    "yaw_deg": yaw_from_quat(q),
                    "vx": float(msg.twist.twist.linear.x),
                    "vy": float(msg.twist.twist.linear.y),
                    "wz": float(msg.twist.twist.angular.z),
                }
            )
            touch_topic(topic, bag_ns, stamp_ns, msg.header.frame_id)
        elif topic in ("/tf", "/tf_static"):
            for tr in msg.transforms:
                stamp_ns = ns_from_time(tr.header.stamp)
                key = (topic, tr.header.frame_id, tr.child_frame_id)
                edge = tf_edges.setdefault(
                    key,
                    {
                        "topic": topic,
                        "parent": tr.header.frame_id,
                        "child": tr.child_frame_id,
                        "count": 0,
                        "first_bag_ns": bag_ns,
                        "last_bag_ns": bag_ns,
                        "first_stamp_ns": stamp_ns,
                        "last_stamp_ns": stamp_ns,
                    },
                )
                edge["count"] += 1
                edge["first_bag_ns"] = min(edge["first_bag_ns"], bag_ns)
                edge["last_bag_ns"] = max(edge["last_bag_ns"], bag_ns)
                edge["first_stamp_ns"] = min(edge["first_stamp_ns"], stamp_ns)
                edge["last_stamp_ns"] = max(edge["last_stamp_ns"], stamp_ns)
                if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                    p = tr.transform.translation
                    q = tr.transform.rotation
                    tf_map_odom.append(
                        {
                            "bag_ns": bag_ns,
                            "stamp_ns": stamp_ns,
                            "x": float(p.x),
                            "y": float(p.y),
                            "yaw_deg": yaw_from_quat(q),
                        }
                    )
            touch_topic(topic, bag_ns, None, None)
        elif topic == "/ascamera_hp60c_ln_1/rgb/image0":
            stamp_ns = ns_from_time(msg.header.stamp)
            images.append(
                {
                    "bag_ns": bag_ns,
                    "stamp_ns": stamp_ns,
                    "frame_id": msg.header.frame_id,
                    "width": int(msg.width),
                    "height": int(msg.height),
                    "encoding": msg.encoding,
                }
            )
            touch_topic(topic, bag_ns, stamp_ns, msg.header.frame_id)

    bag.close()
    amcl.sort(key=lambda item: item["bag_ns"])
    odom.sort(key=lambda item: item["bag_ns"])
    tf_map_odom.sort(key=lambda item: item["stamp_ns"])
    images.sort(key=lambda item: item["bag_ns"])
    topic_ranges = {
        key: {
            **value,
            "frames": ",".join(sorted(value["frames"])),
        }
        for key, value in topic_ranges.items()
    }
    return {
        "amcl": amcl,
        "odom": odom,
        "tf_map_odom": tf_map_odom,
        "tf_edges": list(tf_edges.values()),
        "images": images,
        "topic_ranges": list(topic_ranges.values()),
    }


def write_csv(path, rows, fieldnames=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    if fieldnames is None:
        fieldnames = list(rows[0].keys()) if rows else []
    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def quantile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    index = int(round((len(ordered) - 1) * q))
    return ordered[index]


def main():
    parser = argparse.ArgumentParser(description="现场 bag 任务1/2 分析")
    parser.add_argument("--bag", default=str(BAG_PATH))
    parser.add_argument("--out-dir", default=str(CODE_DIR / "logs"))
    parser.add_argument("--loc-max-age-s", type=float, default=DEFAULT_LOC_MAX_AGE_S)
    parser.add_argument("--pose-max-age-s", type=float, default=DEFAULT_POSE_MAX_AGE_S)
    parser.add_argument("--v-max", type=float, default=DEFAULT_V_MAX)
    parser.add_argument("--wz-max", type=float, default=DEFAULT_WZ_MAX)
    parser.add_argument("--max-gap-s", type=float, default=DEFAULT_MAX_GAP_S)
    parser.add_argument("--stop-s", type=float, default=DEFAULT_STOP_S)
    parser.add_argument("--success-rel-s", type=float, default=DEFAULT_SUCCESS_REL_S)
    parser.add_argument("--skip-bag-csv", action="store_true")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    data = read_bag(Path(args.bag))
    amcl = data["amcl"]
    odom = data["odom"]
    tf_map_odom = data["tf_map_odom"]
    images = data["images"]

    t0_ns = min(
        [item["bag_ns"] for item in amcl]
        + [item["bag_ns"] for item in odom]
        + [item["bag_ns"] for item in images]
    )
    success_ns = t0_ns + int(round(args.success_rel_s * NS_PER_SEC))

    # ------------------------------------------------------------------
    # 原始数据写出
    # ------------------------------------------------------------------
    if not args.skip_bag_csv:
        write_csv(out_dir / "field_amcl.csv", amcl)
        write_csv(out_dir / "field_odom.csv", odom)
        write_csv(out_dir / "field_tf_map_odom.csv", tf_map_odom)
        write_csv(out_dir / "field_tf_edges.csv", data["tf_edges"])
        write_csv(out_dir / "field_images.csv", images)
        topic_rows = []
        for row in data["topic_ranges"]:
            row = dict(row)
            row["first_bag_rel_s"] = (row["first_bag_ns"] - t0_ns) / NS_PER_SEC
            row["last_bag_rel_s"] = (row["last_bag_ns"] - t0_ns) / NS_PER_SEC
            row["min_stamp_minus_bag_ns"] = (
                (row["first_stamp_ns"] - row["first_bag_ns"])
                if row["first_stamp_ns"] is not None and row["first_bag_ns"] is not None
                else None
            )
            row["max_stamp_minus_bag_ns"] = (
                (row["last_stamp_ns"] - row["last_bag_ns"])
                if row["last_stamp_ns"] is not None and row["last_bag_ns"] is not None
                else None
            )
            topic_rows.append(row)
        write_csv(out_dir / "field_topic_ranges.csv", topic_rows)

    # ------------------------------------------------------------------
    # 任务 1 现场成功门槛：status=3 后的 /amcl_pose
    # ------------------------------------------------------------------
    amcl_before_success = [item for item in amcl if item["stamp_ns"] <= success_ns]
    latest_amcl = max(amcl_before_success, key=lambda item: item["stamp_ns"])
    loc_age_ns = success_ns - latest_amcl["stamp_ns"]
    loc_error_m = math.hypot(latest_amcl["x"] - TARGET_X, latest_amcl["y"] - TARGET_Y)
    gate_pass = (
        latest_amcl["frame_id"] == FRAME_ID
        and loc_age_ns <= int(round(args.loc_max_age_s * NS_PER_SEC))
        and loc_error_m <= 0.35
    )
    gate_decision = "ACCEPT" if gate_pass else "REJECT"
    gate_reason = "LOC_OK" if gate_pass else (
        "LOC_STALE" if loc_age_ns > int(round(args.loc_max_age_s * NS_PER_SEC)) else "POSITION_ERR"
    )
    gate_row = {
        "run_id": RUN_ID,
        "goal_id": GOAL_ID,
        "map_id": MAP_ID,
        "frame_id": FRAME_ID,
        "success_ns": success_ns,
        "success_rel_s": (success_ns - t0_ns) / NS_PER_SEC,
        "status": 3,
        "action_source": "offline_annotation",
        "action_basis": (
            "手动驾驶录包；目标停稳段 40.2-59.8s；当前 map 位姿误差约 0.075m；"
            "无 action 话题，独立离线标注，非车辆导航反馈"
        ),
        "loc_ns": latest_amcl["stamp_ns"],
        "loc_rel_s": (latest_amcl["stamp_ns"] - t0_ns) / NS_PER_SEC,
        "loc_age_ns": loc_age_ns,
        "loc_frame_id": latest_amcl["frame_id"],
        "amcl_x": latest_amcl["x"],
        "amcl_y": latest_amcl["y"],
        "target_x": TARGET_X,
        "target_y": TARGET_Y,
        "error_m": loc_error_m,
        "loc_max_age_s": args.loc_max_age_s,
        "decision": gate_decision,
        "reason": gate_reason,
    }
    write_csv(out_dir / "field_task1_gate.csv", [gate_row])

    # ------------------------------------------------------------------
    # map 位姿表（TF map->odom + /odom）
    # ------------------------------------------------------------------
    tf_stamps = [item["stamp_ns"] for item in tf_map_odom]

    def latest_tf(stamp_ns):
        index = bisect.bisect_right(tf_stamps, stamp_ns) - 1
        if index < 0:
            return None
        return tf_map_odom[index]

    pose_rows = []
    odom_by_stamp = []
    for item in odom:
        tf = latest_tf(item["stamp_ns"])
        odom_age_ns = item["bag_ns"] - item["stamp_ns"]
        if tf is None:
            pose_rows.append(
                {
                    "bag_ns": item["bag_ns"],
                    "bag_rel_s": (item["bag_ns"] - t0_ns) / NS_PER_SEC,
                    "stamp_ns": item["stamp_ns"],
                    "tf_stamp_ns": "",
                    "tf_age_ns": "",
                    "odom_age_ns": odom_age_ns,
                    "vx": item["vx"],
                    "vy": item["vy"],
                    "wz": item["wz"],
                    "v": math.hypot(item["vx"], item["vy"]),
                    "w": abs(item["wz"]),
                    "map_x": "",
                    "map_y": "",
                    "map_yaw_deg": "",
                    "target_error_m": "",
                    "target_x": TARGET_X,
                    "target_y": TARGET_Y,
                    "tf_valid": False,
                }
            )
            odom_by_stamp.append(None)
            continue
        tf_age_ns = item["stamp_ns"] - tf["stamp_ns"]
        map_x, map_y, map_yaw = compose_2d(tf, item)
        target_error = math.hypot(map_x - TARGET_X, map_y - TARGET_Y)
        tf_valid = 0 <= tf_age_ns <= int(round(args.pose_max_age_s * NS_PER_SEC))
        pose_rows.append(
            {
                "bag_ns": item["bag_ns"],
                "bag_rel_s": (item["bag_ns"] - t0_ns) / NS_PER_SEC,
                "stamp_ns": item["stamp_ns"],
                "tf_stamp_ns": tf["stamp_ns"],
                "tf_age_ns": tf_age_ns,
                "odom_age_ns": odom_age_ns,
                "vx": item["vx"],
                "vy": item["vy"],
                "wz": item["wz"],
                "v": math.hypot(item["vx"], item["vy"]),
                "w": abs(item["wz"]),
                "map_x": map_x,
                "map_y": map_y,
                "map_yaw_deg": map_yaw,
                "target_error_m": target_error,
                "target_x": TARGET_X,
                "target_y": TARGET_Y,
                "tf_valid": tf_valid,
            }
        )
        odom_by_stamp.append(
            {
                "tf": tf,
                "tf_age_ns": tf_age_ns,
                "odom_age_ns": odom_age_ns,
                "map_x": map_x,
                "map_y": map_y,
                "map_yaw_deg": map_yaw,
                "target_error_m": target_error,
                "tf_valid": tf_valid,
            }
        )
    write_csv(out_dir / "field_pose.csv", pose_rows)

    if not gate_pass:
        print(f"任务1 门槛未通过: reason={gate_reason} loc_age={loc_age_ns/NS_PER_SEC:.6f}s")
        write_csv(out_dir / "field_confirmations.csv", [])
        return

    # ------------------------------------------------------------------
    # 任务 2：场点连续停稳
    # ------------------------------------------------------------------
    tracker = GoalTracker(
        loc_max_age_ns=int(round(args.pose_max_age_s * NS_PER_SEC)),
        v_max=args.v_max,
        wz_max=args.wz_max,
        max_speed_gap_ns=int(round(args.max_gap_s * NS_PER_SEC)),
        stop_ns=int(round(args.stop_s * NS_PER_SEC)),
    )
    tracker.case_id = "FIELD"
    tracker.start_run(RUN_ID, start_ns=t0_ns, event_id="run")
    tracker.dispatch_target(
        Dispatch(
            run_id=RUN_ID,
            goal_id=GOAL_ID,
            goal_seq=1,
            point_name=POINT_NAME,
            map_id=MAP_ID,
            frame_id=FRAME_ID,
            dispatch_ns=t0_ns,
            x=TARGET_X,
            y=TARGET_Y,
            yaw_deg=TARGET_YAW_DEG,
        ),
        event_id="dispatch",
    )
    tracker.on_action(
        ActionEvent(
            event_id="success",
            run_id=RUN_ID,
            goal_id=GOAL_ID,
            map_id=MAP_ID,
            status=3,
            stamp_ns=success_ns,
            source="offline_annotation",
            basis=gate_row["action_basis"],
        )
    )

    for item, pose in zip(odom, odom_by_stamp):
        if item["stamp_ns"] < success_ns:
            continue
        if pose is not None and pose["tf_valid"]:
            tracker.on_loc(
                LocEvent(
                    event_id="loc",
                    map_id=MAP_ID,
                    frame_id=FRAME_ID,
                    stamp_ns=item["stamp_ns"],
                    received_ns=item["stamp_ns"],
                    x=pose["map_x"],
                    y=pose["map_y"],
                    source="bag_tf_odom",
                )
            )
        pose_age_ns = pose["tf_age_ns"] if pose is not None else None
        tracker.on_odom(
            OdomEvent(
                event_id="odom",
                stamp_ns=item["stamp_ns"],
                vx=item["vx"],
                vy=item["vy"],
                wz=item["wz"],
                source="bag_odom",
                pose_age_ns=pose_age_ns,
            )
        )

    write_csv(out_dir / "field_decisions.csv", tracker.rows)
    confirmations = []
    for row in tracker.rows:
        if row["decision"] == "CONFIRMED":
            confirmations.append(
                {
                    "run_id": row["run_id"],
                    "goal_id": row["goal_id"],
                    "map_id": row["map_id"],
                    "confirm_ns": row["confirm_ns"],
                    "confirm_rel_s": (row["confirm_ns"] - t0_ns) / NS_PER_SEC,
                    "action_source": "offline_annotation",
                    "pose_source": "bag_tf_odom",
                    "timer_start_ns": row["timer_start_ns"],
                    "accumulated_ns": row["accumulated_ns"],
                    "error_m": row["error_m"],
                    "pose_age_ns": row["pose_age_ns"],
                    "note": "现场单点；Week6 用同一时钟找严格晚于 confirm_ns 的原图",
                }
            )
    write_csv(out_dir / "field_confirmations.csv", confirmations)

    # ------------------------------------------------------------------
    # 时段、阈值统计和停稳段
    # ------------------------------------------------------------------
    segments = [
        ("stationary_0", 0.0, 7.1),
        ("moving_1", 7.1, 37.7),
        ("rotate_at_target", 37.7, 38.9),
        ("low_speed_creep", 38.9, 40.2),
        ("stop_target", 40.2, 59.8),
        ("moving_2_restart", 59.8, 70.4),
        ("stop_final", 70.4, 80.5),
    ]
    segment_rows = []
    stat_rows = []
    for name, start_s, end_s in segments:
        values = [
            row
            for row in pose_rows
            if start_s <= row["bag_rel_s"] <= end_s and row["v"] is not None
        ]
        vs = [row["v"] for row in values]
        ws = [row["w"] for row in values]
        segment_rows.append(
            {
                "segment": name,
                "start_rel_s": start_s,
                "end_rel_s": end_s,
                "count": len(values),
                "note": {
                    "stationary_0": "起始静止",
                    "moving_1": "第一段移动",
                    "rotate_at_target": "目标前原地转向（v 低、w 高）",
                    "low_speed_creep": "低速缓行，未满 2 秒",
                    "stop_target": "目标停稳段",
                    "moving_2_restart": "重新起步",
                    "stop_final": "再次停稳",
                }[name],
            }
        )
        stat_rows.append(
            {
                "segment": name,
                "count": len(values),
                "v_median": statistics.median(vs) if vs else None,
                "v_p99": quantile(vs, 0.99),
                "v_max": max(vs) if vs else None,
                "w_median": statistics.median(ws) if ws else None,
                "w_p99": quantile(ws, 0.99),
                "w_max": max(ws) if ws else None,
            }
        )
    write_csv(out_dir / "field_segments.csv", segment_rows)
    write_csv(out_dir / "field_segment_stats.csv", stat_rows)

    # 停稳连续段（v<=vmax 且 w<=wmax，至少 0.5 秒）
    stop_runs = []
    in_run = False
    run_start = None
    last_valid = None
    for row in pose_rows:
        valid = abs(row["vx"]) <= args.v_max and abs(row["vy"]) <= args.v_max and row["w"] <= args.wz_max
        # 使用 hypot(vx,vy) 而不是分别比较分量，和判定函数保持一致
        valid = row["v"] <= args.v_max and row["w"] <= args.wz_max
        if valid and not in_run:
            in_run = True
            run_start = row
        elif not valid and in_run:
            in_run = False
            if last_valid is not None and last_valid["bag_rel_s"] - run_start["bag_rel_s"] >= 0.5:
                stop_runs.append((run_start, last_valid))
        last_valid = row if valid else last_valid
    if in_run and last_valid is not None and last_valid["bag_rel_s"] - run_start["bag_rel_s"] >= 0.5:
        stop_runs.append((run_start, last_valid))
    stop_run_rows = [
        {
            "start_rel_s": first["bag_rel_s"],
            "end_rel_s": last["bag_rel_s"],
            "duration_s": last["bag_rel_s"] - first["bag_rel_s"],
            "start_ns": first["bag_ns"],
            "end_ns": last["bag_ns"],
        }
        for first, last in stop_runs
    ]
    write_csv(out_dir / "field_stop_runs.csv", stop_run_rows)

    print(f"t0={t0_ns} success_rel={args.success_rel_s}s")
    print(
        f"任务1 门槛: {gate_decision} {gate_reason} "
        f"loc_rel={(latest_amcl['stamp_ns']-t0_ns)/NS_PER_SEC:.6f}s "
        f"loc_age={loc_age_ns/NS_PER_SEC:.6f}s error={loc_error_m:.6f}m"
    )
    if confirmations:
        for row in confirmations:
            print(
                f"确认: run={row['run_id']} goal={row['goal_id']} map={row['map_id']} "
                f"confirm_rel={row['confirm_rel_s']:.6f}s confirm_ns={row['confirm_ns']} "
                f"error={row['error_m']:.6f}m"
            )
    else:
        print("未确认")
    print(f"输出目录: {out_dir}")


if __name__ == "__main__":
    main()
