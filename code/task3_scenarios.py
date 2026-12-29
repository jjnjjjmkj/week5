#!/usr/bin/env python3
"""任务 3：以现场目标记录为母本，构造单变量修改的判定测试副本。"""

import csv
import math
from pathlib import Path

from task1_association import ActionEvent, Dispatch, GoalTracker, LocEvent, OdomEvent
from week5_common import CODE_DIR, NS_PER_SEC


LOG_DIR = CODE_DIR / "logs"
TASK3_DIR = LOG_DIR / "task3"
TARGET_X = -5.322054696
TARGET_Y = 12.450762265
TARGET_YAW_DEG = 89.353505
MAP_ID = "p3_map"
FRAME_ID = "map"
GOAL_ID = "week5_stop_01"
POINT_NAME = "p3_stop"

BASELINE_START_REL_S = 40.2
BASELINE_END_REL_S = 44.4


def load_field_pose():
    rows = []
    with open(LOG_DIR / "field_pose.csv", "r", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            if not row["map_x"]:
                continue
            rows.append(
                {
                    "bag_ns": int(row["bag_ns"]),
                    "stamp_ns": int(row["stamp_ns"]),
                    "bag_rel_s": float(row["bag_rel_s"]),
                    "map_x": float(row["map_x"]),
                    "map_y": float(row["map_y"]),
                    "vx": float(row["vx"]),
                    "vy": float(row["vy"]),
                    "wz": float(row["wz"]),
                    "v": float(row["v"]),
                    "w": float(row["w"]),
                }
            )
    return rows


def load_gate():
    with open(LOG_DIR / "field_task1_gate.csv", "r", encoding="utf-8") as handle:
        row = next(csv.DictReader(handle))
    success_ns = int(row["success_ns"])
    t0_ns = success_ns - int(round(float(row["success_rel_s"]) * NS_PER_SEC))
    return row, t0_ns, success_ns


def make_rows(rows, start_rel, end_rel):
    selected = [row for row in rows if start_rel <= row["bag_rel_s"] <= end_rel]
    selected.sort(key=lambda item: item["bag_ns"])
    return selected


def closest(rows, target_rel):
    return min(rows, key=lambda item: abs(item["bag_rel_s"] - target_rel))


def run_case(
    name,
    description,
    modified_record,
    expected,
    records,
    t0_ns,
    success_ns,
    current_success=True,
    old_action=False,
    data_source="field_baseline_copy",
):
    tracker = GoalTracker(loc_max_age_ns=NS_PER_SEC)
    tracker.case_id = name
    run_id = f"W5R-{name}"
    dispatch_ns = success_ns - int(round(0.2 * NS_PER_SEC))
    tracker.start_run(run_id, start_ns=dispatch_ns, event_id="run")
    tracker.dispatch_target(
        Dispatch(
            run_id=run_id,
            goal_id=GOAL_ID,
            goal_seq=1,
            point_name=POINT_NAME,
            map_id=MAP_ID,
            frame_id=FRAME_ID,
            dispatch_ns=dispatch_ns,
            x=TARGET_X,
            y=TARGET_Y,
            yaw_deg=TARGET_YAW_DEG,
        ),
        event_id="dispatch",
    )
    if old_action:
        tracker.on_action(
            ActionEvent(
                event_id="old_success",
                run_id="W5R-OLD",
                goal_id=GOAL_ID,
                map_id=MAP_ID,
                status=3,
                stamp_ns=success_ns - int(round(0.1 * NS_PER_SEC)),
                source="synthetic_copy",
                basis="旧运行成功测试",
            )
        )
    if current_success:
        tracker.on_action(
            ActionEvent(
                event_id="success",
                run_id=run_id,
                goal_id=GOAL_ID,
                map_id=MAP_ID,
                status=3,
                stamp_ns=success_ns,
                source="synthetic_copy",
                basis="以现场目标为母本的任务3测试副本",
            )
        )
    for row in records:
        tracker.on_loc(
            LocEvent(
                event_id="loc",
                map_id=MAP_ID,
                frame_id=FRAME_ID,
                stamp_ns=row["stamp_ns"],
                received_ns=row["stamp_ns"],
                x=row["map_x"],
                y=row["map_y"],
                source="synthetic_copy",
            )
        )
        tracker.on_odom(
            OdomEvent(
                event_id="odom",
                stamp_ns=row["stamp_ns"],
                vx=row["vx"],
                vy=row["vy"],
                wz=row["wz"],
                source="synthetic_copy",
            )
        )

    confirmations = [row for row in tracker.rows if row["decision"] == "CONFIRMED"]
    break_reasons = {
        "POSITION_ERR",
        "SPEED_OVER",
        "GAP_RESTART",
        "TIME_OUT_OF_ORDER",
        "LOC_STALE",
        "LOC_FUTURE",
        "LOC_OUT_OF_ORDER",
        "NO_LOC",
        "NO_SUCCESS",
    }
    breaks = [
        row
        for row in tracker.rows
        if row["event_kind"] == "odom" and row["reason"] in break_reasons
    ]
    break_row = breaks[0] if breaks else None
    restart_row = None
    if break_row is not None:
        # 断档本身会在同一条记录重新开始计时；其他中断从下一条 odom 重新开始。
        if break_row.get("timer_start_ns") is not None:
            restart_row = break_row
        else:
            try:
                break_index = tracker.rows.index(break_row)
            except ValueError:
                break_index = len(tracker.rows)
            for row in tracker.rows[break_index + 1 :]:
                if row["event_kind"] == "odom" and row["timer_start_ns"] is not None:
                    restart_row = row
                    break
    confirm_rel = (
        (confirmations[0]["confirm_ns"] - t0_ns) / NS_PER_SEC if confirmations else None
    )
    summary = {
        "case": name,
        "description": description,
        "data_source": data_source,
        "modified_record": modified_record,
        "expected": expected,
        "break_reason": break_row["reason"] if break_row else "",
        "break_rel_s": (
            (break_row["event_ns"] - t0_ns) / NS_PER_SEC if break_row else ""
        ),
        "restart_rel_s": (
            (restart_row["timer_start_ns"] - t0_ns) / NS_PER_SEC if restart_row else ""
        ),
        "confirm_rel_s": confirm_rel if confirm_rel is not None else "",
        "confirm_count": len(confirmations),
        "actual": (
            f"确认 {len(confirmations)} 次，confirm_rel={confirm_rel:.6f}s"
            if confirmations
            else "未确认"
        ),
        "note": "",
    }
    return tracker, summary


def main():
    TASK3_DIR.mkdir(parents=True, exist_ok=True)
    rows = load_field_pose()
    gate, t0_ns, success_ns = load_gate()
    baseline = make_rows(rows, BASELINE_START_REL_S, BASELINE_END_REL_S)

    all_decisions = []
    summaries = []

    def add_result(name, description, modified, expected, tracker, summary, **kwargs):
        all_decisions.extend(tracker.rows)
        summaries.append(summary)

    # 正常到达
    tracker, summary = run_case(
        "T3_NORMAL",
        "现场目标 40.2-44.4s 记录，正常停稳",
        "无修改",
        "确认 1 次，约 42.209s",
        baseline,
        t0_ns,
        success_ns,
    )
    add_result("T3_NORMAL", "", "", "", tracker, summary)

    # 位置超差：一条记录的 map_x 加 0.5m
    records = [dict(row) for row in baseline]
    target = closest(records, 41.0)
    target["map_x"] += 0.5
    tracker, summary = run_case(
        "T3_POSITION_OVER",
        "位置超差：只改 41.0s 附近一条记录的 map_x +0.5m",
        f"rel={target['bag_rel_s']:.6f}s 的 map_x 由原值加 0.5m",
        "该条 POSITION_ERR 清零；下一条重新计时，约 43.0s 确认",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 速度中断：一条记录 vx=0.2
    records = [dict(row) for row in baseline]
    target = closest(records, 41.0)
    target["vx"] = 0.2
    tracker, summary = run_case(
        "T3_SPEED_INTERRUPT",
        "速度中断：只改 41.0s 附近一条记录的 vx=0.2m/s",
        f"rel={target['bag_rel_s']:.6f}s 的 vx 改为 0.2",
        "该条 SPEED_OVER 清零；下一条重新计时，约 43.0s 确认",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 采样断档：删除 41.0-41.2s 的记录
    records = [
        dict(row)
        for row in baseline
        if not (41.0 <= row["bag_rel_s"] < 41.2)
    ]
    tracker, summary = run_case(
        "T3_SAMPLING_GAP",
        "采样断档：删除 41.0-41.2s 的记录",
        "删除 [41.0, 41.2)s 的 odom/loc 记录",
        "41.2s 处 GAP_RESTART；重新积满 2 秒，约 43.2s 确认",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 只有两条相隔很久的低速记录
    records = [
        closest(rows, 40.2038),
        closest(rows, 42.4),
    ]
    tracker, summary = run_case(
        "T3_TWO_LOW_SPEED",
        "只有两条相隔很久的低速记录",
        "只保留 40.2038s 和 42.4s 两条记录",
        "不确认；42.4s 处 GAP_RESTART",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    records = [
        closest(rows, 40.2038),
        closest(rows, 42.4),
    ] + make_rows(rows, 42.41, 44.6)
    tracker, summary = run_case(
        "T3_TWO_LOW_SPEED_CONTINUE",
        "两条相隔很久的低速记录后继续喂数据",
        "两条记录后接 42.41s 起的正常记录",
        "不确认直到 42.4s 重新积满，约 44.4s 确认",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 重复时间：插入同一条记录
    records = [dict(row) for row in baseline]
    target = closest(records, 41.0)
    duplicate = dict(target)
    records.append(duplicate)
    records.sort(key=lambda item: (item["bag_ns"], item["stamp_ns"]))
    tracker, summary = run_case(
        "T3_DUPLICATE_TIME",
        "重复时间：重复 41.0s 附近的一条记录",
        f"重复 rel={target['bag_rel_s']:.6f}s 的记录",
        "重复时间 TIME_OUT_OF_ORDER；下一条重新计时，约 43.0s 确认",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 倒序时间：把一条记录的时间戳提前
    records = [dict(row) for row in baseline]
    target = closest(records, 41.0)
    reverse = dict(target)
    reverse["stamp_ns"] = target["stamp_ns"] - int(0.05 * NS_PER_SEC)
    reverse["bag_ns"] = target["bag_ns"]
    records.append(reverse)
    records.sort(key=lambda item: (item["bag_ns"], item["stamp_ns"]))
    tracker, summary = run_case(
        "T3_REVERSE_TIME",
        "倒序时间：把 41.0s 附近一条记录的 stamp 提前 0.05s",
        f"rel={target['bag_rel_s']:.6f}s 的 stamp 提前 0.05s",
        "倒序时间 TIME_OUT_OF_ORDER；下一条重新计时，约 43.0s 确认",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 旧目标成功：旧运行 status=3 在新运行开头到达
    tracker, summary = run_case(
        "T3_OLD_TARGET_SUCCESS",
        "旧目标成功：在当前目标前插入旧运行 status=3",
        "插入 run_id=W5R-OLD、goal_id=week5_stop_01 的 status=3",
        "旧运行 OLD_RUN 被忽略；当前目标仍按正常段确认",
        baseline,
        t0_ns,
        success_ns,
        old_action=True,
    )
    add_result("", "", "", "", tracker, summary)

    # 只有旧目标成功，没有当前成功
    tracker, summary = run_case(
        "T3_OLD_TARGET_ONLY",
        "只有旧目标成功，没有当前目标 status=3",
        "只保留旧运行 status=3，去掉当前目标的 status=3",
        "每个 odom 都 NO_SUCCESS；不确认",
        baseline,
        t0_ns,
        success_ns,
        current_success=False,
        old_action=True,
    )
    add_result("", "", "", "", tracker, summary)

    # 确认后继续来消息
    records = make_rows(rows, BASELINE_START_REL_S, 46.0)
    tracker, summary = run_case(
        "T3_AFTER_CONFIRM",
        "确认后继续来消息：母本延长到 46.0s",
        "40.2-46.0s 全部记录",
        "确认 1 次；42.209s 后所有消息 ALREADY_CONFIRMED",
        records,
        t0_ns,
        success_ns,
    )
    add_result("", "", "", "", tracker, summary)

    # 持续低速缓行：合成对照，v=0.05 持续 3 秒
    creep_records = []
    start_ns = success_ns + int(0.1 * NS_PER_SEC)
    for index in range(31):
        creep_records.append(
            {
                "bag_ns": start_ns + index * int(0.1 * NS_PER_SEC),
                "stamp_ns": start_ns + index * int(0.1 * NS_PER_SEC),
                "bag_rel_s": 0.0,
                "map_x": TARGET_X,
                "map_y": TARGET_Y,
                "vx": 0.05,
                "vy": 0.0,
                "wz": 0.005,
                "v": 0.05,
                "w": 0.005,
            }
        )
    tracker, summary = run_case(
        "T3_SUSTAINED_CREEP",
        "持续低速缓行：v=0.05m/s 持续 3 秒（合成对照）",
        "合成 31 条 v=0.05m/s、w=0.005rad/s 的记录",
        "全程 SPEED_OVER；不确认",
        creep_records,
        t0_ns,
        success_ns,
        data_source="synthetic",
    )
    add_result("", "", "", "", tracker, summary)

    # 写出
    summary_fields = list(summaries[0].keys())
    with open(TASK3_DIR / "task3_summary.csv", "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=summary_fields, extrasaction="ignore")
        writer.writeheader()
        for row in summaries:
            writer.writerow(row)
    decision_fields = list(all_decisions[0].keys())
    with open(TASK3_DIR / "task3_decisions.csv", "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=decision_fields, extrasaction="ignore")
        writer.writeheader()
        for row in all_decisions:
            writer.writerow(row)

    print(f"任务3 场景数: {len(summaries)}")
    for row in summaries:
        print(
            f"{row['case']}: break={row['break_reason'] or '-'} "
            f"break_rel={row['break_rel_s'] or '-'} "
            f"restart_rel={row['restart_rel_s'] or '-'} "
            f"confirm_rel={row['confirm_rel_s'] or '-'} "
            f"count={row['confirm_count']}"
        )
    print(f"已写出: {TASK3_DIR / 'task3_summary.csv'}")
    print(f"已写出: {TASK3_DIR / 'task3_decisions.csv'}")


if __name__ == "__main__":
    main()
