#!/usr/bin/env python3
"""任务 1：A/B/C 合成事件，以及切换/关联/定位异常回放。"""

import csv
from pathlib import Path
import sys

from task1_association import (
    ActionEvent,
    Dispatch,
    GoalTracker,
    LocEvent,
    OdomEvent,
)
from week5_common import CODE_DIR, NS_PER_SEC, load_yaml


POINT_DIR = CODE_DIR / "site_three" / "site_a"
LOG_DIR = CODE_DIR / "logs"

EVENT_FIELDS = [
    "case_id",
    "event_id",
    "event_kind",
    "event_ns",
    "run_id",
    "goal_id",
    "goal_seq",
    "point_name",
    "map_id",
    "frame_id",
    "status",
    "x",
    "y",
    "vx",
    "vy",
    "wz",
    "loc_ns",
    "loc_x",
    "loc_y",
    "source",
    "basis",
    "note",
]


def sec(value):
    return int(round(value * NS_PER_SEC))


class Recorder:
    def __init__(self, tracker):
        self.tracker = tracker
        self.events = []
        self.event_counter = 0
        self.goal_seq = 0
        self.points = {}

    def next_event_id(self, prefix):
        self.event_counter += 1
        return f"{prefix}{self.event_counter:04d}"

    def _add_event(self, **kwargs):
        row = {key: "" for key in EVENT_FIELDS}
        row.update(kwargs)
        self.events.append(row)
        return row["event_id"]

    def load_points(self):
        waypoints = load_yaml(POINT_DIR / "waypoints.yaml")
        for point in waypoints["points"]:
            self.points[point["name"]] = point
        return self.points

    def start_run(self, case_id, run_id, start_ns):
        event_id = self.next_event_id("r")
        self.tracker.case_id = case_id
        self.tracker.start_run(run_id, start_ns=start_ns, event_id=event_id)
        self._add_event(
            case_id=case_id,
            event_id=event_id,
            event_kind="run_start",
            event_ns=start_ns,
            run_id=run_id,
            source="synthetic",
            note="新一轮运行",
        )
        return event_id

    def dispatch(self, case_id, run_id, goal_id, point_name, dispatch_ns, x, y, yaw_deg, note=""):
        event_id = self.next_event_id("d")
        self.goal_seq += 1
        self.tracker.case_id = case_id
        dispatch = Dispatch(
            run_id=run_id,
            goal_id=goal_id,
            goal_seq=self.goal_seq,
            point_name=point_name,
            map_id="site_a",
            frame_id="map",
            dispatch_ns=dispatch_ns,
            x=x,
            y=y,
            yaw_deg=yaw_deg,
        )
        self.tracker.dispatch_target(dispatch, event_id=event_id)
        self._add_event(
            case_id=case_id,
            event_id=event_id,
            event_kind="dispatch",
            event_ns=dispatch_ns,
            run_id=run_id,
            goal_id=goal_id,
            goal_seq=self.goal_seq,
            point_name=point_name,
            map_id="site_a",
            frame_id="map",
            x=x,
            y=y,
            source="synthetic",
            note=note,
        )
        return event_id

    def action(self, case_id, run_id, goal_id, map_id, status, stamp_ns, point_name="", note=""):
        event_id = self.next_event_id("a")
        ev = ActionEvent(
            event_id=event_id,
            run_id=run_id,
            goal_id=goal_id,
            map_id=map_id,
            status=status,
            stamp_ns=stamp_ns,
            source="synthetic",
            basis="",
        )
        self.tracker.case_id = case_id
        reason = self.tracker.on_action(ev)
        dispatch = self.tracker.dispatch
        self._add_event(
            case_id=case_id,
            event_id=event_id,
            event_kind="action",
            event_ns=stamp_ns,
            run_id=run_id,
            goal_id=goal_id,
            goal_seq=dispatch.goal_seq if dispatch else "",
            point_name=point_name,
            map_id=map_id,
            frame_id="map",
            status=status,
            source="synthetic",
            note=note or reason,
        )
        return event_id

    def loc(self, case_id, map_id, frame_id, stamp_ns, received_ns, x, y, note=""):
        event_id = self.next_event_id("l")
        ev = LocEvent(
            event_id=event_id,
            map_id=map_id,
            frame_id=frame_id,
            stamp_ns=stamp_ns,
            received_ns=received_ns,
            x=x,
            y=y,
            source="synthetic",
        )
        self.tracker.case_id = case_id
        reason = self.tracker.on_loc(ev)
        dispatch = self.tracker.dispatch
        self._add_event(
            case_id=case_id,
            event_id=event_id,
            event_kind="loc",
            event_ns=received_ns,
            run_id=self.tracker.run_id or "",
            goal_id=dispatch.goal_id if dispatch else "",
            goal_seq=dispatch.goal_seq if dispatch else "",
            point_name=dispatch.point_name if dispatch else "",
            map_id=map_id,
            frame_id=frame_id,
            x=x,
            y=y,
            loc_ns=stamp_ns,
            loc_x=x,
            loc_y=y,
            source="synthetic",
            note=note or reason,
        )
        return event_id

    def odom(self, case_id, stamp_ns, vx, vy, wz, note=""):
        event_id = self.next_event_id("o")
        ev = OdomEvent(
            event_id=event_id,
            stamp_ns=stamp_ns,
            vx=vx,
            vy=vy,
            wz=wz,
            source="synthetic",
        )
        self.tracker.case_id = case_id
        reason = self.tracker.on_odom(ev)
        dispatch = self.tracker.dispatch
        self._add_event(
            case_id=case_id,
            event_id=event_id,
            event_kind="odom",
            event_ns=stamp_ns,
            run_id=self.tracker.run_id or "",
            goal_id=dispatch.goal_id if dispatch else "",
            goal_seq=dispatch.goal_seq if dispatch else "",
            point_name=dispatch.point_name if dispatch else "",
            map_id="site_a",
            frame_id="odom",
            vx=vx,
            vy=vy,
            wz=wz,
            source="synthetic",
            note=note or reason,
        )
        return event_id

    def stable_odom(self, case_id, start_ns, duration_ns, dt_ns=sec(0.1), vx=0.005, vy=0.0, wz=0.001):
        t = start_ns
        end = start_ns + duration_ns
        while t <= end:
            self.odom(case_id, t, vx, vy, wz)
            t += dt_ns


def write_csv(path, rows, fieldnames):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def find(rows, **kwargs):
    matches = []
    for row in rows:
        if all(row.get(key) == value for key, value in kwargs.items()):
            matches.append(row)
    return matches


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def main():
    tracker = GoalTracker()
    rec = Recorder(tracker)
    points = rec.load_points()

    def point(name):
        item = points[name]
        return float(item["x"]), float(item["y"]), float(item["yaw"])

    # ------------------------------------------------------------------
    # 主场景：A 确认 -> 切 B -> A 迟到结果 -> B 只有 1.9s -> 切 C 正常确认
    # ------------------------------------------------------------------
    main_case = "MAIN_A_B_C"
    rec.start_run(main_case, "W5R-SYN-MAIN", sec(0.0))

    x, y, yaw = point("P1")
    rec.dispatch(main_case, "W5R-SYN-MAIN", "A", "P1", sec(1.0), x, y, yaw, note="A->P1")
    rec.action(main_case, "W5R-SYN-MAIN", "A", "site_a", 3, sec(1.05), point_name="P1")
    rec.loc(main_case, "site_a", "map", sec(1.10), sec(1.10), x, y)
    rec.stable_odom(main_case, sec(1.20), sec(2.0))
    require(
        find(tracker.rows, case_id=main_case, goal_id="A", decision="CONFIRMED"),
        "A 应该在连续 2.0 秒后确认",
    )

    x, y, yaw = point("P2")
    dispatch_b_id = rec.dispatch(
        main_case, "W5R-SYN-MAIN", "B", "P2", sec(4.0), x, y, yaw, note="切到 B，清空 A 的状态"
    )
    late_a_id = rec.action(
        main_case,
        "W5R-SYN-MAIN",
        "A",
        "site_a",
        3,
        sec(4.10),
        point_name="P1",
        note="A 的迟到 status=3，不能被 B 接收",
    )
    rec.action(main_case, "W5R-SYN-MAIN", "B", "site_a", 3, sec(4.20), point_name="P2")
    rec.loc(main_case, "site_a", "map", sec(4.30), sec(4.30), x, y)
    rec.stable_odom(main_case, sec(4.40), sec(1.9))
    rec.odom(main_case, sec(6.40), vx=0.20, vy=0.0, wz=0.0, note="B 超速，打断 1.9 秒累计")

    x, y, yaw = point("P3")
    rec.dispatch(
        main_case, "W5R-SYN-MAIN", "C", "P3", sec(7.0), x, y, yaw, note="切到 C，清空 B 的状态"
    )
    rec.action(main_case, "W5R-SYN-MAIN", "C", "site_a", 3, sec(7.10), point_name="P3")
    rec.loc(main_case, "site_a", "map", sec(7.20), sec(7.20), x, y)
    rec.stable_odom(main_case, sec(7.30), sec(2.0))
    rec.action(
        main_case, "W5R-SYN-MAIN", "C", "site_a", 3, sec(9.35), point_name="P3", note="确认后的重复 status=3"
    )
    rec.odom(main_case, sec(9.40), vx=0.005, vy=0.0, wz=0.001, note="确认后继续来消息")

    # ------------------------------------------------------------------
    # late_first_result：A 第一次结果一直没来，切 B 后才来
    # ------------------------------------------------------------------
    late_case = "LATE_FIRST_RESULT"
    rec.start_run(late_case, "W5R-SYN-LATE-FIRST", sec(10.0))
    x, y, yaw = point("P1")
    rec.dispatch(late_case, "W5R-SYN-LATE-FIRST", "L_A", "P1", sec(10.0), x, y, yaw)
    x, y, yaw = point("P2")
    rec.dispatch(late_case, "W5R-SYN-LATE-FIRST", "L_B", "P2", sec(10.5), x, y, yaw)
    rec.action(
        late_case,
        "W5R-SYN-LATE-FIRST",
        "L_A",
        "site_a",
        3,
        sec(10.6),
        point_name="P1",
        note="A 的第一次 status=3 在切到 B 后才到",
    )
    rec.action(late_case, "W5R-SYN-LATE-FIRST", "L_B", "site_a", 3, sec(10.7), point_name="P2")
    rec.loc(late_case, "site_a", "map", sec(10.8), sec(10.8), x, y)
    rec.stable_odom(late_case, sec(10.9), sec(2.0))
    require(
        find(tracker.rows, case_id=late_case, goal_id="L_B", decision="CONFIRMED"),
        "late_first_result 中，B 自己收到 status=3 后应能正常确认",
    )

    # ------------------------------------------------------------------
    # 旧运行：旧运行已确认，新运行不能让旧成功/旧锁串入
    # ------------------------------------------------------------------
    old_case = "OLD_RUN"
    rec.start_run(old_case, "W5R-SYN-OLD", sec(20.0))
    x, y, yaw = point("P1")
    rec.dispatch(old_case, "W5R-SYN-OLD", "O_A", "P1", sec(20.0), x, y, yaw)
    rec.action(old_case, "W5R-SYN-OLD", "O_A", "site_a", 3, sec(20.05), point_name="P1")
    rec.loc(old_case, "site_a", "map", sec(20.10), sec(20.10), x, y)
    rec.stable_odom(old_case, sec(20.20), sec(2.0))
    require(find(tracker.rows, case_id=old_case, goal_id="O_A", decision="CONFIRMED"), "旧运行应先确认")

    rec.start_run(old_case, "W5R-SYN-NEW", sec(23.0))
    rec.dispatch(old_case, "W5R-SYN-NEW", "N_A", "P1", sec(23.0), x, y, yaw)
    old_action_id = rec.action(
        old_case,
        "W5R-SYN-OLD",
        "O_A",
        "site_a",
        3,
        sec(23.1),
        point_name="P1",
        note="旧运行的 status=3 在新运行中迟到",
    )
    rec.action(old_case, "W5R-SYN-NEW", "N_A", "site_a", 3, sec(23.2), point_name="P1")
    rec.loc(old_case, "site_a", "map", sec(23.3), sec(23.3), x, y)
    rec.stable_odom(old_case, sec(23.4), sec(2.0))
    require(
        find(tracker.rows, case_id=old_case, goal_id="N_A", decision="CONFIRMED"),
        "新运行清空旧锁后应能正常确认",
    )

    # ------------------------------------------------------------------
    # 关联异常、定位异常、位置边界
    # ------------------------------------------------------------------
    assoc_case = "ASSOCIATION"
    rec.start_run(assoc_case, "W5R-SYN-ASSOC", sec(30.0))

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_A", "P1", sec(30.0), *point("P1"))
    other_goal_id = rec.action(
        assoc_case, "W5R-SYN-ASSOC", "X_OTHER", "site_a", 3, sec(30.1), note="其他目标"
    )

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_NS", "P1", sec(30.5), *point("P1"))
    not_success_id = rec.action(
        assoc_case, "W5R-SYN-ASSOC", "X_NS", "site_a", 4, sec(30.6), note="status=4，不是成功"
    )

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_MISS", "P1", sec(31.0), *point("P1"))
    rec.action(assoc_case, "W5R-SYN-ASSOC", "X_MISS", "site_a", 3, sec(31.1), point_name="P1")
    no_loc_id = rec.odom(assoc_case, sec(31.2), 0.005, 0.0, 0.001, note="没有定位")

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_STALE", "P1", sec(31.5), *point("P1"))
    rec.action(assoc_case, "W5R-SYN-ASSOC", "X_STALE", "site_a", 3, sec(31.6), point_name="P1")
    stale_id = rec.loc(
        assoc_case,
        "site_a",
        "map",
        sec(31.7),
        sec(36.7),
        *point("P1")[:2],
        note="received 比 stamp 晚 5 秒，过期",
    )
    rec.odom(assoc_case, sec(36.8), 0.005, 0.0, 0.001)

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_FUTURE", "P1", sec(37.0), *point("P1"))
    rec.action(assoc_case, "W5R-SYN-ASSOC", "X_FUTURE", "site_a", 3, sec(37.1), point_name="P1")
    future_id = rec.loc(
        assoc_case,
        "site_a",
        "map",
        sec(37.5),
        sec(37.2),
        *point("P1")[:2],
        note="stamp 比 received 还晚，未来记录",
    )
    rec.odom(assoc_case, sec(37.6), 0.005, 0.0, 0.001)

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_OOO", "P1", sec(38.0), *point("P1"))
    rec.action(assoc_case, "W5R-SYN-ASSOC", "X_OOO", "site_a", 3, sec(38.1), point_name="P1")
    rec.loc(assoc_case, "site_a", "map", sec(38.2), sec(38.2), *point("P1")[:2])
    ooo_id = rec.loc(
        assoc_case,
        "site_a",
        "map",
        sec(38.1),
        sec(38.3),
        *point("P1")[:2],
        note="stamp 更早，乱序",
    )
    rec.odom(assoc_case, sec(38.4), 0.005, 0.0, 0.001)

    rec.dispatch(assoc_case, "W5R-SYN-ASSOC", "X_OLD", "P1", sec(39.0), *point("P1"))
    rec.action(assoc_case, "W5R-SYN-ASSOC", "X_OLD", "site_a", 3, sec(39.1), point_name="P1")
    old_loc_id = rec.loc(
        assoc_case,
        "site_a",
        "map",
        sec(38.9),
        sec(39.2),
        *point("P1")[:2],
        note="定位早于本次 dispatch",
    )
    rec.odom(assoc_case, sec(39.3), 0.005, 0.0, 0.001)

    boundary_case = "POSITION_BOUNDARY"
    rec.dispatch(
        boundary_case, "W5R-SYN-ASSOC", "X_BOUND", "BOUNDARY_TEST", sec(40.0), 0.0, 0.0, 0.0
    )
    rec.action(boundary_case, "W5R-SYN-ASSOC", "X_BOUND", "site_a", 3, sec(40.1), point_name="BOUNDARY_TEST")
    exact_id = rec.loc(boundary_case, "site_a", "map", sec(40.2), sec(40.2), 0.35, 0.0)
    rec.odom(boundary_case, sec(40.3), 0.005, 0.0, 0.001, note="error 恰好 0.35，应进入计时")
    over_id = rec.loc(boundary_case, "site_a", "map", sec(40.4), sec(40.4), 0.350001, 0.0)
    rec.odom(boundary_case, sec(40.5), 0.005, 0.0, 0.001, note="error 略大于 0.35，应清零")

    # ------------------------------------------------------------------
    # 断言
    # ------------------------------------------------------------------
    rows = tracker.rows
    row_by_id = {row["event_id"]: row for row in rows}

    require(
        row_by_id[dispatch_b_id]["success_flag"] is False
        and row_by_id[dispatch_b_id]["timer_start_ns"] is None
        and row_by_id[dispatch_b_id]["trigger_latched"] is False,
        "切到 B 必须清空 A 的 success_flag/timer_start_ns/trigger_latched",
    )
    require(row_by_id[late_a_id]["reason"] == "OTHER_GOAL", "A 的迟到结果必须按 OTHER_GOAL 拒绝")
    require(
        row_by_id[dispatch_b_id]["goal_id"] == "B", "dispatch B 的当前目标必须是 B"
    )

    require(
        not find(rows, case_id=main_case, goal_id="B", decision="CONFIRMED"),
        "B 只有 1.9 秒，不能确认",
    )
    require(
        find(rows, case_id=main_case, goal_id="B", decision="ACCUMULATING", accumulated_ns=sec(1.9)),
        "B 应记录累计 1.9 秒",
    )
    require(
        find(rows, case_id=main_case, goal_id="B", reason="SPEED_OVER"),
        "B 应在超速记录处被打断",
    )
    require(
        find(rows, case_id=main_case, goal_id="C", decision="CONFIRMED"),
        "C 应正常确认",
    )
    require(
        find(rows, case_id=main_case, goal_id="C", reason="ALREADY_CONFIRMED"),
        "C 确认后的 status=3/速度消息应被触发锁拒绝",
    )

    require(row_by_id[late_a_id]["case_id"] == main_case, "迟到 A 属于主场景")
    require(
        find(rows, case_id=late_case, reason="OTHER_GOAL"),
        "late_first_result 中 A 的首次 status=3 仍必须按 OTHER_GOAL 拒绝",
    )
    require(
        find(rows, case_id=late_case, goal_id="L_B", decision="CONFIRMED"),
        "late_first_result 中 B 应能正常确认",
    )

    require(row_by_id[old_action_id]["reason"] == "OLD_RUN", "旧运行结果必须按 OLD_RUN 拒绝")
    require(
        find(rows, case_id=old_case, goal_id="N_A", decision="CONFIRMED"),
        "新运行清空旧锁后应确认",
    )

    require(row_by_id[other_goal_id]["reason"] == "OTHER_GOAL", "其他目标必须拒绝")
    require(row_by_id[not_success_id]["reason"] == "STATUS_NOT_3", "status=4 不能置成功")
    require(row_by_id[no_loc_id]["reason"] == "NO_LOC", "缺定位不能进入速度检查")
    require(row_by_id[stale_id]["reason"] == "LOC_STALE", "过期定位必须拒绝")
    require(row_by_id[future_id]["reason"] == "LOC_FUTURE", "未来定位必须拒绝")
    require(row_by_id[ooo_id]["reason"] == "LOC_OUT_OF_ORDER", "乱序定位必须拒绝")
    require(row_by_id[old_loc_id]["reason"] == "LOC_OLD_RUN", "旧运行定位必须拒绝")
    require(
        find(rows, case_id=boundary_case, reason="POSITION_ERR"),
        "略大于 0.35 的位置误差应清零",
    )
    require(
        find(rows, case_id=boundary_case, goal_id="X_BOUND", decision="ACCUMULATING"),
        "恰好 0.35 应允许进入计时",
    )
    # 写出
    events_path = LOG_DIR / "task1_events.csv"
    decisions_path = LOG_DIR / "task1_decisions.csv"
    write_csv(events_path, rec.events, EVENT_FIELDS)
    decision_fields = list(rows[0].keys())
    write_csv(decisions_path, rows, decision_fields)

    confirmed = find(rows, decision="CONFIRMED")
    print(f"合成事件数: {len(rec.events)}")
    print(f"判定记录数: {len(rows)}")
    print(f"确认次数: {len(confirmed)}")
    for row in confirmed:
        print(
            f"  case={row['case_id']} run={row['run_id']} goal={row['goal_id']} "
            f"point={row['point_name']} confirm_ns={row['confirm_ns']}"
        )
    print(f"已写出: {events_path}")
    print(f"已写出: {decisions_path}")
    print("全部断言通过。")


if __name__ == "__main__":
    try:
        main()
    except AssertionError as exc:
        print(f"断言失败: {exc}", file=sys.stderr)
        sys.exit(1)
