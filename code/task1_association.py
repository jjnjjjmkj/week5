#!/usr/bin/env python3
"""任务 1：当前运行/当前目标关联、成功标志、计时起点与触发锁。"""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional

from week5_common import NS_PER_SEC, planar_error


POSITION_TOLERANCE_M = 0.35
DEFAULT_LOC_MAX_AGE_NS = 4 * NS_PER_SEC
DEFAULT_V_MAX = 0.02
DEFAULT_WZ_MAX = 0.02
DEFAULT_MAX_SPEED_GAP_NS = NS_PER_SEC // 10  # 0.1 s
DEFAULT_STOP_NS = 2 * NS_PER_SEC


@dataclass
class Dispatch:
    run_id: str
    goal_id: str
    goal_seq: int
    point_name: str
    map_id: str
    frame_id: str
    dispatch_ns: int
    x: float
    y: float
    yaw_deg: float


@dataclass
class ActionEvent:
    event_id: str
    run_id: str
    goal_id: str
    map_id: str
    status: int
    stamp_ns: int
    source: str = "synthetic"
    basis: str = ""


@dataclass
class LocEvent:
    event_id: str
    map_id: str
    frame_id: str
    stamp_ns: int
    received_ns: int
    x: float
    y: float
    source: str = "synthetic"


@dataclass
class OdomEvent:
    event_id: str
    stamp_ns: int
    vx: float
    vy: float
    wz: float
    source: str = "synthetic"
    pose_age_ns: Optional[int] = None


class GoalTracker:
    """一个目标号一个状态；dispatch/start_run 会清空旧状态。"""

    def __init__(
        self,
        loc_max_age_ns=DEFAULT_LOC_MAX_AGE_NS,
        v_max=DEFAULT_V_MAX,
        wz_max=DEFAULT_WZ_MAX,
        max_speed_gap_ns=DEFAULT_MAX_SPEED_GAP_NS,
        stop_ns=DEFAULT_STOP_NS,
        position_tolerance_m=POSITION_TOLERANCE_M,
    ):
        self.loc_max_age_ns = loc_max_age_ns
        self.v_max = v_max
        self.wz_max = wz_max
        self.max_speed_gap_ns = max_speed_gap_ns
        self.stop_ns = stop_ns
        self.position_tolerance_m = position_tolerance_m

        self.case_id = ""
        self.run_id = None
        self.dispatch = None
        self.used_run_ids = set()
        self.used_goal_ids = set()
        self.last_goal_seq = 0
        self.rows: List[Dict] = []

        self.success_flag = False
        self.timer_start_ns = None
        self.trigger_latched = False
        self.confirm_ns = None
        self.last_speed_ns = None
        self.last_loc_ns = None
        self.latest_loc = None
        self._reset_target_state()

    def _reset_target_state(self):
        self.success_flag = False
        self.timer_start_ns = None
        self.trigger_latched = False
        self.confirm_ns = None
        self.last_speed_ns = None
        self.last_loc_ns = None
        self.latest_loc = None

    def _reset_timer(self):
        self.timer_start_ns = None

    def _current_dispatch(self):
        return self.dispatch

    def _log(
        self,
        kind,
        event_id,
        event_ns,
        decision,
        reason,
        source="synthetic",
        basis="",
        note="",
        loc_ns=None,
        loc_age_ns=None,
        error_m=None,
        speed_mps=None,
        angular_rps=None,
        pose_age_ns=None,
    ):
        dispatch = self._current_dispatch()
        accumulated = None
        if self.timer_start_ns is not None and event_ns is not None:
            accumulated = int(event_ns - self.timer_start_ns)
        self.rows.append(
            {
                "case_id": self.case_id,
                "event_id": event_id,
                "event_kind": kind,
                "event_ns": event_ns,
                "source": source,
                "basis": basis,
                "run_id": self.run_id or "",
                "goal_id": dispatch.goal_id if dispatch else "",
                "goal_seq": dispatch.goal_seq if dispatch else "",
                "point_name": dispatch.point_name if dispatch else "",
                "map_id": dispatch.map_id if dispatch else "",
                "decision": decision,
                "reason": reason,
                "success_flag": self.success_flag,
                "timer_start_ns": self.timer_start_ns,
                "accumulated_ns": accumulated,
                "trigger_latched": self.trigger_latched,
                "confirm_ns": self.confirm_ns,
                "loc_ns": loc_ns,
                "loc_age_ns": loc_age_ns,
                "pose_age_ns": pose_age_ns,
                "error_m": error_m,
                "speed_mps": speed_mps,
                "angular_rps": angular_rps,
                "note": note,
            }
        )

    # ------------------------------------------------------------------
    # 运行 / 派发
    # ------------------------------------------------------------------
    def start_run(self, run_id, start_ns=0, event_id="run"):
        if run_id in self.used_run_ids:
            raise ValueError(f"run_id 已使用，不能复用: {run_id}")
        self.used_run_ids.add(run_id)
        self.run_id = run_id
        self.dispatch = None
        self._reset_target_state()
        self._log(
            "run_start",
            event_id,
            start_ns,
            "START_RUN",
            "NEW_RUN",
            note="新一轮运行，清空上一轮目标状态",
        )

    def dispatch_target(self, dispatch, event_id="dispatch"):
        if self.run_id is None:
            raise ValueError("先调用 start_run 再 dispatch")
        if dispatch.run_id != self.run_id:
            raise ValueError(
                f"dispatch.run_id={dispatch.run_id!r} 与当前 run_id={self.run_id!r} 不一致"
            )
        if dispatch.goal_id in self.used_goal_ids:
            raise ValueError(f"goal_id 已使用，不能复用: {dispatch.goal_id}")
        if dispatch.goal_seq <= self.last_goal_seq:
            raise ValueError(
                f"goal_seq={dispatch.goal_seq} 必须大于上一个 goal_seq={self.last_goal_seq}"
            )
        self.used_goal_ids.add(dispatch.goal_id)
        self.last_goal_seq = dispatch.goal_seq
        self.dispatch = dispatch
        self._reset_target_state()
        self._log(
            "dispatch",
            event_id,
            dispatch.dispatch_ns,
            "DISPATCH",
            "NEW_GOAL",
            note="切换点位/新目标：清空 success_flag、timer_start_ns、trigger_latched",
        )

    # ------------------------------------------------------------------
    # 事件
    # ------------------------------------------------------------------
    def on_action(self, ev):
        dispatch = self.dispatch
        if dispatch is None:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "NO_CURRENT_GOAL",
                source=ev.source,
                basis=ev.basis,
            )
            return "NO_CURRENT_GOAL"

        if ev.run_id != self.run_id:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "OLD_RUN",
                source=ev.source,
                basis=ev.basis,
                note=f"event.run_id={ev.run_id}",
            )
            return "OLD_RUN"

        if ev.goal_id != dispatch.goal_id:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "OTHER_GOAL",
                source=ev.source,
                basis=ev.basis,
                note=f"event.goal_id={ev.goal_id}",
            )
            return "OTHER_GOAL"

        if ev.map_id != dispatch.map_id:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "OTHER_MAP",
                source=ev.source,
                basis=ev.basis,
            )
            return "OTHER_MAP"

        if ev.status != 3:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "STATUS_NOT_3",
                source=ev.source,
                basis=ev.basis,
                note=f"status={ev.status}",
            )
            return "STATUS_NOT_3"

        if ev.stamp_ns < dispatch.dispatch_ns:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "OLD_RESULT",
                source=ev.source,
                basis=ev.basis,
            )
            return "OLD_RESULT"

        if self.trigger_latched:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "ALREADY_CONFIRMED",
                source=ev.source,
                basis=ev.basis,
            )
            return "ALREADY_CONFIRMED"

        if self.success_flag:
            self._log(
                "action",
                ev.event_id,
                ev.stamp_ns,
                "ACCEPT",
                "SUCCESS_ALREADY_SET",
                source=ev.source,
                basis=ev.basis,
            )
            return "SUCCESS_ALREADY_SET"

        self.success_flag = True
        self._log(
            "action",
            ev.event_id,
            ev.stamp_ns,
            "ACCEPT",
            "SUCCESS",
            source=ev.source,
            basis=ev.basis,
            note="当前运行、当前目标的 status=3，允许后续位置/速度检查",
        )
        return "SUCCESS"

    def on_loc(self, ev):
        dispatch = self.dispatch
        if dispatch is None:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "NO_CURRENT_GOAL",
                source=ev.source,
            )
            return "NO_CURRENT_GOAL"

        if ev.map_id != dispatch.map_id:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "OTHER_MAP",
                source=ev.source,
                loc_ns=ev.stamp_ns,
            )
            return "OTHER_MAP"

        if ev.frame_id != dispatch.frame_id:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "WRONG_FRAME",
                source=ev.source,
                loc_ns=ev.stamp_ns,
            )
            return "WRONG_FRAME"

        if ev.stamp_ns < dispatch.dispatch_ns:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "LOC_OLD_RUN",
                source=ev.source,
                loc_ns=ev.stamp_ns,
                note="定位早于本次 dispatch，不能用于本轮",
            )
            return "LOC_OLD_RUN"

        if ev.stamp_ns > ev.received_ns:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "LOC_FUTURE",
                source=ev.source,
                loc_ns=ev.stamp_ns,
                note="定位时间晚于当前接收时间",
            )
            return "LOC_FUTURE"

        age = ev.received_ns - ev.stamp_ns
        if age > self.loc_max_age_ns:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "LOC_STALE",
                source=ev.source,
                loc_ns=ev.stamp_ns,
                loc_age_ns=age,
            )
            return "LOC_STALE"

        if self.last_loc_ns is not None and ev.stamp_ns <= self.last_loc_ns:
            self._log(
                "loc",
                ev.event_id,
                ev.received_ns,
                "IGNORE",
                "LOC_OUT_OF_ORDER",
                source=ev.source,
                loc_ns=ev.stamp_ns,
                loc_age_ns=age,
                note=f"last_loc_ns={self.last_loc_ns}",
            )
            return "LOC_OUT_OF_ORDER"

        self.last_loc_ns = ev.stamp_ns
        self.latest_loc = ev
        error = planar_error(ev.x, ev.y, dispatch.x, dispatch.y)
        self._log(
            "loc",
            ev.event_id,
            ev.received_ns,
            "ACCEPT",
            "LOC_OK",
            source=ev.source,
            loc_ns=ev.stamp_ns,
            loc_age_ns=age,
            error_m=error,
        )
        return "LOC_OK"

    def on_odom(self, ev):
        dispatch = self.dispatch
        if dispatch is None:
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "NO_CURRENT_GOAL",
                source=ev.source,
            )
            return "NO_CURRENT_GOAL"

        speed = math.hypot(ev.vx, ev.vy)
        angular = abs(ev.wz)

        if not self.success_flag:
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "NO_SUCCESS",
                source=ev.source,
                note="当前目标尚未有 status=3 成功结果",
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
            )
            return "NO_SUCCESS"

        if self.trigger_latched:
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "IGNORE",
                "ALREADY_CONFIRMED",
                source=ev.source,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
            )
            return "ALREADY_CONFIRMED"

        gap = False
        if self.last_speed_ns is not None:
            if ev.stamp_ns <= self.last_speed_ns:
                self._reset_timer()
                self._log(
                    "odom",
                    ev.event_id,
                    ev.stamp_ns,
                    "RESET",
                    "TIME_OUT_OF_ORDER",
                    source=ev.source,
                    note=f"last_speed_ns={self.last_speed_ns}",
                    speed_mps=speed,
                    angular_rps=angular,
                    pose_age_ns=ev.pose_age_ns,
                )
                return "TIME_OUT_OF_ORDER"
            if ev.stamp_ns - self.last_speed_ns > self.max_speed_gap_ns:
                self._reset_timer()
                gap = True
        self.last_speed_ns = ev.stamp_ns

        loc = self.latest_loc
        if loc is None:
            self._reset_timer()
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "RESET",
                "NO_LOC",
                source=ev.source,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
            )
            return "NO_LOC"

        if loc.stamp_ns > ev.stamp_ns:
            self._reset_timer()
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "RESET",
                "LOC_FUTURE",
                source=ev.source,
                loc_ns=loc.stamp_ns,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
            )
            return "LOC_FUTURE"

        loc_age = ev.stamp_ns - loc.stamp_ns
        if loc_age > self.loc_max_age_ns:
            self._reset_timer()
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "RESET",
                "LOC_STALE",
                source=ev.source,
                loc_ns=loc.stamp_ns,
                loc_age_ns=loc_age,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
            )
            return "LOC_STALE"

        error = planar_error(loc.x, loc.y, dispatch.x, dispatch.y)
        if error > self.position_tolerance_m:
            self._reset_timer()
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "RESET",
                "POSITION_ERR",
                source=ev.source,
                loc_ns=loc.stamp_ns,
                loc_age_ns=loc_age,
                error_m=error,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
            )
            return "POSITION_ERR"

        if speed > self.v_max or angular > self.wz_max:
            self._reset_timer()
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "RESET",
                "SPEED_OVER",
                source=ev.source,
                loc_ns=loc.stamp_ns,
                loc_age_ns=loc_age,
                error_m=error,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
                note=f"v={speed:.6f}, wz={angular:.6f}",
            )
            return "SPEED_OVER"

        if self.timer_start_ns is None:
            self.timer_start_ns = ev.stamp_ns
        accumulated = ev.stamp_ns - self.timer_start_ns

        if accumulated >= self.stop_ns:
            self.trigger_latched = True
            self.confirm_ns = ev.stamp_ns
            self._log(
                "odom",
                ev.event_id,
                ev.stamp_ns,
                "CONFIRMED",
                "STOP_CONFIRMED",
                source=ev.source,
                loc_ns=loc.stamp_ns,
                loc_age_ns=loc_age,
                error_m=error,
                speed_mps=speed,
                angular_rps=angular,
                pose_age_ns=ev.pose_age_ns,
                note=(
                    f"停止计时 {accumulated / NS_PER_SEC:.3f}s"
                    + ("；上一采样断档后重新开始" if gap else "")
                ),
            )
            return "CONFIRMED"

        self._log(
            "odom",
            ev.event_id,
            ev.stamp_ns,
            "ACCUMULATING",
            "GAP_RESTART" if gap else "SPEED_OK",
            source=ev.source,
            loc_ns=loc.stamp_ns,
            loc_age_ns=loc_age,
            error_m=error,
            speed_mps=speed,
            angular_rps=angular,
            pose_age_ns=ev.pose_age_ns,
            note=(
                f"累计 {accumulated / NS_PER_SEC:.3f}s；"
                + ("本次断档后重新开始计时" if gap else "继续累计")
            ),
        )
        return "GAP_RESTART" if gap else "ACCUMULATING"
