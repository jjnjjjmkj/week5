#!/usr/bin/env python3
"""任务 1：校验三点配置（点名唯一、坐标、朝向、顺序）。"""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import List, Optional

from week5_common import (
    CODE_DIR,
    DEFAULT_FRAME,
    DEFAULT_MAP_ID,
    device_direction_deg,
    load_yaml,
    point_inside_bounds,
    quaternion_yaw_deg,
    wrap_angle_deg,
)


DEFAULT_POINT_DIR = CODE_DIR / "site_three" / "site_a"
DEFAULT_EXPECTED_NAMES = "P1,P2,P3"
DEFAULT_YAW_TOLERANCE_DEG = 1e-6


@dataclass
class Check:
    item: str
    passed: bool
    detail: str


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _is_finite_number(value):
    return _is_number(value) and math.isfinite(float(value))


def _add(checks, item, passed, detail):
    checks.append(Check(item=item, passed=bool(passed), detail=detail))


def _join(values):
    return "、".join(str(v) for v in values)


def load_mapping(path):
    """读取 YAML，返回 (数据, 错误信息)；顶层不是映射也视为错误。"""
    try:
        data = load_yaml(path)
    except FileNotFoundError:
        return None, f"文件不存在: {path}"
    except OSError as exc:
        return None, f"无法读取: {exc}"
    except Exception as exc:  # yaml.YAMLError 及其他结构错误
        return None, f"读取/解析失败: {exc}"
    if not isinstance(data, dict):
        return None, "顶层必须是映射（mapping）"
    return data, None


def _site_checks(site, expected_map_id):
    checks = []

    required = ["map_id", "bounds", "device"]
    missing = [key for key in required if key not in site]
    _add(
        checks,
        "site.yaml 顶层必填字段",
        not missing,
        "map_id、bounds、device 齐全" if not missing else f"缺少: {_join(missing)}",
    )

    map_id = site.get("map_id")
    if not isinstance(map_id, str) or not map_id.strip():
        _add(checks, "地图标识", False, "site.map_id 缺失、为空或不是字符串")
    elif expected_map_id is not None and map_id != expected_map_id:
        _add(
            checks,
            "地图标识",
            False,
            f"site.map_id='{map_id}'，与期望的场地标识 '{expected_map_id}' 不一致",
        )
    else:
        _add(checks, "地图标识", True, f"site.map_id='{map_id}'")

    bounds = site.get("bounds")
    if not isinstance(bounds, dict):
        _add(checks, "site.bounds 格式", False, "site.bounds 缺失或不是映射")
        bounds = None
    else:
        _add(checks, "site.bounds 格式", True, "site.bounds 为映射")

    if bounds is not None:
        required = ["xmin", "xmax", "ymin", "ymax"]
        missing = [key for key in required if key not in bounds]
        _add(
            checks,
            "site.bounds 必填字段",
            not missing,
            "xmin、xmax、ymin、ymax 齐全" if not missing else f"缺少: {_join(missing)}",
        )
        finite = []
        bad = []
        for key in required:
            if key not in bounds:
                continue
            if _is_finite_number(bounds[key]):
                finite.append(f"{key}={bounds[key]}")
            else:
                bad.append(f"{key}={bounds[key]!r}")
        _add(
            checks,
            "site.bounds 有限数值",
            not missing and not bad,
            _join(finite) if not missing and not bad else "字段缺失或含非有限数值",
        )
        if not missing and not bad:
            order_ok = bounds["xmin"] < bounds["xmax"] and bounds["ymin"] < bounds["ymax"]
            _add(
                checks,
                "边界顺序",
                order_ok,
                f"xmin={bounds['xmin']} < xmax={bounds['xmax']}，"
                f"ymin={bounds['ymin']} < ymax={bounds['ymax']}"
                if order_ok
                else "需满足 xmin < xmax 且 ymin < ymax",
            )
        else:
            _add(checks, "边界顺序", False, "边界字段缺失或含非有限数值")

    device = site.get("device")
    if not isinstance(device, dict):
        _add(checks, "site.device 格式", False, "site.device 缺失或不是映射")
        device = None
    else:
        _add(checks, "site.device 格式", True, "site.device 为映射")

    if device is not None:
        required = ["x", "y"]
        missing = [key for key in required if key not in device]
        _add(
            checks,
            "site.device 必填字段",
            not missing,
            "x、y 齐全" if not missing else f"缺少: {_join(missing)}",
        )
        finite = []
        bad = []
        for key in required:
            if key not in device:
                continue
            if _is_finite_number(device[key]):
                finite.append(f"{key}={device[key]}")
            else:
                bad.append(f"{key}={device[key]!r}")
        _add(
            checks,
            "site.device 有限数值",
            not missing and not bad,
            _join(finite) if not missing and not bad else "字段缺失或含非有限数值",
        )

    return checks, bounds, device


def _goal_checks(point, site, frame, goal_path, check_name, yaw_tol_deg):
    checks = []
    try:
        with open(goal_path, "r", encoding="utf-8") as handle:
            goal = json.load(handle)
    except FileNotFoundError:
        _add(checks, f"{check_name} 存在", False, f"文件不存在: {goal_path}")
        return checks
    except Exception as exc:
        _add(checks, f"{check_name} 可读", False, f"读取/解析失败: {exc}")
        return checks

    _add(checks, f"{check_name} 可读", True, str(goal_path))
    required = ["name", "frame_id", "position", "orientation"]
    missing = [key for key in required if key not in goal]
    _add(
        checks,
        f"{check_name} 顶层字段",
        not missing,
        "name、frame_id、position、orientation 齐全" if not missing else f"缺少: {_join(missing)}",
    )
    if missing:
        return checks

    name_ok = goal["name"] == point["name"]
    _add(
        checks,
        f"{check_name} 点名",
        name_ok,
        f"goal.name={goal['name']!r}, point.name={point['name']!r}",
    )

    frame_ok = goal["frame_id"] == frame
    _add(
        checks,
        f"{check_name} 参考系",
        frame_ok,
        f"goal.frame_id={goal['frame_id']!r}, waypoints.frame={frame!r}",
    )

    position = goal.get("position")
    if not isinstance(position, dict):
        _add(checks, f"{check_name} position 格式", False, "position 不是映射")
    else:
        position_required = ["x", "y", "z"]
        position_missing = [key for key in position_required if key not in position]
        _add(
            checks,
            f"{check_name} position 字段",
            not position_missing,
            "x、y、z 齐全" if not position_missing else f"缺少: {_join(position_missing)}",
        )
        if not position_missing:
            pos_ok = (
                _is_finite_number(position["x"])
                and _is_finite_number(position["y"])
                and _is_finite_number(position["z"])
                and abs(float(position["x"]) - float(point["x"])) < 1e-9
                and abs(float(position["y"]) - float(point["y"])) < 1e-9
                and abs(float(position["z"])) < 1e-9
            )
            _add(
                checks,
                f"{check_name} 位置",
                pos_ok,
                f"goal=({position['x']}, {position['y']}, {position['z']}), "
                f"point=({point['x']}, {point['y']}, 0.0)",
            )

    orientation = goal.get("orientation")
    if not isinstance(orientation, dict):
        _add(checks, f"{check_name} orientation 格式", False, "orientation 不是映射")
    else:
        orientation_required = ["x", "y", "z", "w"]
        orientation_missing = [key for key in orientation_required if key not in orientation]
        _add(
            checks,
            f"{check_name} orientation 字段",
            not orientation_missing,
            "x、y、z、w 齐全" if not orientation_missing else f"缺少: {_join(orientation_missing)}",
        )
        if not orientation_missing:
            finite = all(_is_finite_number(orientation[key]) for key in orientation_required)
            norm = math.sqrt(sum(float(orientation[key]) ** 2 for key in orientation_required))
            yaw = quaternion_yaw_deg(orientation) if finite else float("nan")
            diff = wrap_angle_deg(yaw - float(point["yaw"])) if finite else float("nan")
            ok = finite and abs(norm - 1.0) < 1e-6 and abs(diff) <= yaw_tol_deg
            _add(
                checks,
                f"{check_name} 朝向",
                ok,
                f"|q|={norm:.9f}, yaw={yaw:.9f}°, diff={diff:+.9f}°"
                if finite
                else "四元数含非有限数值",
            )

    return checks


def validate_mappings(
    site,
    waypoints,
    expected_map_id=DEFAULT_MAP_ID,
    expected_names=None,
    yaw_tolerance_deg=DEFAULT_YAW_TOLERANCE_DEG,
):
    if expected_names is None:
        expected_names = ["P1", "P2", "P3"]

    checks, bounds, device = _site_checks(site, expected_map_id)

    required = ["frame", "points"]
    missing = [key for key in required if key not in waypoints]
    _add(
        checks,
        "waypoints.yaml 顶层必填字段",
        not missing,
        "frame、points 齐全" if not missing else f"缺少: {_join(missing)}",
    )

    frame = waypoints.get("frame")
    _add(
        checks,
        "参考系",
        frame == DEFAULT_FRAME,
        f"frame={frame!r}，应为 '{DEFAULT_FRAME}'",
    )

    points = waypoints.get("points")
    if not isinstance(points, list):
        points = None
        _add(checks, "points 列表", False, "points 缺失或不是列表")
    else:
        _add(
            checks,
            "points 列表",
            True,
            f"points 是列表，长度 = {len(points)}",
        )

    expected_count = len(expected_names)
    count_ok = isinstance(points, list) and len(points) == expected_count
    _add(
        checks,
        "点数",
        count_ok,
        f"points 长度 = {len(points) if isinstance(points, list) else 'N/A'}，期望 {expected_count}",
    )

    if not isinstance(points, list):
        return checks, site, waypoints

    point_ok = []
    for index, point in enumerate(points):
        if not isinstance(point, dict):
            point_ok.append(False)
            _add(checks, f"points[{index}] 格式", False, "不是映射")
            continue
        point_ok.append(True)
        _add(checks, f"points[{index}] 格式", True, "为映射")

        required = ["name", "x", "y", "yaw"]
        missing = [key for key in required if key not in point]
        _add(
            checks,
            f"points[{index}] 必填字段",
            not missing,
            "name、x、y、yaw 齐全" if not missing else f"缺少: {_join(missing)}",
        )

    names = []
    for point in points:
        names.append(point.get("name") if isinstance(point, dict) else None)

    nonempty = all(isinstance(name, str) and bool(name.strip()) for name in names)
    _add(
        checks,
        "点名非空",
        nonempty,
        f"names={names}",
    )

    unique = nonempty and len(set(names)) == len(names)
    _add(
        checks,
        "点名唯一",
        unique,
        f"names={names}" if unique else f"存在空名或重复: {names}",
    )

    order_ok = names == expected_names
    _add(
        checks,
        "点位顺序",
        order_ok,
        f"实际={names}，期望={expected_names}",
    )

    for index, point in enumerate(points):
        if not isinstance(point, dict):
            continue
        bad = []
        values = []
        for key in ["x", "y", "yaw"]:
            if key not in point:
                bad.append(f"{key} 缺失")
            elif _is_finite_number(point[key]):
                values.append(f"{key}={point[key]}")
            else:
                bad.append(f"{key}={point[key]!r}")
        _add(
            checks,
            f"points[{index}] 有限数值",
            not bad,
            _join(values) if not bad else "；".join(bad),
        )

    if bounds is not None:
        for index, point in enumerate(points):
            if not isinstance(point, dict):
                continue
            if not all(key in point and _is_finite_number(point[key]) for key in ["x", "y"]):
                _add(checks, f"points[{index}] 在闭区间内", False, "x/y 缺失或非有限数值")
                continue
            x_ok = bounds["xmin"] <= point["x"] <= bounds["xmax"]
            y_ok = bounds["ymin"] <= point["y"] <= bounds["ymax"]
            _add(
                checks,
                f"points[{index}] 在闭区间内",
                x_ok and y_ok,
                f"x={point['x']} ∈ [{bounds['xmin']}, {bounds['xmax']}], "
                f"y={point['y']} ∈ [{bounds['ymin']}, {bounds['ymax']}]",
            )

    if device is not None and all(key in device and _is_finite_number(device[key]) for key in ["x", "y"]):
        for index, point in enumerate(points):
            if not isinstance(point, dict):
                continue
            if not all(key in point and _is_finite_number(point[key]) for key in ["x", "y", "yaw"]):
                _add(checks, f"points[{index}] 朝向", False, "x/y/yaw 缺失或非有限数值")
                continue
            conflict = float(point["x"]) == float(device["x"]) and float(point["y"]) == float(device["y"])
            _add(
                checks,
                f"points[{index}] 与设备不同点",
                not conflict,
                "点位与设备坐标不同，方向有定义" if not conflict else "点位与设备重合，方向无定义",
            )
            if not conflict:
                expected_yaw = device_direction_deg(point, device)
                diff = wrap_angle_deg(float(point["yaw"]) - expected_yaw)
                _add(
                    checks,
                    f"points[{index}] 朝向与设备方向一致",
                    abs(diff) <= yaw_tolerance_deg,
                    f"yaw={float(point['yaw']):.12f}°，atan2={expected_yaw:.12f}°，"
                    f"diff={diff:+.12f}°",
                )

    # 点位两两坐标不同
    if all(isinstance(point, dict) and _is_finite_number(point.get("x")) and _is_finite_number(point.get("y")) for point in points):
        coords = [(float(point["x"]), float(point["y"])) for point in points]
        distinct = len(set(coords)) == len(coords)
        _add(
            checks,
            "点位坐标两两不同",
            distinct,
            f"coords={coords}" if distinct else f"存在重复坐标: {coords}",
        )

    return checks, site, waypoints


def validate_files(
    site_path,
    waypoints_path,
    expected_map_id=DEFAULT_MAP_ID,
    expected_names=None,
    yaw_tolerance_deg=DEFAULT_YAW_TOLERANCE_DEG,
    check_goals=False,
    goal_dir=None,
):
    checks = []
    site, site_error = load_mapping(site_path)
    _add(
        checks,
        "site.yaml 可读且为映射",
        site_error is None,
        "yaml.safe_load 成功，顶层为映射" if site_error is None else site_error,
    )
    waypoints, waypoints_error = load_mapping(waypoints_path)
    _add(
        checks,
        "waypoints.yaml 可读且为映射",
        waypoints_error is None,
        "yaml.safe_load 成功，顶层为映射" if waypoints_error is None else waypoints_error,
    )

    if site is None or waypoints is None:
        return checks, site, waypoints

    mapping_checks, _, _ = validate_mappings(
        site,
        waypoints,
        expected_map_id=expected_map_id,
        expected_names=expected_names,
        yaw_tolerance_deg=yaw_tolerance_deg,
    )
    checks.extend(mapping_checks)

    if check_goals:
        points = waypoints.get("points") if isinstance(waypoints.get("points"), list) else []
        goal_dir = Path(goal_dir) if goal_dir else Path(site_path).parent
        for index, point in enumerate(points):
            if not isinstance(point, dict):
                continue
            # 点位本身缺字段/非数值时，前面的配置校验已经报错；
            # 这里跳过目标文件检查，避免用坏点位再去读 JSON 时崩溃。
            if not all(key in point for key in ["name", "x", "y", "yaw"]):
                continue
            if not all(_is_finite_number(point[key]) for key in ["x", "y", "yaw"]):
                continue
            if index == 0:
                goal_path = goal_dir / "goal_preview.json"
            else:
                goal_path = goal_dir / f"goal_preview_{point.get('name', index)}.json"
            checks.extend(
                _goal_checks(
                    point,
                    site,
                    waypoints.get("frame"),
                    goal_path,
                    f"goal[{point.get('name', index)}]",
                    yaw_tolerance_deg,
                )
            )

    return checks, site, waypoints


def format_checks(checks, title=None):
    lines = []
    if title:
        lines.append(title)
    for index, check in enumerate(checks, start=1):
        status = "通过" if check.passed else "失败"
        lines.append(f"{index:>2}. [{status}] {check.item}: {check.detail}")
    passed = sum(1 for check in checks if check.passed)
    lines.append(f"结果: {'通过' if passed == len(checks) else '未通过'} ({passed}/{len(checks)})")
    return "\n".join(lines)


def parse_names(value):
    return [item.strip() for item in value.split(",") if item.strip()]


def main():
    parser = argparse.ArgumentParser(description="校验 Week5 三点配置")
    parser.add_argument("--dir", default=str(DEFAULT_POINT_DIR), help="site.yaml/waypoints.yaml 所在目录")
    parser.add_argument("--site", default=None, help="site.yaml 路径")
    parser.add_argument("--waypoints", default=None, help="waypoints.yaml 路径")
    parser.add_argument("--map-id", default=DEFAULT_MAP_ID, help="期望的地图标识")
    parser.add_argument("--expected-names", default=DEFAULT_EXPECTED_NAMES, help="期望的点名顺序，逗号分隔")
    parser.add_argument("--yaw-tolerance-deg", type=float, default=DEFAULT_YAW_TOLERANCE_DEG, help="yaw 与设备方向允许的误差（度）")
    parser.add_argument("--check-goals", action="store_true", help="同时检查 goal_preview*.json")
    args = parser.parse_args()

    base = Path(args.dir)
    site_path = Path(args.site) if args.site else base / "site.yaml"
    waypoints_path = Path(args.waypoints) if args.waypoints else base / "waypoints.yaml"
    expected_names = parse_names(args.expected_names)

    checks, _, _ = validate_files(
        site_path,
        waypoints_path,
        expected_map_id=args.map_id,
        expected_names=expected_names,
        yaw_tolerance_deg=args.yaw_tolerance_deg,
        check_goals=args.check_goals,
        goal_dir=base,
    )
    print(f"site.yaml: {site_path}")
    print(f"waypoints.yaml: {waypoints_path}")
    print(f"期望顺序: {expected_names}")
    print(f"检查 goal_preview: {'是' if args.check_goals else '否'}")
    print("-" * 100)
    print(format_checks(checks))
    failed = [check for check in checks if not check.passed]
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
