#!/usr/bin/env python3
"""任务 1：为三点配置生成 goal_preview 文件（P1 保留原 goal_preview.json）。"""

import argparse
import json
from pathlib import Path
import sys

from validate_points import (
    DEFAULT_EXPECTED_NAMES,
    DEFAULT_POINT_DIR,
    format_checks,
    parse_names,
    validate_files,
)
from week5_common import DEFAULT_MAP_ID, yaw_quaternion


def _goal_for_point(point, frame):
    orientation = yaw_quaternion(float(point["yaw"]))
    return {
        "name": point["name"],
        "frame_id": frame,
        "position": {
            "x": float(point["x"]),
            "y": float(point["y"]),
            "z": 0.0,
        },
        "orientation": {
            "x": orientation["x"],
            "y": orientation["y"],
            "z": orientation["z"],
            "w": orientation["w"],
        },
    }


def main():
    parser = argparse.ArgumentParser(description="生成三点目标位姿预览")
    parser.add_argument("--dir", default=str(DEFAULT_POINT_DIR), help="site.yaml/waypoints.yaml 所在目录")
    parser.add_argument("--site", default=None, help="site.yaml 路径")
    parser.add_argument("--waypoints", default=None, help="waypoints.yaml 路径")
    parser.add_argument("--map-id", default=DEFAULT_MAP_ID, help="期望的地图标识")
    parser.add_argument("--expected-names", default=DEFAULT_EXPECTED_NAMES, help="期望的点名顺序")
    parser.add_argument("--overwrite", action="store_true", help="覆盖已存在的目标文件")
    args = parser.parse_args()

    base = Path(args.dir)
    site_path = Path(args.site) if args.site else base / "site.yaml"
    waypoints_path = Path(args.waypoints) if args.waypoints else base / "waypoints.yaml"
    expected_names = parse_names(args.expected_names)

    checks, _, waypoints = validate_files(
        site_path,
        waypoints_path,
        expected_map_id=args.map_id,
        expected_names=expected_names,
    )
    failed = [check for check in checks if not check.passed]
    if failed:
        print("配置校验未通过，拒绝导出目标：")
        print(format_checks(checks))
        sys.exit(1)

    points = waypoints["points"]
    frame = waypoints["frame"]
    print("配置校验通过，开始生成目标位姿。")
    for index, point in enumerate(points):
        if index == 0:
            path = base / "goal_preview.json"
        else:
            path = base / f"goal_preview_{point['name']}.json"
        if path.exists() and not args.overwrite:
            print(f"保留已有文件: {path}")
            continue
        goal = _goal_for_point(point, frame)
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(goal, handle, ensure_ascii=False, indent=2)
            handle.write("\n")
        print(f"已写出: {path}  name={goal['name']}  frame_id={goal['frame_id']}")
        print(
            "  position=({}, {}, {})  orientation=({}, {}, {}, {})".format(
                goal["position"]["x"],
                goal["position"]["y"],
                goal["position"]["z"],
                goal["orientation"]["x"],
                goal["orientation"]["y"],
                goal["orientation"]["z"],
                goal["orientation"]["w"],
            )
        )


if __name__ == "__main__":
    main()
