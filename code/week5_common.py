#!/usr/bin/env python3
"""Week5 公共常量、YAML/几何/时间工具。"""

from pathlib import Path
import math

import yaml


WEEK5_ROOT = Path(__file__).resolve().parents[1]
CODE_DIR = WEEK5_ROOT / "code"
DEFAULT_MAP_ID = "site_a"
DEFAULT_FRAME = "map"
NS_PER_SEC = 1_000_000_000


def load_yaml(path):
    """用 yaml.safe_load 读取 YAML，并检查顶层是映射。"""
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path} 顶层必须是映射")
    return data


def wrap_angle_deg(angle):
    """把角度按整圈折算到 [-180, 180)。"""
    return (angle + 180.0) % 360.0 - 180.0


def yaw_quaternion(yaw_deg):
    """纯偏航四元数 (x, y, z, w)。"""
    theta = math.radians(yaw_deg)
    return {
        "x": 0.0,
        "y": 0.0,
        "z": math.sin(theta / 2.0),
        "w": math.cos(theta / 2.0),
    }


def quaternion_yaw_deg(orientation):
    """由纯偏航四元数读回角度：theta = 2 * atan2(z, w)。"""
    return math.degrees(2.0 * math.atan2(orientation["z"], orientation["w"]))


def device_direction_deg(point, device):
    """设备坐标减停车点坐标，返回方向角（度）。"""
    dx = float(device["x"]) - float(point["x"])
    dy = float(device["y"]) - float(point["y"])
    return math.degrees(math.atan2(dy, dx))


def point_inside_bounds(point, bounds):
    """闭区间判断。"""
    return (
        bounds["xmin"] <= point["x"] <= bounds["xmax"]
        and bounds["ymin"] <= point["y"] <= bounds["ymax"]
    )


def planar_error(x, y, target_x, target_y):
    """平面距离误差：hypot(dx, dy)。"""
    return math.hypot(float(x) - float(target_x), float(y) - float(target_y))


def fmt(value, digits=4):
    return f"{value:.{digits}f}"
