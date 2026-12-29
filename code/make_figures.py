#!/usr/bin/env python3
"""Week5 报告图：三点图、A/B/C 时间线、速度时段、停稳放大、轨迹、时间戳偏移。"""

import csv
import math
from pathlib import Path
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Patch, Rectangle

from week5_common import CODE_DIR, NS_PER_SEC, WEEK5_ROOT, load_yaml, yaw_quaternion


IMGS_DIR = WEEK5_ROOT / "imgs"
LOG_DIR = CODE_DIR / "logs"
TASK3_DIR = LOG_DIR / "task3"


matplotlib.rcParams["font.sans-serif"] = [
    "Noto Sans CJK JP",
    "Noto Sans CJK SC",
    "DejaVu Sans",
]
matplotlib.rcParams["axes.unicode_minus"] = False


def read_csv(path):
    with open(path, "r", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def maybe_float(value):
    if value in ("", None):
        return None
    return float(value)


def add_arrow(ax, start, end, color, lw=1.8, ls="-", scale=12):
    patch = FancyArrowPatch(
        start,
        end,
        arrowstyle="-|>",
        mutation_scale=scale,
        linewidth=lw,
        linestyle=ls,
        color=color,
        shrinkA=0,
        shrinkB=0,
        zorder=4,
    )
    ax.add_patch(patch)


def site_three_figure():
    site = load_yaml(CODE_DIR / "site_three" / "site_a" / "site.yaml")
    waypoints = load_yaml(CODE_DIR / "site_three" / "site_a" / "waypoints.yaml")
    bounds = site["bounds"]
    device = site["device"]
    fig, ax = plt.subplots(figsize=(8.6, 5.8), dpi=160)
    ax.add_patch(
        Rectangle(
            (bounds["xmin"], bounds["ymin"]),
            bounds["xmax"] - bounds["xmin"],
            bounds["ymax"] - bounds["ymin"],
            facecolor="#e8f1fb",
            edgecolor="#1f5fa8",
            linewidth=1.8,
            zorder=1,
        )
    )
    ax.scatter([0], [0], marker="+", s=80, color="#555555", label="原点 O(0,0)")
    ax.scatter([device["x"]], [device["y"]], marker="s", s=90, color="#c44e00", zorder=6)
    ax.annotate(
        f"设备 D ({device['x']:.1f}, {device['y']:.1f})",
        xy=(device["x"], device["y"]),
        xytext=(device["x"] - 0.1, device["y"] + 0.35),
        ha="center",
        va="bottom",
        color="#c44e00",
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#c44e00", lw=0.7),
        zorder=7,
    )
    colors = ["#0b6b3a", "#7b2cbf", "#1b7f3a"]
    for index, point in enumerate(waypoints["points"]):
        color = colors[index % len(colors)]
        x, y, yaw = float(point["x"]), float(point["y"]), math.radians(float(point["yaw"]))
        ax.scatter([x], [y], s=90, facecolor="white", edgecolor=color, linewidth=2.0, zorder=8)
        ax.annotate(
            f"{point['name']} ({x:.1f}, {y:.1f})\nyaw={float(point['yaw']):.2f}°",
            xy=(x, y),
            xytext=(x + 0.05, y - 0.55),
            ha="center",
            va="top",
            color=color,
            bbox=dict(boxstyle="round,pad=0.22", fc="white", ec=color, lw=0.7),
            zorder=9,
        )
        add_arrow(ax, (x, y), (x + 0.75 * math.cos(yaw), y + 0.75 * math.sin(yaw)), color, lw=2.2, scale=13)
        add_arrow(ax, (x, y), (device["x"], device["y"]), color, lw=1.0, ls=(0, (4, 3)), scale=9)
    ax.set_xlim(bounds["xmin"] - 0.3, bounds["xmax"] + 0.3)
    ax.set_ylim(bounds["ymin"] - 0.3, bounds["ymax"] + 0.35)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x / m")
    ax.set_ylabel("y / m")
    ax.set_title("Week5 三点配置：site_a 俯视图（P1/P2/P3 与设备 D）")
    ax.grid(True, linestyle=":", linewidth=0.6, color="#b8b8b8", alpha=0.6)
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "01_site_three.png", dpi=160)
    plt.close(fig)


def terminal_image(text, title, path, fontsize=8.5):
    lines = text.splitlines()
    fig = plt.figure(figsize=(15.5, 9.0), dpi=150)
    fig.patch.set_facecolor("#1e1e1e")
    ax = fig.add_axes([0.015, 0.02, 0.97, 0.92])
    ax.set_facecolor("#1e1e1e")
    ax.axis("off")
    ax.text(
        0.0,
        1.0,
        f"$ {title}",
        transform=ax.transAxes,
        va="top",
        ha="left",
        color="#d0ffd0",
        family="Noto Sans CJK JP",
        fontsize=fontsize + 1,
    )
    ax.text(
        0.0,
        0.955,
        "\n".join(lines),
        transform=ax.transAxes,
        va="top",
        ha="left",
        color="#f0f0f0",
        family="Noto Sans CJK JP",
        fontsize=fontsize,
        linespacing=1.35,
    )
    fig.savefig(path, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)


def validate_terminal():
    result = subprocess.run(
        [sys.executable, "validate_points.py", "--check-goals"],
        cwd=str(CODE_DIR),
        capture_output=True,
        text=True,
    )
    lines = result.stdout.splitlines()
    selected = lines[:4] + ["..."] + lines[-10:]
    terminal_image("\n".join(selected), "python3 validate_points.py --check-goals", IMGS_DIR / "02_validate_terminal.png")


def abc_timeline():
    rows = read_csv(LOG_DIR / "task1_decisions.csv")
    rows = [row for row in rows if row["case_id"] == "MAIN_A_B_C"]
    goals = ["A", "B", "C"]
    fig, ax = plt.subplots(figsize=(12.5, 5.6), dpi=160)
    y_positions = {"A": 2, "B": 1, "C": 0}
    for goal in goals:
        goal_rows = [row for row in rows if row["goal_id"] == goal]
        dispatch = next((row for row in goal_rows if row["event_kind"] == "dispatch"), None)
        success = next((row for row in goal_rows if row["event_kind"] == "action" and row["reason"] == "SUCCESS"), None)
        confirm = next((row for row in goal_rows if row["decision"] == "CONFIRMED"), None)
        timer = next((row for row in goal_rows if row["timer_start_ns"]), None)
        speed_over = next((row for row in goal_rows if row["reason"] == "SPEED_OVER"), None)
        y = y_positions[goal]
        if dispatch:
            ax.axvline(float(dispatch["event_ns"]) / NS_PER_SEC, color="#888888", ls=":", lw=1.0)
            ax.text(
                float(dispatch["event_ns"]) / NS_PER_SEC,
                y + 0.32,
                f"派发 {goal}",
                ha="center",
                va="bottom",
                fontsize=9,
                color="#333333",
            )
        if success:
            ax.scatter(
                [float(success["event_ns"]) / NS_PER_SEC],
                [y],
                marker="v",
                s=80,
                color="#1f5fa8",
                zorder=6,
            )
        if timer:
            start = float(timer["timer_start_ns"]) / NS_PER_SEC
            if confirm:
                end = float(confirm["confirm_ns"]) / NS_PER_SEC
                color = "#1b7f3a"
                ax.text((start + end) / 2, y + 0.10, "确认", ha="center", va="bottom", fontsize=9, color=color)
            elif speed_over:
                end = float(speed_over["event_ns"]) / NS_PER_SEC
                color = "#c1121f"
                ax.text((start + end) / 2, y + 0.10, "1.9s 后超速", ha="center", va="bottom", fontsize=9, color=color)
            else:
                end = start
                color = "#888888"
            ax.hlines(y, start, end, color=color, lw=8, alpha=0.65)
    ax.set_yticks([0, 1, 2])
    ax.set_yticklabels(["C→P3", "B→P2", "A→P1"])
    ax.set_xlim(0.6, 10.0)
    ax.set_ylim(-0.5, 2.8)
    ax.set_xlabel("合成时间 / s")
    ax.set_title("A/B/C 合成事件：成功、计时、1.9 秒中断与确认")
    ax.grid(True, axis="x", linestyle=":", alpha=0.5)
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "03_abc_timeline.png", dpi=160)
    plt.close(fig)


def speed_segments():
    rows = read_csv(LOG_DIR / "field_pose.csv")
    rows = [row for row in rows if row["v"]]
    times = [float(row["bag_rel_s"]) for row in rows]
    v = [float(row["v"]) for row in rows]
    w = [float(row["w"]) for row in rows]
    fig, ax = plt.subplots(figsize=(14.5, 6.0), dpi=160)
    ax.plot(times, v, color="#1f5fa8", lw=1.0, label="v = hypot(vx, vy)")
    ax.axhline(0.02, color="#1f5fa8", ls="--", lw=1.0, label="v_max = 0.02 m/s")
    ax2 = ax.twinx()
    ax2.plot(times, w, color="#c44e00", lw=1.0, alpha=0.8, label="|wz|")
    ax2.axhline(0.02, color="#c44e00", ls="--", lw=1.0, label="|wz|_max = 0.02 rad/s")
    segments = [
        (0.0, 7.1, "#e8f1fb", "静止"),
        (7.1, 37.7, "#f7f7f7", "移动 1"),
        (37.7, 38.9, "#fff2cc", "原地转向"),
        (38.9, 40.2, "#fde2e4", "低速缓行"),
        (40.2, 59.8, "#d9f2d9", "目标停稳"),
        (59.8, 70.4, "#f7f7f7", "重新起步"),
        (70.4, 80.5, "#e8f1fb", "再停稳"),
    ]
    segment_handles = []
    for start, end, color, label in segments:
        ax.axvspan(start, end, color=color, alpha=0.55)
        segment_handles.append(Patch(facecolor=color, alpha=0.55, label=label))
    ax.axvline(40.2, color="#1b7f3a", ls="-.", lw=1.2)
    ax.axvline(42.20926251, color="#7b2cbf", ls="-.", lw=1.2)
    ax.text(
        41.2,
        0.265,
        "success 40.2s  →  confirm 42.209s",
        ha="center",
        va="top",
        fontsize=8,
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#777777", lw=0.6),
    )
    ax.set_xlim(0, 80.5)
    ax.set_ylim(-0.01, 0.28)
    ax.set_xlabel("bag 相对时间 / s")
    ax.set_ylabel("线速度 / (m/s)")
    ax2.set_ylabel("|wz| / (rad/s)")
    ax.set_title("week5_stop.bag：速度时段与阈值")
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    speed_legend = ax.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=8)
    ax.add_artist(speed_legend)
    segment_legend = ax.legend(
        handles=segment_handles,
        loc="upper left",
        fontsize=7,
        ncol=2,
        title="时段",
        title_fontsize=7,
    )
    ax.add_artist(segment_legend)
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "04_speed_segments.png", dpi=160)
    plt.close(fig)


def stop_zoom():
    rows = read_csv(LOG_DIR / "field_pose.csv")
    rows = [row for row in rows if row["v"] and 39.0 <= float(row["bag_rel_s"]) <= 43.5]
    confirm = read_csv(LOG_DIR / "field_confirmations.csv")[0]
    gate = read_csv(LOG_DIR / "field_task1_gate.csv")[0]
    t0_ns = int(gate["success_ns"]) - int(round(float(gate["success_rel_s"]) * NS_PER_SEC))
    timer_start_s = (int(confirm["timer_start_ns"]) - t0_ns) / NS_PER_SEC
    times = [float(row["bag_rel_s"]) for row in rows]
    v = [float(row["v"]) for row in rows]
    w = [float(row["w"]) for row in rows]
    errors = [float(row["target_error_m"]) for row in rows]
    fig, ax = plt.subplots(figsize=(11.5, 5.6), dpi=160)
    ax.plot(times, v, color="#1f5fa8", lw=1.2, label="v")
    ax.plot(times, w, color="#c44e00", lw=1.2, label="|wz|")
    ax.axhline(0.02, color="#555555", ls="--", lw=1.0, label="阈值 0.02")
    ax.axvline(40.2, color="#1b7f3a", ls="-.", lw=1.2, label="success 40.2s")
    ax.axvline(timer_start_s, color="#1b7f3a", ls=":", lw=1.0, label=f"timer_start {timer_start_s:.4f}s")
    ax.axvline(42.20926251, color="#7b2cbf", ls="-.", lw=1.2, label="confirm 42.2093s")
    ax2 = ax.twinx()
    ax2.plot(times, errors, color="#7b2cbf", lw=1.0, alpha=0.6, label="target error")
    ax2.axhline(0.35, color="#7b2cbf", ls="--", lw=0.8, alpha=0.7)
    ax2.set_ylabel("目标平面误差 / m")
    ax2.set_ylim(0, 0.42)
    ax.set_xlim(39.0, 43.5)
    ax.set_ylim(-0.005, 0.12)
    ax.set_xlabel("bag 相对时间 / s")
    ax.set_ylabel("速度 / (m/s 或 rad/s)")
    ax.set_title("目标停稳段放大：40.2s 成功、计时起点与 42.209s 确认")
    lines1, labels1 = ax.get_legend_handles_labels()
    lines2, labels2 = ax2.get_legend_handles_labels()
    ax.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=7)
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "05_stop_zoom.png", dpi=160)
    plt.close(fig)


def trajectory():
    rows = read_csv(LOG_DIR / "field_pose.csv")
    rows = [row for row in rows if row["map_x"]]
    xs = [float(row["map_x"]) for row in rows]
    ys = [float(row["map_y"]) for row in rows]
    times = [float(row["bag_rel_s"]) for row in rows]
    fig, ax = plt.subplots(figsize=(7.6, 6.4), dpi=160)
    scatter = ax.scatter(xs, ys, c=times, s=2, cmap="viridis", alpha=0.6)
    ax.scatter([-9.0889], [9.9411], marker="o", s=60, color="#555555", label="起始")
    ax.scatter([-5.322054696], [12.450762265], marker="*", s=180, color="#c1121f", label="目标 week5_stop_01")
    ax.scatter([-5.3869], [12.4134], marker="x", s=80, color="#1b7f3a", label="目标停稳点")
    ax.scatter([-5.3819], [14.3170], marker="s", s=70, color="#c44e00", label="再停稳点")
    fig.colorbar(scatter, ax=ax, label="bag 相对时间 / s")
    ax.set_xlabel("map x / m")
    ax.set_ylabel("map y / m")
    ax.set_title("现场单点：map 轨迹、目标与两次停稳位置")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.legend(loc="lower left", fontsize=8)
    ax.set_aspect("equal", adjustable="box")
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "06_trajectory.png", dpi=160)
    plt.close(fig)


def time_offsets():
    amcl = read_csv(LOG_DIR / "field_amcl.csv")
    tfmo = read_csv(LOG_DIR / "field_tf_map_odom.csv")
    odom = read_csv(LOG_DIR / "field_odom.csv")
    images = read_csv(LOG_DIR / "field_images.csv")
    t0 = min(int(row["bag_ns"]) for row in amcl + odom + images)
    fig, axes = plt.subplots(2, 1, figsize=(12.5, 7.0), dpi=160, sharex=False)
    ax = axes[0]
    ax.scatter(
        [(int(row["bag_ns"]) - t0) / NS_PER_SEC for row in amcl],
        [(int(row["stamp_ns"]) - int(row["bag_ns"])) / NS_PER_SEC for row in amcl],
        s=20,
        label="/amcl_pose header-bag",
        color="#1f5fa8",
    )
    ax.scatter(
        [(int(row["bag_ns"]) - t0) / NS_PER_SEC for row in tfmo],
        [(int(row["stamp_ns"]) - int(row["bag_ns"])) / NS_PER_SEC for row in tfmo],
        s=2,
        label="TF map→odom header-bag",
        color="#c44e00",
        alpha=0.5,
    )
    ax.axhline(0, color="#333333", lw=0.8)
    ax.set_ylabel("stamp - bag / s")
    ax.set_title("采集戳与 bag 时间差：/amcl_pose 首条旧 12.275s；TF map→odom 快 0.9s")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.legend(fontsize=8)
    ax = axes[1]
    ax.scatter(
        [(int(row["bag_ns"]) - t0) / NS_PER_SEC for row in odom],
        [(int(row["stamp_ns"]) - int(row["bag_ns"])) / NS_PER_SEC for row in odom],
        s=1,
        label="/odom",
        color="#1b7f3a",
        alpha=0.5,
    )
    ax.scatter(
        [(int(row["bag_ns"]) - t0) / NS_PER_SEC for row in images],
        [(int(row["stamp_ns"]) - int(row["bag_ns"])) / NS_PER_SEC for row in images],
        s=2,
        label="HP60C image",
        color="#7b2cbf",
        alpha=0.5,
    )
    ax.axhline(0, color="#333333", lw=0.8)
    ax.set_xlabel("bag 相对时间 / s")
    ax.set_ylabel("stamp - bag / s")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "07_time_offsets.png", dpi=160)
    plt.close(fig)


def field_confirm_terminal():
    gate = read_csv(LOG_DIR / "field_task1_gate.csv")[0]
    confirm = read_csv(LOG_DIR / "field_confirmations.csv")[0]
    text = "\n".join(
        [
            f"success_rel_s = {gate['success_rel_s']}  (offline_annotation, status=3)",
            f"loc_rel_s     = {gate['loc_rel_s']}  age={float(gate['loc_age_ns'])/NS_PER_SEC:.6f}s",
            f"amcl_error_m  = {float(gate['error_m']):.6f}  decision={gate['decision']} {gate['reason']}",
            f"timer_start_rel_s = {(int(confirm['timer_start_ns'])-int(gate['success_ns'])+int(round(float(gate['success_rel_s'])*NS_PER_SEC)))/NS_PER_SEC:.6f}",
            f"accumulated_ns = {confirm['accumulated_ns']}  = {int(confirm['accumulated_ns'])/NS_PER_SEC:.6f}s",
            f"confirm_rel_s  = {confirm['confirm_rel_s']}",
            f"confirm_ns     = {confirm['confirm_ns']}",
            f"pose_age_ns    = {confirm['pose_age_ns']}",
            f"confirm_error_m= {float(confirm['error_m']):.6f}",
            "source         = offline_annotation + bag_tf_odom + bag_odom",
        ]
    )
    terminal_image(text, "现场单点任务1门槛与任务2确认", IMGS_DIR / "09_field_confirm.png")


def task3_compare():
    summary = read_csv(TASK3_DIR / "task3_summary.csv")
    selected = [
        "T3_NORMAL",
        "T3_POSITION_OVER",
        "T3_SPEED_INTERRUPT",
        "T3_SAMPLING_GAP",
        "T3_TWO_LOW_SPEED",
        "T3_TWO_LOW_SPEED_CONTINUE",
        "T3_DUPLICATE_TIME",
        "T3_REVERSE_TIME",
        "T3_AFTER_CONFIRM",
        "T3_SUSTAINED_CREEP",
    ]
    rows = [row for row in summary if row["case"] in selected]
    fig, ax = plt.subplots(figsize=(12.5, 6.2), dpi=160)
    for index, row in enumerate(rows):
        y = len(rows) - index - 1
        confirm = maybe_float(row["confirm_rel_s"])
        break_rel = maybe_float(row["break_rel_s"])
        restart = maybe_float(row["restart_rel_s"])
        if break_rel is not None:
            ax.scatter([break_rel], [y], marker="x", s=70, color="#c1121f", zorder=5)
        if restart is not None:
            ax.axvline(restart, ymin=(y - 0.25) / len(rows), ymax=(y + 0.25) / len(rows), color="#c44e00", lw=1.5)
        if confirm is not None:
            ax.scatter([confirm], [y], marker="o", s=70, color="#1b7f3a", zorder=6)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([row["case"] for row in reversed(rows)])
    ax.set_xlim(39.8, 45.0)
    ax.set_xlabel("bag 相对时间 / s")
    ax.set_title("任务3 测试副本：中断（×）、重计（|）、确认（●）")
    ax.grid(True, axis="x", linestyle=":", alpha=0.5)
    fig.tight_layout()
    fig.savefig(IMGS_DIR / "08_task3_compare.png", dpi=160)
    plt.close(fig)


def main():
    IMGS_DIR.mkdir(parents=True, exist_ok=True)
    site_three_figure()
    validate_terminal()
    abc_timeline()
    speed_segments()
    stop_zoom()
    trajectory()
    time_offsets()
    field_confirm_terminal()
    task3_compare()
    print("已生成 Week5 图：")
    for path in sorted(IMGS_DIR.glob("0*.png")):
        print(path)


if __name__ == "__main__":
    main()
