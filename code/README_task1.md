# Week5 任务 1：三点配置与目标关联

## 1. 文件

- `week5_common.py`：YAML、角度、四元数、`hypot` 工具。
- `validate_points.py`：三点配置校验。
- `export_point_goals.py`：生成 P1/P2/P3 的 `goal_preview*.json`。
- `task1_association.py`：当前运行/目标关联、成功标志、计时起点、触发锁。
- `task1_synthetic.py`：A/B/C 与异常场景合成回放。
- `site_three/site_a/site.yaml`、`waypoints.yaml`：从 Week4 `site_a` 复制，原 Week4 未改。
- `site_three/site_a/waypoints.attempt.yaml.bak`：修改前错误的 waypoints 备份。

## 2. 运行

```bash
cd week5/code
python3 validate_points.py
python3 validate_points.py --check-goals
python3 export_point_goals.py
python3 task1_synthetic.py
```

## 3. 三点默认配置

| 点名 | x | y | yaw |
|---|---:|---:|---:|
| P1 | 2.0 | 1.5 | 36.86989764584402° |
| P2 | 3.0 | 4.0 | 9.462322208025617° |
| P3 | 5.0 | 2.0 | 68.19859051364818° |

yaw 都由 `atan2(D_y - y, D_x - x)` 算得，设备 D=(6.0,4.5)。

## 4. 名字与编号

- `run_id`：一轮运行，例如 `W5R-SYN-MAIN`。
- `goal_id`：一次派发的目标号，例如 `A`、`B`、`C`；不可复用。
- `goal_seq`：全局递增的目标序号。
- `point_name`：物理点名 `P1`/`P2`/`P3`。
- `map_id`：`site_a`；现场单点是 `p3_map`，不能混。

## 5. 切换点位清空

`GoalTracker.dispatch_target()` 在每次派发时执行：

```python
success_flag = False
timer_start_ns = None
trigger_latched = False
confirm_ns = None
last_speed_ns = None
last_loc_ns = None
latest_loc = None
```

同时要求 `goal_id` 未使用过、`goal_seq` 递增；旧的 `status=3` 因 run/goal 不匹配被拒绝。

## 6. A/B/C 与异常场景

`task1_synthetic.py` 主场景：

- A→P1：`status=3`，定位正常，连续 2.0 秒，确认 A。
- 切 B：清空 A 的状态；再收到 A 的迟到 `status=3`，拒绝为 `OTHER_GOAL`。
- B→P2：`status=3`，只累计 1.9 秒，不确认；超速记录处清零。
- C→P3：`status=3`，连续 2.0 秒，确认一次；确认后额外 `status=3` 和速度消息被 `ALREADY_CONFIRMED` 拒绝。
- `LATE_FIRST_RESULT`：A 首次 `status=3` 一直没来，切 B 后才来，拒绝 `OTHER_GOAL`，B 仍能自己确认。
- `OLD_RUN`：旧运行已确认，新运行中旧结果拒绝 `OLD_RUN`，新目标可确认。
- `ASSOCIATION`：其他目标、status=4、缺定位、过期、未来、乱序、旧定位。
- `POSITION_BOUNDARY`：目标 (0,0)，定位 (0.35,0) 恰好通过， (0.350001,0) 拒绝。

## 7. 日志

- `logs/task1_events.csv`：原始合成事件；`source=synthetic`。
- `logs/task1_decisions.csv`：逐条判定。
  - `goal_id` 是当前派发目标；action 事件自己的目标在 `events.csv` 的 `goal_id` 及 decisions 的 `note` 中。
  - `decision`：`ACCEPT`/`IGNORE`/`RESET`/`CONFIRMED`/`ACCUMULATING`。
  - `reason`：`OLD_RUN`、`OTHER_GOAL`、`STATUS_NOT_3`、`NO_LOC`、`LOC_STALE`、`LOC_FUTURE`、`LOC_OUT_OF_ORDER`、`LOC_OLD_RUN`、`POSITION_ERR`、`SPEED_OVER`、`ALREADY_CONFIRMED` 等。

## 8. 位置边界

判定使用：

```python
error_m = math.hypot(loc_x - target_x, loc_y - target_y)
if error_m > 0.35: reset
```

`0.35` 的构造用例用 `(0.35, 0.0)`；`(0.21, 0.28)` 在 double 下是 `0.35000000000000003`，不要拿它当“恰好 0.35”。

## 9. 当前范围

任务 1 的配置校验、关联状态机和合成事件回放在本文件对应；现场读取与任务 2 在 `task2_field.py`，任务 3 测试副本在 `task3_scenarios.py`。总说明见 `README.md`。现场成功事件时刻和定位有效期按本稿采用 40.2s / 4.0s，单变量复测见 `retest/`。
