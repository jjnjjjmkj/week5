# Week5 运行说明

## 依赖

Ubuntu 20.04、ROS 1 Noetic、Python 3、PyYAML、Matplotlib、rosbag。Week5 离线处理，不发导航目标、不控制底盘、不导出照片。

```bash
source /opt/ros/noetic/setup.bash
python3 -c "import yaml, matplotlib, rosbag; print('ok')"
```

## 原始录包

`week5_stop.bag` 不放进仓库，放在本地 `/home/zxj/week5/week5_stop.bag`（或与 `Week5/` 同级）。默认读取路径在 `task2_field.py` 的 `BAG_PATH`，也可以用 `--bag` 指定。

- 时长 80.0 s。
- 任务 1/2 使用 0–80.5 s；任务 3 使用 40.2–44.6 s 作为母本。
- 原始录包保留在组内共享位置。

## 运行顺序

```bash
cd /home/zxj/week5/code
python3 validate_points.py --check-goals
python3 task1_synthetic.py
python3 task2_field.py
python3 task3_scenarios.py
python3 make_figures.py
```

`task2_field.py`、`task3_scenarios.py` 需要先 `source /opt/ros/noetic/setup.bash`；`task3_scenarios.py` 依赖 `task2_field.py` 生成的 `logs/field_pose.csv`。

## 文件

- `validate_points.py`：三点唯一、坐标、朝向、顺序校验。
- `export_point_goals.py`：生成 P1/P2/P3 的 `goal_preview*.json`。
- `task1_association.py`：运行/目标关联、成功标志、计时起点、触发锁。
- `task1_synthetic.py`：A/B/C 与关联/定位异常。
- `task2_field.py`：读取 bag；任务 1 门槛；任务 2 连续停稳。
- `task3_scenarios.py`：以现场目标为母本的任务 3 测试副本。
- `make_figures.py`：报告图。
- `logs/`：CSV 日志与图片数据。
- `retest/loc_max_age_4s/`、`retest/loc_max_age_2s/`：单变量复测前后结果。

## 现场成功事件

`week5_stop.bag` 没有 action 结果，40.2 s 的 `status=3` 是离线标注：

- 依据：目标停稳段约 40.1–60.0 s；当前 map 位姿误差约 0.075 m；`/amcl_pose` 最后一条在 36.694 s，距 40.2 s 为 3.506 s。
- 来源：`offline_annotation`，不是车辆导航反馈。
- 任务 1 定位有效期取 4.0 s；改 2.0 s 的复测见 `retest/`。

## 当前限制

- `p3_map` 的 bounds/device 未提供，现场单点只核对 map_id、目标号、frame、坐标。
- 实采持续低速缓行只有约 1.3 s，缺少 >2 s 的实采缓行段；任务 3 用合成 3 s 缓行对照，实采段待补采。
- 本目录不导出照片，只读图像时间戳。
