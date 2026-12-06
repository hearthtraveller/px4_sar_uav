# 2026-12-06 A* 中距离扩展验证（5 m / 8 m）

> 结论：**5 m 1/1 + 8 m 1/1 通过**。现有场景、现有墙体/方块，
> 未改 UE、未移动物体；只把 `local_map` extent 调到 12 m，
> A* 规划并在 PX4 velocity offboard 下完成 5 m 和 8 m 路径。
> 两轮均 `astar_done`、无 abort、无显著碰撞。
> 说明：所选西北方向在 2 m 高度带内无障碍，因此本轮验证的是
> **距离/路径跟随/安全门**，不是强绕障压力测试。

## 1. 参数与场景

- 场景：现有 AirSim 场景，`OrangeBall` / `Cone_5` 等不改；
- 不 spawn/destroy，不移动物体，不使用 AirSim 物体坐标；
- `local_map` extent：8.0 → **12.0 m**；
- A* `max_radius_m=12`；
- 速度 ≤0.3 m/s；桥 `max_active_s=60`；
- 目标方向西北（朝 cone 一侧），相对起飞点：
  - 5 m：`(-3.5, +3.5)`，距离 4.95 m；
  - 8 m：`(-5.7, +5.7)`，距离 8.06 m。

## 2. 空中预检

起飞到 2 m 后悬停，在真实高度带用 `scripts/astar_preview.py` 预检：

| 目标 | path_found | path_length_m | height_filtered_obstacles |
|---|---|---|---|
| 5 m | true | 4.95 | 0 |
| 8 m | true | 8.13 | 0 |

证据：`astar_preview_5m.json`、`astar_preview_8m.json`。

> 预检同时修掉一个旧 bug：`astar_preview.py` 在 `main()` 内重复
> `import json`，非 `--goal-task` 路径会 `UnboundLocalError`。

## 3. 5 m 实飞

报告：`report_20261206-115851-135.jsonl`

| 事件 | 时间 |
|---|---|
| takeoff_complete | 8.83 s |
| astar_goal `(-3.75, 3.38, 2.03)`，distance 4.95 m | 8.83 s |
| astar_done，distance 0.33 m，elapsed 17.0 s | 25.83 s |
| hover → land → done | 34.03 s |

- 桥：`allowed=True reason=ok speed=0.30 mission=True collision=False
  heartbeat_age_s=0.04..0.49`；
- PX4：velocity offboard；
- AirSim 实际位移约 4.6–4.9 m；`has_collided=False`；
- 无 abort / failed_return。

## 4. 8 m 实飞

报告：`report_20261206-115932-395.jsonl`

| 事件 | 时间 |
|---|---|
| takeoff_complete | 9.53 s |
| astar_goal `(-9.17, 8.83, 2.05)`，distance 8.06 m | 9.53 s |
| astar_done，distance 0.26 m，elapsed 26.1 s | 35.63 s |
| hover → land → done | 43.94 s |

- 本轮从 5 m 落点起飞，相对目标 8.06 m；实际位移约 7.8 m；
- 桥：`allowed=True reason=ok speed=0.30 mission=True collision=False
  heartbeat_age_s=0.05..0.50`；
- PX4：velocity offboard；无 abort/碰撞；
- AirSim 最终 `has_collided=False`，复位前位置约 `(8.66, -8.94)`。

## 5. 验证项

1. 5 m：`astar_done`，距目标 0.33 m，位移 ≥4 m；
2. 8 m：`astar_done`，距目标 0.26 m，位移 ≥7 m；
3. 桥 `allowed` + heartbeat 新鲜，PX4 velocity offboard；
4. 全仓测试通过（见下）；
5. 场景未改动，未使用物体坐标。

## 6. 边界

- 5/8 m 各 **1 次**，样本仍小；
- 所选路径高度带内无障碍，未验证强绕障；
- 长距离（>10 m）、多房间、动态障碍未做；
- 真机未做；
- 桥默认仍关闭，测试显式 `allow_flight=true`。

## 7. 证据

目录：`logs/stability/astar_range_20261206/`

- `report_20261206-115851-135.jsonl`（5 m）
- `report_20261206-115932-395.jsonl`（8 m）
- `astar_preview_5m.json`、`astar_preview_8m.json`
- `range5_*.log`、`range8_*.log`、`range_astar_launch.log`
- 任务文件：`task_20261206-115851-135.json`、`task_20261206-115932-395.json`
