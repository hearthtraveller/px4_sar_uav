# P2.1：A* 中距离扩展（5 m / 8 m，现有场景）

> 状态：已完成（2026-12-06，5 m 1/1 + 8 m 1/1）
> 前提：短程 2.55 m A* offboard 正常 1/1 + 碰撞注入 1/1 已完成；
> 场景不改动；桥默认关闭。

## 1. 目标

在不改 UE/AirSim 场景、不移动物体的前提下，把 A* offboard 从 2.55 m
扩展到 **5 m** 与 **8 m**，验证：

```text
局部地图 extent 放大 → A* 规划 5/8 m Path
→ follower 跟路径（先对准航向）
→ 桥 mission/心跳/碰撞门
→ PX4 velocity offboard
→ astar_done → hover → land
```

## 2. 场景与参数

- 仍使用现有墙、方块、`OrangeBall`/`Cone_5`；
- 不新增房间/障碍，不移动物体，不 spawn/destroy；
- 本轮只调 ROS 参数：
  - `map_extent_m=12.0`（默认 8.0）；
  - A* `max_radius_m=12.0`；
  - 目标方向选现有开放方向（西北，朝 cone 一侧）；
  - 5 m 目标约 `(-3.5, +3.5)`，8 m 目标约 `(-5.7, +5.7)`（相对起飞点）；
- 速度仍 ≤0.3 m/s；桥 `max_active_s=60`，step timeout 45/60 s；
- `allow_flight=true` 只在测试显式传入；mission enable/心跳/碰撞门不变。

## 3. 验证方案

1. 起飞到 2 m，悬停 20–25 s；用 `scripts/astar_preview.py` 在真实空中
   高度带预检 5 m / 8 m 两目标，记录 `path_found/path_length_m/obstacles`。
2. 若 8 m 无 Path，逐步调整目标方向/距离，不修改场景。
3. 启动 A* 链（follower/bridge 显式开启、`allow_flight=true`、
   `max_active_s=60`）。
4. 先跑 5 m 任务，再跑 8 m 任务；记录报告、桥状态、offboard 模式、
   实际位移、`astar_done`、碰撞。
5. 碰撞注入回归可选；本轮重点是距离扩展，碰撞链不重复注入，
   但桥的碰撞/心跳单测继续跑。

## 4. 验收（已完成）

1. 5 m：`astar_done` 17.0 s，距目标 **0.33 m**，实际位移约 4.6–4.9 m；
2. 8 m：`astar_done` 26.1 s，距目标 **0.26 m**，实际位移约 7.8 m；
3. 桥 `allowed=True` + heartbeat 0.04–0.50 s；PX4 velocity offboard；
4. 全仓测试通过；
5. 场景未改动，未使用物体坐标。

空中预检：5 m path 4.95 m、8 m path 8.13 m；高度带内 obstacles=0，
因此本轮验证距离/路径跟随/安全门，不是强绕障。
证据：[VERIFICATION_20261206_ASTAR_RANGE.md](VERIFICATION_20261206_ASTAR_RANGE.md)、
`logs/stability/astar_range_20261206/`。

## 5. 失败处理

- 无 Path/绕不过去：记录失败，调整到现有开放方向或缩短距离；
- 桥 heartbeat/mission 门拒绝：检查任务心跳与 `/mission/astar_enable`；
- 超时/碰撞：task abort + land，保留报告，不宣称通过。

## 6. 非目标

- 多房间/动态障碍（需要场景扩展，另行讨论）；
- 真机；
- SAR 基线（下一阶段）。
