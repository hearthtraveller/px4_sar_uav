# 2026-12-06 短程 A* offboard 执行链验证

> 结论：**正常 1/1 + 碰撞注入 1/1 通过**。
> 正常轮：takeoff → A* 2.55 m → `astar_done`（0.28 m）→ hover/land，
> 桥 `allowed=True`，PX4 实际进入 velocity offboard，无 abort/碰撞。
> 碰撞轮：A* 运动中注入 `/sensor/collision=true` → task `abort(reason=collision)`
> + 桥闭锁 → land；无真实碰撞。
> 场景未改动，未使用 AirSim 物体坐标；A* 桥默认仍关闭。

## 1. 代码变更

- `mission/task_spec.py`
  - 新增 `astar` step（短程，距起飞点 0.5–10 m；`timeout_s` 5–60 s）。
- `mission/executor_core.py`
  - `step_timeout_s` 支持 `astar`。
- `mission/task_executor.py`
  - `astar` step：发布 `/astar_planner/goal` 与 `/mission/astar_enable=true`，
    本节点不再发布 target/velocity；
  - 距 goal ≤ 0.6 m 持续 1 s → `astar_done`；
  - 离开 step / abort / land → `astar_enable=false`；
  - 订阅 `/sensor/collision`，显著碰撞 → `abort(reason=collision)`；
  - 运行时 geofence 复核。
- `planner/astar_follower.py`
  - 加 mission enable 门；false 不发候选；
  - **先对准航向再平移**（避免转向时侧向未知把整条速度清零）；
  - 净空门只清零不安全分量，不再因一个侧向分量未知而停掉前向；
  - 高度保持目标在任务 enable 后锁定第一帧 Path 的 z；
  - 前向净空未知时阻塞前向（默认）。
- `planner/astar_velocity_bridge.py`
  - 门：`enabled + allow_flight + mission_enable + 心跳新鲜 + armed/offboard
    + not failsafe + candidate fresh + speed + max_active`；
  - 订阅 `/sensor/collision`，碰撞闭锁；下一次 mission enable 上升沿才解除；
  - `max_duration` 后不重置计时，避免重新放行；
  - 心跳门：`/flight_heartbeat` 超过 2 s → `heartbeat_stale`，任务进程崩溃即停桥。
- `px4_interface/velocity_arbiter.py`
  - 新增 `astar` 源（`/velocity_arbiter/astar_cmd`），优先级
    `astar,avoid,vlm`；无 astar 发布时不改变旧行为。
- `planner/launch/astar.launch.py`
  - planner goal 改为 `/astar_planner/goal`（与 local_planner 解耦）；
  - follower/bridge 默认仍关闭；新增 mission enable / collision / heartbeat 参数。
- `scripts/stop_stack.sh`
  - 补杀 `airsim_collision`、`coverage_monitor`、`astar_*`，避免旧节点残留。
- `scripts/inject_collision.py`
  - 测试专用碰撞脉冲注入器（不改场景、不控制飞控）。
- 单测：**384 passed / 2 skipped**。

## 2. 安全边界

```text
bridge 默认 enabled=false / allow_flight=false
mission enable 默认 false，只在 astar step 内 true
astar goal ≤ 10 m；速度 ≤ 0.3 m/s
max_active_s 本轮 30 s；step timeout 30 s
心跳 > 2 s → 停桥；显著碰撞 → task abort + 桥闭锁
```

## 3. 失败轮次与修复

首轮 `report_20261206-113242-429`：

- 目标选在东向 2.5 m；2 m 高度 A* 看到障碍后 `no_path`；
- follower 在转向时把速度分解到侧向，`left/right unknown` 后**整条速度清零**，
  原地等到 30 s step timeout。

修复：

- 目标改到起飞朝向的开放方向（西北 2.55 m）；
- follower 先对准航向再平移；
- 净空门只清零不安全分量；
- 高度目标锁定第一帧 Path，避免 A* 重规划把高度目标跟着当前高度走。

## 4. 正常轮

报告：`logs/tasks/report_20261206-114230-850.jsonl`
（证据：`logs/stability/astar_20261206/final_normal_report.jsonl`）

| 事件 | 时间 |
|---|---|
| takeoff_complete | 7.14 s |
| astar_goal `(-1.83, 1.73, 2.01)`，distance 2.55 m | 7.14 s |
| astar_done，distance 0.28 m，elapsed 9.9 s | 17.04 s |
| hover → land → done | 25.44 s |

- 桥状态：`allowed=True reason=ok speed=0.30 mission=True collision=False
  heartbeat_age_s=0.20..0.45`；
- offboard_bridge：`mode=velocity`，PX4 实际速度模式接管；
- AirSim 实际位移约 2.2–2.5 m；`has_collided=False`；
- 无 abort / failed_return。

## 5. 碰撞注入轮

报告：`logs/tasks/report_20261206-114304-900.jsonl`
（证据：`logs/stability/astar_20261206/final_collision_report.jsonl`）

| 事件 | 时间 |
|---|---|
| astar_goal，distance 2.55 m | 7.06 s |
| `collision_abort` + `abort(reason=collision)` | 11.70 s |
| done（已上锁） | 17.96 s |

- 注入器 `scripts/inject_collision.py` 在起飞前启动，15 s 后发 4 s true；
- 桥日志与 task abort 同一时刻：
  `[ERROR] ... 收到显著碰撞：A* 速度桥闭锁`（1796528597.097）；
- task 进入 LAND，桥随后 `mission_disabled`，不再发布允许的速度；
- offboard_bridge 最终 `landed=True mode=position`；
- AirSim `has_collided=False`（这是注入，不是真实碰撞）；
- 无真实碰撞/坠机。

## 6. 桥闭锁地面验证

碰撞闭锁本身用单独地面测试验证（未起飞）：

```text
注入 collision=true → /astar_velocity_bridge/status = collision_abort
mission enable false → true（同一 publisher 保序）→ collision=False
mission enable=false → mission_disabled
```

证据：`logs/stability/astar_20261206/final_bridge_latch_test2.log`。

## 7. 边界

- 仅短程（2.55 m）、静态环境、SITL；未做长距离/复杂障碍 A*；
- 未做动态障碍/移动目标；
- 碰撞为故障注入，不是真实撞墙；
- 桥的碰撞闭锁与 heartbeat 门已实现，但长时飞行的 DDS/调度延迟仍需单独评估；
- 真机未做；
- 场景未改动，未使用 AirSim 物体坐标。

## 8. 证据文件

目录：`logs/stability/astar_20261206/`

- `final_normal_report.jsonl` / `.md`、`final_normal_mission.log`
- `final_collision_report.jsonl` / `.md`、`final_collide_mission.log`
- `failed_timeout_report.jsonl`（首轮失败）
- `final_normal_astar_velocity_bridge_status.log`
- `final_collide_astar_velocity_bridge_status.log`
- `final_astar_launch.log`（碰撞闭锁日志）
- `final_bridge_latch_test2.log`
