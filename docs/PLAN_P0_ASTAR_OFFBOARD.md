# P2：A* offboard 执行链（短程 SITL）

> 状态：已完成（2026-12-06，正常 1/1 + 碰撞注入 1/1）
> 前提：检测/重捕获/多目标已完成；A* 目前只到 Path → follower → bridge，
> bridge 从未实际接管 offboard；碰撞监视未接 abort。
> 场景不改动；桥保持默认关闭。

## 1. 目标

在现有场景中完成一条**显式授权、短程、可中止**的 A* offboard 执行链：

```text
TaskSpec: takeoff → astar → hover → land
task_executor 发布 astar goal + /mission/astar_enable=true
→ astar_planner 规划 Path
→ astar_follower Path → 速度候选（含净空门）
→ astar_velocity_bridge 三重门（enabled + allow_flight + mission_enable）
→ velocity_arbiter 的 astar 源
→ offboard_bridge → PX4
→ 碰撞/超时/任务 abort → 停桥 + land
```

## 2. 安全边界

- `astar_velocity_bridge` 默认 `enabled=false`、`allow_flight=false`；
- 新增任务级 `/mission/astar_enable`，默认 false，只在 `astar` step 内为 true；
- `astar` step 目标距起飞点 ≤ **10 m**（schema 强制），任务级 geofence 仍生效；
- 速度 ≤ 0.3 m/s，`max_active_s` 默认 10 s（本轮显式放大到 30 s 只用于 3 m 测试）；
- 单步超时有界；超时/围栏/状态门 → 停桥 + land；
- `/sensor/collision` 同时接入：
  - task_executor：显著碰撞 → `abort(reason=collision)` → land；
  - bridge：碰撞闭锁，立即停止发布，直到 mission enable 先降后升；
- 不使用场景物体坐标；不 spawn/destroy；不改场景；
- 飞行前必须显式 `allow_flight=true`，且只在短程 SITL 使用。

## 3. 设计

### 3.1 TaskSpec / task_executor

- 新 step `astar`，参数：
  - `east_m`、`north_m`（relative 时相对起飞点）；
  - `timeout_s`（可选，默认由距离/速度估算，最小 15 s、最大 60 s）。
- schema：
  - 距离 ≥ 0.5 m 且 ≤ 10 m；
  - 与围栏/坐标帧规则一致。
- `task_executor`：
  - 新增 `astar_goal_topic`（默认 `/astar_planner/goal`）；
  - 新增 `astar_enable_topic`（默认 `/mission/astar_enable`）；
  - 新增 `collision_topic`（默认 `/sensor/collision`）；
  - `astar` step 进入时发布 goal + enable=true，**不再发布自己的 target/velocity**；
  - 距 goal ≤ `astar_arrive_tol_m`（默认 0.6 m）持续 1 s → `astar_done`；
  - 离开 step / land / abort → enable=false；
  - 显著碰撞 → `abort(reason=collision)`；
  - 报告 `astar_goal`、`astar_done`、`astar_abort`。

### 3.2 follower / bridge / arbiter

- `astar_follower`：
  - 订阅 `/mission/astar_enable`，false 时不发候选；
  - 增加高度保持（用 Path 的 z）；
  - 前向净空未知时也阻塞前向分量（可配置，默认 true）。
- `astar_velocity_bridge`：
  - 订阅 mission enable、`/sensor/collision` 与 `/flight_heartbeat`；
  - `bridge_allowed` 增加 `mission_enable`、`collision`、`heartbeat` 条件；
  - 碰撞后闭锁，只有 mission enable 重新 false→true 才解除；
  - 心跳超过 2 s → 停桥（任务进程崩溃兜底）；
  - 未允许时清零 active 计时，避免 max_duration 误触发；
  - 输出话题由 launch 指到 `/velocity_arbiter/astar_cmd`。
- `velocity_arbiter`：
  - 新增 `astar` 源（默认 `/velocity_arbiter/astar_cmd`）；
  - 默认优先级改为 `astar,avoid,vlm`；没有 astar 指令时行为不变。
- `astar.launch.py`：
  - planner goal topic 改 `/astar_planner/goal`（与 local_planner 解耦）；
  - follower/bridge 默认仍关闭；本轮通过显式参数打开。

## 4. 验证方案

1. 单测：schema、astar 超时、bridge 三重门/碰撞、arbiter astar 源、净空门。
2. 正常短程 SITL：
   - 起飞 2 m；
   - `astar` 到约 (2.5, 0) 或 (2.0, 2.0)，速度 0.3 m/s；
   - 期望 Path 生成、桥 allowed、实际位移 ≥ 2 m、`astar_done`、land；
   - 无 abort/collision。
3. 碰撞故障注入：
   - A* 运动中发布 `/sensor/collision=true`；
   - 期望 bridge 立即停止、task `abort(reason=collision)`、land；
   - 不再有速度设定点。
4. 默认关闭回归：
   - 不传 `allow_flight` / 不发 mission enable 时桥不输出。

## 5. 验收（已完成）

1. 默认桥/任务 enable 关闭：单测 + 起飞前 `mission_disabled`；
2. 正常短程 A* offboard：**1/1**，`astar_done` 9.9 s、距目标 0.28 m，
   桥 `allowed` + heartbeat 新鲜，PX4 velocity offboard，无碰撞/abort；
3. 碰撞注入：**1/1**，task `abort(reason=collision)` 11.7 s，
   桥同一时刻闭锁并 land，无真实碰撞；
4. 桥闭锁地面测试：注入后 `collision_abort`，下一 mission 上升沿解除；
5. 全仓 **384 passed / 2 skipped**；
6. 场景未改动，未使用物体坐标。

失败轮次：东向 2.5 m 在 2 m 高度不可达 + follower 转向时整条速度清零，
30 s step timeout；修复为开放方向目标、先对准再平移、只清零不安全分量。
证据：[VERIFICATION_20261206_ASTAR.md](VERIFICATION_20261206_ASTAR.md)、
`logs/stability/astar_20261206/`。

## 6. 非目标

- 长距离/复杂障碍 A*；
- 动态障碍/移动目标；
- 真机；
- SAR 闭环；
- 自动从自然语言生成 `astar` step。
