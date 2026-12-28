# VLM 视觉搜索导航无人机

ROS 2 + PX4 SITL + AirSim + VLM 的视觉搜索导航原型。

当前重点不是“让 VLM 直接控制飞控”，而是：

```text
自然语言 / 目标 prompt
→ VLM grounding
→ TaskSpec
→ 确定性搜索/接近
→ 净空/监督层
→ PX4
```

> **当前状态（2026-12-28）**
> 本次测试（ros2_px4_ws/src、scripts/test_flight_supervisor.py 和 scripts/test_sar_audit.py）默认环境 **518 passed / 2 skipped**，
> 仅系统 Python 依赖 **519 passed / 1 skipped**。
> [多人搜索与人形干扰验证](docs/VERIFICATION_20261228_MULTI.md)完成四次 SITL 飞行。三人场景从记录 2 人到记录 3 人，两次空区无误报。另用本地检测框验证了静态假人分批出现时的轨迹关联。
> [人员记录时限与时间戳验证](docs/VERIFICATION_20261228_LATENCY.md)修复了目标年龄误报为零的问题。主动接近默认 2 秒。仅开启 `static_mannequin` 的被动记录使用 2.5 秒，已完成 17 轮日志回放和本机 ROS 回环。
> [下缘人体候选复飞与新布局盲测](docs/VERIFICATION_20261228_EDGE.md)中，A1 复飞恢复检出。四次独立 SITL 盲测中两次有模型均检出，两次空区均无误报。实验开关 `ALLOW_BOTTOM_PEOPLE=true` 默认关闭。
> [换布局盲测与心跳中断验证](docs/VERIFICATION_20261226_BLIND.md)中，两个有目标场景确认 1 个，两个空区均无误报。独立 SITL 悬停试验中，末次心跳后 14.201 秒接地、16.471 秒上锁。
> [遮挡与空区对照](docs/VERIFICATION_20261226_OCCLUSION.md)中，原航线两次确认 1 次，增加首航点朝区域中心观察 3 秒后，两次均确认模型。仅限同一布局的 SITL 小样本。
> 12 月 13 日的 [ROS 多目标记录与区域搜索仿真](docs/VERIFICATION_20261213_SAR_ROS.md)完成四组静态回放、混合场景飞行和锥桶回归。区内记录 1 个模型，搜索期间新增 0 个。
> [UE4 人体模型静态评估](docs/VERIFICATION_20261213_SAR_MANNEQUIN.md) 完成空区、区内、区外和混合四组测试，修正了彩色图与深度图的投影。
> [SAR 回放评估](docs/VERIFICATION_20261213_SAR_EVALUATION.md) 复核 12 轮，地面覆盖均为 100%，
> 搜索阶段 12 次确认的目标估计位置均在区外。最新模型飞行结果见上方遮挡对照。
> 检测链路已 ROS 化：`perception/victim_detector(detector=dino)` 只订阅
> `/airsim_camera/*` 与 PX4 状态，**不再直连 AirSim**；新增 bbox 合理性门、
> `/perception/best` 仅发本帧更新目标、`/perception/health`、起飞前 EKF 量级门。
> 真实飞行：orange / cone 初始不可见搜索→发现→acquire→land 各 **3/3**（旧检测链路证据）
> 2026-12-05 新检测链路稳定性：**cone 3/3 + orange 3/3 = 6/6**；
> 最终链路 = 原子 image/depth + RELIABLE QoS + 相机同 stamp 位姿 +
> Qwen 语义复核 + 颜色掩码深度 + 静态跳变拒绝 + track TTL 4；
> 全部无 lost/abort/碰撞，acquire 段 best 连续。
> 故障注入（acquire 中停检测器）**8 s** 报 `acquire_target_lost`；
> 重捕获扫描失败后 `search_failed_return(reacquire_timeout)`。
> 同场景/同点位 6/6，不外推为全场景稳定。
> 2026-12-06 真实“丢失→重捕获→继续接近”：**2/2 成功**；
> acquire 中停检测器 12 s → lost → 扫描中重启 → 第二次 acquire_done，
> 无 abort。修复了丢失后旧目标身份未清空、扫描只扫一次、远距假目标被接受的问题。
> 多目标/提示词选择：同一 detector 跑 `orange ball` + `cone`，360° 扫描中
> 两目标都确认；`best` 按 `BEST_LABEL` 只发选定 label，两轮 2/2。
> 短程 A* offboard：2.55 m 目标正常 **1/1**（`astar_done` 0.28 m）；
> 碰撞注入 **1/1**（task abort + 桥闭锁 + land），桥默认仍关闭。
> A* 中距离扩展：现有场景 **5 m 1/1 + 8 m 1/1**（距目标 0.33/0.26 m）。
> SAR 搜索基线：现有场景 **cone 3/3 + orange 3/3**，搜索 6/6 航点、
> 下视覆盖 64/64（100%）、真实代理目标 finding + revisit，无 abort/碰撞。
> SAR 区域扩展：**6×6 m 3/3（144/144）+ 8×8 m 3/3（256/256）**，覆盖 100%。
> 未完成：飞行中人员检测、真实移动物体、多目标搜索、>10 m/动态障碍 A*、真机
> 场景未改动，A* 桥默认关闭。
> 2026-12-13：中期检查材料已生成到本地 `midterm_review_2026/`
> （文本 + 填写版 docx + PDF）；含姓名/学号，**未提交 git**，勿直接推公开仓库。

详细交接：[HANDOFF.md](HANDOFF.md)
VLM 搜索导航专项：[docs/VLM_NAV.md](docs/VLM_NAV.md)
证据矩阵：[docs/RESULTS.md](docs/RESULTS.md)
文档索引：[docs/INDEX.md](docs/INDEX.md)

---

## 1. 当前已验证能力

### 1.1 真实搜索导航

| 目标 | 场景 | 成功 | 到点误差 |
|---|---|---|---|
| orange | 初始不可见 → 搜索发现 | 3/3 | 0.38–0.41 m |
| cone | 初始不可见 → 搜索发现 | 3/3 | 0.27–0.43 m |

流程：

```text
takeoff
→ search
→ DINO 检测
→ target_confirmed
→ search_acquire_start
→ search_acquire_done
→ hover
→ land
```

该批次无显著碰撞。

### 1.2 静态目标容错

```text
acquire_require_fresh_target=false
```

目标确认一次后，可检测器短暂中断仍按最后确认位置完成接近。

实测：

- orange 静态接近误差约 1.89 m，无碰撞；
- cone 静态 standoff=6 m，停在距真实 cone 约 4.13 m，无碰撞；
- 修复了 acquire 刷新时 standoff 自收缩导致 cone 碰撞的 bug。

### 1.3 目标丢失/返航

```text
目标超时
→ acquire_target_lost
→ 丢弃旧目标
→ hold / yaw / ±90° 扫描
→ 连续丢失达到阈值
→ search_failed_return
→ 返航 → hover → land
```

已验证：

- 目标永久丢失 → 失败返航；
- 注入目标短暂消失后重现 → 重捕获成功；
- 2026-12-05：acquire 中停检测器 → **8 s** 后 `acquire_target_lost`，
  旧目标不再伪装 fresh；重捕获扫描失败 →
  `search_failed_return(reacquire_timeout)` → 返航/落地（75.6 s，无 abort/碰撞）；
- 新检测链路下的 fresh acquire：**cone 3/3、orange 3/3**（同场景/同点位）；
- 真实“丢失→重捕获→继续接近”：**2/2**（停检测器 12 s，扫描中重启，
  第二次 acquire_done；无 abort）。
- 多目标/提示词选择：**2/2**（`orange ball` + `cone` 双 prompt，360° 扫描
  两目标都确认；`best` 每轮只发选定 label，Qwen 按 label 复核）。

### 1.4 跳变门

```text
单帧跳变 > target_max_jump_m（默认4m）→ 拒绝
同一新位置连续3帧且≥1.5s → 接受
```

用于过滤远距 DINO 跳变，同时允许真实移动。

### 1.5 安全链

- 净空门：前向/侧向，未知侧向 fail-closed；
- 反盲侧移：侧向未知/不足时禁止 detour；
- Ground 轻接触不报显著碰撞；
- A* 桥双授权：`enabled` + `allow_flight`；
- A* 桥默认关闭；
- 失败返航独立宽限，避免被 `max_duration` 截断。

---

## 2. 系统架构

```text
                    ┌─────────────────────┐
                    │ 自然语言 / 目标 prompt │
                    └──────────┬──────────┘
                               │
                    ┌──────────▼──────────┐
                    │ VLM grounding        │
                    │ DINO / Qwen          │
                    │ bbox + depth + pose  │
                    └──────────┬──────────┘
                               │ TaskSpec
                    ┌──────────▼──────────┐
                    │ Mission FSM          │
                    │ search/acquire/return│
                    └──────────┬──────────┘
                               │
              ┌────────────────┼────────────────┐
              │                │                │
       ┌──────▼──────┐  ┌──────▼──────┐  ┌──────▼──────┐
       │ 净空门       │  │ A* / follower│  │ 监督层       │
       └──────┬──────┘  └──────┬──────┘  └──────┬──────┘
              └────────────────┼────────────────┘
                               │
                    ┌──────────▼──────────┐
                    │ PX4 Offboard / SITL │
                    └─────────────────────┘
```

边界：

- VLM 只做语义 grounding；
- 不使用 AirSim 物体坐标；
- 区域搜索/接近由确定性代码负责；
- VLM 不直接发高频飞控指令；
- 安全门不能为了“能动”而绕过。

---

## 3. 环境

```text
Windows 11 + UE4.27 + AirSim 1.8.1
WSL2 Ubuntu 22.04
ROS 2 Humble
PX4 1.18
Micro XRCE-DDS Agent
```

地址：

```text
AirSim RPC: 172.21.192.1:45000
DINO:       127.0.0.1:18082
Qwen chat:  127.0.0.1:18081/v1/chat/completions
```

Qwen 的 `/health` 有时为空，但 POST 可能正常；不要只用 health 判定服务不可用。

---

## 4. 快速开始

### 4.1 环境

```bash
cd /home/sol/px4_sar_uav
source scripts/env.sh
```

### 4.2 构建

```bash
cd ros2_px4_ws
colcon build --symlink-install \
  --packages-select mission planner sensor_bridge bringup
```

### 4.3 启动完整链路

```bash
cd /home/sol/px4_sar_uav
source scripts/env.sh

bash scripts/run_agent.sh
bash scripts/run_px4_sitl.sh
bash scripts/bringup_legacy.sh
python3 scripts/flight_supervisor.py \
  --ros-args -p timeout_s:=10.0 -p arm_grace_s:=8.0
```

### 4.4 跑测试

```bash
cd /home/sol/px4_sar_uav
source scripts/env.sh
python3 -m pytest -q ros2_px4_ws/src
```

### 4.5 稳定性回归（可选）

```bash
# 每个目标 3 次；自动复位 AirSim/PX4、重启栈/检测器、保存报告与 health
scripts/run_stability.sh cone 3
scripts/run_stability.sh orange 3
python3 scripts/analyze_stability.py logs/stability/<target>_<stamp>
```

### 4.6 停止

先停 task/detector，再停 supervisor、ROS 栈、PX4、Agent，最后恢复 AirSim 原点。

检查残留：

```bash
pgrep -af 'px4_sitl_default/bin/p[x]4|MicroXRCEAgent|ros2 launch.*sim_stack|airsim_camera|local_map'
```

---

## 5. 常用操作

### 5.1 单帧目标

```bash
python3 scripts/visual_target.py \
  --target-prompt "orange ball" \
  --backend dino \
  --standoff-m 3 \
  --geofence-m 50 \
  --out /tmp/target.json
```

中文目标：

```bash
python3 scripts/visual_target.py \
  --target-prompt "橙色球" \
  --translate-target \
  --backend dino
```

### 5.2 DINO + Qwen 一致性

```bash
python3 scripts/visual_target_verify.py \
  --target-prompt "orange ball" \
  --primary dino --verify qwen \
  --samples 2 \
  --standoff-m 3 \
  --geofence-m 50
```

### 5.3 连续检测器（2026-12-04 起推荐）

ROS 原生路径，只订阅相机/深度/PX4，不直连 AirSim：

```bash
# 参数：prompt [min_score] [box_threshold]
scripts/run_dino_detector.sh "orange ball"
scripts/run_dino_detector.sh "cone" 0.4 0.4

# 多目标：两个 prompt 都检测，best 只发选定 label
TARGET_PROMPTS="orange ball,cone" BEST_LABEL="orange ball" \
  scripts/run_dino_detector.sh "orange ball"

# 观测
ros2 topic echo /perception/health --full-length
ros2 topic echo /perception/detections --full-length
ros2 topic echo /perception/tracks --full-length
ros2 topic echo /perception/best --full-length
```

或由 bringup 启动：

```bash
bash scripts/bringup_legacy.sh with_detector:=true \
  detector_backend:=dino detector_target_prompt:="orange ball"
```

输出语义：

- `/perception/detections`：每帧原始检测 + 被几何门拒绝的原因；
- `/perception/best`：**只发本帧刚更新的 confirmed track**，header.stamp 为图像时刻；
- `/perception/health`：帧龄、最近检测龄、拒绝计数、DINO 延迟。

旧脚本 `scripts/qwen_target_pub.py` 仍保留给 Qwen/dynamic 路径；它自己直连 AirSim，
不再作为 DINO 搜索的主路径。cone 的 DINO 阈值可显式传 `0.4`。

### 5.4 执行 TaskSpec

```bash
FLY_TASK_CONFIRM=1 python3 scripts/fly_task.py \
  --task-json logs/tasks/your_task.json \
  --execute
```

### 5.5 A* 规划 / 短程 offboard

只规划（默认桥关闭）：

```bash
ros2 launch planner astar.launch.py \
  goal_task_file:=/tmp/target.json
```

短程 offboard（**显式授权 + 任务级 enable**，仅 SITL）：

```bash
# 1) 栈必须带 velocity_arbiter（A* 输出到 astar 源）
scripts/bringup.sh with_arbiter:=true with_down_camera:=false camera_rate_hz:=2.5

# 2) 启动 A* 链；默认 follower/bridge 仍关闭，这里显式打开
ros2 launch planner astar.launch.py \
  follower_enabled:=true bridge_enabled:=true allow_flight:=true \
  max_speed_mps:=0.3 max_active_s:=30

# 3) 任务里用 astar step（距起飞点 <=10 m）
FLY_TASK_CONFIRM=1 python3 scripts/fly_task.py \
  --task-json examples/tasks/astar_short.json --execute

# 中距离：5 m / 8 m（现有场景，不改 UE）
FLY_TASK_CONFIRM=1 python3 scripts/fly_task.py \
  --task-json examples/tasks/astar_mid_5m.json --execute
FLY_TASK_CONFIRM=1 python3 scripts/fly_task.py \
  --task-json examples/tasks/astar_long_8m.json --execute
```

安全门：`enabled + allow_flight + /mission/astar_enable + 心跳 +
armed/offboard + candidate fresh + speed + max_active`。
碰撞注入（仅测试）：`scripts/inject_collision.py`。

A* 桥默认关闭；不要默认接 offboard。

### 5.6 SAR 代理目标基线（现有场景）

```bash
# 栈必须带下视相机 + coverage + offboard
scripts/bringup.sh with_arbiter:=true with_down_camera:=true camera_rate_hz:=2.5
python3 scripts/flight_supervisor.py --ros-args -p timeout_s:=10.0 -p arm_grace_s:=8.0 &

# 3 轮 cone / 3 轮 orange；runner 自动重启检测器并保存报告/findings/heatmap
scripts/run_sar_baseline.sh cone 3
scripts/run_sar_baseline.sh orange 3
scripts/run_sar_baseline.sh area6 3
scripts/run_sar_baseline.sh area8 3
```

目标高度门由 runner 设置：cone 3.0 m、orange 5.5 m；
报告明确“代理目标，非人员检测”。

---

## 6. 搜索 TaskSpec 示例

```json
{
  "version": 1,
  "altitude_m": 3.0,
  "max_speed_mps": 0.4,
  "max_duration_s": 180.0,
  "geofence_radius_m": 50.0,
  "coordinate_frame": "relative",
  "steps": [
    {"type": "takeoff", "params": {"altitude_m": 3.0}},
    {
      "type": "search",
      "params": {
        "shape": "rectangle",
        "center_east_m": 8.0,
        "center_north_m": 8.0,
        "width_m": 4.0,
        "height_m": 4.0,
        "spacing_m": 2.0,
        "angle_deg": 45.0,
        "dwell_s": 2.0,
        "acquire_target": true,
        "acquire_standoff_m": 4.0,
        "acquire_require_fresh_target": false,
        "allow_forward_only_unknown": true,
        "on_failure": "return_home",
        "reacquire_fail_return": true,
        "target": {"kind": "any", "label": "orange"}
      }
    },
    {"type": "hover", "params": {"seconds": 3.0}},
    {"type": "land", "params": {}}
  ]
}
```

**注意：**

`acquire_standoff_m` 和 `acquire_require_fresh_target` 必须放在 **search step**。
放到 hover step 不会生效。

---

## 7. 安全原则

1. 不读取 AirSim 物体坐标做目标定位；
2. 不 spawn/destroy 物体，不改场景布置来制造成功；
3. 默认不接 offboard；
4. A* 桥默认关闭；要求 `enabled + allow_flight + mission enable +
   心跳新鲜`，碰撞闭锁；
5. 侧向未知时禁止盲侧移；
6. 目标跳变先拒绝，多帧确认后才接受；
7. 失败返航优先于继续飞旧目标；
8. 真实碰撞必须记录，不能只报告成功；
9. Ground 轻接触与真实墙体碰撞要区分；
10. 没有飞过的能力不能写成已验证。

---

## 8. 目录

```text
scripts/                      运行/测试/目标入口
ros2_px4_ws/src/mission/      任务状态机、搜索、acquire、报告
ros2_px4_ws/src/planner/      A*、follower、净空、桥
ros2_px4_ws/src/mapping/      local_map、体素、净空
ros2_px4_ws/src/sensor_bridge/相机、碰撞监视
ros2_px4_ws/src/perception/   检测/几何
ros2_px4_ws/src/px4_interface/PX4 状态/坐标转换
docs/                         证据、方案、索引
HANDOFF.md                    给后续 Agent 的详细交接
```

---

## 9. 当前限制（重要）

```text
真实 VLM 目标丢失后重捕获：新链路 cone 3/3、orange 3/3；
                          真实丢失→重捕获→继续接近 2/2（同场景/同点位）
真实移动物体：未测试
多目标：双 prompt + best label 已 2/2；同帧双目标/连续双目标 acquire 未做
A* offboard：短程 2.55 m 正常 1/1 + 碰撞注入 1/1；
             中距离 5 m / 8 m 各 1/1；长距离/动态障碍未做
local_map 高度/净空：仍有不可靠性
SAR 闭环：现有场景代理目标基线 cone 3/3 + orange 3/3；
          区域扩展 6×6 / 8×8 cone 各 3/3；
          已完成静态人体模型检测，飞行中人员检测/移动目标/多目标/多房间未做
```

不要引用以下旧结论：

- 旧场景绿/红立方体；
- 旧场景 SAR 2/3 / search 8/8；
- 单次成功冒充稳定；
- 注入目标冒充真实 VLM 目标。

---

## 10. 后续方向

### P0：真实重捕获/持续跟踪（已完成）

- 接近时持续朝目标转向；
- 丢失后回到最后可见位置；
- 多帧一致后再恢复 acquire；
- 不再靠调 standoff/扫描角度/bbox 阈值。

### P1：统一静态/动态策略

- 静态：固定 standoff + 安全距离；
- 动态：必须 fresh；
- 明确默认值和任务级切换。

### P2：A* 执行链（短程 + 中距离已完成）

- 碰撞监视接入 abort：已完成；
- 净空门/follower/桥/仲裁器联调：2.55 m、5 m、8 m 已实际 offboard；
- 显式授权短程 SITL：`allow_flight` + mission enable + heartbeat 门；
- 桥保持默认关闭；
- 剩余：>10 m/多房间、动态障碍、真机。

### P3：搜索/SAR（代理目标基线 + 区域扩展已完成）

- 4×4 m：cone 3/3 + orange 3/3，覆盖 64/64；
- 6×6 m：cone 3/3，覆盖 144/144；
- 8×8 m：cone 3/3，覆盖 256/256；
- 剩余：飞行中人员检测、移动目标、多目标搜索、多房间/复杂遮挡。

### P4：多目标/动态/人员

- 多目标提示词选择已完成（2/2）；剩余同帧双目标/连续双目标 acquire；
- 真实移动目标；
- 静态人体模型已验证，下一步做 ROS 连续帧测试。

---

## 11. 文档

- [HANDOFF.md](HANDOFF.md) — Agent 交接
- [docs/VLM_NAV.md](docs/VLM_NAV.md) — VLM 搜索导航
- [docs/RESULTS.md](docs/RESULTS.md) — 证据/能力矩阵
- [docs/INDEX.md](docs/INDEX.md) — 文档索引
- [docs/PLAN_P0_PERCEPTION.md](docs/PLAN_P0_PERCEPTION.md) — P0 检测链路计划
- [docs/PLAN_P0_REACQUIRE.md](docs/PLAN_P0_REACQUIRE.md) — 真实重捕获计划
- [docs/PLAN_P0_MULTITARGET.md](docs/PLAN_P0_MULTITARGET.md) — 多目标/提示词选择计划
- [docs/PLAN_P0_ASTAR_OFFBOARD.md](docs/PLAN_P0_ASTAR_OFFBOARD.md) — 短程 A* offboard 计划
- [docs/PLAN_P2_ASTAR_RANGE.md](docs/PLAN_P2_ASTAR_RANGE.md) — A* 5 m/8 m 扩展计划
- [docs/PLAN_P3_SAR_BASELINE.md](docs/PLAN_P3_SAR_BASELINE.md) — SAR 代理目标基线计划
- [docs/PLAN_P3_SAR_AREA.md](docs/PLAN_P3_SAR_AREA.md) — SAR 6×6 / 8×8 区域扩展计划
- [docs/VERIFICATION_20261205.md](docs/VERIFICATION_20261205.md) — 实飞/稳定性证据
- [docs/VERIFICATION_20261206_REACQUIRE.md](docs/VERIFICATION_20261206_REACQUIRE.md) — 重捕获证据
- [docs/VERIFICATION_20261206_MULTITARGET.md](docs/VERIFICATION_20261206_MULTITARGET.md) — 多目标证据
- [docs/VERIFICATION_20261206_ASTAR.md](docs/VERIFICATION_20261206_ASTAR.md) — 短程 A* offboard 证据
- [docs/VERIFICATION_20261206_ASTAR_RANGE.md](docs/VERIFICATION_20261206_ASTAR_RANGE.md) — A* 5 m/8 m 证据
- [docs/VERIFICATION_20261206_SAR.md](docs/VERIFICATION_20261206_SAR.md) — SAR 代理目标基线证据
- [docs/VERIFICATION_20261206_SAR_AREA.md](docs/VERIFICATION_20261206_SAR_AREA.md) — SAR 6×6 / 8×8 证据
- [docs/OPEN_QUESTIONS.md](docs/OPEN_QUESTIONS.md) — 未决项
- [CHANGELOG.md](CHANGELOG.md) — 变更历史

历史规划仍保留在 `docs/HISTORY_README_*`、`CHANGELOG.md` 和 git 历史中；README 以当前状态为准。
