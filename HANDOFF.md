# 项目交接文档（给后续 Agent）

> 交接日期：**2026-12-28**（当前）
> 项目：ROS 2 + PX4 + AirSim + VLM 的视觉搜索导航原型
> 当前测试（含 scripts/test_flight_supervisor.py 和 scripts/test_sar_audit.py）默认环境 **518 passed / 2 skipped**，PYTHONNOUSERSITE=1 **519 passed / 1 skipped**。
> [区域评估更新](docs/VERIFICATION_20261213_SAR_EVALUATION.md) 已接入任务报告和 scripts/evaluate_sar.py。
> 12 轮的搜索阶段确认位置均在区外。另见[四组静态人体模型对照](docs/VERIFICATION_20261213_SAR_MANNEQUIN.md)。
> [多人搜索与人形干扰验证](docs/VERIFICATION_20261228_MULTI.md)完成四次 SITL 飞行。三人场景从记录 2 人到记录 3 人，两次空区无误报。复测的三人都在搜索前建轨，搜索期间新增 0 人。
> [人员记录时限与时间戳验证](docs/VERIFICATION_20261228_LATENCY.md)修复了目标年龄误报为零的问题。主动接近默认 2 秒。仅开启 `static_mannequin` 的被动记录使用 2.5 秒，已完成 17 轮日志回放和本机 ROS 回环。
> [下缘人体候选复飞与新布局盲测](docs/VERIFICATION_20261228_EDGE.md)中，A1 复飞恢复检出。四次独立 SITL 盲测中两次有模型均检出，两次空区均无误报。实验开关 `ALLOW_BOTTOM_PEOPLE=true` 默认关闭。
> [换布局盲测与心跳中断验证](docs/VERIFICATION_20261226_BLIND.md)中，两个有目标场景确认 1 个，两个空区均无误报。独立 SITL 悬停试验中，末次心跳后 14.201 秒接地、16.471 秒上锁。
> [遮挡与空区对照](docs/VERIFICATION_20261226_OCCLUSION.md)中，原航线两次确认 1 次，增加首航点朝区域中心观察 3 秒后，两次均确认模型。仅限同一布局的 SITL 小样本。
> 12 月 13 日的 [ROS 多目标记录与区域搜索仿真](docs/VERIFICATION_20261213_SAR_ROS.md)完成四组静态回放、混合场景飞行和锥桶回归。区内记录 1 个模型，搜索期间新增 0 个。
> 用户已允许按需编辑 UE4 环境，改动前先备份。已备份并仅编辑副本。两次中断见遮挡报告，完整样本均有上锁记录。
> 已验证 AirSim 取帧和服务端推理。工作区状态以 git status 为准，`midterm_review_2026/` 为本地未提交中期材料。
> 本轮在 `dev` 本地提交，尚未推送。用 `git log -1 --oneline` 和 `git status -sb` 核对最新提交与工作区。
> 下次优先在新布局里验证相邻模型从遮挡后轮流出现。静态关联开关 STATIC_MANNEQUIN=true 仅做过离线回放和单测。其它方向包括 orange 6×6/8×8、
> 人员/移动目标、多房间 A*；重捕获 2/2、多目标 2/2、A* 2.55/5/8 m、
> SAR 4×4/6×6/8×8 已完成。

---

## 0. 先读这几件事

### 0.1 用户约束

- 2026-12-13 用户允许按需编辑 UE4，**改动前先备份**。建议使用地图副本，保留原始基线。
- 不要用 `simSpawnObject` / `simDestroyObject` / 运行时改物体位姿来“制造成功”；
- 目标定位只能使用相机/深度/位姿，**不能用 AirSim 物体坐标作弊**；
- 默认不接 offboard；桥默认关闭，必须有显式授权；
- 结果必须诚实：没有飞过的不能写成已验证。

### 0.2 2026-12-04 检测链路更新

DINO 检测主路径改为 ROS 原生节点（不再用 `qwen_target_pub.py` 直连 AirSim）：

```bash
scripts/run_dino_detector.sh "orange ball"
# 或
bash scripts/bringup_legacy.sh with_detector:=true \
  detector_backend:=dino detector_target_prompt:="orange ball"
```

- 订阅 `/airsim_camera/image|depth|camera_info` + PX4 状态；
- `/perception/best` 只发本帧更新的 confirmed track，header.stamp=图像时刻；
- `/perception/health` 看帧龄/最近检测龄/拒绝原因；
- 新增 bbox 面积比（默认 0.5）/长宽比/贴边门；
- 起飞前健康检查新增位置量级/EKF 误差门；
- 2026-12-05 实飞：cone fresh acquire 1/1（Qwen 复核通过）；orange 旧链路 1/1；
  故障注入（acquire 中停检测器）8 s 后 `acquire_target_lost`，旧目标不再伪装 fresh；
  重捕获扫描失败后 `search_failed_return(reacquire_timeout)`；无碰撞。
- **最终稳定性**：cone **3/3**、orange **3/3**（同场景/同点位，6/6），
  全部无 lost/abort/碰撞，acquire 段 best 连续。
- 关键修复：原子 image/depth（深度缺失跳帧）+ RELIABLE QoS +
  **相机同 stamp 位姿**（避免 Qwen 阻塞时用滞后航向，导致方位两簇跳变）+
  近距大 bbox 贴边放行 + 静态跳变拒绝 + 返航 step-timeout 修复。
- 运行器：`scripts/run_stability.sh <cone|orange> 3`；
  分析：`python3 scripts/analyze_stability.py logs/stability/<dir>`。
- **2026-12-06 真实重捕获**：acquire 中停检测器 12 s → lost count 1 →
  扫描中重启 → 第二次 target_confirmed（约 45 s）→ 第二次 acquire_done
  （约 137.8 s）；**2/2**，无 abort。
  修复：丢失时保存最后丢失点作为 10 m 重捕获门；扫描窗口内重复
  base/+90/-90；丢失时清空旧目标身份/跳变候选。
- 下一步：同帧/连续双目标 acquire、真实移动目标；A* offboard；SAR 基线。
- **2026-12-06 多目标 prompt**：同一 detector 跑 `orange ball` + `cone`，
  360° 扫描两目标都确认；`BEST_LABEL` 分别选 orange / cone，`best` 2/2
  只发选定 label；Qwen 按 label 复核。证据
  `docs/VERIFICATION_20261206_MULTITARGET.md`。
- **2026-12-06 A* offboard**：`astar` step + mission enable + 仲裁器
  astar 源；2.55 m 正常 1/1（`astar_done` 0.28 m），碰撞注入 1/1
  （task abort + 桥闭锁 + land）；5 m 1/1（0.33 m）、8 m 1/1（0.26 m）。
  桥默认仍关闭，心跳 2 s 门。证据 `docs/VERIFICATION_20261206_ASTAR.md`、
  `docs/VERIFICATION_20261206_ASTAR_RANGE.md`。
- **2026-12-06 SAR 代理目标基线**：现有场景 4×4 m 搜索 + 360° scan，
  cone 3/3 + orange 3/3；下视覆盖 64/64（100%），真实 finding + revisit，
  无 abort/碰撞。修复假目标高度门、跨 step 身份、search timeout、
  空 best_label。证据 `docs/VERIFICATION_20261206_SAR.md`。
- **2026-12-06 SAR 区域扩展**：6×6 m cone 3/3（8 航点、144/144 覆盖）、
  8×8 m cone 3/3（10 航点、256/256 覆盖）；无 abort/碰撞。
  8×8 scan 未额外生成 revisit，记录为观察项。证据
  `docs/VERIFICATION_20261206_SAR_AREA.md`。
- 重捕获证据：`docs/VERIFICATION_20261206_REACQUIRE.md`。
- 样本仍小：连续 6/6 + 重捕获 2/2 + 多目标 2/2 + A* 2.55/5/8 m +
  SAR cone/orange 3/3；不能外推为全场景稳定。
- **AirSim z 漂移坑**：停 PX4 后若调用 AirSim `reset()`，再启动 PX4 可能出现
  `z=-77/-95`（x/y/ep 正常）。新的 `local_position_sane` 会拒绝起飞；
  恢复方法是**停 PX4 后不要再 reset，直接重启 PX4**，z 回到 ~0。
- 详见 [docs/PLAN_P0_PERCEPTION.md](docs/PLAN_P0_PERCEPTION.md)、
  [docs/PLAN_P0_REACQUIRE.md](docs/PLAN_P0_REACQUIRE.md)、
  [docs/PLAN_P0_MULTITARGET.md](docs/PLAN_P0_MULTITARGET.md)、
  [docs/PLAN_P0_ASTAR_OFFBOARD.md](docs/PLAN_P0_ASTAR_OFFBOARD.md)、
  [docs/PLAN_P2_ASTAR_RANGE.md](docs/PLAN_P2_ASTAR_RANGE.md)、
  [docs/PLAN_P3_SAR_BASELINE.md](docs/PLAN_P3_SAR_BASELINE.md)、
  [docs/PLAN_P3_SAR_AREA.md](docs/PLAN_P3_SAR_AREA.md)、
  [docs/VERIFICATION_20261205.md](docs/VERIFICATION_20261205.md)、
  [docs/VERIFICATION_20261206_REACQUIRE.md](docs/VERIFICATION_20261206_REACQUIRE.md)、
  [docs/VERIFICATION_20261206_MULTITARGET.md](docs/VERIFICATION_20261206_MULTITARGET.md)、
  [docs/VERIFICATION_20261206_ASTAR.md](docs/VERIFICATION_20261206_ASTAR.md)、
  [docs/VERIFICATION_20261206_ASTAR_RANGE.md](docs/VERIFICATION_20261206_ASTAR_RANGE.md)、
  [docs/VERIFICATION_20261206_SAR.md](docs/VERIFICATION_20261206_SAR.md)、
  [docs/VERIFICATION_20261206_SAR_AREA.md](docs/VERIFICATION_20261206_SAR_AREA.md)。

### 0.3 2026-12-13 中期检查材料（本地）

项目正式名称（2026 校级立项清单第 349 项）：
**逆航者：基于视觉导航技术的应急搜救无人机开发与设计**
校级创新训练项目；负责人王兆阳（202483290423）；指导教师付道勇；
起止年月 2026 年 4 月—2027 年 4 月。

本地目录：`midterm_review_2026/`

- `中期检查报告_文本.md`：完整文本稿（研究阶段/成果/进展/计划/问题）；
- `大创项目中期检查报告_逆航者_王兆阳.docx`：按学校附件2模板填写的 4 页附件；
- `大创项目中期检查报告_逆航者_王兆阳.pdf`：导出预览；
- `README.md`：材料说明与待填项。

重要：该目录**未提交到 git**，包含姓名/学号等个人信息；
不要直接推到公开远端，如需版本管理请先确认仓库私有或脱敏。
模板来源：`D:\大创\大创中期\附件2. 大创项目相关表格\大创项目中期检查报告.doc`。
待人工确认：项目编号、经费实际支出、指导教师/学校签字、正式论文/专利/软著/竞赛成果。

### 0.4 本项目的定位

已经完成的是：

```text
自然语言/目标 prompt
→ VLM grounding
→ TaskSpec
→ 搜索/发现
→ acquire
→ 安全 hover/land
```

尚未完成：

```text
同帧双目标 / 一次任务连续 acquire 双目标
>10 m/多房间/动态障碍 A*
真实移动物体
人员检测
多目标 SAR
多房间/复杂遮挡搜索
真机
完整 SAR 闭环（代理目标基线已完成）
```

---

## 1. 当前已验证能力

### 1.1 真实 VLM 搜索→发现→接近

在 AirSim + PX4 SITL 中，使用 DINO 检测、初始目标不在视野、搜索后确认：

| 目标 | 成功 | 到点误差 |
|---|---|---|
| orange | 3/3 | 0.38–0.41 m |
| cone | 3/3 | 0.27–0.43 m |

每次都是：

```text
takeoff
→ search
→ target_confirmed
→ search_acquire_start
→ search_acquire_done
→ hover
→ land
```

安全：该批次无显著碰撞。

### 1.2 静态目标 open-loop

`acquire_require_fresh_target=false` 允许目标确认一次后按最后位置完成接近。

实测：

- orange：误差约 1.89 m，无碰撞；
- cone：standoff=6 m，停在距真实 cone 约 4.13 m，**无碰撞**；
- 修复了一个会导致 cone 碰撞的 bug：acquire 刷新时 standoff 自收缩。

### 1.3 安全失败路径

```text
目标超时 → acquire_target_lost
→ 丢弃旧目标
→ hold / yaw / ±90° 扫描
→ 连续丢失达到阈值
→ search_failed_return
→ 返航 → hover → land
```

已验证：

- 永久丢失 → 失败返航；
- 注入目标短暂消失再出现 → hold/扫描重捕获成功；
- 真实 VLM 重捕获：停检测器 12 s → 扫描中重启 → 第二次 acquire_done，
  **2/2**（2026-12-06，同场景/同点位）。

### 1.4 跳变门

```text
单帧跳变 > target_max_jump_m（默认4m）→ 拒绝
同一新位置连续3帧且≥1.5s → 接受
```

已验证：

- 5 m 跳变先拒绝；
- 持续跳变后接受并 acquire。

### 1.5 A* 与安全桥

```text
A* Path（真实远墙，34.39 m，绕 west≈8.9）
→ follower 候选
→ 净空复核
→ 双授权桥
→ offboard（未实际接管）
```

桥默认：

```text
enabled=false
allow_flight=false
```

### 1.6 测试与安全基础设施

```text
默认环境 518 passed / 2 skipped，PYTHONNOUSERSITE=1 为 519 passed / 1 skipped
```

已有：

- Ground 轻接触不报显著碰撞；
- 目标跳变日志节流；
- 净空门；
- 双授权；
- VLM 目标 edge/clip 拒绝；
- target loss 遥测。

---

## 2. 环境

### 2.1 目标环境

```text
Windows 11 + UE4.27 + AirSim 1.8.1
WSL2 Ubuntu 22.04
ROS 2 Humble
PX4 1.18
Micro XRCE-DDS Agent
```

### 2.2 地址与端口

```text
AirSim RPC: 172.21.192.1:45000
DINO:       127.0.0.1:18082
Qwen chat:  127.0.0.1:18081/v1/chat/completions
```

Qwen 的 `/health` 有时返回空，但 POST 可用；不要仅凭 health 判定 Qwen 不可用。

### 2.3 环境加载

```bash
cd /home/sol/px4_sar_uav
source scripts/env.sh
```

---

## 3. 启动 / 停止

### 3.1 启动完整链路

```bash
cd /home/sol/px4_sar_uav
source scripts/env.sh

# AirSim 需已在 Windows 侧运行
bash scripts/run_agent.sh
bash scripts/run_px4_sitl.sh
bash scripts/bringup_legacy.sh
python3 scripts/flight_supervisor.py \
  --ros-args -p timeout_s:=10.0 -p arm_grace_s:=8.0
```

### 3.2 只跑测试

```bash
cd /home/sol/px4_sar_uav
source scripts/env.sh
python3 -m pytest -q ros2_px4_ws/src
```

### 3.3 停止与清场

优先级：

1. 停止 task / detector；
2. 停 supervisor；
3. 停 ROS 栈；
4. 停 PX4；
5. 停 Agent；
6. 将 AirSim 机位恢复原点。

检查残留：

```bash
pgrep -af 'px4_sitl_default/bin/p[x]4|MicroXRCEAgent|ros2 launch.*sim_stack|airsim_camera|local_map'
```

清理残留时确认 PID 确实是本项目进程，不要误杀其他进程。

---

## 4. 目录与关键文件

```text
scripts/
  env.sh                     环境变量
  run_agent.sh               Micro XRCE-DDS Agent
  run_px4_sitl.sh            PX4 SITL
  bringup_legacy.sh          ROS 栈
  flight_supervisor.py       飞行监督
  fly_task.py                TaskSpec 执行入口
  fly_nl.py                  自然语言 → TaskSpec/执行
  visual_target.py           单帧目标 grounding
  visual_target_avg.py       多帧目标
  visual_target_verify.py    DINO/Qwen 一致性
  qwen_target_pub.py         连续检测 → /perception/best
  astar_preview.py           真实 occupied → A* 预览
  vlm_tunnel.sh              本地隧道管理

ros2_px4_ws/src/mission/mission/
  task_executor.py            任务状态机/搜索/acquire/丢失/返航
  search_acquire.py           acquire 几何
  search_pattern.py           搜索航迹
  task_parser.py              自然语言 → TaskSpec
  report.py                   Markdown/JSONL 报告

ros2_px4_ws/src/planner/planner/
  astar.py                    2D A*
  astar_planner.py            occupied → Path
  path_follow.py              Path → 候选速度
  astar_follower.py           Path → velocity_candidate
  candidate_safety.py         候选净空复核
  astar_velocity_bridge.py    候选 → offboard（默认关闭）
  launch/astar.launch.py      A* 部署入口

ros2_px4_ws/src/mapping/mapping/
  local_map.py                局部位素图/净空
  voxel_grid.py               体素与 clearance

ros2_px4_ws/src/sensor_bridge/
  airsim_camera.py            图像/深度/点云
  airsim_collision.py         碰撞监视
  collision_filter.py         Ground 轻接触过滤
```

文档：

- [docs/VLM_NAV.md](docs/VLM_NAV.md) — VLM 搜索导航
- [docs/RESULTS.md](docs/RESULTS.md) — 证据/能力矩阵
- [docs/INDEX.md](docs/INDEX.md) — 文档索引
- [docs/OPEN_QUESTIONS.md](docs/OPEN_QUESTIONS.md) — 未决项
- [CHANGELOG.md](CHANGELOG.md) — 变更历史

---

## 5. VLM 目标链路

### 5.1 单帧目标

```bash
python3 scripts/visual_target.py \
  --target-prompt "orange ball" \
  --backend dino \
  --standoff-m 3 \
  --geofence-m 50 \
  --out /tmp/target.json
```

中文：

```bash
python3 scripts/visual_target.py \
  --target-prompt "橙色球" \
  --translate-target \
  --backend dino
```

### 5.2 DINO/Qwen 一致性

```bash
python3 scripts/visual_target_verify.py \
  --target-prompt "orange ball" \
  --primary dino --verify qwen \
  --samples 2 \
  --standoff-m 3 \
  --geofence-m 50
```

### 5.3 目标检测器

```bash
python3 scripts/qwen_target_pub.py --ros-args \
  -p topic:=/perception/best \
  -p target_prompt:="orange ball" \
  -p backend:=dino \
  -p dino_url:=http://127.0.0.1:18082/detect \
  -p reject_clipped_bbox:=true \
  -p instruction:="find orange ball"
```

重要参数：

- `reject_clipped_bbox`：拒绝贴边 bbox；
- `dino_box_threshold`：默认0.5；cone 可能需要0.4；
- `min_confidence`：默认0.5；cone 可能需要0.3；
- `bbox_area_tolerance`：默认0.6；放宽并没有解决真实重捕获；
- `lock_radius_m`：检测器自身的目标锁定半径。

---

## 6. 搜索 FSM

### 6.1 TaskSpec 关键结构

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
        "target": {"kind": "any", "label": "orange"}
      }
    },
    {"type": "hover", "params": {"seconds": 3.0}},
    {"type": "land", "params": {}}
  ]
}
```

**非常关键的坑：**

`acquire_standoff_m` / `acquire_require_fresh_target` 必须放在 **search step**。
如果误放到 hover step，不会生效，而且之前会因此得出错误结论。

### 6.2 搜索/接近参数

| 参数 | 作用 |
|---|---|
| `dwell_s` | 每个航点停多久 |
| `acquire_target` | 发现目标后停止搜索并接近 |
| `acquire_standoff_m` | 接近目标保持距离 |
| `acquire_require_fresh_target` | true=动态/持续检测；false=静态 open-loop |
| `allow_forward_only_unknown` | 侧向未知时只前向；默认需要显式开启 |
| `on_failure` | `return_home` |

### 6.3 状态机

```text
SEARCH
  ├─ 检测确认 → acquire
  ├─ 搜索完成无目标 → on_failure=return_home
  └─ 净空/越界 → abort/land

ACQUIRE
  ├─ 持续 fresh (true) → 目标丢失超时
  ├─ 静态模式 (false) → 按最后目标完成
  ├─ 目标丢失 → hold/yaw/scan
  └─ 连续丢失 → search_failed_return

RETURN
  → 对准起飞点
  → 只走前向
  → 前向被挡则安全落地
```

### 6.4 已知参数行为

- `target_max_jump_m=4.0`：单帧跳变拒绝；
- 同一新位置连续3帧、1.5s → 接受；
- `search_reacquire_scan_deg=90`：丢失扫描 ±90°；
- `search_reacquire_scan_total_s=18`；
- `acquire_pause_interval_s=0`：默认关闭周期停顿（已证明无效）；
- `return_grace_s=30`：失败返航独立宽限。

---

## 7. 静态 vs 动态目标

### 静态

```text
acquire_require_fresh_target=false
```

- 只需确认一次；
- 检测器短暂中断不会 abort；
- 目标真实移动时会飞向旧位置；
- 必须保证 standoff + 安全距离。

### 动态

```text
acquire_require_fresh_target=true（默认）
```

- 目标位置必须持续更新；
- 丢失后 hold/scan/失败返航；
- 真实 VLM 重捕获已 2/2（2026-12-06）。

### acquire 的重要 bug 修复

之前 acquire 刷新时使用：

```text
standoff = min(requested, 0.5 * 当前距离)
```

越接近目标，standoff 越小，最终会贴到目标；cone 曾因此发生真实碰撞。
现在刷新使用**固定 standoff**，不要改回去。

---

## 8. A* 与 offboard 链路

### 8.1 生成路径

```bash
ros2 run planner astar_planner --ros-args \
  -p goal_task_file:=/tmp/task.json \
  -p plan_rate_hz:=1.0
```

或预览：

```bash
python3 scripts/astar_preview.py \
  --goal-task /tmp/task.json \
  --max-radius-m 30
```

### 8.2 安全链

```text
TaskSpec astar step
→ /astar_planner/goal + /mission/astar_enable
→ Path
→ path_follow（先对准航向再平移）
→ follower velocity_candidate
→ candidate_safety 净空复核（前向未知也阻塞）
→ velocity_bridge
   enabled + allow_flight + mission_enable + heartbeat + armed/offboard
   + candidate fresh + speed + max_active
→ velocity_arbiter astar 源
→ offboard_bridge
```

碰撞 `/sensor/collision`：

- task_executor → `abort(reason=collision)` + land；
- astar_velocity_bridge → 闭锁，下一次 mission enable 上升沿才解除。

### 8.3 当前状态

- A* 能规划真实远墙路径；
- follower 能输出候选；
- 桥默认关闭；
- **2026-12-06 已完成 2.55 m offboard 正常 1/1 + 碰撞注入 1/1**；
- **5 m 1/1（0.33 m）、8 m 1/1（0.26 m）**，现有场景无改；
- >10 m/多房间、动态障碍未做；
- 不要让桥默认打开；
- 不要用 `allow_flight=true` 做未授权飞行。

---

## 9. 已知问题与坑

### 9.1 进程/环境

- PX4 可能说 “server already running”；先停残留，不要直接重复启动；
- AirSim/MicroXRCEAgent/ROS 栈可能残留；
- `timeout` 杀死 rclpy 节点会打 `ExternalShutdownException`，不是逻辑崩溃；
- launch 参数是 double：写 `30.0`，不要写 `30`。

### 9.2 相机/地图

- 设置 AirSim 机位后要等约 1.2 s，否则可能读到旧帧；
- `/airsim_camera` 是前视；下视是 `/airsim_camera_down`；
- local_map 高度层/净空仍有不可靠性；
- 远处墙在默认 extent 之外，需要扩展 `extent/cone_max/max_depth`；
- Ground 轻接触已从显著碰撞中过滤，但真实物体碰撞仍会报。

### 9.3 检测

- DINO 对 cone 分数可能只有0.49，默认0.5阈值会 no boxes；
- cone 可能需要 `dino_box_threshold=0.4, min_confidence=0.3`；
- 贴边 bbox 必须拒绝，否则会带来米级位置误差；
- 真实 VLM 在接近过程中会二次丢失，放宽 clip/area/standoff/扫描角度都没有解决；
- 不要继续用参数试错冒充修复。

### 9.4 任务配置

- 参数必须放在正确的 step；
- `acquire_require_fresh_target=false` 只适合静态；
- `search_failed_return` 和 `max_duration` 是不同层；
- 失败返航使用独立宽限，否则会被全局时限截断。

---

## 10. 测试与证据

```bash
python3 -m pytest -q ros2_px4_ws/src scripts/test_{flight_supervisor,sar_audit}.py
```

当前：

```text
默认环境 518 passed / 2 skipped，PYTHONNOUSERSITE=1 为 519 passed / 1 skipped
```

当前可引用的飞行证据：

- orange 初始不可见搜索 3/3，0.38–0.41 m；
- cone 初始不可见搜索 3/3，0.27–0.43 m；
- 静态 orange 1.89 m，无碰撞；
- 静态 cone standoff6，距真实目标4.13 m，无碰撞；
- 注入目标短暂丢失重捕获成功；
- 注入连续丢失失败返航；
- 跳变拒绝/确认实测；
- 真实 VLM 重捕获 2/2（2026-12-06）；
- 多目标 prompt + best label 2/2（2026-12-06）；
- A* 远墙 Path 34.39 m（规划层）。

不要引用：

- 同帧双目标/一次任务连续 acquire 双目标成功（尚未完成）；
- >10 m/多房间/动态障碍 A* 成功（尚未完成）；
- 真实移动物体成功（尚未完成）；
- 旧场景绿/红立方体或旧 SAR 数字（场景已变化）。

---

## 11. 后续开发的推荐顺序

### P0：真实目标丢失后的稳定恢复

- 接近时持续朝目标转向；
- 丢失时回到最后可见位置；
- 目标重新确认前不恢复前进；
- 仅在多帧位置一致后恢复 acquire。

### P1：统一静态/动态策略

- 静态：固定 standoff + 最小安全距离；
- 动态：必须 fresh；
- 明确任务参数默认值和切换条件；
- 不要把 open-loop 当通用策略。

### P2：A* 执行链（短程 + 5/8 m 已完成）

- 碰撞监视接入 abort：已完成；
- follower/净空门/桥/仲裁器联调：2.55/5/8 m 已实际 offboard；
- 显式 allow_flight 下做低速 SITL：已完成；
- 桥保持默认关闭；
- 剩余：>10 m/多房间、动态障碍、真机。

### P3：搜索/SAR（代理目标基线 + 区域扩展已完成）

- 4×4 m：cone 3/3 + orange 3/3，覆盖 64/64；
- 6×6 m：cone 3/3，覆盖 144/144；
- 8×8 m：cone 3/3，覆盖 256/256；
- 已完成静态人体模型的多人 SITL 对照。下一轮让目标在搜索开始后才可见，单独统计搜索期间新增人数和重复记录。

### P4：多目标/动态物体

- 同帧双目标 / 一次任务连续 acquire 双目标；
- 真实移动目标；
- 静态假人的水平关联限制已通过两份同场景回放，各 30/30。下一步在独立布局中验证相邻模型从遮挡后依次出现时的轨迹编号。

---

## 12. 推荐的新 Agent 首日动作

1. 读本文件、[docs/VLM_NAV.md](docs/VLM_NAV.md)、[docs/RESULTS.md](docs/RESULTS.md)；
2. 跑全仓测试；
3. 不启动飞行，先确认 AirSim、PX4、ROS、VLM 服务；
4. 用 target-only 验证 DINO/Qwen；
5. 不要立即接 offboard；
6. 如需调整场景，先备份并保留原始基线；
7. 不要用物体坐标做目标定位；
8. 任何新飞行先写清安全边界和验收条件。

---

## 13. 当前收尾状态（2026-12-28）

```text
本轮提交包括 SAR 任务、感知与飞行保护改动、评估工具、测试和仿真报告。
9 个 ROS 包的维护者信息已统一为 Git 提交所用的名称与 GitHub 隐私邮箱。中期材料、原始日志与 UE4 工程备份仅在本地保留。
遮挡实验有两次中断，Target1 无上锁证明，Target4 手动发送仿真降落请求后上锁。已修复心跳超时保护。
盲测四轮均完成并上锁。独立悬停中断试验已确认接地后上锁，限 SITL 定时下降。证据见 logs/sar_blind_20261226/
原 AirSim 运行实例未重置。12 月 28 日 Windows 保留 45061，副本改用 sar_edge_61.json 的 44061。
多人实验四轮已上锁，原图和延迟曲线见 logs/sar_multi_20261228/evidence.html，复测日志在 logs/sar_fresh_20261228/。
A1 复飞及 C、D 两组新盲测均已上锁。日志见 logs/sar_edge_20261228/，原编辑器仍监听 45000。
混合场景复核见 logs/sar_ros_20261213/mixed/reviewed.md，原始报告未区分预先跟踪
UE4：原工程校验无改动，独立副本 E:/UEprojects/SAR_Blocks_20261213 中已有四张静态对照地图、两张遮挡地图、八张盲测地图和四张多人对照地图
测试：默认环境 518 passed / 2 skipped，PYTHONNOUSERSITE=1 为 519 passed / 1 skipped
收尾复核时，三人及空区飞行评估和两份分批出现回放均与本地存档逐字节一致。未启动新航次或调整服务。
```

中期材料：`midterm_review_2026/`（文本 + 填写版 docx + PDF）。
推送前确认：不要把 `midterm_review_2026/` 一起推到公开仓库。
