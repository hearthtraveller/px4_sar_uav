# P0：检测链路 ROS 化 + 目标合理性门 + 起飞前状态门

> 状态：已完成并实飞验证（2026-12-05）
> 目标：把“真实 VLM 重捕获失败”从不可观测的 RPC 问题，变成可测试、可拒绝的工程链路。

## 1. 证据 / 问题

- 11-10 两次 fresh acquire 失败：任务在 `search_acquire_start` 后约 8 s 报
  `acquire_target_lost`；同一时刻远端 DINO 日志出现 **9–10 s 无 `/detect` 请求**。
- 旧 `scripts/qwen_target_pub.py` 在 rclpy 回调里直接调用 AirSim RPC，
  阻塞时定时器不再运行；异常分支又会用“当前时间”重发旧目标，导致任务层误判 fresh。
- 旧检测器没有绝对 bbox 合理性门：12-04 实测 `cone` prompt 把整面灰墙识别成
  bbox≈画面 65% 的 cone，任务按假目标飞近。
- 12-04 复现时 PX4 EKF 位置估计发散到 `[336,-188,-1080]`，任务进入 geofence
  abort 循环；现有起飞前检查只看“位置有效/新鲜”，不检查量级。

## 2. 范围

### 做

1. 复用现有 ROS 原生节点 `perception/victim_detector`，增加 DINO backend；
   输入只来自 `/airsim_camera/image`、`/airsim_camera/depth`、
   `/airsim_camera/camera_info` 和 PX4 状态，**不再直连 AirSim**。
2. 增加检测合理性门：贴边、绝对面积比、长宽比、深度/围栏。
3. `/perception/best` 只发布“本帧刚更新”的 confirmed track，带图像时间戳；
   不再重发旧目标。
4. 增加 `/perception/health`：帧龄、最近检测龄、拒绝原因计数。
5. 起飞前增加位置量级/EKF 误差门，拦截 EKF 发散。
6. 单测覆盖纯逻辑；地面（不 arm）验证 ROS 链路。

### 不做（本轮）

- 不重写任务 FSM；
- 不改场景、不 spawn/destroy 物体；
- 不做完整视觉伺服/4 Hz；
- 不接 A* offboard；
- 不用 AirSim 物体坐标做目标定位。

## 3. 设计

```text
/airsim_camera/image ─┐
/airsim_camera/depth ─┤
/airsim_camera/info  ─┼→ victim_detector(detector=dino)
PX4 local/attitude   ─┘        │
                               ├─ /perception/detections  每帧原始检测 + 拒绝原因
                               ├─ /perception/tracks      多帧 track
                               ├─ /perception/best        仅本帧更新的 confirmed track
                               └─ /perception/health      健康/帧龄/最近检测龄
```

关键语义：

- `header.stamp` = 图像采集时间；
- 一帧没有新检测 → 不发布 `best`（静态 open-loop 由任务层自己保持最后目标）；
- `max_bbox_area_ratio` 默认 0.25；墙/天空大面积误检直接拒绝；
- `reject_clipped_bbox` 默认 true；
- DINO HTTP 超时 2 s，阻塞上限远小于任务层 8 s 丢失阈值。

## 4. 任务清单（已完成）

- [x] `perception/detectors.py`：DinoDetector + bbox gate 纯函数
- [x] `perception/victim_detector.py`：DINO 参数、gate、fresh-only best、health
- [x] `mission/health.py`：位置量级 / EKF 误差检查
- [x] `mission/task_executor.py`：传入位置/EKF，使用 best_meta 的 age
- [x] 单测：gate、DINO 响应解析、prearm 量级门
- [x] `bringup` launch 暴露 detector 参数
- [x] `scripts/run_dino_detector.sh` + 文档
- [x] 全仓 pytest + 地面 ROS 验证（不 arm）

## 5. 验收（已完成）

1. 全仓 pytest：**373 passed / 2 skipped**（flake8 的 setup.py tab 问题一并修掉）。
2. 地面 `victim_detector(detector=dino, target_prompt=cone)`：
   - `/perception/health` 正常输出；
   - 墙面大 bbox 被几何门拒绝（`clipped_bbox`；面积 0.44 也超过 0.25 上限）；
   - `/perception/best` 不发布。
3. 地面 `target_prompt="orange ball"`：
   - DINO score 0.848，bbox 贴右边缘 → `clipped_bbox` 拒绝；
   - `/perception/best` 不发布。
4. 合成图像端到端（真实 DINO）：
   - 中心 orange 被接受，track 确认后 `/perception/best` 发布；
   - `world=[1.28, 9.92, 0.04]`，`best_meta.age_s=0.0`，`hits=12`；
   - 停止发布后 `/perception/best` 不再出现，health 变 `camera_stale`，
     `last_best_age_s≈15 s`（确认没有旧目标重发）。
5. 编译通过，`ros2 run perception victim_detector` 可启动。
6. 未 arm、未飞；AirSim 已回到原点，场景未改动。

## 6. 用法

```bash
# 地面/飞行前：启动检测器（只订阅 ROS 话题，不直连 AirSim）
scripts/run_dino_detector.sh "orange ball"
scripts/run_dino_detector.sh "cone" 0.4 0.4

# 或由 bringup 启动
bash scripts/bringup_legacy.sh with_detector:=true \
  detector_backend:=dino detector_target_prompt:="orange ball"

# 观测
ros2 topic echo /perception/health --full-length
ros2 topic echo /perception/detections --full-length
ros2 topic echo /perception/best --full-length
```

## 7. 实飞验证（2026-12-05）

详见 [VERIFICATION_20261205.md](VERIFICATION_20261205.md)：

- cone fresh acquire：1/1 成功，无 lost/abort/碰撞；
- orange fresh acquire：1/1 成功，无 lost/abort/碰撞；
- 故障注入（acquire 中 kill 检测器）：8.02 s 后 `acquire_target_lost`，
  旧目标不再伪装 fresh；
- 起飞前位置量级门实测拦截 PX4 z 漂移（z=-77.7/-94.8）。

已修复：重捕获扫描失败后直接 `search_failed_return(reacquire_timeout)`；
`search_forward_only` 日志节流；远距 orange 深度假目标（颜色掩码+同帧配对）；
近距面积门误杀（0.25→0.5 + 长宽比 2.5）；远距返航 max_duration 截断（按距离预算）。

**最终稳定**：原子 image/depth + 相机同 stamp 位姿 + RELIABLE QoS +
`track_ttl_s=4` + 近距贴边放行 + 静态跳变拒绝；**cone 3/3 + orange 3/3**
（同场景/同点位），全部无 lost/abort/碰撞。不能外推为全场景稳定。

## 8. 下一步

1. ~~真实丢失→重捕获~~：已完成 2/2，见
   [PLAN_P0_REACQUIRE.md](PLAN_P0_REACQUIRE.md) /
   [VERIFICATION_20261206_REACQUIRE.md](VERIFICATION_20261206_REACQUIRE.md)；
2. ~~多目标/提示词选择~~：已完成 2/2，见
   [PLAN_P0_MULTITARGET.md](PLAN_P0_MULTITARGET.md) /
   [VERIFICATION_20261206_MULTITARGET.md](VERIFICATION_20261206_MULTITARGET.md)；
   剩余同帧/连续双目标 acquire、真实移动目标、ByteTrack/BoT-SORT 二阶段关联；
3. `scripts/clean_start.sh` 固化 PX4/AirSim z 漂移启动流程；
4. ~~A* offboard~~：2.55 m 已完成 1/1 + 碰撞注入 1/1；5 m/8 m 各 1/1；
   见 [PLAN_P0_ASTAR_OFFBOARD.md](PLAN_P0_ASTAR_OFFBOARD.md) /
   [PLAN_P2_ASTAR_RANGE.md](PLAN_P2_ASTAR_RANGE.md)；
   剩余 >10 m/多房间、动态障碍；SAR 代理目标基线已完成 cone 3/3 + orange 3/3，
   区域扩展 6×6/8×8 cone 各 3/3，见
   [PLAN_P3_SAR_BASELINE.md](PLAN_P3_SAR_BASELINE.md) /
   [PLAN_P3_SAR_AREA.md](PLAN_P3_SAR_AREA.md) /
   [VERIFICATION_20261206_SAR.md](VERIFICATION_20261206_SAR.md) /
   [VERIFICATION_20261206_SAR_AREA.md](VERIFICATION_20261206_SAR_AREA.md)。
