# 2026-12-05 P0 检测链路实飞验证

> 目标：验证 2026-12-04 的检测链路改造（ROS 原生 DINO + 几何门 + fresh 语义）
> 是否真的解决“真实 VLM 重捕获失败”的主要矛盾——检测器飞行中被 AirSim RPC 阻塞。
> 结论（最终）：**cone 3/3 + orange 3/3 = 6/6 fresh acquire 成功**；
> 故障注入 8 s 正确报丢失；全部无 abort/碰撞。
> 最终链路：原子 image/depth + RELIABLE QoS + 相机同 stamp 位姿 + Qwen 复核 +
> 颜色掩码深度 + 静态跳变拒绝 + track TTL 4。

## 1. 环境

```text
AirSim 1.8.1 / UE4.27 / PX4 SITL / ROS 2 Humble
DINO: 127.0.0.1:18082（SSH 隧道 → 远端 grounding-dino-tiny）
检测器：perception/victim_detector(detector=dino)，ROS 原生，不直连 AirSim
任务：takeoff → search → acquire(fresh, standoff 6 m) → hover → land
```

启动顺序：

```bash
scripts/run_agent.sh
scripts/restart_px4_sitl.sh
scripts/bringup_legacy.sh
python3 scripts/flight_supervisor.py ...
scripts/run_dino_detector.sh "cone"     # 或 "orange ball"
```

## 2. 飞行结果

### 2.1 cone fresh acquire

- 报告：`logs/tasks/report_20261205-145252-486.jsonl`
- `target_confirmed` t=12.84 s，world=(-30.16, 35.90, 2.79)
- `search_acquire_start` t=17.94 s，goal=(-27.72, 30.17)，standoff=6.0
- `search_acquire_done` t=115.24 s，goal=(-28.44, 29.17)
- **无 `acquire_target_lost`、无 abort、无碰撞**（AirSim `has_collided=False`）
- 最终 best world ≈(-33.0, 33.5)，与 acquire goal 距离约 6.3 m
- 检测器 health：288 条 / 143.6 s，最大消息间隔 0.67 s；
  `best` 最大间隔 6.07 s，出现在 acquire 结束/悬停切换；接近段最大约 3.0 s

### 2.2 orange fresh acquire

- 报告：`logs/tasks/report_20261205-145628-082.jsonl`
- yaw 阶段出现一次假目标 world=(21.53, 15.69, 3.81)（finding #1）；
  search 开始后（step 重置）确认真实目标 world=(32.49, 27.50, 4.22)
- `search_acquire_start` t=25.84 s，goal=(26.20, 25.06)，standoff=6.0
- `search_acquire_done` t=114.04 s，goal=(25.80, 25.52)
- **无 `acquire_target_lost`、无 abort、无碰撞**
- 最终 best world ≈(29.88, 29.92)，与 acquire goal 距离约 6.0 m
- 检测器 health：283 条 / 140.9 s，最大间隔 0.66 s；
  `best` 最大间隔 9.03 s 出现在 **acquire 开始前**（yaw→search 过渡），
  acquire 段最大约 2.3 s

### 2.3 故障注入：acquire 中停掉检测器

**第一轮（策略修正前）**

- 报告：`logs/tasks/report_20261205-150317-330.jsonl`
- 任务先确认目标并进入 acquire；随后主动 kill 检测器
- **t=101.95 s 报 `acquire_target_lost`，age=8.02 s，count=1**
  （旧检测链路会用旧目标重发把 age 伪装成 0，本项是本次改造的核心验收）
- 之后 hold/扫描/继续搜索，最终 `max_duration` t=181.35 s 收工降落
- **无碰撞**（Ground_6 轻接触，`has_collided=False`）

**第二轮（策略修正后）**

- 报告：`logs/tasks/report_20261205-150921-938.jsonl`
- t=10.59 s 确认真实 cone（期间有一次深度误差假目标，跳变门拒绝 2 次后接受）
- t=15.65 s `search_acquire_start`；随后 kill 检测器
- **t=29.05 s `acquire_target_lost`，age=8.0 s，count=1**
- **t=45.05 s `search_failed_return`，reason=`reacquire_timeout`**
  （扫描结束后直接返航，不再飞剩余搜索航点）
- t=64.15 s hover，t=67.25 s land，t=75.55 s done；**无 abort、无碰撞**
  （Ground_2 轻接触，`has_collided=False`）
- 对照：修复前要 181 s 才因 `max_duration` 收工；修复后 75.6 s 完成失败返航

## 3. 起飞前状态门

在 12-05 的一次 PX4 重启后观测到：

```text
x≈0, y≈0, eph≈0.08, epv≈0.08
z=-77.7（第一次）/ -94.8（第二次）
```

新的 `local_position_sane` 门限为高度 50 m，会拒绝该状态；本轮没有带病起飞。
恢复方法：停 PX4 → **不要**在 PX4 停止后调用 AirSim `reset()` → 直接重启 PX4，
z 回到 0.002 m。若 AirSim reset 后再启动 PX4，z 可能再次漂移，需要再重启一次 PX4。

## 4. 结论与剩余问题

已验证：

- 检测器不再直连 AirSim，飞行中 **没有 9–10 s 的 `/detect` 空洞**；
- `/perception/best` 只发本帧更新的 track，停掉检测器后 **8 s** 正确报丢失；
- 墙面大框、贴边目标被几何门拒绝；
- fresh acquire 在 cone/orange 各 1 次成功，无碰撞；
- 重捕获扫描失败后 **`search_failed_return(reacquire_timeout)`**，
  75.6 s 完成返航/落地（修复前要 181 s 拖到 `max_duration`）；
- 全仓 **349 passed / 2 skipped**。

仍需改进：

1. **搜索早期假目标**：已用颜色掩码深度 + 同帧配对修正了远距 orange
   首次目标（27 m → 约 35 m/43 m）；但 image/depth 速率不匹配仍导致
   track 碎裂/新 track 方位错误，是当前 acquire 失败的主因（见 4.5）。
2. ~~丢失后继续搜索直到 max_duration~~：已修；扫描失败后直接
   `search_failed_return(reacquire_timeout)`，75.6 s 完成返航。
3. ~~`search_forward_only` 10 Hz 日志刷屏~~：已节流到 1 Hz，`forward_m=inf`
   写成 `null`。
4. AirSim `reset()` 会破坏 PX4 z 估计；需要固定“干净启动”流程。
5. 中间轮次曾出现 orange 1/3、cone 2/3；根因（相机位姿滞后、近距贴边、
   PX4 z 漂移）修复后，最终 **cone 3/3 + orange 3/3**。仍不能外推到全场景。

## 4.5 P0.1/P0.2 迭代验证（2026-12-05 下午）

本轮实现：

- **Qwen 语义复核**：DINO 新 track 首次确认时裁 bbox 问 Qwen；
  Qwen 拒绝蓝色块/建筑假目标；真实 cone 复核置信度 0.98 通过。
- **颜色掩码深度**：bbox 内 HSV 目标色像素的深度中位数 + 质心，
  替代 bbox 中心 patch。
- **同帧 image/depth 配对**：图像缓存，等同 stamp 深度到达后再检测，
  避免移动相机用上一帧深度。
- **近距几何门放宽**：面积比 0.25→0.5、长宽比 6→2.5；
  近距目标 0.28 不再被误杀，宽墙仍被长宽比拦截。
- **失败返航预算**：按距离/速度计算，43 m 外丢失不再被 max_duration 截断。
- 单测：**372 passed / 2 skipped**。

关键实飞结果：

| 轮次 | 结果 |
|---|---|
| cone（151922） | Qwen 复核 2/2 通过；acquire 成功，无 lost/碰撞 |
| orange（152922） | 假目标 (21.6,14.9)；Qwen ok=4/rejected=3；max_duration |
| orange（154244） | 首次目标 **(35.3,26.0)** 已修正；7.3 m 处面积门 0.251/0.280 误杀，返航被 max_duration 截断 |
| orange（154829） | 首次目标 (34.9,26.3) 正确；只发布 1 次 best，同帧深度配对丢帧，8 s lost |
| orange（155225） | 首次目标 (36.0,28.1) 正确；新 track (26.6,34.3) 方位错误但 Qwen 通过；跳变拒绝后 lost；返航 93.4 s，无 max_duration |
| **orange（160256）** | **成功**：atomic image/depth + reliable QoS + TTL 4；首次目标 (34.5,26.6)，acquire_done 117.85 s，standoff 6.1 m；Qwen ok=3/3；无 lost/abort/碰撞；acquire 段 best 最大间隔 <1 s |

结论：

- **远距深度假目标已修正**：orange 首次目标从 (22,16)/27 m 修正到约
  (35,27)/43 m，接近真实 orange。
- **Qwen 语义门有效**：能拒绝蓝色块/建筑；但无法修正“目标真实、深度/方位错”的 track。
- **传感器速率/同步已解决**：`airsim_camera` 改为深度缺失时跳过整帧
  （image/depth 同帧同频），检测器改 RELIABLE 订阅（不再丢大 depth 消息），
  `track_ttl_s` 2→4 s；orange 160256 完整 acquire 成功。
- **返航预算修复生效**：43 m 外丢失后 93.4 s 完成返航，不再 `max_duration`。
- 最终新链路：cone 3/3、orange 3/3（同场景/同点位；不能外推）。

## 5. 下一步

已完成：`airsim_camera` 原子帧 + RELIABLE QoS + 相机同 stamp 位姿 +
`track_ttl_s=4` + 近距大 bbox 贴边放行 + 返航 step-timeout 修复；
cone 3/3 + orange 3/3 稳定验证通过。

下一步：

1. 真实丢失→重捕获：acquire 中短暂停检测器再恢复，验证重捕获而不是直接返航。
2. 真实移动目标 / 多目标；ByteTrack/BoT-SORT 二阶段关联。
3. `scripts/clean_start.sh` 固化 PX4/AirSim z 漂移启动流程。
4. A* offboard 执行链与 SAR 基线。

> 当前可写“同场景/同点位 cone 3/3、orange 3/3”；不能外推为全场景稳定。


## 6. 最终稳定性（2026-12-05）

运行器：`scripts/run_stability.sh <cone|orange> 3`；每轮复位 AirSim、PX4 z 重试、
重启栈/检测器/supervisor，报告与 health 存在 `logs/stability/<target>_<stamp>/`。

### cone（3/3）

| run | 首次确认 | acquire_start | acquire_done | lost/abort | Qwen | 碰撞 |
|---|---|---|---|---|---|---|
| 1 | (-33.6, 33.3) | 17.26 | 116.76 | 0/0 | 1 ok | 无 |
| 2 | (-33.7, 33.3) | 18.04 | 117.74 | 0/0 | 2 ok | 无 |
| 3 | (-33.7, 33.4) | 18.07 | 117.57 | 0/0 | 1 ok | 无 |

### orange（3/3）

| run | 首次确认 | acquire_start | acquire_done | lost/abort | Qwen | 碰撞 |
|---|---|---|---|---|---|---|
| 1 | (30.6, 31.6) | 28.49 | 119.09 | 0/0 | 2 ok | 无 |
| 2 | (30.7, 31.6) | 27.35 | 117.95 | 0/0 | 2 ok | 无 |
| 3 | (30.7, 31.6) | 28.42 | 119.22 | 0/0 | 2 ok | 无 |

共同结果：

- `pair_drops=0`（原子 image/depth + RELIABLE QoS + 相机位姿）；
- Qwen 复核全部通过，无 rejected/error；
- 无 `acquire_target_lost`、无 abort、无碰撞；
- 目标首次确认位置逐轮一致（cone ~(-33.7,33.3)，orange ~(30.7,31.6)），
  不再出现之前的 5 m 方位跳变；
- PX4 z 漂移需要 1–4 次 clean start 重试，`local_position_sane` 门确保没有带病起飞。

边界：同一场景、同一任务几何；n=3/3+3/3，不能外推为全场景稳定。
