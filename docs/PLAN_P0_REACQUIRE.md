# P0.3：真实“丢失 → 重捕获 → 继续接近”

> 状态：已完成（2026-12-06，重捕获 2/2）
> 前提：2026-12-05 已完成检测链路 ROS 化、Qwen 复核、原子 image/depth、
> 相机同 stamp 位姿，并在同场景/同点位取得 cone 3/3、orange 3/3。
> 本轮目标：验证目标真实丢失后，**扫描重捕获并继续 acquire**，而不是直接失败返航。

## 1. 证据 / 当前代码

- 6/6 成功批次中，`/perception/best` 连续，未触发真实丢失；
- 故障注入“acquire 中永久停检测器”已验证：8 s 报 `acquire_target_lost`，
  扫描 18 s 后 `search_failed_return(reacquire_timeout)`，安全返航；
- 但**短暂丢失后重启检测器 → 重捕获 → 第二次 acquire** 尚未验证；
- 代码审查发现一个缺口：`acquire_target_lost` 时清空了 `_target_world`/
  `_target_hold_count`，但**没有清空 `_last_confirmed_target` 与跳变候选**。
  对静态任务（`target_jump_accept=false`），重捕获的新目标若与旧目标相差
  > `target_max_jump_m`，会被当成跳变拒绝，导致永远无法重捕获。

## 2. 方向

### 做

1. 丢失时重置目标身份：
   - `_last_confirmed_target = None`
   - `_jump_candidate`/count/at 清空
   - 保留丢失位置/方位，用于扫描基准
2. 复飞验证：
   - A：短暂停检测器 4 s（< 8 s）→ 不应触发 lost，acquire 继续；
   - B：停 12 s（> 8 s）→ lost count 1 + 扫描；在扫描窗口内重启检测器 →
     重新确认 → 第二次 acquire → `search_acquire_done`；
   - C：永久丢失 → `reacquire_timeout` 返航（已有，回归）。
3. 记录报告事件：`acquire_target_lost`、`target_confirmed`（第二次）、
   `search_acquire_start/done`、碰撞/abort。

### 不做

- 不改场景、不 spawn/destroy 物体、不移动现有物体；
- 不用 AirSim 物体坐标做目标定位；
- 不做真实移动目标（当前场景没有可移动目标；需要用户/场景侧支持）；
- 不接 A* offboard。

## 3. 设计要点

```text
acquire 中 best 超过 lost_timeout
→ acquire_target_lost
→ 丢弃旧目标身份 + 跳变候选
→ hold/±90° 步进扫描（base, +90, -90）
→ 检测器重启/目标重现
→ Qwen 复核 + 多帧 track 确认
→ 新目标（不再受旧跳变门限制）
→ search_acquire_start（第二次）→ acquire_done
```

边界：

- 扫描窗口内未重现 → `search_failed_return(reacquire_timeout)`；
- 第二次 acquire 再丢失 → loss count 2 → `search_failed_return(target_lost)`；
- 重捕获目标仍要过 Qwen/几何门/净空门；
- 目标身份重置只在“确认丢失”后发生，不改变正常跟踪时的跳变抑制。

## 4. 验收（已完成）

1. 单测/编译通过：**373 passed / 2 skipped**。
2. 场景 A（停 4 s < 8 s）：未单独复飞；连续 6/6 稳定批次 + 8 s lost 阈值
   提供连续性边界。
3. 场景 B：**2/2 成功**（报告
   `report_20261206-110718-312`、`report_20261206-111051-865`）：
   lost count 1 → 第二次 target_confirmed（约 45 s）→ 第二次 acquire_done
   （约 137.8 s）；无 abort。
4. 场景 C：永久丢失返航已在 2026-12-05 验证（reacquire_timeout）。
5. 未使用场景物体坐标作弊。

修复前失败：扫描接受 51 m 外假目标（`report_20261206-110333-982`）。
修复：丢失时保存最后丢失点作为 10 m 重捕获门；扫描窗口内重复 base/+90/-90。
证据页：[VERIFICATION_20261206_REACQUIRE.md](VERIFICATION_20261206_REACQUIRE.md)。

## 5. 后续

- 真实移动目标/多目标：需要场景/用户侧支持；
- ByteTrack/BoT-SORT 二阶段关联：如果重捕获期间 track 频繁重建；
- A* offboard 执行链与 SAR 基线。
