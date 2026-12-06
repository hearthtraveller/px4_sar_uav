# 2026-12-06 SAR 区域扩展验证（6×6 / 8×8 m）

> 结论：**6×6 m cone 3/3 + 8×8 m cone 3/3 通过**。
> 现有场景，未改 UE、未移动/生成物体；只把 `local_map` extent 调到 12 m。
> 每轮搜索航点全部完成、下视覆盖 **100%**、真实 cone finding、无 abort/碰撞。
> 目标仍是代理目标 `Cone_5`，非人员检测。

## 1. 参数

- 搜索中心（map 绝对）：`(-8, +8)`；
- 间距 2 m；高度 2 m；速度 ≤0.4 m/s；
- 下视相机 + `coverage_monitor`（0.5 m 网格）；
- `map_extent_m=12`（ROS 参数，不改场景）；
- cone 检测世界高度门 3.0 m；
- scan 40 s，45°/步，dwell 3 s；
- 6×6：`search.timeout_s=260`、`max_duration_s=320`；
- 8×8：`search.timeout_s=320`、`max_duration_s=380`；
- `--proxy-target`。

## 2. 结果

### 6×6 m

| run | 航点 | 覆盖 | findings | abort |
|---|---|---|---|---|
| 1 | 8/8 | 144/144（100%） | #1 real + #2 revisit | 无 |
| 2 | 8/8 | 144/144（100%） | #1 real + #2 revisit | 无 |
| 3 | 8/8 | 144/144（100%） | #1 real + #2 revisit | 无 |

- 面积 36 m²，路径 30 m；
- 真实 cone 世界点约 `(-33.6, 33.5, 1.6)`；
- 每轮 `findings_saved`，无显著碰撞。

### 8×8 m

| run | 航点 | 覆盖 | findings | abort |
|---|---|---|---|---|
| 1 | 10/10 | 256/256（100%） | #1 real | 无 |
| 2 | 10/10 | 256/256（100%） | #1 real | 无 |
| 3 | 10/10 | 256/256（100%） | #1 real | 无 |

- 面积 64 m²，路径 48 m；
- 真实 cone 世界点约 `(-33.7, 33.7, 1.6)`；
- search 已确认目标；scan 未额外生成 revisit（观察项，不影响发现/覆盖）；
- 无 abort/显著碰撞。

## 3. 观察项

- 8×8 的 scan 期间检测器仍能确认真实 cone，但任务报告没有新增 revisit
  finding；6×6 的 scan 会生成 revisit。当前不影响“搜索+发现+覆盖”验收，
  后续可单独检查 `hold_once_per_step` / step 切换时的 revisit 逻辑；
- 6×6/8×8 的 search 都完整飞完航点，即使目标在 search 早段已确认；
- 覆盖 100% 主要由下视相机足印和 2 m 间距（4 m 足印、50% 重叠）保证。

## 4. 验收

1. 航点全部完成：6/6 轮；
2. 覆盖 ≥90%：6/6 轮均为 **100%**；
3. 真实 cone finding：6/6 轮；
4. 无 abort/显著碰撞：6/6 轮；
5. 场景未改动，未使用物体坐标；
6. 全仓测试 **385 passed / 2 skipped**。

## 5. 边界

- 仅 cone；orange 区域扩展未做（4×4 orange 基线已完成 3/3）；
- 代理目标、静态目标；非人员检测；
- 单目标；无移动目标/多目标；
- 搜索区域仍为现有场景的开放区域，不是强遮挡/多房间；
- 样本 3+3，不能外推为全场景稳定。

## 6. 复现

```bash
scripts/bringup.sh with_arbiter:=true with_down_camera:=true \
  camera_rate_hz:=2.5 map_extent_m:=12.0
python3 scripts/flight_supervisor.py --ros-args -p timeout_s:=10.0 -p arm_grace_s:=8.0 &

scripts/run_sar_baseline.sh area6 3
scripts/run_sar_baseline.sh area8 3
```

证据目录：`logs/stability/sar_area_20261206_final/`
（`summary.txt` + `area6_run1..3/` + `area8_run1..3/`）。
