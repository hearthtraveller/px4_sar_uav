# P3：SAR 搜索基线（现有场景，不改景）

> 状态：已完成（2026-12-06，cone 3/3 + orange 3/3）
> 前提：检测/重捕获/多目标/A* 2.55–8 m 已完成；场景不改动。
> 目标物仍为场景内 `Cone_5` / `OrangeBall`，报告明确“代理目标，非人员检测”。

## 1. 目标

在**不改 UE/AirSim 场景**的前提下，建立可重复的 SAR 搜索基线：

```text
takeoff 2 m
→ 4×4 m 矩形搜索（下视相机覆盖率）
→ 前视 DINO + Qwen 检测 cone/orange
→ target_confirmed → finding 落盘
→ 360° scan（40 s）
→ hover → land
```

验证搜索、覆盖、发现、报告四条链路，不追求人员检测/移动目标。

## 2. 场景与任务

- 现有场景，不新增/移动物体，不 spawn/destroy；
- 目标：
  - cone 在西北方向约 43 m；
  - orange 在东北方向约 43 m；
- 搜索区域：
  - cone：中心 `(-8, +8)`，4×4 m，spacing 2 m；
  - orange：中心 `(+8, +8)`，4×4 m，spacing 2 m；
- 高度 2 m；速度 ≤0.4 m/s；geofence 50 m；
- 下视相机 `Down` + `coverage_monitor`；
- 前视检测器 `victim_detector(dino)` + Qwen 复核；
- scan：40 s，step 45°，dwell 3 s；
- 任务 `acquire_target=false`（SAR 只发现/记录，不接近），
  但保留 `hold_on_target=true` 以记录 finding（搜索会短暂停顿 5 s）。

## 3. 验收（已完成）

- cone **3/3**、orange **3/3**；
- 每轮搜索 6/6 航点、下视 coverage **64/64（100%）**；
- 每轮真实代理目标 finding + revisit，`logs/findings/` 持久化；
- 无 abort / 显著碰撞；
- 报告含 coverage/findings/heatmap；
- 场景未改动，未使用物体坐标。

失败轮次与修复见 [VERIFICATION_20261206_SAR.md](VERIFICATION_20261206_SAR.md)：
假目标高度门、跨 step 身份、search timeout、空 best_label。

## 4. 非目标

- 人员检测；
- 真实移动目标；
- 多目标同时搜索/选择；
- >8 m 搜索区域或场景扩展；
- 真机。

## 5. 失败处理

- 覆盖率低：先检查下视相机/`coverage_monitor` 是否启动、点数是否正常；
- 未发现目标：看 `/perception/health`、Qwen 拒绝原因、scan 朝向；
- 碰撞/abort：保留报告，按现有安全链收尾；
- 不用场景物体坐标作弊，不通过改场景制造成功。

## 6. 证据

- 计划：本文件；
- 报告：`logs/tasks/report_*.jsonl`；
- 覆盖：`logs/coverage/coverage_*.png` 与报告 `coverage`；
- findings：`logs/findings/`；
- 最终证据页：`docs/VERIFICATION_20261206_SAR.md`。
