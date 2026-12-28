# 人员记录时限和目标时间戳验证 · 2026-12-28

本轮使用 17 轮已完成的 SITL 搜索日志和本机 ROS 2 回环。没有重新起飞、修改 UE4 或调用远端推理。**主动接近和普通人员任务保留 2 秒默认值。仅显式声明静态假人的被动搜索允许 2.5 秒。** 这项调整减少复核结束后丢失记录的机会，推理本身的耗时没有改变。

## 时间花在哪里

以下为[上轮飞行](VERIFICATION_20261228_EDGE.md)每条人员轨迹首次通过复核的帧。起点是相机发布的 ROS 图像时间戳，终点是本机感知记录器收到消息的时间。检测耗时包含配对、排队与 DINO 调用，复核段还含发布和传输。表内单位为秒。

| 场景 | 帧序号 | 至检测输出 | 其中 DINO 调用 | 检测输出至人员消息 | 总计 |
|---|---:|---:|---:|---:|---:|
| A1 | 117 | 0.411 | 0.155 | 1.489 | 1.900 |
| C1 | 118 | 0.405 | 0.166 | 1.415 | 1.820 |
| D1 | 109 | 0.415 | 0.173 | 1.642 | 2.057 |

D1 的 Qwen 日志耗时 1.638 秒。旧规则实际记录的是第 110 帧。按新设置回放可在第 109 帧记录 (0.77, 9.40) m。前视相机约 2.5 Hz，按最慢样例 2.057 秒增加一个采样周期 0.4 秒，取整到 2.5 秒。依据只有三个近期正例，适用范围限静态模型。

## 两条路径

- [检测节点](../ros2_px4_ws/src/perception/perception/victim_detector.py)原先以图像时间减同帧轨迹时间，导致 `/perception/best_meta.age_s` 常为 0。现在用发布时的 ROS 时间减图像时间，并记录精确的 `stamp_ns`。
- [任务执行器](../ros2_px4_ws/src/mission/mission/task_executor.py)在接收 `/perception/best` 时用该消息的时间戳独立计算年龄，拒绝缺失、未来或过期的时间戳。跨话题元数据仅在纳秒时间戳一致时用于补充报告。上游若将采集时间改写为发送时间，接收端无法还原原始延迟。
- [静态模型示例](../examples/tasks/sar_static_mannequin.json)在搜索步骤中设置 `record_people: true`、`static_mannequin: true`，目标为 `person/mannequin`。校验禁止将这项设置用于单目标接近或普通人员。该步骤只读 `/perception/people`，仍要求当前搜索内的同帧相机位姿、三帧命中、正向语义复核和区域判定。结束后不再补记。静态属性由任务指定，系统没有自动判断运动状态。
- 搜索计划记录 `static_mannequin`，人员确认事件记录 `record_max_age_s`。旧报告保持原有评估口径。本轮未改变模型、提示词、控制频率、飞行限制或心跳监督。

## 回放与压力测试

样本来自 12 月 26 日的 8 轮遮挡对照和 4 轮换布局盲测，以及 12 月 28 日的 5 轮复飞和盲测。排除两轮未完成飞行。共 9 轮有目标，8 轮空区。用原规则回放时，17 轮的区内首次记录帧号与原报告一致。保留所有帧时两种规则均记录到 7 轮，空区均无误报，仅 D1 首次记录提前一帧。此前两轮没有可用的人员确认，调整时限无法恢复。

压力测试仅保留每条轨迹首次通过复核的人员消息，屏蔽后续重复出现，再对所有消息的到达时间统一加延迟。保留原始图像时间戳、复核结果和搜索结束时间。该方法模拟复核后只有一次记录机会，不能说明单帧检测可以替代多帧跟踪，也未模拟模型重新推理或消息乱序。

| 额外延迟 | 原 2 秒保留数 | 静态 2.5 秒保留数 |
|---:|---:|---:|
| 0 ms | 6/7 | 7/7 |
| 200 ms | 4/7 | 7/7 |
| 400 ms | 1/7 | 7/7 |
| 600 ms | 0/7 | 6/7 |
| 1000 ms | 0/7 | 0/7 |

本机 ROS 域 79 仅使用合成消息和模拟时钟。1.819 秒可刷新主动接近位置，2.057 秒仅能写入静态记录，2.501 秒两条路径均拒绝。没有向 PX4 发布控制消息。未验证新窗口在新飞行中的表现，也未对精简提示词做远端测量。

## 本地复现

在仓库根目录执行以下命令。回放只读取本地消息和任务报告，不需要图片、推理服务或 UE4。输出的 `first_only_delay_sweep` 每个延迟键对应原规则和新规则两个计数。

```bash
out=logs/sar_latency_20261228
python3 -B scripts/replay_people_latency.py \
  logs/sar_edge_20261228/{A1,C1,D1,C2,D2} \
  logs/sar_blind_20261226/{A1,A2,B1,B2} \
  logs/sar_occlusion_20261226/{Target,Empty}{2,3,5,6} | cmp - "$out/all.jsonl"
source scripts/env.sh
ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 timeout 20 python3 -B "$out/ros_age.py"
python3 -B -m pytest -p no:cacheprovider -q -rs ros2_px4_ws/src scripts/test_{flight_supervisor,sar_audit}.py
PYTHONNOUSERSITE=1 python3 -B -m pytest -p no:cacheprovider -q -rs ros2_px4_ws/src scripts/test_{flight_supervisor,sar_audit}.py
```

默认环境 492 项通过，2 项跳过。系统 Python 环境 493 项通过，1 项跳过。两者均跳过版权头模板，默认环境额外跳过 NumPy 与 OpenCV 兼容性测试。历史评估结果逐字节一致。上轮飞行时使用的代码快照保留在 `logs/sar_latency_20261228/baseline/`。
