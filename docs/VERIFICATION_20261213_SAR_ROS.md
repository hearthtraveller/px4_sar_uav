# ROS 2 多目标记录与 UE4 区域搜索仿真

2026-12-13，使用 PX4 SITL 和 [Blocks 副本](VERIFICATION_20261213_SAR_MANNEQUIN.md) 各飞行一次混合场景和原图锥桶基线。两次均完成任务、降落并上锁。**混合场景保存了 1 个区内人体模型，搜索开始后新发现 0 个。** 起飞前相机就能看到两个模型。地面覆盖率只表示下视网格覆盖。

## 飞行记录

| 任务 | 到达航点 | 地面覆盖 | 搜索阶段区内 / 区外确认 | 区内新增 | 结果 |
|---|---:|---:|---:|---:|---|
| [SAR_Mixed 人体模型](../examples/tasks/sar_mannequin_area6.json) | 6/6 | 144/144 | 1 / 3 | 0 | 完成 |
| [原图锥桶回归](../examples/tasks/sar_baseline_cone.json) | 6/6 | 64/64 | 0 / 1 | 0 | 完成 |

- 混合场景搜索区为东向 [-3, 3] m、北向 [5, 11] m，任务高度 3.5 m REL，速度上限 0.6 m/s，起始观察 6 s。相机采样频率为 2.5 Hz。搜索阶段接收有效帧 244，拒绝 1 帧。第 223 帧同时确认区内和区外目标。
- 区内轨迹 1 首次确认坐标为 (0.00, 7.98) m。对照地图设计点 (0, 8) m，单次水平差为 0.02 m。发现物 #1 更新后为 (-0.02, 7.98) m。推理与控制只使用相机、深度和位姿，设计坐标仅用于离线比对。单点结果不能外推为系统定位精度。
- 区外模型位于 (5, 8) m。轨迹 2、6、14 的确认点分别距边界 2.02、1.90、2.07 m，均未写入发现物。三个轨迹编号对应同一个场景模型。
- 锥桶搜索确认点为 (-34.27, 32.75) m，距边界 33.27 m，落在[历史 4×4 m 锥桶结果](VERIFICATION_20261213_SAR_EVALUATION.md)的范围内。随后扫描阶段再次确认，未计入搜索。此次仅复跑锥桶一次，未复跑橙球。
- 两项任务沿用仿真配置 `allow_forward_only_unknown=true`，部分时段侧向净空未知。这些数据无法验证全向避障。没有连接实机。

### 首次确认的复核

原始报告 `logs/tasks/report_20261213-134336-711.md` 按首次创建发现物 ID 统计，显示区内首次确认 1。复核时按帧序号和轨迹编号关联 `mixed/perception.log`，逐一核对标签和坐标。用图像时间戳加观测年龄，再减去确认事件与搜索计划的时间差，估算搜索起点。轨迹 1 和 2 均在搜索前约 91.16 s 开始跟踪。

原始文件保留。请使用 `logs/sar_ros_20261213/mixed/reviewed.md` 引用新增数。今后的任务直接写入 `tracked_before_search`。带轨迹编号但缺少历史信息的观测不计入新增。轨迹超时后可能分配新编号，仍需对照标注识别重复目标。

```bash
python3 -B logs/sar_ros_20261213/mixed/review.py
python3 -B ros2_px4_ws/src/mission/mission/report.py logs/sar_ros_20261213/mixed/reviewed.jsonl
python3 -B scripts/evaluate_sar.py logs/sar_ros_20261213/mixed/reviewed.jsonl --reference 1 1 0 8
python3 -B scripts/evaluate_sar.py logs/tasks/report_20261213-134717-979.jsonl
```

上述日志及本次专用复核脚本仅存本机。原始发现物为 `logs/findings/findings_20261213-134336-711.json`，两张覆盖图为 `logs/coverage/coverage_20261213-134344.png` 和 `logs/coverage/coverage_20261213-134727.png`。

## 感知与任务配置

实测地面视角下，使用 `person` 提示词时 Qwen 拒绝区内模型，理由是画面中是人形模型。仿真飞行改用 `mannequin`，明确标记代理目标。不能据此推断真实人员检出率。

1. ROS 检测器在 `/perception/people` 发布每帧的多目标列表，保留原有单目标接口。轨迹默认累计命中 3 次后做 Qwen 复核，超时 4 s 后重新关联。记录要求当前帧有深度定位、语义匹配且复核置信度至少 0.5。跳过复核或服务异常的目标不进入列表。
2. 搜索步骤显式设置 `record_people=true`，目标类型为 `person`，标签与检测提示词一致。只记录观测，禁用单目标接近。任务层要求地图坐标、相机位姿、帧时间递增、搜索开始后采集且默认不超过 2 s。区内按标签和位置合并，同帧不同目标分开保存。区外仅报告每条轨迹首次确认。混合场景启用 `--proxy-target --merge-revisits`。
3. 飞行后补充了提示词校验、明确的语义复核标志、搜索前轨迹标志和相机俯仰角解析。使用飞行日志中 health 记录的唯一提示词补足旧帧的标签列表，离线重放得到同样的 244 个有效帧、1 个拒绝帧和 4 次确认。最终版本另做了下述 ROS 回放，未再次飞行。

## 四组静态 ROS 回放

使用 [静态实验](VERIFICATION_20261213_SAR_MANNEQUIN.md) 中每组的同一对 RGB-D 图像重复 5 次，通过独立 ROS 话题发送图像、深度和相机位姿。采用合成时间戳，场景间隔超过轨迹有效期。检测使用 Grounding DINO Tiny 和 Qwen3-VL-8B-Instruct。20 帧全部符合断言，前两帧不输出确认目标，第 3 至 5 帧轨迹编号稳定。

| 地图 | 区内记录 | 区外轨迹 | 仅把统计东边界改为 7 m 后的区内记录 |
|---|---:|---:|---:|
| SAR_Empty | 0 | 0 | 0 |
| SAR_Inside | 1 | 0 | 1 |
| SAR_Outside | 0 | 1 | 1 |
| SAR_Mixed | 1 | 1 | 2 |

该测试检验消息配对、跟踪、过滤与同帧多目标记录。四张静态图无法验证移动人员、遮挡后身份恢复或实时推理延迟。保持本地推理服务转发可用后，在仓库根目录执行以下命令。

```bash
source scripts/env.sh
ROS_DOMAIN_ID=62 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 \
  python3 -B scripts/replay_sar_people.py logs/rgbd_20261213/SARPreviews
```

回放记录保存在 `logs/sar_ros_20261213/replay_final.jsonl`。默认环境单测 427 通过、2 跳过。仅用系统 Python 依赖时 428 通过、1 跳过。两者均跳过已有版权模板测试，默认环境另因 NumPy 与 OpenCV 不兼容跳过一项。

## 环境与后续验证

独立工程 `E:/UEprojects/SAR_Blocks_20261213` 使用新增的 `sar_sitl_61.json`，AirSim API 端口 45061，PX4 模拟器 TCP 端口 4561，DDS 端口 8891，ROS 域 61。两次飞行结束后均确认已上锁，关闭本轮独立游戏、SITL、ROS 节点和临时隧道。保留原编辑器和服务端。原工程备份清单中的 1,546 个文件再次校验全部一致。

下一步优先在地图副本设计起飞时不可见、搜索途中才进入视野的固定代理目标，配对空区对照并重复试验。分别记录首次可见时刻、首次确认时刻、漏检和区外误记。
