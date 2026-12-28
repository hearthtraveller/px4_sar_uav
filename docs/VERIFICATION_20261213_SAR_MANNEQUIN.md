# UE4 人体模型与彩色图、深度图对齐验证

2026-12-13，在独立的 Blocks 工程副本上做了四组固定机位实验。使用同一组 `person` 检测框回放，四个模型实例的水平定位误差从 0.151–0.191 m 降至 0.073–0.074 m。每张地图只采集一个视角，重复使用相同模型与两个位置。实验没有经过 ROS 跟踪、PX4 飞行或真实人员测试。

## 工程与备份

- 原工程为 `E:\AirSim-1.8.1-windows\Unreal\Environments\Blocks`。操作前备份到仓库本地 `archive/ue4/Blocks_20261213_132300/Blocks.zip`。备份含源码、配置、地图、插件和编译文件，排除缓存、中间产物、Saved、版本库与 IDE 目录。备份针对已保存文件，未保存的编辑器内存状态不在其中。
- 同目录 `manifest.sha256` 共 1,546 项。归档后逐文件核对，全部实验结束后再次核对原工程，变更 0 项。保留原工程现有运行实例、场景设置和默认地图。
- 解压到全新目录 `E:\UEprojects\SAR_Blocks_20261213`。副本的 `Blocks.uproject` 启用 PythonScriptPlugin、EditorScriptingUtilities。将本机 UE 4.27 的 `Templates/TemplateResources/High/Mannequin/Content` 复制到副本的 `Content/Mannequin`。模板资产及地图仅在本地使用。
- 新地图在副本的 `Content/SAR`，打开副本仍默认进入原模板地图。通过 File → Open Level 选择实验地图。四张地图保存后重新加载并核对模型数量、网格和位置。复核表为副本根目录的 `sar_layout_check.json`，渲染产物为 `Saved/SARPreviews`。
- 恢复时可将 ZIP 解压到新目录并在该目录用 `sha256sum -c /原路径/manifest.sha256` 核验。当前原工程无需恢复。

## 区域与评价

沿用原图 PlayerStart 的水平原点，单位米，东为 UE +Y，北为 UE +X。6×6 m 评价区为东向 [-3, 3]、北向 [5, 11]，包含边界。模型脚下地面高为 UE Z=100 cm。固定相机距地面 2.5 m，水平视场 90°，朝北俯视 10°。图像来自未保存的临时 SceneCapture2D，彩色和深度分别在两次离屏渲染中导出，仅适用于静止场景。

| 地图 | 模型位置（东，北） | DINO 候选 | Qwen 通过 | 区内 / 区外 | 水平误差（m，修正后） |
|---|---|---:|---:|---:|---:|
| SAR_Empty | 无 | 1 | 0 | 0 / 0 | — |
| SAR_Inside | (0, 8) | 1 | 1 | 1 / 0 | 0.073 |
| SAR_Outside | (5, 8) | 1 | 1 | 0 / 1 | 0.074 |
| SAR_Mixed | (0, 8)、(5, 8) | 2 | 2 | 1 / 1 | 0.073、0.074 |

表中提示词为 `person`。Grounding DINO Tiny 的框阈值为 0.4，文本阈值为 0.25。逐个裁剪送 Qwen3-VL-8B-Instruct，要求 match 为真且置信度 ≥0.5。空区左边缘出现 0.429 分的候选，复核未通过。推理阶段没有输入场景模型坐标。评估端在预测后按置信度顺序依次匹配 1 m 内最近的未匹配参考点。另用 `mannequin` 在相同四张图复核，计数一致，深度法水平误差 0.072–0.075 m。两组结果共用图像，请分开引用。

## 几何与证据边界

1. 原场景 Drone1 相机 0 实测约 89.90° 水平视场。彩色图 1280×720，深度图 640×480。对同光心、同水平视场、方形像素的相机，横纵焦距缩放都取宽度比。此处应使用 `u_d = 0.5 u`、`v_d = 0.5 v + 60`。旧纵向拉伸 `v_d = 2 v / 3` 在上下边缘偏差达 60 个深度像素。该公式不适用于异光心或不同水平视场的相机。
2. 原场景取三组同视角 AirSim 帧。每帧有 827 个满足条件的深度边缘像素，全部位于上半幅。把彩色图缩至 640×360，以彩色边缘 2 像素内的深度边缘比例为指标，旧映射为 83.68%–83.80%，修正后为 100%。此指标只衡量所选边缘的接近程度。新地图混合场景含下半幅 215 个边缘样本，全图该指标由 41.29% 提升至 78.97%。
3. 固定图像有两种定位结果。彩色图用框底部中点射线与已知水平地面求交，误差 0.171–0.182 m。深度法用 UE4 SceneDepth 红通道（厘米），按投影后的框取深度主峰，结合框中心和已知相机位姿反投影。两种深度映射固定使用相同的框、姿态及主峰参数。实际飞行还受姿态、时间同步、遮挡和定位漂移影响。
4. 新投影已用于感知节点的颜色掩码、框主峰、中心采样和 Qwen 复核框，三个单独取帧脚本也同步修改。未修改飞控逻辑。后续已完成[锥桶回归和模型仿真](VERIFICATION_20261213_SAR_ROS.md)，橙球仍沿用旧版感知的历史结果。

## 复现

在 WSL 仓库根目录执行。静态深度回放只需本地结果与系统 Python 依赖。默认用户环境中 NumPy 2.x 与系统 OpenCV 不兼容，下面两个命令用系统依赖执行。

```bash
source scripts/env.sh
project=/mnt/e/UEprojects/SAR_Blocks_20261213
logs=logs/rgbd_20261213
PYTHONNOUSERSITE=1 python3 scripts/check_rgbd_alignment.py "$logs"/front_*.npz
PYTHONNOUSERSITE=1 python3 scripts/eval_sar_depth.py "$project" "$logs/preview_results.jsonl"
```

已有 `preview_results.jsonl`（彩色）、`preview_depth.jsonl`（深度）及 `SARPreviews/` 本地存档。要重新推理，在项目 DINO 与 Qwen 隧道可用时执行以下命令。新结果用独立文件保存。

```bash
python3 scripts/eval_sar_previews.py "$project" > "$logs/recheck_$(date +%s).jsonl"
```

从新备份重建时，先按上述方式准备名称以 `SAR_Blocks_` 开头的新副本，复制 `scripts/ue4/` 下两个 Python 文件至副本根目录。以下在 Windows PowerShell 运行，路径指向新副本。已生成关卡时构建脚本会拒绝覆盖，导出脚本会跳过已有画面。重新布置后请使用新的输出目录，避免新旧画面混用。

```powershell
$ue = 'E:\Program Files\UE_4.27\Engine\Binaries\Win64\UE4Editor-Cmd.exe'
$dir = 'E:\UEprojects\SAR_Blocks_20261213'
& $ue "$dir\Blocks.uproject" -run=pythonscript "-script=$dir\build_sar_levels.py" -nullrhi -unattended -nop4 -nosound
& $ue "$dir\Blocks.uproject" "-ExecutePythonScript=$dir\capture_sar_levels.py" -RenderOffscreen -d3d11 -unattended -nop4 -nosound
```

本次精简命令模式创建渲染相机时出现访问冲突，已切换到完整编辑器的离屏执行入口。构建地图仍使用精简模式。临时 SSH 隧道和副本编辑器均已退出。
