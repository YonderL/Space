---
title: 具身机器人排行榜与 RSI 泛化实验
description: RoboTwin 2.0 C2R、VLABench 与具身递归自改进的评测记录。
outline: [2, 2]
---

# 具身机器人排行榜与 RSI 泛化实验

这里汇总 RoboDojo Sim 方法在 **RoboTwin 2.0 Clean→Random** 和 **VLABench** 上公开报告的表现，以及机器人 **递归自改进（RSI）** 的泛化实验。策略榜复核至 2026-11-27，Agent 榜至 2026-11-30，RSI 文献整理至 2026-12-03。

[跨基准排行榜 PDF](./research-assets/embodied-rsi/robodojo-cross-benchmark.pdf) · [Agent 专榜 PDF](./research-assets/embodied-rsi/robotwin-vlabench-agent-leaderboards.pdf) · [RSI 泛化统计 PDF](./research-assets/embodied-rsi/embodied-rsi-generalization.pdf)

## RoboTwin 2.0 C2R 策略榜

在 clean 场景训练，随后在全部 50 项任务的随机场景上评测。名次按 C2R 成功率排序，各方法的示范数、输入和评测回合以来源为准。方法标签沿用 RoboDojo 的公示类型，并补充论文中的几何机制。参数量标为主干或组件时，数值只覆盖该部分。

[RoboDojo Sim 官方榜](https://robodojo-benchmark.com/leaderboard?bench=sim) · [RoboTwin 官方榜](https://robotwin-platform.github.io/leaderboard.html) · [下载完整跨基准 CSV](./research-assets/embodied-rsi/robodojo-cross-benchmark.csv)


|排名|方法|方法类型|参数量（口径）|C2R %|C2C %|来源范围|设置|依据|
|--:|---|---|---|--:|--:|---|---|---|
|1|Motubrain 2.0|WAM · 3D 条件|20B|**83.16**|91.42|RoboDojo Sim 主榜|四步 DMD；作者报告视觉输入仅为多视角 RGB，11 月 26 日榜单标记深度|[作者 §8.2 表 14](https://www.motubrain.cn/assets/motubrain-2-tech-report.pdf) · [榜单](https://robotwin-platform.github.io/data/robotwin_leaderboard.json)|
|2|GE-Act 2.0|WAM †|5.79B（三模块合计，不含 CoAE）|**81.48**|88.54|论文方法／榜单登记名见注¹|作者·每任务 50 条 clean 示范，100 回合/条件|[论文表 3](https://arxiv.org/html/2609.05588v3#A1.T3) · [规模](https://arxiv.org/html/2609.05588v3#A2.T6) · [榜单](https://robotwin-platform.github.io/leaderboard.html)|
|3|Awomo-0.5|WAM|4B 图像主干＋4B VLM|**76.00**|86.80|RoboDojo Sim 主榜|作者·0.5I |[来源](https://awomo-westlakedi.github.io/Awomo-0.5-page/assets/awomo-0.5-report.pdf)|
|4|PrismWAM*|深度序列 WAM †|15B|**75.50**|91.84|扩展几何方法|官方·多任务 深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2610.26564)|
|5|SANA-Robot|WAM|4.5B|**73.30**|91.80|RoboDojo Sim 主榜|作者·AR |[来源](https://arxiv.org/html/2611.28943) · [规模](https://nvlabs.github.io/Sana/Robot/)|
|6|MWA-Phoenix|WAM · 几何潜变量|7.103B（含视觉编码器）|**72.42**|86.54|扩展几何方法|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2611.24938)|
|7|EWAM|WAM|5.00B 视频＋2.44B VLM，另有动作专家|**72.08**|82.16|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://github.com/Wanghao00pro/EWAM)|
|8|InternW0-Δ|WAM · 4D 蒸馏|5B 视频＋2B VLM，另有 ActionDiT|**71.90**|90.00|RoboDojo Sim 主榜|作者·每任务15回合 |[来源](https://arxiv.org/html/2609.31394)|
|9|Foresight Forcing|几何潜变量 WAM †|4B 图像主干|**67.06**|87.84|扩展几何方法|作者·表4 |[来源](https://arxiv.org/pdf/2611.30963)|
|10|PrismWAM|深度序列 WAM †|约 6B|**53.16**|87.98|扩展几何方法|官方·多任务 深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2610.26564)|
|11|E0.5|3D 原生 WAM †|2.32B|**50.09**|89.90|扩展几何方法|作者·3D预测 |[来源](https://www.x-era.ai/e05/index.html)|
|12|OpenWAM-α|WAM|约 6B（视频＋动作网络）|**48.70**|89.40|RoboDojo Sim 主榜|作者·Clean2Random checkpoint |[来源](https://github.com/OpenWAM-Official/OpenWAM/blob/main/benchmarks/robotwin/README.md) · [规模](https://arxiv.org/html/2611.02474v1)|
|13|GAM|3D 动作策略 †|总量未核实|**47.62**|62.96|扩展几何方法|作者·单任务·邻近3D策略 |[来源](https://arxiv.org/html/2609.23863) · [规模](https://github.com/GehaoZhang6/Grounded-Action-Model)|
|14|Pi-05|VLA|约 3.6B（基础权重）|**46.00**|70.66|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://huggingface.co/api/models/lerobot/pi05_base)|
|15|4D-WAM|WAM · 4D 监督 †|约 5B（推理 DiT）|**41.80**|81.50|扩展几何方法|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2608.08023) · [配置](https://huggingface.co/docs/lerobot/main/lingbot_va)|
|16|VLAct|VLA|4B VLM 主干|**41.50**|80.50|RoboDojo Sim 主榜|作者·OFT |[来源](https://arxiv.org/html/2608.27550v1)|
|17|OLA-Geo|结构待核实 †|总量未核实|**33.64**|82.96|扩展几何方法|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://robotwin-platform.github.io/leaderboard)|
|18|ABot-M0|VLA · 可选几何|4B VLM＋0.16B 动作专家|**30.36**|57.40|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2602.11236)|
|19|MVG-WAM|3D 条件 WAM †|总量未核实|**29.20**|72.60|扩展几何方法|作者·表III |[来源](https://arxiv.org/html/2609.37793)|
|20|Spatial Forcing|VLA · 3D 监督|π₀.₅ 基础模型约 3.6B|**26.74**|77.18|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://github.com/XPolicyLab/XPolicyLab/blob/main/policy/Spatial_Forcing/deploy.yml) · [配置](https://huggingface.co/api/models/lerobot/pi05_base)|
|21|X-WAM|WAM · 4D RGB-D|5B 视频主干|**25.84**|69.98|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2604.26694v1)|
|22|X-VLA|VLA|0.9B|**20.95**|67.96|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2510.10274v1)|
|23|GROOT-N1.7|VLA|3B|**20.70**|43.60|RoboDojo Sim 主榜|论文基线 |[来源](https://arxiv.org/html/2606.17846v1) · [规模](https://huggingface.co/nvidia/GR00T-N1.7-3B)|
|24|Xiaomi-Robotics-0|VLA|4.7B|**18.22**|62.86|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://robotics.xiaomi.com/xiaomi-robotics-0.html)|
|25|Pi-0|VLA|约 3.3B|**16.34**|46.42|RoboDojo Sim 主榜|官方·单任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://www.physicalintelligence.company/download/pi0.pdf)|
|26|EventVLA|VLA|4B VLM 主干|**15.74**|65.58|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2606.20092v1)|
|27|ViewDreamer WAM|WAM · 跨视角监督 †|5B 视频主干＋86.8M 跨视角模块|**14.80**|83.80|扩展几何方法|作者·表4 |[来源](https://arxiv.org/html/2611.26981v1)|
|28|RDT|VLA|1.2B 动作模型|**13.72**|34.50|RoboDojo Sim 主榜|官方·单任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2410.07864)|
|29|GalaxeaVLA（官网未细分版本）|VLA †|3B 级（默认基座）|**12.72**|62.72|系列映射|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://github.com/XPolicyLab/XPolicyLab/blob/main/policy/GalaxeaVLA/README.md)|
|30|AHA-WAM|WAM|7.23B|**3.20**|64.32|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://serene-sivy.github.io/aha-wam/static/aha-wam.pdf)|
|31|StarVLA|VLA|3B（C2R 第三方标注）|**3.16**|46.52|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://www.lmms-lab.com/posts/neo_vla/) · [配置](https://arxiv.org/html/2604.21924v1)|
|32|Fast-WAM|WAM|6B 视频＋动作网络|**1.92**|77.76|RoboDojo Sim 主榜|官方·多任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/html/2603.16666v1) · [配置](https://arxiv.org/html/2611.08156v1)|
|33|ACT (Single Task)|IL|约 80M（原版参考）|**1.74**|29.74|RoboDojo Sim 主榜|官方·单任务 无需观测深度|[来源](https://robotwin-platform.github.io/data/robotwin_leaderboard.json) · [规模](https://arxiv.org/pdf/2304.13705)|

**成绩归属。** Motubrain 2.0 的 C2R **83.16%** 与 VLABench **67.08%** 来自 **20B WAM (DMD)**。GE-Act 2.0 论文报告 C2R **81.48%**，RoboTwin 榜单用 GO-3 Nano Preview 登记同一组数值。这里按实际评测的策略归属。 [Motubrain 表 14、20](https://www.motubrain.cn/assets/motubrain-2-tech-report.pdf) · [GE-Act 2.0 表 3](https://arxiv.org/html/2609.05588v3#A1.T3) · [提交适配器](https://github.com/XPolicyLab/XPolicyLab/blob/main/policy/GO_3_Nano_preview/README.md)

::: details RoboDojo Sim 快照 · 方法类型索引（75 项）

| RoboDojo 名次 | 方法 | 类型 | 参数量 |
| --- | --- | --- | --- |
| 1 | WALL-OSS-1.0-lite | VLA | — |
| 2 | Motubrain 2.0 | WAM | 20B |
| 3 | VPP2 | WAM | — |
| 4 | Bagel-Robotics-1 | WAM | — |
| 5 | Era0-Preview | VLA | — |
| 6 | Awomo-0.5 | WAM | 4B 图像主干＋4B VLM |
| 7 | SANA-Robot | WAM | 4.5B |
| 8 | Simate-beta | VLA | — |
| 9 | Rex-M1 Preview | VLA | — |
| 10 | HWM-0 Preview | VLM + WAM | — |
| 11 | VPP2-Preview | WAM | — |
| 12 | InternW0-Δ | WAM | 5B 视频＋2B VLM，另有 ActionDiT |
| 13 | Liber-0 Preview | VLM + WAM | — |
| 14 | Liber-0 Lite | WAM | — |
| 15 | DM0.5 | VLA | — |
| 16 | Meituan-Robotics-0 | VLA | — |
| 17 | ME-Brain-1.0 | VLA + WAM | — |
| 18 | GalaxeaVLA (G0.5) | VLA | — |
| 19 | Xiaomi-Robotics-1 | VLA | 5.1B |
| 20 | MachEmbodied-U0 | WAM | — |
| 21 | OpenWAM-α | WAM | 约 6B（视频＋动作网络） |
| 22 | EWAM | WAM | 5.00B 视频＋2.44B VLM，另有动作专家 |
| 23 | HWM-CogWAM | WAM | — |
| 24 | Hy-Embodied-0.5-VLA | VLA | — |
| 25 | KinRT | VLA | — |
| 26 | SimpleMemVLA | VLA | — |
| 27 | Spatial Forcing | VLA | π₀.₅ 基础模型约 3.6B |
| 28 | Pi-05 | VLA | 约 3.6B（基础权重） |
| 29 | InternVLA-A1.5 | VLA | — |
| 30 | StarVLA-PI_v3 | VLA | — |
| 31 | VLAct | VLA | 4B VLM 主干 |
| 32 | X-VLA | VLA | 0.9B |
| 33 | MolmoAct2 | VLA | — |
| 34 | StarVLA-GR00T | VLA | — |
| 35 | StarVLA-OFT | VLA | — |
| 36 | X-WAM | WAM | 5B 视频主干 |
| 37 | Xiaomi-Robotics-0 | VLA | 4.7B |
| 38 | StarVLA | VLA | 3B（C2R 第三方标注） |
| 39 | GigaWorld-Policy-0 | WAM | — |
| 40 | GalaxeaVLA (G0) | VLA | — |
| 41 | LingBot-VLA | VLA | — |
| 42 | EventVLA | VLA | 4B VLM 主干 |
| 43 | AHA-WAM | WAM | 7.23B |
| 44 | ABot-M0 | VLA | 4B VLM＋0.16B 动作专家 |
| 45 | Fast-WAM | WAM | 6B 视频＋动作网络 |
| 46 | Pi-0 | VLA | 约 3.3B |
| 47 | GROOT-N1.7 | VLA | 3B |
| 48 | InternVLA-A1 | VLA | — |
| 49 | SmolVLA (Single Task) | VLA | 0.45B |
| 50 | LDA-1B | WAM | — |
| 51 | ACT (Single Task) | IL | 约 80M（原版参考） |
| 52 | GO-1 | VLA | — |
| 53 | H-RDT | VLA | — |
| 54 | RDT | VLA | 1.2B 动作模型 |
| 55 | DM0 | VLA | — |
| 56 | Dexora-1B | VLA | — |
| 57 | A1 | VLA | 7B VLM 主干 |
| 58 | Spirit v1.5 | VLA | — |
| 59 | TinyVLA | VLA | — |
| 60 | OpenVLA-OFT | VLA | 7B 级 |
| — | WorldScape-R²SI | Agent + WAM | — |
| — | GPT-6-Astra | Agent | 未核实 |
| — | DeepSeek-Flash | Agent | — |
| — | GPT-5.5 | Agent | — |
| — | GO-3 Nano Preview | Agent + WAM | 总量未核实，VLM 为 2B |
| — | EmbodiedEvo | Agent | — |
| — | PhysicalRSI | Agent + VLA | — |
| — | HexaShell-Preview | Agent | — |
| — | PyRUA-Lean | Agent | — |
| — | Q0-Preview | Agent | — |
| — | SOLVE | Agent | — |
| — | Agent-as-Policy | Agent | — |
| — | SenseNova-RoboRSI | Agent + VLA | — |
| — | JoyAI-VL | Agent | — |
| — | Mibot-RUA | Agent | — |

:::


## VLABench 策略榜

本表采用论文的 **十任务、五赛道平均成功率**。五条赛道覆盖分布内、未见类别、常识、语义指令和未见纹理。[VLABench 项目](https://vlabench.github.io/)

|名次|方法|方法类型|参数量（口径）|Avg SR %|依据|
|--:|---|---|---|--:|---|
|1|Motubrain 2.0|WAM · 3D 条件|20B|**67.08**|[来源](https://www.motubrain.cn/assets/motubrain-2-tech-report.pdf)|
|2|Gnomon4D|4D WAM · 点运动 †|6.76B|**62.50**|[来源](https://arxiv.org/html/2611.02474) · [规模](https://arxiv.org/html/2611.02474v1)|
|3|Xiaomi-Robotics-1|VLA|5.1B|**59.10**|[来源](https://arxiv.org/html/2607.15330v2) · [规模](https://huggingface.co/XiaomiRobotics/Xiaomi-Robotics-1-VLABench)|
|4|OpenWAM-α|WAM|约 6B（视频＋动作网络）|**58.90**|[来源](https://github.com/OpenWAM-Official/OpenWAM/blob/main/benchmarks/vlabench/README.md) · [规模](https://arxiv.org/html/2611.02474v1)|
|5|UNITAS|4D WAM · 点轨迹 †|1.6945B|**56.20**|[来源](https://arxiv.org/html/2610.12099) · [规模](https://unitas-wam.github.io/assets/paper-20260928/UNITAS.pdf)|
|6|RynnVLA-Latent-4B|VLA · 3D 监督 †|5.04B|**51.90**|[表 7](https://arxiv.org/html/2610.34356)|
|7|Pi-05|VLA|约 3.6B（基础权重）|**48.10**|[来源](https://taoshuaiz.github.io/ERVLA/) · [规模](https://huggingface.co/api/models/lerobot/pi05_base)|
|8|RynnVLA-Latent-2B|VLA · 3D 监督 †|2.51B|**37.20**|[表 7](https://arxiv.org/html/2610.34356)|
|9|Pi-0|VLA|约 3.3B|**29.40**|[来源](https://huggingface.co/VLABench/pi0-primitive-10task) · [规模](https://www.physicalintelligence.company/download/pi0.pdf)|
|9|X-VLA|VLA|0.9B|**29.40**|[来源](https://arxiv.org/html/2610.12099) · [规模](https://arxiv.org/html/2510.10274v1)|

UNITAS 和 Gnomon4D 在本表都有可追溯成绩。PointWorld 和 PointWAM 也纳入过核查，两者在这两个目标协议下的闭环成绩尚未核实。 [UNITAS](https://arxiv.org/abs/2610.12099) · [Gnomon4D](https://arxiv.org/html/2611.02474) · [PointWorld](https://arxiv.org/abs/2601.03782) · [PointWAM](https://arxiv.org/abs/2610.02840)

## Agent 专榜

### RoboTwin 2.0

按每种方法的代表配置列出全 50 项任务的随机场景成绩。这里同时包含 clean 到 random 的迁移和零示范测试，回合数及可用经验见各行。曾在随机域开发、只做任务子集，或该训练条件尚未核实的结果放在补充表。

[下载 Agent CSV（含模型和参数量口径）](./research-assets/embodied-rsi/robotwin-vlabench-agent-leaderboards.csv)

| 名次 | 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | [Boundary-Aware Policy Learning](https://arxiv.org/html/2611.32238) | Agent + VLA | Claude Opus 5.5 | [2026.11](https://arxiv.org/abs/2611.32238) | **98.4%** | 492/500 | Clean 探索；2,699 条接触段示范微调 π0.5，覆盖 147 个子任务。 |
| 2 | [RoboScript](https://arxiv.org/pdf/2611.12885#page=8) | Agent | GPT-6.1 Sol | [2026.11](https://arxiv.org/abs/2611.12885) | **83.2%** | 416/500 | 每任务 1 条 clean 示范，在 clean 场景排练；冻结任务记忆后测试。 |
| 3 | [Embodied-Harness](https://arxiv.org/html/2611.27689#S3.T1) | Agent | GPT-6 Astra | [2026.11](https://arxiv.org/abs/2611.27689) | **82.4%** | 412/500 | 0 条任务示范；Actor 执行、Reflector 从交互经验更新操作指导。 |
| 4 | [X-Harness · Offline](https://arxiv.org/html/2611.34778#A7.T35) | Agent + VLA | Claude Opus 5.5 | [2026.11](https://arxiv.org/abs/2611.34778) | **80.9%** | 50 × ≥20 | 在 clean 演化并冻结策略代码；测试时由代码调用 π0.5 和运动工具。 |
| 5 | [RoboDawn · one-shot](https://robodawn.top/) | Agent | GPT-6 Astra | [2026.09](https://arxiv.org/abs/2609.22966) | **73.6%** | 368/500 | 每任务 1 条 clean 示范置入上下文；模型逐轮发出移动、旋转和夹爪命令。 |
| 6 | [Harness VLA](https://arxiv.org/html/2611.32238) | Agent + VLA | Claude Opus 5.5 | [2026.07](https://arxiv.org/abs/2607.08448) | **72.0%** | 360/500 | Boundary-Aware 作者复测；使用 clean 探索记忆及 LingBot-VLA。 |
| 7 | [ORA](https://arxiv.org/html/2611.32238) | Agent | Claude Opus 5.5 | [2026.10](https://haoailab.com/blogs/ora/) | **70.0%** | 350/500 | Boundary-Aware 作者复测；预设感知与运动工具，无任务探索及记忆。 |
| 8 | [PyRUA-Lean](https://dagroup-pku.github.io/PyRUA-Lean/docs/robots/robotwin/) | Agent + VLA | GPT-6 Astra | [2026.10](https://arxiv.org/abs/2610.01939) | **69.2%** | 173/250 | RPent 随机场景；生成 Python 控制代码，可选调用冻结的 LingBot-VLA。 |
| 9 | [AGP](https://arxiv.org/html/2611.32238) | Agent | Claude Opus 5.5 | [2026.09](https://arxiv.org/abs/2609.12541) | **56.0%** | 280/500 | Boundary-Aware 作者复测；仅凭 RGB，在运行时编写感知和控制程序。 |
| 10 | [RoboEvo² · Hybrid R0](https://arxiv.org/html/2611.34675) | Agent + VLA | GPT-6 Astra | [2026.11](https://arxiv.org/abs/2611.34675) | **48.8%** | 50 × 100 | 论文第 0 轮；初始策略由 2,500 条 clean 轨迹训练。第 5 轮另见下页。 |
| 11 | [RoboHarness-RL](https://arxiv.org/html/2611.32016#S3.T1) | Agent | Qwen3.5-9B | [2026.11](https://arxiv.org/abs/2611.32016) | **38.0%** | 95/250 | 仅在 clean 域做 SFT 和 RL；在 ORA 发布的随机场景种子上调用工具。 |

::: details RoboTwin 其他配置

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [RoboScript](https://arxiv.org/pdf/2611.12885#page=8) | Agent | DeepSeek V4.1 Flash | [2026.11](https://arxiv.org/abs/2611.12885) | **78.4%** | 50 × 10 | 1 条 clean 示范，clean 排练 |
| [X-Harness · Offline](https://arxiv.org/html/2611.34778#A7.T35) | Agent + VLA | Claude Sonnet 5.5 | [2026.11](https://arxiv.org/abs/2611.34778) | **78.4%** | 50 × ≥20 | clean 演化策略代码 |
| [RoboScript](https://arxiv.org/pdf/2611.12885#page=8) | Agent | GPT-5.6 Luna | [2026.11](https://arxiv.org/abs/2611.12885) | **76.0%** | 50 × 10 | 1 条 clean 示范，clean 排练 |
| [X-Harness · Offline](https://arxiv.org/html/2611.34778#A7.T35) | Agent + VLA | Gemini 3.8 Flash | [2026.11](https://arxiv.org/abs/2611.34778) | **75.9%** | 50 × ≥20 | clean 演化策略代码 |
| [ORA](https://freemty.github.io/ora/appendix/) | Agent | DeepSeek V4.1 Flash | [2026.10](https://haoailab.com/blogs/ora/) | **69.2%** | 50 × 5 | 原作者发布，173/250，直接在随机场景评测 |
| [PyRUA-Lean · 无 VLA](https://arxiv.org/html/2611.32016#S3.T1) | Agent | GPT-6 Astra | [2026.10](https://arxiv.org/abs/2610.01939) | **68.8%** | 50 × 5 | 无 VLA 配置，RoboHarness-RL 表 3 汇录 |
| [Harness VLA / RPent](https://rpent.readthedocs.io/en/stable/rst_source/leaderboard/performance.html) | Agent + VLA | GPT-5.5 xhigh | [2026.07](https://arxiv.org/abs/2607.08448) | **62.4%** | 50 × 5 | 官方 RPent 配置，使用 clean 成功轨迹作为经验 |
| [Harness VLA / RPent](https://rpent.readthedocs.io/en/stable/rst_source/leaderboard/performance.html) | Agent + VLA | Claude Opus 4.7 max | [2026.07](https://arxiv.org/abs/2607.08448) | **58.4%** | 50 × 5 | 官方 RPent 配置，使用 clean 成功轨迹作为经验 |
| [RoboDawn · zero-shot](https://robodawn.top/) | Agent | GPT-6 Astra | [2026.09](https://arxiv.org/abs/2609.22966) | **53.2%** | 50 × 10 | 0 条任务示范 |
| [LiteHarness](https://arxiv.org/html/2611.32016#S3.T1) | Agent | Qwen3.5-27B | [2026.11](https://arxiv.org/abs/2611.32016) | **29.6%** | 50 × 5 | 基础模型，调用工具 |
| [RoboHarness-RL · SFT](https://arxiv.org/html/2611.32016#S3.T1) | Agent | Qwen3.5-9B | [2026.11](https://arxiv.org/abs/2611.32016) | **26.4%** | 50 × 5 | 仅 clean SFT |
| [LiteHarness](https://arxiv.org/html/2611.32016#S3.T1) | Agent | Qwen3.5-9B | [2026.11](https://arxiv.org/abs/2611.32016) | **15.6%** | 50 × 5 | 基础模型，调用工具 |
| [ORA](https://arxiv.org/html/2611.32016#S3.T1) | Agent | Qwen3.5-9B | [2026.10](https://haoailab.com/blogs/ora/) | **6.8%** | 50 × 5 | 9B 复测 |
| [K1](https://arxiv.org/html/2611.32016#S3.T1) | Agent | Qwen3.5-9B | [2026.09](https://arxiv.org/abs/2609.29389) | **2.8%** | 50 × 5 | 9B 复测 |

:::


::: details RoboTwin 随机场景测试补充表

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [HexaShell](https://arxiv.org/html/2610.23479) | Agent | 代码 Agent | [2026.10](https://arxiv.org/abs/2610.23479) | **96.8%** | 50 × 15 | 利用随机场景开发技能；冻结技能后成功 726/750。 |
| [RoboThink](https://arxiv.org/html/2611.30111) | Agent + WAM | Claude Opus 5.5 | [2026.11](https://arxiv.org/abs/2611.30111) | **91%** | 50 × 20 | 无漂移；Fast-WAM 训练含 25,000 条随机域示范。随机漂移时为 57%。 |
| [OmniBrain-0 · few-shot](https://arxiv.org/html/2610.36013#S6.T4) | Agent + VLA | GPT-5.6 Sol | [2026.10](https://arxiv.org/abs/2610.36013) | **90.4%** | 50 × 5 | 作者分别列 Clean 和 Randomized；任务经验的 clean-only 条件未核实。 |
| [OmniBrain-0 · RSI](https://arxiv.org/html/2610.36013#S6.T4) | Agent + VLA | OmniBrain-0 | [2026.10](https://arxiv.org/abs/2610.36013) | **88.4%** | 50 × 5 | 蒸馏与自改进版本；开源 9B 基础版在同表得 87.6%，4B 版 86.4%。 |
| [RoboEvo² · Hybrid R5](https://arxiv.org/html/2611.34675) | Agent + VLA | GPT-6 Astra | [2026.11](https://arxiv.org/abs/2611.34675) | **87.4%** | 50 × 100 | 2,500 条 clean 初始轨迹，随后在随机域自采 5,000 条轨迹并迭代五轮。 |
| [Robo-Harness K1](https://arxiv.org/html/2609.29389) | Agent | Gemini 3.7 Flash | [2026.09](https://arxiv.org/abs/2609.29389) | **28%** | 10 项 / 86 回合 | 零样本迁移；28.0% 为任务宏平均。按回合计成功 25/86。 |

:::


### VLABench

各套件使用各自的任务清单和成功判定，表内才有直接的分数比较。

#### X-Harness · 五赛道 49 个任务配置

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [X-Harness · Semi-online](https://arxiv.org/html/2611.34778#S6.T2) | Agent + VLA | Claude Opus 5.5 | [2026.11](https://arxiv.org/abs/2611.34778) | **70.6%** | 49 × 20 | 运行时允许 VLM 接管；使用冻结 π0.5 和运动基元。 |
| [X-Harness · Offline](https://arxiv.org/html/2611.34778#S6.T2) | Agent + VLA | Claude Opus 5.5 | [2026.11](https://arxiv.org/abs/2611.34778) | **68.3%** | 49 × 20 | 测试时不再调用 VLM；使用冻结 π0.5 和运动基元。 |
| [X-Harness · Semi-online](https://arxiv.org/html/2611.34778#S6.T2) | Agent + VLA | Claude Sonnet 5.5 | [2026.11](https://arxiv.org/abs/2611.34778) | **54.2%** | 49 × 20 | 运行时允许 VLM 接管；使用冻结 π0.5 和运动基元。 |
| [X-Harness · Offline](https://arxiv.org/html/2611.34778#S6.T2) | Agent + VLA | Claude Sonnet 5.5 | [2026.11](https://arxiv.org/abs/2611.34778) | **52.1%** | 49 × 20 | 测试时不再调用 VLM；使用冻结 π0.5 和运动基元。 |
| [X-Harness · Semi-online](https://arxiv.org/html/2611.34778#S6.T2) | Agent + VLA | Gemini 3.8 Flash | [2026.11](https://arxiv.org/abs/2611.34778) | **39.4%** | 49 × 20 | 运行时允许 VLM 接管；使用冻结 π0.5 和运动基元。 |
| [X-Harness · Offline](https://arxiv.org/html/2611.34778#S6.T2) | Agent + VLA | Gemini 3.8 Flash | [2026.11](https://arxiv.org/abs/2611.34778) | **36.3%** | 49 × 20 | 测试时不再调用 VLM；使用冻结 π0.5 和运动基元。 |

#### Embodied Agent Arena · 25 个固定案例

| 执行模型 | 成功案例 | 成功率 |
| --- | --- | --- |
| Claude Opus 5.5 | 19/25 | **76%** |
| GPT-6 Astra | 18/25 | **72%** |
| Gemini 4 Argon | 16/25 | **64%** |
| Claude Fable 5.1 | 15/25 | **60%** |
| GPT-6 Sol | 13/25 | **52%** |
| Gemini 3.8 Flash | 9/25 | **36%** |
| DeepSeek V4.1 Flash-1017 | 9/25 | **36%** |
| Qwen3.5-397B-A17B | 6/25 | **24%** |
| Qwen3.5-27B | 6/25 | **24%** |
| Qwen3.8 Max | 5/25 | **20%** |

[Embodied Agent Arena 原始计数，表 A28](https://arxiv.org/html/2610.00854v3#A4.T28)

::: details Embodied First Exam · Core 与 All

每题要求同时通过 Standard 和 Privileged。Core 固定两题。All 按各模型已有的双模式结果计分，各行覆盖不同。[评测页](https://www.embodied-first-exam.ai/suite/vlabench/)

| 模型 | 框架 | Core 双模式通过 | All 双模式通过／已评 |
| --- | --- | --- | --- |
| GPT-6 Luna | Codex | — | 13/36 |
| Claude Opus 5.5 | Claude Code | 1/2 | 2/3 |
| GPT-6 Astra | Codex | 0/2 | 1/3 |
| DeepSeek V4.1 Flash | DeepSeek Harness | 0/2 | 0/3 |
| GLM 5.3 Flash | Claude Code | 0/2 | 0/3 |
| Gemini 4 Argon | Antigravity | 0/2 | 0/3 |
| Claude Fable 5.2 | Claude Code | 1/2 | 1/2 |
| GPT-6.1 Sol | Codex | 1/2 | 1/2 |
| GPT-6.2 Astra | Codex | 1/2 | 1/2 |
| Gemini 3.8 Flash | Antigravity | 0/2 | 0/2 |
| Kimi 3.1 Pro | Claude Code | 0/2 | 0/2 |
| Qwen4 Max | Claude Code | 0/2 | 0/2 |

:::


::: details VLABench · 其他论文的独立协议

**C1–C5**

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [EmbodiedHarness](https://openreview.net/forum?id=Iu4khDXeyy) | Agent | Qwen3.8-27B Max | [2026.09（投稿期）](https://iclr.cc/Conferences/2027/CallForPapers) | **48.9%** | 五个能力类别 | 封存测试的类别平均。作者摘要与公开答辩；初始 Agent 为 34.8%。 |
| [Evo-Harness](https://acceptodds.com/papers/iclr2027-23877) | Agent | Qwen3.8-27B Max | [2026.08](https://arxiv.org/abs/2608.15071) | **46.0%** | 五个能力类别 | EmbodiedHarness 作者在同一执行器和协议中重跑；答辩表 W2。 |
| [Zetta](https://acceptodds.com/papers/iclr2027-23877) | Agent | Qwen3.8-27B Max | [2026.08](https://arxiv.org/abs/2608.16590) | **45.5%** | 五个能力类别 | EmbodiedHarness 作者在同一执行器和协议中重跑；答辩表 W2。 |
| [SpaceMind](https://acceptodds.com/papers/iclr2027-23877) | Agent | Qwen3.8-27B Max | [2026.04](https://arxiv.org/abs/2604.14399) | **37.2%** | 五个能力类别 | EmbodiedHarness 作者在同一执行器和协议中重跑；答辩表 W2。 |

**五赛道 · LoHo**

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [LoHo-Manip](https://arxiv.org/html/2604.21924v1) | Agent + VLA | LoHo-Manip + π0.5 | [2026.04](https://arxiv.org/abs/2604.21924) | **39%** | 五赛道平均 | 训练高层任务管理器，输出子任务和空间轨迹，默认 π0.5 执行。 |
| [LoHo-Manip](https://arxiv.org/html/2604.21924v1) | Agent + VLA | LoHo-Manip + StarVLA | [2026.04](https://arxiv.org/abs/2604.21924) | **24%** | 五赛道平均 | 更换底层执行器；StarVLA 单独执行 18%。 |

**C1–C4**

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [SHAPER](https://arxiv.org/html/2608.11350#S4.T2) | Agent + VLA | Qwen3.6-27B + π0 | [2026.08](https://arxiv.org/abs/2608.11350) | **34.5%** | 4 × 200 | 15 回合演化、24 回合验证；冻结规划器和执行器，封存 800 回合测试。 |
| [Seed Agent](https://arxiv.org/html/2608.11350#S4.T2) | Agent + VLA | Qwen3.6-27B + π0 | [2026.08](https://arxiv.org/abs/2608.11350) | **28.25%** | 4 × 200 | SHAPER 同论文的初始 Agent。 |

**长程任务**

| 方法 | 类型 | 模型或执行器 | 年月 | 成功率 | 覆盖 | 设置 |
| --- | --- | --- | --- | --- | --- | --- |
| [Anticipation-VLA](https://arxiv.org/html/2605.01772) | Agent + VLA | 多模态子目标模型 + π0.5 | [2026.05](https://arxiv.org/abs/2605.01772) | **4.2%** | 论文长程任务 | 子目标模型递归规划；基准采集 100 条专家轨迹；完整任务成功率。 |
| [π0.5 + VLM](https://arxiv.org/html/2605.01772) | Agent + VLA | VLM + π0.5 | [2026.05](https://arxiv.org/abs/2605.01772) | **2.1%** | 论文长程任务 | Anticipation-VLA 同表显式规划对照。 |

:::


## RSI 泛化统计

同一基础操作可以出现在多个任务里。例如 LIBERO-90 和 LIBERO-10 是互不重叠的任务划分，ASPIRE 和 Skill2Real 从短程技能迁移到留出的长程组合。测试时冻结，指技能库和长期记忆可读，目标任务的试错经验无法写回。发布时间按 arXiv 首版提交月份。[LIBERO 官方划分](https://github.com/Lifelong-Robot-Learning/LIBERO)

### 未见任务与新组合

| 方法 | 发布时间 | RSI 进化内容 | 泛化性测试 | 测试类别 |
| --- | --- | --- | --- | --- |
| [ASPIRE](https://arxiv.org/html/2607.00272) | 2026.06 | **可复用技能／记忆**<br>跨任务的修复技能库 | LIBERO-90 → LIBERO-Pro Long | 单任务 → 组合任务 |
| [Skill2Real](https://arxiv.org/abs/2610.02788) | 2026.10 | **可复用技能／记忆**<br>低层可执行技能、高层组合记忆 | LIBERO-90 → LIBERO-Pro Long<br>仿真技能库 → 4 项真机任务 | 单任务 → 组合任务<br>仿真 → 真机 |
| [Grounded RSI](https://arxiv.org/html/2611.39595v2) | 2026.11 | **可复用技能／记忆**<br>通用操作规则与经验事实 | 仿真练习任务 → 留出的操作流程 | 多步任务 → 未见操作组合 |
| [EmbodiEvo](https://arxiv.org/html/2612.03276#S4.T2) | 2026.12 | **可复用技能／记忆**<br>经验图谱中的操作与组合关系 | 基础家务任务 → 新组合任务 | 单任务 → 组合任务 |
| [ESI](https://arxiv.org/html/2611.18176) | 2026.11 | **权重＋可复用技能／记忆**<br>VLA、任务指导与共享子任务接口 | RoboDojo 开发任务 → 留出的解方程任务 | 跨任务 |
| [TouchMem](https://arxiv.org/html/2612.01109#S5.T3) | 2026.12 | **可复用技能／记忆**<br>触觉接触记录与技能库 | TouchMem-Bench → TacEx 选罐、提罐<br>同一 Isaac Lab 平台 | 跨任务 |
| [PyRUA-REAL](https://arxiv.org/html/2611.06768) | 2026.11 | **可复用技能／记忆**<br>旧任务开发出的操作基元 | 旧技能库 → 8 个 RoboDojo 新任务 | 跨任务适应 |
| [PhysRSI-Eval](https://arxiv.org/html/2610.26848) | 2026.10 | **可复用技能／记忆**<br>从其他任务汇集的工具和经验 | 旧任务 workspace → 3 个新任务 | 跨任务适应 |
| [JevRSI](https://arxiv.org/html/2611.22432v3) | 2026.11 | **可复用技能／记忆**<br>规则、状态记忆和动作效果预测程序 | BabyAI 新组合／TextCraft 更深配方<br>ALFWorld 新房间 | 单任务 → 组合任务<br>同任务 → 新布局<br>冻结待核实 |
| [LabApprentice](https://arxiv.org/html/2611.40568) | 2026.11 | **可复用技能／记忆**<br>真机实验程序和测量经验 | 旧操作 → 新流程<br>原操作 → 新目标值或容器姿态 | 单任务 → 组合任务<br>同任务 → 新条件 |

### 同一任务的新条件

| 方法 | 发布时间 | RSI 进化内容 | 泛化性测试 | 测试类别 |
| --- | --- | --- | --- | --- |
| [X-Harness](https://arxiv.org/html/2611.34778#A7.T35) | 2026.11 | **任务专用技能／记忆**<br>逐任务演化的控制代码 | RoboTwin 2.0 clean → 随机场景 | 同任务 → 随机场景 |
| [WB-RSI](https://arxiv.org/html/2611.41697#S4.T1) | 2026.11 | **任务专用技能／记忆**<br>箱子搬运记忆、技能程序与失败规则 | 仿真箱子搬运 → 留出布局和外力干扰 | 同任务 → 新干扰 |
| [HexaShell](https://arxiv.org/html/2610.23479) | 2026.10 | **任务专用技能／记忆**<br>为每项任务整理的技能指导 | LIBERO-Pro 开发布局 → 测试布局 | 同任务 → 新布局 |
| [RPG](https://arxiv.org/html/2610.02204) | 2026.10 | **可复用技能／记忆**<br>共享提示词、工具与技能库 | 仿真练习 → 同任务新初始状态 | 同任务 → 新初始状态 |
| [Harness²](https://arxiv.org/html/2611.41846v2) | 2026.11 | **权重＋任务专用技能／记忆**<br>逐任务控制程序、学习型技能和视觉定位器 | 插钥匙训练布局 → 官方布局<br>仿真 → 同任务真机 | 同任务 → 新布局<br>仿真 → 真机 |
| [Boundary-Aware](https://arxiv.org/html/2611.32238) | 2026.11 | **权重＋任务专用技能／记忆**<br>VLA、逐任务探索记忆与交接规则 | RoboTwin 随机场景 → 新纹理、杂物和光照 | 同任务 → 新场景 |
| [AdaRSI](https://arxiv.org/html/2610.20474) | 2026.10 | **权重＋可复用技能／记忆**<br>共享经验、任务流程与专用 VLA | LIBERO-Pro 2.0 扰动开发场景 → 独立测试场景 | 同任务 → 新场景 |
| [RoboEvo²](https://arxiv.org/html/2611.34675) | 2026.11 | **权重＋可复用技能／记忆**<br>VLA、技能、路由策略和长期记忆 | RoboTwin 随机场景自采 → 独立随机种子 | 同任务 → 新种子 |
| [RoboFoundry](https://arxiv.org/html/2609.32862) | 2026.09 | **任务专用技能／记忆**<br>真机折毛巾程序 | 真机折毛巾：蓝毛巾 → 绿、粉毛巾 | 同任务 → 新物体 |
| [Embodied-Harness](https://arxiv.org/html/2611.27689v2) | 2026.11 | **可复用技能／记忆**<br>跨任务操作指导，也保留逐任务反思 | RoboTwin 2.0 C2R，比较第 0 轮和第 4 轮 | 同任务 → 随机场景<br>记忆留出待核实 |

## 实验设计

- **先测冻结迁移。** 用同样的执行器、观测、预算和测试回合比较 RSI 前后的 harness。覆盖同任务新初始状态、新干扰，以及留出的技能组合和任务流程。
- **再测跨任务适应。** 让带旧库和从空库开始的系统在新任务上继续学习，报告首回合成功率、首次成功所需交互次数和固定预算下的成功率。
- **查明提升来源。** 在相同测试上单独启用进化后的技能与记忆。执行器也更新时，交叉比较初始／进化 harness 和初始／进化执行器。复测已有任务，记录新技能是否引起回退。
