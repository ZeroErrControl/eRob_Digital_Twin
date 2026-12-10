# 用 eRob110I V6 在 Isaac Sim 中试装、试转

**[English](Isaac-Sim-110.md)** | **简体中文**

本指南带你从 **NVIDIA SimReady Central** 出发，按两条无缝衔接的路径在 **NVIDIA Isaac Sim** 中使用带制动器、减速比 120 的 `eRob110I V6` 关节模组：

- **路径 A（第 1～3 节）**：下载公开 **SimReady OpenUSD 资产（`1.0.2` 版）**，直接装进你的机械臂场景做 3D 装配、走线空间与法兰正反转干涉检查。
- **路径 B（第 4 节）**：把同一份未改动的 `1.0.2` USD 模型直接接入本仓库开源的 **20 kHz 闭环 Isaac Sim 插件（[`isaac_sim_extension/`](isaac_sim_extension/README_zh.md)）**，实时仿真真实重力矩、外接惯量、随载谐波摩擦、q 轴电流（`Iq`）与机电效率（`Avg Eff`）。

如需离线桌面曲线或六轴 Newton 轨迹示例，请返回[项目首页](README_zh.md)。

## 1. 在 NVIDIA 找到可动版，下载与本指南对应的文件

在 SimReady Central 的搜索框输入 `robot joint actuator`。打开结果，核对详情中的发布者 **ZeroErr** 和资产名 **`erob110i_v6_brake_joint`**。也可以在左侧厂商筛选框查找 `ZeroErr`。中央目录指向 NVIDIA 已审核登记的修订；在 1.0.2 更新审核与网页卡片/预览修正完成前，中央目录条目可能仍指向旧版 1.0.1。要直接复现本页的新版顶盖外观与橙色指针示例，请使用下方固定的 **1.0.2** 修订及其 `examples` 目录。[打开 NVIDIA 搜索](https://huggingface.co/spaces/nvidia/simready-central) · [ZeroErr 1.0.2 完整文件](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998) · [NVIDIA 登记版本](https://github.com/NVIDIA-Omniverse/simready-central/blob/main/submissions/zeroerr/simready-erob)

在装有 `huggingface_hub` 的 Python 环境运行以下代码，会把可动模型、材质和法兰试转场景保存到 `zeroerr-erob110`。保留子目录结构，以便示例加载模型与贴图。

```python
from huggingface_hub import snapshot_download

snapshot_download(
    repo_id="zeroerr/simready-erob",
    repo_type="dataset",
    revision="1e4a71dfe69e616565cc35d309d5a5657013d998",
    allow_patterns=[
        "erob110i_v6_brake_joint/**",
        "examples/flange_check.usda",
    ],
    local_dir="zeroerr-erob110",
)
```

可动版同时适合试装和试转。对于已经自行定义了运动轴、仅需把整个模组作为一个固定部件装配的项目，零差另提供[单刚体资产](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998/erob110i_v6_brake)。

## 2. 先在示例中看一次正反转

在 Isaac Sim 6.1 选择 **PhysX**，打开下载目录里的 `examples/flange_check.usda`，点击 **Play**。看输出面上的橙色指针，它应从蓝色零位线转向 +15°。在 **Stage** 中选 `/World/Actuator/joints/revolute_joint`，把角度驱动的 **Target Position** 改为 `-5` 度，指针应反向越过零位线，带插头的壳体保持固定。Linux Isaac Sim 6.1 的这次空载仿真得到 +14.961° 和 −4.985°。若在 6.1 用 Newton 后端做自己的实验，在属性面板修改目标角前先点 **Stop**，改好再点 **Play**，或使用运行时控制接口。[本版测试工况与结果](https://huggingface.co/datasets/zeroerr/simready-erob/blob/1e4a71dfe69e616565cc35d309d5a5657013d998/TEST_RESULTS.md) · [NVIDIA Newton 使用说明](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/physics/newton_physics.html)

## 3. 装到自己的机器人上

1. 打开自己的 Isaac Sim 场景，以 **USD Reference** 引入 `erob110i_v6_brake_joint/simready_usd/erob110i_v6_brake_joint.usdc`。引用原点位于输出法兰端面中心，局部 +Z 指向壳体内部。按机械图纸对齐安装面和轴线。
2. 检查壳体、插头和周围零件的间隙。模型保留了可见的中心孔，简化碰撞体覆盖了孔内空间。涉及穿线、螺栓配合和加工公差时，请对照对应图纸。[ZeroErr 机械图纸](https://zeroerr.cn/download/eRob.html)
3. 单轴测试时把 `housing` 固定到测试基座。整机装配时，将它固定到承载关节的那根连杆。把有质量的工件用物理固定连接接到 `output`。若只看转向，可在 `output` 下加一个随法兰转动的可见标记。
4. 在资产根节点确认 `brake` 为默认的 `released`。按上节的 PhysX 操作，先给 `joints/revolute_joint` 设 `5` 度，再改为 `-5` 度。从输出法兰端正对观察，正指令是逆时针。工件应随法兰转动，壳体与承载连杆之间的相对姿态应保持固定。

## 4. 路径 B：在 Isaac Sim 中运行 20 kHz 高保真带载闭环仿真（开源插件）

公开可动资产 **1.0.2** 使用标准 OpenUSD 通用位置驱动（带速度/力矩上限与静态保持近似），不含电机电流环、谐波摩擦/回差与机电效率求解。

如果你需要直接在 Isaac Sim 中按真实工件质量、质心与惯量评估位置跟踪、力矩、`Iq` 电流和效率，请直接使用本仓库开源的 **[`isaac_sim_extension/`](isaac_sim_extension/README_zh.md)**（插件 ID `zeroerr.erob.twin`，已通过 Isaac Sim 5.1 与 6.1 实测）：

### 客户完整实操步骤（从 SimReady Central 或 GitHub 一路直通）

1. **克隆本仓库**（同时获得 20 kHz 闭环求解器与 Isaac Sim 插件）：
   ```bash
   git clone https://github.com/ZeroErrControl/eRob_Digital_Twin.git
   cd eRob_Digital_Twin
   ```
2. **给 20 kHz 求解器创建独立 Python 环境**：
   ```bash
   python -m venv .venv
   # Windows PowerShell: .\.venv\Scripts\Activate.ps1  |  Linux/macOS: source .venv/bin/activate
   pip install numpy scipy numba
   ```
3. **接入 `1.0.2` 公开 USD 模型并跑通 19 项零误差自检**：
   ```bash
   cd isaac_sim_extension
   # 方式 1 — 如果你已按第 1 节从 SimReady Central / Hugging Face 下载过模型目录：
   python setup_runtime.py --model-dir <你的下载目录>/erob110i_v6_brake_joint

   # 方式 2 — 或者一条命令免登录从 Hugging Face 自动拉取并校验 SHA-256：
   python setup_runtime.py --fetch-hf-model
   # （国内网络可附加 --hf-endpoint https://hf-mirror.com）
   ```
   确认终端返回 `"ok": true`（覆盖位置 / 速度 / 电流三模式及 `100 N·m` 大惯量平滑斜坡共 19 项校验，误差全为 `0.0`）。
4. **使用 Isaac Sim 自带 Python 启动带载场景与插件**（pip 版 Isaac Sim 首次启动前建议先设置 `OMNI_KIT_ACCEPT_EULA=YES`）：
   ```bash
   python open_in_isaac.py --payload
   ```
5. **交互式带载仿真**：等待右侧 **ZeroErr eRob Digital Twin** 面板变为 `Ready`，在 Stop 状态下选择控制模式（Position / Velocity / Current）与外接惯量（`kg·m²`），点击 **Play** 即可实时修改目标指令、阻力矩或工件质量/质心，同步读取 19-bit 编码器角、重力矩、谐波传递力矩、`Iq` 电流与累计平均效率 `Avg Eff`。

### 实机 `100 N·m` 重载台架验证（零调参）

对未改参的 `erob110_120_v6` 仅输入现场 `5×4 kg` 配重工装的 SolidWorks CAD 参数（`J_add = 4.4923 kg·m²`、水平重力矩 `99.90 N·m`），与实机 `eRob110H120I-BHM-18ET`（`48.3 V`、`40–48 °C`）500 Hz EtherCAT 采样逐帧对照：

- **`10°/s` 全 `180°` 四象限（`±100 N·m`）**：位置 RMS **`0.0075°`**，运动段 `Iq` **`R² = 0.9981`**（MAE `0.21 A`），峰值误差 **`1.5%`**
- **`20°/s · 30°/s²`（`±60°` 连续穿越零点）**：位置 RMS **`0.0121°`**，`Iq` **`R² = 0.9963`**（MAE `0.25 A`），峰值误差 **`2.9%`**
- **`30°/s · 60°/s²`（`±45°` 大惯量加减速）**：位置 RMS **`0.0191°`**，运动段 `Iq` **`R² = 0.9943`**（MAE `0.25 A`），峰值误差 **`0.9%`**

完整六联对照图、500 Hz 纯实测数据集（[`real_100nm_bench_500hz.npz`](isaac_sim_extension/validation/real_100nm_bench_500hz.npz)）与一键复现脚本（[`replay_100nm_validation.py`](isaac_sim_extension/validation/replay_100nm_validation.py)）见 **[isaac_sim_extension/README_zh.md](isaac_sim_extension/README_zh.md)**。如需多型号离线响应曲线（`eRob70`～`eRob142`），可运行根目录 `joint_workbench.pyw`（见[项目首页](README_zh.md)），或联系零差做定制工况评估与样机咨询：[工况与样机咨询](https://zeroerr.cn/inquiry/)。
