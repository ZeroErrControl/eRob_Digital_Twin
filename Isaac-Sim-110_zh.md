# 用 eRob110I V6 在 Isaac Sim 中试装、试转

**[English](Isaac-Sim-110.md)** | **简体中文**

如果你在设计机械臂腕部，可以先把 eRob110I V6 装到自己的腕部连杆上，再转动法兰，观察夹具会不会碰到周围零件。下文使用带制动器、减速比 120 的公开可动资产 **1.0.2**，在 Isaac Sim 中试装。要看桌面软件里的单关节响应曲线或六轴 Newton 示例，请参阅[项目首页](README_zh.md)。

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

## 4. 需要看实际工件的跟踪表现、电流或效率时

公开可动资产 **1.0.2** 用通用位置驱动展示法兰运动，设有速度和力矩上限，并用位置保持近似静态制动，不包含完整电机电流环与减速器摩擦/效率/回差求解。

- **离线单关节 / 整臂响应与机电效率评估**：可直接使用本仓库的桌面数字孪生软件与本地 Python 接口（见[项目首页](README_zh.md)），支持 5 款完整闭环型号（含 `eRob110-120 V6`）的位置、速度、电流三模式仿真。
- **在 Isaac Sim 中做高保真带载跟踪或实测对照**：既有单轴带载扩展试用包（1.1.0）接入了单型号闭环求解器；基于本仓库最新求解器的 Isaac Sim 联动扩展将在完成本地同工况验证后另行补充。如需针对具体工况评估，请在咨询时给出**完整型号、轴安装方向、工件及夹具总质量、质心、绕输出轴的惯量、目标轨迹和 Isaac Sim 版本**。[工况与样机咨询](https://zeroerr.cn/inquiry/)
