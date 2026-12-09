# 模组实体、坐标和安装

**[English](README.md)** | **简体中文**

[结构目录](catalog.json)按制造商的结构系列和版本索引。型号中由 `XX` 占位的选项共用 STEP、尺寸和惯量矩阵。需要三维模型时，打开[按型号从官网下载](cad_downloads.html)，选择对应图号。

| 目录字段 | 读法 |
|---|---|
| `geometry` | 18 个结构型号的厂商图号及官网下载地址。 |
| `step_measurements` | 按原厂图号索引的 24 份模组 STEP 各自的闭合实体数、实体体积之和（mm³）及外形尺寸（mm）。体积按原厂 STEP 的实体计，用于解释 CAD 表示范围。内部省略的部件、实体互相重叠和占据空间的包络要分别处理。 |
| `body_properties` | 18 个结构型号各有带刹车和无刹车的质量、重心和完整惯量矩阵，共 36 组。质量单位 kg，重心单位 m，惯量单位 kg·m²。 |

### T 型模组并入连杆

质量表以输出法兰端面中心为原点；T 型的 X 轴沿输出轴，Y 轴沿安装底座方向。先按实际安装确定方向，再组合质量特性。令 `r` 为法兰原点到重心的向量，先把 `I_flange` 移到重心，得到 `I_com = I_flange − m[(r·r)E − r rᵀ]`；将它按安装旋转 `R I_com Rᵀ` 转到连杆系，再移到所需参考点。Newton 的转子自由度与连杆刚体质量各自计入一次。

示例机械臂的 J1～J3 装带刹车 110T V4，单台 4.49 kg；J4～J6 装带刹车 70T V4，单台 1.24 kg。法兰弯矩转角刚度分别采用 180,000 和 86,000 N·m/rad，作用方向垂直于关节轴。绕输出轴的传动扭转刚度由对应型号与装机参数确定。

### 原厂与装配文件

- [质量、重心及完整惯量矩阵原表](docs/official_mass_inertia_catalog.xlsx) · [70F V4 质量与惯量表](docs/eRob70F_V4_mass_data.xlsx)
- [110T V4 安装图](docs/eRob110T_V4_drawing.pdf)与[70T V4 安装图](docs/eRob70T_V4_drawing.pdf)，用于查孔位、定位面和装配尺寸
- [T V4 各减速比的规格与负载限值](TV4_specification.json)
- [六轴机械臂总装三维模型（官网下载 ZIP）](https://www.zeroerr.cn/d/file/arms/cn/20260522/5KG%E6%9C%BA%E6%A2%B0%E8%87%82%E5%9B%BE%E7%BA%B8%E6%A8%A1%E5%9E%8B.zip)和[总装图](docs/eRobot_5_assembly.pdf)
- 示例使用自制 R8 笔座。笔尖伸出笔座 20.5 mm，法兰至笔尖 TCP 为 43.5 mm。工具的仿真参数见[六轴装配](../assembly/robot.json)。
