# 资料与软件来源

**[English](SOURCES.md)** | **简体中文**

本公开工具包提供 **CANopen** 与 **EtherCAT** 两条工业标准协议通讯路径。

| 内容 | 位置与来源 |
|---|---|
| CANopen 对象字典与官方 EDS | 与 Python 通讯模块（`../device.py`）共用 `../reference/canopen.json`（量产固件 `X5072917X`，250 项：原厂 EDS V1.5 的 222 项 + CAN 离线诊断/恢复配置与通信中断反应 28 项）及唯一原厂 EDS `../reference/ZeroErr Driver_V1.5.eds`，来自 [ZeroErr 官网](https://www.zeroerr.cn/download/eRob.html) |
| EtherCAT CoE 字典与官方 ESI | 与 Python 通讯模块（`../device.py`）共用 `../reference/ethercat.json`（236 项）及唯一原厂 ESI `../reference/ZeroErr Driver_V3.2.0.xml`，来自 [ZeroErr 官网](https://www.zeroerr.cn/download/eRob.html) |
| 驱动与总线故障码字典 | `../reference/faults.json`（6 类共 396 条编号 + 34 条手册排查案例），对应原厂《eRob CANopen and EtherCAT 用户手册 v1.10》 |
| 原厂 PDF 手册 | 为控制公开仓库体积，大体积 PDF 手册不随仓库分发，请前往 [ZeroErr 官网资料下载页](https://www.zeroerr.cn/download/eRob.html) 获取最新版 |
| Windows GCAN USB-CAN DLL | 不随公开仓库分发；Windows GCAN 用户按 [../vendor/README_zh.md](../vendor/README_zh.md) 从 [GCAN 官方下载页](https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816) 自行获取与 Python 位数匹配的运行库 |
| 通讯脚本 | 本工具包实现；CANopen 使用 `python-can` / `canopen`，EtherCAT 使用 `PySOEM` |

Custom-CAN 专有协议资料与运行库不在本公开版本范围内，可按客户申请另行提供。第三方依赖包与厂商资料保留各自权利，分发与使用许可按来源执行。
