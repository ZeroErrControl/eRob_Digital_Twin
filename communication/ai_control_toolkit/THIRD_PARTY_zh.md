# 第三方依赖与外部软件说明

**[English](THIRD_PARTY.md)** | **简体中文**

本公开工具包仅包含 Python 标准协议通讯脚本与 ZeroErr 公开协议配置（EDS / ESI / 标准对象与故障码字典），不包含第三方厂商闭源二进制文件（DLL / 安装包）。外部软件与依赖的获取和许可说明如下：

- **Python 开源依赖**：通过 `requirements.txt` 安装，包括 `python-can`、`canopen`、`pyserial`、`pysoem`（macOS 可选 `gs-usb`、`pyusb`）。各依赖包归其各自作者所有并遵守其对应开源许可。
- **GCAN Windows USB-CAN 驱动与 ECanVCI SDK DLL**：未随本仓库分发。仅 Windows 下使用 GCAN USB-CAN 适配器的 CANopen 用户需要从 [GCAN 官方下载页](https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816) 自行下载安装，详见 [../vendor/README_zh.md](../vendor/README_zh.md)。
- **Npcap（Windows EtherCAT 依赖）**：未随本仓库分发。Windows EtherCAT 用户请从 [Npcap 官网](https://npcap.com/#download) 自行下载并勾选 **WinPcap API-compatible Mode**；部署与分发请遵守 [Npcap 官方许可](https://npcap.com/oem/)。macOS 使用系统原生 BPF，无需 Npcap。
- **ZeroErr 官方协议配置与手册**：`communication/reference/` 保留单份官方 CANopen EDS（`ZeroErr Driver_V1.5.eds`）与 EtherCAT ESI（`ZeroErr Driver_V3.2.0.xml`）；完整原厂 PDF 手册请前往 [ZeroErr 官网资料下载页](https://www.zeroerr.cn/download/eRob.html) 获取。

各第三方软件、文档与协议文件均保留其原始版权与许可条款。
