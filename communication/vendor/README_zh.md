# GCAN Windows USB-CAN 运行库安装指引

**[English](README.md)** | **简体中文**

本公开仓库不包含第三方厂商闭源二进制文件（`ECanVci64.dll`、`CHUSBDLL64.dll`、`ECanVci.dll`、`CHUSBDLL.dll`）。

仅当您在 **Windows** 下使用 **广成科技（GCAN）USB-CAN 适配器**通过 **CANopen** 连接实体模组时，才需要单独安装 GCAN 驱动与 SDK 运行库。以下场景**无需**安装 GCAN 运行库：

- 离线数字孪生单关节仿真与六轴 Newton 整臂示例
- EtherCAT 通信（Windows 使用 Npcap，macOS 使用系统 BPF）
- 使用 `slcan`、`gs_usb` 或其他 `python-can` 兼容适配器的 CANopen 通信

## 获取与放置步骤

1. 前往广成科技官网下载与您适配器对应的官方 USB-CAN 驱动及 ECanVCI SDK DLL：
   - 官方 DLL 下载页：https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816
2. 先安装 GCAN USB-CAN 的 Windows 设备驱动，确认设备管理器中适配器识别正常。
3. 按当前使用的 Python 位数，将成对的两个 DLL 放入对应目录（必须与 Python 位数一致）：
   - **64 位 Python（推荐）**：将 `ECanVci64.dll` 与 `CHUSBDLL64.dll` 放入：
     ```text
     communication/vendor/windows/x64/
     ```
   - **32 位 Python**：将 `ECanVci.dll` 与 `CHUSBDLL.dll` 放入：
     ```text
     communication/vendor/windows/x86/
     ```
4. 或不复制到本目录，直接将环境变量 `ZEROERR_ECAN_DLL` 指向已下载的 `ECanVci64.dll`（或 `ECanVci.dll`）完整路径（其同目录需包含配套的 `CHUSBDLL64.dll` / `CHUSBDLL.dll`），也可将所在目录加入系统 `PATH`。

## 版权与许可说明

GCAN 驱动与 ECanVCI SDK 运行库归广成科技（GCAN）所有，请遵守其官方下载页与软件许可条款，本公开仓库不对其进行再分发。
