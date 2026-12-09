# Third-Party Dependencies & External Software

**English** | **[简体中文](THIRD_PARTY_zh.md)**

This public toolkit contains only Python standard-protocol communication scripts and public ZeroErr protocol configuration files (EDS / ESI / standard object and fault dictionaries); it does not include closed-source third-party vendor binaries (DLLs or installers). Acquisition and licensing notes for external software and dependencies are listed below:

- **Open-Source Python Dependencies**: Installed via `requirements.txt`, including `python-can`, `canopen`, `pyserial`, and `pysoem` (with optional `gs-usb` and `pyusb` on macOS). Each package remains the property of its respective authors under its own open-source license.
- **GCAN Windows USB-CAN Driver & ECanVCI SDK DLLs**: Not redistributed in this repository. Only Windows CANopen users with a GCAN USB-CAN adapter need to download and install them from the [GCAN Official Download Page](https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816); see [../vendor/README.md](../vendor/README.md).
- **Npcap (Windows EtherCAT Dependency)**: Not redistributed in this repository. Windows EtherCAT users should download it directly from the [Npcap Website](https://npcap.com/#download) and enable **WinPcap API-compatible Mode**; deployment and redistribution are governed by the [Npcap Official License](https://npcap.com/oem/). macOS uses native system BPF and does not require Npcap.
- **ZeroErr Official Protocol Files & Manuals**: `communication/reference/` retains a single copy of the official CANopen EDS (`ZeroErr Driver_V1.5.eds`) and EtherCAT ESI (`ZeroErr Driver_V3.2.0.xml`); download full official PDF manuals from the [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html).

All third-party software, documentation, and protocol files retain their original copyright and license terms.
