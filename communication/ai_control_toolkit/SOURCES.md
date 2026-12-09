# Documentation & Software Sources

**English** | **[简体中文](SOURCES_zh.md)**

This public toolkit provides two industrial standard protocol communication paths: **CANopen** and **EtherCAT**.

| Item | Location & Source |
|---|---|
| CANopen Object Dictionary & Official EDS | Shared with the Python communication module (`../device.py`): `../reference/canopen.json` (production firmware `X5072917X`, 250 entries: 222 from official EDS V1.5 + 28 for CAN offline diagnostics/recovery configuration and communication-interrupt reactions) and the sole official EDS `../reference/ZeroErr Driver_V1.5.eds`, sourced from the [ZeroErr Official Website](https://www.zeroerr.cn/download/eRob.html) |
| EtherCAT CoE Dictionary & Official ESI | Shared with the Python communication module (`../device.py`): `../reference/ethercat.json` (236 entries) and the sole official ESI `../reference/ZeroErr Driver_V3.2.0.xml`, sourced from the [ZeroErr Official Website](https://www.zeroerr.cn/download/eRob.html) |
| Drive & Bus Fault Code Dictionary | `../reference/faults.json` (396 entries across 6 categories + 34 manual troubleshooting cases), corresponding to the official `eRob CANopen and EtherCAT User Manual v1.10` |
| Official PDF Manuals | To keep the public repository compact, large PDF manuals are not distributed in Git; download the latest editions from the [ZeroErr Official Download Page](https://www.zeroerr.cn/download/eRob.html) |
| Windows GCAN USB-CAN DLLs | Not redistributed in this public repository; Windows GCAN users should follow [../vendor/README.md](../vendor/README.md) to download runtime libraries matching their Python architecture from the [GCAN Official Download Page](https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816) |
| Communication Scripts | Implemented in this toolkit; CANopen uses `python-can` / `canopen`, and EtherCAT uses `PySOEM` |

Proprietary Custom-CAN protocol documentation and runtime libraries are outside the scope of this public release and may be requested separately from ZeroErr. Third-party dependency packages and vendor materials retain their respective rights and remain governed by their original distribution and usage licenses.
