# GCAN Windows USB-CAN Runtime Setup Guide

**English** | **[简体中文](README_zh.md)**

This public repository does not include third-party closed-source vendor binaries (`ECanVci64.dll`, `CHUSBDLL64.dll`, `ECanVci.dll`, `CHUSBDLL.dll`).

You only need to install the GCAN driver and SDK runtime libraries separately if you are connecting to a physical module via **CANopen** using a **GCAN (广成科技) USB-CAN adapter** on **Windows**. The following workflows do **not** require GCAN runtime libraries:

- Offline single-joint digital twin simulation and six-axis Newton arm examples
- EtherCAT communication (Windows uses Npcap; macOS uses native system BPF)
- CANopen communication using `slcan`, `gs_usb`, or other `python-can`-compatible adapters

## Download & Placement Steps

1. Download the official USB-CAN driver and ECanVCI SDK DLLs for your adapter from GCAN's website:
   - Official DLL download page: https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816
2. Install the GCAN USB-CAN Windows device driver first and confirm the adapter is recognized normally in Device Manager.
3. Place the matching pair of DLLs into the directory matching your Python architecture (must match Python bitness):
   - **64-bit Python (recommended)**: Place `ECanVci64.dll` and `CHUSBDLL64.dll` in:
     ```text
     communication/vendor/windows/x64/
     ```
   - **32-bit Python**: Place `ECanVci.dll` and `CHUSBDLL.dll` in:
     ```text
     communication/vendor/windows/x86/
     ```
4. Alternatively, without copying into this directory, set the `ZEROERR_ECAN_DLL` environment variable to the full path of your downloaded `ECanVci64.dll` (or `ECanVci.dll`)—the same directory must contain the companion `CHUSBDLL64.dll` / `CHUSBDLL.dll`—or add that directory to the system `PATH`.

## Copyright & License Notice

The GCAN driver and ECanVCI SDK runtime libraries are owned by GCAN (广成科技). Follow the terms on GCAN's official download page and software license; this public repository does not redistribute them.
