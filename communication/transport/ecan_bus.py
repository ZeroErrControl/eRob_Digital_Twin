"""GCAN USB-CAN 适配器的 Windows 收发接口。按当前 Python 位数加载用户自行安装的官方 ECanVCI 运行库。"""
import ctypes as c
from collections import deque
from contextlib import nullcontext
import os
from pathlib import Path
import sys
import time

import can

GCAN_SDK_URL = "https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816"


def sdk_library_name(bits=None):
    bits = bits or c.sizeof(c.c_void_p) * 8
    return "ECanVci64.dll" if bits == 64 else "ECanVci.dll"


def default_dll_path(bits=None):
    bits = bits or c.sizeof(c.c_void_p) * 8
    arch = "x64" if bits == 64 else "x86"
    return Path(__file__).resolve().parents[1] / "vendor" / "windows" / arch / sdk_library_name(bits)


def resolve_dll(explicit=None):
    chosen = explicit or os.environ.get("ZEROERR_ECAN_DLL")
    if chosen:
        return Path(chosen).expanduser().resolve()
    return default_dll_path().resolve()


def _load_ecan_dll(explicit=None):
    path = resolve_dll(explicit)
    arch = "x64" if c.sizeof(c.c_void_p) == 8 else "x86"
    if path.is_file():
        dll_dir = os.add_dll_directory(str(path.parent)) if hasattr(os, "add_dll_directory") else nullcontext()
        with dll_dir:
            return c.WinDLL(str(path))
    if not explicit and not os.environ.get("ZEROERR_ECAN_DLL"):
        try:
            return c.WinDLL(sdk_library_name())
        except OSError:
            pass
    raise RuntimeError(
        f"未找到 GCAN 运行库（预期路径：{path}）。请从 GCAN 官网下载对应 {arch} 版本的 "
        f"ECanVCI SDK（{GCAN_SDK_URL}），将配套的两个 DLL 放入 communication/vendor/windows/{arch}/，"
        f"或设置环境变量 ZEROERR_ECAN_DLL；详见 communication/vendor/README.md。"
    )


class Frame(c.Structure):
    _fields_ = [("ID", c.c_uint32), ("TimeStamp", c.c_uint32),
                ("TimeFlag", c.c_uint8), ("SendType", c.c_uint8),
                ("RemoteFlag", c.c_uint8), ("ExternFlag", c.c_uint8),
                ("DataLen", c.c_uint8), ("Data", c.c_uint8 * 8),
                ("Reserved", c.c_uint8 * 3)]


class Config(c.Structure):
    _fields_ = [("AccCode", c.c_uint32), ("AccMask", c.c_uint32),
                ("Reserved", c.c_uint32), ("Filter", c.c_uint8),
                ("Timing0", c.c_uint8), ("Timing1", c.c_uint8), ("Mode", c.c_uint8)]


class ECanBus(can.BusABC):
    def __init__(self, channel=0, *, dll=None, device_type=4, device_index=0, bitrate=1000000):
        if sys.platform != "win32":
            raise RuntimeError("ECanVCI 后端使用 Windows SDK；Mac 使用支持 macOS 的适配器")
        if bitrate != 1000000:
            raise ValueError("本 eRob EDS 的总线速率为 1 Mbps")
        super().__init__(channel=int(channel))
        self.address = (device_type, device_index, int(channel))
        self.pending = deque()
        self.opened = False
        try:
            self.dll = _load_ecan_dll(dll)
        except OSError as exc:
            raise RuntimeError(
                f"无法加载 GCAN 运行库，请确认 DLL 与 Python 同为 32 位或 64 位，且同目录保留配套 CHUSBDLL。"
                f"官方下载与放置说明见 communication/vendor/README.md（{GCAN_SDK_URL}）。"
            ) from exc
        u = c.c_uint32
        signatures = {
            "OpenDevice": [u, u, u], "CloseDevice": [u, u],
            "InitCAN": [u, u, u, c.POINTER(Config)], "StartCAN": [u, u, u],
            "Transmit": [u, u, u, c.POINTER(Frame), u],
            "Receive": [u, u, u, c.POINTER(Frame), u, c.c_int],
        }
        for name, types in signatures.items():
            function = getattr(self.dll, name)
            function.argtypes, function.restype = types, u
        if self.dll.OpenDevice(device_type, device_index, 0) != 1:
            raise can.CanInitializationError("OpenDevice 失败：检查驱动、连接和适配器占用")
        self.opened = True
        try:
            config = Config(0, 0xffffffff, 0, 0, 0, 0x14, 0)
            if self.dll.InitCAN(*self.address, c.byref(config)) != 1:
                raise can.CanInitializationError("InitCAN 失败")
            if self.dll.StartCAN(*self.address) != 1:
                raise can.CanInitializationError("StartCAN 失败")
            time.sleep(.01)
        except BaseException:
            self.shutdown()
            raise
        self.channel_info = f"GCAN {device_index}:{channel}"

    def send(self, msg, timeout=None):
        if msg.is_fd or len(msg.data) > 8:
            raise ValueError("CANopen 使用 Classical CAN，单帧最多 8 字节")
        frame = Frame()
        frame.ID, frame.ExternFlag, frame.RemoteFlag = msg.arbitration_id, msg.is_extended_id, msg.is_remote_frame
        frame.DataLen = msg.dlc
        frame.Data[:len(msg.data)] = bytes(msg.data)
        if self.dll.Transmit(*self.address, c.byref(frame), 1) != 1:
            raise can.CanOperationError("Transmit 失败")

    def _recv_internal(self, timeout):
        deadline = None if timeout is None else time.monotonic() + timeout
        while not self.pending:
            frames = (Frame * 128)()
            count = self.dll.Receive(*self.address, frames, 128, 0)
            if count == 0xffffffff or count > 128:
                raise can.CanOperationError("Receive 失败")
            stamp = time.time()
            for frame in frames[:count]:
                if frame.DataLen > 8:
                    raise can.CanOperationError("无效 CAN DLC")
                # Host receive time is explicit; no claim of a synchronized device clock.
                self.pending.append(can.Message(timestamp=stamp, arbitration_id=frame.ID,
                    is_extended_id=bool(frame.ExternFlag), is_remote_frame=bool(frame.RemoteFlag),
                    data=bytes(frame.Data[:frame.DataLen]), dlc=frame.DataLen, is_rx=True))
            if self.pending:
                break
            if deadline is not None and time.monotonic() >= deadline:
                return None, False
            time.sleep(.001)
        return self.pending.popleft(), False

    def shutdown(self):
        super().shutdown()
        if self.opened:
            self.dll.CloseDevice(*self.address[:2])
            self.opened = False
