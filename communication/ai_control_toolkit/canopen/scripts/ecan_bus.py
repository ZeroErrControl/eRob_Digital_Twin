"""GCAN raw CAN backend, from the manufacturer's public ECanVCI API manual.

Reference: https://www.gcan.com.cn/3d05/9168/82da/d78c/c32a
The Windows x86/x64 libraries are included from GCAN's public SDK download.
"""
import ctypes as c
from collections import deque
from contextlib import contextmanager
import os
from pathlib import Path
import sys
import threading
import time

import can


VC2013_URL = "https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist"
_SDK_STDOUT_LOCK = threading.RLock()


class ECanLibraryError(RuntimeError):
    def __init__(self, message, *, reason, advice, path):
        super().__init__(message)
        self.reason, self.advice, self.path = reason, advice, str(path)
        self.url = VC2013_URL


GCAN_SDK_URL = "https://www.gcan.com.cn/3d05/222b/fb1d/f582/3816"


def bundled_dll(bits=None):
    bits = bits or c.sizeof(c.c_void_p) * 8
    arch, name = ("x64", "ECanVci64.dll") if bits == 64 else ("x86", "ECanVci.dll")
    local = Path(__file__).resolve().parents[1] / "vendor/windows" / arch / name
    if local.is_file():
        return local
    shared = Path(__file__).resolve().parents[3] / "vendor/windows" / arch / name
    return shared if shared.parents[2].is_dir() else local


def resolve_dll(explicit=None):
    return Path(explicit or os.environ.get("ZEROERR_ECAN_DLL") or bundled_dll()).resolve()


def load_dll(explicit=None):
    """Load the SDK and its dependencies; never call OpenDevice or any CAN API."""
    path = resolve_dll(explicit)
    bits = c.sizeof(c.c_void_p) * 8
    arch = "x64" if bits == 64 else "x86"
    if not path.is_file():
        raise ECanLibraryError(f"ECAN SDK file not found: {path}", reason="sdk_missing", path=path,
                               advice=f"Download the {arch} ECanVCI SDK from the GCAN website ({GCAN_SDK_URL}) and place it in communication/vendor/windows/{arch}/ (see communication/vendor/README.md), or specify it with --dll / ZEROERR_ECAN_DLL")
    try:
        return c.WinDLL(str(path))
    except OSError as exc:
        code = getattr(exc, "winerror", None)
        if code == 193:
            reason = "sdk_architecture"
            advice = f"Verify that the vendor SDK file is valid and matches this {bits}-bit Python ({arch}); do not mix x86/x64 DLLs"
        else:
            reason = "sdk_load"
            advice = "Keep the complete companion DLLs from the vendor SDK; check missing dependencies or file permissions from the original load error"
            # Python's ctypes can replace WinError 126 with a FileNotFoundError
            # that has neither errno nor winerror. The target itself exists.
            if code == 126 or isinstance(exc, FileNotFoundError):
                try:
                    c.CDLL("msvcr120.dll")
                except OSError as runtime_exc:
                    reason = "vc2013_runtime"
                    advice = (f"This {bits}-bit process cannot load MSVCR120.dll (missing or unusable): {runtime_exc}. "
                              f"Install or repair Visual C++ 2013 Redistributable ({arch}, "
                              f"vcredist_{arch}.exe) from Microsoft's official page, then re-run selfcheck; "
                              "2015-2022 runtimes cannot replace 2013. "
                              "Do not copy DLLs from Office or other programs into the toolkit")
        raise ECanLibraryError(f"Failed to load ECAN SDK: {path}; {exc}. {advice}",
                               reason=reason, advice=advice, path=path) from exc


def probe_dll(explicit=None):
    """Selfcheck entry: successful DLL loading is not a device/driver test."""
    load_dll(explicit)
    return {"path": str(resolve_dll(explicit)), "python_bits": c.sizeof(c.c_void_p) * 8,
            "hardware_opened": False}


def _sdk_crt():
    # Both bundled SDK architectures import this CRT. CDLL uses cdecl, unlike
    # the stdcall SDK API. Loading by name reuses the SDK's already-loaded CRT.
    crt = c.CDLL("msvcr120.dll")
    for name, arguments in (("_dup", [c.c_int]), ("_dup2", [c.c_int, c.c_int]),
                            ("_close", [c.c_int]), ("fflush", [c.c_void_p])):
        function = getattr(crt, name)
        function.argtypes, function.restype = arguments, c.c_int
    return crt


@contextmanager
def sdk_stdout_to_stderr():
    """Keep SDK printf diagnostics off JSON stdout, only during initialization.

    os.dup2 alone changes Python's UCRT, not necessarily the SDK's MSVCR120.
    The descriptors are process/CRT state, so serialize our initialization
    scopes; this is not a per-thread output interceptor.
    """
    with _SDK_STDOUT_LOCK:
        for stream in (sys.stdout, sys.stderr):
            if stream is not None:
                stream.flush()
        crt = _sdk_crt()
        if crt.fflush(None) != 0:
            raise RuntimeError("Cannot flush MSVCR120 output before ECAN initialization; device not opened")
        saved = crt._dup(1)
        if saved < 0:
            raise RuntimeError("ECAN cannot duplicate MSVCR120 stdout; device not opened")
        body_error = None
        try:
            if crt._dup2(2, 1) != 0:
                raise RuntimeError("ECAN cannot redirect MSVCR120 stdout to stderr; device not opened")
            yield
        except BaseException as exc:
            body_error = exc
            raise
        finally:
            errors = []
            try:
                if crt.fflush(None) != 0:
                    errors.append("failed to flush native output")
            finally:
                try:
                    if crt._dup2(saved, 1) != 0:
                        errors.append("failed to restore native stdout")
                finally:
                    if crt._close(saved) != 0:
                        errors.append("failed to close native stdout backup")
            if errors:
                message = "ECAN initialization output handling failed: " + "; ".join(errors)
                if body_error is not None:
                    message += f"; original initialization error: {body_error}"
                raise RuntimeError(message) from body_error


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
            raise RuntimeError("The ECanVCI backend uses a Windows SDK; on macOS use a macOS-compatible adapter")
        if bitrate != 1000000:
            raise ValueError("This eRob EDS bus bitrate is 1 Mbps")
        super().__init__(channel=int(channel))
        self.address = (device_type, device_index, int(channel))
        self.pending = deque()
        self.opened = False
        try:
            self.dll = load_dll(dll)
        except BaseException:
            self.shutdown()
            raise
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
        try:
            with sdk_stdout_to_stderr():
                try:
                    if self.dll.OpenDevice(device_type, device_index, 0) != 1:
                        raise can.CanInitializationError("OpenDevice failed: check driver, connection, and whether the adapter is in use")
                    self.opened = True
                    config = Config(0, 0xffffffff, 0, 0, 0, 0x14, 0)
                    if self.dll.InitCAN(*self.address, c.byref(config)) != 1:
                        raise can.CanInitializationError("InitCAN failed")
                    if self.dll.StartCAN(*self.address) != 1:
                        raise can.CanInitializationError("StartCAN failed")
                    time.sleep(.01)
                except BaseException:
                    self.shutdown()
                    raise
        except BaseException:
            # Also close an opened device if restoring the output stream failed.
            self.shutdown()
            raise
        self.channel_info = f"GCAN {device_index}:{channel}"

    def send(self, msg, timeout=None):
        if msg.is_fd or len(msg.data) > 8:
            raise ValueError("CANopen uses Classical CAN with at most 8 bytes per frame")
        frame = Frame()
        frame.ID, frame.ExternFlag, frame.RemoteFlag = msg.arbitration_id, msg.is_extended_id, msg.is_remote_frame
        frame.DataLen = msg.dlc
        frame.Data[:len(msg.data)] = bytes(msg.data)
        if self.dll.Transmit(*self.address, c.byref(frame), 1) != 1:
            raise can.CanOperationError("Transmit failed")

    def _recv_internal(self, timeout):
        deadline = None if timeout is None else time.monotonic() + timeout
        while not self.pending:
            frames = (Frame * 128)()
            count = self.dll.Receive(*self.address, frames, 128, 0)
            if count == 0xffffffff or count > 128:
                raise can.CanOperationError("Receive failed")
            stamp = time.time()
            for frame in frames[:count]:
                if frame.DataLen > 8:
                    raise can.CanOperationError("Invalid CAN DLC")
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
