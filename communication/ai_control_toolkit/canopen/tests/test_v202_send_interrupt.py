"""Incomplete TCP record and waiting-writer regression, with no real sockets."""
from collections import deque
from pathlib import Path
import struct
import sys
import threading
import unittest
from unittest.mock import Mock, patch
import can
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import gcan212_bus as gc

class InterruptedSendTests(unittest.TestCase):
    def make_bus(self):
        bus = gc.GCan212Bus.__new__(gc.GCan212Bus)
        bus.read_only = True
        bus._closed = False
        bus._fault = None
        bus._sock = Mock()
        bus._send_lock = threading.Lock()
        bus._trace = deque()
        bus._stats = dict(protocol_record_seen=True, sent_frames=0, sent_sdo_requests=0)
        bus._is_shutdown = True
        return bus

    def frame(self):
        return can.Message(arbitration_id=0x601, is_extended_id=False,
                           data=struct.pack("<BHB4x", 0x40, 0x1018, 1))

    def test_partial_send_interrupt_latches_fault_and_keeps_original_exception(self):
        for exception_type in (KeyboardInterrupt, SystemExit, RuntimeError):
            with self.subTest(exception=exception_type.__name__):
                bus = self.make_bus()
                bus._sock.send.side_effect = [5, exception_type("interrupted"), 13]
                with patch.object(gc.select, "select", return_value=([], [bus._sock], [])):
                    with self.assertRaises(exception_type):
                        bus.send(self.frame())
                    self.assertIsNotNone(bus._fault)
                    self.assertIn("5/13", bus._fault)
                    with self.assertRaises(can.CanError):
                        bus.send(self.frame())
                self.assertEqual(bus._sock.send.call_count, 2)
                self.assertEqual(bus._stats["sent_frames"], 0)

    def test_queued_writer_rechecks_fault_after_lock(self):
        bus = self.make_bus()
        class Lock:
            def __enter__(self):
                bus._fault = "previous writer lost its partial record"
            def __exit__(self, *args):
                pass
        bus._send_lock = Lock()
        with patch.object(gc.select, "select", return_value=([], [bus._sock], [])), self.assertRaises(can.CanError):
            bus.send(self.frame())
        bus._sock.send.assert_not_called()

    def test_queued_writer_rechecks_closed_after_lock(self):
        bus = self.make_bus()
        class Lock:
            def __enter__(self):
                bus._closed = True
            def __exit__(self, *args):
                pass
        bus._send_lock = Lock()
        with patch.object(gc.select, "select", return_value=([], [bus._sock], [])), self.assertRaises(can.CanError):
            bus.send(self.frame())
        bus._sock.send.assert_not_called()

    def test_complete_frame_is_counted_once(self):
        bus = self.make_bus()
        bus._sock.send.side_effect = [5, 8]
        with patch.object(gc.select, "select", return_value=([], [bus._sock], [])):
            bus.send(self.frame())
        self.assertIsNone(bus._fault)
        self.assertEqual(bus._stats["sent_frames"], 1)
        self.assertEqual(bus._stats["sent_sdo_requests"], 1)

if __name__ == "__main__":
    unittest.main()

