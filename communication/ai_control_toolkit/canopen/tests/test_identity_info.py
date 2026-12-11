"""Identity extension tests: fake replies and loopback sockets only."""
import contextlib
from pathlib import Path
import queue
import struct
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import can
from canopen.sdo.exceptions import SdoAbortedError, SdoCommunicationError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import identity_info as ident
import gcan212_bus as gc
import zeroerr_canopen as co
from test_gcan212 import Gateway, request

class Client:
    def __init__(self, responses):
        self.feed = iter(responses)
        self.responses = queue.Queue()
        self.sent, self.finished = [], []
        self.rx_cobid, self.node_id, self.RESPONSE_TIMEOUT = 0x60A, 10, .005
        self.session = SimpleNamespace(network=SimpleNamespace(bus=SimpleNamespace(finish_identity_upload=self.finished.append)))
        self.network = SimpleNamespace(send_message=self.send)
    def send(self, cobid, data):
        self.sent.append((cobid, bytes(data)))
        answer = next(self.feed, None)
        if answer is not None:
            self.responses.put(bytes.fromhex(answer) if isinstance(answer, str) else answer)

class IdentityTests(unittest.TestCase):
    def test_firmware_segmented(self):
        c = Client(["410a10000a000000", "0035353034303331", "1937310000000000"])
        self.assertEqual(ident.upload_text(c, 0x100A), b"550403171\0")
        self.assertEqual([data[0] for _,data in c.sent], [0x40,0x60,0x70])
        self.assertEqual(c.finished,[10])
    def test_expedited_text(self):
        self.assertEqual(ident.upload_text(Client(["4308100065526f62"]),0x1008),b"eRob")
    def test_unknown_size_bounded(self):
        self.assertEqual(ident.upload_text(Client(["4008100000000000","0765526f62000000"]),0x1008),b"eRob")
    def test_valid_abort(self):
        with self.assertRaises(SdoAbortedError):
            ident.upload_text(Client(["8009100000000206"]),0x1009)
    def test_wrong_object_abort(self):
        with self.assertRaisesRegex(ValueError,"another object"):
            ident.upload_text(Client(["8008100000000206"]),0x1009)
    def test_timeout_sends_no_abort_or_retry(self):
        c=Client([])
        with self.assertRaises(SdoCommunicationError):ident.upload_text(c,0x1009)
        self.assertEqual(len(c.sent),1)
        self.assertEqual(c.finished,[10])
    def test_wrong_toggle_and_lengths(self):
        for first,seg in [("4108100005000000","1565526f62000000"),
                          ("4108100005000000","0765526f62000000"),
                          ("4108100001000000","0565526f62000000"),
                          ("4108100005000000","0200000000000000")]:
            with self.subTest(seg=seg),self.assertRaises(ValueError):
                ident.upload_text(Client([first,seg]),0x1008)
    def test_declared_oversize_stops_before_segment(self):
        c=Client(["4108100081000000"])
        with self.assertRaises(ValueError):ident.upload_text(c,0x1008)
        self.assertEqual(len(c.sent),1)
    def test_unknown_size_cannot_run_forever(self):
        c=Client(["4008100000000000"]+[bytes([((i%2)<<4)])+b"1234567" for i in range(19)])
        with self.assertRaises(ValueError):ident.upload_text(c,0x1008)
        self.assertEqual(len(c.sent),20)
    def test_queued_reply_rejected_without_send(self):
        c=Client([]);c.responses.put(bytes(8))
        with self.assertRaisesRegex(ValueError,"queued"):ident.upload_text(c,0x1008)
        self.assertEqual(c.sent,[])
    def test_firmware_is_not_revision_number(self):
        old=ident.firmware_details("550403171")
        self.assertEqual(old["build_time"],"2025-04-03T17")
        self.assertEqual(old["protocol"],"CANopen")
        self.assertFalse(old["full_model_read_gate"])
        self.assertTrue(ident.firmware_details("550617151")["full_model_read_gate"])
        for text in ["131345","550231171","950403171","550403175","V4"]:
            self.assertFalse(ident.firmware_details(text)["decoded"])

class GateTests(unittest.TestCase):
    def setUp(self):
        self.bus=gc.GCan212Bus.__new__(gc.GCan212Bus)
        self.bus._identity_uploads={}
        self.bus._send_lock=threading.Lock()
    def msg(self,cs=0x60,node=1):
        return can.Message(arbitration_id=0x600+node,is_extended_id=False,data=bytes([cs])+bytes(7))
    def test_initial_then_ordered_segments(self):
        self.bus._require_readonly_upload(request(0x100A,0))
        self.bus._require_readonly_upload(self.msg())
        self.bus._require_readonly_upload(self.msg(0x70))
        self.bus.finish_identity_upload(1)
        with self.assertRaises(can.CanOperationError):self.bus._require_readonly_upload(self.msg())
    def test_segment_requires_node_and_initial(self):
        for node in (1,2):
            with self.assertRaises(can.CanOperationError):self.bus._require_readonly_upload(self.msg(node=node))
        self.bus._require_readonly_upload(request(0x1008,0))
        with self.assertRaises(can.CanOperationError):self.bus._require_readonly_upload(self.msg(node=2))
    def test_wrong_toggle_expiry_and_bound(self):
        for variant in ("toggle","expired","bound"):
            self.bus._require_readonly_upload(request(0x1008,0))
            if variant=="expired":self.bus._identity_uploads[1]["deadline"]=0
            if variant=="bound":self.bus._identity_uploads[1]["remaining"]=0
            with self.assertRaises(can.CanOperationError):
                self.bus._require_readonly_upload(self.msg(0x70 if variant=="toggle" else 0x60))
    def test_writes_nmt_custom_never_allowed(self):
        for ident_,payload in [(0,bytes([1,0])),(0x601,bytes.fromhex("2b4060000f000000")),(0x641,bytes.fromhex("00e8"))]:
            with self.assertRaises(can.CanOperationError):
                self.bus._require_readonly_upload(can.Message(arbitration_id=ident_,data=payload,is_extended_id=False))

class LoopbackTests(unittest.TestCase):
    def test_real_context_client_segmented_over_readonly_gateway(self):
        replies=iter(["410a10000a000000","0035353034303331","1937310000000000"])
        def responder(record):
            msg=gc.decode_record(record)
            return gc.encode_frame(can.Message(arbitration_id=msg.arbitration_id-0x80,is_extended_id=False,
                                              data=bytes.fromhex(next(replies))))
        with Gateway(responder) as gw:
            bus=gw.bus()
            args=co.parser().parse_args(["--interface","gcan212","--channel","192.168.1.10:4001",
                                         "--can-id","10","identity-state"])
            session=co.Session(args,bus=bus)
            try:
                self.assertEqual(session.node.sdo.upload(0x100A,0),b"550403171\0")
                self.assertEqual(session.command_log,[])
                self.assertEqual(bus._identity_uploads,{})
            finally:session.close()
            self.assertEqual([gc.decode_record(r).data[0] for r in gw.records],[0x40,0x60,0x70])

if __name__=="__main__":
    unittest.main()
