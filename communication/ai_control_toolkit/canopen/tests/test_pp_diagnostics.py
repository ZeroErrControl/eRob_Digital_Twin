"""No adapter, bus connection, receiver thread, or physical drive is created."""
from pathlib import Path
import ast
import gc
import json
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import canopen
import zeroerr_canopen as co
import pp_diagnostics as diag


class MemoryTransport:
    """Exact expedited SDO bytes. ACK-only plant deliberately never moves."""
    def __init__(self, network):
        self.network = network
        self.od = canopen.import_od(str(co.EDS), 11)
        self.requests = []
        self.values = {0x6040: 0x2F, 0x6041: 0x637, 0x607A: 804048,
                       0x6064: 804047, 0x6062: 804047, 0x606B: 0,
                       0x606C: 0, 0x60F4: 0, 0x6078: 0, 0x603F: 0,
                       0x1001: 0, 0x6061: 1}
        self.fail_index = None

    def send(self, message):
        request = bytes(message.data)
        self.requests.append((message.arbitration_id, request.hex()))
        command, index, sub = struct.unpack_from("<BHB", request)
        if index == self.fail_index:
            response = struct.pack("<BHBL", 0x80, index, sub, 0x06020000)
        elif command == 0x40:
            raw = self.od[index].encode_raw(self.values[index])
            response = struct.pack("<BHB", 0x43 | ((4 - len(raw)) << 2), index, sub) + raw.ljust(4, b"\0")
        elif command & 0xE0 == 0x20:
            size = 4 - ((command >> 2) & 3)
            self.values[index] = self.od[index].decode_raw(request[4:4 + size])
            if index == 0x6040:
                if self.values[index] & 0x10:
                    self.values[0x6041] |= 0x1000
                    self.values[0x6041] &= ~0x400
                else:
                    self.values[0x6041] &= ~0x1000
            response = struct.pack("<BHB4x", 0x60, index, sub)
        else:
            raise AssertionError(f"Unexpected request {request.hex()}")
        self.network.notify(0x58B, response, 1234.5)

    def shutdown(self):
        pass


def memory_session(output=None):
    session = object.__new__(co.Session)  # no __init__, no make_bus/connect
    session.args = SimpleNamespace(stop_position_tolerance=728)
    session.stage, session.current_object, session.operation = "offline", None, None
    session.observed, session.observed_by_node = {}, {}
    session.nmt_requested, session.last_download = None, None
    session.command_log, session.api_log = [], []
    session.read_only = False
    session.pp_diagnostics = diag.Recorder(output) if output else None
    network = (diag.DiagnosticNetwork(session.pp_diagnostics) if output else canopen.Network())
    transport = MemoryTransport(network)
    network.bus = transport
    client = co.ContextSdoClient(0x60B, 0x58B, transport.od, session, 11)
    client.network = network
    client.MAX_RETRIES = 1
    network.subscribe(0x58B, client.on_response)
    session.node = SimpleNamespace(id=11, object_dictionary=transport.od, sdo=client)
    session.nodes = {11: session.node}
    session.network = network
    return session, transport


def injected_client(frames, recorder=None):
    session = SimpleNamespace(read_only=False, command_log=[], last_download=None,
                              current_object=None, operation=None, pp_diagnostics=recorder,
                              error_context=lambda: {})
    client = co.ContextSdoClient(0x60B, 0x58B, canopen.ObjectDictionary(), session, 11)
    requests = []
    def send(can_id, request):
        requests.append((can_id, bytes(request).hex()))
        for raw in frames:
            client.on_response(0x58B, bytes.fromhex(raw), 1234.5)
    client.network = SimpleNamespace(send_message=send)
    return session, client, requests


class SdoEvidenceTests(unittest.TestCase):
    def scripted_client(self, frames):
        session, client, requests = injected_client([])
        frames = list(frames)
        def send(can_id, request):
            requests.append((can_id, bytes(request).hex()))
            if frames:
                client.on_response(0x58B, bytes.fromhex(frames.pop(0)), 1234.5)
        client.network = SimpleNamespace(send_message=send)
        client.MAX_RETRIES, client.RESPONSE_TIMEOUT = 1, .001
        return session, client, requests

    def test_wrong_download_object_and_subindex_fail_without_retry(self):
        for raw in ("607a600000000000", "6040600100000000"):
            session, client, requests = injected_client([raw])
            with self.assertRaises(co.SdoResponseMismatchError):
                client.download(0x6040, 0, b"\x2f\x00")
            self.assertEqual(len(requests), 1)
            self.assertEqual(session.command_log[0]["status"], "failed_or_unknown")
            self.assertEqual(session.command_log[0]["raw_response"]["hex"], raw)
            self.assertIsNone(session.last_download)

    def test_later_matching_frame_cannot_hide_consumed_wrong_frame(self):
        wrong, right = "607a600000000000", "6040600000000000"
        session, client, requests = injected_client([wrong, right])
        with self.assertRaises(co.SdoResponseMismatchError):
            client.download(0x6040, 0, b"\x2f\x00")
        self.assertEqual(client.last_response["hex"], wrong)
        self.assertEqual(client.last_received_response["hex"], right)
        self.assertEqual(session.command_log[0]["raw_response"]["hex"], wrong)
        self.assertEqual(len(requests), 1)

    def test_valid_download_keeps_first_consumed_response(self):
        right, unrelated = "6040600000000000", "607a600000000000"
        session, client, requests = injected_client([right, unrelated])
        client.download(0x6040, 0, b"\x2f\x00")
        self.assertEqual(session.command_log[0]["status"], "sdo_acknowledged")
        self.assertEqual(session.last_download["raw_response"]["hex"], right)
        self.assertEqual(client.last_received_response["hex"], unrelated)

    def test_same_object_stale_frame_is_visible_but_not_magically_identified(self):
        stale, fresh = "4b41600037120000", "4b41600037020000"
        session, client, requests = injected_client([stale, fresh])
        self.assertEqual(int.from_bytes(client.upload(0x6041, 0), "little"), 0x1237)
        self.assertEqual(client.last_response["hex"], stale)
        self.assertEqual(client.last_received_response["hex"], fresh)

    def test_short_frame_preserved_before_validation_failure(self):
        session, client, requests = injected_client(["60406000"])
        with self.assertRaises(ValueError):
            client.download(0x6040, 0, b"\x2f\x00")
        self.assertEqual(client.last_response["hex"], "60406000")
        self.assertEqual(len(requests), 1)

    def test_matching_abort_preserved_and_wrong_object_abort_rejected(self):
        for index, error in ((0x6040, co.SdoAbortedError), (0x607A, co.SdoResponseMismatchError)):
            raw = struct.pack("<BHBL", 0x80, index, 0, 0x06020000).hex()
            session, client, requests = injected_client([raw])
            with self.assertRaises(error):
                client.download(0x6040, 0, b"\x2f\x00")
            self.assertEqual(session.command_log[0]["raw_response"]["hex"], raw)
            self.assertEqual(len(requests), 1)

    def test_segmented_abort_matches_transaction_not_segment_bytes(self):
        for upload in (False, True):
            for index, error in ((0x2000, co.SdoAbortedError), (0x2001, co.SdoResponseMismatchError)):
                initial = "4100200009000000" if upload else "6000200000000000"
                abort = struct.pack("<BHBL", 0x80, index, 0, 0x06020000).hex()
                session, client, requests = self.scripted_client([initial, abort])
                with self.assertRaises(error):
                    if upload:
                        client.upload(0x2000, 0)
                    else:
                        client.download(0x2000, 0, b"123456789")
                gc.collect()
                self.assertEqual(len(requests), 2)
                self.assertEqual(client.last_response["hex"], abort)

    def test_failed_segmented_initialization_has_no_close_or_gc_transmission(self):
        session, client, requests = self.scripted_client(["6001200000000000"])
        with self.assertRaises(co.SdoResponseMismatchError):
            client.download(0x2000, 0, b"123456789")
        gc.collect()
        self.assertEqual(requests, [(0x60B, "2100200009000000")])
        self.assertIn("SdoResponseMismatchError", session.command_log[0]["error"])

    def test_failed_transfer_does_not_block_new_explicit_stop_transaction(self):
        session, client, requests = self.scripted_client([
            "6000200000000000", "8001200000000206", "6040600000000000"])
        with self.assertRaises(co.SdoResponseMismatchError):
            client.download(0x2000, 0, b"123456789")
        gc.collect()
        client.download(0x6040, 0, b"\x2f\x01")
        self.assertEqual(len(requests), 3)
        self.assertEqual(requests[-1], (0x60B, "2b4060002f010000"))
        self.assertEqual([r["status"] for r in session.command_log], ["failed_or_unknown", "sdo_acknowledged"])

    def test_valid_segmented_upload_and_download_keep_wire_sequence(self):
        session, client, requests = self.scripted_client([
            "6000200000000000", "2000000000000000", "3000000000000000"])
        client.download(0x2000, 0, b"123456789")
        self.assertEqual([r[1] for r in requests], ["2100200009000000", "0031323334353637", "1b38390000000000"])
        session, client, requests = self.scripted_client([
            "4100200009000000", "0031323334353637", "1b38390000000000"])
        self.assertEqual(client.upload(0x2000, 0), b"123456789")
        self.assertEqual([r[1] for r in requests], ["4000200000000000", "6000000000000000", "7000000000000000"])

    def test_identity_direct_queue_consumption_is_recorded(self):
        session, client, requests = self.scripted_client([
            "4108100009000000", "0031323334353637", "1b38390000000000"])
        session.network = SimpleNamespace(bus=SimpleNamespace())
        self.assertEqual(client.upload(0x1008, 0), b"123456789")
        self.assertEqual(client.last_response["hex"], "1b38390000000000")
        self.assertIn("consumed", client.last_response)


class DiagnosticTests(unittest.TestCase):
    def test_opt_in_does_not_change_any_read_or_write_request(self):
        plain, plain_bus = memory_session()
        traced, trace_bus = memory_session("unused.json")
        a = plain.pp_setpoint(799679, 728)
        b = traced.pp_setpoint(799679, 728)
        self.assertEqual(plain_bus.requests, trace_bus.requests)
        writes = [raw for _, raw in trace_bus.requests if int(raw[:2], 16) & 0xE0 == 0x20]
        self.assertEqual(writes, ["2b4060002f000000", "237a6000bf330c00",
                                  "2b4060003f000000", "2b4060002f000000"])
        self.assertFalse(a["arrival_confirmed"])
        self.assertFalse(b["arrival_confirmed"])
        self.assertEqual(traced.read("Pos"), 804047)  # ACK is not motion
        phases = {e["phase"] for e in traced.pp_diagnostics.events}
        self.assertTrue({"pp_preparation", "pp_wait_ack_low", "pp_wait_ack_high",
                         "pp_wait_ack_release"}.issubset(phases))

    def test_snapshot_is_explicit_read_only_and_never_reads_60fc(self):
        session, bus = memory_session("unused.json")
        session.pp_setpoint(799679, 728)
        before = len(bus.requests)
        snap = session.pp_diagnostic_snapshot("after_handshake")
        extra = bus.requests[before:]
        self.assertTrue(snap["complete"])
        self.assertEqual(len(extra), len(diag.SNAPSHOT_REFS))
        self.assertTrue(all(raw.startswith("40") for _, raw in extra))
        self.assertFalse(any(raw[2:6] == "fc60" for _, raw in extra))
        self.assertEqual({r["ref"]: r["value"] for r in snap["samples"]}["0x606B:0"], 0)
        self.assertEqual(snap["unsupported"][0]["read_attempted"], False)
        events = session.pp_diagnostics.report()["events"]
        self.assertTrue(all("hex" in e for e in events if e["kind"] in ("tx_attempt", "rx")))
        self.assertTrue(any(e["kind"] == "sdo_consumed" for e in events))

    def test_snapshot_never_runs_inside_handshake(self):
        session, bus = memory_session("unused.json")
        session.pp_diagnostics.phase = "pp_wait_ack_high"
        with self.assertRaises(ValueError):
            session.pp_diagnostic_snapshot("not_allowed")
        self.assertEqual(bus.requests, [])

    def test_snapshot_read_error_stops_further_diagnostic_reads(self):
        session, bus = memory_session("unused.json")
        bus.fail_index = 0x6062
        snap = session.pp_diagnostic_snapshot("unsupported_drive_object")
        self.assertFalse(snap["complete"])
        self.assertEqual(len(bus.requests), 5)
        self.assertIn("SdoAbortedError", snap["samples"][-1]["error"])
        self.assertNotIn("0x606B:0", [r["ref"] for r in snap["samples"]])

    def test_bounded_buffer_reports_loss(self):
        recorder = diag.Recorder("unused.json", capacity=2)
        for number in range(3):
            recorder.event("test", value=number)
        report = recorder.report()
        self.assertFalse(report["complete_history"])
        self.assertEqual(report["dropped_oldest_events"], 1)
        self.assertEqual([e["sequence"] for e in report["events"]], [2, 3])

    def test_close_saves_standalone_evidence_and_preserves_command_log(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "diag.json"
            session, bus = memory_session(path)
            session.pp_setpoint(799679, 728)
            session.pp_diagnostic_snapshot("after_handshake")
            commands = list(session.command_log)
            session.close()
            result = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(result["purpose"], "evidence_only")
            self.assertTrue(result["complete_history"])
            self.assertEqual(session.command_log, commands)

    def test_capture_flag_is_opt_in(self):
        default = co.parser().parse_args(["dictionary"])
        enabled = co.parser().parse_args(["--pp-diagnostics-output", "evidence.json", "dictionary"])
        self.assertIsNone(default.pp_diagnostics_output)
        self.assertEqual(enabled.pp_diagnostics_output, "evidence.json")


if __name__ == "__main__":
    unittest.main()
