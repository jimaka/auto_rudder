"""Contract and end-to-end tests for the passive sea-trial recorder."""
import base64
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

HERE = Path(__file__).resolve().parents[1] / "sea_trial"
sys.path.insert(0, str(HERE))
from audit import audit
from collect import Recorder, demo_packet, load_metadata
from protocol import QualityTracker, decode


def sample(seq=0, stamp=100):
    return {"schema_version": 1, "kind": "observation", "source_id": "ahrs",
            "clock_id": "test_clock", "seq": seq, "source_time_ns": stamp,
            "quality": [], "values": {"r_radps": 0.01}}


METADATA = {"clocks": {"test_clock": {"sync_status": "verified", "evidence": "test fixture", "max_error_ns": 0}}}


class ContractTest(unittest.TestCase):
    def test_reject_ambiguous_and_invalid_numbers(self):
        for value in (float("nan"), float("inf"), True, "0.1", None):
            event = sample()
            event["values"]["r_radps"] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                decode(json.dumps(event).encode())
        with self.assertRaises(ValueError):
            decode(b'{"kind":"observation","kind":"marker"}')
        with self.assertRaises(UnicodeError):
            decode(b'\xff')

    def test_timestamp_and_schema(self):
        for stamp in (-1, 1.5, True, 2**63):
            with self.assertRaises(ValueError):
                decode(json.dumps(sample(stamp=stamp)).encode())
        event = sample()
        event["values"] = {"speedKn": 30}
        with self.assertRaisesRegex(ValueError, "unknown field"):
            decode(json.dumps(event).encode())
        self.assertEqual(decode(json.dumps(sample(stamp=None)).encode())["source_time_ns"], None)

    def test_tracker_reorder_gap_and_clock_isolation(self):
        tracker = QualityTracker(METADATA["clocks"])
        self.assertEqual(tracker.check(sample(0, 100)), [])
        self.assertIn("sequence_gap:1", tracker.check(sample(2, 300)))
        self.assertIn("sequence_backward_or_reset", tracker.check(sample(1, 200)))
        self.assertEqual(tracker.check(sample(3, 400)), [])
        flags = tracker.check(sample(3, 400))
        self.assertIn("sequence_duplicate", flags)
        self.assertIn("source_time_not_increasing", flags)
        event = sample(0, None)
        event["clock_id"] = "other"
        self.assertIn("clock_unregistered", tracker.check(event))
        self.assertIn("source_time_missing", tracker.check(event))

    def test_verified_clock_requires_evidence(self):
        with tempfile.TemporaryDirectory() as root:
            file = Path(root) / "meta.json"
            file.write_text('{"clocks":{"c":{"sync_status":"verified"}}}')
            with self.assertRaises(ValueError):
                load_metadata(file)


class RecorderTest(unittest.TestCase):
    def test_rotation_raw_preservation_and_integrity(self):
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root) / "session"
            recorder = Recorder(folder, METADATA, "replay", chunk_records=2)
            packets = [json.dumps(sample()).encode(), b'\xffbad\n', json.dumps(sample(1, 200)).encode()]
            for raw in packets:
                recorder.record(raw, "test")
            recorder.finish("complete", "eof")
            rows = [json.loads(line) for p in sorted(folder.glob("records*")) for line in p.read_text().splitlines()]
            self.assertEqual([base64.b64decode(r["raw_base64"]) for r in rows], packets)
            self.assertEqual(len(list(folder.glob("records*"))), 2)
            self.assertEqual(audit(folder)["integrity_errors"], [])
            self.assertEqual(audit(folder)["counts"]["invalid"], 1)
            self.assertEqual(audit(folder)["streams"]["ahrs/test_clock"]["field_counts"], {"r_radps": 2})
            with self.assertRaises(FileExistsError):
                Recorder(folder, METADATA, "demo")
            with (folder / "records_000001.jsonl").open("ab") as out:
                out.write(b"truncated\n")
            self.assertTrue(audit(folder)["integrity_errors"])

    def test_incomplete_session_is_reported(self):
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root) / "session"
            recorder = Recorder(folder, METADATA, "udp")
            recorder.record(json.dumps(sample()).encode(), "test")
            recorder.finish("interrupted", "SIGINT")
            self.assertIn("session_not_complete:interrupted", audit(folder)["integrity_errors"])

    def test_cli_replay_and_demo(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            source = root / "input.jsonl"
            source.write_bytes(demo_packet(0, 100, 20) + b"\n" + b"not JSON\n")
            common = [sys.executable, str(HERE / "collect.py"), "--metadata", str(HERE / "session.example.json")]
            run = subprocess.run(common + ["--replay", str(source), "--out", str(root / "replay")], capture_output=True, text=True)
            self.assertEqual(run.returncode, 2, run.stderr)
            self.assertEqual(audit(root / "replay")["counts"]["invalid"], 1)
            run = subprocess.run(common + ["--demo", "--duration", "0.15", "--rate", "40", "--out", str(root / "demo")], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)
            report = audit(root / "demo")
            self.assertEqual(report["integrity_errors"], [])
            self.assertGreaterEqual(report["counts"]["observation"], 2)
            self.assertIn("source_quality:synthetic", report["flag_counts"])

    def test_udp_and_sigterm_flush(self):
        with tempfile.TemporaryDirectory() as root, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
            reservation.close()
            folder = Path(root) / "udp"
            process = subprocess.Popen([sys.executable, str(HERE / "collect.py"), "--udp", "127.0.0.1:" + str(port),
                "--metadata", str(HERE / "session.example.json"), "--duration", "10", "--out", str(folder)],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                deadline = time.monotonic() + 4
                while not (folder / "manifest.json").exists() and process.poll() is None and time.monotonic() < deadline:
                    time.sleep(0.02)
                self.assertTrue((folder / "manifest.json").exists())
                # The readiness line is emitted after signal handlers are installed.
                self.assertIn("Recording", process.stdout.readline())
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                    sender.sendto(json.dumps(sample()).encode(), ("127.0.0.1", port))
                deadline = time.monotonic() + 3
                while not list(folder.glob("records*")) and time.monotonic() < deadline:
                    time.sleep(0.02)
                process.terminate()
                stdout, stderr = process.communicate(timeout=4)
                self.assertEqual(process.returncode, 143, stderr)
                report = audit(folder)
                self.assertEqual(report["counts"]["observation"], 1)
                self.assertEqual(report["integrity_errors"], ["session_not_complete:interrupted"])
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()


if __name__ == "__main__":
    unittest.main()
