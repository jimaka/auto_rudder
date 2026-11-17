#!/usr/bin/env python3
"""Collect passive telemetry from UDP JSON, JSONL replay, or synthetic demo."""
import argparse
import base64
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import sys
import time

from protocol import FIELDS, QualityTracker, decode, strict_json


def atomic_json(path, value):
    temp = path.with_suffix(path.suffix + ".tmp")
    with temp.open("w", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temp, path)


def load_metadata(path):
    metadata = strict_json(path.read_text(encoding="utf-8"))
    if not isinstance(metadata, dict) or not isinstance(metadata.get("clocks"), dict):
        raise ValueError("metadata must contain a clocks object")
    for name, clock in metadata["clocks"].items():
        if not isinstance(clock, dict):
            raise ValueError("clock must be an object: " + name)
        if clock.get("sync_status") == "verified":
            if not clock.get("evidence") or type(clock.get("max_error_ns")) is not int \
                    or clock["max_error_ns"] < 0:
                raise ValueError("verified clock requires evidence and max_error_ns")
    return metadata


class Recorder:
    def __init__(self, folder, metadata, mode, chunk_records=10000, sync_seconds=1.0):
        folder.mkdir(parents=True, exist_ok=False)
        self.folder, self.chunk_records, self.sync_seconds = folder, chunk_records, sync_seconds
        self.tracker = QualityTracker(metadata["clocks"])
        self.counts, self.flags = Counter(), Counter()
        self.stream = None
        self.chunks = []
        self.in_chunk = 0
        self.last_sync = time.monotonic()
        self.manifest = {
            "schema_version": 1, "status": "running", "mode": mode,
            "started_utc_ns": time.time_ns(), "metadata": metadata,
            "collector_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            "protocol_sha256": hashlib.sha256(Path(__file__).with_name("protocol.py").read_bytes()).hexdigest(),
            "fields": FIELDS, "chunks": self.chunks,
            "training_readiness": "not_assessed",
        }
        atomic_json(folder / "manifest.json", self.manifest)

    def sync(self, force=False):
        if self.stream and (force or time.monotonic() - self.last_sync >= self.sync_seconds):
            self.stream.flush()
            os.fsync(self.stream.fileno())
            self.last_sync = time.monotonic()

    def _close_chunk(self):
        if self.stream:
            self.sync(force=True)
            self.stream.close()
            self.stream = None
            self.chunks[-1].update(records=self.in_chunk, sha256=self.digest.hexdigest())

    def record(self, raw, peer, received=None):
        utc_ns, mono_ns = received or (time.time_ns(), time.monotonic_ns())
        event, error, flags = None, None, []
        try:
            event = decode(raw)
            flags = self.tracker.check(event)
        except (ValueError, UnicodeError, OverflowError, RecursionError) as exc:
            error = str(exc)[:1000]
            flags = ["packet_invalid"]
        row = {
            "record_index": self.counts["packets"], "received_utc_ns": utc_ns,
            "received_monotonic_ns": mono_ns, "peer": peer,
            "raw_base64": base64.b64encode(raw).decode("ascii"),
            "event": event, "flags": flags, "error": error,
        }
        if self.stream is None or self.in_chunk >= self.chunk_records:
            self._close_chunk()
            filename = "records_%06d.jsonl" % (len(self.chunks) + 1)
            self.stream = (self.folder / filename).open("xb")
            self.chunks.append({"file": filename})
            self.in_chunk, self.digest = 0, hashlib.sha256()
        encoded = (json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n").encode()
        self.stream.write(encoded)
        self.digest.update(encoded)
        self.in_chunk += 1
        self.counts["packets"] += 1
        self.counts["invalid" if event is None else event["kind"]] += 1
        self.flags.update(flags)
        self.sync()

    def finish(self, status, reason):
        self._close_chunk()
        self.manifest.update(status=status, stop_reason=reason, ended_utc_ns=time.time_ns(),
                             counts=dict(self.counts), flag_counts=dict(self.flags))
        atomic_json(self.folder / "manifest.json", self.manifest)


def demo_packet(index, start_ns, rate):
    """Telemetry-shaped signals, not an MMG simulation or training dataset."""
    t = index / rate
    event = {
        "schema_version": 1, "kind": "observation", "source_id": "demo",
        "clock_id": "demo_clock", "seq": index,
        "source_time_ns": start_ns + round(t * 1e9), "quality": ["synthetic"],
        "values": {"sog_mps": 16.0 + 0.1 * math.sin(t),
                   "heading_true_rad": 0.03 * math.sin(t / 3),
                   "r_radps": 0.01 * math.cos(t / 3),
                   "rudder_actual_rad": 0.02 * math.sin(t / 2),
                   "shaft_port_rps": 30.0, "shaft_stbd_rps": 30.0},
    }
    return json.dumps(event).encode()


def positive_float(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("must be finite and > 0")
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--udp", metavar="HOST:PORT", help="bind a local IPv4 address; no transmit")
    mode.add_argument("--replay", type=Path, help="one protocol event per line; no timing emulation")
    mode.add_argument("--demo", action="store_true", help="synthetic pipeline test only")
    parser.add_argument("--metadata", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True, help="new session directory (must not exist)")
    parser.add_argument("--duration", type=positive_float, default=60.0, help="maximum wall seconds, default 60")
    parser.add_argument("--rate", type=positive_float, default=20.0, help="demo rate Hz")
    parser.add_argument("--chunk-records", type=int, default=10000)
    parser.add_argument("--sync-seconds", type=positive_float, default=1.0)
    args = parser.parse_args(argv)
    if args.chunk_records < 1:
        parser.error("--chunk-records must be > 0")
    sock, replay, recorder = None, None, None
    stopping = []
    old_handlers = {}
    status, reason, exit_code = "complete", "duration", 0
    try:
        metadata = load_metadata(args.metadata)
        if args.udp:
            host, port = args.udp.rsplit(":", 1)
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind((host, int(port)))
            sock.settimeout(0.2)
        if args.replay:
            replay = args.replay.open("rb")
        recorder = Recorder(args.out, metadata, "udp" if sock else "replay" if replay else "demo",
                            args.chunk_records, args.sync_seconds)
        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.signal(sig, lambda signum, frame: stopping.append(signum))
        print("Recording to " + str(args.out), flush=True)
        start, start_ns, index = time.monotonic(), time.time_ns(), 0
        deadline = start + args.duration
        while not stopping and time.monotonic() < deadline:
            if sock:
                try:
                    raw, peer = sock.recvfrom(65535)
                    received = (time.time_ns(), time.monotonic_ns())
                except socket.timeout:
                    recorder.sync()
                    continue
                recorder.record(raw, "%s:%s" % peer, received)
            elif replay:
                raw = replay.readline()
                if not raw:
                    reason = "eof"
                    break
                recorder.record(raw, "replay:" + str(args.replay))
            else:
                next_sample = start + index / args.rate
                if time.monotonic() < next_sample:
                    time.sleep(min(0.05, next_sample - time.monotonic()))
                    continue
                recorder.record(demo_packet(index, start_ns, args.rate), "synthetic")
                index += 1
        if stopping:
            status, reason, exit_code = "interrupted", signal.Signals(stopping[0]).name, 128 + stopping[0]
        elif recorder.counts["packets"] == 0:
            reason, exit_code = "no_packets", 2
        elif recorder.counts["invalid"]:
            exit_code = 2
    except (OSError, ValueError, OverflowError) as exc:
        status, reason, exit_code = "error", str(exc), 1
        print("Collector error: " + reason, file=sys.stderr)
    finally:
        if sock:
            sock.close()
        if replay:
            replay.close()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        if recorder:
            try:
                recorder.finish(status, reason)
            except OSError as exc:
                print("Finalization failed; session is incomplete: " + str(exc), file=sys.stderr)
                exit_code = 1
    if recorder:
        print(json.dumps({"status": status, "stop_reason": reason, "counts": recorder.counts,
                          "training_readiness": "not_assessed"}, ensure_ascii=False))
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
