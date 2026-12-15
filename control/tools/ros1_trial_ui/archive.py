"""Append-only run metadata, event log and bag checksums."""
import hashlib
import json
import os
from pathlib import Path
import threading
import time
from datetime import datetime, timezone

from trial_plan import SOURCE_DOCUMENT


def host_time_ns():
    return time.time_ns()


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def atomic_json(path, payload):
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


class RunArchive:
    def __init__(self, output_root, config, topics, topic_types):
        self.folder = Path(output_root).expanduser().resolve() / config["run_id"]
        self.manifest_path = self.folder / "manifest.json"
        self.event_path = self.folder / "events.jsonl"
        self._event_stream = None
        self._lock = threading.Lock()
        source_hashes = {}
        for pattern in ("*.py", "*.json"):
            for source in Path(__file__).parent.glob(pattern):
                source_hashes[source.name] = sha256_file(source)
        self.manifest = {
            "schema_version": 1,
            "status": "created",
            "source_document": SOURCE_DOCUMENT,
            "created_utc": utc_now(),
            "created_host_time_ns": host_time_ns(),
            "training_readiness": "not_assessed",
            "timebase": {
                "event_host_time_ns": "operator host Unix time",
                "event_ros_time_ns": "ROS time; may be simulated and must be checked",
                "bag_message_time": "rosbag receive time; original message headers remain unchanged",
                "clock_sync_status": "not_verified_by_this_tool",
            },
            "run": config,
            "topics": topics,
            "topic_types_at_start": topic_types,
            "segments": [],
            "event_count": 0,
            "bag_files": [],
            "source_sha256": source_hashes,
            "quality_flags": [],
        }

    def create(self):
        self.folder.parent.mkdir(parents=True, exist_ok=True)
        self.folder.mkdir(parents=False, exist_ok=False)
        self._event_stream = self.event_path.open("x", encoding="utf-8")
        self._write_manifest()
        return self.folder

    def _write_manifest(self):
        atomic_json(self.manifest_path, self.manifest)

    def set_recording(self, ros_time_ns):
        first_segment = {
            "segment_id": self.manifest["run"]["segment_id"],
            "plan_cell_id": self.manifest["run"]["plan_cell_id"],
            "started_host_time_ns": host_time_ns(),
            "started_ros_time_ns": ros_time_ns,
            "ended_host_time_ns": None,
            "ended_ros_time_ns": None,
        }
        self.manifest["segments"].append(first_segment)
        self.manifest.update(status="recording", started_utc=utc_now(),
                             started_host_time_ns=host_time_ns(),
                             started_ros_time_ns=ros_time_ns)
        self._write_manifest()

    def append_event(self, event_type, note="", coverage_status=None):
        with self._lock:
            run = self.manifest["run"]
            segment = self.manifest["segments"][-1]
            event = {
                "schema_version": 1,
                "event": event_type,
                "run_id": run["run_id"],
                "action_id": run["action_id"],
                "split": run["split"],
                "session_id": run["session_id"],
                "segment_id": segment["segment_id"],
                "plan_cell_id": segment["plan_cell_id"],
                "host_time_ns": host_time_ns(),
                "host_utc": utc_now(),
                "note": note.strip(),
            }
            if coverage_status is not None:
                event["coverage_status"] = coverage_status
            if not self._event_stream or self._event_stream.closed:
                raise RuntimeError("事件日志尚未打开或已经关闭")
            self._event_stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")
            self._event_stream.flush()
            os.fsync(self._event_stream.fileno())
            self.manifest["event_count"] += 1
            return event

    def new_segment(self, plan_cell_id, ros_time_ns):
        if not plan_cell_id.strip():
            raise ValueError("plan_cell_id 不能为空")
        with self._lock:
            previous = self.manifest["segments"][-1]
            previous["ended_host_time_ns"] = host_time_ns()
            previous["ended_ros_time_ns"] = ros_time_ns
            segment_id = "seg%03d" % (len(self.manifest["segments"]) + 1)
            self.manifest["segments"].append({
                "segment_id": segment_id,
                "plan_cell_id": plan_cell_id.strip(),
                "started_host_time_ns": host_time_ns(),
                "started_ros_time_ns": ros_time_ns,
                "ended_host_time_ns": None,
                "ended_ros_time_ns": None,
            })
            self.manifest["run"]["segment_id"] = segment_id
            self.manifest["run"]["plan_cell_id"] = plan_cell_id.strip()
            self._write_manifest()
            return segment_id

    def finish(self, coverage_status, ros_time_ns, recorder_exit_code, note=""):
        with self._lock:
            if self.manifest["status"] not in ("recording", "stopping"):
                raise RuntimeError("采集未处于可收尾状态")
            if self.manifest["segments"]:
                segment = self.manifest["segments"][-1]
                segment["ended_host_time_ns"] = host_time_ns()
                segment["ended_ros_time_ns"] = ros_time_ns
            self.manifest.update(
                status="closed" if recorder_exit_code == 0 else "recorder_error",
                coverage_status=coverage_status,
                final_note=note.strip(),
                ended_utc=utc_now(),
                ended_host_time_ns=host_time_ns(),
                ended_ros_time_ns=ros_time_ns,
                recorder_exit_code=recorder_exit_code,
                duration_host_s=(host_time_ns() - self.manifest["started_host_time_ns"]) / 1e9,
            )
            if recorder_exit_code != 0:
                self.manifest["quality_flags"].append("rosbag_exit_nonzero")
            if coverage_status != "completed":
                self.manifest["quality_flags"].append("coverage_" + coverage_status)
            if self._event_stream and not self._event_stream.closed:
                self._event_stream.flush()
                os.fsync(self._event_stream.fileno())
                self._event_stream.close()
            bags = sorted(path for path in self.folder.glob("raw_*.bag") if path.is_file())
            self.manifest["bag_files"] = [{
                "file": path.name,
                "bytes": path.stat().st_size,
                "sha256": sha256_file(path),
            } for path in bags]
            active = [path.name for path in self.folder.glob("*.active")]
            self.manifest["active_files_after_close"] = active
            if active:
                self.manifest["quality_flags"].append("active_bag_after_close")
            self._write_manifest()
            return self.manifest

    def fail(self, reason):
        self.manifest["status"] = "error"
        self.manifest["error"] = reason[:2000]
        self.manifest["ended_utc"] = utc_now()
        self.manifest["quality_flags"].append("startup_or_runtime_error")
        if self._event_stream and not self._event_stream.closed:
            self._event_stream.close()
        self._write_manifest()
