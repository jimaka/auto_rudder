#!/usr/bin/env python3
"""Audit one closed ROS1 trial run; file integrity is not training readiness."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

from archive import atomic_json, sha256_file, utc_now
from trial_plan import CORE_TOPICS, EVENT_TOPIC, METADATA_TOPIC


def audit_run(folder, verify_hashes=True):
    folder = Path(folder).resolve()
    errors, warnings = [], []
    counts, types = Counter(), {}
    try:
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return {"integrity_errors": ["manifest_unreadable:" + str(exc)],
                "training_readiness": "not_assessed"}
    run_id = manifest.get("run", {}).get("run_id")
    if manifest.get("status") != "closed":
        errors.append("run_not_cleanly_closed:" + str(manifest.get("status")))
    active = sorted(path.name for path in folder.glob("*.active"))
    if active:
        errors.append("active_bag_files:" + ",".join(active))
    expected_files = {item["file"]: item for item in manifest.get("bag_files", [])}
    bags = sorted(folder.glob("raw_*.bag"))
    if not bags:
        errors.append("no_bag_files")
    for path in bags:
        expected = expected_files.get(path.name)
        if expected is None:
            errors.append("bag_not_in_manifest:" + path.name)
        elif verify_hashes and sha256_file(path) != expected.get("sha256"):
            errors.append("bag_sha256_mismatch:" + path.name)
    try:
        import rosbag
    except ImportError as exc:
        errors.append("rosbag_python_unavailable:" + str(exc))
        rosbag = None
    metadata_seen = 0
    if rosbag is not None:
        for path in bags:
            try:
                with rosbag.Bag(str(path), "r") as bag:
                    for topic, message, stamp in bag.read_messages():
                        counts[topic] += 1
                        types[topic] = message._type
                        if topic == EVENT_TOPIC:
                            event = json.loads(message.data)
                            if event.get("run_id") != run_id:
                                errors.append("event_run_id_mismatch:" + path.name)
                        elif topic == METADATA_TOPIC:
                            payload = json.loads(message.data)
                            if payload.get("run", {}).get("run_id") != run_id:
                                errors.append("metadata_run_id_mismatch:" + path.name)
                            metadata_seen += 1
            except Exception as exc:
                errors.append("bag_read_error:%s:%s" % (path.name, str(exc)[:500]))
    for topic in CORE_TOPICS:
        if counts[topic] == 0:
            errors.append("required_topic_has_no_messages:" + topic)
    for topic in manifest.get("topics", []):
        if topic not in CORE_TOPICS and counts[topic] == 0:
            warnings.append("optional_topic_has_no_messages:" + topic)
    if metadata_seen == 0:
        errors.append("run_metadata_missing_from_bag")
    event_file = folder / "events.jsonl"
    try:
        for line_number, line in enumerate(event_file.read_text(encoding="utf-8").splitlines(), 1):
            event = json.loads(line)
            if event.get("run_id") != run_id:
                errors.append("jsonl_run_id_mismatch:%d" % line_number)
    except (OSError, ValueError) as exc:
        errors.append("events_jsonl_error:" + str(exc))
    return {
        "schema_version": 1,
        "audited_utc": utc_now(),
        "run_id": run_id,
        "split": manifest.get("run", {}).get("split"),
        "coverage_status": manifest.get("coverage_status"),
        "training_readiness": "not_assessed",
        "clock_sync_status": "not_verified_by_this_tool",
        "integrity_errors": sorted(set(errors)),
        "warnings": sorted(set(warnings)),
        "message_counts": dict(counts),
        "message_types": types,
        "bag_files": [path.name for path in bags],
        "note": "通过仅表示文件与 run_id 可追溯；不表示动作达标、时钟同步或参数可辨识。",
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--out", type=Path, help="default: RUN_DIR/quality_report.json")
    parser.add_argument("--skip-hashes", action="store_true", help="read bags but skip SHA-256 recalculation")
    args = parser.parse_args(argv)
    output = args.out or args.run_dir / "quality_report.json"
    report = audit_run(args.run_dir, verify_hashes=not args.skip_hashes)
    if output.exists():
        print("拒绝覆盖已有报告：" + str(output), file=sys.stderr)
        return 1
    output.parent.mkdir(parents=True, exist_ok=True)
    atomic_json(output, report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 2 if report["integrity_errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
