#!/usr/bin/env python3
"""Audit recording integrity and telemetry coverage, without inventing synchrony."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from protocol import strict_json


def audit(folder):
    manifest = strict_json((folder / "manifest.json").read_text(encoding="utf-8"))
    errors, flags, counts, streams = [], Counter(), Counter(), {}
    declared = {entry["file"]: entry for entry in manifest.get("chunks", [])}
    actual = {path.name: path for path in folder.glob("records_*.jsonl")}
    if set(declared) != set(actual):
        errors.append("chunk_list_mismatch")
    if manifest.get("status") != "complete":
        errors.append("session_not_complete:" + str(manifest.get("status")))
    index = 0
    for name, path in sorted(actual.items()):
        digest, records = hashlib.sha256(), 0
        with path.open("rb") as source:
            for raw in source:
                digest.update(raw)
                records += 1
                try:
                    row = strict_json(raw)
                    if row["record_index"] != index:
                        errors.append(name + ":record_index_mismatch:" + str(records))
                    index += 1
                    flags.update(row["flags"])
                    counts["packets"] += 1
                    event = row["event"]
                    if event is None:
                        counts["invalid"] += 1
                        continue
                    counts[event["kind"]] += 1
                    if event["kind"] != "observation":
                        continue
                    key = event["source_id"] + "/" + event["clock_id"]
                    stats = streams.setdefault(key, {
                        "observations": 0, "field_counts": Counter(), "source_timed_observations": 0,
                        "first_source_ns": None, "last_source_ns": None,
                        "min_positive_interval_ns": None, "max_positive_interval_ns": None,
                        "first_receive_ns": row["received_monotonic_ns"],
                        "last_receive_ns": row["received_monotonic_ns"],
                    })
                    stats["observations"] += 1
                    stats["field_counts"].update(event["values"].keys())
                    stats["last_receive_ns"] = row["received_monotonic_ns"]
                    stamp = event["source_time_ns"]
                    if stamp is not None:
                        stats["source_timed_observations"] += 1
                        if stats["first_source_ns"] is None:
                            stats["first_source_ns"] = stamp
                        previous = stats["last_source_ns"]
                        if previous is not None and stamp > previous:
                            delta = stamp - previous
                            low, high = stats["min_positive_interval_ns"], stats["max_positive_interval_ns"]
                            stats["min_positive_interval_ns"] = min(low, delta) if low is not None else delta
                            stats["max_positive_interval_ns"] = max(high, delta) if high is not None else delta
                        stats["last_source_ns"] = stamp
                except (ValueError, KeyError, TypeError, UnicodeError) as exc:
                    errors.append(name + ":malformed_record:" + str(records) + ":" + str(exc))
        expected = declared.get(name, {})
        if digest.hexdigest() != expected.get("sha256"):
            errors.append(name + ":sha256_mismatch_or_missing")
        if records != expected.get("records"):
            errors.append(name + ":record_count_mismatch")
    if dict(counts) != manifest.get("counts", {}):
        errors.append("manifest_counts_mismatch")
    if dict(flags) != manifest.get("flag_counts", {}):
        errors.append("manifest_flags_mismatch")
    if not counts["observation"]:
        errors.append("no_observations")
    for stats in streams.values():
        first, last = stats["first_source_ns"], stats["last_source_ns"]
        stats["observed_average_source_hz"] = (
            (stats["source_timed_observations"] - 1) * 1e9 / (last - first)
            if first is not None and last > first else None)
    return {
        "session": str(folder), "mode": manifest.get("mode"), "status": manifest.get("status"),
        "integrity_errors": errors, "counts": dict(counts), "flag_counts": dict(flags), "streams": streams,
        "training_readiness": "not_assessed",
        "limitations": ["rates are diagnostics, not clock synchronization proof",
                        "sequence gaps may include reordering; not a proven packet-loss count",
                        "source quality, sensor accuracy, operating coverage and clock alignment need review",
                        "demo/replay receive times do not represent real acquisition latency"],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--out", type=Path, help="optional new report file; refuses to overwrite")
    parser.add_argument("--require-clean", action="store_true", help="also fail on any quality flag")
    args = parser.parse_args(argv)
    try:
        report = audit(args.session)
        content = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        if args.out:
            with args.out.open("x", encoding="utf-8") as stream:
                stream.write(content)
        print(content, end="")
        return 2 if report["integrity_errors"] or (args.require_clean and report["flag_counts"]) else 0
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(json.dumps({"audit_error": str(exc)}, ensure_ascii=False))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
