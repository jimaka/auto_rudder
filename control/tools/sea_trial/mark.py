#!/usr/bin/env python3
"""Send a human annotation to the telemetry collector, never to an actuator."""
import argparse
import json
import socket
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--to", default="127.0.0.1:17771", help="collector IPv4 HOST:PORT")
    parser.add_argument("label", help="e.g. leg_03_start; loading change; trial stopped")
    args = parser.parse_args()
    if not 1 <= len(args.label) <= 512:
        parser.error("label must contain 1..512 characters")
    event = {"schema_version": 1, "kind": "marker", "source_id": "operator",
             "clock_id": "operator_host", "seq": None, "source_time_ns": time.time_ns(),
             "quality": ["manual_timestamp"], "label": args.label}
    host, port = args.to.rsplit(":", 1)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.sendto(json.dumps(event, ensure_ascii=False).encode(), (host, int(port)))
    print("Annotation sent; verify receipt in the session log (UDP has no acknowledgement).")


if __name__ == "__main__":
    main()
