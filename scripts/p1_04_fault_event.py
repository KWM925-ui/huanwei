#!/usr/bin/env python3
"""Append one controlled P1-04 fault-harness event to an evidence timeline.

This utility records the harness action; it does not itself kill a process,
change a parameter, or inject a network fault.  The actual injector performs
its scoped action separately and calls this tool before/after that action.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import time
import uuid
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--phase", choices=("planned", "injected", "observed", "cleared"), required=True)
    parser.add_argument("--fault-id", required=True)
    parser.add_argument("--target", required=True)
    parser.add_argument("--source", default="p1_04_fault_harness")
    parser.add_argument("--detail", default="")
    parser.add_argument("--expected-result", default="")
    args = parser.parse_args()

    root = Path(args.output_dir)
    root.mkdir(parents=True, exist_ok=True)
    path = root / "fault_injection_timeline.json"
    lock_path = root / ".fault_injection_timeline.lock"
    with lock_path.open("a+", encoding="utf-8") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        if path.exists():
            value = json.loads(path.read_text(encoding="utf-8"))
        else:
            value = {"schema_version": "1.0.0", "events": []}
        events = value.setdefault("events", [])
        events.append(
            {
                "event_id": str(uuid.uuid4()),
                "wall_time_ns": time.time_ns(),
                "phase": args.phase,
                "fault_id": args.fault_id,
                "target": args.target,
                "source": args.source,
                "detail": args.detail,
                "expected_result": args.expected_result,
            }
        )
        temporary = path.with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(value, ensure_ascii=True, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        temporary.replace(path)
        fcntl.flock(lock.fileno(), fcntl.LOCK_UN)
    print(f"fault_event_recorded={args.phase}:{args.fault_id}:{args.target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
