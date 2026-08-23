#!/usr/bin/env python3
"""Create or verify the immutable P1 PC-SIL runtime profile lock."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


PROFILE_PATH = Path("config/profiles/p1_pc_sil.json")
LOCK_PATH = Path("config/profiles/p1_pc_sil.lock.json")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("workspace", nargs="?", default=".", type=Path)
    parser.add_argument("--write-lock", action="store_true")
    args = parser.parse_args()
    root = args.workspace.resolve()
    sys.path.insert(0, str(root / "src/dg202604_runtime"))
    from dg202604_runtime.core.profile import ProfileConfig, ProfileError, create_lock

    try:
        if args.write_lock:
            lock = create_lock(root, PROFILE_PATH)
            path = root / LOCK_PATH
            path.write_text(json.dumps(lock, ensure_ascii=True, indent=2) + "\n", encoding="utf-8")
            print(f"wrote_lock={path}")
        else:
            profile = ProfileConfig.load(root, PROFILE_PATH, LOCK_PATH)
            print("p1_01_profile_gate=PASS")
            print(f"profile={profile.profile_id}:{profile.profile_name}")
            print(f"config_hash={profile.config_hash}")
        return 0
    except ProfileError as exc:
        print("p1_01_profile_gate=FAIL")
        print(f"ERROR: {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
