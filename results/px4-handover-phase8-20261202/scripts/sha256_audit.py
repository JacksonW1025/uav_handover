#!/usr/bin/env python3
"""
Phase 8 Frozen SHA-256 Zero-Drift Audit Tool.
Hashes all key scripts, final_metrics_*.json, seed caches, arm_summary.json,
checkpoint.pkl files in phase5_v3_paper/, phase6_v3plus/, phase7_px4_strengthen/,
as well as existing compiled PX4 binaries (vanilla / obs / cf_probe / raptor).
"""

from __future__ import annotations

import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P8_DIR = PILOT_DIR / "phase8_px4_polish"
MCNN_BINS = Path(
    "/home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/bins"
)
RAPTOR_BIN = Path(
    "/home/car/uav_handover/uav_lab/.local/checkouts/px4-raptor/build/px4_sitl_raptor/bin/px4"
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def collect_target_files() -> dict[str, Path]:
    targets: dict[str, Path] = {}

    # 1. phase5_v3_paper, phase6_v3plus, phase7_px4_strengthen
    for sub in ("phase5_v3_paper", "phase6_v3plus", "phase7_px4_strengthen"):
        base = PILOT_DIR / sub
        if not base.exists():
            continue
        # Top-level scripts, json, md
        for p in sorted(base.iterdir()):
            if p.is_file() and p.suffix in (".py", ".json", ".md", ".sh"):
                targets[str(p.relative_to(PILOT_DIR))] = p
        # Scripts subdir if any
        sdir = base / "scripts"
        if sdir.is_dir():
            for p in sorted(sdir.iterdir()):
                if p.is_file() and p.suffix in (".py", ".sh", ".json"):
                    targets[str(p.relative_to(PILOT_DIR))] = p
        # All initial_seeds_v3.json, arm_summary.json, checkpoint.pkl
        for pat in ("initial_seeds_v3.json", "arm_summary.json", "checkpoint.pkl"):
            for p in sorted(base.rglob(pat)):
                if p.is_file():
                    targets[str(p.relative_to(PILOT_DIR))] = p

    # 2. Root shared pilot scripts (read-only)
    for name in ("decomposition.py", "phase1_mcnn_fuzz.py", "phase2_raptor_fuzz.py"):
        p = PILOT_DIR / name
        if p.is_file():
            targets[name] = p

    # 3. Frozen compiled PX4 binaries
    for variant in ("vanilla", "obs", "cf_probe"):
        b = MCNN_BINS / variant / "px4"
        if b.is_file():
            targets[f"EXT_BIN/mcnn_{variant}/px4"] = b
    if RAPTOR_BIN.is_file():
        targets["EXT_BIN/raptor/px4"] = RAPTOR_BIN

    return dict(sorted(targets.items()))


def record_before() -> dict[str, Any]:
    P8_DIR.mkdir(parents=True, exist_ok=True)
    targets = collect_target_files()
    hashes = {k: sha256_file(p) for k, p in targets.items()}
    doc = {
        "recorded_at_utc": datetime.now(timezone.utc).isoformat(),
        "file_count": len(hashes),
        "sha256": hashes,
    }
    out = P8_DIR / "frozen_sha256_before.json"
    out.write_text(json.dumps(doc, indent=2), encoding="utf-8")
    print(f"[SHA256 BEFORE] Hashed {len(hashes)} frozen files -> {out}")
    return doc


def verify_after() -> dict[str, Any]:
    before_path = P8_DIR / "frozen_sha256_before.json"
    if not before_path.exists():
        raise FileNotFoundError(f"Missing baseline {before_path}")
    before_doc = json.loads(before_path.read_text(encoding="utf-8"))
    before_map: dict[str, str] = before_doc["sha256"]

    targets = collect_target_files()
    after_map: dict[str, str] = {}
    missing: list[str] = []
    mismatched: list[dict[str, str]] = []
    matched = 0

    for k, expected in before_map.items():
        p = targets.get(k)
        if p is None or not p.exists():
            missing.append(k)
            continue
        actual = sha256_file(p)
        after_map[k] = actual
        if actual == expected:
            matched += 1
        else:
            mismatched.append({"file": k, "before": expected, "after": actual})

    status = "PASS" if (not missing and not mismatched and matched == len(before_map)) else "FAIL"
    doc = {
        "verified_at_utc": datetime.now(timezone.utc).isoformat(),
        "status": status,
        "file_count": len(before_map),
        "matched_count": matched,
        "missing_count": len(missing),
        "mismatch_count": len(mismatched),
        "missing": missing,
        "mismatched": mismatched,
        "sha256_after": after_map,
    }
    out = P8_DIR / "frozen_sha256_after.json"
    out.write_text(json.dumps(doc, indent=2), encoding="utf-8")
    print(
        f"[SHA256 AFTER] status={status} matched={matched}/{len(before_map)} "
        f"missing={len(missing)} mismatched={len(mismatched)} -> {out}"
    )
    return doc


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["before", "after"], required=True)
    args = ap.parse_args()
    if args.mode == "before":
        record_before()
    else:
        res = verify_after()
        if res["status"] != "PASS":
            raise SystemExit(1)


if __name__ == "__main__":
    main()
