#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rolling storage manager for 2TB SSD wave data retention.

Policy highlights:
- Three storage domains with independent quotas: raw / result / logs.
- Global high/low watermarks to avoid oscillating cleanups.
- Minimum protection window (never delete newest files).
- A/B/C retention windows for raw tiers.
- Priority deletion of invalid files (size=0 or *.active leftovers).
- Daily CSV compression to reduce small-file overhead.
- Audit log for every cleanup action.
"""

from __future__ import annotations

import argparse
import gzip
import json
import os
import shutil
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple


TB = 1024 ** 4
GB = 1024 ** 3


@dataclass
class TierRetention:
    name: str
    path: Path
    max_age_hours: float


@dataclass
class Config:
    root: Path
    raw_quota_bytes: int
    result_quota_bytes: int
    log_quota_bytes: int
    high_watermark_pct: float
    low_watermark_pct: float
    reserve_free_pct: float
    min_protect_hours: float
    tier_a_hours: float
    tier_b_hours: float
    tier_c_hours: float
    csv_compress_after_hours: float
    dry_run: bool


def now_ts() -> float:
    return time.time()


def file_age_hours(path: Path, t0: float) -> float:
    try:
        return max(0.0, (t0 - path.stat().st_mtime) / 3600.0)
    except FileNotFoundError:
        return 0.0


def is_invalid_file(path: Path) -> bool:
    # 0-byte files and lingering active files are treated as low-value first-delete targets.
    try:
        st = path.stat()
    except FileNotFoundError:
        return True
    if st.st_size <= 0:
        return True
    if path.name.endswith(".active"):
        return True
    return False


def walk_files(path: Path) -> List[Path]:
    if not path.exists():
        return []
    out: List[Path] = []
    for p in path.rglob("*"):
        if p.is_file():
            out.append(p)
    return out


def folder_size_bytes(path: Path) -> int:
    total = 0
    for p in walk_files(path):
        try:
            total += p.stat().st_size
        except FileNotFoundError:
            continue
    return total


def disk_usage_pct(path: Path) -> float:
    usage = shutil.disk_usage(str(path))
    return 100.0 * (1.0 - (usage.free / float(usage.total)))


def free_pct(path: Path) -> float:
    usage = shutil.disk_usage(str(path))
    return 100.0 * (usage.free / float(usage.total))


def ensure_dirs(cfg: Config) -> Dict[str, Path]:
    raw = cfg.root / "raw"
    result = cfg.root / "result"
    logs = cfg.root / "logs"
    raw_a = raw / "A"
    raw_b = raw / "B"
    raw_c = raw / "C"
    for p in [raw, result, logs, raw_a, raw_b, raw_c]:
        p.mkdir(parents=True, exist_ok=True)
    return {
        "raw": raw,
        "result": result,
        "logs": logs,
        "raw_A": raw_a,
        "raw_B": raw_b,
        "raw_C": raw_c,
    }


def append_audit(log_file: Path, event: Dict) -> None:
    log_file.parent.mkdir(parents=True, exist_ok=True)
    with log_file.open("a", encoding="utf-8") as fp:
        fp.write(json.dumps(event, ensure_ascii=False) + "\n")


def maybe_delete(path: Path, dry_run: bool, reason: str, audit_file: Path) -> int:
    try:
        size = path.stat().st_size
    except FileNotFoundError:
        return 0

    if not dry_run:
        try:
            path.unlink(missing_ok=True)
        except Exception as exc:
            append_audit(
                audit_file,
                {
                    "time": datetime.now().isoformat(timespec="seconds"),
                    "action": "delete_failed",
                    "path": str(path),
                    "reason": reason,
                    "error": str(exc),
                },
            )
            return 0

    append_audit(
        audit_file,
        {
            "time": datetime.now().isoformat(timespec="seconds"),
            "action": "delete" if not dry_run else "delete_dry_run",
            "path": str(path),
            "size_bytes": size,
            "reason": reason,
        },
    )
    return size


def compress_old_csv(result_dir: Path, older_than_hours: float, dry_run: bool, audit_file: Path) -> None:
    t0 = now_ts()
    for csv_file in result_dir.rglob("*.csv"):
        if csv_file.name.endswith(".tmp"):
            continue
        if file_age_hours(csv_file, t0) < older_than_hours:
            continue

        gz_file = csv_file.with_suffix(csv_file.suffix + ".gz")
        if gz_file.exists():
            continue

        if dry_run:
            append_audit(
                audit_file,
                {
                    "time": datetime.now().isoformat(timespec="seconds"),
                    "action": "compress_csv_dry_run",
                    "path": str(csv_file),
                },
            )
            continue

        try:
            with csv_file.open("rb") as src, gzip.open(gz_file, "wb", compresslevel=6) as dst:
                shutil.copyfileobj(src, dst)
            csv_file.unlink(missing_ok=True)
            append_audit(
                audit_file,
                {
                    "time": datetime.now().isoformat(timespec="seconds"),
                    "action": "compress_csv",
                    "src": str(csv_file),
                    "dst": str(gz_file),
                },
            )
        except Exception as exc:
            append_audit(
                audit_file,
                {
                    "time": datetime.now().isoformat(timespec="seconds"),
                    "action": "compress_csv_failed",
                    "path": str(csv_file),
                    "error": str(exc),
                },
            )


def enforce_tier_retention(
    tiers: Iterable[TierRetention],
    min_protect_hours: float,
    dry_run: bool,
    audit_file: Path,
) -> int:
    reclaimed = 0
    t0 = now_ts()
    for tier in tiers:
        files = sorted(walk_files(tier.path), key=lambda p: p.stat().st_mtime)
        for f in files:
            age_h = file_age_hours(f, t0)
            if age_h < min_protect_hours:
                continue
            if is_invalid_file(f):
                reclaimed += maybe_delete(f, dry_run, f"invalid_file:{tier.name}", audit_file)
                continue
            if age_h > tier.max_age_hours:
                reclaimed += maybe_delete(f, dry_run, f"retention_expired:{tier.name}", audit_file)
    return reclaimed


def enforce_dir_quota(
    dir_path: Path,
    quota_bytes: int,
    min_protect_hours: float,
    dry_run: bool,
    audit_file: Path,
    label: str,
) -> int:
    reclaimed = 0
    t0 = now_ts()

    files = sorted(walk_files(dir_path), key=lambda p: p.stat().st_mtime)
    used = sum(p.stat().st_size for p in files if p.exists())
    if used <= quota_bytes:
        return 0

    # Pass 1: invalid files first.
    for f in files:
        if used <= quota_bytes:
            break
        age_h = file_age_hours(f, t0)
        if age_h < min_protect_hours:
            continue
        if is_invalid_file(f):
            freed = maybe_delete(f, dry_run, f"quota_invalid_first:{label}", audit_file)
            used -= freed
            reclaimed += freed

    # Pass 2: oldest-first regular cleanup.
    for f in files:
        if used <= quota_bytes:
            break
        if not f.exists():
            continue
        age_h = file_age_hours(f, t0)
        if age_h < min_protect_hours:
            continue
        freed = maybe_delete(f, dry_run, f"quota_oldest_first:{label}", audit_file)
        used -= freed
        reclaimed += freed

    return reclaimed


def enforce_global_watermark(
    root: Path,
    high_pct: float,
    low_pct: float,
    reserve_free_pct: float,
    protected_hours: float,
    candidate_dirs: Iterable[Tuple[str, Path]],
    dry_run: bool,
    audit_file: Path,
) -> int:
    reclaimed = 0
    cur_used = disk_usage_pct(root)
    cur_free = free_pct(root)
    if cur_used < high_pct and cur_free > reserve_free_pct:
        return 0

    t0 = now_ts()
    candidates: List[Tuple[str, Path]] = []
    for label, d in candidate_dirs:
        for p in walk_files(d):
            age_h = file_age_hours(p, t0)
            if age_h < protected_hours:
                continue
            candidates.append((label, p))

    candidates.sort(key=lambda x: x[1].stat().st_mtime)

    for label, p in candidates:
        cur_used = disk_usage_pct(root)
        cur_free = free_pct(root)
        if cur_used <= low_pct and cur_free >= reserve_free_pct:
            break
        reason = f"global_watermark:{label}:used={cur_used:.2f}:free={cur_free:.2f}"
        reclaimed += maybe_delete(p, dry_run, reason, audit_file)

    return reclaimed


def promote_window(raw_c: Path, raw_a: Path, start_ts: int, end_ts: int, dry_run: bool, audit_file: Path) -> int:
    moved = 0
    for p in walk_files(raw_c):
        name = p.name
        # filename contains unix-ms timestamp like 1774060170839.jpg or .bag names with embedded digits.
        digits = "".join(ch for ch in name if ch.isdigit())
        if len(digits) < 10:
            continue
        ts_candidate = int(digits[:13])
        if start_ts <= ts_candidate <= end_ts:
            target = raw_a / p.name
            if dry_run:
                append_audit(
                    audit_file,
                    {
                        "time": datetime.now().isoformat(timespec="seconds"),
                        "action": "promote_dry_run",
                        "src": str(p),
                        "dst": str(target),
                    },
                )
                moved += 1
                continue
            try:
                target.parent.mkdir(parents=True, exist_ok=True)
                p.rename(target)
                append_audit(
                    audit_file,
                    {
                        "time": datetime.now().isoformat(timespec="seconds"),
                        "action": "promote",
                        "src": str(p),
                        "dst": str(target),
                    },
                )
                moved += 1
            except Exception as exc:
                append_audit(
                    audit_file,
                    {
                        "time": datetime.now().isoformat(timespec="seconds"),
                        "action": "promote_failed",
                        "src": str(p),
                        "dst": str(target),
                        "error": str(exc),
                    },
                )
    return moved


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="2TB SSD rolling storage manager")
    parser.add_argument("--root", default="/home/ouc/data/wave")
    parser.add_argument("--raw-quota-gb", type=float, default=1200.0)
    parser.add_argument("--result-quota-gb", type=float, default=300.0)
    parser.add_argument("--log-quota-gb", type=float, default=50.0)
    parser.add_argument("--high-watermark", type=float, default=80.0)
    parser.add_argument("--low-watermark", type=float, default=70.0)
    parser.add_argument("--reserve-free-pct", type=float, default=15.0)
    parser.add_argument("--min-protect-hours", type=float, default=6.0)
    parser.add_argument("--tier-a-days", type=float, default=90.0)
    parser.add_argument("--tier-b-days", type=float, default=30.0)
    parser.add_argument("--tier-c-days", type=float, default=3.0)
    parser.add_argument("--csv-compress-after-hours", type=float, default=24.0)
    parser.add_argument("--dry-run", action="store_true")

    # anomaly promotion from C -> A
    parser.add_argument("--promote-start-ms", type=int, default=0)
    parser.add_argument("--promote-end-ms", type=int, default=0)

    return parser.parse_args()


def main() -> int:
    args = parse_args()
    cfg = Config(
        root=Path(args.root),
        raw_quota_bytes=int(args.raw_quota_gb * GB),
        result_quota_bytes=int(args.result_quota_gb * GB),
        log_quota_bytes=int(args.log_quota_gb * GB),
        high_watermark_pct=float(args.high_watermark),
        low_watermark_pct=float(args.low_watermark),
        reserve_free_pct=float(args.reserve_free_pct),
        min_protect_hours=float(args.min_protect_hours),
        tier_a_hours=float(args.tier_a_days) * 24.0,
        tier_b_hours=float(args.tier_b_days) * 24.0,
        tier_c_hours=float(args.tier_c_days) * 24.0,
        csv_compress_after_hours=float(args.csv_compress_after_hours),
        dry_run=bool(args.dry_run),
    )

    dirs = ensure_dirs(cfg)
    audit_file = dirs["logs"] / "cleanup_audit.jsonl"

    if args.promote_start_ms > 0 and args.promote_end_ms > 0:
        promote_window(
            raw_c=dirs["raw_C"],
            raw_a=dirs["raw_A"],
            start_ts=int(args.promote_start_ms),
            end_ts=int(args.promote_end_ms),
            dry_run=cfg.dry_run,
            audit_file=audit_file,
        )

    compress_old_csv(dirs["result"], cfg.csv_compress_after_hours, cfg.dry_run, audit_file)

    tiers = [
        TierRetention("A", dirs["raw_A"], cfg.tier_a_hours),
        TierRetention("B", dirs["raw_B"], cfg.tier_b_hours),
        TierRetention("C", dirs["raw_C"], cfg.tier_c_hours),
    ]
    enforce_tier_retention(tiers, cfg.min_protect_hours, cfg.dry_run, audit_file)

    enforce_dir_quota(dirs["raw"], cfg.raw_quota_bytes, cfg.min_protect_hours, cfg.dry_run, audit_file, "raw")
    enforce_dir_quota(dirs["result"], cfg.result_quota_bytes, cfg.min_protect_hours, cfg.dry_run, audit_file, "result")
    enforce_dir_quota(dirs["logs"], cfg.log_quota_bytes, cfg.min_protect_hours, cfg.dry_run, audit_file, "logs")

    enforce_global_watermark(
        root=cfg.root,
        high_pct=cfg.high_watermark_pct,
        low_pct=cfg.low_watermark_pct,
        reserve_free_pct=cfg.reserve_free_pct,
        protected_hours=cfg.min_protect_hours,
        candidate_dirs=[("raw", dirs["raw"]), ("result", dirs["result"]), ("logs", dirs["logs"])],
        dry_run=cfg.dry_run,
        audit_file=audit_file,
    )

    append_audit(
        audit_file,
        {
            "time": datetime.now().isoformat(timespec="seconds"),
            "action": "run_complete",
            "dry_run": cfg.dry_run,
            "disk_used_pct": round(disk_usage_pct(cfg.root), 3),
            "disk_free_pct": round(free_pct(cfg.root), 3),
        },
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
