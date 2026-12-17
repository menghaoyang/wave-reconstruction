#!/usr/bin/env python3
"""R6.35 历史数据迁移：把旧的「会话目录」结构整理成「日期目录 + 带日期文件名」。

旧结构（迁移前）
----------------
    ~/wave_data/csv/2026-11-27_065003/wave_estimators_part000.csv
    ~/wave_data/csv/2026-11-27_065003/wave_udp_part000.csv
    ~/wave_data/csv/2026-11-27_065003/wave_reconstruction_metrics.csv
    ~/wave_data/csv/2026-11-27_065003/wave_reconstruction_metrics_detail.csv
    ~/wave_data/bag/2026-11-27_065003/wave_reconstruction_lidar_0.bag

新结构（迁移后）
----------------
    ~/wave_data/csv/2026-11-27/wave_estimators_20261127_0650_part000.csv
    ~/wave_data/csv/2026-11-27/wave_udp_20261127_0650_part000.csv
    ~/wave_data/bag/2026-11-27/wave_reconstruction_lidar_20261127_0650.bag

归属日期怎么定（关键）
----------------------
**不用目录名**。实测 `2026-11-27_065003/` 里混有 11-27~12-01 四天的数据，因为
目录名只反映「服务启动时刻」。本脚本按**文件内部时间**判定：

  · bag  → ``rosbag.Bag(path).get_start_time()``（只读索引，不读点云数据，很快）
  · csv  → 首列：``t_sec`` / ``timestamp_sec``（墙钟）；缺失时退回文件 mtime

跨天文件怎么办
--------------
  · bag：单个分片通常 ≤30 min，最多跨越一次午夜。**不拆分**（拆 bag 需要重写
    数据，风险高），按 start_time 归入对应日期，文件名用该分片的实际起始时刻。
  · csv：总数据仅 ~1.4 GB，**按行拆分**是安全且精确的——把行按各自时间戳
    分到不同的「日期/段」文件里。为避免破坏原数据，拆分前会把原文件整体
    复制到 ``<root>/_migrate_backup/<原会话目录>/`` 下再做。

安全措施
--------
  · 默认 ``--dry-run``，只打印计划，不动任何文件；
  · ``--apply`` 才真正执行；执行前先写 ``migration_manifest.jsonl``（逐条记录
    源 → 目标），可据此人工回滚；
  · bag 用 ``os.rename``（同盘瞬间完成，不复制 845 GB）；
  · 任何目标已存在时**跳过并告警**，绝不覆盖。

用法
----
    python3 tools/migrate_data_by_date.py                     # 只看计划
    python3 tools/migrate_data_by_date.py --apply             # 执行（csv 先备份）
    python3 tools/migrate_data_by_date.py --apply --skip-bag   # 只迁移 csv
    python3 tools/migrate_data_by_date.py --apply --only-csv-session 2026-11-27_065003
"""
import argparse
import csv
import glob
import json
import os
import shutil
import sys
from collections import defaultdict
from datetime import datetime

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_data_layout as layout  # noqa: E402

HOME = os.path.expanduser("~")
CSV_ROOT = os.path.join(HOME, "wave_data", "csv")
BAG_ROOT = os.path.join(HOME, "wave_data", "bag")
BACKUP_ROOT = os.path.join(HOME, "wave_data", "_migrate_backup")

CSV_TIME_COLUMNS = ("t_sec", "timestamp_sec")


# ─────────────────────────── 工具 ───────────────────────────
def _is_old_session_dir(name: str) -> bool:
    """旧结构目录名：YYYY-MM-DD_HHMMSS（带时分秒）。"""
    if len(name) != 17:
        return False
    try:
        datetime.strptime(name, "%Y-%m-%d_%H%M%S")
        return True
    except ValueError:
        return False


def _is_date_dir(name: str) -> bool:
    if len(name) != 10:
        return False
    try:
        datetime.strptime(name, "%Y-%m-%d")
        return True
    except ValueError:
        return False


#: `image_name` 形如 ``2026-11-26_12-44-55.84.jpg``，是唯一带**墙钟**的列
_IMG_TIME_RE = None


def _img_time(s: str):
    """从 image_name 里抠出墙钟时间戳；解析不出返回 None。"""
    global _IMG_TIME_RE
    if _IMG_TIME_RE is None:
        import re
        _IMG_TIME_RE = re.compile(
            r"(\d{4})-(\d{2})-(\d{2})_(\d{2})-(\d{2})-(\d{2})")
    m = _IMG_TIME_RE.search(s or "")
    if not m:
        return None
    try:
        return datetime(*[int(x) for x in m.groups()]).timestamp()
    except ValueError:
        return None


def _bag_start_time(path: str):
    """bag 的起始时间。

    优先读 rosbag 索引（不读点云，很快）。空 bag / unindexed bag 读不到时
    退回**文件 mtime** —— 这类文件本就是 rosbag 重启瞬间产生的空壳（实测
    125 个 4117 字节空包），用 mtime 给出日期即可，不必丢弃。
    返回 ``(ts, source)``，``source`` ∈ {"rosbag","mtime","none"}。
    """
    try:
        import rosbag
        b = rosbag.Bag(path)
        try:
            t = float(b.get_start_time())
            if t > 1.0e9:
                return t, "rosbag"
        finally:
            b.close()
    except Exception:
        pass
    try:
        return float(os.path.getmtime(path)), "mtime"
    except OSError:
        return None, "none"


def _csv_first_time(path: str, seg_sec: float):
    """返回 (首行时间戳, 列名或 None)。时间戳优先取 t_sec/timestamp_sec。"""
    try:
        with open(path, newline="", errors="replace") as fp:
            r = csv.reader(fp)
            header = next(r, None)
            if not header:
                return None, None
            idx, col = None, None
            for c in CSV_TIME_COLUMNS:
                if c in header:
                    idx, col = header.index(c), c
                    break
            if idx is None:
                return None, None
            for row in r:
                if len(row) != len(header):
                    continue
                try:
                    v = float(row[idx])
                except ValueError:
                    continue
                # 仿真时钟（万级）不能用；只接受接近当前年代的 epoch
                if v > 1.0e9:
                    return v, col
                return None, col
    except OSError:
        return None, None
    return None, None


# ─────────────────────── 目标路径去重 ───────────────────────
def _unique_path(candidate: str, used: set, prefix: str, seg_tag: str,
                 part: "int | None", ext: str) -> str:
    """若 candidate 已被本次计划占用或已存在于磁盘，就递增 part 序号直到唯一。

    为什么需要：多个会话可能落在**同一个 60 min 段**里（实测
    `2026-11-11_164412` 与 `2026-11-11_165000` 都在 16:00~17:00），而 rosbag
    的原生分片编号都从 `_0` 开始 ⇒ 直接按原编号生成会**撞名并覆盖**。
    这里顺延而不是覆盖，保证零数据丢失。
    """
    if part is None:
        if candidate not in used and not os.path.exists(candidate):
            used.add(candidate)
            return candidate
        n = 0
        while True:
            alt = os.path.join(os.path.dirname(candidate),
                               layout.filename_from_tag(prefix, seg_tag,
                                                        part=n, ext=ext))
            if alt not in used and not os.path.exists(alt):
                used.add(alt)
                return alt
            n += 1
    n = int(part)
    cur = candidate
    while cur in used or os.path.exists(cur):
        n += 1
        cur = os.path.join(os.path.dirname(candidate),
                           layout.filename_from_tag(prefix, seg_tag,
                                                    part=n, ext=ext))
    used.add(cur)
    return cur


# ─────────────────────── bag 迁移计划 ───────────────────────
def plan_bags():
    """返回 (moves, splits, note)。

    moves:  [(src, dst, ts)]
    splits: 需要拆天的分片 [(src, [(dst, ts)])] —— 本脚本**只报告不执行**
    """
    moves, cross_day, no_time = [], [], []
    mtime_bags = []
    used = set()
    for sess in sorted(glob.glob(os.path.join(BAG_ROOT, "*"))):
        if not os.path.isdir(sess) or os.path.basename(sess).startswith("_"):
            continue
        if not _is_old_session_dir(os.path.basename(sess)):
            continue
        for f in sorted(glob.glob(os.path.join(sess, "*.bag"))):
            ts, src_kind = _bag_start_time(f)
            if ts is None:
                no_time.append(f)
                continue
            if src_kind == "mtime":
                mtime_bags.append(f)
            _s, date_str, tag = layout.segment_of(ts, 3600.0)
            # rosbag 的原生编号（_0/_1/...）在段内保留为 part 序号
            base = os.path.basename(f)
            stem = os.path.splitext(base)[0]
            idx = None
            if "_" in stem:
                tail = stem.rsplit("_", 1)[1]
                if tail.isdigit():
                    idx = int(tail)
            if idx is None:
                idx = 0
            cand = os.path.join(BAG_ROOT, date_str,
                                layout.filename_from_tag(
                                    "wave_reconstruction_lidar", tag,
                                    part=idx, ext=".bag"))
            dst = _unique_path(cand, used, "wave_reconstruction_lidar",
                               tag, idx, ".bag")
            moves.append((f, dst, ts))
    return moves, mtime_bags, no_time


# ─────────────────────── csv 迁移计划 ───────────────────────
def _csv_scan(path: str, seg_sec: float):
    """流式扫一遍，返回 (header, time_idx, tags:list, n_rows, error)。

    只读不写，用于判断「整文件同段（直接改名）」还是「跨段（要按行拆）」。
    遇到 NUL/解码损坏等异常时返回 error，调用方跳过该文件。
    """
    try:
        csv.field_size_limit(10 ** 7)
    except Exception:
        pass
    try:
        with open(path, newline="", errors="replace") as fp:
            r = csv.reader(fp)
            header = next(r, None)
            if not header:
                return None, None, [], 0, "empty"
            idx = None
            for c in CSV_TIME_COLUMNS:
                if c in header:
                    idx = header.index(c)
                    break
            img_idx = header.index("image_name") if "image_name" in header else None
            if idx is None and img_idx is None:
                return header, None, [], 0, "no_time_column"
            tags, n = [], 0
            seen = set()
            for row in r:
                if len(row) != len(header):
                    continue
                v = None
                if idx is not None:
                    try:
                        v = float(row[idx])
                        if not (v > 1.0e9):
                            v = None      # 仿真时钟，不可用于判定日期
                    except (ValueError, IndexError):
                        v = None
                if v is None and img_idx is not None:
                    # metrics/detail 的 timestamp_sec 是**仿真时钟**，
                    # 只有 image_name 带真实日期（2026-11-26_12-44-55.84.jpg）
                    v = _img_time(row[img_idx])
                if v is None:
                    continue
                n += 1
                tag = layout.segment_of(v, seg_sec)[2]
                if tag not in seen:
                    seen.add(tag)
                    tags.append(tag)
            if not tags:
                return header, idx, [], 0, "header_only"
            return header, idx, tags, n, None
    except Exception as exc:          # NUL / 超大字段 / 编码
        return None, None, [], 0, "read_error:%s" % exc


def _csv_target_path(root: str, prefix: str, part, seg_tag: str) -> str:
    p = layout.parse_dated_name("%s_%s.csv" % (prefix, seg_tag))
    date_str = p["date"] if p else seg_tag[:4] + "-" + seg_tag[4:6] + "-" + seg_tag[6:8]
    return os.path.join(root, date_str,
                        layout.filename_from_tag(prefix, seg_tag, part=part, ext=".csv"))


def plan_csvs(seg_sec: float = 3600.0):
    """返回 (renames, splits, bad)。

    renames : [(src, dst, ts)]                 整文件同一段，直接改名
    splits  : [(src, header, time_idx, tags)]  跨段，需按行拆分
    bad     : [(src, reason)]                  损坏/无时间列，跳过
    """
    renames, splits, bad = [], [], []
    used = set()
    root = CSV_ROOT
    for sess in sorted(glob.glob(os.path.join(root, "*"))):
        if not os.path.isdir(sess) or os.path.basename(sess).startswith("_"):
            continue
        if not _is_old_session_dir(os.path.basename(sess)):
            continue
        for f in sorted(glob.glob(os.path.join(sess, "*.csv"))):
            base = os.path.basename(f)
            stem = os.path.splitext(base)[0]
            part = None
            prefix = stem
            if "_part" in stem:
                head, tail = stem.rsplit("_part", 1)
                if tail.isdigit():
                    prefix, part = head, int(tail)
            header, tidx, tags, n_rows, err = _csv_scan(f, seg_sec)
            if err in ("empty",):
                bad.append((f, err))
                continue
            if err and not err.startswith("read_error"):
                # 只有表头 / 无墙钟行：空文件与损坏文件都退回**会话目录名**的
                # 日期（目录名形如 2026-10-11_231926，本身带日期）。这类文件
                # 没有数据行，不存在"跨天"问题，整文件改名即可。
                try:
                    d = datetime.strptime(os.path.basename(sess),
                                          "%Y-%m-%d_%H%M%S")
                    ts = d.timestamp()
                except ValueError:
                    ts = os.path.getmtime(f)
                _s2, date_str, tag = layout.segment_of(ts, seg_sec)
                cand = _csv_target_path(root, prefix, part, tag)
                dst = _unique_path(cand, used, prefix, tag, part, ".csv")
                renames.append((f, dst, ts))
                continue
            if err:                       # read_error：损坏但可整体搬走
                try:
                    ts = os.path.getmtime(f)
                except OSError:
                    bad.append((f, err))
                    continue
                _s2, date_str, tag = layout.segment_of(ts, seg_sec)
                cand = _csv_target_path(root, prefix, part, tag)
                dst = _unique_path(cand, used, prefix, tag, part, ".csv")
                renames.append((f, dst, ts))
                continue
            if len(tags) == 1:
                cand = _csv_target_path(root, prefix, part, tags[0])
                dst = _unique_path(cand, used, prefix, tags[0], part, ".csv")
                renames.append((f, dst, layout.parse_dated_name(
                    os.path.basename(dst))["ts"]))
            else:
                splits.append((f, header, tidx, tags, prefix, part))
    return renames, splits, bad


# ─────────────────────── 执行 ───────────────────────
def _backup(src: str) -> str:
    """把源文件复制到备份区（保持会话目录名），返回备份路径。"""
    bak_dir = os.path.join(BACKUP_ROOT,
                           os.path.basename(os.path.dirname(src)))
    os.makedirs(bak_dir, exist_ok=True)
    dst = os.path.join(bak_dir, os.path.basename(src))
    if not os.path.exists(dst):
        shutil.copy2(src, dst)
    return dst


def apply_moves(moves, manifest, do_backup=False):
    ok = skipped = failed = 0
    for src, dst, ts in moves:
        if not os.path.exists(src):
            continue
        if os.path.exists(dst):
            print("  [跳过] 目标已存在: %s" % dst)
            skipped += 1
            continue
        try:
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            if do_backup:
                _backup(src)
            os.rename(src, dst)      # 同盘 rename，瞬时完成
            manifest.write(json.dumps(
                {"op": "rename", "src": src, "dst": dst, "ts": ts,
                 "utc": datetime.now().isoformat()}, ensure_ascii=False) + "\n")
            ok += 1
        except OSError as exc:
            print("  [失败] %s -> %s : %s" % (src, dst, exc))
            failed += 1
    return ok, skipped, failed


def apply_split_csv(src, header, tidx, prefix, part, seg_sec, manifest,
                    do_backup=True):
    """把一份跨段 CSV 按行时间戳拆到各自的「日期/段」文件里。

    策略：逐行流式读取，按需打开目标文件（同一段只写一次表头）。
    完成后把**原文件**移到备份区（不是删除），并在清单里记录每条目。
    """
    writers = {}
    paths = {}
    counts = {}
    written = 0
    img_idx = header.index("image_name") if "image_name" in header else None
    try:
        csv.field_size_limit(10 ** 7)
    except Exception:
        pass
    try:
        with open(src, newline="", errors="replace") as fp:
            r = csv.reader(fp)
            next(r, None)                     # 跳表头
            for row in r:
                if len(row) != len(header):
                    continue
                tag = None
                v = None
                if tidx is not None:
                    try:
                        v = float(row[tidx])
                        if not (v > 1.0e9):
                            v = None
                    except (ValueError, IndexError):
                        v = None
                if v is None and img_idx is not None:
                    v = _img_time(row[img_idx])
                if v is not None:
                    tag = layout.segment_of(v, seg_sec)[2]
                if tag is None:
                    # 无墙钟的行（极少）归到文件的兜底段：用首个已知段
                    tag = next(iter(paths), None) if paths else None
                    if tag is None:
                        continue
                w = writers.get(tag)
                if w is None:
                    dst = _csv_target_path(CSV_ROOT, prefix, part, tag)
                    os.makedirs(os.path.dirname(dst), exist_ok=True)
                    # ★ 目标已存在时必须**追加**而不是跳过/覆盖：
                    #   多个会话可能落在同一 60 min 段（实测 2026-11-26_102148 与
                    #   _105000 都在 10:00~11:00），跳过会**丢行**（首次迁移实测
                    #   丢了 73 251 行 / 1.26%）。追加时不再写表头。
                    existed = os.path.exists(dst) and os.path.getsize(dst) > 0
                    fpo = open(dst, "a", newline="")
                    wo = csv.writer(fpo)
                    if not existed:
                        wo.writerow(header)
                    writers[tag] = (fpo, wo)
                    paths[tag] = dst
                    counts[tag] = 0
                    w = writers[tag]
                w[1].writerow(row)
                counts[tag] = counts.get(tag, 0) + 1
                written += 1
    finally:
        for w in writers.values():
            if w is False:
                continue
            try:
                w[0].flush()
                w[0].close()
            except Exception:
                pass
    if do_backup:
        _backup(src)
    try:
        os.remove(src)
    except OSError as exc:
        print("      [警告] 删除原文件失败: %s" % exc)
    for tag, dst in sorted(paths.items()):
        manifest.write(json.dumps(
            {"op": "split", "src": src, "dst": dst, "seg": tag,
             "rows": counts.get(tag, 0), "utc": datetime.now().isoformat()},
            ensure_ascii=False) + "\n")
    return written, len(paths)


def main():
    ap = argparse.ArgumentParser(description="按日期/时段重组历史数据")
    ap.add_argument("--apply", action="store_true", help="真正执行（默认 dry-run）")
    ap.add_argument("--skip-bag", action="store_true", help="不迁移 bag")
    ap.add_argument("--skip-csv", action="store_true", help="不迁移 csv")
    ap.add_argument("--no-backup", action="store_true",
                    help="csv 迁移前不做备份（不推荐）")
    ap.add_argument("--seg-sec", type=float, default=3600.0,
                    help="分段时长（秒），默认 3600")
    args = ap.parse_args()
    seg = max(60.0, float(args.seg_sec))

    print("=" * 76)
    print("数据迁移：会话目录 -> 日期目录 + 带日期文件名（段长 %.0f s）" % seg)
    print("模式: %s" % ("APPLY（会真正移动/拆分文件）" if args.apply
                      else "DRY-RUN（只打印计划，不动文件）"))
    print("=" * 76)

    bag_moves = []
    csv_renames, csv_splits, csv_bad = [], [], []

    if not args.skip_bag:
        bag_moves, mtime_bags, bnotime = plan_bags()
        print("\n[bag] 改名 %d 个文件" % len(bag_moves))
        by_date = defaultdict(int)
        for _s, dst, _t in bag_moves:
            by_date[os.path.basename(os.path.dirname(dst))] += 1
        for d in sorted(by_date):
            print("    %s : %4d 个" % (d, by_date[d]))
        if mtime_bags:
            print("    · %d 个空 bag（rosbag 重启产生的空壳）按文件 mtime 定日期"
                  % len(mtime_bags))
        if bnotime:
            print("    ⚠ %d 个 bag 既无消息也无 mtime（保持原位）" % len(bnotime))

    if not args.skip_csv:
        csv_renames, csv_splits, csv_bad = plan_csvs(seg)
        print("\n[csv] 直接改名 %d 个；跨段需拆分 %d 个；跳过 %d 个"
              % (len(csv_renames), len(csv_splits), len(csv_bad)))
        by_date = defaultdict(int)
        for _s, dst, _t in csv_renames:
            by_date[os.path.basename(os.path.dirname(dst))] += 1
        for d in sorted(by_date):
            print("    (改名) %s : %4d 个" % (d, by_date[d]))
        if csv_splits:
            print("    待拆分文件（跨段，按行拆到各自日期/时段）:")
            for f, _h, _i, tags, _p, _pt in csv_splits[:8]:
                print("        %s  -> %d 段" % (os.path.basename(f), len(tags)))
            if len(csv_splits) > 8:
                print("        ... 其余 %d 个" % (len(csv_splits) - 8))
        for f, why in csv_bad[:8]:
            print("    ⚠ 跳过 %s（%s）" % (os.path.basename(f), why))

    total = len(bag_moves) + len(csv_renames) + len(csv_splits)
    print("\n合计可处理：bag 改名 %d + csv 改名 %d + csv 拆分 %d = %d 项"
          % (len(bag_moves), len(csv_renames), len(csv_splits), total))

    if bag_moves or csv_renames:
        print("\n样例（前 4 条改名）：")
        for s0, d0, _t in (bag_moves + csv_renames)[:4]:
            print("  %s\n    -> %s" % (s0, d0))

    if not args.apply:
        print("\n这是 DRY-RUN。确认无误后加 --apply 执行。")
        print("提示：csv 改名/拆分都会先把原文件复制到 %s。" % BACKUP_ROOT)
        return

    if total == 0:
        print("\n没有需要迁移的文件。")
        return

    os.makedirs(BACKUP_ROOT, exist_ok=True)
    manifest_path = os.path.join(
        BACKUP_ROOT, "migration_manifest_%s.jsonl"
        % datetime.now().strftime("%Y%m%d_%H%M%S"))
    print("\n写入迁移清单: %s" % manifest_path)
    with open(manifest_path, "w", encoding="utf-8") as mf:
        ok_b = skip_b = fail_b = 0
        if bag_moves:
            print("\n[1/3] bag 改名 ...")
            ok_b, skip_b, fail_b = apply_moves(bag_moves, mf, do_backup=False)
        ok_c = skip_c = fail_c = 0
        if csv_renames:
            print("[2/3] csv 改名 ...")
            ok_c, skip_c, fail_c = apply_moves(
                csv_renames, mf, do_backup=not args.no_backup)
        ok_s = n_seg = fail_s = 0
        if csv_splits:
            print("[3/3] csv 按行拆分 ...")
            for k, (f, header, tidx, _tags, prefix, part) in enumerate(csv_splits, 1):
                print("  (%d/%d) %s" % (k, len(csv_splits), os.path.basename(f)))
                try:
                    w, ns = apply_split_csv(
                        f, header, tidx, prefix, part, seg, mf,
                        do_backup=not args.no_backup)
                    ok_s += w
                    n_seg += ns
                except Exception as exc:
                    print("      [失败] %s : %s" % (os.path.basename(f), exc))
                    fail_s += 1

    print("\n完成：")
    if bag_moves:
        print("  bag 改名 : 成功 %d / 跳过 %d / 失败 %d" % (ok_b, skip_b, fail_b))
    if csv_renames:
        print("  csv 改名 : 成功 %d / 跳过 %d / 失败 %d" % (ok_c, skip_c, fail_c))
    if csv_splits:
        print("  csv 拆分 : 写出 %d 行到 %d 个段文件 / 失败 %d"
              % (ok_s, n_seg, fail_s))
    print("\n下一步：核对新结构无误后，可删除**空**的旧会话目录：")
    print("  find %s %s -maxdepth 1 -type d -name '????????-??????' -empty -delete"
          % (CSV_ROOT, BAG_ROOT))


if __name__ == "__main__":
    main()
