#!/usr/bin/env python3
"""数据落盘的**时间分片布局**（按天建目录 + 按固定时长滚动换文件）。

设计目标（用户要求）：
  1. 每个 csv / bag 文件名都带日期；
  2. **每天**一个 csv 目录、一个 bag 目录；
  3. 每 ``seg_sec``（默认 3600 s = 60 min）另起新文件；
  4. 所有文件都滚动保存（段内再按行数/体积切 part）。

最终路径形如：

    <root>/2026-12-01/wave_estimators_20261201_0800_part000.csv
    <root>/2026-12-01/wave_udp_20261201_0800_part000.csv
    <root>/2026-12-01/wave_reconstruction_metrics_20261201_0800.csv
    <root>/2026-12-01/wave_reconstruction_lidar_20261201_0800_0.bag

为什么段起点用「本地午夜 + 整数倍偏移」而不是 ``floor(t/seg_sec)``
------------------------------------------------------------------
``floor(t/3600)`` 是按 **UTC 纪元**对齐的，在 UTC+8 下会得到 :00 整点，
但在 UTC+5:30 这类半时区就会得到 :30 —— 同一份代码换个时区文件名就变了。
以**本地当日午夜**为基准取整，任何时区都能得到「整点」且跨夏令时不会错位。

为什么目录用 ``YYYY-MM-DD``、文件用 ``YYYYMMDD_HHMM``
-----------------------------------------------------
目录要人类可读、按字典序即时间序；文件名去掉分隔符是为了短且仍可按字典序
排序。两者都取自**同一个段起点**，所以「文件所在目录」与「文件名里的日期」
永远一致，不存在 R6.x 之前"目录按启动时刻、数据跨四天"的问题。
"""

import os
from datetime import datetime

#: 默认分段时长（秒）。60 min。
DEFAULT_SEG_SEC = 3600


def segment_of(ts: float, seg_sec: float = DEFAULT_SEG_SEC) -> "tuple[float, str, str]":
    """返回 ``ts`` 所属时间段的 ``(seg_start_ts, date_str, seg_tag)``。

    · ``seg_start_ts``：段起点的 epoch 秒（浮点，整秒）
    · ``date_str``：``YYYY-MM-DD``（按**段起点**的本地日期；跨午夜的段归入起点那天）
    · ``seg_tag``：``YYYYMMDD_HHMM``

    段长非法（<=0）时退化为「按小时」。
    """
    t = float(ts)
    try:
        seg = float(seg_sec)
    except (TypeError, ValueError):
        seg = float(DEFAULT_SEG_SEC)
    if not (seg > 0.0) or seg != seg:
        seg = float(DEFAULT_SEG_SEC)
    dt = datetime.fromtimestamp(t)
    midnight = dt.replace(hour=0, minute=0, second=0, microsecond=0)
    off = (dt - midnight).total_seconds()
    k = int(off // seg)
    start = midnight.timestamp() + k * seg
    sdt = datetime.fromtimestamp(start)
    return start, sdt.strftime("%Y-%m-%d"), sdt.strftime("%Y%m%d_%H%M")


def segment_of_len(ts: float, seg_sec: float = DEFAULT_SEG_SEC) -> "tuple[float, float]":
    """返回 ``(seg_start_ts, seg_end_ts)``，便于判断"何时该换文件"。"""
    start, _d, _t = segment_of(ts, seg_sec)
    seg = float(seg_sec)
    if not (seg > 0.0) or seg != seg:
        seg = float(DEFAULT_SEG_SEC)
    return start, start + seg


def dated_dir(root: str, ts: float, seg_sec: float = DEFAULT_SEG_SEC) -> str:
    """``<root>/YYYY-MM-DD``（按段起点的日期）。"""
    _s, date_str, _t = segment_of(ts, seg_sec)
    return os.path.join(os.path.expanduser(str(root)), date_str)


def dated_filename(prefix: str, ts: float, seg_sec: float = DEFAULT_SEG_SEC,
                   part: "int | None" = None, ext: str = ".csv") -> str:
    """``<prefix>_<YYYYMMDD_HHMM>[ _partNNN]<ext>``。

    ``part`` 为 ``None`` 时不加 part 段（用于每段恰好一个的文件，如 metrics）。
    """
    _s, _d, tag = segment_of(ts, seg_sec)
    return filename_from_tag(prefix, tag, part, ext)


def filename_from_tag(prefix: str, seg_tag: str,
                      part: "int | None" = None, ext: str = ".csv") -> str:
    """用**已确定的**段标签拼文件名。

    为什么需要这个：段内按行数/体积滚动 ``part001 → part002`` 时，
    不能用 ``time.time()`` 重新算段 —— 那一刻可能刚好跨进下一段，会把
    part 文件写进错误的段标签里。调用方必须持有 ``_seg_tag`` 并原样传入。
    """
    if not seg_tag:
        seg_tag = "unknown"
    if part is None:
        return "%s_%s%s" % (prefix, seg_tag, ext)
    return "%s_%s_part%03d%s" % (prefix, seg_tag, int(part), ext)


def dated_path(root: str, prefix: str, ts: float,
               seg_sec: float = DEFAULT_SEG_SEC,
               part: "int | None" = None, ext: str = ".csv") -> str:
    """目录 + 文件名的完整路径。"""
    return os.path.join(dated_dir(root, ts, seg_sec),
                        dated_filename(prefix, ts, seg_sec, part, ext))


def parse_dated_name(name: str) -> "dict | None":
    """解析文件名里的段标签（历史迁移脚本用）。

    支持：
      · ``<prefix>_YYYYMMDD_HHMM_partNNN.csv``
      · ``<prefix>_YYYYMMDD_HHMM.csv``
      · ``<prefix>_YYYYMMDD_HHMM_N.bag``（rosbag --split 的原生编号）

    返回 ``{"prefix","ts","seg_tag","date","part"}``；不匹配返回 ``None``。
    """
    import re
    base = os.path.basename(name)
    stem, ext = os.path.splitext(base)
    m = re.match(r"^(?P<prefix>.+?)_(?P<ymd>\d{8})_(?P<hm>\d{4})"
                 r"(?:_part(?P<part>\d+))?(?:_(?P<idx>\d+))?$", stem)
    if not m:
        return None
    ymd, hm = m.group("ymd"), m.group("hm")
    try:
        dt = datetime.strptime(ymd + hm, "%Y%m%d%H%M")
    except ValueError:
        return None
    part = m.group("part") if m.group("part") is not None else m.group("idx")
    return {
        "prefix": m.group("prefix"),
        "ts": dt.timestamp(),
        "seg_tag": "%s_%s" % (ymd, hm),
        "date": "%s-%s-%s" % (ymd[:4], ymd[4:6], ymd[6:8]),
        "part": int(part) if part is not None else None,
        "ext": ext,
    }
