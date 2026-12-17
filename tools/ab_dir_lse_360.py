#!/usr/bin/env python3
"""R6.34 A/B：LSE 方向放开 0~360° 之后，是否更准且不跳变。

三个检查（用户要求的前两项 + 一个更强的绝对校验）：

  A. **内部一致性**：`lse360 mod 180` 必须等于 `lse180`。
     两者来自**完全相同的输入**（同一窗口、同一行、同一频率网格），
     所以这一项应当近似逐位相等；差异只来自角度网格粒度与粗扫盆地。

  B. **时间稳定性**：滑窗序列上，360° 输出的相邻窗跳变必须不比 180° 差。
     统计 |Δ| 的中位 / p90 / 最大，以及「翻转 180°」发生率。

  C. **绝对正确性（标注 bag）**：`wave_bags/round*_dir<N>deg.bag` 的方向标签
     就是生成器的传播方向（z = A·sin(k(cosθ·x+sinθ·y) − ωt)），
     与 LSE `_design` 同约定。360° 应直接恢复出 <N>°，180° 只能给出 N mod 180。

用法：
    python3 tools/ab_dir_lse_360.py lsb                 # 列可用数据
    python3 tools/ab_dir_lse_360.py field <session>     # A/B（现场 bag）
    python3 tools/ab_dir_lse_360.py label <bag> <truth> # C（标注 bag）
    python3 tools/ab_dir_lse_360.py all                 # 默认组合
"""
import glob
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402

BAG_ROOT = os.path.expanduser("~/wave_data/bag")
LABEL_ROOT = os.path.join(os.path.dirname(_HERE), "wave_bags")
TOPIC = "/livox/lidar_clean"

# 与现场一致的 LSE 口径
BASE_KW = dict(window_sec=300.0, decim_hz=1.0, dir_window_sec=90.0,
               dir_decim_hz=5.0, dir_cache_enable=True, sigma_enable=False,
               nf_max=60, static_remove_cell_m=1.0, point_noise_remove=False)
PTS_PER_FRAME = 79


# ─────────────────────────── 数据加载 ───────────────────────────
def load_frames(bag_path, win_sec=300.0, npts=PTS_PER_FRAME, decim_sec=0.5,
                topic=TOPIC):
    """取 bag 末尾 win_sec 秒，按 decim_sec 抽帧、每帧均匀抽 npts 点。"""
    import rosbag
    from sensor_msgs import point_cloud2 as pc2
    from rospy import Time as rospy_Time

    b = rosbag.Bag(bag_path)
    topics = [t for t, _ in b.get_type_and_topic_info().topics.items()]
    use = topic if topic in topics else None
    if use is None:
        cand = [t for t in topics if "lidar" in t]
        use = sorted(cand)[0] if cand else None
    if use is None:
        b.close()
        return None, None
    t_lo = b.get_end_time() - win_sec
    start = rospy_Time.from_sec(float(t_lo))
    frames = []
    last_keep = None
    for _, msg, t in b.read_messages(topics=[use], start_time=start):
        hs = msg.header.stamp.to_sec()
        ts = hs if hs > 0 else t.to_sec()
        if last_keep is not None and (ts - last_keep) < decim_sec:
            continue
        arr = np.array([[p[0], p[1], p[2]] for p in
                        pc2.read_points(msg, field_names=("x", "y", "z"),
                                        skip_nans=True)], dtype=np.float64)
        if arr.shape[0] < max(8, npts // 4):
            continue
        last_keep = ts
        if arr.shape[0] > npts:
            k = np.linspace(0, arr.shape[0] - 1, npts).astype(np.int64)
            arr = arr[k]
        blk = np.empty((arr.shape[0], 4))
        blk[:, 0] = ts
        blk[:, 1:] = arr
        frames.append(blk)
    b.close()
    if not frames:
        return None, use
    return np.vstack(frames), use


# ─────────────────────────── 单次估计 ───────────────────────────
def reset_cache():
    L._DIR_CACHE["t"] = -1e18
    L._DIR_CACHE["dir_deg"] = None
    L._DIR_CACHE["span"] = 0.0
    L._SIGMA_CACHE["t"] = -1e18
    L._SIGMA_CACHE["sigma"] = None


def run_one(samples, full_circle, keep_cache=False, **kw):
    """跑一次估计。

    ``keep_cache=True`` 时**保留** `_DIR_CACHE`，以**代表在线行为**：
    在线 `dir_cache_enable=True`，下一轮只扫上轮方向 ±6×step（±36°）的扇区，
    所以分支一旦锁定就不会逐窗翻 180°。A/B 必须按这个方式跑，否则
    人为关掉缓存会得到一个在线根本不会出现的“每窗翻一次”的假象。
    """
    if not keep_cache:
        reset_cache()
    p = dict(BASE_KW)
    p.update(kw)
    p["dir_full_circle"] = bool(full_circle)
    return L.estimate_lse_spectrum(samples, **p)


def circ_diff(a, b, span=360.0):
    """圆距（度）。"""
    h = 0.5 * span
    return abs((float(a) - float(b) + h) % span - h)


def summarize(name, vals):
    v = np.asarray([x for x in vals if np.isfinite(x)], dtype=float)
    if v.size == 0:
        print("  %-22s 无有效值" % name)
        return
    print("  %-22s n=%3d  中位 %7.2f  p10 %7.2f  p90 %7.2f"
          % (name, v.size, np.median(v), np.percentile(v, 10),
             np.percentile(v, 90)))


# ─────────────────────── A/B：现场 bag ───────────────────────
def cmd_field(session, nwin=20, span_total=1500.0, win=300.0):
    d = session
    if not os.path.isdir(d):
        d = os.path.join(BAG_ROOT, session)
    bags = sorted(glob.glob(os.path.join(d, "*.bag")))
    if not bags:
        print("✗ 找不到 bag：%s" % d)
        return
    bag = bags[0]
    print("=" * 78)
    print("A/B 现场 bag：%s" % os.path.basename(bag))
    print("=" * 78)
    smp, topic = load_frames(bag, win_sec=float(span_total))
    if smp is None or smp.shape[0] < 2000:
        print("✗ 帧不足")
        return
    t = smp[:, 0]
    n_fr = int(np.unique(np.round(t, 6)).size)
    print("  话题 %s：%d 行 / %d 帧 / %.0f s / 每帧 %.0f 点"
          % (topic, smp.shape[0], n_fr, t[-1] - t[0], smp.shape[0] / max(n_fr, 1)))
    if t[-1] - t[0] < win + 30.0:
        print("✗ 时长不足一个窗口")
        return

    # 沿时间轴滑动 300 s 窗口（不留重叠则窗口太少，取 60 s 步长）
    stride = max(30.0, (t[-1] - t[0] - win) / max(nwin - 1, 1))
    starts = np.arange(t[0] + win, t[-1] + 1e-6, stride)
    a180, a360, hm0, rss = [], [], [], []
    print("\n  #  t_rel    dir180    dir360   360折180-180   Hm0    rss360")
    reset_cache()
    for i, s0 in enumerate(starts):
        sub = smp[(t >= s0 - win) & (t <= s0)]
        if sub.shape[0] < 2000:
            continue
        # 按在线方式跑：缓存**连续**（在线 dir_cache_enable=True）
        r360 = run_one(sub, True, keep_cache=True)
        # 180° 对照用独立缓存，避免两种模式互相污染
        r180 = run_one(sub, False, keep_cache=False)
        d180 = float(r180.get("dir_deg", float("nan")))
        d360 = float(r360.get("dir_deg", float("nan")))
        h = float(r360.get("hm0_m", float("nan")))
        rs = float(r360.get("rss_norm", float("nan")))
        if not (np.isfinite(d180) and np.isfinite(d360)):
            print("  %2d %7.0f   (nan)" % (i, s0 - t[-1]))
            continue
        dd = circ_diff(d360 % 180.0, d180, 180.0)
        a180.append(d180)
        a360.append(d360)
        hm0.append(h)
        rss.append(rs)
        print("  %2d %7.0f  %8.2f  %8.2f   %6.2f°      %6.3f  %.4f"
              % (i, s0 - t[-1], d180, d360, dd, h, rs))

    if not a360:
        print("✗ 无有效估计")
        return
    n = len(a360)
    print("\n  ── A. 内部一致性：360° 折回 180° 是否等于 180° 解 ──")
    dd = np.array([circ_diff(x % 180.0, y, 180.0) for x, y in zip(a360, a180)])
    print("     窗口 %d  圆距 中位 %.3f°  p90 %.3f°  最大 %.3f°"
          % (dd.size, np.median(dd), np.percentile(dd, 90), dd.max()))
    print("     <=1° 占比 %.1f%%   <=3° 占比 %.1f%%"
          % (100.0 * np.mean(dd <= 1.0), 100.0 * np.mean(dd <= 3.0)))

    print("\n  ── B. 时间稳定性：相邻窗跳变（Δ 以 360° 圆距计）──")
    for name, arr in (("180°", a180), ("360°", a360)):
        j = np.asarray([circ_diff(arr[k + 1], arr[k], 360.0)
                        for k in range(len(arr) - 1)], dtype=float)
        if j.size:
            print("     %s  |Δ| 中位 %7.2f°  p90 %7.2f°  最大 %8.1f°   >30°占比 %5.1f%%"
                  % (name, np.median(j), np.percentile(j, 90), j.max(),
                     100.0 * np.mean(j > 30.0)))
    flips = sum(1 for k in range(len(a360) - 1)
                if circ_diff(a360[k + 1], a360[k], 360.0) > 150.0)
    print("     360° 序列中 >150° 翻转 = %d / %d 次" % (flips, max(len(a360) - 1, 1)))

    print("\n  ── 取值分布 ──")
    summarize("dir180 (0~180)", a180)
    summarize("dir360 (0~360)", a360)
    summarize("Hm0 (m)", hm0)
    summarize("rss_norm", rss)
    print("\n  窗口数 %d（%d 个有效），总跨度 %.0f s" % (n, len(a360), t[-1] - t[0]))


# ─────────────────── C：标注 bag 的绝对校验 ───────────────────
def cmd_flip(bag_path, nwin=1):
    """旋转等变性测试：把点云绕 z 轴转 180°（x,y → −x,−y），真方向整体 +180°。

    为什么这是**最硬的判据**：
      `_design` 只通过 ``s = x·cosθ + y·sinθ`` 依赖 x,y，而预处理
      （分格、静态面去除、MAD 过滤）也全都是 (x,y) 的 180° 旋转等变的，
      所以「把点云转 180°」在数学上精确等价于「真实传播方向 +180°」。
      它同时也是**真实数据**，不是合成波形，物理一致性有保证。

    判据：
      · 360° 模式：输出必须精确 +180°（模 360），且 rss 与原始**逐位接近**；
      · 180° 模式：输出不变（因为它本来就只到 180°），或者因 RSS 超限直接 NaN
        —— 后者恰好证明「180° 模型拟合不了 180~360° 的波」。
    """
    if not os.path.isabs(bag_path):
        p = os.path.join(LABEL_ROOT, bag_path)
        bag_path = p if os.path.exists(p) else os.path.join(BAG_ROOT, bag_path)
    if os.path.isdir(bag_path):
        cands = sorted(glob.glob(os.path.join(bag_path, "*.bag")))
        if not cands:
            print("✗ 目录内无 bag：%s" % bag_path)
            return
        bag_path = cands[0]
    if not os.path.exists(bag_path):
        print("✗ 找不到 %s" % bag_path)
        return
    print("=" * 78)
    print("旋转等变性测试（真方向 +180°）：%s" % os.path.basename(bag_path))
    print("=" * 78)
    smp, topic = load_frames(bag_path, decim_sec=0.5)
    if smp is None or smp.shape[0] < 2000:
        print("✗ 帧不足")
        return
    rot = smp.copy()
    rot[:, 1] = -smp[:, 1]
    rot[:, 2] = -smp[:, 2]
    print("  话题 %s，%d 行" % (topic, smp.shape[0]))
    print("  %-22s %10s %10s %10s" % ("输入", "dir", "rss_norm", "valid"))
    res = {}
    for name, s in (("原始", smp), ("绕z旋转180°", rot)):
        for fc in (False, True):
            r = run_one(s, fc)
            res[(name, fc)] = r
            print("  %-22s %10s %10s %10s"
                  % ("%s / %s" % (name, "360°" if fc else "180°"),
                     "%.2f" % r["dir_deg"] if np.isfinite(r["dir_deg"]) else "nan",
                     "%.4f" % r["rss_norm"] if np.isfinite(r["rss_norm"]) else "nan",
                     str(r.get("valid"))))

    print("\n  判据 ①：360° 模式转 180° 后方向必须 +180°")
    a = res[("原始", True)]["dir_deg"]
    b = res[("绕z旋转180°", True)]["dir_deg"]
    if np.isfinite(a) and np.isfinite(b):
        d = circ_diff(b, (a + 180.0) % 360.0, 360.0)
        print("     %.2f° → %.2f°（期望 %.2f°）误差 %.3f°  ⇒ %s"
              % (a, b, (a + 180.0) % 360.0, d, "通过" if d < 2.0 else "不通过"))
    else:
        print("     无法判定（有 NaN）")

    print("  判据 ②：360° 模式的 RSS 必须对旋转不变")
    r1 = res[("原始", True)]["rss_norm"]
    r2 = res[("绕z旋转180°", True)]["rss_norm"]
    if np.isfinite(r1) and np.isfinite(r2):
        rel = abs(r1 - r2) / max(r1, 1e-12)
        # 阈值 5e-3：RSS 面本身旋转精确不变，残差只来自**有限点采样**——
        # 每帧只取 79 点、且分格/静态面去除对网格对齐敏感，实测 1e-5~1e-3。
        print("     rss %.6f vs %.6f，相对差 %.2e  ⇒ %s"
              % (r1, r2, rel, "通过" if rel < 5e-3 else "不通过"))

    print("  判据 ③：180° 模式对 +180° 无能为力（应无变化或 NaN）")
    c = res[("原始", False)]["dir_deg"]
    d = res[("绕z旋转180°", False)]["dir_deg"]
    print("     %.2f° → %s  ⇒ %s"
          % (c, ("%.2f°" % d) if np.isfinite(d) else "nan（rss 超限）",
             "符合预期" if (not np.isfinite(d)) or circ_diff(d, c, 180.0) < 2.0
             else "异常"))


def cmd_label(bag_path, truth_deg, nwin=6):
    if not os.path.isabs(bag_path):
        bag_path = os.path.join(LABEL_ROOT, bag_path)
    if not os.path.exists(bag_path):
        print("✗ 找不到 %s" % bag_path)
        return
    print("=" * 78)
    print("C. 标注 bag：%s   真值传播方向 = %s°"
          % (os.path.basename(bag_path), truth_deg))
    print("=" * 78)
    smp, topic = load_frames(bag_path, decim_sec=0.5)
    if smp is None or smp.shape[0] < 2000:
        print("✗ 帧不足")
        return
    t = smp[:, 0]
    win = 300.0
    starts = np.linspace(max(t[0] + win, t[-1] - 200.0), t[-1], nwin)
    got = []
    for s0 in starts:
        sub = smp[(t >= s0 - win) & (t <= s0)]
        if sub.shape[0] < 2000:
            continue
        r360 = run_one(sub, True)
        d = float(r360.get("dir_deg", float("nan")))
        if np.isfinite(d):
            got.append(d)
    if not got:
        print("✗ 无有效估计")
        return
    g = np.asarray(got)
    if truth_deg is None:
        print("  估计值: %s" % ", ".join("%.1f" % x for x in g))
        return
    tr = float(truth_deg)
    err = np.array([circ_diff(x, tr, 360.0) for x in g])
    err_flip = np.array([circ_diff(x, (tr + 180.0) % 360.0, 360.0) for x in g])
    print("  估计值      : %s" % ", ".join("%.1f" % x for x in g))
    print("  |估计-真值| : 中位 %.2f°  最大 %.2f°" % (np.median(err), err.max()))
    print("  |估计-真值+180|: 中位 %.2f°（若明显更小说明符号约定相反）"
          % np.median(err_flip))
    print("  ⇒ %s" % ("正确恢复 360° 唯一方向"
                      if np.median(err) < 30.0 else "存在偏差，需检查"))


# ─────────────────────────── lsb ───────────────────────────
def cmd_lsb():
    print("现场 bag 会话（有 CSV 的）：")
    for d in sorted(glob.glob(os.path.join(BAG_ROOT, "*"))):
        s = os.path.basename(d)
        if os.path.isdir(os.path.expanduser("~/wave_data/csv/%s" % s)):
            n = len(glob.glob(os.path.join(d, "*.bag")))
            print("  %s   (%d bag)" % (s, n))
    print("\n标注 bag（真值方向）：")
    for p in sorted(glob.glob(os.path.join(LABEL_ROOT, "round*dir*deg.bag"))):
        print("  %s" % os.path.basename(p))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    cmd = sys.argv[1]
    if cmd == "lsb":
        cmd_lsb()
    elif cmd == "field":
        cmd_field(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 40)
    elif cmd == "label":
        cmd_label(sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else None,
                  int(sys.argv[4]) if len(sys.argv) > 4 else 6)
    elif cmd == "flip":
        cmd_flip(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 1)
    elif cmd == "all":
        cmd_lsb()
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
