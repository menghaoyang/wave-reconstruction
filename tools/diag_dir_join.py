#!/usr/bin/env python3
"""把 UDP 实际发出的 dir 与三路口径按时间对齐，定位跳变来源。"""
import bisect
import csv
import glob
import os
import sys


def load(path):
    try:
        with open(path, newline="", errors="replace") as fp:
            r = list(csv.reader(fp))
    except (csv.Error, OSError):
        return [], []
    if not r:
        return [], []
    hdr = r[0]
    out = []
    for row in r[1:]:
        if len(row) != len(hdr):
            continue
        d = {}
        for i, k in enumerate(hdr):
            try:
                d[k] = float(row[i])
            except ValueError:
                d[k] = float("nan")
        out.append(d)
    return hdr, out


def fmt(v):
    return "   nan" if v != v else "%6.1f" % v


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else sorted(
        glob.glob(os.path.expanduser("~/wave_data/csv/*/")),
        key=os.path.getmtime)[-1]
    _, est = load(os.path.join(d, "wave_estimators_part000.csv"))
    _, udp = load(os.path.join(d, "wave_udp_part000.csv"))
    if not est or not udp:
        print("缺数据")
        return
    t_est = [r["t_sec"] for r in est]
    print("session =", d)
    print("est 行=%d  udp 行=%d" % (len(est), len(udp)))
    print("%8s %7s %7s %7s %8s %8s %7s %7s"
          % ("t_rel", "udp_dir", "probe", "grad", "lse_dir", "Tp_lse", "Hs4s", "d_dir"))
    t0 = udp[0]["t_sec"]
    prev = None
    for u in udp:
        t = u["t_sec"]
        i = bisect.bisect_left(t_est, t)
        i = min(max(i, 0), len(est) - 1)
        e = est[i]
        # 只打印有明显跳变或每 15 s
        dd = ""
        if prev is not None:
            v = ((u["dir_deg"] - prev + 180.0) % 360.0) - 180.0
            dd = "%6.1f" % v
        big = prev is not None and abs(((u["dir_deg"] - prev + 180.0) % 360.0) - 180.0) > 20.0
        if big or int(t - t0) % 15 == 0:
            print("%8.0f %s %s %s %s %s %s %s"
                  % (t - t0, fmt(u["dir_deg"]), fmt(e.get("probe_dir_deg", float("nan"))),
                     fmt(e.get("grad_dir_deg", float("nan"))),
                     fmt(e.get("lse_dir_deg", float("nan"))),
                     fmt(e.get("lse_tp_s", float("nan"))),
                     fmt(e.get("hs_ts_4sigma_m", float("nan"))), dd))
        prev = u["dir_deg"]


if __name__ == "__main__":
    main()
