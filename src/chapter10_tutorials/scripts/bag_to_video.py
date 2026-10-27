#!/usr/bin/env python3
"""把分工况 rosbag 渲染成可视化视频（点云俯视 + 关键参数曲线）。

不依赖 Foxglove 前端，离线从 bag 出片，用于逐工况观察/汇报。

用法：
    python3 bag_to_video.py <bag文件> [--step 3] [--fps 10] [--out xx.mp4]

画面布局（1280x720）：
    左 2/3：点云俯视图，颜色映射为高程 z（波面形态）
    右 1/3：自上而下 3 条时序曲线（Hm0 / Tp / 波向），随 bag 时间推进
"""
import argparse
import os
import sys
from collections import deque

import cv2
import numpy as np
import rosbag
from sensor_msgs import point_cloud2 as pc2

W, H = 1280, 720
CLOUD_W = 840           # 左侧点云区宽度
PANEL_H = H // 3


def grid_of(points, xr=(1.0, 50.0), yr=(0.0, 50.0), res=112):
    """把散点投影成 res×res 高程图；空格填 NaN。

    用 bincount 求每格均值（比逐格 median 快两个数量级）；先按 1%~99% 分位
    裁掉离群点，抑制均值被拉偏。
    """
    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]
    m = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    x, y, z = x[m], y[m], z[m]
    img = np.full((res, res), np.nan, dtype=np.float32)
    if x.size == 0:
        return img
    lo, hi = np.percentile(z, [1.0, 99.0])
    keep = (z >= lo) & (z <= hi)
    if keep.sum() >= 16:
        x, y, z = x[keep], y[keep], z[keep]
    ix = np.clip(((x - xr[0]) / (xr[1] - xr[0]) * (res - 1)), 0, res - 1).astype(np.int64)
    iy = np.clip(((y - yr[0]) / (yr[1] - yr[0]) * (res - 1)), 0, res - 1).astype(np.int64)
    idx = iy * res + ix
    cnt = np.bincount(idx, minlength=res * res).reshape(res, res).astype(np.float32)
    s = np.bincount(idx, weights=z.astype(np.float64), minlength=res * res).reshape(res, res)
    valid = cnt > 0
    img[valid] = (s[valid] / cnt[valid]).astype(np.float32)
    return img


def fill_holes(img, iters=2):
    """对空洞做邻域均值扩散填充，让点云图连成面而非零散点。"""
    out = img.copy()
    nan_mask = ~np.isfinite(out)
    if not nan_mask.any():
        return out
    filled = np.where(np.isfinite(out), out, 0.0).astype(np.float32)
    known = np.isfinite(out).astype(np.float32)
    kernel = np.ones((3, 3), np.float32)
    for _ in range(iters):
        num = cv2.filter2D(filled, -1, kernel, borderType=cv2.BORDER_REPLICATE)
        den = cv2.filter2D(known, -1, kernel, borderType=cv2.BORDER_REPLICATE)
        new = np.where(den > 0, num / np.maximum(den, 1e-6), filled)
        new_known = np.where(den > 0, 1.0, known)
        filled, known = new.astype(np.float32), new_known.astype(np.float32)
    out = np.where(nan_mask, filled, out)
    return out


def cloud_to_bgr(img, zlim):
    """高程图 -> BGR 图像（turbo 风格简化色带 + 空洞留黑）。"""
    lo, hi = zlim
    span = max(1e-6, hi - lo)
    t = np.clip((img - lo) / span, 0.0, 1.0)
    t = np.nan_to_num(t, nan=0.0)
    valid = np.isfinite(img)
    # 蓝 -> 青 -> 绿 -> 黄 -> 红
    r = np.clip(1.6 * t - 0.4, 0, 1)
    g = np.clip(1.6 * np.minimum(t, 1 - t) + 0.2, 0, 1)
    b = np.clip(1.0 - 1.8 * t, 0, 1)
    out = np.stack([b, g, r], axis=-1) * 255.0
    out[~valid] = 0
    return out.astype(np.uint8)


def draw_curve(canvas, vals, color, title, x_off, y_off, w, h, vmin=None, vmax=None, unit=""):
    """在 canvas 的指定区域画一条随时间推进的曲线。"""
    sub = canvas[y_off:y_off + h, x_off:x_off + w]
    sub[:] = (28, 28, 28)
    cv2.putText(sub, title, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
    v = np.asarray(vals, dtype=float)
    fin = v[np.isfinite(v)]
    if fin.size < 2:
        return
    lo = float(np.min(fin)) if vmin is None else vmin
    hi = float(np.max(fin)) if vmax is None else vmax
    if hi - lo < 1e-9:
        hi = lo + 1.0
    pad = 22
    n = v.size
    xs = np.linspace(pad, w - 6, n)
    ys = (h - 14) - (np.clip((v - lo) / (hi - lo), 0, 1) * (h - 14 - pad))
    ok = np.isfinite(v)
    pts = np.stack([xs[ok], ys[ok]], axis=-1).astype(np.int32)
    if pts.shape[0] >= 2:
        cv2.polylines(sub, [pts], False, color, 1, cv2.LINE_AA)
    cv2.putText(sub, f"{v[-1]:.2f}{unit}", (w - 96, 18), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, color, 1, cv2.LINE_AA)
    cv2.putText(sub, f"{lo:.2f}", (4, h - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (140, 140, 140), 1)
    cv2.putText(sub, f"{hi:.2f}", (4, pad + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (140, 140, 140), 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--step", type=int, default=3, help="每 N 个点云帧取 1 帧渲染")
    ap.add_argument("--fps", type=float, default=10.0, help="输出视频帧率")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    bag_path = os.path.abspath(args.bag)
    out = args.out or os.path.splitext(bag_path)[0] + ".mp4"
    print(f"输入 {bag_path}\n输出 {out}")

    # 先扫一遍取参数话题（体积小），确定曲线范围
    series = {"hm0": [], "tp": [], "dir": [], "t": []}
    with rosbag.Bag(bag_path) as bag:
        info = bag.get_type_and_topic_info()
        have = set(info.topics.keys())
        print("bag 内话题:", sorted(have))
        # /wave/params_zc: [H1/3, Tp_spec, Hm0, n_waves, valid, Tm]
        for topic, msg, t in bag.read_messages(topics=[x for x in ["/wave/params_zc", "/wave/probe_grid_params", "/wave/probe_dir"] if x in have]):
            ts = msg.header.stamp.to_sec() if hasattr(msg, "header") else t.to_sec()
            d = list(msg.data)
            if topic == "/wave/params_zc" and len(d) >= 3:
                series["t"].append(ts)
                series["hm0"].append(d[2])
                series["tp"].append(d[1])
                series["dir"].append(float("nan"))
            elif topic == "/wave/probe_grid_params" and len(d) >= 2:
                series["t"].append(ts)
                series["hm0"].append(d[0])
                series["tp"].append(d[1])
                series["dir"].append(float("nan"))
            elif topic == "/wave/probe_dir" and len(d) >= 1:
                series["t"].append(ts)
                series["hm0"].append(float("nan"))
                series["tp"].append(float("nan"))
                series["dir"].append(d[0])

    if not series["t"]:
        print("bag 内没有参数话题，无法出片")
        return 1
    order = np.argsort(series["t"])
    st = np.array(series["t"])[order]
    shm0 = np.array(series["hm0"])[order]
    stp = np.array(series["tp"])[order]
    sdir = np.array(series["dir"])[order]
    t_span = st[-1] - st[0]
    print(f"参数时段 {t_span:.0f}s  样本 {st.size}  Hm0 {np.nanmean(shm0):.2f}m  Tp {np.nanmean(stp):.2f}s")
    dir_valid = sdir[np.isfinite(sdir)]
    dir_lo = float(np.min(dir_valid)) - 5 if dir_valid.size else 0.0
    dir_hi = float(np.max(dir_valid)) + 5 if dir_valid.size else 360.0

    n_cloud = 0
    with rosbag.Bag(bag_path) as bag:
        for topic, msg, t in bag.read_messages(topics=["/livox/lidar"]):
            n_cloud += 1
    print(f"点云帧 {n_cloud}  渲染帧 ≈ {n_cloud // args.step}")

    writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"),
                             args.fps, (W, H))
    if not writer.isOpened():
        print("VideoWriter 打开失败")
        return 1

    buf_hm0 = deque(maxlen=600)
    buf_tp = deque(maxlen=600)
    buf_dir = deque(maxlen=600)
    i_cloud = 0
    i_param = 0
    zlim_hist = deque(maxlen=30)
    canvas = np.zeros((H, W, 3), dtype=np.uint8)

    with rosbag.Bag(bag_path) as bag:
        for topic, msg, t in bag.read_messages(topics=["/livox/lidar", "/wave/params_zc",
                                                      "/wave/probe_grid_params", "/wave/probe_dir"]):
            ts = t.to_sec()
            if topic != "/livox/lidar":
                while i_param < st.size and st[i_param] <= ts:
                    buf_hm0.append(shm0[i_param])
                    buf_tp.append(stp[i_param])
                    buf_dir.append(sdir[i_param])
                    i_param += 1
                continue

            i_cloud += 1
            if i_cloud % args.step:
                continue
            # 参数缓冲推进到当前时刻
            while i_param < st.size and st[i_param] <= ts:
                buf_hm0.append(shm0[i_param])
                buf_tp.append(stp[i_param])
                buf_dir.append(sdir[i_param])
                i_param += 1

            pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)),
                           dtype=np.float32)
            if pts.size == 0:
                continue
            img = grid_of(pts)
            img = fill_holes(img, iters=2)
            fin = img[np.isfinite(img)]
            if fin.size:
                zlim_hist.append((float(np.percentile(fin, 2)), float(np.percentile(fin, 98))))
            lo = float(np.median([a for a, _ in zlim_hist]))
            hi = float(np.median([b for _, b in zlim_hist]))
            cloud_bgr = cloud_to_bgr(img, (lo, hi))
            cloud_bgr = cv2.resize(cloud_bgr, (CLOUD_W - 16, H - 16), interpolation=cv2.INTER_NEAREST)

            canvas[:] = (18, 18, 18)
            canvas[8:H - 8, 8:CLOUD_W - 8] = cloud_bgr
            cv2.putText(canvas, f"t={ts - st[0]:6.1f}s  Hs(height color {lo:.2f}~{hi:.2f} m)",
                        (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)

            xo = CLOUD_W
            draw_curve(canvas, list(buf_hm0), (80, 220, 80), "Hm0 (m)", xo, 0, W - xo, PANEL_H, vmin=0.0, vmax=6.0)
            draw_curve(canvas, list(buf_tp), (80, 180, 255), "Tp (s)", xo, PANEL_H, W - xo, PANEL_H, vmin=0.0, vmax=20.0)
            draw_curve(canvas, list(buf_dir), (230, 160, 60), "Wave dir (deg)", xo, 2 * PANEL_H, W - xo, PANEL_H,
                       vmin=dir_lo, vmax=dir_hi)
            writer.write(canvas)

    writer.release()
    print(f"完成: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
