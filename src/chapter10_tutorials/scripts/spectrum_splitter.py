#!/usr/bin/env python3
"""把 /wave/probe_grid_spectrum 拆成 Foxglove Plot 可直接绘制的形式。

背景：`/wave/probe_grid_spectrum` 的 data = [f0..f_{n-1}, S0..S_{n-1}]（频率与谱值拼接），
Plot 面板只能按"数组索引"画整个数组，无法把频率当 X 轴。本节点拆出：
  /wave/probe_grid_spec_psd  : 仅 S(f) 数组（配合 X=数组索引，横轴即频率网格，
                               df = 1/seg_sec = 1/120 Hz）
  /wave/probe_grid_spec_freq : 仅频率网格（供核对/自定义 X 轴）

用途：实验中作为常驻节点；回放录制 bag 时用它补齐缺失的 PSD 话题。

用法：
    python3 spectrum_splitter.py [--in /wave/probe_grid_spectrum] [--rate-limit 0]
"""
import argparse

import numpy as np
import rospy
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in", dest="topic_in", default="/wave/probe_grid_spectrum")
    ap.add_argument("--psd", dest="topic_psd", default="/wave/probe_grid_spec_psd")
    ap.add_argument("--freq", dest="topic_freq", default="/wave/probe_grid_spec_freq")
    ap.add_argument("--rate-limit", type=float, default=0.0, help="最小发布间隔秒（0=不限）")
    # 默认裁掉高频尾巴（>0.6 Hz 即 T<1.7 s 的毛细波），使谱峰在图上居中可读；
    # 置 0 或负数则不裁剪
    ap.add_argument("--fmax", type=float, default=0.6, help="频率上限 Hz（0=不裁剪）")
    # Foxglove Plot 的 XY 曲线需要 X/Y 长度严格一致；而 /wave/probe_grid_spec_psd
    # 同时被重建节点（全谱）与本节点（裁剪谱）发布，长度不一致会让面板画不出来。
    # 故额外发布一对本节点独占的话题，供 Plot 自定义 X 轴使用。
    ap.add_argument("--topic_sxy", default="/wave/spec_s", help="裁剪谱 S(f) 专用话题")
    ap.add_argument("--topic_fxy", default="/wave/spec_f", help="裁剪频率网格专用话题")
    args = ap.parse_args()

    rospy.init_node("spectrum_splitter", anonymous=True, disable_signals=True)
    pub_psd = rospy.Publisher(args.topic_psd, Float32MultiArray, queue_size=1)
    pub_freq = rospy.Publisher(args.topic_freq, Float32MultiArray, queue_size=1)
    pub_sxy = rospy.Publisher(args.topic_sxy, Float32MultiArray, queue_size=1)
    pub_fxy = rospy.Publisher(args.topic_fxy, Float32MultiArray, queue_size=1)
    state = {"last": 0.0, "n0": -1, "n1": -1}

    def on_spec(msg):
        n = int(msg.layout.dim[0].size) if msg.layout.dim else len(msg.data) // 2
        if n < 2 or len(msg.data) < 2 * n:
            return
        now = rospy.get_time()
        if args.rate_limit > 0.0 and (now - state["last"]) < args.rate_limit:
            return
        state["last"] = now
        freqs = np.asarray(msg.data[:n], dtype=float)
        spec = np.asarray(msg.data[n:], dtype=float)

        if args.fmax > 0.0:
            keep = freqs <= args.fmax
            if keep.sum() >= 8:
                # 频率网格是均匀的，裁剪后仍是均匀网格，索引与频率一一对应
                i0 = int(np.flatnonzero(keep)[0])
                i1 = int(np.flatnonzero(keep)[-1]) + 1
                freqs = freqs[i0:i1]
                spec = spec[i0:i1]
        m = freqs.size
        # 长度变化时提示一次（Plot 的 X 轴范围会随之变化）
        if m != state["n0"]:
            rospy.loginfo_throttle(5.0, "spectrum_splitter: 输出点数 %d（f 上限 %.3f Hz）", m, args.fmax)
            state["n0"] = m

        m_psd = Float32MultiArray()
        m_psd.layout.dim = [MultiArrayDimension(label="S_m2s", size=m, stride=m)]
        m_psd.data = [float(v) for v in spec]
        pub_psd.publish(m_psd)

        m_f = Float32MultiArray()
        m_f.layout.dim = [MultiArrayDimension(label="freq_hz", size=m, stride=m)]
        m_f.data = [float(v) for v in freqs]
        pub_freq.publish(m_f)

        # XY 专用对：同一回调内发布，长度必然一致
        m_sxy = Float32MultiArray()
        m_sxy.layout.dim = [MultiArrayDimension(label="S_m2s", size=m, stride=m)]
        m_sxy.data = [float(v) for v in spec]
        pub_sxy.publish(m_sxy)
        m_fxy = Float32MultiArray()
        m_fxy.layout.dim = [MultiArrayDimension(label="freq_hz", size=m, stride=m)]
        m_fxy.data = [float(v) for v in freqs]
        pub_fxy.publish(m_fxy)

    rospy.Subscriber(args.topic_in, Float32MultiArray, on_spec, queue_size=1)
    rospy.loginfo("spectrum_splitter: %s -> %s + %s (+ %s/%s, f<=%.3fHz)",
                  args.topic_in, args.topic_psd, args.topic_freq,
                  args.topic_sxy, args.topic_fxy, args.fmax)
    rospy.spin()


if __name__ == "__main__":
    main()
