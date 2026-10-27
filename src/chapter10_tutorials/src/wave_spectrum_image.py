#!/usr/bin/env python3
"""订阅 /wave/probe_grid_spectrum，用 matplotlib 绘制 S(f) 谱图并发布 CompressedImage。

消息格式: Float32MultiArray, data = [f0..f_{n-1}, S0..S_{n-1}], n = layout.dim[0].size
发布话题: /wave/spectrum_image (sensor_msgs/CompressedImage, png)
运行: python3 wave_spectrum_image.py [--topic-in /wave/probe_grid_spectrum] [--topic-out /wave/spectrum_image]
"""
import sys

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32MultiArray

HISTORY_FADE = 6  # 保留最近 N 帧淡色背景


def main():
    args = sys.argv[1:]
    def arg_of(name, default):
        return args[args.index(name) + 1] if name in args else default

    topic_in = arg_of("--topic-in", "/wave/probe_grid_spectrum")
    topic_out = arg_of("--topic-out", "/wave/spectrum_image")
    rospy.init_node("wave_spectrum_image", anonymous=True, disable_signals=True)

    fig, ax = plt.subplots(figsize=(4.0, 3.0), dpi=110)
    history = []
    last_pub = [0.0]
    pub = rospy.Publisher(topic_out, CompressedImage, queue_size=1)

    def on_spec(msg):
        n = int(msg.layout.dim[0].size) if msg.layout.dim else len(msg.data) // 2
        if n < 2 or len(msg.data) < 2 * n:
            return
        now = rospy.get_time()
        if now - last_pub[0] < 1.0:
            return
        last_pub[0] = now
        f = np.asarray(msg.data[:n], dtype=float)
        s = np.asarray(msg.data[n:], dtype=float)
        history.append((f, s))
        if len(history) > HISTORY_FADE:
            history.pop(0)
        ax.clear()
        for i, (fh, sh) in enumerate(history[:-1]):
            ax.plot(fh, sh, color="#9ec7e8", lw=0.8, alpha=0.35)
        ax.plot(f, s, color="#1976d2", lw=1.6)
        i_pk = int(np.argmax(s)) if s.size else 0
        if s.size and s[i_pk] > 0:
            ax.plot(f[i_pk], s[i_pk], "o", color="#f5774d", ms=5)
            ax.annotate(
                "Tp=%.2fs" % (1.0 / max(f[i_pk], 1e-9)) if f[i_pk] > 0 else "",
                (f[i_pk], s[i_pk]),
                textcoords="offset points",
                xytext=(6, 4),
                fontsize=8,
                color="#f5774d",
            )
        ax.set_xlabel("Frequency (Hz)", fontsize=9)
        ax.set_ylabel("S(f)  m$^2$s", fontsize=9)
        ax.set_title("Probe ensemble spectrum (latest %d)" % len(history), fontsize=9)
        ax.tick_params(labelsize=8)
        ax.grid(alpha=0.3)
        fig.tight_layout()
        import io

        buf = io.BytesIO()
        fig.savefig(buf, format="png", dpi=110)
        out = CompressedImage()
        out.header.stamp = rospy.Time.now()
        out.format = "png"
        out.data = buf.getvalue()
        pub.publish(out)

    rospy.Subscriber(topic_in, Float32MultiArray, on_spec, queue_size=1)
    rospy.loginfo("wave_spectrum_image: %s -> %s", topic_in, topic_out)
    rospy.spin()


if __name__ == "__main__":
    main()
