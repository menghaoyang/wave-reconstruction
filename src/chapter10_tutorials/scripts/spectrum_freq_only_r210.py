#!/usr/bin/env python3
"""R2.10 可视化补丁 v2：发布频率数组 + 老话题名别名，保证任意版本的谱面板有数据。

背景：wave_reconstruction v2.7+ 自发布 /wave/probe_grid_spec_psd（S 数组），
不再发布频率数组；而 Foxglove 布局存在多个版本的接线：
  - 新接线：Y=/wave/probe_grid_spec_psd.data[:]  X=/wave/probe_grid_spec_freq.data[:]
  - 旧接线：Y=/wave/spec_s.data[:]               X=/wave/spec_f.data[:]
本节点订阅 /wave/probe_grid_spectrum（dim0=freqs + dim1=S），同时发布：
  /wave/probe_grid_spec_freq  /wave/spec_f   （频率数组，Hz）
  /wave/spec_s                （S 数组，与 probe_grid_spec_psd 同值同长）
"""
import rospy
from std_msgs.msg import Float32MultiArray


def main():
    rospy.init_node("spectrum_alias_r210", disable_signals=True)
    pub_freq = rospy.Publisher("/wave/probe_grid_spec_freq",
                               Float32MultiArray, queue_size=2)
    pub_spec_f = rospy.Publisher("/wave/spec_f",
                                 Float32MultiArray, queue_size=2)
    pub_spec_s = rospy.Publisher("/wave/spec_s",
                                 Float32MultiArray, queue_size=2)
    state = {"nf": -1}

    def on_spec(msg):
        try:
            nf = int(msg.layout.dim[0].size)
            if nf <= 0 or nf * 2 > len(msg.data):
                return
            if state["nf"] != nf:
                state["nf"] = nf
                rospy.loginfo("freq 数组长度 nf=%d (df=1/120Hz)", nf)
            dim = __import__("std_msgs.msg", fromlist=["MultiArrayDimension"])
            f_msg = Float32MultiArray()
            f_msg.layout.dim.append(
                dim.MultiArrayDimension(label="freq_hz", size=nf, stride=nf))
            f_msg.data = [float(v) for v in msg.data[:nf]]
            pub_freq.publish(f_msg)
            pub_spec_f.publish(f_msg)
            s_msg = Float32MultiArray()
            s_msg.layout.dim.append(
                dim.MultiArrayDimension(label="S_m2s", size=nf, stride=nf))
            s_msg.data = [float(v) for v in msg.data[nf:2 * nf]]
            pub_spec_s.publish(s_msg)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn_throttle(10, "谱别名发布失败: %s", exc)

    rospy.Subscriber("/wave/probe_grid_spectrum", Float32MultiArray, on_spec,
                     queue_size=2)
    rospy.loginfo("spectrum_alias_r210 就绪（spec_f/spec_s/probe_grid_spec_freq）")
    rospy.spin()


if __name__ == "__main__":
    main()
