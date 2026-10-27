#!/usr/bin/env python3
import math
import rospy
from std_msgs.msg import Float32MultiArray

state = {
    "model": None,   # (amp, kx_cpm, ky_cpm, omega, phi)
    "fft": None,     # (dir_deg, H, T)
    "zc": None,      # (Hs, Tz)
}

def fmt(val):
    return "nan" if val is None or not math.isfinite(val) else f"{val:.3f}"


def print_state():
    m = state["model"]
    f = state["fft"]
    z = state["zc"]
    if m:
        amp, kx_cpm, ky_cpm, omega, phi = m
        k_mag = math.hypot(kx_cpm, ky_cpm)
        lam = float("nan") if k_mag <= 1e-9 else 1.0 / k_mag
        dir_deg = (math.degrees(math.atan2(ky_cpm, kx_cpm)) + 360.0) % 360.0
        period = float("nan") if omega <= 1e-9 else 2.0 * math.pi / omega
    else:
        amp = lam = dir_deg = period = phi = float("nan")
    if f:
        fft_dir, fft_H, fft_T = f
    else:
        fft_dir = fft_H = fft_T = float("nan")
    if z:
        zc_Hs, zc_Tz = z
    else:
        zc_Hs = zc_Tz = float("nan")
    rospy.loginfo(
        "[compare] MODEL: amp=%.3f m lam=%.2f m dir=%.1f deg T=%.2f s phi=%.2f | "
        "FFT: dir=%.1f deg H=%.2f m T=%.2f s | "
        "ZC: Hs=%.2f m Tz=%.2f s",
        amp,
        lam,
        dir_deg,
        period,
        phi,
        fft_dir,
        fft_H,
        fft_T,
        zc_Hs,
        zc_Tz,
    )


def cb_model(msg: Float32MultiArray):
    if len(msg.data) < 5:
        return
    state["model"] = tuple(float(x) for x in msg.data[:5])
    print_state()


def cb_fft(msg: Float32MultiArray):
    if len(msg.data) < 3:
        return
    state["fft"] = tuple(float(x) for x in msg.data[:3])
    print_state()


def cb_zc(msg: Float32MultiArray):
    if len(msg.data) < 2:
        return
    state["zc"] = tuple(float(x) for x in msg.data[:2])
    print_state()


def main():
    rospy.init_node("wave_compare_monitor")
    topic_model = rospy.get_param("~topic_model", "/wave/model_params")
    topic_fft = rospy.get_param("~topic_fft", "/wave/params")
    topic_zc = rospy.get_param("~topic_zc", "/wave/params_zc")
    rospy.Subscriber(topic_model, Float32MultiArray, cb_model, queue_size=1)
    rospy.Subscriber(topic_fft, Float32MultiArray, cb_fft, queue_size=1)
    rospy.Subscriber(topic_zc, Float32MultiArray, cb_zc, queue_size=1)
    rospy.loginfo(
        "wave_compare_monitor started. topics: model=%s fft=%s zc=%s",
        topic_model,
        topic_fft,
        topic_zc,
    )
    rospy.spin()


if __name__ == "__main__":
    main()
