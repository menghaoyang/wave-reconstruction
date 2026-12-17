#!/usr/bin/env python3
"""Log evaluation errors/stats to CSV and render summary plots."""

import csv
import math
import os
import time
import threading
from collections import deque

import numpy as np

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _HAS_MPL = True
except Exception:  # pragma: no cover
    _HAS_MPL = False

import rospy
from std_msgs.msg import Float32MultiArray


class CsvLogger:
    def __init__(self) -> None:
        self.error_topic = str(rospy.get_param("~error_topic", "/wave/params_error"))
        self.stats_topic = str(rospy.get_param("~stats_topic", "/wave/params_error_stats"))
        self.gen_height_topic = str(rospy.get_param("~gen_height_topic", "/wave/summary_gen"))
        self.gen_params_topic = str(rospy.get_param("~gen_params_topic", "/wave/params_gen"))
        self.gen_h13_topic = str(rospy.get_param("~gen_h13_topic", "/wave/summary_gen_h13"))
        self.gen_period_topic = str(rospy.get_param("~gen_period_topic", "/wave/summary_gen"))
        self.gen_dir_topic = str(rospy.get_param("~gen_dir_topic", "/wave/summary_gen"))
        self.recon_height_topic = str(rospy.get_param("~recon_height_topic", "/wave/params_sig"))
        self.recon_h_sig_topic = str(rospy.get_param("~recon_h_sig_topic", "/wave/params_sig"))
        # 标准差法 Hs=4σ：[Hs_4sigma_m, sigma_m, tide_m, n_points]
        self.recon_hs_std_topic = str(rospy.get_param("~recon_hs_std_topic", "/wave/params_hs_std"))
        self.recon_hs_4sigma_index = max(0, int(rospy.get_param("~recon_hs_4sigma_index", 0)))
        self.recon_sigma_index = max(0, int(rospy.get_param("~recon_sigma_index", 1)))
        # 时间序列法 Hs=4σ：[Hs_4sigma_ts_m, sigma_ts_m, n_probes, span_sec]
        self.recon_hs_ts_topic = str(rospy.get_param("~recon_hs_ts_topic", "/wave/params_hs_ts"))
        self.recon_hs_4sigma_ts_index = max(0, int(rospy.get_param("~recon_hs_4sigma_ts_index", 0)))
        self.recon_sigma_ts_index = max(0, int(rospy.get_param("~recon_sigma_ts_index", 1)))
        # 孔径反卷积修正 Hs：[Hs_apod_m, Hs_raw_m, k_ap, sigma_m, domain_x_m, domain_y_m]
        self.recon_hs_apod_topic = str(rospy.get_param("~recon_hs_apod_topic", "/wave/params_hs_apod"))
        self.recon_hs_apod_index = max(0, int(rospy.get_param("~recon_hs_apod_index", 0)))
        # ZC H1/3 口径修正：[Hs_h13_cal_m, Hs_h13_raw_m, c_int, Hs_4sigma_ts_m, n_waves]
        self.recon_hs_zc_cal_topic = str(rospy.get_param("~recon_hs_zc_cal_topic", "/wave/params_hs_zc_cal"))
        self.recon_hs_zc_cal_index = max(0, int(rospy.get_param("~recon_hs_zc_cal_index", 0)))
        # 时域 SIG（本质解法）：[Hs_tdsig_m, A_sig_m, sigma_m, n_probes, span_sec, n_samples]
        self.recon_hs_tdsig_topic = str(rospy.get_param("~recon_hs_tdsig_topic", "/wave/params_hs_tdsig"))
        self.recon_hs_tdsig_index = max(0, int(rospy.get_param("~recon_hs_tdsig_index", 0)))
        self.recon_h13_topic = str(rospy.get_param("~recon_h13_topic", "/wave/params_zc"))
        self.recon_hm0_topic = str(rospy.get_param("~recon_hm0_topic", "/wave/params_zc"))
        self.recon_tide_topic = str(rospy.get_param("~recon_tide_topic", "/wave/params_sig"))
        self.recon_period_topic = str(rospy.get_param("~recon_period_topic", "/wave/params_zc"))
        self.recon_tp_fft_topic = str(rospy.get_param("~recon_tp_fft_topic", "/wave/params"))
        self.recon_tp_zc_topic = str(rospy.get_param("~recon_tp_zc_topic", "/wave/params_zc"))
        self.recon_dir_topic = str(rospy.get_param("~recon_dir_topic", "/wave/params"))
        self.zc_probe_topic = str(rospy.get_param("~zc_probe_topic", "/wave/zc_probe_diagnostics"))
        self.zc_probe_log_enable = bool(rospy.get_param("~zc_probe_log_enable", True))
        self.gen_height_index = max(0, int(rospy.get_param("~gen_height_index", 0)))
        self.gen_h13_index = max(0, int(rospy.get_param("~gen_h13_index", 0)))
        self.gen_period_index = max(0, int(rospy.get_param("~gen_period_index", 1)))
        self.gen_dir_index = max(0, int(rospy.get_param("~gen_dir_index", 2)))
        default_recon_h_idx = 1 if self.recon_height_topic in ("/wave/params", "/wave/params_model") else 0
        self.recon_height_index = max(0, int(rospy.get_param("~recon_height_index", default_recon_h_idx)))
        self.recon_h_sig_index = max(0, int(rospy.get_param("~recon_h_sig_index", 0)))
        self.recon_h13_index = max(0, int(rospy.get_param("~recon_h13_index", 0)))
        self.recon_tide_index = max(0, int(rospy.get_param("~recon_tide_index", 2)))
        default_recon_t_idx = 2 if self.recon_period_topic in ("/wave/params", "/wave/params_model") else 1
        self.recon_period_index = max(0, int(rospy.get_param("~recon_period_index", default_recon_t_idx)))
        self.recon_tp_fft_index = max(0, int(rospy.get_param("~recon_tp_fft_index", 2)))
        self.recon_tp_zc_index = max(0, int(rospy.get_param("~recon_tp_zc_index", 1)))
        self.recon_dir_index = max(0, int(rospy.get_param("~recon_dir_index", 0)))
        default_recon_hm0_idx = 2 if self.recon_hm0_topic == "/wave/params_zc" else self.recon_height_index
        self.recon_hm0_index = max(0, int(rospy.get_param("~recon_hm0_index", default_recon_hm0_idx)))

        # Keep legacy launch defaults usable while still auto-aligning FFT/model tuples [dir, Hs, Tp].
        if self.recon_height_topic in ("/wave/params", "/wave/params_model") and self.recon_height_index == self.recon_dir_index:
            self.recon_height_index = 1
        if self.recon_period_topic in ("/wave/params", "/wave/params_model") and self.recon_period_index in (
            self.recon_dir_index,
            self.recon_height_index,
        ):
            self.recon_period_index = 2
        self.output_dir = str(rospy.get_param("~output_dir", "/tmp/wave_eval"))
        self.use_timestamp_dir = bool(rospy.get_param("~use_timestamp_dir", True))
        self.timestamp_format = str(rospy.get_param("~timestamp_format", "%Y%m%d_%H%M%S"))
        self.prefix = str(rospy.get_param("~prefix", "wave_eval"))
        self.flush_each_write = bool(rospy.get_param("~flush_each_write", True))
        self.plot_enable = bool(rospy.get_param("~plot_enable", True))
        self.period_compare_enable = bool(rospy.get_param("~period_compare_enable", False))
        self.plot_show_gen_td = bool(rospy.get_param("~plot_show_gen_td", True))
        self.plot_show_gen_h13_truth = bool(rospy.get_param("~plot_show_gen_h13_truth", True))
        self.plot_show_recon_hm0 = bool(rospy.get_param("~plot_show_recon_hm0", True))
        self.plot_period_sec = float(rospy.get_param("~plot_period_sec", 5.0))
        self.plot_max_points = int(rospy.get_param("~plot_max_points", 3000))
        self.plot_min_points = int(rospy.get_param("~plot_min_points", 10))
        self.eval_mode = str(self._safe_get_param("/wave_reconstruction_eval/eval_mode", "full")).lower()
        self.plot_layout = str(rospy.get_param("~plot_layout", "auto")).lower()
        # 参数序列落盘：按固定时间网格快照各方法最新值，供实验后后处理
        self.series_log_enable = bool(rospy.get_param("~series_log_enable", True))
        self.series_period_sec = max(0.2, float(rospy.get_param("~series_period_sec", 1.0)))

        if self.use_timestamp_dir:
            stamp = time.strftime(self.timestamp_format)
            self.output_dir = os.path.join(self.output_dir, stamp)
        os.makedirs(self.output_dir, exist_ok=True)
        self.error_path = os.path.join(self.output_dir, f"{self.prefix}_samples.csv")
        self.stats_path = os.path.join(self.output_dir, f"{self.prefix}_stats.csv")
        self.plot_path = os.path.join(self.output_dir, f"{self.prefix}_summary.png")
        self.context_path = os.path.join(self.output_dir, f"{self.prefix}_context.txt")
        self.zc_probe_path = os.path.join(self.output_dir, f"{self.prefix}_zc_probe.csv")

        self._write_context_file()

        self.error_file = open(self.error_path, "w", newline="")
        self.stats_file = open(self.stats_path, "w", newline="")
        self.error_writer = csv.writer(self.error_file)
        self.stats_writer = csv.writer(self.stats_file)
        self.zc_probe_file = None
        self.zc_probe_writer = None
        if self.zc_probe_log_enable:
            self.zc_probe_file = open(self.zc_probe_path, "w", newline="")
            self.zc_probe_writer = csv.writer(self.zc_probe_file)

        self.series_path = os.path.join(self.output_dir, f"{self.prefix}_series.csv")
        self.series_file = None
        self.series_writer = None
        if self.series_log_enable:
            self.series_file = open(self.series_path, "w", newline="")
            self.series_writer = csv.writer(self.series_file)
            self.series_writer.writerow(
                [
                    "t_sec",
                    "gen_hs_m",
                    "gen_h13_m",
                    "gen_tp_s",
                    "gen_dir_deg",
                    "recon_hs_m",
                    "recon_period_s",
                    "recon_dir_deg",
                    "tp_fft_s",
                    "tp_zc_s",
                    "sig_hs_m",
                    "tide_m",
                    "zc_h13_m",
                    "zc_hm0_m",
                    "hs_4sigma_m",
                    "sigma_m",
                    "hs_4sigma_ts_m",
                    "sigma_ts_m",
                    "hs_apod_m",
                    "hs_zc_cal_m",
                    "hs_tdsig_m",
                ]
            )

        self._lock = threading.Lock()
        self.last_plot_ts = 0.0
        self.err_t = deque()
        self.h_err = deque()
        self.h_abs = deque()
        self.dir_abs = deque()
        self.t_abs = deque()
        self.stats_t = deque()
        self.stats_dir_rmse = deque()
        self.stats_h_mean = deque()
        self.stats_h_rmse = deque()
        self.stats_h_med = deque()
        self.stats_t_rmse = deque()
        self.stats_pass = deque()
        self.gen_t = deque()
        self.gen_h = deque()
        self.gen_td_t = deque()
        self.gen_td_h = deque()
        self.gen_dir_t = deque()
        self.gen_dir_v = deque()
        self.recon_t = deque()
        self.recon_h = deque()
        self.recon_h_sig_t = deque()
        self.recon_h_sig_v = deque()
        self.hs_std_t = deque()
        self.hs_std_v = deque()
        self.sigma_t = deque()
        self.sigma_v = deque()
        self.hs_ts_t = deque()
        self.hs_ts_v = deque()
        self.sigma_ts_t = deque()
        self.sigma_ts_v = deque()
        self.hs_apod_t = deque()
        self.hs_apod_v = deque()
        self.hs_zc_cal_t = deque()
        self.hs_zc_cal_v = deque()
        self.hs_tdsig_t = deque()
        self.hs_tdsig_v = deque()
        self.recon_h13_t = deque()
        self.recon_h13_v = deque()
        self.recon_hm0_t = deque()
        self.recon_hm0_h = deque()
        self.gen_period_t = deque()
        self.gen_period_v = deque()
        self.recon_period_t = deque()
        self.recon_period_v = deque()
        self.recon_tp_fft_t = deque()
        self.recon_tp_fft_v = deque()
        self.recon_tp_zc_t = deque()
        self.recon_tp_zc_v = deque()
        self.recon_dir_t = deque()
        self.recon_dir_v = deque()
        self.tide_t = deque()
        self.tide_v = deque()

        if self.plot_enable and not _HAS_MPL:
            rospy.logwarn("CSV logger plot disabled: matplotlib is not available")
            self.plot_enable = False

        self.error_writer.writerow(
            [
                "t_sec",
                "dir_err_deg",
                "h_err_m",
                "t_err_s",
                "dir_abs_deg",
                "h_abs_m",
                "t_abs_s",
            ]
        )
        self.stats_writer.writerow(
            [
                "t_sec",
                "dir_mean",
                "dir_rmse",
                "dir_med",
                "h_mean",
                "h_rmse",
                "h_med",
                "t_mean",
                "t_rmse",
                "t_med",
                "pass_rate",
            ]
        )
        if self.zc_probe_writer is not None:
            self.zc_probe_writer.writerow(
                [
                    "t_sec",
                    "probe_x_m",
                    "probe_y_m",
                    "samples",
                    "probe_idx",
                    "valid_probes",
                    "n_waves",
                    "fused_h13_m",
                    "fused_hm0_spec_m",
                    "fused_tp_zc_s",
                    "fused_tp_spec_s",
                    "base_h13_m",
                    "base_hm0_spec_m",
                    "upper_env_h13_m",
                    "upper_env_hm0_spec_m",
                    "h_env_alpha",
                    "probe_h13_sorted_0",
                    "probe_h13_sorted_1",
                    "probe_h13_sorted_2",
                    "probe_h13_sorted_3",
                    "probe_h13_sorted_4",
                    "probe_hm0_sorted_0",
                    "probe_hm0_sorted_1",
                    "probe_hm0_sorted_2",
                    "probe_hm0_sorted_3",
                    "probe_hm0_sorted_4",
                ]
            )

        rospy.Subscriber(self.error_topic, Float32MultiArray, self._on_error, queue_size=20)
        rospy.Subscriber(self.stats_topic, Float32MultiArray, self._on_stats, queue_size=10)
        rospy.Subscriber(self.gen_height_topic, Float32MultiArray, self._on_gen_height, queue_size=10)
        rospy.Subscriber(self.gen_h13_topic, Float32MultiArray, self._on_gen_h13, queue_size=10)
        rospy.Subscriber(self.gen_period_topic, Float32MultiArray, self._on_gen_period, queue_size=10)
        rospy.Subscriber(self.gen_dir_topic, Float32MultiArray, self._on_gen_dir, queue_size=10)
        rospy.Subscriber(self.recon_height_topic, Float32MultiArray, self._on_recon_height, queue_size=10)
        rospy.Subscriber(self.recon_hs_std_topic, Float32MultiArray, self._on_recon_hs_std, queue_size=10)
        rospy.Subscriber(self.recon_hs_ts_topic, Float32MultiArray, self._on_recon_hs_ts, queue_size=10)
        rospy.Subscriber(self.recon_hs_apod_topic, Float32MultiArray, self._on_recon_hs_apod, queue_size=10)
        rospy.Subscriber(self.recon_hs_zc_cal_topic, Float32MultiArray, self._on_recon_hs_zc_cal, queue_size=10)
        rospy.Subscriber(self.recon_hs_tdsig_topic, Float32MultiArray, self._on_recon_hs_tdsig, queue_size=10)
        if self.recon_h_sig_topic != self.recon_height_topic or self.recon_h_sig_index != self.recon_height_index:
            rospy.Subscriber(self.recon_h_sig_topic, Float32MultiArray, self._on_recon_h_sig, queue_size=10)
        if self.recon_h13_topic != self.recon_height_topic or self.recon_h13_index != self.recon_height_index:
            rospy.Subscriber(self.recon_h13_topic, Float32MultiArray, self._on_recon_h13, queue_size=10)
        self._reuse_recon_height_for_hm0 = self.recon_hm0_topic == self.recon_height_topic
        if not self._reuse_recon_height_for_hm0:
            rospy.Subscriber(self.recon_hm0_topic, Float32MultiArray, self._on_recon_hm0, queue_size=10)
        rospy.Subscriber(self.recon_tide_topic, Float32MultiArray, self._on_recon_tide, queue_size=10)
        rospy.Subscriber(self.recon_period_topic, Float32MultiArray, self._on_recon_period, queue_size=10)
        if self.recon_tp_fft_topic != self.recon_period_topic or self.recon_tp_fft_index != self.recon_period_index:
            rospy.Subscriber(self.recon_tp_fft_topic, Float32MultiArray, self._on_recon_tp_fft, queue_size=10)
        if self.recon_tp_zc_topic != self.recon_period_topic or self.recon_tp_zc_index != self.recon_period_index:
            rospy.Subscriber(self.recon_tp_zc_topic, Float32MultiArray, self._on_recon_tp_zc, queue_size=10)
        rospy.Subscriber(self.recon_dir_topic, Float32MultiArray, self._on_recon_dir, queue_size=10)
        if self.zc_probe_log_enable:
            rospy.Subscriber(self.zc_probe_topic, Float32MultiArray, self._on_zc_probe, queue_size=20)
        rospy.on_shutdown(self._close_files)
        if self.series_log_enable:
            rospy.Timer(rospy.Duration(self.series_period_sec), self._on_series_timer)
            rospy.loginfo("CSV logger series file: %s", self.series_path)

        rospy.loginfo(
            "CSV logger started: %s, %s%s, context=%s",
            self.error_path,
            self.stats_path,
            f", plot={self.plot_path}" if self.plot_enable else "",
            self.context_path,
        )
        if self.zc_probe_log_enable:
            rospy.loginfo("CSV logger zc probe file: %s", self.zc_probe_path)

    @staticmethod
    def _safe_get_param(name: str, default=None):
        try:
            return rospy.get_param(name)
        except Exception:
            return default

    @staticmethod
    def _to_float(value, default: float = float("nan")) -> float:
        try:
            return float(value)
        except Exception:
            return default

    def _write_context_file(self) -> None:
        gen_components = self._safe_get_param("/wave_irregular_publisher/components", [])
        if not isinstance(gen_components, list):
            gen_components = []

        eval_mode = self.eval_mode
        est_topic = str(self._safe_get_param("/wave_reconstruction_eval/est_topic", "unknown"))
        recon_method = str(self._safe_get_param("/livox_wave_processor/reconstruction_method", "unknown"))
        sig_enable = bool(self._safe_get_param("/livox_wave_processor/sig_enable", False))
        zc_enable = bool(self._safe_get_param("/livox_wave_processor/zc_enable", False))

        lines = []
        lines.append("# Wave Evaluation Context")
        lines.append(f"generated_at_local={time.strftime('%Y-%m-%d %H:%M:%S')}")
        lines.append(f"output_dir={self.output_dir}")
        lines.append("")

        lines.append("[generator]")
        lines.append("wave_function=eta(x,y,t)=sum_i A_i*cos(k_i*(x*cos(theta_i)+y*sin(theta_i))-omega_i*t+phi_i)")
        lines.append(f"topic={self._safe_get_param('/wave_irregular_publisher/topic', '/livox/lidar')}")
        lines.append(f"params_topic={self.gen_params_topic}")
        lines.append(f"h13_topic={self.gen_h13_topic}")
        lines.append(f"h13_index={self.gen_h13_index}")
        lines.append(f"period_topic={self.gen_period_topic}")
        lines.append(f"rate_hz={self._safe_get_param('/wave_irregular_publisher/rate', 10.0)}")
        lines.append(f"random_sampling={self._safe_get_param('/wave_irregular_publisher/random_sampling', False)}")
        lines.append(f"phase_random={self._safe_get_param('/wave_irregular_publisher/phase_random', False)}")
        lines.append(f"sampling_mode={self._safe_get_param('/wave_irregular_publisher/sampling_mode', 'uniform')}")
        lines.append(f"h13_window_sec={self._safe_get_param('/wave_irregular_publisher/h13_window_sec', 'n/a')}")
        lines.append(f"h13_dt={self._safe_get_param('/wave_irregular_publisher/h13_dt', 'n/a')}")
        lines.append(f"components_count={len(gen_components)}")

        for idx, comp in enumerate(gen_components, start=1):
            if not isinstance(comp, (list, tuple)) or len(comp) < 3:
                lines.append(f"component_{idx}=invalid")
                continue
            amp = self._to_float(comp[0], 0.0)
            wl = self._to_float(comp[1], 0.0)
            period = self._to_float(comp[2], 0.0)
            direction = self._to_float(comp[3], 0.0) if len(comp) >= 4 else 0.0
            phase0 = self._to_float(comp[4], 0.0) if len(comp) >= 5 else 0.0
            k = (2.0 * math.pi / wl) if wl > 1e-9 else float("nan")
            omega = (2.0 * math.pi / period) if period > 1e-9 else float("nan")
            lines.append(
                "component_{idx}=A:{amp:.6f}m,L:{wl:.6f}m,T:{period:.6f}s,dir:{direction:.6f}deg,"
                "phi0:{phase0:.6f}rad,k:{k:.6f}1/m,omega:{omega:.6f}rad/s".format(
                    idx=idx,
                    amp=amp,
                    wl=wl,
                    period=period,
                    direction=direction,
                    phase0=phase0,
                    k=k,
                    omega=omega,
                )
            )

        lines.append("")
        lines.append("[reconstruction]")
        lines.append(f"eval_mode={eval_mode}")
        lines.append(f"est_topic={est_topic}")
        lines.append(f"sig_truth_mode={self._safe_get_param('/wave_reconstruction_eval/sig_truth_mode', 'spectral')}")
        lines.append(f"sig_est_height_mode={self._safe_get_param('/wave_reconstruction_eval/sig_est_height_mode', 'index')}")
        lines.append(f"sig_est_height_index={self._safe_get_param('/wave_reconstruction_eval/sig_est_height_index', 0)}")
        lines.append(f"height_thresh_mode={self._safe_get_param('/wave_reconstruction_eval/height_thresh_mode', 'fixed')}")
        lines.append(f"height_thresh_ratio={self._safe_get_param('/wave_reconstruction_eval/height_thresh_ratio', 0.1)}")
        lines.append(f"reconstruction_method={recon_method}")
        lines.append(f"sig_enable={sig_enable}")
        lines.append(f"zc_enable={zc_enable}")
        lines.append(f"sig_topic={self.recon_height_topic}")
        lines.append(f"sig_height_index={self.recon_height_index}")
        lines.append(f"recon_hm0_topic={self.recon_hm0_topic}")
        lines.append(f"recon_hm0_index={self.recon_hm0_index}")
        lines.append(f"sig_tide_index={self.recon_tide_index}")
        lines.append(f"period_compare_enable={self.period_compare_enable}")
        lines.append(f"recon_period_topic={self.recon_period_topic}")
        lines.append(f"gen_dir_topic={self.gen_dir_topic}")
        lines.append(f"recon_dir_topic={self.recon_dir_topic}")
        lines.append(f"gen_period_index={self.gen_period_index}")
        lines.append(f"recon_period_index={self.recon_period_index}")
        lines.append(f"gen_dir_index={self.gen_dir_index}")
        lines.append(f"recon_dir_index={self.recon_dir_index}")
        lines.append(f"plot_layout={self.plot_layout}")

        if sig_enable:
            lines.append(f"tide_window_sec={self._safe_get_param('/livox_wave_processor/tide_window_sec', 'n/a')}")
            lines.append(f"sig_window_sec={self._safe_get_param('/livox_wave_processor/sig_window_sec', 'n/a')}")
            lines.append(f"sig_top_fraction={self._safe_get_param('/livox_wave_processor/sig_top_fraction', 'n/a')}")
            lines.append(f"sig_publish_period={self._safe_get_param('/livox_wave_processor/sig_publish_period', 'n/a')}")

        if zc_enable:
            lines.append(f"zc_window_sec={self._safe_get_param('/livox_wave_processor/zc_window_sec', 'n/a')}")
            lines.append(f"zc_series_mode={self._safe_get_param('/livox_wave_processor/zc_series_mode', 'n/a')}")
            lines.append(f"zc_tp_mean_coeff={self._safe_get_param('/livox_wave_processor/zc_tp_mean_coeff', 'n/a')}")
            lines.append(f"zc_min_waves={self._safe_get_param('/livox_wave_processor/zc_min_waves', 'n/a')}")
            lines.append(f"zc_min_waves_adaptive={self._safe_get_param('/livox_wave_processor/zc_min_waves_adaptive', 'n/a')}")
            lines.append(f"zc_fusion_mode={self._safe_get_param('/livox_wave_processor/zc_fusion_mode', 'n/a')}")
            lines.append(f"zc_trim_ratio={self._safe_get_param('/livox_wave_processor/zc_trim_ratio', 'n/a')}")
            lines.append(f"zc_hs_median_window={self._safe_get_param('/livox_wave_processor/zc_hs_median_window', 'n/a')}")

        with open(self.context_path, "w") as context_file:
            context_file.write("\n".join(lines) + "\n")

    def _append_plot_series(self, xs: deque, ys: deque, t_sec: float, value: float) -> None:
        xs.append(float(t_sec))
        ys.append(float(value))

    def _on_series_timer(self, _event) -> None:
        if self.series_writer is None:
            return
        series_deques = (
            ("gen_hs_m", "gen_h"),
            ("gen_h13_m", "gen_td_h"),
            ("gen_tp_s", "gen_period_v"),
            ("gen_dir_deg", "gen_dir_v"),
            ("recon_hs_m", "recon_h"),
            ("recon_period_s", "recon_period_v"),
            ("recon_dir_deg", "recon_dir_v"),
            ("tp_fft_s", "recon_tp_fft_v"),
            ("tp_zc_s", "recon_tp_zc_v"),
            ("sig_hs_m", "recon_h_sig_v"),
            ("tide_m", "tide_v"),
            ("zc_h13_m", "recon_h13_v"),
            ("zc_hm0_m", "recon_hm0_h"),
            ("hs_4sigma_m", "hs_std_v"),
            ("sigma_m", "sigma_v"),
            ("hs_4sigma_ts_m", "hs_ts_v"),
            ("sigma_ts_m", "sigma_ts_v"),
            ("hs_apod_m", "hs_apod_v"),
            ("hs_zc_cal_m", "hs_zc_cal_v"),
            ("hs_tdsig_m", "hs_tdsig_v"),
        )
        t_sec = rospy.Time.now().to_sec()
        with self._lock:
            row = [t_sec]
            for _name, attr in series_deques:
                series = getattr(self, attr, None)
                row.append(float(series[-1]) if series else float("nan"))
        self._write_row(self.series_writer, row)

    def _on_gen_height(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.gen_height_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs = float(msg.data[self.gen_height_index])
        if not (hs == hs):
            return
        with self._lock:
            self._append_plot_series(self.gen_t, self.gen_h, t_sec, hs)
        self._maybe_save_plot()

    def _on_gen_h13(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.gen_h13_index:
            return
        hs_td = float(msg.data[self.gen_h13_index])
        if not (hs_td == hs_td):
            return

        t_sec = rospy.Time.now().to_sec()
        with self._lock:
            self._append_plot_series(self.gen_td_t, self.gen_td_h, t_sec, hs_td)
        self._maybe_save_plot()

    def _on_recon_height(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_height_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs = float(msg.data[self.recon_height_index])
        if not (hs == hs):
            return
        with self._lock:
            self._append_plot_series(self.recon_t, self.recon_h, t_sec, hs)
            if self._reuse_recon_height_for_hm0:
                if len(msg.data) > self.recon_hm0_index:
                    hm0 = float(msg.data[self.recon_hm0_index])
                    if hm0 == hm0:
                        self._append_plot_series(self.recon_hm0_t, self.recon_hm0_h, t_sec, hm0)
        self._maybe_save_plot()

    def _on_recon_hm0(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_hm0_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hm0 = float(msg.data[self.recon_hm0_index])
        if not (hm0 == hm0):
            return
        with self._lock:
            self._append_plot_series(self.recon_hm0_t, self.recon_hm0_h, t_sec, hm0)
        self._maybe_save_plot()

    def _on_recon_h_sig(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_h_sig_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs_sig = float(msg.data[self.recon_h_sig_index])
        if not (hs_sig == hs_sig):
            return
        with self._lock:
            self._append_plot_series(self.recon_h_sig_t, self.recon_h_sig_v, t_sec, hs_sig)
        self._maybe_save_plot()

    def _on_recon_hs_std(self, msg: Float32MultiArray) -> None:
        """标准差法 Hs=4σ：/wave/params_hs_std = [Hs_4sigma_m, sigma_m, tide_m, n_points]。"""
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= max(self.recon_hs_4sigma_index, self.recon_sigma_index):
            return
        t_sec = rospy.Time.now().to_sec()
        hs_std = float(msg.data[self.recon_hs_4sigma_index])
        sigma = float(msg.data[self.recon_sigma_index])
        with self._lock:
            if hs_std == hs_std:
                self._append_plot_series(self.hs_std_t, self.hs_std_v, t_sec, hs_std)
            if sigma == sigma:
                self._append_plot_series(self.sigma_t, self.sigma_v, t_sec, sigma)
        self._maybe_save_plot()

    def _on_recon_hs_ts(self, msg: Float32MultiArray) -> None:
        """时间序列法 Hs=4σ：/wave/params_hs_ts = [Hs_4sigma_ts_m, sigma_ts_m, n_probes, span_sec]。"""
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= max(self.recon_hs_4sigma_ts_index, self.recon_sigma_ts_index):
            return
        t_sec = rospy.Time.now().to_sec()
        hs_ts = float(msg.data[self.recon_hs_4sigma_ts_index])
        sigma_ts = float(msg.data[self.recon_sigma_ts_index])
        with self._lock:
            if hs_ts == hs_ts:
                self._append_plot_series(self.hs_ts_t, self.hs_ts_v, t_sec, hs_ts)
            if sigma_ts == sigma_ts:
                self._append_plot_series(self.sigma_ts_t, self.sigma_ts_v, t_sec, sigma_ts)
        self._maybe_save_plot()

    def _on_recon_hs_apod(self, msg: Float32MultiArray) -> None:
        """孔径反卷积修正 Hs：/wave/params_hs_apod = [Hs_apod_m, Hs_raw_m, k_ap, sigma_m, ...]。

        仅记录第 0 列（已修正值），与 4σ 原始值对照即可看出孔径修正量。
        """
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_hs_apod_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs_apod = float(msg.data[self.recon_hs_apod_index])
        if not (hs_apod == hs_apod):
            return
        with self._lock:
            self._append_plot_series(self.hs_apod_t, self.hs_apod_v, t_sec, hs_apod)
        self._maybe_save_plot()

    def _on_recon_hs_zc_cal(self, msg: Float32MultiArray) -> None:
        """ZC H1/3 口径修正：/wave/params_hs_zc_cal = [Hs_h13_cal_m, Hs_h13_raw_m, c_int, ...]。"""
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_hs_zc_cal_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs_cal = float(msg.data[self.recon_hs_zc_cal_index])
        if not (hs_cal == hs_cal):
            return
        with self._lock:
            self._append_plot_series(self.hs_zc_cal_t, self.hs_zc_cal_v, t_sec, hs_cal)
        self._maybe_save_plot()

    def _on_recon_hs_tdsig(self, msg: Float32MultiArray) -> None:
        """时域 SIG：/wave/params_hs_tdsig = [Hs_tdsig_m, A_sig_m, sigma_m, ...]。"""
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_hs_tdsig_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs_td = float(msg.data[self.recon_hs_tdsig_index])
        if not (hs_td == hs_td):
            return
        with self._lock:
            self._append_plot_series(self.hs_tdsig_t, self.hs_tdsig_v, t_sec, hs_td)
        self._maybe_save_plot()

    def _on_recon_h13(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_h13_index:
            return
        t_sec = rospy.Time.now().to_sec()
        hs_h13 = float(msg.data[self.recon_h13_index])
        if not (hs_h13 == hs_h13):
            return
        with self._lock:
            self._append_plot_series(self.recon_h13_t, self.recon_h13_v, t_sec, hs_h13)
        self._maybe_save_plot()

    def _on_gen_period(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.gen_period_index:
            return
        t_sec = rospy.Time.now().to_sec()
        period = float(msg.data[self.gen_period_index])
        if (not (period == period)) or period <= 0.0:
            return
        with self._lock:
            self._append_plot_series(self.gen_period_t, self.gen_period_v, t_sec, period)
        self._maybe_save_plot()

    def _on_recon_period(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_period_index:
            return
        t_sec = rospy.Time.now().to_sec()
        period = float(msg.data[self.recon_period_index])
        if (not (period == period)) or period <= 0.0:
            return
        with self._lock:
            self._append_plot_series(self.recon_period_t, self.recon_period_v, t_sec, period)
        self._maybe_save_plot()

    def _on_recon_tp_fft(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_tp_fft_index:
            return
        t_sec = rospy.Time.now().to_sec()
        period = float(msg.data[self.recon_tp_fft_index])
        if (not (period == period)) or period <= 0.0:
            return
        with self._lock:
            self._append_plot_series(self.recon_tp_fft_t, self.recon_tp_fft_v, t_sec, period)
        self._maybe_save_plot()

    def _on_recon_tp_zc(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_tp_zc_index:
            return
        t_sec = rospy.Time.now().to_sec()
        period = float(msg.data[self.recon_tp_zc_index])
        if (not (period == period)) or period <= 0.0:
            return
        with self._lock:
            self._append_plot_series(self.recon_tp_zc_t, self.recon_tp_zc_v, t_sec, period)
        self._maybe_save_plot()

    def _on_gen_dir(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.gen_dir_index:
            return
        t_sec = rospy.Time.now().to_sec()
        direction = float(msg.data[self.gen_dir_index])
        if not (direction == direction):
            return
        with self._lock:
            self._append_plot_series(self.gen_dir_t, self.gen_dir_v, t_sec, direction)
        self._maybe_save_plot()

    def _on_recon_dir(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_dir_index:
            return
        t_sec = rospy.Time.now().to_sec()
        direction = float(msg.data[self.recon_dir_index])
        if not (direction == direction):
            return
        with self._lock:
            self._append_plot_series(self.recon_dir_t, self.recon_dir_v, t_sec, direction)
        self._maybe_save_plot()

    def _on_recon_tide(self, msg: Float32MultiArray) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        if msg is None or not msg.data:
            return
        if len(msg.data) <= self.recon_tide_index:
            return
        t_sec = rospy.Time.now().to_sec()
        tide = float(msg.data[self.recon_tide_index])
        if not (tide == tide):
            return
        with self._lock:
            self._append_plot_series(self.tide_t, self.tide_v, t_sec, tide)
        self._maybe_save_plot()

    def _on_zc_probe(self, msg: Float32MultiArray) -> None:
        if not self.zc_probe_log_enable:
            return
        if self.zc_probe_writer is None or self.zc_probe_file is None:
            return
        if msg is None or not msg.data:
            return
        t_sec = rospy.Time.now().to_sec()
        vals = [float(v) for v in msg.data]
        row = [t_sec] + vals
        self.zc_probe_writer.writerow(row)
        if self.flush_each_write:
            self._flush()

    def _write_row(self, writer: csv.writer, row) -> None:
        writer.writerow(row)
        if self.flush_each_write:
            self._flush()

    def _flush(self) -> None:
        self.error_file.flush()
        self.stats_file.flush()
        if self.zc_probe_file is not None:
            self.zc_probe_file.flush()
        if self.series_file is not None:
            self.series_file.flush()

    def _on_error(self, msg: Float32MultiArray) -> None:
        if msg is None or not msg.data or len(msg.data) < 6:
            return
        t_sec = rospy.Time.now().to_sec()
        values = [float(v) for v in msg.data[:6]]
        row = [t_sec] + values
        self._write_row(self.error_writer, row)
        if self.plot_enable:
            with self._lock:
                self.err_t.append(t_sec)
                self.dir_abs.append(values[3])
                self.h_err.append(values[1])
                self.h_abs.append(values[4])
                self.t_abs.append(values[5])
            self._maybe_save_plot()

    def _on_stats(self, msg: Float32MultiArray) -> None:
        if msg is None or not msg.data or len(msg.data) < 10:
            return
        t_sec = rospy.Time.now().to_sec()
        values = [float(v) for v in msg.data[:10]]
        row = [t_sec] + values
        self._write_row(self.stats_writer, row)
        if self.plot_enable:
            with self._lock:
                self.stats_t.append(t_sec)
                self.stats_dir_rmse.append(values[1])
                self.stats_h_mean.append(values[3])
                self.stats_h_rmse.append(values[4])
                self.stats_h_med.append(values[5])
                self.stats_t_rmse.append(values[7])
                self.stats_pass.append(values[9])
            self._maybe_save_plot()

    def _downsample(self, xs, ys):
        max_points = max(200, int(self.plot_max_points))
        n = len(xs)
        if n <= max_points:
            return xs, ys
        step = max(1, n // max_points)
        idx = list(range(0, n, step))
        if idx[-1] != (n - 1):
            idx.append(n - 1)
        return [xs[i] for i in idx], [ys[i] for i in idx]

    def _fuse_series(self, series_list, min_required: int = 2):
        valid_series = []
        for xs, ys in series_list:
            if xs and ys and len(xs) >= 2 and len(xs) == len(ys):
                valid_series.append((np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)))
        if len(valid_series) < min_required:
            return [], []

        left = max(float(np.min(xs)) for xs, _ys in valid_series)
        right = min(float(np.max(xs)) for xs, _ys in valid_series)
        if not (left < right):
            return [], []

        base_x = np.unique(np.concatenate([xs[(xs >= left) & (xs <= right)] for xs, _ys in valid_series]))
        if base_x.size < 2:
            base_x = np.linspace(left, right, num=max(2, min(200, max(len(xs) for xs, _ys in valid_series))))

        fused_y = []
        for x_val in base_x:
            samples = []
            for xs, ys in valid_series:
                if x_val < xs[0] or x_val > xs[-1]:
                    continue
                samples.append(float(np.interp(x_val, xs, ys)))
            if not samples:
                continue
            fused_y.append(float(np.median(np.asarray(samples, dtype=float))))

        fused_x = base_x[: len(fused_y)].tolist()
        return fused_x, fused_y

    def _maybe_save_plot(self, force: bool = False) -> None:
        # 序列落盘与绘图解耦：关掉绘图不应打断 CSV 记录（该耦合曾让整张
        # 精度表全为 NaN，见 R6.13 运动矩阵事故）。
        if not self.plot_enable and self.series_writer is None:
            return
        now = time.time()
        if (not force) and (now - self.last_plot_ts < max(0.5, self.plot_period_sec)):
            return
        with self._lock:
            if (
                len(self.h_abs) < self.plot_min_points
                and len(self.gen_h) < self.plot_min_points
                and len(self.gen_td_h) < self.plot_min_points
                and len(self.recon_h) < self.plot_min_points
                and len(self.recon_h_sig_v) < self.plot_min_points
                and len(self.recon_h13_v) < self.plot_min_points
                and len(self.recon_hm0_h) < self.plot_min_points
                and len(self.gen_period_v) < self.plot_min_points
                and len(self.recon_period_v) < self.plot_min_points
                and len(self.recon_tp_fft_v) < self.plot_min_points
                and len(self.recon_tp_zc_v) < self.plot_min_points
                and len(self.gen_dir_v) < self.plot_min_points
                and len(self.recon_dir_v) < self.plot_min_points
                and len(self.tide_v) < self.plot_min_points
            ):
                return
            err_t = list(self.err_t)
            h_err = list(self.h_err)
            h_abs = list(self.h_abs)
            dir_abs = list(self.dir_abs)
            t_abs = list(self.t_abs)
            stats_t = list(self.stats_t)
            stats_dir_rmse = list(self.stats_dir_rmse)
            stats_h_mean = list(self.stats_h_mean)
            stats_h_rmse = list(self.stats_h_rmse)
            stats_h_med = list(self.stats_h_med)
            stats_t_rmse = list(self.stats_t_rmse)
            stats_pass = list(self.stats_pass)
            gen_t = list(self.gen_t)
            gen_h = list(self.gen_h)
            gen_td_t = list(self.gen_td_t)
            gen_td_h = list(self.gen_td_h)
            recon_t = list(self.recon_t)
            recon_h = list(self.recon_h)
            recon_h_sig_t = list(self.recon_h_sig_t)
            recon_h_sig_v = list(self.recon_h_sig_v)
            recon_h13_t = list(self.recon_h13_t)
            recon_h13_v = list(self.recon_h13_v)
            recon_hm0_t = list(self.recon_hm0_t)
            recon_hm0_h = list(self.recon_hm0_h)
            gen_period_t = list(self.gen_period_t)
            gen_period_v = list(self.gen_period_v)
            recon_period_t = list(self.recon_period_t)
            recon_period_v = list(self.recon_period_v)
            recon_tp_fft_t = list(self.recon_tp_fft_t)
            recon_tp_fft_v = list(self.recon_tp_fft_v)
            recon_tp_zc_t = list(self.recon_tp_zc_t)
            recon_tp_zc_v = list(self.recon_tp_zc_v)
            gen_dir_t = list(self.gen_dir_t)
            gen_dir_v = list(self.gen_dir_v)
            recon_dir_t = list(self.recon_dir_t)
            recon_dir_v = list(self.recon_dir_v)
            tide_t = list(self.tide_t)
            tide_v = list(self.tide_v)

        if (
            not err_t
            and not gen_t
            and not gen_td_t
            and not recon_t
            and not recon_h_sig_t
            and not recon_h13_t
            and not recon_hm0_t
            and not gen_period_t
            and not recon_period_t
            and not recon_tp_fft_t
            and not recon_tp_zc_t
            and not gen_dir_t
            and not recon_dir_t
            and not tide_t
            and not stats_t
        ):
            return

        t0_candidates = []
        if err_t:
            t0_candidates.append(err_t[0])
        if stats_t:
            t0_candidates.append(stats_t[0])
        if gen_t:
            t0_candidates.append(gen_t[0])
        if gen_td_t:
            t0_candidates.append(gen_td_t[0])
        if recon_t:
            t0_candidates.append(recon_t[0])
        if recon_h_sig_t:
            t0_candidates.append(recon_h_sig_t[0])
        if recon_h13_t:
            t0_candidates.append(recon_h13_t[0])
        if recon_hm0_t:
            t0_candidates.append(recon_hm0_t[0])
        if gen_period_t:
            t0_candidates.append(gen_period_t[0])
        if recon_period_t:
            t0_candidates.append(recon_period_t[0])
        if recon_tp_fft_t:
            t0_candidates.append(recon_tp_fft_t[0])
        if recon_tp_zc_t:
            t0_candidates.append(recon_tp_zc_t[0])
        if gen_dir_t:
            t0_candidates.append(gen_dir_t[0])
        if recon_dir_t:
            t0_candidates.append(recon_dir_t[0])
        if not t0_candidates:
            return
        t0 = min(t0_candidates)

        err_x = [t - t0 for t in err_t]
        stats_x = [t - t0 for t in stats_t]
        gen_x = [t - t0 for t in gen_t]
        gen_td_x = [t - t0 for t in gen_td_t]
        recon_x = [t - t0 for t in recon_t]
        recon_h_sig_x = [t - t0 for t in recon_h_sig_t]
        recon_h13_x = [t - t0 for t in recon_h13_t]
        recon_hm0_x = [t - t0 for t in recon_hm0_t]
        gen_period_x = [t - t0 for t in gen_period_t]
        recon_period_x = [t - t0 for t in recon_period_t]
        recon_tp_fft_x = [t - t0 for t in recon_tp_fft_t]
        recon_tp_zc_x = [t - t0 for t in recon_tp_zc_t]
        gen_dir_x = [t - t0 for t in gen_dir_t]
        recon_dir_x = [t - t0 for t in recon_dir_t]
        tide_x = [t - t0 for t in tide_t]
        err_x, h_abs = self._downsample(err_x, h_abs)
        err_x_t, t_abs = self._downsample([t - t0 for t in err_t], t_abs)
        err_x_d, dir_abs = self._downsample([t - t0 for t in err_t], dir_abs)
        stats_x, stats_h_rmse = self._downsample(stats_x, stats_h_rmse)
        stats_x_t, stats_t_rmse = self._downsample([t - t0 for t in stats_t], stats_t_rmse)
        stats_x_d, stats_dir_rmse = self._downsample([t - t0 for t in stats_t], stats_dir_rmse)
        stats_x_hm, stats_h_mean = self._downsample([t - t0 for t in stats_t], stats_h_mean)
        stats_x_hmed, stats_h_med = self._downsample([t - t0 for t in stats_t], stats_h_med)
        stats_x_pass, stats_pass = self._downsample([t - t0 for t in stats_t], stats_pass)
        gen_x, gen_h = self._downsample(gen_x, gen_h)
        gen_td_x, gen_td_h = self._downsample(gen_td_x, gen_td_h)
        recon_x, recon_h = self._downsample(recon_x, recon_h)
        recon_h_sig_x, recon_h_sig_v = self._downsample(recon_h_sig_x, recon_h_sig_v)
        recon_h13_x, recon_h13_v = self._downsample(recon_h13_x, recon_h13_v)
        recon_hm0_x, recon_hm0_h = self._downsample(recon_hm0_x, recon_hm0_h)
        gen_period_x, gen_period_v = self._downsample(gen_period_x, gen_period_v)
        recon_period_x, recon_period_v = self._downsample(recon_period_x, recon_period_v)
        recon_tp_fft_x, recon_tp_fft_v = self._downsample(recon_tp_fft_x, recon_tp_fft_v)
        recon_tp_zc_x, recon_tp_zc_v = self._downsample(recon_tp_zc_x, recon_tp_zc_v)
        gen_dir_x, gen_dir_v = self._downsample(gen_dir_x, gen_dir_v)
        recon_dir_x, recon_dir_v = self._downsample(recon_dir_x, recon_dir_v)
        tide_x, tide_v = self._downsample(tide_x, tide_v)

        resolved_layout = self.plot_layout
        if resolved_layout == "auto":
            resolved_layout = "sig_attachment" if self.eval_mode == "sig" else "full_compare"

        fig = plt.figure(figsize=(12, 8), dpi=120)
        ax1 = fig.add_subplot(2, 2, 1)
        ax2 = fig.add_subplot(2, 2, 2)
        ax3 = fig.add_subplot(2, 2, 3)
        ax4 = fig.add_subplot(2, 2, 4)

        if resolved_layout == "hs_tp_herr_herrpct":
            fused_hs_x, fused_hs_v = self._fuse_series(
                [
                    (recon_h_sig_x, recon_h_sig_v),
                    (recon_h13_x, recon_h13_v),
                    (recon_hm0_x, recon_hm0_h),
                ],
                min_required=2,
            )
            fused_tp_x, fused_tp_v = self._fuse_series(
                [
                    (recon_period_x, recon_period_v),
                    (recon_tp_zc_x, recon_tp_zc_v),
                ],
                min_required=1,
            )

            ax1.set_title("Hs Comparison (Fusion + FFT + source estimates)")
            if gen_x:
                ax1.plot(gen_x, gen_h, color="tab:blue", linewidth=1.3, label="generator Hs")
            if fused_hs_x:
                ax1.plot(fused_hs_x, fused_hs_v, color="tab:red", linewidth=1.8, label="fusion Hs")
            if recon_x:
                ax1.plot(recon_x, recon_h, color="0.35", linewidth=1.2, linestyle="--", label="FFT Hs")
            if recon_h_sig_x:
                ax1.plot(recon_h_sig_x, recon_h_sig_v, color="tab:purple", linewidth=1.1, linestyle="--", label="recon Hs (SIG)")
            if recon_h13_x:
                ax1.plot(recon_h13_x, recon_h13_v, color="tab:orange", linewidth=1.1, linestyle=":", label="recon Hs (ZC H1/3)")
            if recon_hm0_x:
                ax1.plot(recon_hm0_x, recon_hm0_h, color="tab:green", linewidth=1.1, linestyle="-.", label="recon Hs (ZC Hm0)")
            if gen_x or fused_hs_x or recon_x or recon_h_sig_x or recon_h13_x or recon_hm0_x:
                ax1.legend(loc="upper right")
            else:
                ax1.text(0.5, 0.5, "no Hs data", ha="center", va="center", transform=ax1.transAxes)
            ax1.set_xlabel("t (s)")
            ax1.set_ylabel("Hs (m)")
            ax1.grid(True, alpha=0.3)

            ax2.set_title("Tp Comparison (Fusion + FFT + ZC)")
            if gen_period_x:
                ax2.plot(gen_period_x, gen_period_v, color="tab:blue", linewidth=1.2, label="generator Tp")
            if fused_tp_x:
                ax2.plot(fused_tp_x, fused_tp_v, color="tab:red", linewidth=1.8, label="fusion Tp")
            if recon_period_x:
                ax2.plot(recon_period_x, recon_period_v, color="0.35", linewidth=1.2, linestyle="--", label="FFT Tp")
            if recon_tp_fft_x:
                ax2.plot(recon_tp_fft_x, recon_tp_fft_v, color="tab:purple", linewidth=1.1, linestyle="--", label="recon Tp (FFT)")
            if recon_tp_zc_x:
                ax2.plot(recon_tp_zc_x, recon_tp_zc_v, color="tab:green", linewidth=1.1, linestyle=":", label="recon Tp (ZC)")
            if gen_period_x or fused_tp_x or recon_period_x or recon_tp_fft_x or recon_tp_zc_x:
                ax2.legend(loc="upper right")
            else:
                ax2.text(0.5, 0.5, "no Tp data", ha="center", va="center", transform=ax2.transAxes)
            ax2.set_xlabel("t (s)")
            ax2.set_ylabel("Tp (s)")
            ax2.grid(True, alpha=0.3)

            herr_x = []
            herr_m = []
            herr_pct_x = []
            herr_pct = []
            if gen_x and recon_x and gen_h and recon_h:
                gx = np.asarray(gen_x, dtype=float)
                gy = np.asarray(gen_h, dtype=float)
                rx = np.asarray(recon_x, dtype=float)
                ry = np.asarray(recon_h, dtype=float)

                if gx.size >= 2 and rx.size >= 1:
                    g_order = np.argsort(gx)
                    r_order = np.argsort(rx)
                    gx = gx[g_order]
                    gy = gy[g_order]
                    rx = rx[r_order]
                    ry = ry[r_order]

                    in_range = (rx >= gx[0]) & (rx <= gx[-1])
                    if np.any(in_range):
                        rx = rx[in_range]
                        ry = ry[in_range]
                        gy_interp = np.interp(rx, gx, gy)
                        err_m = ry - gy_interp
                        herr_x = rx.tolist()
                        herr_m = err_m.tolist()

                        nonzero = np.abs(gy_interp) > 1e-6
                        if np.any(nonzero):
                            herr_pct_x = rx[nonzero].tolist()
                            herr_pct = ((err_m[nonzero] / gy_interp[nonzero]) * 100.0).tolist()

            ax3.set_title("Hs Error")
            if herr_x:
                herr_x, herr_m = self._downsample(herr_x, herr_m)
                ax3.plot(herr_x, herr_m, color="tab:orange", linewidth=1.2, label="Hs_recon - Hs_gen")
                ax3.axhline(0.0, color="0.35", linewidth=1.0, linestyle="--", alpha=0.8)
                ax3.legend(loc="upper right")
            else:
                ax3.text(0.5, 0.5, "no Hs error data", ha="center", va="center", transform=ax3.transAxes)
            ax3.set_xlabel("t (s)")
            ax3.set_ylabel("error (m)")
            ax3.grid(True, alpha=0.3)

            ax4.set_title("Hs Error Percentage")
            if herr_pct_x:
                herr_pct_x, herr_pct = self._downsample(herr_pct_x, herr_pct)
                ax4.plot(herr_pct_x, herr_pct, color="tab:red", linewidth=1.2, label="(Hs_recon-Hs_gen)/Hs_gen * 100")
                ax4.axhline(0.0, color="0.35", linewidth=1.0, linestyle="--", alpha=0.8)
                ax4.legend(loc="upper right")
            else:
                ax4.text(0.5, 0.5, "no Hs percent-error data", ha="center", va="center", transform=ax4.transAxes)
            ax4.set_xlabel("t (s)")
            ax4.set_ylabel("error (%)")
            ax4.grid(True, alpha=0.3)

            fig.suptitle("Wave Evaluation Summary (Hs/Tp/Error)", fontsize=13)
        elif resolved_layout in ("sig_attachment", "sig_attachment_hs_pct"):
            use_hs_pct_layout = (resolved_layout == "sig_attachment_hs_pct")
            if gen_x:
                ax1.plot(gen_x, gen_h, color="tab:blue", linewidth=1.3, label="generator Hs (spectral Hm0)")
            if self.plot_show_gen_h13_truth and gen_td_x:
                ax1.plot(
                    gen_td_x,
                    gen_td_h,
                    color="tab:orange",
                    linestyle="--",
                    linewidth=1.4,
                    label="generator H1/3 truth",
                )
            if recon_x:
                ax1.plot(recon_x, recon_h, color="tab:red", linewidth=1.3, label="reconstruction Hs")
            if self.plot_show_recon_hm0 and recon_hm0_x:
                ax1.plot(
                    recon_hm0_x,
                    recon_hm0_h,
                    color="tab:green",
                    linewidth=1.2,
                    linestyle="-.",
                    label="reconstruction Hs (spectral Hm0)",
                )
            if use_hs_pct_layout:
                ax1.set_title("Hs (Gen Spectral / Gen H1/3 / Recon)")
            else:
                ax1.set_title("Hs Comparison (Gen Hm0/H1/3 + Recon)")
            ax1.set_xlabel("t (s)")
            ax1.set_ylabel("Hs (m)")
            ax1.grid(True, alpha=0.3)
            if gen_x or recon_x or (self.plot_show_gen_h13_truth and gen_td_x) or (self.plot_show_recon_hm0 and recon_hm0_x):
                ax1.legend(loc="upper right")

            if self.period_compare_enable:
                ax2.set_title("Generated vs Reconstructed Peak Period")
                if gen_period_x:
                    ax2.plot(gen_period_x, gen_period_v, color="tab:blue", linewidth=1.2, label="generator Tp")
                if recon_period_x:
                    ax2.plot(recon_period_x, recon_period_v, color="tab:red", linewidth=1.2, label="reconstruction period")
                if gen_period_x or recon_period_x:
                    ax2.legend(loc="upper right")
                else:
                    ax2.text(0.5, 0.5, "no period data", ha="center", va="center", transform=ax2.transAxes)
                ax2.set_xlabel("t (s)")
                ax2.set_ylabel("period (s)")
                ax2.grid(True, alpha=0.3)
            else:
                ax2.set_title("Reconstructed Tide vs Time")
                if tide_x:
                    ax2.plot(tide_x, tide_v, color="tab:purple", linewidth=1.1, label="recon tide")
                    ax2.legend(loc="upper right")
                else:
                    ax2.text(0.5, 0.5, "no tide data", ha="center", va="center", transform=ax2.transAxes)
                ax2.set_xlabel("t (s)")
                ax2.set_ylabel("tide (m)")
                ax2.grid(True, alpha=0.3)

            ax3.set_title("Rolling H Stats")
            if stats_x_hm:
                ax3.plot(stats_x_hm, stats_h_mean, color="tab:blue", linewidth=1.2, label="h_mean")
            if stats_x:
                ax3.plot(stats_x, stats_h_rmse, color="tab:orange", linewidth=1.2, label="h_rmse")
            if stats_x_hmed:
                ax3.plot(stats_x_hmed, stats_h_med, color="tab:green", linewidth=1.2, label="h_med")
            ax3.set_xlabel("t (s)")
            ax3.set_ylabel("error (m)")
            ax3.grid(True, alpha=0.3)
            if stats_x_hm or stats_x or stats_x_hmed:
                ax3.legend(loc="upper right")

            if use_hs_pct_layout:
                ax4.set_title("Recon Hs Error vs Gen Spectral (%)")
                pct_x = []
                pct_v = []
                if gen_x and recon_x and gen_h and recon_h:
                    gx = np.asarray(gen_x, dtype=float)
                    gy = np.asarray(gen_h, dtype=float)
                    rx = np.asarray(recon_x, dtype=float)
                    ry = np.asarray(recon_h, dtype=float)

                    if gx.size >= 2 and rx.size >= 1:
                        g_order = np.argsort(gx)
                        r_order = np.argsort(rx)
                        gx = gx[g_order]
                        gy = gy[g_order]
                        rx = rx[r_order]
                        ry = ry[r_order]

                        in_range = (rx >= gx[0]) & (rx <= gx[-1])
                        if np.any(in_range):
                            rx = rx[in_range]
                            ry = ry[in_range]
                            gy_interp = np.interp(rx, gx, gy)
                            nonzero = np.abs(gy_interp) > 1e-6
                            if np.any(nonzero):
                                rx = rx[nonzero]
                                ry = ry[nonzero]
                                gy_interp = gy_interp[nonzero]
                                err_pct = (ry - gy_interp) / gy_interp * 100.0
                                pct_x = rx.tolist()
                                pct_v = err_pct.tolist()

                if pct_x:
                    pct_x, pct_v = self._downsample(pct_x, pct_v)
                    ax4.plot(
                        pct_x,
                        pct_v,
                        color="tab:red",
                        linewidth=1.2,
                        label="(Hs_recon - Hs_gen_spec) / Hs_gen_spec * 100",
                    )
                    ax4.axhline(0.0, color="0.35", linewidth=1.0, linestyle="--", alpha=0.8)
                    mean_abs_pct = float(np.mean(np.abs(np.asarray(pct_v, dtype=float))))
                    ax4.text(
                        0.02,
                        0.96,
                        f"mean |err| = {mean_abs_pct:.2f}%",
                        ha="left",
                        va="top",
                        transform=ax4.transAxes,
                    )
                    ax4.legend(loc="upper right")
                else:
                    ax4.text(0.5, 0.5, "no percent-error data", ha="center", va="center", transform=ax4.transAxes)
                ax4.set_xlabel("t (s)")
                ax4.set_ylabel("error (%)")
                ax4.grid(True, alpha=0.3)
            else:
                ax4.set_title("Pass Rate")
                if stats_x_pass:
                    pass_pct = [v * 100.0 for v in stats_pass]
                    ax4.plot(stats_x_pass, pass_pct, color="tab:green", linewidth=1.2)
                else:
                    ax4.text(0.5, 0.5, "no pass-rate data", ha="center", va="center", transform=ax4.transAxes)
                ax4.set_xlabel("t (s)")
                ax4.set_ylabel("pass (%)")
                ax4.set_ylim(0.0, 100.0)
                ax4.grid(True, alpha=0.3)

            fig.suptitle("Wave Evaluation Summary", fontsize=13)
        else:
            if gen_x:
                ax1.plot(gen_x, gen_h, color="tab:blue", linewidth=1.3, label="generator Hs (spectral Hm0)")
            if self.plot_show_gen_h13_truth and gen_td_x:
                ax1.plot(
                    gen_td_x,
                    gen_td_h,
                    color="tab:orange",
                    linestyle="--",
                    linewidth=1.4,
                    label="generator H1/3 truth",
                )
            if recon_x:
                ax1.plot(recon_x, recon_h, color="tab:red", linewidth=1.3, label="reconstruction Hs")
            if self.plot_show_recon_hm0 and recon_hm0_x:
                ax1.plot(
                    recon_hm0_x,
                    recon_hm0_h,
                    color="tab:green",
                    linewidth=1.2,
                    linestyle="-.",
                    label="reconstruction Hs (spectral Hm0)",
                )
            if gen_x or (self.plot_show_gen_h13_truth and gen_td_x) or recon_x or (self.plot_show_recon_hm0 and recon_hm0_x):
                ax1.set_title("Hs Comparison")
                ax1.set_xlabel("t (s)")
                ax1.set_ylabel("Hs (m)")
                ax1.grid(True, alpha=0.3)
                ax1.legend(loc="upper right")
            else:
                ax1.set_title("Hs Comparison")
                ax1.text(0.5, 0.5, "no height comparison data", ha="center", va="center", transform=ax1.transAxes)

            if gen_period_x or recon_period_x:
                if gen_period_x:
                    ax2.plot(gen_period_x, gen_period_v, color="tab:blue", linewidth=1.2, label="generator Tp")
                if recon_period_x:
                    ax2.plot(recon_period_x, recon_period_v, color="tab:red", linewidth=1.2, label="reconstruction Tp")
                ax2.set_title("Tp Comparison")
                ax2.set_xlabel("t (s)")
                ax2.set_ylabel("Tp (s)")
                ax2.grid(True, alpha=0.3)
                ax2.legend(loc="upper right")
            else:
                ax2.set_title("Tp Comparison")
                ax2.text(0.5, 0.5, "no period data", ha="center", va="center", transform=ax2.transAxes)

            if gen_dir_x or recon_dir_x:
                if gen_dir_x:
                    ax3.plot(gen_dir_x, gen_dir_v, color="tab:blue", linewidth=1.2, label="generator dir")
                if recon_dir_x:
                    ax3.plot(recon_dir_x, recon_dir_v, color="tab:red", linewidth=1.2, label="reconstruction dir")
                ax3.set_title("Direction Comparison")
                ax3.set_xlabel("t (s)")
                ax3.set_ylabel("dir (deg)")
                ax3.grid(True, alpha=0.3)
                ax3.legend(loc="upper right")
            else:
                ax3.set_title("Direction Comparison")
                ax3.text(0.5, 0.5, "no direction data", ha="center", va="center", transform=ax3.transAxes)

            if err_x or stats_x:
                if err_x_d:
                    ax4.plot(err_x_d, dir_abs, color="tab:blue", linewidth=1.0, alpha=0.75, label="|dir err| (deg)")
                if err_x:
                    ax4.plot(err_x, h_abs, color="tab:orange", linewidth=1.0, alpha=0.75, label="|Hs err| (m)")
                if err_x_t:
                    ax4.plot(err_x_t, t_abs, color="tab:green", linewidth=1.0, alpha=0.75, label="|Tp err| (s)")
                if stats_x_d:
                    ax4.plot(stats_x_d, stats_dir_rmse, color="tab:blue", linestyle="--", linewidth=1.4, label="dir rmse")
                if stats_x:
                    ax4.plot(stats_x, stats_h_rmse, color="tab:orange", linestyle="--", linewidth=1.4, label="Hs rmse")
                if stats_x_t:
                    ax4.plot(stats_x_t, stats_t_rmse, color="tab:green", linestyle="--", linewidth=1.4, label="Tp rmse")
                ax4.set_title("Error Comparison")
                ax4.set_xlabel("t (s)")
                ax4.set_ylabel("abs / rmse")
                ax4.grid(True, alpha=0.3)
                ax4.legend(loc="upper right")
            else:
                ax4.set_title("Error Comparison")
                ax4.text(0.5, 0.5, "no error data", ha="center", va="center", transform=ax4.transAxes)

            fig.suptitle("Wave Evaluation Summary (Hs / Tp / Dir / Error)", fontsize=13)
        fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.97])
        fig.savefig(self.plot_path)
        plt.close(fig)
        self.last_plot_ts = now

    def _close_files(self) -> None:
        if self.plot_enable:
            try:
                self._maybe_save_plot(force=True)
            except Exception as exc:
                rospy.logwarn("CSV logger plot save failed on shutdown: %s", exc)
        try:
            self._flush()
        except Exception:
            pass
        try:
            self.error_file.close()
            self.stats_file.close()
            if self.zc_probe_file is not None:
                self.zc_probe_file.close()
            if self.series_file is not None:
                self.series_file.close()
        except Exception:
            pass


def main() -> None:
    rospy.init_node("wave_reconstruction_csv_logger")
    CsvLogger()
    rospy.spin()


if __name__ == "__main__":
    main()
