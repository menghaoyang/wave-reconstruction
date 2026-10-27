#!/usr/bin/env python3
"""Evaluate wave reconstruction against generator summary (simulation only)."""

from collections import deque
from typing import Deque, Optional, Tuple

import math
import rospy
import numpy as np
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


class WaveReconstructionEvaluator:
	def __init__(self) -> None:
		self.gen_topic = str(rospy.get_param("~gen_topic", "/wave/summary_gen"))
		self.gen_params_topic = str(rospy.get_param("~gen_params_topic", "/wave/params_gen"))
		self.gen_use_params = bool(rospy.get_param("~gen_use_params", True))
		self.gen_use_dispersion = bool(rospy.get_param("~gen_use_dispersion", True))
		self.dir_ambiguity_180 = bool(rospy.get_param("~dir_ambiguity_180", True))
		self.gravity = float(rospy.get_param("~gravity", 9.81))
		self.eval_mode = str(rospy.get_param("~eval_mode", "full")).lower()
		self.error_topic = str(rospy.get_param("~error_topic", "/wave/params_error"))
		self.stats_topic = str(rospy.get_param("~stats_topic", "/wave/params_error_stats"))
		self.period_compare_enable = bool(rospy.get_param("~period_compare_enable", False))
		self.use_model_params = bool(rospy.get_param("~use_model_params", True))
		if self.eval_mode == "sig":
			default_est = "/wave/params_sig"
		else:
			default_est = "/wave/params_model" if self.use_model_params else "/wave/params"
		self.est_topic = str(rospy.get_param("~est_topic", default_est))
		self.max_age = float(rospy.get_param("~max_age", 1.0))
		self.window_sec = float(rospy.get_param("~window_sec", 120.0))
		self.eval_period = float(rospy.get_param("~eval_period", 1.0))
		self.dir_thresh = float(rospy.get_param("~dir_thresh_deg", 10.0))
		self.height_thresh = float(rospy.get_param("~height_thresh_m", 0.1))
		self.height_thresh_mode = str(rospy.get_param("~height_thresh_mode", "relative_gen")).lower()
		self.height_thresh_ratio = float(rospy.get_param("~height_thresh_ratio", 0.1))
		self.height_thresh_min_m = float(rospy.get_param("~height_thresh_min_m", 0.0))
		self.period_thresh = float(rospy.get_param("~period_thresh_s", 0.5))
		self.sig_truth_mode = str(rospy.get_param("~sig_truth_mode", "spectral")).lower()
		self.sig_est_height_mode = str(rospy.get_param("~sig_est_height_mode", "index")).lower()
		self.sig_est_height_index = max(0, int(rospy.get_param("~sig_est_height_index", 0)))
		self.sig_est_period_index = max(0, int(rospy.get_param("~sig_est_period_index", 1)))
		self.gen_h13_window_sec = float(rospy.get_param("~gen_h13_window_sec", 600.0))
		self.gen_h13_dt = float(rospy.get_param("~gen_h13_dt", 0.05))

		self.gen_last: Optional[Tuple[float, float, float, float]] = None
		self._gen_h13_comp_key = None
		self._gen_h13_cached = float("nan")
		self.samples: Deque[Tuple[float, float, float, float]] = deque()
		self.pass_count = 0
		self.total_count = 0

		self.pub_error = rospy.Publisher(self.error_topic, Float32MultiArray, queue_size=1)
		self.pub_stats = rospy.Publisher(self.stats_topic, Float32MultiArray, queue_size=1)

		rospy.Subscriber(self.gen_topic, Float32MultiArray, self._on_gen_summary, queue_size=5)
		rospy.Subscriber(self.gen_params_topic, Float32MultiArray, self._on_gen_params, queue_size=5)
		rospy.Subscriber(self.est_topic, Float32MultiArray, self._on_est, queue_size=5)
		rospy.Timer(rospy.Duration(self.eval_period), self._on_timer)

	@staticmethod
	def _wrap_deg(deg: float) -> float:
		return (deg + 180.0) % 360.0 - 180.0

	def _resolve_height_threshold(self, hs_gen: float) -> float:
		mode = self.height_thresh_mode
		if mode in ("relative", "relative_gen", "ratio"):
			h = abs(float(hs_gen)) * max(0.0, float(self.height_thresh_ratio))
			h = max(float(self.height_thresh_min_m), h)
			return h
		return max(0.0, float(self.height_thresh))

	def _select_sig_est_height_index(self) -> int:
		mode = self.sig_est_height_mode
		if mode in ("h13", "h1/3", "hs_h13"):
			return 0
		if mode in ("hm0", "hm0_spec", "spec", "spectral"):
			return 2
		return int(self.sig_est_height_index)

	def _compute_time_domain_h13(self, flat_params) -> float:
		n_comp = len(flat_params) // 5
		if n_comp <= 0:
			return float("nan")

		comps = []
		max_period = 0.0
		for i in range(n_comp):
			idx = i * 5
			amp = float(flat_params[idx])
			period = float(flat_params[idx + 2])
			phase0 = float(flat_params[idx + 4]) if (idx + 4) < len(flat_params) else 0.0
			if period <= 1e-9:
				continue
			omega = 2.0 * math.pi / period
			comps.append((amp, omega, phase0))
			max_period = max(max_period, period)

		if not comps:
			return float("nan")

		t_span = max(30.0, float(self.gen_h13_window_sec), 8.0 * max_period)
		dt = max(0.01, float(self.gen_h13_dt))
		n_samples = int(t_span / dt) + 1
		max_samples = 200000
		if n_samples > max_samples:
			dt = t_span / float(max_samples)
			n_samples = max_samples

		t = np.linspace(0.0, t_span, n_samples, endpoint=False, dtype=float)
		eta = np.zeros_like(t, dtype=float)
		for amp, omega, phase0 in comps:
			eta += amp * np.sin(-omega * t + phase0)

		cross = np.where((eta[:-1] < 0.0) & (eta[1:] >= 0.0))[0]
		if cross.size < 2:
			span = float(np.max(eta) - np.min(eta))
			return span if span > 0.0 else float("nan")

		wave_heights = []
		for i in range(int(cross.size) - 1):
			start = int(cross[i]) + 1
			end = int(cross[i + 1]) + 1
			if end - start < 2:
				continue
			seg = eta[start : end + 1]
			h = float(np.max(seg) - np.min(seg))
			if np.isfinite(h) and h > 0.0:
				wave_heights.append(h)

		if not wave_heights:
			span = float(np.max(eta) - np.min(eta))
			return span if span > 0.0 else float("nan")

		hs_sorted = np.sort(np.asarray(wave_heights, dtype=float))[::-1]
		n_top = max(1, int(np.ceil(hs_sorted.size / 3.0)))
		return float(np.mean(hs_sorted[:n_top]))

	def _on_gen_summary(self, msg: Float32MultiArray) -> None:
		if msg is None or not msg.data or len(msg.data) < 3:
			return
		hs, tp, dir_deg = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
		if self.gen_use_params:
			return
		self.gen_last = (rospy.Time.now().to_sec(), hs, tp, dir_deg)

	def _on_gen_params(self, msg: Float32MultiArray) -> None:
		if not self.gen_use_params:
			return
		if msg is None or not msg.data or len(msg.data) < 5:
			return
		flat = [float(v) for v in msg.data]
		n = len(flat) // 5
		if n <= 0:
			return
		amps = []
		wls = []
		periods = []
		dirs = []
		for i in range(n):
			idx = i * 5
			amps.append(flat[idx])
			wls.append(flat[idx + 1])
			periods.append(flat[idx + 2])
			dirs.append(flat[idx + 3])
		energies = [0.5 * a * a for a in amps]
		m0 = sum(energies)
		hs_spec = 4.0 * math.sqrt(m0) if m0 > 0.0 else 0.0

		flat_key = tuple(round(v, 9) for v in flat)
		if flat_key != self._gen_h13_comp_key:
			self._gen_h13_cached = self._compute_time_domain_h13(flat)
			self._gen_h13_comp_key = flat_key
		hs_h13 = self._gen_h13_cached

		hs = hs_spec
		if self.eval_mode == "sig" and self.sig_truth_mode in ("h13", "h1/3", "time_domain") and np.isfinite(hs_h13):
			hs = float(hs_h13)
		if energies:
			idx_peak = int(max(range(n), key=lambda i: energies[i]))
			if self.gen_use_dispersion and wls[idx_peak] > 0.0:
				k = 2.0 * math.pi / wls[idx_peak]
				omega = math.sqrt(self.gravity * k)
				tp = (2.0 * math.pi / omega) if omega > 0.0 else 0.0
			else:
				tp = periods[idx_peak]
			dirs_rad = [math.radians(d) for d in dirs]
			c = sum(w * math.cos(a) for w, a in zip(energies, dirs_rad))
			s = sum(w * math.sin(a) for w, a in zip(energies, dirs_rad))
			dir_deg = math.degrees(math.atan2(s, c)) if (c != 0.0 or s != 0.0) else 0.0
		else:
			tp = 0.0
			dir_deg = 0.0
		self.gen_last = (rospy.Time.now().to_sec(), float(hs), float(tp), float(dir_deg))

	def _on_est(self, msg: Float32MultiArray) -> None:
		if self.gen_last is None:
			return
		t_now = rospy.Time.now().to_sec()
		t_gen, hs_gen, tp_gen, dir_gen = self.gen_last
		if (t_now - t_gen) > self.max_age:
			return

		if self.eval_mode == "sig":
			if msg is None or not msg.data:
				return
			hs_idx = self._select_sig_est_height_index()
			if len(msg.data) <= hs_idx:
				return
			hs_est = float(msg.data[hs_idx])
			if not np.isfinite(hs_est):
				return
			dir_err = 0.0
			h_err = hs_est - hs_gen
			dir_abs = 0.0
			h_abs = abs(h_err)
			t_err = 0.0
			t_abs = 0.0
			if self.period_compare_enable:
				if len(msg.data) <= self.sig_est_period_index:
					return
				t_est = float(msg.data[self.sig_est_period_index])
				if not np.isfinite(t_est):
					return
				t_err = t_est - tp_gen
				t_abs = abs(t_err)
		else:
			if msg is None or not msg.data or len(msg.data) < 3:
				return
			dir_est, h_est, t_est = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
			dir_err = self._wrap_deg(dir_est - dir_gen)
			if self.dir_ambiguity_180:
				dir_err_alt = self._wrap_deg(dir_est - (dir_gen + 180.0))
				if abs(dir_err_alt) < abs(dir_err):
					dir_err = dir_err_alt
			h_err = h_est - hs_gen
			t_err = t_est - tp_gen
			dir_abs = abs(dir_err)
			h_abs = abs(h_err)
			t_abs = abs(t_err)

		self.samples.append((t_now, dir_abs, h_abs, t_abs))
		self._trim_samples(t_now)

		if self.eval_mode == "sig":
			h_thresh = self._resolve_height_threshold(hs_gen)
			ok = h_abs <= h_thresh
			if self.period_compare_enable:
				ok = ok and (t_abs <= self.period_thresh)
		else:
			ok = (dir_abs <= self.dir_thresh) and (h_abs <= self.height_thresh) and (t_abs <= self.period_thresh)
		self.total_count += 1
		if ok:
			self.pass_count += 1

		msg_err = Float32MultiArray()
		msg_err.layout.dim = [
			MultiArrayDimension(label="dir_err_deg,h_err_m,t_err_s,dir_abs,h_abs,t_abs", size=6, stride=6)
		]
		msg_err.data = [float(dir_err), float(h_err), float(t_err), float(dir_abs), float(h_abs), float(t_abs)]
		self.pub_error.publish(msg_err)

	def _trim_samples(self, t_now: float) -> None:
		if self.window_sec <= 0.0:
			return
		t_min = t_now - self.window_sec
		while self.samples and self.samples[0][0] < t_min:
			self.samples.popleft()

	def _on_timer(self, _event) -> None:
		if not self.samples:
			return
		arr = list(self.samples)
		dir_abs = [v[1] for v in arr]
		h_abs = [v[2] for v in arr]
		t_abs = [v[3] for v in arr]

		def _stats(vals):
			mean = float(sum(vals) / len(vals))
			rmse = float(math.sqrt(sum(v * v for v in vals) / len(vals)))
			med = float(sorted(vals)[len(vals) // 2])
			return mean, rmse, med

		dir_mean, dir_rmse, dir_med = _stats(dir_abs)
		h_mean, h_rmse, h_med = _stats(h_abs)
		t_mean, t_rmse, t_med = _stats(t_abs)
		pass_rate = float(self.pass_count) / float(self.total_count) if self.total_count > 0 else 0.0

		msg_stats = Float32MultiArray()
		msg_stats.layout.dim = [
			MultiArrayDimension(
				label="dir_mean,dir_rmse,dir_med,h_mean,h_rmse,h_med,t_mean,t_rmse,t_med,pass_rate",
				size=10,
				stride=10,
			)
		]
		msg_stats.data = [
			dir_mean,
			dir_rmse,
			dir_med,
			h_mean,
			h_rmse,
			h_med,
			t_mean,
			t_rmse,
			t_med,
			pass_rate,
		]
		self.pub_stats.publish(msg_stats)

		if self.eval_mode == "sig":
			if self.period_compare_enable:
				rospy.loginfo(
					"[eval-sig+tp] H_abs mean=%.3f rmse=%.3f med=%.3f | T_abs mean=%.3f rmse=%.3f med=%.3f | pass=%.1f%%",
					h_mean,
					h_rmse,
					h_med,
					t_mean,
					t_rmse,
					t_med,
					pass_rate * 100.0,
				)
			else:
				rospy.loginfo(
					"[eval-sig] H_abs mean=%.3f rmse=%.3f med=%.3f | pass=%.1f%%",
					h_mean,
					h_rmse,
					h_med,
					pass_rate * 100.0,
				)
		else:
			rospy.loginfo(
				"[eval] dir_abs mean=%.2f rmse=%.2f med=%.2f | "
				"H_abs mean=%.3f rmse=%.3f med=%.3f | "
				"T_abs mean=%.3f rmse=%.3f med=%.3f | pass=%.1f%%",
				dir_mean,
				dir_rmse,
				dir_med,
				h_mean,
				h_rmse,
				h_med,
				t_mean,
				t_rmse,
				t_med,
				pass_rate * 100.0,
			)


def main() -> None:
	rospy.init_node("wave_reconstruction_eval")
	WaveReconstructionEvaluator()
	rospy.loginfo("wave_reconstruction_eval started")
	rospy.spin()


if __name__ == "__main__":
	main()
