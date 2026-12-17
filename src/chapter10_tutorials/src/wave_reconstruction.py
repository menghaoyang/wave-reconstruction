#!/usr/bin/env python3
"""
订阅 /livox/lidar (PointCloud2)，转成 PCL/NumPy，完成以下处理并发布：
1) 点云绕 Y 轴顺时针旋转 20 度后发布。
2) 每秒 10 帧中选点数最多的帧。
3) 对该帧做 2D FFT 低通滤波重构波面并估计方向谱。
4) 计算浪向、波高、周期并发布，方便 PlotJuggler 订阅。

话题：
- 输入: /livox/lidar (PointCloud2)
- 输出: /livox/lidar_rotated (PointCloud2)，/wave/params (Float32MultiArray: [dir_deg, height_m, period_s])
- 输出: /wave/direction_spectrum (Float32MultiArray, layout 含 freq 维度)

可选参数（私有参数）：
~rotation_deg (float, default: 40.16)  静态纵倾角（绕 Y 轴，度；两路 IMU 实测 Livox pitch 中位数约 40.16°）
~grid_resolution (int, default: 128)    FFT 网格分辨率
~cutoff (float, default: 0.12)         归一化低通截止 (0-0.5)
~save_pcd (bool, default: False)       是否保存 B 队列输入点云的 PCD
~pcd_path (str, default: /tmp/livox_rotated.pcd)
~save_period (float, default: 1.0)     PCD 最小保存间隔（秒）
"""

from typing import Optional, Tuple, Union
from collections import deque
from dataclasses import dataclass
import copy
import threading
import time
import math

import numpy as np
import rospy
import message_filters
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32, Float32MultiArray, MultiArrayDimension, String
from visualization_msgs.msg import MarkerArray
from wave_reconstruction_method_fft import (
	analyze_wave,
	compute_reconstruction_error,
	_gradient_structure_tensor,
	_gradient_structure_tensor_raw,
)
from wave_lse_buffer import LseFrameBuffer, lse_should_run
from wave_grid_boxes import build_box_diag_payload, build_box_summary


def pointcloud2_to_xyz(msg):
	"""PointCloud2 → (N,3) float32（已剔除非有限值）；不支持时返回 None。

	R6.14：改用 numpy 结构化 dtype 直接映射 ``msg.data``，替代
	``pc2.read_points`` 的逐点 Python 解包。后者是本节点唯一的热点：
	Livox 单帧约 1.9 万点、10 Hz 下 19 万点/秒，而 ``read_points`` 的吞吐
	上限约 15 万点/秒，恰好吃掉一个核（实测进程 CPU 110%，而各口径计算
	合计不足 10%）。

	字段布局不受支持（非 float32 / 大端 / 行间有填充）时返回 None，
	由调用方回退到旧路径，保证兼容性。
	"""
	try:
		fields = {f.name: f for f in msg.fields}
		fx, fy, fz = fields["x"], fields["y"], fields["z"]
	except (AttributeError, KeyError):
		return None
	n = int(msg.width) * int(msg.height)
	step = int(msg.point_step)
	if n <= 0 or step <= 0 or not msg.data:
		return np.zeros((0, 3), dtype=np.float32)
	# 7 = PointField.FLOAT32；非 float32 或大端一律回退
	if any(int(f.datatype) != 7 for f in (fx, fy, fz)) or bool(msg.is_bigendian):
		return None
	# organized 点云行间有填充时直接按结构体映射会错位
	if int(msg.row_step) != step * int(msg.width) and int(msg.height) > 1:
		return None
	try:
		dtype = np.dtype({
			"names": ["x", "y", "z"],
			"formats": ["<f4", "<f4", "<f4"],
			"offsets": [int(fx.offset), int(fy.offset), int(fz.offset)],
			"itemsize": step,
		})
		rec = np.frombuffer(msg.data, dtype=dtype, count=n)
	except (TypeError, ValueError):
		return None
	pts = np.empty((n, 3), dtype=np.float32)
	pts[:, 0] = rec["x"]
	pts[:, 1] = rec["y"]
	pts[:, 2] = rec["z"]
	finite = np.isfinite(pts).all(axis=1)
	if not finite.all():
		pts = pts[finite]
	return pts


def xyz_to_pointcloud2(header, points):
	"""(N,3) → PointCloud2（numpy 直接打包，比 create_cloud_xyz32 快 ~50×）。

	R6.14：``sensor_msgs.point_cloud2.create_cloud_xyz32`` 对每个点做一次
	Python ``struct.pack``，2 万点约 10~15 ms。本节点每帧要发布 4~7 路点云，
	10 Hz 下即 120~140 万点/秒的 Python 序列化，实测占用 ~78% 单核 —— 是
	整个节点真正的大头（各口径计算合计不足 10%）。

	输出布局与 ``create_cloud_xyz32`` 一致：单行（height=1）、无填充
	（point_step=12）、is_dense=True。
	"""
	arr = np.ascontiguousarray(points, dtype=np.float32).reshape(-1, 3)
	msg = PointCloud2()
	msg.header = header
	msg.height = 1
	msg.width = int(arr.shape[0])
	msg.fields = [
		PointField("x", 0, PointField.FLOAT32, 1),
		PointField("y", 4, PointField.FLOAT32, 1),
		PointField("z", 8, PointField.FLOAT32, 1),
	]
	msg.is_bigendian = False
	msg.point_step = 12
	msg.row_step = 12 * msg.width
	# 与被替换的 create_cloud_xyz32 保持一致（它设的是 False）。语义上本节点的
	# 点云已剔除非有限值，可设 True 提速下游，但不想在此改动下游行为。
	msg.is_dense = False
	msg.data = arr.tobytes()
	return msg
from wave_reconstruction_method_lse_spec import predict_lse_surface
from wave_noise_shadow import (
	NoiseShadowConfig,
	UNKNOWN,
	classify_noise_candidates,
	select_shadow_points,
)
from wave_reconstruction_preprocess import (
	PrefilterDecisionState,
	PrefilterDirtyConfig,
	TemporalConsistencyFilter,
	build_rotation_compensation_matrix,
	apply_prefilter_mad,
	apply_ror,
	apply_sor,
	apply_min_cluster_filter,
	preprocess_points,
	propagate_noise_labels,
)
from wave_pose_tf import (
	ImuAttitudeEstimator,
	PoseTfBridge,
	_quat_conj,
	_quat_mul,
	fixed_tilt_matrix,
	min_rotation_between,
	quaternion_to_matrix3,
	quaternion_to_rpy_deg,
)
from wave_reconstruction_publish import MessagePublisher
from wave_reconstruction_method_sig import update_and_publish_significant_wave_height
from wave_reconstruction_method_sig_local import update_and_publish_local_significant_wave_height
from wave_reconstruction_visual import Visualizer
from wave_reconstruction_method_zc import update_and_publish_zero_crossing
from wave_reconstruction_method_probe_grid import update_probe_grid
from wave_reconstruction_udp_sender import WaveUdpSender
from wave_reconstruction_record import ReconstructionDataRecorder
from wave_reconstruction_imu_heave import ImuHeaveEstimator, lever_arm_heave_m, resolve_lever_arm
from sensor_msgs.msg import Imu

try:
	import pcl  # type: ignore
except ImportError:
	pcl = None


def _parse_float_list_param(raw_value):
	if isinstance(raw_value, (list, tuple)):
		vals = []
		for item in raw_value:
			try:
				vals.append(float(item))
			except Exception:
				continue
		return vals
	if isinstance(raw_value, str):
		text = raw_value.strip()
		if not text:
			return []
		text = text.strip("[]")
		vals = []
		for part in text.split(","):
			part = part.strip()
			if not part:
				continue
			try:
				vals.append(float(part))
			except Exception:
				continue
		return vals
	return []


def _normal_cdf(x: float) -> float:
	return 0.5 * (1.0 + math.erf(float(x) / math.sqrt(2.0)))


def _uniform_interval_mass(left: float, right: float, domain_min: float, domain_max: float) -> float:
	clip_left = max(float(left), float(domain_min))
	clip_right = min(float(right), float(domain_max))
	if clip_right <= clip_left:
		return 0.0
	extent = max(1e-9, float(domain_max) - float(domain_min))
	return float((clip_right - clip_left) / extent)


def _truncated_gaussian_interval_mass(
	left: float,
	right: float,
	center: float,
	std: float,
	domain_min: float,
	domain_max: float,
) -> float:
	clip_left = max(float(left), float(domain_min))
	clip_right = min(float(right), float(domain_max))
	if clip_right <= clip_left:
		return 0.0
	sigma = max(1e-6, abs(float(std)))
	denom = _normal_cdf((float(domain_max) - float(center)) / sigma) - _normal_cdf((float(domain_min) - float(center)) / sigma)
	if abs(denom) <= 1e-9:
		return 0.0
	return float(
		(_normal_cdf((clip_right - float(center)) / sigma) - _normal_cdf((clip_left - float(center)) / sigma))
		/ denom
	)


def _normal_pdf(x, center: float, sigma: float):
	sigma = max(1e-6, abs(float(sigma)))
	vals = (np.asarray(x, dtype=float) - float(center)) / sigma
	return np.exp(-0.5 * vals * vals) / (sigma * math.sqrt(2.0 * math.pi))


def _truncated_gaussian_pdf(values, center: float, std: float, domain_min: float, domain_max: float):
	vals = np.asarray(values, dtype=float)
	sigma = max(1e-6, abs(float(std)))
	denom = _normal_cdf((float(domain_max) - float(center)) / sigma) - _normal_cdf((float(domain_min) - float(center)) / sigma)
	if abs(denom) <= 1e-9:
		return np.zeros_like(vals, dtype=float)
	pdf = _normal_pdf(vals, center, sigma) / denom
	pdf[(vals < float(domain_min)) | (vals > float(domain_max))] = 0.0
	return pdf


def _uniform_pdf(values, domain_min: float, domain_max: float):
	vals = np.asarray(values, dtype=float)
	extent = max(1e-9, float(domain_max) - float(domain_min))
	pdf = np.zeros_like(vals, dtype=float)
	mask = (vals >= float(domain_min)) & (vals <= float(domain_max))
	pdf[mask] = 1.0 / extent
	return pdf


def _mixture_sampling_pdf(values, mode: str, random_sampling: bool, center: float, std: float, mixture_ratio: float, domain_min: float, domain_max: float):
	uniform_pdf = _uniform_pdf(values, domain_min, domain_max)
	if (not random_sampling) or mode in ("uniform", "grid"):
		return uniform_pdf
	gaussian_pdf = _truncated_gaussian_pdf(values, center, std, domain_min, domain_max)
	if mode == "gaussian":
		return gaussian_pdf
	if mode == "mixture":
		ratio = min(1.0, max(0.0, float(mixture_ratio)))
		return ratio * gaussian_pdf + (1.0 - ratio) * uniform_pdf
	return uniform_pdf


def _static_range_visibility(x_grid, y_grid, obs_enable: bool, obs_reflectivity_enable: bool, range_decay_ref_m: float):
	if (not obs_enable) or (not obs_reflectivity_enable) or (not np.isfinite(range_decay_ref_m)) or float(range_decay_ref_m) <= 1e-6:
		return np.ones((np.asarray(y_grid, dtype=float).size, np.asarray(x_grid, dtype=float).size), dtype=float)
	xv, yv = np.meshgrid(np.asarray(x_grid, dtype=float), np.asarray(y_grid, dtype=float), indexing="xy")
	ranges = np.sqrt(xv * xv + yv * yv)
	range_gain = 1.0 / (1.0 + ranges / max(1.0, float(range_decay_ref_m)))
	return np.clip(1.35 * range_gain, 0.25, 1.0)


def _time_averaged_observation_density(
	x_obs_grid,
	y_grid,
	source_x_domain: Tuple[float, float],
	sampling_mode: str,
	random_sampling: bool,
	center_x: float,
	std_x: float,
	center_y: float,
	std_y: float,
	mixture_ratio: float,
	obs_enable: bool,
	obs_reflectivity_enable: bool,
	range_decay_ref_m: float,
	obs_ship_speed_mps: float,
	template_time_sec: float,
) -> np.ndarray:
	x_obs = np.asarray(x_obs_grid, dtype=float)
	y_vals = np.asarray(y_grid, dtype=float)
	time_horizon = max(1.0, float(template_time_sec))
	ship_speed = float(obs_ship_speed_mps)
	if abs(ship_speed) <= 1e-9:
		time_samples = np.asarray([0.0], dtype=float)
	else:
		shift_span = abs(ship_speed) * time_horizon
		n_time = max(9, min(121, int(np.ceil(shift_span / max(1.0, 0.02 * max(source_x_domain[1] - source_x_domain[0], 1.0))))))
		time_samples = np.linspace(0.0, time_horizon, n_time, dtype=float)
	y_pdf = _mixture_sampling_pdf(y_vals, sampling_mode, random_sampling, center_y, std_y, mixture_ratio, float(np.min(y_vals)), float(np.max(y_vals)))
	visibility = _static_range_visibility(x_obs, y_vals, obs_enable, obs_reflectivity_enable, range_decay_ref_m)
	density_accum = np.zeros_like(visibility, dtype=float)
	for t_now in time_samples:
		x_source = x_obs[None, :] + ship_speed * float(t_now)
		x_pdf = _mixture_sampling_pdf(x_source, sampling_mode, random_sampling, center_x, std_x, mixture_ratio, float(source_x_domain[0]), float(source_x_domain[1]))
		occupancy = ((x_source >= float(source_x_domain[0])) & (x_source <= float(source_x_domain[1]))).astype(float)
		density_accum += visibility * x_pdf * occupancy
	return density_accum * y_pdf[:, None] / max(float(time_samples.size), 1.0)


def _estimate_sig_local_expected_band_weights_from_sampling_template(
	n_bands: int,
	x_min: float,
	x_max: float,
	template_time_sec: float,
) -> Tuple[list, str]:
	count = max(1, int(n_bands))
	if (not np.isfinite(x_min)) or (not np.isfinite(x_max)) or float(x_max) <= float(x_min):
		return [], "invalid_x_bounds"
	try:
		length_x = float(rospy.get_param("/wave_irregular_publisher/length_x"))
	except Exception:
		return [], "no_sampling_template"
	if (not np.isfinite(length_x)) or length_x <= 1e-6:
		return [], "invalid_sampling_template"
	sampling_mode = str(rospy.get_param("/wave_irregular_publisher/sampling_mode", "uniform")).strip().lower()
	random_sampling = bool(rospy.get_param("/wave_irregular_publisher/random_sampling", False))
	width_y = float(rospy.get_param("/wave_irregular_publisher/width_y", 40.0))
	gaussian_center = _parse_float_list_param(rospy.get_param("/wave_irregular_publisher/gaussian_center", [0.6 * length_x, 0.0]))
	gaussian_std = _parse_float_list_param(rospy.get_param("/wave_irregular_publisher/gaussian_std", [0.15 * length_x, 1.0]))
	mixture_ratio = float(rospy.get_param("/wave_irregular_publisher/mixture_ratio", 0.7))
	obs_enable = bool(rospy.get_param("/wave_irregular_publisher/obs_enable", False))
	obs_reflectivity_enable = bool(rospy.get_param("/wave_irregular_publisher/obs_reflectivity_enable", True))
	range_decay_ref_m = float(rospy.get_param("/wave_irregular_publisher/obs_range_decay_ref_m", 45.0))
	obs_ship_speed_mps = float(rospy.get_param("/wave_irregular_publisher/obs_ship_speed_mps", 0.0))
	edges = np.linspace(float(x_min), float(x_max), count + 1, dtype=float)
	weights = []
	center_x = float(gaussian_center[0]) if len(gaussian_center) >= 1 else 0.6 * length_x
	std_x = float(gaussian_std[0]) if len(gaussian_std) >= 1 else 0.15 * length_x
	center_y = float(gaussian_center[1]) if len(gaussian_center) >= 2 else 0.0
	std_y = float(gaussian_std[1]) if len(gaussian_std) >= 2 else 0.2 * width_y
	x_grid = np.linspace(float(x_min), float(x_max), max(257, int(np.ceil(max(1.0, float(x_max) - float(x_min)) / 0.75)) + 1), dtype=float)
	y_grid = np.linspace(-0.5 * float(width_y), 0.5 * float(width_y), 129, dtype=float)
	static_density = _time_averaged_observation_density(
		x_grid,
		y_grid,
		(0.0, float(length_x)),
		sampling_mode,
		random_sampling,
		center_x,
		std_x,
		center_y,
		std_y,
		mixture_ratio,
		obs_enable,
		obs_reflectivity_enable,
		range_decay_ref_m,
		obs_ship_speed_mps,
		template_time_sec,
	)
	for idx in range(count):
		left = float(edges[idx])
		right = float(edges[idx + 1])
		band_mask = (x_grid >= left) & ((x_grid <= right) if idx == count - 1 else (x_grid < right))
		mass = float(np.sum(static_density[:, band_mask])) if np.any(band_mask) else 0.0
		weights.append(max(0.0, float(mass)))
	weight_sum = float(np.sum(np.asarray(weights, dtype=float))) if weights else 0.0
	if weight_sum <= 1e-9:
		return [], "empty_sampling_template"
	weights = (np.asarray(weights, dtype=float) / weight_sum).tolist()
	return weights, "sampling_template_range_decay_ship_duty"


@dataclass
class WaveFrame:
	stamp: rospy.Time
	header: object
	points_fft: np.ndarray
	points_sigzc: np.ndarray
	rot: np.ndarray
	meta: dict


@dataclass
class WaveSnapshot:
	stamp: rospy.Time
	fft_stamp: rospy.Time
	sig_stamp: rospy.Time
	zc_stamp: rospy.Time
	model_stamp: rospy.Time
	rot_stamp: rospy.Time
	image_stamp: rospy.Time
	dir_deg: float
	hs_sig: float
	hs_h13: float
	hm0_spec: float
	tp_spec: float
	tide_m: float
	roll_deg: float
	pitch_deg: float
	yaw_deg: float
	image_name: str
	valid_probes: int = 0       # ZC 有效探针数，< 2 时 ZC 波高不可信
	a_sig_m: float = float("nan")  # SIG 有义幅值(m)
	n_probe: int = 0            # SIG 探针数
	n_waves: int = 0            # ZC 有效波数
	fft_height_m: float = float("nan")   # FFT 波高(m)
	fft_period_s: float = float("nan")   # FFT 谱峰周期(s)
	fill_ratio: float = float("nan")     # 栅格填充率
	heave_m: float = 0.0        # 船艏垂荡补偿量(m)
	tp_sig_s: float = float("nan")       # SIG Hs 时序 rFFT 推断周期(s)


class LivoxWaveProcessor:
	"""处理 Livox 点云，旋转、择优、FFT 方向谱、发布指标。"""

	def __init__(self) -> None:
		self.rotation_deg = float(rospy.get_param("~rotation_deg", 40.16))  # 静态纵倾角(度)，实测 Livox pitch 中位数约 40.16°
		# IMU 安装位置与 IMU→LiDAR 杠杆臂（IMU 已由船尾改到船艏：默认杠杆臂为 0）
		self.imu_mount_position = str(rospy.get_param("~imu_mount_position", "bow")).strip().lower()
		self.bow_distance_m = float(rospy.get_param("~bow_distance_m", float("nan")))
		if not np.isfinite(self.bow_distance_m):
			# 船尾安装时船艏 LiDAR 距艉部驾驶室约半船长（船长 210 m）
			self.bow_distance_m = 105.0 if self.imu_mount_position in ("stern", "aft", "back", "tail") else 0.0
		self.imu_heave_lever_arm = resolve_lever_arm(
			self.imu_mount_position,
			float(rospy.get_param("~imu_lever_arm_x_m", float("nan"))),
			float(rospy.get_param("~imu_lever_arm_y_m", float("nan"))),
			float(rospy.get_param("~imu_lever_arm_z_m", float("nan"))),
			self.bow_distance_m,
		)
		# 固定倾角/动态位姿/杠杆臂的 ROS TF 发布（tf2_ros + tf.transformations）
		self.pose_tf_enable = bool(rospy.get_param("~pose_tf_enable", True))
		self.pose_tf_lidar_frame = str(rospy.get_param("~pose_tf_lidar_frame", "livox_frame"))
		self.pose_tf_tilt_frame = str(rospy.get_param("~pose_tf_tilt_frame", "livox_tilted"))
		self.pose_tf_level_frame = str(rospy.get_param("~pose_tf_level_frame", "wave_level"))
		self.pose_tf_lever_frame = str(rospy.get_param("~pose_tf_lever_frame", "livox_imu_lever"))
		self.imu_heave_lever_from_tf = bool(rospy.get_param("~imu_heave_lever_from_tf", True))
		self.pose_tf: Optional[PoseTfBridge] = None
		if self.pose_tf_enable:
			try:
				self.pose_tf = PoseTfBridge(
					self.pose_tf_lidar_frame,
					self.pose_tf_tilt_frame,
					self.pose_tf_level_frame,
					self.rotation_deg,
					enable=True,
					lever_frame=self.pose_tf_lever_frame,
					lever_arm_m=self.imu_heave_lever_arm,
				)
				rospy.loginfo(
					"位姿补偿使用 ROS TF：%s -> %s (静态倾角 %.2f°) -> %s (动态姿态)；"
					"杠杆臂 %s -> %s = [%.3f, %.3f, %.3f] m",
					self.pose_tf_lidar_frame,
					self.pose_tf_tilt_frame,
					self.rotation_deg,
					self.pose_tf_level_frame,
					self.pose_tf_tilt_frame,
					self.pose_tf_lever_frame,
					self.imu_heave_lever_arm[0],
					self.imu_heave_lever_arm[1],
					self.imu_heave_lever_arm[2],
				)
			except Exception as exc:
				self.pose_tf = None
				rospy.logwarn("ROS TF 位姿补偿初始化失败，退回内置矩阵实现: %s", exc)
		self.rot_compensate_enable = bool(rospy.get_param("~rot_compensate_enable", True))  # 是否启用姿态反补偿
		self.rot_topic = str(rospy.get_param("~rot_topic", "/wave/rot_angles"))  # 姿态角度话题
		self.rot_msg_type = str(rospy.get_param("~rot_msg_type", "auto")).strip().lower()  # auto/imu/float32multiarray
		# 补偿矩阵口径：
		#   tilt   - 历史口径：仅用 roll/pitch 欧拉角（要求 IMU 靠近水平安装）
		#   sensor - 完整姿态：M = R_static · R_sensor(IMU)，与静态倾角无关地精确摆平
		#            （IMU 与雷达同体、倾角较大时必须用这个）
		self.rot_compensate_frame = str(rospy.get_param("~rot_compensate_frame", "tilt")).strip().lower()
		# 姿态来源：auto(有 orientation 就用，否则互补滤波) / orientation / filter
		self.imu_attitude_source = str(rospy.get_param("~imu_attitude_source", "auto")).strip().lower()
		self.imu_attitude_kp = float(rospy.get_param("~imu_attitude_kp", 0.2))
		self.imu_attitude_ki = float(rospy.get_param("~imu_attitude_ki", 0.0))
		self.imu_attitude_accel_tolerance = float(rospy.get_param("~imu_attitude_accel_tolerance", 2.5))
		self._imu_att_est: Optional[ImuAttitudeEstimator] = None
		self.image_name_topic = str(rospy.get_param("~image_name_topic", "/wave/image_name"))  # 图片名话题
		self.image_sync_enable = bool(rospy.get_param("~image_sync_enable", True))  # 兼容保留：A 段不再使用该开关参与同步
		if self.image_sync_enable:
			rospy.logwarn("image_sync_enable 已不再影响 A 段同步触发；image_name 始终按异步订阅处理")
		self.rot_angles_deg = np.zeros(3, dtype=np.float32)
		self.rot_comp_matrix = np.eye(3, dtype=np.float32)
		self.rot_angles_ok = False
		self.last_image_name = "N/A"  # 未收到图片名时记为 N/A（区别于收到空字符串）
		self.last_image_name_time = rospy.Time(0)
		self.last_rot_time = rospy.Time(0)
		self.last_fft_param_time = rospy.Time(0)
		self.last_model_param_time = rospy.Time(0)
		self.last_sig_param_time = rospy.Time(0)
		self.last_zc_param_time = rospy.Time(0)
		self._last_stage_b_n: int = 0  # stage_b 最近一帧的有效点数（用于 Hs 可疑性判断）
		self._last_valid_tide_m: float = float("nan")  # 最近一次有效潮位估计（m），用于序列为空时的历史回退
		self.rot_sync_enable = bool(rospy.get_param("~rot_sync_enable", True))  # 是否启用点云与姿态同步
		self.rot_sync_slop = float(rospy.get_param("~rot_sync_slop", 0.08))  # 同步时间容差(秒)
		self.rot_sync_queue_size = int(rospy.get_param("~rot_sync_queue_size", 10))  # 同步队列长度
		self.rot_sync_allow_headerless = bool(rospy.get_param("~rot_sync_allow_headerless", True))  # 允许无 header 消息同步
		# IMU 零位标定：启动阶段采样若干帧作为参考姿态，后续使用相对姿态补偿
		self.imu_zero_enable = bool(rospy.get_param("~imu_zero_enable", True))
		self.imu_zero_init_samples = int(rospy.get_param("~imu_zero_init_samples", 30))
		self.imu_zero_init_samples = max(1, self.imu_zero_init_samples)
		self.imu_zero_ready = False
		self.imu_zero_count = 0
		self.imu_zero_accum = np.zeros(3, dtype=np.float64)
		self.imu_zero_deg = np.zeros(3, dtype=np.float32)
		# 零位四元数累加（sensor 口径需要四元数域的相对姿态，不能只靠欧拉角差值）：
		# IMU 装在倾斜 60° 的 LiDAR 上，加速度计直接测到 −55.5° 倾角，
		# 若直接用 q_cur（未减零位）构造补偿矩阵会把静态倾角重复补偿一次。
		self.imu_zero_quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
		self.imu_zero_quat_accum = np.zeros(4, dtype=np.float64)
		# 零位固化：先丢弃 imu_zero_warmup_samples 帧让 Mahony 收敛，
		# 再取 imu_zero_init_samples 帧的中位数（对摇摆不敏感）。
		self.imu_zero_warmup_samples = int(
			rospy.get_param("~imu_zero_warmup_samples", 1200))
		self._zero_ring = None
		# 零位时的“上”方向（传感器系单位向量）：用来把 Mahony 的不可观测 yaw 漂移
		# 从相对旋转里投影掉（见 _on_rot_imu 的 R_tilt 推导）。
		self.imu_zero_up = None
		self.imu_zero_up_accum = np.zeros(3, dtype=np.float64)
		self.imu_zero_up_count = 0
		self._level_delta = None
		self.imu_zero_from_imu_only = bool(rospy.get_param("~imu_zero_from_imu_only", True))
		# 垂荡补偿：对 A 段姿态补偿后的点云叠加 z 平移修正（默认关闭）
		# 关闭时：不建积分器、不查杠杆臂 TF，heave_m 恒为 0，点云 z 不做任何平移
		# 几何模式(imu_heave_enable=False)：只用杠杆臂项（IMU 与 LiDAR 同在船艏时约为 0）
		# IMU 模式(imu_heave_enable=True)：IMU 加速度频域两次积分得到所在点垂荡，再叠加杠杆臂
		self.bow_heave_enable = bool(rospy.get_param("~bow_heave_enable", False))
		self.last_heave_m: float = 0.0
		self.imu_heave_enable = bool(rospy.get_param("~imu_heave_enable", False))
		self.imu_heave_window_sec = float(rospy.get_param("~imu_heave_window_sec", 12.0))
		self.imu_heave_highpass_hz = float(rospy.get_param("~imu_heave_highpass_hz", 0.05))
		self.imu_heave_estimator: Optional[ImuHeaveEstimator] = None
		if self.imu_heave_enable and self.bow_heave_enable:
			self.imu_heave_estimator = ImuHeaveEstimator(
				window_sec=self.imu_heave_window_sec,
				highpass_hz=self.imu_heave_highpass_hz,
				lever_arm_m=self.imu_heave_lever_arm,
			)
		if not self.bow_heave_enable:
			rospy.loginfo("垂荡补偿已关闭（bow_heave_enable=false）：点云 z 不做垂荡平移")
		elif self.imu_heave_enable:
			rospy.loginfo("垂荡补偿：IMU 加速度积分 + tf2 杠杆臂")
		self.last_heave_imu_m: float = 0.0
		if (self.bow_heave_enable and not self.imu_heave_enable
				and not np.any(self.imu_heave_lever_arm)):
			rospy.logwarn(
				"IMU 与 LiDAR 同在船艏（杠杆臂为 0）且 imu_heave_enable=false：垂荡补偿量恒为 0；"
				"若需要垂荡补偿请置 ~imu_heave_enable:=true（IMU 加速度频域两次积分）"
			)
		self.log_throttle_sec = float(rospy.get_param("~log_throttle_sec", 10.0))  # 热点日志节流周期
		self.csv_sync_enable = bool(rospy.get_param("~csv_sync_enable", True))
		self.csv_sync_slop = float(rospy.get_param("~csv_sync_slop", 0.5))
		# FFT 字段单独的容忍窗（dir_deg/fft_height_m/fft_period_s 变化缓慢，可允许更长的“保持上次”窗口）
		self.csv_sync_slop_fft = float(rospy.get_param("~csv_sync_slop_fft", 5.0))
		self.csv_sync_require_image = bool(rospy.get_param("~csv_sync_require_image", True))
		self.csv_sync_require_model = bool(rospy.get_param("~csv_sync_require_model", False))
		self.rot_msg_cls = self._resolve_rot_msg_cls()
		self.grid_res = int(rospy.get_param("~grid_resolution", 128))  # FFT 网格分辨率
		self.cutoff = float(rospy.get_param("~cutoff", 0.2))  # 低通截止(相对 Nyquist)
		# X 轴过滤窗口（避免7m栏杆，最大量程150m）
		self.x_min = float(rospy.get_param("~x_min", 10.0))
		self.x_max = float(rospy.get_param("~x_max", 150.0))
		self.noise_truth_tracking_enable = bool(rospy.get_param("~noise_truth_tracking_enable", False))
		self.noise_truth_count = max(0, int(rospy.get_param("~noise_truth_count", 0)))
		# y 方向裁剪（默认 NaN = 不裁剪，行为与历史版本一致）。给定有限值时与
		# x 一并构成**矩形拟合域**：拟合域尺寸扫描需要方域（如 12×12 m），
		# 而生成端只保证 y 以 0 为中心，故用小域时须显式裁剪 y。
		self.y_min = float(rospy.get_param("~y_min", float("nan")))
		self.y_max = float(rospy.get_param("~y_max", float("nan")))
		# 预过滤（去除极端 z 外点）
		self.prefilter_enable = bool(rospy.get_param("~prefilter_enable", False))  # 是否启用 z 预过滤
		self.prefilter_low = float(rospy.get_param("~prefilter_z_low_pct", 0.0))  # z 分位下限
		self.prefilter_high = float(rospy.get_param("~prefilter_z_high_pct", 100.0))  # z 分位上限
		self.prefilter_mad_enable = bool(rospy.get_param("~prefilter_mad_enable", False))  # 是否启用 MAD 去外点
		self.prefilter_mad_k = float(rospy.get_param("~prefilter_mad_k", 3.0))  # MAD 阈值倍数
		self.prefilter_fallback_enable = bool(rospy.get_param("~prefilter_fallback_enable", True))  # 过滤过严时是否放宽
		# 潮位锚定绝对上界：z > tide + margin 的点视为空中噪点，在分位裁剪之前剔除
		self.prefilter_tide_anchor_enable = bool(rospy.get_param("~prefilter_tide_anchor_enable", False))
		self.prefilter_tide_anchor_margin_m = float(rospy.get_param("~prefilter_tide_anchor_margin_m", 4.0))
		# MAD 前绝对残差硬截断：>0 时先剔除 |residual|>此值的点再重估 MAD，防止大浪阈值被拉宽
		self.prefilter_mad_abs_clip_m = float(rospy.get_param("~prefilter_mad_abs_clip_m", 0.0))
		self.prefilter_dirty_enable = bool(rospy.get_param("~prefilter_dirty_enable", True))
		self.prefilter_dirty_tail_mad_k = float(rospy.get_param("~prefilter_dirty_tail_mad_k", 3.5))
		self.prefilter_dirty_grid_size_m = float(rospy.get_param("~prefilter_dirty_grid_size_m", 0.75))
		self.prefilter_dirty_tail_ratio_score_min = float(rospy.get_param("~prefilter_dirty_tail_ratio_score_min", 0.003))
		self.prefilter_dirty_tail_ratio_score_max = float(rospy.get_param("~prefilter_dirty_tail_ratio_score_max", 0.015))
		self.prefilter_dirty_connected_ratio_score_min = float(rospy.get_param("~prefilter_dirty_connected_ratio_score_min", 0.25))
		self.prefilter_dirty_connected_ratio_score_max = float(rospy.get_param("~prefilter_dirty_connected_ratio_score_max", 0.55))
		self.prefilter_dirty_persistence_score_min = float(rospy.get_param("~prefilter_dirty_persistence_score_min", 0.20))
		self.prefilter_dirty_persistence_score_max = float(rospy.get_param("~prefilter_dirty_persistence_score_max", 0.60))
		self.prefilter_dirty_filter_score_threshold = float(rospy.get_param("~prefilter_dirty_filter_score_threshold", 0.35))
		self.prefilter_dirty_mad_score_threshold = float(rospy.get_param("~prefilter_dirty_mad_score_threshold", 0.65))
		self.prefilter_dirty_history_size = int(rospy.get_param("~prefilter_dirty_history_size", 2))
		self.prefilter_dirty_config = PrefilterDirtyConfig(
			enable=self.prefilter_dirty_enable,
			tail_mad_k=self.prefilter_dirty_tail_mad_k,
			grid_size_m=self.prefilter_dirty_grid_size_m,
			tail_ratio_score_min=self.prefilter_dirty_tail_ratio_score_min,
			tail_ratio_score_max=self.prefilter_dirty_tail_ratio_score_max,
			connected_ratio_score_min=self.prefilter_dirty_connected_ratio_score_min,
			connected_ratio_score_max=self.prefilter_dirty_connected_ratio_score_max,
			persistence_score_min=self.prefilter_dirty_persistence_score_min,
			persistence_score_max=self.prefilter_dirty_persistence_score_max,
			filter_score_threshold=self.prefilter_dirty_filter_score_threshold,
			mad_score_threshold=self.prefilter_dirty_mad_score_threshold,
			history_size=self.prefilter_dirty_history_size,
		)
		self.prefilter_dirty_state = PrefilterDecisionState(self.prefilter_dirty_history_size)
		# 方法三：半径离群点剔除（ROR），在 MAD 之后执行
		self.ror_enable = bool(rospy.get_param("~ror_enable", True))
		self.ror_radius_m = float(rospy.get_param("~ror_radius_m", 1.5))       # 邻域搜索半径（m）
		self.ror_min_neighbors = int(rospy.get_param("~ror_min_neighbors", 3))  # 最少邻居数（含自身）
		# 方法三/四 共用：潮位附近保护带宽度（m）；|z - tide| <= 该值的点不参与过滤，避免误删真实波浪
		self.ror_temporal_tide_protect_m = float(rospy.get_param("~ror_temporal_tide_protect_m", 0.5))
		# 方法四：帧间时序一致性过滤，在 ROR 之后执行
		self.temporal_enable = bool(rospy.get_param("~temporal_enable", True))
		self.temporal_window_frames = int(rospy.get_param("~temporal_window_frames", 3))   # 滑动窗口帧数
		self.temporal_min_frame_count = int(rospy.get_param("~temporal_min_frame_count", 2))  # 最少出现帧数
		self.temporal_voxel_size_m = float(rospy.get_param("~temporal_voxel_size_m", 0.4))  # 体素粒度（m）
		self._temporal_filter = TemporalConsistencyFilter(
			window_frames=self.temporal_window_frames,
			min_frame_count=self.temporal_min_frame_count,
			voxel_size_m=self.temporal_voxel_size_m,
		)
		# 方法五：统计离群点剔除（SOR）——真实波浪点成簇，k-NN 距离小；孤立噪点 k-NN 距离大
		# 自适应 LiDAR 远近密度差异，与 ROR 互补（ROR 固定半径，SOR 自适应统计）
		self.sor_enable = bool(rospy.get_param("~sor_enable", True))
		self.sor_k_neighbors = int(rospy.get_param("~sor_k_neighbors", 10))     # k 近邻数
		self.sor_std_ratio   = float(rospy.get_param("~sor_std_ratio",   1.5))  # 超过 mean+ratio*std 视为噪点
		# 方法六：最小聚类尺寸过滤（MCF）——真实波浪形成大连通簇；噪点是孤立单点或极小簇
		self.mcf_enable = bool(rospy.get_param("~mcf_enable", True))
		self.mcf_cluster_radius_m   = float(rospy.get_param("~mcf_cluster_radius_m",   1.5))  # 连通半径（m）
		self.mcf_min_cluster_size   = int(rospy.get_param("~mcf_min_cluster_size",     5))    # 最小保留簇尺寸
		self._temporal_filter = TemporalConsistencyFilter(
			window_frames=self.temporal_window_frames,
			min_frame_count=self.temporal_min_frame_count,
			voxel_size_m=self.temporal_voxel_size_m,
		)
		# A段后处理（进入B段前）：B 段分路输入
		# - FFT 路径仅做去均值
		# - SIG/ZC 路径保持预过滤后的原始高度，不做去均值/去趋势
		self.stage_b_demean_enable = bool(rospy.get_param("~stage_b_demean_enable", True))
		self.stage_b_detrend_enable = bool(rospy.get_param("~stage_b_detrend_enable", False))  # 兼容保留：当前不用于 B 段
		self.publish_stage_b_input = bool(rospy.get_param("~publish_stage_b_input", False))
		self.stage_b_input_topic = str(rospy.get_param("~stage_b_input_topic", "/livox/lidar_stage_b_input"))
		self.publish_stage_b_sigzc = bool(rospy.get_param("~publish_stage_b_sigzc", False))
		# 频域滤波类型：ideal/gaussian
		self.fft_filter = str(rospy.get_param("~fft_filter", "gaussian"))  # 频域滤波类型
		# 重构算法类型：fft/grid/mls/spec_ls/poisson/neural
		self.reconstruction_method = str(rospy.get_param("~reconstruction_method", "fft")).lower()
		raw_fit_only_methods = rospy.get_param(
			"~fit_only_methods",
			["grid", "fft", "mls", "neural", "poisson", "spec_ls"],
		)
		if isinstance(raw_fit_only_methods, (list, tuple)):
			fit_methods = [str(v).strip().lower() for v in raw_fit_only_methods if str(v).strip()]
		else:
			fit_methods = [v.strip().lower() for v in str(raw_fit_only_methods).split(",") if v.strip()]
		self.fit_only_methods = set(fit_methods)
		fit_default = self.reconstruction_method in self.fit_only_methods
		self.fit_only_mode = bool(rospy.get_param("~fit_only_mode", fit_default))
		self.compute_wave_params = not self.fit_only_mode
		# Grid 平滑参数
		self.grid_gaussian_kernel = int(rospy.get_param("~grid_gaussian_kernel", 7))
		self.grid_gaussian_sigma = float(rospy.get_param("~grid_gaussian_sigma", 1.6))
		# MLS 参数
		self.mls_radius = float(rospy.get_param("~mls_radius", 1.5))
		self.mls_regularization = float(rospy.get_param("~mls_regularization", 1e-6))
		self.mls_batch_size = int(rospy.get_param("~mls_batch_size", 4096))
		self.mls_poly_order = int(rospy.get_param("~mls_poly_order", 2))
		self.mls_min_points = int(rospy.get_param("~mls_min_points", 12))
		# 点云最小二乘谱估计参数
		self.spec_ls_regularization = float(rospy.get_param("~spec_ls_regularization", 1e-6))
		self.spec_ls_max_points = int(rospy.get_param("~spec_ls_max_points", 8000))
		self.spec_ls_k_batch_size = int(rospy.get_param("~spec_ls_k_batch_size", 64))
		self.spec_ls_top_components = int(rospy.get_param("~spec_ls_top_components", 8))
		# Poisson 参数
		self.poisson_depth = int(rospy.get_param("~poisson_depth", 8))
		self.poisson_scale = float(rospy.get_param("~poisson_scale", 1.1))
		self.poisson_density_quantile = float(rospy.get_param("~poisson_density_quantile", 0.05))
		self.poisson_normal_radius = float(rospy.get_param("~poisson_normal_radius", 1.5))
		self.poisson_normal_nn = int(rospy.get_param("~poisson_normal_nn", 20))
		self.poisson_ray_margin = float(rospy.get_param("~poisson_ray_margin", 2.0))
		# Neural 参数
		self.neural_hidden = int(rospy.get_param("~neural_hidden", 64))
		self.neural_layers = int(rospy.get_param("~neural_layers", 2))
		self.neural_epochs = int(rospy.get_param("~neural_epochs", 60))
		self.neural_batch = int(rospy.get_param("~neural_batch", 512))
		self.neural_lr = float(rospy.get_param("~neural_lr", 1e-3))
		self.neural_l2 = float(rospy.get_param("~neural_l2", 1e-6))
		self.neural_train_points = int(rospy.get_param("~neural_train_points", 12000))
		# Mesh 可视化参数
		self.mesh_alpha = float(rospy.get_param("~mesh_alpha", 0.8))  # 重构面透明度
		self.mesh_colormap = str(rospy.get_param("~mesh_colormap", "turbo"))  # 可选: turbo/jet/viridis
		self.mesh_clamp = bool(rospy.get_param("~mesh_clamp", True))  # 颜色是否钳制到 z 范围
		# 波高稳健性参数
		self.clip_low = float(rospy.get_param("~wave_clip_low", 0.0))  # 波高分位裁剪下限
		self.clip_high = float(rospy.get_param("~wave_clip_high", 100.0))  # 波高分位裁剪上限
		self.wave_height_source = str(rospy.get_param("~wave_height_source", "raw"))  # 波高来源 lp/raw/blend
		self.wave_height_blend = float(rospy.get_param("~wave_height_blend", 0.4))  # blend 权重
		self.detrend = bool(rospy.get_param("~wave_detrend", False))  # 是否去趋势（平面拟合）
		# 已彻底移除A段fixed_linear_detrend相关优化
		self.method_detrend = self.detrend
		self.min_points = int(rospy.get_param("~min_points", 30))  # 最小点数
		self.min_points_soft = int(
			rospy.get_param("~min_points_soft", max(5, self.min_points // 2))
		)  # 软发布的最低点数
		self.height_window = int(rospy.get_param("~wave_height_window", 120))  # 波高平滑窗口
		self.height_filter = str(rospy.get_param("~wave_height_filter", "mean"))  # 平滑方式
		self.height_history: deque[float] = deque(maxlen=max(1, self.height_window))
		self.height_post_window = int(rospy.get_param("~wave_height_post_window", 1))  # 二次平滑窗口
		self.height_post_filter = str(rospy.get_param("~wave_height_post_filter", "mean"))  # 二次平滑方式
		self.height_post_history: deque[float] = deque(maxlen=max(1, self.height_post_window))
		self.model_height_post_history: deque[float] = deque(maxlen=max(1, self.height_post_window))
		# 浪向/周期平滑与峰值置信度
		self.dir_window = int(rospy.get_param("~wave_dir_window", 3))  # 浪向平滑窗口
		self.dir_filter = str(rospy.get_param("~wave_dir_filter", "median"))  # 浪向平滑方式
		self.dir_history: deque[float] = deque(maxlen=max(1, self.dir_window))
		self.period_window = int(rospy.get_param("~wave_period_window", 3))  # 周期平滑窗口
		self.period_filter = str(rospy.get_param("~wave_period_filter", "median"))  # 周期平滑方式
		self.period_history: deque[float] = deque(maxlen=max(1, self.period_window))
		self.peak_min_ratio = float(rospy.get_param("~wave_peak_min_ratio", 3.0))  # 峰值/均值阈值
		# 频域主峰搜索范围（相对 Nyquist 比例），用于降低噪声峰影响
		self.peak_use_lp = bool(rospy.get_param("~peak_use_lp", True))  # 主峰是否用低通谱
		self.peak_min_k_ratio = float(rospy.get_param("~peak_min_k_ratio", 0.02))  # 主峰下限
		self.peak_max_k_ratio = float(rospy.get_param("~peak_max_k_ratio", -1.0))  # 主峰上限
		self.peak_use_weighted = bool(rospy.get_param("~peak_use_weighted", True))  # 质心加权
		self.peak_energy_ratio = float(rospy.get_param("~peak_energy_ratio", 0.5))  # 质心能量阈值
		# 自适应网格（提高填充率，降低插值误差）
		self.adaptive_grid = bool(rospy.get_param("~adaptive_grid_enable", True))  # 自适应分辨率
		self.adaptive_min_fill = float(rospy.get_param("~adaptive_min_fill", 0.25))  # 最小填充率
		self.adaptive_min_mean = float(rospy.get_param("~adaptive_min_mean", 1.0))  # 最小均值点数
		self.adaptive_min_res = int(rospy.get_param("~adaptive_min_res", 8))  # 最小分辨率
		# 自适应边界：缩小到高密度区域，提升填充率与每格点数
		self.adaptive_bbox = bool(rospy.get_param("~adaptive_bbox_enable", True))  # 自适应边界
		raw_bbox_low = rospy.get_param("~adaptive_bbox_low_quantiles", [1.0, 2.0, 5.0, 10.0, 15.0])
		if isinstance(raw_bbox_low, (list, tuple)):
			bbox_list = [float(v) for v in raw_bbox_low]
		else:
			bbox_list = [float(v) for v in str(raw_bbox_low).split(",") if v.strip()]
		self.adaptive_bbox_low_quantiles = [v for v in bbox_list if 0.0 < v < 50.0]
		self.adaptive_bbox_min_coverage = float(rospy.get_param("~adaptive_bbox_min_coverage", 0.7))  # 覆盖率门限
		self.adaptive_bbox_debug = bool(rospy.get_param("~adaptive_bbox_debug", False))  # 输出候选边界调试
		self.min_bbox_area = float(rospy.get_param("~min_bbox_area", 1.0))  # 最小拟合面积
		# 发布门限：填充/平均点数/有效点过低时跳过，避免劣质帧抬高误差
		self.publish_min_fill = float(rospy.get_param("~publish_min_fill", 0.5))  # 发布填充率门限
		self.publish_min_mean = float(rospy.get_param("~publish_min_mean", 3.0))  # 发布均值点数门限
		self.publish_min_used = int(rospy.get_param("~publish_min_used", 30))  # 发布有效点数门限
		self.publish_soft_enable = bool(rospy.get_param("~publish_soft_enable", True))  # 软发布开关
		self.publish_soft_fill = float(rospy.get_param("~publish_soft_fill", 0.25))  # 软发布填充率
		self.publish_soft_mean = float(rospy.get_param("~publish_soft_mean", 1.0))  # 软发布均值点数
		self.publish_soft_used = int(rospy.get_param("~publish_soft_used", 10))  # 软发布有效点数
		# 16×16 分析网格（FFT 重构+插值）开关：稀疏/任意区域配置下关闭，
		# SIG/ZC/探针/梯度（raw）不依赖网格；D 门限退化为原始点数门限
		self.analyze_grid_enable = bool(rospy.get_param("~analyze_grid_enable", False))
		self.grid_warn_min_fill = float(rospy.get_param("~grid_warn_min_fill", 0.3))  # 填充率过低告警
		# 重构误差参数
		self.publish_error = bool(rospy.get_param("~publish_error", False))  # 是否发布重构误差
		self.pub_error = rospy.Publisher(
			"/wave/reconstruction_error", Float32MultiArray, queue_size=1
		) if self.publish_error else None
		# 网格统计，便于监测填充与密度
		self.pub_grid_stats = rospy.Publisher(
			"/wave/grid_stats", Float32MultiArray, queue_size=1
		)
		self.publish_diagnostics = bool(rospy.get_param("~publish_diagnostics", False))  # 发布简版网格状态
		self.publish_debug_stats = bool(rospy.get_param("~publish_debug_stats", False))
		self.pub_diagnostics = rospy.Publisher(
			"/wave/diagnostics", Float32MultiArray, queue_size=1
		) if self.publish_diagnostics else None
		self.pub_debug = rospy.Publisher(
			"/wave/debug_stats", Float32MultiArray, queue_size=1
		) if self.publish_debug_stats else None
		self.skip_x_empty = 0
		self.skip_prefilter_empty = 0
		self.skip_mad_empty = 0
		self.skip_min_points = 0
		self.skip_publish_gate = 0
		self.soft_published = 0
		self.last_fill_ratio = float("nan")
		self.last_mean_count = float("nan")
		self.last_used_points = 0
		self.last_res = 0
		self.last_total_points = 0

		self.save_pcd = bool(rospy.get_param("~save_pcd", False))  # 是否保存 PCD
		self.pcd_path = rospy.get_param("~pcd_path", "/tmp/livox_rotated.pcd")  # PCD 保存路径（默认路径名沿用历史）
		self.save_period = float(rospy.get_param("~save_period", 1.0))  # 保存间隔
		self.last_save_time = rospy.Time(0)
		# 录 bag 用的干净点云话题：去 (0,0,0) 填充、未旋转、未裁剪，全速 10 Hz。
		# 原 `/livox/lidar_record_1hz`（主循环转发）已取消：它受主循环帧率遮挡（实测 4.9 Hz）
		# 且带零值填充。record_cloud_hz 仅保留为兼容占位，实际不再抽稀。
		self.record_cloud_topic = str(rospy.get_param("~record_cloud_topic", "/livox/lidar_clean"))
		self.record_cloud_hz = float(rospy.get_param("~record_cloud_hz", 10.0))
		# 三段流水线：A(回调前处理) -> B(计算) -> C(I/O)
		self.compute_worker_enable = bool(rospy.get_param("~fft_worker_enable", True))
		# B 段保持单线程：zc_series/probe_series 无锁共享，多 worker 并发写入会使
		# 探针时间序列乱序（实测 Hm0 由 4.0 恶化到 34.9、Tp 由 10.2s 恶化到 0.43s）；
		# 向量化后单线程满窗约 98ms/帧，已可承载 10Hz 输入，无需并行。
		self.compute_worker_threads = int(rospy.get_param("~compute_worker_threads", 1))
		self.compute_worker_threads = max(1, min(2, self.compute_worker_threads))
		self.compute_queue_size = int(rospy.get_param("~fft_worker_queue_size", 1))
		self.compute_queue_size = max(1, min(2, self.compute_queue_size))
		self.io_queue_size = int(rospy.get_param("~io_queue_size", 2))
		self.io_queue_size = max(1, min(2, self.io_queue_size))
		self.csv_batch_flush_sec = float(rospy.get_param("~csv_batch_flush_sec", 0.2))
		self.csv_batch_size = int(rospy.get_param("~csv_batch_size", 20))
		self.stage_b_queue: deque[WaveFrame] = deque(maxlen=self.compute_queue_size)
		self.stage_b_lock = threading.Lock()
		self.stage_b_event = threading.Event()
		self.stage_b_stop = threading.Event()
		# R3.12b：帧级残余追踪（入队/出队点数对比，判定队列是否改点）
		self._fid_seq = 0
		self._fid_enq: dict = {}
		self._fid_mismatch = 0
		self._fid_deq = 0
		self.stage_b_workers: list[threading.Thread] = []
		self.stage_c_queue: deque[WaveSnapshot] = deque(maxlen=self.io_queue_size)
		self.stage_c_lock = threading.Lock()
		self.stage_c_stop = threading.Event()
		self.stage_c_thread: Optional[threading.Thread] = None
		self.latest_snapshot: Optional[WaveSnapshot] = None

		# ==========================
		# 发布器：点云/指标/可视化
		# ==========================
		self.pub_rotated = rospy.Publisher(
			"/livox/lidar_rotated", PointCloud2, queue_size=1
		)
		# 全速“干净原始点云”（去 (0,0,0) 填充、未旋转、未裁剪），供录 bag 与离线复算。
		# 在本回调里直接发，不经主循环队列 ⇒ 保 10 Hz，不受主循环帧率遮挡。
		self.pub_clean = rospy.Publisher(
			self.record_cloud_topic, PointCloud2, queue_size=1
		)
		# /livox/lidar_xfiltered：原始坐标下 x/y 过滤后、旋转前。
		# 与 /livox/lidar_rotated 点数完全相同（仅差一个固定旋转），
		# 纯诊断用途，默认关闭以精简链路。
		self.publish_xfiltered = bool(rospy.get_param("~publish_xfiltered", False))
		self.pub_xfiltered = rospy.Publisher(
			"/livox/lidar_xfiltered", PointCloud2, queue_size=1
		) if self.publish_xfiltered else None
		# /livox/lidar_rotated:  x 过滤后再固定旋转的点云（单位 m），用于下游显示/对比
		self.publish_source_best_cloud = bool(rospy.get_param("~publish_source_best_cloud", False))
		self.pub_source_best_cloud = rospy.Publisher(
			"/wave/source_best_cloud", PointCloud2, queue_size=1
		) if self.publish_source_best_cloud else None
		# /wave/source_best_cloud: 与重建同源的最佳帧点云，用于与 /wave/reconstructed_cloud 严格对比
		self.pub_compensated = rospy.Publisher(
			"/livox/lidar_compensated", PointCloud2, queue_size=1
		)
		# /livox/lidar_compensated: 基于 /livox/lidar_rotated 再做姿态反补偿的点云（单位 m），便于验证补偿效果
		self.pub_stage_b_input = rospy.Publisher(
			self.stage_b_input_topic, PointCloud2, queue_size=1
		) if self.publish_stage_b_input else None
		# /livox/lidar_stage_b_input: 发布 B 段 FFT 路径实际输入（points_fft，预过滤/MAD 后可选去均值）
		self.pub_stage_b_sigzc = rospy.Publisher(
			"/livox/lidar_stage_b_sigzc", PointCloud2, queue_size=1
		) if self.publish_stage_b_sigzc else None
		# /livox/lidar_stage_b_sigzc: 发布 B 段 SIG/ZC 路径实际输入（points_sigzc，z预过滤+MAD后、未去均值，保留绝对高程）
		self.pub_params = rospy.Publisher(
			"/wave/params", Float32MultiArray, queue_size=1
		)
		# R5.11：逐盒诊断（空帧率阈值标定用；仅 zc_box_grid_enable 时有数据）
		self.pub_box_diag = rospy.Publisher(
			"/wave/box_diag", Float32MultiArray, queue_size=1
		)
		self.pub_box_summary = rospy.Publisher(
			"/wave/box_summary", Float32MultiArray, queue_size=1
		)
		self.pub_noise_truth_diag = rospy.Publisher(
			"/wave/noise_truth_diag", Float32MultiArray, queue_size=10
		) if self.noise_truth_tracking_enable else None
		# /wave/params: [dir_deg, height_m, period_s]，FFT 估计的方向/波高/周期
		self.publish_model_params = bool(rospy.get_param("~publish_model_params", False))  # 是否发布谱能量参数
		if self.fit_only_mode:
			self.publish_model_params = False
		self.pub_params_model = rospy.Publisher(
			"/wave/params_model", Float32MultiArray, queue_size=1
		) if self.publish_model_params else None
		# /wave/params_model: [dir_deg, Hs_spec_m, period_s]，谱能量估计的参数
		self.pub_spectrum = rospy.Publisher(
			"/wave/direction_spectrum", Float32MultiArray, queue_size=1
		)
		# /wave/direction_spectrum: 展平 2D 方向谱 |F|，layout.dim 为 kx, ky
		self.msg_pub = MessagePublisher(
			self.pub_params,
			self.pub_spectrum,
			self.pub_error,
			self.pub_grid_stats,
			self.pub_debug,
		)
		self.pub_timing = rospy.Publisher(
			"/wave/reconstruction_timing", Float32MultiArray, queue_size=1
		)
		self.publish_reconstructed_marker = bool(rospy.get_param("~publish_reconstructed_marker", False))
		self.pub_surface_mesh = rospy.Publisher(
			"/wave/reconstructed_marker", MarkerArray, queue_size=1
		) if self.publish_reconstructed_marker else None
		# /wave/reconstructed_marker: 重构网格的 MarkerArray，可视化三角面/色彩
		# 调试：将重构网格作为点云发布，便于 RViz 直观叠加对比
		self.publish_reconstructed_cloud = bool(rospy.get_param("~publish_reconstructed_cloud", False))  # 发布重构点云
		self.pub_reconstructed_cloud = rospy.Publisher(
			"/wave/reconstructed_cloud", PointCloud2, queue_size=1
		) if self.publish_reconstructed_cloud else None
		# /wave/reconstructed_cloud: 重构网格转为点云，便于与原始点云叠加
		# 可选：发布拟合的单一正弦波模型参数，便于下游重建 z(x,y,t)
		self.publish_wave_model = bool(rospy.get_param("~publish_wave_model", False))  # 发布正弦模型参数
		self.pub_wave_model = rospy.Publisher(
			"/wave/model_params", Float32MultiArray, queue_size=1
		) if self.publish_wave_model else None
		# /wave/model_params: [amp_m, kx_cpm, ky_cpm, omega_rad, phi]，单一正弦模型参数
		# 可选：将波模型在 RViz 以点云形式可视化
		self.publish_wave_model_cloud = bool(rospy.get_param("~publish_wave_model_cloud", False))  # 发布模型点云
		if self.fit_only_mode:
			self.publish_wave_model = False
			self.publish_wave_model_cloud = False
		if self.publish_wave_model_cloud and (not self.publish_wave_model):
			self.publish_wave_model = True
		if not self.publish_wave_model:
			self.publish_wave_model_cloud = False
		self.wave_model_vis_res = int(rospy.get_param("~wave_model_vis_res", 96))  # 模型可视化分辨率
		self.wave_model_vis_pad = float(rospy.get_param("~wave_model_vis_pad", 0.0))  # 模型可视化外扩
		self.pub_wave_model_cloud = rospy.Publisher(
			"/wave/model_cloud", PointCloud2, queue_size=1
		) if self.publish_wave_model_cloud else None
		# /wave/model_cloud: 单一正弦模型的点云采样，用于可视化对比
		self.visualizer = Visualizer(
			self.pub_surface_mesh,
			self.pub_reconstructed_cloud,
			self.pub_wave_model,
			self.pub_wave_model_cloud,
			self.mesh_alpha,
			self.mesh_colormap,
			self.mesh_clamp,
			self.wave_model_vis_res,
			self.wave_model_vis_pad,
		)
		# 有义波高（10min 滚动）参数与发布器
		self.sig_enable = bool(rospy.get_param("~sig_enable", True))  # 是否启用 SIG
		self.tide_window_sec = float(rospy.get_param("~tide_window_sec", 600.0))  # 潮位窗口(默认 10min)
		self.sig_window_sec = float(rospy.get_param("~sig_window_sec", 300.0))  # 幅值窗口
		# 标准差法有义波高 Hs = 4σ（σ 为波面高程标准差 / RMS 幅值），
		# 复用 SIG 的同一条幅值窗口，无额外数据开销；单独发布 /wave/params_hs_std
		self.hs_std_enable = bool(rospy.get_param("~hs_std_enable", True))
		# >0 时对幅值做 k·σ 一次性截尾后重算 σ，抑制点云噪点对 RMS 的放大
		self.hs_std_clip_sigma = float(rospy.get_param("~hs_std_clip_sigma", 0.0))
		# 潮位写入质量门控：点数不足或z散布过大时不更新潮位（雾天/无效点云保护）
		self.tide_min_points  = int(rospy.get_param("~tide_min_points",  50))    # 最小有效点数
		self.tide_max_z_std   = float(rospy.get_param("~tide_max_z_std",  2.5))  # 最大z标准差（m）
		self.sig_probe_step = int(rospy.get_param("~sig_probe_step", 1))  # 探针步长(格点)
		self.sig_probe_radius = float(rospy.get_param("~sig_probe_radius", 1.0))  # 探针半径
		self.sig_probe_sigma = float(rospy.get_param("~sig_probe_sigma", 0.5))  # 高斯权重尺度
		self.sig_probe_min_points = int(rospy.get_param("~sig_probe_min_points", 6))  # 最小点数
		self.sig_probe_use_grid = bool(rospy.get_param("~sig_probe_use_grid", False))  # 使用网格插值
		self.sig_probe_use_gaussian = bool(rospy.get_param("~sig_probe_use_gaussian", True))  # 使用点云高斯
		self.sig_fusion_mode = str(rospy.get_param("~sig_fusion_mode", "gaussian"))  # 探针融合方式
		self.sig_fusion_weight = float(rospy.get_param("~sig_fusion_weight", 0.5))  # 融合权重
		self.sig_clip_low = float(rospy.get_param("~sig_clip_low_pct", 0))  # 分位裁剪下限
		self.sig_clip_high = float(rospy.get_param("~sig_clip_high_pct", 100.0))  # 分位裁剪上限
		self.sig_frame_stat = str(rospy.get_param("~sig_frame_stat", "mean"))  # 帧内统计方式
		self.sig_trim_ratio = float(rospy.get_param("~sig_trim_ratio", 0.1))  # trimmed 比例
		self.sig_outlier_method = str(rospy.get_param("~sig_outlier_method", "std"))  # 异常值方法
		self.sig_outlier_k = float(rospy.get_param("~sig_outlier_k", 5.0))  # 异常值阈值倍数
		sig_use_all_frames_cfg = bool(rospy.get_param("~sig_use_all_frames", True))  # 兼容旧参数
		self.sig_use_all_frames = True  # SIG 固定使用所有帧
		if not sig_use_all_frames_cfg:
			rospy.logwarn("~sig_use_all_frames=false 已弃用；SIG 现固定使用所有帧")
		self.sig_top_fraction = float(rospy.get_param("~sig_top_fraction", 0.333))  # 最高幅值占比
		self.sig_probe_mode = str(rospy.get_param("~sig_probe_mode", "voxel"))  # 探针构造方式
		self.sig_voxel_size = float(rospy.get_param("~sig_voxel_size", 1.0))  # 体素边长
		self.sig_max_probes = int(rospy.get_param("~sig_max_probes", 1200))  # 最大探针数
		# SIG 幅值窗口的逐帧随机降采样上限（0 = 不降采样）。
		# 300 帧×24000 点 = 720 万点全排序是 SIG 的主要开销（实测 479 ms/帧）；
		# 随机降到 200 点/帧后仅 3 ms，且无偏（实测偏差 ≤0.8%）。
		# ⚠不可用“逐帧分位数再加权平均”代替：q→1 处不成立，实测偏差 −13%~−21%。
		self.sig_max_samples_per_frame = max(
			0, int(rospy.get_param("~sig_max_samples_per_frame", 200)))
		self.sig_publish_period = float(rospy.get_param("~sig_publish_period", 1.0))  # SIG 发布节流周期
		self.sig_local_enable = bool(rospy.get_param("~sig_local_enable", True))
		self.sig_local_n_bands = int(rospy.get_param("~sig_local_n_bands", 3))
		self.sig_local_band_min_points = int(rospy.get_param("~sig_local_band_min_points", 6))
		self.sig_local_frame_min_points = int(rospy.get_param("~sig_local_frame_min_points", 9))
		self.sig_local_series_min_frames = int(rospy.get_param("~sig_local_series_min_frames", 12))
		self.sig_local_top_fraction = float(rospy.get_param("~sig_local_top_fraction", self.sig_top_fraction))
		self.sig_local_front_band_correct_enable = bool(rospy.get_param("~sig_local_front_band_correct_enable", True))
		self.sig_local_front_band_count = int(rospy.get_param("~sig_local_front_band_count", 2))
		self.sig_local_front_band_recent_amp_min = float(rospy.get_param("~sig_local_front_band_recent_amp_min", 0.35))
		self.sig_local_front_band_count_beta = float(rospy.get_param("~sig_local_front_band_count_beta", 0.35))
		self.sig_local_front_band_count_gain_max = float(rospy.get_param("~sig_local_front_band_count_gain_max", 1.18))
		self.sig_local_front_band_lift_alpha = float(rospy.get_param("~sig_local_front_band_lift_alpha", 0.55))
		self.sig_local_band_x_min = float(rospy.get_param("~sig_local_band_x_min", self.x_min))
		self.sig_local_band_x_max = float(rospy.get_param("~sig_local_band_x_max", self.x_max))
		self.sig_local_expected_band_template_time_sec = float(rospy.get_param("~sig_local_expected_band_template_time_sec", 600.0))
		self.sig_local_expected_band_online_window_sec = float(rospy.get_param("~sig_local_expected_band_online_window_sec", 600.0))
		self.sig_local_expected_band_online_freeze_window_sec = float(rospy.get_param("~sig_local_expected_band_online_freeze_window_sec", 120.0))
		self.sig_local_expected_band_online_freeze_std_thresh = float(rospy.get_param("~sig_local_expected_band_online_freeze_std_thresh", 0.02))
		self.sig_local_expected_band_online_freeze_drift_thresh = float(rospy.get_param("~sig_local_expected_band_online_freeze_drift_thresh", 0.03))
		self.sig_local_expected_band_online_unfreeze_window_sec = float(rospy.get_param("~sig_local_expected_band_online_unfreeze_window_sec", 180.0))
		self.sig_local_expected_band_online_unfreeze_drift_thresh = float(rospy.get_param("~sig_local_expected_band_online_unfreeze_drift_thresh", 0.06))
		self.sig_local_expected_band_weights = _parse_float_list_param(rospy.get_param("~sig_local_expected_band_weights", []))
		self.sig_local_expected_band_weight_source = "configured"
		if not self.sig_local_expected_band_weights:
			self.sig_local_expected_band_weights, self.sig_local_expected_band_weight_source = _estimate_sig_local_expected_band_weights_from_sampling_template(
				self.sig_local_n_bands,
				self.sig_local_band_x_min,
				self.sig_local_band_x_max,
				self.sig_local_expected_band_template_time_sec,
			)
		if self.sig_local_expected_band_weights:
			rospy.loginfo(
				"sig_local expected band weights source=%s weights=%s",
				self.sig_local_expected_band_weight_source,
				[round(float(v), 6) for v in self.sig_local_expected_band_weights],
			)
		else:
			rospy.loginfo(
				"sig_local expected band weights source=%s; fallback to online band-count baseline",
				self.sig_local_expected_band_weight_source,
			)
		self.pub_params_sig = rospy.Publisher(
			"/wave/params_sig", Float32MultiArray, queue_size=1
		)
		# /wave/params_sig: [Hs_sig_m, A_sig_m, tide_m, n_points]，显著波高统计
		self.pub_params_hs_std = rospy.Publisher(
			"/wave/params_hs_std", Float32MultiArray, queue_size=1
		) if self.hs_std_enable else None
		# /wave/params_hs_std: [Hs_4sigma_m, sigma_m, tide_m, n_points]，标准差法 Hs=4σ
		self.pub_params_sig_local = rospy.Publisher(
			"/wave/params_sig_local", Float32MultiArray, queue_size=1
		)
		# /wave/params_sig_local: [Hs_sig_local_m, A_sig_local_m, tide_m, valid_bands, n_points]
		self.pub_sig_local_diagnostics = rospy.Publisher(
			"/wave/sig_local_band_diagnostics", Float32MultiArray, queue_size=1
		)
		# /wave/sig_local_band_diagnostics:
		# [Hs,A_sig,tide,valid_bands,n_points, band_idx,long_count,long_upper,long_lower,long_amp,recent_upper,recent_lower,compression_ratio,recent_count,corrected_amp,correction_gain,coverage_ratio,effective_expected_weight,online_expected_weight,configured_expected_weight, ...]
		# 显著波高统计的内部状态：潮位序列、幅值序列与探针集合
		self.tide_series: deque = deque()  # (t_sec, tide_level)
		self.amp_series: deque = deque()  # (t_sec, frame_amp_array)
		self.sig_probes: Optional[np.ndarray] = None  # shape (N,2)
		self.sig_local_state = None
		# 零上跨法参数与发布器
		self.zc_enable = bool(rospy.get_param("~zc_enable", True))  # 是否启用 ZC
		if self.fit_only_mode:
			if self.sig_enable or self.sig_local_enable or self.zc_enable:
				rospy.loginfo(
					"fit_only_mode=true: disable SIG/ZC and skip Hs/Tp/Dir estimation for method=%s",
					self.reconstruction_method,
				)
			self.sig_enable = False
			self.sig_local_enable = False
			self.zc_enable = False
		raw_zc_probe_centers = rospy.get_param("~zc_probe_centers", [])
		self.zc_probe_centers = []  # [[x, y], ...]；空表示自动单中心（中位 x/y）
		if isinstance(raw_zc_probe_centers, (list, tuple)):
			for item in raw_zc_probe_centers:
				if not isinstance(item, (list, tuple)) or len(item) < 2:
					continue
				try:
					xc = float(item[0])
					yc = float(item[1])
				except Exception:
					continue
				if np.isfinite(xc) and np.isfinite(yc):
					self.zc_probe_centers.append([xc, yc])
		elif isinstance(raw_zc_probe_centers, str) and raw_zc_probe_centers.strip():
			# 允许字符串格式："x1,y1;x2,y2;..."
			for pair in raw_zc_probe_centers.split(";"):
				parts = [v.strip() for v in pair.split(",") if v.strip()]
				if len(parts) < 2:
					continue
				try:
					xc = float(parts[0])
					yc = float(parts[1])
				except Exception:
					continue
				if np.isfinite(xc) and np.isfinite(yc):
					self.zc_probe_centers.append([xc, yc])
		raw_zc_probe_radii = rospy.get_param("~zc_probe_radii", [2.0])
		if isinstance(raw_zc_probe_radii, (list, tuple)):
			zc_r_list = [float(v) for v in raw_zc_probe_radii]
		else:
			zc_r_list = [float(v) for v in str(raw_zc_probe_radii).split(",") if v.strip()]
		self.zc_probe_radii = [r for r in zc_r_list if np.isfinite(r) and r > 0.0]
		if not self.zc_probe_radii:
			self.zc_probe_radii = [2.0]
		# 全域探针网格（零上跨/测向/集合谱共用）
		self.zc_probe_grid_nx = int(rospy.get_param("~zc_probe_grid_nx", 7))
		# R5.11/R5.12: 固定栅格模式（默认开启）。盒心 = origin + (i+0.5)*step，
		# 由几何先验给定，与点云内容无关；区域只决定哪些盒被启用，不引起盒心漂移。
		# 现场口径：x∈[0,100] m、y∈[-50,50] m、1×1 m 栅格 ⇒ 10000 个格心。
		self.zc_box_grid_enable = bool(rospy.get_param("~zc_box_grid_enable", True))
		self.zc_box_p_max = float(rospy.get_param("~zc_box_p_max", 0.5))
		self.zc_box_step_m = float(rospy.get_param("~zc_box_step_m", 1.0))
		self.zc_box_origin_x = float(rospy.get_param("~zc_box_origin_x", 0.0))
		self.zc_box_origin_y = float(rospy.get_param("~zc_box_origin_y", -50.0))
		self.zc_box_x_min = float(rospy.get_param("~zc_box_x_min", 0.0))
		self.zc_box_x_max = float(rospy.get_param("~zc_box_x_max", 100.0))
		self.zc_box_y_min = float(rospy.get_param("~zc_box_y_min", -50.0))
		self.zc_box_y_max = float(rospy.get_param("~zc_box_y_max", 50.0))
		self.zc_box_decim_sec = max(0.0, float(rospy.get_param("~zc_box_decim_sec", 1.0)))
		# 下游测向与逐探针循环是 O(n²)；0 = 不限制（现场要求不设上限）
		self.zc_box_max_probes = max(0, int(rospy.get_param("~zc_box_max_probes", 0)))
		# 连续空帧注销：把跟踪集收敛到“实际有点的格”，否则万格栅格会拖垮主循环
		self.zc_box_drop_after = max(0, int(rospy.get_param("~zc_box_drop_after", 200)))
		self.zc_probe_grid_ny = int(rospy.get_param("~zc_probe_grid_ny", 7))
		# 探针分区方式：grid=1.5m 半径圆盒（R2.10 口径，默认）；kdtree=矩形盒等count切分
		# （R3.1 引入；因时域基线 −23% 嫌疑之一已按指示停用，代码保留供 A-B）
		self.zc_probe_partition = str(rospy.get_param("~zc_probe_partition", "grid"))
		# 集合波浪谱融入 ZC：Hm0/Tp 由全部探针平均谱直接给出
		self.zc_ensemble_enable = bool(rospy.get_param("~zc_ensemble_spectrum_enable", True))
		# zc_probe_spec_enable=False：跳过逐探针 FFT（Hm0_spec/Tp_spec），仅保留时域 H1/3、Tp_zc、Tm，
		# Hm0 由集合谱提供；省 144 次 FFT（实测约占 ZC 30%），代价是失去逐探针谱诊断
		self.zc_probe_spec_enable = bool(rospy.get_param("~zc_probe_spec_enable", False))
		# zc_hm0_enable=False：不输出 ZC Hm0（params_zc[2] 置 NaN）。
		# ZC Hm0 = 集合谱 Hm0 × 高海况包络比，与集合谱 Hm0 冗余，默认关闭以简化输出；
		# 集合谱本身仍计算（它是包络修正的海况门限，也是 probe_grid 的 Hm0 来源）。
		self.zc_hm0_enable = bool(rospy.get_param("~zc_hm0_enable", False))
		# 时间序列法 Hs = 4σ：σ 为探针 η(t) 的逐探针时间标准差中值，
		# 物理上无条件等于 √m0（不受"主波长 vs 视场尺度"约束），
		# 与空间快照法（/wave/params_hs_std）互为对照。
		self.zc_hs_ts_enable = bool(rospy.get_param("~zc_hs_ts_enable", True))
		self.zc_hs_ts_min_span_sec = float(rospy.get_param("~zc_hs_ts_min_span_sec", 60.0))
		self.zc_hs_ts_detrend = bool(rospy.get_param("~zc_hs_ts_detrend", False))
		self.zc_probe_min_points = int(rospy.get_param("~zc_probe_min_points", 4))
		# 探针自适应半径：点云稀疏时自动追加覆盖度半径兜底，保证探针始终能采样到足够点
		self.zc_probe_adaptive_enable = bool(rospy.get_param("~zc_probe_adaptive_enable", True))
		self.zc_use_peak_line = bool(rospy.get_param("~zc_use_peak_line", True))  # 是否用峰值行/列
		self.zc_line_axis = str(rospy.get_param("~zc_line_axis", "auto"))  # 行/列/自动
		self.zc_window_sec = float(rospy.get_param("~zc_window_sec", 300.0))  # 零上跨窗口
		self.zc_series_mode = str(rospy.get_param("~zc_series_mode", "median"))  # 序列统计方式
		self.zc_min_period = float(rospy.get_param("~zc_min_period", 2.5))  # 最小周期
		self.zc_max_period = float(rospy.get_param("~zc_max_period", 20.0))  # 最大周期
		self.zc_smooth_window = int(rospy.get_param("~zc_smooth_window", 3))  # 序列平滑窗口
		self.zc_smooth_window_sec = float(rospy.get_param("~zc_smooth_window_sec", 0.0))
		self.zc_max_period = float(rospy.get_param("~zc_max_period", 25.0))  # 最大周期
		self.zc_extrema_interp_enable = bool(rospy.get_param("~zc_extrema_interp_enable", True))
		# R6.13：中值窗周期守卫。>0 时先用未滤波序列估零上跨周期 T，
		# 若中值窗全支撑 (win-1)*dt 超过 frac*T 则收缩窗口（可为 0 = 关闭）。
		# 实测 h05L（Δt=0.706 s, Tp=8.03 s）的 3 点中值让 ZC H1/3 低估 26%，
		# 开守卫(0.10)后回落到 ~-5%。0 = 保持旧行为。
		self.zc_smooth_max_support_frac = max(
			0.0, float(rospy.get_param("~zc_smooth_max_support_frac", 0.10)))
		self.zc_tp_mean_coeff = float(rospy.get_param("~zc_tp_mean_coeff", 1.2))  # Tp = 平均零上跨周期 * 系数
		self.zc_min_waves = int(rospy.get_param("~zc_min_waves", 20))  # 发布前最小有效波数
		self.zc_min_waves_adaptive = bool(rospy.get_param("~zc_min_waves_adaptive", True))  # 是否按海况自适应最小波数
		self.zc_fusion_mode = str(rospy.get_param("~zc_fusion_mode", "adaptive"))  # 多探针融合方式
		self.zc_trim_ratio = float(rospy.get_param("~zc_trim_ratio", 0.2))  # 截尾均值比例
		self.zc_hs_median_window = int(rospy.get_param("~zc_hs_median_window", 3))  # Hs 短窗中值滤波
		self.zc_h_upper_env_enable = bool(rospy.get_param("~zc_h_upper_env_enable", True))
		self.zc_h_upper_env_hm0_thresh = float(rospy.get_param("~zc_h_upper_env_hm0_thresh", 1.0))
		self.zc_h_upper_env_hm0_severe_thresh = float(rospy.get_param("~zc_h_upper_env_hm0_severe_thresh", 1.45))
		self.zc_h_upper_env_top_ratio = float(rospy.get_param("~zc_h_upper_env_top_ratio", 0.6))
		self.zc_h_upper_env_blend_high = float(rospy.get_param("~zc_h_upper_env_blend_high", 0.55))
		self.zc_h_upper_env_blend_severe = float(rospy.get_param("~zc_h_upper_env_blend_severe", 0.85))
		self.zc_use_all_frames = bool(rospy.get_param("~zc_use_all_frames", True))  # 是否用所有帧
		self.zc_publish_period = float(rospy.get_param("~zc_publish_period", 1.0))  # ZC 发布节流周期
		# ZC **计算**节流周期(s)。ZC 的 H1/3/Tp 均基于 300 s 窗，按分析帧率
		# (≈3 Hz) 重算是纯浪费：实测单次 200~300 ms，占单核 60~90%，是本节点
		# 最大的 CPU 热点。发布到期时会强制刷新，故不影响发布数据的鲜度。
		# 0 = 每个分析帧都算（旧行为）。
		self.zc_update_period = max(
			0.0, float(rospy.get_param("~zc_update_period", 1.0)))
		# 分析（stage B）频率上限 Hz。0 = 不限制（旧行为，会被 10 Hz 输入灌满）。
		self.analysis_max_hz = max(
			0.0, float(rospy.get_param("~analysis_max_hz", 1.0)))
		self._last_analysis_stamp = 0.0
		self.zc_probe_dir_enable = bool(rospy.get_param("~zc_probe_dir_enable", True))  # 探针阵列测向开关
		self.zc_probe_dir_period = float(rospy.get_param("~zc_probe_dir_period", 5.0))  # 测向重估周期(s)
		# 探针阵列测向的质量门限：与 1 m 级基线一起给出时，互相关峰很浅（实测 0.21~0.36），
		# 原硬编码 min_corr=0.25 会把一半以上的时次判为无解。暴露为参数便于现场调。
		self.zc_probe_dir_min_corr = float(
			rospy.get_param("~zc_probe_dir_min_corr", 0.15))
		self.zc_probe_dir_min_span_sec = float(
			rospy.get_param("~zc_probe_dir_min_span_sec", 90.0))
		# 梯度帧浪向扫描：结构张量跨帧累加（300s 窗），快照类对照方法
		self.grad_dir_enable = bool(rospy.get_param("~grad_dir_enable", True))
		self.grad_dir_window_sec = float(rospy.get_param("~grad_dir_window_sec", 300.0))
		self.grad_dir_period = float(rospy.get_param("~grad_dir_period", 5.0))
		# 原始点云梯度（2026-10-19）：绕开插值网格，逐点邻域平面拟合。
		# R2.10 离线验证：9m 域 45° 真值误差 ≤0.02°（在线网格法冻结 0~1°）
		self.grad_dir_use_raw = bool(rospy.get_param("~grad_dir_use_raw", True))
		self.grad_dir_nb_radius = float(rospy.get_param("~grad_dir_nb_radius", 1.5))
		# 原始点云张量的最大参与点数：等间隔降采样，防止逐点邻域拟合在
		# 2 万点级点云上耗时/占存失控（0 = 不限制）
		self.grad_dir_max_points = int(rospy.get_param("~grad_dir_max_points", 2000))
		# 每点参与平面拟合的邻居数上限（防止高密度点云下逐点 lstsq 耗时失控）
		self.grad_dir_max_neighbors = int(rospy.get_param("~grad_dir_max_neighbors", 64))
		# 张量**计算**的最小间隔(s)。0 = 每帧都算（旧行为）。
		# 实测 _gradient_structure_tensor_raw 单帧 63~81 ms（500 点 / 64 邻居 /
		# r=1.5 m），10 Hz 下即占 65~80% 单核，是本节点最大的 CPU 热点。
		# 该张量按 grad_dir_window_sec(300 s) 跨帧累加后取主方向，2 Hz 也有
		# 600 帧参与累加，统计上与 10 Hz 无差别，故默认降到 2 Hz。
		# 注意与 grad_dir_period 区别：后者只管**发布**节流，不省计算。
		self.grad_dir_min_interval_sec = max(
			0.0, float(rospy.get_param("~grad_dir_min_interval_sec", 0.0)))
		self.grad_dir_history = deque()
		self.last_grad_dir_pub_time = None
		self._last_grad_tensor_time = None
		# 全域探针网格集合谱：铺满拟合域的 nx×ny 探针 → 集合波浪谱 → Hm0/Tp
		self.probe_grid_enable = bool(rospy.get_param("~probe_grid_enable", True))
		self.probe_grid_nx = int(rospy.get_param("~probe_grid_nx", 7))
		self.probe_grid_ny = int(rospy.get_param("~probe_grid_ny", 7))
		self.probe_grid_radius_m = float(rospy.get_param("~probe_grid_radius_m", 1.5))
		self.probe_grid_window_sec = float(rospy.get_param("~probe_grid_window_sec", 300.0))
		# R3.2 定稿：谱计算节流 5.0→10.0 s（谱是序列纯函数，计算节流不丢数据；
		# 采样仍每帧执行。10s 对 300s 测量窗仍有 30 次刷新，足够）
		self.probe_grid_period = float(rospy.get_param("~probe_grid_period", 10.0))
		self.probe_grid_min_points = int(rospy.get_param("~probe_grid_min_points", 2))
		self.probe_grid_series_mode = str(rospy.get_param("~probe_grid_series_mode", "median"))
		# R5.0 集合谱估计器口径（详见 wave_reconstruction_method_probe_grid._probe_spectrum）
		# level_mode=variance：Hm0 由探针序列集合方差定标（Parseval 恒等），
		#   消除"单段周期图 + 4√m̂0 凹性"造成的 −5%~−29% 系统性低估；
		#   置 spectral 可回退旧行为做 A/B 对照
		self.probe_grid_spec_level_mode = str(
			rospy.get_param("~probe_grid_spec_level_mode", "variance")
		)
		# 窗型：默认 hann 单锥度。能量与形状解耦后窗型对 Hm0 无影响，
		# 而形状（Tp）需要最低泄漏 + 最窄主瓣（tukey/多锥度会使双峰谷底抬高、Tp 漂移）
		self.probe_grid_spec_window = str(rospy.get_param("~probe_grid_spec_window", "hann"))
		# 正弦多锥度个数：>1 仅在 level_mode=spectral 时值得启用
		self.probe_grid_spec_tapers = int(rospy.get_param("~probe_grid_spec_tapers", 1))
		# R5.3 集合谱段长（秒）。此前是函数默认 seg_sec=295.0 的**硬编码**，
		# 而硬门 seg_min=0.70×seg_sec（206.5 s）是探针序列出谱的必要条件：
		# 跨度不足就整链放弃谱（仅出 Hm0），rosparam 也关不掉。现暴露为参数：
		#   0.0 → 用 zc_window_sec（现场 300 s ⇒ seg_min 210 s）
		#   >0  → 直接指定（探针覆盖不稳时应下调，否则永远出不了谱）
		self.probe_grid_seg_sec = float(rospy.get_param("~probe_grid_seg_sec", 0.0))
		self.probe_grid_state = {}
		self.pub_params_zc = rospy.Publisher(
			"/wave/params_zc", Float32MultiArray, queue_size=1
		)
		# /wave/params_zc: [Hs_h13_m, Tp_spec_s, Hm0_spec_m, n_waves, valid_probes]
		# 其中 Hs_h13 来自零上跨 top-1/3，Tp_spec 来自谱峰周期，Hm0_spec 来自一侧谱积分 4*sqrt(m0)
		self.pub_params_hs_ts = rospy.Publisher(
			"/wave/params_hs_ts", Float32MultiArray, queue_size=1
		) if self.zc_hs_ts_enable else None
		# /wave/params_hs_ts: [Hs_4sigma_ts_m, sigma_ts_m, n_probes, span_sec]，探针 η(t) 时间标准差法
		self.pub_probe_dir = rospy.Publisher(
			"/wave/probe_dir", Float32MultiArray, queue_size=1
		)
		# /wave/probe_dir: [dir_deg, tau_x_s, tau_y_s, corr_x, corr_y, baseline_x_m, baseline_y_m]
		# 十字探针阵正交基线 C-E / C-N 带通互相关时滞测向，180° 歧义由时滞符号消解
		self.pub_grad_dir = rospy.Publisher(
			"/wave/grad_dir", Float32MultiArray, queue_size=1
		)
		# /wave/grad_dir: [dir_deg(0~180), conf, n_frames, window_sec]
		# 梯度结构张量跨帧累加浪向扫描（快照类，存在 180° 歧义）
		# R3.5：LSE 联合测向（少量空间点 × 长时窗，单参数 θ 共享）
		self.dir_lse_enable = bool(rospy.get_param("~dir_lse_enable", True))
		self.dir_lse_window_sec = float(rospy.get_param("~dir_lse_window_sec", 90.0))
		self.dir_lse_period = float(rospy.get_param("~dir_lse_period", 10.0))
		self.dir_lse_scan_step_deg = float(rospy.get_param("~dir_lse_scan_step_deg", 3.0))
		self.dir_lse_golden_tol_deg = float(rospy.get_param("~dir_lse_golden_tol_deg", 0.1))
		self.dir_lse_fmin = float(rospy.get_param("~dir_lse_fmin", 0.03))
		self.dir_lse_fmax = float(rospy.get_param("~dir_lse_fmax", 0.50))
		self.dir_lse_nfreq = int(rospy.get_param("~dir_lse_nfreq", 48))
		# R5.9：LSE 帧缓冲改为“按帧存储 + 入库抽帧 + 行上限”，由工作线程消费；
		# dir_lse 旧内联路径仍用 _dir_lse_buf（仅在 dir_lse_enable=true 时生效）。
		self._dir_lse_buf = deque()
		self._dir_lse_buf_max = int(rospy.get_param("~dir_lse_buf_max", 12000))
		self._last_dir_lse_time = None
		self.last_dir_lse_deg = float("nan")
		self.last_dir_lse_sigma = float("nan")
		self.last_dir_lse_rss = float("nan")
		self.pub_dir_lse = rospy.Publisher(
			"/wave/dir_lse", Float32MultiArray, queue_size=1
		)
		# /wave/dir_lse: [dir_deg, rss_norm, sigma_deg, n_samples, span_sec, n_freq]
		# R3.6：lse_spectrum（方向 + Hm0 + Tp + Tm 一体化；解析归一无经验系数）
		self.lse_spec_enable = bool(rospy.get_param("~lse_spec_enable", True))
		self.noise_shadow_enable = bool(rospy.get_param("~noise_shadow_enable", False))
		if self.noise_shadow_enable and not self.lse_spec_enable:
			rospy.logwarn("[noise_shadow] lse_spec_enable=false，禁用 shadow 分支")
			self.noise_shadow_enable = False
		self.noise_shadow_config = NoiseShadowConfig(
			residual_threshold_sigma=float(rospy.get_param("~noise_shadow_residual_threshold_sigma", 3.0)),
			uncertainty_floor_m=float(rospy.get_param("~noise_shadow_uncertainty_floor_m", 0.05)),
			support_radius_m=float(rospy.get_param("~noise_shadow_support_radius_m", 1.1)),
			min_wave_support=int(rospy.get_param("~noise_shadow_min_wave_support", 2)),
			cluster_radius_m=float(rospy.get_param("~noise_shadow_cluster_radius_m", 0.7)),
			cluster_min_size=int(rospy.get_param("~noise_shadow_cluster_min_size", 3)),
			max_model_age_sec=float(rospy.get_param("~noise_shadow_max_model_age_sec", 20.0)),
			max_rss_norm=float(rospy.get_param("~noise_shadow_max_rss_norm", 0.6)),
		)
		self.lse_spec_period = float(rospy.get_param("~lse_spec_period", 10.0))
		self.lse_spec_win_sec = float(rospy.get_param("~lse_spec_window_sec", 120.0))
		self.lse_spec_decim_hz = float(rospy.get_param("~lse_spec_decim_hz", 1.0))
		self.lse_spec_dir_decim_hz = float(rospy.get_param("~lse_spec_dir_decim_hz", 5.0))
		self.lse_spec_dir_win_sec = float(rospy.get_param("~lse_spec_dir_window_sec", 90.0))
		self.lse_spec_fmin = float(rospy.get_param("~lse_spec_fmin", 0.03))
		self.lse_spec_fmax = float(rospy.get_param("~lse_spec_fmax", 0.50))
		self.lse_spec_taper = str(rospy.get_param("~lse_spec_taper", "hann"))
		self.lse_spec_rss_invalid = float(rospy.get_param("~lse_spec_rss_invalid", 0.6))
		# R3.7：自适应双带边界 + 分带值发布
		self.lse_spec_tp_ratio = float(rospy.get_param("~lse_spec_tp_ratio", 2.0))
		self.lse_spec_band_halfwidth = float(rospy.get_param("~lse_spec_band_halfwidth", 1.35))
		self.lse_spec_band_adaptive = bool(rospy.get_param("~lse_spec_band_adaptive", True))
		self.lse_spec_sigma_enable = bool(rospy.get_param("~lse_spec_sigma_enable", True))
		self.lse_spec_scan_step_deg = float(rospy.get_param("~lse_spec_scan_step_deg", 6.0))
		self.lse_spec_golden_tol_deg = float(rospy.get_param("~lse_spec_golden_tol_deg", 0.1))
		# R6.22：第二遍角度细化的参数（替代串行黄金分割）。原 _golden 在**全量行**
		# 上串行跑 ~13 次 lstsq（实测 1.8 s），改后在 th0±halfwidth 内铺
		# (2*halfwidth/step+1)≈21 个点并行求 RSS + 抛物线插值：
		#   步长 0.15° ⇒ 插值精度 ~0.02°，优于原 tol=0.1°；
		#   21 点/4 线程 ≈ 6 轮等效 vs 13 次串行 ⇒ 约 2× 加速；
		#   仍用全量行（不回退降采样），保持 R3.8 的精度约定。
		# 最低点落到细网格端点时自动回退黄金分割（防粗扫偏差过大）。
		self.lse_spec_fine_scan_halfwidth_deg = float(
			rospy.get_param("~lse_spec_fine_scan_halfwidth_deg", 1.5))
		self.lse_spec_fine_scan_step_deg = float(
			rospy.get_param("~lse_spec_fine_scan_step_deg", 0.30))
		# R6.22：σ_θ 降频。它只是不确定度诊断量，而跨窗 bootstrap 占单次估计
		# 的 66%（实测 13.73 s 中 9.1 s）。按本间隔复用上轮值；0 = 每次都算。
		# ⚠ 当前 launch 的 lse_spec_sigma_enable=false，σ 自举本就不跑，
		#   故本参数只在打开 sigma_enable 时才起作用。
		self.lse_spec_sigma_min_interval_sec = float(
			rospy.get_param("~lse_spec_sigma_min_interval_sec", 60.0))
		# LSE 加速：粗扫并行线程数（lstsq 的 BLAS 释放 GIL）与跨轮方向缓存
		self.lse_spec_scan_threads = int(rospy.get_param("~lse_spec_scan_threads", 4))
		self.lse_spec_dir_cache_enable = bool(
			rospy.get_param("~lse_spec_dir_cache_enable", True))
		# 单 Tp 口径：跳过 LSE 谱的双带/自适应带计算，只保留全带 argmax
		self.lse_spec_single_tp = bool(rospy.get_param("~lse_spec_single_tp", False))
		# LSE Hm0 能量口径：variance（默认，m0=var(z)−rss/n）/ spec（旧：Σ(a²+b²)/2）
		self.lse_spec_hm0_level_mode = str(
			rospy.get_param("~lse_spec_hm0_level_mode", "variance"))
		# R6.15：LSE 静海 Hm0 崩溃修复 —— 能量口径不再用「空间×时间池方差」，
		# 改为「按 (x,y) 分格后各格**时间**方差的中位数」，分格边长由此控制。
		# 池方差会把静态空间面（残余倾斜/安装角误差，实测整帧 z_std≈0.24 m，
		# 是真波 σ 的 4.5 倍）当波方差算进去，静海时直接顶成 +400%。
		# 0 = 退回旧的池方差口径（仅用于 A/B 对照）。
		self.lse_spec_static_remove_cell_m = float(
			rospy.get_param("~lse_spec_static_remove_cell_m", 1.0))
		# R6.16：静态面是否也从**拟合输入**中除去。分离实验：只倾斜 1° 时 Tp 从
		# 16 s 掉到 2.72 s、θ 从 45° 漂到 137°，而 m0 比值仍 0.98 —— Tp/θ 崩溃
		# 是“静态面进了拟合”，不是能量口径的问题。
		self.lse_spec_static_remove_for_fit = bool(
			rospy.get_param("~lse_spec_static_remove_for_fit", True))
		# R6.16：扣除单点激光测距噪声方差。LSE 只保留 ~14 个单点/帧（未做空间平均），
		# 而探针 4σ 先对每格数十~数百点求均值 —— 静海时噪声在 LSE m0 里占 2/3。
		self.lse_spec_point_noise_remove = bool(
			rospy.get_param("~lse_spec_point_noise_remove", True))
		# R6.16：Stage-B 频率网格上限。LSE 靠空间相位分辨频率，视场 42 m 时
		# Δf 可分辨 ≈0.19 Hz，而 df=1/300=0.0033 使设计矩阵列近共线（cond~8e15）。
		# 实测：不封顶时无噪无倾斜的理想数据 Tp 也会崩成 3.87 s；nf=60 时 16.16 s。
		self.lse_spec_nf_max = int(rospy.get_param("~lse_spec_nf_max", 60))
		# R6.19：谱峰贴带边时不发布 Tp（高频边→2.0 s、低频边→33.3 s，均为
		# “没找到真峰”的无信息输出）。tp_edge_bins 是两端各多少 bin 算贴边。
		self.lse_spec_tp_edge_gate = bool(
			rospy.get_param("~lse_spec_tp_edge_gate", True))
		self.lse_spec_tp_edge_bins = max(
			1, int(rospy.get_param("~lse_spec_tp_edge_bins", 2)))
		# R6.31：LSE Tp 的**波陡门控**。实测 300 s 窗下仅靠 tp_edge_gate 时，
		# 有值 Tp 中 19.4% 物理不成立（波陡 S=2πH/(gT²) 超出 [1/3000, 1/7]，
		# 如 Hs=0.215 m / Tp=21.8 s ⇒ S=1/3442）；加本门控后剩余不成立 = 0%
		# （覆盖率 62.1% → 50.0%，去掉 10 685 个错值）。
		# 同时实测证明 `rss_norm` **不能**当判据：成立 vs 不成立的 rss_norm
		# 中位仅差 1.08×、75.8% 重叠，任何阈值都大量误杀。原因见 R6.20——
		# `rss≈0` 是窄带海面 + 96 参数模型的**正常现象**，不是病态指纹。
		self.lse_spec_tp_steep_gate = bool(
			rospy.get_param("~lse_spec_tp_steep_gate", True))
		# R6.34：LSE 方向扫描/输出是否是 **0~360°**（True，默认）还是 0~180°（False）。
		# 旧行为（180）纯属**代码限制**：深水色散 k=ω²/g 非线性，θ 与 θ+180° 不会
		# 在多频上同时匹配，RSS 面本身可分辨（实测：真值 45° ⇒ RSS 最小在 45°，
		# 反向 RSS 是最小值的 340 倍）。放开后 dir_lse 成为**独立的 360° 源**，
		# 不再依赖不可靠的 probe 去消歧。
		# 语义：输出即传播方向 —— 迎浪（波从船首 +X 来）= 180°，随浪 = 0°。
		# 置 False 可一键回归旧行为做 A/B。
		self.lse_spec_dir_full_circle = bool(
			rospy.get_param("~lse_spec_dir_full_circle", True))
		# R6.34：同帧 A/B 对照。开启后在**同一 snap** 上再跑一次相反模式，
		# 结果发到 `/wave/lse_spectrum_ab`，供 CSV 记 `lse_dir_ab_deg`。
		# 这是唯一能做到「同帧、同输入、只差模式」的严格对比方式：
		#   · 离线回放 bag 无法复现在线绝对值（`/livox/lidar_clean` 是**未 tilt、
		#     未 IMU 补偿**的原始点云，而在线 LSE 用的是补偿后点云）；
		#   · 两次不同时间的真机会话又不能排除海况变化。
		# 代价：单次 LSE 时间翻倍。**仅验证用，默认关**。
		self.lse_spec_dir_ab_enable = bool(
			rospy.get_param("~lse_spec_dir_ab_enable", False))
		# R6.20：方向（Stage-A）层限行（<=0 关闭，**默认关闭**）。方向层未知量只有
		# 2×48=96 个，而 `_design` 的 lstsq 是 O(N·p²)；`_blocks_mean` 保留整帧，
		# 所以 dir 层行数 = 帧数 × 每帧点数，随 rows_total 线性膨胀（474 点/帧时
		# 方向层占单次 LSE 的 99.4%）。
		# ❗但静海 + 静态斜面下 θ 的 RSS 面近乎平坦，任何子采样都会让 θ 乱跳
		# （47.8→175.5→33.9°），实测现场 x 向残余斜率 3.77° ⇒ 勿在静海部署。
		# 仅作 A/B 开关保留。
		self.lse_spec_dir_max_rows = int(
			rospy.get_param("~lse_spec_dir_max_rows", 0))
		self._last_lse_spec_time = None
		# R5.9：LSE 专用帧缓冲 + 工作线程（帧回调只 append，估计不在回调里）
		# 真实 Livox 单帧可达 2.4 万点：LSE 必须逐帧抽稀，否则缓存在行数上限下
		# 退化为单帧（span 恒 0 ⇒ LSE/dir_lse 永不收敛）。
		# 抽稀口径改为空间密度：每帧在 xy 包围盒面积上保留 lse_points_per_m2 个点
		# （默认 10 点/m²），再用 lse_max_points_per_frame 封顶。
		# 封顶必须存在：单帧覆盖 ~100×100 m 时 10 点/m² 意味着 10 万点，而单帧原生
		# 只有 2.4 万点，不封顶则抽稀退化为“不抽稀”，时间窗又会被行数上限压成单帧。
		self.lse_points_per_m2 = max(0.0, float(rospy.get_param("~lse_points_per_m2", 1.0)))
		self.lse_max_points_per_frame = max(
			0, int(rospy.get_param("~lse_max_points_per_frame", 1200)))
		# 总行数预算（真正的约束来源）。现场实测同一实现的单次耗时：
		# 1.1 万行 6.8 s / 2.4 万行 31 s / 3.9 万行 45.8 s——每行成本随行数上浮，
		# 不能只卡“每帧点数”。故先卡总行数，再由 keep_sec/decim 推出的帧数上限
		# 反推每帧点数；否则 LSE 线程被单次估计长期占用，/wave/lse_spectrum 饿死。
		# 0 = 不限制（不推荐）。
		self.lse_max_rows_total = max(0, int(rospy.get_param("~lse_max_rows_total", 50000)))
		# 兼容旧参数：显式给 lse_points_per_frame 时以它为准（0 = 用密度口径）
		self.lse_points_per_frame = max(0, int(rospy.get_param("~lse_points_per_frame", 0)))
		self._lse_target_log_t = 0.0
		self._lse_keep_sec = max(float(self.lse_spec_win_sec), float(self.dir_lse_window_sec)) + 10.0
		self._lse_decim_sec = (
			(1.0 / float(self.lse_spec_dir_decim_hz)) if self.lse_spec_dir_decim_hz > 0 else 0.0)
		self._lse_max_frames = max(16, int(self._lse_keep_sec / max(self._lse_decim_sec, 0.05)) + 8)
		# 行数上限只作内存兑底，不得与帧数上限打架（至少容纳一整个窗口）
		self._lse_row_cap = max(
			int(self._dir_lse_buf_max),
			max(1, self._lse_points_budget()) * self._lse_max_frames * 2)
		self._lse_buf = LseFrameBuffer(
			keep_sec=self._lse_keep_sec,
			max_rows=self._lse_row_cap,
			decim_sec=self._lse_decim_sec,
			max_frames=self._lse_max_frames,
			min_frames=16)
		self._noise_shadow_buf = LseFrameBuffer(
			keep_sec=self._lse_keep_sec,
			max_rows=self._lse_row_cap,
			decim_sec=self._lse_decim_sec,
			max_frames=self._lse_max_frames,
			min_frames=16
		) if self.noise_shadow_enable else None
		self._noise_model_lock = threading.Lock()
		self._noise_shadow_buffer_lock = threading.Lock()
		self._noise_raw_model = None
		self._noise_candidate_model = None
		self._lse_stop = threading.Event()
		self._lse_thread = None
		self.last_lse_ms = float("nan")
		# 兼容开关：true 时仍走旧的回调内联路径（默认关闭，避免双算）
		self._lse_inline_fallback = bool(rospy.get_param("~lse_inline_fallback", False))
		self._hs_4sigma_ref = float("nan")
		self._lse_k_buf = deque()
		self._lse_k_med = float("nan")
		self.pub_lse_spectrum = rospy.Publisher(
			"/wave/lse_spectrum", Float32MultiArray, queue_size=1
		)
		self.pub_lse_spectrum_shadow = rospy.Publisher(
			"/wave/lse_spectrum_shadow", Float32MultiArray, queue_size=1
		)
		# R6.34：同帧 A/B 对照输出（`lse_spec_dir_ab_enable` 时才有值）。
		# 字段顺序与 `/wave/lse_spectrum` 前 6 位一致：
		# [dir_deg, sigma_deg, hm0_m, tp_s, tm01_s, rss_norm]
		# ⚠️ 不能挂 `if self.noise_shadow_enable` —— 那是噪声模型 shadow 的开关，
		#    与本对照无关（曾因此 publisher 恒为 None，A/B 日志报 NoneType.publish）。
		self.pub_lse_spectrum_ab = rospy.Publisher(
			"/wave/lse_spectrum_ab", Float32MultiArray, queue_size=1
		)
		self.pub_noise_shadow_diag = rospy.Publisher(
			"/wave/noise_shadow_diag", Float32MultiArray, queue_size=10
		) if self.noise_shadow_enable else None
		self.pub_noise_shadow_labels = rospy.Publisher(
			"/wave/noise_shadow_labels", Float32MultiArray, queue_size=10
		) if self.noise_shadow_enable else None
		self.pub_noise_shadow_scores = rospy.Publisher(
			"/wave/noise_shadow_scores", Float32MultiArray, queue_size=10
		) if self.noise_shadow_enable else None
		# /wave/lse_spectrum: [dir_deg, sigma_deg, hm0_m, tp_s, tm01_s, rss_norm, n_samples, span_sec]
		self.pub_lse_calib = rospy.Publisher(
			"/wave/lse_spec_calib", Float32, queue_size=1
		)
		# R5.9：启动 LSE 工作线程（daemon；异常不得拖垮节点）
		if self.lse_spec_enable or self.dir_lse_enable:
			self._lse_thread = threading.Thread(
				target=self._lse_worker, name="lse_worker", daemon=True)
			self._lse_thread.start()
		# /wave/lse_spec_calib: k = Hm0_lse / Hm0_4sigma（仅诊断，不参与估计）
		# R3.6：归一化波浪谱给面板（S/S_max，0–0.5 Hz，双峰可见）
		self.pub_probe_grid_spec_norm = rospy.Publisher(
			"/wave/probe_grid_spec_norm", Float32MultiArray, queue_size=1
		)
		rospy.Subscriber("/wave/params_hs_ts", Float32MultiArray,
						 self._cb_hs_ts_ref, queue_size=1)
		self.pub_probe_grid_params = rospy.Publisher(
			"/wave/probe_grid_params", Float32MultiArray, queue_size=1
		)
		# /wave/probe_grid_params: [Hm0_m, Tp_spec_s, n_probes_used, n_probes_total]
		self.pub_probe_grid_spectrum = rospy.Publisher(
			"/wave/probe_grid_spectrum", Float32MultiArray, queue_size=1
		)
		# /wave/probe_grid_spectrum: data = [freqs..., S(f)...]，各 n 点（layout.dim[0].size=n）
		self.pub_probe_grid_spec_psd = rospy.Publisher(
			"/wave/probe_grid_spec_psd", Float32MultiArray, queue_size=1
		)
		# /wave/probe_grid_spec_psd: 仅 S(f) 数组（Foxglove Plot X=索引，df=1/120 Hz）
		self.pub_params_tp_dual = rospy.Publisher(
			"/wave/params_tp_dual", Float32MultiArray, queue_size=1
		)
		# /wave/params_tp_dual:
		# [Tp_wind_s, Tp_swell_s, split_period_s, valley_ratio, n_peaks, auto_split]
		# 双峰谱必须分带取峰：argmax 只给一个周期，会把风浪峰吞掉
		self.tp_dual_enable = bool(rospy.get_param("~tp_dual_enable", True))
		self.tp_dual_min_period = float(rospy.get_param("~tp_dual_min_period", 0.0))
		self.tp_dual_max_period = float(rospy.get_param("~tp_dual_max_period", 0.0))
		self.tp_dual_split_period = float(rospy.get_param("~tp_dual_split_period", 0.0))
		# 孔径反卷积（改进"单帧空间类"估计量）：
		# 空间 4σ / SIG 在有限域上几何性低估波面方差，k_ap = σ_meas/σ_true < 1。
		# 用实测集合谱 + 测向 + 实际点云包围盒反解 k_ap，估计量除以它即得无偏值。
		#
		# 口径说明：SIG 的 2·A_sig（A_sig = top-1/3 的 |η| 均值）在半正态下
		#   E[top-1/3 |N(0,σ²)|] = 1.4991σ ⇒ 2·A_sig = 2.998σ = 0.7496·4σ，
		# 即 **2·A_sig 口径固有 −25 %**（实测 0.7457，与理论差 0.5 %）。
		# 故修正版直接取 4σ（SIG 同一幅值窗口的 sigma，零额外计算）。
		self.hs_apod_enable = bool(rospy.get_param("~hs_apod_enable", False))
		self.hs_apod_f_min = float(rospy.get_param("~hs_apod_f_min", 0.01))
		self.hs_apod_f_max = float(rospy.get_param("~hs_apod_f_max", 2.0))
		# SIG 2·A_sig 口径的理论换算系数（仅用于一致性审计日志）
		self.hs_apod_caliber = float(rospy.get_param("~hs_apod_caliber", 0.7496))
		self.pub_params_hs_apod = rospy.Publisher(
			"/wave/params_hs_apod", Float32MultiArray, queue_size=1
		) if self.hs_apod_enable else None
		# /wave/params_hs_apod: [Hs_apod_m, Hs_raw_m, k_ap, sigma_m, domain_x_m, domain_y_m]
		self.last_k_ap: float = float("nan")
		self.last_hs_apod_m: float = float("nan")
		# k_ap 的稳定化：对**谱**做滚动平均后再算 k_ap，而不是对 k_ap 做 EMA。
		# 理由：谱平均是线性运算（方差 ∝ 1/N），而 k_ap = √(Σe·sup/Σe) 是非线性
		# 函数，先平均谱再变换的估计方差更小、且只需 N 帧即收敛（EMA 需 ~3τ）。
		# 瞬时谱只有 300 s 窗 / 120 s 段（≈2 段平均）⇒ 逐帧 k_ap 抖动 ±5.5 %
		# （第 2.6 轮 c6_area_L45 实测 std 0.0553 / 中位 0.7274）。
		self.hs_apod_spec_avg_n = max(1, int(rospy.get_param("~hs_apod_spec_avg_n", 12)))
		# 谱平均缓冲未填满此比例前不发布（预热期谱未收敛，k_ap 系统性偏低：
		# 实测预热 0.673 vs 收敛 0.738）。
		self.hs_apod_spec_min_fill = max(1, int(rospy.get_param("~hs_apod_spec_min_fill", 6)))
		# 探针序列跨度需达到窗口的比例（集合谱收敛的必要条件）
		self.hs_apod_min_span_frac = float(rospy.get_param("~hs_apod_min_span_frac", 0.9))
		self._kap_spec_buf = deque(maxlen=self.hs_apod_spec_avg_n)
		# ZC 零上跨 H1/3 口径修正：H1/3 本征地偏低（有限条等能量谱线 ⇒ 逐波波高
		# 分布比 Rayleigh 集中 ⇒ top-1/3 均值 / 4σ = c_int ≈ 0.915）。
		# 除以 c_int 还原；第 2.6 轮 63 格 |误差| 中位 10.78 % → 2.49 %。
		self.zc_h13_cal_enable = bool(rospy.get_param("~zc_h13_cal_enable", False))
		# 0 < c_int <= 1 时直接使用；否则回退到模块的解析标定值
		self.zc_h13_c_int = float(rospy.get_param("~zc_h13_c_int", 0.915))
		self.pub_params_hs_zc_cal = rospy.Publisher(
			"/wave/params_hs_zc_cal", Float32MultiArray, queue_size=1
		) if self.zc_h13_cal_enable else None
		# /wave/params_hs_zc_cal:
		# [Hs_h13_cal_m, Hs_h13_raw_m, c_int, Hs_4sigma_ts_m, n_waves]
		# ── 时域 SIG（本质解法）────────────────────────────────────────────
		# 旧的"单帧空间 SIG"用 Hs = 2·A_sig，有两个独立偏差：
		#   ① 口径定义错：E[top-1/3|N(0,σ²)|]=1.4991σ ⇒ 2·A_sig = 0.7496·4σ（−25%）
		#   ② 孔径抑制：单帧空间平均把长波抹平（域依赖，−3.6%→−62%）
		# 前者靠乘系数、后者靠 k_ap 反卷积 —— 都是"事后补丁"。
		# 时域 SIG 从根上解决：把幅值统计量搬到**时间序列**上（时间维完整 ⇒ 无②），
		# 并用半正态**解析**常数换算（⇒ 无①）。
		self.hs_tdsig_enable = bool(rospy.get_param("~hs_tdsig_enable", True))
		self.hs_tdsig_top_frac = float(rospy.get_param("~hs_tdsig_top_frac", 1.0 / 3.0))
		self.pub_params_hs_tdsig = rospy.Publisher(
			"/wave/params_hs_tdsig", Float32MultiArray, queue_size=1
		) if self.hs_tdsig_enable else None
		# /wave/params_hs_tdsig:
		# [Hs_tdsig_m, A_sig_m, sigma_m, n_probes, span_sec, n_samples]
		self.last_hs_tdsig_m: float = float("nan")
		self.pub_zc_probe_diagnostics = rospy.Publisher(
			"/wave/zc_probe_diagnostics", Float32MultiArray, queue_size=1
		)
		# /wave/zc_probe_diagnostics:
		# [probe_x_m, probe_y_m, samples, probe_idx, valid_probes, n_waves, fused_h13_m, fused_hm0_spec_m]
		# /wave/diagnostics: [fill_ratio, mean_count, used_ratio]，简版网格健康状态
		# 多探针状态：{probe_series: [deque[(t_sec, z_rep)], ...], active_probe_idx, active_probe_samples, active_probe_x, active_probe_y}
		self.zc_series = {
			"probe_series": [],
			"active_probe_idx": -1,
			"active_probe_samples": 0,
			"active_probe_x": float("nan"),
			"active_probe_y": float("nan"),
			"active_probe_waves": 0,
			"valid_probe_count": 0,
			"fused_h13": float("nan"),
			"fused_hm0": float("nan"),
			"fused_tp_spec": float("nan"),
			"height_fuse_base_h13": float("nan"),
			"height_fuse_base_hm0": float("nan"),
			"height_fuse_upper_h13": float("nan"),
			"height_fuse_upper_hm0": float("nan"),
			"height_fuse_alpha": float("nan"),
			"probe_h13_sorted": [float("nan")] * 5,
			"probe_hm0_sorted": [float("nan")] * 5,
			"auto_centers": [],
			"hs_h13_history": deque(),
			"hm0_history": deque(),
		}
		self.last_fft_direction_deg: float = float("nan")
		self.last_fft_height_m: float = float("nan")
		self.last_fft_period_s: float = float("nan")
		self.last_sig_hs_m: float = float("nan")
		self.last_sig_a_m: float = float("nan")
		self.last_sig_n_probe: int = 0
		# 标准差法 Hs=4σ（复用 SIG 幅值窗口）
		self.last_hs_std_m: float = float("nan")
		self.last_sigma_m: float = float("nan")
		self.last_sig_local_hs_m: float = float("nan")
		self.last_zc_period_s: float = float("nan")
		self.last_tp_sig_s: float = float("nan")
		self.last_sig_pub_time = rospy.Time(0)
		self.last_sig_local_param_time = rospy.Time(0)
		self.last_zc_pub_time = rospy.Time(0)
		self.last_zc_update_time = rospy.Time(0)
		self._zc_last_ht = None
		# SIG Hs 时序缓冲（用于 rFFT 推断 Tp）
		self._sig_hs_time_buf: deque = deque(maxlen=9000)   # ~600s @ 15Hz
		self._tp_sig_min_span_s: float = float(rospy.get_param("~tp_sig_min_span_s", 60.0))
		self._tp_sig_update_counter: int = 0
		self._tp_sig_update_every: int = int(rospy.get_param("~tp_sig_update_every", 15))  # 每 N 帧更新一次
		# 多帧点云积累：稀疏帧合并后再送 B 阶段
		self._cloud_accum_min_pts: int = int(rospy.get_param("~cloud_accum_min_pts", 30))
		self._cloud_accum_max_frames: int = int(rospy.get_param("~cloud_accum_max_frames", 3))
		self._cloud_accum_buf: list = []
		self._last_raw_frame_pts: int = 0  # R3.4：每帧原始（未合并）点数，供 /wave/grid_stats 面板
		self.udp_enable = bool(rospy.get_param("~udp_enable", True))
		self.udp_target_ip = str(rospy.get_param("~udp_target_ip", "192.168.10.100"))
		self.udp_target_port = int(rospy.get_param("~udp_target_port", 1234))
		self.udp_send_period = float(rospy.get_param("~udp_send_period", 0.2))
		# 滑动窗口中值平滑：分别配置 tp/hs 和方向的窗口大小（方向需要更长窗口抑制80°二义性）
		self.udp_tp_smooth_window  = int(rospy.get_param("~udp_tp_smooth_window",  8))
		self.udp_dir_smooth_window = int(rospy.get_param("~udp_dir_smooth_window", 15))
		# FFT-H SNR 门限：FFT 波高低于此值时方向估计视为纯噪声，不写入方向平滑缓冲
		self.fft_dir_snr_min_h = float(rospy.get_param("~fft_dir_snr_min_h", 0.2))
		self._udp_tp_buf:  deque = deque(maxlen=max(1, self.udp_tp_smooth_window))
		self._udp_hs_buf:  deque = deque(maxlen=max(1, self.udp_tp_smooth_window))
		self._udp_dir_buf: deque = deque(maxlen=max(1, self.udp_dir_smooth_window))
		# 防突变限速：平滑后仍超过步长时按步长逼近（设为 0 表示不限速）
		self.udp_tp_max_step_s    = float(rospy.get_param("~udp_tp_max_step_s",    1.5))
		self.udp_hs_max_step_m    = float(rospy.get_param("~udp_hs_max_step_m",    0.3))
		# Hs 物理上限（m）：超过此值强制裁剪，世界最大有记录有义波高约 20m
		self.hs_max_m             = float(rospy.get_param("~hs_max_m",             20.0))
		# Hs 超上限时的回退值（m）：视为噪点驱动后输出此保守默认值
		self.hs_noise_fallback_m  = float(rospy.get_param("~hs_noise_fallback_m",  0.5))
		# Hs 噪点可疑阈值（m）：超过此值时若 stage_b 有效点不足则发出噪点可疑警告
		self.hs_noise_suspect_m   = float(rospy.get_param("~hs_noise_suspect_m",   5.0))
		# Hs 噪点可疑时的最小有效点数门限：stage_b_n < 此值时认为 Hs 由噪点驱动
		self.hs_noise_suspect_min_points = int(rospy.get_param("~hs_noise_suspect_min_points", 50))
		self.udp_dir_max_step_deg = float(rospy.get_param("~udp_dir_max_step_deg",  5.0))
		# R6.33：浪向融合的**离群门限**（°）。偏离「上一次发送值」超过此角度的
		# 口径不参与中位数。默认 45°：浪向不可能在 1 s 内真的转 45° 以上。
		# <=0 关闭（退回旧的全量中位，**不建议**，现场实测会随 probe 噪声乱漂）。
		self.udp_dir_gate_deg = abs(float(rospy.get_param("~udp_dir_gate_deg", 45.0)))
		# 方向链路诊断日志（1 Hz 打印三路口径/融合/限速全过程），默认关闭。
		self.udp_dir_debug = bool(rospy.get_param("~udp_dir_debug", False))
		# ── R6.26：UDP 波高/浪向改为**多口径融合** ────────────────────
		# 旧行为的问题：
		#   · Hs 只取 snap.hs_sig（时域 SIG 单一口径）；
		#   · dir 只取 snap.dir_deg = last_fft_direction_deg，而它绑在 FFT 网格
		#     重构路径上（analyze_grid_enable 默认 False）⇒ 永不更新 ⇒ 恒发 000。
		# 新行为：
		#   · Hs = 5 个波高口径（时域 4σ / 时域 SIG / 上跨零点 Hm0 / 探针谱 Hm0 /
		#     LSE Hm0）的**中位数**——比均值稳健，不被单一口径跳变带偏；
		#   · dir = 3 个浪向口径（lse / probe / grad）的**圆形中位数**，
		#     统一转成「来源方向」：**迎浪 = 180°，随浪 = 0°**。
		# 缓存由本节点订阅自己的输出话题填充（与既有 _cb_hs_ts_ref 同一模式），
		# 因此各口径在什么线程/什么周期算出都不影响这里。
		self._cal_hs_cache: dict = {}
		self._cal_dir_cache: dict = {}
		self.udp_caliber_fresh_sec = float(
			rospy.get_param("~udp_caliber_fresh_sec", 60.0))
		self.udp_hs_fuse = str(rospy.get_param("~udp_hs_fuse", "median")).strip().lower()
		self.udp_dir_fuse = str(rospy.get_param("~udp_dir_fuse", "median")).strip().lower()
		for _key, _topic, _idx, _dst in (
			("hs_4sigma", "/wave/params_hs_ts",      0, "hs"),
			("hs_tdsig",  "/wave/params_hs_tdsig",   0, "hs"),
			("hs_zc",     "/wave/params_zc",         2, "hs"),
			("hs_pg",     "/wave/probe_grid_params", 0, "hs"),
			("hs_lse",    "/wave/lse_spectrum",      2, "hs"),
			("dir_lse",   "/wave/lse_spectrum",      0, "dir"),
			("dir_probe", "/wave/probe_dir",         0, "dir"),
			("dir_grad",  "/wave/grad_dir",          0, "dir"),
		):
			rospy.Subscriber(
				_topic, Float32MultiArray,
				self._make_caliber_cb(_key, _idx, _dst), queue_size=1)
		self.last_udp_send_time = rospy.Time(0)
		self.last_udp_tp_s: float = float("nan")
		self.last_udp_hs_m: float = float("nan")
		self.last_udp_dir_deg: float = float("nan")
		self.udp_sender = WaveUdpSender(self.udp_enable, self.udp_target_ip, self.udp_target_port)
		self.pub_wave_udp = rospy.Publisher(
			"/wave/params_udp", Float32MultiArray, queue_size=1
		)
		# /wave/params_udp: [tp_s, hs_m, dir_deg, send_ok] — 与 UDP 数据包同源同值，
	# 供 PlotJuggler 订阅；R6.32 追加第 4 字段 `send_ok`（1.0=UDP 实际发送成功、
	# 0.0=发送失败/未发），使 `wave_estimators_csv` 能把「真正发出去的 3 个数」
	# 单独落盘并可区分失败重试。前三字段索引不变，已有订阅者零影响。
		# 数据落盘：点云 bag + 重建指标 csv
		record_enable = bool(rospy.get_param("~record_enable", True))
		record_save_bag = bool(rospy.get_param("~record_save_bag", True))
		record_save_csv = bool(rospy.get_param("~record_save_csv", True))
		record_bag_path = str(rospy.get_param("~record_bag_path", "/tmp/wave_reconstruction_lidar.bag"))
		record_csv_path = str(rospy.get_param("~record_csv_path", "/tmp/wave_reconstruction_metrics.csv"))
		record_bag_topic = str(rospy.get_param("~record_bag_topic", self.record_cloud_topic))
		record_bag_external = bool(rospy.get_param("~record_bag_external", True))
		record_bag_lz4 = bool(rospy.get_param("~record_bag_lz4", True))
		record_bag_split_enable = bool(rospy.get_param("~record_bag_split_enable", True))
		# 2TB 数据盘：切片由 10 min 放宽到 30 min，减少碎片与文件数
		record_bag_split_duration = int(rospy.get_param("~record_bag_split_duration", 1800))
		record_csv_queue_size = int(rospy.get_param("~record_csv_queue_size", 2048))
		record_csv_flush_interval = float(rospy.get_param("~record_csv_flush_interval", 0.2))
		record_csv_flush_count = int(rospy.get_param("~record_csv_flush_count", 20))
		record_session_subdir_enable = bool(rospy.get_param("~record_session_subdir_enable", True))
		record_session_keep_count = int(rospy.get_param("~record_session_keep_count", 0))
		record_session_keep_days = float(rospy.get_param("~record_session_keep_days", 365.0))
		record_bag_keep_days = float(rospy.get_param("~record_bag_keep_days", 30.0))
		record_bag_free_target_gb = float(rospy.get_param("~record_bag_free_target_gb", 100.0))
		record_csv_keep_days = float(rospy.get_param("~record_csv_keep_days", 30.0))
		# R6.35：落盘时间分片时长（秒）。csv / bag 都按此另起新文件，
		# 目录按段的日期分。默认 3600 s = 60 min。
		record_segment_sec = float(rospy.get_param("~record_segment_sec", 3600.0))
		self.recorder = ReconstructionDataRecorder(
			record_enable,
			record_bag_path,
			record_csv_path,
			bag_topic=record_bag_topic,
			save_bag=record_save_bag,
			save_csv=record_save_csv,
			bag_external_process=record_bag_external,
			bag_use_lz4=record_bag_lz4,
			bag_split_enable=record_bag_split_enable,
			bag_split_duration_sec=record_bag_split_duration,
			csv_queue_size=record_csv_queue_size,
			csv_flush_interval_sec=record_csv_flush_interval,
			csv_flush_count=record_csv_flush_count,
			session_subdir_enable=record_session_subdir_enable,
			session_keep_count=record_session_keep_count,
			session_keep_days=record_session_keep_days,
			session_tag=str(rospy.get_param("~session_tag", "") or ""),
			segment_sec=record_segment_sec,
			bag_keep_days=record_bag_keep_days,
			bag_free_target_gb=record_bag_free_target_gb,
			csv_keep_days=record_csv_keep_days,
		)
			# ⚠ R6.26：`_start_pipeline_workers()` **必须放在本方法最后**。
			# 它启动的 stage_c 线程会在首轮就调用 `_publish_imu_check()` 等方法，
			# 若在此之前属性（imu_check_enable / _imu_chk_lock / pub_imu_check）
			# 尚未定义，线程会抛 AttributeError 并**静默死亡** ——
			# 现象是 /wave/params_udp 与 /wave/imu_check 双双无输出而节点看似正常。
			# 历史上就因为把它放在这里而踩过一次，已移至方法末尾。
		# ==========================
		# 订阅器与同步策略
		# ==========================

		if self.rot_compensate_enable and self.rot_sync_enable:
			self.sub_cloud = message_filters.Subscriber("/livox/lidar", PointCloud2)
			self.sub_rot = message_filters.Subscriber(self.rot_topic, self.rot_msg_cls)
			sync_inputs = [self.sub_cloud, self.sub_rot]
			self.sync = message_filters.ApproximateTimeSynchronizer(
				sync_inputs,
				queue_size=max(2, self.rot_sync_queue_size),
				slop=self.rot_sync_slop,
				allow_headerless=self.rot_sync_allow_headerless,
			)
			self.sync.registerCallback(self._callback_synced)
			# image_name 改为异步订阅，不再阻塞 A 段点云处理触发。
			self.sub_image_name = rospy.Subscriber(
				self.image_name_topic, String, self._on_image_name, queue_size=1
			)
		else:
			self.sub = rospy.Subscriber(
				"/livox/lidar", PointCloud2, self._callback, queue_size=1
			)
			self.sub_rot = rospy.Subscriber(
				self.rot_topic, self.rot_msg_cls, self._on_rot_msg, queue_size=1
			)
			self.sub_image_name = rospy.Subscriber(
				self.image_name_topic, String, self._on_image_name, queue_size=1
			)
		# ── R6.26：/wit/imu 交叉校验（设计意图：补偿用 /livox/imu，用 /wit/imu 校核）
		# 背景：此前 /wit/imu **从未被订阅**，「校验」只是设计意图、没有实现。
		#
		# 关键约束（现场实测）：两路 IMU **安装姿态完全不同**——
		#   /livox/imu  pitch 中位 ≈ 55.6°（装在 56° 倾斜支架上）
		#   /wit/imu    pitch 中位 ≈  0.6°（独立水平安装）
		# 因此**不能比绝对角**，只能比「去均值后的波动」：若两路都在测同一条船的
		# 同一运动，则 (livex − livex_mean) 与 (wit − wit_mean) 应当一致；偏差过大
		# 说明某一路 IMU 零偏漂移、安装松动或数据链路异常。
		self.imu_check_enable = bool(rospy.get_param("~imu_check_enable", True))
		self.imu_check_topic = str(rospy.get_param("~imu_check_topic", "/wit/imu"))
		self.imu_check_window = max(8, int(rospy.get_param("~imu_check_window", 300)))
		self.imu_check_tol_deg = float(rospy.get_param("~imu_check_tol_deg", 2.0))
		self._imu_chk_lock = threading.Lock()
		self._wit_att_est: Optional[ImuAttitudeEstimator] = None
		self._wit_rpy: Optional[np.ndarray] = None
		self._wit_recv_t: float = 0.0
		self._livox_rpy_chk: Optional[np.ndarray] = None
		self._livox_recv_t: float = 0.0
		self._livox_rpy_hist: deque = deque(maxlen=self.imu_check_window)
		self._wit_rpy_hist: deque = deque(maxlen=self.imu_check_window)
		self._imu_chk_bad_since: Optional[float] = None
		self.pub_imu_check = rospy.Publisher(
			"/wave/imu_check", Float32MultiArray, queue_size=1
		)
		# /wave/imu_check: [livox_roll, livox_pitch, livox_yaw,
		#                   wit_roll, wit_pitch, wit_yaw,
		#                   d_roll_demean, d_pitch_demean, age_livox_s, age_wit_s,
		#                   ok(1/0)]
		if self.imu_check_enable:
			rospy.Subscriber(
				self.imu_check_topic, Imu, self._on_wit_imu, queue_size=1
			)
			rospy.loginfo(
				"[wave][imu_check] 交叉校验已启用：%s 作为独立参照（窗口 %d 帧，"
				"去均值容差 %.2f°）", self.imu_check_topic,
				self.imu_check_window, self.imu_check_tol_deg)
		self.last_header = None

		if pcl is None and self.save_pcd:
			rospy.logwarn("python-pcl 未安装，无法保存 PCD，仅发布旋转点云和指标。")

		# R6.26：所有状态与订阅器就绪后**才**启动工作线程（见上方 1693 行警告）。
		# 历史上这里提前启动过，导致 stage_c 线程在 imu_check_* 属性定义前就调用
		# `_publish_imu_check()` ⇒ AttributeError ⇒ 线程静默死亡 ⇒
		# /wave/params_udp 与 /wave/imu_check 双双无输出（现象极具误导性）。
		self._start_pipeline_workers()

	def _start_pipeline_workers(self) -> None:
		if self.compute_worker_enable:
			for idx in range(self.compute_worker_threads):
				thr = threading.Thread(target=self._stage_b_worker_loop, args=(idx,), daemon=True)
				thr.start()
				self.stage_b_workers.append(thr)
		else:
			rospy.logwarn("fft_worker_enable=false: B 阶段将退化为回调内同步计算")

		self.stage_c_thread = threading.Thread(target=self._stage_c_worker_loop, daemon=True)
		self.stage_c_thread.start()
		self.perf_stack_dump_enable = bool(
			rospy.get_param("~perf_stack_dump_enable", False))
		self.perf_stack_dump_period = float(
			rospy.get_param("~perf_stack_dump_period", 5.0))
		self._start_stack_sampler()

	def _start_stack_sampler(self) -> None:
		"""R6.14 诊断：周期性采样各线程 Python 栈，定位 CPU 热点。

		默认关闭（perf_stack_dump_enable=false）。开启后每
		perf_stack_dump_period 秒把该时段内“最内层帧”的命中计数打印一次。
		用 ``sys._current_frames()`` 采样，代价仅一次字典遍历，不影响被测对象。
		"""
		if not self.perf_stack_dump_enable:
			return
		threading.Thread(target=self._stack_sampler_loop, daemon=True).start()

	def _stack_sampler_loop(self) -> None:
		import collections
		import os
		import sys

		def _cpu_ticks():
			"""读取本进程各线程累计 CPU 滴答数（用户+系统）。"""
			out = {}
			base = "/proc/self/task"
			try:
				tids = os.listdir(base)
			except OSError:
				return out
			for tid in tids:
				try:
					with open("%s/%s/stat" % (base, tid)) as fh:
						parts = fh.read().rsplit(") ", 1)[1].split()
					out[int(tid)] = int(parts[11]) + int(parts[12])
				except (OSError, IndexError, ValueError):
					continue
			return out

		while not rospy.is_shutdown():
			window = max(1.0, float(self.perf_stack_dump_period))
			t0 = _cpu_ticks()
			time.sleep(window)
			t1 = _cpu_ticks()
			rank = sorted(((t1[k] - t0.get(k, 0), k) for k in t1), reverse=True)
			hz = float(os.sysconf("SC_CLK_TCK"))
			rospy.loginfo("[perf][stack] 窗口 %.0f s，CPU 最高的 3 个线程：", window)
			for delta, tid in rank[:3]:
				rospy.loginfo("[perf][stack]   tid=%s  CPU=%.1f%%",
							  tid, 100.0 * delta / hz / window)
			# 对 CPU 最高的线程做高频栈采样，定位它到底在跑什么
			hot = [tid for delta, tid in rank[:2] if delta > 0]
			for tid in hot:
				hist = collections.Counter()
				hits = 0
				for _ in range(200):
					frame = sys._current_frames().get(tid)
					if frame is not None:
						key = "%s:%d:%s" % (
							frame.f_code.co_filename.split("/")[-1],
							frame.f_lineno, frame.f_code.co_name)
						parent = frame.f_back
						if parent is not None:
							key += "  <- %s:%d:%s" % (
								parent.f_code.co_filename.split("/")[-1],
								parent.f_lineno, parent.f_code.co_name)
						hist[key] += 1
						hits += 1
					time.sleep(0.002)
				rospy.loginfo("[perf][stack]   -- tid=%s 命中 %d 次，Top5：", tid, hits)
				for key, cnt in hist.most_common(5):
					rospy.loginfo("[perf][stack]      %4d  %s", cnt, key)

	def _submit_frame_to_stage_b(self, frame: WaveFrame) -> None:
		if not self.compute_worker_enable:
			self._process_frame_compute(frame)
			return
		# R6.14：分析频率上限。stage B 按“丢旧保新”只处理最新帧，而输入是 10 Hz，
		# 不设上限时它会吃掉所有可用 CPU（单帧变便宜只会让频率升高，总占用仍 100%）。
		# 所有口径（ 4σ/SIG/ZC/探针谱/LSE）都是 300 s 窗统计量，1 Hz 更新无损。
		if self.analysis_max_hz > 0.0:
			try:
				_t_frame = float(frame.stamp.to_sec())
			except Exception:
				_t_frame = 0.0
			if (_t_frame > 0.0 and self._last_analysis_stamp > 0.0
					and (_t_frame - self._last_analysis_stamp)
					< (1.0 / self.analysis_max_hz) - 1e-6):
				return
			self._last_analysis_stamp = _t_frame
		with self.stage_b_lock:
			self.stage_b_queue.append(frame)
		self.stage_b_event.set()

	def _submit_snapshot_to_stage_c(self, snap: WaveSnapshot) -> None:
		with self.stage_c_lock:
			self.stage_c_queue.append(snap)

	def _stage_b_worker_loop(self, worker_idx: int) -> None:
		while (not rospy.is_shutdown()) and (not self.stage_b_stop.is_set()):
			if not self.stage_b_event.wait(timeout=0.1):
				continue
			frame = None
			with self.stage_b_lock:
				if self.stage_b_queue:
					# 丢旧保新：直接取最新帧并清空历史帧。
					frame = self.stage_b_queue.pop()
					self.stage_b_queue.clear()
				if not self.stage_b_queue:
					self.stage_b_event.clear()
			if frame is None:
				continue
			try:
				self._process_frame_compute(frame)
			except Exception as exc:
				import traceback
				rospy.logerr_throttle(2.0, "[wave][stage-b-%d] 计算失败: %s\n%s",
					worker_idx, exc, traceback.format_exc())

	def _stage_c_worker_loop(self) -> None:
		last_csv_flush = time.time()
		pending_rows = 0
		while (not rospy.is_shutdown()) and (not self.stage_c_stop.is_set()):
			snap = None
			with self.stage_c_lock:
				if self.stage_c_queue:
					snap = self.stage_c_queue.pop()
					self.stage_c_queue.clear()
			if snap is not None:
				self.latest_snapshot = snap
				if self._record_snapshot_metrics(snap):
					pending_rows += 1

			now_t = time.time()
			if (pending_rows >= self.csv_batch_size) or ((now_t - last_csv_flush) >= self.csv_batch_flush_sec):
				pending_rows = 0
				last_csv_flush = now_t

			# R6.27：每次迭代独立捕获异常。此前这两个调用是**裸调用**——
			# 只要其中一个抛一次异常，整个 stage_c 线程就永久死亡，现象是
			# /wave/params_udp 与 /wave/imu_check 同时停止而节点看似正常
			# （已踩过两次，极难排查）。这里保证单次失败不影响后续迭代。
			for _fn, _nm in ((self._try_send_udp_from_snapshot, "_try_send_udp"),
			                 (self._publish_imu_check, "_publish_imu_check")):
				try:
					_fn()
				except Exception as exc:
					import traceback
					rospy.logerr_throttle(
						10.0, "[wave][stage-c] %s 异常: %s\n%s",
						_nm, exc, traceback.format_exc())
			time.sleep(0.01)

		self._try_send_udp_from_snapshot(force=True)

	def _resolve_rot_msg_cls(self):
		if self.rot_msg_type in ("imu", "sensor_msgs/imu"):
			rospy.loginfo("rot_topic=%s 使用消息类型 sensor_msgs/Imu", self.rot_topic)
			return Imu
		if self.rot_msg_type in ("float32multiarray", "std_msgs/float32multiarray", "angles"):
			rospy.loginfo("rot_topic=%s 使用消息类型 std_msgs/Float32MultiArray", self.rot_topic)
			return Float32MultiArray

		# auto: 优先根据话题名推断，其次回退到历史类型
		if self.rot_topic == "/wit/imu":
			rospy.loginfo("rot_msg_type=auto 且 rot_topic=/wit/imu，自动使用 sensor_msgs/Imu")
			return Imu
		rospy.loginfo("rot_msg_type=auto，默认使用 std_msgs/Float32MultiArray")
		return Float32MultiArray

	@staticmethod
	def _quat_to_rpy_deg(x: float, y: float, z: float, w: float) -> np.ndarray:
		# 四元数转欧拉角（ZYX），由 ROS tf.transformations 计算
		return quaternion_to_rpy_deg(x, y, z, w)

	@staticmethod
	def _angle_diff_deg(value_deg: np.ndarray, ref_deg: np.ndarray) -> np.ndarray:
		"""逐轴角度差并归一到 [-180, 180)。"""
		diff = value_deg - ref_deg
		return ((diff + 180.0) % 360.0) - 180.0

	def _update_pose_tf(self, rot_angles_deg: np.ndarray, stamp=None) -> None:
		"""把动态姿态发布到 ROS TF（tf2_ros），供下游按标准坐标系使用。"""
		if self.pose_tf is None:
			return
		try:
			self.pose_tf.update_attitude_deg(rot_angles_deg, stamp=stamp)
		except Exception as exc:
			rospy.logwarn_throttle(self.log_throttle_sec, "发布动态姿态 TF 失败: %s", exc)

	def _on_rot_angles(self, msg: Float32MultiArray) -> None:
		if msg is None or not msg.data or len(msg.data) < 3:
			return
		if (not self.imu_zero_from_imu_only) and self.imu_zero_enable and (not self.imu_zero_ready):
			# 兼容非 IMU 角度输入：可选将前 N 帧角度均值作为零位
			angles = np.array(msg.data[:3], dtype=np.float32)
			self.imu_zero_accum += angles.astype(np.float64)
			self.imu_zero_count += 1
			if self.imu_zero_count >= self.imu_zero_init_samples:
				self.imu_zero_deg = (self.imu_zero_accum / float(self.imu_zero_count)).astype(np.float32)
				self.imu_zero_ready = True
				rospy.loginfo(
					"姿态零位标定完成(angles): samples=%d zero=[%.2f, %.2f, %.2f] deg",
					self.imu_zero_count,
					self.imu_zero_deg[0],
					self.imu_zero_deg[1],
					self.imu_zero_deg[2],
				)
			else:
				self.rot_angles_ok = False
				return
		self.rot_angles_deg = np.array(msg.data[:3], dtype=np.float32)
		if self.imu_zero_enable and self.imu_zero_ready:
			self.rot_angles_deg = self._angle_diff_deg(self.rot_angles_deg, self.imu_zero_deg).astype(np.float32)
		# yaw 保留用于记录与诊断；补偿矩阵内部只使用 roll/pitch
		self.rot_comp_matrix = build_rotation_compensation_matrix(self.rot_angles_deg)
		self.rot_angles_ok = True
		self.last_rot_time = rospy.Time.now()
		self._update_pose_tf(self.rot_angles_deg, self.last_rot_time)

	def _imu_attitude_quat(self, msg: Imu, stamp_s: float) -> np.ndarray:
		"""当前传感器相对水平面的姿态四元数 (x, y, z, w)，方向 sensor -> level。

		优先使用消息自带 orientation；Livox 驱动的 /livox/imu 只填角速度与加速度、
		orientation 恒为全零，此时用 Mahony 互补滤波（gyro 积分 + accel 重力校正）
		在线估计姿态，保证波浪频段的姿态由陀螺主导、重力只做慢速修正。
		"""
		o = msg.orientation
		q_norm = math.sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w)
		mode = self.imu_attitude_source
		if mode in ("orientation", "msg") or (mode == "auto" and q_norm > 1e-6):
			return np.array([o.x, o.y, o.z, o.w], dtype=np.float64)
		if self._imu_att_est is None:
			self._imu_att_est = ImuAttitudeEstimator(
				kp=self.imu_attitude_kp,
				ki=self.imu_attitude_ki,
				accel_tolerance=self.imu_attitude_accel_tolerance,
			)
			rospy.loginfo(
				"rot_topic=%s 无 orientation 字段(全零)，启用互补滤波姿态估计 kp=%.2f ki=%.3f",
				self.rot_topic,
				self.imu_attitude_kp,
				self.imu_attitude_ki,
			)
		a = msg.linear_acceleration
		g = msg.angular_velocity
		return self._imu_att_est.update(stamp_s, g.x, g.y, g.z, a.x, a.y, a.z)

	def _on_rot_imu(self, msg: Imu) -> None:
		if msg is None:
			return
		stamp_s = 0.0
		if hasattr(msg, "header") and msg.header.stamp.to_sec() > 0.0:
			stamp_s = float(msg.header.stamp.to_sec())
		if (not np.isfinite(stamp_s)) or stamp_s <= 0.0:
			stamp_s = float(time.time())
		q_cur = self._imu_attitude_quat(msg, stamp_s)
		raw_angles_deg = self._quat_to_rpy_deg(
			float(q_cur[0]), float(q_cur[1]), float(q_cur[2]), float(q_cur[3])
		)
		# R6.26：把 /livox/imu 的原始姿态留给交叉校验用（去均值后与 wit 比）
		if self.imu_check_enable:
			with self._imu_chk_lock:
				self._livox_rpy_chk = np.asarray(raw_angles_deg,
				                                 dtype=np.float64).reshape(3)
				self._livox_recv_t = time.time()
				self._livox_rpy_hist.append(self._livox_rpy_chk.copy())
			# 两个坑都踩过：
			# ① 只按样本数（原 100 样本 = 0.5 s）：Mahony 互补滤波从单位四元数起步，
			#    需数秒才收敛到真实倾角（实测稳态 pitch≈−55.5°）。零位被钉在近水平，
			#    之后每帧 q_rel 都带 ~55° 假姿态 ⇒ 补偿后点云整体歪 20°。
			# ② 要求"姿态稳定"（极差<0.5°）才固化：船一直在摇，永远不满足
			#    （实测 1800 帧仍未收敛），compensated 根本不发布。
			#
			# 因此改为：先丢弃 imu_zero_warmup_samples 帧让滤波器收敛，
			# 再取 imu_zero_init_samples 帧的**中位数**作为零位（中位数对摇摆不敏感）。
			self.imu_zero_count += 1
			_warm = max(0, int(self.imu_zero_warmup_samples))
			if self.imu_zero_count <= _warm:
				self.rot_angles_ok = False
				return
			self.imu_zero_accum += raw_angles_deg.astype(np.float64)
			_qc = np.asarray(q_cur, dtype=np.float64).reshape(4)
			if np.dot(_qc, self.imu_zero_quat_accum) < 0.0:
				_qc = -_qc
			self.imu_zero_quat_accum += _qc
			if not hasattr(self, "_zero_ring") or self._zero_ring is None:
				from collections import deque as _dq
				self._zero_ring = _dq(maxlen=max(1, int(self.imu_zero_init_samples)))
			self._zero_ring.append(raw_angles_deg.astype(np.float64).copy())
			# 同步累积归一化重力方向（零位“上”向量）
			_a = msg.linear_acceleration
			_av = np.array([_a.x, _a.y, _a.z], dtype=np.float64)
			_an = float(np.linalg.norm(_av))
			if _an > 1e-6:
				self.imu_zero_up_accum += _av / _an
				self.imu_zero_up_count += 1
			if self._zero_ring.maxlen and len(self._zero_ring) >= self._zero_ring.maxlen:
				_ang = np.asarray(self._zero_ring, dtype=np.float64)
				self.imu_zero_deg = np.median(_ang, axis=0).astype(np.float32)
				_qm = self.imu_zero_quat_accum / float(len(_ang))
				_n = float(np.linalg.norm(_qm))
				self.imu_zero_quat = (_qm / _n) if _n > 1e-9 else np.array([0.0, 0.0, 0.0, 1.0])
				self.imu_zero_ready = True
				if self.imu_zero_up_count > 0:
					_up = self.imu_zero_up_accum / float(self.imu_zero_up_count)
					_un = float(np.linalg.norm(_up))
					self.imu_zero_up = (_up / _un) if _un > 1e-9 else None
				rospy.loginfo(
					"姿态零位标定完成(IMU): 预热=%d 样本=%d zero=[%.2f, %.2f, %.2f] deg"
					" quat=[%.4f, %.4f, %.4f, %.4f] up=%s",
					_warm, len(_ang),
					self.imu_zero_deg[0],
					self.imu_zero_deg[1],
					self.imu_zero_deg[2],
					self.imu_zero_quat[0], self.imu_zero_quat[1],
					self.imu_zero_quat[2], self.imu_zero_quat[3],
					("(%.3f,%.3f,%.3f)" % tuple(self.imu_zero_up))
					if self.imu_zero_up is not None else "None",
				)
			else:
				# 零位未完成前不输出补偿角，避免初值将点云整体拉歪
				rospy.loginfo_throttle(
					10.0, "[wave][imu_zero] 采集中 %d/%d（已预热 %d 帧）",
					len(self._zero_ring),
					int(self._zero_ring.maxlen or 0), _warm)
				self.rot_angles_ok = False
				return

		if self.imu_zero_enable and self.imu_zero_ready:
			self.rot_angles_deg = self._angle_diff_deg(raw_angles_deg, self.imu_zero_deg).astype(np.float32)
		else:
			self.rot_angles_deg = raw_angles_deg
		if self.rot_compensate_frame == "sensor":
			# 完整姿态口径：用**相对零位**的姿态构造补偿矩阵（R5.16 修正系变换）。
			#
			# 记号（全部 body→world 列向量约定）：
			#   R_static  LiDAR 相对船体的静态安装倾角（60°）
			#   R_zero    零位时 LiDAR 在世界系中的姿态（≈ R_static，船体水平）
			#   q_rel     零位 → 当前的相对旋转，**在传感器/IMU 体系下表达**
			#   R_rel      = quaternion_to_matrix3(q_rel)，传感器系相对旋转
			#   R_world(t) = R_delta · R_zero，其中 R_delta 是**世界系**下的相对旋转
			#
			# 关键点（R5.16）：q_rel 是传感器系表达，不能直接当作世界系旋转用。
			# 两者差一个共轭变换：
			#   R_delta = R_static · R_rel · R_static⁻¹
			# 旧实现直接用 M = R_relᵀ，漏了这个共轭 ⇒ 60° 安装角与 roll/pitch
			# 分解不正交，产生约 4° 的交叉耦合残差（实测补偿后倾角 5.99°→9.89°）。
			#
			# 补偿矩阵推导：
			#   p_lidar      = R_world(t)⁻¹ · p_level
			#   rotated      = R_static · p_lidar = R_static · R_world(t)⁻¹ · p_level
			#   要 compensated = Mᵀ · rotated = p_level
			#   ⇒ Mᵀ = R_world(t) · R_static⁻¹ ≈ R_delta   （用 R_zero ≈ R_static）
			#   ⇒ M  = R_deltaᵀ
			# 零位自检：R_rel = I ⇒ R_delta = I ⇒ M = I ✓
			q_rel = _quat_mul(_quat_conj(self.imu_zero_quat), q_cur)
			R_rel = quaternion_to_matrix3(q_rel).astype(np.float64)
			# R_static 必须用**零位时的实际姿态**（含真实安装角），不能用标称安装角。
			# 原实现用 fixed_tilt_matrix(rotation_deg)=56°，而实测零位姿态与之不同 ⇒
			# 补偿在零位时就有系统误差，海面倾角从 2.98° 恶化到 47.68°（实测）。
			# 用 imu_zero_quat 后 R_zero ≡ R_static，零位自检 M=I 严格成立。
			if self.imu_zero_quat is not None:
				R_static = quaternion_to_matrix3(self.imu_zero_quat).astype(np.float64)
			else:
				R_static = (
					np.asarray(self.pose_tf.fixed_matrix, dtype=np.float64)
					if self.pose_tf is not None
					else np.asarray(fixed_tilt_matrix(self.rotation_deg), dtype=np.float64)
				)
			# ── 投影掉绕重力轴的 yaw 漂移（R5.17 关键修正）─────────────────
			# Mahony 只用重力校正时，**绕重力轴的旋转不可观测**；在 56°/60° 倾斜安装下
			# 该自由度表现为 roll 无界漂移（实测 TF roll 漂到 −87.56°）。
			# 由于 yaw 对波浪估计无用（本就要剥离），把 R_rel 里"绕竖直轴的扭转"投影掉，
			# 只保留能改变重力方向的部分（tilt）。
			R_tilt = R_rel
			if self.imu_zero_up is not None:
				# 注意参数顺序：要的是 R 使 R·u_zero = v（把零位的"上"转到当前的"上"），
				# 而不是 min_rotation(v→u_zero)——后者得到的是 R_rel 的逆。
				_v = R_rel @ self.imu_zero_up
				R_tilt = min_rotation_between(self.imu_zero_up, _v)
			# 传感器系 → 世界系（共轭）
			R_delta = R_static @ R_tilt @ R_static.T
			# 再剥离一次世界系 yaw：补偿只需摆平倾斜，yaw 会使固定探针栅格覆盖区漂移
			_yaw = math.atan2(float(R_delta[1, 0]), float(R_delta[0, 0]))
			_cz, _sz = math.cos(-_yaw), math.sin(-_yaw)
			_Rz_inv = np.array([[_cz, -_sz, 0.0],
								[_sz, _cz, 0.0],
								[0.0, 0.0, 1.0]], dtype=np.float64)
			R_delta = _Rz_inv @ R_delta
			self.rot_comp_matrix = np.asarray(R_delta.T, dtype=np.float32)
			# TF 直接发布这个旋转（level → tilted），保证 RViz 与 compensated 一致
			self._level_delta = R_delta
			self._level_delta_stamp = self.last_rot_time if hasattr(self, "last_rot_time") else None
		else:
			# 历史口径：仅用 roll/pitch 欧拉角（yaw 不参与），要求 IMU 近似水平安装
			self.rot_comp_matrix = build_rotation_compensation_matrix(self.rot_angles_deg)
		self.rot_angles_ok = True
		self.last_rot_time = msg.header.stamp if (hasattr(msg, "header") and msg.header.stamp.to_sec() > 0.0) else rospy.Time.now()
		# TF 发布：sensor 口径下必须发布**真正用于补偿的旋转矩阵**，
		# 不能用 rot_angles_deg —— 它是 Mahony 欧拉角，在 60° 倾斜安装下会绕重力轴
		# 漂移（实测 roll 漂到 −87.56°），RViz 里 "wave_level + /livox/lidar" 就会看不清。
		if self.rot_compensate_frame == "sensor" and self._level_delta is not None:
			try:
				self.pose_tf.update_level_rotation(self._level_delta, self.last_rot_time)
			except Exception as exc:
				rospy.logwarn_throttle(self.log_throttle_sec, "发布 level 旋转 TF 失败: %s", exc)
		else:
			self._update_pose_tf(self.rot_angles_deg, self.last_rot_time)

		# IMU 频域积分垂荡：喂入 linear_acceleration.z + 当前姿态
		if self.imu_heave_estimator is not None:
			try:
				az_meas = float(msg.linear_acceleration.z)
				stamp_t = float(self.last_rot_time.to_sec())
				pitch_r = float(np.deg2rad(self.rot_angles_deg[1]))
				roll_r = float(np.deg2rad(self.rot_angles_deg[0]))
				self.imu_heave_estimator.push(stamp_t, az_meas, pitch_r, roll_r)
			except Exception:
				pass

	def _on_rot_msg(self, msg: Union[Float32MultiArray, Imu]) -> None:
		if isinstance(msg, Float32MultiArray):
			self._on_rot_angles(msg)
			return
		if isinstance(msg, Imu):
			self._on_rot_imu(msg)
			return

	# ── R6.26：/wit/imu 交叉校验 ─────────────────────────────────────
	def _on_wit_imu(self, msg: Imu) -> None:
		"""/wit/imu 回调：独立估计姿态，仅用于与 /livox/imu 交叉校验。

		**不参与**任何补偿/测波计算（补偿仍只用 /livox/imu），避免二次引入
		安装差异带来的误差。
		"""
		if msg is None:
			return
		try:
			stamp_s = 0.0
			if hasattr(msg, "header") and msg.header.stamp.to_sec() > 0.0:
				stamp_s = float(msg.header.stamp.to_sec())
			if (not np.isfinite(stamp_s)) or stamp_s <= 0.0:
				stamp_s = float(time.time())
			g = msg.angular_velocity
			a = msg.linear_acceleration
			if not all(np.isfinite(v) for v in (g.x, g.y, g.z, a.x, a.y, a.z)):
				return
			if (abs(g.x) + abs(g.y) + abs(g.z)) < 1e-12 and \
					(abs(a.x) + abs(a.y) + abs(a.z)) < 1e-12:
				return                      # 全零帧（驱动未就绪）跳过
			if self._wit_att_est is None:
				self._wit_att_est = ImuAttitudeEstimator(
					kp=self.imu_attitude_kp,
					ki=self.imu_attitude_ki,
					accel_tolerance=self.imu_attitude_accel_tolerance,
				)
			q = self._wit_att_est.update(stamp_s, g.x, g.y, g.z, a.x, a.y, a.z)
			if q is None:
				return
			rpy = np.asarray(self._quat_to_rpy_deg(
				float(q[0]), float(q[1]), float(q[2]), float(q[3])),
				dtype=np.float64).reshape(3)
			with self._imu_chk_lock:
				self._wit_rpy = rpy
				self._wit_recv_t = time.time()
				self._wit_rpy_hist.append(rpy.copy())
		except Exception as exc:
			rospy.logerr_throttle(
				10.0, "[wave][imu_check] /wit/imu 处理失败: %s", exc)

	def _publish_imu_check(self) -> None:
		"""发布 /wave/imu_check 并在去均值偏差超限时告警。

		为什么要**去均值**：两路 IMU 安装姿态不同（livox pitch≈55.6°、
		wit pitch≈0.6°），绝对角天然差 55°，直接比会永远报警。真正要校验的是
		「两者是否测到同一条船的同一运动」，所以各自减去自身滑动均值后再比。
		"""
		if not getattr(self, "imu_check_enable", False):
			return
		now = time.time()
		with self._imu_chk_lock:
			l_rpy = None if self._livox_rpy_chk is None else self._livox_rpy_chk.copy()
			w_rpy = None if self._wit_rpy is None else self._wit_rpy.copy()
			l_t = float(self._livox_recv_t)
			w_t = float(self._wit_recv_t)
			l_hist = list(self._livox_rpy_hist)
			w_hist = list(self._wit_rpy_hist)
		age_l = (now - l_t) if l_t > 0.0 else float("inf")
		age_w = (now - w_t) if w_t > 0.0 else float("inf")
		nan = float("nan")
		out = [nan] * 11
		if l_rpy is not None:
			out[0:3] = [float(l_rpy[0]), float(l_rpy[1]), float(l_rpy[2])]
		if w_rpy is not None:
			out[3:6] = [float(w_rpy[0]), float(w_rpy[1]), float(w_rpy[2])]

		d_roll = d_pitch = nan
		ok = 0.0
		# 历史足够长才做去均值比较（否则均值本身不稳）
		min_hist = max(20, self.imu_check_window // 6)
		if len(l_hist) >= min_hist and len(w_hist) >= min_hist \
				and l_rpy is not None and w_rpy is not None \
				and age_l <= 10.0 and age_w <= 10.0:
			la = np.asarray(l_hist, dtype=np.float64)
			wa = np.asarray(w_hist, dtype=np.float64)
			# 只比 roll / pitch：yaw 对两路都不可观测（无磁力计）
			d_roll = float((l_rpy[0] - la[:, 0].mean()) - (w_rpy[0] - wa[:, 0].mean()))
			d_pitch = float((l_rpy[1] - la[:, 1].mean()) - (w_rpy[1] - wa[:, 1].mean()))
			bad = (abs(d_roll) > self.imu_check_tol_deg) or \
			      (abs(d_pitch) > self.imu_check_tol_deg)
			ok = 0.0 if bad else 1.0
			if bad:
				if self._imu_chk_bad_since is None:
					self._imu_chk_bad_since = now
				elif (now - self._imu_chk_bad_since) >= 10.0:
					rospy.logwarn_throttle(
						30.0,
						"[wave][imu_check] 两路 IMU 去均值后偏差超限："
						"d_roll=%.2f° d_pitch=%.2f°（容差 %.2f°，持续 %.0f s）"
						"——检查 /livox/imu 或 /wit/imu 的零偏/安装/链路",
						d_roll, d_pitch, self.imu_check_tol_deg,
						now - self._imu_chk_bad_since)
			else:
				if self._imu_chk_bad_since is not None:
					rospy.loginfo("[wave][imu_check] 两路 IMU 偏差恢复正常")
				self._imu_chk_bad_since = None
		out[6] = d_roll
		out[7] = d_pitch
		out[8] = float(age_l) if np.isfinite(age_l) else nan
		out[9] = float(age_w) if np.isfinite(age_w) else nan
		out[10] = ok
		try:
			_msg = Float32MultiArray()
			_msg.layout.dim = [
				MultiArrayDimension(
					label="livox_rpy,wit_rpy,d_roll_demean,d_pitch_demean,"
					      "age_livox_s,age_wit_s,ok",
					size=11, stride=11)
			]
			_msg.data = [float(v) for v in out]
			self.pub_imu_check.publish(_msg)
		except Exception as exc:
			# 不静默吞异常：以前这里 pass，导致话题无输出且无从排查。
			rospy.logerr_throttle(
				10.0, "[wave][imu_check] 发布失败: %s", exc)

	def _on_image_name(self, msg: String) -> None:
		if msg is None:
			return
		self.last_image_name = str(msg.data)
		self.last_image_name_time = rospy.Time.now()

	def _publish_noise_truth_diag(self, stamp, counts) -> None:
		if not self.noise_truth_tracking_enable or self.pub_noise_truth_diag is None:
			return
		stamp_sec = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else float(stamp)
		keys = ("input", "preprocess", "mad", "ror", "temporal", "sor", "mcf")
		values = [stamp_sec, float(self.noise_truth_count)]
		values.extend(float(counts.get(key, 0)) for key in keys)
		self.pub_noise_truth_diag.publish(Float32MultiArray(data=values))

	def _score_noise_shadow_frame(self, stamp_sec: float, points: np.ndarray,
							  model_snapshot) -> None:
		if not self.noise_shadow_enable or self._noise_shadow_buf is None:
			return
		n = int(points.shape[0])
		if model_snapshot is not None and float(model_snapshot.get("window_end_sec", float("inf"))) < float(stamp_sec):
			samples_txy = np.column_stack((np.full(n, float(stamp_sec)), points[:, :2]))
			eta_hat = predict_lse_surface(model_snapshot, samples_txy)
			model_age = float(stamp_sec) - float(model_snapshot["window_end_sec"])
			residual_scale = max(float(model_snapshot.get("residual_scale_m", float("nan"))),
								 float(self.noise_shadow_config.uncertainty_floor_m))
			sigma_residual = (points[:, 2].astype(float) - eta_hat) / residual_scale
			labels, diag = classify_noise_candidates(
				points, eta_hat, model_snapshot.get("residual_scale_m", float("nan")),
				True, model_age, model_snapshot.get("rss_norm", float("nan")),
				self.noise_shadow_config)
		else:
			labels = np.full((n,), UNKNOWN, dtype=np.uint8)
			sigma_residual = np.full((n,), float("nan"), dtype=np.float64)
			labels, diag = classify_noise_candidates(
				points, np.full((n,), np.nan), float("nan"), False,
				float("inf"), float("inf"), self.noise_shadow_config)
		shadow_points, _ = select_shadow_points(points, labels)
		with self._noise_shadow_buffer_lock:
			self._noise_shadow_buf.append(float(stamp_sec), shadow_points)
		if self.pub_noise_shadow_labels is not None:
			label_msg = Float32MultiArray(data=[float(stamp_sec), float(n)] + labels.astype(float).tolist())
			self.pub_noise_shadow_labels.publish(label_msg)
		if self.pub_noise_shadow_scores is not None:
			score_msg = Float32MultiArray(data=[float(stamp_sec), float(n)] + sigma_residual.astype(float).tolist())
			self.pub_noise_shadow_scores.publish(score_msg)
		if self.pub_noise_shadow_diag is not None:
			self.pub_noise_shadow_diag.publish(Float32MultiArray(data=[
				float(stamp_sec), float(bool(diag.get("model_valid", False))),
				float(diag.get("rss_norm", float("nan"))), float(n),
				float(diag.get("n_candidate", 0)), float(diag.get("n_unknown", n)),
				float(diag.get("candidate_ratio", 0.0)),
				float(diag.get("positive_residual_p50_m", float("nan"))),
				float(diag.get("positive_residual_p95_m", float("nan"))),
			]))

	def _noise_model_from_fit(self, result, samples: np.ndarray):
		if not result.get("valid") or result.get("model_snapshot") is None:
			return None
		model = dict(result["model_snapshot"])
		predicted = predict_lse_surface(model, samples[:, :3])
		residual = np.asarray(samples[:, 3], dtype=float) - predicted
		residual = residual[np.isfinite(residual)]
		if residual.size == 0:
			return None
		center = float(np.median(residual))
		model["residual_scale_m"] = float(1.4826 * np.median(np.abs(residual - center)))
		model["rss_norm"] = float(result.get("rss_norm", float("nan")))
		model["valid"] = True
		return model

	def _callback_synced(self, cloud_msg: PointCloud2, rot_msg: Union[Float32MultiArray, Imu]) -> None:
		self._on_rot_msg(rot_msg)
		self._callback(cloud_msg)

	def _cb_hs_ts_ref(self, msg) -> None:
		"""R3.6：缓存时域 4σ 参考值（仅用于 k 交叉校验，不参与估计）。"""
		try:
			if len(msg.data) > 0:
				v = float(msg.data[0])
				if v == v and v > 0.0:   # 非 NaN 且正
					self._hs_4sigma_ref = v
		except Exception:
			pass

	# ── R6.26：多口径融合（UDP 用）────────────────────────────────────
	def _make_caliber_cb(self, key: str, index: int, dst: str):
		"""构造某个口径的缓存回调：只记录**有限值**，NaN 不覆盖旧值。

		不覆盖旧值的理由：某口径偶尔返回 NaN（例如 LSE 贴边抑制 Tp、或
		ZC 探针不足）时，应继续用它的上一个有效值参与融合，而不是把它踢出去
		导致融合口径集合抖动。
		"""
		cache = self._cal_hs_cache if dst == "hs" else self._cal_dir_cache

		def _cb(msg) -> None:
			try:
				if index >= len(msg.data):
					return
				v = float(msg.data[index])
				if not np.isfinite(v):
					return
				cache[key] = (time.time(), v)
			except Exception:
				return

		return _cb

	def _caliber_values(self, dst: str) -> dict:
		"""取新鲜（<= udp_caliber_fresh_sec）且有限的各口径值。"""
		cache = self._cal_hs_cache if dst == "hs" else self._cal_dir_cache
		now = time.time()
		out = {}
		for k, item in cache.items():
			try:
				t, v = item
			except Exception:
				continue
			if (now - float(t)) > self.udp_caliber_fresh_sec:
				continue
			if not np.isfinite(v):
				continue
			out[k] = float(v)
		return out

	def _fuse_hs_from_calibers(self) -> float:
		"""5 个波高口径融合 → Hs(m)。全部无效时返回 NaN。"""
		vals = [v for v in self._caliber_values("hs").values()
		        if np.isfinite(v) and v > 0.0]
		if not vals:
			return float("nan")
		if self.udp_hs_fuse == "mode":
			# 众数：按 0.05 m 分箱取最高频箱的中位（连续量不能直接用 mode）
			arr = np.asarray(vals, dtype=float)
			bins = np.round(arr / 0.05).astype(np.int64)
			uniq, cnt = np.unique(bins, return_counts=True)
			best = uniq[int(np.argmax(cnt))]
			sel = arr[bins == best]
			return float(np.median(sel)) if sel.size else float(np.median(arr))
		# 默认中位数：对单口径跳变/离群稳健
		return float(np.median(np.asarray(vals, dtype=float)))

	def _fuse_dir_from_calibers(self) -> float:
		"""3 个浪向口径的**等权圆形中位数** → 发布角（迎浪 180°，随浪 0°）。

		各口径的原始语义（均为**传播方向**，即波往哪走）：
		  · ``dir_probe``：十字探针阵互相关时滞，**360° 完整**；
		  · ``dir_lse`` / ``dir_grad``：只给 **mod 180**（180° 二义性：
		    波往 0° 走与往 180° 走，在梯度/功率谱上完全相同）。

		★ 为什么**不做** +180 转换（关键，容易搞错）：
		  船艏 = +X = 方位 0°，
		    · 迎浪（波从船艏来）⇒ 来源 0°，传播 **180°**；
		    · 随浪（波从船艉来）⇒ 来源 180°，传播 **0°**。
		  用户要求的「迎浪=180、随浪=0」恰好**等于传播方向本身**，
		  所以直接输出融合后的传播方向，不能再 +180。

		R6.33 两处根因修正（现场实测「浪向一直变化」的**根本原因**）：

		① **参考分支不能再取 probe**。旧实现 ``ref = dir_probe``，而 probe 在
		   小波高时是**近乎随机的噪声**（实测 Hs≈0.14 m 下连续输出
		   7.7° → −73.5° → 73.2° → −115.9° → 104.7° → −85.0° …）。
		   由于 mod180 口径的展开**全部以 ref 为基准**，ref 一乱，
		   所有口径都被拽到错误分支；更糟的是 probe 自身偏差恒为 0，
		   在 3 点中位数里**永远占据中间位**，等于让噪声直接决定输出。
		   现改为以「**自己上一次发送值**」``last_udp_dir_deg`` 为参考——
		   这是唯一有物理连续性的量（浪向不可能在 1 s 内翻几十度）。

		② **两级分支判决**。旧实现把 mod180 口径一律按「离 ref 最近」展开，
		   而 ref 曾是 probe —— 于是「参考错」+「分支错」叠加，整条链失效。
		   现分两级：
		     · 一级（连续性）：按 ``last_udp_dir_deg`` 做 mod180 折叠，
		       门内口径取中位。只要有任何一路还在门内就直接输出，
		       保证输出连续、不跟噪声走；
		     · 二级（转向识别）：一级全部门外时，枚举 mod180 口径的两个候选
		       分支（v 与 v+180），取**全体最小包含弧长**最小的组合。
		       弧长 ≤ 门限 ⇒ 各口径其实高度自洽，这是**真实转向**，接受；
		       否则互相矛盾 ⇒ 返回 NaN，上层 hold。

		③ **离群门控**：偏离参考超过 ``udp_dir_gate_deg``（默认 45°）的口径
		   不参与中位，避免两个坏口径「联手」把结果拖走。
		"""
		items = self._caliber_values("dir")
		if not items:
			return float("nan")

		# R6.34：哪些口径只有 mod180。`dir_grad` 是**真二义**（结构张量对波面
		# 整体取反不变，v 与 −v 都是特征向量）；`dir_lse` 自 R6.34 起已放开到
		# 0~360°，不再需要折叠，`lse_spec_dir_full_circle=False` 时才退回 mod180。
		_lse_full = bool(getattr(self, "lse_spec_dir_full_circle", True))
		_mod180_keys = (("dir_grad",) if _lse_full
		                else ("dir_lse", "dir_grad"))

		# ── 确定 360° 参考 ──
		# R6.33：优先**自身历史**（唯一有物理连续性的参考）。
		# R6.34：首帧（无历史）优先用 `dir_lse` —— 它已放开到 0~360° 且是
		# RSS 面直接给出的可靠解；probe 在小波高下近乎随机，仅作最后兜底。
		ref = None
		_ref_src = "none"
		if np.isfinite(self.last_udp_dir_deg):
			ref = float(self.last_udp_dir_deg) % 360.0
			_ref_src = "last"
		elif (_lse_full and "dir_lse" in items
		      and np.isfinite(items["dir_lse"])):
			ref = float(items["dir_lse"]) % 360.0
			_ref_src = "lse"
		elif "dir_probe" in items and np.isfinite(items["dir_probe"]):
			ref = float(items["dir_probe"]) % 360.0
			_ref_src = "probe"

		def _arc(deg_list) -> float:
			"""一组角度的**最小包含弧长**（°）。"""
			d = np.sort(np.asarray(deg_list, dtype=float) % 360.0)
			if d.size <= 1:
				return 0.0
			gaps = np.diff(np.concatenate([d, [d[0] + 360.0]]))
			return float(360.0 - float(gaps.max()))

		def _cands(keys_k_vals):
			"""360° 完整口径单候选，mod180 口径双候选（v 与 v+180）。"""
			out = []
			for k, v in keys_k_vals:
				v = float(v) % 360.0
				out.append([v, (v + 180.0) % 360.0]
				           if k in _mod180_keys else [v])
			return out

		kv = [(k, items[k]) for k in items]
		cands = _cands(kv)
		gate = abs(float(getattr(self, "udp_dir_gate_deg", 45.0)))

		# ══ 第一优先：按 ref 做 mod180 折叠（连续性）══
		# lse/grad 只确定「方向所在的直线」，把差值折到 mod180 域 [0,180)，
		# 再取最短角 (-90,90] 后加回 ref。
		# ⚠ 别用 mod360 公式 ((v-ref+180)%360)-180：它在 |v-ref|≈180° 时恒
		#   退化为 ±180（边界不收敛），历史上正因此报错 20.7° vs 正确 199°。
		if ref is not None:
			devs = []
			for k, v in kv:
				v = float(v) % 360.0
				if k in _mod180_keys:
					d = (v - ref) % 180.0
					if d > 90.0:
						d -= 180.0
					v = ref + d
				devs.append(((v - ref + 180.0) % 360.0) - 180.0)
			devs = np.asarray(devs, dtype=float)
			_in = devs[np.abs(devs) <= gate] if gate > 0.0 else devs
			if _in.size > 0:
				return float((ref + float(np.median(_in))) % 360.0)

		# ══ 第二优先：全部离群 → 判「真实转向」还是「互相矛盾」══
		# 枚举 mod180 口径的候选分支组合，取**最小包含弧长**最小者：
		# 弧长 ≤ gate 说明各口径其实高度自洽（只是真的转了），接受；
		# 否则说明互相矛盾，返回 NaN 让上层 hold。
		combos = [()]
		for opts in cands:
			combos = [c + (o,) for c in combos for o in opts]
		best, best_arc = None, None
		for combo in combos:
			a = _arc(combo)
			if best_arc is None or a < best_arc - 1e-9:
				best_arc, best = a, combo
		if best is None:
			return float("nan")
		vals = [float(v) % 360.0 for v in best]

		if ref is None:
			_rad = float(np.angle(np.mean(np.exp(1j * np.deg2rad(np.asarray(vals))))))
			return float(np.rad2deg(_rad) % 360.0)

		if gate <= 0.0 or best_arc <= gate:
			if best_arc > 0.0:
				try:
					rospy.loginfo_throttle(
						30.0,
						"[wave][dir_fuse] 全部口径距参考 %.0f° 以上但彼此自洽"
						"（弧长 %.1f°, ref=%.1f°@%s）→ 接受真实转向",
						gate, best_arc, ref, _ref_src)
				except Exception:
					pass
			_d = np.asarray([((v - ref + 180.0) % 360.0) - 180.0 for v in vals],
			                dtype=float)
			return float((ref + float(np.median(_d))) % 360.0)
		try:
			rospy.logwarn_throttle(
				30.0,
				"[wave][dir_fuse] 全部口径离群且互相矛盾（最小弧长 %.0f° > %.0f°, "
				"ref=%.1f°@%s）→ 本轮 hold 上次值",
				best_arc, gate, ref, _ref_src)
		except Exception:
			pass
		return float("nan")


	def _callback(self, msg: PointCloud2) -> None:
		"""每帧处理：读点云→去零值→发布干净点云→补偿/旋转/过滤→预过滤/MAD→入队。"""
		# 1) 读取点云 (x,y,z)：优先 numpy 结构化视图（快 10~50×）；
		#    字段布局不支持时回退到 pc2.read_points（逐点 Python 解包）。
		points = pointcloud2_to_xyz(msg)
		if points is None:
			flat = np.fromiter(
				(v for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True) for v in p),
				dtype=np.float32,
			)
			points = flat.reshape(-1, 3)
		if points.shape[0] == 0:
			rospy.logwarn_throttle(self.log_throttle_sec, "收到空点云 /livox/lidar")
			return
		# 1b) 去掉 Livox 无效光束填充的 (0,0,0)。
		# `skip_nans=True` 只过滤 NaN，不过滤这颗雷达用 0 填充的无效样本；
		# 实测异常时刻 24000 点里 23952 个是 (0,0,0)（健康时也常有数十个）。
		# 必须在**所有**下游计算之前剔除，否则：
		#   · var(z) 被 (0,0,0) 拉偏 → LSE/4σ/SIG 波高虚高；
		#   · 探针格内中值被拉到 0 → 序列失真。
		# preprocess_points 里也做了同样过滤，但那是在 LSE/dir_lse 取数之后，
		# 所以这里必须提前做一次。
		_n_in = int(points.shape[0])
		_nz = (points[:, 0] != 0.0) | (points[:, 1] != 0.0) | (points[:, 2] != 0.0)
		if not _nz.all():
			points = points[_nz]
			if points.shape[0] == 0:
				rospy.logwarn_throttle(self.log_throttle_sec, "整帧均为 (0,0,0)，丢弃该帧")
				return
			try:
				rospy.loginfo_throttle(
					30.0, "[wave][zero] 剔除 (0,0,0) 填充点 %d/%d（%.1f%%）",
					_n_in - int(points.shape[0]), _n_in,
					100.0 * (_n_in - points.shape[0]) / max(_n_in, 1))
			except Exception:
				pass
		# 1c) 发布“干净原始点云”（去零值、未旋转、未过滤），供录 bag 与离线复算。
		# 全速 10 Hz（在本回调里发，不进主循环队列），且不含 (0,0,0) 填充，
		# bag 体积可减约 40%，离线复算只需再做同样的 x/y 裁剪与旋转。
		if self.pub_clean is not None:
			try:
				self.pub_clean.publish(xyz_to_pointcloud2(msg.header, points))
			except Exception:
				pass
		_noise_model_for_frame = None
		if self.noise_shadow_enable:
			with self._noise_model_lock:
				_noise_model_for_frame = self._noise_candidate_model
		noise_labels = None
		if self.noise_truth_tracking_enable:
			noise_labels = np.arange(points.shape[0], dtype=np.int64) < self.noise_truth_count
		noise_truth_counts = {
			"input": int(np.count_nonzero(noise_labels)) if noise_labels is not None else 0,
			"preprocess": 0, "mad": 0, "ror": 0, "temporal": 0, "sor": 0, "mcf": 0,
		}
		# R3.12：L1 层计数（回调入口：msg 声明点数 vs skip_nans 后点数，差值=NaN 丢点）
		try:
			from wave_layer_counters import LayerCounters
			_msg_n = int(getattr(msg, "width", 0)) * int(getattr(msg, "height", 1) or 1)
			LayerCounters.inst().bump("L1_msg", _msg_n)
			LayerCounters.inst().bump("L1_raw", int(points.shape[0]), nan=max(0, _msg_n - int(points.shape[0])))
		except Exception:
			pass
		self._last_raw_frame_pts = int(points.shape[0])  # R3.4：订阅入口每帧原始点数（面板"点云数量"口径）
		# 注：LSE / dir_lse 的观测累积已移到 preprocess_points 之后（R5.15）。
		# 原来这里直接用**原始倾斜点云** points 喂 LSE，是个真实缺陷：
		# LiDAR 静态倾角 60°，原始系里 z 跨 10.5 m（std 2.37 ⇒ 4σ≈9.5 m），
		# 而波浪信号只有 0.5 m 量级 ⇒ LSE 的 Hm0 被姿态倾斜项主导（实测偏高 7.6 倍）。
		# 4σ/SIG/集合谱用的都是摆平后的 points_sigzc，LSE 必须保持一致。
		if self.noise_shadow_enable:
			try:
				_t_noise = float(msg.header.stamp.to_sec())
				if _t_noise > 0.0:
					self._score_noise_shadow_frame(_t_noise, points, _noise_model_for_frame)
			except Exception as _exc:
				rospy.logwarn_throttle(10.0, "[noise_shadow] frame scoring failed: %s", _exc)
		# 2) 先做 x 过滤，再得到 rotated；若启用补偿，再在 rotated 基础上生成 compensated
		_preprocess_result = preprocess_points(
			points,
			self.rotation_deg,
			self.x_min,
			self.x_max,
			self.rot_compensate_enable,
			self.rot_angles_ok,
			self.rot_angles_deg,
			self.rot_comp_matrix,
			y_min=self.y_min,
			y_max=self.y_max,
			return_keep_indices=self.noise_truth_tracking_enable,
			fixed_rot_matrix=(self.pose_tf.fixed_matrix if self.pose_tf is not None else None),
		)
		if self.noise_truth_tracking_enable:
			rotated, compensated, xfiltered, reason_rot, skips, _pre_keep_indices = _preprocess_result
			noise_labels = propagate_noise_labels(noise_labels, _pre_keep_indices)
			noise_truth_counts["preprocess"] = int(np.count_nonzero(noise_labels))
		else:
			rotated, compensated, xfiltered, reason_rot, skips = _preprocess_result
		# 2b) LSE / dir_lse 观测累积：用**摆平后**的点云（与 4σ/SIG/集合谱同口径）。
		# 摆平 = 静态倾角 + 动态姿态补偿；若补偿不可用则退回 rotated（仍有静态倾角，
		# 此时 LSE 会明显偏高，日志会打印 [lse][input] 提示）。
		_lse_src = compensated if compensated is not None else rotated
		if _lse_src is not None and _lse_src.shape[0] > 0:
			try:
				_t_lse = float(msg.header.stamp.to_sec())
			except Exception:
				_t_lse = 0.0
			if _t_lse > 0.0:
				_lse_pts = self._lse_frame_points(_lse_src)
				if self.dir_lse_enable:
					try:
						for _p in _lse_pts:
							self._dir_lse_buf.append(
								(_t_lse, float(_p[0]), float(_p[1]), float(_p[2])))
						_keep_sec = max(float(self.dir_lse_window_sec),
										float(self.lse_spec_win_sec) + 10.0)
						_tmin = _t_lse - _keep_sec
						while self._dir_lse_buf and self._dir_lse_buf[0][0] < _tmin:
							self._dir_lse_buf.popleft()
						while len(self._dir_lse_buf) > self._dir_lse_buf_max:
							self._dir_lse_buf.popleft()
					except Exception:
						pass
				if self.lse_spec_enable:
					try:
						self._lse_buf.append(_t_lse, _lse_pts)
					except Exception:
						pass
				try:
					rospy.loginfo_throttle(
						60.0,
						"[lse][input] 用%s点云: n=%d z_std=%.3f m (期望 0.1~1 m 量级)",
						("补偿后" if compensated is not None else "仅静态旋转"),
						int(_lse_src.shape[0]), float(np.std(_lse_src[:, 2])))
				except Exception:
					pass
		# 3) 统计 x 过滤跳过
		skip_x, skip_prefilter, skip_mad = skips
		self.skip_x_empty += skip_x
		# R3.12：L2/L3 层计数（preprocess_points 后 rotated 与 compensated 点数）
		try:
			from wave_layer_counters import LayerCounters
			_rot_n = 0 if rotated is None else int(rotated.shape[0])
			_cmp_n = 0 if compensated is None else int(compensated.shape[0])
			LayerCounters.inst().bump("L2_rot", _rot_n)
			LayerCounters.inst().bump("L3_comp", _cmp_n)
		except Exception:
			pass
		if rotated is None:
			if reason_rot == "x_empty":
				rospy.logwarn_throttle(self.log_throttle_sec, "x 过滤后无有效点，丢弃该帧")
			self._publish_noise_truth_diag(msg.header.stamp, noise_truth_counts)
			return
		# 4) 发布原始 x 过滤后（旋转前）点云（仅诊断用，默认关闭）
		if xfiltered is not None and self.pub_xfiltered is not None:
			self.pub_xfiltered.publish(xyz_to_pointcloud2(msg.header, xfiltered))
		# 5) 发布 x 过滤后再固定旋转结果
		self._publish_rotated(rotated, msg.header)
		self.last_header = msg.header
		self.visualizer.set_header(msg.header)
		# 5b) 垂荡补偿：把 LiDAR 处的垂向位移叠加到 z
		# 杠杆臂项统一由 ROS tf2 刚体变换链给出（wave_level -> livox_imu_lever 的平移 z）；
		# TF 不可用或关闭时回退到小角度解析式 Lx·sin(pitch) - Ly·sin(roll)。
		# IMU 模式下再叠加 IMU 加速度频域两次积分得到的垂荡。
		if (self.bow_heave_enable and compensated is not None
				and self.rot_angles_ok and self.rot_angles_deg is not None):
			pitch_rad = float(np.deg2rad(float(self.rot_angles_deg[1])))
			roll_rad = float(np.deg2rad(float(self.rot_angles_deg[0])))
			lever_m = None
			if self.imu_heave_lever_from_tf and self.pose_tf is not None:
				lever_m = self.pose_tf.lever_arm_heave_m()
			if self.imu_heave_estimator is not None:
				heave_imu_m, heave_lidar_m, _fs = self.imu_heave_estimator.estimate(lever_m)
				if np.isfinite(heave_lidar_m):
					heave_m = float(heave_lidar_m)
					self.last_heave_imu_m = float(heave_imu_m) if np.isfinite(heave_imu_m) else 0.0
				else:
					# IMU 缓冲不足时回退到仅杠杆臂
					heave_m = float(lever_m if lever_m is not None
					                else lever_arm_heave_m(pitch_rad, roll_rad, self.imu_heave_lever_arm))
					self.last_heave_imu_m = 0.0
			else:
				heave_m = float(lever_m if lever_m is not None
				                else lever_arm_heave_m(pitch_rad, roll_rad, self.imu_heave_lever_arm))
			compensated = compensated.copy()
			compensated[:, 2] += heave_m
			self.last_heave_m = heave_m
		else:
			self.last_heave_m = 0.0
			self.last_heave_imu_m = 0.0
		# 6) 若启用姿态补偿，基于 rotated 结果发布 compensated 点云
		if self.rot_compensate_enable and compensated is not None:
			self._publish_compensated(compensated, msg.header)
		# 7) 对 B 队列输入做 z 分位预过滤 / MAD；优先使用 compensated，缺失时回退到 rotated
		b_points = compensated if compensated is not None else rotated
		_tide_m = self._estimate_tide_level() if self.prefilter_tide_anchor_enable else float("nan")
		# _estimate_tide_level() 优先级：当前滑动均值 > 历史缓存 > NaN
		# 只有历史缓存也为 NaN（节点首次启动且尚未见到任何 SIG 帧）时才用帧内 z 中位数兜底
		if self.prefilter_tide_anchor_enable and not np.isfinite(_tide_m) and b_points is not None and b_points.size > 0:
			_tide_m_fallback = float(np.median(b_points[:, 2]))
			if np.isfinite(_tide_m_fallback):
				rospy.loginfo_throttle(
					30.0,
					"[prefilter] 无任何潮位数据（首次启动），使用帧内 z 中位数 %.3fm 临时兜底",
					_tide_m_fallback,
				)
				_tide_m = _tide_m_fallback
		# R4.2：过滤链逐层计数（L4_*）；级关闭→记录链入口点数（直通语义）
		_n_chain_in = int(b_points.shape[0])
		_l4 = {"L4_mad": None, "L4_ror": None, "L4_temp": None, "L4_sor": None, "L4_mcf": None}
		_l4_enabled = {"L4_mad": bool(self.prefilter_enable and self.prefilter_mad_enable),
			"L4_ror": bool(self.ror_enable), "L4_temp": bool(self.temporal_enable),
			"L4_sor": bool(self.sor_enable), "L4_mcf": bool(self.mcf_enable)}
		_prefilter_result = apply_prefilter_mad(
			b_points,
			self.prefilter_enable,
			self.prefilter_low,
			self.prefilter_high,
			self.prefilter_mad_enable,
			self.prefilter_mad_k,
			self.prefilter_fallback_enable,
			self.prefilter_dirty_config,
			self.prefilter_dirty_state,
			tide_m=_tide_m,
			tide_anchor_margin_m=self.prefilter_tide_anchor_margin_m,
			mad_abs_clip_m=self.prefilter_mad_abs_clip_m,
			return_keep_indices=self.noise_truth_tracking_enable,
		)
		if self.noise_truth_tracking_enable:
			b_points, reason_post, skips_post, _mad_keep_indices = _prefilter_result
			noise_labels = propagate_noise_labels(noise_labels, _mad_keep_indices)
		else:
			b_points, reason_post, skips_post = _prefilter_result
		noise_truth_counts["mad"] = int(np.count_nonzero(noise_labels)) if noise_labels is not None else 0
		_, skip_prefilter, skip_mad = skips_post
		self.skip_prefilter_empty += skip_prefilter
		self.skip_mad_empty += skip_mad
		if b_points is None:
			if reason_post == "prefilter_empty":
				rospy.logwarn_throttle(self.log_throttle_sec, "z 预过滤后无有效点，丢弃该帧")
			elif reason_post == "mad_empty":
				rospy.logwarn_throttle(self.log_throttle_sec, "MAD 过滤后无有效点，丢弃该帧")
			self._publish_noise_truth_diag(msg.header.stamp, noise_truth_counts)
			# R4.2：早退帧不 bump 任何 L4_*（帧级丢弃不计层，丢失由既有日志可见）
			return
		# R4.2：L4_mad = MAD 级输出点数（该帧被丢弃则不记录）
		_l4["L4_mad"] = int(len(b_points))
		# 方法三～六：保护带 |z - tide_m| <= protect_m（潮位上下对称）内的点不过滤；
		# 保护带外（潮位以上 OR 以下超出范围）的点参与后续噪点过滤
		_any_noise_filter = (self.ror_enable or self.temporal_enable
		                     or self.sor_enable or self.mcf_enable)
		_noise_labels_safe = None
		_noise_labels_filter = None
		if noise_labels is not None:
			_noise_remaining = int(np.count_nonzero(noise_labels))
			for _layer in ("ror", "temporal", "sor", "mcf"):
				noise_truth_counts[_layer] = _noise_remaining
		if _any_noise_filter and b_points is not None and b_points.size > 0:
			if np.isfinite(_tide_m) and self.ror_temporal_tide_protect_m > 0:
				_protect = self.ror_temporal_tide_protect_m
				mask_protect = np.abs(b_points[:, 2] - _tide_m) <= _protect
				pts_safe = b_points[mask_protect]   # 保护带内，不过滤
				pts_filter = b_points[~mask_protect] # 保护带外，参与过滤
				if noise_labels is not None:
					_noise_labels_safe = noise_labels[mask_protect]
					_noise_labels_filter = noise_labels[~mask_protect]
			else:
				pts_safe = np.empty((0, b_points.shape[1]), dtype=b_points.dtype)
				pts_filter = b_points
				if noise_labels is not None:
					_noise_labels_safe = np.zeros((0,), dtype=bool)
					_noise_labels_filter = noise_labels
			if noise_labels is not None:
				noise_truth_counts["ror"] = int(np.count_nonzero(_noise_labels_safe)) + int(np.count_nonzero(_noise_labels_filter))
			if pts_filter.size > 0:
				# 方法三：半径离群点剔除（ROR）——孤立噪点邻居稀少
				if self.ror_enable:
					if noise_labels is not None:
						pts_filter, _keep_indices = apply_ror(
							pts_filter, self.ror_radius_m, self.ror_min_neighbors,
							return_keep_indices=True)
						_noise_labels_filter = propagate_noise_labels(_noise_labels_filter, _keep_indices)
					else:
						pts_filter = apply_ror(pts_filter, self.ror_radius_m, self.ror_min_neighbors)
					_l4["L4_ror"] = int(pts_filter.shape[0])
				if noise_labels is not None:
					noise_truth_counts["ror"] = int(np.count_nonzero(_noise_labels_safe)) + int(np.count_nonzero(_noise_labels_filter))
				# 方法四：帧间时序一致性过滤——只出现在少数帧中的点视为瞬时噪点
				if self.temporal_enable:
					if noise_labels is not None:
						pts_filter, _keep_indices = self._temporal_filter.update_and_filter(
							pts_filter, return_keep_indices=True)
						_noise_labels_filter = propagate_noise_labels(_noise_labels_filter, _keep_indices)
					else:
						pts_filter = self._temporal_filter.update_and_filter(pts_filter)
					_l4["L4_temp"] = int(pts_filter.shape[0])
				if noise_labels is not None:
					noise_truth_counts["temporal"] = int(np.count_nonzero(_noise_labels_safe)) + int(np.count_nonzero(_noise_labels_filter))
				# 方法五：统计离群点剔除（SOR）——k-NN 均值距离异常大的点视为孤立噪点
				# 比 ROR 更适配 LiDAR 远近密度不均（远处点稀疏但仍属正常波浪点）
				if self.sor_enable and pts_filter.size > 0:
					if noise_labels is not None:
						pts_filter, _keep_indices = apply_sor(
							pts_filter, self.sor_k_neighbors, self.sor_std_ratio,
							return_keep_indices=True)
						_noise_labels_filter = propagate_noise_labels(_noise_labels_filter, _keep_indices)
					else:
						pts_filter = apply_sor(pts_filter, self.sor_k_neighbors, self.sor_std_ratio)
					_l4["L4_sor"] = int(pts_filter.shape[0])
				if noise_labels is not None:
					noise_truth_counts["sor"] = int(np.count_nonzero(_noise_labels_safe)) + int(np.count_nonzero(_noise_labels_filter))
				# 方法六：最小聚类尺寸过滤（MCF）——真实波浪形成大连通簇，噪点是孤立单点或极小簇
				# 直接利用"真实波浪点云是一簇一簇"的物理特征
				if self.mcf_enable and pts_filter.size > 0:
					if noise_labels is not None:
						pts_filter, _keep_indices = apply_min_cluster_filter(
							pts_filter, self.mcf_cluster_radius_m, self.mcf_min_cluster_size,
							return_keep_indices=True)
						_noise_labels_filter = propagate_noise_labels(_noise_labels_filter, _keep_indices)
					else:
						pts_filter = apply_min_cluster_filter(
							pts_filter, self.mcf_cluster_radius_m, self.mcf_min_cluster_size)
					_l4["L4_mcf"] = int(pts_filter.shape[0])
				if noise_labels is not None:
					noise_truth_counts["mcf"] = int(np.count_nonzero(_noise_labels_safe)) + int(np.count_nonzero(_noise_labels_filter))
			if pts_safe.size > 0 and pts_filter.size > 0:
				b_points = np.vstack([pts_safe, pts_filter])
				if noise_labels is not None:
					noise_labels = np.concatenate((_noise_labels_safe, _noise_labels_filter))
			elif pts_safe.size > 0:
				b_points = pts_safe
				if noise_labels is not None:
					noise_labels = _noise_labels_safe
			elif pts_filter.size > 0:
				b_points = pts_filter
				if noise_labels is not None:
					noise_labels = _noise_labels_filter
			# else: 极罕见的全删退化，保持 b_points 原值
		if noise_labels is not None and not _any_noise_filter:
			_noise_remaining = int(np.count_nonzero(noise_labels))
			for _layer in ("ror", "temporal", "sor", "mcf"):
				noise_truth_counts[_layer] = _noise_remaining
		# R4.2：过滤链末尾统一上报 L4_*（三分：关闭级记入口数，启用级记输出数，启用但空集未执行记 0）
		try:
			from wave_layer_counters import LayerCounters
			for _k4, _v4 in _l4.items():
				# R4.2：关闭级→直通记入口数；启用级未记录（输入空集未调用）→记 0
				LayerCounters.inst().bump(_k4, _v4 if _v4 is not None
					else (_n_chain_in if not _l4_enabled[_k4] else 0))
		except Exception:
			pass
		self._publish_noise_truth_diag(msg.header.stamp, noise_truth_counts)

		# R3.4：多帧积累已删除（用户指令）——潮位/梯度/空间SIG 均为时间窗累积估计器，
		# 逐帧点数增多无增益，且会把时间类口径（ZC/4σ_ts/tdsig）采样率砍到 1/N；
		# 改为每帧直接处理（4 点 @ 10 Hz）。
		self._last_raw_frame_pts = int(b_points.shape[0])  # R3.4：每帧点数（面板口径）

		# 7) 进入 B 队列前按算法分路：FFT 仅去均值；SIG/ZC 不做去均值去趋势
		b_points_sigzc = b_points
		b_points_fft = self._build_stage_b_fft_points(b_points_sigzc)
		if self.publish_stage_b_input and self.pub_stage_b_input is not None:
			self._publish_stage_b_input(b_points_fft, msg.header)
		if self.publish_stage_b_sigzc and self.pub_stage_b_sigzc is not None:
			cloud_msg = xyz_to_pointcloud2(msg.header, b_points_sigzc)
			self.pub_stage_b_sigzc.publish(cloud_msg)

		self._last_stage_b_n = int(b_points_sigzc.shape[0]) if b_points_sigzc is not None else 0
		frame = WaveFrame(
			stamp=msg.header.stamp,
			header=msg.header,
			points_fft=b_points_fft,
			points_sigzc=b_points_sigzc,
			rot=np.array(self.rot_angles_deg, copy=True),
			meta={
				"image_name": self.last_image_name,
				"rot_time": self.last_rot_time,
				"image_time": self.last_image_name_time,
			},
		)
		# R3.12b：帧 id 登记（入队点数，供 worker 出队对比定位帧级残余损耗）
		self._fid_seq += 1
		frame.meta["fid"] = self._fid_seq
		self._fid_enq[self._fid_seq] = int(b_points_fft.shape[0])
		self._submit_frame_to_stage_b(frame)

		# 8) 可选保存 PCD
		if self.save_pcd and pcl is not None and self._should_save(msg.header.stamp):
			try:
				cloud = pcl.PointCloud()
				cloud.from_list(b_points_sigzc.astype(float).tolist())
				pcl.save(cloud, self.pcd_path)
				rospy.loginfo("已保存 PCD: %s", self.pcd_path)
			except Exception as exc:  # pragma: no cover
				rospy.logerr("保存 PCD 失败: %s", exc)

	def _publish_rotated(self, points: np.ndarray, header) -> None:
		# frame_id 必须标 `livox_tilted`，否则 RViz/下游会按 TF 再转一次。
		# 这些点的坐标**已经是**扣掉静态倾角后的 tilted 系；若仍标 `livox_frame`
		# （原始倾斜系），RViz 把它们从 livox_frame 变换到 wave_level 时会再叠一个
		# −60°，造成双重旋转——这就是“rotated 与 livox_tilted 重复”的真正原因。
		h = copy.copy(header)
		h.frame_id = str(self.pose_tf.tilt_frame) if self.pose_tf is not None else "livox_tilted"
		self.pub_rotated.publish(xyz_to_pointcloud2(h, points))

	# 注：原 `_publish_record_cloud_1hz` 已删除（R5.15）。
	# 它把 /livox/lidar 原样转发到 /livox/lidar_record_1hz 供 bag 录制，
	# 但转发发生在**主循环回调**里 ⇒ 实际频率被主循环帧率卡住（实测 4.9 Hz），
	# 且转发的是带 (0,0,0) 填充的原始点云。
	# 现改为：回调入口直接发布 `/livox/lidar_clean`（去零值、全速 10 Hz），
	# bag 录该话题；`/livox/lidar_record_1hz` 已取消。

	def _publish_compensated(self, points: np.ndarray, header) -> None:
		# 同理：这些点已摆平到**水平系**，frame_id 必须是 `wave_level`。
		# 若继续标 `livox_frame`，RViz 会把水平点云再按 TF 转 −60° 与 −动态姿态，
		# 看起来“wave_level 是错的”且与 compensated 重复。
		h = copy.copy(header)
		h.frame_id = str(self.pose_tf.level_frame) if self.pose_tf is not None else "wave_level"
		self.pub_compensated.publish(xyz_to_pointcloud2(h, points))

	def _publish_stage_b_input(self, points: np.ndarray, header) -> None:
		cloud_msg = xyz_to_pointcloud2(header, points)
		self.pub_stage_b_input.publish(cloud_msg)

	def _build_stage_b_fft_points(self, points: np.ndarray) -> np.ndarray:
		"""构造 FFT 路径输入：仅去均值，不做去趋势。"""
		if points is None or points.size == 0:
			return points
		if not self.stage_b_demean_enable:
			return points

		out = points.astype(np.float32, copy=True)
		z = out[:, 2].astype(np.float64, copy=False)
		z = z - float(np.mean(z))

		out[:, 2] = z.astype(np.float32)
		return out

	def _publish_source_best_cloud(self, points: np.ndarray, stamp: rospy.Time) -> None:
		"""Publish the exact source cloud used for reconstruction with matched timestamp."""
		if (not self.publish_source_best_cloud) or self.pub_source_best_cloud is None or points is None or points.size == 0:
			return
		header = rospy.Header()
		if self.last_header is not None:
			header.frame_id = self.last_header.frame_id
		else:
			header.frame_id = "livox_frame"
		header.stamp = stamp if (stamp is not None and hasattr(stamp, "to_sec")) else rospy.Time.now()
		cloud_msg = xyz_to_pointcloud2(header, points)
		self.pub_source_best_cloud.publish(cloud_msg)

	def _process_frame_compute(self, frame: WaveFrame) -> None:
		"""Stage B: 计算线程执行 FFT/SIG/ZC/波参估计，并将快照推送到 Stage C。"""
		points_fft = frame.points_fft
		points_sigzc = frame.points_sigzc
		if points_fft is None or points_fft.size == 0:
			return
		if points_sigzc is None or points_sigzc.size == 0:
			return
		stamp_best = frame.stamp
		count_best = int(points_fft.shape[0])
		# R3.12b：出队对比（同 fid 入队/出队点数不一致即队列改点实锤）
		try:
			_fid = frame.meta.get("fid", -1) if isinstance(frame.meta, dict) else -1
			_enq_n = self._fid_enq.pop(_fid, None)
			self._fid_deq += 1
			if _enq_n is not None and _enq_n != count_best:
				self._fid_mismatch += 1
				rospy.logwarn("[FIDTRACE] 不匹配 fid=%d enq=%d deq=%d", _fid, _enq_n, count_best)
		except Exception:
			pass
		# R3.12：L5 层计数（worker 取帧时点数——与回调层 L1 同进程对比定位损耗）
		try:
			from wave_layer_counters import LayerCounters
			_sz_n = 0 if points_sigzc is None else int(points_sigzc.shape[0])
			LayerCounters.inst().bump("L5_fft", count_best)
			LayerCounters.inst().bump("L5_sigzc", _sz_n)
		except Exception:
			pass
		# R3.12b：FIDTRACE 汇总（enq 残留=被丢旧帧；mismatch=队列改点实锤）
		try:
			rospy.loginfo_throttle(
				20.0, "[FIDTRACE] inflight_lost=%d deq=%d mismatch=%d",
				len(self._fid_enq), self._fid_deq, self._fid_mismatch,
			)
		except Exception:
			pass
		proc_start = time.perf_counter()
		soft_mode = False
		# A) 点数门限：不足时可走 soft 路径或跳过
		if count_best < self.min_points:
			self.skip_min_points += 1
			if self.publish_soft_enable and count_best >= self.min_points_soft:
				soft_mode = True
				rospy.logwarn_throttle(
					self.log_throttle_sec,
					"点数 %d < min_points=%d，使用 soft 路径 (>=min_points_soft=%d)",
					count_best,
					self.min_points,
					self.min_points_soft,
				)
			else:
				self._publish_debug("min_points", float("nan"), float("nan"), 0, 0, int(count_best))
				return
		# B) 发布源点云（与重构同源）
		self._publish_source_best_cloud(points_fft, stamp_best)
		# C) FFT 重构 + 方向谱 + 波要素
		analyze_start = time.perf_counter()
		if self.analyze_grid_enable:
					grid, spectrum, kx, ky, direction_deg, wave_height, wave_height_spec, wave_period, peak_kx_cpm, peak_ky_cpm, grid_mean, x_centers, y_centers, grid_stats = self._analyze_wave(points_fft, hs_reference=self.last_sig_hs_m)
					analyze_ms = (time.perf_counter() - analyze_start) * 1000.0
					res_work, fill_ratio, mean_count, _area, total_pts, used_pts = grid_stats
		else:
			grid = None
			spectrum = None
			x_centers = y_centers = None
			direction_deg = wave_height = wave_period = wave_height_spec = float("nan")
			peak_kx_cpm = peak_ky_cpm = 0.0
			analyze_ms = 0.0
			total_pts = used_pts = int(count_best)
			res_work = fill_ratio = mean_count = _area = 0.0
			grid_stats = (0.0, 0.0, 0.0, 0.0, float(total_pts), float(used_pts))
		self.last_fill_ratio = fill_ratio
		self.last_mean_count = mean_count
		self.last_used_points = used_pts
		self.last_res = res_work
		self.last_total_points = total_pts
		total_ms = (time.perf_counter() - proc_start) * 1000.0
		self._publish_reconstruction_timing(analyze_ms, total_ms, count_best, res_work, used_pts, total_pts)
		if self.publish_diagnostics:
			self._publish_diagnostics(fill_ratio, mean_count, used_pts, total_pts)
		# R3.5：LSE 联合测向（按 dir_lse_period 节流；独立于 grad_dir）
		_t_lse_now = float(stamp_best.to_sec()) if hasattr(stamp_best, "to_sec") else time.time()
		if self.dir_lse_enable and self._dir_lse_buf:
			if (self._last_dir_lse_time is None
					or (_t_lse_now - self._last_dir_lse_time) >= self.dir_lse_period):
				self._last_dir_lse_time = _t_lse_now
				try:
					from wave_reconstruction_method_dir_lse import estimate_dir_lse
					_s = np.asarray(list(self._dir_lse_buf), dtype=np.float64)
					_r = estimate_dir_lse(
						_s, self.dir_lse_window_sec, self.dir_lse_fmin,
						self.dir_lse_fmax, self.dir_lse_nfreq,
						self.dir_lse_scan_step_deg, self.dir_lse_golden_tol_deg)
					if _r["valid"]:
						self.last_dir_lse_deg = float(_r["dir_deg"])
						self.last_dir_lse_sigma = float(_r["sigma_deg"])
						self.last_dir_lse_rss = float(_r["rss_norm"])
						_msg_lse = Float32MultiArray()
						_msg_lse.layout.dim = [
							MultiArrayDimension(
								label="dir_deg,rss_norm,sigma_deg,n_samples,span_sec,n_freq",
								size=6, stride=6)
						]
						_msg_lse.data = [
							float(_r["dir_deg"]), float(_r["rss_norm"]),
							float(_r["sigma_deg"]), float(_r["n_samples"]),
							float(_r["span_sec"]), float(_r["n_freq"]),
						]
						self.pub_dir_lse.publish(_msg_lse)
						rospy.loginfo_throttle(
							self.log_throttle_sec,
							"[wave][dir_lse] dir=%.2f° σ=%.2f° rss=%.3f n=%d span=%.0fs",
							_r["dir_deg"], _r["sigma_deg"], _r["rss_norm"],
							_r["n_samples"], _r["span_sec"])
				except Exception as _e:
					rospy.logwarn_throttle(self.log_throttle_sec,
										   "[wave][dir_lse] 估计失败: %s", _e)
		# R3.6：lse_spectrum 一体化（方向 + Hm0 + Tp + Tm01；解析归一）
		if self._lse_inline_fallback and self.lse_spec_enable and self._dir_lse_buf:
			if (self._last_lse_spec_time is None
					or (_t_lse_now - self._last_lse_spec_time) >= self.lse_spec_period):
				self._last_lse_spec_time = _t_lse_now
				try:
					from wave_reconstruction_method_lse_spec import estimate_lse_spectrum
					_smp = np.asarray(list(self._dir_lse_buf), dtype=np.float64)
					_r6 = estimate_lse_spectrum(
						_smp, window_sec=self.lse_spec_win_sec,
						decim_hz=self.lse_spec_decim_hz,
						fmin=self.lse_spec_fmin, fmax=self.lse_spec_fmax,
						taper=self.lse_spec_taper,
						rss_invalid=self.lse_spec_rss_invalid,
						dir_decim_hz=self.lse_spec_dir_decim_hz,
						dir_window_sec=self.lse_spec_dir_win_sec,
						tp_ratio=self.lse_spec_tp_ratio,
						band_halfwidth=self.lse_spec_band_halfwidth,
						band_adaptive=self.lse_spec_band_adaptive)
					if _r6["valid"]:
						_m6 = Float32MultiArray()
						_m6.layout.dim = [
							MultiArrayDimension(
								label="dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,rss_norm,n_samples,span_sec,tp_wind_a,tp_swell_a",
								size=10, stride=10)
						]
						_m6.data = [
							float(_r6["dir_deg"]), float(_r6["sigma_deg"]),
							float(_r6["hm0_m"]), float(_r6["tp_s"]),
							float(_r6["tm01_s"]), float(_r6["rss_norm"]),
							float(_r6["n_samples"]), float(_r6["span_sec"]),
							float(_r6["tp_wind_a"]), float(_r6["tp_swell_a"]),
						]
						self.pub_lse_spectrum.publish(_m6)
						# k 交叉校验（仅诊断）：Hm0_lse / Hm0_4σ
						_h4 = float(self._hs_4sigma_ref)
						if _h4 == _h4 and _h4 > 0.0 and _r6["hm0_m"] == _r6["hm0_m"]:
							_k = float(_r6["hm0_m"] / _h4)
							self._lse_k_buf.append(_k)
							while len(self._lse_k_buf) > 20:
								self._lse_k_buf.popleft()
							import numpy as _np
							self._lse_k_med = float(_np.median(list(self._lse_k_buf)))
							self.pub_lse_calib.publish(Float32(data=_k))
							if len(self._lse_k_buf) >= 5 and abs(self._lse_k_med - 1.0) > 0.10:
								rospy.logwarn_throttle(
									30.0,
									"[wave][lse_calib] k=%.3f 偏离 1 超过 10%%（中位 %.3f，%d 窗）",
									_k, self._lse_k_med, len(self._lse_k_buf))
						rospy.loginfo_throttle(
							self.log_throttle_sec,
							"[wave][lse_spec] θ=%.2f°±%.2f Hm0=%.2f Tp=%.2f Tm01=%.2f "
							"(Tp_sw=%.2f Tp_wd=%.2f) rss=%.3f n=%d%s",
							_r6["dir_deg"], _r6["sigma_deg"], _r6["hm0_m"],
							_r6["tp_s"], _r6["tm01_s"],
							_r6.get("tp_swell_s", float("nan")),
							_r6.get("tp_wind_s", float("nan")),
							_r6["rss_norm"], _r6["n_samples"],
							("  [Tp贴%s边已抑制, 原始=%.2fs]"
							 % (_r6["tp_edge"], _r6.get("tp_raw_s", float("nan")))
							 if _r6.get("tp_edge") else ""))
				except Exception as _e6:
					rospy.logwarn_throttle(self.log_throttle_sec,
										   "[wave][lse_spec] 估计失败: %s", _e6)
		if fill_ratio < self.grid_warn_min_fill:
			rospy.logwarn_throttle(
				self.log_throttle_sec,
				"[wave] 网格填充率偏低 fill=%.2f (res=%d used=%d/%d)",
				fill_ratio,
				res_work,
				used_pts,
				total_pts,
			)
		# D) 发布门限：填充率/均值/有效点不足则跳过或走 soft
		used_gate = used_pts if self.analyze_grid_enable else int(points_sigzc.shape[0])
		if not self.analyze_grid_enable:
			fill_ratio = 1.0
			mean_count = 999.0
		if (
			fill_ratio < self.publish_min_fill
			or mean_count < self.publish_min_mean
			or used_gate < self.publish_min_used
		):
			self.skip_publish_gate += 1
			if (
				self.publish_soft_enable
				and fill_ratio >= self.publish_soft_fill
				and mean_count >= self.publish_soft_mean
				and used_pts >= self.publish_soft_used
			):
				soft_mode = True
				rospy.logwarn_throttle(
					self.log_throttle_sec,
					"fill/mean/used 低于主门限，使用 soft 路径：fill=%.2f mean=%.2f used=%d (res=%d tot=%d)",
					fill_ratio,
					mean_count,
					used_pts,
					res_work,
					total_pts,
				)
			else:
				rospy.logwarn_throttle(
					self.log_throttle_sec,
					"填充率/均值/有效点过低，跳过发布：fill=%.2f mean=%.2f used=%d (res=%d tot=%d)",
					fill_ratio,
					mean_count,
					used_pts,
					res_work,
					total_pts,
				)
				self._publish_debug("publish_gate", fill_ratio, mean_count, used_pts, res_work, total_pts)
				return
		rospy.logdebug("[wave] 开始发布 mesh/spectrum/params，best_count=%d", count_best)
		if self.compute_wave_params and self.analyze_grid_enable:
			# E) 发布前对方向与周期进行平滑
			direction_deg = self._smooth_direction(direction_deg)
			# 浪向重定义：180°=迎浪(波从船艏来)，0°=随浪(波从船艉来/船尾→船艏)
			# 原始 FFT 方向中 0°=+X(船艏方向)，变换为 new = (old + 180) % 360
			direction_deg = (direction_deg + 180.0) % 360.0
			self.last_fft_direction_deg = direction_deg
			self.last_fft_param_time = stamp_best
			wave_period = self._smooth_scalar(wave_period, self.period_history, self.period_filter)
			wave_height = self._smooth_scalar(wave_height, self.height_post_history, self.height_post_filter)
			self.last_fft_height_m = wave_height
			self.last_fft_period_s = wave_period
			wave_height_spec = self._smooth_scalar(
				wave_height_spec, self.model_height_post_history, self.height_post_filter
			)
			# F) 发布基础波要素与方向谱
			# R3.4：grid_stats 的 total/used 改发每帧原始点数（面板"点云数量"口径）
			_gs_pub = (res_work, fill_ratio, mean_count, _area,
				   float(self._last_raw_frame_pts), float(self._last_raw_frame_pts))
			self.msg_pub.publish_basic(direction_deg, wave_height, wave_period, spectrum, _gs_pub)
			# F2) 发布基于波函数/谱能量的参数（dir, Hs, T）
			if self.publish_model_params:
				model_msg = Float32MultiArray()
				model_msg.layout.dim = [
					MultiArrayDimension(label="dir_deg,Hs_spec_m,period_s", size=3, stride=3)
				]
				model_msg.data = [direction_deg, wave_height_spec, wave_period]
				self.pub_params_model.publish(model_msg)
				self.last_model_param_time = stamp_best
			# G) 可选发布单一正弦模型参数/点云
			if self.publish_wave_model and self.analyze_grid_enable:
				self.visualizer.publish_wave_model(wave_height, peak_kx_cpm, peak_ky_cpm)
				if self.publish_wave_model_cloud:
					self.visualizer.publish_wave_model_cloud(
						peak_kx_cpm,
						peak_ky_cpm,
						wave_height,
						x_centers,
						y_centers,
						grid,
						stamp_best,
					)
		else:
			self.msg_pub.publish_basic(
				float("nan"),
				float("nan"),
				float("nan"),
				spectrum,
				grid_stats,
				include_params=False,
			)
		# H) 发布重构面（三角网格或稀疏点云）
		if self.publish_reconstructed_marker and self.analyze_grid_enable:
			self.visualizer.publish_surface_marker(grid, x_centers, y_centers, stamp_best)
		if self.publish_reconstructed_cloud and self.analyze_grid_enable:
			self.visualizer.publish_reconstructed_cloud(grid, x_centers, y_centers, stamp_best)
		# I) 发布网格统计
		# 已在 publish_basic 中发布
		# J) SIG：在 B 阶段更新
		_t_j = time.perf_counter()
		if self.sig_enable or self.sig_local_enable:
			allow_sig_pub = self._should_publish_period(self.last_sig_pub_time, self.sig_publish_period, stamp_best)
			empty = np.array([], dtype=float)
			self._update_and_publish_significant_wave_height(
				points_sigzc,
				empty,
				0.0,
				empty,
				empty,
				stamp_best,
				allow_sig_pub,
			)
			if allow_sig_pub:
				self.last_sig_pub_time = stamp_best
		_t_k = time.perf_counter()
		# K) ZC：在 B 阶段更新
		zc_ht = None
		if self.zc_enable:
			allow_zc_pub = self._should_publish_period(self.last_zc_pub_time, self.zc_publish_period, stamp_best)
			# 计算节流：300 s 窗统计量无需按分析帧率(≈3 Hz)重算。发布到期时
			# 强制更新，保证每次发布用的都是新鲜结果；否则复用上一次的值。
			zc_due = (allow_zc_pub or self.zc_update_period <= 0.0
					  or self._should_publish_period(self.last_zc_update_time,
												 self.zc_update_period, stamp_best))
			if zc_due:
				self.last_zc_update_time = stamp_best
			# 无论是否到期都调用：函数内部每周期都做帧累积（box_store / 探针滑窗），
			# compute_metrics=False 只跳过逐探针指标计算。
			_new_ht = self._update_and_publish_zero_crossing(
				points_sigzc, stamp_best, allow_zc_pub, compute_metrics=zc_due)
			if _new_ht is not None:
				self._zc_last_ht = _new_ht
			zc_ht = self._zc_last_ht
			if allow_zc_pub:
				self.last_zc_pub_time = stamp_best
		_t_k2 = time.perf_counter()
		# K2) 梯度帧浪向扫描：结构张量跨帧累加（300s 窗）
		self._update_grad_dir(grid, x_centers, y_centers, stamp_best,
											 points=points_sigzc)
		_t_k3 = time.perf_counter()
		rospy.loginfo_throttle(
			5.0,
			"[perf] analyze=%.1f total=%.1f | SIG=%.1f ZC=%.1f grad=%.1f ms",
			analyze_ms,
			total_ms,
			(_t_k - _t_j) * 1000.0,
			(_t_k2 - _t_k) * 1000.0,
			(_t_k3 - _t_k2) * 1000.0,
		)
		# K3) 全域探针网格集合谱：Hm0 / Tp
		self._update_probe_grid(points_sigzc, stamp_best)
		# L) 可选发布重构误差
		err_rmse = float("nan")
		err_mae = float("nan")
		err_med = float("nan")
		err_count = 0
		if self.publish_error:
			err_rmse, err_mae, err_med, err_count = self._compute_reconstruction_error(
				points_fft, grid, x_centers, y_centers
			)
			self.msg_pub.publish_error(err_rmse, err_mae, err_med, err_count)
			rospy.loginfo_throttle(
				5.0,
				"[wave][err] rmse=%.3f m, mae=%.3f m, med=%.3f m (n=%d)",
				err_rmse,
				err_mae,
				err_med,
				err_count,
			)
		if soft_mode:
			self.soft_published += 1
		# M) 发布 debug 统计
		self._publish_debug("ok_soft" if soft_mode else "ok", fill_ratio, mean_count, used_pts, res_work, total_pts)
		if self.fit_only_mode:
			rospy.loginfo(
				"[wave-fit] method=%s analyze=%.1fms total=%.1fms rmse=%.3f mae=%.3f med=%.3f n=%d (best=%d)",
				self.reconstruction_method,
				analyze_ms,
				total_ms,
				err_rmse,
				err_mae,
				err_med,
				err_count,
				count_best,
			)
		else:
			if zc_ht is not None:
				zc_h, zc_t = zc_ht
				rospy.loginfo(
					"[wave] FFT dir=%.1f deg H=%.2f m T=%.2f s | ZC Hs=%.2f m Tp=%.2f s (best=%d)",
					direction_deg,
					wave_height,
					wave_period,
					zc_h,
					zc_t,
					count_best,
				)
			else:
				rospy.loginfo(
					"[wave] FFT dir=%.1f deg H=%.2f m T=%.2f s (best=%d)",
					direction_deg,
					wave_height,
					wave_period,
					count_best,
				)
		snap = WaveSnapshot(
			stamp=stamp_best,
			fft_stamp=self.last_fft_param_time,
			sig_stamp=self.last_sig_param_time,
			zc_stamp=self.last_zc_param_time,
			model_stamp=self.last_model_param_time,
			rot_stamp=frame.meta.get("rot_time", rospy.Time(0)),
			image_stamp=frame.meta.get("image_time", rospy.Time(0)),
			dir_deg=float(self.last_fft_direction_deg),
			hs_sig=float(self.last_sig_hs_m),
			hs_h13=self._zc_hs_h13_sanitized(
			    float(self.zc_series.get("fused_h13", float("nan")))
			    if isinstance(self.zc_series, dict) else float("nan"),
			    int(self.zc_series.get("active_probe_waves", 0))
			    if isinstance(self.zc_series, dict) else 0,
			    float(self.last_sig_hs_m),
			),
			hm0_spec=float(self.zc_series.get("fused_hm0", float("nan"))) if isinstance(self.zc_series, dict) else float("nan"),
			tp_spec=float(self.zc_series.get("fused_tp_spec", float("nan"))) if isinstance(self.zc_series, dict) else float("nan"),
			tide_m=float(self._estimate_tide_level()),
			roll_deg=float(frame.rot[0]) if frame.rot.size >= 1 else float("nan"),
			pitch_deg=float(frame.rot[1]) if frame.rot.size >= 2 else float("nan"),
			yaw_deg=float(frame.rot[2]) if frame.rot.size >= 3 else float("nan"),
			image_name=str(frame.meta.get("image_name", "")),
			valid_probes=int(self.zc_series.get("valid_probe_count", 0)) if isinstance(self.zc_series, dict) else 0,
			a_sig_m=float(self.last_sig_a_m),
			n_probe=int(self.last_sig_n_probe),
			n_waves=int(self.zc_series.get("active_probe_waves", 0)) if isinstance(self.zc_series, dict) else 0,
			fft_height_m=float(self.last_fft_height_m),
			fft_period_s=float(self.last_fft_period_s),
			fill_ratio=float(self.last_fill_ratio) if hasattr(self, "last_fill_ratio") else float("nan"),
			heave_m=float(self.last_heave_m),
			tp_sig_s=float(self.last_tp_sig_s),
		)
		self._submit_snapshot_to_stage_c(snap)

	def _analyze_wave(
			self, points: np.ndarray,
			hs_reference: float = float("nan"),
	) -> Tuple[
		np.ndarray,
		np.ndarray,
		np.ndarray,
		np.ndarray,
		float,
		float,
		float,
		float,
		float,
		float,
		float,
		np.ndarray,
		np.ndarray,
		Tuple[int, float, float, float, int, int],
	]:
		"""网格化高度→FFT 低通→方向、波高、周期估计，含自适应分辨率与统计。"""
		return analyze_wave(
			points,
			self.grid_res,
			self.adaptive_grid,
			self.adaptive_min_fill,
			self.adaptive_min_mean,
			self.adaptive_min_res,
			self.adaptive_bbox,
			self.adaptive_bbox_low_quantiles,
			self.adaptive_bbox_min_coverage,
			self.adaptive_bbox_debug,
			self.min_bbox_area,
			self.cutoff,
			self.fft_filter,
			self.peak_use_lp,
			self.peak_min_k_ratio,
			self.peak_max_k_ratio,
			self.peak_use_weighted,
			self.peak_energy_ratio,
			self.clip_low,
			self.clip_high,
			self.method_detrend,
			self.wave_height_source,
			self.wave_height_blend,
			self.height_history,
			self.height_filter,
			self.reconstruction_method,
			self.grid_gaussian_kernel,
			self.grid_gaussian_sigma,
			self.mls_radius,
			self.mls_regularization,
			self.mls_batch_size,
			self.mls_poly_order,
			self.mls_min_points,
			self.spec_ls_regularization,
			self.spec_ls_max_points,
			self.spec_ls_k_batch_size,
			self.spec_ls_top_components,
			self.poisson_depth,
			self.poisson_scale,
			self.poisson_density_quantile,
			self.poisson_normal_radius,
			self.poisson_normal_nn,
			self.poisson_ray_margin,
			self.neural_hidden,
			self.neural_layers,
			self.neural_epochs,
			self.neural_batch,
			self.neural_lr,
			self.neural_l2,
			self.neural_train_points,
			self.compute_wave_params,
			hs_reference,
		)

	def _smooth_direction(self, deg: float) -> float:
		"""对方向做环向平滑（median/mean），输入为 0-360。"""
		if not np.isfinite(deg):
			return deg
		rad = np.deg2rad(deg)
		self.dir_history.append(rad)
		hist = np.array(self.dir_history, dtype=float)
		if self.dir_filter.lower() == "mean":
			c = np.mean(np.cos(hist))
			s = np.mean(np.sin(hist))
		else:
			# median on unit circle: 使用角度排序的中位
			ang = np.angle(np.exp(1j * hist))
			c = np.cos(ang)
			s = np.sin(ang)
			c = np.median(c)
			s = np.median(s)
		out = np.degrees(np.arctan2(s, c)) % 360.0
		return float(out)

	def _smooth_scalar(self, val: float, history: deque, mode: str = "median") -> float:
		if not np.isfinite(val):
			return val
		history.append(val)
		arr = np.array(history, dtype=float)
		if mode.lower() == "mean":
			return float(np.mean(arr))
		return float(np.median(arr))

	@staticmethod
	def _median_of_finite(values: np.ndarray) -> float:
		arr = np.asarray(values, dtype=float)
		arr = arr[np.isfinite(arr)]
		if arr.size <= 0:
			return float("nan")
		return float(np.median(arr))

	def _lse_points_budget(self) -> int:
		"""单帧参与 LSE 的点数预算。

		优先级：显式 ``lse_points_per_frame`` > ``min(lse_max_points_per_frame,
		lse_max_rows_total / 帧数上限)``。后者才是现场真正的约束：帧数上限由
		``_lse_keep_sec / _lse_decim_sec`` 決定（当前 130 s / 0.2 s ≈ 658 帧），
		乘上每帧点数就是缓冲行数，而行数直接决定 LSE 单次耗时。
		"""
		if self.lse_points_per_frame > 0:
			return int(self.lse_points_per_frame)
		hard = int(self.lse_max_points_per_frame)
		max_frames = max(1, int(getattr(self, "_lse_max_frames", 1)))
		rows_cap = int(getattr(self, "lse_max_rows_total", 0))
		if rows_cap > 0:
			by_rows = max(1, rows_cap // max_frames)
			hard = by_rows if hard <= 0 else min(hard, by_rows)
		return max(1, hard)

	def _lse_frame_points(self, points):
		"""LSE / dir_lse 的逐帧抽稀：每平方米点数口径 + 总行数预算封顶。

		覆盖面积口径（重要修正）：用 **1m² 格的实际占用数** 度量，而不是
		`ptp(x)*ptp(y)` 包围盒。原因：Livox 单帧是窄条扇面，原始点云
		x 跨 41 m、y 跨 9.7 m ⇒ 包围盒 400 m²，但 24000 点只落在 **72 个 1m² 格**
		（占用率 18%），补偿后 62.8 m² 包围盒 / 64 个占用格。包围盒把大片真空算进来，
		会把 64 m² 的真实覆盖虚报成 402 m²（10 点/m² 于是变成 4021 点/帧）。
		按占用格算：64 格 × 10 点/m² = **640 点/帧**，这才是“每帧每平方米 10 点”。

		再用 ``_lse_points_budget()``（总行数预算 ÷ 帧数上限）封顶：LSE 单次耗时
		由缓冲总行数决定，10 点/m² × 300 s 窗仍会超出预算。实际生效值见日志。

		Livox 单帧可达 2.4 万点；不抽稀时帧缓冲的行数上限会把时间窗压成单帧，
		`span_sec` 恒为 0，LSE 与 dir_lse 永不收敛（现场实测症状）。
		"""
		n = int(points.shape[0])
		if n <= 1 or points.ndim != 2 or points.shape[1] < 2:
			return points

		n_budget = int(self._lse_points_budget())
		n_density = n_budget
		dens = float(getattr(self, "lse_points_per_m2", 0.0))
		n_cell = 0
		bbox_m2 = 0.0
		if int(getattr(self, "lse_points_per_frame", 0)) <= 0 and dens > 0.0:
			xs = points[:, 0]
			ys = points[:, 1]
			ok = np.isfinite(xs) & np.isfinite(ys)
			if ok.any():
				xi = xs[ok]
				yi = ys[ok]
				# 真实覆盖面积 = 被占用的 1m² 格数（每格 1 m²）
				gi = np.floor(xi).astype(np.int64)
				gj = np.floor(yi).astype(np.int64)
				n_cell = int(np.unique(gi * 1_000_003 + gj).size)
				bbox_m2 = float(np.ptp(xi)) * float(np.ptp(yi))
				n_density = int(round(dens * float(n_cell)))
		# 密度目标与行数预算取小；两者任一为 0/无效时退回另一个
		if n_density <= 0:
			n_cap = n_budget
		elif n_budget <= 0:
			n_cap = n_density
		else:
			n_cap = min(n_density, n_budget)
		if n_cap <= 0:
			return points

		# 低频记录目标点数，便于现场核对“10 点/m²”的实际落值
		try:
			t_now = time.time()
			if t_now - float(getattr(self, "_lse_target_log_t", 0.0)) > 60.0:
				self._lse_target_log_t = t_now
				rospy.loginfo_throttle(
					60.0,
					"[lse][decim] pts=%d -> %d (占用格=%d m² -> %d点, 包围盒=%.0f m², rows_budget=%d)",
					n, int(n_cap), n_cell, int(n_density), bbox_m2, int(n_budget))
		except Exception:
			pass

		if n <= n_cap:
			return points
		step = int(np.ceil(n / float(n_cap)))
		return points[::step]

	def _analyze_wave_for_sig(
		self, points: np.ndarray
	) -> Tuple[np.ndarray, float, np.ndarray, np.ndarray]:
		"""为 SIG 生成网格与均值，不影响主 FFT 平滑历史。"""
		tmp_history: deque[float] = deque(maxlen=max(1, self.height_window))
		grid, _spectrum, _kx, _ky, _dir, _H, _Hspec, _T, _pkx, _pky, grid_mean, x_centers, y_centers, _stats = analyze_wave(
			points,
			self.grid_res,
			self.adaptive_grid,
			self.adaptive_min_fill,
			self.adaptive_min_mean,
			self.adaptive_min_res,
			self.adaptive_bbox,
			self.adaptive_bbox_low_quantiles,
			self.adaptive_bbox_min_coverage,
			self.adaptive_bbox_debug,
			self.min_bbox_area,
			self.cutoff,
			self.fft_filter,
			self.peak_use_lp,
			self.peak_min_k_ratio,
			self.peak_max_k_ratio,
			self.peak_use_weighted,
			self.peak_energy_ratio,
			self.clip_low,
			self.clip_high,
			self.method_detrend,
			self.wave_height_source,
			self.wave_height_blend,
			tmp_history,
			self.height_filter,
			self.reconstruction_method,
			self.grid_gaussian_kernel,
			self.grid_gaussian_sigma,
			self.mls_radius,
			self.mls_regularization,
			self.mls_batch_size,
			self.mls_poly_order,
			self.mls_min_points,
			self.spec_ls_regularization,
			self.spec_ls_max_points,
			self.spec_ls_k_batch_size,
			self.spec_ls_top_components,
			self.poisson_depth,
			self.poisson_scale,
			self.poisson_density_quantile,
			self.poisson_normal_radius,
			self.poisson_normal_nn,
			self.poisson_ray_margin,
			self.neural_hidden,
			self.neural_layers,
			self.neural_epochs,
			self.neural_batch,
			self.neural_lr,
			self.neural_l2,
			self.neural_train_points,
			True,
		)
		return grid, float(grid_mean), x_centers, y_centers

	def _compute_reconstruction_error(
		self, points: np.ndarray, grid: np.ndarray, x_centers: np.ndarray, y_centers: np.ndarray
	) -> Tuple[float, float, float, int]:
		"""逐点与网格插值对比，返回 RMSE/MAE/Median-Abs 和有效点数。"""
		return compute_reconstruction_error(points, grid, x_centers, y_centers)


	def _publish_debug(
		self, reason: str, fill_ratio: float, mean_count: float, used_points: int, res: int, total_points: int
	) -> None:
		_ = reason  # 保留字段，便于后续扩展文本原因
		self.last_fill_ratio = fill_ratio
		self.last_mean_count = mean_count
		self.last_used_points = used_points
		self.last_res = res
		self.last_total_points = total_points
		self.msg_pub.publish_debug(
			self.skip_x_empty,
			self.skip_prefilter_empty,
			self.skip_mad_empty,
			self.skip_min_points,
			self.skip_publish_gate,
			self.soft_published,
			fill_ratio,
			mean_count,
			used_points,
			res,
			total_points,
		)

	def _should_publish_period(
		self, last_time: rospy.Time, period_sec: float, stamp: Optional[rospy.Time]
	) -> bool:
		if period_sec <= 0.0:
			return True
		t_now = stamp if stamp is not None else rospy.Time.now()
		return (t_now - last_time).to_sec() >= period_sec

	def _publish_diagnostics(
		self, fill_ratio: float, mean_count: float, used_points: int, total_points: int
	) -> None:
		if self.pub_diagnostics is None:
			return
		used_ratio = float(used_points) / float(total_points) if total_points > 0 else 0.0
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="fill_ratio,mean_count,used_ratio", size=3, stride=3)
		]
		msg.data = [float(fill_ratio), float(mean_count), float(used_ratio)]
		self.pub_diagnostics.publish(msg)

	def _publish_reconstruction_timing(
		self,
		analyze_ms: float,
		total_ms: float,
		best_count: int,
		res: int,
		used_points: int,
		total_points: int,
	) -> None:
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(
				label="analyze_ms,total_ms,analyze_fps,total_fps,best_count,res,used_points,total_points",
				size=8,
				stride=8,
			)
		]
		analyze_fps = (1000.0 / analyze_ms) if np.isfinite(analyze_ms) and analyze_ms > 1e-9 else float("nan")
		total_fps = (1000.0 / total_ms) if np.isfinite(total_ms) and total_ms > 1e-9 else float("nan")
		msg.data = [
			float(analyze_ms),
			float(total_ms),
			float(analyze_fps),
			float(total_fps),
			float(best_count),
			float(res),
			float(used_points),
			float(total_points),
		]
		self.pub_timing.publish(msg)

	@staticmethod
	def _zc_hs_h13_sanitized(hs_h13: float, n_waves: int, hs_sig: float,
	                          ratio_limit: float = 3.0) -> float:
		"""
		对 ZC top-1/3 波高做两级保护后返回：
		  1. n_waves == 0 → nan（无有效零上跨计数，上包络校正无依据）
		  2. hs_h13 > ratio_limit × hs_sig（当 hs_sig ≥ 0.1m 时）→ nan
		     （ZC 远端探针常因姿态补偿残差产生远超 SIG 的异常值，
		      x=45m 处 1° 俯仰残差 ≈ 0.79m，可将波高放大数倍）
		"""
		if n_waves <= 0:
			return float("nan")
		if not np.isfinite(hs_h13):
			return float("nan")
		if np.isfinite(hs_sig) and hs_sig >= 0.1 and hs_h13 > ratio_limit * hs_sig:
			return float("nan")
		return float(hs_h13)

	@staticmethod
	def _tp_hs_bounds(hs_m: float,
	                  steep_max: float = 1.0 / 7.0,
	                  steep_min: float = 1.0 / 300.0,
	                  tp_abs_lo: float = 2.5,
	                  tp_abs_hi: float = 25.0) -> "tuple[float, float]":
		"""根据有义波高 Hs 与**波陡**推算谱峰周期 Tp 的物理合理区间。

		R6.33：上界从 ``steep_min=1/3000`` 收紧到 **1/300**（即 ``T ≤ 13.9√Hs``），
		因为实测证明原来的上界形同虚设，「低波高 + 十几秒」几乎全是**谱最低频
		格点被选中**的假峰，不是真实涌浪。依据（795 519 行真实 CSV，1 271 119
		个 (Hs,Tp) 样本）：

		  · 探针集合谱的 Tp 在 ``Hs<0.2 m`` 时 **43.2% 精确落在 k=16
		    (T=18.44 s)**，``Hs∈0.2~0.5`` 时 k=15/16 合计 **74.3%**；而
		    ``Hs≥1 m`` 时没有任何单格点超过 6.1% —— 真实涌浪的 Tp 不可能这样
		    钉在 ``1/(k·df)`` 的整数格上（df=1/295）。这是**谱分辨率/噪声底**
		    导致的低频堆积极值，不是物理峰。

		  · 分档 A/B（抑制率 / 其中落在最低频格点 k≤20 的比例 /
		    ``Hs≥1 m`` 抑制率）：

		    | steep_min | Tmax  | 抑制   | 落在低频格点 | Hs≥1m 抑制 |
		    |-----------|-------|--------|--------------|------------|
		    | 1/3000    | 43.8√Hs | 8.2%  | 79.9%        | 0.0%       |
		    | 1/1000    | 25.3√Hs | 33.9% | 72.4%        | 0.0%       |
		    | 1/400     | 16.0√Hs | 41.3% | 61.1%        | 0.2%       |
		    | **1/300** | **13.9√Hs** | **42.0%** | **60.5%** | **0.6%** |
		    | 1/200     | 11.3√Hs | 43.7% | 60.0%        | 2.3%       |

		    ⇒ 1/300 正处在「收益拐点」：再收紧到 1/200 只多抑制 1.7 pt，却让
		    ``Hs≥1 m`` 的抑制率从 0.6% 跳到 2.3%（开始误杀真实短周期大浪）。

		  · 物理含义：``S=1/300`` ⇒ ``Tp = 13.9√Hs`` ≈ **2.8×** Pierson-Moskowitz
		    充分成长海的 ``4.43√Hs``，即容许「比充分成长海平缓 8 倍」的涌浪，
		    对近岸测点已相当宽松；而 ``Ts=0.5 m ⇒ Tmax=9.8 s``，正好排除现场
		    观察到的「0.5 m 以下出现十几秒」。

		下界沿用近破碎判据 ``S ≤ 1/7`` ⇒ ``T ≥ 2.12√Hs``。
		有效范围再与绝对限制 ``[tp_abs_lo, tp_abs_hi]`` 求交。

		用法：若某 Tp 估计值超出此区间，视为无效（置 nan）。
		仅在 Hs 可信（hs_m ≥ 0.1 m）时生效；否则退化为绝对限制。
		"""
		if not (np.isfinite(hs_m) and hs_m >= 0.1):
			return (float(tp_abs_lo), float(tp_abs_hi))
		g = 9.80665
		_smax = max(float(steep_max), 1e-6)
		_smin = max(float(steep_min), 1e-9)
		# S = 2πH/(gT²) ⇒ T = sqrt(2πH/(gS))
		tp_lo_phys = math.sqrt(2.0 * math.pi * float(hs_m) / (g * _smax))
		tp_hi_phys = math.sqrt(2.0 * math.pi * float(hs_m) / (g * _smin))
		tp_lo = max(tp_lo_phys, float(tp_abs_lo))
		tp_hi = min(tp_hi_phys, float(tp_abs_hi))
		if tp_lo >= tp_hi:          # 极小 Hs 边界保护
			tp_hi = min(max(tp_lo * 2.0, float(tp_abs_lo) * 2.0), float(tp_abs_hi))
		return (float(tp_lo), float(tp_hi))

	def _estimate_tp_from_sig_hs(self) -> float:
		"""对 SIG Hs 时间序列做 rFFT，返回主周期（秒）；数据不足时返回 nan。"""
		if len(self._sig_hs_time_buf) < 20:
			return float("nan")
		times = np.array([t for t, _ in self._sig_hs_time_buf], dtype=np.float64)
		vals  = np.array([v for _, v in self._sig_hs_time_buf], dtype=np.float64)
		mask  = np.isfinite(vals) & (vals > 0.0)
		times, vals = times[mask], vals[mask]
		if len(times) < 20:
			return float("nan")
		t_span = times[-1] - times[0]
		if t_span < self._tp_sig_min_span_s:
			return float("nan")
		# 重采样到均匀时间间隔
		dt = float(np.median(np.diff(times)))
		if dt <= 0.0 or not np.isfinite(dt):
			return float("nan")
		t_uni = np.arange(times[0], times[-1], dt)
		if len(t_uni) < 8:
			return float("nan")
		v_uni = np.interp(t_uni, times, vals)
		v_uni -= np.mean(v_uni)
		# 汉宁窗 + rFFT
		window  = np.hanning(len(v_uni))
		fft_amp = np.abs(np.fft.rfft(v_uni * window))
		freqs   = np.fft.rfftfreq(len(v_uni), d=dt)
		# 物理波频段 [1/20 Hz, 1/2.5 Hz]
		f_lo, f_hi = 1.0 / 20.0, 1.0 / 2.5
		band = (freqs >= f_lo) & (freqs <= f_hi)
		if not np.any(band):
			return float("nan")
		f_peak = float(freqs[band][np.argmax(fft_amp[band])])
		if f_peak <= 0.0:
			return float("nan")
		return float(1.0 / f_peak)

	def _publish_hs_apod(
		self, points: np.ndarray, freqs: np.ndarray, spec: np.ndarray, span_sec: float = float("nan")
	) -> None:
		"""发布"单帧空间类"有义波高的修正值。

		修正两个相互独立的偏差：
		  1) 口径：SIG 的 2·A_sig（top-1/3 的 |η| 均值 ×2）在半正态下等于
		     0.7496·4σ，固有 −25 %。修正版直接取 **4σ**（SIG 同一幅值窗口的
		     sigma，零额外计算），口径偏差归零。
		  2) 孔径：单帧空间方差被有限窗几何性抑制，k_ap = σ_meas/σ_true < 1
		     （见 aperture_deconv_factor），除以 k_ap 还原。

		故 Hs_apod = 4·sigma_m / k_ap。孔径取**实际点云包围盒**（自适应，无需
		配置域尺寸）；波向取探针阵列测向（自适应基线，无 180° 歧义）。

		实测（第 2.6 轮 63 格，见 diag_aperture_deconv.py）：
		  空间 4σ 误差中位 −41.8 % → +1.2 %（|误差| 中位 1.4 %）
		  SIG     误差中位 −57.2 % → +0.8 %（|误差| 中位 1.6 %）
		"""
		if points is None or points.size == 0 or points.ndim != 2 or points.shape[1] < 2:
			return
		Lx = float(np.ptp(points[:, 0]))
		Ly = float(np.ptp(points[:, 1]))
		if not (np.isfinite(Lx) and np.isfinite(Ly)) or Lx <= 0.0 or Ly <= 0.0:
			return
		theta = float("nan")
		if isinstance(self.zc_series, dict):
			try:
				theta = float(self.zc_series.get("probe_dir_deg", float("nan")))
			except (TypeError, ValueError):
				theta = float("nan")
		if not np.isfinite(theta):
			return
		# 预热门控：探针序列未铺满窗口时集合谱尚未收敛（此时 k_ap 系统性偏低，
		# 会把偏置打进输出），直接不发布。
		if np.isfinite(span_sec):
			if span_sec < self.hs_apod_min_span_frac * float(self.zc_window_sec):
				return
		# 滚动谱平均（见 __init__ 说明）：把本帧谱压入缓冲，未填满最低帧数前不发布
		self._kap_spec_buf.append((np.asarray(freqs, dtype=float), np.asarray(spec, dtype=float)))
		if len(self._kap_spec_buf) < self.hs_apod_spec_min_fill:
			return
		# 各帧频率栅格可能因帧率量化而不同，统一插值到最新帧的栅格
		fr_last, _ = self._kap_spec_buf[-1]
		acc = np.zeros_like(fr_last)
		n_acc = 0
		for _f, _s in self._kap_spec_buf:
			if _f.size < 2 or _s.size != _f.size:
				continue
			acc += np.interp(fr_last, _f, _s) if _f.size != fr_last.size else _s
			n_acc += 1
		if n_acc < self.hs_apod_spec_min_fill:
			return
		spec_avg = acc / float(n_acc)
		from wave_reconstruction_method_probe_grid import aperture_deconv_factor
		k_ap = aperture_deconv_factor(
			fr_last, spec_avg, Lx, Ly, theta, self.hs_apod_f_min, self.hs_apod_f_max
		)
		if k_ap is None or not np.isfinite(k_ap) or k_ap <= 0.0:
			return
		k_ap_s = float(k_ap)
		sigma = float(self.last_sigma_m)
		if not np.isfinite(sigma) or sigma <= 0.0:
			return
		self.last_k_ap = k_ap_s
		hs_raw = 4.0 * sigma
		hs_apod = hs_raw / k_ap_s
		self.last_hs_apod_m = float(hs_apod)
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(
				label="Hs_apod_m,Hs_raw_m,k_ap,sigma_m,domain_x_m,domain_y_m",
				size=6, stride=6,
			)
		]
		msg.data = [hs_apod, hs_raw, k_ap_s, sigma, Lx, Ly]
		self.pub_params_hs_apod.publish(msg)
		rospy.loginfo_throttle(
			self.log_throttle_sec,
			"[wave][hs_apod] Hs=%.3f m (4sigma=%.3f, k_ap=%.3f [%d 帧谱平均], L=%.1fx%.1f m @ %.0f deg)",
			hs_apod, hs_raw, k_ap_s, n_acc, Lx, Ly, theta,
		)

	def _publish_zc_probe_diagnostics(self) -> None:
		if not isinstance(self.zc_series, dict):
			return
		idx = int(self.zc_series.get("active_probe_idx", -1))
		samples = int(self.zc_series.get("active_probe_samples", 0))
		probe_x = float(self.zc_series.get("active_probe_x", float("nan")))
		probe_y = float(self.zc_series.get("active_probe_y", float("nan")))
		valid_probes = int(self.zc_series.get("valid_probe_count", 0))
		n_waves = int(self.zc_series.get("active_probe_waves", 0))
		fused_h13 = float(self.zc_series.get("fused_h13", float("nan")))
		fused_hm0 = float(self.zc_series.get("fused_hm0", float("nan")))
		fused_tp_zc = float(self.zc_series.get("fused_tp_zc", float("nan")))
		fused_tp_spec = float(self.zc_series.get("fused_tp_spec", float("nan")))
		base_h13 = float(self.zc_series.get("height_fuse_base_h13", float("nan")))
		base_hm0 = float(self.zc_series.get("height_fuse_base_hm0", float("nan")))
		upper_h13 = float(self.zc_series.get("height_fuse_upper_h13", float("nan")))
		upper_hm0 = float(self.zc_series.get("height_fuse_upper_hm0", float("nan")))
		h_env_alpha = float(self.zc_series.get("height_fuse_alpha", float("nan")))
		probe_h13_sorted = list(self.zc_series.get("probe_h13_sorted", [float("nan")] * 5))
		probe_hm0_sorted = list(self.zc_series.get("probe_hm0_sorted", [float("nan")] * 5))
		while len(probe_h13_sorted) < 5:
			probe_h13_sorted.append(float("nan"))
		while len(probe_hm0_sorted) < 5:
			probe_hm0_sorted.append(float("nan"))
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(
				label="probe_x_m,probe_y_m,samples,probe_idx,valid_probes,n_waves,fused_h13_m,fused_hm0_spec_m,fused_tp_zc_s,fused_tp_spec_s,base_h13_m,base_hm0_spec_m,upper_env_h13_m,upper_env_hm0_spec_m,h_env_alpha,probe_h13_sorted_0,probe_h13_sorted_1,probe_h13_sorted_2,probe_h13_sorted_3,probe_h13_sorted_4,probe_hm0_sorted_0,probe_hm0_sorted_1,probe_hm0_sorted_2,probe_hm0_sorted_3,probe_hm0_sorted_4",
				size=25,
				stride=25,
			)
		]
		msg.data = [
			probe_x,
			probe_y,
			float(samples),
			float(idx),
			float(valid_probes),
			float(n_waves),
			fused_h13,
			fused_hm0,
			fused_tp_zc,
			fused_tp_spec,
			base_h13,
			base_hm0,
			upper_h13,
			upper_hm0,
			h_env_alpha,
			float(probe_h13_sorted[0]),
			float(probe_h13_sorted[1]),
			float(probe_h13_sorted[2]),
			float(probe_h13_sorted[3]),
			float(probe_h13_sorted[4]),
			float(probe_hm0_sorted[0]),
			float(probe_hm0_sorted[1]),
			float(probe_hm0_sorted[2]),
			float(probe_hm0_sorted[3]),
			float(probe_hm0_sorted[4]),
		]
		self.pub_zc_probe_diagnostics.publish(msg)



	def _should_save(self, stamp: rospy.Time) -> bool:
		if (stamp - self.last_save_time).to_sec() >= self.save_period:
			self.last_save_time = stamp
			return True
		return False


	def _update_and_publish_zero_crossing(
		self, points: np.ndarray, stamp: rospy.Time, publish: bool,
		compute_metrics: bool = True,
	):
		"""更新代表性水位时间序列并用零上跨法计算 Hs/Tp 后发布（基于原始点云）。

		``compute_metrics=False`` 时仍会执行帧累积（box_store / 探针序列滑窗），
		只跳过昂贵的逐探针指标计算与融合。
		"""
		result = update_and_publish_zero_crossing(
			points,
			stamp,
			self.method_detrend,
			self.zc_series,
			self.zc_series_mode,
			self.zc_probe_centers,
			self.zc_probe_radii,
			self.zc_probe_min_points,
			self.zc_probe_adaptive_enable,
			self.zc_use_peak_line,
			self.zc_line_axis,
			self.zc_window_sec,
			self.zc_min_period,
			self.zc_max_period,
			self.zc_smooth_window,
			self.zc_tp_mean_coeff,
			self.zc_min_waves,
			self.zc_min_waves_adaptive,
			self.zc_fusion_mode,
			self.zc_trim_ratio,
			self.zc_hs_median_window,
			self.zc_h_upper_env_enable,
			self.zc_h_upper_env_hm0_thresh,
			self.zc_h_upper_env_hm0_severe_thresh,
			self.zc_h_upper_env_top_ratio,
			self.zc_h_upper_env_blend_high,
			self.zc_h_upper_env_blend_severe,
			self.pub_params_zc,
			publish,
			pub_probe_dir=self.pub_probe_dir,
			zc_probe_dir_enable=self.zc_probe_dir_enable,
			zc_probe_dir_period=self.zc_probe_dir_period,
			zc_probe_dir_min_corr=self.zc_probe_dir_min_corr,
			zc_probe_dir_min_span_sec=self.zc_probe_dir_min_span_sec,
			zc_probe_grid_nx=self.zc_probe_grid_nx,
			zc_probe_grid_ny=self.zc_probe_grid_ny,
			zc_probe_partition=self.zc_probe_partition,
			zc_ensemble_enable=self.zc_ensemble_enable,
			zc_probe_spec_enable=self.zc_probe_spec_enable,
			zc_hm0_enable=self.zc_hm0_enable,
			zc_hs_ts_enable=self.zc_hs_ts_enable,
			zc_hs_ts_min_span_sec=self.zc_hs_ts_min_span_sec,
			zc_hs_ts_detrend=self.zc_hs_ts_detrend,
			pub_params_hs_ts=self.pub_params_hs_ts,
			pub_params_hs_zc_cal=self.pub_params_hs_zc_cal,
			zc_h13_c_int=self.zc_h13_c_int,
			zc_hs_tdsig_enable=self.hs_tdsig_enable,
			zc_hs_tdsig_top_frac=self.hs_tdsig_top_frac,
			pub_params_hs_tdsig=self.pub_params_hs_tdsig,
			zc_smooth_window_sec=self.zc_smooth_window_sec,
			zc_extrema_interp_enable=self.zc_extrema_interp_enable,
			zc_smooth_max_support_frac=self.zc_smooth_max_support_frac,
			zc_box_grid_enable=self.zc_box_grid_enable,
			zc_box_p_max=self.zc_box_p_max,
			zc_box_step_m=self.zc_box_step_m,
			zc_box_origin_x=self.zc_box_origin_x,
			zc_box_origin_y=self.zc_box_origin_y,
			zc_box_x_range=(self.zc_box_x_min, self.zc_box_x_max),
			zc_box_y_range=(self.zc_box_y_min, self.zc_box_y_max),
			zc_box_decim_sec=self.zc_box_decim_sec,
			zc_box_max_probes=self.zc_box_max_probes,
			zc_box_drop_after=self.zc_box_drop_after,
			compute_metrics=compute_metrics,
		)
		# R5.11：发布逐盒诊断（失败不影响主链路）；万格栅格必须截断消息体积
		if self.zc_box_grid_enable and isinstance(self.zc_series, dict):
			_store = self.zc_series.get("box_store")
			if _store is not None:
				try:
					_frozen = self.zc_series.get("box_keys")
					_keys, _deg = _store.fusion_set(
						max_boxes=self.zc_box_max_probes, frozen_keys=_frozen)
					self.pub_box_diag.publish(Float32MultiArray(
						data=build_box_diag_payload(
							_store, max_boxes=self.zc_box_max_probes)))
					self.pub_box_summary.publish(Float32MultiArray(
						data=build_box_summary(_store, _keys, _deg, self.zc_box_p_max)))
				except Exception:
					pass
		self._publish_zc_probe_diagnostics()
		if result is not None:
			self.last_zc_period_s = float(result[1])
			self.last_zc_param_time = stamp
		return result

	def _update_grad_dir(self, grid, x_centers, y_centers, stamp,
											 points=None) -> None:
		"""梯度结构张量跨帧累加浪向扫描，发布 /wave/grad_dir [dir_deg(0~
180), conf, n_frames, window_sec]。

		grad_dir_use_raw=True 时用原始点云逐点邻域平面拟合张量
		（_gradient_structure_tensor_raw），绕开插值网格（R2.8/2.9/2.10
		三轮浪向冻结的根源）；points 为当帧原始点云 Nx3+(x,y,z)。
		"""
		if not self.grad_dir_enable:
			return
		t_now = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else 0.0
		# 计算降频：窗口累加对帧率不敏感，按 grad_dir_min_interval_sec 跳帧以省 CPU
		if (self.grad_dir_min_interval_sec > 0.0
				and self._last_grad_tensor_time is not None
				and (t_now - self._last_grad_tensor_time) < self.grad_dir_min_interval_sec):
			return
		self._last_grad_tensor_time = t_now
		if self.grad_dir_use_raw and points is not None and len(points) >= 4:  # R3.4：门 32→4（4 点帧允许；原 ≥32）
			P = np.asarray(points, dtype=float)
			_n_raw = int(P.shape[0])
			_max_pts = int(self.grad_dir_max_points)
			if _max_pts > 0 and P.shape[0] > _max_pts:
				# 等间隔降采样：保空间均匀，避免 O(N²) 邻域计算（Livox 单帧 2.4 万点）
				_step = int(np.ceil(P.shape[0] / float(_max_pts)))
				P = P[::_step]
			_t_tensor = time.perf_counter()
			tensor = _gradient_structure_tensor_raw(
						P[:, 0], P[:, 1], P[:, 2], radius=self.grad_dir_nb_radius,
						min_nb=1,  # R3.4：4 点帧点饥饿极限（默认 5 每点邻居必死）
						max_neighbors=int(self.grad_dir_max_neighbors))
			rospy.loginfo_throttle(
				30.0,
				"[grad][perf] 输入 %d 点 -> 参与 %d 点，结构张量耗时 %.0f ms",
				_n_raw, int(P.shape[0]), (time.perf_counter() - _t_tensor) * 1000.0,
			)
		else:
			if grid is None or x_centers is None or len(x_centers) < 2 or len(y_centers) < 2:
				return
			dx = float(x_centers[1] - x_centers[0])
			dy = float(y_centers[1] - y_centers[0])
			tensor = _gradient_structure_tensor(np.asarray(grid, dtype=float), dx, dy)
		if tensor is None:
			return
		sxx, sxy, syy, _n = tensor
		self.grad_dir_history.append((t_now, sxx, sxy, syy))
		cut = t_now - max(30.0, self.grad_dir_window_sec)
		while self.grad_dir_history and self.grad_dir_history[0][0] < cut:
			self.grad_dir_history.popleft()
		if self.last_grad_dir_pub_time is not None and (t_now - self.last_grad_dir_pub_time) < self.grad_dir_period:
			return
		if len(self.grad_dir_history) < 5:
			return
		self.last_grad_dir_pub_time = t_now
		sxx_s = sum(e[1] for e in self.grad_dir_history)
		sxy_s = sum(e[2] for e in self.grad_dir_history)
		syy_s = sum(e[3] for e in self.grad_dir_history)
		tr = sxx_s + syy_s
		det = sxx_s * syy_s - sxy_s * sxy_s
		disc = max(0.0, tr * tr / 4.0 - det)
		lam_max = tr / 2.0 + math.sqrt(disc)
		lam_min = tr / 2.0 - math.sqrt(disc)
		if abs(sxy_s) > 1e-12:
			vx = lam_max - syy_s
			vy = sxy_s
		else:
			vx, vy = (1.0, 0.0) if sxx_s >= syy_s else (0.0, 1.0)
		dir_deg = math.degrees(math.atan2(vy, vx)) % 180.0  # 梯度无符号 → 波向线（0~180）
		conf = (lam_max - lam_min) / (lam_max + lam_min + 1e-12)
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="dir_deg_0_180,conf,n_frames,window_sec", size=4, stride=4)
		]
		msg.data = [float(dir_deg), float(conf), float(len(self.grad_dir_history)), float(self.grad_dir_window_sec)]
		self.pub_grad_dir.publish(msg)

	def _update_probe_grid(self, points, stamp) -> None:
		"""全域探针网格集合谱，发布 /wave/probe_grid_params 与 /wave/probe_grid_spectrum。

		ZC 启用时直接复用其全域探针序列（单一探针源）；否则退回本模块独立聚合。
		"""
		if not self.probe_grid_enable:
			return
		t_now = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else 0.0
		# R3.2 修复：采样每帧执行（原入口 5s 节流致每序列仅 ~60 样本 <
		# _probe_spectrum 的 64 门限 → used=1、谱统计失真）；谱计算仍由
		# update_probe_grid 内部 last_compute 按 probe_grid_period 节流
		series_list = None
		n_total = 0
		spec_diag = {}
		if self.zc_enable and isinstance(self.zc_series, dict):
			cand = self.zc_series.get("probe_series")
			if isinstance(cand, list) and len(cand) >= 1:  # R3.4：门 3→1（点饥饿极限定标，单探针允许；原 ≥3）
				series_list = cand
				n_total = len(cand)
		if series_list is not None:
			from wave_reconstruction_method_probe_grid import _probe_spectrum, mean_upcrossing_period
			_lns = [len(s) if s is not None else -1 for s in series_list]
			_spns = []
			for _s in series_list:
				try:
					_spns.append(round(_s[-1][0] - _s[0][0], 1) if len(_s) > 1 else 0.0)
				except Exception:
					_spns.append(-1)
			rospy.loginfo_throttle(10.0, "[r32diag] ZC序列 len=%s span=%s", _lns, _spns)

			# ── R6.29：优先复用 zc 模块已算好的集合谱（两者同源，只算一次）──
			# `pg_tp_spec_s` 与 `zc_tp_spec_s` 用的是**同一个** `_probe_spectrum()`
			# 和**同一份** probe_series，参数也一致，此前各调一次纯属浪费；
			# 且两次调用的 span 抖动会让频率网格变化 ⇒ 5% 样本 Tp 挪格
			# （最大差 16.7 s）的伪差。zc 按 1 Hz 更新、pg 按 20 s 节流，
			# 所以这里读到的缓存最多 1 s 旧。缓存过期时回退到自己计算。
			result = None
			_ens_cache = (self.zc_series.get("ensemble_spec")
			              if isinstance(self.zc_series, dict) else None)
			_ens_fresh = float(
				rospy.get_param("~probe_grid_ens_cache_fresh_sec", 10.0))
			if isinstance(_ens_cache, dict):
				_age = time.time() - float(_ens_cache.get("t", 0.0))
				_fr = _ens_cache.get("freqs")
				_Sp = _ens_cache.get("S")
				if (0.0 <= _age <= _ens_fresh
				        and _fr is not None and np.asarray(_fr).size >= 4
				        and _Sp is not None and np.asarray(_Sp).size >= 4):
					result = (float(_ens_cache["hm0"]), float(_ens_cache["tp"]),
					          int(_ens_cache["n_probes"]),
					          np.asarray(_fr), np.asarray(_Sp))
					spec_diag = {"level_mode": "reuse_zc_ensemble",
					             "cache_age_sec": float(_age)}
					rospy.loginfo_throttle(
						60.0,
						"[probe_grid] 复用 zc 集合谱缓存 (age=%.1fs tp=%.2fs) 跳过重算",
						_age, float(_ens_cache["tp"]))
			if result is None:
				# 段长：默认用 zc_window_sec；probe_grid_seg_sec>0 时显式覆盖
				_seg_sec = float(self.probe_grid_seg_sec)
				if _seg_sec <= 0.0:
					_seg_sec = max(5.0, float(self.zc_window_sec)) - 5.0
				rospy.loginfo_throttle(
					30.0, "[probe_grid] seg_sec=%.0f seg_min=%.0fs max_span=%.1fs",
					_seg_sec, 0.70 * _seg_sec, max(_spns) if _spns else 0.0)
				result = _probe_spectrum(
					series_list,
					self.zc_min_period,
					self.zc_max_period,
					seg_sec=_seg_sec,
					window=self.probe_grid_spec_window,
					n_tapers=self.probe_grid_spec_tapers,
					level_mode=self.probe_grid_spec_level_mode,
					diag=spec_diag,
				)
			tm = mean_upcrossing_period(series_list, self.zc_min_period, self.zc_max_period)
		else:
			result = update_probe_grid(
				points,
				stamp,
				self.probe_grid_state,
				nx=self.probe_grid_nx,
				ny=self.probe_grid_ny,
				radius_m=self.probe_grid_radius_m,
				min_points=self.probe_grid_min_points,
				series_mode=self.probe_grid_series_mode,
				window_sec=self.probe_grid_window_sec,
				compute_period=self.probe_grid_period,
				min_period=self.zc_min_period,
				max_period=self.zc_max_period,
				spec_window=self.probe_grid_spec_window,
				spec_tapers=self.probe_grid_spec_tapers,
				spec_level_mode=self.probe_grid_spec_level_mode,
			)
			tm = None
			if isinstance(self.probe_grid_state, dict):
				_cand = self.probe_grid_state.get("series")
				if isinstance(_cand, list):
					from wave_reconstruction_method_probe_grid import mean_upcrossing_period
					tm = mean_upcrossing_period(_cand, self.zc_min_period, self.zc_max_period)
					n_total = len(_cand)
		self.last_probe_grid_compute = t_now
		if result is None:
			return
		if spec_diag:
			# 谱能量采集率：原始谱 Hm0 / 方差锚定 Hm0。稳态应 ≈1；
			# 持续 <0.95 说明谱链路丢能量（段数少/窗过强/缓存未收敛），可直接作健康指标
			rospy.loginfo_throttle(
				20.0,
				"[PROBESPEC] level=%s hm0=%.3f spec_raw=%.3f var_raw=%.3f cap=%.3f "
				"n_periodogram=%d n_probes_spec=%d n_probes_energy=%d seg=%.0fs",
				str(spec_diag.get("level_mode")),
				float(result[0]),
				float(spec_diag.get("hm0_spec_raw", float("nan"))),
				float(spec_diag.get("hm0_var_raw", float("nan"))),
				float(spec_diag.get("capture_ratio", float("nan"))),
				int(spec_diag.get("n_periodograms", 0)),
				int(spec_diag.get("n_probes_spec", 0)),
				int(spec_diag.get("n_probes_energy", 0)),
				float(spec_diag.get("seg_sec", 0.0)),
			)
		hm0, tp, n_used, freqs, spec = result
		# ── R6.33：探针集合谱 Tp 的**波陡门控** ──
		# 与 LSE / UDP 侧同一套判据（`_tp_hs_bounds`）。此前注释写着
		# 「集合谱无 tp_edge 门控，贴边值由下游波陡判据兜底」，但下游
		# steep_min=1/3000 形同虚设，导致 Hs<0.2 m 时 43.2% 的 Tp 精确落在
		# 谱最低频格点 k=16（18.44 s）。这里在**发布前**就用 Hm0 判一次，
		# 使 CSV 的 pg_tp_spec_s 与 UDP 看到的是同一套干净值。
		# 用 Hm0 而非外部 Hs：Hm0 与 Tp 同源、同窗口、同批探针，自洽性最好。
		if (np.isfinite(tp) and tp > 0.0 and np.isfinite(hm0) and hm0 >= 0.1):
			_tp_lo_pg, _tp_hi_pg = self._tp_hs_bounds(float(hm0))
			if not (_tp_lo_pg <= tp <= _tp_hi_pg):
				rospy.loginfo_throttle(
					60.0,
					"[wave][probe_grid] Tp=%.2fs 超出波陡区间 [%.2f,%.2f]"
					"（Hm0=%.3fm）已抑制",
					float(tp), _tp_lo_pg, _tp_hi_pg, float(hm0))
				tp = float("nan")
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="Hm0_m,Tp_spec_s,Tm_zc_s,n_probes_used,n_probes_total", size=5, stride=5)
		]
		msg.data = [float(hm0), float(tp), float(tm) if tm is not None else float("nan"), float(n_used), float(n_total)]
		self.pub_probe_grid_params.publish(msg)
		# ★ 谱未成形时（如自适应段长不足 / 缓存未满）**只发布能量口径**，
		#   跳过全部谱话题（空数组会让下游绘制与 Tm01 计算出错）。
		if freqs is None or np.asarray(freqs).size < 4 or spec is None \
				or np.asarray(spec).size < 4:
			if spec_diag:
				_msg_sd0 = Float32MultiArray()
				_msg_sd0.layout.dim = [
					MultiArrayDimension(
						label="Hm0_m,Hm0_spec_raw_m,capture_ratio,n_periodogram,n_probes_spec,seg_sec",
						size=6, stride=6,
					)
				]
				_msg_sd0.data = [
					float(hm0), float("nan"), float("nan"), 0.0,
					float(n_used), float("nan"),
				]
				if not hasattr(self, "pub_probe_spec_diag") or self.pub_probe_spec_diag is None:
					self.pub_probe_spec_diag = rospy.Publisher(
						"/wave/probe_spec_diag", Float32MultiArray, queue_size=2
					)
				self.pub_probe_spec_diag.publish(_msg_sd0)
			return
		# R3.2：谱平均周期 Tm01 = m0/m1（Foxglove 周期面板/口径补全），独立小话题不动既有 schema
		df_spec = float(freqs[1] - freqs[0]) if freqs.size > 1 else 1e-3
		m0_all = float(np.sum(spec) * df_spec)
		m1_all = float(np.sum(freqs * spec) * df_spec)
		tm01_val = (m0_all / m1_all) if m1_all > 1e-12 else float("nan")
		if not hasattr(self, "pub_probe_grid_tm01") or self.pub_probe_grid_tm01 is None:
			from std_msgs.msg import Float32 as _Float32
			self.pub_probe_grid_tm01 = rospy.Publisher(
				"/wave/probe_grid_tm01", _Float32, queue_size=2)
		self.pub_probe_grid_tm01.publish(Float32(data=float(tm01_val)))
		# R3.11：逐帧明细诊断（盒内点数/z 均值/z std——能量采集异常定位）
		_fd = self.zc_series.get("frame_detail") if isinstance(self.zc_series, dict) else None
		rospy.loginfo_throttle(5.0, "[box_diag] frame_detail len=%s", len(_fd) if _fd else "NONE")
		open("/tmp/boxdiag_debug.txt", "a").write("hit\n")
		if _fd:
			_tail = _fd[-20:]
			_msg_d = Float32MultiArray()
			_msg_d.layout.dim = [
				MultiArrayDimension(label="t,probe_idx,n_pts,z_mean,z_std", size=5, stride=5)
			]
			_flat = []
			for _rec in _tail:
				_flat += [float(v) for v in _rec]
			_msg_d.data = _flat
			if not hasattr(self, "pub_probe_box_diag") or self.pub_probe_box_diag is None:
				self.pub_probe_box_diag = rospy.Publisher(
					"/wave/probe_box_diag", Float32MultiArray, queue_size=2)
			self.pub_probe_box_diag.publish(_msg_d)
		msg_sp = Float32MultiArray()
		nf = int(freqs.size)
		msg_sp.layout.dim = [
			MultiArrayDimension(label="freq_hz_then_S,n", size=nf, stride=nf),
			MultiArrayDimension(label="S_m2s", size=nf, stride=nf),
		]
		msg_sp.data = [float(v) for v in freqs] + [float(v) for v in spec]
		self.pub_probe_grid_spectrum.publish(msg_sp)
		# R5.0：集合谱估计器诊断（单趟实验即可对 variance / spectral 两口径做同源 A/B）
		# [Hm0_pub, Hm0_spec_raw, capture_ratio, n_periodogram, n_probes_spec, seg_sec]
		#   Hm0_pub      = 发布口径（默认 variance = 4·√(跨探针方差中位数)）
		#   Hm0_spec_raw = 原始谱积分口径（= 旧行为，用于对照与回归）
		#   capture_ratio= Hm0_spec_raw / Hm0_pub，谱链路采能率（稳态≈1）
		if spec_diag:
			_msg_sd = Float32MultiArray()
			_msg_sd.layout.dim = [
				MultiArrayDimension(
					label="Hm0_m,Hm0_spec_raw_m,capture_ratio,n_periodogram,n_probes_spec,seg_sec",
					size=6,
					stride=6,
				)
			]
			_msg_sd.data = [
				float(hm0),
				float(spec_diag.get("hm0_spec_raw", float("nan"))),
				float(spec_diag.get("capture_ratio", float("nan"))),
				float(spec_diag.get("n_periodograms", 0)),
				float(spec_diag.get("n_probes_spec", 0)),
				float(spec_diag.get("seg_sec", 0.0)),
			]
			if not hasattr(self, "pub_probe_spec_diag") or self.pub_probe_spec_diag is None:
				self.pub_probe_spec_diag = rospy.Publisher(
					"/wave/probe_spec_diag", Float32MultiArray, queue_size=2
				)
			self.pub_probe_spec_diag.publish(_msg_sd)
		msg_psd = Float32MultiArray()
		# R3.4：面板显示裁剪 0–0.5 Hz——10 Hz 满采样下 n_seg=1200 → 601 bin（到 5 Hz），
		# 波峰只占 x 轴左缘 3%，线性坐标视觉上"无数据"；裁剪后波峰占 10–26%
		_sel_psd = freqs <= 0.5
		_f_p = freqs[_sel_psd]
		_s_p = spec[_sel_psd]
		nf_p = int(_f_p.size) if _f_p.size > 0 else int(freqs.size)
		_df_p = float(_f_p[1] - _f_p[0]) if _f_p.size > 1 else 1.0 / 120.0
		msg_psd.layout.dim = [
			MultiArrayDimension(label="S_m2s,df_hz=%g" % _df_p, size=nf_p, stride=nf_p)
		]
		msg_psd.data = [float(v) for v in (_s_p if _s_p.size > 0 else spec)]
		self.pub_probe_grid_spec_psd.publish(msg_psd)
		# R3.6：归一化谱（面板显示用）——两个独立问题导致"看起来没数据"：
		#   ① 原始 PSD 峰/底差 4 个数量级，线性 Y 轴把谱形压平 → 取 S/S_max；
		#   ② 面板按 **bin 序号** 作 x 轴，0–0.5 Hz 共 61 bin 时 Tp=22.7 s 的涌峰
		#      (0.044 Hz, bin 5) 只落在左缘 8%，视觉上仍是一根贴轴竖线
		#      → 显示带再收到 0–0.20 Hz（25 bin），涌峰 21%、风浪峰(0.11 Hz) 54%。
		# 仅显示用途，不参与任何指标计算（Hm0/Tp/Tm 走全带 _probe_spectrum）。
		if self.pub_probe_grid_spec_norm is not None:
			_sel_n = freqs <= 0.20
			_f_n = freqs[_sel_n]
			_s_n = spec[_sel_n]
			if _s_n.size == 0:
				_f_n, _s_n = freqs, spec
			nf_n = int(_f_n.size)
			_df_n = float(_f_n[1] - _f_n[0]) if _f_n.size > 1 else 1.0 / 120.0
			_sn_max = float(np.max(_s_n)) if _s_n.size > 0 else 0.0
			if _sn_max > 1e-30:
				msg_norm = Float32MultiArray()
				msg_norm.layout.dim = [
					MultiArrayDimension(
						label="S_over_Smax,f0_hz=%g,df_hz=%g,n=%d"
						% (float(_f_n[0]), _df_n, nf_n),
						size=nf_n, stride=nf_n)
				]
				msg_norm.data = [float(v / _sn_max) for v in _s_n]
				self.pub_probe_grid_spec_norm.publish(msg_norm)
		# 孔径反卷积：用本帧集合谱 + 最新测向 + 实际点云包围盒反解 k_ap，
		# 修正"单帧空间类"估计量（空间 4σ / SIG）的几何性低估。
		if self.hs_apod_enable and self.pub_params_hs_apod is not None:
			# 探针序列实际跨度（中位）：集合谱收敛的必要条件 → 预热门控
			_span = float("nan")
			if isinstance(series_list, list) and series_list:
				_sp = [float(s[-1][0]) - float(s[0][0]) for s in series_list if s and len(s) >= 2]
				if _sp:
					_span = float(np.median(_sp))
			self._publish_hs_apod(points, freqs, spec, _span)
		if self.tp_dual_enable:
			from wave_reconstruction_method_probe_grid import band_peaks, spectral_peaks
			# 分带界：显式参数优先；否则按两主峰谷底自动分带
			_p_min = self.tp_dual_min_period if self.tp_dual_min_period > 0.0 else self.zc_min_period
			_p_max = self.tp_dual_max_period if self.tp_dual_max_period > 0.0 else self.zc_max_period
			_bp = band_peaks(
				freqs, spec, _p_min, _p_max,
				split_period=(self.tp_dual_split_period if self.tp_dual_split_period > 0.0 else None),
			)
			if _bp is not None:
				_two = spectral_peaks(freqs, spec, _p_min, _p_max, n_peaks=2)
				_valley = float(_two["valley_ratio"]) if _two is not None else float("nan")
				_npk = int(_two["n_peaks"]) if _two is not None else 0
				msg_td = Float32MultiArray()
				msg_td.layout.dim = [
					MultiArrayDimension(
						label="Tp_wind_s,Tp_swell_s,split_period_s,valley_ratio,n_peaks,auto_split",
						size=6, stride=6,
					)
				]
				msg_td.data = [
					float(_bp["tp_wind"]), float(_bp["tp_swell"]),
					float(_bp["split_period"]), _valley, float(_npk),
					1.0 if _bp["auto_split"] else 0.0,
				]
				self.pub_params_tp_dual.publish(msg_td)
				rospy.loginfo_throttle(
					self.log_throttle_sec,
					"[wave][tp_dual] Tp_wind=%.2f s Tp_swell=%.2f s split=%.2f s valley=%.3f peaks=%d",
					_bp["tp_wind"], _bp["tp_swell"], _bp["split_period"], _valley, _npk,
				)
		rospy.loginfo_throttle(
			self.log_throttle_sec,
			"[wave][probe_grid] Hm0=%.3f m Tp=%.2f s Tm=%.2f s probes=%d/%d",
			hm0,
			tp,
			tm if tm is not None else float("nan"),
			n_used,
			n_total,
		)

	def _update_and_publish_significant_wave_height(
		self,
		points: np.ndarray,
		grid: np.ndarray,
		grid_mean: float,
		x_centers: np.ndarray,
		y_centers: np.ndarray,
		stamp: rospy.Time,
		publish: bool,
	) -> None:
		self.sig_probes, self.tide_series, self.amp_series, hs_sig, a_sig, n_probe, hs_std, sigma = update_and_publish_significant_wave_height(
			points,
			grid,
			grid_mean,
			x_centers,
			y_centers,
			stamp,
			self.sig_probes,
			self.tide_series,
			self.amp_series,
			self.sig_probe_mode,
			self.sig_probe_step,
			self.sig_voxel_size,
			self.sig_max_probes,
			self.sig_probe_use_grid,
			self.sig_probe_use_gaussian,
			self.sig_fusion_mode,
			self.sig_fusion_weight,
			self.sig_probe_radius,
			self.sig_probe_sigma,
			self.sig_probe_min_points,
			self.sig_clip_low,
			self.sig_clip_high,
			self.sig_frame_stat,
			self.sig_trim_ratio,
			self.sig_outlier_method,
			self.sig_outlier_k,
			self.sig_top_fraction,
			self.tide_window_sec,
			self.sig_window_sec,
			self.pub_params_sig,
			publish,
			tide_min_points=self.tide_min_points,
			tide_max_z_std=self.tide_max_z_std,
			pub_params_hs_std=self.pub_params_hs_std,
			hs_std_clip_sigma=self.hs_std_clip_sigma,
			sig_max_samples_per_frame=self.sig_max_samples_per_frame,
		)
		if hs_sig is not None:
			self.last_sig_hs_m = float(hs_sig)
			self.last_sig_param_time = stamp
			# 追加到 Hs 时序缓冲，并按节流周期更新 rFFT Tp 估算
			_t_s = stamp.to_sec() if hasattr(stamp, "to_sec") else float(stamp)
			self._sig_hs_time_buf.append((_t_s, float(hs_sig)))
			self._tp_sig_update_counter += 1
			if self._tp_sig_update_counter >= self._tp_sig_update_every:
				self._tp_sig_update_counter = 0
				self.last_tp_sig_s = self._estimate_tp_from_sig_hs()
		if a_sig is not None:
			self.last_sig_a_m = float(a_sig)
			self.last_sig_n_probe = int(n_probe) if n_probe is not None else 0
		if hs_std is not None:
			self.last_hs_std_m = float(hs_std)
		if sigma is not None:
			self.last_sigma_m = float(sigma)
		if self.sig_local_enable:
			self.sig_local_state, hs_sig_local = update_and_publish_local_significant_wave_height(
				points,
				stamp,
				self.sig_local_state,
				self.sig_local_n_bands,
				self.sig_local_band_min_points,
				self.sig_local_frame_min_points,
				self.sig_local_series_min_frames,
				self.sig_local_top_fraction,
				self.sig_local_front_band_correct_enable,
				self.sig_local_front_band_count,
				self.sig_local_front_band_recent_amp_min,
				self.sig_local_front_band_count_beta,
				self.sig_local_front_band_count_gain_max,
				self.sig_local_front_band_lift_alpha,
				self.sig_local_band_x_min,
				self.sig_local_band_x_max,
				self.sig_local_expected_band_weights,
				self.sig_local_expected_band_online_freeze_window_sec,
				self.sig_local_expected_band_online_freeze_std_thresh,
				self.sig_local_expected_band_online_freeze_drift_thresh,
				self.sig_local_expected_band_online_unfreeze_window_sec,
				self.sig_local_expected_band_online_unfreeze_drift_thresh,
				self.sig_local_expected_band_online_window_sec,
				self.tide_window_sec,
				self.sig_window_sec,
				self.pub_params_sig_local,
				self.pub_sig_local_diagnostics,
				publish,
			)
			if hs_sig_local is not None:
				self.last_sig_local_hs_m = float(hs_sig_local)
				self.last_sig_local_param_time = stamp

	def _try_send_udp_from_snapshot(self, force: bool = False) -> None:
		if (not self.udp_enable) or (self.latest_snapshot is None):
			return
		snap = self.latest_snapshot
		if (not force) and (not self._should_publish_period(self.last_udp_send_time, self.udp_send_period, rospy.Time.now())):
			return

		# UDP 有义波高固定采用 SIG 法（时域统计），不使用 ZC 融合值
		# R6.26：Hs = 5 个波高口径（4σ / SIG / ZC-Hm0 / 探针谱-Hm0 / LSE-Hm0）
		# 的中位数；融合失败（各口径都无新鲜值）时回退到旧的 snap.hs_sig。
		_hs_fused = self._fuse_hs_from_calibers()
		hs_udp = (_hs_fused if np.isfinite(_hs_fused) else float(snap.hs_sig))
		# R6.27：UDP 的 Tp **只用探针谱集合谱峰**（`snap.tp_spec` = `fused_tp_spec`）。
		# 已删除另外两个候选来源，理由：
		#   · `snap.fft_period_s`：空间 2D-FFT 谱峰，受 `analyze_grid_enable`
		#     控制，该参数默认 False（现行方案走探针/LSE，不用 FFT 网格）
		#     ⇒ 恒为 NaN，永远不可能提供值，纯属死代码。
		#   · `snap.tp_sig_s`：对 **SIG Hs 时间序列**做 rFFT 得到的主周期，
		#     它测的是**波高包络的起伏周期**（群波节拍），不是波面周期；
		#     群周期通常比谱峰周期长 1.2~2 倍，混进 Tp 会让输出系统性偏长。
		# 保留其字段定义仅供 metrics CSV 诊断，但**不再参与 UDP 决策**。
		any_current_valid = (np.isfinite(snap.tp_spec)
		                     or np.isfinite(hs_udp) or np.isfinite(snap.dir_deg))
		if not any_current_valid:
			return
		tp_spec = snap.tp_spec      # 探针谱集合谱峰（Hann+rFFT，跨探针×跨段平均）
		# 波陡判据（R6.27 由 9.5√Hs 改为深水色散形式，见 _tp_hs_bounds 注释）
		_tp_lo, _tp_hi = self._tp_hs_bounds(hs_udp)
		if np.isfinite(tp_spec) and not (_tp_lo <= tp_spec <= _tp_hi):
			rospy.loginfo_throttle(
				60.0,
				"[UDP] Tp=%.2fs 超出波陡区间 [%.2f, %.2f]（Hs=%.2fm）已丢弃",
				tp_spec, _tp_lo, _tp_hi, hs_udp)
			tp_spec = float("nan")
		tp_send = float(self.last_udp_tp_s)  # 默认 hold
		if np.isfinite(tp_spec):
			tp_send = float(tp_spec)
		# Bretschneider 兜底：三路 Tp 全无有效值且无历史 hold 时，用经验公式 Tp≈4.43√Hs 估算
		# 适用于节点刚启动 / ZC 窗口未满 / FFT 密度不足的过渡期，避免 tp_s 输出 0.0
		if not np.isfinite(tp_send) and np.isfinite(hs_udp) and hs_udp >= 0.1:
			_tp_brett = 4.43 * math.sqrt(float(hs_udp))
			_b_lo, _b_hi = self._tp_hs_bounds(hs_udp)
			tp_send = max(_b_lo, min(_b_hi, float(_tp_brett)))
			rospy.logwarn_throttle(
				60.0,
				"[UDP] 三路Tp全无有效值，Bretschneider兜底: Tp=%.2fs (Hs=%.2fm, 区间[%.2f,%.2f]s)",
				tp_send, hs_udp, _b_lo, _b_hi,
			)
		hs_send  = hs_udp        if np.isfinite(hs_udp)        else float(self.last_udp_hs_m)
		# Hs 上限保护：超过物理极限（20m）则视为噪点驱动，强制置为回退值并记录警告
		if np.isfinite(hs_send) and hs_send > self.hs_max_m:
			rospy.logwarn_throttle(
				10.0,
				"[UDP] Hs=%.2fm 超过上限 %.1fm，噪点驱动，强制置为 %.2fm（请检查点云质量）",
				hs_send, self.hs_max_m, self.hs_noise_fallback_m,
			)
			hs_send = self.hs_noise_fallback_m
			if np.isfinite(hs_udp):
				hs_udp = self.hs_noise_fallback_m
			# Tp 也随 Hs 回退值重算：原 Tp 是基于噪点虚高 Hs 的估计，已无物理意义
			_tp_lo_fb, _tp_hi_fb = self._tp_hs_bounds(self.hs_noise_fallback_m)
			_tp_brett_fb = 4.43 * math.sqrt(float(self.hs_noise_fallback_m))
			tp_send = max(_tp_lo_fb, min(_tp_hi_fb, _tp_brett_fb))
			rospy.logwarn_throttle(
				10.0,
				"[UDP] Tp 随 Hs 回退重算：Bretschneider Tp=%.2fs (Hs=%.2fm, 区间[%.2f,%.2f]s)",
				tp_send, self.hs_noise_fallback_m, _tp_lo_fb, _tp_hi_fb,
			)
		# Hs 噪点可疑性检查：>5m 时评估是否可信（仅在无有效点云输入时强烈可疑）
		if np.isfinite(hs_send) and hs_send > self.hs_noise_suspect_m:
			_n_stage_b = getattr(self, '_last_stage_b_n', 0)
			if _n_stage_b < self.hs_noise_suspect_min_points:
				rospy.logwarn_throttle(
					10.0,
					"[UDP] Hs=%.2fm > %.1fm 可疑：stage_b 有效点数 %d < 阈值 %d，"
					"当前值可能由噪点驱动，建议检查点云质量",
					hs_send, self.hs_noise_suspect_m, _n_stage_b, self.hs_noise_suspect_min_points,
				)
			else:
				rospy.loginfo_throttle(
					30.0,
					"[UDP] Hs=%.2fm > %.1fm（大浪预警）：stage_b 有效点数 %d，数据可信",
					hs_send, self.hs_noise_suspect_m, _n_stage_b,
				)
		# FFT-H SNR 门限：FFT 波高过低时方向纯噪声，不写入方向缓冲
		_fft_h_ok = np.isfinite(snap.fft_height_m) and snap.fft_height_m >= self.fft_dir_snr_min_h
		# R6.26：浪向 = 3 个口径（lse / probe / grad）的圆形中位数，已转成
		# 「来源方向」（迎浪 180°、随浪 0°）。不再依赖已停用的 FFT 网格路径
		# snap.dir_deg（analyze_grid_enable 默认 False ⇒ 它恒为 0，导致 UDP
		# 方向恒发 000）。_fft_h_ok 保留仅作旧路径的诊断。
		_dir_fused = self._fuse_dir_from_calibers()
		dir_raw = (_dir_fused if np.isfinite(_dir_fused)
		           else (snap.dir_deg if (np.isfinite(snap.dir_deg) and _fft_h_ok)
		                 else float("nan")))
		# ① 方向 180° 二义性修正：写入缓存前，若新值与当前运行平均相差 >135°，则翻转 180° 再写入
		# 这来自 FFT 波向的 180° 指向模糊性（波来自 90° 与波来自 270° 在功率谱上全同）
		if np.isfinite(dir_raw) and self._udp_dir_buf:
			_buf_angles = np.deg2rad(list(self._udp_dir_buf))
			_running_mean_rad = np.arctan2(np.mean(np.sin(_buf_angles)), np.mean(np.cos(_buf_angles)))
			_running_mean_deg = float(np.rad2deg(_running_mean_rad) % 360.0)
			_diff = ((dir_raw - _running_mean_deg + 180.0) % 360.0) - 180.0
			if abs(_diff) > 135.0:
				dir_raw = (dir_raw + 180.0) % 360.0  # 翻转 180° 使其与历史均值一致
		# ② 滑动窗口中值平滑：仅将本帧有新鲜测量的值写入缓存，避免 hold 值污染统计
		tp_fresh  = np.isfinite(tp_spec)   # R6.27: Tp 单一来源
		hs_fresh  = np.isfinite(hs_udp)
		dir_fresh = np.isfinite(dir_raw)
		if tp_fresh and np.isfinite(tp_send) and tp_send > 0.0:
			self._udp_tp_buf.append(float(tp_send))
		if hs_fresh and np.isfinite(hs_send) and hs_send > 0.0:
			self._udp_hs_buf.append(float(hs_send))
		if dir_fresh:
			self._udp_dir_buf.append(float(dir_raw))
		# 取中值（tp/hs/dir 均用滑动中值）；方向先以圆形均值为参考展开再取中值，防 0/360 边界
		dir_send = float(self.last_udp_dir_deg)  # 默认 hold
		if self._udp_tp_buf:
			tp_send = float(np.median(list(self._udp_tp_buf)))
		if self._udp_hs_buf:
			hs_send = float(np.median(list(self._udp_hs_buf)))
		if self._udp_dir_buf:
			_buf_deg = np.asarray(list(self._udp_dir_buf), dtype=float)
			_buf_rad = np.deg2rad(_buf_deg)
			# 圆形均值作为展开参考
			_ref_rad = np.arctan2(np.mean(np.sin(_buf_rad)), np.mean(np.cos(_buf_rad)))
			_ref_deg = float(np.rad2deg(_ref_rad) % 360.0)
			# 将各值展开到 (_ref_deg - 180, _ref_deg + 180] 范围内，再取中值
			_diffs = ((_buf_deg - _ref_deg + 180.0) % 360.0) - 180.0
			dir_send = float((_ref_deg + float(np.median(_diffs))) % 360.0)
		# ③ 防突变限速：平滑后仍超过步长时按步长逼近（二次保障）
		# 记录「平滑后、限速前」的目标值，供 `~udp_dir_debug` 诊断打印
		dir_smoothed_target = float(dir_send)
		def _rate_limit(new_val: float, last_val: float, max_step: float) -> float:
			if max_step <= 0.0 or not np.isfinite(new_val) or not np.isfinite(last_val):
				return new_val
			diff = new_val - last_val
			if abs(diff) > max_step:
				return last_val + np.sign(diff) * max_step
			return new_val
		if np.isfinite(self.last_udp_tp_s):
			tp_send  = _rate_limit(tp_send,  self.last_udp_tp_s,   self.udp_tp_max_step_s)
		if np.isfinite(self.last_udp_hs_m):
			hs_send  = _rate_limit(hs_send,  self.last_udp_hs_m,   self.udp_hs_max_step_m)
		if np.isfinite(self.last_udp_dir_deg):
			dir_send = _rate_limit(dir_send, self.last_udp_dir_deg, self.udp_dir_max_step_deg)
		if not np.isfinite(tp_send):  tp_send  = 0.0
		if not np.isfinite(hs_send):  hs_send  = 0.0
		if not np.isfinite(dir_send): dir_send = 0.0
		# 方向链路探针（`~udp_dir_debug:=true` 时开启，默认关）：
		# 三路口径真值 → 融合 → 平滑目标 → 限速后发送值，用于诊断「浪向乱漂」。
		if getattr(self, "udp_dir_debug", False):
			try:
				_dbg = self._caliber_values("dir")
				rospy.loginfo_throttle(
					1.0,
					"[DIRDBG] probe=%s lse=%s grad=%s | fused=%s | buf_n=%d "
					"target=%.2f | last=%.2f | send=%.2f",
					("%.2f" % _dbg["dir_probe"]) if "dir_probe" in _dbg else "nan",
					("%.2f" % _dbg["dir_lse"]) if "dir_lse" in _dbg else "nan",
					("%.2f" % _dbg["dir_grad"]) if "dir_grad" in _dbg else "nan",
					("%.2f" % _dir_fused) if np.isfinite(_dir_fused) else "nan",
					len(self._udp_dir_buf),
					float(dir_smoothed_target),
					float(self.last_udp_dir_deg) if np.isfinite(self.last_udp_dir_deg) else float("nan"),
					float(dir_send))
			except Exception:
				pass

		ok = self.udp_sender.send(tp_send, hs_send, dir_send)
		if ok:
			if np.isfinite(tp_send) and tp_send > 0.0:
				self.last_udp_tp_s = float(tp_send)
			self.last_udp_hs_m = float(hs_send)
			self.last_udp_dir_deg = float(dir_send)
			self.last_udp_send_time = rospy.Time.now()
		# 无论 UDP 是否发送成功，都发布 ROS 话题（供 PlotJuggler 等工具订阅）
		# R6.32：追加第 4 字段 send_ok，供 UDP 专用 CSV 区分「真正发出」与「失败重试」
		udp_msg = Float32MultiArray()
		udp_msg.layout.dim = [
			MultiArrayDimension(label="tp_s,hs_m,dir_deg,send_ok", size=4, stride=4)
		]
		udp_msg.data = [float(tp_send), float(hs_send), float(dir_send),
				1.0 if ok else 0.0]
		self.pub_wave_udp.publish(udp_msg)

	def _record_snapshot_metrics(self, snap) -> bool:
		"""Stage C: 按已同步字段部分写入 CSV，不再整帧阻塞。"""
		near_fft = self._is_stamp_near(snap.stamp, snap.fft_stamp, self.csv_sync_slop_fft)
		near_sig = self._is_stamp_near(snap.stamp, snap.sig_stamp, self.csv_sync_slop)
		near_zc = self._is_stamp_near(snap.stamp, snap.zc_stamp, self.csv_sync_slop)
		near_rot = self._is_stamp_near(snap.stamp, snap.rot_stamp, self.csv_sync_slop)
		near_image = self._is_stamp_near(snap.stamp, snap.image_stamp, self.csv_sync_slop)
		if not self.csv_sync_enable:
			near_fft = near_sig = near_zc = near_rot = near_image = True

		hs_candidates = np.asarray(
			[
				snap.hs_sig if near_sig else float("nan"),
				snap.hs_h13 if near_zc else float("nan"),
				snap.hm0_spec if near_zc else float("nan"),
			],
			dtype=float,
		)
		hs_udp = self._median_of_finite(hs_candidates)
		tp_spec = snap.tp_spec if near_zc else float("nan")
		dir_deg = snap.dir_deg if near_fft else float("nan")
		tide_m = snap.tide_m if near_sig else float("nan")
		roll_deg = snap.roll_deg if near_rot else float("nan")
		pitch_deg = snap.pitch_deg if near_rot else float("nan")
		yaw_deg = snap.yaw_deg if near_rot else float("nan")
		image_name = snap.image_name if ((not self.csv_sync_require_image) or near_image) else ""

		synced_count = int(near_fft) + int(near_sig) + int(near_zc) + int(near_rot) + int(near_image)
		if synced_count < 3:
			rospy.logwarn_throttle(
				5.0,
				"CSV 部分写入: 同步字段较少 synced=%d/5 slop=%.2fs",
				synced_count,
				self.csv_sync_slop,
			)

		time_sec = float(snap.stamp.to_sec()) if hasattr(snap.stamp, "to_sec") else rospy.Time.now().to_sec()
		self.recorder.write_metrics(
			time_sec,
			tide_m,
			tp_spec,
			hs_udp,
			dir_deg,
			roll_deg,
			pitch_deg,
			yaw_deg,
			image_name,
			hs_sig=snap.hs_sig if near_sig else float("nan"),
			a_sig_m=snap.a_sig_m if near_sig else float("nan"),
			n_probe=snap.n_probe if near_sig else 0,
			hs_h13=snap.hs_h13 if near_zc else float("nan"),
			hm0_spec=snap.hm0_spec if near_zc else float("nan"),
			n_waves=snap.n_waves if near_zc else 0,
			valid_probes=snap.valid_probes if near_zc else 0,
			fft_height_m=snap.fft_height_m if near_fft else float("nan"),
			fft_period_s=snap.fft_period_s if near_fft else float("nan"),
			fill_ratio=snap.fill_ratio,
			heave_m=snap.heave_m,
		)
		return True

	def _estimate_tide_level(self) -> float:
		if not self.tide_series:
			# 序列为空（冷启动 / 数据中断）：返回上一次有效估计，避免潮位锚定完全失效
			return self._last_valid_tide_m
		# 快照 deque 再迭代，防止 SIG 工作线程并发 append/popleft 时 "deque mutated during iteration"
		snapshot = list(self.tide_series)
		vals = np.asarray([float(v) for _t, v in snapshot], dtype=float)
		vals = vals[np.isfinite(vals)]
		if vals.size <= 0:
			return self._last_valid_tide_m
		tide = float(np.mean(vals))
		self._last_valid_tide_m = tide  # 持续更新缓存，供序列为空时回退
		return tide

	@staticmethod
	def _is_stamp_near(ref_stamp: rospy.Time, data_stamp: rospy.Time, slop: float) -> bool:
		if ref_stamp is None or data_stamp is None:
			return False
		if ref_stamp.to_sec() <= 0.0 or data_stamp.to_sec() <= 0.0:
			return False
		return abs((ref_stamp - data_stamp).to_sec()) <= max(0.0, float(slop))

	def _lse_publish_spec(self, _r6, publisher=None, update_calib=True, log_label="lse_spec") -> None:
		"""R5.9：发布 /wave/lse_spectrum 与标定诊断（由工作线程调用）。

		R6.31：发布前加**波陡门控**。实测依据（88 679 行 300 s 窗真实 CSV）：
		  · 现状仅 tp_edge_gate：LSE Tp 有值 62.1%，其中 **19.4% 物理不成立**
		    （波陡 S = 2πH/(gT²) 超出 [1/3000, 1/7]，如 Hs=0.215 m / Tp=21.8 s
		     ⇒ S=1/3442，比物理极限还平缓 15%）；
		  · 加波陡门控后：有值 50.0%，**剩余物理不成立 = 0.0%**，去掉 10 685 个错值。
		对照实验证明 `rss_norm` **不可用**：成立 vs 不成立的 rss_norm 中位仅差
		1.08×（3.69e-05 vs 4.01e-05），75.8% 的不成立样本落在成立样本 p10~p90 内，
		任何阈值都大量误杀（阈值 3e-05 时拦住 26.9% 错值但误杀 39.6% 正常值）。
		原因见 R6.20：`rss≈0` 是**窄带海面 + 96 参数模型的正常现象**，不是病态指纹。
		⇒ 用**波陡判据**（与 UDP 侧 `_tp_hs_bounds` 同一套）才真正解决问题。
		"""
		if not _r6.get("valid"):
			return
		# ── R6.31：波陡门控（Tp 必须与 Hm0 物理自洽）──
		# 用 LSE 自己的 Hm0 判（自包含），而非外部 Hs —— Hm0 与 Tp 同源同窗口。
		_tp_v = float(_r6.get("tp_s", float("nan")))
		_hm0_v = float(_r6.get("hm0_m", float("nan")))
		if (getattr(self, "lse_spec_tp_steep_gate", True)
				and np.isfinite(_tp_v) and _tp_v > 0.0
				and np.isfinite(_hm0_v) and _hm0_v >= 0.1):
			_lo_s, _hi_s = self._tp_hs_bounds(_hm0_v)
			if not (_lo_s <= _tp_v <= _hi_s):
				_r6 = dict(_r6)                      # 不污染调用方的 dict
				_r6["tp_raw_steep_s"] = _tp_v
				_r6["tp_s"] = float("nan")
				_r6["tp_s_interp"] = float("nan")
				rospy.loginfo_throttle(
					60.0,
					"[wave][lse_spec] Tp=%.2fs 超出波陡区间 [%.2f,%.2f]"
					"（Hm0=%.3fm）已抑制",
					_tp_v, _lo_s, _hi_s, _hm0_v)
		publisher = publisher or self.pub_lse_spectrum
		_m6 = Float32MultiArray()
		_m6.layout.dim = [
			MultiArrayDimension(
				label="dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,rss_norm,n_samples,span_sec,tp_wind_a,tp_swell_a",
				size=10, stride=10)
		]
		_m6.data = [
			float(_r6["dir_deg"]), float(_r6["sigma_deg"]),
			float(_r6["hm0_m"]), float(_r6["tp_s"]),
			float(_r6["tm01_s"]), float(_r6["rss_norm"]),
			float(_r6["n_samples"]), float(_r6["span_sec"]),
			float(_r6["tp_wind_a"]), float(_r6["tp_swell_a"]),
		]
		publisher.publish(_m6)
		if not update_calib:
			return
		_h4 = float(self._hs_4sigma_ref)
		if _h4 == _h4 and _h4 > 0.0 and _r6["hm0_m"] == _r6["hm0_m"]:
			_k = float(_r6["hm0_m"] / _h4)
			self._lse_k_buf.append(_k)
			while len(self._lse_k_buf) > 20:
				self._lse_k_buf.popleft()
			self._lse_k_med = float(np.median(list(self._lse_k_buf)))
			self.pub_lse_calib.publish(Float32(data=_k))
			if len(self._lse_k_buf) >= 5 and abs(self._lse_k_med - 1.0) > 0.10:
				rospy.logwarn_throttle(
					30.0, "[wave][lse_calib] k=%.3f 偏离 1 超过 10%%（中位 %.3f，%d 窗）",
					_k, self._lse_k_med, len(self._lse_k_buf))
		rospy.loginfo_throttle(
			self.log_throttle_sec,
			"[wave][%s] θ=%.2f° Hm0=%.2f Tp=%.2f Tm01=%.2f (Tp_sw=%.2f Tp_wd=%.2f) rss=%.3f n=%d",
			log_label,
			_r6["dir_deg"], _r6["hm0_m"], _r6["tp_s"], _r6["tm01_s"],
			_r6.get("tp_swell_s", float("nan")), _r6.get("tp_wind_s", float("nan")),
			_r6["rss_norm"], _r6["n_samples"])

	def _lse_worker(self) -> None:
		"""R5.9：LSE 独立工作线程。

		周期用**仿真时间**度量（比较缓冲最新时间戳），因此 5× 快进时钟下依旧
		每 "lse_spec_period 仿真秒" 出一次结果。回调线程不再承担估计成本。
		"""
		from wave_reconstruction_method_lse_spec import estimate_lse_spectrum
		period = max(0.5, float(self.lse_spec_period))
		last_t = None
		estimate_kwargs = dict(
			window_sec=self.lse_spec_win_sec,
			decim_hz=self.lse_spec_decim_hz,
			fmin=self.lse_spec_fmin,
			fmax=self.lse_spec_fmax,
			taper=self.lse_spec_taper,
			scan_step_deg=self.lse_spec_scan_step_deg,
			golden_tol_deg=self.lse_spec_golden_tol_deg,
			rss_invalid=self.lse_spec_rss_invalid,
			dir_decim_hz=self.lse_spec_dir_decim_hz,
			dir_window_sec=self.lse_spec_dir_win_sec,
			tp_ratio=self.lse_spec_tp_ratio,
			band_halfwidth=self.lse_spec_band_halfwidth,
			band_adaptive=self.lse_spec_band_adaptive,
			sigma_enable=self.lse_spec_sigma_enable,
			scan_threads=self.lse_spec_scan_threads,
			dir_cache_enable=self.lse_spec_dir_cache_enable,
			single_tp=self.lse_spec_single_tp,
			hm0_level_mode=self.lse_spec_hm0_level_mode,
			static_remove_cell_m=self.lse_spec_static_remove_cell_m,
			static_remove_for_fit=self.lse_spec_static_remove_for_fit,
			point_noise_remove=self.lse_spec_point_noise_remove,
			nf_max=self.lse_spec_nf_max,
			tp_edge_gate=self.lse_spec_tp_edge_gate,
			tp_edge_bins=self.lse_spec_tp_edge_bins,
			dir_max_rows=self.lse_spec_dir_max_rows,
			sigma_min_interval_sec=self.lse_spec_sigma_min_interval_sec,
			fine_scan_halfwidth_deg=self.lse_spec_fine_scan_halfwidth_deg,
			fine_scan_step_deg=self.lse_spec_fine_scan_step_deg,
			dir_full_circle=self.lse_spec_dir_full_circle,
		)
		while not self._lse_stop.is_set():
			try:
				t_latest = self._lse_buf.latest_t
				if not lse_should_run(t_latest, last_t, period):
					self._lse_stop.wait(0.05)
					continue
				last_t = t_latest
				snap = self._lse_buf.snapshot()
				if snap.shape[0] < 64:
					self._lse_stop.wait(0.05)
					continue
				_t0 = time.perf_counter()
				_r6 = estimate_lse_spectrum(snap, **estimate_kwargs)
				self.last_lse_ms = (time.perf_counter() - _t0) * 1000.0
				self._lse_kept = getattr(self, "_lse_kept", 0) + 1
				if not _r6.get("valid"):
					rospy.logwarn_throttle(
						10.0, "[wave][lse_worker] 无效: fail=%s n=%d span=%.1fs rss=%.3f",
						str(_r6.get("fail", "?")), int(_r6.get("n_samples", 0)),
						float(_r6.get("span_sec", 0.0)), float(_r6.get("rss_norm", float("nan"))))
				rospy.loginfo_throttle(
					self.log_throttle_sec,
					"[wave][lse_worker] 单次 %.0f ms, 缓冲 %d 行 span=%.1fs (first=%.2f last=%.2f)",
					self.last_lse_ms, len(self._lse_buf), self._lse_buf.span_sec,
					snap[0, 0], snap[-1, 0])
				if self.noise_shadow_enable:
					raw_model = self._noise_model_from_fit(_r6, snap)
					with self._noise_model_lock:
						self._noise_raw_model = raw_model
				self._lse_publish_spec(_r6)
				# ── R6.34：同帧 A/B 对照（默认关）──
				# 在**同一 snap** 上跑相反模式，缓存在此前后保存/恢复以免污染主链。
				if getattr(self, "lse_spec_dir_ab_enable", False):
					try:
						from wave_reconstruction_method_lse_spec import _DIR_CACHE as _DC
						_bak = dict(_DC)
						_ab_kw = dict(estimate_kwargs)
						_ab_kw["dir_full_circle"] = not bool(
							self.lse_spec_dir_full_circle)
						_r_ab = estimate_lse_spectrum(snap, **_ab_kw)
						_DC.clear()
						_DC.update(_bak)
						_m_ab = Float32MultiArray()
						_m_ab.layout.dim = [
							MultiArrayDimension(
								label="dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,rss_norm",
								size=6, stride=6)
						]
						_m_ab.data = [
							float(_r_ab.get("dir_deg", float("nan"))),
							float(_r_ab.get("sigma_deg", float("nan"))),
							float(_r_ab.get("hm0_m", float("nan"))),
							float(_r_ab.get("tp_s", float("nan"))),
							float(_r_ab.get("tm01_s", float("nan"))),
							float(_r_ab.get("rss_norm", float("nan"))),
						]
						self.pub_lse_spectrum_ab.publish(_m_ab)
						rospy.loginfo_throttle(
							30.0,
							"[wave][lse_ab] 360=%.2f° vs ab(180/360=%.0f)=%.2f° "
							"rss %.4f/%.4f",
							float(_r6.get("dir_deg", float("nan"))),
							360.0 if _ab_kw["dir_full_circle"] else 180.0,
							float(_r_ab.get("dir_deg", float("nan"))),
							float(_r6.get("rss_norm", float("nan"))),
							float(_r_ab.get("rss_norm", float("nan"))))
					except Exception as _exc:
						rospy.logwarn_throttle(30.0, "[wave][lse_ab] %s", _exc)
				if self.noise_shadow_enable and self._noise_shadow_buf is not None:
					with self._noise_shadow_buffer_lock:
						shadow_snap = self._noise_shadow_buf.snapshot()
					if shadow_snap.shape[0] >= 64:
						shadow_r6 = estimate_lse_spectrum(shadow_snap, **estimate_kwargs)
						candidate_model = self._noise_model_from_fit(shadow_r6, shadow_snap)
						if candidate_model is not None:
							with self._noise_model_lock:
								self._noise_candidate_model = candidate_model
							self._lse_publish_spec(
								shadow_r6, publisher=self.pub_lse_spectrum_shadow,
								update_calib=False, log_label="lse_spec_shadow")
			except Exception as _exc:
				rospy.logwarn_throttle(10.0, "[wave][lse_worker] %s", _exc)
				self._lse_stop.wait(0.5)

	def _on_shutdown(self) -> None:
		try:
			self._lse_stop.set()
			self._lse_stop.wait(0.01)
			if self._lse_thread is not None:
				self._lse_thread.join(timeout=1.0)
		except Exception:
			pass
		self.stage_b_stop.set()
		self.stage_b_event.set()
		self.stage_c_stop.set()
		for thr in self.stage_b_workers:
			try:
				thr.join(timeout=1.0)
			except Exception:
				pass
		if self.stage_c_thread is not None:
			try:
				self.stage_c_thread.join(timeout=1.0)
			except Exception:
				pass
		if hasattr(self, "recorder") and self.recorder is not None:
			self.recorder.close()


def main() -> None:
	rospy.init_node("livox_wave_processor")
	LivoxWaveProcessor()
	rospy.loginfo("livox_wave_processor 已启动，监听 /livox/lidar")
	rospy.spin()


if __name__ == "__main__":
	main()
