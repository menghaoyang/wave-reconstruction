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
~rotation_deg (float, default: 15.0)   绕 Y 轴顺时针旋转角度（度）
~grid_resolution (int, default: 128)    FFT 网格分辨率
~cutoff (float, default: 0.12)         归一化低通截止 (0-0.5)
~save_pcd (bool, default: False)       是否保存旋转后的 PCD
~pcd_path (str, default: /tmp/livox_rotated.pcd)
~save_period (float, default: 1.0)     PCD 最小保存间隔（秒）
"""

from typing import Optional, Tuple
from collections import deque

import numpy as np
import rospy
import message_filters
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

try:
	import pcl  # type: ignore
except ImportError:
	pcl = None


def _rotate_y(points: np.ndarray, degrees: float) -> np.ndarray:
	"""绕 Y 轴顺时针旋转（俯视 +y）。"""
	if points.size == 0:
		return points
	rad = np.deg2rad(degrees)
	c = np.cos(rad)
	s = np.sin(rad)
	x, y, z = points[:, 0], points[:, 1], points[:, 2]
	xr = x * c + z * s
	zr = -x * s + z * c
	return np.stack((xr, y, zr), axis=1)


class LivoxWaveProcessor:
	"""处理 Livox 点云，旋转、择优、FFT 方向谱、发布指标。"""

	def __init__(self) -> None:
		self.rotation_deg = float(rospy.get_param("~rotation_deg", 0.0))
		self.rot_compensate_enable = bool(rospy.get_param("~rot_compensate_enable", True))
		self.rot_topic = str(rospy.get_param("~rot_topic", "/wave/rot_angles"))
		self.rot_angles_deg = np.zeros(3, dtype=np.float32)
		self.rot_angles_ok = False
		self.rot_sync_enable = bool(rospy.get_param("~rot_sync_enable", True))
		#!/usr/bin/env python3
		"""轻量入口：转到 wave_reconstruction.main。"""

		from wave_reconstruction import main


		if __name__ == "__main__":
			main()
				"/livox/lidar", PointCloud2, self._callback, queue_size=1
			)
			self.sub_rot = rospy.Subscriber(
				self.rot_topic, Float32MultiArray, self._on_rot_angles, queue_size=1
			)
		# 定时兜底：若时间戳未推进或极端情况，仍每秒尝试完成一次分析。
		self.timer = rospy.Timer(rospy.Duration(1.0), self._on_timer)

		self.last_header = None

		if pcl is None and self.save_pcd:
			rospy.logwarn("python-pcl 未安装，无法保存 PCD，仅发布旋转点云和指标。")

	def _on_rot_angles(self, msg: Float32MultiArray) -> None:
		if msg is None or not msg.data or len(msg.data) < 3:
			return
		self.rot_angles_deg = np.array(msg.data[:3], dtype=np.float32)
		self.rot_angles_ok = True

	def _callback_synced(self, cloud_msg: PointCloud2, rot_msg: Float32MultiArray) -> None:
		self._on_rot_angles(rot_msg)
		self._callback(cloud_msg)

	def _apply_rotation_compensation(self, points: np.ndarray) -> np.ndarray:
		if points.size == 0:
			return points
		if not self.rot_compensate_enable or not self.rot_angles_ok:
			return points
		roll, pitch, yaw = np.deg2rad(self.rot_angles_deg)
		cr, sr = np.cos(roll), np.sin(roll)
		cp, sp = np.cos(pitch), np.sin(pitch)
		cy, sy = np.cos(yaw), np.sin(yaw)
		# 发布端为 Rz * Ry * Rx，这里取逆：R^{-1} = R^T
		R = np.array(
			[
				[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
				[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
				[-sp, cp * sr, cp * cr],
			],
			dtype=np.float32,
		)
		# 发布端应用的是 pts @ R.T，因此补偿应乘以 R
		return (points @ R).astype(np.float32)

	def _callback(self, msg: PointCloud2) -> None:
		"""每帧处理：读点云→旋转→x 过滤→发布→择优→可选保存。"""
		points = np.array(
			list(
				pc2.read_points(
					msg, field_names=("x", "y", "z"), skip_nans=True
				)
			),
			dtype=np.float32,
		)

		if points.size == 0:
			rospy.logwarn_throttle(5.0, "收到空点云 /livox/lidar")
			return

		points = self._apply_rotation_compensation(points)
		if self.rot_compensate_enable:
			self._publish_compensated(points, msg.header)
		rotated = _rotate_y(points, self.rotation_deg)
		mask = (rotated[:, 0] >= self.x_min) & (rotated[:, 0] <= self.x_max)
		rotated = rotated[mask]
		if rotated.size == 0:
			self.skip_x_empty += 1
			rospy.logwarn_throttle(5.0, "旋转后 x 未落在 [%.1f,%.1f] m，丢弃该帧", self.x_min, self.x_max)
			return
		# z 方向预过滤，去掉极端外点
		if self.prefilter_enable:
			z_vals = rotated[:, 2]
			low = np.percentile(z_vals, self.prefilter_low)
			high = np.percentile(z_vals, self.prefilter_high)
			filtered = rotated[(z_vals >= low) & (z_vals <= high)]
			if filtered.size == 0:
				self.skip_prefilter_empty += 1
				if self.prefilter_fallback_enable:
					low = np.percentile(z_vals, 0.5)
					high = np.percentile(z_vals, 99.5)
					filtered = rotated[(z_vals >= low) & (z_vals <= high)]
					rospy.logwarn_throttle(5.0, "z 预过滤为空，放宽到 [0.5,99.5] 分位重试")
				if filtered.size == 0:
					rospy.logwarn_throttle(5.0, "z 预过滤后无有效点，丢弃该帧")
					return
			rotated = filtered
			# MAD 稳健去外点（相对中位）
			if self.prefilter_mad_enable and rotated.size > 0:
				zv = rotated[:, 2]
				med = np.median(zv)
				mad = np.median(np.abs(zv - med)) + 1e-9
				th = self.prefilter_mad_k * 1.4826 * mad
				mask_mad = np.abs(zv - med) <= th
				if not mask_mad.any():
					self.skip_mad_empty += 1
					if self.prefilter_fallback_enable:
						rotated = filtered
						rospy.logwarn_throttle(5.0, "MAD 过滤为空，回退到分位滤波结果")
					else:
						rospy.logwarn_throttle(5.0, "MAD 过滤后无有效点，丢弃该帧")
						return
				else:
					rotated = rotated[mask_mad]
		self._publish_rotated(rotated, msg.header)
		self._update_best_frame(rotated, msg.header.stamp)
		self.last_header = msg.header

		if self.save_pcd and pcl is not None and self._should_save(msg.header.stamp):
			try:
				cloud = pcl.PointCloud()
				cloud.from_list(rotated.astype(float).tolist())
				pcl.save(cloud, self.pcd_path)
				rospy.loginfo("已保存 PCD: %s", self.pcd_path)
			except Exception as exc:  # pragma: no cover
				rospy.logerr("保存 PCD 失败: %s", exc)

	def _publish_rotated(self, points: np.ndarray, header) -> None:
		cloud_msg = pc2.create_cloud_xyz32(header, points.tolist())
		self.pub_rotated.publish(cloud_msg)

	def _publish_compensated(self, points: np.ndarray, header) -> None:
		cloud_msg = pc2.create_cloud_xyz32(header, points.tolist())
		self.pub_compensated.publish(cloud_msg)

	def _update_best_frame(self, points: np.ndarray, stamp: rospy.Time) -> None:
		"""按秒挑选点数最多的帧，供后续 FFT 分析。"""
		sec = int(stamp.to_sec())
		if self.current_sec is None:
			self.current_sec = sec
		if sec != self.current_sec:
			self._finalize_second()
			self.current_sec = sec
			self.best_cloud = None
			self.best_count = -1
			self.best_stamp = None

		count = points.shape[0]
		if count > self.best_count:
			self.best_count = count
			self.best_cloud = points
			self.best_stamp = stamp
			rospy.logdebug("[wave] 更新最佳帧 count=%d sec=%d", count, sec)

	def _on_timer(self, _event) -> None:
		"""兜底定时器：若超过 1s 未切换秒或回调稀疏，仍尝试发布。"""
		if self.best_cloud is None or self.best_stamp is None:
			return
		elapsed = rospy.Time.now().to_sec() - self.best_stamp.to_sec()
		if elapsed >= 0.9:
			self._finalize_second()
			self.current_sec = None
			self.best_cloud = None
			self.best_count = -1
			self.best_stamp = None

	# NOTE: 其余方法保持原样，为节省篇幅此处省略。请保留与原文件一致的实现。


def main() -> None:
	rospy.init_node("livox_wave_processor")
	LivoxWaveProcessor()
	rospy.loginfo("livox_wave_processor 已启动，监听 /livox/lidar")
	rospy.spin()


if __name__ == "__main__":
	main()
