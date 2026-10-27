"""可视化与模型发布模块。

封装 RViz 相关发布：重构面网格、重构点云、单一正弦模型参数与模型点云。
"""

from typing import Optional, Tuple

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


class Visualizer:
	"""封装可视化与模型发布。"""

	def __init__(
		self,
		pub_surface_mesh,
		pub_reconstructed_cloud,
		pub_wave_model,
		pub_wave_model_cloud,
		mesh_alpha: float,
		mesh_colormap: str,
		mesh_clamp: bool,
		wave_model_vis_res: int,
		wave_model_vis_pad: float,
	) -> None:
		self.pub_surface_mesh = pub_surface_mesh
		self.pub_reconstructed_cloud = pub_reconstructed_cloud
		self.pub_wave_model = pub_wave_model
		self.pub_wave_model_cloud = pub_wave_model_cloud
		self.mesh_alpha = float(mesh_alpha)
		self.mesh_colormap = str(mesh_colormap)
		self.mesh_clamp = bool(mesh_clamp)
		self.wave_model_vis_res = int(wave_model_vis_res)
		self.wave_model_vis_pad = float(wave_model_vis_pad)
		self.last_header = None

	def set_header(self, header) -> None:
		"""更新用于发布的 header（供点云/Marker 使用）。"""
		self.last_header = header

	@staticmethod
	def _is_ros_time(value) -> bool:
		return value is not None and hasattr(value, "to_sec")

	def _build_header(self, stamp: Optional[rospy.Time] = None):
		"""Build publish header with stable frame_id and optional source stamp."""
		header = rospy.Header()
		if self.last_header is not None:
			header.frame_id = self.last_header.frame_id
		if self._is_ros_time(stamp):
			header.stamp = stamp
		elif self.last_header is not None and self._is_ros_time(self.last_header.stamp):
			header.stamp = self.last_header.stamp
		else:
			header.stamp = rospy.Time.now()
		return header

	def publish_wave_model(self, wave_height: float, peak_kx_cpm: float, peak_ky_cpm: float) -> None:
		"""发布单一正弦模型参数（/wave/model_params）。"""
		if self.pub_wave_model is None:
			return
		amp = 0.5 * float(wave_height) if np.isfinite(wave_height) else float("nan")
		kx_cpm = float(peak_kx_cpm)
		ky_cpm = float(peak_ky_cpm)
		k_rad = 2.0 * np.pi * np.hypot(kx_cpm, ky_cpm)
		if k_rad > 1e-9:
			omega = float(np.sqrt(9.81 * k_rad))
		else:
			omega = float("nan")
		phi = 0.0
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="amp_m,kx_cpm,ky_cpm,omega_rad,phi", size=5, stride=5)
		]
		msg.data = [amp, kx_cpm, ky_cpm, omega, phi]
		self.pub_wave_model.publish(msg)

	def publish_wave_model_cloud(
		self,
		peak_kx_cpm: float,
		peak_ky_cpm: float,
		wave_height: float,
		x_centers: np.ndarray,
		y_centers: np.ndarray,
		grid_lp: np.ndarray,
		stamp: rospy.Time,
	) -> None:
		"""发布单一正弦模型点云（/wave/model_cloud）。"""
		if self.pub_wave_model_cloud is None:
			return
		if not np.isfinite(peak_kx_cpm) or not np.isfinite(peak_ky_cpm):
			return
		if x_centers.size == 0 or y_centers.size == 0:
			return
		amp = 0.5 * float(wave_height) if np.isfinite(wave_height) else float("nan")
		if not np.isfinite(amp):
			return
		kx_rad = 2.0 * np.pi * float(peak_kx_cpm)
		ky_rad = 2.0 * np.pi * float(peak_ky_cpm)
		k_rad = np.hypot(kx_rad, ky_rad)
		if k_rad < 1e-9:
			return
		omega = float(np.sqrt(9.81 * k_rad))
		phi = 0.0
		t_now = float(stamp.to_sec()) if self._is_ros_time(stamp) else rospy.Time.now().to_sec()
		# 利用当前低通表面拟合相位（最小二乘 a*sin + b*cos）以消除相位漂移
		if grid_lp is not None and grid_lp.size == x_centers.size * y_centers.size:
			gx_full, gy_full = np.meshgrid(x_centers, y_centers, indexing="ij")
			mask = np.isfinite(grid_lp)
			if mask.any():
				theta0 = kx_rad * gx_full + ky_rad * gy_full - omega * t_now
				z_use = grid_lp.copy()
				z_use = z_use[mask]
				theta_use = theta0[mask]
				sin_t = np.sin(theta_use)
				cos_t = np.cos(theta_use)
				a = float(np.mean(z_use * sin_t)) if z_use.size > 0 else 0.0
				b = float(np.mean(z_use * cos_t)) if z_use.size > 0 else 0.0
				if abs(a) > 1e-9 or abs(b) > 1e-9:
					phi = float(np.arctan2(b, a))
		# 包围盒取当前网格域并可选外扩
		x0, x1 = float(np.min(x_centers)), float(np.max(x_centers))
		y0, y1 = float(np.min(y_centers)), float(np.max(y_centers))
		pad = max(0.0, float(self.wave_model_vis_pad))
		x0 -= pad
		x1 += pad
		y0 -= pad
		y1 += pad
		res = max(8, int(self.wave_model_vis_res))
		xs = np.linspace(x0, x1, res)
		ys = np.linspace(y0, y1, res)
		gx, gy = np.meshgrid(xs, ys, indexing="ij")
		phase = kx_rad * gx + ky_rad * gy - omega * t_now + phi
		gz = amp * np.sin(phase)
		pts = np.stack((gx.ravel(), gy.ravel(), gz.ravel()), axis=1).astype(np.float32).tolist()
		header = self._build_header(stamp)
		cloud_msg = pc2.create_cloud_xyz32(header, pts)
		self.pub_wave_model_cloud.publish(cloud_msg)

	def publish_surface_marker(
		self,
		grid: np.ndarray,
		x_centers: np.ndarray,
		y_centers: np.ndarray,
		stamp: Optional[rospy.Time] = None,
	) -> None:
		"""发布三角网格 Marker（/wave/reconstructed_marker）。"""
		if self.pub_surface_mesh is None:
			return
		if grid is None or grid.size == 0:
			return
		# 构造三角网格 (i,j) 与 (i+1,j), (i,j+1), (i+1,j+1)
		gx, gy = np.meshgrid(x_centers, y_centers, indexing="ij")
		# 生成 Marker
		marker = Marker()
		marker.header = self._build_header(stamp)
		marker.ns = "wave_surface"
		marker.id = 0
		marker.type = Marker.TRIANGLE_LIST
		marker.action = Marker.ADD
		marker.scale.x = 1.0
		marker.scale.y = 1.0
		marker.scale.z = 1.0
		# 默认颜色作为后备（顶点颜色将覆盖）
		marker.color.a = self.mesh_alpha
		from geometry_msgs.msg import Point
		from std_msgs.msg import ColorRGBA
		# 颜色映射：按高度 z 映射到 colormap
		z_valid = grid[np.isfinite(grid)]
		if z_valid.size == 0:
			return
		z_min = float(np.min(z_valid))
		z_max = float(np.max(z_valid))
		if not self.mesh_clamp:
			# 若不钳制，扩展一个微小范围避免除零
			z_min -= 1e-6
			z_max += 1e-6
		den = (z_max - z_min) if (z_max - z_min) > 1e-12 else 1.0

		def _norm01(zv: float) -> float:
			v = (zv - z_min) / den
			if self.mesh_clamp:
				v = max(0.0, min(1.0, v))
			return float(v)

		def _cmap(v: float) -> Tuple[float, float, float]:
			# 简易 colormap: turbo/jet/viridis （近似实现，避免依赖 matplotlib）
			if self.mesh_colormap == "viridis":
				# 线性近似的 viridis（粗略）
				r = 0.267 + v * (0.993 - 0.267)
				g = 0.004 + v * (0.906 - 0.004)
				b = 0.329 + v * (0.143 - 0.329)
				return float(r), float(g), float(b)
			if self.mesh_colormap == "jet":
				# 经典 jet 近似
				r = np.clip(1.5 - abs(2.0 * v - 1.0), 0.0, 1.0)
				g = np.clip(1.5 - abs(2.0 * v - 0.5), 0.0, 1.0)
				b = np.clip(1.5 - abs(2.0 * v + 0.0), 0.0, 1.0)
				return float(r), float(g), float(b)
			# turbo 近似
			r = 0.5 + 0.5 * np.sin(2.0 * np.pi * (v + 0.00))
			g = 0.5 + 0.5 * np.sin(2.0 * np.pi * (v + 0.33))
			b = 0.5 + 0.5 * np.sin(2.0 * np.pi * (v + 0.66))
			return float(r), float(g), float(b)

		rows, cols = grid.shape
		for i in range(rows - 1):
			for j in range(cols - 1):
				z00 = grid[i, j]
				z10 = grid[i + 1, j]
				z01 = grid[i, j + 1]
				z11 = grid[i + 1, j + 1]
				if not (np.isfinite([z00, z10, z01, z11]).all()):
					continue
				x00, y00 = gx[i, j], gy[i, j]
				x10, y10 = gx[i + 1, j], gy[i + 1, j]
				x01, y01 = gx[i, j + 1], gy[i, j + 1]
				x11, y11 = gx[i + 1, j + 1], gy[i + 1, j + 1]
				# 两个三角形：(00,10,11) 和 (00,11,01)
				marker.points.extend([
					Point(x=x00, y=y00, z=z00),
					Point(x=x10, y=y10, z=z10),
					Point(x=x11, y=y11, z=z11),
					Point(x=x00, y=y00, z=z00),
					Point(x=x11, y=y11, z=z11),
					Point(x=x01, y=y01, z=z01),
				])
				# 顶点颜色与高度对应
				for zv in (z00, z10, z11, z00, z11, z01):
					v01 = _norm01(float(zv))
					r, g, b = _cmap(v01)
					marker.colors.append(ColorRGBA(r=r, g=g, b=b, a=self.mesh_alpha))
		arr = MarkerArray(markers=[marker])
		self.pub_surface_mesh.publish(arr)

	def publish_reconstructed_cloud(
		self,
		grid: np.ndarray,
		x_centers: np.ndarray,
		y_centers: np.ndarray,
		stamp: Optional[rospy.Time] = None,
	) -> None:
		"""将重构网格作为稀疏点云发布，便于与原始点云在 RViz 中叠加对比。"""
		if self.pub_reconstructed_cloud is None:
			return
		if grid is None or grid.size == 0:
			return
		mask = np.isfinite(grid)
		if not mask.any():
			return
		gx, gy = np.meshgrid(x_centers, y_centers, indexing="ij")
		xv = gx[mask].ravel()
		yv = gy[mask].ravel()
		zv = grid[mask].ravel()
		pts = np.stack((xv, yv, zv), axis=1).astype(np.float32).tolist()
		header = self._build_header(stamp)
		cloud_msg = pc2.create_cloud_xyz32(header, pts)
		self.pub_reconstructed_cloud.publish(cloud_msg)
