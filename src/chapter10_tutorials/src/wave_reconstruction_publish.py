"""消息构建与发布模块。

集中构建 Float32MultiArray，并提供统一发布封装。
"""

from typing import Dict, Optional, Tuple

import numpy as np
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


def build_msgs(
	*,
	params: Optional[Tuple[float, float, float]] = None,
	spectrum: Optional[np.ndarray] = None,
	error: Optional[Tuple[float, float, float, int]] = None,
	grid_stats: Optional[Tuple[int, float, float, float, int, int]] = None,
	debug: Optional[Tuple[int, int, int, int, int, int, float, float, int, int, int]] = None,
) -> Dict[str, Float32MultiArray]:
	"""统一构建发布消息，按需返回字典。"""
	msgs: Dict[str, Float32MultiArray] = {}
	if params is not None:
		direction_deg, wave_height, wave_period = params
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="dir_deg,height_m,period_s", size=3, stride=3)
		]
		msg.data = [float(direction_deg), float(wave_height), float(wave_period)]
		msgs["params"] = msg
	if spectrum is not None:
		msg = Float32MultiArray()
		res = spectrum.shape[0]
		msg.layout.dim = [
			MultiArrayDimension(label="kx", size=res, stride=res * res),
			MultiArrayDimension(label="ky", size=res, stride=res),
		]
		msg.data = spectrum.astype("float32").ravel().tolist()
		msgs["spectrum"] = msg
	if error is not None:
		rmse, mae, median, count = error
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="rmse_m,mae_m,median_m,count", size=4, stride=4)
		]
		msg.data = [float(rmse), float(mae), float(median), float(count)]
		msgs["error"] = msg
	if grid_stats is not None:
		res, fill_ratio, mean_count, area, total_points, used_points = grid_stats
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(
				label="res,fill_ratio,mean_count,area_m2,total_points,used_points",
				size=6,
				stride=6,
			)
		]
		msg.data = [
			float(res),
			float(fill_ratio),
			float(mean_count),
			float(area),
			float(total_points),
			float(used_points),
		]
		msgs["grid_stats"] = msg
	if debug is not None:
		(
			skip_x_empty,
			skip_prefilter_empty,
			skip_mad_empty,
			skip_min_points,
			skip_publish_gate,
			soft_published,
			fill_ratio,
			mean_count,
			used_points,
			res,
			total_points,
		) = debug
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(
				label="skip_x_empty,skip_prefilter_empty,skip_mad_empty,skip_min_points,skip_publish_gate,soft_published,last_fill_ratio,last_mean_count,last_used_points,last_res,last_total_points",
				size=11,
				stride=11,
			)
		]
		msg.data = [
			float(skip_x_empty),
			float(skip_prefilter_empty),
			float(skip_mad_empty),
			float(skip_min_points),
			float(skip_publish_gate),
			float(soft_published),
			float(fill_ratio),
			float(mean_count),
			float(used_points),
			float(res),
			float(total_points),
		]
		msgs["debug"] = msg
	return msgs


class MessagePublisher:
	"""集中管理消息构建与发布，减少调用端样板代码。"""

	def __init__(
		self,
		pub_params,
		pub_spectrum,
		pub_error,
		pub_grid_stats,
		pub_debug,
	) -> None:
		self.pub_params = pub_params
		self.pub_spectrum = pub_spectrum
		self.pub_error = pub_error
		self.pub_grid_stats = pub_grid_stats
		self.pub_debug = pub_debug

	def publish_basic(
		self,
		direction_deg: float,
		wave_height: float,
		wave_period: float,
		spectrum: np.ndarray,
		grid_stats,
		include_params: bool = True,
	) -> None:
		msgs = build_msgs(
			params=(direction_deg, wave_height, wave_period) if include_params else None,
			spectrum=spectrum,
			grid_stats=grid_stats,
		)
		if include_params and "params" in msgs and self.pub_params is not None:
			self.pub_params.publish(msgs["params"])
		# analyze_grid_enable=False 时 spectrum/grid_stats 可能为 None → 键不存在
		if self.pub_spectrum is not None and "spectrum" in msgs:
			self.pub_spectrum.publish(msgs["spectrum"])
		if self.pub_grid_stats is not None and "grid_stats" in msgs:
			self.pub_grid_stats.publish(msgs["grid_stats"])

	def publish_error(self, rmse: float, mae: float, median: float, count: int) -> None:
		if self.pub_error is None:
			return
		msgs = build_msgs(error=(rmse, mae, median, count))
		if "error" in msgs:
			self.pub_error.publish(msgs["error"])

	def publish_debug(
		self,
		skip_x_empty: int,
		skip_prefilter_empty: int,
		skip_mad_empty: int,
		skip_min_points: int,
		skip_publish_gate: int,
		soft_published: int,
		fill_ratio: float,
		mean_count: float,
		used_points: int,
		res: int,
		total_points: int,
	) -> None:
		if self.pub_debug is None:
			return
		msgs = build_msgs(
			debug=(
				skip_x_empty,
				skip_prefilter_empty,
				skip_mad_empty,
				skip_min_points,
				skip_publish_gate,
				soft_published,
				fill_ratio,
				mean_count,
				used_points,
				res,
				total_points,
			)
		)
		if "debug" in msgs:
			self.pub_debug.publish(msgs["debug"])
