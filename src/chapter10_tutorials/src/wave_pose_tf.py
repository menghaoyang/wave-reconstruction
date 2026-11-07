"""基于 ROS tf/tf2 的固定倾角、动态位姿与杠杆臂补偿。

- 固定倾角（LiDAR 安装倾角）：由 ``tf2_ros.StaticTransformBroadcaster`` 发布为
  静态变换 ``tilt_frame -> lidar_frame``。
- 动态位姿（IMU roll/pitch）：由 ``tf2_ros.TransformBroadcaster`` 发布为动态变换
  ``level_frame -> tilt_frame``。
- 杠杆臂（IMU→LiDAR）：由静态变换 ``lidar_frame -> lever_frame`` 描述，运行时用
  ``tf2_ros.Buffer`` 查询 ``level_frame -> lever_frame`` 的平移 z，即为杠杆臂引起的
  垂向位移（刚体精确解，替代小角度 sin 近似）。
- 旋转矩阵统一由 ROS ``tf.transformations`` 生成，节点内不再手写三角函数。
"""

import math
from typing import Optional

import numpy as np

try:
	import rospy
	import tf.transformations as _tft
	import tf2_ros
	from geometry_msgs.msg import TransformStamped
	TF_AVAILABLE = True
except Exception:  # pragma: no cover - 允许无 ROS 环境下做纯数学单测
	rospy = None
	_tft = None
	tf2_ros = None
	TransformStamped = None
	TF_AVAILABLE = False


def fixed_tilt_matrix(degrees: float) -> np.ndarray:
	"""固定安装倾角（绕 Y 轴）的旋转矩阵，列向量约定 p' = R p。"""
	rad = math.radians(float(degrees))
	if _tft is not None:
		return np.asarray(_tft.rotation_matrix(rad, (0.0, 1.0, 0.0))[:3, :3], dtype=np.float32)
	c, s = math.cos(rad), math.sin(rad)
	return np.array(
		[
			[c, 0.0, s],
			[0.0, 1.0, 0.0],
			[-s, 0.0, c],
		],
		dtype=np.float32,
	)


def attitude_compensation_matrix(rot_angles_deg: np.ndarray) -> np.ndarray:
	"""roll/pitch 姿态反补偿矩阵（yaw 仅记录，不参与补偿）。

	返回矩阵 M 按 ``points @ M`` 使用，等价于列向量左乘姿态旋转的逆。
	"""
	angles = np.asarray(rot_angles_deg, dtype=np.float32).reshape(-1)
	if angles.size < 2:
		angles = np.pad(angles, (0, 2 - angles.size), mode="constant")
	roll = math.radians(float(angles[0]))
	pitch = math.radians(float(angles[1]))
	if _tft is not None:
		return np.asarray(_tft.euler_matrix(roll, pitch, 0.0)[:3, :3], dtype=np.float32)
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	return np.array(
		[
			[cp, sp * sr, sp * cr],
			[0.0, cr, -sr],
			[-sp, cp * sr, cp * cr],
		],
		dtype=np.float32,
	)


def _as_vector3(values) -> np.ndarray:
	"""把杠杆臂归一化为 float64 三元向量；None/NaN 视为 0。"""
	if values is None:
		return np.zeros(3, dtype=np.float64)
	arr = np.asarray(values, dtype=np.float64).reshape(-1)
	if arr.size < 3:
		arr = np.pad(arr, (0, 3 - arr.size), mode="constant")
	arr = arr[:3]
	return np.where(np.isfinite(arr), arr, 0.0)


def quaternion_to_rpy_deg(x: float, y: float, z: float, w: float) -> np.ndarray:
	"""四元数转 ZYX 欧拉角（roll/pitch/yaw，度）。"""
	if _tft is not None:
		roll, pitch, yaw = _tft.euler_from_quaternion((x, y, z, w))
		return np.degrees([roll, pitch, yaw]).astype(np.float32)

	sinr_cosp = 2.0 * (w * x + y * z)
	cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
	roll = math.atan2(sinr_cosp, cosr_cosp)

	sinp = 2.0 * (w * y - z * x)
	pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

	siny_cosp = 2.0 * (w * z + x * y)
	cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
	yaw = math.atan2(siny_cosp, cosy_cosp)

	return np.degrees([roll, pitch, yaw]).astype(np.float32)


class PoseTfBridge:
	"""把固定倾角、动态姿态与杠杆臂发布为 ROS TF，并缓存对应旋转矩阵。"""

	def __init__(
		self,
		lidar_frame: str,
		tilt_frame: str,
		level_frame: str,
		fixed_tilt_deg: float,
		enable: bool = True,
		lever_frame: str = "livox_imu_lever",
		lever_arm_m: Optional[tuple] = None,
	) -> None:
		self.lidar_frame = str(lidar_frame or "livox_frame")
		self.tilt_frame = str(tilt_frame or "livox_tilted")
		self.level_frame = str(level_frame or "wave_level")
		self.lever_frame = str(lever_frame or "livox_imu_lever")
		self._fixed_tilt_deg = float(fixed_tilt_deg)
		self._fixed_matrix = fixed_tilt_matrix(fixed_tilt_deg)
		self._comp_matrix = np.eye(3, dtype=np.float32)
		self._lever_arm = _as_vector3(lever_arm_m)
		self._static_pub = None
		self._dynamic_pub = None
		self._tf_buffer = None
		self._tf_listener = None
		self._enabled = bool(enable and TF_AVAILABLE)
		if not self._enabled:
			return
		self._static_pub = tf2_ros.StaticTransformBroadcaster()
		self._dynamic_pub = tf2_ros.TransformBroadcaster()
		self._publish_fixed_tilt()
		self._publish_lever_arm()
		self._tf_buffer = tf2_ros.Buffer(rospy.Duration(10.0))
		self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)

	@property
	def fixed_matrix(self) -> np.ndarray:
		return self._fixed_matrix

	@property
	def compensation_matrix(self) -> np.ndarray:
		return self._comp_matrix

	@property
	def lever_arm(self) -> np.ndarray:
		return self._lever_arm.copy()

	def set_lever_arm(self, lever_arm_m) -> None:
		"""更新 IMU→LiDAR 杠杆臂并重发静态变换（通常只在启动时调用）。"""
		self._lever_arm = _as_vector3(lever_arm_m)
		if self._static_pub is not None:
			self._publish_lever_arm()

	def lever_arm_heave_m(self) -> float:
		"""杠杆臂在当前姿态下的垂向位移（m），由 tf2 刚体变换链给出。

		查询 ``level_frame -> lever_frame`` 的平移 z：该变换 = 动态姿态旋转 ∘ 杠杆臂平移，
		其 z 分量即杠杆臂引起的垂向位移。TF 不可用时用缓存的补偿矩阵等价计算。
		"""
		if not np.any(self._lever_arm):
			return 0.0
		if self._tf_buffer is not None:
			try:
				tr = self._tf_buffer.lookup_transform(
					self.level_frame, self.lever_frame, rospy.Time(0), rospy.Duration(0.0)
				)
				return float(tr.transform.translation.z)
			except Exception:
				pass
		# 等价回退：level <- tilt 的旋转为 C^T
		matrix = self._comp_matrix.T.astype(np.float64)
		return float((matrix @ self._lever_arm)[2])

	def update_attitude_deg(
		self,
		rot_angles_deg: np.ndarray,
		stamp: Optional["rospy.Time"] = None,
	) -> np.ndarray:
		"""更新动态姿态并发布动态 TF；返回内部使用的补偿矩阵。"""
		angles = np.asarray(rot_angles_deg, dtype=np.float32).reshape(-1)
		self._comp_matrix = attitude_compensation_matrix(angles)
		if self._dynamic_pub is not None:
			roll = math.radians(float(angles[0]) if angles.size > 0 else 0.0)
			pitch = math.radians(float(angles[1]) if angles.size > 1 else 0.0)
			qx, qy, qz, qw = _tft.quaternion_from_euler(roll, pitch, 0.0)
			# 补偿矩阵用于把 tilt 点云摆平，TF 方向性要求发布其逆变换（共轭）
			self._send(
				self._dynamic_pub,
				self.level_frame,
				self.tilt_frame,
				(-qx, -qy, -qz, qw),
				stamp,
			)
		return self._comp_matrix

	def _publish_fixed_tilt(self) -> None:
		if self._static_pub is None:
			return
		quat = _tft.quaternion_from_euler(0.0, math.radians(self._fixed_tilt_deg), 0.0)
		self._send(self._static_pub, self.tilt_frame, self.lidar_frame, quat, None)

	def _publish_lever_arm(self) -> None:
		"""发布 tilt_frame -> lever_frame 的纯平移静态变换。

		杠杆臂是船体坐标（`tilt_frame`，与船体对齐、已扣除安装倾角）下的
		IMU→LiDAR 位移，因此挂在 `tilt_frame` 而不是倾斜的 `lidar_frame` 上。
		"""
		if self._static_pub is None:
			return
		self._send(
			self._static_pub,
			self.tilt_frame,
			self.lever_frame,
			(0.0, 0.0, 0.0, 1.0),
			None,
			translation=self._lever_arm,
		)

	@staticmethod
	def _send(pub, parent: str, child: str, quat, stamp, translation=None) -> None:
		msg = TransformStamped()
		msg.header.stamp = stamp if stamp is not None else rospy.Time.now()
		msg.header.frame_id = parent
		msg.child_frame_id = child
		msg.transform.rotation.x = float(quat[0])
		msg.transform.rotation.y = float(quat[1])
		msg.transform.rotation.z = float(quat[2])
		msg.transform.rotation.w = float(quat[3])
		if translation is not None:
			msg.transform.translation.x = float(translation[0])
			msg.transform.translation.y = float(translation[1])
			msg.transform.translation.z = float(translation[2])
		pub.sendTransform(msg)
