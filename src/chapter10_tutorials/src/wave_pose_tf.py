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
		# ROS 1 的 StaticTransformBroadcaster **不 latch**：只在构造时发一次，
		# RViz / 其它节点稍后订阅 /tf_static 就永远收不到，导致
		# /livox/lidar_rotated（frame_id=livox_frame）在 RViz 里 unknown frame。
		# 用 1 Hz 定时器重发静态变换（幂等、开销可忽略），保证后启动的节点可见。
		self._static_timer = rospy.Timer(
			rospy.Duration(1.0), self._republish_static)

	def _republish_static(self, _evt=None) -> None:
		"""周期重发静态变换（修复 tf_static 不 latch 导致的丢失）。"""
		try:
			self._publish_fixed_tilt()
			self._publish_lever_arm()
		except Exception:
			pass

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

	def update_level_rotation(self, R_level_tilted, stamp=None) -> None:
		"""把 ``level_frame -> tilt_frame`` 的旋转**直接**发布为动态 TF。

		R5.17：原来用 ``update_attitude_deg(rot_angles_deg)`` 发布欧拉角，而
		rot_angles_deg 来自 Mahony，其在 60° 倾斜安装下会绕重力轴漂移（roll 实测漂到
		−87.56°）。这里改为发布**真正用于补偿的旋转矩阵**，保证 RViz 看到的坐标系与
		`/livox/lidar_compensated` 完全一致。
		"""
		if self._dynamic_pub is None:
			return
		R = np.asarray(R_level_tilted, dtype=np.float64).reshape(3, 3)
		if _tft is not None:
			M4 = np.eye(4, dtype=np.float64)
			M4[:3, :3] = R
			q = np.asarray(_tft.quaternion_from_matrix(M4), dtype=np.float64)
		else:  # pragma: no cover
			return
		self._send(self._dynamic_pub, self.level_frame, self.tilt_frame,
		           (float(q[0]), float(q[1]), float(q[2]), float(q[3])), stamp)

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


# ---------------------------------------------------------------------------
# 无 orientation 字段的 IMU 姿态估计
#
# Livox 驱动的 /livox/imu 只填 angular_velocity 与 linear_acceleration，
# orientation 恒为 (0,0,0,0)。这里用 Mahony 互补滤波把两者融合成
# 「传感器 -> 水平面」的姿态四元数，供动态补偿使用。
# ---------------------------------------------------------------------------

def quaternion_normalize(q) -> np.ndarray:
	"""归一化四元数 (x, y, z, w)。"""
	arr = np.asarray(q, dtype=np.float64).reshape(-1)
	norm = float(np.linalg.norm(arr))
	if norm < 1e-12:
		return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
	return arr / norm


def quaternion_multiply(a, b) -> np.ndarray:
	"""四元数乘法 a ⊗ b（a、b 均为 (x, y, z, w)）。"""
	if _tft is not None:
		return np.asarray(_tft.quaternion_multiply(a, b), dtype=np.float64)
	ax, ay, az, aw = (float(v) for v in a)
	bx, by, bz, bw = (float(v) for v in b)
	return np.array(
		[
			aw * bx + ax * bw + ay * bz - az * by,
			aw * by - ax * bz + ay * bw + az * bx,
			aw * bz + ax * by - ay * bx + az * bw,
			aw * bw - ax * bx - ay * by - az * bz,
		],
		dtype=np.float64,
	)


def quaternion_inverse(q) -> np.ndarray:
	"""四元数逆（单位四元数取共轭）。"""
	if _tft is not None:
		return np.asarray(_tft.quaternion_inverse(q), dtype=np.float64)
	x, y, z, w = (float(v) for v in q)
	return quaternion_normalize(np.array([-x, -y, -z, w], dtype=np.float64))


def min_rotation_between(a, b) -> np.ndarray:
	"""把单位向量 a 转到单位向量 b 的**最小旋转**矩阵（Rodrigues，无扭转分量）。

	用途（R5.17）：Mahony 互补滤波只靠重力校正时，**绕重力轴（yaw）的旋转不可观测**，
	在 60° 倾斜安装下会表现为 roll 无界漂移（实测 TF 里 wave_level→livox_tilted 的
	roll 漂到 −87.56°，船不可能横摇 87°）。

	由于 yaw 对波浪估计毫无用处（我们本来就要剥离它），这里直接把相对旋转里
	"绕竖直轴的扭转"投影掉，只保留能改变重力方向的那部分（tilt）。
	返回的 R 满足 R @ a = b，且是最小旋转（旋转轴 ⊥ a）。
	"""
	aa = np.asarray(a, dtype=np.float64).reshape(3)
	bb = np.asarray(b, dtype=np.float64).reshape(3)
	na, nb = float(np.linalg.norm(aa)), float(np.linalg.norm(bb))
	if na < 1e-12 or nb < 1e-12:
		return np.eye(3, dtype=np.float64)
	aa = aa / na
	bb = bb / nb
	v = np.cross(aa, bb)
	c = float(np.dot(aa, bb))
	s = float(np.linalg.norm(v))
	if s < 1e-12:
		if c > 0.0:
			return np.eye(3, dtype=np.float64)
		# 完全反向：任取一条与 a 垂直的轴转 180°
		ax = np.array([1.0, 0.0, 0.0])
		if abs(aa[0]) > 0.9:
			ax = np.array([0.0, 1.0, 0.0])
		k = np.cross(aa, ax)
		k = k / max(float(np.linalg.norm(k)), 1e-12)
		return 2.0 * np.outer(k, k) - np.eye(3)
	k = v / s
	K = np.array([[0.0, -k[2], k[1]],
	              [k[2], 0.0, -k[0]],
	              [-k[1], k[0], 0.0]], dtype=np.float64)
	return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def _quat_conj(q) -> np.ndarray:
	"""四元数共轭 (−x, −y, −z, w)。"""
	x, y, z, w = np.asarray(q, dtype=np.float64).reshape(4)
	return np.array([-x, -y, -z, w], dtype=np.float64)


def _quat_mul(a, b) -> np.ndarray:
	"""四元数乘法 a ⊗ b（与 tf.transformations.quaternion_multiply 同序）。"""
	ax, ay, az, aw = np.asarray(a, dtype=np.float64).reshape(4)
	bx, by, bz, bw = np.asarray(b, dtype=np.float64).reshape(4)
	return np.array([
		aw * bx + ax * bw + ay * bz - az * by,
		aw * by - ax * bz + ay * bw + az * bx,
		aw * bz + ax * by - ay * bx + az * bw,
		aw * bw - ax * bx - ay * by - az * bz,
	], dtype=np.float64)


def quaternion_to_matrix3(q) -> np.ndarray:
	"""四元数 (x, y, z, w) → 3x3 旋转矩阵（列向量约定 p' = R p）。"""
	if _tft is not None:
		return np.asarray(_tft.quaternion_matrix(q)[:3, :3], dtype=np.float32)
	x, y, z, w = quaternion_normalize(q)
	xx, yy, zz = x * x, y * y, z * z
	xy, xz, yz = x * y, x * z, y * z
	wx, wy, wz = w * x, w * y, w * z
	return np.array(
		[
			[1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
			[2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
			[2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
		],
		dtype=np.float32,
	)


def _quat_from_rotvec(vec_rad) -> np.ndarray:
	"""旋转向量（rad）→ 四元数 (x, y, z, w)。"""
	v = np.asarray(vec_rad, dtype=np.float64).reshape(3)
	angle = float(np.linalg.norm(v))
	if angle < 1e-12:
		return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
	axis = v / angle
	if _tft is not None:
		return np.asarray(_tft.quaternion_about_axis(angle, axis), dtype=np.float64)
	half = 0.5 * angle
	sin_half = math.sin(half)
	return np.array([axis[0] * sin_half, axis[1] * sin_half, axis[2] * sin_half, math.cos(half)])


def attitude_from_accel_deg(ax: float, ay: float, az: float) -> np.ndarray:
	"""由加速度计（比力，传感器系）估计 roll/pitch（度）。

	假设静止或准静止（|a| ≈ g），返回 [roll, pitch, 0]，与
	``quaternion_from_euler(roll, pitch, 0)`` 得到的 sensor->level 姿态一致。
	"""
	norm = math.sqrt(ax * ax + ay * ay + az * az)
	if norm < 1e-9:
		return np.zeros(3, dtype=np.float32)
	roll = math.atan2(ay, az)
	pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
	return np.degrees([roll, pitch, 0.0]).astype(np.float32)


class ImuAttitudeEstimator:
	"""Mahony 互补滤波：角速度积分 + 重力方向校正。

	输入均为传感器系量（Livox /livox/imu 的 angular_velocity / linear_acceleration），
	输出 ``sensor -> level`` 姿态四元数 (x, y, z, w)。yaw 不可观测，保持初值不漂移
	（yaw 由积分给出，仅在本滤波器内部使用）。

	参数：
	  kp：重力校正比例增益 (1/s)。越大收敛越快，但越容易把波浪水平加速度当成倾角；
	      0.3~0.8 对应截止频率约 0.05~0.13 Hz，低于常见波浪频率。
	  ki：陀螺零偏积分增益 (1/s^2)，默认 0（不估零偏）。
	  accel_tolerance：|a| 与 g 的偏差容限 (m/s²)，超差（机动/自由落体）跳过重力校正。
	"""

	def __init__(
		self,
		kp: float = 0.5,
		ki: float = 0.0,
		accel_tolerance: float = 2.5,
		gravity: float = 9.80665,
		max_dt: float = 0.05,
	) -> None:
		self.kp = float(kp)
		self.ki = float(ki)
		self.accel_tolerance = float(accel_tolerance)
		self.gravity = float(gravity)
		self.max_dt = float(max_dt)
		self.q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
		self.bias = np.zeros(3, dtype=np.float64)
		self.last_stamp_s = None
		self.initialized = False

	def reset(self) -> None:
		self.q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
		self.bias = np.zeros(3, dtype=np.float64)
		self.last_stamp_s = None
		self.initialized = False

	def init_from_accel(self, ax: float, ay: float, az: float) -> bool:
		"""用首帧加速度直接初始化姿态（避免长时间收敛过渡）。"""
		norm = math.sqrt(ax * ax + ay * ay + az * az)
		if norm < 1e-6:
			return False
		roll = math.atan2(ay, az)
		pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
		if _tft is not None:
			q = _tft.quaternion_from_euler(roll, pitch, 0.0)
			self.q = quaternion_normalize(q)
		else:
			# 无 tf 时按 ZYX 手工构造
			self.q = quaternion_multiply(
				_quat_from_rotvec(np.array([0.0, pitch, 0.0])),
				_quat_from_rotvec(np.array([roll, 0.0, 0.0])),
			)
		self.initialized = True
		return True

	def update(
		self,
		stamp_s: float,
		gx: float,
		gy: float,
		gz: float,
		ax: float,
		ay: float,
		az: float,
	) -> np.ndarray:
		"""喂入一帧角速度(rad/s)与加速度(m/s²)，返回最新姿态四元数。"""
		stamp_s = float(stamp_s)
		if not self.initialized:
			self.init_from_accel(ax, ay, az)
			self.last_stamp_s = stamp_s
			return self.q
		if self.last_stamp_s is None:
			self.last_stamp_s = stamp_s
			return self.q
		dt = stamp_s - self.last_stamp_s
		self.last_stamp_s = stamp_s
		if not np.isfinite(dt) or dt <= 0.0:
			return self.q
		dt = min(dt, self.max_dt)

		gyro = np.array([gx, gy, gz], dtype=np.float64) - self.bias
		# 重力方向校正：预测的「上」方向在传感器系中的表示
		rot = quaternion_to_matrix3(self.q).astype(np.float64)
		up_pred = rot[2, :]  # R^T * [0,0,1]
		norm = math.sqrt(ax * ax + ay * ay + az * az)
		# Livox 驱动直接发布以 g 为单位的加速度（实测量级约 1），而仿真和
		# 常规 sensor_msgs/Imu 使用 m/s²（静止量级约 9.81）。姿态校正只用
		# 重力方向，因此按当前模长选择最近的参考量级，并让容差同步缩放。
		# 原实现固定与 9.80665 比较，导致 Livox 的每帧加速度都被拒绝，
		# Mahony 退化为纯陀螺积分，长时间运行后产生上百度假姿态。
		gravity_ref = (
			self.gravity
			if abs(norm - self.gravity) <= abs(norm - 1.0)
			else 1.0
		)
		tolerance = self.accel_tolerance * gravity_ref / self.gravity
		if norm > 1e-6 and abs(norm - gravity_ref) <= tolerance:
			up_meas = np.array([ax, ay, az], dtype=np.float64) / norm
			error = np.cross(up_meas, up_pred)
			if self.ki > 0.0:
				self.bias -= self.ki * error * dt
			gyro = gyro + self.kp * error

		self.q = quaternion_normalize(
			quaternion_multiply(self.q, _quat_from_rotvec(gyro * dt))
		)
		return self.q
