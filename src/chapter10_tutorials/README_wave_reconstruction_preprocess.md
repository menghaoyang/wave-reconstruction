# wave_reconstruction_preprocess 模块说明

## 作用
点云预处理与最佳帧选择：
- x 窗口过滤
- 固定 Y 轴旋转（ROS `tf.transformations.rotation_matrix`）
- 姿态反补偿并在 rotated 基础上继续计算（ROS `tf.transformations.euler_matrix`）
- z 分位/MAD 预过滤
- 每秒择优帧

## 核心函数/类
- `preprocess_points(...)`：统一入口，返回 x 过滤后再固定旋转的点云、基于 rotated 的补偿点云、跳过原因与计数；可选 `fixed_rot_matrix` 直接使用 ROS tf 静态变换给出的旋转矩阵
- `apply_prefilter_mad(...)`：对进入 B 队列前的点云执行 z 分位/MAD 预过滤
- `BestFrameSelector`：按秒保留点数最多的帧，并支持超时兜底

## 相关模块
- `wave_pose_tf.py`：封装 `tf2_ros` 静态/动态变换广播与 `tf.transformations` 矩阵生成；`PoseTfBridge` 提供 `fixed_matrix` 与 `compensation_matrix`。

## 返回约定
- `preprocess_points` 的 `reason`：`ok`/`x_empty`
- `apply_prefilter_mad` 的 `reason`：`ok`/`prefilter_empty`/`mad_empty`
- `skips`：用于 debug 统计；预过滤/MAD 计数现在由 `apply_prefilter_mad` 返回

## 代码位置
- `src/chapter10_tutorials/src/wave_reconstruction_preprocess.py`
- `src/chapter10_tutorials/src/wave_pose_tf.py`
