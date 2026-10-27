# 海浪生成器（wave_irregular_publisher）便携包

ISSC 波谱 CDF 逆变换生成不规则波面点云，通过 UDP 发送给拟合端。单文件自包含，无项目内本地依赖。

## 依赖

- Ubuntu 20.04 + ROS Noetic（roscore / rospy / std_msgs / sensor_msgs）
- python3-numpy

## 文件

| 文件 | 用途 |
|---|---|
| `wave_irregular_publisher.py` | 生成器主程序（含 ISSC 谱、方向谱离散化 dir_spread_deg/dir_n_sub、Hs/浪向段级切换 regenerate） |
| `wave_irregular_publisher_udp.launch` | 双机 UDP 模式（推荐，B 机 fitter 配套） |
| `wave_irregular_publisher.launch` | 本地 ROS topic 模式（备用） |

## 用法

launch 文件需在 ROS 包内使用（放到任意 catkin 包的 launch/ 目录），或直接 python3 运行主程序。

### 双机 UDP 模式（当前实验架构）

A 机（生成端，本程序）：

```bash
roscore &
# 方式一：launch（需置于某个 catkin 包的 launch/ 下并 source 后）
roslaunch wave_irregular_publisher_udp.launch udp_target_ip:=<B机IP> hs:=4.0 width_y:=70.0 backface_density:=0.0
# 方式二：直接运行（参数经 rosparam，参照 launch 内 <param> 段）
python3 wave_irregular_publisher.py
```

B 机（接收端）需运行对应的 UDP lidar bridge + fitter（不在本包内）。

### 关键参数（launch arg，均可用 `arg:=value` 覆盖）

| 参数 | 默认 | 说明 |
|---|---|---|
| `udp_target_ip` / `udp_target_port` | 192.168.1.100 / 5000 | 目标 B 机地址/端口 |
| `hs` | 0.5 | 有效波高 (m)，运行中可段级切换（sea_state_schedule） |
| `issc_dir_deg` | 0.0 | 主浪向 (deg) |
| `sea_state_dir_list` | 空 | 段级浪向序列（如 "5,45,90,135,175"） |
| `sea_state_schedule` | 空 | 段级 Hs 序列（如 "4.0,4.0,4.0"） |
| `sea_state_duration` / `transition_duration` | 900 / 60 | 段长/过渡 (s) |
| `issc_n_components` | 10 | 频率分量数 N |
| `length_x` / `width_y` | 300 / 30 | 波场尺寸 (m) |
| `x_offset` | -50 | x 起始偏移 (m) |
| `n_points` / `rate` | 4500 / 10 | 每帧点数 / 发布率 (Hz) |
| `backface_density` | 1.0 | 背波面点密度（0=仅迎波面） |
| `dir_spread_deg` / `dir_n_sub` | 0 / 3 | 方向谱展宽（短峰波；0=长峰）/ 每频率方向子波数 |
| `issc_enable` / `jonswap_enable` | true / false | 谱型选择（ISSC/JONSWAP） |
| `issc_bimodal_*` | — | 双峰谱扩展 |

## 版本

对应 catkin_ws 仓库 master@22936d1（v30.7 系，含方向谱离散化与段级 Hs/浪向 regenerate）。
