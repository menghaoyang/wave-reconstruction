#!/usr/bin/env python3
"""波浪要素十口径滚动 CSV 记录器。

只做一件事：把论文《稀疏点云下海浪要素多口径估计的精度与适用边界》所用的
**5 个波高口径 + 2 个周期口径 + 3 个浪向口径**，按固定节拍滚动落盘成宽表 CSV，
便于离线评估、口径对照与回归。

设计取舍：
  * 不进入主节点热路径：独立订阅各 /wave/* 话题，主节点卡顿不会丢记录；
  * 不依赖同步快照：每个口径独立记录"最新值 + 数据年龄"，避免某一链路
    缺失时整行被拖成 NaN；
  * 滚动：按行数/体积切分 part 文件，并按会话保留策略清理旧目录。

口径与话题索引对照（以 wave_reconstruction.py 的 layout 注释为准）：

  波高 ① 时域 4σ      /wave/params_hs_ts      [0] Hs_4sigma_ts_m
  波高 ② 时域 SIG     /wave/params_hs_tdsig   [0] Hs_tdsig_m
  波高 ③ 上跨零点     /wave/params_zc         [0] Hs_h13_m
  波高 ④ 集合谱 Hm0   /wave/probe_grid_params [0] Hm0_m
  波高 ⑤ LSE Hm0      /wave/lse_spectrum      [2] hm0_m
  周期 ④ 集合谱双峰   /wave/params_tp_dual    [0] Tp_wind_s, [1] Tp_swell_s
  周期 ⑤ LSE 双峰     /wave/lse_spectrum      [8] tp_wind_a, [9] tp_swell_a
  浪向 ⑤ LSE          /wave/dir_lse           [0] dir_deg
  浪向 3′ 探针阵列    /wave/probe_dir         [0] dir_deg
  浪向 3″ 梯度        /wave/grad_dir          [0] dir_deg (mod 180)

注意：字段顺序以运行时 `layout.dim[0].label` 为准。以下两处源码注释已过时，
本文件按**实测 layout** 编写：
  /wave/params_zc         实为 6 字段（含尾部 Tm_zc_s）
  /wave/probe_grid_params 实为 5 字段（含 Tm_zc_s，n_probes 顺延至 [3]/[4]）
"""

import csv
import math
import os
import re
import shutil
import threading
import time
from collections import OrderedDict
from datetime import datetime, timedelta

import rospy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Float64MultiArray

import wave_data_layout as layout
import wave_ais
from wave_pose_tf import ImuAttitudeEstimator


def _quat_to_euler_deg(q) -> tuple:
    """四元数 (x,y,z,w) → (roll, pitch, yaw) 度（ZYX 顺序，与 ROS 惯例一致）。"""
    x, y, z, w = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
    # roll (x 轴)
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    # pitch (y 轴)，夹紧防数值溢出
    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    # yaw (z 轴)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def _at(values, index, default=float("nan")):
    """安全取数：索引缺失或非有限值时返回 default。"""
    try:
        if values is None or index >= len(values):
            return default
        value = float(values[index])
        return value if value == value else default  # NaN 透传为 default
    except Exception:
        return default


class WaveEstimatorsCsv:
    """订阅十口径话题并按固定节拍滚动写宽表 CSV。"""

    #: 每个话题 -> (回调键, 期望字段名仅用于日志)
    TOPICS = OrderedDict(
        [
            ("hs_ts", "/wave/params_hs_ts"),
            ("tdsig", "/wave/params_hs_tdsig"),
            ("zc", "/wave/params_zc"),
            ("probe_grid", "/wave/probe_grid_params"),
            ("tp_dual", "/wave/params_tp_dual"),
            ("lse", "/wave/lse_spectrum"),
            ("lse_ab", "/wave/lse_spectrum_ab"),
            ("dir_lse", "/wave/dir_lse"),
            ("probe_dir", "/wave/probe_dir"),
            ("grad_dir", "/wave/grad_dir"),
        ]
    )

    def __init__(self) -> None:
        self.rate_hz = max(0.1, float(rospy.get_param("~rate_hz", 1.0)))
        self.fresh_timeout_sec = max(1.0, float(rospy.get_param("~fresh_timeout_sec", 30.0)))
        self.max_rows_per_file = max(1000, int(rospy.get_param("~max_rows_per_file", 5000000)))
        self.max_file_mb = max(1.0, float(rospy.get_param("~max_file_mb", 2048.0)))
        self.session_subdir_enable = bool(rospy.get_param("~session_subdir_enable", True))
        self.session_keep_count = int(rospy.get_param("~session_keep_count", 0))
        self.session_keep_days = float(rospy.get_param("~session_keep_days", 30.0))
        self.prefix = str(rospy.get_param("~prefix", "wave_estimators"))
        # R6.35：时间分片时长（秒）。每段另起一个新文件，段起点对齐到
        # 「本地午夜 + 整数倍」，所以默认 3600 就是整点换文件。
        # 目录按段的**日期**分（YYYY-MM-DD），文件名带 YYYYMMDD_HHMM。
        self.segment_sec = max(60.0, float(
            rospy.get_param("~segment_sec", layout.DEFAULT_SEG_SEC)))

        root_dir = os.path.expanduser(
            str(rospy.get_param("~output_dir", os.path.expanduser("~/wave_data")))
        )
        self._root_dir = root_dir
        # 当前段状态（由 `_ensure_segment` 维护）
        self._seg_tag = ""
        self._seg_date = ""
        self.output_dir = root_dir

        self._lock = threading.Lock()
        self._latest = {key: None for key in self.TOPICS}  # key -> (recv_wall_t, [data])
        # AIS 数据与一般口径分开缓存：PositionReport 到达频率不固定，CSV 每秒
        # 采样「最新 fix + age」，不把陈旧坐标误标为实时值。
        self.ais_topic = str(rospy.get_param("~ais_topic", "/wave/ais_target"))
        self.ais_target_mmsi = int(rospy.get_param(
            "~ais_target_mmsi", wave_ais.DEFAULT_TARGET_MMSI))
        self.ais_fresh_timeout_sec = max(1.0, float(rospy.get_param(
            "~ais_fresh_timeout_sec", 180.0)))
        self._ais_lock = threading.Lock()
        self._ais_latest = None
        self._rows_written = 0
        self._part_index = 0
        self._file_rows = 0
        self._fp = None
        self._writer = None
        self._last_info_t = 0.0
        self._write_dropped = 0
        self._last_cleanup_t = 0.0

        self._cleanup_old_sessions()
        self._ensure_segment()

        # ── R6.32：UDP 实际发送的 3 个数（Tp / Hs / dir）**单独**落盘 ──
        # 与主宽表**同样滚动**（同一 session 目录、同一 part 编号规则、同一
        # 行数/体积阈值），但**不混进主表**：主表是 1 Hz 全口径快照，UDP 表是
        # 「真正发出去的帧」，两者语义不同，混表会被误读成同一时刻的对应关系。
        self.udp_csv_enable = bool(rospy.get_param("~udp_csv_enable", True))
        self.udp_topic = str(rospy.get_param("~udp_topic", "/wave/params_udp"))
        self.udp_prefix = str(rospy.get_param("~udp_prefix", "wave_udp"))
        self.udp_max_rows_per_file = max(
            1000, int(rospy.get_param("~udp_max_rows_per_file", self.max_rows_per_file)))
        self.udp_max_file_mb = max(
            1.0, float(rospy.get_param("~udp_max_file_mb", self.max_file_mb)))
        # 写入节流：UDP 发送失败时 `last_udp_send_time` 不推进 ⇒ stage_c 每帧重试
        # ⇒ `params_udp` 会高频发布。节流保证 ~1 Hz 一行，不把文件写爆。
        self.udp_min_interval_sec = max(
            0.0, float(rospy.get_param("~udp_min_interval_sec", 0.9)))
        self._udp_lock = threading.Lock()
        self._udp_fp = None
        self._udp_writer = None
        self._udp_path = ""
        self._udp_dir = ""
        self._udp_seg_tag = ""
        self._udp_part_index = 0
        self._udp_file_rows = 0
        self._udp_rows_written = 0
        self._udp_dropped = 0
        self._udp_last_write_t = 0.0
        if self.udp_csv_enable:
            self._ensure_udp_segment()
            rospy.Subscriber(
                self.udp_topic,
                Float32MultiArray,
                self._make_udp_cb(),
                queue_size=10,
            )

        for key, topic in self.TOPICS.items():
            rospy.Subscriber(topic, Float32MultiArray, self._make_cb(key), queue_size=1)

        rospy.Subscriber(self.ais_topic, Float64MultiArray,
                         self._make_ais_cb(), queue_size=1)

        # R6.26：两路 IMU 姿态角（用于互相校验）。
        # /livox/imu 的 orientation 实测**全零**，/wit/imu 有有效四元数；
        # 为了让两者**可比**，统一用同一个 Mahony 互补滤波（同一算法、同一 kp/ki）
        # 从 angular_velocity + linear_acceleration 估姿态，而不是直接读 orientation。
        self._imu_lock = threading.Lock()
        self._imu_att = {
            "livox": ImuAttitudeEstimator(kp=0.2, ki=0.0),
            "wit": ImuAttitudeEstimator(kp=0.2, ki=0.0),
        }
        self._imu_euler = {
            "livox": (float("nan"), float("nan"), float("nan")),
            "wit": (float("nan"), float("nan"), float("nan")),
        }
        self._imu_recv_t = {"livox": None, "wit": None}
        self.imu_livox_topic = str(rospy.get_param("~imu_livox_topic", "/livox/imu"))
        self.imu_wit_topic = str(rospy.get_param("~imu_wit_topic", "/wit/imu"))
        rospy.Subscriber(self.imu_livox_topic, Imu,
                         self._make_imu_cb("livox"), queue_size=1)
        rospy.Subscriber(self.imu_wit_topic, Imu,
                         self._make_imu_cb("wit"), queue_size=1)

        self._timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self._on_timer)
        rospy.loginfo(
            "[wave][est_csv] 十口径滚动记录 -> %s (%.1f Hz, %d 列)",
            self.output_dir,
            self.rate_hz,
            len(self._header()),
        )
        if self.udp_csv_enable:
            rospy.loginfo(
                "[wave][udp_csv] UDP 发送值单独滚动记录 -> %s (事件驱动, 节流 %.2fs, %d 列)",
                self._udp_path,
                self.udp_min_interval_sec,
                len(self._udp_header()),
            )
        rospy.on_shutdown(self.close)

    # ------------------------------------------------------------------ 订阅
    def _make_cb(self, key):
        def _cb(msg: Float32MultiArray) -> None:
            try:
                data = list(msg.data)
            except Exception:
                return
            with self._lock:
                self._latest[key] = (time.time(), data)

        return _cb

    def _make_ais_cb(self):
        """接收 AIS 桥的标准化数组 [mmsi,lat,lon,sog,cog,recv_epoch,ais_second]。"""

        def _cb(msg: Float32MultiArray) -> None:
            try:
                d = list(msg.data)
                if len(d) < 6:
                    return
                mmsi = int(float(d[0]))
                lat, lon = float(d[1]), float(d[2])
                sog, cog = float(d[3]), float(d[4])
                received = float(d[5])
                ais_second = float(d[6]) if len(d) > 6 else float("nan")
                if mmsi != self.ais_target_mmsi:
                    return
                if not (math.isfinite(lat) and -90.0 <= lat <= 90.0
                        and math.isfinite(lon) and -180.0 <= lon <= 180.0
                        and math.isfinite(received) and received > 0.0):
                    return
                if not (math.isfinite(sog) and 0.0 <= sog <= 102.2):
                    sog = float("nan")
                if not (math.isfinite(cog) and 0.0 <= cog < 360.0):
                    cog = float("nan")
                fix = {
                    "mmsi": mmsi,
                    "latitude_deg": lat,
                    "longitude_deg": lon,
                    "sog_kn": sog,
                    "cog_deg": cog,
                    "received_epoch_sec": received,
                    "ais_second": ais_second,
                }
            except (TypeError, ValueError, OverflowError):
                return
            with self._ais_lock:
                self._ais_latest = fix

        return _cb

    def _ais_snapshot(self, now=None):
        """Return 8 CSV fields; stale fixes retain values but `ais_valid=0`."""
        now = time.time() if now is None else float(now)
        with self._ais_lock:
            fix = dict(self._ais_latest) if self._ais_latest is not None else None
        if fix is None:
            return [self.ais_target_mmsi, float("nan"), float("nan"),
                    float("nan"), float("nan"), float("nan"), -1.0, 0]
        received = float(fix["received_epoch_sec"])
        age = max(0.0, now - received)
        valid = int(age <= self.ais_fresh_timeout_sec)
        return [
            int(fix["mmsi"]), float(fix["latitude_deg"]),
            float(fix["longitude_deg"]), float(fix["sog_kn"]),
            float(fix["cog_deg"]), received, age, valid,
        ]

    # ------------------------------------------------------------------ 落盘
    def _header(self):
        return [
            "t_sec",
            # 健康度
            "fresh_count",
            "worst_age_s",
            # ① 时域 4σ
            "hs_ts_4sigma_m",
            "hs_ts_sigma_m",
            "hs_ts_n_probes",
            "hs_ts_span_sec",
            # ② 时域 SIG
            "hs_tdsig_m",
            "tdsig_a_m",
            "tdsig_sigma_m",
            "tdsig_n_probes",
            "tdsig_span_sec",
            # ③ 上跨零点（R6.31：已删 zc_tp_spec_s —— 与 pg_tp_spec_s 同源
            #   （同一个 _probe_spectrum、同一份 probe_series），R6.29 起计算
            #   已合并，保留两列只是重复信息。集合谱 Tp 统一看 pg_tp_spec_s。
            #   此处 5 字段，对应 /wave/params_zc 的索引 0,2,3,4,5（跳过 1）。
            "hs_h13_m",
            "zc_hm0_spec_m",
            "zc_n_waves",
            "zc_valid_probes",
            "zc_tm_zc_s",
            # ④ 集合谱（probe_grid，5 字段：Hm0,Tp_spec,Tm_zc,n_used,n_total）
            "pg_hm0_m",
            "pg_tp_spec_s",
            "pg_tm_zc_s",
            "pg_n_probes_used",
            "pg_n_probes_total",
            # 周期 ④ 集合谱双峰
            "tp_wind_pg_s",
            "tp_swell_pg_s",
            "tp_split_pg_s",
            "tp_valley_pg",
            "tp_n_peaks_pg",
            # ⑤ LSE 谱
            "lse_dir_deg",
            "lse_sigma_deg",
            # R6.34：同帧 A/B 对照（`lse_spec_dir_ab_enable` 时才有值）。
            # 与 `lse_dir_deg` 同帧、同输入、同缓存状态，只差方向扫描的
            # 0~180 / 0~360。默认关闭时恒为 NaN。
            "lse_dir_ab_deg",
            "lse_hm0_m",
            "lse_tp_s",
            "lse_tm01_s",
            "lse_rss_norm",
            "lse_n_samples",
            "lse_span_sec",
            # 周期 ⑤ LSE 双峰
            "tp_wind_lse_s",
            "tp_swell_lse_s",
            # 浪向 ⑤ 独立 dir_lse
            "dir_lse_deg",
            "dir_lse_rss",
            "dir_lse_sigma_deg",
            "dir_lse_n_samples",
            # 浪向 3′ 探针阵列
            "probe_dir_deg",
            "probe_dir_corr_x",
            "probe_dir_corr_y",
            "probe_dir_baseline_x_m",
            "probe_dir_baseline_y_m",
            # 浪向 3″ 梯度
            "grad_dir_deg",
            "grad_dir_conf",
            "grad_dir_n_frames",
            "grad_dir_window_sec",
            # R6.26 两路 IMU 姿态角（度，互补滤波，同算法保证可比）
            # 用途：/livox/imu 是动态补偿的来源；/wit/imu 作为独立参照，
            # 两者同期对比即可发现某一个 IMU 的零偏漂移/安装松动。
            "imu_livox_roll_deg",
            "imu_livox_pitch_deg",
            "imu_livox_yaw_deg",
            "imu_wit_roll_deg",
            "imu_wit_pitch_deg",
            "imu_wit_yaw_deg",
            # R6.36：IMO 1052098 / MMSI 477306800 的 AIS 快照。
            # SOG 单位 knots；age 是本地墙钟距最后 AIS PositionReport 的秒数；
            # valid=1 表示 fix 未过期且坐标有效，过期时保留最后值但 valid=0。
            "ais_mmsi",
            "ais_latitude_deg",
            "ais_longitude_deg",
            "ais_sog_kn",
            "ais_cog_deg",
            "ais_received_epoch_sec",
            "ais_age_sec",
            "ais_valid",
        ]

    def _open_new_part(self) -> None:
        self._close_fp()
        header = self._header()
        while True:
            name = layout.filename_from_tag(self.prefix, self._seg_tag,
                                            part=self._part_index, ext=".csv")
            self._path = os.path.join(self.output_dir, name)
            need_header = (not os.path.exists(self._path) or
                           os.path.getsize(self._path) == 0)
            if need_header:
                break
            with open(self._path, "r", newline="") as existing_fp:
                existing_header = next(csv.reader(existing_fp), None)
            if existing_header == header:
                break
            self._part_index += 1
        self._fp = open(self._path, "a", newline="")
        self._writer = csv.writer(self._fp)
        if need_header:
            self._writer.writerow(header)
            self._fp.flush()
        self._file_rows = 0

    def _ensure_segment(self) -> None:
        """若当前时间已进入新的时间段（跨小时 / 跨天），切目录并重置 part 序号。

        R6.35：把「目录按启动时刻」改为「目录按段内日期 + 文件名带段标签」。
        旧的 session_tag 目录会在服务连续运行多天时把几天的数据混在一个文件夹里
        （实测 `2026-11-27_065003/` 内混有 11-27~12-01 四天）。

        段未变时**什么都不做**（因此稳态零开销）；段变了才关旧文件、建新目录、
        从 part000 重新开始，保证「一个文件只存一段（≤segment_sec）的数据」。
        """
        now = time.time()
        _s, date_str, tag = layout.segment_of(now, self.segment_sec)
        if tag == self._seg_tag:
            return
        target_dir = (os.path.join(self._root_dir, date_str)
                      if self.session_subdir_enable else self._root_dir)
        try:
            os.makedirs(target_dir, exist_ok=True)
        except OSError as exc:
            rospy.logwarn("[wave][est_csv] 建目录 %s 失败: %s", target_dir, exc)
            target_dir = self._root_dir
        prev = self._seg_tag
        self._seg_tag = tag
        self._seg_date = date_str
        self.output_dir = target_dir
        self._part_index = 0
        self._open_new_part()
        rospy.loginfo("[wave][est_csv] %s时段 %s -> %s",
                      "新" if prev else "初始", tag, self._path)

    def _close_fp(self) -> None:
        if self._fp is not None:
            try:
                self._fp.flush()
                self._fp.close()
            except Exception:
                pass
        self._fp = None
        self._writer = None

    def _need_rotate(self) -> bool:
        if self._file_rows >= self.max_rows_per_file:
            return True
        try:
            return os.path.getsize(self._path) >= self.max_file_mb * 1024.0 * 1024.0
        except OSError:
            return False

    # -------------------------------------------------- UDP 专用滚动表（R6.32）
    def _udp_header(self):
        """UDP 专用表头：只记「真正发出去的 3 个数」+ 时间 + 发送结果。"""
        return [
            "t_sec",        # 墙钟时间（与主表同一时间基准，可直接对齐）
            "tp_s",         # UDP 包第 1 字段
            "hs_m",         # UDP 包第 2 字段
            "dir_deg",      # UDP 包第 3 字段
            "send_ok",      # 1=实际发送成功, 0=发送失败（socket 异常/未连接）
        ]

    def _open_new_udp_part(self) -> None:
        self._close_udp_fp()
        name = layout.filename_from_tag(self.udp_prefix, self._udp_seg_tag,
                                        part=self._udp_part_index, ext=".csv")
        self._udp_path = os.path.join(self._udp_dir, name)
        need_header = (
            (not os.path.exists(self._udp_path)) or os.path.getsize(self._udp_path) == 0
        )
        self._udp_fp = open(self._udp_path, "a", newline="")
        self._udp_writer = csv.writer(self._udp_fp)
        if need_header:
            self._udp_writer.writerow(self._udp_header())
            self._udp_fp.flush()
        self._udp_file_rows = 0

    def _ensure_udp_segment(self) -> None:
        """UDP 表的时间分段（与主表同一套规则，但独立维护 part 序号）。"""
        now = time.time()
        _s, date_str, tag = layout.segment_of(now, self.segment_sec)
        if tag == self._udp_seg_tag:
            return
        target_dir = (os.path.join(self._root_dir, date_str)
                      if self.session_subdir_enable else self._root_dir)
        try:
            os.makedirs(target_dir, exist_ok=True)
        except OSError:
            target_dir = self._root_dir
        self._udp_seg_tag = tag
        self._udp_part_index = 0
        # 目录与主表一致（同一 now 算出来），这里只负责自己的文件句柄
        self._udp_dir = target_dir
        self._open_new_udp_part()
        rospy.loginfo("[wave][udp_csv] 新时段 %s -> %s", tag, self._udp_path)

    def _close_udp_fp(self) -> None:
        if self._udp_fp is not None:
            try:
                self._udp_fp.flush()
                self._udp_fp.close()
            except Exception:
                pass
        self._udp_fp = None
        self._udp_writer = None

    def _udp_need_rotate(self) -> bool:
        if self._udp_file_rows >= self.udp_max_rows_per_file:
            return True
        try:
            return (
                os.path.getsize(self._udp_path)
                >= self.udp_max_file_mb * 1024.0 * 1024.0
            )
        except OSError:
            return False

    def _make_udp_cb(self):
        """UDP 回调：**事件驱动**写入（每收到一帧 params_udp 写一行）。

        选择回调驱动而非定时采样，是因为 UDP 表要回答的问题是
        「实际发出去的是什么」，而 `_try_send_udp_from_snapshot` 每次调用都会
        发布一次 params_udp（含发送失败的重试），所以按事件写才不会漏帧或被
        主表 1 Hz 节拍抹平。
        """

        def _cb(msg: Float32MultiArray) -> None:
            data = list(msg.data)
            if len(data) < 3:
                return
            now = time.time()
            # 节流：失败重试期间 params_udp 可能高频发布
            if (now - self._udp_last_write_t) < self.udp_min_interval_sec:
                return
            self._udp_last_write_t = now
            send_ok = int(bool(data[3])) if len(data) > 3 else -1
            row = [now, float(data[0]), float(data[1]), float(data[2]), send_ok]
            with self._udp_lock:
                try:
                    self._ensure_udp_segment()
                    if self._udp_need_rotate():
                        self._udp_part_index += 1
                        self._open_new_udp_part()
                        rospy.loginfo(
                            "[wave][udp_csv] 滚动到新分片: %s", self._udp_path
                        )
                    self._udp_writer.writerow(row)
                    self._udp_fp.flush()
                    self._udp_file_rows += 1
                    self._udp_rows_written += 1
                except Exception as exc:
                    self._udp_dropped += 1
                    rospy.logwarn_throttle(
                        10.0, "[wave][udp_csv] 写失败(%d 次): %s",
                        self._udp_dropped, exc,
                    )

        return _cb

    def _cleanup_old_sessions(self) -> None:
        """删除过期的**日期目录**；保留数与保留天数两个条件同时满足才删除。

        R6.35：目录已从「会话启动时刻」改为「日期」。这里同时兼容两种命名，
        以免迁移过渡期把旧目录当成垃圾删掉：
          · ``YYYY-MM-DD``（新，按天）
          · ``YYYY-MM-DD_HHMMSS``（旧，按会话启动时刻）
        """
        if not (self.session_keep_count > 0 or self.session_keep_days > 0.0):
            return
        if not os.path.isdir(self._root_dir):
            return
        pattern_day = re.compile(r"^\d{4}-\d{2}-\d{2}$")
        pattern_sess = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{6}$")
        candidates = sorted(
            d
            for d in os.listdir(self._root_dir)
            if (pattern_day.match(d) or pattern_sess.match(d))
            and os.path.isdir(os.path.join(self._root_dir, d))
        )
        if not candidates:
            return
        keep = set(candidates)
        if self.session_keep_count > 0 and len(candidates) > self.session_keep_count:
            keep &= set(candidates[-self.session_keep_count :])
        if self.session_keep_days > 0.0:
            cutoff_date = (datetime.now().date()
                           - timedelta(days=self.session_keep_days))
            alive = set()
            for name in candidates:
                try:
                    if pattern_day.match(name):
                        date_value = datetime.strptime(name, "%Y-%m-%d")
                        if date_value.date() >= cutoff_date:
                            alive.add(name)
                    else:
                        date_value = datetime.strptime(name, "%Y-%m-%d_%H%M%S")
                        if date_value.date() >= cutoff_date:
                            alive.add(name)
                except ValueError:
                    alive.add(name)
            keep &= alive
        for name in candidates:
            if name in keep:
                continue
            target = os.path.join(self._root_dir, name)
            try:
                shutil.rmtree(target)
                rospy.loginfo("[wave][est_csv] 已清理旧会话目录: %s", target)
            except Exception as exc:
                rospy.logwarn("[wave][est_csv] 清理失败 %s: %s", target, exc)

    def _make_imu_cb(self, which: str):
        """构造某一路 IMU 的回调：用互补滤波估姿态并缓存欧拉角。"""
        est = self._imu_att[which]

        def _cb(msg: Imu) -> None:
            try:
                stamp_s = msg.header.stamp.to_sec()
                if not (stamp_s > 0.0):
                    stamp_s = time.time()
                g = msg.angular_velocity
                a = msg.linear_acceleration
                if not all(math.isfinite(v) for v in (g.x, g.y, g.z, a.x, a.y, a.z)):
                    return
                if (abs(g.x) + abs(g.y) + abs(g.z)) < 1e-12 and \
                        (abs(a.x) + abs(a.y) + abs(a.z)) < 1e-12:
                    return                     # 全零帧（传感器未就绪）直接跳过
                q = est.update(stamp_s, g.x, g.y, g.z, a.x, a.y, a.z)
                if q is None:
                    return
                euler = _quat_to_euler_deg(q)
                with self._imu_lock:
                    self._imu_euler[which] = euler
                    self._imu_recv_t[which] = time.time()
            except Exception:
                return

        return _cb

    def _imu_triplet(self, which: str):
        """取某一路 IMU 的 (roll,pitch,yaw) 度；超过 fresh_timeout 则返回 NaN。"""
        with self._imu_lock:
            t = self._imu_recv_t.get(which)
            e = self._imu_euler.get(which, (float("nan"),) * 3)
        if t is None or (time.time() - t) > self.fresh_timeout_sec:
            return (float("nan"),) * 3
        return e

    def _on_timer(self, _event) -> None:
        with self._lock:
            snapshot = dict(self._latest)
        now = time.time()
        last_cleanup_t = getattr(self, "_last_cleanup_t", 0.0)
        if (hasattr(self, "session_keep_count")
                and hasattr(self, "session_keep_days")
                and now - last_cleanup_t >= 18000.0):
            self._last_cleanup_t = now
            self._cleanup_old_sessions()

        def data(key):
            item = snapshot.get(key)
            return item[1] if item else None

        def age(key):
            item = snapshot.get(key)
            return (now - item[0]) if item else float("inf")

        fresh = sum(1 for key in self.TOPICS if age(key) <= self.fresh_timeout_sec)
        worst = max(age(key) for key in self.TOPICS)
        worst_out = worst if worst != float("inf") else -1.0

        hs_ts, tdsig, zc = data("hs_ts"), data("tdsig"), data("zc")
        pg, tp_dual, lse = data("probe_grid"), data("tp_dual"), data("lse")
        lse_ab = data("lse_ab")
        dir_lse, probe_dir, grad_dir = data("dir_lse"), data("probe_dir"), data("grad_dir")

        row = [
            now,
            fresh,
            worst_out,
            # ①
            _at(hs_ts, 0), _at(hs_ts, 1), _at(hs_ts, 2, 0.0), _at(hs_ts, 3),
            # ②
            _at(tdsig, 0), _at(tdsig, 1), _at(tdsig, 2), _at(tdsig, 3, 0.0), _at(tdsig, 4),
            # ③（R6.31：跳过 index 1 = Tp_spec_s，该列已删，统一用 pg_tp_spec_s）
            _at(zc, 0), _at(zc, 2), _at(zc, 3, 0.0), _at(zc, 4, 0.0), _at(zc, 5),
            # ④
            _at(pg, 0), _at(pg, 1), _at(pg, 2), _at(pg, 3, 0.0), _at(pg, 4, 0.0),
            # 周期 ④
            _at(tp_dual, 0), _at(tp_dual, 1), _at(tp_dual, 2), _at(tp_dual, 3), _at(tp_dual, 4, 0.0),
            # ⑤
            _at(lse, 0), _at(lse, 1), _at(lse_ab, 0), _at(lse, 2), _at(lse, 3), _at(lse, 4),
            _at(lse, 5), _at(lse, 6, 0.0), _at(lse, 7),
            # 周期 ⑤
            _at(lse, 8), _at(lse, 9),
            # 浪向 ⑤
            _at(dir_lse, 0), _at(dir_lse, 1), _at(dir_lse, 2), _at(dir_lse, 3, 0.0),
            # 浪向 3′
            _at(probe_dir, 0), _at(probe_dir, 3), _at(probe_dir, 4),
            _at(probe_dir, 5), _at(probe_dir, 6),
            # 浪向 3″
            _at(grad_dir, 0), _at(grad_dir, 1), _at(grad_dir, 2, 0.0), _at(grad_dir, 3),
        ]
        # R6.26：两路 IMU 姿态角（互补滤波同一算法）
        row.extend(self._imu_triplet("livox"))
        row.extend(self._imu_triplet("wit"))
        row.extend(self._ais_snapshot(now=now))

        try:
            # R6.35：先确保在正确的时段/日期文件里（跨小时或跨天会切目录+重开）
            self._ensure_segment()
            if self._need_rotate():
                self._part_index += 1
                self._open_new_part()
                rospy.loginfo("[wave][est_csv] 滚动到新分片: %s", self._path)
            self._writer.writerow(row)
            self._fp.flush()
            self._file_rows += 1
            self._rows_written += 1
        except Exception as exc:
            self._write_dropped += 1
            rospy.logwarn_throttle(10.0, "[wave][est_csv] 写失败(%d 次): %s", self._write_dropped, exc)
            return

        if now - self._last_info_t >= 60.0:
            self._last_info_t = now
            rospy.loginfo(
                "[wave][est_csv] 已写 %d 行, 当前分片 %s, 新鲜链路 %d/%d",
                self._rows_written,
                os.path.basename(self._path),
                fresh,
                len(self.TOPICS),
            )

    def close(self) -> None:
        try:
            self._timer.shutdown()
        except Exception:
            pass
        self._close_fp()
        with self._udp_lock:
            self._close_udp_fp()
        rospy.loginfo("[wave][est_csv] 关闭，共写 %d 行 -> %s", self._rows_written, self.output_dir)
        if self.udp_csv_enable:
            rospy.loginfo(
                "[wave][udp_csv] 关闭，共写 %d 行（丢弃 %d）-> %s",
                self._udp_rows_written,
                self._udp_dropped,
                self._udp_path,
            )


def main() -> None:
    rospy.init_node("wave_estimators_csv", anonymous=False)
    WaveEstimatorsCsv()
    rospy.spin()


if __name__ == "__main__":
    main()
