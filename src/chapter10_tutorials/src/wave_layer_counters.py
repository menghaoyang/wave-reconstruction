# -*- coding: utf-8 -*-
"""R3.12：处理链逐层点数计数器（定位 n_pts 1-3 损耗语句）。

各层调用 LayerCounters.inst().bump(layer_name, npts, nan=...)；
每 20 s 以 loginfo 输出一行全层摘要（帧数/平均点数/点数直方图/NaN 累计）。
进程内单例：接收器与处理器各自实例化，日志带节点名前缀可区分。
"""

import collections
import threading

import rospy


class LayerCounters(object):
    _inst = None
    _inst_lock = threading.Lock()

    @classmethod
    def inst(cls):
        if cls._inst is None:
            with cls._inst_lock:
                if cls._inst is None:
                    cls._inst = cls()
        return cls._inst

    def __init__(self):
        self.lock = threading.Lock()
        self.layers = collections.defaultdict(
            lambda: {"n": 0, "pts": 0, "nan": 0, "hist": collections.Counter()}
        )
        self._last_log = 0.0

    def bump(self, layer, npts, nan=0):
        """记录一层的一次观测：npts=该层看到的点数，nan=其中 NaN 点数。"""
        try:
            with self.lock:
                d = self.layers[layer]
                d["n"] += 1
                d["pts"] += int(npts)
                d["nan"] += int(nan)
                d["hist"][int(npts)] += 1
                last = self._last_log
        except Exception:
            return
        # 节流日志（锁外判断避免长持锁）
        try:
            now = rospy.get_time()
        except Exception:
            return
        if now - last >= 20.0:
            with self.lock:
                self._last_log = now
                parts = []
                for k in sorted(self.layers):
                    d = self.layers[k]
                    hist = dict(sorted(d["hist"].items()))
                    parts.append(
                        "%s:n=%d avg=%.2f hist=%s nan=%d"
                        % (k, d["n"], d["pts"] / max(d["n"], 1), hist, d["nan"])
                    )
            try:
                rospy.loginfo("[LAYER] %s", " | ".join(parts))
            except Exception:
                pass
