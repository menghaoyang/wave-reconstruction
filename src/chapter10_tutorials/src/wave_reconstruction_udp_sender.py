#!/usr/bin/env python3
"""UDP 波要素发送模块。"""

import socket
from typing import Optional

import rospy


class WaveUdpSender:
	"""将波要素按约定格式通过 UDP 发送。"""

	def __init__(self, enable: bool, target_ip: str, target_port: int) -> None:
		self.enable = bool(enable)
		self.target_ip = str(target_ip)
		self.target_port = int(target_port)
		self.sock: Optional[socket.socket] = None
		if not self.enable:
			return
		try:
			self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
			rospy.loginfo("[wave][udp] enabled -> %s:%d", self.target_ip, self.target_port)
		except Exception as exc:
			self.sock = None
			self.enable = False
			rospy.logerr("[wave][udp] socket init failed: %s", exc)

	@staticmethod
	def build_payload(tp_s: float, hs_m: float, dir_deg: float) -> bytes:
		dir_i = int(round(float(dir_deg))) % 360
		text = f"$WAVE,{float(tp_s):.3f},{float(hs_m):.3f},{dir_i:03d}"
		return text.encode("ascii", errors="strict")

	def send(self, tp_s: float, hs_m: float, dir_deg: float) -> bool:
		if (not self.enable) or (self.sock is None):
			return False
		try:
			payload = self.build_payload(tp_s, hs_m, dir_deg)
			self.sock.sendto(payload, (self.target_ip, self.target_port))
			return True
		except Exception as exc:
			rospy.logwarn_throttle(5.0, "[wave][udp] send failed: %s", exc)
			return False
