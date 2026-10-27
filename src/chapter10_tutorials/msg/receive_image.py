#!/usr/bin/env python3

"""
UDP 图片接收器（ROS1 / rospy）

协议需与 send_image.py 对应：
1) 首先接收一个仅包含分包数量的报文（ASCII，十进制），如：b"123"
2) 之后接收若干数据包，每个包格式为：b"{idx}:{len}:" + payload
   - idx 为分包序号，从 0 开始
   - len 为该分包 payload 的字节数
   - payload 为 JPEG 的一段二进制切片

完整接收后将所有 payload 依序拼接为 JPEG 数据，并发布为 sensor_msgs/CompressedImage。
可配置参数（ROS 参数）：
- ~bind_ip: 绑定地址（默认 0.0.0.0）
- ~port:    监听端口（默认 5000）
- ~topic:   发布的压缩图像话题（默认 /udp/image/compressed）
- ~queue_size: 发布队列大小（默认 1）
- ~socket_timeout: 每次等待数据的超时秒数（默认 2.0）

注意：为了与发送端保持一致，发送端使用 JPEG 压缩。
"""

import socket
import threading
import time
from typing import Dict, Tuple

import rospy
import numpy as np
import cv2
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge


class UDPImageReceiver:
	def __init__(self):
		# ROS params
		self.bind_ip = rospy.get_param("~bind_ip", "0.0.0.0")
		self.port = int(rospy.get_param("~port", 5000))
		self.topic = rospy.get_param("~topic", "/udp/image/compressed")
		self.image_topic = rospy.get_param("~image_topic", "/udp/image")
		self.queue_size = int(rospy.get_param("~queue_size", 1))
		self.socket_timeout = float(rospy.get_param("~socket_timeout", 2.0))

		self.pub = rospy.Publisher(self.topic, CompressedImage, queue_size=self.queue_size)
		self.image_pub = rospy.Publisher(self.image_topic, Image, queue_size=self.queue_size)
		self.bridge = CvBridge()

		# UDP socket
		self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
		self.sock.settimeout(self.socket_timeout)
		self.sock.bind((self.bind_ip, self.port))
		rospy.loginfo(f"UDP receiver bound on {self.bind_ip}:{self.port}")

		self._stop_event = threading.Event()
		self._thread = threading.Thread(target=self._loop, daemon=True)
		self._thread.start()

	def shutdown(self):
		self._stop_event.set()
		try:
			self.sock.close()
		except Exception:
			pass
		if self._thread.is_alive():
			self._thread.join(timeout=1.0)

	def _recv_packet(self) -> Tuple[bytes, Tuple[str, int]]:
		data, addr = self.sock.recvfrom(65535)
		return data, addr

	def _loop(self):
		while not rospy.is_shutdown() and not self._stop_event.is_set():
			try:
				# 1) 等待头包（分包数量）
				header_data, addr = self._recv_packet()
				text = None
				try:
					text = header_data.decode("utf-8")
				except Exception:
					# 如果第一包不是 header（极端情况），丢弃并继续等待下一帧
					rospy.logwarn_once("First packet is not header; dropping and resyncing.")
					continue

				if ":" in text:
					# 发送端协议中，header 不含冒号
					rospy.logwarn_once("Got non-header text as first packet; resyncing.")
					continue

				try:
					total_chunks = int(text.strip())
				except ValueError:
					rospy.logwarn_once(f"Header not an integer: {text!r}; resyncing.")
					continue

				if total_chunks <= 0:
					rospy.logwarn("Invalid total_chunks <= 0; resyncing.")
					continue

				rospy.logdebug(f"Expecting {total_chunks} chunks from {addr}")

				# 2) 接收各分包
				received: Dict[int, bytes] = {}
				bytes_received = 0
				start_time = time.time()

				while len(received) < total_chunks and not rospy.is_shutdown():
					try:
						pkt, _ = self._recv_packet()
					except socket.timeout:
						rospy.logwarn("Timeout while receiving chunks; discarding current frame.")
						received.clear()
						break

					# 解析形如 b"idx:len:" + payload
					colon1 = pkt.find(b":")
					if colon1 == -1:
						rospy.logdebug("Packet missing first colon; skipping.")
						continue
					colon2 = pkt.find(b":", colon1 + 1)
					if colon2 == -1:
						rospy.logdebug("Packet missing second colon; skipping.")
						continue

					try:
						idx = int(pkt[:colon1].decode("utf-8"))
						declared_len = int(pkt[colon1 + 1:colon2].decode("utf-8"))
					except Exception:
						rospy.logdebug("Failed to parse packet header; skipping.")
						continue

					payload = pkt[colon2 + 1:]
					if declared_len != len(payload):
						rospy.logdebug(f"Length mismatch for chunk {idx}: declared {declared_len}, got {len(payload)}; skipping chunk.")
						continue

					if 0 <= idx < total_chunks and idx not in received:
						received[idx] = payload
						bytes_received += len(payload)

				if len(received) != total_chunks:
					# 未完整收到，跳过该帧
					continue

				duration = (time.time() - start_time) * 1000.0
				rospy.loginfo(f"Received image: {total_chunks} chunks, {bytes_received} bytes in {duration:.1f} ms from {addr[0]}:{addr[1]}")

				# 3) 组装 JPEG 数据并发布 CompressedImage
				jpeg_bytes = b"".join(received[i] for i in range(total_chunks))

				msg = CompressedImage()
				msg.header.stamp = rospy.Time.now()
				msg.format = "jpeg"
				msg.data = jpeg_bytes
				self.pub.publish(msg)

				# 终端打印确认信息（除了 log 外再直接 print 一份，确保用户能看到）
				rospy.loginfo(f"Published CompressedImage size={len(jpeg_bytes)} bytes -> {self.topic}")
				print(f"[udp_image_receiver] published {len(jpeg_bytes)} bytes to {self.topic} at {msg.header.stamp.to_sec():.3f}")

				# 4) 解码 JPEG 并发布未压缩的 sensor_msgs/Image
				try:
					np_arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
					cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
					if cv_img is None:
						raise ValueError("cv2.imdecode returned None")

					img_msg = self.bridge.cv2_to_imgmsg(cv_img, encoding="bgr8")
					img_msg.header.stamp = msg.header.stamp
					self.image_pub.publish(img_msg)
					rospy.loginfo(f"Published raw Image {cv_img.shape[1]}x{cv_img.shape[0]} -> {self.image_topic}")
				except Exception as e:
					rospy.logerr(f"Failed to decode and publish raw Image: {e}")

			except socket.timeout:
				# 空闲等待
				continue
			except Exception as e:
				rospy.logerr(f"UDP receive error: {e}")
				# 轻微等待避免打爆日志
				rospy.sleep(0.05)


def main():
	rospy.init_node("udp_image_receiver")
	node = UDPImageReceiver()
	rospy.on_shutdown(node.shutdown)
	rospy.loginfo("udp_image_receiver started.")
	rospy.spin()


if __name__ == "__main__":
	main()

