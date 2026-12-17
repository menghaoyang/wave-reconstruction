#!/usr/bin/env python3
import socket

import rospy
from std_msgs.msg import String


def _to_int(value, default: int) -> int:
    try:
        return int(value)
    except Exception:
        return int(default)


def _to_str(value, default: str) -> str:
    try:
        return str(value)
    except Exception:
        return str(default)


def main() -> None:
    rospy.init_node("udp_camera_bridge", anonymous=False)

    # 必须监听 0.0.0.0 或者具体网卡地址，不要监听 127.0.0.1
    ip = _to_str(rospy.get_param("~udp_ip", "192.168.100.51"), "192.168.100.51")
    port = _to_int(rospy.get_param("~udp_port", 1234), 1234)
    topic = _to_str(rospy.get_param("~image_name_topic", "/wave/image_name"), "/wave/image_name")
    buffer_size = _to_int(rospy.get_param("~buffer_size", 1024), 1024)

    pub = rospy.Publisher(topic, String, queue_size=20)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((ip, port))
    sock.settimeout(0.5)

    rospy.loginfo("[udp_camera_bridge] 正在监听 %s:%d，发布到 %s", ip, port, topic)

    try:
        while not rospy.is_shutdown():
            try:
                data, addr = sock.recvfrom(buffer_size)
            except socket.timeout:
                continue

            text = data.decode("utf-8", errors="replace").strip()
            pub.publish(String(data=text))
            rospy.loginfo("[udp_camera_bridge] 收到 %s -> %s", addr, text)
    finally:
        sock.close()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
