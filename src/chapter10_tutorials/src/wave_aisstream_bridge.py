#!/usr/bin/env python3
"""Optional AISStream bridge for the configured target vessel.

Reads the API key from a local 0600 file (default:
``~/.config/wave/aisstream_api_key``), subscribes to AISStream PositionReport
messages filtered by MMSI, and publishes normalized data to ``/wave/ais_target``.

If the key is missing or permissions are loose, this node exits cleanly. The
wave recorder continues normally and writes invalid/NaN AIS columns.
"""
import asyncio
import json
import os
import stat
import time

import rospy
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

try:
    import wave_ais
except ImportError:  # catkin devel-space wrapper executes this source file by path
    import sys
    import rospkg
    sys.path.insert(0, os.path.join(rospkg.RosPack().get_path(
        "chapter10_tutorials"), "src"))
    import wave_ais


def read_api_key(path):
    """Return a key from an owner-only file, or empty string if unavailable."""
    path = os.path.expanduser(str(path))
    try:
        mode = stat.S_IMODE(os.stat(path).st_mode)
        if mode & 0o077:
            rospy.logerr("[aisstream] API key file must be mode 0600: %s", path)
            return ""
        with open(path, "r", encoding="utf-8") as fp:
            return fp.read().strip()
    except OSError:
        return ""


async def stream(api_key, target_mmsi, output_topic):
    try:
        import websockets
    except ImportError:
        rospy.logerr("[aisstream] Missing python3-websockets; install the ROS runtime dependency")
        return

    pub = rospy.Publisher(output_topic, Float64MultiArray, queue_size=1)
    payload = wave_ais.subscription_payload(api_key, target_mmsi)
    backoff = 1.0

    while not rospy.is_shutdown():
        try:
            # Compression is negotiated because AISStream applies bandwidth
            # limits to uncompressed connections. Only one MMSI is subscribed.
            async with websockets.connect(
                    wave_ais.AISSTREAM_URL,
                    compression="deflate",
                    ping_interval=20,
                    ping_timeout=20,
                    close_timeout=5,
                    max_size=1024 * 1024) as ws:
                await ws.send(json.dumps(payload, separators=(",", ":")))
                rospy.loginfo("[aisstream] Connected; target MMSI=%d -> %s",
                              target_mmsi, output_topic)
                backoff = 1.0
                while not rospy.is_shutdown():
                    try:
                        raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                    except asyncio.TimeoutError:
                        continue
                    try:
                        packet = json.loads(raw)
                    except (TypeError, ValueError):
                        rospy.logwarn_throttle(30.0, "[aisstream] Ignored malformed JSON frame")
                        continue
                    fix = wave_ais.parse_position_report(
                        packet, target_mmsi=target_mmsi,
                        received_epoch=time.time())
                    if fix is None:
                        continue
                    msg = Float64MultiArray()
                    msg.layout.dim = [MultiArrayDimension(
                        label=("mmsi,latitude_deg,longitude_deg,sog_kn,cog_deg,"
                               "received_epoch_sec,ais_second"),
                        size=7, stride=7)]
                    msg.data = [
                        float(fix["mmsi"]),
                        float(fix["latitude_deg"]),
                        float(fix["longitude_deg"]),
                        float(fix["sog_kn"]),
                        float(fix["cog_deg"]),
                        float(fix["received_epoch_sec"]),
                        float(fix["ais_second"]),
                    ]
                    pub.publish(msg)
                    rospy.loginfo_throttle(
                        60.0,
                        "[aisstream] target fix lat=%.5f lon=%.5f SOG=%s kn",
                        fix["latitude_deg"], fix["longitude_deg"],
                        ("%.1f" % fix["sog_kn"])
                        if fix["sog_kn"] == fix["sog_kn"] else "unavailable")
        except Exception as exc:
            if rospy.is_shutdown():
                break
            rospy.logwarn_throttle(
                30.0, "[aisstream] connection lost; reconnect in %.0fs: %s",
                backoff, exc)
            await asyncio.sleep(backoff)
            backoff = min(60.0, backoff * 2.0)


def main():
    rospy.init_node("aisstream_bridge", anonymous=False)
    key_path = rospy.get_param(
        "~api_key_file", os.path.expanduser("~/.config/wave/aisstream_api_key"))
    key = read_api_key(key_path)
    if not key:
        rospy.logwarn(
            "[aisstream] No usable API key at %s; AIS CSV columns will remain NaN. "
            "Create a mode-0600 key file to enable target AIS.", key_path)
        return

    target_mmsi = int(rospy.get_param(
        "~target_mmsi", wave_ais.DEFAULT_TARGET_MMSI))
    output_topic = str(rospy.get_param("~output_topic", "/wave/ais_target"))
    asyncio.run(stream(key, target_mmsi, output_topic))


if __name__ == "__main__":
    main()
