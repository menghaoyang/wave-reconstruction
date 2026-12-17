#!/usr/bin/env python3
"""AISStream target-vessel subscription and PositionReport normalization.

This module is deliberately independent of rospy and WebSocket libraries so its
parsing contract can be tested offline. AISStream reports SOG in knots; its
AIS unavailable sentinels are SOG=102.3 and COG=360 degrees.
"""
import math


AISSTREAM_URL = "wss://stream.aisstream.io/v0/stream"
DEFAULT_TARGET_MMSI = 477306800  # IMO 1052098, CM SHANG HAI


def subscription_payload(api_key: str, target_mmsi: int = DEFAULT_TARGET_MMSI) -> dict:
    """Build the AISStream subscription for a single target vessel."""
    key = str(api_key or "").strip()
    if not key:
        raise ValueError("AISStream API key is empty")
    mmsi = int(target_mmsi)
    if mmsi < 100000000 or mmsi > 999999999:
        raise ValueError("MMSI must be a nine-digit integer")
    return {
        "APIKey": key,
        # AISStream requires a bounding box even when filtering by MMSI. This
        # global box lets the vessel be followed anywhere without polling REST.
        "BoundingBoxes": [[[-90.0, -180.0], [90.0, 180.0]]],
        "FiltersShipMMSI": [str(mmsi)],
        "FilterMessageTypes": ["PositionReport"],
    }


def _number(value):
    try:
        n = float(value)
    except (TypeError, ValueError, OverflowError):
        return float("nan")
    return n if math.isfinite(n) else float("nan")


def parse_position_report(message: dict, target_mmsi: int = DEFAULT_TARGET_MMSI,
                          received_epoch: float = None):
    """Extract one valid target PositionReport or return ``None``.

    Return keys:
      ``mmsi``, ``latitude_deg``, ``longitude_deg``, ``sog_kn``, ``cog_deg``,
      ``received_epoch_sec`` (local receive time), and ``ais_second`` (AIS
      UTC-second-of-minute field; not a full epoch timestamp).

    Coordinates may come from the typed PositionReport object or, if omitted
    there, from AISStream's normalized MetaData. SOG/COG may be unavailable
    while position is still valid, so their sentinels become NaN without
    discarding the position fix.
    """
    if not isinstance(message, dict) or message.get("MessageType") != "PositionReport":
        return None
    body = message.get("Message")
    report = body.get("PositionReport") if isinstance(body, dict) else None
    if not isinstance(report, dict):
        return None

    metadata = message.get("MetaData")
    metadata = metadata if isinstance(metadata, dict) else {}
    try:
        mmsi = int(report.get("UserID", metadata.get("MMSI")))
    except (TypeError, ValueError, OverflowError):
        return None
    if mmsi != int(target_mmsi):
        return None
    if report.get("Valid") is False:
        return None

    lat = _number(report.get("Latitude", metadata.get("Latitude")))
    lon = _number(report.get("Longitude", metadata.get("Longitude")))
    if not (math.isfinite(lat) and -90.0 <= lat <= 90.0):
        return None
    if not (math.isfinite(lon) and -180.0 <= lon <= 180.0):
        return None

    sog = _number(report.get("Sog"))
    if not (math.isfinite(sog) and 0.0 <= sog <= 102.2):
        sog = float("nan")

    cog = _number(report.get("Cog"))
    if not (math.isfinite(cog) and 0.0 <= cog < 360.0):
        cog = float("nan")

    ais_second = _number(report.get("Timestamp"))
    if not (math.isfinite(ais_second) and 0.0 <= ais_second <= 60.0):
        ais_second = float("nan")

    if received_epoch is None:
        import time
        received_epoch = time.time()
    received_epoch = _number(received_epoch)
    if not math.isfinite(received_epoch) or received_epoch <= 0.0:
        return None

    return {
        "mmsi": mmsi,
        "latitude_deg": lat,
        "longitude_deg": lon,
        "sog_kn": sog,
        "cog_deg": cog,
        "received_epoch_sec": received_epoch,
        "ais_second": ais_second,
    }
