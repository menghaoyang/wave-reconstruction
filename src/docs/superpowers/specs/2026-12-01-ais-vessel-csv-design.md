# AIS Vessel Position in Estimator CSV

## Goal

Record the latest AIS position and speed for target vessel IMO 1052098 (MMSI 477306800) in each `wave_estimators_*.csv` row without misrepresenting stale or unavailable data as live.

## Existing Context

- `wave_estimators_csv.py` is the independent 1 Hz wide-table recorder and owns date/hour file segmentation.
- ROS currently has no GPS/GNSS/AIS/position/speed topic.
- AISStream provides a WebSocket PositionReport stream filtered by MMSI. Position reports include MMSI/UserID, latitude, longitude, SOG (knots), COG and a UTC second-of-minute field.
- AISStream requires an account API key and a bounding box. No key is configured in this environment.

## Design

1. Add an optional `wave_aisstream_bridge.py` ROS node using AISStream's WebSocket API. It filters MMSI `477306800` and PositionReport, validates coordinates, and publishes a normalized `Float64MultiArray` on `/wave/ais_target`.
2. Load the API key only from a local file (`~/.config/wave/aisstream_api_key`, mode 0600 recommended). Never place the key in launch args, ROS params, logs, or CSV.
3. If the key file is absent, the bridge logs one actionable warning and exits cleanly; this must not block the rest of the wave system. If connected, it reconnects with bounded exponential backoff and continues publishing only target-vessel position reports.
4. Extend `wave_estimators_csv.py` with one AIS subscriber/cache and append columns for target MMSI, latitude, longitude, SOG knots, COG degrees, receive timestamp, receive age, and freshness/validity. At each normal CSV tick, include latest values; absent values are NaN, age is -1, validity is 0. Keep the existing hourly/date rolling behavior unchanged.
5. Keep the AIS bridge optional in launch, controlled by an enable arg. Default enabled so the feature activates as soon as the local API key is provisioned; missing key is a soft failure.

## Data Contract

`/wave/ais_target` `Float64MultiArray` layout label:

`mmsi,latitude_deg,longitude_deg,sog_kn,cog_deg,received_epoch_sec`

The first value is the MMSI represented as an exact integer-valued float. SOG sentinel 102.3 and COG sentinel 360 are normalized to NaN. Receive time is local Unix epoch seconds, not the AIS message's second-of-minute field.

CSV columns appended at the end:

`ais_mmsi,ais_latitude_deg,ais_longitude_deg,ais_sog_kn,ais_cog_deg,ais_received_epoch_sec,ais_age_sec,ais_valid`

`ais_valid=1` only when the target report has valid coordinates and age is within configurable `ais_fresh_timeout_sec`; stale last-known values may remain present but are explicitly marked invalid and expose their age.

## Failure Behavior

- Missing/invalid key: bridge reports a warning and exits; CSV still records NaN/-1/0 AIS fields.
- Other MMSI, invalid PositionReport, or out-of-range coordinates: ignore the message.
- WebSocket disconnect: reconnect with backoff; previously cached position ages naturally and becomes stale.
- Missing websocket dependency: clear launch-time/runtime warning; no crash of the recorder or main wave node.

## Acceptance Criteria

- Parser tests cover target MMSI selection, metadata fallback, invalid coordinates/report, AIS unavailable SOG/COG sentinels, and subscription filter shape.
- CSV tests cover no-data defaults, fresh data, stale data and row/header length alignment.
- Full existing test suite passes.
- Launch XML and Python sources compile.
- Production config has AIS bridge enabled but without a key produces no false live values and does not stop recording.
