# AIS Vessel CSV Implementation Plan

> **For agentic workers:** Work task by task using the native execution method authorized by the user. Each task follows TDD.

**Goal:** Add the target vessel's latest AIS coordinates and speed to the rolling estimator CSV.

**Architecture:** A small ROS bridge consumes AISStream PositionReport messages filtered by MMSI 477306800 and publishes one normalized ROS array. The existing estimator CSV node snapshots the latest message with receive age/freshness, preserving NaN defaults and its existing date/hour rotation.

**Tech Stack:** ROS 1 Noetic, Python 3.8, `websockets` Python package, `std_msgs/Float64MultiArray`, Python `unittest`.

**Spec:** [AIS design](../specs/2026-12-01-ais-vessel-csv-design.md)

## Global Constraints

- API key is read from `~/.config/wave/aisstream_api_key`; never place it in code, launch params, logs, or CSV.
- Target MMSI is 477306800 (IMO 1052098); SOG is knots.
- A stale/absent AIS fix must be identifiable; do not describe stale data as live.
- The bridge is optional and its absence must not prevent wave recording.
- Preserve the existing daily/hourly rolling CSV layout.

## Review Focus

- Other vessels must never overwrite the selected target fix: parser test filters by MMSI.
- AIS unavailable speed/COG sentinels must become NaN while retaining valid coordinates: parser test.
- Stale data must be marked invalid and have increasing age: CSV cache tests.
- Missing key must not stop launch/CSV output: bridge startup test or manual smoke check.
- Segment rollover must preserve the appended columns: existing segment tests plus header/row length test.

---

### Task 1: AIS parsing and normalized ROS message

**Files:**
- Create: `src/chapter10_tutorials/src/wave_ais.py`
- Create: `src/chapter10_tutorials/scripts/wave_aisstream_bridge.py`
- Modify: `src/chapter10_tutorials/CMakeLists.txt`
- Modify: `src/chapter10_tutorials/package.xml`
- Test: `tools/test_aisstream_vessel.py`

**Produces:**
- `subscription_payload(api_key: str, target_mmsi: int) -> dict`
- `parse_position_report(message: dict, target_mmsi: int, received_epoch: float) -> dict | None`
- Normalized `/wave/ais_target` Float64MultiArray: `[mmsi,lat,lon,sog_kn,cog_deg,received_epoch_sec]`

- [ ] Keep the existing failing parser tests and add any bridge subscription edge-case test needed.
- [ ] Run `python3 -m unittest tools.test_aisstream_vessel -v`; confirm missing parser behavior fails.
- [ ] Implement parser: target MMSI only, valid coordinate ranges, report validity, SOG 102.3/COG 360 to NaN, metadata coordinate fallback.
- [ ] Implement optional reconnecting WebSocket bridge with compression enabled, key-file loading, bounded exponential reconnect and no secret logging.
- [ ] Install the node through `catkin_install_python`, declare `python3-websockets` runtime dependency.
- [ ] Re-run the focused tests and a parser-only smoke test.

### Task 2: CSV snapshot and freshness

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_estimators_csv.py`
- Test: `tools/test_ais_csv_columns.py`

**Produces:**
- Subscriber to configurable `~ais_topic` (default `/wave/ais_target`).
- Eight appended columns: MMSI, lat, lon, SOG, COG, received epoch, age seconds, validity.
- Configurable `~ais_fresh_timeout_sec` (default 180 s).

- [ ] Write failing tests for absent fix defaults, valid fresh fix, and stale fix age/validity.
- [ ] Run the focused test and confirm it fails on the missing columns/cache.
- [ ] Implement thread-safe latest-fix cache and row extension; retain last-known values but set `ais_valid=0` when stale.
- [ ] Verify CSV header count equals row count for no-data and populated rows.

### Task 3: Launch and local secret setup

**Files:**
- Modify: `src/chapter10_tutorials/launch/wave_reconstruction.launch`
- Modify: `start_wave_livox.sh`
- Create: `src/docs/aisstream_setup.md`

- [ ] Add `aisstream_enable`, target MMSI, topic, key-file and freshness args; default bridge enabled but missing key is a soft, clear warning.
- [ ] Load a local key file only if it exists and has owner-only permissions; export only to child processes.
- [ ] Document creating the key file with mode 0600; no real key goes in the repository.
- [ ] Parse launch XML and run Python compilation checks.

### Task 4: Full validation

- [ ] Run `python3 -m unittest tools.test_aisstream_vessel tools.test_ais_csv_columns -v`.
- [ ] Run full suite: `python3 -m unittest discover -s tools -p 'test_*.py'`.
- [ ] Verify launch startup without key leaves wave recording running and AIS columns NaN/age -1/valid 0.
- [ ] With a user-provisioned key, verify the bridge logs target reports without logging the key; do not claim live AIS is verified until this succeeds.
