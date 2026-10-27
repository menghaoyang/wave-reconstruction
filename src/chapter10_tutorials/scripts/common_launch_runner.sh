#!/usr/bin/env bash

# Shared helpers for launch-oriented batch scripts.

common_require_int() {
  local name="$1"
  local value="$2"
  if ! [[ "$value" =~ ^[0-9]+$ ]]; then
    echo "${name} must be integer, got: ${value}" >&2
    return 2
  fi
}

common_wait_master_ready() {
  local uri="$1"
  local max_wait="${2:-30}"
  local ok=0
  for _ in $(seq 1 "$max_wait"); do
    if ROS_MASTER_URI="$uri" rostopic list >/dev/null 2>&1; then
      ok=1
      break
    fi
    sleep 1
  done
  echo "$ok"
}

common_wait_topic_ready() {
  local uri="$1"
  local topic="$2"
  local max_wait="${3:-90}"
  local ok=0
  for _ in $(seq 1 "$max_wait"); do
    if ROS_MASTER_URI="$uri" rostopic info "$topic" >/dev/null 2>&1; then
      ok=1
      break
    fi
    sleep 1
  done
  echo "$ok"
}

common_kill_pids() {
  local pid
  for pid in "$@"; do
    if [[ -n "$pid" ]]; then
      kill "$pid" >/dev/null 2>&1 || true
      wait "$pid" >/dev/null 2>&1 || true
    fi
  done
}

common_kill_ros_nodes() {
  local uri="$1"
  shift
  if [[ "$#" -eq 0 ]]; then
    return 0
  fi
  ROS_MASTER_URI="$uri" rosnode kill "$@" >/dev/null 2>&1 || true
}

common_latest_stats_file() {
  local root_dir="$1"
  local prefix="$2"
  find "$root_dir" -maxdepth 2 -type f -name "${prefix}_stats.csv" -printf '%T@ %p\n' \
    | sort -nr | head -n 1 | awk '{print $2}'
}

common_wait_stats_file() {
  local root_dir="$1"
  local prefix="$2"
  local attempts="${3:-60}"
  local sleep_sec="${4:-2}"
  local stats=""
  for _ in $(seq 1 "$attempts"); do
    stats="$(common_latest_stats_file "$root_dir" "$prefix")"
    if [[ -n "$stats" && -f "$stats" ]]; then
      echo "$stats"
      return 0
    fi
    sleep "$sleep_sec"
  done
  return 1
}

common_wait_first_stats_row() {
  local stats_file="$1"
  local wait_sec="${2:-120}"
  local first=""
  for _ in $(seq 1 "$wait_sec"); do
    first="$(awk -F',' 'NR==2{print $1}' "$stats_file")"
    if [[ -n "$first" ]]; then
      echo "$first"
      return 0
    fi
    sleep 1
  done
  return 1
}