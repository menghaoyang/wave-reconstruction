#!/usr/bin/env bash
# R2.8 后处理包装：PREFIX 可覆盖（默认自动发现最新 r28_ 前缀）
cd "$(dirname "$0")"
PREFIX="${1:-}" python3 postprocess_round28.py
