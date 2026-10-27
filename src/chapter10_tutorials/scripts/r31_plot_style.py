#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.1 绘图公共样式：中文字体与负号显示。

import r31_plot_style  # 必须在 import matplotlib.pyplot 之前
"""
import matplotlib

matplotlib.rcParams["font.sans-serif"] = [
    "Noto Sans CJK JP", "Droid Sans Fallback", "DejaVu Sans",
]
matplotlib.rcParams["axes.unicode_minus"] = False  # ASCII 减号，避免 U+2212 缺字形
