#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.1 Task1 验证：WanderHoleField 多游走空洞场（离线，不依赖 roscore）。

断言：
  1) count=4 → 4 个互异初始中心且都在 bounds 内
  2) 兼容-初始：count=1 初始中心 == 旧算法 default_rng(seed+1) 先 x 后 y
  3) 兼容-步进：count=1, step_m=0.1 连续 100 步 == 旧公式独立复刻轨迹
  4) 确定性 + 反射：同参数双实例轨迹逐点相等；窄边界 step 后仍在 bounds
  5) apply：双圆并集剔除正确，圆外保留
  6) 防清空：单圆盖住全部点 → 返回原始数组
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
import wave_irregular_publisher_portable as g

BOUNDS = (-4.4, 4.4, -4.4, 4.4)


def legacy_init(seed, bounds):
    rng0 = np.random.default_rng(seed + 1)
    return (float(rng0.uniform(bounds[0], bounds[1])),
            float(rng0.uniform(bounds[2], bounds[3])))


def legacy_trace(cx, cy, seed, step_m, bounds, n):
    rng = np.random.default_rng(seed)
    x_lo, x_hi, y_lo, y_hi = bounds
    for _ in range(n):
        th = float(rng.uniform(0.0, 2.0 * math.pi))
        cx += step_m * math.cos(th)
        cy += step_m * math.sin(th)
        if cx < x_lo:
            cx = 2.0 * x_lo - cx
        elif cx > x_hi:
            cx = 2.0 * x_hi - cx
        if cy < y_lo:
            cy = 2.0 * y_lo - cy
        elif cy > y_hi:
            cy = 2.0 * y_hi - cy
    return cx, cy


def main():
    # 1) count=4
    f4 = g.WanderHoleField(4, 1.5, 0.1, 0.02, 2027, BOUNDS)
    c4 = f4.centers()
    assert c4.shape == (4, 2), c4.shape
    assert len({(r[0], r[1]) for r in c4.tolist()}) == 4, "初始中心须互异"
    assert all(BOUNDS[0] <= c[0] <= BOUNDS[1] and BOUNDS[2] <= c[1] <= BOUNDS[3] for c in c4)
    print("1 count=4 初始中心 OK", c4.tolist())

    # 2) 兼容-初始
    f1 = g.WanderHoleField(1, 1.5, 0.1, 0.02, 2027, BOUNDS)
    exp = legacy_init(2027, BOUNDS)
    got = tuple(f1.centers()[0])
    assert got == exp, (got, exp)
    print("2 count=1 初始兼容 OK", got)

    # 3) 兼容-步进（宽边界，无反射触发）
    wide = (-50.0, 50.0, -50.0, 50.0)
    f1w = g.WanderHoleField(1, 1.5, 0.1, 0.02, 2027, wide)
    c0 = tuple(f1w.centers()[0])
    for _ in range(100):
        f1w.step()
    got = tuple(f1w.centers()[0])
    exp = legacy_trace(c0[0], c0[1], 2027, 0.1, wide, 100)
    assert got == exp, (got, exp)
    print("3 count=1 步进兼容 OK", got)

    # 4) 确定性 + 反射（步长 < 界宽，反射必回界内；旧版单次反射公式在
    #    步长 > 界宽时同样会出界——保持与旧实现一致，此处不测退化场景）
    fa = g.WanderHoleField(2, 1.5, 0.1, 0.02, 99, BOUNDS)
    fb = g.WanderHoleField(2, 1.5, 0.1, 0.02, 99, BOUNDS)
    for _ in range(50):
        fa.step()
        fb.step()
    assert np.array_equal(fa.centers(), fb.centers()), "同参数轨迹须逐点相等"
    narrow = (-1.5, 1.5, -1.5, 1.5)
    fn = g.WanderHoleField(1, 0.1, 0.1, 0.02, 7, narrow)
    for _ in range(500):
        fn.step()
        c = fn.centers()[0]
        assert narrow[0] <= c[0] <= narrow[1] and narrow[2] <= c[1] <= narrow[3], c
    print("4 确定性+反射 OK")

    # 5) apply 双圆并集
    xs, ys = np.meshgrid(np.linspace(-4, 4, 33), np.linspace(-4, 4, 33))
    xs, ys = xs.ravel().copy(), ys.ravel().copy()
    f2 = g.WanderHoleField(2, 1.0, 0.0, 0.0, 5, BOUNDS)
    f2._c[0] = (0.0, 0.0)   # 直接放置已知中心
    f2._c[1] = (3.0, 3.0)
    rx, ry = f2.apply(xs, ys)
    keep = (xs ** 2 + ys ** 2 > 1.0) & ((xs - 3.0) ** 2 + (ys - 3.0) ** 2 > 1.0)
    assert np.array_equal(rx, xs[keep]) and np.array_equal(ry, ys[keep]), "并集剔除不符"
    assert rx.size + (xs.size - keep.sum()) == xs.size
    print("5 apply 双圆并集 OK 剔除", xs.size - rx.size, "点")

    # 6) 防清空
    fbig = g.WanderHoleField(1, 50.0, 0.0, 0.0, 5, BOUNDS)
    fbig._c[0] = (0.0, 0.0)
    rx, ry = fbig.apply(xs, ys)
    assert np.array_equal(rx, xs) and np.array_equal(ry, ys), "全被覆盖时须返回原始点"
    print("6 防清空 OK")

    print("ALL 6 ASSERTIONS PASS")


if __name__ == "__main__":
    main()
