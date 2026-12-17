#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R6.13 回归测试：生成端采样域必须能被 ``x_offset`` 平移到原点居中的位置。

背景（真实缺陷）：``wave_irregular_publisher.py`` 历史上把 x 固定采样在
``[0, length_x]``，而重建端用 ``x_min/x_max = ±3.1`` 做裁剪。对 6 m 小域，
有效孔径只剩 ``x∈[0, 3.1]``（半径被砍掉一半），重建端自动 3×3 探针网格
按点云 bbox 中心落在 ``(3, 0)``，于是：

* ``zc_h13_m``（零跨上跨 H1/3，依赖探针位置）偏 −24.7 %
* ``dir_probe_deg``（探针阵列测向）偏 36°~172°
* 而 4σ / 集合谱 / LSE Hm0（不依赖探针几何）仍正常到 ±1.7 %

修复方式：新增 ``~x_offset`` 参数，采样域变成 ``[x_offset, x_offset+length_x]``，
默认 0.0 保持旧行为向后兼容。

本测试不修改被测文件（矩阵运行期间它会反复被 roslaunch 重新加载），
而是用 AST 把 ``_sample_uniform`` / ``_sample_gaussian`` / ``_sample_points``
三个闭包函数体抽出来，在注入的参数上下文中真正执行，从而验证：

1. ``x_offset=-3.0, length_x=6.0`` 时，三种采样模式的 x 全部落在 ``[-3, 3]``；
2. 默认 ``x_offset=0.0`` 时，x 全部落在 ``[0, 6]``（旧行为不变）；
3. y 始终关于 0 对称，不受 ``x_offset`` 影响；
4. 规则网格（``np.arange``）分支同样使用 ``x_offset``；
5. 矩阵脚本 / 健康检查脚本都显式传入了非零 ``x_offset``。
"""

import ast
import os
import re
import sys
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PUB = os.path.join(ROOT, 'src', 'chapter10_tutorials', 'src', 'wave_irregular_publisher.py')
MATRIX_SH = os.path.join(ROOT, 'src', 'chapter10_tutorials', 'scripts', 'run_motion_matrix.sh')
HEALTH_SH = os.path.join(ROOT, 'tools', 'check_motion_health.sh')

WANTED = ('_sample_uniform', '_sample_gaussian', '_sample_points')


def _load_samplers():
    """从源文件中抽取三个采样闭包，并编译到独立命名空间。

    返回 ``(namespace, source_text)``。命名空间中的参数由 ``_ctx()`` 注入。
    """
    with open(PUB, 'r', encoding='utf-8') as fh:
        src = fh.read()
    tree = ast.parse(src, filename=PUB)
    found = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name in WANTED:
            found[node.name] = node
    missing = [n for n in WANTED if n not in found]
    if missing:
        raise AssertionError('源文件中找不到采样函数: %s' % missing)

    ns = {
        'np': np,
        'Tuple': __import__('typing').Tuple,
        'List': __import__('typing').List,
    }
    for name, node in found.items():
        mod = ast.Module(body=[node], type_ignores=[])
        ast.fix_missing_locations(mod)
        exec(compile(mod, PUB, 'exec'), ns)
    return ns, src


def _ctx(ns, x_offset, length_x=6.0, width_y=6.0):
    """注入采样函数依赖的参数（它们原本是 main() 的局部变量）。"""
    ns.update(
        x_offset=x_offset,
        length_x=length_x,
        width_y=width_y,
        sampling_mode='uniform',
        mixture_ratio=0.7,
        # 镜像源文件中 ~gaussian_center 的默认值：相对域起点 (x_offset + 0.6*L)
        gaussian_center=(x_offset + length_x * 0.6, 0.0),
        gaussian_std=(length_x * 0.15, width_y * 0.2),
        gaussian_truncate=True,
    )
    return ns


class SampleDomainTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.ns, cls.src = _load_samplers()

    def _draw(self, mode, n, x_offset, seed=50):
        ns = _ctx(self.ns, x_offset)
        rng = np.random.default_rng(seed)
        if mode == 'uniform':
            return ns['_sample_uniform'](rng, n)
        if mode == 'gaussian':
            return ns['_sample_gaussian'](rng, n)
        ns['sampling_mode'] = mode
        return ns['_sample_points'](rng, n)

    def test_uniform_centered(self):
        xs, ys = self._draw('uniform', 4000, -3.0)
        self.assertGreaterEqual(float(xs.min()), -3.0 - 1e-4)
        self.assertLessEqual(float(xs.max()), 3.0 + 1e-4)
        # 覆盖整个孔径：两端各应留下足够点
        self.assertLess(float(xs.min()), -2.9)
        self.assertGreater(float(xs.max()), 2.9)
        # 中位数应接近 0（域居中）
        self.assertAlmostEqual(float(np.median(xs)), 0.0, delta=0.15)
        self.assertGreaterEqual(float(ys.min()), -3.0 - 1e-4)
        self.assertLessEqual(float(ys.max()), 3.0 + 1e-4)

    def test_gaussian_centered(self):
        xs, ys = self._draw('gaussian', 4000, -3.0)
        self.assertGreaterEqual(float(xs.min()), -3.0 - 1e-4)
        self.assertLessEqual(float(xs.max()), 3.0 + 1e-4)
        # 高斯中心应落在域内 (x_offset + 0.6*L = 0.6)，且不被截断挤到边界
        self.assertAlmostEqual(float(np.median(xs)), -3.0 + 0.6 * 6.0, delta=0.45)

    def test_mixture_centered(self):
        xs, ys = self._draw('mixture', 4000, -3.0)
        self.assertEqual(len(xs), 4000)
        self.assertGreaterEqual(float(xs.min()), -3.0 - 1e-4)
        self.assertLessEqual(float(xs.max()), 3.0 + 1e-4)

    def test_gaussian_default_center_follows_offset(self):
        """~gaussian_center 默认值必须相对域起点，而不是写死 length_x*0.6。"""
        self.assertIn('x_offset + length_x * 0.6', self.src)
        self.assertIsNone(
            re.search(r'"~gaussian_center",\s*\(\s*length_x \* 0\.6', self.src),
            '高斯中心默认值未跟随 x_offset，域平移后点云会被截断挤到边界',
        )

    def test_default_backward_compatible(self):
        """x_offset 默认 0.0 时必须复现历史行为 x∈[0, length_x]。"""
        for mode in ('uniform', 'gaussian', 'mixture'):
            xs, _ = self._draw(mode, 3000, 0.0)
            self.assertGreaterEqual(float(xs.min()), -1e-4, msg=mode)
            self.assertLessEqual(float(xs.max()), 6.0 + 1e-4, msg=mode)
        # uniform/mixture 中位数在域中心；gaussian 中心在 0.6*L
        xs_u, _ = self._draw('uniform', 3000, 0.0)
        self.assertAlmostEqual(float(np.median(xs_u)), 3.0, delta=0.35)
        xs_g, _ = self._draw('gaussian', 3000, 0.0)
        self.assertAlmostEqual(float(np.median(xs_g)), 3.6, delta=0.45)

    def test_y_independent_of_x_offset(self):
        _, y0 = self._draw('uniform', 4000, 0.0)
        _, y1 = self._draw('uniform', 4000, -3.0)
        self.assertAlmostEqual(float(np.median(y0)), 0.0, delta=0.15)
        self.assertAlmostEqual(float(np.median(y1)), 0.0, delta=0.15)

    def test_grid_branch_uses_offset(self):
        """规则网格分支不能用 np.arange(0.0, length_x)。"""
        self.assertIn('np.arange(x_offset, x_offset + length_x', self.src)
        self.assertIsNone(
            re.search(r'np\.arange\(\s*0\.0\s*,\s*length_x', self.src),
            '规则网格仍从 0 开始，x_offset 未被应用',
        )

    def test_no_raw_zero_start_sampling(self):
        """不得残留 rng.uniform(0.0, length_x) 这类硬编码起点。"""
        self.assertIsNone(
            re.search(r'rng\.uniform\(\s*0\.0\s*,\s*length_x', self.src),
            '随机采样仍硬编码从 0 开始',
        )
        self.assertIn('_param_float("~x_offset", 0.0)', self.src)


class LaunchWiringTests(unittest.TestCase):

    def test_matrix_script_sets_offset(self):
        with open(MATRIX_SH, 'r', encoding='utf-8') as fh:
            txt = fh.read()
        self.assertIsNotNone(
            re.search(r'rosparam set /wave_motion_pub/x_offset -3\.0', txt),
            'run_motion_matrix.sh 未把采样域平移到原点',
        )

    def test_health_script_sets_offset(self):
        with open(HEALTH_SH, 'r', encoding='utf-8') as fh:
            txt = fh.read()
        self.assertIn('x_offset -3.0', txt)


if __name__ == '__main__':
    unittest.main(verbosity=2)
