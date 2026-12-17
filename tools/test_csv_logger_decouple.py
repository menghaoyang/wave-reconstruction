#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R6.13：CSV logger 序列落盘与绘图开关解耦的回归测试。

事故：`enable_eval_plots=false`（运动矩阵为省 CPU 关闭绘图）时，logger 的 19 个数据
回调全部以 ``if not self.plot_enable: return`` 为前置条件，导致 ``_series.csv``
每一行都是 NaN —— 十口径精度表因此完全无法评估，而 manifest 仍记 OK。
"""
import os
import re
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
LOGGER = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src",
                      "wave_reconstruction_csv_logger.py")


class SeriesPlotDecoupleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(LOGGER, encoding="utf-8") as fh:
            cls.src = fh.read()

    def test_no_bare_plot_enable_early_return(self):
        """不得存在「只看 plot_enable 就直接 return」的守卫。"""
        bare = re.findall(r"if not self\.plot_enable:\s*\n\s*return", self.src)
        self.assertEqual(bare, [],
                         "存在仅凭 plot_enable 就丢弃数据回调的守卫，"
                         "会让 _series.csv 全为 NaN")

    def test_guard_also_requires_series_writer_to_be_absent(self):
        """守卫必须同时判断 series_writer 是否为空。"""
        combined = re.findall(
            r"if not self\.plot_enable and self\.series_writer is None:",
            self.src)
        self.assertGreaterEqual(len(combined), 10,
                                "解耦守卫数量异常，可能又被改回单条件判断")

    def test_series_columns_still_declared(self):
        """序列列定义不能因解耦而丢失（否则下游分析器读不到列）。"""
        for key in ("zc_h13_m", "hs_4sigma_ts_m", "hs_tdsig_m",
                    "gen_hs_m", "recon_hs_m"):
            self.assertIn(key, self.src)


if __name__ == "__main__":
    unittest.main()
