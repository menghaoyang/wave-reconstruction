#!/usr/bin/env python3
"""R5.9 Task2/4：LSE 接线回归测试。

两层：
1. 节拍函数 `lse_should_run` 的行为（纯函数，按仿真时间定周期）；
2. 源码级接线断言——锁住“帧回调里不做 LSE 估计”和“dir_lse 关闭时缓冲仍被填充”
   这两个曾经会静默失效的点。
"""
import os
import re
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src")
sys.path.insert(0, SRC)

from wave_lse_buffer import lse_should_run  # noqa: E402

NODE = os.path.join(SRC, "wave_reconstruction.py")


class PacingTests(unittest.TestCase):
    def test_first_round_runs_immediately(self):
        self.assertTrue(lse_should_run(100.0, None, 10.0))

    def test_waits_until_period_elapsed_in_sim_time(self):
        self.assertFalse(lse_should_run(105.0, 100.0, 10.0))
        self.assertTrue(lse_should_run(110.0, 100.0, 10.0))

    def test_empty_buffer_never_runs(self):
        self.assertFalse(lse_should_run(None, None, 10.0))


class WiringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(NODE, encoding="utf-8") as fh:
            cls.text = fh.read()

    def test_buffer_imported_and_created(self):
        self.assertIn("from wave_lse_buffer import LseFrameBuffer", self.text)
        self.assertIn("self._lse_buf = LseFrameBuffer(", self.text)

    def test_sigma_switch_passed_through(self):
        self.assertIn('~lse_spec_sigma_enable', self.text)
        self.assertIn("sigma_enable=self.lse_spec_sigma_enable", self.text)

    def test_buffer_filled_when_dir_lse_disabled(self):
        # 关键回归：LSE 谱的输入缓冲不能依赖 dir_lse_enable
        self.assertRegex(
            self.text,
            r"if self\.lse_spec_enable:\s*\n\s*try:\s*\n\s*self\._lse_buf\.append\("
            r"_t_lse, _lse_pts\)",
        )
        self.assertIn("self._lse_buf.append(_t_lse, _lse_pts)", self.text)
        # 结构约束：两个分支必须是同级兄弟，而不是 dir_lse 里嵌套 lse_spec
        m_dir = re.search(r"\n(\t+)if self\.dir_lse_enable:", self.text)
        m_spec = re.search(r"\n(\t+)if self\.lse_spec_enable:\s*\n\s*try:", self.text)
        self.assertIsNotNone(m_dir, "未找到 dir_lse 累积分支")
        self.assertIsNotNone(m_spec, "未找到 lse_spec 累积分支")
        self.assertEqual(
            m_dir.group(1), m_spec.group(1),
            "lse_spec 累积被嵌进了 dir_lse 分支，dir_lse 关闭时 LSE 输入会为空",
        )

    def test_inline_path_is_disabled_by_default(self):
        self.assertIn('~lse_inline_fallback", False', self.text)
        self.assertIn("if self._lse_inline_fallback and self.lse_spec_enable", self.text)

    def test_worker_exists_and_is_started(self):
        self.assertIn("def _lse_worker(self)", self.text)
        self.assertIn('name="lse_worker", daemon=True', self.text)
        self.assertIn("self._lse_thread.start()", self.text)

    def test_worker_uses_sim_time_pacing(self):
        self.assertIn("lse_should_run(t_latest, last_t, period)", self.text)

    def test_shutdown_stops_worker(self):
        body = self.text[self.text.index("def _on_shutdown"):]
        self.assertIn("self._lse_stop.set()", body[:600])

    def test_estimate_call_lives_in_worker_only(self):
        # 估计调用只允许出现在 _lse_worker 内（内联块在 fallback 分支里，属兼容保留）
        worker = self.text[self.text.index("def _lse_worker"):]
        worker = worker[:worker.index("def _on_shutdown")]
        self.assertIn("estimate_lse_spectrum(", worker)


if __name__ == "__main__":
    unittest.main()
