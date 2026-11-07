#!/usr/bin/env python3
"""R4.2 point-label propagation tests for optional filter keep indices."""
import os
import socket
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src")
LAUNCH = os.path.join(HERE, "..", "src", "chapter10_tutorials", "launch")
sys.path.insert(0, SRC)

import wave_reconstruction_preprocess as prep  # noqa: E402


class SourceIndexTests(unittest.TestCase):
    def test_noise_labels_follow_composed_filter_indices(self):
        raw_labels = np.array([True, False, True, False, False, True])
        after_preprocess = prep.propagate_noise_labels(raw_labels, np.array([0, 2, 3, 5]))
        after_mad = prep.propagate_noise_labels(after_preprocess, np.array([1, 2, 3]))
        after_ror = prep.propagate_noise_labels(after_mad, np.array([0, 2]))
        self.assertEqual(after_preprocess.tolist(), [True, True, False, True])
        self.assertEqual(after_mad.tolist(), [True, False, True])
        self.assertEqual(after_ror.tolist(), [True, True])

    def test_preprocess_returns_original_rows_after_zero_and_bounds_filter(self):
        points = np.array([
            [0.0, 0.0, 0.0],
            [0.2, 0.1, 1.0],
            [2.0, 0.0, 1.0],
            [-0.4, 0.0, 2.0],
        ], dtype=float)
        rotated, compensated, xfiltered, reason, skips, indices = prep.preprocess_points(
            points, 0.0, -1.0, 1.0, y_min=-1.0, y_max=1.0,
            return_keep_indices=True,
        )
        self.assertEqual(reason, "ok")
        self.assertEqual(indices.tolist(), [1, 3])
        np.testing.assert_array_equal(xfiltered, points[indices])
        np.testing.assert_array_equal(rotated, xfiltered)
        self.assertIsNone(compensated)

    def test_mad_filter_indices_map_to_original_rows(self):
        x = np.linspace(-1.0, 1.0, 30)
        points = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
        points = np.vstack((points, [1.1, 0.0, 5.0]))
        filtered, reason, skips, indices = prep.apply_prefilter_mad(
            points,
            True,
            0.0,
            100.0,
            True,
            3.0,
            True,
            dirty_cfg=prep.PrefilterDirtyConfig(enable=False),
            return_keep_indices=True,
        )
        self.assertEqual(reason, "ok")
        self.assertEqual(skips, (0, 0, 0))
        np.testing.assert_array_equal(filtered, points[indices])
        self.assertNotIn(30, indices.tolist())

    def test_geometric_filters_keep_indices_match_returned_rows(self):
        cluster = np.array([[i * 0.02, 0.0, 0.0] for i in range(6)], dtype=float)
        points = np.vstack((cluster, [2.0, 2.0, 2.0]))
        cases = (
            (prep.apply_ror, (0.15, 2)),
            (prep.apply_sor, (2, 0.5)),
            (prep.apply_min_cluster_filter, (0.15, 2)),
        )
        for filter_fn, args in cases:
            with self.subTest(filter_fn=filter_fn.__name__):
                filtered, indices = filter_fn(points, *args, return_keep_indices=True)
                np.testing.assert_array_equal(filtered, points[indices])
                self.assertEqual(len(indices), len(np.unique(indices)))

    def test_temporal_filter_indices_match_cold_start_and_filtered_frames(self):
        filt = prep.TemporalConsistencyFilter(
            window_frames=2, min_frame_count=2, voxel_size_m=0.1,
        )
        points = np.array([[0.01, 0.01, 0.01], [0.02, 0.01, 0.01],
                           [2.0, 2.0, 2.0]], dtype=float)
        cold, cold_indices = filt.update_and_filter(points, return_keep_indices=True)
        np.testing.assert_array_equal(cold, points)
        np.testing.assert_array_equal(cold_indices, np.arange(len(points)))
        current = points[:2].copy()
        filtered, indices = filt.update_and_filter(current, return_keep_indices=True)
        np.testing.assert_array_equal(filtered, current[indices])
        self.assertEqual(indices.tolist(), [0, 1])


class ReconstructionTruthWiringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(SRC, "wave_reconstruction.py"), encoding="utf-8") as fh:
            cls.node = fh.read()
        with open(os.path.join(LAUNCH, "wave_reconstruction.launch"), encoding="utf-8") as fh:
            cls.rec_launch = fh.read()
        with open(os.path.join(LAUNCH, "wave_udp_eval.launch"), encoding="utf-8") as fh:
            cls.eval_launch = fh.read()

    def test_truth_tracking_is_opt_in_and_supports_clean_k_zero(self):
        self.assertTrue('~noise_truth_tracking_enable", False' in self.node,
                        "truth tracking must default off")
        self.assertTrue('~noise_truth_count", 0' in self.node,
                        "clean K=0 must be representable")
        self.assertTrue("np.arange(points.shape[0], dtype=np.int64) < self.noise_truth_count" in self.node,
                        "truth vector must mark exactly the head-K rows")

    def test_callback_propagates_labels_after_each_keep_index_filter(self):
        self.assertTrue("propagate_noise_labels" in self.node,
                        "callback must keep labels aligned with filtered rows")
        self.assertTrue("return_keep_indices=self.noise_truth_tracking_enable" in self.node,
                        "callback must request indices only when truth tracking is enabled")
        for filter_call in ("apply_prefilter_mad(", "apply_ror(", "update_and_filter(",
                            "apply_sor(", "apply_min_cluster_filter("):
            self.assertTrue(filter_call in self.node, "missing filter stage: " + filter_call)

    def test_layer_truth_diagnostic_is_published(self):
        self.assertTrue('"/wave/noise_truth_diag"' in self.node,
                        "missing layer truth diagnostic publisher")
        self.assertTrue("self.pub_noise_truth_diag.publish" in self.node,
                        "callback must publish per-layer noise counts")

    def test_truth_params_are_forwarded_through_both_launch_files(self):
        for name in ("noise_truth_tracking_enable", "noise_truth_count"):
            self.assertTrue(f'name="{name}"' in self.rec_launch,
                            "reconstruction launch missing " + name)
            self.assertTrue(f'name="{name}"' in self.eval_launch,
                            "udp eval launch missing " + name)


class UdpHeadKRoundTripTests(unittest.TestCase):
    def test_head_k_noise_order_survives_udp_and_receiver_cloud_decode(self):
        import rospy
        from sensor_msgs import point_cloud2 as pc2
        from wave_irregular_publisher_portable import (
            _generate_above_surface_noise,
            _serialize_cloud_to_udp,
        )
        from wave_pointcloud_udp_receiver import FrameAssembler, _cloud_from_flat

        noise = _generate_above_surface_noise(
            np.random.default_rng(2028), 4, -3.0, 3.0, -3.0, 3.0,
            lambda x, y: np.zeros_like(x), 0.5, 1.0,
        )
        wave = np.column_stack((np.linspace(-2.5, 2.5, 36), np.zeros(36), np.zeros(36)))
        frame_points = np.vstack((noise, wave)).astype(np.float32)
        cloud = _cloud_from_flat(frame_points, rospy.Time(123, 456), "head-k-test")
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(1.0)
        assembler = FrameAssembler()
        try:
            _serialize_cloud_to_udp(cloud, "127.0.0.1", receiver.getsockname()[1], 7, sender)
            decoded = None
            while decoded is None:
                packet, _ = receiver.recvfrom(65535)
                decoded = assembler.feed(packet)
        finally:
            sender.close()
            receiver.close()

        decoded_points, stamp_sec = decoded
        np.testing.assert_array_equal(decoded_points, frame_points)
        np.testing.assert_array_equal(decoded_points[:4], noise)
        restored = _cloud_from_flat(decoded_points, rospy.Time.from_sec(stamp_sec), "head-k-test")
        restored_points = np.asarray(list(pc2.read_points(
            restored, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float32)
        np.testing.assert_array_equal(restored_points[:4], noise)
        self.assertEqual(restored_points.shape, frame_points.shape)


if __name__ == "__main__":
    unittest.main()
