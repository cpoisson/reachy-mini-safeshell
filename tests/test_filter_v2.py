"""Filter v2 (reachy_mini_safeshell._core.filter_v2), the rim-lip rod test and the tracking-model prediction."""

import math
import unittest

import numpy as np

from reachy_mini_safeshell._core.frames import pose_delta, pose_from_xyzrpy, xyzrpy_from_pose
from reachy_mini_safeshell._core.moves import load_move


def setUpModule():
    global F
    from reachy_mini_safeshell._core.filter_v2 import FilterV2

    F = FilterV2()


class Tracking(unittest.TestCase):
    def test_hold_converges_to_the_static_pose(self):
        q = np.array([0.6, -0.6, 0.6, -0.6, 0.6, -0.6])
        hist = np.tile(q - 0.1, (F.track.M, 1))
        pred = F.track.predict(hist, q)
        np.testing.assert_allclose(pred[-1], F.track.static(q[None])[0])
        self.assertTrue(np.all(np.abs(pred[0] - F.track.static((q - 0.1)[None])[0]) < 0.05))  # dead time

    def test_whole_move_prediction_matches_the_per_tick_one(self):
        from reachy_mini_safeshell._core.filter_v2 import predict_move

        poses = [pose_from_xyzrpy(0.0, 0.004 * math.sin(k / 5), 0.0, 0.0, 0.05 * math.sin(k / 7), 0.0) for k in range(40)]
        whole = predict_move(F, poses)
        Q = np.array([F.ik6(T) for T in poses])
        k = 30
        hist = Q[k - F.track.M:k] if k >= F.track.M else np.vstack([np.tile(Q[0], (F.track.M - k, 1)), Q[:k]])
        tick = F.track.predict(hist, Q[k])  # ticks k+1..: tick k+1 depends on commands up to k
        P = F.fk6(tick[0], poses[k])
        np.testing.assert_allclose(xyzrpy_from_pose(P), xyzrpy_from_pose(whole["poses"][k + 1]), atol=1e-3)  # FK precision


class CoupledTracking(unittest.TestCase):
    def test_step_response_matches_the_fitting_simulation(self):
        from reachy_mini_safeshell._core.filter_v2 import coupled_step_response, load_track_model
        from _tracking_sim import simulate

        c = load_track_model("data/tracking_model.json")["coupled"]
        A, B, d = (np.asarray(c[k], float) for k in ("A", "B", "d"))
        G = coupled_step_response(A, B, d, 0.01, 60)
        u = np.zeros((60, 1, 6))
        u[1:, 0, 2] = 1.0  # a step of stewart_3 at the first sample
        ref = simulate(u, np.zeros((1, 6)), A, B, d)[:, 0]
        # simulate() ramps the input over one sample: within a few percent of the exact held step
        self.assertLess(np.max(np.abs(G[:, 2, :59].T - ref[1:])), 0.05)
        np.testing.assert_allclose(G[:, :, -1], np.eye(6), atol=0.03)  # settles on the target
        self.assertGreater(np.max(np.abs(G[[0, 1, 3, 4, 5], 2])), 0.01)  # the motors are coupled

    def test_filter_runs_on_the_coupled_model(self):
        self.assertTrue(F.track.coupled and F.track_rods.coupled)
        q = np.array([0.6, -0.6, 0.6, -0.6, 0.6, -0.6])
        pred = F.track.predict(np.tile(q, (F.track.M, 1)), q)
        np.testing.assert_allclose(pred, np.tile(F.track.static(q[None]), (len(pred), 1)), atol=1e-9)

    def test_native_keeps_the_per_motor_models(self):
        try:
            from reachy_mini_safeshell._core import _native
        except ImportError:
            self.skipTest("native extension not installed")
        from reachy_mini_safeshell._core.filter_v2 import MODEL_PATH, V2Config

        d = _native._track_dict("data/tracking_model.json", MODEL_PATH)
        self.assertEqual(len(d["lags"]), 6)
        keys = _native.v2_config_dict(V2Config())
        self.assertIn("head_bias_mm", keys)
        self.assertFalse(set(_native.NATIVE_SKIPS) & set(keys))


class HeadSpeedRule(unittest.TestCase):
    def test_slow_approach_needs_less_than_a_fast_one(self):
        for az in (0.0, 45.0, 180.0, 315.0):
            slow, fast = float(F.head_need(az, 5.0)), float(F.head_need(az, 150.0))
            self.assertGreaterEqual(fast, slow)
            self.assertAlmostEqual(slow, F.cfg.head_static_mm[az])
        self.assertGreater(float(F.head_need(45.0, 150.0)), float(F.head_need(45.0, 5.0)))

    def test_speeds_count_only_near_the_shell(self):
        t = np.arange(12) * 0.02
        c = np.r_[np.full(6, 40.0), np.linspace(10.0, 4.0, 6)]  # 6 mm in 0.1 s near the shell: 60 mm/s
        v = F.head_speeds(t, c)
        self.assertEqual(float(v[:7].max()), 0.0)  # far, and the jump into the band
        self.assertAlmostEqual(float(v[-1]), 60.0, delta=1.0)


class RodLip(unittest.TestCase):
    def test_table_and_neutral(self):
        from reachy_mini_safeshell._core.rod_lip import ROWS, lip_table

        t = lip_table()
        self.assertEqual(t.shape, (360, ROWS, 3))
        self.assertFalse(np.isnan(t).any())
        self.assertAlmostEqual(t[270, 0, 2] * 1e3, 131.5, delta=1.5)  # back crest
        self.assertGreater(F.lip.clearance_mm(np.eye(4)), 5.0)

class RodSpeedCriterion(unittest.TestCase):
    def test_slow_approach_allowed_fast_one_not(self):
        C = np.full((12, 6), 8.0)
        C[:, 2] = np.linspace(4.0, 1.5, 12)  # 2.5 mm in 0.22 s: about 11 mm/s, ends 1.5 mm from the lip
        slow = np.min(C - F.rod_requirement(F.approach_speeds(C)))
        C[:, 2] = np.r_[np.full(6, 8.0), np.linspace(8.0, 2.0, 6)]  # 6 mm in 0.1 s: 60 mm/s
        fast = np.min(C - F.rod_requirement(F.approach_speeds(C)))
        self.assertGreater(slow, 0.0)
        self.assertLess(fast, 0.0)

    def test_far_rods_have_no_speed(self):
        C = np.full((6, 6), 30.0)
        C[3, 1] = 15.0  # a jump of the rim-band distance far from the lip
        self.assertEqual(float(F.approach_speeds(C).max()), 0.0)


class Filter(unittest.TestCase):
    def run_move(self, name):
        m = load_move(name)
        return m, F.run(m.head, m.body_yaw, name)

    def test_unchanged_move(self):
        _, ticks = self.run_move("yes1")
        dev = [pose_delta(t.body_pose, t.request_body_pose) for t in ticks]
        self.assertLess(max(d[0] for d in dev), 0.5e-3)
        self.assertLess(max(math.degrees(d[1]) for d in dev), 0.5)

    def test_contact_cleared_on_the_predicted_pose(self):
        from reachy_mini_safeshell._core.filter_v2 import predict_move

        _, ticks = self.run_move("helpful1")
        orig = predict_move(F, [t.request_body_pose for t in ticks])
        out = predict_move(F, [t.body_pose for t in ticks])
        self.assertLess(np.nanmin(orig["head_slack"]), -3.0)  # the original touches (front-right cheek)
        self.assertGreaterEqual(np.nanmin(out["head_slack"]), -0.05)
        self.assertGreaterEqual(min(t.target_head_mm for t in ticks), F.cfg.head_target_mm - 1e-6)

    def test_rod_reference_case(self):
        from reachy_mini_safeshell._core.filter_v2 import predict_move

        m, ticks = self.run_move("side_to_side_sway")
        orig = predict_move(F, [t.request_body_pose for t in ticks])
        out = predict_move(F, [t.body_pose for t in ticks])
        self.assertLess(np.nanmin(orig["rod"]), 0.0)  # calibrated contact criterion: a rod hit
        self.assertGreater(np.nanmin(out["rod"]), 0.5)
        self.assertGreaterEqual(np.nanmin(out["rod_gate"]), -0.1)  # the filter's own
        y = lambda key: np.ptp([xyzrpy_from_pose(getattr(t, key))[1] for t in ticks])  # noqa: E731
        # y amplitude mostly kept: 0.83 with the coupled tracking model (#42), which predicts the lateral overshoot
        self.assertGreater(y("body_pose") / y("request_body_pose"), 0.80)

    def test_retract_pose_reaches_and_stays_down(self):
        _, ticks = self.run_move("waiting")
        self.assertTrue(all(t.cls == "allowed" for t in ticks[1:]))
        self.assertLess(min(t.target_head_mm for t in ticks), min(t.request_head_mm for t in ticks) + 0.2)
        self.assertLess(pose_delta(ticks[-1].body_pose, ticks[-1].request_body_pose)[0], 1e-4)
        rate = F.cfg.rate_hz
        approach = [(a.target_head_mm - b.target_head_mm) * rate for a, b in zip(ticks, ticks[1:])
                    if b.target_head_mm < F.cfg.g6_ref_mm]
        limit = max(F.cfg.g6_creep_mm_s, F.cfg.g6_rate_per_s * F.cfg.g6_ref_mm) * 1.5
        self.assertLess(max(approach), limit)

    def test_bias_by_region(self):
        b = lambda deg: F.bias(np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0]))  # noqa: E731
        self.assertEqual(b(0), 2.6)  # front
        self.assertEqual(b(135), 6.7)  # back-left (fear1)
        self.assertEqual(b(180), 5.6)  # back (headbanger_combo)
        self.assertEqual(b(315), 3.0)  # front-right (helpful1, lonely1, dance3)
        self.assertEqual(b(45), 6.5)  # front-left (dance3 v2 retest, #30)

    def test_shape_smoothing_is_a_smooth_upper_bound(self):
        from reachy_mini_safeshell._core.filter_v2 import FilterV2, V2Config

        env = np.zeros((40, 6))
        env[10:20, 2] = [3, 8, 4, 9, 5, 9, 4, 8, 3, 1]  # a chattering correction on z
        env[25:30, 4] = -2.0
        off = FilterV2.__new__(FilterV2)
        off.cfg = V2Config(shape_smooth_ticks=0)
        self.assertIs(off._smooth(env), env)
        on = FilterV2.__new__(FilterV2)
        on.cfg = V2Config(shape_smooth_ticks=2)
        s = on._smooth(env)
        self.assertTrue(np.all(np.abs(s) >= np.abs(env) - 1e-12))  # never smaller where the sign holds
        self.assertTrue(np.all(np.sign(s[env != 0]) == np.sign(env[env != 0])))
        flips = lambda x: int(np.sum(np.diff(np.sign(np.diff(x))) != 0))  # noqa: E731
        self.assertLess(flips(s[:, 2]), flips(env[:, 2]))

    def test_native_config_skips_python_only_keys(self):
        try:
            from reachy_mini_safeshell._core._native import v2_config_dict
        except ImportError:
            self.skipTest("reachy_mini_safeshell_native is not installed")

        self.assertNotIn("shape_smooth_ticks", v2_config_dict())


if __name__ == "__main__":
    unittest.main()
