"""Testes dos sensores e do rastreador com fusao (sem simulacao completa)."""
import math
import unittest

from sensores import (CameraConfig, LidarConfig, SensorSuite, SuiteConfig, TofConfig, UwbConfig)


class _Drone:
    def __init__(self, pos, vel=(0.0, 0.0, 0.0), yaw=0.0):
        self.pos, self.vel, self.yaw_deg = list(pos), list(vel), yaw


class _Agent:
    def __init__(self, idx, pos, vel=(0.0, 0.0, 0.0), yaw=0.0, failed=False):
        self.idx, self.failed, self.drone = idx, failed, _Drone(pos, vel, yaw)


class _Mission:
    def __init__(self, agents, visible=True):
        self.agents, self.t, self.visible = agents, 0.0, visible

    def sight(self, p, q, lim=0.0):
        return self.visible

    def run(self, suite, observer=0, seconds=3.0, dt=0.1):
        out = {}
        a = self.agents[observer]
        for _ in range(int(round(seconds / dt))):
            self.t += dt
            for b in self.agents:
                b.drone.pos = [x + v * dt for x, v in zip(b.drone.pos, b.drone.vel)]
            out = suite.scan(self, a)
        return out


def _suite(cfg, n=3):
    return SensorSuite(n, 1, cfg)


class SensorTests(unittest.TestCase):
    def test_parse(self):
        self.assertIsNone(SuiteConfig.parse("ideal"))
        c = SuiteConfig.parse("uwb,cam,tof,lidar", cams=4)
        self.assertTrue(c.uwb and c.tof and c.lidar and len(c.camera.yaws_deg) == 4)
        with self.assertRaises(ValueError):
            SuiteConfig.parse("radar")

    def test_camera_sees_front_not_back(self):
        cfg = SuiteConfig(camera=CameraConfig(yaws_deg=(0.0,), p_near=1.0, p_far=1.0))
        front = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (3, 0, 2))])
        self.assertEqual(len(front.run(_suite(cfg, 2), seconds=1.0)), 1)
        back = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (-3, 0, 2))])
        self.assertEqual(len(back.run(_suite(cfg, 2), seconds=1.0)), 0)

    def test_camera_vertical_fov_and_range(self):
        cfg = SuiteConfig(camera=CameraConfig(yaws_deg=(0.0,), p_near=1.0, p_far=1.0))
        above = _Mission([_Agent(0, (0, 0, 0)), _Agent(1, (2, 0, 3))])        # elevacao ~56 graus > 29
        self.assertEqual(len(above.run(_suite(cfg, 2), seconds=1.0)), 0)
        far = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (9, 0, 2))])
        self.assertEqual(len(far.run(_suite(cfg, 2), seconds=1.0)), 0)

    def test_uwb_alone_creates_no_track(self):
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (3, 0, 2))])
        self.assertEqual(m.run(_suite(SuiteConfig(uwb=UwbConfig(loss=0.0)), 2), seconds=2.0), {})

    def test_occlusion_blocks_detection(self):
        cfg = SuiteConfig(camera=CameraConfig(yaws_deg=(0.0,), p_near=1.0, p_far=1.0), lidar=LidarConfig(p_detect=1.0))
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (3, 0, 2))], visible=False)
        self.assertEqual(m.run(_suite(cfg, 2), seconds=1.0), {})

    def test_uwb_gives_identity_and_position_error_small(self):
        cfg = SuiteConfig(uwb=UwbConfig(loss=0.0), camera=CameraConfig(yaws_deg=(0.0,), p_near=1.0, p_far=1.0))
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (3, 1, 2)), _Agent(2, (4, -1.5, 2.2))])
        tracks = m.run(_suite(cfg), seconds=3.0)
        self.assertEqual(sorted(k for k in tracks if isinstance(k, int)), [1, 2])
        for j in (1, 2):
            self.assertLess(math.dist(tracks[j][0], m.agents[j].drone.pos), 0.3)

    def test_without_uwb_tracks_are_anonymous(self):
        cfg = SuiteConfig(camera=CameraConfig(yaws_deg=(0.0,), p_near=1.0, p_far=1.0))
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (3, 0, 2))])
        tracks = m.run(_suite(cfg, 2), seconds=1.0)
        self.assertEqual(len(tracks), 1)
        self.assertTrue(all(isinstance(k, tuple) for k in tracks))

    def test_velocity_is_estimated_from_tracking(self):
        cfg = SuiteConfig(lidar=LidarConfig(p_detect=1.0))
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (4, 0, 2), vel=(0.0, 1.0, 0.0))])
        tracks = m.run(_suite(cfg, 2), seconds=4.0)
        (_, vel), = tracks.values()
        self.assertLess(math.dist(vel, (0.0, 1.0, 0.0)), 0.35)

    def test_track_expires_without_measurements(self):
        cfg = SuiteConfig(tof=TofConfig(p_detect=1.0))
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (2, 0, 2))])
        s = _suite(cfg, 2)
        self.assertEqual(len(m.run(s, seconds=1.0)), 1)
        m.agents[1].drone.pos = [30.0, 0.0, 2.0]                       # sai do alcance
        self.assertEqual(len(m.run(s, seconds=0.5)), 1)                # ainda "coasting"
        self.assertEqual(m.run(s, seconds=1.5), {})                    # expirou

    def test_dead_drone_has_no_uwb_but_is_still_seen(self):
        cfg = SuiteConfig(uwb=UwbConfig(loss=0.0), lidar=LidarConfig(p_detect=1.0))
        m = _Mission([_Agent(0, (0, 0, 2)), _Agent(1, (3, 0, 2))])
        s = _suite(cfg, 2)
        m.run(s, seconds=1.0)
        m.agents[1].failed = True
        tracks = m.run(s, seconds=1.0)
        self.assertIn(1, tracks)                                       # rastro rotulado segue pelo LiDAR


if __name__ == "__main__":
    unittest.main()
