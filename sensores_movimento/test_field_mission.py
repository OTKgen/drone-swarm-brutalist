"""Regressoes dos sensores, timeout individual, redistribuicao e busca cooperativa."""
import math
import unittest
from field_mission import FieldMission
from sim_network import SensorConfig
from swarm import cfg


class FieldTests(unittest.TestCase):
    def test_sensor_and_loss(self):
        config = SensorConfig(fov_deg=90, range_m=3, loss=1, timeout=0.4)
        m = FieldMission(2, seed=1, hold=True, live=True, throw=False, sensor=config)
        a,b = m.agents
        a.drone.pos[:] = [1,1,2]
        b.drone.pos[:] = [2,1,2]
        m.network.update(m)
        self.assertIn(1,m.network.tracks[0])
        self.assertNotEqual(tuple(b.drone.pos),m.network.tracks[0][1][0])
        self.assertNotIn(0,m.network.tracks[1])
        b.drone.pos[:] = [5,1,2]
        for _ in range(32):
            m.step(1/60)
        self.assertFalse(m.network.tracks[0])
        self.assertEqual(m.network.missing(0,m.t),{1})
        self.assertFalse(b.failed)
        self.assertEqual(m.network.sent,m.network.lost)

    def test_tasks_after_failure(self):
        m=FieldMission(3,seed=1,hold=True,throw=False,sensor=SensorConfig(loss=0))
        m.set_tasks([(18,18,3),(2,15,3),(5,7,3),(3,15,6)])
        m.fail(1)
        self.assertNotIn(1,m.network.missing(0,m.t))
        while not m.finished:
            m.step(1/60)
        self.assertTrue(m.success)
        self.assertIn(1,m.network.missing(0,m.t))
        self.assertTrue(all(t["state"]=="visited" and t["owner"]!=1 for t in m.tasks))

    def test_replan_in_motion(self):
        m=FieldMission(1, live=True, throw=False)
        for _ in range(30):
            m.step(1/60)
        start=tuple(m.agents[0].drone.pos)
        m.set_goal(0,(18,2,5))
        m.step(1/60)
        self.assertTrue(m.jobs)
        self.assertGreater(math.dist(start,m.agents[0].drone.pos),0)
        m.stop()
        self.assertFalse(m.jobs)


if __name__ == "__main__":
    unittest.main()
