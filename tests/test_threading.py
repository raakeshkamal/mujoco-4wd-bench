import unittest

import mujoco

from bench import CommandState, PhysicsWorker, build_wheels, Bank


class PhysicsWorkerTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path("assets/buggy_4wd/bench.xml")
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.wheels = build_wheels(self.model, self.data)
        self.bank = Bank(self.model, self.data, self.wheels)

    def make_worker(self, duration=0.005):
        return PhysicsWorker(
            self.model,
            self.data,
            self.bank,
            self.wheels,
            None,
            CommandState(),
            demo=True,
            speed_max=0.15,
            yaw_max=0.45,
            duration=duration,
        )

    def test_worker_finishes_and_copies_state(self):
        worker = self.make_worker()
        worker.start()
        self.assertTrue(worker.wait(3))
        worker.stop()
        snapshot = worker.snapshot()
        self.assertIsNone(snapshot.error)
        self.assertGreaterEqual(snapshot.sim_time, 0.005)
        self.assertIsNot(snapshot.data, self.data)
        self.assertEqual(float(snapshot.data.time), snapshot.sim_time)

    def test_each_snapshot_owns_a_different_data_buffer(self):
        worker = self.make_worker(duration=1.0)
        worker.start()
        try:
            first = worker.snapshot()
            second = worker.snapshot()
            self.assertIsNot(first.data, second.data)
            self.assertIsNot(first.data, self.data)
            self.assertIsNot(second.data, self.data)
        finally:
            worker.stop()


if __name__ == "__main__":
    unittest.main()
