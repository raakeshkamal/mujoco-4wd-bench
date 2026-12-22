import unittest

from bench import DEFAULT_SPEED_MAX, DEFAULT_YAW_MAX, limit_demo_command


class DemoLimitTests(unittest.TestCase):
    def test_default_limits_preserve_demo(self):
        command = (0.4, -2.0)
        self.assertEqual(
            limit_demo_command(command, DEFAULT_SPEED_MAX, DEFAULT_YAW_MAX),
            command,
        )

    def test_speed_scale_reduces_linear_and_yaw_commands(self):
        command = limit_demo_command((0.4, -2.0), 0.1055575, 0.315)
        self.assertAlmostEqual(command[0], 0.4 * 0.1055575 / 0.60)
        self.assertAlmostEqual(command[1], -2.0 * 0.315 / 1.80)

    def test_finished_demo_stays_finished(self):
        self.assertIsNone(limit_demo_command(None, 0.1, 0.2))


if __name__ == "__main__":
    unittest.main()
