"""云台计时和 Gazebo 就绪启动链的静态回归检查。"""
import ast
import pathlib
import unittest


ROOT = pathlib.Path(__file__).parents[1]


class SimContractTest(unittest.TestCase):
    def test_gimbal_uses_ros_timer_and_actual_ros_delta(self):
        source = (ROOT / 'src' / 'gimbal_cmd_node.cpp').read_text()
        self.assertIn('rclcpp::create_timer(', source)
        self.assertNotIn('create_wall_timer(', source)
        self.assertIn('const int64_t now_ns = now().nanoseconds();', source)
        self.assertIn('delta_ns > 0 ?', source)
        self.assertNotIn('const double dt = 1.0 / publish_rate_;', source)
        self.assertEqual(source.count('if (std::isnan(msg->data))'), 2)

    def test_spawn_waits_for_service_instead_of_fixed_delays(self):
        path = ROOT / 'launch' / 'simulation.launch.py'
        source = path.read_text()
        ast.parse(source)
        self.assertNotIn('TimerAction(', source)
        self.assertIn("['gz', 'service', '-l']", source)
        self.assertIn("'/world/{}/create'", source)
        self.assertIn('spawn_service_timeout', source)


if __name__ == '__main__':
    unittest.main()
