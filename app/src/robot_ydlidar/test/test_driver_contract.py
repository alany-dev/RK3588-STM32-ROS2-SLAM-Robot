"""静态回归检查；无需 ROS 或雷达硬件即可运行。"""
import pathlib
import unittest


class DriverContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = (pathlib.Path(__file__).parents[1] / 'src' / 'ydlidar_node.cpp').read_text()

    def test_unpopulated_scan_cells_are_not_zero(self):
        self.assertIn('scan_msg->ranges.assign(size, invalid_value)', self.source)
        self.assertIn('scan_msg->intensities.assign(size, invalid_value)', self.source)
        self.assertIn('std::numeric_limits<float>::infinity()', self.source)
        self.assertIn('std::numeric_limits<float>::quiet_NaN()', self.source)
        self.assertIn('!std::isfinite(p.range)', self.source)

    def test_driver_failures_are_visible_and_scan_errors_throttled(self):
        self.assertIn('[YDLIDAR] turnOn failed:', self.source)
        self.assertIn('RCLCPP_ERROR_THROTTLE(', self.source)
        turn_on_error = self.source.index('[YDLIDAR] turnOn failed:')
        self.assertIn('laser.disconnecting();', self.source[turn_on_error:])
        self.assertIn('return 1;', self.source[turn_on_error:])


if __name__ == '__main__':
    unittest.main()
