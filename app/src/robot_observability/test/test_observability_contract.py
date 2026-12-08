"""观测配置与 RTF/诊断命名的静态回归检查。"""
import pathlib
import unittest
import yaml


ROOT = pathlib.Path(__file__).parents[1]


class ObservabilityContractTest(unittest.TestCase):
    def parameters(self, filename):
        data = yaml.safe_load((ROOT / 'config' / filename).read_text())
        self.assertEqual(['diagnostics_node'], list(data))
        return data['diagnostics_node']['ros__parameters']

    def test_real_configuration_matches_launch_and_can_rates(self):
        params = self.parameters('observability.yaml')
        specs = params['topic_specs']
        self.assertNotIn('/joint_states', '\n'.join(specs))
        imu = next(s for s in specs if s.startswith('/imu;')).split(';')
        odom = next(s for s in specs if s.startswith('/odom;')).split(';')
        self.assertLessEqual(float(imu[2]), 250.0)
        self.assertGreaterEqual(float(imu[3]), 250.0)
        self.assertLessEqual(float(odom[2]), 125.0)
        self.assertGreaterEqual(float(odom[3]), 125.0)

    def test_sim_configuration_enables_ros_clock(self):
        params = self.parameters('observability_sim.yaml')
        self.assertIs(params['use_sim_time'], True)
        self.assertIs(params['monitor_sim_time'], True)

    def test_diagnostics_handle_empty_config_and_clock_edges(self):
        source = (ROOT / 'src' / 'diagnostics_node.cpp').read_text()
        self.assertIn('DiagnosticTask("diagnostics_process")', source)
        self.assertIn('参数加载结果为 0 个有效话题监控', source)
        self.assertIn('等待下一个 /clock 样本以计算 RTF', source)
        self.assertIn('if (d_sim < 0.0)', source)
        self.assertIn('仿真时钟回退，已重置 RTF 基线', source)


if __name__ == '__main__':
    unittest.main()
