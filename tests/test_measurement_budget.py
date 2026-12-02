import unittest
from unittest.mock import patch

import numpy as np

from dtwin.config import load_config
from dtwin.desktop import chart_groups
from dtwin.onboard import electrical_bus
from dtwin.sensors import front_lidar, ultrasonic_echo


class MeasurementTests(unittest.TestCase):
    def test_optical_range_includes_last_cell_and_missing_echo(self):
        points = np.array([[0., 0., h] for h in (25., 200., 205.)])
        directions = np.tile([0., 0., -1.], (3, 1))
        with patch('dtwin.sensors.terrain', lambda x,y: 0.), patch('dtwin.sensors.canopy', lambda x,y: 0.):
            ranges = front_lidar(points, directions, {'obstacles': []}, load_config())
        np.testing.assert_allclose(ranges, [25., 200., np.nan], equal_nan=True)

    def test_ultrasound_near_far_and_no_echo(self):
        cfg = load_config()['sensors']
        d, q = ultrasonic_echo(np.array([.2,.3,2.,5.,5.1,60.]),20.,cfg,np.random.default_rng(42))
        np.testing.assert_array_equal(q, [2,0,0,0,2,2])
        np.testing.assert_allclose(d[q==0], [.3,2.,5.], atol=.02)
        self.assertTrue(np.isnan(d[q==2]).all())

    def test_budget_and_full_battery_balance(self):
        e = load_config()['energy']
        self.assertAlmostEqual(sum(e['sensor_power_w'].values()), 14.8686921)
        for start in (.9, 1.):
            r, summary = electrical_bus(np.array([0.,3600.]),np.zeros(2),20.,dict(e,initial_soc=start),120.)
            np.testing.assert_allclose(r['bus_load_w'], 14.8686921 + 28 + 80)
            self.assertAlmostEqual(summary['generator_electric_wh'], summary['bus_energy_wh']
                + summary['battery_charged_wh'] + summary['regulator_diverted_wh'])
            self.assertAlmostEqual(summary['battery_used_wh'],0.)
            self.assertLessEqual(summary['final_soc'],1.)
            self.assertGreater(summary['regulator_diverted_wh'],0.)

    def test_charts_exclude_metadata_constants_and_missing_echo(self):
        keys = ['t_s','US_DOWN_value','US_DOWN_q','US_DOWN_t','LIDAR_FRONT_value','RADAR_ALT_value',
                'power_kw','error','pure_error']
        cols = [dict(key=k, group=k.split('_')[0]) for k in keys]
        d = np.array([[0,np.nan,2,0,np.nan,60,30,1,1],[.1,np.nan,2,.1,np.nan,61,30,.8,2]])
        selected = chart_groups(cols,d)
        self.assertEqual(selected, {'Дальномеры':[5],'Навигация':[7,8]})
        d[1, 1] = 2.0
        self.assertIn(1, chart_groups(cols, d)['Дальномеры'])
