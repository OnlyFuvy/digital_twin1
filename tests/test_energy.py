"""Проверки физического баланса топлива, подбора заправки и ограничений бака."""
import copy
import unittest

import numpy as np

from dtwin.config import load_config,validate
from dtwin.energy import integrate_energy,minimum_fuel_for_route
from dtwin.route import build_route,time_parameterize


class FuelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg=load_config()
        cls.route=time_parameterize(build_route(cls.cfg),cls.cfg)

    def test_ten_kg_passes_fuel_in_both_winds_but_not_stress_power(self):
        for wind,expected in (([4,-2,0],True),([-18,8,0],False)):
            with self.subTest(wind=wind):
                c=copy.deepcopy(self.cfg);c['environment']['wind_ms']=wind
                e=integrate_energy(dict(self.route),c)
                self.assertTrue(e['reserve_passed'])
                self.assertEqual(e['power_passed'],expected)

    def test_shortage_keeps_tank_and_mass_physical(self):
        c=copy.deepcopy(self.cfg);c['vehicle']['fuel_kg']=1.;r=dict(self.route)
        e=integrate_energy(r,c)
        self.assertFalse(e['reserve_passed'])
        self.assertTrue(np.all(r['fuel_kg']>=0))
        self.assertEqual(e['final_fuel_kg'],0.)
        self.assertEqual(e['fuel_consumed_kg'],1.)
        self.assertGreater(e['fuel_shortfall_kg'],0)
        self.assertAlmostEqual(e['fuel_required_kg'],e['fuel_consumed_kg']+e['fuel_shortfall_kg'])
        np.testing.assert_allclose(r['mass_kg']-r['fuel_kg'],368.)
        self.assertAlmostEqual(e['final_mass_kg'],368.)

    def test_required_fuel_matches_integrated_shaft_energy(self):
        for fuel in (1.,10.,20.):
            c=copy.deepcopy(self.cfg);c['vehicle']['fuel_kg']=fuel
            e=integrate_energy(dict(self.route),c)
            self.assertAlmostEqual(e['fuel_required_kg'],e['shaft_energy_kwh']*c['energy']['bsfc_kg_kwh'],places=10)

    def test_minimum_matches_independent_constant_power_solution(self):
        c=copy.deepcopy(self.cfg)
        # Предельно большой винт устраняет индуктивную составляющую в эталоне.
        # При нулевой скорости и наборе остаётся постоянная профильная мощность.
        c['vehicle']['rotor_radius_m']=1e15
        c['environment']['wind_ms']=[0.,0.,0.]
        c['energy']['transmission_efficiency']=1.
        r=dict(t=np.array([0.,3600.]),z=np.array([100.,100.]),
               velocity=np.zeros((2,3)),euler=np.zeros((2,3)))
        required=(10. + .300/.8)*(3600.+120.)/3600.*.32
        expected=required/(1.-.03)
        result=minimum_fuel_for_route(r,c)
        self.assertTrue(result['feasible'])
        self.assertLessEqual(abs(result['minimum_initial_fuel_kg']-expected),result['tolerance_kg'])
        self.assertGreaterEqual(result['final_fuel_kg'],result['reserve_kg'])

    def test_minimum_is_a_boundary_and_does_not_change_inputs(self):
        c=copy.deepcopy(self.cfg);r=dict(self.route)
        before=c['vehicle']['fuel_kg'];keys=set(r)
        plan=minimum_fuel_for_route(r,c)
        self.assertEqual(c['vehicle']['fuel_kg'],before)
        self.assertEqual(set(r),keys)
        for offset,passed in ((.001,True),(-.001,False)):
            c['vehicle']['fuel_kg']=plan['minimum_initial_fuel_kg']+offset
            self.assertEqual(integrate_energy(dict(r),c)['reserve_passed'],passed)

    def test_tank_and_density_validation(self):
        for key,value in (('fuel_density_kg_l',0),('fuel_density_kg_l',float('nan')),
                          ('tank_capacity_l',-1),('tank_capacity_l','неизвестно'),
                          ('tank_capacity_l',10),('generator_efficiency',0),('generator_efficiency',1.01),('transmission_efficiency',1.1)):
            with self.subTest(key=key,value=value):
                c=copy.deepcopy(self.cfg);c['energy'][key]=value
                with self.assertRaises(ValueError):validate(c)
        c=copy.deepcopy(self.cfg);c['energy']['tank_capacity_l']=14.
        validate(c)
        e=integrate_energy(dict(self.route),c)
        self.assertTrue(e['tank_capacity_passed'])

    def test_generator_load_on_engine_including_takeoff_and_landing(self):
        # Постоянная профильная мощность изолирует привод генератора от изменения массы.
        c = copy.deepcopy(self.cfg)
        c['environment']['wind_ms'] = [0., 0., 0.]
        c['vehicle']['rotor_radius_m'] = 1e15
        c['energy']['transmission_efficiency'] = .9
        c['energy']['profile_power_kw'] = 9.
        c['energy']['bsfc_kg_kwh'] = .32
        t = np.array([0., 1800., 3600.])
        c['energy']['battery_wh'] = 10000.  # Keep SOC below saturation for this balance test.
        for watts, efficiency in [(0., .8), (300., 1.), (300., .8)]:
            with self.subTest(watts=watts, efficiency=efficiency):
                c['energy'].update(generator_w=watts, generator_efficiency=efficiency)
                r = dict(t=t, z=np.zeros(3), velocity=np.zeros((3,3)), euler=np.zeros((3,3)))
                result = integrate_energy(r, c)
                shaft = watts / 1000 / efficiency
                expected_kw = 10. + shaft
                hours = (3600. + 120.) / 3600.
                np.testing.assert_allclose(r['power_kw'], expected_kw)
                np.testing.assert_allclose(r['fuel_flow_kgs'], expected_kw * .32 / 3600)
                np.testing.assert_allclose(r['battery_power_w'], r['bus_load_w'] - watts)
                np.testing.assert_allclose(r['rotor_power_kw'], 9.)
                np.testing.assert_allclose(r['gear_loss_kw'], 1.)
                self.assertAlmostEqual(result['generator_fuel_kg'], shaft * hours * .32)
                self.assertAlmostEqual(result['phase_allowance_fuel_kg'], expected_kw * 120 / 3600 * .32)
                self.assertAlmostEqual(result['fuel_required_kg'], expected_kw * hours * .32)

    def test_unknown_tank_is_not_reported_as_verified(self):
        e=integrate_energy(dict(self.route),self.cfg)
        self.assertFalse(e['tank_capacity_checked'])
        self.assertIsNone(e['tank_capacity_passed'])
        self.assertAlmostEqual(e['initial_fuel_l'],10./.75)

    def test_minimum_detects_insufficient_tank(self):
        c=copy.deepcopy(self.cfg);c['energy']['tank_capacity_l']=1.
        self.assertFalse(minimum_fuel_for_route(self.route,c)['feasible'])


if __name__=='__main__':unittest.main()
