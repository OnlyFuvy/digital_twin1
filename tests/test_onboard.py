import unittest
import numpy as np
from dtwin.config import load_config
from dtwin.onboard import govern_drive,electrical_bus
from dtwin.sensors import rotations,magnetic_components,ultrasonic_echo
from dtwin.journal import make_journal, read_journal, save_journal
from dtwin.route import build_route,time_parameterize
from dtwin.energy import integrate_energy
from dtwin.sensors import simulate_sensors
from dtwin.config import load_sensors
from tempfile import TemporaryDirectory
from pathlib import Path


class OnboardTests(unittest.TestCase):
    def setUp(self):
        self.c=load_config()

    def test_ultrasonic_echo_limits_and_temperature(self):
        ranges=np.array([.1,.3,2.,5.,6.,60.])
        d,q=ultrasonic_echo(ranges,20.,self.c['sensors'],np.random.default_rng(99))
        np.testing.assert_array_equal(q,[2,0,0,0,2,2])
        np.testing.assert_allclose(d[q==0],ranges[q==0],atol=.03)
        self.assertTrue(np.isnan(d[q!=0]).all())

    def test_gear_power_torque_and_limited_feedback(self):
        t=np.arange(201)/10
        power=np.where(t<5,25.,110.)
        drive=govern_drive(t,power,self.c)
        np.testing.assert_allclose(drive['engine_rpm'],12*drive['rotor_rpm'])
        np.testing.assert_allclose(drive['rotor_torque_nm']*drive['rotor_rpm']*2*np.pi/60/1000,drive['rotor_power_kw'])
        self.assertLess(drive['rotor_rpm'][-1],drive['rotor_target_rpm'][-1])
        self.assertEqual(drive['throttle_pct'][-1],100)
        self.assertGreater(drive['required_throttle_pct'][-1],100)

    def test_electrical_balance_and_empty_battery(self):
        e=self.c['energy'];t=np.arange(61,dtype=float)
        r,b=electrical_bus(t,np.zeros_like(t),20.,e,120.)
        expected=78.*180./3600
        self.assertAlmostEqual(b['battery_used_wh'],expected)
        self.assertAlmostEqual(b['computer_energy_wh'],28.*180./3600)
        np.testing.assert_allclose(r['voltage']*r['current'],r['battery_power_w'])
        e['initial_soc']=0
        _,b=electrical_bus(t,np.zeros_like(t),20.,e,120.)
        self.assertAlmostEqual(b['battery_shortfall_wh'],expected)
        self.assertEqual(b['final_soc'],0)

    def test_magnetic_reference_and_opposite_bus_pickup(self):
        t=np.array([0.,1.25]);env=self.c['environment']
        rotation=rotations(np.zeros((2,3)))
        a=magnetic_components(t,rotation,np.ones(2)*2,.2,env)
        b=magnetic_components(t,rotation,np.ones(2)*2,-.2,env)
        np.testing.assert_allclose(a[:,0],[18.,19.5])
        np.testing.assert_allclose(a[:,2]-b[:,2],.6)

    def test_10hz_holds_slow_samples_preserves_outage_and_roundtrips(self):
        r=time_parameterize(build_route(self.c),self.c);integrate_energy(r,self.c)
        streams=simulate_sensors(r,self.c,load_sensors(self.c))
        cols,table=make_journal(r,streams,None,self.c)
        keys={c['key']:i for i,c in enumerate(cols)}
        np.testing.assert_allclose(np.diff(table[:,0]),.1,atol=1e-12)
        np.testing.assert_array_equal(table[:10,keys['TEMP_BATT_t']],0.)
        self.assertTrue(np.isnan(table[3000:3600,keys['GNSS1_x']]).all())
        self.assertTrue(np.all(table[3000:3600,keys['computer_flags']]==1))
        self.assertEqual(table[3600,keys['computer_flags']],0)
        self.assertTrue(np.all(table[:,keys['US_DOWN_q']]==2))
        with TemporaryDirectory() as directory:
            save_journal(Path(directory),cols,table[:20])
            cols2,tab2=read_journal(Path(directory))
            self.assertEqual(cols,cols2);np.testing.assert_allclose(tab2,table[:20],rtol=1e-8,equal_nan=True)
