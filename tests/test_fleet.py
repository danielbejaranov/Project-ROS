"""Regressions for four-agent command routing, start safety and shared finish."""
import copy
import unittest
from scenarios.fleet_common import load_config, validate_config, topics, physics_action, all_finished, fresh_command


class FleetTests(unittest.TestCase):
    def test_requires_four_distinct_vehicle_identities(self):
        cfg=load_config();cfg['vehicles'].pop()
        with self.assertRaises(ValueError):validate_config(cfg)
        cfg=load_config();cfg['vehicles'][3]['name']=cfg['vehicles'][0]['name']
        with self.assertRaises(ValueError):validate_config(cfg)

    def test_rejects_overlapping_starts(self):
        cfg=load_config();cfg['vehicles'][3]['start']=cfg['vehicles'][0]['start'][:]
        with self.assertRaises(ValueError):validate_config(cfg)

    def test_all_vehicle_topics_are_isolated(self):
        names=[c['name'] for c in load_config()['vehicles']]
        values=[v for n in names for v in topics(n).values()]
        self.assertEqual(len(values),24);self.assertEqual(len(set(values)),24)

    def test_actions_keep_configuration_order(self):
        commands={'car4':(.4,4.),'car3':(.3,3.),'car2':(.2,2.),'car1':(.1,1.)}
        self.assertEqual(physics_action(commands,['car1','car2','car3','car4']),[[.1,1.],[.2,2.],[.3,3.],[.4,4.]])

    def test_three_finished_cars_cannot_stop_the_fourth(self):
        names=['car1','car2','car3','car4']
        states={n:{'laps':[100.]*10,'invalid':False} for n in names}
        states['car4']['laps'].pop();self.assertFalse(all_finished(states,names,10))
        states['car4']['laps'].append(100.);self.assertTrue(all_finished(states,names,10))
        states['car2']['invalid']=True;self.assertFalse(all_finished(states,names,10))

    def test_stale_or_future_commands_cannot_cross_lockstep_barrier(self):
        self.assertTrue(fresh_command(20_000_000,2,'lockstep'))
        self.assertFalse(fresh_command(10_000_000,2,'lockstep'))
        self.assertFalse(fresh_command(30_000_000,2,'lockstep'))
        self.assertTrue(fresh_command(10_000_000,2,'wall'))

    def test_both_environments_have_valid_bounded_policies(self):
        cfg=load_config()
        for name in ('free','obstacles'):
            modified=copy.deepcopy(cfg);modified['profiles'][name]['max_speed']=21.
            with self.assertRaises(ValueError):validate_config(modified)


if __name__=='__main__':unittest.main()
