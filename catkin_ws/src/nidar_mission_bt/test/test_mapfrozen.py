#!/usr/bin/env python3
"""FUEL map-frozen return limit (map_frozen_return_s, from /sdf_map/health)."""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
sys.path.insert(0, os.path.dirname(__file__))

from test_tree import Sim                                                   # noqa: E402


def health(age, frozen=True):
    return json.dumps({'frozen': frozen, 'update_age_s': age,
                       'fault': 'map_frozen' if frozen else ''})


def content_health(content_age, moved, update_age=0.1):
    """Integrating at 10 Hz (update_age ~0.1 s, frozen false) but the content is unchanged: the
    12-21 Nov freeze signature (fix_2026-11-21/freeze/NOTES.md)."""
    return json.dumps({'frozen': False, 'update_age_s': update_age,
                       'content_age_s': content_age, 'content_moved_m': moved,
                       'content_frozen': content_age >= 30.0 and moved >= 3.0,
                       'fault': 'map_content_frozen' if content_age >= 30.0 else ''})


class TestMapFrozen(unittest.TestCase):
    def explore(self):
        s = Sim()
        s.nominal_until_exploring()
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        return s

    def test_default_is_45s(self):
        self.assertEqual(Sim().p.map_frozen_return_s, 45.0)

    def test_fresh_frozen_at_limit_returns(self):
        s = self.explore()
        s.c.on_map_health(s.t, health(45.0))
        s.step()
        self.assertEqual(s.ctx.return_reason, 'FUEL map frozen')
        self.assertTrue(s.ctx.handover_needed)
        self.assertIn('stop_exploration', s.ctx.out.would)

    def test_below_limit_does_not(self):
        s = self.explore()
        s.c.on_map_health(s.t, health(44.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_stale_health_does_not(self):
        s = self.explore()
        s.c.on_map_health(s.t - (s.p.map_health_fresh_s + 1.0), health(200.0))   # received 4 s ago
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)
        self.assertTrue(any('map-frozen limit inactive' in n for _, n in s.ctx.notes))

    def test_absent_health_does_not(self):
        s = self.explore()
        s.step(20)
        self.assertIsNone(s.ctx.return_reason)

    def test_outside_exploration_does_not(self):
        s = Sim()
        for _ in range(30):                       # on the pad / takeoff: frozen is normal
            s.c.on_map_health(s.t, health(500.0))
            s.step(pose=(0.0, 0.0, 0.0))
        self.assertNotEqual(s.ctx.phase, 'EXPLORATION')
        self.assertIsNone(s.ctx.return_reason)

    def test_zero_disables(self):
        s = Sim()
        s.p.map_frozen_return_s = 0.0
        s.nominal_until_exploring()
        s.c.on_map_health(s.t, health(500.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_bad_json_ignored_and_counted(self):
        s = self.explore()
        for bad in ('{not json', '[]', '{"frozen": true}', '{"update_age_s": "x"}',
                    '{"update_age_s": NaN}', None):
            s.c.on_map_health(s.t, bad)
        self.assertEqual(s.c.map_health_bad, 6)
        s.step(5)
        self.assertIsNone(s.c.map_health_t)
        self.assertIsNone(s.ctx.return_reason)


class TestMapContentFrozen(unittest.TestCase):
    """Integration alive, content unchanged: the case the update_age check never saw."""

    def explore(self):
        s = Sim()
        s.nominal_until_exploring()
        self.assertEqual(s.ctx.phase, 'EXPLORATION')
        return s

    def test_default_min_moved_is_3m(self):
        self.assertEqual(Sim().p.map_frozen_min_moved_m, 3.0)

    def test_content_frozen_at_limit_with_travel_returns(self):
        s = self.explore()
        s.c.on_map_health(s.t, content_health(45.0, 12.0))
        s.step()
        self.assertEqual(s.ctx.return_reason, 'FUEL map frozen')
        self.assertTrue(s.ctx.handover_needed)
        self.assertIn('stop_exploration', s.ctx.out.would)
        self.assertTrue(any('content unchanged' in n for _, n in s.ctx.notes))

    def test_run_171125_signature_returns(self):
        # 20261121_171125: integrating (update age 0.08-0.30 s), content flat 254 s, 140 m flown.
        s = self.explore()
        s.c.on_map_health(s.t, content_health(254.0, 140.0, update_age=0.28))
        s.step()
        self.assertEqual(s.ctx.return_reason, 'FUEL map frozen')

    def test_content_below_limit_does_not(self):
        s = self.explore()
        s.c.on_map_health(s.t, content_health(44.0, 20.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_content_without_travel_does_not(self):
        # Hovering (dwell, spin, landing approach): an unchanged map is not a fault.
        s = self.explore()
        s.c.on_map_health(s.t, content_health(300.0, 2.9))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_content_check_zero_disables(self):
        s = self.explore()
        s.p.map_frozen_min_moved_m = 0.0
        s.c.on_map_health(s.t, content_health(300.0, 50.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_return_zero_disables_content_too(self):
        s = Sim()
        s.p.map_frozen_return_s = 0.0
        s.nominal_until_exploring()
        s.c.on_map_health(s.t, content_health(300.0, 50.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_stale_content_health_does_not(self):
        s = self.explore()
        s.c.on_map_health(s.t - (s.p.map_health_fresh_s + 1.0), content_health(300.0, 50.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_old_fuel_without_content_fields_unchanged(self):
        s = self.explore()
        s.c.on_map_health(s.t, health(0.1, frozen=False))
        self.assertIsNone(s.c.map_content_age_s)
        self.assertIsNone(s.c.map_content_moved_m)
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_bad_content_fields_are_unknown_not_bad(self):
        s = self.explore()
        for ca, cm in ((-1.0, 50.0), ('x', 50.0), (None, 50.0), (True, 50.0), (300.0, float('nan'))):
            s.c.on_map_health(s.t, json.dumps({'frozen': False, 'update_age_s': 0.1,
                                               'content_age_s': ca, 'content_moved_m': cm}))
            self.assertTrue(s.c.map_content_age_s is None or s.c.map_content_moved_m is None)
        self.assertEqual(s.c.map_health_bad, 0)
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)

    def test_content_recovery_clears_before_limit(self):
        # Content changes again (age resets) before the limit: no return.
        s = self.explore()
        s.c.on_map_health(s.t, content_health(40.0, 10.0))
        s.step()
        s.c.on_map_health(s.t, content_health(1.0, 0.0))
        s.step(5)
        self.assertIsNone(s.ctx.return_reason)


if __name__ == '__main__':
    unittest.main()
