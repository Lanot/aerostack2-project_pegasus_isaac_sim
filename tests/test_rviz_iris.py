"""Verify the RViz airframe against the Pegasus Iris body frame."""

import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]


class IrisDisplayTest(unittest.TestCase):
    def test_rviz_inputs(self):
        config = yaml.safe_load((ROOT / 'config_ground_station/rviz2_config.rviz').read_text())
        manager = config['Visualization Manager']
        self.assertEqual(manager['Global Options']['Fixed Frame'], 'earth')
        aerial, = [d for d in manager['Displays'] if d['Class'] == 'rviz_satellite/AerialMap']
        self.assertEqual(aerial['Topic']['Value'], '/viz/drone0/gps')
        self.assertEqual(aerial['Topic']['Reliability Policy'], 'Best Effort')

    def test_body_and_motors_match_pegasus(self):
        model = ET.parse(ROOT / 'models/pegasus_iris/pegasus_iris.sdf').find('model')
        base = model.find("link[@name='base_link']")
        self.assertIsNone(base.find('pose'))
        pose = {v.get('name'): list(map(float, v.findtext('pose').split()))
                for v in base.findall('visual')}
        self.assertGreater(pose['nose'][0], 0)
        self.assertEqual(pose['nose'][1], 0)

        # The AS2 mesh has its wide pair at +X. The Iris USD puts it at -X.
        yaw = pose['body'][5]
        # Motor centers measured on the unrotated quadrotor.dae, in meters.
        for name, x, y in [('front_right', -0.138, 0.206), ('rear_left', 0.125, -0.218),
                           ('front_left', -0.138, -0.202), ('rear_right', 0.125, 0.222)]:
            with self.subTest(motor=name):
                transformed = (x * math.cos(yaw) - y * math.sin(yaw),
                               x * math.sin(yaw) + y * math.cos(yaw))
                self.assertLess(math.dist(pose[name][:2], transformed), 0.003)
                self.assertEqual(pose[name][0] > 0, name.startswith('front'))
                self.assertEqual(pose[name][1] > 0, name.endswith('left'))
