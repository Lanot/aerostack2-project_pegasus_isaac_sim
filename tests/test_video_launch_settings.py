# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Standalone YAML planning, with no simulator or ROS Python imports."""
from pathlib import Path
import tempfile
import unittest
import yaml
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from video.config import load_world, video_relays


class PlannerTests(unittest.TestCase):
    def world(self, drones, **settings):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'world.yaml'
            path.write_text(yaml.safe_dump(dict(drones=drones, **settings)))
            return load_world(path)

    def test_explicit_disable_and_nested_discovery(self):
        world = self.world([
            {'model_name': 'drone0', 'video_relays': []},
            {'model_name': 'drone1', 'video_relays': [{'name': 'vio', 'topic': 'vio/image'}]},
            {'model_name': 'drone2', 'sensor_namespace': 'sensors/two', 'payload': [
                {'model_type': 'gimbal_speed', 'payload': {'model_type': 'camera', 'model_name': 'front'}}]},
        ])
        routes = video_relays(world)
        self.assertEqual([(r['topic'], r['port']) for r in routes],
            [('/drone1/vio/image', 5610), ('/sensors/two/front/color/image_raw', 5620)])

    def test_external_images_need_no_simulator_bridge(self):
        world = self.world([{'model_name': 'leader', 'instance': 4, 'video_relays': [
            {'name': 'vio', 'topic': 'vio/image'}]}], ros2=False, ros2_graphical_sensors=False)
        self.assertEqual(video_relays(world)[0]['port'], 5640)

    def test_manual_port_reservation_is_order_independent(self):
        drones = [
            {'model_name': 'drone0', 'video_relays': [{'name': 'auto', 'topic': 'image'}]},
            {'model_name': 'drone1', 'video_relays': [{'name': 'manual', 'topic': 'image', 'port': 5600}]},
        ]
        for order in [drones, list(reversed(drones))]:
            routes = video_relays(self.world(order))
            self.assertEqual({r['name']: r['port'] for r in routes}, {'auto': 5601, 'manual': 5600})

    def test_invalid_explicit_routes(self):
        for streams in [None, False, {}, [None], [{}],
            [{'name': 'vio', 'topic': '/absolute/image'}],
            [{'name': 'vio', 'topic': 'image', 'port': True}],
            [{'name': 'vio', 'topic': 'image', 'port': 65536}],
            [{'name': 'vio', 'topic': 'image', 'unknown': True}],
            [{'name': 'vio', 'topic': 'one'}, {'name': 'vio', 'topic': 'two'}]]:
            with self.subTest(streams=streams), self.assertRaises(ValueError):
                self.world([{'model_name': 'drone0', 'video_relays': streams}])

    def test_duplicate_ports_and_block_exhaustion(self):
        with self.assertRaisesRegex(ValueError, 'collision'):
            video_relays(self.world([{'model_name': 'drone0', 'video_relays': [
                {'name': 'one', 'topic': 'one', 'port': 6000},
                {'name': 'two', 'topic': 'two', 'port': 6000}]}]))
        with self.assertRaisesRegex(ValueError, 'no free automatic'):
            video_relays(self.world([{'model_name': 'drone0', 'video_relays': [
                {'name': 'cam' + str(i), 'topic': 'image'} for i in range(11)]}]))

    def test_invalid_world_identifiers_and_flags(self):
        for drones in [[None], [{'model_name': 'bad/name'}],
                       [{'model_name': 'drone0'}, {'model_name': 'drone0'}],
                       [{'model_name': 'leader', 'instance': -1}]]:
            with self.subTest(drones=drones), self.assertRaises(ValueError):
                self.world(drones)
        with self.assertRaises(ValueError):
            self.world([{'model_name': 'drone0'}], ros2='false')


if __name__ == '__main__':
    unittest.main()
