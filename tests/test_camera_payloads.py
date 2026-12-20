"""Camera rig world validation must work before Kit/Pegasus is importable."""
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.isaacsim.camera_payloads import validate_rig
from scripts.world_config import load_world, payloads


class CameraPayloadTests(unittest.TestCase):
    def world(self, directory, payload, **extra):
        path = Path(directory) / 'world.yaml'
        path.write_text(yaml.safe_dump({'world_name': 'empty', 'drones': [
            {'model_name': 'drone0', 'payload': payload}], **extra}))
        return path

    def test_each_kind_and_nested_gimbal(self):
        for kind in ('stereo_camera', 'rgbd_camera', 'realsense_camera'):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as directory:
                camera = {'model_type': kind, 'model_name': 'rig', 'config': {'model': 'd435i'}}
                w = load_world(self.world(directory, [{'model_type': 'gimbal_position', 'payload': camera}]))
                self.assertEqual(payloads(w['drones'][0], warn_gimbals=False)[0], camera)

    def test_bad_rigs_fail_before_kit(self):
        bad = [{'model': 'unknown'}, {'baseline': 0}, {'resolution': [640, False]},
               {'intrinsics': [0, 400, 320, 240]}, {'orientation': [0, 90]},
               {'clipping_range': [.1, .01]}, {'pointcloud': True, 'depth': False},
               {'imu': {'frequency': 200, 'enabled': True}}, {'model': 'd455', 'imu': {'frequency': 500}},
               {'depth': False, 'aligned_depth': True}, {'publish_tf': 'true'},
               {'imu': {'position': [0, 0]}}, {'imu': {'accelerometer': {'noise_density': -1}}},
               {'typo': True}]
        for config in bad:
            with self.subTest(config=config), tempfile.TemporaryDirectory() as directory:
                camera = {'model_type': 'realsense_camera', 'model_name': 'rig', 'config': config}
                with self.assertRaises(ValueError):
                    load_world(self.world(directory, [camera]))

    def test_duplicate_names_and_ros_only_are_checked(self):
        rig = {'model_type': 'stereo_camera', 'model_name': 'front', 'config': {'ros_only': True}}
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(ValueError, 'duplicate camera'):
                load_world(self.world(directory, [rig, {'model_type': 'camera', 'model_name': 'front'}]))
            with self.assertRaisesRegex(ValueError, 'ros_only requires'):
                load_world(self.world(directory, [rig], ros2_graphical_sensors=False))

    def test_rate_validation_covers_rigs(self):
        with tempfile.TemporaryDirectory() as directory:
            rig = {'model_type': 'stereo_camera', 'config': {'frequency': 30}}
            with self.assertRaisesRegex(ValueError, 'must divide'):
                load_world(self.world(directory, [rig]))
            w = load_world(self.world(directory, [rig], simulation={'render_hz': 60}))
            self.assertEqual(w['simulation']['render_hz'], 60)

    def test_complete_example(self):
        w = load_world(ROOT / 'config/camera_rig_world.yaml')
        self.assertEqual(w['drones'][0]['payload'][0]['config']['model'], 'd455')

    def test_video_discovery_selects_a_real_stream(self):
        from scripts.video.config import video_relays
        rigs = [{'model_type': 'stereo_camera', 'model_name': 'stereo'},
                {'model_type': 'rgbd_camera', 'model_name': 'rgbd'},
                {'model_type': 'realsense_camera', 'model_name': 'rs', 'config': {'color': False}}]
        routes = video_relays({'ros2': True, 'ros2_graphical_sensors': True,
            'drones': [{'model_name': 'drone0', 'instance': 0, 'payload': rigs}]})
        self.assertEqual([r['topic'] for r in routes], [
            '/drone0/stereo/left/image_raw', '/drone0/rgbd/color/image_raw', '/drone0/rs/left/image_raw'])


if __name__ == '__main__':
    unittest.main()
