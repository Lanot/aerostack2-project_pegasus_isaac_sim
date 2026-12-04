"""Camera discovery, stable UDP allocation, launch forwarding and console warnings."""
from pathlib import Path
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from video.config import video_relays, load_world


def camera(name):
    return {'model_type': 'camera', 'model_name': name}


class RelayConfigTests(unittest.TestCase):
    def world(self, drones, **settings):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'world.yaml'
            path.write_text(yaml.safe_dump(dict(drones=drones, **settings)))
            return load_world(path)

    def test_names_and_nested_camera_order_determine_ports_not_list_order(self):
        world = self.world([
            {'model_name': 'drone2', 'instance': 0, 'payload': [camera('down')]},
            {'model_name': 'drone0', 'instance': 2, 'payload': [camera('front'),
                {'model_type': 'gimbal_speed', 'model_name': 'gimbal', 'payload': camera('zoom')}]},
            {'model_name': 'drone1', 'instance': 1, 'sensor_namespace': 'sensors/one',
             'payload': [camera('rear')]},
        ])
        routes = video_relays(world, '192.168.1.20')
        self.assertEqual([r['port'] for r in routes], [5620, 5600, 5601, 5610])
        self.assertEqual([r['camera'] for r in routes], ['down', 'front', 'zoom', 'rear'])
        self.assertEqual(routes[-1]['topic'], '/sensors/one/rear/color/image_raw')
        self.assertTrue(all(r['host'] == '192.168.1.20' for r in routes))

    def test_ten_cameras_and_arbitrary_drone_names(self):
        world = self.world([{'model_name': 'drone1', 'payload': [camera(f'cam{i}') for i in range(10)]}])
        self.assertEqual([r['port'] for r in video_relays(world)], list(range(5610, 5620)))
        world = self.world([{'model_name': 'leader', 'instance': 4, 'payload': [camera('front')]}])
        self.assertEqual(video_relays(world)[0]['port'], 5640)

    def test_invalid_or_ambiguous_allocations_fail(self):
        invalid = [
            [{'model_name': 'drone0', 'payload': [camera(f'cam{i}') for i in range(11)]}],
            [{'model_name': 'drone0', 'payload': [camera('front'), camera('front')]}],
            [{'model_name': 'drone0', 'payload': [camera('front')]},
             {'model_name': 'drone00', 'payload': [camera('rear')]}],
            [{'model_name': 'drone9999', 'payload': [camera('front')]}],
            [{'model_name': 'drone0', 'payload': [camera('invalid/name')]}],
        ]
        for drones in invalid:
            with self.subTest(drones=drones), self.assertRaises(ValueError):
                video_relays(self.world(drones))
        with self.assertRaisesRegex(ValueError, 'ros2_graphical_sensors: true'):
            video_relays(self.world([{'model_name': 'a', 'payload': [camera('front')]}],
                                   ros2_graphical_sensors=False))
        with self.assertRaisesRegex(ValueError, 'ros2: true'):
            video_relays(self.world([{'model_name': 'a', 'payload': [camera('front')]}], ros2=False))

    def test_launcher_defaults_off_then_warns_and_launches_only_selected_drone(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            world_path = root / 'world.yaml'
            world_path.write_text(yaml.safe_dump({'drones': [
                {'model_name': 'drone0', 'payload': [camera('front')]},
                {'model_name': 'drone2', 'payload': [camera('rear'), camera('down')]},
            ]}))
            log = root / 'commands.jsonl'
            tmuxinator = root / 'tmuxinator'
            tmuxinator.write_text('#!/usr/bin/env python3\nimport json,sys,os\n'
                                  'with open(os.environ["COMMAND_LOG"], "a") as f: f.write(json.dumps(sys.argv[1:])+"\\n")\n')
            ros2 = root / 'ros2'
            ros2.write_text('#!/bin/sh\nexit 1\n')
            tmuxinator.chmod(0o755)
            ros2.chmod(0o755)
            env = dict(os.environ, PATH=str(root)+':'+os.environ['PATH'], COMMAND_LOG=str(log), TMUX='',
                       PYTHONPATH=str(ROOT / 'scripts') + os.pathsep + os.environ.get('PYTHONPATH', ''))
            base = ['bash', str(ROOT / 'launch_as2.bash'), '--config', str(world_path),
                    '-n', 'drone2', '-s', '--no-attach', '--no-log-follow']
            result = subprocess.run(base, env=env, capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stderr)
            command = json.loads(log.read_text())
            self.assertIn('video_relay=false', command)
            self.assertNotIn('[video-relay]', result.stderr)
            log.write_text('')
            result = subprocess.run(base + ['--video-relay'], env=env, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('[WARN] [video-relay] Optional video_relay package is unavailable', result.stderr)
            self.assertIn('video_relay=false', json.loads(log.read_text()))
            log.write_text('')
            ros2.write_text('#!/bin/sh\nexit 0\n')
            result = subprocess.run(base + ['--video-relay', '--video-relay-host', '192.168.1.20'],
                                    env=env, capture_output=True, text=True, timeout=15)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('[WARN] [video-relay] drone2/rear:', result.stderr)
            self.assertIn('udp://192.168.1.20:5620', result.stderr)
            self.assertIn('udp://192.168.1.20:5621', result.stderr)
            self.assertNotIn('[video-relay] drone0/', result.stderr)
            command = json.loads(log.read_text())
            self.assertIn('video_relay=true', command)
            plan_file = next(item.split('=', 1)[1] for item in command if item.startswith('video_relay_config_file='))
            routes = json.loads(Path(plan_file).read_text())
            self.assertEqual([r['port'] for r in routes], [5620, 5621])
            if shutil.which('ruby'):
                settings = dict(item.split('=', 1) for item in command if '=' in item)
                ruby = ('require "erb"; require "json"; @settings=JSON.parse(ARGV[1]); '
                        'puts ERB.new(File.read(ARGV[0]), trim_mode: "-").result(binding)')
                rendered = subprocess.run(['ruby', '-e', ruby, str(ROOT / 'tmuxinator/aerostack2.yaml'),
                                          json.dumps(settings)], capture_output=True, text=True, check=True, env=dict(os.environ, PYTHONPATH=str(ROOT / 'scripts'))).stdout
                document = yaml.safe_load(rendered)
                window = next(w['video_relay'] for w in document['windows'] if 'video_relay' in w)
                self.assertEqual(len(window['panes']), 2)
                self.assertIn('ros2 run video_relay video_relay', window['panes'][0])
                self.assertIn('-p topic:=/drone2/rear/color/image_raw', window['panes'][0])
                self.assertIn('-p port:=5620', window['panes'][0])
                self.assertIn('__node:=video_relay_rear', window['panes'][0])
                self.assertIn('__ns:=/drone2', window['panes'][0])

    def test_no_cameras_prints_warning_and_writes_empty_plan(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'world.yaml'
            config.write_text('drones: [{model_name: drone0}]\n')
            output = root / 'relays.json'
            result = subprocess.run([sys.executable, str(ROOT / 'scripts/video/config.py'),
                '--config', str(config), '--drone', 'drone0', '--output', str(output)],
                capture_output=True, text=True, env=dict(os.environ, PYTHONPATH=str(ROOT / 'scripts')))
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(json.loads(output.read_text()), [])
            self.assertIn('no camera payloads; no relays started', result.stderr)


    def test_explicit_topics_and_disabled_drone_in_mixed_swarm(self):
        world = self.world([
            {'model_name': 'drone0', 'payload': [camera('front')], 'video_relays': []},
            {'model_name': 'drone1', 'sensor_namespace': 'sensors/one',
             'video_relays': [{'name': 'vio', 'topic': 'vio/debug_image'}]},
            {'model_name': 'drone2', 'payload': [camera('rear')]},
        ])
        routes = video_relays(world)
        self.assertEqual([r['topic'] for r in routes],
                         ['/drone1/vio/debug_image', '/drone2/rear/color/image_raw'])
        self.assertEqual([r['port'] for r in routes], [5610, 5620])
        self.assertEqual(routes[0]['name'], 'vio')

    def test_external_stream_does_not_require_simulator_image_bridge(self):
        world = self.world([{'model_name': 'drone0', 'video_relays': [
            {'name': 'processed', 'topic': 'vio/image', 'port': 6000}]}],
            ros2=False, ros2_graphical_sensors=False)
        self.assertEqual(video_relays(world)[0]['topic'], '/drone0/vio/image')
        self.assertEqual(video_relays(world)[0]['port'], 6000)

    def test_manual_ports_reserved_before_automatic_ports(self):
        drones = [
            {'model_name': 'drone0', 'video_relays': [{'name': 'auto', 'topic': 'image'}]},
            {'model_name': 'drone1', 'video_relays': [{'name': 'manual', 'topic': 'image', 'port': 5600}]},
        ]
        for order in (drones, list(reversed(drones))):
            routes = video_relays(self.world(order))
            self.assertEqual({r['name']: r['port'] for r in routes}, {'auto': 5601, 'manual': 5600})
        drones[0]['video_relays'][0]['port'] = 5600
        with self.assertRaisesRegex(ValueError, 'collision'):
            video_relays(self.world(drones))

    def test_invalid_explicit_settings_fail_during_world_loading(self):
        invalid = [None, False, {}, [None], [{}],
            [{'name': 'bad/name', 'topic': 'image'}],
            [{'name': 'vio', 'topic': topic} for topic in ['image', 'other']],
        ]
        invalid += [[{'name': 'vio', 'topic': topic}] for topic in
                    ['/drone0/image', '', 'vio//image', 'image/', 'bad topic', None]]
        invalid += [[{'name': 'vio', 'topic': 'image', 'port': port}]
                    for port in [True, 0, 65536, '5600', None]]
        invalid += [[{'name': 'vio', 'topic': 'image', 'typo': True}]]
        for streams in invalid:
            with self.subTest(streams=streams), self.assertRaises(ValueError):
                self.world([{'model_name': 'drone0', 'video_relays': streams}])

    def test_explicit_plan_and_disabled_plan_reach_tmux_template(self):
        if not shutil.which('ruby'):
            self.skipTest('Ruby is required for the tmuxinator template')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'world.yaml'
            config.write_text(yaml.safe_dump({'drones': [
                {'model_name': 'drone0', 'video_relays': []},
                {'model_name': 'drone1', 'video_relays': [{'name': 'vio', 'topic': 'vio/image'}]},
            ]}))
            for name in ['drone0', 'drone1']:
                output = root / (name + '.json')
                result = subprocess.run([sys.executable, str(ROOT / 'scripts/video/config.py'),
                    '--config', str(config), '--drone', name, '--output', str(output)],
                    capture_output=True, text=True, check=True, env=dict(os.environ, PYTHONPATH=str(ROOT / 'scripts')))
                settings = {'drone_namespace': name, 'video_relay': 'true',
                            'video_relay_config_file': str(output)}
                ruby = ('require "erb"; require "json"; @settings=JSON.parse(ARGV[1]); '
                        'puts ERB.new(File.read(ARGV[0]), trim_mode: "-").result(binding)')
                rendered = subprocess.run(['ruby', '-e', ruby, str(ROOT / 'tmuxinator/aerostack2.yaml'),
                    json.dumps(settings)], capture_output=True, text=True, check=True, env=dict(os.environ, PYTHONPATH=str(ROOT / 'scripts'))).stdout
                windows = yaml.safe_load(rendered)['windows']
                relays = [w['video_relay'] for w in windows if 'video_relay' in w]
                if name == 'drone0':
                    self.assertEqual(relays, [])
                    self.assertIn('video_relays is empty', result.stderr)
                else:
                    self.assertEqual(len(relays), 1)
                    self.assertIn('-p topic:=/drone1/vio/image', relays[0]['panes'][0])
                    self.assertIn('__node:=video_relay_vio', relays[0]['panes'][0])
