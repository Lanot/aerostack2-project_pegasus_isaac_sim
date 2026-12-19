#!/usr/bin/env python3
"""Read-only ROS smoke check for a running stereo/RGB-D camera rig."""
import argparse
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument('--namespace', default='drone0')
    parser.add_argument('--camera', default='camera')
    parser.add_argument('--mode', choices=('stereo', 'rgbd', 'realsense'), default='realsense')
    parser.add_argument('--baseline', type=float, default=.095)
    parser.add_argument('--frames', type=int, default=20)
    parser.add_argument('--timeout', type=float, default=30.)
    parser.add_argument('--imu', action='store_true', help='Also require the optional rig IMU')

    args = parser.parse_args()
    if args.frames <= 0 or args.timeout <= 0 or not math.isfinite(args.timeout) or args.baseline <= 0 or not math.isfinite(args.baseline):
        parser.error('frames, timeout and baseline must be positive')

    rclpy.init(args=[])
    node = Node('check_camera_rig')

    tf = Buffer()
    listener = TransformListener(tf, node)

    prefix = '/' + '/'.join(p.strip('/') for p in [args.namespace, args.camera] if p.strip('/'))

    stamps, headers, infos, depth = {}, {}, {}, {}
    imu_stamps = set()
    imu_frame = []
    failures = []
    subscriptions = []

    def image(view):
        def callback(msg):
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            stamps.setdefault(view, set()).add(stamp)
            headers[view] = (msg.header.frame_id, msg.width, msg.height, msg.encoding)

            if view in ('depth', 'aligned'):
                if msg.encoding != '32FC1':
                    failures.append(f'{view}: expected 32FC1 metres, got {msg.encoding}')
                    return

                dtype = '>f4' if msg.is_bigendian else '<f4'
                pixels = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // 4)[:, :msg.width]

                valid = pixels[np.isfinite(pixels) & (pixels > 0)]
                if valid.size:
                    depth[view] = {'min_m': float(valid.min()), 'max_m': float(valid.max())}

        return callback

    views = {'color': 'color/image_raw'} if args.mode == 'rgbd' else {
        'left': 'left/image_raw', 'right': 'right/image_raw'}

    if args.mode != 'stereo':
        views.update(color='color/image_raw', depth='depth/image_rect_raw', aligned='aligned_depth_to_color/image_raw')

    for view, topic in views.items():
        subscriptions.append(node.create_subscription(Image, prefix + '/' + topic, image(view), qos_profile_sensor_data))
        info_topic = 'aligned_depth_to_color' if view == 'aligned' else view
        subscriptions.append(node.create_subscription(CameraInfo, prefix + '/' + info_topic + '/camera_info',
            lambda msg, key=view: infos.__setitem__(key, msg), qos_profile_sensor_data))

    if args.imu:
        def imu_callback(msg):
            imu_stamps.add(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
            imu_frame[:] = [msg.header.frame_id]

        subscriptions.append(node.create_subscription(Imu, prefix + '/imu', imu_callback, qos_profile_sensor_data))

    start = time.monotonic()
    common = set()

    while time.monotonic() - start < args.timeout:
        rclpy.spin_once(node, timeout_sec=.1)

        if all(view in stamps for view in views):
            common = set.intersection(*(stamps[view] for view in views))

        if len(common) >= args.frames and len(infos) == len(views) and (not args.imu or len(imu_stamps) >= args.frames):
            break

    for view in views:
        if view not in infos or view not in headers:
            failures.append(f'Missing {view} image or camera_info')
            continue

        info = infos[view]
        frame, w, h, encoding = headers[view]
        if frame != info.header.frame_id or (w, h) != (info.width, info.height):
            failures.append(f'{view}: image and CameraInfo frame/dimensions disagree')

        if info.k[0] <= 0 or info.k[4] <= 0:
            failures.append(f'{view}: invalid intrinsics')

    if len(common) < args.frames:
        failures.append(f'Only {len(common)} common acquisition timestamps; expected {args.frames}')

    if args.imu and len(imu_stamps) < args.frames:
        failures.append('Rig IMU did not deliver enough distinct timestamps')

    if args.imu and common and imu_stamps:
        if not any(min(common) - 10_000_000 <= stamp <= max(common) + 10_000_000 for stamp in imu_stamps):
            failures.append('Rig IMU and images do not share an overlapping acquisition timeline')

        if imu_frame and headers:
            try:
                tf.lookup_transform(next(iter(headers.values()))[0], imu_frame[0], Time())
            except Exception as error:
                failures.append(f'Camera-to-IMU TF unavailable: {error}')

    if args.mode != 'stereo':
        for view in ('depth', 'aligned'):
            if view not in depth:
                failures.append(f'{view}: no finite positive depth observed; check camera view')

    if args.mode != 'rgbd' and 'right' in infos and 'left' in infos:
        right, left = infos['right'], infos['left']
        baseline = -right.p[3] / right.p[0]

        if not math.isclose(baseline, args.baseline, rel_tol=1e-3, abs_tol=1e-5):
            failures.append(f'CameraInfo baseline {baseline} != {args.baseline}')

        try:
            transform = tf.lookup_transform(left.header.frame_id, right.header.frame_id, Time())
            t = transform.transform.translation
            if not np.allclose([t.x, t.y, t.z], [args.baseline, 0., 0.], atol=1e-4):
                failures.append('Stereo optical-frame TF has an incorrect baseline/axis')
        except Exception as error:
            failures.append(f'Stereo TF unavailable: {error}')

    print(json.dumps({'topic_prefix': prefix, 'common_image_stamps': len(common),
                      'headers': headers, 'depth': depth, 'failures': failures}, indent=2))
    node.destroy_node()
    rclpy.shutdown()

    raise SystemExit(1 if failures else 0)


if __name__ == '__main__':
    main()
