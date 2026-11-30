#!/usr/bin/env python3
"""Opt-in integration check using the delivered simulator's native DDS output.

Source ROS and the built CAPO workspace first. Run with --sdk and --sim-python.
It uses loopback only, native DDS domain 143 and ROS domain 173.
"""
import argparse
from collections import defaultdict
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', type=Path, required=True)
    parser.add_argument('--sim-python', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    import yaml
    config = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/marsdog_hardware.yaml').read_text())
    config['marsdog_lowstate_bridge']['ros__parameters']['publish_raw'] = True
    config_path = (args.output/'config.yaml').resolve()
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    os.environ.update(ROS_DOMAIN_ID='173', ROS_LOCALHOST_ONLY='1',
                      CYCLONEDDS_URI='file://'+str(args.sdk.resolve()/'sdk/loopback.xml'))
    import rclpy
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node('marsdog_native_pipeline_check')
    messages, status, raw_packets = defaultdict(list), [], []
    for topic in ('/SMX/Odom', '/SMX/Odom_2D'):
        node.create_subscription(Odometry, topic, lambda msg, key=topic: messages[key].append(msg), 100)
    node.create_subscription(TFMessage, '/tf', lambda msg: messages['/tf'].extend(msg.transforms), 100)
    node.create_subscription(String, '/marsdog/lowstate_status', lambda msg: status.append(json.loads(msg.data)), 10)
    node.create_subscription(String, '/marsdog/lowstate_raw', lambda msg: raw_packets.append(json.loads(msg.data)), 100)
    processes, logs = [], []
    try:
        log = (args.output/'launch.log').open('w'); logs.append(log)
        launch = subprocess.Popen(['ros2', 'launch', 'fusion_estimator', 'marsdog_capo_hardware.launch.py',
                                   'sdk_path:='+str(args.sdk), 'dds_domain:=143', 'config:='+str(config_path)], stdout=log,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(launch)
        deadline = time.monotonic()+8
        while node.count_publishers('/marsdog/imu') == 0 and launch.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if launch.poll() is not None:
            raise RuntimeError('Hardware launch failed; inspect launch.log')
        log = (args.output/'sdk_sim.log').open('w'); logs.append(log)
        simulation = subprocess.Popen([str(args.sim_python), str(args.sdk/'sim/marsdog_sim.pyc'),
                                       '--headless', '--seconds', '10', '--vx', '0', '--dds-domain', '143'],
                                      stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(simulation)
        deadline = time.monotonic()+30
        while launch.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        summary = dict(counts={key: len(value) for key, value in messages.items()}, status=status[-3:],
                       raw_packets=len(raw_packets), launch_exit=launch.poll(), simulation_exit=simulation.poll())
        summary['source'] = 'SDK 2100 simulation native DDS; hardware transport check, not real-robot accuracy'
        for topic in ('/SMX/Odom', '/SMX/Odom_2D'):
            odom = messages[topic]
            assert len(odom) > 100, f'Insufficient {topic} messages: {len(odom)}'
            stamps = [m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in odom]
            assert all(b > a for a, b in zip(stamps, stamps[1:])), 'Odometry stamps not increasing'
            for msg in odom:
                pose, twist = msg.pose.pose, msg.twist.twist
                assert all(math.isfinite(v) for v in [pose.position.x, pose.position.y, pose.position.z,
                           pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z,
                           twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.z])
                assert msg.header.frame_id == 'odom'
                assert msg.child_frame_id == ('base_link' if topic == '/SMX/Odom' else 'base_footprint')
            summary[topic] = dict(measured_hz=(len(stamps)-1)/(stamps[-1]-stamps[0]),
                                  final_position=[odom[-1].pose.pose.position.x, odom[-1].pose.pose.position.y,
                                                  odom[-1].pose.pose.position.z])
        assert len(messages['/tf']) > 100
        assert len(raw_packets) > 100
        assert all(len(p['q_rad']) == 14 and len(p['feedback_mono_s']) == 14 for p in raw_packets)
        assert all(m.header.frame_id == 'odom' and m.child_frame_id == 'base_footprint' for m in messages['/tf'])
        assert simulation.poll() == 0, 'SDK simulation did not finish normally'
        assert launch.poll() is not None, 'Launch did not shut down after loss of input'
        launch_text = (args.output/'launch.log').read_text()
        assert 'No valid aligned input' in launch_text, 'Input timeout not observed'
        summary['passed'] = True
        (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        print(json.dumps(summary, indent=2))
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for log in logs: log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
