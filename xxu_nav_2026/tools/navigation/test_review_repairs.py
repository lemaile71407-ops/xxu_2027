#!/usr/bin/env python3
"""Regression checks for freshness, process ownership and model contracts.

Source ROS Jazzy first. By default no ROS nodes or simulations are started.
Set XXU_REVIEW_CHASSIS_EXECUTABLE to a rebuilt chassis binary to also run
the isolated node check (domain 193, private topic names, no robot drivers).
"""

import importlib.util
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped


WORKSPACE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WORKSPACE / 'src/xxu_sim_bringup'))
from xxu_sim_bringup.simulation_processes import Process, select_trees


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


interfaces = load('review_interfaces', Path(__file__).with_name('check_interfaces.py'))
navigation = load('review_navigation', Path(__file__).with_name('check_ega_navigation.py'))


class ShutdownTest(unittest.TestCase):
    def test_controller_timing_uses_nav2_warnings_even_if_rate_rounds_to_target(self):
        self.assertEqual(navigation.controller_timing_evidence([])['frequency_hz'], None)
        result = navigation.controller_timing_evidence([
            '[controller_server-1] Controller frequency set to 40.0000Hz',
            '[controller_server-1] Control loop missed its desired rate of 40.0000 Hz. '
            'Current loop rate is 40.0000 Hz.',
            '[behavior_server-2] Control loop missed its desired rate of 10.0000 Hz.',
        ])
        self.assertEqual(result, {'frequency_hz': 40., 'deadline_warnings': 1})

    def test_shutdown_requires_a_clean_exit_for_each_process(self):
        started = ['[INFO] [collision_monitor_main-28]: process started with pid [1]',
                   '[INFO] [nav2_navigation_startup.py-30]: process started with pid [2]']
        clean = [line.replace('started with pid', 'has finished cleanly') for line in started]
        self.assertTrue(navigation.shutdown_evidence(started + clean)['passed'])
        self.assertFalse(navigation.shutdown_evidence([])['passed'])
        self.assertFalse(navigation.shutdown_evidence(started + clean[:1])['passed'])
        died = '[ERROR] [collision_monitor_main-28]: process has died [pid 1, exit code -11]'
        self.assertFalse(navigation.shutdown_evidence(started + [died, clean[1]])['passed'])

        bridge = '[INFO] [parameter_bridge-9]: process started with pid [3]'
        abort = '[ERROR] [parameter_bridge-9]: process has died [pid 3, exit code -6]'
        self.assertFalse(navigation.shutdown_evidence(started + clean + [bridge, abort])['passed'])
        self.assertFalse(navigation.shutdown_evidence(started + clean + [bridge])['passed'])
        gazebo = '[INFO] [gazebo-3]: process started with pid [4]'
        self.assertFalse(navigation.shutdown_evidence(started + clean + [gazebo])['passed'])
        exception = '[ERROR] [launch]: Caught exception in launch'
        self.assertFalse(navigation.shutdown_evidence(started + clean + [exception])['passed'])

    def test_launch_stops_before_residual_group(self):
        proc = Mock(pid=123)
        def signal_group(pid, sig):
            proc.send_signal.assert_called_once_with(signal.SIGINT)
            proc.wait.assert_called_once_with(timeout=12)
            self.assertEqual((pid, sig), (123, signal.SIGINT))
            raise ProcessLookupError

        with patch.object(navigation.os, 'killpg', side_effect=signal_group) as group:
            self.assertFalse(navigation.stop_launch(proc))
            group.assert_called_once()

    def test_paused_clock_and_repeated_stop_signals(self):
        module = load('paused_startup', WORKSPACE / 'src/xxu_bringup/scripts/nav2_navigation_startup.py')
        handlers = {}
        ros, node = Mock(), Mock()

        def interrupt(_node, *, timeout_sec):
            self.assertTrue(0 < timeout_sec <= .1)
            for sig in (module.signal.SIGINT, module.signal.SIGTERM):
                handlers[sig](sig, None)

        ros.spin_once.side_effect = interrupt
        ros.ok.side_effect = [True, True, False]
        with patch.object(module, 'rclpy', ros), patch.object(module, 'NavigationStartup', return_value=node), \
                patch.object(module.signal, 'signal', side_effect=handlers.__setitem__):
            module.main()
        ros.spin_once.assert_called_once()
        node.idle_scan.stop.assert_called_once()
        node.destroy_node.assert_called_once()
        ros.try_shutdown.assert_called_once()

    def test_startup_handles_interrupt_during_spin_and_idle_cancellation(self):
        from rclpy.executors import ExternalShutdownException
        module = load('shutdown_startup', WORKSPACE / 'src/xxu_bringup/scripts/nav2_navigation_startup.py')
        for exception in (KeyboardInterrupt, ExternalShutdownException):
            for during_cleanup in (False, True):
                with self.subTest(exception=exception, during_cleanup=during_cleanup):
                    ros, node = Mock(), Mock()
                    ros.ok.return_value = True
                    if during_cleanup:
                        ros.ok.side_effect = [False, True]
                        node.idle_scan.stop.side_effect = exception()
                    else:
                        ros.spin_once.side_effect = exception()
                    with patch.object(module, 'rclpy', ros), \
                            patch.object(module, 'NavigationStartup', return_value=node), \
                            patch.object(module.signal, 'signal'):
                        module.main()
                    node.destroy_node.assert_called_once()
                    ros.try_shutdown.assert_called_once()
                    ros.shutdown.assert_not_called()


@unittest.skipUnless(os.environ.get('XXU_REVIEW_COLLISION_EXECUTABLE'), 'monitor binary not selected')
class CollisionShutdownTest(unittest.TestCase):
    def test_interrupt_during_scan_transform_with_paused_clock(self):
        # One-shot CLI messages only. A missing transform keeps the callback in flight.
        env = dict(os.environ, ROS_DOMAIN_ID='178', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        namespace = f'/shutdown_probe_{os.getpid()}'
        monitor = namespace + '/collision_monitor'
        config = WORKSPACE / 'maps/rmul_rotating_20261112/navigation.yaml'
        params = yaml.safe_load(config.read_text())['collision_monitor']['ros__parameters']
        params.update(use_sim_time=True, cmd_vel_in_topic='input', cmd_vel_out_topic='output')
        params['scan']['topic'] = 'probe_scan'
        params['FootprintApproach']['footprint_topic'] = 'probe_footprint'
        params['EmergencyStop']['polygon_pub_topic'] = 'probe_polygon'

        def cli(*args):
            result = subprocess.run(['ros2', *args], env=env, timeout=12, text=True,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            self.assertEqual(result.returncode, 0, result.stdout)
            return result.stdout

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'monitor.yaml'
            path.write_text(yaml.safe_dump({monitor: {'ros__parameters': params}}))
            cmd = [env['XXU_REVIEW_COLLISION_EXECUTABLE'], '--ros-args', '--params-file', str(path),
                   '-r', '__ns:=' + namespace, '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
                   '-r', '/clock:=clock']
            with subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True) as proc:
                try:
                    from lifecycle_msgs.msg import Transition
                    for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                        reply = cli('service', 'call', monitor + '/change_state',
                                    'lifecycle_msgs/srv/ChangeState', f'{{transition: {{id: {transition}}}}}')
                        self.assertIn('success=True', reply)
                    cli('topic', 'pub', '--once', '--keep-alive', '0.2', namespace + '/probe_scan',
                        'sensor_msgs/msg/LaserScan',
                        '{header: {stamp: {sec: 1}, frame_id: probe_laser}, angle_increment: 0.1, '
                        'range_min: 0.01, range_max: 10.0, ranges: [4.0]}')
                    cli('topic', 'pub', '--once', '--keep-alive', '0.1', namespace + '/input',
                        'geometry_msgs/msg/TwistStamped',
                        '{header: {stamp: {sec: 1}, frame_id: base_link}, twist: {linear: {x: 0.1}}}')
                    proc.send_signal(signal.SIGINT)
                    log, _ = proc.communicate(timeout=4)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.wait()
            self.assertEqual(proc.returncode, 0, log)
            self.assertIn('probe_laser', log)
            self.assertIn('Cleaning up', log)
            self.assertLess(log.index('probe_laser'), log.index('Cleaning up'), log)


class FreshnessTest(unittest.TestCase):
    def test_installed_cpp_gate_source_stamp_and_steady_timeout(self):
        subprocess.run([sys.executable, str(Path(__file__).with_name('test_cpp_bridge_pipeline.py')),
                        'CppPipelineTest.test_watchdog_source_stamp_and_paused_clock_fail_closed'], check=True)


class ProcessOwnershipTest(unittest.TestCase):
    def test_only_owned_simulation_and_mapping_trees_are_selected(self):
        def process(pid, parent, package, launch, cwd):
            return Process(pid, parent, str(pid), ('ros2', 'launch', package, launch), Path(cwd))
        processes = {
            1: process(1, 0, 'xxu_sim_bringup', 'rmul_navigation.launch.py', '/work'),
            2: Process(2, 1, '2', ('chassis_controller',), Path('/other')),
            3: process(3, 0, 'xxu_sim_bringup', 'rmul_navigation.launch.py', '/other'),
            4: process(4, 0, 'xxu_hardware', 'chassis_lower_bridge.launch.py', '/work'),
            5: process(5, 0, 'other_robot', 'simulation.launch.py', '/work'),
            6: process(6, 0, 'xxu_sim_bringup', 'rm_sim_gazebo.launch.py', '/work/src'),
            7: Process(7, 4, '7', ('chassis_lower_bridge.py',), Path('/work')),
        }
        self.assertEqual(select_trees(processes, Path('/work')), ({1, 6}, {1, 2, 6}))
        self.assertEqual(select_trees(processes, Path('/work'), caller=2), ({6}, {6}))


class ContractTest(unittest.TestCase):
    def test_model_endpoint_changes_are_rejected(self):
        path = WORKSPACE / 'src/xxu_bringup/config/robot_interfaces.yaml'
        self.assertEqual(interfaces.check(WORKSPACE)[2], [])
        for key in ['wheel_command', 'rm_lidar']:
            with self.subTest(key=key), tempfile.TemporaryDirectory() as folder:
                data = yaml.safe_load(path.read_text())
                data['topics']['simulation'][key]['name'] = '/wrong/{wheel}' if key == 'wheel_command' else '/wrong'
                candidate = Path(folder) / 'contract.yaml'
                candidate.write_text(yaml.safe_dump(data))
                errors = interfaces.check(WORKSPACE, candidate)[2]
                self.assertTrue(any('ega_folded' in error for error in errors), errors)

    def test_interface_module_does_not_import_launch_or_nav2(self):
        source = WORKSPACE / 'src/xxu_bringup'
        code = (f'import sys; sys.path.insert(0, {str(source)!r}); '
                'import xxu_bringup.interfaces; '
                'assert not any(x.startswith(("launch", "nav2_common")) for x in sys.modules)')
        subprocess.run([sys.executable, '-I', '-c', code], check=True)


class ParkingEvidenceTest(unittest.TestCase):
    def test_through_requires_all_waypoints_in_order(self):
        evidence = navigation.waypoint_evidence
        via = [[5.9, 2.], [5.9, 1.15]]
        self.assertFalse(evidence(via, [[2., 2.], [2., 1.15]], .7)['passed'])
        self.assertFalse(evidence(via, via[::-1], .7)['passed'])
        self.assertFalse(evidence(via, [[5.9, 1.5]], .7)['passed'])
        self.assertFalse(evidence(via, [], .7)['passed'])
        self.assertTrue(evidence(via, via, .7)['passed'])
        with self.assertRaises(ValueError):
            evidence(via, via, math.nan)

    def test_overshoot_includes_return_before_settling(self):
        measure = navigation.sampled_overshoot_m
        self.assertAlmostEqual(measure([3, 2], [2, 2], [[2.1, 2], [1.93, 2], [2, 2]]), .07)
        self.assertAlmostEqual(measure([0, 0], [3, 4], [[3.06, 4.08]]), .1)
        self.assertEqual(measure([0, 0], [1, 0], [[.99, .2]]), 0.)
        self.assertIsNone(measure([0, 0], [0, 0], [[.1, 0]]))
        self.assertIsNone(measure([0, 0], [1, 0], []))
        self.assertIsNone(measure([0, 0], [1, 0], [[math.nan, 0]]))

    def history(self):
        return {key: [(99.3 + .2 * i, 9.3 + .2 * i, list(values)) for i in range(4)]
                for key, values in {'truth': [2., 3., math.pi - .001], 'odom': [0., 0., 0.],
                                    'safe': [0., 0., 0.], 'wheels': [0.]}.items()}

    def test_parking_waits_for_clock_without_replacing_observations(self):
        history = self.history()
        now = time.monotonic()
        for rows in history.values():
            rows[:] = [(now + (t - 100.), stamp, values) for t, stamp, values in rows]
        latest = history['wheels'][-1][1]
        clock = [latest - .002]

        def advance(_):
            clock[0] = latest
            history['wheels'].append((time.monotonic(), latest + .001, [1.]))

        result = navigation.parking_snapshot(history, lambda: clock[0], advance)
        self.assertTrue(result['passed'])
        self.assertEqual(result['samples']['wheels'], 4)
        self.assertFalse(navigation.parking_snapshot(history, lambda: latest, time.sleep)['passed'])

    def test_zero_commands_do_not_prove_body_has_stopped(self):
        history = self.history()
        self.assertTrue(navigation.parking_evidence(history, 100., 10.)['passed'])
        history['odom'][-1][2][0] = .1
        self.assertFalse(navigation.parking_evidence(history, 100., 10.)['passed'])

    def test_drift_and_return_to_origin_are_detected(self):
        history = self.history()
        history['truth'][1][2][0] += .02
        self.assertFalse(navigation.parking_evidence(history, 100., 10.)['passed'])

    def test_stale_and_missing_observations_fail_closed(self):
        for key in self.history():
            history = self.history()
            history[key] = []
            self.assertFalse(navigation.parking_evidence(history, 100., 10.)['passed'])
        self.assertFalse(navigation.parking_evidence(self.history(), 101., 11.)['passed'])


@unittest.skipUnless(os.environ.get('XXU_REVIEW_CHASSIS_EXECUTABLE'), 'rebuilt chassis executable not selected')
class ChassisInputTest(unittest.TestCase):
    def test_invalid_stamps_stop_without_crashing_and_valid_commands_recover(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Float64MultiArray

        with patch.dict(os.environ, {'ROS_DOMAIN_ID': '193', 'ROS_LOCALHOST_ONLY': '1'}):
            context = Context()
            rclpy.init(context=context)
            node = rclpy.create_node('review_chassis_observer', context=context, enable_rosout=False,
                                     start_parameter_services=False)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            messages = []
            publisher = node.create_publisher(TwistStamped, '/review_repair/cmd_vel', 10)
            subscription = node.create_subscription(Float64MultiArray, '/review_repair/wheels',
                                                    lambda message: messages.append(list(message.data)), 10)
            def wait_for(predicate, timeout=5.):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.02)
                    if predicate():
                        return True
                return False

            try:
                for fresh in ['false', 'true']:
                    with self.subTest(require_fresh_stamp=fresh), tempfile.TemporaryFile() as log:
                        proc = subprocess.Popen([
                            os.environ['XXU_REVIEW_CHASSIS_EXECUTABLE'], '--ros-args',
                            '-p', 'cmd_vel_topic:=/review_repair/cmd_vel',
                            '-p', 'wheel_command_topic:=/review_repair/wheels',
                            '-p', 'require_fresh_stamp:=' + fresh], stdout=log, stderr=subprocess.STDOUT)
                        try:
                            self.assertTrue(wait_for(lambda: publisher.get_subscription_count() > 0))
                            def send(sec=None, nanosec=None):
                                message = TwistStamped()
                                message.header.frame_id = 'base_link'
                                message.header.stamp = node.get_clock().now().to_msg()
                                if sec is not None:
                                    message.header.stamp.sec = sec
                                if nanosec is not None:
                                    message.header.stamp.nanosec = nanosec
                                message.twist.linear.x = 1.
                                publisher.publish(message)
                            for sec, nanosec in [(-1, 0), (0, 1_000_000_000)]:
                                messages.clear()
                                send()
                                self.assertTrue(wait_for(lambda: any(max(map(abs, row)) > 1 for row in messages)))
                                messages.clear()
                                send(sec, nanosec)
                                self.assertTrue(wait_for(lambda: any(max(map(abs, row)) == 0 for row in messages)))
                                self.assertIsNone(proc.poll())
                            messages.clear()
                            send()
                            self.assertTrue(wait_for(lambda: any(max(map(abs, row)) > 1 for row in messages)))
                            messages.clear()
                            self.assertTrue(wait_for(lambda: any(max(map(abs, row)) == 0 for row in messages), 1.))
                        finally:
                            proc.terminate()
                            try:
                                proc.wait(timeout=5)
                            except subprocess.TimeoutExpired:
                                proc.kill()
                                proc.wait()
                            wait_for(lambda: publisher.get_subscription_count() == 0, 2.)
            finally:
                node.destroy_subscription(subscription)
                executor.shutdown()
                node.destroy_node()
                context.try_shutdown()


if __name__ == '__main__':
    unittest.main()
