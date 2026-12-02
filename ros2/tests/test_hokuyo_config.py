#!/usr/bin/env python3
"""Check the Hokuyo contract on the build machine: parameter file, udev rule and the resolved compose service."""
import json
import math
import os
import subprocess
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
UTM_30LX_HALF_RANGE_RAD = math.radians(135.0)
FULL_RANGE_TOLERANCE_RAD = 0.001


def load_compose_services(*profiles):
    command = ['docker', 'compose', '-f', str(ROOT / 'ros2/compose.yaml')]
    for profile in profiles:
        command += ['--profile', profile]
    command += ['config', '--format', 'json']
    environment = dict(os.environ, DDT_SERIAL_DEVICE='/dev/test')
    return json.loads(subprocess.check_output(command, env=environment))['services']


class HokuyoParametersTest(unittest.TestCase):
    def setUp(self):
        config = yaml.safe_load((ROOT / 'ros2/config/hokuyo.yaml').read_text())
        self.parameters = config['urg_node']['ros__parameters']

    def test_contract(self):
        self.assertEqual(self.parameters['serial_port'], '/dev/hokuyo')
        # urg_node calls it laser_frame_id; a plain frame_id would be ignored and the frame would stay "laser".
        self.assertEqual(self.parameters['laser_frame_id'], 'hokuyo_link')
        self.assertNotIn('frame_id', self.parameters)

    def test_serial_connection_only(self):
        # urg_node uses Ethernet as soon as ip_address is not empty.
        self.assertNotIn('ip_address', self.parameters)

    def test_default_angles_are_the_whole_range_of_the_utm_30lx(self):
        self.assertAlmostEqual(self.parameters['angle_min'], -UTM_30LX_HALF_RANGE_RAD, delta=FULL_RANGE_TOLERANCE_RAD)
        self.assertAlmostEqual(self.parameters['angle_max'], UTM_30LX_HALF_RANGE_RAD, delta=FULL_RANGE_TOLERANCE_RAD)


class HokuyoUdevRuleTest(unittest.TestCase):
    def test_rule_names_the_device_by_vendor_id_without_ttyacm_number(self):
        rules = (ROOT / 'scripts/udev/70-tsukuchalle.rules').read_text()
        hokuyo_rules = [line for line in rules.splitlines()
                        if not line.startswith('#') and 'SYMLINK+="hokuyo"' in line]
        self.assertEqual(len(hokuyo_rules), 1)
        rule = hokuyo_rules[0]
        self.assertIn('SUBSYSTEM=="tty"', rule)
        self.assertIn('ENV{ID_VENDOR_ID}=="15d1"', rule)
        self.assertNotIn('ttyACM', rule)
        self.assertIn('GROUP="dialout"', rule)
        self.assertIn('MODE="0660"', rule)
        self.assertIn('ENV{ID_MM_DEVICE_IGNORE}="1"', rule)

    def test_install_script_lists_the_symlink(self):
        self.assertIn('/dev/hokuyo', (ROOT / 'scripts/udev/install.sh').read_text())


class HokuyoComposeTest(unittest.TestCase):
    def setUp(self):
        self.services = load_compose_services('hokuyo')

    def test_not_started_without_its_profile(self):
        self.assertNotIn('hokuyo', load_compose_services())

    def test_service_follows_the_other_sensors_and_the_drive_device_access(self):
        service = self.services['hokuyo']
        self.assertEqual(service['profiles'], ['hokuyo'])
        self.assertEqual(service['restart'], 'on-failure')
        self.assertEqual(service['image'], self.services['drive']['image'])
        self.assertEqual(service['ipc'], 'host')
        self.assertEqual(service['pid'], 'host')
        self.assertEqual(service['network_mode'], 'host')
        self.assertEqual(service['group_add'], self.services['drive']['group_add'])
        self.assertEqual(service['device_cgroup_rules'], ['c 166:* rmw'])
        targets = {volume['target']: volume for volume in service['volumes']}
        self.assertIn('/dev', targets)
        self.assertTrue(targets['/config/hokuyo.yaml']['read_only'])
        self.assertTrue(targets['/config/hokuyo.yaml']['source'].endswith('ros2/config/hokuyo.yaml'))

    def test_command_runs_urg_node_with_the_mounted_parameters(self):
        command = self.services['hokuyo']['command']
        self.assertEqual(command[0], '/opt/ros/jazzy/lib/urg_node/urg_node_driver')
        self.assertEqual(command[command.index('--params-file') + 1], '/config/hokuyo.yaml')

    def test_logs_are_bounded_while_the_sensor_is_missing(self):
        # urg_node logs an ERROR about twice a second without the sensor (also when its 12 V is off).
        service = self.services['hokuyo']
        self.assertEqual(service['logging']['driver'], 'json-file')
        self.assertEqual(service['logging']['options'], {'max-size': '10m', 'max-file': '3'})
        # no ROS log file in /tmp/ros_log (it would live in the container's writable layer)
        self.assertIn('--disable-external-lib-logs', service['command'])


if __name__ == '__main__':
    unittest.main()
