from __future__ import division

import os
import unittest

import yaml


PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class ConfigurationTest(unittest.TestCase):
    def load(self, relative):
        with open(os.path.join(PACKAGE, relative)) as stream:
            return yaml.safe_load(stream)

    def test_coarse_threshold_and_parameterized_views_are_isolated(self):
        estimator = self.load('config/coarse_pose_estimator.yaml')
        search = self.load('config/search_views.yaml')
        self.assertLess(estimator['min_cloud_points'], 60000)
        self.assertEqual('flat', estimator['brick_orientation_mode'])
        self.assertGreaterEqual(len(search['views']), 6)
        self.assertEqual(len(search['views']),
                         len(set(item['name'] for item in search['views'])))
        self.assertTrue(all(len(item['positions']) == 6
                            for item in search['views']))
        self.assertEqual('odom', search['output_frame'])
        self.assertEqual('/ground_pick/known_brick_pose',
                         search['output_topic'])

    def test_demo_cannot_trigger_navigation_refine_or_pick(self):
        path = os.path.join(PACKAGE,
                            'launch/initial_discovery_demo.launch')
        with open(path) as stream:
            launch = stream.read()
        for forbidden in ('move_base', 'ground_pick_orchestrator',
                          'brick_pick_node', '/brick_pose'):
            self.assertNotIn(forbidden, launch)
        self.assertIn('spawn_controllers" value="true', launch)
        self.assertIn('stationary_search_robot.launch', launch)
        self.assertIn('worlds/empty.world', launch)
        self.assertIn('bunker_aubo_moveit_config', launch)
        self.assertIn('allow_trajectory_execution" value="false', launch)
        self.assertIn('brick_orientation_mode', launch)
        self.assertIn('orientation_mode:=$(arg brick_orientation_mode)',
                      launch)

        robot_path = os.path.join(
            PACKAGE, 'launch/stationary_search_robot.launch')
        with open(robot_path) as stream:
            robot_launch = stream.read()
        self.assertNotIn(' -J ', robot_launch)
        self.assertIn('mobile_base:=false', robot_launch)
        self.assertIn('spawn_controllers" default="true', robot_launch)
        self.assertIn(
            'args="joint_state_controller arm_controller gripper_controller"',
                      robot_launch)

    def test_search_execution_uses_moveit_and_trajectory_controller(self):
        node_path = os.path.join(PACKAGE,
                                 'scripts/initial_discovery_node.py')
        with open(node_path) as stream:
            node = stream.read()
        self.assertIn('moveit_commander', node)
        self.assertIn('FollowJointTrajectoryAction', node)
        self.assertIn('ReadyTrajectoryExecutor', node)
        self.assertIn('JointTrajectoryPoint', node)
        self.assertIn('wait_for_servers=self.controller_wait_timeout', node)
        self.assertNotIn('set_model_configuration', node)
        self.assertNotIn('bounded_gazebo', node)

        search = self.load('config/search_views.yaml')
        self.assertEqual('manipulator', search['move_group'])
        self.assertEqual('/arm_controller/follow_joint_trajectory',
                         search['trajectory_action'])
        self.assertGreater(search['arrival_stable_duration'], 0.0)
        self.assertGreater(search['arrival_position_tolerance'], 0.0)
        self.assertGreater(search['trajectory_timeout_margin'], 0.0)
        self.assertEqual(6, len(search['ready_positions']))
        self.assertGreater(search['ready_duration'], 0.0)

        monitor_path = os.path.join(
            PACKAGE, 'scripts/initial_discovery_trial_monitor.py')
        with open(monitor_path) as stream:
            monitor = stream.read()
        self.assertIn("'ready_motion': status.get('ready_motion')", monitor)
        self.assertIn(
            "'motion_history': status.get('motion_history', [])", monitor)

        trial = self.load_launch('launch/initial_discovery_trial.launch')
        timeout = trial.find(
            ".//node[@name='initial_discovery_trial_monitor']/param[@name='timeout']")
        self.assertGreaterEqual(float(timeout.attrib['value']), 85.0)

    def load_launch(self, relative):
        import xml.etree.ElementTree as ET
        return ET.parse(os.path.join(PACKAGE, relative)).getroot()


if __name__ == '__main__':
    unittest.main()
