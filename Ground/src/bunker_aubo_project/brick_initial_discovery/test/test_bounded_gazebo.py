import unittest

from brick_initial_discovery.bounded_gazebo import set_configuration_command


class BoundedGazeboTest(unittest.TestCase):
    def test_service_client_is_kill_bounded_and_uses_no_shell(self):
        command = set_configuration_command(
            3.5, 'bunker_aubo', 'robot_description', ['j1', 'j2'],
            [0.1, -0.2])
        self.assertEqual('timeout', command[0])
        self.assertIn('--kill-after=1s', command)
        self.assertIn('3.500s', command)
        self.assertEqual('rosservice', command[-4])
        self.assertEqual('call', command[-3])
        self.assertEqual('/gazebo/set_model_configuration', command[-2])
        self.assertIn('bunker_aubo', command[-1])


if __name__ == '__main__':
    unittest.main()
