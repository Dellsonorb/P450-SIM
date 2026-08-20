import unittest

from brick_initial_discovery.validation import (acceptance_passed,
                                                 matrix_has_required_coverage,
                                                 summarize_trials)


class ValidationTest(unittest.TestCase):
    def test_reports_detection_error_time_and_safe_rejections(self):
        trials = [
            {'expect_success': True, 'detected': True, 'xy_error': 0.02,
             'z_error': 0.003, 'position_error': 0.021,
             'yaw_error': 0.04, 'search_time': 4.0, 'passed': True,
             'ready_motion': {'success': True, 'duration': 5.2,
                              'arrival_max_error': 0.006},
             'motion_history': [
                 {'view': 'center_close', 'success': True,
                  'duration': 1.4, 'planned_duration': 1.0,
                  'arrival_max_error': 0.004}]},
            {'expect_success': True, 'detected': False, 'passed': False,
             'ready_motion': {'success': True, 'duration': 5.1,
                              'arrival_max_error': 0.007},
             'motion_history': []},
            {'expect_success': False, 'detected': False, 'passed': True,
             'ready_motion': {'success': True, 'duration': 5.3,
                              'arrival_max_error': 0.005},
             'motion_history': [
                 {'view': 'center_close', 'success': True,
                  'duration': 1.6, 'planned_duration': 1.1,
                  'arrival_max_error': 0.008}]},
        ]
        result = summarize_trials(trials)
        self.assertEqual(2, result['valid_trials'])
        self.assertEqual(1, result['detections'])
        self.assertAlmostEqual(0.5, result['detection_success_rate'])
        self.assertEqual(1, result['safe_rejections'])
        self.assertEqual(0.02, result['xy_error']['max'])
        self.assertEqual(3, result['ready_motion']['attempts'])
        self.assertEqual(2, result['view_motion']['attempts'])
        self.assertEqual(0.008,
                         result['view_motion']['arrival_max_error']['max'])
        self.assertEqual(2,
                         result['view_motion']['per_view']['center_close'][
                             'attempts'])
        self.assertFalse(result['all_passed'])

    def test_acceptance_enforces_counts_and_geometric_coverage(self):
        summary = {'all_passed': True, 'valid_trials': 15,
                   'control_trials': 3, 'detections': 15,
                   'safe_rejections': 3,
                   'ready_motion': {'attempts': 18, 'successes': 18},
                   'view_motion': {'failures': 0,
                                   'observed_views': 9}}
        self.assertTrue(acceptance_passed(summary, 15, 3))
        summary['valid_trials'] = 14
        self.assertFalse(acceptance_passed(summary, 15, 3))
        matrix = {'scenarios': [
            {'expect_success': True, 'brick_x': 0.72, 'brick_y': -0.52,
             'brick_yaw': -1.13},
            {'expect_success': True, 'brick_x': 1.65, 'brick_y': 0.58,
             'brick_yaw': 1.57},
        ]}
        self.assertTrue(matrix_has_required_coverage(matrix))
        matrix['scenarios'][1]['brick_y'] = 0.2
        self.assertFalse(matrix_has_required_coverage(matrix))


if __name__ == '__main__':
    unittest.main()
