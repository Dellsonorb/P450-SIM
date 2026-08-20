import unittest

from brick_initial_discovery.search_state import SearchState


class SearchStateTest(unittest.TestCase):
    def test_advances_views_and_only_one_terminal_transition(self):
        state = SearchState(['center', 'left', 'right'])
        self.assertEqual('IDLE', state.state)
        self.assertTrue(state.start())
        self.assertEqual('center', state.current_view)
        self.assertTrue(state.next_view())
        self.assertEqual('left', state.current_view)
        self.assertTrue(state.accept('stable_pose'))
        self.assertEqual('FOUND', state.state)
        self.assertFalse(state.accept('duplicate'))
        self.assertFalse(state.next_view())

    def test_exhaustion_and_fault_are_safe_rejections(self):
        state = SearchState(['only'])
        state.start()
        self.assertFalse(state.next_view())
        self.assertEqual('REJECTED', state.state)
        self.assertEqual('search_exhausted', state.detail)
        other = SearchState(['one'])
        other.start()
        self.assertTrue(other.fail('configuration_service_failed'))
        self.assertEqual('REJECTED', other.state)
        self.assertFalse(other.fail('late_failure'))


if __name__ == '__main__':
    unittest.main()
