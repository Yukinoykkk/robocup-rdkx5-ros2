import unittest
from carbot_vision.vision_session import VisionSession


class VisionSessionTests(unittest.TestCase):
    def test_pause_then_reset_has_new_first_frame(self):
        session = VisionSession()
        self.assertTrue(session.gate('100 pause'))
        self.assertFalse(session.accepts_frame())
        self.assertFalse(session.accepts_frame())
        self.assertIsNone(session.sample(150, 42, True, False))
        self.assertTrue(session.gate('200 run'))
        self.assertFalse(session.accepts_frame())  # discard queued input
        self.assertTrue(session.accepts_frame())
        self.assertEqual(session.sample(300, 42, True, False), 'sample 200 1 300 42 1 0')
        self.assertFalse(session.gate('200 run'))  # repeats cannot reset history/sequence
        self.assertTrue(session.accepts_frame())
        self.assertEqual(session.sample(400, 0, False, True), 'sample 200 2 400 0 0 1')

    def test_preview_and_new_session_cancel_old_sequence(self):
        session = VisionSession()
        session.gate('100 run')
        session.sample(200, 5, True, False)
        session.gate('300 preview')
        self.assertIsNone(session.sample(400, 6, True, False))
        session.gate('500 run')
        self.assertEqual(session.sample(600, float('nan'), True, False), 'sample 500 1 600 0 0 0')

    def test_invalid_gates_do_not_change_session(self):
        session = VisionSession()
        session.gate('100 run')
        for text in ('bad', '0 run', '-1 run', '200 wrong', '200 run extra'):
            with self.assertRaises(ValueError): session.gate(text)
            self.assertEqual(session.session, 100)

    def test_reset_ack_retry_cannot_consume_sequence_before_run(self):
        session = VisionSession()
        self.assertTrue(session.gate('100 reset'))
        for _ in range(4):
            self.assertFalse(session.accepts_frame())
            self.assertIsNone(session.sample(200, 1., True, False))
            self.assertFalse(session.gate('100 reset'))
        self.assertTrue(session.gate('100 run'))
        self.assertFalse(session.accepts_frame())
        self.assertTrue(session.accepts_frame())
        self.assertEqual(session.sample(300, 1., True, False), 'sample 100 1 300 1 1 0')


if __name__ == '__main__':
    unittest.main()
