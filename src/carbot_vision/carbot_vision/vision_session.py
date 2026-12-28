"""Software frame boundary and typed text protocol shared with the C++ consumer.

Camera timestamps are not assumed to be synchronized with CLOCK_MONOTONIC.
Drop one pending callback after a new gate; subsequent *received* images belong
to the new session. This is not a guarantee about sensor exposure time.
"""
import math


class VisionSession:
    def __init__(self):
        self.session = 0
        self.mode = 'preview'
        self.sequence = 0
        self.discard_next = False

    def gate(self, text):
        fields = text.split()
        if len(fields) != 2 or fields[1] not in ('reset', 'run', 'pause', 'preview'):
            raise ValueError('invalid vision gate')
        token = int(fields[0])
        if token <= 0:
            raise ValueError('invalid session')
        if token == self.session and fields[1] == self.mode:
            return False
        self.session, self.mode = token, fields[1]
        self.sequence = 0
        self.discard_next = True
        return True

    def accepts_frame(self):
        if self.discard_next:
            self.discard_next = False
            return False
        return self.mode in ('run', 'preview')

    def sample(self, generated_ns, error, valid, held):
        if self.mode != 'run':
            return None
        if not math.isfinite(error):
            error, valid, held = 0.0, False, False
        self.sequence += 1
        return (f'sample {self.session} {self.sequence} {generated_ns} '
                f'{error:.17g} {int(valid)} {int(held)}')
