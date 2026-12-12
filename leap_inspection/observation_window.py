"""Count distinct camera frames captured after a station arrival."""


REQUIRED_FRAMES = 3


class ObservationWindow:
    def __init__(self, after_stamp_ns):
        self.last_stamp_ns = after_stamp_ns
        self.skipped_frames = 0
        self.last_ids = None
        self.consecutive = 0
        self.saw_marker = False

    def accept_stamp(self, stamp_ns):
        if stamp_ns <= self.last_stamp_ns:
            self.skipped_frames += 1
            return False
        self.last_stamp_ns = stamp_ns
        return True

    def record_ids(self, ids):
        self.consecutive = self.consecutive + 1 if ids == self.last_ids else 1
        self.last_ids = ids
        self.saw_marker = self.saw_marker or bool(ids)
        return self.consecutive >= REQUIRED_FRAMES
