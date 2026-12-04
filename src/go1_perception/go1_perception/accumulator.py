"""Attempt-local marker confirmation, independent of ROS/OpenCV."""
class MarkerAccumulator:
    CAMERAS = {'left', 'right', 'front'}

    def __init__(self, confirmations=3):
        if type(confirmations) is not int or confirmations < 1:
            raise ValueError('confirmations must be a positive integer')
        self.confirmations = confirmations
        self._last_frame = {}
        self._counts = {}
        self.ids = set()

    def observe(self, camera, stamp_ns, ids):
        if camera not in self.CAMERAS:
            raise ValueError('Unknown camera')
        if type(stamp_ns) is not int or stamp_ns < 0:
            raise ValueError('Invalid image timestamp')
        if any(type(x) is not int or x < 0 for x in ids):
            raise ValueError('Marker IDs must be nonnegative integers')
        unique = set(ids)
        # Duplicate/out-of-order frames must not create confirmations.
        if stamp_ns <= self._last_frame.get(camera, -1):
            return sorted(self.ids)
        self._last_frame[camera] = stamp_ns
        for marker in unique:
            key = (camera, marker)
            self._counts[key] = min(self.confirmations, self._counts.get(key, 0) + 1)
            if self._counts[key] >= self.confirmations:
                self.ids.add(marker)
        return sorted(self.ids)
