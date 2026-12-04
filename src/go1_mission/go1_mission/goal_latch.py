"""One external final goal per attempt. No motion/action execution implemented."""
from enum import Enum
import math

class State(Enum):
    WAITING = 'waiting'
    RUNNING = 'running'
    FINISHED = 'finished'
    ABORTED = 'aborted'

class GoalLatch:
    def __init__(self):
        self.state = State.WAITING
        self.final_pose = None

    def accept_final(self, x, y, yaw, frame='map'):
        if self.state is not State.WAITING:
            raise RuntimeError('External goals are locked for this attempt')
        if frame != 'map' or not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError('Expected finite final pose in map')
        self.final_pose = (x, y, yaw)
        self.state = State.RUNNING

    def finish(self, physically_stopped):
        if self.state is not State.RUNNING or not physically_stopped:
            raise RuntimeError('Finish requires running attempt and physical stop')
        self.state = State.FINISHED

    def abort(self):
        self.state = State.ABORTED
