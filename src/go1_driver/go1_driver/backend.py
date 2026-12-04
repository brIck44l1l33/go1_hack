"""Backend contract only. No robot connection or fabricated SDK API."""
from abc import ABC, abstractmethod

class FreeDogBackend(ABC):
    """One instance owns the SDK. Construct in either stock or custom mode.

    Implement from the organiser fork. Every low-level command MUST go through
    mandatory coordinate/self-collision safety functions, before transport.
    Enforce exclusive hardware ownership, independent heartbeat, joint order,
    finite values, limits and fresh timestamps. Safe stop is SDK/mode specific.
    Never implement safe_stop as an assumed zero-torque command.
    """
    @abstractmethod
    def connect(self): ...

    @abstractmethod
    def read_state(self): ...

    @abstractmethod
    def send_stock_velocity(self, vx, yaw_rate): ...

    @abstractmethod
    def send_joint_command_via_required_sdk_safety(self, command): ...

    @abstractmethod
    def safe_stop(self): ...

    @abstractmethod
    def close(self): ...
