"""Official Unitree camera SDK adapter contract; not a V4L2 replacement."""
from abc import ABC, abstractmethod

class CameraBackend(ABC):
    @abstractmethod
    def open(self, side):
        """Select left/right using the official SDK on the correct host."""

    @abstractmethod
    def read_compressed(self):
        """Return original timestamp, optical frame, format and encoded bytes.

        Calibrated capture time must be in the shared ROS clock domain.
        Format must match CompressedImage semantics. No invented intrinsics.
        """

    @abstractmethod
    def close(self): ...
