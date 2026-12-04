#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace go1_cameras {
// Internal adapter contract, not an assertion about the vendor SDK API.
struct EncodedFrame {
  std::int64_t capture_stamp_ns;
  std::string optical_frame;
  std::string format;
  std::vector<std::uint8_t> data;
};

class CameraBackend {
 public:
  virtual ~CameraBackend() = default;
  virtual void open(const std::string & side) = 0;
  // Implement capture with the official SDK; encode directly with OpenCV 4.1.1.
  // No cv_bridge dependency in this process. Capture clocks must be synchronized.
  virtual EncodedFrame read_compressed() = 0;
  virtual void close() = 0;
};
}  // namespace go1_cameras
