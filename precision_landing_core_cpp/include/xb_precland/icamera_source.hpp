#pragma once

#include <cstdint>
#include <opencv2/core.hpp>

namespace xb_precland {

struct CameraFrame {
  double timestamp_s = 0.0;
  cv::Mat image;
  bool is_rgb = false;
  std::uint64_t frame_id = 0;
};

class ICameraSource {
 public:
  virtual ~ICameraSource() = default;
  virtual bool open() = 0;
  virtual bool readLatest(CameraFrame &out, int timeout_ms = 500) = 0;
  virtual void close() = 0;
};

}  // namespace xb_precland
