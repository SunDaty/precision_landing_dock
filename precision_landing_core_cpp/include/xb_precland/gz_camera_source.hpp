#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include "xb_precland/icamera_source.hpp"

namespace xb_precland {

class GzTransportCameraSource : public ICameraSource {
 public:
  GzTransportCameraSource(std::string topic, std::string partition = "");
  ~GzTransportCameraSource() override;

  bool open() override;
  bool readLatest(CameraFrame &out, int timeout_ms = 500) override;
  void close() override;

 private:
  struct Impl;
  std::string topic_;
  std::string partition_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace xb_precland
