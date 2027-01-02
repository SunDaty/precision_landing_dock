#pragma once

#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace xb_precland {

class GzTransportImagePublisher {
 public:
  GzTransportImagePublisher(std::string topic, std::string partition = "");
  ~GzTransportImagePublisher();

  bool open();
  bool publishBgr(const cv::Mat &bgr, double timestamp_s = 0.0);
  void close();

 private:
  struct Impl;
  std::string topic_;
  std::string partition_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace xb_precland
