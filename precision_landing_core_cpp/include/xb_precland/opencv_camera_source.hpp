#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "xb_precland/icamera_source.hpp"

namespace xb_precland {

class OpenCvCameraSource : public ICameraSource {
 public:
  OpenCvCameraSource(std::string source, int width = 0, int height = 0, double fps = 0.0, bool threaded = true);
  ~OpenCvCameraSource() override;

  bool open() override;
  bool readLatest(CameraFrame &out, int timeout_ms = 500) override;
  void close() override;

 private:
  void grabLoop();

  std::string source_;
  int width_;
  int height_;
  double fps_;
  bool threaded_;

  void *cap_ptr_ = nullptr;  // opaque cv::VideoCapture* to keep header light
  std::mutex mtx_;
  std::condition_variable cv_;
  std::atomic<bool> stop_{false};
  std::thread worker_;
  CameraFrame latest_;
  bool has_new_ = false;
  std::uint64_t seq_ = 0;
};

class StaticImageCameraSource : public ICameraSource {
 public:
  explicit StaticImageCameraSource(std::string image_path, double fps = 15.0);
  explicit StaticImageCameraSource(const cv::Mat &image_bgr, double fps = 15.0);

  bool open() override;
  bool readLatest(CameraFrame &out, int timeout_ms = 500) override;
  void close() override;

 private:
  std::string image_path_;
  cv::Mat image_;
  double fps_;
  std::uint64_t seq_ = 0;
};

}  // namespace xb_precland
