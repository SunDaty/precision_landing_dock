// [BƯỚC 5 — C++] Driver đọc Camera OpenCV C++ chống trễ khung hình (latest-frame pattern).
// Dùng CAP_PROP_BUFFERSIZE = 1 + luồng nền grabLoop (std::thread + mutex) để luôn trả về ảnh MỚI NHẤT,
// tránh drone đuổi theo ảnh cũ trong bộ đệm USB/RTSP gây lắc dao động khi hạ cánh.
// Xem giải thích tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 5).

#include "xb_precland/opencv_camera_source.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

namespace xb_precland {

namespace {

double nowSec() {
  using Clock = std::chrono::system_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

bool isAllDigits(const std::string &s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
    return std::isdigit(c) != 0;
  });
}

}  // namespace

OpenCvCameraSource::OpenCvCameraSource(std::string source, int width, int height, double fps, bool threaded)
    : source_(std::move(source)), width_(width), height_(height), fps_(fps), threaded_(threaded) {}

OpenCvCameraSource::~OpenCvCameraSource() {
  close();
}

bool OpenCvCameraSource::open() {
  close();
  auto *cap = new cv::VideoCapture();
  bool ok = false;
  if (isAllDigits(source_)) {
    ok = cap->open(std::stoi(source_));
  } else {
    ok = cap->open(source_);
  }
  if (!ok || !cap->isOpened()) {
    delete cap;
    return false;
  }
  if (width_ > 0) {
    cap->set(cv::CAP_PROP_FRAME_WIDTH, width_);
  }
  if (height_ > 0) {
    cap->set(cv::CAP_PROP_FRAME_HEIGHT, height_);
  }
  if (fps_ > 0.0) {
    cap->set(cv::CAP_PROP_FPS, fps_);
  }
  // Rất quan trọng: ép bộ đệm chỉ giữ 1 khung hình để giảm độ trễ từ lúc chụp đến lúc xử lý.
  cap->set(cv::CAP_PROP_BUFFERSIZE, 1);

  cap_ptr_ = cap;
  stop_.store(false);
  has_new_ = false;
  // Khởi chạy luồng nền chuyên đọc camera và ghi đè ảnh mới nhất (nếu threaded = true).
  if (threaded_) {
    worker_ = std::thread(&OpenCvCameraSource::grabLoop, this);
  }
  return true;
}

// Vòng lặp chạy ngầm: liên tục hút ảnh từ driver camera và khóa mutex ngắn gọn để cập nhật biến latest_.
void OpenCvCameraSource::grabLoop() {
  auto *cap = static_cast<cv::VideoCapture *>(cap_ptr_);
  cv::Mat frame;
  while (!stop_.load()) {
    if (!cap->read(frame) || frame.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    const double ts = nowSec();
    {
      std::lock_guard<std::mutex> lk(mtx_);
      ++seq_;
      latest_.timestamp_s = ts;
      latest_.image = frame.clone();
      latest_.is_rgb = false;
      latest_.frame_id = seq_;
      has_new_ = true;
    }
    cv_.notify_all();
  }
}

// Đợi khung hình mới nhất (có timeout_ms để không treo chương trình nếu camera rớt kết nối).
bool OpenCvCameraSource::readLatest(CameraFrame &out, int timeout_ms) {
  if (!cap_ptr_) {
    return false;
  }
  if (threaded_) {
    std::unique_lock<std::mutex> lk(mtx_);
    if (!cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] { return has_new_ || stop_.load(); })) {
      return false;
    }
    if (!has_new_) {
      return false;
    }
    out = latest_;
    out.image = latest_.image.clone();
    has_new_ = false;
    return true;
  }

  auto *cap = static_cast<cv::VideoCapture *>(cap_ptr_);
  cv::Mat frame;
  if (!cap->read(frame) || frame.empty()) {
    return false;
  }
  ++seq_;
  out.timestamp_s = nowSec();
  out.image = frame;
  out.is_rgb = false;
  out.frame_id = seq_;
  return true;
}

void OpenCvCameraSource::close() {
  stop_.store(true);
  cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
  if (cap_ptr_) {
    auto *cap = static_cast<cv::VideoCapture *>(cap_ptr_);
    cap->release();
    delete cap;
    cap_ptr_ = nullptr;
  }
  has_new_ = false;
}

// Nguồn ảnh tĩnh (đọc 1 file PNG/JPG) dùng để bench-test thuật toán trên bàn không cần gắn camera thật.
StaticImageCameraSource::StaticImageCameraSource(std::string image_path, double fps)
    : image_path_(std::move(image_path)), fps_(fps) {}

StaticImageCameraSource::StaticImageCameraSource(const cv::Mat &image_bgr, double fps)
    : image_(image_bgr.clone()), fps_(fps) {}

bool StaticImageCameraSource::open() {
  if (!image_path_.empty()) {
    image_ = cv::imread(image_path_, cv::IMREAD_COLOR);
  }
  seq_ = 0;
  return !image_.empty();
}

bool StaticImageCameraSource::readLatest(CameraFrame &out, int /*timeout_ms*/) {
  if (image_.empty()) {
    return false;
  }
  (void)fps_;
  ++seq_;
  out.timestamp_s = nowSec();
  out.image = image_.clone();
  out.is_rgb = false;
  out.frame_id = seq_;
  return true;
}

void StaticImageCameraSource::close() {
  if (!image_path_.empty()) {
    image_.release();
  }
}

}  // namespace xb_precland
