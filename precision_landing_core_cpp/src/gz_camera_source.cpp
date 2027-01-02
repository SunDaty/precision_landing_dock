#include "xb_precland/gz_camera_source.hpp"

#include <chrono>
#include <cstring>
#include <memory>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/NodeOptions.hh>

namespace xb_precland {

struct GzTransportCameraSource::Impl {
  std::unique_ptr<gz::transport::Node> node;
  std::mutex mtx;
  std::condition_variable cv;
  CameraFrame latest;
  bool has_new = false;
  bool closed = false;
  std::uint64_t seq = 0;
};

GzTransportCameraSource::GzTransportCameraSource(std::string topic, std::string partition)
    : topic_(std::move(topic)), partition_(std::move(partition)), impl_(std::make_unique<Impl>()) {}

GzTransportCameraSource::~GzTransportCameraSource() {
  close();
}

bool GzTransportCameraSource::open() {
  close();
  impl_ = std::make_unique<Impl>();

  gz::transport::NodeOptions opts;
  if (!partition_.empty()) {
    opts.SetPartition(partition_);
  }
  impl_->node = std::make_unique<gz::transport::Node>(opts);

  auto cb = [this](const gz::msgs::Image &msg) {
    if (msg.width() == 0 || msg.height() == 0 || msg.data().empty()) {
      return;
    }
    const int w = static_cast<int>(msg.width());
    const int h = static_cast<int>(msg.height());
    const std::size_t ch = msg.data().size() / (static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    if (ch != 3 && ch != 4) {
      return;
    }
    cv::Mat view(h, w, ch == 3 ? CV_8UC3 : CV_8UC4, const_cast<char *>(msg.data().data()));
    cv::Mat rgb;
    if (ch == 4) {
      std::vector<cv::Mat> planes;
      cv::split(view, planes);
      planes.resize(3);
      cv::merge(planes, rgb);
    } else {
      rgb = view.clone();
    }

    double ts = static_cast<double>(msg.header().stamp().sec()) +
                static_cast<double>(msg.header().stamp().nsec()) * 1e-9;
    if (ts <= 0.0) {
      ts = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    }

    {
      std::lock_guard<std::mutex> lk(impl_->mtx);
      ++impl_->seq;
      impl_->latest.timestamp_s = ts;
      impl_->latest.image = std::move(rgb);
      impl_->latest.is_rgb = true;
      impl_->latest.frame_id = impl_->seq;
      impl_->has_new = true;
    }
    impl_->cv.notify_all();
  };

  return impl_->node->Subscribe<gz::msgs::Image>(topic_, cb);
}

bool GzTransportCameraSource::readLatest(CameraFrame &out, int timeout_ms) {
  if (!impl_ || !impl_->node) {
    return false;
  }
  std::unique_lock<std::mutex> lk(impl_->mtx);
  if (!impl_->cv.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                          [&] { return impl_->has_new || impl_->closed; })) {
    return false;
  }
  if (!impl_->has_new || impl_->closed) {
    return false;
  }
  out.timestamp_s = impl_->latest.timestamp_s;
  out.image = std::move(impl_->latest.image);
  out.is_rgb = impl_->latest.is_rgb;
  out.frame_id = impl_->latest.frame_id;
  impl_->has_new = false;
  return true;
}

void GzTransportCameraSource::close() {
  if (impl_) {
    {
      std::lock_guard<std::mutex> lk(impl_->mtx);
      impl_->closed = true;
      impl_->has_new = false;
    }
    impl_->cv.notify_all();
    impl_->node.reset();
  }
}

}  // namespace xb_precland
