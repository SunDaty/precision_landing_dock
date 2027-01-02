#include "xb_precland/gz_image_publisher.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/NodeOptions.hh>
#include <opencv2/imgproc.hpp>

namespace xb_precland {

struct GzTransportImagePublisher::Impl {
  std::mutex mtx;
  std::unique_ptr<gz::transport::Node> node;
  gz::transport::Node::Publisher pub;
};

GzTransportImagePublisher::GzTransportImagePublisher(std::string topic, std::string partition)
    : topic_(std::move(topic)), partition_(std::move(partition)), impl_(std::make_unique<Impl>()) {}

GzTransportImagePublisher::~GzTransportImagePublisher() {
  close();
}

bool GzTransportImagePublisher::open() {
  close();
  std::lock_guard<std::mutex> lk(impl_->mtx);
  gz::transport::NodeOptions opts;
  if (!partition_.empty()) {
    opts.SetPartition(partition_);
  }
  impl_->node = std::make_unique<gz::transport::Node>(opts);
  impl_->pub = impl_->node->Advertise<gz::msgs::Image>(topic_);
  return impl_->pub.Valid();
}

bool GzTransportImagePublisher::publishBgr(const cv::Mat &bgr, double timestamp_s) {
  if (!impl_ || bgr.empty()) {
    return false;
  }
  std::lock_guard<std::mutex> lk(impl_->mtx);
  if (!impl_->pub.Valid()) {
    return false;
  }

  cv::Mat rgb;
  if (bgr.channels() == 1) {
    cv::cvtColor(bgr, rgb, cv::COLOR_GRAY2RGB);
  } else if (bgr.channels() == 4) {
    cv::cvtColor(bgr, rgb, cv::COLOR_BGRA2RGB);
  } else if (bgr.channels() == 3) {
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  } else {
    return false;
  }
  if (!rgb.isContinuous()) {
    rgb = rgb.clone();
  }

  gz::msgs::Image msg;
  msg.set_width(static_cast<std::uint32_t>(rgb.cols));
  msg.set_height(static_cast<std::uint32_t>(rgb.rows));
  msg.set_step(static_cast<std::uint32_t>(rgb.cols * 3));
  msg.set_pixel_format_type(gz::msgs::PixelFormatType::RGB_INT8);
  msg.set_data(rgb.data, rgb.total() * rgb.elemSize());

  double ts = timestamp_s;
  if (ts <= 0.0) {
    ts = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  }
  const double sec_d = std::floor(ts);
  auto *stamp = msg.mutable_header()->mutable_stamp();
  stamp->set_sec(static_cast<std::int64_t>(sec_d));
  stamp->set_nsec(static_cast<std::int32_t>((ts - sec_d) * 1e9));

  return impl_->pub.Publish(msg);
}

void GzTransportImagePublisher::close() {
  if (!impl_) {
    return;
  }
  std::lock_guard<std::mutex> lk(impl_->mtx);
  impl_->pub = gz::transport::Node::Publisher();
  impl_->node.reset();
}

}  // namespace xb_precland
