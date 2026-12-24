#include "rov_sim/depth_converter.hpp"

#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace rov_sim
{

DepthConverter::DepthConverter(const rclcpp::NodeOptions & options)
: Node("depth_converter", options)
{
  input_topic_ = declare_parameter<std::string>("input.topic", "rov_perception/camera/depth/image_float");
  output_topic_ = declare_parameter<std::string>("output.topic", "rov_perception/camera/depth/image_rect_raw");
  scale_ = declare_parameter<double>("depth.scale", 1000.0);
  min_range_ = declare_parameter<double>("depth.min_range", 0.0);
  max_range_ = declare_parameter<double>("depth.max_range", 0.0);
  lazy_ = declare_parameter<bool>("lazy", true);

  noise_enable_ = declare_parameter<bool>("noise.enable", true);
  noise_subpixel_ = declare_parameter<double>("noise.subpixel", 0.08);
  noise_baseline_ = declare_parameter<double>("noise.baseline", 0.095);
  noise_focal_ = declare_parameter<double>("noise.focal_px", 446.8);
  const int seed = declare_parameter<int>("noise.seed", -1);
  rng_.seed(seed < 0 ? std::random_device{}() : static_cast<unsigned>(seed));

  holes_enable_ = declare_parameter<bool>("holes.enable", true);
  holes_topic_ = declare_parameter<std::string>("holes.texture_topic", "rov_perception/camera/infra1/image_rect_raw");
  holes_window_ = declare_parameter<int>("holes.window", 7);
  holes_min_stddev_ = declare_parameter<double>("holes.min_stddev", 3.0);
  holes_max_dt_ = declare_parameter<double>("holes.max_dt", 0.02);

  pub_ = create_publisher<sensor_msgs::msg::Image>(output_topic_, rclcpp::QoS(10));

  if (lazy_) {
    lazy_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {update_subscription();});
  } else {
    update_subscription();
  }
}

void DepthConverter::update_subscription()
{
  const bool wanted = !lazy_ || pub_->get_subscription_count() > 0;
  if (wanted && !sub_) {
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DepthConverter::depth_cb, this, std::placeholders::_1));
    if (holes_enable_) {
      texture_sub_ = create_subscription<sensor_msgs::msg::Image>(
        holes_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DepthConverter::texture_cb, this, std::placeholders::_1));
    }
  } else if (!wanted && sub_) {
    sub_.reset();
    texture_sub_.reset();
    textures_.clear();
    mask_valid_ = false;
  }
}

void DepthConverter::texture_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  textures_.push_back(msg);
  while (textures_.size() > 10) {
    textures_.pop_front();
  }
}

bool DepthConverter::compute_texture_mask(const sensor_msgs::msg::Image & depth)
{
  const rclcpp::Time depth_stamp(depth.header.stamp);
  sensor_msgs::msg::Image::ConstSharedPtr texture;
  double best_dt = holes_max_dt_;
  for (const auto & candidate : textures_) {
    const double dt = std::abs((rclcpp::Time(candidate->header.stamp) - depth_stamp).seconds());
    if (dt <= best_dt) {
      best_dt = dt;
      texture = candidate;
    }
  }
  if (!texture || texture->encoding != sensor_msgs::image_encodings::MONO8 ||
    texture->width != depth.width || texture->height != depth.height)
  {
    return mask_valid_ && valid_mask_.size() == static_cast<size_t>(depth.width) * depth.height;
  }

  const uint32_t w = depth.width;
  const uint32_t h = depth.height;
  const size_t iw = w + 1;
  sum_.assign(iw * (h + 1), 0.0);
  sum_sq_.assign(iw * (h + 1), 0.0);

  for (uint32_t y = 0; y < h; ++y) {
    const uint8_t * row = texture->data.data() + static_cast<size_t>(y) * texture->step;
    double run = 0.0;
    double run_sq = 0.0;
    for (uint32_t x = 0; x < w; ++x) {
      const double v = row[x];
      run += v;
      run_sq += v * v;
      sum_[(y + 1) * iw + x + 1] = sum_[y * iw + x + 1] + run;
      sum_sq_[(y + 1) * iw + x + 1] = sum_sq_[y * iw + x + 1] + run_sq;
    }
  }

  const int half = std::max(1, holes_window_ / 2);
  const double min_var = holes_min_stddev_ * holes_min_stddev_;
  valid_mask_.assign(static_cast<size_t>(w) * h, 0);
  for (uint32_t y = 0; y < h; ++y) {
    const size_t y0 = static_cast<size_t>(std::max<int>(0, static_cast<int>(y) - half));
    const size_t y1 = static_cast<size_t>(std::min<int>(h, static_cast<int>(y) + half + 1));
    for (uint32_t x = 0; x < w; ++x) {
      const size_t x0 = static_cast<size_t>(std::max<int>(0, static_cast<int>(x) - half));
      const size_t x1 = static_cast<size_t>(std::min<int>(w, static_cast<int>(x) + half + 1));
      const double n = static_cast<double>((y1 - y0) * (x1 - x0));
      const double s = sum_[y1 * iw + x1] - sum_[y0 * iw + x1] - sum_[y1 * iw + x0] + sum_[y0 * iw + x0];
      const double s2 = sum_sq_[y1 * iw + x1] - sum_sq_[y0 * iw + x1] - sum_sq_[y1 * iw + x0] +
        sum_sq_[y0 * iw + x0];
      const double var = s2 / n - (s / n) * (s / n);
      valid_mask_[static_cast<size_t>(y) * w + x] = var >= min_var ? 1 : 0;
    }
  }
  mask_valid_ = true;
  return true;
}

void DepthConverter::depth_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  if (msg->encoding != sensor_msgs::image_encodings::TYPE_32FC1) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "expected 32FC1 depth, got %s", msg->encoding.c_str());
    return;
  }

  const bool use_mask = holes_enable_ && compute_texture_mask(*msg);
  if (holes_enable_ && !use_mask) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "waiting for %s, skipping depth frame",
      holes_topic_.c_str());
    return;
  }
  const double noise_gain = noise_enable_ && noise_focal_ > 0.0 && noise_baseline_ > 0.0 ?
    noise_subpixel_ / (noise_focal_ * noise_baseline_) : 0.0;

  auto out = std::make_unique<sensor_msgs::msg::Image>();
  out->header = msg->header;
  out->height = msg->height;
  out->width = msg->width;
  out->encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  out->is_bigendian = false;
  out->step = msg->width * sizeof(uint16_t);
  out->data.resize(static_cast<size_t>(out->step) * out->height);

  const double max_value = std::numeric_limits<uint16_t>::max();
  for (uint32_t row = 0; row < msg->height; ++row) {
    const uint8_t * in_row = msg->data.data() + static_cast<size_t>(row) * msg->step;
    auto * out_row = reinterpret_cast<uint16_t *>(out->data.data() + static_cast<size_t>(row) * out->step);
    for (uint32_t col = 0; col < msg->width; ++col) {
      float d;
      std::memcpy(&d, in_row + col * sizeof(float), sizeof(float));
      uint16_t value = 0;
      const bool textured = !use_mask || valid_mask_[static_cast<size_t>(row) * msg->width + col];
      if (textured && std::isfinite(d) && d > 0.0f &&
        (min_range_ <= 0.0 || d >= min_range_) &&
        (max_range_ <= 0.0 || d <= max_range_))
      {
        double z = d;
        if (noise_gain > 0.0) {
          z += noise_gain * z * z * normal_(rng_);
        }
        const double scaled = std::round(z * scale_);
        value = scaled <= 0.0 || scaled > max_value ? 0 : static_cast<uint16_t>(scaled);
      }
      out_row[col] = value;
    }
  }

  pub_->publish(std::move(out));
}

}  // namespace rov_sim
