#include <array>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

class CameraInfoOverrideNode : public rclcpp::Node
{
public:
  CameraInfoOverrideNode()
  : Node("camera_info_override_node")
  {
    input_topic_ = this->declare_parameter<std::string>(
      "input_camera_info_topic", "/camera/camera_info");
    output_topic_ = this->declare_parameter<std::string>(
      "output_camera_info_topic", "/camera/camera_info_corrected");
    camera_info_yaml_ = this->declare_parameter<std::string>(
      "camera_info_yaml", default_camera_info_yaml_path());
    copy_binning_and_roi_ = this->declare_parameter<bool>(
      "copy_binning_and_roi", true);

    calibrated_info_ = load_camera_info_from_yaml(camera_info_yaml_);

    sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      input_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&CameraInfoOverrideNode::callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
      output_topic_,
      rclcpp::SensorDataQoS());

    RCLCPP_INFO(this->get_logger(), "input_camera_info_topic: %s", input_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "output_camera_info_topic: %s", output_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "camera_info_yaml: %s", camera_info_yaml_.c_str());
    RCLCPP_INFO(this->get_logger(), "copy_binning_and_roi: %s", copy_binning_and_roi_ ? "true" : "false");
  }

private:
  static std::string default_camera_info_yaml_path()
  {
    return ament_index_cpp::get_package_share_directory("color_point_cloud") + "/config/ost.yaml";
  }

  template<std::size_t N>
  static std::array<double, N> yaml_to_array(const YAML::Node & root, const std::string & key)
  {
    if (!root[key] || !root[key]["data"]) {
      throw std::runtime_error("Missing key: " + key + ".data");
    }

    const auto data = root[key]["data"];
    if (!data.IsSequence() || data.size() != N) {
      throw std::runtime_error("Invalid size for " + key + ".data");
    }

    std::array<double, N> out{};
    for (std::size_t i = 0; i < N; ++i) {
      out[i] = data[i].as<double>();
    }
    return out;
  }

  static std::vector<double> yaml_to_vector(const YAML::Node & root, const std::string & key)
  {
    if (!root[key] || !root[key]["data"]) {
      throw std::runtime_error("Missing key: " + key + ".data");
    }

    const auto data = root[key]["data"];
    if (!data.IsSequence()) {
      throw std::runtime_error("Invalid sequence for " + key + ".data");
    }

    std::vector<double> out;
    out.reserve(data.size());
    for (std::size_t i = 0; i < data.size(); ++i) {
      out.push_back(data[i].as<double>());
    }
    return out;
  }

  sensor_msgs::msg::CameraInfo load_camera_info_from_yaml(const std::string & yaml_path)
  {
    YAML::Node root = YAML::LoadFile(yaml_path);

    sensor_msgs::msg::CameraInfo msg;
    msg.width = root["image_width"].as<uint32_t>();
    msg.height = root["image_height"].as<uint32_t>();
    msg.distortion_model = root["distortion_model"].as<std::string>();

    msg.d = yaml_to_vector(root, "distortion_coefficients");
    msg.k = yaml_to_array<9>(root, "camera_matrix");
    msg.r = yaml_to_array<9>(root, "rectification_matrix");
    msg.p = yaml_to_array<12>(root, "projection_matrix");

    return msg;
  }

  void callback(const sensor_msgs::msg::CameraInfo::SharedPtr src_msg)
  {
    sensor_msgs::msg::CameraInfo out;

    // 元bagのcamera_infoからheaderだけ流用
    out.header = src_msg->header;

    // 中身は新しいキャリブレーション値に置き換え
    out.width = calibrated_info_.width;
    out.height = calibrated_info_.height;
    out.distortion_model = calibrated_info_.distortion_model;
    out.d = calibrated_info_.d;
    out.k = calibrated_info_.k;
    out.r = calibrated_info_.r;
    out.p = calibrated_info_.p;

    // 必要なら元メッセージの付帯情報を流用
    if (copy_binning_and_roi_) {
      out.binning_x = src_msg->binning_x;
      out.binning_y = src_msg->binning_y;
      out.roi = src_msg->roi;
    }

    pub_->publish(out);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string camera_info_yaml_;
  bool copy_binning_and_roi_;

  sensor_msgs::msg::CameraInfo calibrated_info_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraInfoOverrideNode>());
  rclcpp::shutdown();
  return 0;
}
