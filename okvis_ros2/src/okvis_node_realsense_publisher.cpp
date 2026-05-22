/**
 * OKVIS2-X - Open Keyframe-based Visual-Inertial SLAM Configurable with Dense
 * Depth or LiDAR, and GNSS
 *
 * Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 * Copyright (c) 2020, Smart Robotics Lab / Imperial College London
 * Copyright (c) 2025, Mobile Robotics Lab / Technical University of Munich
 * and ETH Zurich
 *
 * SPDX-License-Identifier: BSD-3-Clause, see LICENESE file for details
 */

/**
 * @file okvis_node_realsense_publisher.cpp
 * @brief ROS2 component node implementation for Realsense republishing.
 */

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <glog/logging.h>

#include <okvis/ViParametersReader.hpp>
#include <okvis/Realsense.hpp>
#include <okvis/RealsenseRgbd.hpp>
#include <okvis/ros2/ExecutorUtils.hpp>
#include <okvis/ros2/RePublisher.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/set_bool.hpp>

class OkvisRealsensePublisherNode : public rclcpp::Node {
 public:
  explicit OkvisRealsensePublisherNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
      const std::string& executable_path = std::string());
  ~OkvisRealsensePublisherNode() override;

  void read_parameters();
  void init_ros(const std::string& executable_path = std::string());

  void processingLoop();
  bool shutdownRequested() const;
  void requestShutdown();
  void shutdown();

 private:
  std::unique_ptr<okvis::Realsense> realsense_;
  std::unique_ptr<okvis::RePublisher> re_publisher_;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr shutdown_service_;
  rclcpp::TimerBase::SharedPtr deferred_init_timer_;
  rclcpp::CallbackGroup::SharedPtr deferred_init_callback_group_;
  rclcpp::CallbackGroup::SharedPtr shutdown_callback_group_;
  std::thread processing_thread_;

  std::string config_filename_;
  okvis::ViParameters parameters_;
  double imu_propagated_state_publishing_rate_ = 0.0;
  bool realsense_streaming_started_ = false;

  std::atomic_bool ros_initialized_{false};
  std::atomic_bool shutdown_requested_{false};
  std::atomic_bool shutdown_complete_{false};
};

OkvisRealsensePublisherNode::OkvisRealsensePublisherNode(
    const rclcpp::NodeOptions& options, const std::string& executable_path)
    : rclcpp::Node("okvis_node_realsense_publisher", options) {
  read_parameters();
  deferred_init_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  shutdown_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  deferred_init_timer_ = create_wall_timer(
      std::chrono::milliseconds(1),
      [this, executable_path]() {
        if (shutdownRequested()) {
          return;
        }
        if (weak_from_this().expired()) {
          return;
        }
        if (ros_initialized_.exchange(true)) {
          return;
        }

        try {
          init_ros(executable_path);
          if (deferred_init_timer_) {
            deferred_init_timer_->cancel();
            deferred_init_timer_.reset();
          }
        } catch (const std::exception& e) {
          LOG(ERROR) << "Failed to initialize ROS interfaces: " << e.what();
          if (realsense_ && realsense_streaming_started_) {
            realsense_->stopStreaming();
            realsense_streaming_started_ = false;
          }
          ros_initialized_.store(false);
          requestShutdown();
        }
      },
      deferred_init_callback_group_);
}

OkvisRealsensePublisherNode::~OkvisRealsensePublisherNode() {
  shutdown();
}

void OkvisRealsensePublisherNode::read_parameters() {
  config_filename_ = declare_parameter<std::string>("config_filename", "");
  if (config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'config_filename' not set");
  }
  okvis::ViParametersReader vi_parameters_reader(config_filename_);
  vi_parameters_reader.getParameters(parameters_);

  imu_propagated_state_publishing_rate_ =
      declare_parameter<double>("imu_propagated_state_publishing_rate", 0.0);
}

void OkvisRealsensePublisherNode::init_ros(const std::string& /*executable_path*/) {
  std::shared_ptr<rclcpp::Node> node = shared_from_this();

  bool rgb = false;
  bool depth = false;
  bool align_depth_to_rgb = false;

  if (parameters_.nCameraSystem.numCameras() == 3 &&
      parameters_.nCameraSystem.cameraType(2).isColour) {
    rgb = true;
  }

  if (parameters_.nCameraSystem.isDepthCamera(0)) {
    depth = true;
    align_depth_to_rgb = false;
  } else if (parameters_.nCameraSystem.numCameras() == 3 &&
             parameters_.nCameraSystem.isDepthCamera(2)) {
    depth = true;
    align_depth_to_rgb = true;
  }

  if (!depth) {
    LOG(INFO) << "No depth camera enabled";
    realsense_ =
        std::make_unique<okvis::Realsense>(okvis::Realsense::SensorType::D455, rgb);
  } else {
    LOG(INFO) << "Depth camera enabled";
    realsense_ = std::make_unique<okvis::RealsenseRgbd>(
        okvis::Realsense::SensorType::D455, rgb, align_depth_to_rgb);
    realsense_->setIrSize(parameters_.nCameraSystem.cameraGeometry(0)->imageWidth(),
                          parameters_.nCameraSystem.cameraGeometry(0)->imageHeight());
  }

  if (rgb) {
    realsense_->setRgbSize(parameters_.nCameraSystem.cameraGeometry(2)->imageWidth(),
                           parameters_.nCameraSystem.cameraGeometry(2)->imageHeight());
    LOG(INFO) << "RGB camera enabled";
  }

  realsense_->setHasDeviceTimestamps(false);

  re_publisher_ = std::make_unique<okvis::RePublisher>(node, parameters_);
  std::string rgb_topic;
  if (rgb) {
    rgb_topic = "rgb";
  }
  std::string depth_topic;
  if (depth) {
    depth_topic = "depth";
  }
  re_publisher_->setTopics("imu0", "cam", rgb_topic, depth_topic);

  realsense_->setImuCallback(
      std::bind(&okvis::RePublisher::publishImuMeasurement, re_publisher_.get(),
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));
  realsense_->setImagesCallback(std::bind(&okvis::RePublisher::publishImages,
                                          re_publisher_.get(),
                                          std::placeholders::_1,
                                          std::placeholders::_2,
                                          std::placeholders::_3));

  realsense_streaming_started_ = false;
  if (!realsense_->startStreaming()) {
    throw std::runtime_error("Realsense streaming failed.");
  }
  realsense_streaming_started_ = true;

  shutdown_service_ = create_service<std_srvs::srv::SetBool>(
      "shutdown",
      [&](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
          std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        (void)request;
        requestShutdown();
        response->success = true;
        response->message = "Requested shutdown.";
      },
      rmw_qos_profile_services_default, shutdown_callback_group_);

  processing_thread_ =
      std::thread(&OkvisRealsensePublisherNode::processingLoop, this);
}

void OkvisRealsensePublisherNode::processingLoop() {
  constexpr char kProcessingThreadName[] = "okvis_rs_proc";
  okvis::ros2::setCurrentThreadNameBestEffort(kProcessingThreadName);
  okvis::ros2::setCurrentThreadHighPriorityBestEffort(kProcessingThreadName);

  while (rclcpp::ok() && !shutdownRequested()) {
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
  }
}

bool OkvisRealsensePublisherNode::shutdownRequested() const {
  return shutdown_requested_.load();
}

void OkvisRealsensePublisherNode::requestShutdown() {
  shutdown_requested_.store(true);
  if (deferred_init_timer_) {
    deferred_init_timer_->cancel();
  }
}

void OkvisRealsensePublisherNode::shutdown() {
  if (shutdown_complete_.exchange(true)) {
    return;
  }

  requestShutdown();
  if (deferred_init_timer_) {
    deferred_init_timer_->cancel();
  }
  if (processing_thread_.joinable()) {
    processing_thread_.join();
  }

  if (realsense_ && realsense_streaming_started_) {
    realsense_->stopStreaming();
    realsense_streaming_started_ = false;
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(OkvisRealsensePublisherNode)
