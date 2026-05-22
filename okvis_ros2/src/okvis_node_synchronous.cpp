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
 * @file okvis_node_synchronous.cpp
 * @brief ROS2 component node implementation for synchronous dataset processing.
 */

#include <atomic>
#include <chrono>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <glog/logging.h>

#include <okvis/DatasetReader.hpp>
#include <okvis/RpgDatasetReader.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/TrajectoryOutput.hpp>
#include <okvis/ViParametersReader.hpp>
#include <okvis/ros2/ExecutorUtils.hpp>
#include <okvis/ros2/Publisher.hpp>
#include <okvis/ros2/RosbagReader.hpp>
#include <okvis/timing/Timer.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/set_bool.hpp>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnon-virtual-dtor"
#pragma GCC diagnostic ignored "-Woverloaded-virtual"
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#pragma GCC diagnostic pop

class OkvisSynchronousNode : public rclcpp::Node {
 public:
  explicit OkvisSynchronousNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
      const std::string& executable_path = std::string());
  ~OkvisSynchronousNode() override;

  void read_parameters();
  void init_ros();

  void processFrame();
  void processingLoop();
  bool shutdownRequested() const;
  void requestShutdown();
  void shutdown();

 private:
  std::unique_ptr<okvis::Publisher> publisher_;
  std::unique_ptr<okvis::ThreadedSlam> estimator_;
  std::shared_ptr<okvis::DatasetReaderBase> dataset_reader_;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr shutdown_service_;
  rclcpp::TimerBase::SharedPtr deferred_init_timer_;
  rclcpp::CallbackGroup::SharedPtr deferred_init_callback_group_;
  rclcpp::CallbackGroup::SharedPtr shutdown_callback_group_;
  std::thread processing_thread_;

  okvis::ViParameters parameters_;
  okvis::Time start_time_;

  std::string config_filename_;
  std::string path_;
  double imu_propagated_state_publishing_rate_ = 0.0;
  bool rpg_ = false;
  bool rgb_ = false;
  bool rosbag_ = false;
  bool dataset_streaming_started_ = false;
  int progress_ = 0;

  std::atomic_bool ros_initialized_{false};
  std::atomic_bool shutdown_requested_{false};
  std::atomic_bool shutdown_complete_{false};
};

OkvisSynchronousNode::OkvisSynchronousNode(
    const rclcpp::NodeOptions& options, const std::string& /*executable_path*/)
    : rclcpp::Node("okvis_node_synchronous", options) {
  read_parameters();
  deferred_init_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  shutdown_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  deferred_init_timer_ = create_wall_timer(
      std::chrono::milliseconds(1),
      [this]() {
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
          init_ros();
          if (deferred_init_timer_) {
            deferred_init_timer_->cancel();
            deferred_init_timer_.reset();
          }
        } catch (const std::exception& e) {
          LOG(ERROR) << "Failed to initialize ROS interfaces: " << e.what();
          if (dataset_reader_ && dataset_streaming_started_) {
            dataset_reader_->stopStreaming();
            dataset_streaming_started_ = false;
          }
          ros_initialized_.store(false);
          requestShutdown();
        }
      },
      deferred_init_callback_group_);
}

OkvisSynchronousNode::~OkvisSynchronousNode() {
  shutdown();
}

void OkvisSynchronousNode::read_parameters() {
  rpg_ = declare_parameter<bool>("rpg", false);
  rgb_ = declare_parameter<bool>("rgb", false);
  config_filename_ = declare_parameter<std::string>("config_filename", "");
  path_ = declare_parameter<std::string>("path", "");
  imu_propagated_state_publishing_rate_ =
      declare_parameter<double>("imu_propagated_state_publishing_rate", 0.0);

  if (config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'config_filename' not set");
  }
  if (path_.empty()) {
    throw std::runtime_error("ros parameter 'path' not set");
  }
}

void OkvisSynchronousNode::init_ros() {
  std::shared_ptr<rclcpp::Node> node = shared_from_this();

  okvis::Duration deltaT(0.0);

  okvis::ViParametersReader vi_parameters_reader(config_filename_);
  vi_parameters_reader.getParameters(parameters_);

  std::ifstream metadata(path_ + "/metadata.yaml");
  rosbag_ = metadata.good();

  if (rosbag_) {
    dataset_reader_ = std::make_shared<okvis::RosbagReader>(
        path_, static_cast<int>(parameters_.nCameraSystem.numCameras()),
        parameters_.camera.sync_cameras, deltaT);
  } else if (rpg_) {
    dataset_reader_ = std::make_shared<okvis::RpgDatasetReader>(
        path_, deltaT, static_cast<int>(parameters_.nCameraSystem.numCameras()));
  } else {
    dataset_reader_ = std::make_shared<okvis::DatasetReader>(
        path_, static_cast<int>(parameters_.nCameraSystem.numCameras()),
        parameters_.camera.sync_cameras, deltaT);
  }

  const std::string dBow_voc_dir =
      ament_index_cpp::get_package_share_directory("okvis") + "/resources/";
  std::ifstream infile(dBow_voc_dir + "/small_voc.yml.gz");
  if (!infile.good()) {
    throw std::runtime_error("DBoW2 vocabulary not found in directory: " +
                 dBow_voc_dir);
  }

  publisher_ = std::make_unique<okvis::Publisher>(node);
  estimator_ = std::make_unique<okvis::ThreadedSlam>(parameters_, dBow_voc_dir);
  estimator_->setBlocking(true);

  std::string mode = "slam";
  if (!parameters_.estimator.do_loop_closures) {
    mode = "vio";
  }
  if (parameters_.camera.online_calibration.do_extrinsics) {
    mode += "-calib";
  }

  publisher_->setCsvFile(path_ + "/okvis2-" + mode + "-live_trajectory.csv", rpg_);
  estimator_->setFinalTrajectoryCsvFile(path_ + "/okvis2-" + mode +
                                            "-final_trajectory.csv",
                                        rpg_);
  estimator_->setMapCsvFile(path_ + "/okvis2-" + mode + "-final_map.csv");
  estimator_->setOptimisedGraphCallback(
      std::bind(&okvis::Publisher::publishEstimatorUpdate, publisher_.get(),
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3, std::placeholders::_4));

  publisher_->setBodyTransform(parameters_.imu.T_BS);
  publisher_->setOdometryPublishingRate(imu_propagated_state_publishing_rate_);
  publisher_->setupImageTopics(parameters_.nCameraSystem);

  dataset_reader_->setImuCallback(std::bind(
      &okvis::ThreadedSlam::addImuMeasurement, estimator_.get(),
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  dataset_reader_->setImagesCallback(
      std::bind(&okvis::ThreadedSlam::addImages, estimator_.get(),
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));

  dataset_streaming_started_ = false;
  if (!dataset_reader_->startStreaming()) {
    throw std::runtime_error("Failed to start dataset streaming.");
  }
  dataset_streaming_started_ = true;
  start_time_ = okvis::Time::now();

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

  processing_thread_ = std::thread(&OkvisSynchronousNode::processingLoop, this);
}

void OkvisSynchronousNode::processFrame() {
  estimator_->processFrame();

  std::map<std::string, cv::Mat> images;
  estimator_->display(images);
  publisher_->publishImages(images);

  const int new_progress = static_cast<int>(dataset_reader_->completion() * 100.0);
#ifndef DEACTIVATE_TIMERS
  if (new_progress > progress_) {
    LOG(INFO) << okvis::timing::Timing::print();
  }
#endif
  if (new_progress > progress_) {
    progress_ = new_progress;
    LOG(INFO) << "Progress: " << progress_ << "% " << std::flush;
  }
}

void OkvisSynchronousNode::processingLoop() {
  constexpr char kProcessingThreadName[] = "okvis_sync_proc";
  okvis::ros2::setCurrentThreadNameBestEffort(kProcessingThreadName);
  okvis::ros2::setCurrentThreadHighPriorityBestEffort(kProcessingThreadName);

  while (rclcpp::ok() && !shutdownRequested()) {
    processFrame();

    if (!dataset_reader_->isStreaming()) {
      requestShutdown();
      return;
    }
  }
}

bool OkvisSynchronousNode::shutdownRequested() const {
  return shutdown_requested_.load();
}

void OkvisSynchronousNode::requestShutdown() {
  shutdown_requested_.store(true);
  if (deferred_init_timer_) {
    deferred_init_timer_->cancel();
  }
}

void OkvisSynchronousNode::shutdown() {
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

  if (dataset_reader_ && dataset_streaming_started_) {
    dataset_reader_->stopStreaming();
    dataset_streaming_started_ = false;
  }

  if (estimator_) {
    estimator_->stopThreading();
    if (parameters_.estimator.do_final_ba) {
      LOG(INFO) << "Final full BA...";
      estimator_->doFinalBa();
    }
    estimator_->writeFinalTrajectoryCsv();
    if (parameters_.estimator.do_final_ba) {
      estimator_->saveMap();
    }
  }

  if (ros_initialized_.load()) {
    LOG(INFO) << "Total processing time " << (okvis::Time::now() - start_time_)
              << " s";
  }
  cv::destroyAllWindows();
}

RCLCPP_COMPONENTS_REGISTER_NODE(OkvisSynchronousNode)
