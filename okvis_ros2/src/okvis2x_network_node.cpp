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
 * @file okvis2x_network_node.cpp
 * @brief ROS2 component node implementation for OKVIS2-X network processors.
 * @author Stefan Leutenegger
 * @author Andreas Forster
 * @author Jaehyung Jung
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <Eigen/Core>

#include <glog/logging.h>

#ifdef SRL_NAV_USE_REALSENSE
#include <okvis/Realsense.hpp>
#include <okvis/RealsenseRgbd.hpp>
#include <okvis/ros2/RePublisher.hpp>
#else
#include <okvis/ros2/Subscriber.hpp>
#endif
#include <okvis/ros2/ExecutorUtils.hpp>
#include <okvis/ros2/Publisher.hpp>

#include <okvis/DatasetWriter.hpp>
#include <okvis/ViParametersReader.hpp>
#include <okvis/SubmappingInterface.hpp>
#include <okvis/Processor.hpp>
#if defined(OKVIS_STEREO_NETWORK_PROCESSOR) || defined(OKVIS_DFUSION_NETWORK_PROCESSOR)
#if defined(OKVIS_STEREO_NETWORK_PROCESSOR)
#include <okvis/Stereo2DepthProcessor.hpp>
#endif
#if defined(OKVIS_DFUSION_NETWORK_PROCESSOR)
#include <okvis/DepthFusionProcessor.hpp>
#endif
#elif defined(OKVIS_LANGUAGE_NETWORK_PROCESSOR)
#include <okvis/VisionLanguageProcessor.hpp>
#include <language_feature_msgs/msg/tensor.hpp>
#else
#error "One of (OKVIS_STEREO_NETWORK_PROCESSOR || OKVIS_DFUSION_NETWORK_PROCESSOR) / OKVIS_LANGUAGE_NETWORK_PROCESSOR must be defined"
#endif

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/set_bool.hpp>

class Okvis2xNetworkNode : public rclcpp::Node {
 public:
  explicit Okvis2xNetworkNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
      const std::string& executable_path = std::string());
  ~Okvis2xNetworkNode() override;

  void read_parameters();
  void init_ros();

  void processFrame();
  void processingLoop();
  bool shutdownRequested() const;
  void requestShutdown();
  void shutdown();

 private:
  std::unique_ptr<okvis::Publisher> publisher_;
  std::unique_ptr<okvis::DeepLearningProcessor> dl_processor_;
  std::unique_ptr<okvis::Processor> processor_;

#ifdef SRL_NAV_USE_REALSENSE
  std::unique_ptr<okvis::Realsense> realsense_;
  std::unique_ptr<okvis::RePublisher> re_publisher_;
#else
  std::shared_ptr<okvis::Subscriber> subscriber_;
#endif

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr shutdown_service_;
#ifdef OKVIS_LANGUAGE_NETWORK_PROCESSOR
  rclcpp::Subscription<language_feature_msgs::msg::Tensor>::SharedPtr
      language_embedding_subscription_;
#endif

  rclcpp::TimerBase::SharedPtr deferred_init_timer_;
  rclcpp::CallbackGroup::SharedPtr deferred_init_callback_group_;
  rclcpp::CallbackGroup::SharedPtr shutdown_callback_group_;
  rclcpp::CallbackGroup::SharedPtr language_callback_group_;
  std::thread processing_thread_;

  std::string config_filename_;
  std::string se_config_filename_;
  okvis::ViParameters parameters_;
  se::SubMapConfig submap_config_;
  okvis::SupereightMapType::Config map_config_;
  okvis::SupereightMapType::DataConfigType data_config_;
  double imu_propagated_state_publishing_rate_ = 0.0;
  double mesh_cutoff_z_ = std::numeric_limits<float>::max();
  double depth_sync_threshold_ = 0.06;
  double infrared_sync_threshold_ = 0.04;
  bool save_meshes_ = false;
  std::string csv_path_ = "/tmp/";
#ifdef SRL_NAV_USE_REALSENSE
  float rs_rgb_exposure_ = 100.0f;
  float rs_emitter_power_ = 360.0f;
  bool republish_images_ = true;
  bool realsense_streaming_started_ = false;
#endif
  std::atomic_bool ros_initialized_{false};
  std::atomic_bool shutdown_requested_{false};
  std::atomic_bool shutdown_complete_{false};
};

Okvis2xNetworkNode::Okvis2xNetworkNode(const rclcpp::NodeOptions& options,
                                       const std::string& /*executable_path*/)
    : rclcpp::Node("okvis_node_subscriber", options) {
  read_parameters();
  deferred_init_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  shutdown_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
#ifdef OKVIS_LANGUAGE_NETWORK_PROCESSOR
  language_callback_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
#endif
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
#ifdef SRL_NAV_USE_REALSENSE
          if (realsense_ && realsense_streaming_started_) {
            realsense_->stopStreaming();
            realsense_streaming_started_ = false;
          }
#endif
          ros_initialized_.store(false);
          requestShutdown();
        }
      },
      deferred_init_callback_group_);
}

Okvis2xNetworkNode::~Okvis2xNetworkNode() {
  shutdown();
}

void Okvis2xNetworkNode::read_parameters() {
  config_filename_ = declare_parameter<std::string>("config_filename", "");
  if (config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'config_filename' not set");
  }
  okvis::ViParametersReader vi_parameters_reader(config_filename_);
  vi_parameters_reader.getParameters(parameters_);
  bool has_mapping_camera = false;
  for (size_t i = 0; i < parameters_.nCameraSystem.numCameras(); ++i) {
    if (parameters_.nCameraSystem.cameraType(i).isUsedMapping) {
      has_mapping_camera = true;
      break;
    }
  }
  if (!has_mapping_camera) {
    LOG(WARNING)
        << "No camera is marked with mapping: true in the OKVIS config. "
           "Submapping depth integration will be disabled.";
  }

  se_config_filename_ = declare_parameter<std::string>("se_config_filename", "");
  if (se_config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'se_config_filename' not set");
  }
  submap_config_ = se::SubMapConfig(se_config_filename_);
  map_config_.readYaml(se_config_filename_);
  data_config_.readYaml(se_config_filename_);

  imu_propagated_state_publishing_rate_ = declare_parameter<double>(
      "imu_propagated_state_publishing_rate", 0.0);

  mesh_cutoff_z_ =
      declare_parameter<double>("mesh_cutoff_z", std::numeric_limits<float>::max());

  save_meshes_ = declare_parameter<bool>("save_submap_meshes", false);

  csv_path_ = declare_parameter<std::string>("csv_path", "/tmp/");
  depth_sync_threshold_ = declare_parameter<double>("depth_sync_threshold", 0.06);
  infrared_sync_threshold_ =
      declare_parameter<double>("infrared_sync_threshold", 0.04);

#ifdef SRL_NAV_USE_REALSENSE
  rs_rgb_exposure_ =
      declare_parameter<float>("realsense_rgb_exposure", 100.0f);
  rs_emitter_power_ =
      declare_parameter<float>("realsense_emitter_power", 360.0f);
  republish_images_ = declare_parameter<bool>("republish_images", true);
#endif
}

void Okvis2xNetworkNode::init_ros() {
  std::shared_ptr<rclcpp::Node> node = shared_from_this();

  const std::string dBow_voc_dir =
      ament_index_cpp::get_package_share_directory("okvis") + "/resources/";
  std::ifstream infile(dBow_voc_dir + "/small_voc.yml.gz");
  if (!infile.good()) {
    throw std::runtime_error("DBoW2 vocabulary not found in directory: " + dBow_voc_dir);
  }

  publisher_ = std::make_unique<okvis::Publisher>(node);
  publisher_->setMeshCutoffZ(mesh_cutoff_z_);


#if defined(OKVIS_STEREO_NETWORK_PROCESSOR)
  dl_processor_ =
      std::make_unique<okvis::Stereo2DepthProcessor>(parameters_, dBow_voc_dir);
#elif defined(OKVIS_DFUSION_NETWORK_PROCESSOR)
  dl_processor_ =
      std::make_unique<okvis::DepthFusionProcessor>(parameters_, dBow_voc_dir);
#elif defined(OKVIS_LANGUAGE_NETWORK_PROCESSOR)
  dl_processor_ = std::make_unique<okvis::VLProcessor>(parameters_, dBow_voc_dir);
#endif

  processor_ = std::make_unique<okvis::Processor>(
      parameters_, dl_processor_.get(), dBow_voc_dir, map_config_, data_config_,
      submap_config_);
  processor_->setBlocking(false);
  processor_->setT_BS(parameters_.imu.T_BS);

#ifdef SRL_NAV_USE_REALSENSE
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

#if defined(OKVIS_STEREO_NETWORK_PROCESSOR) || \
    defined(OKVIS_DFUSION_NETWORK_PROCESSOR)
  realsense_ = std::make_unique<okvis::Realsense>(
      okvis::Realsense::SensorType::D455, rgb, rs_rgb_exposure_);
  realsense_->setIrSize(parameters_.nCameraSystem.cameraGeometry(0)->imageWidth(),
                        parameters_.nCameraSystem.cameraGeometry(0)
                            ->imageHeight());
  if (depth) {
    LOG(WARNING)
        << "Specified depth camera but this is not supported with the stereo "
           "or depth-fusion network.";
  }
  if (rgb) {
    realsense_->setRgbSize(
        parameters_.nCameraSystem.cameraGeometry(2)->imageWidth(),
        parameters_.nCameraSystem.cameraGeometry(2)->imageHeight());
    LOG(INFO) << "RGB camera enabled";
  }
#else
  realsense_ = std::make_unique<okvis::RealsenseRgbd>(
      okvis::Realsense::SensorType::D455, true, false, rs_emitter_power_,
      rs_rgb_exposure_);
#endif

  re_publisher_ = std::make_unique<okvis::RePublisher>(node, parameters_,
                                                       processor_.get());

  realsense_->setImuCallback(std::bind(&okvis::Processor::addImuMeasurement,
                                       processor_.get(), std::placeholders::_1,
                                       std::placeholders::_2,
                                       std::placeholders::_3));
  realsense_->setImuCallback(
      std::bind(&okvis::Publisher::realtimePredictAndPublish, publisher_.get(),
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));
  realsense_->setImuCallback(std::bind(&okvis::RePublisher::publishImuMeasurement,
                                       re_publisher_.get(),
                                       std::placeholders::_1,
                                       std::placeholders::_2,
                                       std::placeholders::_3));
  realsense_->setImagesCallback(
      std::bind(&okvis::RePublisher::addImages, re_publisher_.get(),
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));
  if (republish_images_) {
    realsense_->setImagesCallback(
        std::bind(&okvis::RePublisher::publishImages, re_publisher_.get(),
                  std::placeholders::_1, std::placeholders::_2,
                  std::placeholders::_3));
  }

  bool use_rgb = false;
  for (size_t i = 0; i < parameters_.nCameraSystem.numCameras(); ++i) {
    if (parameters_.nCameraSystem.cameraType(i).isColour) {
      use_rgb = true;
      break;
    }
  }

  std::string depth_topic;
#ifdef OKVIS_LANGUAGE_NETWORK_PROCESSOR
  depth_topic = "depth";
#endif

  if (use_rgb) {
    re_publisher_->setTopics("imu0", "cam", "rgb", depth_topic);
  } else {
    re_publisher_->setTopics("imu0", "cam", "", depth_topic);
  }

#else
#if defined(OKVIS_LANGUAGE_NETWORK_PROCESSOR)
  subscriber_ = std::make_shared<okvis::Subscriber>(
      node, processor_.get(), publisher_.get(), parameters_,
      &processor_->se_interface_, true, false, depth_sync_threshold_,
      infrared_sync_threshold_);
#elif defined(OKVIS_STEREO_NETWORK_PROCESSOR) || \
    defined(OKVIS_DFUSION_NETWORK_PROCESSOR)
  subscriber_ = std::make_shared<okvis::Subscriber>(
      node, processor_.get(), publisher_.get(), parameters_,
      &processor_->se_interface_, false, false, depth_sync_threshold_,
      infrared_sync_threshold_);
#endif
#endif

  publisher_->setBodyTransform(parameters_.imu.T_BS);
  publisher_->setOdometryPublishingRate(imu_propagated_state_publishing_rate_);
  publisher_->setupImageTopics(parameters_.nCameraSystem);
  processor_->se_interface_.setOdometryPublishingRate(
      imu_propagated_state_publishing_rate_);
  processor_->se_interface_.setRealtimePublishCallback(std::bind(
      &okvis::Publisher::publishRealTimePropagation, publisher_.get(),
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
      std::placeholders::_4, std::placeholders::_5));

#ifdef OKVIS_STEREO_NETWORK_PROCESSOR
  publisher_->setupNetworkTopics("stereo");
#endif
#ifdef OKVIS_DFUSION_NETWORK_PROCESSOR
  publisher_->setupNetworkTopics("fuse");
#endif

  processor_->setOptimizedGraphCallback(
      std::bind(&okvis::Publisher::publishEstimatorUpdate, publisher_.get(),
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3, std::placeholders::_4));
  processor_->setAlignmentPublishCallback(
      [&](const okvis::Time& timestamp,
          const okvis::kinematics::Transformation& T_WS,
          const std::vector<Eigen::Vector3f,
                            Eigen::aligned_allocator<Eigen::Vector3f>>&
              alignPointCloud,
          bool isMapFrame) {
        publisher_->publishAlignmentPointsAsCallback(timestamp, T_WS,
                                                     alignPointCloud, isMapFrame);
      });
  processor_->setSubmapCallback(std::bind(
      &okvis::Publisher::publishSubmapsAsCallback, publisher_.get(),
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

#ifdef OKVIS_LANGUAGE_NETWORK_PROCESSOR
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = language_callback_group_;

  language_embedding_subscription_ =
      create_subscription<language_feature_msgs::msg::Tensor>(
          "/language_processor/embedding", rclcpp::QoS(1),
          [&](language_feature_msgs::msg::Tensor::SharedPtr msg) {
            LOG(INFO) << "Received text query: " << msg->query.c_str();
            Descriptor embedding_vector;
            embedding_vector.setZero();

            const size_t copy_size = std::min(
                static_cast<size_t>(Descriptor::SizeAtCompileTime),
                msg->tensor.size());
            for (size_t i = 0; i < copy_size; ++i) {
              embedding_vector[static_cast<Eigen::Index>(i)] =
                  static_cast<float>(msg->tensor.at(i));
            }

            static_cast<okvis::VLProcessor*>(dl_processor_.get())
                ->setLanguageEmbedding(embedding_vector);
            publisher_->setTextEmbeddingVector(embedding_vector);
            publisher_->setMeshPublishingMode(msg->display_mode);
            publisher_->republishMeshes();
            processor_->se_interface_.setLanguageEmbedding(embedding_vector);
          },
          subscription_options);
#endif

  shutdown_service_ = create_service<std_srvs::srv::SetBool>(
      "shutdown",
      [&](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
          std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        (void)request;
        requestShutdown();
        response->success = true;
        response->message =
            "Requested shutdown. Starting offline post-processing.";
      },
      rmw_qos_profile_services_default, shutdown_callback_group_);

  processing_thread_ =
      std::thread(&Okvis2xNetworkNode::processingLoop, this);

#ifdef SRL_NAV_USE_REALSENSE
  realsense_streaming_started_ = false;
  if (!realsense_->startStreaming()) {
    throw std::runtime_error("Realsense streaming failed.");
  }
  realsense_streaming_started_ = true;
#endif
}

void Okvis2xNetworkNode::processFrame() {
  processor_->processFrame();

  std::map<std::string, cv::Mat> images;
  processor_->display(images);
  publisher_->publishImages(images);
}

void Okvis2xNetworkNode::processingLoop() {
  constexpr char kProcessingThreadName[] = "okvis_net_proc";
  okvis::ros2::setCurrentThreadNameBestEffort(kProcessingThreadName);
  okvis::ros2::setCurrentThreadHighPriorityBestEffort(kProcessingThreadName);

  while (rclcpp::ok() && !shutdownRequested()) {
    processFrame();
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
  }
}

bool Okvis2xNetworkNode::shutdownRequested() const {
  return shutdown_requested_.load();
}

void Okvis2xNetworkNode::requestShutdown() {
  shutdown_requested_.store(true);
  if (deferred_init_timer_) {
    deferred_init_timer_->cancel();
  }
}

void Okvis2xNetworkNode::shutdown() {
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

#ifdef SRL_NAV_USE_REALSENSE
  if (realsense_ && realsense_streaming_started_) {
    realsense_->stopStreaming();
    realsense_streaming_started_ = false;
  }
#else
  if (subscriber_) {
    subscriber_->shutdown();
  }
#endif

  if (processor_) {
    if (parameters_.estimator.do_final_ba) {
      LOG(INFO) << "Final full BA...";
      processor_->slam_.doFinalBa();
    }

    processor_->finish();
    processor_->slam_.setFinalTrajectoryCsvFile(csv_path_ +
                                                    "/okvis2-final_trajectory.csv",
                                                false);
    processor_->slam_.writeFinalTrajectoryCsv();

    if (save_meshes_) {
      LOG(INFO) << "Saving submap meshes.";
      processor_->se_interface_.saveAllSubmapMeshes();
    } else {
      LOG(INFO) << "Not saving submap meshes.";
    }
  } else if (save_meshes_) {
    LOG(WARNING) << "Processor was not initialized; no submap meshes to save.";
  }
}

#if defined(OKVIS_LANGUAGE_NETWORK_PROCESSOR) && defined(SRL_NAV_USE_REALSENSE)
class Okvis2xLanguageNetworkNodeRealsense : public Okvis2xNetworkNode {
 public:
  explicit Okvis2xLanguageNetworkNodeRealsense(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Okvis2xNetworkNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xLanguageNetworkNodeRealsense)
#elif defined(OKVIS_LANGUAGE_NETWORK_PROCESSOR)
class Okvis2xLanguageNetworkNode : public Okvis2xNetworkNode {
 public:
  explicit Okvis2xLanguageNetworkNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Okvis2xNetworkNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xLanguageNetworkNode)
#elif defined(OKVIS_DFUSION_NETWORK_PROCESSOR) && defined(SRL_NAV_USE_REALSENSE)
class Okvis2xDepthfusionNetworkNodeRealsense : public Okvis2xNetworkNode {
 public:
  explicit Okvis2xDepthfusionNetworkNodeRealsense(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Okvis2xNetworkNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xDepthfusionNetworkNodeRealsense)
#elif defined(OKVIS_DFUSION_NETWORK_PROCESSOR)
class Okvis2xDepthfusionNetworkNode : public Okvis2xNetworkNode {
 public:
  explicit Okvis2xDepthfusionNetworkNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Okvis2xNetworkNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xDepthfusionNetworkNode)
#elif defined(OKVIS_STEREO_NETWORK_PROCESSOR) && defined(SRL_NAV_USE_REALSENSE)
class Okvis2xStereoNetworkNodeRealsense : public Okvis2xNetworkNode {
 public:
  explicit Okvis2xStereoNetworkNodeRealsense(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Okvis2xNetworkNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xStereoNetworkNodeRealsense)
#elif defined(OKVIS_STEREO_NETWORK_PROCESSOR)
class Okvis2xStereoNetworkNode : public Okvis2xNetworkNode {
 public:
  explicit Okvis2xStereoNetworkNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Okvis2xNetworkNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xStereoNetworkNode)
#else
#error "Unsupported network node registration configuration."
#endif
