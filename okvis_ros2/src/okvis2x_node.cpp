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
 * @file okvis2x_node.cpp
 * @brief This file includes the ROS node implementation.
 * @author Stefan Leutenegger
 * @author Jaehyung Jung
 * @author Simon Boche
 */

#include <atomic>
#include <iostream>
#include <fstream>
#include <functional>
#include <chrono>
#include <limits>
#include <stdexcept>
#include <thread>

#include <glog/logging.h>

#include <okvis/DatasetWriter.hpp>
#include <okvis/ViParametersReader.hpp>
#ifdef SRL_NAV_USE_REALSENSE
  #include <okvis/Realsense.hpp>
  #include <okvis/RealsenseRgbd.hpp>
  #include <okvis/ros2/RePublisher.hpp>
#else
  #include <okvis/ros2/Subscriber.hpp>
#endif

#include <okvis/ThreadedSlam.hpp>
#include <okvis/ros2/Publisher.hpp>
#include <okvis/ros2/ExecutorUtils.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#if defined(OKVIS_MULTISESSION)
  #include <okvis/MultisessionSlam.hpp>
#endif
#include <std_srvs/srv/set_bool.hpp>


/// @brief Okvis2xNode
class Okvis2xNode : public rclcpp::Node
{
 public:
  Okvis2xNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
              const std::string & executable_path = std::string());
  ~Okvis2xNode() override;
  void read_parameters();
  void init_ros(const std::string & executable_path = std::string());
  void processFrame();
  void processingLoop();
  bool shutdownRequested() const;
  void requestShutdown();
  void shutdown();

 private:
  std::unique_ptr<okvis::Publisher> publisher;
  std::unique_ptr<okvis::ThreadedSlam> estimator;
  std::shared_ptr<okvis::SubmappingInterface> seInterface;
  #if defined(OKVIS_MULTISESSION)
    std::shared_ptr<okvis::MultisessionSlam> msSlam;
  #endif
  #ifdef SRL_NAV_USE_REALSENSE
    std::unique_ptr<okvis::Realsense> realsense;
    std::unique_ptr<okvis::RePublisher> rePublisher;
  #else
    std::shared_ptr<okvis::Subscriber> subscriber;
  #endif
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service;
  rclcpp::TimerBase::SharedPtr deferred_init_timer;
  rclcpp::CallbackGroup::SharedPtr deferred_init_callback_group;
  rclcpp::CallbackGroup::SharedPtr shutdown_callback_group;
  std::thread processing_thread;
  okvis::ViParameters parameters_;
  std::string config_filename_;
  std::string se_config_filename_;
  se::SubMapConfig submap_config_;
  okvis::SupereightMapType::Config map_config_;
  okvis::SupereightMapType::DataConfigType data_config_;
  double imu_propagated_state_publishing_rate_ = 0.0;
  double depth_sync_threshold_ = 0.06;
  double infrared_sync_threshold_ = 0.04;
  bool save_meshes = false;
  std::string csv_path = "/tmp/";
  #ifdef SRL_NAV_USE_REALSENSE
    float rs_rgb_exposure_ = 100.0f;
    float rs_emitter_power_ = 360.0f;
    bool republish_images_ = true;
    bool realsense_streaming_started_ = false;
  #endif
  std::atomic_bool ros_initialized_{false};
  std::atomic_bool shtdown{false};
  std::atomic_bool shutdown_complete{false};
};

/// \brief Constructor
/// \param options rclcpp::NodeOptions.
/// \param executable_path Executable path.
Okvis2xNode::Okvis2xNode(const rclcpp::NodeOptions & options,
                         const std::string & executable_path)
  : rclcpp::Node("okvis_node_realsense", options) {
  read_parameters();
  deferred_init_callback_group =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  shutdown_callback_group =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  deferred_init_timer = create_wall_timer(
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
          if (deferred_init_timer) {
            deferred_init_timer->cancel();
            deferred_init_timer.reset();
          }
        } catch (const std::exception & e) {
          LOG(ERROR) << "Failed to initialize ROS interfaces: " << e.what();
#ifdef SRL_NAV_USE_REALSENSE
          if (realsense && realsense_streaming_started_) {
            realsense->stopStreaming();
            realsense_streaming_started_ = false;
          }
#endif
          ros_initialized_.store(false);
          requestShutdown();
        }
      },
      deferred_init_callback_group);
}

Okvis2xNode::~Okvis2xNode() {
  shutdown();
}

void Okvis2xNode::read_parameters() {
  config_filename_ = declare_parameter<std::string>("config_filename", "");
  if (config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'config_filename' not set");
  }
  okvis::ViParametersReader viParametersReader(config_filename_);
  viParametersReader.getParameters(parameters_);

  se_config_filename_ = declare_parameter<std::string>("se_config_filename", "");
  if (se_config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'se_config_filename' not set");
  }
  submap_config_ = se::SubMapConfig(se_config_filename_);
  map_config_.readYaml(se_config_filename_);
  data_config_.readYaml(se_config_filename_);

  imu_propagated_state_publishing_rate_ = declare_parameter<double>(
      "imu_propagated_state_publishing_rate", 0.0);
  
  save_meshes = declare_parameter<bool>("save_submap_meshes", false);
  
  csv_path = declare_parameter<std::string>("csv_path", "/tmp/");
  
  depth_sync_threshold_ = declare_parameter<double>("depth_sync_threshold", 0.06);
  infrared_sync_threshold_ = declare_parameter<double>("infrared_sync_threshold", 0.04);



#ifdef SRL_NAV_USE_REALSENSE
  rs_rgb_exposure_ = declare_parameter<float>("realsense_rgb_exposure", 100.0f);
  rs_emitter_power_ =
      declare_parameter<float>("realsense_emitter_power", 360.0f);
  republish_images_ = declare_parameter<bool>("republish_images", true);
#endif
}

void Okvis2xNode::init_ros(const std::string & /*executable_path*/) {
  std::shared_ptr<rclcpp::Node> node = shared_from_this();

  // also check DBoW2 vocabulary
  std::string dBow_voc_dir = ament_index_cpp::get_package_share_directory("okvis") + "/resources/";
  std::ifstream infile(dBow_voc_dir+"/small_voc.yml.gz");
  if(!infile.good()) {
    throw std::runtime_error("DBoW2 vocabulary not found in directory: " + dBow_voc_dir);
  }

  // publisher
  publisher = std::make_unique<okvis::Publisher>(node);

  estimator.reset(new okvis::ThreadedSlam(parameters_, dBow_voc_dir, submap_config_));
  estimator->setBlocking(false);

  seInterface = nullptr;
  bool isMultisession = false;
  const bool isSubmapping = parameters_.output.enable_submapping;
  #ifdef SRL_NAV_USE_REALSENSE
    // determine RGB/Depth modes
    bool rgb = false;
    bool depth = false;
    bool alignDepthToRgb = false;
    if(parameters_.nCameraSystem.numCameras() == 3) {
      if(parameters_.nCameraSystem.cameraType(2).isColour) {
        rgb = true;
      }
    }
    if(parameters_.nCameraSystem.isDepthCamera(0)) {
      depth = true;
      alignDepthToRgb = false;
    } else if (parameters_.nCameraSystem.numCameras() == 3
               && parameters_.nCameraSystem.isDepthCamera(2)) {
      depth = true;
      alignDepthToRgb = true;
    }

    // realsense sensor
    if(!depth) {
      LOG(INFO) << "No depth camera enabled";
      realsense.reset(
          new okvis::Realsense(
              okvis::Realsense::SensorType::D455, rgb, rs_rgb_exposure_));
    } else {
      LOG(INFO) << "Depth camera enabled";
      realsense.reset(
        new okvis::RealsenseRgbd(okvis::Realsense::SensorType::D455, rgb,
                                 alignDepthToRgb, rs_emitter_power_,
                                 rs_rgb_exposure_));
      realsense->setIrSize(parameters_.nCameraSystem.cameraGeometry(0)->imageWidth(),
                           parameters_.nCameraSystem.cameraGeometry(0)->imageHeight());
    }
    if(rgb) {
      realsense->setRgbSize(parameters_.nCameraSystem.cameraGeometry(2)->imageWidth(),
                            parameters_.nCameraSystem.cameraGeometry(2)->imageHeight());
      LOG(INFO) << "RGB camera enabled";
    }
    realsense->setHasDeviceTimestamps(false);

    // re-publishing
    rePublisher = std::make_unique<okvis::RePublisher>(node, parameters_, estimator.get());
    std::string rgbString = "";
    if(rgb) {
      rgbString = "rgb";
    }
    std::string depthString = "";
    if(depth) {
      depthString = "depth";
    }
    rePublisher->setTopics("imu0", "cam", rgbString, depthString);

    // connect sensor to estimator/re-publishing
    realsense->setImuCallback(
          std::bind(&okvis::ThreadedSlam::addImuMeasurement, estimator.get(),
                    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    realsense->setImuCallback(
          std::bind(&okvis::Publisher::realtimePredictAndPublish, publisher.get(),
                    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    realsense->setImuCallback(
          std::bind(&okvis::RePublisher::publishImuMeasurement, rePublisher.get(),
                    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    if(republish_images_){
      realsense->setImagesCallback(
            std::bind(&okvis::RePublisher::publishImages, rePublisher.get(), std::placeholders::_1,
                      std::placeholders::_2, std::placeholders::_3));
    }
    realsense->setImagesCallback(
          std::bind(&okvis::RePublisher::addImages, rePublisher.get(), std::placeholders::_1,
                    std::placeholders::_2, std::placeholders::_3));

    if(isSubmapping){

      seInterface.reset(new okvis::SubmappingInterface(map_config_, data_config_,
                                                       submap_config_, parameters_));
      seInterface->setT_BS(parameters_.imu.T_BS);
      seInterface->setBlocking(false);

      rePublisher->setMappingCallback([&] (std::map<size_t, std::vector<okvis::CameraMeasurement>>& frames){
        bool estimatorAdd = false;
        for(const auto& idx_images : frames) {
          for(const auto& measurements : idx_images.second) {
            if(!measurements.measurement.depthImage.empty()){
              estimatorAdd = estimator->addDepthMeasurement(measurements.timeStamp, measurements.measurement.depthImage);
            }
          }
        }
        bool mapAdd = seInterface->addDepthMeasurement(frames);
        return (estimatorAdd && mapAdd);
      });
    }

  #else
    if(isSubmapping){
      const bool isDepth = parameters_.lidar ? false : true;
      const bool isLidar = !isDepth;
      seInterface.reset(new okvis::SubmappingInterface(map_config_, data_config_,
                                                       submap_config_, parameters_));
      seInterface->setT_BS(parameters_.imu.T_BS);
      seInterface->setBlocking(false);
      
      subscriber.reset(new okvis::Subscriber(node, estimator.get(), publisher.get(), parameters_,
                                              seInterface.get(), isDepth, isLidar,
                                              depth_sync_threshold_, infrared_sync_threshold_));
      #if defined(OKVIS_MULTISESSION)
        // Setup the multi-session matcher.
        isMultisession = (parameters_.multisession ? true : false) && isSubmapping && isLidar;
        if (parameters_.multisession && (!isSubmapping || !isLidar)) {
          LOG(WARNING) << "Currently, multi-session with LiDAR submaps is supported. \
            Please set enable_submapping and lidar in okvis2-config file.";
        }
        if (isMultisession) {
          LOG(INFO) << "Map loaded for multi-session SLAM: " << (*parameters_.multisession).mapPath;
          msSlam.reset(new okvis::MultisessionSlam(*parameters_.multisession));
          msSlam->setBlocking(false);
          msSlam->setMultisessionCallback(std::bind(&okvis::ThreadedSlam::addMultisessionMeasurement, estimator.get(),
                                                    std::placeholders::_1, std::placeholders::_2));
          msSlam->setPublishCallback(std::bind(&okvis::Publisher::publishMultisessionCallback, publisher.get(),
                                                std::placeholders::_1, std::placeholders::_2,
                                                std::placeholders::_3, std::placeholders::_4));
        }
      #endif
    }
    else {
      subscriber.reset(new okvis::Subscriber(node, estimator.get(), publisher.get(), parameters_,
                                              nullptr, false, false,
                                              depth_sync_threshold_, infrared_sync_threshold_));
    }
  #endif

  // output publishing
  publisher->setBodyTransform(parameters_.imu.T_BS);
  publisher->setOdometryPublishingRate(imu_propagated_state_publishing_rate_);
  publisher->setupImageTopics(parameters_.nCameraSystem);

  if(isSubmapping){
    estimator->setOptimisedGraphCallback([&] (const okvis::State& _1, const okvis::TrackingState& _2,
                                            std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> _3,
                                            std::shared_ptr<const okvis::MapPointVector> _4){
      publisher->publishEstimatorUpdate(_1,_2,_3,_4);
      seInterface->stateUpdateCallback(_1,_2,_3);
      #if defined(OKVIS_MULTISESSION)
        if (isMultisession) {
          msSlam->stateUpdateCallback(_1);
        }
      #endif
    });

    seInterface->setOdometryPublishingRate(imu_propagated_state_publishing_rate_);
    seInterface->setRealtimePublishCallback(std::bind(&okvis::Publisher::publishRealTimePropagation, publisher.get(),
                                    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
                                    std::placeholders::_4, std::placeholders::_5));

    estimator->setAlignmentPublishCallback([&](const okvis::Time& timestamp, const okvis::kinematics::Transformation& T_WS,
      const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& alignPointCloud, bool isMapFrame)
      {publisher->publishAlignmentPointsAsCallback(timestamp, T_WS, alignPointCloud, isMapFrame);}
    );

    seInterface->setSubmapCallback(std::bind(
      &okvis::Publisher::publishSubmapsAsCallback, 
      publisher.get(), 
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)
    );

    seInterface->setAlignCallback(std::bind(&okvis::ThreadedSlam::addSubmapAlignmentConstraints, estimator.get(),
                                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
                                  std::placeholders::_4, std::placeholders::_5, std::placeholders::_6));

    seInterface->setAlignmentPublishCallback([&](const okvis::Time& timestamp, const okvis::kinematics::Transformation& T_WS,
      const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& alignPointCloud, bool isMapFrame)
      {publisher->publishAlignmentPointsAsCallback(timestamp, T_WS, alignPointCloud, isMapFrame);}
    );

    #if defined(OKVIS_MULTISESSION)
      if (isMultisession) {
        // If multi-session, call the matcher.
        seInterface->setMultisessionCallback(std::bind(&okvis::MultisessionSlam::addSubmap, msSlam.get(),
                                                        std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
      }
    #endif

    // Start submapping interface.
    seInterface->start();
  }
  else {
    estimator->setOptimisedGraphCallback([&] (const okvis::State& _1, const okvis::TrackingState& _2,
                                            std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> _3,
                                            std::shared_ptr<const okvis::MapPointVector> _4){
      publisher->publishEstimatorUpdate(_1,_2,_3,_4);
    });
  }
  
  
  #ifdef SRL_NAV_USE_REALSENSE
    // start streaming
    realsense_streaming_started_ = false;
    if(!realsense->startStreaming()) {
      throw std::runtime_error("Realsense streaming failed.");
    }
    realsense_streaming_started_ = true;
  #endif

  // Setup Serivce for proper shutdown including post-processing steps
  service = node->create_service<std_srvs::srv::SetBool>(
    "shutdown",
    [&](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response) {

          (void)request; // if you don't use the request data
          requestShutdown();
          response->success = true;
          response->message = "Requested Shutdown. Starting offline processing.";
    },
    rmw_qos_profile_services_default,
    shutdown_callback_group);

  processing_thread = std::thread(&Okvis2xNode::processingLoop, this);
}

void Okvis2xNode::processFrame() {
  estimator->processFrame();
  std::map<std::string, cv::Mat> images;
  estimator->display(images);
  publisher->publishImages(images);
}

void Okvis2xNode::processingLoop() {
  constexpr char kProcessingThreadName[] = "okvis2x_proc";
  okvis::ros2::setCurrentThreadNameBestEffort(kProcessingThreadName);
  okvis::ros2::setCurrentThreadHighPriorityBestEffort(kProcessingThreadName);

  while (rclcpp::ok() && !shutdownRequested()) {
    processFrame();
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
  }
}

bool Okvis2xNode::shutdownRequested() const {
  return shtdown.load();
}

void Okvis2xNode::requestShutdown() {
  shtdown = true;
  if(deferred_init_timer) {
    deferred_init_timer->cancel();
  }
}

void Okvis2xNode::shutdown() {
  if (shutdown_complete.exchange(true)) {
    return;
  }

  requestShutdown();
  if(deferred_init_timer) {
    deferred_init_timer->cancel();
  }
  if(processing_thread.joinable()) {
    processing_thread.join();
  }

  #ifdef SRL_NAV_USE_REALSENSE
    // Stop the pipeline
    if(realsense && realsense_streaming_started_) {
      realsense->stopStreaming();
      realsense_streaming_started_ = false;
    }
  #else
    if(subscriber) {
      subscriber->shutdown();
    }
  #endif

  if(estimator) {
    // final BA if needed
    if(parameters_.estimator.do_final_ba) {
      LOG(INFO) << "Final full BA...";
      estimator->doFinalBa();
    }

    // Finish up
    estimator->stopThreading();
    if(seInterface) {
      while(!seInterface->finishedIntegrating()) {
      }
      #if defined(OKVIS_MULTISESSION)
        msSlam->stopThreading();
      #endif
      seInterface->setFinished();
    }

    // Write CSV
    estimator->setFinalTrajectoryCsvFile(csv_path + "/okvis2-final_trajectory.csv", false);
    estimator->writeFinalTrajectoryCsv();
  }

  // Save Meshes if requested
  if(save_meshes){
    if(seInterface) {
      LOG(INFO) << "Saving the submap meshes of the submapping interface";
      seInterface->saveAllSubmapMeshes();
    } else {
      LOG(WARNING) << "Submapping is disabled; no submap meshes to save.";
    }
  } else {
    LOG(INFO) << "Not saving the submap meshes of the submapping interface";
  }
}

#ifdef SRL_NAV_USE_REALSENSE
class Okvis2xNodeRealsense : public Okvis2xNode {
 public:
  explicit Okvis2xNodeRealsense(
      const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
      : Okvis2xNode(options) {}
};
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xNodeRealsense)
#else
RCLCPP_COMPONENTS_REGISTER_NODE(Okvis2xNode)
#endif
