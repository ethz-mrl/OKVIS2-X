/**
 * AERO-VIS: Asynchronous Event-based Real-time Onboard Visual-Inertial SLAM
 *
 * Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 * Copyright (c) 2020, Smart Robotics Lab / Imperial College London
 * Copyright (c) 2025, Mobile Robotics Lab / Technical University of Munich 
 * and ETH Zurich
 *
 * SPDX-License-Identifier: BSD-3-Clause, see LICENESE file for details
 */

/**
 * @file aero_vis_node.cpp
 * @brief ROS 2 node streaming events from live cameras or raw files, with the remaining sensors
 *        subscribed from ROS topics.
 * @author Yannick Burkhardt
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <boost/filesystem.hpp>
#include <glog/logging.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <superevent/event_loaders.hpp>

#include <okvis/EventStreamer.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/ViParametersReader.hpp>
#include <okvis/ros2/AeroVisSubscriber.hpp>
#include <okvis/ros2/ExecutorUtils.hpp>
#include <okvis/ros2/Publisher.hpp>

/// @brief AERO-VIS node: events from a live camera or a raw file, everything else from ROS.
class AeroVisNode : public rclcpp::Node
{
 public:
  explicit AeroVisNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~AeroVisNode() override;
  void read_parameters();
  void init_ros();
  void processingLoop();
  bool shutdownRequested() const;
  void requestShutdown();
  void shutdown();

 private:
  /// @brief Where the events come from, worked out from the event_sources parameter.
  enum class EventSourceKind { LiveCameras, RawFiles };

  /// @brief Expand a lone dataset directory into per-camera raw files plus the IMU csv, and decide
  ///        whether we are looking at live cameras or at recorded files.
  void resolveEventSources();

  /// @brief Latch the ROS-to-event clock offset once the first time surface has a timestamp.
  void anchorClock(const okvis::Time & firstEventTime);

  /// @brief Block until the first LiDAR message arrives, so the event stream and the LiDAR source
  ///        advance together. Returns false if the wait timed out or shutdown was requested.
  bool waitForLidar();

  /// @brief Apply the ROS-to-event clock offset to both ends: incoming ROS measurements are
  ///        shifted into the event clock, published output is shifted back onto the ROS clock.
  /// @param offsetSec t_ros - t_event, in seconds.
  void applyClockOffset(double offsetSec);

  std::unique_ptr<okvis::Publisher> publisher_;
  std::unique_ptr<okvis::ThreadedSlam> estimator_;
  std::shared_ptr<okvis::SubmappingInterface> seInterface_;
  std::unique_ptr<okvis::EventStreamer> eventStreamer_;
  std::unique_ptr<okvis::AeroVisSubscriber> subscriber_;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr deferred_init_timer_;
  rclcpp::CallbackGroup::SharedPtr deferred_init_callback_group_;
  rclcpp::CallbackGroup::SharedPtr shutdown_callback_group_;
  std::thread processing_thread_;

  okvis::ViParameters parameters_;
  std::string config_filename_;
  std::string se_config_filename_;
  se::SubMapConfig submap_config_;
  okvis::SupereightMapType::Config map_config_;
  okvis::SupereightMapType::DataConfigType data_config_;

  std::vector<std::string> event_sources_;
  EventSourceKind event_source_kind_ = EventSourceKind::LiveCameras;
  /// @brief Do the .raw sources declare t_offset_us, i.e. the absolute time the recording started?
  ///        Optional in the RAW header, and without it a recording counts from its own start just
  ///        like a live rig does.
  bool raw_has_epoch_offset_ = false;
  std::string event_recording_dir_;
  bool imu_from_ros_ = false;
  double lidar_wait_timeout_ = 60.0;
  bool wait_for_lidar_ = false;
  double ros_to_event_offset_ = std::numeric_limits<double>::quiet_NaN();
  double imu_propagated_state_publishing_rate_ = 0.0;
  bool save_meshes_ = false;
  std::string csv_path_ = "/tmp/";

  // Live streaming settings, tuned for the Prophesee EVK4 in aero_vis_app. Exposed as parameters
  // here so a differently wired rig does not need a rebuild.
  int event_bias_diff_on_ = 50;
  int event_bias_diff_off_ = 50;
  int64_t event_max_rate_erc_ = 35000000;
  double imu_rate_ = 800.0;
  int64_t trigger_long_pulse_threshold_us_ = 15;

  std::atomic_bool ros_initialized_{false};
  std::atomic_bool shtdown_{false};
  std::atomic_bool shutdown_complete_{false};
  bool clock_anchored_ = false;
};

AeroVisNode::AeroVisNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("aero_vis_node", options) {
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
        } catch (const std::exception & e) {
          LOG(ERROR) << "Failed to initialize ROS interfaces: " << e.what();
          if (eventStreamer_) {
            eventStreamer_->stopStreaming();
          }
          ros_initialized_.store(false);
          requestShutdown();
        }
      },
      deferred_init_callback_group_);
}

AeroVisNode::~AeroVisNode() {
  shutdown();
}

void AeroVisNode::read_parameters() {
  config_filename_ = declare_parameter<std::string>("config_filename", "");
  if (config_filename_.empty()) {
    throw std::runtime_error("ros parameter 'config_filename' not set");
  }
  okvis::ViParametersReader viParametersReader(config_filename_);
  viParametersReader.getParameters(parameters_);

  // Only needed when submapping is on; aero_vis_app runs without supereight altogether.
  se_config_filename_ = declare_parameter<std::string>("se_config_filename", "");
  if (parameters_.output.enable_submapping) {
    if (se_config_filename_.empty()) {
      throw std::runtime_error(
          "ros parameter 'se_config_filename' not set, but enable_submapping is true");
    }
    submap_config_ = se::SubMapConfig(se_config_filename_);
    map_config_.readYaml(se_config_filename_);
    data_config_.readYaml(se_config_filename_);
  } else if (!se_config_filename_.empty()) {
    LOG(WARNING) << "'se_config_filename' given but enable_submapping is false in "
                 << config_filename_ << "; ignoring it.";
    se_config_filename_.clear();
  }

  // Space-separated, like the positional arguments of aero_vis_app. Dynamically typed because
  // launch_ros dumps parameters to a yaml without quoting, so a lone serial such as "00051953"
  // reaches the node as a number; restore it as the zero-padded serial string.
  rcl_interfaces::msg::ParameterDescriptor eventSourcesDescriptor;
  eventSourcesDescriptor.dynamic_typing = true;
  const rclcpp::ParameterValue eventSources = declare_parameter(
      "event_sources", rclcpp::ParameterValue(std::string()), eventSourcesDescriptor);
  const auto serialToString = [](long long serial) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%08lld", serial);  // Prophesee serials have 8 digits.
    return std::string(buffer);
  };
  switch (eventSources.get_type()) {
    case rclcpp::ParameterType::PARAMETER_STRING: {
      std::istringstream sources(eventSources.get<std::string>());
      for (std::string source; sources >> source;) {
        event_sources_.push_back(source);
      }
      break;
    }
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      event_sources_ = {serialToString(eventSources.get<int64_t>())};
      break;
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      event_sources_ = {serialToString(std::llround(eventSources.get<double>()))};
      break;
    default:
      throw std::runtime_error(
          "ros parameter 'event_sources' must be a space-separated string, e.g. "
          "\"00051953 00051954\"");
  }
  if (event_sources_.empty()) {
    throw std::runtime_error(
        "ros parameter 'event_sources' not set; expected either one camera serial number per event "
        "camera, or one .raw file per event camera (optionally followed by an IMU csv), or a single "
        "dataset directory");
  }
  event_recording_dir_ = declare_parameter<std::string>("event_recording_dir", "");

  // With submapping on, hold the event stream until LiDAR shows up. Both streams replay at 1x, so
  // starting the events first simply throws away however much LiDAR arrives late.
  lidar_wait_timeout_ = declare_parameter<double>("lidar_wait_timeout", 60.0);

  const std::string imuSource = declare_parameter<std::string>("imu_source", "local");
  if (imuSource == "ros") {
    imu_from_ros_ = true;
  } else if (imuSource == "local") {
    imu_from_ros_ = false;
  } else {
    throw std::runtime_error("ros parameter 'imu_source' must be 'local' or 'ros', got '"
                             + imuSource + "'");
  }

  // NaN means: work the offset out at run time, see anchorClock().
  ros_to_event_offset_ = declare_parameter<double>(
      "ros_to_event_offset", std::numeric_limits<double>::quiet_NaN());

  imu_propagated_state_publishing_rate_ = declare_parameter<double>(
      "imu_propagated_state_publishing_rate", 0.0);
  save_meshes_ = declare_parameter<bool>("save_submap_meshes", false);
  csv_path_ = declare_parameter<std::string>("csv_path", "/tmp/");

  event_bias_diff_on_ = declare_parameter<int>("event_bias_diff_on", event_bias_diff_on_);
  event_bias_diff_off_ = declare_parameter<int>("event_bias_diff_off", event_bias_diff_off_);
  event_max_rate_erc_ = declare_parameter<int64_t>("event_max_rate_erc", event_max_rate_erc_);
  imu_rate_ = declare_parameter<double>("imu_rate", imu_rate_);
  trigger_long_pulse_threshold_us_ = declare_parameter<int64_t>(
      "trigger_long_pulse_threshold_us", trigger_long_pulse_threshold_us_);
  if (imu_rate_ <= 0.0) {
    throw std::runtime_error("ros parameter 'imu_rate' must be positive");
  }

  resolveEventSources();
}

void AeroVisNode::resolveEventSources() {
  // A single directory is shorthand for the okvis dataset layout, as in aero_vis_app.
  if (event_sources_.size() == 1 && boost::filesystem::is_directory(event_sources_[0])) {
    const std::string dataDir = event_sources_[0];
    event_sources_.clear();
    for (size_t i = 0; i < parameters_.nCameraSystem.numCameras(); ++i) {
      event_sources_.emplace_back(dataDir + "/cam" + std::to_string(i) + "/data.raw");
    }
    if (parameters_.imu.use && !imu_from_ros_) {
      event_sources_.emplace_back(dataDir + "/imu0/data.csv");
    }
    LOG(INFO) << "Expanded dataset directory " << dataDir << " into " << event_sources_.size()
              << " event source(s).";
  }

  // Classify each source the way EventStreamer does: a string that parses fully as a number is a
  // camera serial number, anything else is a file path.
  size_t numLive = 0;
  size_t numFiles = 0;
  for (const auto & source : event_sources_) {
    char * end = nullptr;
    std::strtol(source.c_str(), &end, 10);
    if (end != nullptr && *end == 0) {
      LOG(INFO) << "Event source: live camera with serial number " << source;
      ++numLive;
    } else {
      if (!boost::filesystem::exists(source)) {
        throw std::runtime_error("event source file does not exist: " + source);
      }
      LOG(INFO) << "Event source: file " << source;
      ++numFiles;
    }
  }
  if (numLive > 0 && numFiles > 0) {
    throw std::runtime_error(
        "'event_sources' mixes camera serial numbers with file paths, which is not supported");
  }
  event_source_kind_ = numLive > 0 ? EventSourceKind::LiveCameras : EventSourceKind::RawFiles;

  if (event_source_kind_ == EventSourceKind::RawFiles) {
    // EventStreamer reports the time surfaces on the recording's absolute clock, but only if the
    // recorder wrote t_offset_us into the RAW header; otherwise they count from the recording's own
    // start. Read it from the same place EventStreamer does, so the two agree.
    std::vector<std::string> rawPaths;
    for (const auto & source : event_sources_) {
      if (boost::filesystem::path(source).extension().string() == ".raw") {
        rawPaths.emplace_back(source);
      }
    }
    raw_has_epoch_offset_ = superevent::readRawTOffsetMicrosec(rawPaths).has_value();
  }

  if (imu_from_ros_) {
    // EventStreamer treats a trailing non-.raw path as the IMU csv only when it is told to use the
    // IMU itself; with imu_source:=ros it would be misread as another event recording.
    for (const auto & source : event_sources_) {
      if (event_source_kind_ == EventSourceKind::RawFiles
          && boost::filesystem::path(source).extension().string() != ".raw") {
        throw std::runtime_error(
            "imu_source is 'ros', so 'event_sources' must not contain an IMU csv, but got: "
            + source);
      }
    }
  }

  if (!event_recording_dir_.empty()) {
    if (event_source_kind_ != EventSourceKind::LiveCameras) {
      throw std::runtime_error("'event_recording_dir' is set but the event sources are files");
    }
    if (!boost::filesystem::exists(event_recording_dir_)) {
      boost::filesystem::create_directories(event_recording_dir_);
    }
  }
}

void AeroVisNode::init_ros() {
  std::shared_ptr<rclcpp::Node> node = shared_from_this();

  // The SuperEvent DBoW2 vocabularies ship in the package share directory.
  const std::string dBowVocDir =
      ament_index_cpp::get_package_share_directory("okvis") + "/resources/";
  for (const char * voc : {"se_fp32_small_voc.yml.gz", "se_int8_small_voc.yml.gz"}) {
    std::ifstream infile(dBowVocDir + voc);
    if (!infile.good()) {
      LOG(WARNING) << "SuperEvent DBoW2 vocabulary " << dBowVocDir << voc << " not found.";
    }
  }

  if (parameters_.output.display_matches) {
    LOG(WARNING) << "Visualizing time surfaces can drastically slow down SuperEvent! "
                 << "Please only use it for debugging.";
  }

  publisher_ = std::make_unique<okvis::Publisher>(node);

  estimator_.reset(new okvis::ThreadedSlam(parameters_, dBowVocDir, submap_config_));
  estimator_->setBlocking(false);

  // Submapping, fed from LiDAR only: a depth camera cannot be part of an event rig here.
  const bool isSubmapping = parameters_.output.enable_submapping;
  if (isSubmapping) {
    if (!parameters_.lidar) {
      throw std::runtime_error(
          "enable_submapping is true but no lidar section is present in " + config_filename_
          + "; aero_vis_node only supports LiDAR-based submapping");
    }
    if (!parameters_.imu.use) {
      // LidarMotionUndistortion::deskew() reads the estimator's IMU deque to undistort each sweep,
      // and that deque is only filled when the IMU is enabled. Without it the run aborts mid-way on
      // an assertion inside deskew(), so refuse here where the cause is still obvious.
      throw std::runtime_error(
          "LiDAR submapping requires the IMU, but imu_parameters.use is false in " + config_filename_
          + "; LiDAR sweeps cannot be motion-undistorted without it");
    }
    seInterface_.reset(new okvis::SubmappingInterface(map_config_, data_config_,
                                                     submap_config_, parameters_));
    seInterface_->setT_BS(parameters_.imu.T_BS);
    seInterface_->setBlocking(false);
  }

  // ROS-side sensors.
  okvis::AeroVisSubscriber::Config subscriberConfig;
  subscriberConfig.subscribeImu = imu_from_ros_ && parameters_.imu.use;
  subscriberConfig.subscribeLidar = isSubmapping;
  subscriberConfig.subscribeGps = parameters_.gps.has_value()
      && parameters_.gps->type != "none";
  subscriber_.reset(new okvis::AeroVisSubscriber(node, estimator_.get(), publisher_.get(),
                                                 parameters_, seInterface_.get(),
                                                 subscriberConfig));
  const bool anyRosSensors = subscriberConfig.subscribeImu || subscriberConfig.subscribeLidar
      || subscriberConfig.subscribeGps;
  wait_for_lidar_ = subscriberConfig.subscribeLidar && lidar_wait_timeout_ > 0.0;

  // Event cameras, streamed locally.
  const okvis::EventStreamer::EventStreamingParams eventStreamingParams{
      event_bias_diff_on_, event_bias_diff_off_,
      static_cast<uint32_t>(event_max_rate_erc_)};
  const okvis::EventStreamer::SyncParams syncParams{
      2.0 / imu_rate_,  // half the duration of an IMU reading period (sec)
      trigger_long_pulse_threshold_us_};
  const bool useStreamerImu = parameters_.imu.use && !imu_from_ros_;
  eventStreamer_.reset(new okvis::EventStreamer(
      event_sources_, estimator_->getTsGeneratorRef(), useStreamerImu,
      parameters_.camera.event_slicing_frequency, parameters_.camera.image_delay,
      event_recording_dir_, parameters_.imu, syncParams, eventStreamingParams));

  eventStreamer_->setEventsCallback(
      std::bind(&okvis::ThreadedSlam::addEvents, estimator_.get(), std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3, std::placeholders::_4));
  if (useStreamerImu) {
    // The locally streamed IMU is already on the event clock, courtesy of the hardware trigger.
    eventStreamer_->setImuCallback(
        std::bind(&okvis::ThreadedSlam::addImuMeasurement, estimator_.get(),
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    if (seInterface_) {
      eventStreamer_->setImuCallback(
          std::bind(&okvis::SubmappingInterface::realtimePredict, seInterface_.get(),
                    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    } else {
      eventStreamer_->setImuCallback(
          std::bind(&okvis::Publisher::realtimePredictAndPublish, publisher_.get(),
                    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    }
  }

  // Output publishing.
  publisher_->setBodyTransform(parameters_.imu.T_BS);
  publisher_->setOdometryPublishingRate(imu_propagated_state_publishing_rate_);
  publisher_->setupImageTopics(parameters_.nCameraSystem);

  if (isSubmapping) {
    estimator_->setOptimisedGraphCallback(
        [this](const okvis::State & state, const okvis::TrackingState & trackingState,
               std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> states,
               std::shared_ptr<const okvis::MapPointVector> landmarks) {
          publisher_->publishEstimatorUpdate(state, trackingState, states, landmarks);
          seInterface_->stateUpdateCallback(state, trackingState, states);
        });

    seInterface_->setOdometryPublishingRate(imu_propagated_state_publishing_rate_);
    seInterface_->setRealtimePublishCallback(
        std::bind(&okvis::Publisher::publishRealTimePropagation, publisher_.get(),
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
                  std::placeholders::_4, std::placeholders::_5));
    seInterface_->setSubmapCallback(
        std::bind(&okvis::Publisher::publishSubmapsAsCallback, publisher_.get(),
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    seInterface_->setAlignCallback(
        std::bind(&okvis::ThreadedSlam::addSubmapAlignmentConstraints, estimator_.get(),
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
                  std::placeholders::_4, std::placeholders::_5, std::placeholders::_6));

    const auto publishAlignment =
        [this](const okvis::Time & timestamp, const okvis::kinematics::Transformation & T_WS,
               const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> &
                   alignPointCloud,
               bool isMapFrame) {
          publisher_->publishAlignmentPointsAsCallback(timestamp, T_WS, alignPointCloud,
                                                       isMapFrame);
        };
    estimator_->setAlignmentPublishCallback(publishAlignment);
    seInterface_->setAlignmentPublishCallback(publishAlignment);

    seInterface_->start();
  } else {
    estimator_->setOptimisedGraphCallback(
        [this](const okvis::State & state, const okvis::TrackingState & trackingState,
               std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> states,
               std::shared_ptr<const okvis::MapPointVector> landmarks) {
          publisher_->publishEstimatorUpdate(state, trackingState, states, landmarks);
        });
  }

  // A live rig counts from the start of streaming, hence the anchor latched in anchorClock(). A
  // recording only carries an absolute clock if its RAW header declares t_offset_us; see below.
  if (!std::isnan(ros_to_event_offset_)) {
    LOG(INFO) << "Using the configured ROS-to-event clock offset of " << ros_to_event_offset_
              << " s.";
    applyClockOffset(ros_to_event_offset_);
  } else if (event_source_kind_ == EventSourceKind::RawFiles) {
    if (raw_has_epoch_offset_) {
      LOG(INFO) << "The recordings declare t_offset_us, so the time surfaces are reported on the "
                << "recording's absolute clock; assuming the ROS topics use the same clock. Set "
                << "'ros_to_event_offset' if not.";
    } else if (anyRosSensors) {
      // Anchoring to now() would be wrong here: a bag replayed alongside the recording carries the
      // original capture stamps, not the wall clock of this replay. There is no right guess, so
      // leave it at zero and say so.
      LOG(WARNING) << "The recordings do not declare t_offset_us, so their timestamps count from "
                   << "the start of the recording rather than an absolute clock, and the ROS "
                   << "sensors almost certainly will not line up. Set 'ros_to_event_offset' to "
                   << "t_ros - t_event for this recording.";
    } else {
      LOG(INFO) << "The recordings do not declare t_offset_us; their timestamps count from the "
                << "start of the recording. No ROS sensors are subscribed, so this does not "
                << "matter for fusion, but published stamps start near zero.";
    }
    applyClockOffset(0.0);
  } else {
    LOG(INFO) << "Live event cameras: the ROS-to-event clock offset will be anchored on the first "
              << "time surface. Set 'ros_to_event_offset' to override.";
  }

  // Setup service for proper shutdown including post-processing steps.
  service_ = node->create_service<std_srvs::srv::SetBool>(
      "shutdown",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        (void)request;
        requestShutdown();
        response->success = true;
        response->message = "Requested Shutdown. Starting offline processing.";
      },
      rmw_qos_profile_services_default,
      shutdown_callback_group_);

  // Streaming is started by the processing thread rather than here: waiting for LiDAR (see
  // waitForLidar()) would otherwise block this executor callback, and the LiDAR callback that the
  // wait is waiting for could never be delivered.
  processing_thread_ = std::thread(&AeroVisNode::processingLoop, this);
}

void AeroVisNode::anchorClock(const okvis::Time & firstEventTime) {
  // now() minus the time surface's own timestamp. The time surface was retrieved a moment ago, so
  // this carries the streaming latency as a constant bias -- it does not affect the relative timing
  // of events against a hardware-synced IMU, only the alignment to the ROS clock.
  const rclcpp::Time rosNow = now();
  const double offsetSec =
      1.0e-9 * static_cast<double>(rosNow.nanoseconds()) - firstEventTime.toSec();
  LOG(INFO) << "Anchoring the ROS clock to the event clock: first time surface at "
            << firstEventTime << " s (event clock), ROS time " << rosNow.seconds() << " s.";
  applyClockOffset(offsetSec);
}

void AeroVisNode::applyClockOffset(double offsetSec) {
  subscriber_->setClockOffset(offsetSec);
  // The estimator runs on the event clock, so the same offset has to go back on when publishing:
  // otherwise a live session -- whose event clock counts from the start of streaming -- would emit
  // odometry and tf stamped near zero.
  publisher_->setTimeOffset(offsetSec);
  clock_anchored_ = true;
}

bool AeroVisNode::waitForLidar() {
  if (!wait_for_lidar_ || subscriber_->firstLidarReceived()) {
    return true;
  }
  LOG(INFO) << "Waiting up to " << lidar_wait_timeout_ << " s for the first LiDAR message before "
            << "starting the event stream, so that the two advance together. Start the LiDAR source "
            << "now (e.g. 'ros2 bag play <bag>'). Set 'lidar_wait_timeout' to 0 to disable.";
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(
          static_cast<int64_t>(lidar_wait_timeout_ * 1000.0));
  while (rclcpp::ok() && !shutdownRequested()) {
    if (subscriber_->firstLidarReceived()) {
      LOG(INFO) << "First LiDAR message received; starting the event stream.";
      return true;
    }
    if (std::chrono::steady_clock::now() > deadline) {
      LOG(WARNING) << "No LiDAR message within " << lidar_wait_timeout_ << " s; starting the event "
                   << "stream anyway. Submapping will stay empty unless LiDAR starts flowing.";
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

void AeroVisNode::processingLoop() {
  constexpr char kProcessingThreadName[] = "aero_vis_proc";
  okvis::ros2::setCurrentThreadNameBestEffort(kProcessingThreadName);
  okvis::ros2::setCurrentThreadHighPriorityBestEffort(kProcessingThreadName);

  if (!waitForLidar()) {
    return;
  }
  if (!eventStreamer_->startStreaming()) {
    LOG(ERROR) << "Event streaming failed.";
    requestShutdown();
    return;
  }

  LOG(INFO) << "Waiting for initialization...";
  bool started = false;
  while (rclcpp::ok() && !shutdownRequested() && eventStreamer_->isStreaming()) {
    const okvis::Time t = eventStreamer_->processEventChunk();
    if (t == okvis::Time(0)) {
      // No new time surface yet.
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    if (!clock_anchored_) {
      anchorClock(t);
    }
    if (!started) {
      LOG(INFO) << "Starting to process events.";
      started = true;
    }
    estimator_->processFrame();
  }

  // The event stream ran out (or was stopped); wind the node down.
  if (rclcpp::ok() && !shutdownRequested()) {
    LOG(INFO) << "Event stream finished.";
    requestShutdown();
  }
}

bool AeroVisNode::shutdownRequested() const {
  return shtdown_.load();
}

void AeroVisNode::requestShutdown() {
  shtdown_ = true;
  if (deferred_init_timer_) {
    deferred_init_timer_->cancel();
  }
}

void AeroVisNode::shutdown() {
  if (shutdown_complete_.exchange(true)) {
    return;
  }

  requestShutdown();
  if (deferred_init_timer_) {
    deferred_init_timer_->cancel();
  }
  if (eventStreamer_) {
    eventStreamer_->stopStreaming();
  }
  if (processing_thread_.joinable()) {
    processing_thread_.join();
  }
  if (subscriber_) {
    subscriber_->shutdown();
  }

  if (estimator_) {
    if (parameters_.estimator.do_final_ba) {
      LOG(INFO) << "Final full BA...";
      estimator_->doFinalBa();
    }

    estimator_->stopThreading();
    if (seInterface_) {
      // Bounded wait: finishedIntegrating() requires at least one submap to exist, so it stays false
      // forever when nothing was ever integrated (e.g. no LiDAR arrived). setFinished() is only safe
      // in that case too, since it dereferences the most recent submap.
      constexpr auto kIntegrationTimeout = std::chrono::seconds(5);
      const auto deadline = std::chrono::steady_clock::now() + kIntegrationTimeout;
      bool finishedIntegrating = false;
      while (std::chrono::steady_clock::now() < deadline) {
        if (seInterface_->finishedIntegrating()) {
          finishedIntegrating = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (!finishedIntegrating) {
        LOG(WARNING) << "Submapping did not finish integrating within "
                     << kIntegrationTimeout.count() << " s; finalising anyway. This is expected if "
                     << "no LiDAR data ever arrived, since no submap was created.";
      }
      // Always call this: it is what releases the submapping threads, whose destructor joins them.
      seInterface_->setFinished();
    }

    estimator_->setFinalTrajectoryCsvFile(csv_path_ + "/aero-vis-final_trajectory.csv", false);
    estimator_->writeFinalTrajectoryCsv();
  }

  if (save_meshes_) {
    if (seInterface_) {
      LOG(INFO) << "Saving the submap meshes of the submapping interface";
      seInterface_->saveAllSubmapMeshes();
    } else {
      LOG(WARNING) << "Submapping is disabled; no submap meshes to save.";
    }
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(AeroVisNode)
