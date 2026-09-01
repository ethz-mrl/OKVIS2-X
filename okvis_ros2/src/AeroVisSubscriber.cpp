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
 * @file AeroVisSubscriber.cpp
 * @brief Source file for the AeroVisSubscriber class.
 * @author Yannick Burkhardt
 */

#include <okvis/ros2/AeroVisSubscriber.hpp>

#include <cmath>
#include <utility>
#include <vector>

#include <glog/logging.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <okvis/ros2/PointCloudUtilities.hpp>

namespace okvis {

namespace {
constexpr int kImuQueueSize = 1000;
constexpr int kLidarQueueSize = 100000;
constexpr int kGpsQueueSize = 100;
}  // namespace

AeroVisSubscriber::AeroVisSubscriber(std::shared_ptr<rclcpp::Node> node,
                                     okvis::ThreadedSlam* estimator,
                                     okvis::Publisher* publisher,
                                     const okvis::ViParameters& parameters,
                                     okvis::SubmappingInterface* seInterface,
                                     const Config& config)
    : node_(std::move(node)),
      estimator_(estimator),
      seInterface_(seInterface),
      publisher_(publisher),
      parameters_(parameters),
      config_(config)
{
  OKVIS_ASSERT_TRUE(Exception, node_ != nullptr, "no node handle given")
  OKVIS_ASSERT_TRUE(Exception, estimator_ != nullptr, "no estimator given")

  if (config_.subscribeImu) {
    subImu_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        "/okvis/imu0", kImuQueueSize,
        std::bind(&AeroVisSubscriber::imuCallback, this, std::placeholders::_1));
    LOG(INFO) << "Subscribing IMU on /okvis/imu0.";
  }

  if (config_.subscribeLidar) {
    subLidar_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/okvis/lidar", kLidarQueueSize,
        std::bind(&AeroVisSubscriber::lidarCallback, this, std::placeholders::_1));
    LOG(INFO) << "Subscribing LiDAR on /okvis/lidar.";
  }

  if (config_.subscribeGps) {
    OKVIS_ASSERT_TRUE(Exception, parameters_.gps.has_value(),
                      "GNSS subscription requested but no gps section in the okvis config")
    const std::string& gpsType = parameters_.gps->type;
    if (gpsType == "cartesian") {
      subGpsPose_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/okvis/gps", kGpsQueueSize,
          std::bind(&AeroVisSubscriber::gpsPoseCallback, this, std::placeholders::_1));
      LOG(INFO) << "Subscribing cartesian GNSS (PoseWithCovarianceStamped) on /okvis/gps.";
    } else if (gpsType == "geodetic" || gpsType == "geodetic-leica") {
      subNavSatFix_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
          "/okvis/gps", kGpsQueueSize,
          std::bind(&AeroVisSubscriber::navSatFixCallback, this, std::placeholders::_1));
      LOG(INFO) << "Subscribing geodetic GNSS (NavSatFix) on /okvis/gps.";
    } else {
      OKVIS_THROW(Exception, "unsupported gps type '" << gpsType
                  << "', expected cartesian | geodetic | geodetic-leica")
    }
  }
}

AeroVisSubscriber::~AeroVisSubscriber() {
  shutdown();
}

void AeroVisSubscriber::shutdown() {
  subImu_.reset();
  subLidar_.reset();
  subNavSatFix_.reset();
  subGpsPose_.reset();
  std::lock_guard<std::mutex> lock(imuBufferMutex_);
  imuBuffer_.clear();
}

void AeroVisSubscriber::setClockOffset(double offsetSec) {
  const int64_t offsetNSec = static_cast<int64_t>(std::llround(offsetSec * 1.0e9));
  clockOffsetNSec_.store(offsetNSec);
  clockOffsetKnown_.store(true);
  LOG(INFO) << "ROS-to-event clock offset set to " << offsetSec
            << " s; ROS timestamps are now mapped as t_event = t_ros - offset.";

  // Release everything that arrived before the offset was known.
  std::deque<BufferedImu> buffered;
  {
    std::lock_guard<std::mutex> lock(imuBufferMutex_);
    buffered.swap(imuBuffer_);
  }
  size_t dropped = 0;
  for (const auto& imu : buffered) {
    const int64_t nsec = static_cast<int64_t>(imu.timeStamp.toNSec()) - offsetNSec;
    if (nsec < 0) {
      ++dropped;
      continue;
    }
    okvis::Time t;
    t.fromNSec(static_cast<uint64_t>(nsec));
    forwardImu(t, imu.acc, imu.gyr);
  }
  if (!buffered.empty()) {
    LOG(INFO) << "Flushed " << (buffered.size() - dropped) << " buffered IMU measurements ("
              << dropped << " dropped as they precede the start of the event stream).";
  }
}

bool AeroVisSubscriber::toEventClock(const builtin_interfaces::msg::Time& stamp,
                                     okvis::Time& t) const {
  if (!clockOffsetKnown_.load()) {
    return false;
  }
  const int64_t rosNSec =
      static_cast<int64_t>(stamp.sec) * 1000000000L + static_cast<int64_t>(stamp.nanosec);
  const int64_t nsec = rosNSec - clockOffsetNSec_.load();
  if (nsec < 0) {
    return false;
  }
  t.fromNSec(static_cast<uint64_t>(nsec));
  return true;
}

void AeroVisSubscriber::forwardImu(const okvis::Time& t, const Eigen::Vector3d& acc,
                                   const Eigen::Vector3d& gyr) {
  estimator_->addImuMeasurement(t, acc, gyr);
  if (seInterface_) {
    seInterface_->realtimePredict(t, acc, gyr);
  } else if (publisher_) {
    publisher_->realtimePredictAndPublish(t, acc, gyr);
  }
}

void AeroVisSubscriber::imuCallback(const sensor_msgs::msg::Imu& msg) {
  const Eigen::Vector3d acc(msg.linear_acceleration.x, msg.linear_acceleration.y,
                            msg.linear_acceleration.z);
  const Eigen::Vector3d gyr(msg.angular_velocity.x, msg.angular_velocity.y,
                            msg.angular_velocity.z);

  okvis::Time t;
  if (toEventClock(msg.header.stamp, t)) {
    forwardImu(t, acc, gyr);
    return;
  }

  if (clockOffsetKnown_.load()) {
    // Offset is known, so this measurement genuinely predates the event stream.
    return;
  }

  // Hold the measurement back: the estimator needs IMU from slightly before the first time surface,
  // so these cannot simply be dropped.
  BufferedImu buffered;
  buffered.timeStamp = okvis::Time(msg.header.stamp.sec, msg.header.stamp.nanosec);
  buffered.acc = acc;
  buffered.gyr = gyr;
  std::lock_guard<std::mutex> lock(imuBufferMutex_);
  imuBuffer_.push_back(buffered);
  while (imuBuffer_.size() > config_.imuBufferLimit) {
    imuBuffer_.pop_front();
    if (!imuBufferOverflowWarned_.exchange(true)) {
      LOG(WARNING) << "More than " << config_.imuBufferLimit << " IMU measurements received before "
                   << "the event stream started; dropping the oldest ones.";
    }
  }
}

void AeroVisSubscriber::lidarCallback(const sensor_msgs::msg::PointCloud2& msg) {
  // Record that the stream is alive before any of the paths below discard the message.
  firstLidarReceived_.store(true);
  if (!clockOffsetKnown_.load()) {
    if (!droppedBeforeAnchorWarned_.exchange(true)) {
      LOG(WARNING) << "Dropping LiDAR/GNSS measurements until the event stream provides a clock "
                   << "anchor.";
    }
    return;
  }

  // Check which type of LiDAR point cloud this is.
  const bool isBlk = okvis::pointcloud_ros::has_field(msg, "stamp_high")
      && okvis::pointcloud_ros::has_field(msg, "stamp_low");
  const bool isHesai = okvis::pointcloud_ros::has_field(msg, "timestamp");

  if (!(isBlk || isHesai)) {  // Default: one header timestamp for the whole cloud.
    okvis::Time t;
    if (!toEventClock(msg.header.stamp, t)) {
      return;
    }

    pcl::PCLPointCloud2 pclPc2;
    pcl_conversions::toPCL(msg, pclPc2);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromPCLPointCloud2(pclPc2, *cloud);
    Eigen::Vector3d ray;
    for (const auto& point : *cloud) {
      ray << point.x, point.y, point.z;
      if (seInterface_ && !seInterface_->addLidarMeasurement(t, ray)) {
        LOG(WARNING) << "Dropped last lidar measurement from SubmappingInterface.";
      }
      estimator_->addLidarMeasurement(t, ray);
    }
    return;
  }

  std::vector<okvis::Time, Eigen::aligned_allocator<okvis::Time>> timestamps;
  std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> rays;
  if (isHesai) {
    okvis::pointcloud_ros::hesai_lidar2points(msg, timestamps, rays);
  } else {
    okvis::pointcloud_ros::blk_lidar2points(msg, timestamps, rays);
  }

  // The point-wise stamps are on the ROS clock too, so they need the same shift.
  const int64_t offsetNSec = clockOffsetNSec_.load();
  for (size_t i = 0; i < timestamps.size(); ++i) {
    const int64_t nsec = static_cast<int64_t>(timestamps[i].toNSec()) - offsetNSec;
    if (nsec < 0) {
      continue;
    }
    okvis::Time t;
    t.fromNSec(static_cast<uint64_t>(nsec));
    if (seInterface_ && !seInterface_->addLidarMeasurement(t, rays[i])) {
      LOG(WARNING) << "Dropped last lidar measurement from SubmappingInterface.";
    }
    estimator_->addLidarMeasurement(t, rays[i]);
  }
}

void AeroVisSubscriber::navSatFixCallback(const sensor_msgs::msg::NavSatFix& msg) {
  okvis::Time t;
  if (!toEventClock(msg.header.stamp, t)) {
    if (!clockOffsetKnown_.load() && !droppedBeforeAnchorWarned_.exchange(true)) {
      LOG(WARNING) << "Dropping LiDAR/GNSS measurements until the event stream provides a clock "
                   << "anchor.";
    }
    return;
  }
  if (msg.status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
    return;
  }

  // ThreadedSlam expects 1-sigma accuracies in metres; NavSatFix carries an ENU covariance.
  const double hAcc = std::sqrt(std::max(0.0, msg.position_covariance[0])
                                + std::max(0.0, msg.position_covariance[4]));
  const double vAcc = std::sqrt(std::max(0.0, msg.position_covariance[8]));
  estimator_->addGeodeticGpsMeasurement(t, msg.latitude, msg.longitude, msg.altitude, hAcc, vAcc);
}

void AeroVisSubscriber::gpsPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped& msg) {
  okvis::Time t;
  if (!toEventClock(msg.header.stamp, t)) {
    if (!clockOffsetKnown_.load() && !droppedBeforeAnchorWarned_.exchange(true)) {
      LOG(WARNING) << "Dropping LiDAR/GNSS measurements until the event stream provides a clock "
                   << "anchor.";
    }
    return;
  }

  const Eigen::Vector3d pos(msg.pose.pose.position.x, msg.pose.pose.position.y,
                            msg.pose.pose.position.z);
  // ThreadedSlam expects per-axis 1-sigma errors; take them from the covariance diagonal.
  const Eigen::Vector3d err(std::sqrt(std::max(0.0, msg.pose.covariance[0])),
                            std::sqrt(std::max(0.0, msg.pose.covariance[7])),
                            std::sqrt(std::max(0.0, msg.pose.covariance[14])));
  estimator_->addGpsMeasurement(t, pos, err);
}

}  // namespace okvis
