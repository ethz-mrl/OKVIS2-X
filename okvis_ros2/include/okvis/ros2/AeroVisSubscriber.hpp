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
 * @file AeroVisSubscriber.hpp
 * @brief Header file for the AeroVisSubscriber class.
 * @author Yannick Burkhardt
 */

#ifndef INCLUDE_OKVIS_ROS2_AEROVISSUBSCRIBER_HPP_
#define INCLUDE_OKVIS_ROS2_AEROVISSUBSCRIBER_HPP_

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <Eigen/Core>
#include <Eigen/StdVector>

#include <okvis/SubmappingInterface.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/Time.hpp>
#include <okvis/ViParametersReader.hpp>
#include <okvis/assert_macros.hpp>
#include <okvis/ros2/Publisher.hpp>

/// \brief okvis Main namespace of this package.
namespace okvis {

/**
 * @brief Subscribes the sensors of an AERO-VIS rig that are *not* streamed locally, i.e. everything
 *        except the event cameras themselves, and forwards them to the estimator.
 *
 * The event cameras are driven by okvis::EventStreamer, which timestamps the time surfaces on the
 * event clock: microseconds since the start of the recording for a live rig, and the recording's
 * absolute clock for a .raw file (EventStreamer calls TSGenerator::setEpochOffsetsMicrosec() with
 * the offset from the raw header). ROS messages, in contrast, carry ROS-clock stamps. This class
 * therefore maps every incoming stamp into the event clock by subtracting a single offset,
 *
 *     t_event = t_ros - offset,
 *
 * which the owner sets once via setClockOffset(). Messages arriving before the offset is known are
 * buffered (IMU) or dropped (LiDAR, GNSS), see the individual callbacks.
 *
 * @note Unlike okvis::Subscriber this class subscribes no image topics at all, and consequently has
 *       no frame synchronisation: every measurement is forwarded as soon as it is converted.
 */
class AeroVisSubscriber
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

  /// @brief Which topics to subscribe.
  struct Config {
    bool subscribeImu = false;    ///< Subscribe sensor_msgs/Imu on imu0.
    bool subscribeLidar = false;  ///< Subscribe sensor_msgs/PointCloud2 on lidar.
    bool subscribeGps = false;    ///< Subscribe GNSS, message type depends on GpsParameters::type.
    /// @brief Maximum number of IMU measurements held back while the clock offset is still unknown.
    size_t imuBufferLimit = 4000;
  };

  /**
   * @brief Constructor. Subscribes whatever @p config asks for.
   * @param node The ROS node.
   * @param estimator The estimator to forward measurements to. The concrete type is needed
   *        because the GNSS entry points are declared on ThreadedSlam rather than on ViInterface.
   * @param publisher Publisher used for real-time IMU propagation, may be nullptr.
   * @param parameters Parameters for the ViInterface.
   * @param seInterface The supereight interface, or nullptr if submapping is disabled.
   * @param config Which topics to subscribe.
   */
  AeroVisSubscriber(std::shared_ptr<rclcpp::Node> node, okvis::ThreadedSlam* estimator,
                    okvis::Publisher* publisher, const okvis::ViParameters& parameters,
                    okvis::SubmappingInterface* seInterface, const Config& config);

  /// @brief Destructor, calls shutdown().
  ~AeroVisSubscriber();

  /**
   * @brief Set the offset between the ROS clock and the event clock and release everything buffered
   *        so far. Until this is called, incoming measurements cannot be timestamped.
   * @param offsetSec t_ros - t_event, in seconds.
   */
  void setClockOffset(double offsetSec);

  /// @brief Has setClockOffset() been called yet?
  bool clockOffsetKnown() const {
    return clockOffsetKnown_.load();
  }

  /// @brief Has at least one LiDAR message arrived? Set even for messages that are then discarded,
  ///        so it reports the stream being alive rather than the data being usable.
  bool firstLidarReceived() const {
    return firstLidarReceived_.load();
  }

  /// @brief Stop all callbacks.
  void shutdown();

 protected:
  /// @name ROS callbacks
  /// @{

  /// @brief The IMU callback. Buffers while the clock offset is unknown.
  void imuCallback(const sensor_msgs::msg::Imu& msg);

  /// @brief The LiDAR callback, forwarding one ray per point.
  void lidarCallback(const sensor_msgs::msg::PointCloud2& msg);

  /// @brief The geodetic GNSS callback, for GpsParameters::type "geodetic" and "geodetic-leica".
  void navSatFixCallback(const sensor_msgs::msg::NavSatFix& msg);

  /// @brief The cartesian GNSS callback, for GpsParameters::type "cartesian".
  void gpsPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped& msg);

  /// @}

  /// @brief One buffered IMU measurement, held back until the clock offset is known.
  struct BufferedImu {
    okvis::Time timeStamp;     ///< Stamp on the ROS clock, converted on flush.
    Eigen::Vector3d acc;       ///< Linear acceleration [m/s^2].
    Eigen::Vector3d gyr;       ///< Angular velocity [rad/s].
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  /**
   * @brief Convert a ROS stamp into the event clock.
   * @param[in] stamp The message header stamp.
   * @param[out] t The same instant on the event clock.
   * @return False if the offset is unknown, or if the result would be negative.
   */
  bool toEventClock(const builtin_interfaces::msg::Time& stamp, okvis::Time& t) const;

  /// @brief Forward one IMU measurement, already on the event clock.
  void forwardImu(const okvis::Time& t, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyr);

  std::shared_ptr<rclcpp::Node> node_;  ///< The node handle.
  okvis::ThreadedSlam* estimator_ = nullptr;            ///< The estimator.
  okvis::SubmappingInterface* seInterface_ = nullptr;   ///< The interface with SuperEight2.
  okvis::Publisher* publisher_ = nullptr;               ///< Publisher for IMU propagation.
  okvis::ViParameters parameters_;                      ///< The parameters and settings.
  Config config_;                                       ///< What was subscribed.

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subLidar_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subNavSatFix_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr subGpsPose_;

  std::atomic_bool clockOffsetKnown_{false};  ///< Set by setClockOffset().
  std::atomic<int64_t> clockOffsetNSec_{0};   ///< t_ros - t_event, in nanoseconds.

  std::mutex imuBufferMutex_;                       ///< Guards imuBuffer_.
  std::deque<BufferedImu> imuBuffer_;               ///< IMU held back until the offset is known.
  std::atomic_bool imuBufferOverflowWarned_{false}; ///< Warn about a full buffer only once.
  std::atomic_bool droppedBeforeAnchorWarned_{false}; ///< Warn about pre-anchor drops only once.
  std::atomic_bool firstLidarReceived_{false};       ///< Set by the first LiDAR message, see above.
};

}  // namespace okvis

#endif  // INCLUDE_OKVIS_ROS2_AEROVISSUBSCRIBER_HPP_
