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
 * @file XDatasetReader.hpp
 * @author Leonard Diederich
 */

#pragma once

#include <atomic>
#include <fstream>
#include <optional>
#include <set>
#include <thread>
#include <variant>
#include <filesystem>

#include <glog/logging.h>

#include <okvis/FrameTypedefs.hpp>
#include <okvis/Measurements.hpp>
#include <okvis/Parameters.hpp>
#include <okvis/ViSensorBase.hpp>
#include <okvis/assert_macros.hpp>

namespace okvis {

/**
 * @brief Reader class acting like a VI sensor.
 *
 * XDatasetReader streams image (gray, RGB, depth), IMU, lidar and GPS data from their respective sources to their
 * corresponding callbacks in ascending order of their timestamps. The cameras listed in
 * camera_parameters.sync_cameras are synchronized using a sync buffer and delivered together in a single callback
 * invocation; this set must contain all cameras used for SLAM. Frames of all other cameras are delivered individually.
 *
 * The estimator only processes a frame once the IMU covers it by imuTemporalOverlap and blocks the reader until then,
 * so the IMU is streamed up to frame + imu_lookahead first, across IMU dropouts if need be.
 *
 * @warning Make sure to use this in combination with synchronous processing, as there is no throttling of the reading
 * process.
 */
class XDatasetReader : public DatasetReaderBase {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

  /// @brief Disallow default construction.
  XDatasetReader() = delete;

  /// @brief Construct pointing to dataset.
  /// @param path The absolute or relative path to the dataset.
  /// @param deltaT Duration [s] to skip in the beginning.
  /// @param parameters ViParameters in the OKVIS2
  /// @param useLidar flag if Lidar is used
  XDatasetReader(const std::filesystem::path& path, const Duration& deltaT = Duration(0.0),
                 ViParameters parameters = ViParameters(), bool use_lidar = false, bool use_stereo_network = false,
                 bool use_depth = false, bool use_rgb = false);

  /// @brief Destructor: stops streaming.
  virtual ~XDatasetReader();

  /// @brief Starts reading the dataset.
  /// @return True, if successful
  virtual bool startStreaming() final;

  /// @brief Stops reading the dataset.
  /// @return True, if successful
  virtual bool stopStreaming() final;

  /// @brief Check if currently reading the dataset.
  /// @return True, if reading.
  virtual bool isStreaming() final;

  /// @brief Get the completion fraction read already.
  /// @return Fraction read already.
  virtual double completion() const final;

  /// \brief Add Callback for receiving LiDAR measurements. // ToDo: maybe better to generalize ViSensorBase
  using LidarCallback = std::function<bool(const okvis::Time&, const Eigen::Vector3d&)>;

  /// \brief Add Callback for images in network.
  using NetworkCallback = std::function<bool(const std::map<size_t, std::pair<okvis::Time, cv::Mat>>&,
                                             const std::map<size_t, std::pair<okvis::Time, cv::Mat>>&)>;
  /// @brief Set the LiDAR callback
  /// @param lidarCallback The LiDAR callback to register.
  virtual void setLidarCallback(const LidarCallback& lidarCallback) final { lidar_callback_ = lidarCallback; }

  /// @brief Set the stereo callback for stereo network
  void setImagesNetworkCallback(const NetworkCallback& imagesNetworkCallback) {
    images_network_callback_ = imagesNetworkCallback;
  }

 private:
  /// @brief Main processing loop.
  void processing();
  std::thread processing_thread_; /**< Thread running processing loop. */

  std::filesystem::path path_; /**< Dataset path */

  std::atomic_bool streaming_{false};         /**< Are we streaming? */
  std::atomic_int counter_processed_imgs_{0}; /**< Number of images read yet */
  size_t num_imgs_{0};                        /**< Total number of images to read */

  Duration delta_t_; /**< starting delay: no data is being streamed before this. */
  static constexpr double image_delay_s_ = 1.0; /**< additional starting delay [s] for images */

  std::ifstream imu_file_;   /**< Imu csv file. */
  std::ifstream gps_file_;   /**< Gps csv file. */
  std::ifstream lidar_file_; /**< LiDAR csv file */

  std::atomic_bool gps_flag_;     /**< Flag specifying if gps data is available / used. */
  std::atomic_bool lidar_flag_;   /**< Flag if lidar is used */
  std::atomic_bool network_flag_; /**< Flag if depth (from stereo network) is used */
  std::atomic_bool depth_flag_;   /**< Flag if depth (from RGBD) is used */
  std::atomic_bool rgb_flag_;     /**< Flag specifying if RGB data is used */
  std::atomic_bool imu_flag_;     /**< Flag specifying if imu data is used */

  std::string gps_data_type_; /**< GPS data type: "cartesian" | "geodetic" | "geodetic-leica" */

  LidarCallback lidar_callback_;            /**< The registered lidar callback. */
  NetworkCallback images_network_callback_; /**< Stereo image callback for network */

  std::vector<std::vector<std::pair<std::string, std::string>>>
      all_image_names_;                                              /**< the times and names of all images by camera */
  std::vector<std::pair<std::string, std::string>> all_depth_names_; /**< the times and names of all depth images */

  using CamIdx = uint8_t;

  CamIdx num_cams_ = std::numeric_limits<CamIdx>::max();      /**< number of cameras */
  CamIdx depth_cam_idx_ = std::numeric_limits<CamIdx>::max(); /**< camera index of depth camera */
  CamIdx rgb_cam_idx_ = std::numeric_limits<CamIdx>::max();   /**< camera index of RGB camera */
  std::set<CamIdx> sync_cams_;                                /**< set of camera indices that need to be synced */

  template <class DataType>
  struct Timestamped {
    okvis::Time timestamp;
    DataType data;
  };

  struct ImageData {
    cv::Mat img;
  };
  using DepthData = ImageData;

  struct ImuData {
    Eigen::Vector3d acc;
    Eigen::Vector3d gyr;
  };

  struct LidarData {
    Eigen::Vector3d pt;
  };

  struct GpsCartesianData {
    Eigen::Vector3d pos;
    Eigen::Vector3d err;
  };

  struct GpsGeodeticData {
    double lat;
    double lon;
    double alt;
    double hErr;
    double vErr;
  };

  std::vector<Timestamped<ImageData>> next_image_data_{}; /**< next image data to stream per camera */
  Timestamped<DepthData> next_depth_data_{};              /**< next depth data to stream */
  Timestamped<ImuData> next_imu_data_{};                  /**< next IMU data to stream */
  Timestamped<LidarData> next_lidar_data_{};              /**< next lidar data to stream */
  Timestamped<std::variant<GpsCartesianData, GpsGeodeticData>> next_gps_data_{}; /**< next GPS data to stream */

  std::optional<Timestamped<DepthData>>
      last_depth_data_{}; /**< last streamed depth data (needed for image and network callback) */
  std::vector<Timestamped<DepthData>>
      depth_data_buffer_{}; /**< buffer for last streamed depth data (needed for synchronization with RGB) */

  okvis::Time first_timestamp_{okvis::TIME_MAX};                /**< timestamp of the first data being streamed */
  decltype(all_depth_names_)::const_iterator depth_iterator_{}; /**< iterator over depth data */
  std::vector<decltype(all_image_names_)::value_type::const_iterator>
      image_iterators_{}; /**< iterators over image data by camera */

  okvis::Duration imu_lookahead_{0.0}; /**< duration the IMU has to cover a frame before it is delivered */
  okvis::Time last_imu_timestamp_{};   /**< timestamp of the IMU measurement streamed last */

  CamIdx findDepthCamIdx(const ViParameters&);
  CamIdx findRgbCamIdx(const ViParameters&);

  bool abortStreaming();

  bool readNextImageData(CamIdx);
  bool readNextDepthData();
  bool readNextImuData();
  bool readNextLidarData();
  bool readNextGpsCartesianData();
  bool readNextGpsGeodeticData();
  bool readNextGpsData();

  bool initNextData();

  /**
   * @brief Get next timestamp
   *
   * Compares the timestamps of all next data items across all modalities. Returns the smallest one.
   */
  okvis::Time getNextTimestamp();

  const okvis::Duration sync_tolerance_; /**< maximum allowed time difference between frames that need to be synced */
  std::map<CamIdx, Timestamped<ImageData>> sync_buffer_{}; /**< temporary storage for frames that need to be synced */
  void addToSyncBuffer(CamIdx);
  bool isSyncBufferComplete();
  void processSyncBuffer();
  void processDepthBuffer();

  void processNextImageData(CamIdx);
  void processNextDepthData();
  void processNextImuData();
  void processNextLidarData();
  void processNextGpsData();
};

}  // namespace okvis
