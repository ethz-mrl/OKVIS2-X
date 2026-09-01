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
 * @author Yannick Burkhardt
 */

#pragma once

#include <atomic>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <thread>
#include <variant>
#include <filesystem>

#include <glog/logging.h>

#ifdef OKVIS_HAVE_SUPEREVENT
#include <superevent/superevent.hpp>
#include <superevent/event_loaders.hpp>
#endif

#include <okvis/FrameTypedefs.hpp>
#include <okvis/Measurements.hpp>
#include <okvis/Parameters.hpp>
#include <okvis/ViSensorBase.hpp>
#include <okvis/assert_macros.hpp>

namespace okvis {

/**
 * @brief Reader class acting like a VI sensor.
 *
 * XDatasetReader streams image (gray, RGB, depth), event, IMU, lidar and GPS data from their respective sources to
 * their corresponding callbacks in ascending order of their timestamps. The cameras listed in
 * camera_parameters.sync_cameras are synchronized using a sync buffer and delivered together in a single callback
 * invocation; this set must contain all frame cameras used for SLAM. Frames of all other cameras are delivered
 * individually.
 *
 * The estimator only processes a frame once the IMU covers it by imuTemporalOverlap and blocks the reader until then,
 * so the IMU is streamed up to frame + imu_lookahead first, across IMU dropouts if need be.
 * Since the estimator only processes a slice once the IMU covers it by imuTemporalOverlap, while the reader cannot
 * stream any IMU afterwards (the next batchUpdate() blocks until the frontend consumed the previous time surface), the
 * IMU is streamed up to slice + imu_lookahead before a slice is delivered, across IMU dropouts if need be.
 *
 * Event cameras (nCameraSystem.cameraType(i).isEvent) are read through the superevent event loaders instead of a
 * cam<i>/data.csv, and are sliced at camera_parameters.event_slicing_frequency. Event cameras that are not used for
 * SLAM (slam_use: none) are not read at all, since the estimator would discard their slices: at every slice time all events up to
 * that time are fed to the time surface generator and the events callback is invoked. Event cameras are always
 * synchronised with each other; frames of synchronised frame cameras falling into a slice interval are delivered
 * together with that slice, i.e. through the events callback as well.
 *
 * @warning Make sure to use this in combination with synchronous processing, as there is no throttling of the reading
 * process.
 */
class XDatasetReader : public DatasetReaderBase {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

#ifdef OKVIS_HAVE_SUPEREVENT
  /// @brief The time surface generator events are fed into.
  using TsGenerator = superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>;
#endif

  /// @brief Disallow default construction.
  XDatasetReader() = delete;

  /// @brief Construct pointing to dataset.
  /// @param path The absolute or relative path to the dataset.
  /// @param deltaT Duration [s] to skip in the beginning.
  /// @param parameters ViParameters in the OKVIS2
  /// @param useLidar flag if Lidar is used
  /// @param ts_generator The time surface generator events are fed into; required if event cameras are configured.
  XDatasetReader(const std::filesystem::path& path, const Duration& deltaT = Duration(0.0),
                 ViParameters parameters = ViParameters(), bool use_lidar = false, bool use_stereo_network = false,
                 bool use_depth = false, bool use_rgb = false
#ifdef OKVIS_HAVE_SUPEREVENT
                 , TsGenerator* ts_generator = nullptr
#endif
  );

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

  char imu_delimiter_{','};   /**< Field delimiter of the IMU file, auto-detected from the first data line. */
  char gps_delimiter_{','};   /**< Field delimiter of the GPS file, auto-detected from the first data line. */
  char lidar_delimiter_{','}; /**< Field delimiter of the LiDAR file, auto-detected from the first data line. */

  int64_t imu_t2ns_factor_{1L};       /**< Factor converting IMU file timestamps to nanoseconds. */
  okvis::Time imu_first_timestamp_{}; /**< Timestamp of the first IMU measurement in the dataset. */
  int64_t imu_reference_ns_{0L};      /**< Latest known timestamp [ns] of another modality, to infer the IMU unit. */

  std::atomic_bool gps_flag_;     /**< Flag specifying if gps data is available / used. */
  std::atomic_bool lidar_flag_;   /**< Flag if lidar is used */
  std::atomic_bool network_flag_; /**< Flag if depth (from stereo network) is used */
  std::atomic_bool depth_flag_;   /**< Flag if depth (from RGBD) is used */
  std::atomic_bool rgb_flag_;     /**< Flag specifying if RGB data is used */
  std::atomic_bool imu_flag_;     /**< Flag specifying if imu data is used */
  std::atomic_bool event_flag_;   /**< Flag specifying if event data is used */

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
  std::set<CamIdx> sync_cams_;   /**< set of frame camera indices that need to be synced */
  std::set<CamIdx> event_cams_;      /**< set of all event camera indices; these have no cam<i>/data.csv */
  std::set<CamIdx> used_event_cams_; /**< the event cameras used for SLAM, i.e. the ones being streamed */

  /// @brief Whether the camera provides frames read from cam<i>/data.csv (as opposed to events).
  bool isFrameCam(CamIdx cam_idx) const { return event_cams_.count(cam_idx) == 0; }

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

  /// @brief Tag of the timer measuring the event reading; registered before the processing thread starts, since
  /// registering a timer concurrently with the timing output is not thread safe.
  static constexpr const char* event_reading_timer_tag_ = "0.1 Event reading";

  okvis::Duration imu_lookahead_{0.0}; /**< duration the IMU has to cover a frame or event slice before it is delivered */
  okvis::Time last_imu_timestamp_{};   /**< timestamp of the IMU measurement streamed last */

  double event_slicing_frequency_{0.0};   /**< rate [Hz] at which the event stream is sliced */
  int64_t event_slice_increment_us_{0L};  /**< duration [us] between two event slices */
  int64_t next_event_slice_us_{0L};       /**< time [us] of the next event slice to stream */
  int64_t event_start_time_us_{0L};       /**< time [us] of the first event slice */
  int64_t event_end_time_us_{0L};         /**< time [us] the event streams end (0 if unknown) */
  std::map<CamIdx, Timestamped<ImageData>>
      pending_frames_{}; /**< synced frames waiting to be streamed with the next event slice */

#ifdef OKVIS_HAVE_SUPEREVENT
  TsGenerator* ts_generator_{nullptr}; /**< the time surface generator events are fed into (not owned) */
  /// @brief Reader of all event cameras' streams; hands out one chunk per camera in the order of used_event_cams_,
  /// which is the batch order the time surface generator expects.
  std::unique_ptr<superevent::MultiCamEventLoader> event_loader_;
#endif

  /// @brief Information about an opened csv file.
  struct CsvInfo {
    size_t num_data_lines{0};      /**< number of lines holding data (i.e. excluding the header) */
    char delimiter{','};           /**< the field delimiter used */
    double first_timestamp{0.0};   /**< first field of the first data line */
    double last_timestamp{0.0};    /**< first field of the last data line */
  };

  /**
   * @brief Open a csv file and position it at its first data line.
   *
   * Skips an arbitrary number of leading header lines (i.e. lines not starting with a digit) and detects the field
   * delimiter (',' or ' ') from the first data line.
   */
  CsvInfo openCsvFile(const std::filesystem::path& file_path, std::ifstream& file) const;

  /**
   * @brief Infer the factor converting the IMU file's timestamps into nanoseconds.
   *
   * The unit is inferred from the magnitude ratio between an IMU timestamp and a reference timestamp [ns] of another
   * modality. Falls back to nanoseconds if no reference is available.
   */
  int64_t inferImuT2NsFactor(double imu_timestamp, int64_t reference_ns) const;

  /// @brief Convert a timestamp field of the IMU file into nanoseconds.
  uint64_t imuTimestampToNSec(const std::string& field) const {
    if (imu_t2ns_factor_ == 1L) {
      return static_cast<uint64_t>(std::stoll(field));  // avoid the precision loss of a floating point conversion
    }
    return static_cast<uint64_t>(std::stold(field) * static_cast<long double>(imu_t2ns_factor_));
  }

  CamIdx findDepthCamIdx(const ViParameters&);
  CamIdx findRgbCamIdx(const ViParameters&);

  bool abortStreaming();

  bool openImuFile();
  bool openGpsFile();
  bool openLidarFile();
  bool openDepthFiles();
  bool openImageFiles();
  bool openEventStreams();

  bool readNextImageData(CamIdx);
  bool readNextDepthData();
  bool readNextImuData();
  bool readNextLidarData();
  bool readNextGpsCartesianData();
  bool readNextGpsGeodeticData();
  bool readNextGpsData();

  bool initNextData();

  /// @brief Timestamp of the next event slice.
  okvis::Time nextEventSliceTimestamp() const;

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

  /**
   * @brief Feed all events up to the next slice time to the time surface generator and stream the slice.
   *
   * Frames of synchronised frame cameras buffered in pending_frames_ are streamed along with the slice.
   * @return False, if an event stream is depleted (streaming aborted).
   */
  bool processNextEventSlice();
};

}  // namespace okvis
