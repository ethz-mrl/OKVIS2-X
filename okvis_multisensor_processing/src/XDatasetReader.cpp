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
 * @file XDatasetReader.cpp
 * @author Leonard Diederich
 */

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <okvis/ViInterface.hpp>
#include <okvis/XDatasetReader.hpp>
#include <okvis/timing/Timer.hpp>

#include <algorithm>
#include <chrono>
#include <string>
#include <variant>

namespace okvis {

XDatasetReader::XDatasetReader(const std::filesystem::path& path, const Duration& deltaT, ViParameters parameters, bool use_lidar,
                               bool use_stereo_network, bool use_depth, bool use_rgb
#ifdef OKVIS_HAVE_SUPEREVENT
                               , TsGenerator* ts_generator
#endif
                               )
    : path_(path),
      delta_t_(deltaT),
      lidar_flag_(use_lidar),
      network_flag_(use_stereo_network),
      depth_flag_(use_depth),
      rgb_flag_(use_rgb),
      imu_flag_(parameters.imu.use),
      num_cams_{static_cast<CamIdx>(parameters.nCameraSystem.numCameras())},
      next_image_data_{num_cams_},
      image_iterators_{num_cams_},
#ifdef OKVIS_HAVE_SUPEREVENT
      ts_generator_{ts_generator},
#endif
      sync_tolerance_{parameters.camera.timestamp_tolerance} {
  if (parameters.gps) {
    gps_flag_ = true;
    gps_data_type_ = (*parameters.gps).type;
    OKVIS_ASSERT_TRUE(
        Exception, gps_data_type_ == "cartesian" || gps_data_type_ == "geodetic" || gps_data_type_ == "geodetic-leica",
        "Unknown GPS data type specified")
  } else {
    gps_flag_ = false;
  }

  depth_cam_idx_ = findDepthCamIdx(parameters);
  rgb_cam_idx_ = findRgbCamIdx(parameters);

  if (network_flag_ && rgb_flag_ && depth_flag_ &&
      !(rgb_cam_idx_ == depth_cam_idx_ || (parameters.camera.sync_cameras.count(rgb_cam_idx_) > 0 &&
                                           parameters.camera.sync_cameras.count(depth_cam_idx_) > 0))) {
    LOG(WARNING) << "RGB camera " << rgb_cam_idx_ << " and depth camera " << depth_cam_idx_
                 << " are not synced. This might cause mapping issues.";
  }

  for (CamIdx cam_idx = 0; cam_idx < num_cams_; cam_idx++) {
    if (!parameters.nCameraSystem.cameraType(cam_idx).isEvent) continue;
    event_cams_.insert(cam_idx);
    if (parameters.nCameraSystem.cameraType(cam_idx).isUsed) {
      used_event_cams_.insert(cam_idx);
    } else {
      // the estimator discards slices of unused cameras, which would leave the time surface generator frozen
      LOG(INFO) << "Event camera " << static_cast<uint32_t>(cam_idx)
                << " is not used for SLAM, its events will not be read";
    }
  }

  for (const size_t cam_idx : parameters.camera.sync_cameras) {
    OKVIS_ASSERT_TRUE(Exception, cam_idx < num_cams_,
                      "camera_parameters.sync_cameras contains camera index "
                          << cam_idx << " but only " << static_cast<uint32_t>(num_cams_) << " cameras are configured")
    if (isFrameCam(static_cast<CamIdx>(cam_idx))) {
      // event cameras are synchronised through the event slices rather than the frame sync buffer
      sync_cams_.insert(static_cast<CamIdx>(cam_idx));
    }
  }
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; cam_idx++) {
    if (parameters.nCameraSystem.cameraType(cam_idx).isUsed && isFrameCam(cam_idx)) {
      // all frame cameras used for SLAM need to be synced
      OKVIS_ASSERT_TRUE(Exception, sync_cams_.count(cam_idx) > 0,
                        "camera " << static_cast<uint32_t>(cam_idx)
                                  << " is used for SLAM but missing from camera_parameters.sync_cameras")
    }
  }

  if (imu_flag_) {
    // The estimator only processes a frame once the IMU covers its (delay corrected) timestamp by
    // imuTemporalOverlap, so the reader streams the IMU that far ahead before delivering one.
    imu_lookahead_ = okvis::Duration(std::max(0.0, okvis::imuTemporalOverlap - parameters.camera.image_delay));
  }

  event_flag_ = !used_event_cams_.empty();
  if (event_flag_) {
#ifdef OKVIS_HAVE_SUPEREVENT
    OKVIS_ASSERT_TRUE(Exception, ts_generator_,
                      "event cameras are configured, but no time surface generator was passed to the reader")
    event_slicing_frequency_ = parameters.camera.event_slicing_frequency;
    OKVIS_ASSERT_TRUE(Exception, event_slicing_frequency_ > 0.0,
                      "event cameras are configured, but camera_parameters.event_slicing_frequency is "
                          << event_slicing_frequency_)
    event_slice_increment_us_ = static_cast<int64_t>(1e6 / event_slicing_frequency_);
    // The estimator only processes a slice once the IMU covers it by imuTemporalOverlap; the reader streams the IMU
    // that far ahead of a slice before delivering it, since it cannot stream any IMU while waiting for the slice to be
    // consumed: the next batchUpdate() blocks until the frontend has consumed the previous time surface.
    okvis::imuTemporalOverlap = 2.0 / event_slicing_frequency_;
    if (imu_flag_) {
      imu_lookahead_ = okvis::Duration(okvis::imuTemporalOverlap);
    }
#else
    OKVIS_THROW(Exception,
                "event cameras are configured, but okvis was built without event support "
                "(re-configure with -DBUILD_EVENT_SUPPORT=ON)")
#endif
  }
}

XDatasetReader::~XDatasetReader() { stopStreaming(); }

bool XDatasetReader::isStreaming() { return streaming_; }

double XDatasetReader::completion() const {
  if (streaming_) {
    if (event_flag_) {
      if (event_end_time_us_ <= event_start_time_us_) {
        return 0.0;  // total duration unknown (e.g. for .raw recordings)
      }
      return double(next_event_slice_us_ - event_start_time_us_) / double(event_end_time_us_ - event_start_time_us_);
    }
    if (num_imgs_ > 0) {
      return double(counter_processed_imgs_) / double(num_imgs_);
    }
  }
  return 0.0;
}

XDatasetReader::CsvInfo XDatasetReader::openCsvFile(const std::filesystem::path& file_path,
                                                   std::ifstream& file) const {
  file.open(file_path);
  OKVIS_ASSERT_TRUE(Exception, file.good(), "no file found at " << file_path)

  // count the header lines (not starting with a digit) and the data lines
  CsvInfo info{};
  size_t num_header_lines = 0;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    if (!std::isdigit(static_cast<unsigned char>(line[0]))) {
      OKVIS_ASSERT_TRUE(Exception, info.num_data_lines == 0,
                        "error reading " << file_path << ": line " << (num_header_lines + info.num_data_lines + 1)
                                         << " does not start with a number:\n"
                                         << line)
      ++num_header_lines;
      continue;
    }
    if (info.num_data_lines == 0) {
      info.delimiter = (line.find(',') != std::string::npos) ? ',' : ' ';
      info.first_timestamp = std::stod(line.substr(0, line.find(info.delimiter)));
    }
    info.last_timestamp = std::stod(line.substr(0, line.find(info.delimiter)));
    ++info.num_data_lines;
  }

  // set reading position to the first data line
  file.clear();
  file.seekg(0, std::ios::beg);
  for (size_t i = 0; i < num_header_lines; ++i) {
    std::getline(file, line);
  }

  return info;
}

int64_t XDatasetReader::inferImuT2NsFactor(double imu_timestamp, int64_t reference_ns) const {
  if (reference_ns <= 0 || imu_timestamp <= 0.0) {
    if (!raw_event_cams_.empty()) {
      // .raw recordings don't reveal their end time upfront, so there is nothing to compare against
      LOG(INFO) << "Raw event camera dataset(s) present: assuming IMU timestamps are in microseconds.";
      return 1'000L;
    }
    LOG(INFO) << "No reference timestamp available: assuming IMU timestamps are in nanoseconds.";
    return 1L;
  }

  const std::map<int64_t, std::string> candidates{
      {1'000'000'000L, "seconds"}, {1'000'000L, "milliseconds"}, {1'000L, "microseconds"}, {1L, "nanoseconds"}};
  for (const auto& candidate : candidates) {
    const double ratio = static_cast<double>(reference_ns) / (imu_timestamp * static_cast<double>(candidate.first));
    if (ratio < 2.0 && ratio > 0.5) {
      LOG(INFO) << "Inferred IMU timestamp unit as " << candidate.second << ".";
      return candidate.first;
    }
  }
  OKVIS_THROW(Exception, "Could not infer the IMU timestamp unit: IMU timestamp is "
                             << imu_timestamp << ", reference timestamp is " << reference_ns << " ns.")
  return 1L;
}

bool XDatasetReader::openImuFile() {
  const auto imu_path = path_ / "imu0/data.csv";
  const CsvInfo info = openCsvFile(imu_path, imu_file_);
  if (info.num_data_lines == 0) {
    LOG(ERROR) << "no imu messages present in " << imu_path;
    return false;
  }
  LOG(INFO) << "No. IMU measurements: " << info.num_data_lines;

  imu_delimiter_ = info.delimiter;
  // the reference timestamp is taken at the end of the recording, so relative timestamps starting at ~0 don't spoil
  // the magnitude comparison
  imu_t2ns_factor_ = inferImuT2NsFactor(info.last_timestamp, imu_reference_ns_);
  imu_first_timestamp_.fromNSec(
      static_cast<uint64_t>(static_cast<long double>(info.first_timestamp) * imu_t2ns_factor_));

  return true;
}

bool XDatasetReader::openGpsFile() {
  std::filesystem::path gps_path;
  if (gps_data_type_ == "cartesian")
    gps_path = path_ / "gps0/data.csv";
  else if (gps_data_type_ == "geodetic")
    gps_path = path_ / "gps0/data_raw.csv";
  else
    gps_path = path_ / "gnss.csv";

  const CsvInfo info = openCsvFile(gps_path, gps_file_);
  if (info.num_data_lines == 0) {
    LOG(ERROR) << "no gps messages present in " << gps_path;
    return false;
  }
  LOG(INFO) << "No. GPS measurements: " << info.num_data_lines;

  gps_delimiter_ = info.delimiter;
  imu_reference_ns_ = std::max(imu_reference_ns_, static_cast<int64_t>(info.last_timestamp));

  return true;
}

bool XDatasetReader::openLidarFile() {
  const auto lidar_path = path_ / "lidar0/data.csv";
  const CsvInfo info = openCsvFile(lidar_path, lidar_file_);
  if (info.num_data_lines == 0) {
    LOG(ERROR) << "no lidar messages present in " << lidar_path;
    return false;
  }
  LOG(INFO) << "No. LiDAR measurements: " << info.num_data_lines;

  lidar_delimiter_ = info.delimiter;
  imu_reference_ns_ = std::max(imu_reference_ns_, static_cast<int64_t>(info.last_timestamp));

  return true;
}

bool XDatasetReader::openDepthFiles() {
  std::string line;
  std::ifstream depth_file(path_ / "depth0/data.csv");
  OKVIS_ASSERT_TRUE(Exception, depth_file.good(), "no depth file found at " << (path_ / "depth0/data.csv"));
  std::pair<std::string, std::string> depth_names;
  std::getline(depth_file, line);
  while (std::getline(depth_file, line)) {
    std::stringstream stream(line);
    std::string s0, s1;
    std::getline(stream, s0, ',');
    std::getline(stream, s1);
    // If the file is written in Windows. (\r\n)
    if (s1.back() == '\r' || s1.back() == ',') {
      s1 = s1.substr(0, s1.size() - 1);
    }
    depth_names = std::make_pair(s0, s1);
    all_depth_names_.push_back(depth_names);
  }
  depth_iterator_ = all_depth_names_.cbegin();
  LOG(INFO) << "No. depth images: " << all_depth_names_.size();

  if (!all_depth_names_.empty()) {
    imu_reference_ns_ = std::max(imu_reference_ns_, std::atol(all_depth_names_.back().first.c_str()));
  }

  return true;
}

bool XDatasetReader::openImageFiles() {
  for (CamIdx cam_idx{0}; cam_idx < num_cams_; cam_idx++) {
    std::vector<std::pair<std::string, std::string>> image_names;
    if (!isFrameCam(cam_idx)) {
      // event cameras are read through their event loaders, they have no cam<i>/data.csv
      all_image_names_.push_back(image_names);
      next_image_data_.at(cam_idx).timestamp = okvis::TIME_MAX;
      continue;
    }

    std::ifstream file;
    if (rgb_flag_ && rgb_cam_idx_ == cam_idx) {
      file.open(path_ / ("rgb" + std::to_string(cam_idx) + "/data.csv"));
    } else {
      file.open(path_ / ("cam" + std::to_string(cam_idx) + "/data.csv"));
    }
    OKVIS_ASSERT_TRUE(Exception, file.good(), "No camera data found for camera " << static_cast<uint32_t>(cam_idx))

    std::string line;
    std::getline(file, line);
    while (std::getline(file, line)) {
      std::stringstream stream(line);
      std::string s0, s1;
      std::getline(stream, s0, ',');
      std::getline(stream, s1, ',');
      // If the file is written in Windows. (\r\n)
      if (s1.back() == '\r' || s1.back() == ',') {
        s1 = s1.substr(0, s1.size() - 1);
      }
      image_names.push_back(std::make_pair(s0, s1));
    }
    if (!image_names.empty()) {
      imu_reference_ns_ = std::max(imu_reference_ns_, std::atol(image_names.back().first.c_str()));
    }
    all_image_names_.push_back(image_names);
    LOG(INFO) << "No. cam " << static_cast<uint32_t>(cam_idx) << " images: " << image_names.size();
    num_imgs_ += image_names.size();
  }

  for (const CamIdx cam_idx : sync_cams_) {
    OKVIS_ASSERT_TRUE(
        Exception, !all_image_names_.at(cam_idx).empty(),
        "no images for synchronized camera " << static_cast<uint32_t>(cam_idx) << "; synchronization would stall")
  }

  for (size_t i = 0; i < all_image_names_.size(); ++i) {
    image_iterators_.at(i) = all_image_names_.at(i).cbegin();
  }

  return true;
}

bool XDatasetReader::openEventStreams() {
#ifdef OKVIS_HAVE_SUPEREVENT
  // Raw (.raw) event cameras are only supported as a synchronized stereo pair (see SyncedRawEventLoader), so detect
  // and set both of them up together, before the generic per-camera loop below (which handles Csv/Hdf5, and skips any
  // raw indices).
  for (const CamIdx cam_idx : used_event_cams_) {
    const std::string event_path = (path_ / ("cam" + std::to_string(cam_idx)) / "data").string();
    if (std::filesystem::exists(event_path + ".raw")) {
      raw_event_cams_.insert(cam_idx);
    }
  }
  if (!raw_event_cams_.empty()) {
#ifdef SUPEREVENT_HAVE_OPENEB
    OKVIS_ASSERT_TRUE(Exception, raw_event_cams_.size() == 2,
                      "Raw (.raw) event camera datasets are only supported as a synchronized stereo pair; found "
                          << raw_event_cams_.size() << ".")
    const CamIdx master_idx = *raw_event_cams_.begin();
    const CamIdx slave_idx = *raw_event_cams_.rbegin();
    LOG(INFO) << "Setting up synchronized raw Event Loader for cameras " << static_cast<uint32_t>(master_idx) << " and "
              << static_cast<uint32_t>(slave_idx);
    const std::string master_path = (path_ / ("cam" + std::to_string(master_idx)) / "data").string();
    const std::string slave_path = (path_ / ("cam" + std::to_string(slave_idx)) / "data").string();
    auto master_loader =
        std::make_unique<superevent::SyncedRawEventLoader>(master_path, slave_path, event_slicing_frequency_);
    superevent::SyncedRawEventLoader* master_loader_ptr = master_loader.get();
    event_loaders_[master_idx] = std::move(master_loader);
    event_loaders_[slave_idx] = std::make_unique<superevent::SyncedRawSlaveEventLoader>(master_loader_ptr);
#else
    OKVIS_THROW(Exception,
                "Found .raw event camera dataset(s), but okvis was built without OpenEB support "
                "(re-configure with -DHAVE_OPENEB=ON to read Prophesee .raw recordings).")
#endif
  }

  for (const CamIdx cam_idx : used_event_cams_) {
    if (raw_event_cams_.count(cam_idx)) {
      continue;
    }
    LOG(INFO) << "Setting up Event Loader for camera " << static_cast<uint32_t>(cam_idx);
    const std::string event_path = (path_ / ("cam" + std::to_string(cam_idx)) / "data").string();

    // Infer event file encoding
    superevent::EventFileType event_file_type;
    if (std::filesystem::exists(event_path + ".hdf5") || std::filesystem::exists(event_path + ".h5")) {
      event_file_type = superevent::EventFileType::Hdf5;
    } else if (std::filesystem::exists(event_path + ".csv") || std::filesystem::exists(event_path + ".txt")) {
      event_file_type = superevent::EventFileType::Csv;
    } else {
      OKVIS_THROW(Exception, "Could not find event data file at " << event_path << "<.hdf5|.h5|.csv|.txt>")
    }

    const std::optional<superevent::EventDownsampleParameters> downsample_params =
        ts_generator_->getDownsampleParameters();
    if (event_file_type == superevent::EventFileType::Hdf5) {
      event_loaders_[cam_idx] = std::make_unique<superevent::Hdf5EventLoader>(event_path, downsample_params);
    } else {
      event_loaders_[cam_idx] = std::make_unique<superevent::CsvEventLoader>(event_path, downsample_params);
    }
  }

  // the event streams only start once all of them have data
  event_start_time_us_ = std::numeric_limits<int64_t>::min();
  for (const auto& loader : event_loaders_) {
    event_start_time_us_ = std::max(event_start_time_us_, loader.second->getStartTimeMicrosec());
  }
  next_event_slice_us_ = event_start_time_us_ + event_slice_increment_us_;

  // find last timestamp of events (unknown upfront for raw/synced event cameras)
  event_end_time_us_ = 0L;
  bool have_end_time = false;
  for (const auto& loader : event_loaders_) {
    if (raw_event_cams_.count(loader.first)) {
      continue;
    }
    const int64_t loader_end_time = loader.second->getEndTimeMicrosec();
    event_end_time_us_ = have_end_time ? std::min(event_end_time_us_, loader_end_time) : loader_end_time;
    have_end_time = true;
  }
  if (have_end_time) {
    imu_reference_ns_ = std::max(imu_reference_ns_, event_end_time_us_ * 1'000L);
  }

  return true;
#else
  OKVIS_THROW(Exception, "okvis was built without event support (re-configure with -DBUILD_EVENT_SUPPORT=ON)")
  return false;
#endif
}

bool XDatasetReader::startStreaming() {
  const bool have_frame_cams = event_cams_.size() < num_cams_;
  if (have_frame_cams) OKVIS_ASSERT_TRUE(Exception, !imagesCallbacks_.empty(), "no add image callback registered")
  if (event_flag_) OKVIS_ASSERT_TRUE(Exception, !eventsCallbacks_.empty(), "no add events callback registered")
  if (imu_flag_) OKVIS_ASSERT_TRUE(Exception, !imuCallbacks_.empty(), "no add IMU callback registered")
  if (gps_flag_) OKVIS_ASSERT_TRUE(Exception, geodeticGpsCallback_ || gpsCallback_, "no add GPS callback registered")
  if (lidar_flag_) OKVIS_ASSERT_TRUE(Exception, lidar_callback_, "no add Lidar callback registered")
  if (network_flag_) OKVIS_ASSERT_TRUE(Exception, images_network_callback_, "no add stereo network callback registered")
  // depthCallback_ optional even if depth_flag_ is set to enable depth image processing only in image and network
  // callbacks

  if (gps_flag_ && !openGpsFile()) return false;
  if (lidar_flag_ && !openLidarFile()) return false;
  if (depth_flag_ && !openDepthFiles()) return false;
  if (!openImageFiles()) return false;
  if (event_flag_ && !openEventStreams()) return false;
  // the IMU file is opened last, since its timestamp unit is inferred from the other modalities' timestamps
  if (imu_flag_ && !openImuFile()) return false;

  if (event_flag_) {
    okvis::timing::Timing::getHandle(event_reading_timer_tag_);
  }

  counter_processed_imgs_ = 0;
  streaming_ = true;
  processing_thread_ = std::thread(&XDatasetReader::processing, this);

  return true;
}

bool XDatasetReader::stopStreaming() {
  // Stop the pipeline
  if (processing_thread_.joinable()) {
    streaming_ = false;
    processing_thread_.join();
  }
  return true;
}

XDatasetReader::CamIdx XDatasetReader::findDepthCamIdx(const ViParameters& vi_params) {
  constexpr auto invalid_cam_idx = std::numeric_limits<CamIdx>::max();
  if (!depth_flag_) return invalid_cam_idx;

  CamIdx depth_cam_idx = invalid_cam_idx;
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; cam_idx++) {
    if (vi_params.nCameraSystem.isDepthCamera(cam_idx)) {
      OKVIS_ASSERT_TRUE(Exception, depth_cam_idx == invalid_cam_idx,
                        "Multiple depth cameras found. Only one depth camera is supported.")
      depth_cam_idx = cam_idx;
    }
  }
  OKVIS_ASSERT_TRUE(Exception, depth_cam_idx != invalid_cam_idx, "No depth camera found.")
  return depth_cam_idx;
}

XDatasetReader::CamIdx XDatasetReader::findRgbCamIdx(const ViParameters& vi_params) {
  constexpr auto invalid_cam_idx = std::numeric_limits<CamIdx>::max();
  if (!rgb_flag_) return invalid_cam_idx;

  CamIdx rgb_cam_idx = invalid_cam_idx;
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; cam_idx++) {
    if (vi_params.nCameraSystem.cameraType(cam_idx).isColour) {
      OKVIS_ASSERT_TRUE(Exception, rgb_cam_idx == invalid_cam_idx,
                        "Multiple RGB cameras found. Only one RGB camera is supported.")
      rgb_cam_idx = cam_idx;
    }
  }
  OKVIS_ASSERT_TRUE(Exception, rgb_cam_idx != invalid_cam_idx, "No RGB camera found.")
  return rgb_cam_idx;
}

bool XDatasetReader::abortStreaming() {
  streaming_ = false;
  return false;
}

bool XDatasetReader::readNextImageData(CamIdx cam_idx) {
  auto img_iterator = image_iterators_.at(cam_idx);
  if (img_iterator == all_image_names_.at(cam_idx).end()) {
    LOG(INFO) << "No more image data of camera " << static_cast<uint32_t>(cam_idx) << " to stream. Abort streaming.";
    return abortStreaming();  // data source depleted
  }

  auto& next_image_data = next_image_data_.at(cam_idx);
  next_image_data = {};
  next_image_data.timestamp.fromNSec(std::atol(img_iterator->first.c_str()));

  if (rgb_flag_ && cam_idx == rgb_cam_idx_) {
    auto filename = path_ / ("rgb" + std::to_string(cam_idx)) / "data" / img_iterator->second;
    auto img = cv::imread(filename, cv::IMREAD_COLOR);
    OKVIS_ASSERT_TRUE(Exception, !img.empty(),
                      "missing image for camera " << static_cast<uint32_t>(cam_idx) << ": " << filename);
    cv::cvtColor(img, next_image_data.data.img, cv::COLOR_BGR2RGB);
  } else {
    auto filename = path_ / ("cam" + std::to_string(cam_idx)) / "data" / img_iterator->second;
    next_image_data.data.img = cv::imread(filename, cv::IMREAD_GRAYSCALE);
    OKVIS_ASSERT_TRUE(Exception, !next_image_data.data.img.empty(),
                      "missing image for camera " << static_cast<uint32_t>(cam_idx) << ": " << filename);
  }
  ++image_iterators_.at(cam_idx);
  return true;
}

bool XDatasetReader::readNextDepthData() {
  OKVIS_ASSERT_TRUE(Exception, depth_flag_, "Depth flag not set.")

  if (depth_iterator_ == all_depth_names_.end()) {
    LOG(INFO) << "No more depth data to stream. Abort streaming.";
    return abortStreaming();  // data source depleted
  }

  next_depth_data_ = {};
  next_depth_data_.timestamp.fromNSec(std::stol(depth_iterator_->first));
  auto filename = path_ / "depth0/data" / depth_iterator_->second;
  next_depth_data_.data.img = cv::imread(filename, cv::IMREAD_UNCHANGED);
  next_depth_data_.data.img.convertTo(next_depth_data_.data.img, CV_32F);

  OKVIS_ASSERT_TRUE(Exception, !next_depth_data_.data.img.empty(),
                    "missing depth image for camera " << static_cast<uint32_t>(depth_cam_idx_) << ": " << filename);
  ++depth_iterator_;

  return true;
}

bool XDatasetReader::readNextImuData() {
  OKVIS_ASSERT_TRUE(Exception, imu_flag_, "IMU flag not set.")

  std::string line;
  if (!std::getline(imu_file_, line)) {
    LOG(INFO) << "No more IMU data to stream. Abort streaming.";
    return abortStreaming();  // data source depleted
  }

  std::stringstream stream(line);
  std::string str;
  std::getline(stream, str, imu_delimiter_);
  next_imu_data_.timestamp.fromNSec(imuTimestampToNSec(str));

  for (int j = 0; j < 3; ++j) {
    std::getline(stream, str, imu_delimiter_);
    next_imu_data_.data.gyr[j] = std::stof(str);
  }

  for (int j = 0; j < 3; ++j) {
    std::getline(stream, str, imu_delimiter_);
    next_imu_data_.data.acc[j] = std::stof(str);
  }

  return true;
}

bool XDatasetReader::readNextLidarData() {
  OKVIS_ASSERT_TRUE(Exception, lidar_flag_, "Lidar flag not set.")

  std::string line;
  if (!std::getline(lidar_file_, line)) {
    LOG(INFO) << "No more lidar data to stream. Abort streaming.";
    return abortStreaming();  // data source depleted
  }

  std::stringstream ss(line);
  std::string str;
  // 1st entry timestamp
  std::getline(ss, str, lidar_delimiter_);
  next_lidar_data_.timestamp.fromNSec(std::stol(str.c_str()));

  // 2nd - 4th entry: xyz coordinates in LiDAR frame
  for (int j = 0; j < 3; ++j) {
    std::getline(ss, str, lidar_delimiter_);
    next_lidar_data_.data.pt[j] = std::stod(str);
  }
  // 5th entry: intensity
  std::getline(ss, str);

  return true;
}

bool XDatasetReader::readNextGpsCartesianData() {
  OKVIS_ASSERT_TRUE(Exception, gps_flag_, "GPS flag not set.")
  OKVIS_ASSERT_TRUE(Exception, gps_data_type_ == "cartesian", "GPS data type is not cartesian")

  std::string line;
  if (!std::getline(gps_file_, line)) {
    LOG(INFO) << "No more GPS data to stream. Abort streaming.";
    return abortStreaming();  // data source depleted
  }

  std::stringstream ss(line);
  std::string str;

  std::getline(ss, str, gps_delimiter_);
  uint64_t timestamp_ns = std::stol(str.c_str()) - GNSS_LEAP_NANOSECONDS;

  Eigen::Vector3d pos;
  for (int j = 0; j < 3; ++j) {
    std::getline(ss, str, gps_delimiter_);
    pos[j] = std::stof(str);
  }

  Eigen::Vector3d err;
  for (int j = 0; j < 3; ++j) {
    std::getline(ss, str, gps_delimiter_);
    err[j] = std::stof(str);
  }

  next_gps_data_.timestamp.fromNSec(timestamp_ns);
  next_gps_data_.data = GpsCartesianData{pos, err};

  return true;
}

bool XDatasetReader::readNextGpsGeodeticData() {
  OKVIS_ASSERT_TRUE(Exception, gps_flag_, "GPS flag not set.")
  OKVIS_ASSERT_TRUE(Exception, gps_data_type_ == "geodetic" || gps_data_type_ == "geodetic-leica",
                    "GPS data type is not geodetic")

  std::string line;
  if (!std::getline(gps_file_, line)) {
    LOG(INFO) << "No more GPS data to stream. Abort streaming.";
    return abortStreaming();  // data source depleted
  }

  std::stringstream ss(line);
  std::string str;

  uint64_t timestamp_ns{};
  GpsGeodeticData gps_data{};
  if (gps_data_type_ == "geodetic") {
    // 1st entry timestamp
    std::getline(ss, str, gps_delimiter_);
    timestamp_ns = std::stol(str.c_str()) - GNSS_LEAP_NANOSECONDS;

    // 2nd entry latitude
    std::getline(ss, str, gps_delimiter_);
    gps_data.lat = std::stod(str.c_str());

    // 3rd entry longitude
    std::getline(ss, str, gps_delimiter_);
    gps_data.lon = std::stod(str.c_str());

    // 4th entry height / altitude
    std::getline(ss, str, gps_delimiter_);
    gps_data.alt = std::stod(str.c_str());

    // 5th horizontal error
    std::getline(ss, str, gps_delimiter_);
    gps_data.hErr = std::stod(str.c_str());

    // 6th vertical error
    std::getline(ss, str, gps_delimiter_);
    gps_data.vErr = std::stod(str.c_str());
  } else if (gps_data_type_ == "geodetic-leica") {
    // 1st entry timestamp
    std::getline(ss, str, gps_delimiter_);
    timestamp_ns = std::stol(str.c_str()) - GNSS_LEAP_NANOSECONDS;

    // 2nd entry date
    std::getline(ss, str, gps_delimiter_);
    // 3rd entry time
    std::getline(ss, str, gps_delimiter_);
    // 4th entry fix
    std::getline(ss, str, gps_delimiter_);
    // 5th entry rtk
    std::getline(ss, str, gps_delimiter_);
    // 6th entry num_sv
    std::getline(ss, str, gps_delimiter_);

    // 7th entry latitude
    std::getline(ss, str, gps_delimiter_);
    gps_data.lat = std::stod(str.c_str());

    // 8th entry longitude
    std::getline(ss, str, gps_delimiter_);
    gps_data.lon = std::stod(str.c_str());

    // 9th entry height / altitude
    std::getline(ss, str, gps_delimiter_);
    gps_data.alt = std::stod(str.c_str());

    // 10th entry hmsl
    std::getline(ss, str, gps_delimiter_);

    // 11th horizontal error
    std::getline(ss, str, gps_delimiter_);
    gps_data.hErr = std::stod(str.c_str());

    // 12th vertical error
    std::getline(ss, str, gps_delimiter_);
    gps_data.vErr = std::stod(str.c_str());
  } else {
    OKVIS_THROW(Exception, "Unknown geodetic GPS type.")
  }

  next_gps_data_.timestamp.fromNSec(timestamp_ns);
  next_gps_data_.data = gps_data;

  return true;
}

bool XDatasetReader::readNextGpsData() {
  OKVIS_ASSERT_TRUE(Exception, gps_flag_, "GPS flag not set.")

  // Distinguish GPS data type
  if (gps_data_type_ == "cartesian") {
    return readNextGpsCartesianData();
  } else if (gps_data_type_ == "geodetic" || gps_data_type_ == "geodetic-leica") {
    return readNextGpsGeodeticData();
  } else {
    OKVIS_THROW(Exception, "Unknown geodetic GPS type.")
  }
  return false;
}

bool XDatasetReader::initNextData() {
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; ++cam_idx) {
    if (!isFrameCam(cam_idx)) continue;
    if (!readNextImageData(cam_idx)) return false;
  }
  if (depth_flag_) {
    if (!readNextDepthData()) return false;
  }
  if (imu_flag_) {
    if (!readNextImuData()) return false;
  }
  if (lidar_flag_) {
    if (!readNextLidarData()) return false;
  }
  if (gps_flag_) {
    if (!readNextGpsData()) return false;
  }
  return true;
}

okvis::Time XDatasetReader::nextEventSliceTimestamp() const {
  okvis::Time timestamp;
  timestamp.fromNSec(static_cast<uint64_t>(next_event_slice_us_) * 1'000ULL);
  return timestamp;
}

okvis::Time XDatasetReader::getNextTimestamp() {
  okvis::Time min_timestamp{TIME_MAX};
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; ++cam_idx) {
    if (!isFrameCam(cam_idx)) continue;
    min_timestamp = std::min(min_timestamp, next_image_data_.at(cam_idx).timestamp);
  }
  if (depth_flag_) min_timestamp = std::min(min_timestamp, next_depth_data_.timestamp);
  if (imu_flag_) min_timestamp = std::min(min_timestamp, next_imu_data_.timestamp);
  if (lidar_flag_) min_timestamp = std::min(min_timestamp, next_lidar_data_.timestamp);
  if (gps_flag_) min_timestamp = std::min(min_timestamp, next_gps_data_.timestamp);
  if (event_flag_) min_timestamp = std::min(min_timestamp, nextEventSliceTimestamp());

  return min_timestamp;
}

void XDatasetReader::addToSyncBuffer(CamIdx cam_idx) {
  if (sync_buffer_.count(cam_idx) > 0) {
    LOG(WARNING) << "Frame [timestamp: " << sync_buffer_[cam_idx].timestamp << "] out-of-sync. Frame dropped.";
    sync_buffer_.erase(cam_idx);
  }
  sync_buffer_.emplace(cam_idx, next_image_data_.at(cam_idx));
}

bool XDatasetReader::isSyncBufferComplete() {
  if (sync_buffer_.size() < sync_cams_.size()) return false;
  okvis::Time min_timestamp{TIME_MAX};
  okvis::Time max_timestamp{TIME_MIN};
  for (const auto& frame : sync_buffer_) {
    min_timestamp = std::min(min_timestamp, frame.second.timestamp);
    max_timestamp = std::max(max_timestamp, frame.second.timestamp);
  }
  return ((max_timestamp - min_timestamp) < sync_tolerance_);
}

void XDatasetReader::processSyncBuffer() {
  // take most recent timestamp of all frames in sync buffer
  auto timestamp{TIME_MIN};
  for (const auto& frame : sync_buffer_) {
    timestamp = std::max(timestamp, frame.second.timestamp);
  }

  if (timestamp - first_timestamp_ <= delta_t_) {
    sync_buffer_ = {};
    return;
  }

  if (depth_flag_ && rgb_flag_ && sync_cams_.count(rgb_cam_idx_) > 0) {
    processDepthBuffer();  // stream out buffered depth data together with RGB data
  }

  if (event_flag_) {
    // frames are streamed out together with the event slice covering them
    for (const auto& frame : sync_buffer_) {
      if (pending_frames_.count(frame.first) > 0) {
        LOG(WARNING) << "Frame [timestamp: " << pending_frames_.at(frame.first).timestamp << "] of camera "
                     << static_cast<uint32_t>(frame.first)
                     << " superseded within one event slice interval. Frame dropped.";
      }
      pending_frames_[frame.first] = frame.second;
    }
    sync_buffer_ = {};
    return;
  }

  std::map<size_t, cv::Mat> imgs{};
  std::map<size_t, std::pair<okvis::Time, cv::Mat>> network_imgs{};

  for (const auto& frame : sync_buffer_) {
    imgs[frame.first] = frame.second.data.img;
    network_imgs[frame.first] = std::make_pair(frame.second.timestamp, frame.second.data.img);
  }

  std::map<size_t, cv::Mat> depth_img;
  std::map<size_t, std::pair<okvis::Time, cv::Mat>> network_depth_img;
  if (depth_flag_ && last_depth_data_.has_value() && sync_cams_.count(depth_cam_idx_) > 0) {
    depth_img[depth_cam_idx_] = last_depth_data_.value().data.img;
    network_depth_img[depth_cam_idx_] =
        std::make_pair(last_depth_data_.value().timestamp, last_depth_data_.value().data.img);
    last_depth_data_.reset();
  }

  for (auto& images_callback : imagesCallbacks_) {
    if (images_callback) {
      images_callback(timestamp, imgs, depth_img);
    }
  }
  if (network_flag_) {
    images_network_callback_(network_imgs, network_depth_img);
  }

  sync_buffer_ = {};
  counter_processed_imgs_ += sync_cams_.size();
}

void XDatasetReader::processDepthBuffer() {
  const auto& rgb_data =
      (sync_cams_.count(rgb_cam_idx_) == 0) ? next_image_data_.at(rgb_cam_idx_) : sync_buffer_.at(rgb_cam_idx_);
  auto timestamp = rgb_data.timestamp;

  okvis::CameraMeasurement rgb_measurement;
  rgb_measurement.timeStamp = rgb_data.timestamp;
  rgb_measurement.measurement.image = rgb_data.data.img;

  for (const auto& depth_data : depth_data_buffer_) {
    okvis::CameraMeasurement depth_measurement;
    depth_measurement.timeStamp = depth_data.timestamp;
    depth_measurement.measurement.depthImage = depth_data.data.img;
    depth_measurement.sensorId = depth_cam_idx_;

    std::map<size_t, std::vector<okvis::CameraMeasurement>> measurements{{depth_cam_idx_, {depth_measurement}}};
    if (rgb_cam_idx_ == depth_cam_idx_) {
      if (depth_data.timestamp == timestamp) {
        measurements[depth_cam_idx_][0].measurement.image = rgb_measurement.measurement.image;
      } else {
        measurements[depth_cam_idx_].push_back(
            rgb_measurement);  // add RGB as separate measurement with own timestamp to same cam idx
      }
    } else {
      measurements[rgb_cam_idx_] = {
          rgb_measurement};  // add RGB as separate measurement with own timestamp to own cam idx
    }

    if (timestamp - first_timestamp_ + okvis::Duration(image_delay_s_) > delta_t_) {
      if (depthCallback_) {
        depthCallback_(measurements);
      }
    }
  }

  depth_data_buffer_ = {};  // clear depth data buffer
}

void XDatasetReader::processNextImageData(CamIdx cam_idx) {
  auto timestamp = next_image_data_.at(cam_idx).timestamp;
  if (timestamp - first_timestamp_ <= delta_t_) {
    return;
  }

  if (depth_flag_ && rgb_flag_ && cam_idx == rgb_cam_idx_) {
    processDepthBuffer();  // stream out buffered depth data together with RGB data
  }

  std::map<size_t, cv::Mat> img{{cam_idx, next_image_data_.at(cam_idx).data.img}};
  std::map<size_t, std::pair<okvis::Time, cv::Mat>> network_img{
      {cam_idx, std::make_pair(timestamp, next_image_data_.at(cam_idx).data.img)}};

  std::map<size_t, cv::Mat> depth_img;
  std::map<size_t, std::pair<okvis::Time, cv::Mat>> network_depth_img;
  if (depth_flag_ && last_depth_data_.has_value() && cam_idx == depth_cam_idx_) {
    depth_img[depth_cam_idx_] = last_depth_data_.value().data.img;
    network_depth_img[depth_cam_idx_] =
        std::make_pair(last_depth_data_.value().timestamp, last_depth_data_.value().data.img);
    last_depth_data_.reset();
  }

  for (auto& images_callback : imagesCallbacks_) {
    if (images_callback) {
      images_callback(timestamp, img, depth_img);
    }
  }
  if (network_flag_) {
    images_network_callback_(network_img, network_depth_img);
  }
  ++counter_processed_imgs_;
}

void XDatasetReader::processNextDepthData() {
  OKVIS_ASSERT_TRUE(Exception, depth_flag_, "Depth flag not set.")
  if (next_depth_data_.timestamp - first_timestamp_ + okvis::Duration(image_delay_s_) <= delta_t_) {
    return;
  }

  last_depth_data_ =
      next_depth_data_;  // store last processed depth data for passing it to image and network callbacks later

  if (rgb_flag_) {  // RGB synchronization required -> buffer depth measurement
    depth_data_buffer_.push_back(next_depth_data_);
  } else {  // no RGB synchronization required -> call depth callback immediately
    okvis::CameraMeasurement measurement{};
    measurement.timeStamp = next_depth_data_.timestamp;
    measurement.measurement.depthImage = next_depth_data_.data.img;

    std::map<size_t, std::vector<okvis::CameraMeasurement>> depth_data;
    depth_data[depth_cam_idx_] = {measurement};

    if (depthCallback_) {
      depthCallback_(depth_data);
    }
  }
}

void XDatasetReader::processNextImuData() {
  OKVIS_ASSERT_TRUE(Exception, imu_flag_, "IMU flag not set.")
  if (next_imu_data_.timestamp - first_timestamp_ + okvis::Duration(image_delay_s_) <= delta_t_) {
    return;
  }

  last_imu_timestamp_ = next_imu_data_.timestamp;

  for (auto& imuCallback : imuCallbacks_) {
    if (imuCallback) {
      imuCallback(next_imu_data_.timestamp, next_imu_data_.data.acc, next_imu_data_.data.gyr);
    }
  }
}

void XDatasetReader::processNextLidarData() {
  OKVIS_ASSERT_TRUE(Exception, lidar_flag_, "Lidar flag not set.")
  if (next_lidar_data_.timestamp - first_timestamp_ + okvis::Duration(image_delay_s_) <= delta_t_) {
    return;
  }

  if (lidar_callback_) {
    lidar_callback_(next_lidar_data_.timestamp, next_lidar_data_.data.pt);
  }
}

void XDatasetReader::processNextGpsData() {
  OKVIS_ASSERT_TRUE(Exception, gps_flag_, "GPS flag not set.")
  if (next_gps_data_.timestamp - first_timestamp_ + okvis::Duration(image_delay_s_) <= delta_t_) {
    return;
  }

  if (const auto* gps_geodetic_data = std::get_if<GpsGeodeticData>(&next_gps_data_.data)) {
    if (geodeticGpsCallback_) {
      geodeticGpsCallback_(next_gps_data_.timestamp, gps_geodetic_data->lat, gps_geodetic_data->lon,
                           gps_geodetic_data->alt, gps_geodetic_data->hErr, gps_geodetic_data->vErr);
    }
  } else if (const auto* gps_cartesian_data = std::get_if<GpsCartesianData>(&next_gps_data_.data)) {
    if (gpsCallback_) {
      gpsCallback_(next_gps_data_.timestamp, gps_cartesian_data->pos, gps_cartesian_data->err);
    }
  } else {
    OKVIS_THROW(Exception, "Unknown GPS type.")
  }
}

bool XDatasetReader::processNextEventSlice() {
#ifdef OKVIS_HAVE_SUPEREVENT
  const okvis::Time timestamp = nextEventSliceTimestamp();
  const int64_t slice_time_us = next_event_slice_us_;
  next_event_slice_us_ += event_slice_increment_us_;

  okvis::TimerSwitchable event_reading_timer(event_reading_timer_tag_);

  // feed all events up to the slice time to the time surface generator
  std::map<size_t, bool> event_flags{};
  std::vector<superevent::EventChunkPtr> event_chunks{};
  for (const CamIdx cam_idx : used_event_cams_) {
    superevent::EventChunkPtr event_chunk = event_loaders_.at(cam_idx)->getEventsUntilTimeMicrosec(slice_time_us);
    if (!event_chunk) {
      LOG(INFO) << "No more event data of camera " << static_cast<uint32_t>(cam_idx) << " to stream. Abort streaming.";
      event_reading_timer.stop();
      return abortStreaming();  // data source depleted
    }
    event_chunks.emplace_back(event_chunk);
    event_flags[cam_idx] = true;
  }

  // wait until the previous update has been processed
  for (size_t waited_ms = 0; ts_generator_->isTsPrepFrozen() && streaming_; ++waited_ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (waited_ms > 0 && waited_ms % 10'000 == 0) {
      LOG(WARNING) << "Waiting " << waited_ms / 1000 << " s for the previous event slice to be processed.";
    }
  }
  ts_generator_->batchUpdate(event_chunks);
  ts_generator_->freezeTsPreparation(true);
  event_reading_timer.stop();

  // the estimator drops frames that are not covered by the IMU by imuTemporalOverlap; for event slices such a drop
  // would stall the reader, since the time surface preparation is only unfrozen once a slice is actually processed
  const bool imu_ready =
      !imu_flag_ || timestamp > imu_first_timestamp_ + okvis::Duration(okvis::imuTemporalOverlap);
  if (!imu_ready || timestamp - first_timestamp_ <= delta_t_) {
    ts_generator_->freezeTsPreparation(false);
    pending_frames_ = {};
    return true;
  }

  std::map<size_t, cv::Mat> imgs{};
  for (const auto& frame : pending_frames_) {
    imgs[frame.first] = frame.second.data.img;
  }

  std::map<size_t, cv::Mat> depth_img{};
  if (depth_flag_ && last_depth_data_.has_value() && sync_cams_.count(depth_cam_idx_) > 0) {
    depth_img[depth_cam_idx_] = last_depth_data_.value().data.img;
    last_depth_data_.reset();
  }

  for (auto& events_callback : eventsCallbacks_) {
    if (events_callback) {
      events_callback(timestamp, event_flags, imgs, depth_img);
    }
  }

  counter_processed_imgs_ += pending_frames_.size();
  pending_frames_ = {};

  return true;
#else
  return abortStreaming();
#endif
}

void XDatasetReader::processing() {
  if (!initNextData()) return;
  first_timestamp_ = getNextTimestamp();

  while (streaming_) {
    auto next_timestamp = getNextTimestamp();

    if (imu_flag_ && next_timestamp == next_imu_data_.timestamp) {
      processNextImuData();
      if (!readNextImuData()) return;
      continue;
    }

    if (lidar_flag_ && next_timestamp == next_lidar_data_.timestamp) {
      processNextLidarData();
      if (!readNextLidarData()) return;
      continue;
    }

    if (gps_flag_ && next_timestamp == next_gps_data_.timestamp) {
      processNextGpsData();
      if (!readNextGpsData()) return;
      continue;
    }

    if (depth_flag_ && next_timestamp == next_depth_data_.timestamp) {
      processNextDepthData();
      if (!readNextDepthData()) return;
      continue;
    }

    bool frame_due = false;
    for (CamIdx cam_idx = 0; cam_idx < num_cams_ && !frame_due; ++cam_idx) {
      frame_due = isFrameCam(cam_idx) && next_timestamp == next_image_data_.at(cam_idx).timestamp;
    }
    if (frame_due && imu_flag_ && last_imu_timestamp_ < next_timestamp + imu_lookahead_) {
      // stream the IMU covering the frame first to avoid deadlock
      processNextImuData();
      if (!readNextImuData()) return;
      continue;
    }

    bool processed_image = false;
    for (CamIdx cam_idx = 0; cam_idx < num_cams_; ++cam_idx) {
      if (!isFrameCam(cam_idx) || next_timestamp != next_image_data_.at(cam_idx).timestamp) {
        continue;
      }

      if (sync_cams_.count(cam_idx) > 0) {
        addToSyncBuffer(cam_idx);
        if (isSyncBufferComplete()) {
          processSyncBuffer();
        }
      } else {
        processNextImageData(cam_idx);
      }

      processed_image = true;
      if (!readNextImageData(cam_idx)) return;
    }
    if (processed_image) continue;

    // process the event slice last, so that frames stamped exactly at the slice time are streamed with it
    if (event_flag_ && next_timestamp == nextEventSliceTimestamp()) {
      if (imu_flag_ && last_imu_timestamp_ < nextEventSliceTimestamp() + imu_lookahead_) {
        // stream the IMU covering the slice first; note that this also carries across IMU dropouts longer than a
        // slice interval, which would otherwise stall the pipeline
        processNextImuData();
        if (!readNextImuData()) return;
        continue;
      }
      if (!processNextEventSlice()) return;
    }
  }
}
}  // namespace okvis
