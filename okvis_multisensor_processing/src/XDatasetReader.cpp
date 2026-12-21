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

#include <glog/logging.h>
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <okvis/ViInterface.hpp>
#include <okvis/XDatasetReader.hpp>

#include <algorithm>
#include <string>
#include <variant>

namespace okvis {

XDatasetReader::XDatasetReader(const std::filesystem::path& path, const Duration& deltaT, ViParameters parameters, bool use_lidar,
                               bool use_stereo_network, bool use_depth, bool use_rgb)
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

  for (const size_t cam_idx : parameters.camera.sync_cameras) {
    OKVIS_ASSERT_TRUE(Exception, cam_idx < num_cams_,
                      "camera_parameters.sync_cameras contains camera index "
                          << cam_idx << " but only " << static_cast<uint32_t>(num_cams_) << " cameras are configured")
    sync_cams_.insert(static_cast<CamIdx>(cam_idx));
  }
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; cam_idx++) {
    if (parameters.nCameraSystem.cameraType(cam_idx).isUsed) {
      // all cameras used for SLAM need to be synced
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
}

XDatasetReader::~XDatasetReader() { stopStreaming(); }

bool XDatasetReader::isStreaming() { return streaming_; }

double XDatasetReader::completion() const {
  if (streaming_) {
    return double(counter_processed_imgs_) / double(num_imgs_);
  }
  return 0.0;
}

bool XDatasetReader::startStreaming() {
  OKVIS_ASSERT_TRUE(Exception, !imagesCallbacks_.empty(), "no add image callback registered")
  if (imu_flag_) OKVIS_ASSERT_TRUE(Exception, !imuCallbacks_.empty(), "no add IMU callback registered")
  if (gps_flag_) OKVIS_ASSERT_TRUE(Exception, geodeticGpsCallback_ || gpsCallback_, "no add GPS callback registered")
  if (lidar_flag_) OKVIS_ASSERT_TRUE(Exception, lidar_callback_, "no add Lidar callback registered")
  if (network_flag_) OKVIS_ASSERT_TRUE(Exception, images_network_callback_, "no add stereo network callback registered")
  // depthCallback_ optional even if depth_flag_ is set to enable depth image processing only in image and network
  // callbacks

  if (imu_flag_) {
    // open the IMU file
    std::string line;
    imu_file_.open(path_ / "imu0/data.csv");
    OKVIS_ASSERT_TRUE(Exception, imu_file_.good(), "no imu file found at " << (path_ / "imu0/data.csv"));

    // count number of IMU measurements
    auto num_lines = std::count(std::istreambuf_iterator<char>{imu_file_}, {}, '\n');
    if (num_lines <= 1) {
      LOG(ERROR) << "no imu messages present in " << (path_ / "imu0/data.csv");
      return false;
    }
    LOG(INFO) << "No. IMU measurements: " << num_lines - 1;

    // set reading position to second line
    imu_file_.clear();
    imu_file_.seekg(0, std::ios::beg);
    std::getline(imu_file_, line);
  }

  if (gps_flag_) {
    // open the GPS file
    std::string line;
    if (gps_data_type_ == "cartesian")
      gps_file_.open(path_ / "gps0/data.csv");
    else if (gps_data_type_ == "geodetic")
      gps_file_.open(path_ / "gps0/data_raw.csv");
    else if (gps_data_type_ == "geodetic-leica")
      gps_file_.open(path_ / "gnss.csv");
    OKVIS_ASSERT_TRUE(Exception, gps_file_.good(), "no gps file found at " << (path_ / "gps0/"));

    // count number of GPS measurements
    auto num_lines = std::count(std::istreambuf_iterator<char>{gps_file_}, {}, '\n');
    if (num_lines <= 1) {
      LOG(ERROR) << "no gps messages present in " << (path_ / "gps0/data.csv");
      return false;
    }
    LOG(INFO) << "No. GPS measurements: " << num_lines - 1;

    // set reading position to second line
    gps_file_.clear();
    gps_file_.seekg(0, std::ios::beg);
    std::getline(gps_file_, line);
  }

  if (lidar_flag_) {
    // Open LiDAR file
    std::string line;
    lidar_file_.open((path_ / "lidar0/data.csv"));
    OKVIS_ASSERT_TRUE(Exception, lidar_file_.good(), "no lidar file found at " << (path_ / "lidar0/data.csv"));

    // count number of LiDAR measurements
    auto num_lines = std::count(std::istreambuf_iterator<char>{lidar_file_}, {}, '\n');
    if (num_lines <= 1) {
      LOG(ERROR) << "no lidar messages present in " << (path_ / "lidar0/data.csv");
      return false;
    }
    LOG(INFO) << "No. LiDAR measurements: " << num_lines - 1;

    // set reading position to second line
    lidar_file_.clear();
    lidar_file_.seekg(0, std::ios::beg);
    std::getline(lidar_file_, line);
  }

  if (depth_flag_) {
    // Open depth files
    std::string line;
    int num_depth_images = 0;
    std::ifstream depth_file(path_ / "depth0/data.csv");
    OKVIS_ASSERT_TRUE(Exception, depth_file.good(), "no depth file found at " << (path_ / "depth0/data.csv"));
    std::pair<std::string, std::string> depth_names;
    std::getline(depth_file, line);
    while (std::getline(depth_file, line)) {
      ++num_depth_images;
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
    LOG(INFO) << "No. depth images: " << num_depth_images;
  }

  // open camera files
  for (CamIdx cam_idx{0}; cam_idx < num_cams_; cam_idx++) {
    std::ifstream file;
    if (rgb_flag_ && rgb_cam_idx_ == cam_idx) {
      file.open(path_ / ("rgb" + std::to_string(cam_idx) + "/data.csv"));
    } else {
      file.open(path_ / ("cam" + std::to_string(cam_idx) + "/data.csv"));
    }
    OKVIS_ASSERT_TRUE(Exception, file.good(), "No camera data found for camera " << static_cast<uint32_t>(cam_idx))

    std::vector<std::pair<std::string, std::string>> image_names;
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
  std::getline(stream, str, ',');
  next_imu_data_.timestamp.fromNSec(std::stol(str.c_str()));

  for (int j = 0; j < 3; ++j) {
    std::getline(stream, str, ',');
    next_imu_data_.data.gyr[j] = std::stof(str);
  }

  for (int j = 0; j < 3; ++j) {
    std::getline(stream, str, ',');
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
  std::getline(ss, str, ',');
  next_lidar_data_.timestamp.fromNSec(std::stol(str.c_str()));

  // 2nd - 4th entry: xyz coordinates in LiDAR frame
  for (int j = 0; j < 3; ++j) {
    std::getline(ss, str, ',');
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

  std::getline(ss, str, ',');
  uint64_t timestamp_ns = std::stol(str.c_str()) - GNSS_LEAP_NANOSECONDS;

  Eigen::Vector3d pos;
  for (int j = 0; j < 3; ++j) {
    std::getline(ss, str, ',');
    pos[j] = std::stof(str);
  }

  Eigen::Vector3d err;
  for (int j = 0; j < 3; ++j) {
    std::getline(ss, str, ',');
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
    std::getline(ss, str, ',');
    timestamp_ns = std::stol(str.c_str()) - GNSS_LEAP_NANOSECONDS;

    // 2nd entry latitude
    std::getline(ss, str, ',');
    gps_data.lat = std::stod(str.c_str());

    // 3rd entry longitude
    std::getline(ss, str, ',');
    gps_data.lon = std::stod(str.c_str());

    // 4th entry height / altitude
    std::getline(ss, str, ',');
    gps_data.alt = std::stod(str.c_str());

    // 5th horizontal error
    std::getline(ss, str, ',');
    gps_data.hErr = std::stod(str.c_str());

    // 6th vertical error
    std::getline(ss, str, ',');
    gps_data.vErr = std::stod(str.c_str());
  } else if (gps_data_type_ == "geodetic-leica") {
    // 1st entry timestamp
    std::getline(ss, str, ',');
    timestamp_ns = std::stol(str.c_str()) - GNSS_LEAP_NANOSECONDS;

    // 2nd entry date
    std::getline(ss, str, ',');
    // 3rd entry time
    std::getline(ss, str, ',');
    // 4th entry fix
    std::getline(ss, str, ',');
    // 5th entry rtk
    std::getline(ss, str, ',');
    // 6th entry num_sv
    std::getline(ss, str, ',');

    // 7th entry latitude
    std::getline(ss, str, ',');
    gps_data.lat = std::stod(str.c_str());

    // 8th entry longitude
    std::getline(ss, str, ',');
    gps_data.lon = std::stod(str.c_str());

    // 9th entry height / altitude
    std::getline(ss, str, ',');
    gps_data.alt = std::stod(str.c_str());

    // 10th entry hmsl
    std::getline(ss, str, ',');

    // 11th horizontal error
    std::getline(ss, str, ',');
    gps_data.hErr = std::stod(str.c_str());

    // 12th vertical error
    std::getline(ss, str, ',');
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

okvis::Time XDatasetReader::getNextTimestamp() {
  okvis::Time min_timestamp{TIME_MAX};
  for (CamIdx cam_idx = 0; cam_idx < num_cams_; ++cam_idx) {
    min_timestamp = std::min(min_timestamp, next_image_data_.at(cam_idx).timestamp);
  }
  if (depth_flag_) min_timestamp = std::min(min_timestamp, next_depth_data_.timestamp);
  if (imu_flag_) min_timestamp = std::min(min_timestamp, next_imu_data_.timestamp);
  if (lidar_flag_) min_timestamp = std::min(min_timestamp, next_lidar_data_.timestamp);
  if (gps_flag_) min_timestamp = std::min(min_timestamp, next_gps_data_.timestamp);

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
      frame_due = next_timestamp == next_image_data_.at(cam_idx).timestamp;
    }
    if (frame_due && imu_flag_ && last_imu_timestamp_ < next_timestamp + imu_lookahead_) {
      // stream the IMU covering the frame first to avoid deadlock
      processNextImuData();
      if (!readNextImuData()) return;
      continue;
    }

    for (CamIdx cam_idx = 0; cam_idx < num_cams_; ++cam_idx) {
      if (next_timestamp != next_image_data_.at(cam_idx).timestamp) {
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

      if (!readNextImageData(cam_idx)) return;
    }
  }
}
}  // namespace okvis
