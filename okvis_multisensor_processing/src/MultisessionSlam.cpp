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
 * @file MultisessionSlam.cpp
 * @brief cpp file for the MultisessionSlam (w/ global point matching) class.
 * @author Jaehyung Jung
 */

#include <glog/logging.h>
#include <okvis/MultisessionSlam.hpp>

namespace okvis {

MultisessionSlam::MultisessionSlam(const MultisessionParameters& parameters, const std::string& savePath) :
  matcher_(0.2) /*the matcher doesn't have a default constructor*/,
  prevMapCloudPtr_(new pcl::PointCloud<pcl::PointXYZ>),
  localMatcherResolution_(parameters.localMatcherResolution),
  globalMatcherResolution_(parameters.globalMatcherResolution),
  savePath_(savePath) {
  
  const std::string& filePath = parameters.mapPath;
  std::string mapFormat = std::filesystem::path(filePath).extension().string();
  
  OKVIS_ASSERT_TRUE(Exception,
    mapFormat == ".pcd",
    "The current multi-session SLAM only supports .pcd for the previous session map.")

  pcl::PointCloud<pcl::PointXYZ>::Ptr prevMapRawCloudPtr(new pcl::PointCloud<pcl::PointXYZ>);
  const int isSuccess = pcl::io::loadPCDFile<pcl::PointXYZ>(filePath, *prevMapRawCloudPtr);

  OKVIS_ASSERT_TRUE(Exception,
    isSuccess == 0,
    "The input map " << filePath << "is not valid.")

  // Downsample the target point cloud.
  downsampleVoxelGrid_.setDownsampleAllData(false);
  downsampleVoxelGrid_.setSaveLeafLayout(false);
  downsampleVoxelGrid_.setLeafSize(globalMatcherResolution_, globalMatcherResolution_, globalMatcherResolution_);
  downsampleVoxelGrid_.setInputCloud(prevMapRawCloudPtr);
  downsampleVoxelGrid_.filter(*prevMapCloudPtr_);
  downsampleVoxelGrid_.setLeafSize(localMatcherResolution_, localMatcherResolution_, localMatcherResolution_);

  // Save the map from the previous session.
  pcl2vector(*prevMapCloudPtr_, prevMap_);
  prevMapStd_.reserve(prevMap_.size());
  prevMapStd_.assign(prevMap_.begin(), prevMap_.end());

  // Set the KISS-matcher: it internally downsamples both source and target with the input resolution.
  kiss_matcher::KISSMatcherConfig config = kiss_matcher::KISSMatcherConfig(globalMatcherResolution_);
  config.use_quatro_ = false; // good to set false, if there is rotation other than yaw.
  config.robin_noise_bound_gain_ = 0.25;
  config.solver_noise_bound_gain_ = 0.1875;
  matcher_ = kiss_matcher::KISSMatcher(config);

  // set the GICP solver.
  gicpSolver_.setInputTarget(prevMapCloudPtr_);
  gicpSolver_.setMaximumIterations(20); // max number of ICP iterations
  gicpSolver_.setMaxCorrespondenceDistance(2.0*globalMatcherResolution_); // threshold to consider a match (meters)
  gicpSolver_.setTransformationEpsilon(1e-6);
  gicpSolver_.setEuclideanFitnessEpsilon(1e-4);

  // Set the correspondence estimator.
  corrEstimator_.setInputTarget(prevMapCloudPtr_);

  // Start the thread!
  shutdown_ = false;
  processingThread_ = std::thread(&MultisessionSlam::processing, this);
}

MultisessionSlam::~MultisessionSlam() {
  submapMeasurementQueue_.Shutdown();

  if (processingThread_.joinable()) {
    processingThread_.join();
  }
}

size_t MultisessionSlam::globalMatching(const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& srcPoints,
                                        okvis::kinematics::Transformation& T_tgt_src,
                                        bool isVerbose) {
  // Convert input pointcloud to the standard allocator.
  std::vector<Eigen::Vector3f> srcPointsStd;
  srcPointsStd.reserve(srcPoints.size());
  srcPointsStd.assign(srcPoints.begin(), srcPoints.end());

  const kiss_matcher::RegistrationSolution solution = matcher_.estimate(srcPointsStd, prevMapStd_);
  Eigen::Matrix4d eigenT = Eigen::Matrix4d::Identity();
  eigenT.topLeftCorner(3,3) = solution.rotation;
  eigenT.topRightCorner(3,1) = solution.translation;
  T_tgt_src = okvis::kinematics::Transformation(eigenT);

  if (isVerbose) {
    matcher_.print();
  }

  return matcher_.getNumFinalInliers();
}

// Copied from KISS-Matcher: https://github.com/MIT-SPARK/KISS-Matcher
void MultisessionSlam::colorize(const pcl::PointCloud<pcl::PointXYZ>& pc,
                                pcl::PointCloud<pcl::PointXYZRGB>& pc_colored,
                                const std::vector<int>& color) {
  int N = pc.points.size();

  pc_colored.clear();
  pcl::PointXYZRGB pt_tmp;
  for (int i = 0; i < N; ++i) {
    const auto &pt = pc.points[i];
    pt_tmp.x       = pt.x;
    pt_tmp.y       = pt.y;
    pt_tmp.z       = pt.z;
    pt_tmp.r       = color[0];
    pt_tmp.g       = color[1];
    pt_tmp.b       = color[2];
    pc_colored.points.emplace_back(pt_tmp);
  }
}

// Copied from KISS-Matcher: https://github.com/MIT-SPARK/KISS-Matcher
bool MultisessionSlam::pcl2vector(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                                  std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& vec) {
  vec.clear();
  vec.reserve(cloud.size());
  for (const auto& pt : cloud.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
    vec.emplace_back(pt.x, pt.y, pt.z);
  }
  return vec.size() > 0;
}

bool MultisessionSlam::vector2pcl(const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& vec,
                                  pcl::PointCloud<pcl::PointXYZ>& cloud) {
  cloud.clear();
  cloud.reserve(vec.size());
  for (const auto& v : vec) {
    if (!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z())) continue;
    cloud.emplace_back(v.x(), v.y(), v.z());
  }
  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;

  return cloud.size() > 0;
}

void MultisessionSlam::saveVisualization(const pcl::PointCloud<pcl::PointXYZ>& srcCloud,
                                         const pcl::PointCloud<pcl::PointXYZ>& tgtCloud,
                                         const okvis::kinematics::Transformation& T_tgt_src,
                                         const uint64_t& id,
                                         bool isGui) {
  pcl::PointCloud<pcl::PointXYZ> warpCloud;
  pcl::transformPointCloud(srcCloud, warpCloud, T_tgt_src.T().cast<float>());

  // Declare point cloud for visualization.
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr srcViz(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr tgtViz(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr warpViz(new pcl::PointCloud<pcl::PointXYZRGB>);

  colorize(srcCloud, *srcViz, {195, 195, 195});
  colorize(tgtCloud, *tgtViz, {89, 167, 230});
  colorize(warpCloud, *warpViz, {238, 160, 61});

  // Save the matching result.
  const std::string savePrefix = savePath_ + "/" + std::to_string(id) + "-";
  pcl::io::savePLYFileASCII(savePrefix + "src.ply", *srcViz);
  pcl::io::savePLYFileASCII(savePrefix + "warpsrc.ply", *warpViz);
  pcl::io::savePLYFileASCII(savePrefix + "tgt.ply", *tgtViz);

  if (isGui) {
    pcl::visualization::PCLVisualizer matchViewer("Global registration result");
    matchViewer.addPointCloud<pcl::PointXYZRGB>(srcViz, "src_red");
    matchViewer.addPointCloud<pcl::PointXYZRGB>(tgtViz, "tgt_green");
    matchViewer.addPointCloud<pcl::PointXYZRGB>(warpViz, "warp_src_blue");
    while (!matchViewer.wasStopped()) {
      matchViewer.spin();
    }
  }
}

bool MultisessionSlam::addSubmap(const uint64_t& submapId, const kinematics::Transformation& T_WS,
                                 const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& pointCloud) {
  
  // Create a submap measurement.
  SubmapMeasurement submapMeasurement;
  submapMeasurement.timeStamp = okvis::Time(0.0); // dummy timestamp.
  submapMeasurement.measurement = Submap(submapId, T_WS, pointCloud);

  const size_t submapQueueSize = 10;
  bool result = false;
  if (blocking_) {
    DLOG(INFO) << "Add a submap to multisessionSlam thread (submapId, submapPose, numPoints): "
      << submapId << ", " << T_WS.T() << ", " << pointCloud.size();
    result = submapMeasurementQueue_.PushBlockingIfFull(submapMeasurement, submapQueueSize);
  }
  else {
    result = submapMeasurementQueue_.PushNonBlockingDroppingIfFull(submapMeasurement, submapQueueSize);
    if (result) {
      DLOG(INFO) << "The oldest submap for the multi-session SLAM dropped.";
    }
  }

  return result;
}

void MultisessionSlam::stopThreading() {
  if (shutdown_) {
    return;
  }
  shutdown_ = true;
}

void MultisessionSlam::processing() {
  while(!shutdown_) {
    if (!submapMeasurementQueue_.Empty()) {
      SubmapMeasurement meas;
      if (submapMeasurementQueue_.PopNonBlocking(&meas)) {
        processSubmap(meas);
      }
    }
  }
}

void MultisessionSlam::processSubmap(const SubmapMeasurement& meas) {
  // Ensure we have some valid data on it.
  if (meas.measurement.pointCloud.size() != 0) {
    TimerSwitchable msTimer("Multisession 1 Submap-to-offline map alignment");
    isRunningMatcher_ = true;

    // Update the extrinsic.
    kinematics::Transformation T_WprevWcur;
    {
      std::lock_guard _(stateMtx_);
      T_WprevWcur = T_WprevWcur_;
    }

    TimerSwitchable gmatchingTimer("Multisession 1.1 Global matching");
    const uint64_t& frameId = meas.measurement.id;

    // Set clouds
    pcl::PointCloud<pcl::PointXYZ>::Ptr srcCloud(new pcl::PointCloud<pcl::PointXYZ>);
    vector2pcl(meas.measurement.pointCloud, *srcCloud);

    // KISS_Matcher.
    okvis::kinematics::Transformation T_Wprev_Scur; // T_{W_previous}{Sensor(lidar)_current}
    const size_t numInliers = globalMatching(meas.measurement.pointCloud, T_Wprev_Scur, false);
    bool isGlobalSuccess = numInliers > 10; // Even small number of inliers is okayish.

    // Geometric check.
    kinematics::Transformation T_WprevScur_est = T_WprevWcur * meas.measurement.T_WS;
    if (isInitialized_) {
      const kinematics::Transformation deltaT = T_Wprev_Scur * T_WprevScur_est.inverse();
      const double deltaTranslation = deltaT.r().norm(); // [m]
      const double deltaRotation = std::abs(std::acos(0.5*(deltaT.C().trace()-1.0))); // [rad]
      isGlobalSuccess = isGlobalSuccess &&
        deltaTranslation < 10.0*globalMatcherResolution_ && deltaRotation < 0.17;
      LOG(INFO) << "The pose difference through KISS-Matcher is " << deltaTranslation << " [m], "
                << (180.0/M_PI)*deltaRotation << " [deg].";
    }
    gmatchingTimer.stop();

    if (isGlobalSuccess) {
      LOG(INFO) << "KISS-Matcher successful, id, #inliers: "
        << frameId << ", " << numInliers;
    }
    else {
      T_Wprev_Scur = T_WprevScur_est;
      LOG(WARNING) << "KISS-Matcher failed, id, #inliers: " 
        << frameId << ", " << numInliers;
    }

    // Refine through ICP.
    TimerSwitchable rmatchingTimer("Multisession 1.2 Refine matching (GICP)");
    pcl::PointCloud<pcl::PointXYZ>::Ptr tmpCloud(new pcl::PointCloud<pcl::PointXYZ>);
    downsampleVoxelGrid_.setInputCloud(srcCloud);
    downsampleVoxelGrid_.filter(*tmpCloud);
    srcCloud.swap(tmpCloud);
    gicpSolver_.setInputSource(srcCloud); // source cloud

    // Perform the alignment
    pcl::PointCloud<pcl::PointXYZ>::Ptr warpSrcCloud(new pcl::PointCloud<pcl::PointXYZ>);
    gicpSolver_.align(*warpSrcCloud, T_Wprev_Scur.T().cast<float>());
    const kinematics::Transformation T_icp = kinematics::Transformation(gicpSolver_.getFinalTransformation().cast<double>());
    rmatchingTimer.stop();

    // No explicit way to get this ratio from icp: Compute the inlier ratio.
    TimerSwitchable corrTimer("Multisession 1.3 Find correspondence in refinement.");
    corrEstimator_.setInputSource(warpSrcCloud);
    pcl::Correspondences corr;
    corrEstimator_.determineCorrespondences(corr, globalMatcherResolution_);
    const double inlierRatio = static_cast<double>(corr.size()) / warpSrcCloud->size();
    corrTimer.stop();

    bool isIcpSuccess = false;
    const double meanDistance = gicpSolver_.getFitnessScore(globalMatcherResolution_);
    const double allDistance = gicpSolver_.getFitnessScore();
    if (gicpSolver_.hasConverged() && meanDistance < 0.5*globalMatcherResolution_ && inlierRatio > 0.6) {
      isIcpSuccess = true;
      LOG(INFO) << "ICP successful, id, inlier-ratio, filtered, all disance (source <-> target): " 
        << frameId << ", " << inlierRatio << ", "
        << meanDistance<< ", " << allDistance << "[m]" << std::endl;

      // This is an inlier, get the measurement.
      T_Wprev_Scur = T_icp;
    } else {
      LOG(WARNING) << "ICP failed, id: " << frameId << ", " << inlierRatio << ", "
        << meanDistance << ", " << allDistance << "[m]" << std::endl;
    }

    if (isIcpSuccess && multisessionCallback_) {
      multisessionCallback_(frameId, T_Wprev_Scur);
      isInitialized_ = true;
    }
    #ifndef NDEBUG
    saveVisualization(*srcCloud, *prevMapCloudPtr_, T_Wprev_Scur, frameId);
    #endif

    if (publishCallback_ && isIcpSuccess) {
      // Note that, the pointCloud is in {S_cur} and prevMap_ is in {W_prev}
      publishCallback_(meas.timeStamp, T_Wprev_Scur, meas.measurement.pointCloud, prevMap_);
    }
    isRunningMatcher_ = false;
    msTimer.stop();
  }
}

void MultisessionSlam::setMultisessionCallback(const MultisessionCallback& multisessionCallback) {
  multisessionCallback_ = multisessionCallback;
}

void MultisessionSlam::setPublishCallback(const PublishCallback& publishCallback) {
  publishCallback_ = publishCallback;
}

bool MultisessionSlam::stateUpdateCallback(const State &state) {
  {
    std::lock_guard _(stateMtx_);
    T_WprevWcur_ = state.T_WprevWcur;

    #ifndef NDEBUG
    Eigen::AngleAxisd aa(T_WprevWcur_.q());
    Eigen::Vector3d rvecPrint = (180.0/M_PI) * (aa.angle()*aa.axis());
    DLOG(INFO) << "Multi-session extrinsic (T_WprevWcur) updated: "  
      << T_WprevWcur_.r()(0) << ", " << T_WprevWcur_.r()(1) << ", " << T_WprevWcur_.r()(2) << "[m]  "
      << rvecPrint(0) << ", " << rvecPrint(1) << ", " << rvecPrint(2) << "[deg].";
    #endif
  }

  return true;
}

bool MultisessionSlam::transformPointCloud(double translationX, double translationY, double translationZ,
                                           double roll, double pitch, double yaw,
                                           pcl::PointCloud<pcl::PointXYZ>::Ptr pointCloud) {
  Eigen::Quaterniond q_debug =
    Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX());
  q_debug.normalize();
  Eigen::Matrix3d R_debug = q_debug.toRotationMatrix();
  Eigen::Matrix4f T_debug = Eigen::Matrix4f::Identity();
  T_debug.topLeftCorner<3,3>() = R_debug.cast<float>();
  T_debug(0,3) = translationX;
  T_debug(1,3) = translationY;
  T_debug(2,3) = translationZ;

  pcl::PointCloud<pcl::PointXYZ> tmp;
  pcl::transformPointCloud(*pointCloud, tmp, T_debug);
  pointCloud->swap(tmp);

  return true;
}

} // namespace okvis