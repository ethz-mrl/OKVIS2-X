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
 * @file MultisessionSlam.hpp
 * @brief Header file for the MultisessionSlam (w/ global point matching) class.
 * @author Jaehyung Jung
 */

#ifndef INCLUDE_OKVIS_MULTISESSIONSLAM_HPP_
#define INCLUDE_OKVIS_MULTISESSIONSLAM_HPP_

#include <filesystem>

#include <okvis/kinematics/Transformation.hpp>
#include <okvis/assert_macros.hpp>
#include <okvis/mapTypedefs.hpp>
#include <okvis/Measurements.hpp>
#include <okvis/threadsafe/ThreadsafeQueue.hpp>
#include <okvis/timing/Timer.hpp>
#include <okvis/ViInterface.hpp>
#include <okvis/Parameters.hpp>

#include <kiss_matcher/KISSMatcher.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/common/transforms.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/gicp.h>
#include <pcl/filters/voxel_grid.h>

namespace okvis {

class MultisessionSlam
{
  public:
    OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

    MultisessionSlam(const MultisessionParameters& parameters, const std::string& savePath=".");

    ~MultisessionSlam();

    /**
     * \brief Global pose measurement callback.
     * @param id  Frame id.
     * @param T_WprevScur  The multisession measurement T_{Wprev}{Scur}.
     * @return Returns true normally.
     */
    typedef std::function<bool(const uint64_t& id,
                               const kinematics::Transformation& T_WprevScur)> MultisessionCallback;

    /**
     * \brief Matched point publish callback.
     * @param timestamp The timestamp of the source point cloud.
     * @param T_WprevScur The multisession pose measurement that tgtPoints = T_{Wprev}{Scur} * srcPoints.
     * @param srcPoints The source point cloud.
     * @param tgtPoints The template point cloud (map).
     */
    typedef std::function<void(const okvis::Time& timestamp, const okvis::kinematics::Transformation& T_WprevScur,
                               const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& srcPoints,
                               const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& tgtPoints)> PublishCallback;

    /// \brief setBlocking for sync/async processing.
    inline void setBlocking(bool blocking) { blocking_ = blocking; }

    /**
     * \brief Global matching from KISS-matcher
     * @param[in] srcPoints The source (submap) pointclouds
     * @param[out] T_tgt_src T_{target(map)}{source(submap)}
     * @param[in] isVerbose Whether print the log or not
     * \return The number of points used in the matching
     */
    size_t globalMatching(const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& srcPoints,
      okvis::kinematics::Transformation& T_tgt_src, bool isVerbose = false);
    
    /**
     * \brief Visualize the registration result.
     * @param srcCloud The source point cloud.
     * @param tgtCloud The target point cloud.
     * @param T_tgt_src so that tgtCloud = T_tgt_src * srcCloud.
     * @param id Submap (where the point cloud referenced at) frame id.
     * @param isGui Whether to visualize the matching result in GUI.
     */
      
    void saveVisualization(const pcl::PointCloud<pcl::PointXYZ>& srcCloud,
                           const pcl::PointCloud<pcl::PointXYZ>& tgtCloud,
                           const okvis::kinematics::Transformation& T_tgt_src,
                           const uint64_t& id = 0,
                           bool isGui = false);

    /**
     * \brief A helper function for converting.
     * @param[in] cloud The point cloud to convert to std::vector.
     * @param[out] vec The Point clound converted from the input.
     */
    bool pcl2vector(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                    std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& vec);

    /**
     * \brief A helper function for (reverse) converting.
     * @param[in] vec The point cloud to conver to pcl::PointCloud.
     * @param[out] cloud The point cloud converted from the input.
     */
    bool vector2pcl(const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& vec,
                    pcl::PointCloud<pcl::PointXYZ>& cloud);

    /**
     * \brief Add submap from submappingInterface.
     * @param submapId The submap frame id the point cloud referenced at.
     * @param T_WS The pose of the submap T_{WcurScur}.
     * @param pointCloud The point cloud that was integrated into the submap.
     */
    bool addSubmap(const uint64_t& submapId, const kinematics::Transformation& T_WS,
                   const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& pointCloud);

    /// \brief Set global pose matching callback to ThreadedSlam.
    void setMultisessionCallback(const MultisessionCallback& multisessionCallback);

    /// \brief Set the publish callback to visualize matched points.
    void setPublishCallback(const PublishCallback& publishCallback);

    /// \brief time to go home.
    void stopThreading();

    /**
     * \brief This is for validation check of the global matcher.
     * @param state The estimated state from the real-time optimization.
     */
    bool stateUpdateCallback(const State &state);

    /// \brief getter for the flag.
    bool isRunningMatcher() { return isRunningMatcher_; }

  private:
    std::atomic_bool blocking_; ///< Blocking or non-blocking operation mode?

    std::atomic_bool shutdown_; ///< True if shutdown requested.

    std::thread processingThread_; ///< The meain thread.
  
    kiss_matcher::KISSMatcher matcher_; ///< the global registration.

    pcl::PointCloud<pcl::PointXYZ>::Ptr prevMapCloudPtr_; ///< pcl format.

    // The previous session's map.
    std::vector<Eigen::Vector3f> prevMapStd_; ///< interface with KISS-Matcher.
    std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> prevMap_;  ///< for OKVIS2-X

    std::mutex stateMtx_; ///< mutex for the state update.

    // The multi-session extrinsic.
    okvis::kinematics::Transformation T_WprevWcur_; ///< T_{W in previous session}{W in current session}

    const std::string savePath_; ///< save path for src, tgt, warped-src for debugging.

    /// \brief Structure for submap data.
    struct Submap {
      // Due to pointCloud.
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW

      uint64_t id; ///< The submap frame id.
      kinematics::Transformation T_WS; ///< T_{Wcur}{Scur}
      std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>> pointCloud; ///< pointcloud that was integrated.

      Submap(const uint64_t& id_ = 0,
             const kinematics::Transformation& T_WS_ = kinematics::Transformation(Eigen::Matrix4d::Identity()),
             const std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f>>& pointCloud_ = {})
            : id(id_), T_WS(T_WS_), pointCloud(std::move(pointCloud_)) {}
    };

    /// \brief Submap measurements.
    typedef Measurement<Submap> SubmapMeasurement;

    /// \brief the callback.
    MultisessionCallback multisessionCallback_;

    /// \brief the publish callback.
    PublishCallback publishCallback_;

    /// \brief Submap measurement queue received in the first place.
    okvis::threadsafe::Queue<SubmapMeasurement, Eigen::aligned_allocator<SubmapMeasurement>> submapMeasurementQueue_;

    /// \brief the main while loop.
    void processing();

    /**
     * \brief A helper function to give colors to point clouds.
     * @param[in] pc The input point cloud.
     * @param[out] pc The output colored point cloud.
     * @param[in] color RGB color.
     */
    void colorize(const pcl::PointCloud<pcl::PointXYZ>& pc,
                  pcl::PointCloud<pcl::PointXYZRGB>& pc_colored,
                  const std::vector<int>& color);

    /// \brief a wrapper for the global matcher.
    void processSubmap(const SubmapMeasurement& meas);

    /**
     * \brief Set arbitary offset to the map for debugging. Inputs are meters and radians.
     * @param[in] translationX Translation in the x-direction in meter.
     * @param[in] translationY Translation in the y-direction in meter.
     * @param[in] translationZ Translation in the z-direction in meter.
     * @param[in] roll Roll angle in radian.
     * @param[in] pitch Pitch angle in radian.
     * @param[in] yaw Yaw angle in radian.
     * @param[in,out] pointCloud The input and transformed point cloud.
     */
    bool transformPointCloud(double translationX, double translationY, double translationZ,
                             double roll, double pitch, double yaw,
                             pcl::PointCloud<pcl::PointXYZ>::Ptr pointCloud);

    /// \brief the downsampling voxel resolution for the submap.
    const double localMatcherResolution_ = 0.1;

    /// \brief the downsampling voxel resolution for the map.
    const double globalMatcherResolution_ = 0.2;

    /// \brief The Generalized-ICP solver for refinement.
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicpSolver_;

    /// \brief Pointcloud downsampler.
    pcl::VoxelGrid<pcl::PointXYZ> downsampleVoxelGrid_;

    /// \brief whether the matcher is running or not.
    std::atomic_bool isRunningMatcher_ = false;

    /// \brief Correspondence estimator to compute the inlier ratio.
    pcl::registration::CorrespondenceEstimation<pcl::PointXYZ, pcl::PointXYZ> corrEstimator_;

    /// \brief Whether the first global pose has been provided.
    bool isInitialized_ = false;

}; // class MultisessionSlam
} // namespace okvis

#endif // INCLUDE_OKVIS_MULTISESSIONSLAM_HPP_