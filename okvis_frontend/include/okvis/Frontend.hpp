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
 * @file Frontend.hpp
 * @brief Header file for the Frontend class.
 * @author Andreas Forster
 * @author Stefan Leutenegger
 */

#ifndef INCLUDE_OKVIS_FRONTEND_HPP_
#define INCLUDE_OKVIS_FRONTEND_HPP_

#include <atomic>
#include <mutex>
#include <thread>

// DBoW2
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-variable"
#include <DBoW2/DBoW2.h>
#pragma GCC diagnostic pop
#include <DBoW2/FSuperEvent.hpp>
#include <DBoW2/FBrisk.hpp>

#include <okvis/Component.hpp>
#include <okvis/ViFrontendInterface.hpp>
#include <okvis/ViSlamBackend.hpp>
#include <okvis/assert_macros.hpp>
#include <okvis/timing/Timer.hpp>

/// \brief okvis Main namespace of this package.
namespace okvis {

/**
 * @brief A frontend using BRISK features
 */
class Frontend : public ViFrontendInterface {
 public:
  OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /**
   * @brief Constructor.
   * @param numCameras Number of cameras in the sensor configuration.
   * @param dBowVocDir The directory containing the DBoW vocabulary.
   */
  Frontend(size_t numCameras, std::string dBowVocDir, size_t numEventCameras = 0);
  virtual ~Frontend() override;

  /**
   * @brief Load another, previously saved VI-SLAM component.
   * @param filename Filename.
   * @param imuParameters Imu parameters of the loaded component.
   * @param nCameraSystem Multi-camera configuration of the loaded component.
   * @param componentFixed Should the component be treated as fixed?
   * @return True on success.
   */
  bool loadComponent(std::string filename,
                     const ImuParameters &imuParameters,
                     const cameras::NCameraSystem &nCameraSystem,
                     bool componentFixed = true);

  ///@{
  /**
   * @brief Detection and descriptor extraction on a per image basis.
   * @remark This method is threadsafe.
   * @param cameraIndex Index of camera to do detection and description.
   * @param frameOut    Multiframe containing the frames.
   *                    Resulting keypoints and descriptors are saved in here.
   * @param T_WC        Pose of camera with index cameraIndex at image capture time.
   * @param[in] keypoints If the keypoints are already available from a different source, provide
   *                      them here in order to skip detection.
   * @warning Using keypoints from a different source is not yet implemented.
   * @return True if successful.
   */
  virtual bool detectAndDescribe(size_t cameraIndex,
                                 std::shared_ptr<okvis::MultiFrame> frameOut,
                                 const okvis::kinematics::Transformation& T_WC,
                                 const std::vector<cv::KeyPoint> * keypoints) override final;

  ///@{
  /**
   * @brief Detection and descriptor extraction for batched processing.
   * @remark This method is not threadsafe.
   * @param frameOut    Multiframe containing the frames.
   *                    Resulting keypoints and descriptors are saved in here.
   * @param prepareVisualization Convert event stream into displayable image
   * @return True if successful.
   */
  virtual bool detectAndDescribeEventStreamBatched(std::shared_ptr<okvis::MultiFrame> frameOut,
    bool prepareVisualization=false) override final;

  /**
   * @brief Matching as well as initialization of landmarks and state.
   * @warning This method is not threadsafe.
   * @warning This method uses the estimator. Make sure to not access it in another thread.
   * @param estimator       Estimator.
   * @param params          Configuration parameters.
   * @param framesInOut     Multiframe including the descriptors of all the keypoints.
   * @param kfPrior         A prior to trigger new keyframe from other criteria (e.g. LiDAR overlap)
   * @param[out] asKeyframe Should the frame be a keyframe?
   * @return True if successful.
   */
  virtual bool dataAssociationAndInitialization(
      Estimator& estimator,
      const okvis::ViParameters & params,
      std::shared_ptr<okvis::MultiFrame> framesInOut, bool kfPrior, bool* asKeyframe) override final;

  /**
   * @brief Propagates pose, speeds and biases with given IMU measurements.
   * @see okvis::ceres::ImuError::propagation()
   * @remark This method is threadsafe.
   * @param[in] imuMeasurements All the IMU measurements.
   * @param[in] imuParams The parameters to be used.
   * @param[inout] T_WS_propagated Start pose.
   * @param[inout] speedAndBiases Start speed and biases.
   * @param[in] t_start Start time.
   * @param[in] t_end End time.
   * @param[out] covariance Covariance for GIVEN start states.
   * @param[out] jacobian Jacobian w.r.t. start states.
   * @return True on success.
   */
  virtual bool propagation(const okvis::ImuMeasurementDeque & imuMeasurements,
                           const okvis::ImuParameters & imuParams,
                           okvis::kinematics::Transformation& T_WS_propagated,
                           okvis::SpeedAndBias & speedAndBiases,
                           const okvis::Time& t_start, const okvis::Time& t_end,
                           Eigen::Matrix<double, 15, 15>* covariance,
                           Eigen::Matrix<double, 15, 15>* jacobian) const override final;

  ///@}
  /// @name Getters related to the BRISK detector
  /// @{

  /// @brief Get the number of octaves of the BRISK detector.
  size_t getBriskDetectionOctaves() const {
    return briskDetectionOctaves_;
  }

  /// @brief Get the detection threshold of the BRISK detector.
  double getBriskDetectionThreshold() const {
    return briskDetectionThreshold_;
  }

  /// @brief Get the absolute threshold of the BRISK detector.
  double getBriskDetectionAbsoluteThreshold() const {
    return briskDetectionAbsoluteThreshold_;
  }

  /// @brief Get the maximum amount of keypoints of the BRISK detector.
  size_t getBriskDetectionMaximumKeypoints() const {
    return briskDetectionMaximumKeypoints_;
  }

  ///@}
  /// @name Getters related to the BRISK descriptor
  /// @{

  /// @brief Get the rotation invariance setting of the BRISK descriptor.
  bool getBriskDescriptionRotationInvariance() const {
    return briskDescriptionRotationInvariance_;
  }

  /// @brief Get the scale invariance setting of the BRISK descriptor.
  bool getBriskDescriptionScaleInvariance() const {
    return briskDescriptionScaleInvariance_;
  }

  ///@}
  /// @name Other getters
  /// @{

  /// @brief Get the matching threshold.
  float getBriskMatchingThreshold() const {
    return briskMatchingThreshold_;
  }

  /// @brief Get the area overlap threshold under which a new keyframe is inserted.
  float getKeyframeInsertionOverlapThershold() const {
    return keyframeInsertionOverlapThreshold_;
  }

  /// @brief Returns true if the initialization has been completed (RANSAC with actual translation)
  bool isInitialized() {
    return isInitialized_;
  }

  /// @}
  /// @name Setters related to the BRISK detector
  /// @{

  /// @brief Set the number of octaves of the BRISK detector.
  void setBriskDetectionOctaves(size_t octaves) {
    briskDetectionOctaves_ = octaves;
    initialiseBriskFeatureDetectors();
  }

  /// @brief Set the detection threshold of the BRISK detector.
  void setBriskDetectionThreshold(double threshold) {
    briskDetectionThreshold_ = threshold;
    initialiseBriskFeatureDetectors();
  }

  /// @brief Set the absolute threshold of the BRISK detector.
  void setBriskDetectionAbsoluteThreshold(double threshold) {
    briskDetectionAbsoluteThreshold_ = threshold;
    initialiseBriskFeatureDetectors();
  }

  /// @brief Set the maximum number of keypoints of the BRISK detector.
  void setBriskDetectionMaximumKeypoints(size_t maxKeypoints) {
    briskDetectionMaximumKeypoints_ = maxKeypoints;
    initialiseBriskFeatureDetectors();
  }

  /// @}
  /// @name Setters related to the BRISK descriptor
  /// @{

  /// @brief Set the rotation invariance setting of the BRISK descriptor.
  void setBriskDescriptionRotationInvariance(bool invariance) {
    briskDescriptionRotationInvariance_ = invariance;
    initialiseBriskFeatureDetectors();
  }

  /// @brief Set the scale invariance setting of the BRISK descriptor.
  void setBriskDescriptionScaleInvariance(bool invariance) {
    briskDescriptionScaleInvariance_ = invariance;
    initialiseBriskFeatureDetectors();
  }

  /// @brief Set parameters for SuperEvent
  void setSuperEventParameters(const SuperEventParameters& params) {
    superEventParameters_ = params;
    if (numEventCameras_ > 0) {
      initialiseSuperEvent();
    }
  }

#ifdef OKVIS_HAVE_SUPEREVENT
  /// @brief Get reference of time surface generator so we can pass the events directly there without copying/ sync. processing.
  superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& getTsGeneratorRef() const {
    if (numEventCameras_ > 0) {
      return eventFeatureDetectorAndDescriptorPtr_->getTsGeneratorRef();
    }
    else {
      throw std::runtime_error("No time surface generator available without event cameras.");
    }
  }
#endif

  ///@}
  /// @name Other setters
  /// @{

  /// @brief Set the matching threshold.
  void setBriskMatchingThreshold(double threshold) {
    briskMatchingThreshold_ = static_cast<float>(threshold);
  }

  /// @brief Set the area overlap threshold under which a new keyframe is inserted.
  void setKeyframeInsertionOverlapThreshold(float threshold) {
    keyframeInsertionOverlapThreshold_ = threshold;
  }

  void setRansacMinInlierRatio(double ransac_min_inlier_ratio) {
    ransac_threshold_ = ransac_min_inlier_ratio;
  }
  /// @}

  /// \brief Stop all CNN background threads.
  void endCnnThreads();

  /// \brief Clears and resets everything (so you can re-start).
  void clear();

private:

  /**
   * @brief   feature detectors with the current settings.
   *          The vector contains one for each camera to ensure that there are no problems with
   *          parallel detection.
   * @warning Lock with featureDetectorMutexes_[cameraIndex] when using the detector.
   */
  std::vector<std::shared_ptr<cv::FeatureDetector> > featureDetectors_;
  /**
   * @brief   feature descriptors with the current settings.
   *          The vector contains one for each camera to ensure that there are no problems with
   *          parallel detection.
   * @warning Lock with featureDetectorMutexes_[cameraIndex] when using the descriptor.
   */
  std::vector<std::shared_ptr<cv::DescriptorExtractor> > descriptorExtractors_;

#ifdef OKVIS_HAVE_SUPEREVENT
  /// \brief Feature descriptor and detector in the event stream 
  std::shared_ptr<superevent::SuperEvent> eventFeatureDetectorAndDescriptorPtr_;
#endif

  /// Mutexes for feature detectors and descriptors.
  std::vector<std::unique_ptr<std::mutex> > featureDetectorMutexes_;

  /// Atomic because ThreadedSlam::addLidarMeasurement() reads it from the dataset reader
  /// thread to decide whether to queue rays, while the processing thread writes it.
  std::atomic<bool> isInitialized_;        ///< Is the pose initialised?
  const size_t numCameras_;   ///< Number of cameras in the configuration.
  const size_t numEventCameras_;  ///< Number of event cameras in the configuration.

  /// @name BRISK detection parameters
  /// @{

  size_t briskDetectionOctaves_;            ///< The set number of brisk octaves.
  double briskDetectionThreshold_;          ///< The set BRISK detection threshold.
  double briskDetectionAbsoluteThreshold_;  ///< The set BRISK absolute detection threshold.
  size_t briskDetectionMaximumKeypoints_;   ///< The set maximum number of keypoints.

  /// @}
  /// @name BRISK descriptor extractor parameters
  /// @{

  bool briskDescriptionRotationInvariance_; ///< The set rotation invariance setting.
  bool briskDescriptionScaleInvariance_;    ///< The set scale invariance setting.

  ///@}
  /// @name BRISK matching parameters
  ///@{

  float briskMatchingThreshold_; ///< The set BRISK matching threshold.

  ///@}

  /**
   * @brief If the hull-area around all matched keypoints of the current frame (with existing
   *        landmarks)
   *        divided by the hull-area around all keypoints in the current frame is lower than
   *        this threshold it should be a new keyframe.
   * @see   doWeNeedANewKeyframe()
   */
  float keyframeInsertionOverlapThreshold_;  //0.55

  ///@}
  /// @name SuperEventParameters
  ///@{
  SuperEventParameters superEventParameters_;

  /**
   * @brief Decision whether a new frame should be keyframe or not, based on overlap heuristic.
   * @param estimator     const reference to the estimator.
   * @param currentFrame  Keyframe candidate.
   * @return True if it should be a new keyframe.
   */
  bool doWeNeedANewKeyframe(const Estimator& estimator,
                            std::shared_ptr<okvis::MultiFrame> currentFrame);

  /**
   * @brief Match a new multiframe to existing keyframes
   * @tparam MATCHING_ALGORITHM Algorithm to match new keypoints to existing landmarks
   * @warning As this function uses the estimator it is not threadsafe
   * @param      estimator              Estimator.
   * @param[in]  params                 Parameter struct.
   * @param[in]  currentFrameId         ID of the current frame that should be matched against
   *                                    keyframes.
   * @param[in]  loopClosureLandmarksToUseExclusively Use these landmarks exclusively, if supplied.
   * @param[out] usedLmIds Which loop landmarks were actually added to the graph for debugging purpose.
   * @return The number of matches in total.
   */
  template<class CAMERA_GEOMETRY>
  int matchToMap(Estimator& estimator,
                 const okvis::ViParameters& params,
                 const uint64_t currentFrameId,
                 const std::set<LandmarkId>* loopClosureLandmarksToUseExclusively = nullptr,
                 std::set<LandmarkId>* usedLmIds = nullptr);

  /**
   * @brief Match the frames inside the multiframe to each other to initialise new landmarks.
   * @tparam MATCHING_ALGORITHM Algorithm to match new keypoints to existing landmarks.
   * @warning As this function uses the estimator it is not threadsafe.
   * @param estimator Estimator.
   * @param multiFrame Multiframe containing the frames to match.
   * @param params The VI parameters.
   * @param asKeyframe Whether this is a keyframe.
   */
  template<class CAMERA_GEOMETRY>
  void matchStereo(Estimator& estimator,
                   std::shared_ptr<okvis::MultiFrame> multiFrame,
                   const okvis::ViParameters& params,
                   bool asKeyframe);

  /// \brief DBoW for loop closure
  /// https://en.cppreference.com/w/cpp/language/pimpl
  class DBowBrisk;
  class DBowSE;

  std::unique_ptr<DBowBrisk> dBowBrisk_; ///< DBoW object (PIMPL).
  std::unique_ptr<DBowSE> dBowSE_; ///< DBoW object (PIMPL).

  /**
   * @brief Get filtered DBoW query.
   * @param[in] dBow DBoW database to use.
   * @param[in] features Features to match against DBoW.
   * @param[out] stateIds Resulting matching (keyframe) pose IDs with corresponding scores.
   * @return Number of matching keyframes.
   */
  template <typename DBoWType, typename DescriptorType>
  int getFilteredDBoWResult(const std::unique_ptr<DBoWType> &dBow,
                            const std::vector<std::vector<DescriptorType>> &features,
                            std::vector<std::tuple<StateId, double, bool, bool>> &stateIds,
                            const double dbow_threshold) const
  {
    // If we merge with existing vector, we need to resort it in the end
    bool finalSortingRequired = stateIds.size() > 0;

    DBoW2::QueryResults dBoWResult;
    dBow->database.query(features, dBoWResult, -1); // get all matches
    DBoW2::QueryResults dBoWResultOrig = dBoWResult;
    // the query only returns the entries sharing a word with the features: add the others with zero score, so that
    // dBoWResult sorted by id can be indexed by entry id
    std::set<uint64_t> returnedIds;
    for (const DBoW2::Result &result : dBoWResultOrig) returnedIds.insert(result.Id);
    for (uint64_t id = 0; id < dBow->poseIds.size(); ++id) {
      if (!returnedIds.count(id)) dBoWResult.push_back(DBoW2::Result(id, 0.0));
    }
    // sort ascending -- we want to match oldest...
    std::sort(dBoWResult.begin(),
              dBoWResult.end(),
              [](const DBoW2::Result &lhs, const DBoW2::Result &rhs) { return lhs.Id < rhs.Id; });

    // nonmax suppression
    std::set<uint64_t> ids;
    std::set<uint64_t> suppressedIds;
    const size_t numKeyframes = dBoWResultOrig.size();
    int nonmaxRadius = 5;
    for (size_t f = 0; f < numKeyframes; ++f) {
      const double score = dBoWResultOrig[f].Score;
      const uint64_t id = dBoWResultOrig[f].Id;
      if (id >= dBoWResult.size())
        continue;
      if (score < dbow_threshold) {
        break;
      }
      // check suppressed:
      if (suppressedIds.count(id)) {
        continue;
      }
      // check maximum
      bool isMax = true;
      for (int a = std::max(0, int(id) - nonmaxRadius);
          a <= (std::min(int(dBoWResult.size())-1, int(id) + nonmaxRadius));
          ++a) {
        if (dBoWResult[a].Score > score) {
          isMax = false;
        }
      }
      if (!isMax) {
        continue;
      }

      // suppress
      for (int a = std::max(0, int(id) - nonmaxRadius);
          a <= (std::min(int(dBoWResult.size())-1, int(id) + nonmaxRadius));
          ++a) {
        suppressedIds.insert(a);
      }

      // use
      ids.insert(id);
    }

    for (size_t id : ids) {

      // start with oldest keyframe match
      const double p = dBoWResult.at(id).Score;

      // get old multiframe
      uint64_t poseId = dBow->poseIds.at(id);

      if constexpr (std::is_same<DBoWType, DBowBrisk>::value) {
        // Mark as image match for logging
        stateIds.push_back(std::make_tuple(StateId(poseId),p,true,false));
      } else {
        // Mark as event match for logging
        static_assert(std::is_same<DBoWType, DBowSE>::value);
        stateIds.push_back(std::make_tuple(StateId(poseId),p,false,true));
      }
    }

    if (finalSortingRequired) {
      // Sort IDs ascending
      std::sort(stateIds.begin(), stateIds.end(), [](auto &lhs, auto &rhs)
          { if (std::get<0>(lhs) != std::get<0>(rhs)) {
              return std::get<0>(lhs) < std::get<0>(rhs);}
            // If tie, sort by descending score and set both bools
            std::get<2>(lhs) = true;
            std::get<2>(rhs) = true;
            std::get<3>(rhs) = true;
            std::get<3>(lhs) = true;
            return std::get<1>(lhs) < std::get<1>(rhs);
          });
      // Combine as union (unique removes second occurence)
      std::unique(stateIds.begin(), stateIds.end(),
          [](const auto &lhs, const auto &rhs) {
            return std::get<0>(lhs) == std::get<0>(rhs);
          });
    }

    return stateIds.size();
  }

  /**
   * @brief Verifies a recognised place with 3D2D matching, ransac, and nonlinear pose refinement.
   * @param[in] estimator Estimator.
   * @param[in] params The VI parameters.
   * @param[in] framesInOut Current multiframe.
   * @param[in] oldFrame Old multiframe to match against.
   * @param[out] T_Sold_Snew The relative pose found.
   * @param[out] H Information matrix corresponding to T_Sold_Snew.
   * @param[in] minInliers Minimum number of inliers required.
   */
  bool verifyRecognisedPlace(const Estimator &estimator,
                             const okvis::ViParameters &params,
                             const std::shared_ptr<const MultiFrame> framesInOut,
                             const std::shared_ptr<const MultiFrame> oldFrame,
                             kinematics::Transformation &T_Sold_Snew,
                             Eigen::Matrix<double, 6, 6>& H,
                             int minInliers = 10);

  /**
   * @brief Perform 3D/2D RANSAC.
   * @warning As this function uses the estimator it is not threadsafe.
   * @param estimator       Estimator.
   * @param nCameraSystem   Camera configuration and parameters.
   * @param currentFrame    Frame with the new potential matches.
   * @param initializePose  Initialize the pose from RANSAC?
   * @param removeOutliers  Remove observation of outliers in estimator.
   * @return True on success.
   */
  bool runRansac3d2d(Estimator &estimator,
                    const okvis::cameras::NCameraSystem &nCameraSystem,
                    std::shared_ptr<okvis::MultiFrame> currentFrame,
                    bool initializePose,
                    bool removeOutliers);
  /**
   * @brief Remove outliers on current frame.
   * @warning As this function uses the estimator it is not threadsafe.
   * @param estimator       Estimator.
   * @param nCameraSystem   Camera configuration and parameters.
   * @param currentFrame    Frame with the new potential matches.
   * @return Number of inliers.
   */
  template <class CAMERA_GEOMETRY>
  int removeOutliers(Estimator &estimator,
                     const okvis::cameras::NCameraSystem &nCameraSystem,
                     std::shared_ptr<okvis::MultiFrame> currentFrame);

  /**
   * @brief Perform 2D/2D RANSAC.
   * @warning As this function uses the estimator it is not threadsafe.
   * @param estimator         Estimator.
   * @param params            Parameter struct.
   * @param currentFrameId    ID of the new multiframe containing matches with the frame with ID
   *                          olderFrameId.
   * @param olderFrameId      ID of the multiframe to which the current frame has been matched
   *                          against.
   * @param initializePose    If the pose has not yet been initialised should the function try to
   *                          initialise it.
   * @param removeOutliers    Remove observation of outliers in estimator.
   * @param[out] rotationOnly Was the rotation only RANSAC model enough to explain the matches.
   * @return Number of inliers.
   */
  int runRansac2d2d(Estimator& estimator,
                    const okvis::ViParameters& params, uint64_t currentFrameId,
                    uint64_t olderFrameId, bool initializePose,
                    bool removeOutliers, bool &rotationOnly);

  /// (re)instantiates feature detectors and descriptor extractors. Used after settings changed or
  /// at startup.
  void initialiseBriskFeatureDetectors();
  void initialiseSuperEvent();

  /// \brief Classification network for keypoints (if enabled).
  std::vector<std::shared_ptr<Network>> networks_;

  /**
   * @brief Match the frames to older, co-visible frames and triangulate.
   * @tparam CAMERA_GEOMETRY The camera geometry type to use.
   * @warning As this function uses the estimator it is not threadsafe.
   * @param estimator Estimator.
   * @param params The VI parameters.
   * @param currentFrameId Current frame ID.
   * @param[out] rotationOnly Result obtained matches with rotation-only RANSAC.
   */
  template<class CAMERA_GEOMETRY>
  int matchMotionStereo(Estimator &estimator, const okvis::ViParameters &params,
                        const uint64_t currentFrameId, bool &rotationOnly);

  /// \brief Helper struct (internally) for landmarks to match.
  struct LandmarkToMatch {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Vector3d p_W; ///< 3D point in World coordinates.
    cv::Mat descriptors; ///< All its descriptors.
    std::vector<KeypointIdentifier> kids; ///< All its observations.
    Eigen::Matrix3Xd e_W; ///< All directions in W-coords of the observations.
    Eigen::Matrix3Xd r_W; ///< Image centres of all the observations (W-coords).
    bool is3d = false; ///< Determine whether treated as 3D initialised.
    Eigen::Vector2d projection; ///< 2D projection location in pixels.
    bool ignore = false; ///< Ignore if classified as sky / person.
  };

  /**
   * @brief Parallelisable sub-part of matchToMap -- proper 3D points..
   * @tparam CAMERA_GEOMETRY The camera geometry type to use.
   * @param threadIdx Thread index.
   * @param numThreads Total number of threads to use.
   * @param estimator Estimator.
   * @param params The VI parameters.
   * @param currentFrameId Current frame ID.
   * @param loopClosureLandmarksToUseExclusively Only use these, if not nullptr.
   * @param T_WS1 Pose guess.
   * @param landmarksToMatch Landmarks to be matched against.
   * @param numKeypoints Number of keypoints (in image im)
   * @param pointMap Current map.
   * @param im The image idx.
   * @param multiFrame current multiFrame.
   * @param[out] distances Distances of landmarks.
   * @param[out] lmIds matched landmark IDs.
   * @param[out] hps_W matched landmarks (homogeneous) positions.
   * @param[out] ctrs Number of matches (by im).
   * @param[out] reprErrs Reprojection errors (by im).
   */
  template<class CAMERA_GEOMETRY>
  void matchToMapByThread(
      size_t threadIdx, size_t numThreads, const Estimator &estimator,
      const okvis::ViParameters& params, const uint64_t currentFrameId,
      const std::set<LandmarkId>* loopClosureLandmarksToUseExclusively,
      const kinematics::Transformation& T_WS1,
      const AlignedMap<LandmarkId, LandmarkToMatch>& landmarksToMatch,
      size_t numKeypoints,
      const MapPoints& pointMap, size_t im, const MultiFramePtr&  multiFrame,
      std::vector<float>& distances, std::vector<LandmarkId>& lmIds,
      AlignedVector<Eigen::Vector4d>& hps_W, std::vector<size_t>& ctrs,
      std::vector<double>& reprErrs) const;

  /**
   * @brief Parallelisable sub-part of matchToMap -- unitialised points.
   * @tparam CAMERA_GEOMETRY The camera geometry type to use.
   * @param threadIdx Thread index.
   * @param numThreads Total number of threads to use.
   * @param estimator Estimator.
   * @param params The VI parameters.
   * @param currentFrameId Current frame ID.
   * @param loopClosureLandmarksToUseExclusively Only use these, if not nullptr.
   * @param T_WS1 Pose guess.
   * @param landmarksToMatch Landmarks to be matched against.
   * @param numKeypoints Number of keypoints (in image im)
   * @param pointMap Current map.
   * @param im The image idx.
   * @param multiFrame current multiFrame.
   * @param[out] distances Distances of landmarks.
   * @param[out] lmIds matched landmark IDs.
   * @param[out] hps_W matched landmarks (homogeneous) positions.
   * @param[out] ctrs Number of matches (by im).
   */
  template<class CAMERA_GEOMETRY>
  void matchToMapByThreadUnitialised(
      size_t threadIdx, size_t numThreads, const Estimator &estimator,
      const okvis::ViParameters& params, const uint64_t currentFrameId,
      const std::set<LandmarkId>* loopClosureLandmarksToUseExclusively,
      const kinematics::Transformation& T_WS1,
      const AlignedMap<LandmarkId, LandmarkToMatch>& landmarksToMatch,
      size_t numKeypoints,
      const MapPoints& pointMap, size_t im, const MultiFramePtr&  multiFrame,
      std::vector<float>& distances, std::vector<LandmarkId>& lmIds,
      AlignedVector<Eigen::Vector4d>& hps_W, std::vector<size_t>& ctrs) const;

  /// \brief Draw loop-closured landmarks onto the images.
  cv::Mat drawLoopclosureLandmarks(const MultiFrame& frame, const std::set<LandmarkId>& lmIds);

  std::atomic_bool trackingLost_; ///< Is the tracking currently lost?

  /// \brief Hacky: remember which CNNs are running on what frame.
  std::map<StateId,std::vector<std::thread*>> cnnThreads_;

  AlignedVector<Component> components_; ///< Loaded other components.
  std::vector<std::unique_ptr<DBowBrisk>> componentDBowsBrisk_; ///< Corresponding DBoWs for place recogn. (frames)
  std::vector<std::unique_ptr<DBowSE>> componentDBowsSE_; ///< Corresponding DBoWs for place recogn. (events)
  std::vector<bool> componentsFixed_; ///< Which ones of the other comp's are to be treated fixed.
  float ransac_threshold_{0.7}; ///< Ransac threshold for matching
};

}  // namespace okvis

#endif // INCLUDE_OKVIS_FRONTEND_HPP_
