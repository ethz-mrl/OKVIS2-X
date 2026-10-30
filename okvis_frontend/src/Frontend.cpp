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
 * @file Frontend.cpp
 * @brief Source file for the Frontend class.
 * @author Andreas Forster
 * @author Stefan Leutenegger
 */

#include "okvis/assert_macros.hpp"
#include <opencv2/imgcodecs.hpp>
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <thread>

#include <brisk/brisk.h>

#ifdef OKVIS_HAVE_SUPEREVENT
#include <superevent/superevent.hpp>
#include <superevent/superevent_util_inl.hpp>
#endif

#include <opencv2/imgproc/imgproc.hpp>

#include <glog/logging.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <ceres/cost_function.h>
#include <ceres/crs_matrix.h>
#include <ceres/evaluation_callback.h>
#include <ceres/iteration_callback.h>
#include <ceres/loss_function.h>
#include <ceres/manifold.h>
#include <ceres/ordered_groups.h>
#include <ceres/problem.h>
#include <ceres/product_manifold.h>
#include <ceres/sized_cost_function.h>
#include <ceres/solver.h>
#include <ceres/types.h>
#include <ceres/version.h>
#pragma GCC diagnostic pop

#include <okvis/Frontend.hpp>

// okvis ceres
#include <okvis/ceres/PoseParameterBlock.hpp>
#include <okvis/ceres/HomogeneousPointParameterBlock.hpp>
#include <okvis/ceres/ReprojectionError.hpp>
#include <okvis/ceres/PoseLocalParameterization.hpp>
#include <okvis/ceres/HomogeneousPointLocalParameterization.hpp>
#include <okvis/ceres/ImuError.hpp>

// cameras and distortions
#include <okvis/cameras/EquidistantDistortion.hpp>
#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/cameras/RadialTangentialDistortion.hpp>
#include <okvis/cameras/RadialTangentialDistortion8.hpp>
#include <okvis/triangulation/stereo_triangulation.hpp>
#include <okvis/cameras/EucmCamera.hpp>

// Kneip RANSAC
#include <opengv/sac/Ransac.hpp>
#include <opengv/sac_problems/absolute_pose/FrameAbsolutePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/FrameRelativePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/FrameRotationOnlySacProblem.hpp>

#include <okvis/internal/Network.hpp>

/// \brief okvis Main namespace of this package.
namespace okvis {

static const double kptrad = 0.09;
//cv::Ptr<cv::CLAHE> mClahe;

/// \brief Opaque stucts to use DBoW for loop closure.
class Frontend::DBowBrisk {
 public:
  /// \brief Constructor with Vocabulary directory.
  /// \param dBowVocDir Vocabulary directory.
  DBowBrisk(const std::string& dBowVocDir)
      : vocabulary(dBowVocDir+"/small_voc.yml.gz"),
        // false = do not use direct index.
        database(vocabulary, false, 0)
  {
  }
  /// \brief Constructor with Vocabulary.
  /// \param dBowVoc Vocabulary.
  DBowBrisk(const DBoW2::TemplatedVocabulary<DBoW2::FBrisk::TDescriptor, DBoW2::FBrisk>& dBowVoc)
      : vocabulary(dBowVoc),
      // false = do not use direct index.
      database(vocabulary, false, 0)
  {
  }

  DBoW2::TemplatedVocabulary<DBoW2::FBrisk::TDescriptor, DBoW2::FBrisk> vocabulary; ///< BRISK Voc.
  DBoW2::TemplatedDatabase<DBoW2::FBrisk::TDescriptor, DBoW2::FBrisk> database; ///< BRISK Database.
  std::vector<uint64> poseIds; ///< The multiframe IDs corresponding to the dBow ones.

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/// \brief Opaque stucts to use DBoW for loop closure.
class Frontend::DBowSE {
  public:
  /// \brief Constructor with Vocabulary directory.
  /// \param dBowVocDir Vocabulary directory.
  DBowSE(const std::string& dBowVocDir)
      : vocabulary(dBowVocDir + "/" + getdBowSePath()),
        // false = do not use direct index.
        database(vocabulary, false, 0)
  {
  }
  /// \brief Constructor with Vocabulary.
  /// \param dBowVoc Vocabulary.
  DBowSE(const DBoW2::TemplatedVocabulary<DBoW2::FSuperEvent::TDescriptor, DBoW2::FSuperEvent>& dBowVoc)
      : vocabulary(dBowVoc),
      // false = do not use direct index.
      database(vocabulary, false, 0)
  {
  }

  DBoW2::TemplatedVocabulary<DBoW2::FSuperEvent::TDescriptor, DBoW2::FSuperEvent> vocabulary; ///< SuperEvent Voc.
  DBoW2::TemplatedDatabase<DBoW2::FSuperEvent::TDescriptor, DBoW2::FSuperEvent> database; ///< BRISK Database.
  std::vector<uint64> poseIds; ///< The multiframe IDs corresponding to the dBow ones.

  const std::string getdBowSePath() {
    if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, float>::value) {
      return "se_fp32_small_voc.yml.gz";
    } else if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
      return "se_int8_small_voc.yml.gz";
    } else {
      OKVIS_THROW(Exception,
          "No distance implemenation for type SuperEvent::DescriptorDataType_ (set in superevent.hpp).")
      return ""; // prevents warning
    }
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
 };

// Constructor.
Frontend::Frontend(size_t numCameras, std::string dBowVocDir, size_t numEventCameras)
    : isInitialized_(false),
      numCameras_(numCameras),
      numEventCameras_(numEventCameras),
      briskDetectionOctaves_(0),
      briskDetectionThreshold_(40.0),
      briskDetectionAbsoluteThreshold_(200.0),
      briskDetectionMaximumKeypoints_(450),
      briskDescriptionRotationInvariance_(true),
      briskDescriptionScaleInvariance_(false),
      briskMatchingThreshold_(60.0),
      keyframeInsertionOverlapThreshold_(0.55f)
{
  OKVIS_ASSERT_TRUE(Exception, numCameras >= numEventCameras, "numCameras should include event cameras.")

  // Initialize DBoW
  if (numCameras - numEventCameras > 0) {
    dBowBrisk_ = std::make_unique<DBowBrisk>(dBowVocDir);
    LOG(INFO) << "Initialized DBow for Brisk.";
  }
  if (numEventCameras > 0) {
    dBowSE_ = std::make_unique<DBowSE>(dBowVocDir);
    LOG(INFO) << "Initialized DBow for SuperEvent.";
  }

  // create mutexes for feature detectors and descriptor extractors
  for (size_t i = 0; i < numCameras_; ++i) {
    featureDetectorMutexes_.push_back(std::unique_ptr<std::mutex>(new std::mutex()));
  }
  trackingLost_ = false;
  initialiseBriskFeatureDetectors();
  if (numEventCameras_ > 0) {
    initialiseSuperEvent();
  }

#ifdef OKVIS_USE_NN
  // Deserialize the ScriptModule from a file using torch::jit::load().
  networks_.resize(numCameras);
  for (size_t i = 0; i < numCameras_; ++i) {
#ifdef OKVIS_USE_GPU
#ifdef OKVIS_USE_MPS
    networks_[i].reset(new Network(torch::jit::load(dBowVocDir+"/fast-scnn.pt", torch::kCPU)));
    networks_[i]->to(torch::kMPS);
#else
    networks_[i].reset(new Network(torch::jit::load(dBowVocDir+"/fast-scnn.pt", torch::kCUDA)));
    networks_[i]->to(torch::kCUDA);
#endif
#else
    networks_[i].reset(new Network(torch::jit::load(dBowVocDir+"/fast-scnn.pt", torch::kCPU)));
    networks_[i]->to(torch::kCPU);
#endif
  }

#endif
}

Frontend::~Frontend() {
  endCnnThreads();
}

bool Frontend::loadComponent(std::string filename,
                             const ImuParameters &imuParameters,
                             const cameras::NCameraSystem &nCameraSystem,
                             bool componentFixed)
{
  // create component
  components_.emplace_back(Component(imuParameters, nCameraSystem));
  componentsFixed_.push_back(componentFixed);

  // load it
  if (!components_.back().load(filename)) {
    return false;
  }
  bool hasImages = std::any_of(components_.back().multiFrames_.cbegin(), 
                               components_.back().multiFrames_.cend(),
                               [](const auto& multiFrame) {return multiFrame.second->hasImages();});
  bool hasEvents = std::any_of(components_.back().multiFrames_.cbegin(), 
                               components_.back().multiFrames_.cend(),
                               [](const auto& multiFrame) {return multiFrame.second->hasEvents();});

  // dBowBrisk_/dBowSE_ are only created for the camera kinds this session has.
  if ((hasImages && !dBowBrisk_) || (hasEvents && !dBowSE_)) {
    LOG(ERROR) << "Component " << filename << " has frames this session has no vocabulary for.";
    components_.pop_back();
    componentsFixed_.pop_back();
    return false;
  }

  // create component DBoW
  componentDBowsBrisk_.emplace_back(
      hasImages ? std::unique_ptr<DBowBrisk>(new DBowBrisk(dBowBrisk_->vocabulary)) : nullptr);
  componentDBowsSE_.emplace_back(
      hasEvents ? std::unique_ptr<DBowSE>(new DBowSE(dBowSE_->vocabulary)) : nullptr);

  // fill component DBoW
  for (const auto &multiFrame : components_.back().multiFrames_) {
    size_t numKeypointsImages = 0;
    size_t numKeypointsEvents = 0;
    for (size_t im = 0; im < numCameras_; ++im) {
      switch (multiFrame.second->getFrameType(im)) {
        case Frame::FrameType::Image:  numKeypointsImages += multiFrame.second->numKeypoints(im); break;
        case Frame::FrameType::Events: numKeypointsEvents += multiFrame.second->numKeypoints(im); break;
        default: break;
      }
    }
    std::vector<std::vector<uint8_t>> featuresImage(numKeypointsImages);
    std::vector<std::vector<superevent::SuperEvent::DescriptorDataType_>>
        featuresEvents(numKeypointsEvents);

    // first get features
    size_t offsetImages = 0;
    size_t offsetEvents = 0;
    for (size_t im = 0; im < numCameras_; ++im) {
      const Frame::FrameType frameType = multiFrame.second->getFrameType(im);
      const int descByteLen = multiFrame.second->getDescriptorByteLength(im);
      if (frameType == Frame::FrameType::Image) {
        for (size_t k = 0; k < multiFrame.second->numKeypoints(im); ++k) {
          featuresImage.at(k + offsetImages).resize(descByteLen);
          memcpy(featuresImage.at(k + offsetImages).data(),
                  multiFrame.second->keypointDescriptor(im, k),
                  descByteLen);
        }
        offsetImages += multiFrame.second->numKeypoints(im);
      } else if (frameType == Frame::FrameType::Events) {
        for (size_t k = 0; k < multiFrame.second->numKeypoints(im); ++k) {
          featuresEvents.at(k + offsetEvents).resize(descByteLen);
          memcpy(featuresEvents.at(k + offsetEvents).data(),
                  multiFrame.second->keypointDescriptor(im, k),
                  descByteLen);
        }
        offsetEvents += multiFrame.second->numKeypoints(im);
      }
    }

    // ... and add: once per multiframe, to the database of each type it has features for.
    if (!featuresImage.empty()) {
      componentDBowsBrisk_.back()->database.add(featuresImage);
      componentDBowsBrisk_.back()->poseIds.push_back(multiFrame.second->id());
    }
    if (!featuresEvents.empty()) {
      componentDBowsSE_.back()->database.add(featuresEvents);
      componentDBowsSE_.back()->poseIds.push_back(multiFrame.second->id());
    }
  }

  return true;
}

// Detection and descriptor extraction on a per image basis.
bool Frontend::detectAndDescribe(size_t cameraIndex, std::shared_ptr<okvis::MultiFrame> frameOut,
                                 const okvis::kinematics::Transformation& T_WC,
                                 const std::vector<cv::KeyPoint>* keypoints) {
  OKVIS_ASSERT_TRUE_DBG(Exception, cameraIndex < numCameras_,
                        "Camera index exceeds number of cameras.")
  std::lock_guard<std::mutex> lock(*featureDetectorMutexes_[cameraIndex]);

  // check there are no keypoints here
  OKVIS_ASSERT_TRUE(Exception, keypoints == nullptr, "external keypoints currently not supported")
  OKVIS_ASSERT_TRUE(Exception, frameOut->hasImage(cameraIndex), "no image set in this frame, cannot detect")

  // hack: also initialise those maps for camera-aware extraction
  for (size_t i = 0; i < numCameras_; ++i) {
    if(!std::static_pointer_cast<cv::BriskDescriptorExtractor>(
         descriptorExtractors_.at(i))->isCameraAware()) {
      cv::Mat rays;
      cv::Mat imageJacobians;
      bool success = frameOut->geometry(i)->getCameraAwarenessMaps(rays, imageJacobians);
      OKVIS_ASSERT_TRUE(Exception, success, "camera awareness maps not initialised");
      if (std::strcmp(frameOut->geometry(i)->type().c_str(), "EUCMCamera") == 0){
        std::static_pointer_cast<cv::BriskDescriptorExtractor>(descriptorExtractors_.at(i))->setCameraProperties(
                rays, imageJacobians, float(std::static_pointer_cast<const cameras::EucmCamera>(frameOut->geometry(i))->focalLengthU()));
      }
      else{
        std::static_pointer_cast<cv::BriskDescriptorExtractor>(descriptorExtractors_.at(i))->setCameraProperties(
                rays, imageJacobians, float(std::static_pointer_cast<const cameras::PinholeCameraBase>(frameOut->geometry(i))->focalLengthU()));
      }
    }
  }

  // ExtractionDirection == gravity direction in camera frame
  Eigen::Vector3d g_in_W(0, 0, -1);
  Eigen::Vector3d extractionDir = T_WC.inverse().C() * g_in_W;
  std::static_pointer_cast<cv::BriskDescriptorExtractor>(descriptorExtractors_[cameraIndex])
      ->setExtractionDirection(
        cv::Vec3f(float(extractionDir[0]),float(extractionDir[1]),float(extractionDir[2])));

  frameOut->setDetector(cameraIndex, featureDetectors_[cameraIndex]);
  frameOut->setExtractor(cameraIndex, descriptorExtractors_[cameraIndex]);
#ifdef OKVIS_USE_NN
  frameOut->setNetwork(cameraIndex, networks_[cameraIndex]);
#endif

  // detect
  frameOut->detect(cameraIndex);

  // extract
  frameOut->describe(cameraIndex);

  // precompute backprojections
  frameOut->computeBackProjections(cameraIndex);

  return true;
}

// Detection and descriptor extraction on a per image basis.
bool Frontend::detectAndDescribeEventStreamBatched(std::shared_ptr<okvis::MultiFrame> frameOut,
                                                   bool prepareVisualization) {

#ifdef OKVIS_HAVE_SUPEREVENT
  // Detect and describe
  frameOut->detectAndDescribeEventStreamBatched(eventFeatureDetectorAndDescriptorPtr_,
                                                prepareVisualization);

  // precompute backprojections
  for (size_t cameraIndex=0; cameraIndex<numCameras_; ++cameraIndex) {
    if (frameOut->getFrameType(cameraIndex) == Frame::FrameType::Events) {
      frameOut->computeBackProjections(cameraIndex);
    }
  }
#else
  superevent::throwMissingSuperEvent();
#endif

  return true;
}

bool Frontend::verifyRecognisedPlace(const Estimator &estimator,
                                     const okvis::ViParameters &params,
                                     const std::shared_ptr<const MultiFrame>framesInOut,
                                     const std::shared_ptr<const MultiFrame> oldFrame,
                                     kinematics::Transformation &T_Sold_Snew,
                                     Eigen::Matrix<double, 6, 6>& H,
                                     int minInliers)
{
  // geometric verification:
  cameras::NCameraSystem::DistortionType distortionType = params.nCameraSystem.distortionType(0);
  std::map<LandmarkId, std::vector<const uint8_t *>> descriptors;
  std::map<LandmarkId, std::vector<int>> oldDescByteLengths;
  AlignedMap<LandmarkId, Eigen::Vector4d> landmarks;
  int ctr = 0;
  opengv::absolute_pose::LoopclosureNoncentralAbsoluteAdapter::Points points;
  std::map<KeypointIdentifier, uint64_t> matches;

  // find matchable points
  TimerSwitchable loopClosureDescriptorMatchingTimer("2.04 loop closure descriptor matching");
  for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
    for (size_t kOld = 0; kOld < oldFrame->numKeypoints(im); ++kOld) {
      uint64_t lmId = oldFrame->landmarkId(im, kOld);
      if (lmId == 0) {
        continue;
      }
      // get the 3D points / descriptors from old frame
      const uint8_t* oldDescriptor = oldFrame->keypointDescriptor(im, kOld);
      const int descByteLen = oldFrame->getDescriptorByteLength(im);
      Eigen::Vector4d landmark;
      bool isInitialised = false;
      oldFrame->getLandmark(im, kOld, landmark, isInitialised);
      if (!isInitialised)
        continue;
      if (landmark.norm() < 1.0e-12) {
        continue; // bit of a hack, signals there was no associated 3d point
      }
#ifdef OKVIS_USE_NN
      if (params.frontend.use_cnn && oldFrame->isClassified(im)
          && oldFrame->getFrameType(im) == Frame::FrameType::Image) {
        // make sure not to use sky or person points here
        cv::Mat classification;
        oldFrame->getClassification(im, kOld, classification);
        if (classification.at<float>(10) > 3.5f) { // Sky
          continue;
        }
        if (classification.at<float>(11) > 53.5f) { // Person
          continue;
        }
      }
#endif
      auto iter = descriptors.find(LandmarkId(lmId));
      if (iter != descriptors.end()) {
        // just add descriptor
        iter->second.push_back(oldDescriptor);
      } else {
        descriptors[LandmarkId(lmId)].push_back(oldDescriptor);
        oldDescByteLengths[LandmarkId(lmId)].push_back(descByteLen);
        landmarks[LandmarkId(lmId)] = landmark;
      }
    }
  }

  // match
  for (auto iter = landmarks.begin(); iter != landmarks.end(); ++iter) {
    for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {

      if(framesInOut->numKeypoints(im) == 0) {
        continue;
      }
      
      const int descByteLen = framesInOut->getDescriptorByteLength(im);
      const uint8_t *ddata = framesInOut->keypointDescriptor(im, 0);
      const size_t K = framesInOut->numKeypoints(im);
      const Frame::FrameType frameType = framesInOut->getFrameType(im);
      const float matchingThreshold = frameType == Frame::FrameType::Events ? superEventParameters_.matching_threshold : briskMatchingThreshold_;
      float distMin = matchingThreshold;
      size_t kMin = 0;
      for (size_t i = 0; i < descriptors.at(iter->first).size(); ++i) {
        if (oldDescByteLengths.at(iter->first)[i] == descByteLen) {  // we do not compare event and frame descriptors
          for (size_t k = 0; k < K; ++k) {
            float dist;
            if (frameType == Frame::FrameType::Events)  {
              dist = static_cast<float>(superevent::cos_distance(
                  ddata + descByteLen * k,
                  descriptors.at(iter->first)[i]));
            } else {
              dist = brisk::Hamming::PopcntofXORed(
                  ddata + descByteLen * k,
                  descriptors.at(iter->first)[i], 3);
            }
            if (dist < distMin) {
              distMin = dist;
              kMin = k;
            }
          }
        }
      }
      // now get best match
      if (distMin < matchingThreshold) {
        ctr++;
        const KeypointIdentifier kid(framesInOut->id(), im, kMin);
        points[iter->first.value()] = iter->second;
        matches[kid] = iter->first.value();
      }
    }
  }

  loopClosureDescriptorMatchingTimer.stop();

  if (ctr < minInliers || points.size() < 8) {
    return false;
  }

  // run 3d2d RANSAC
  // create a AbsolutePoseSac problem and RANSAC
  opengv::absolute_pose::LoopclosureNoncentralAbsoluteAdapter adapter(points,
                                                                      matches,
                                                                      framesInOut->cameraSystem(),
                                                                      framesInOut);
  typedef opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem<
    opengv::absolute_pose::LoopclosureNoncentralAbsoluteAdapter>
    LoopclosureAbsoluteModel;
  opengv::sac::Ransac<LoopclosureAbsoluteModel> ransac;
  std::shared_ptr<LoopclosureAbsoluteModel> absposeproblem_ptr(
    new LoopclosureAbsoluteModel(adapter, LoopclosureAbsoluteModel::Algorithm::GP3P));
  ransac.sac_model_ = absposeproblem_ptr;
  ransac.threshold_ = 16;
  ransac.max_iterations_ = 50;
  // initial guess not needed...
  // run the ransac
  if (adapter.getNumberCorrespondences() < 7) {
    return false;
  }
  TimerSwitchable ransacLoopClosureTimer("2.05 loop closure ransacking");
  ransac.computeModel(0);
  const int numInliers = int(ransac.inliers_.size());
  const double inlierRatio = double(ransac.inliers_.size())
                             / double(adapter.getNumberCorrespondences());

  ransacLoopClosureTimer.stop();
  if (numInliers < minInliers || inlierRatio < ransac_threshold_) {
    return false;
  }
  // remember inliers
  const size_t numCorrespondences = adapter.getNumberCorrespondences();
  std::vector<bool> inliers(numCorrespondences, false);
  for (size_t i = 0; i < ransac.inliers_.size(); ++i) {
    inliers.at(size_t(ransac.inliers_.at(i))) = true;
  }

  // skip this check for events
  if(!framesInOut->hasEvents()) {
    static const size_t briskDescriptorLenInBytes = static_cast<size_t>(DBoW2::FBrisk::L);
    // check distinciveness of survived matches
    float sum = 0.0;
    for (size_t im = 0; im < numCameras_; ++im) {
      Eigen::Matrix<float, Eigen::Dynamic, briskDescriptorLenInBytes * 8> descriptorMatrix(ransac.inliers_.size(), briskDescriptorLenInBytes * 8);
      int inlierCtr = 0;
      int ctr2 = 0;
      for (const auto &match : matches) {
        if (match.first.cameraIndex != im) {
          ctr2++;
          continue;
        }
        const uint8_t *desc = framesInOut->keypointDescriptor(match.first.cameraIndex,
                                                            match.first.keypointIndex);
        if (inliers[ctr2]) {
          for (size_t b = 0; b < briskDescriptorLenInBytes; b++) {
            for (size_t c = 0; c < 8; c++) {
              if (desc[b] & (1 << c)) {
                descriptorMatrix(inlierCtr, b * 8 + c) = 1.0;
              } else {
                descriptorMatrix(inlierCtr, b * 8 + c) = 0.0;
              }
            }
          }
          inlierCtr++;
        }
        ctr2++;
      }
      if (inlierCtr > 0) {
        descriptorMatrix.conservativeResize(inlierCtr, briskDescriptorLenInBytes * 8);
        Eigen::Matrix<float, 1, briskDescriptorLenInBytes * 8> stdev
          = ((descriptorMatrix.rowwise() - descriptorMatrix.colwise().mean()).colwise().squaredNorm()
            / (descriptorMatrix.rows() - 1))
              .cwiseSqrt();
        sum += float(inlierCtr) * stdev.sum();
      }
    }

    const float avg = sum / float(ransac.inliers_.size());
    if (avg < 182.0 && ransac.inliers_.size() < 20) {
      LOG(INFO) << framesInOut->id() << "->" << oldFrame->id() << " : "
                << "Rejecting loop closure due to indistincive descriptors (" << avg << ")";
      return false;
    }
  }

  // refine
  TimerSwitchable loopClosureRefinementTimer("2.06 loop closure pose refinement");
  const uint64_t frameId = framesInOut->id();
  Eigen::Matrix4d T_Sold_Snew_mat = Eigen::Matrix4d::Identity();
  T_Sold_Snew_mat.topLeftCorner<3, 4>() = ransac.model_coefficients_;
  T_Sold_Snew = kinematics::Transformation(T_Sold_Snew_mat);

  // set up ceres problem
  ::ceres::Problem::Options problemOptions;
  problemOptions.manifold_ownership = ::ceres::Ownership::DO_NOT_TAKE_OWNERSHIP;
  problemOptions.loss_function_ownership = ::ceres::Ownership::DO_NOT_TAKE_OWNERSHIP;
  problemOptions.cost_function_ownership = ::ceres::Ownership::DO_NOT_TAKE_OWNERSHIP;
  ::ceres::Problem quickSolver(problemOptions);
  ::ceres::CauchyLoss cauchyLoss(3);
  ceres::PoseManifold pose6dParameterisation;
  ceres::HomogeneousPointManifold homogeneousPointParameterisation;

  // parameters: sensor pose and extrinsics
  std::shared_ptr<ceres::PoseParameterBlock> pose(new ceres::PoseParameterBlock(T_Sold_Snew, 1));
  quickSolver.AddParameterBlock(pose->parameters(), 7, &pose6dParameterisation);
  std::vector<std::shared_ptr<ceres::PoseParameterBlock>> extrinsics;
  for (size_t i = 0; i < framesInOut->numFrames(); ++i) {
    kinematics::Transformation T_SC = estimator.extrinsics(StateId(frameId), uchar(i));
    extrinsics.push_back(
      std::shared_ptr<ceres::PoseParameterBlock>(new ceres::PoseParameterBlock(T_SC, i + 2)));
    quickSolver.AddParameterBlock(extrinsics.back()->parameters(), 7, &pose6dParameterisation);
    quickSolver.SetParameterBlockConstant(extrinsics.back()->parameters());
  }
  const size_t landmarkIdOffset = framesInOut->numFrames() + 2;
  std::map<size_t, std::shared_ptr<ceres::ParameterBlock>> lms;
  std::vector<std::shared_ptr<ceres::ReprojectionError2dBase>> reprojectionErrors;
  std::vector<std::pair<const double *, const double *>> extrinsicsAndLandmarks;

  // add error terms and create landmarks if necessary
  for (size_t k = 0; k < numCorrespondences; ++k) {
    if (inliers[k]) {
      // get the landmark id:
      size_t camIdx = size_t(adapter.camIndex(k));
      size_t keypointIdx = size_t(adapter.keypointIndex(k));
      KeypointIdentifier kid(frameId, camIdx, keypointIdx);
      uint64_t lmId = matches.at(kid);
      std::shared_ptr<ceres::ParameterBlock> landmark;
      if (!lms.count(lmId + landmarkIdOffset)) {
        landmark.reset(
          new ceres::HomogeneousPointParameterBlock(points.at(lmId), lmId + landmarkIdOffset));
        quickSolver.AddParameterBlock(landmark->parameters(), 4, &homogeneousPointParameterisation);
        quickSolver.SetParameterBlockConstant(landmark->parameters());
        lms[lmId + landmarkIdOffset] = landmark;
      } else {
        landmark = lms.at(lmId + landmarkIdOffset);
      }
      Eigen::Vector2d kp;
      if (framesInOut->getKeypoint(camIdx, keypointIdx, kp)) {
        double size = 1.0;
        framesInOut->getKeypointSize(camIdx, keypointIdx, size);
        switch (distortionType) {
        case okvis::cameras::NCameraSystem::RadialTangential: {
          std::shared_ptr<
            ceres::ReprojectionError<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>>
            reprojectionError(new ceres::ReprojectionError<
                              cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
              framesInOut->geometryAs<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
                camIdx),
              camIdx,
              kp,
              64.0 / (size * size) * Eigen::Matrix2d::Identity()));
          reprojectionErrors.push_back(reprojectionError);
          quickSolver.AddResidualBlock(reprojectionError.get(),
                                       &cauchyLoss,
                                       pose->parameters(),
                                       landmark->parameters(),
                                       extrinsics[camIdx]->parameters());
          break;
        }
        case okvis::cameras::NCameraSystem::Equidistant: {
          std::shared_ptr<
            ceres::ReprojectionError<cameras::PinholeCamera<cameras::EquidistantDistortion>>>
            reprojectionError(
              new ceres::ReprojectionError<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
                framesInOut->geometryAs<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
                  camIdx),
                camIdx,
                kp,
                64.0 / (size * size) * Eigen::Matrix2d::Identity()));
          reprojectionErrors.push_back(reprojectionError);
          quickSolver.AddResidualBlock(reprojectionError.get(),
                                       &cauchyLoss,
                                       pose->parameters(),
                                       landmark->parameters(),
                                       extrinsics[camIdx]->parameters());
          break;
        }
        case okvis::cameras::NCameraSystem::RadialTangential8: {
          std::shared_ptr<
            ceres::ReprojectionError<cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>>
            reprojectionError(new ceres::ReprojectionError<
                              cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
              framesInOut->geometryAs<cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
                camIdx),
              camIdx,
              kp,
              64.0 / (size * size) * Eigen::Matrix2d::Identity()));
          reprojectionErrors.push_back(reprojectionError);
          quickSolver.AddResidualBlock(reprojectionError.get(),
                                       &cauchyLoss,
                                       pose->parameters(),
                                       landmark->parameters(),
                                       extrinsics[camIdx]->parameters());
          break;
        }
        default:
          OKVIS_THROW(Exception, "Unsupported distortion type.")
          break;
        }
        extrinsicsAndLandmarks.push_back(
          std::pair<const double *, const double *>(landmark->parameters(),
                                                    extrinsics[camIdx]->parameters()));
      }
    }
  }

  // get solution
  ::ceres::Solver::Options solverOptions;
  ::ceres::Solver::Summary summary;
  solverOptions.num_threads = params.estimator.realtime_num_threads;
  solverOptions.max_num_iterations = params.estimator.realtime_max_iterations;
  solverOptions.minimizer_progress_to_stdout = false;
  ::ceres::Solve(solverOptions, &quickSolver, &summary);
  T_Sold_Snew = pose->estimate();

  // get uncertainty: lhs to be filled on the fly
  H = Eigen::Matrix<double, 6, 6>::Zero();
  int additionalOutliers = 0;
  for (size_t e = 0; e < reprojectionErrors.size(); ++e) {
    // fill lhs Hessian
    const double *pars[3];
    pars[0] = pose->parameters();
    pars[1] = extrinsicsAndLandmarks.at(e).first;
    pars[2] = extrinsicsAndLandmarks.at(e).second;
    const auto &reprojectionError = reprojectionErrors.at(e);
    double *jacobians[3];
    double *jacobiansMinimal[3];
    Eigen::Vector2d err;
    Eigen::Matrix<double, 2, 7> jacobian;
    Eigen::Matrix<double, 2, 6> jacobianMinimal;
    jacobians[0] = jacobian.data();
    jacobiansMinimal[0] = jacobianMinimal.data();
    jacobians[1] = nullptr;
    jacobiansMinimal[1] = nullptr;
    jacobians[2] = nullptr;
    jacobiansMinimal[2] = nullptr;
    reprojectionError->EvaluateWithMinimalJacobians(pars, err.data(), jacobians, jacobiansMinimal);  
    if (err.norm() > 3.0) {
      additionalOutliers++;
    } else {
      H += jacobianMinimal.transpose() * jacobianMinimal;
    }
  }

  const int numFinalInliers = int(ransac.inliers_.size())-additionalOutliers;
  const double finalInlierRatio = double(numFinalInliers)
                             / double(adapter.getNumberCorrespondences());
  if (numFinalInliers < minInliers || finalInlierRatio < ransac_threshold_) {
    return false;
  }

  loopClosureRefinementTimer.stop();
  return true;
}

// Matching as well as initialization of landmarks and state.
bool Frontend::dataAssociationAndInitialization(
    Estimator &estimator, const okvis::ViParameters& params,
    std::shared_ptr<okvis::MultiFrame> framesInOut, bool kfPrior, bool* asKeyframe) {

  // match new keypoints to existing landmarks/keypoints
  // initialise new landmarks (states)
  // outlier rejection by consistency check
  // RANSAC (2D2D / 3D2D)
  // decide keyframe
  // left-right stereo match & init

  // find distortion type
  cameras::NCameraSystem::DistortionType distortionType = params.nCameraSystem.distortionType(0);
  for (size_t i = 1; i < params.nCameraSystem.numCameras(); ++i) {
    OKVIS_ASSERT_TRUE(Exception, distortionType == params.nCameraSystem.distortionType(i),
                      "mixed frame types are not supported yet")
  }
  int num3dMatches = 0;

  // first frame? (did do addStates before, so 1 frame minimum in estimator)
  double trackingQuality = 1.0;
  if (estimator.numFrames() > 1) {

    // match to all landmarks
    TimerSwitchable matchMapTimer("2.01 match to map");
    switch (distortionType) {
      case okvis::cameras::NCameraSystem::RadialTangential: {
        num3dMatches = matchToMap<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
            estimator, params, framesInOut->id());
        break;
      }
      case okvis::cameras::NCameraSystem::Equidistant: {
        num3dMatches = matchToMap<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
            estimator, params, framesInOut->id());
        break;
      }
      case okvis::cameras::NCameraSystem::RadialTangential8: {
        num3dMatches = matchToMap<cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
            estimator, params, framesInOut->id());
        break;
      }
      case okvis::cameras::NCameraSystem::NoDistortion: {
        num3dMatches = matchToMap<cameras::EucmCamera>(estimator, params, framesInOut->id());
        break;
      }
      default:
        OKVIS_THROW(Exception, "Unsupported distortion type.")
        break;
    }
    matchMapTimer.stop();

    // check tracking quality
    trackingQuality = estimator.trackingQuality(StateId(framesInOut->id()));
    if (trackingQuality < 0.01) {
      if(estimator.numFrames() == 2 && params.nCameraSystem.numCameras()==1) {
        // mono. we can't have matches at this point, so don't warn
      } else {
        if (num3dMatches >= 3) {
          LOG(WARNING) << "3d2d tracking weak: quality=" << trackingQuality
                       << ". Number of 3d2d-matches: " << num3dMatches;
        } else {
          LOG(WARNING) << "3d2d tracking lost. Number of 3d2d-matches: " << num3dMatches;
        }
      }
    }

    // do motion stereo
    if(!trackingLost_ || !isInitialized_) {
      bool rotationOnly = false;
      TimerSwitchable matchMotionStereoTimer("2.02 match motion stereo");
      switch (distortionType) {
        case okvis::cameras::NCameraSystem::RadialTangential: {
          matchMotionStereo<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
              estimator, params, framesInOut->id(), rotationOnly);
          break;
        }
        case okvis::cameras::NCameraSystem::Equidistant: {
          matchMotionStereo<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
              estimator, params, framesInOut->id(), rotationOnly);
          break;
        }
        case okvis::cameras::NCameraSystem::RadialTangential8: {
          matchMotionStereo<cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
              estimator, params, framesInOut->id(), rotationOnly);
          break;
        }
        case okvis::cameras::NCameraSystem::NoDistortion: {
          matchMotionStereo<cameras::EucmCamera>(estimator, params, framesInOut->id(), rotationOnly);
          break;
        }
        default:
          OKVIS_THROW(Exception, "Unsupported distortion type.")
          break;
      }
      if(!rotationOnly || num3dMatches>5) {
        if(!isInitialized_) {
          isInitialized_ = true;
          LOG(INFO) << "Initialized!";
        }
      }
      trackingQuality = estimator.trackingQuality(StateId(framesInOut->id()));
      matchMotionStereoTimer.stop();
    }
    //OKVIS_ASSERT_TRUE(Exception, estimator.areLandmarksInFrontOfCameras(), "after match motion stereo")

    // keyframe decision, at the moment only landmarks that match with keyframe are initialised
    if(kfPrior){
      *asKeyframe = true;
     }
    else{
      *asKeyframe = doWeNeedANewKeyframe(estimator, framesInOut);
    }
  } else {
    *asKeyframe = true;  // first frame needs to be keyframe
  }

  // prepare features for place recognition
  std::vector<std::vector<uint8_t>> featuresImages;
  std::vector<std::vector<superevent::SuperEvent::DescriptorDataType_>> featuresEvents;
  size_t numKeypointsImages{0};
  size_t numKeypointsEvents{0};
  for (size_t im = 0; im < numCameras_; ++im) {
    const Frame::FrameType frameType = framesInOut->getFrameType(im);
    if (frameType == Frame::FrameType::Image) {
        numKeypointsImages += framesInOut->numKeypoints(im);
      }
    if (frameType == Frame::FrameType::Events) {
        numKeypointsEvents += framesInOut->numKeypoints(im);
      }
  }
  if (framesInOut->hasImages()) {
    featuresImages = std::vector<DBoW2::FBrisk::TDescriptor>(numKeypointsImages,
      DBoW2::FBrisk::TDescriptor(DBoW2::FBrisk::L));
  }
  if (framesInOut->hasEvents()) {
    featuresEvents = std::vector<
      std::vector<superevent::SuperEvent::DescriptorDataType_>>(numKeypointsEvents, 
        std::vector<superevent::SuperEvent::DescriptorDataType_>(
          superevent::SuperEvent::kDescriptorLen_));
  }

  // first, we are trying to match the database for loop closures
  size_t offsetImages = 0;
  size_t offsetEvents = 0;
  for (size_t im = 0; im < numCameras_; ++im) {
    const int descByteLen = framesInOut->getDescriptorByteLength(im);
    const Frame::FrameType frameType = framesInOut->getFrameType(im);
    if (frameType == Frame::FrameType::Image) {
      for (size_t k = 0; k < framesInOut->numKeypoints(im); ++k) {
        memcpy(featuresImages[k + offsetImages].data(),
              framesInOut->keypointDescriptor(im, k),
              descByteLen);
      }
      offsetImages += framesInOut->numKeypoints(im);
    } else if (frameType == Frame::FrameType::Events) {
      for (size_t k = 0; k < framesInOut->numKeypoints(im); ++k) {
        memcpy(featuresEvents[k + offsetEvents].data(),
              framesInOut->keypointDescriptor(im, k),
              descByteLen);
      }
      offsetEvents += framesInOut->numKeypoints(im);
    }
  }

  /*MULTI-SESSION AND MULTI-AGENT*/
  if (!estimator.isLoopClosing() && !estimator.isLoopClosureAvailable()
      && !estimator.needsFullGraphOptimisation() && isInitialized_) {
    for (uint64_t c = 0; c < components_.size(); ++c) {
      TimerSwitchable matchDBoWTimer0("2.3.0 multi-session and multi-agent place recognition");
      std::vector<std::tuple<StateId, double, bool, bool>> stateIds;

      // null where component c has no features of that type, see loadComponent()
      if (componentDBowsBrisk_.at(c)) {
        getFilteredDBoWResult(componentDBowsBrisk_.at(c), featuresImages, stateIds, params.estimator.p_dbow);
      }
      if (componentDBowsSE_.at(c)) {
        getFilteredDBoWResult(componentDBowsSE_.at(c), featuresEvents, stateIds, params.estimator.p_dbow);
      }
      matchDBoWTimer0.stop();

      int attempts = 0;

      for (const auto & id : stateIds) {

        double p = std::get<1>(id);

        // get old multiframe
        MultiFramePtr oldMultiFrame = components_.at(c).multiFrames_.at(std::get<0>(id));

        // stop after some amount of attempts
        const int dbowSize = std::max(
          dBowBrisk_ ? dBowBrisk_->poseIds.size() : 0,
          dBowSE_ ? dBowSE_->poseIds.size() : 0);
        if(attempts > std::max(10, int(dbowSize / 20))) break;
        if (p > params.estimator.p_dbow) {
          kinematics::Transformation T_Sold_Snew;
          Eigen::Matrix<double, 6, 6> H;
          if (!verifyRecognisedPlace(estimator,
                                     params,
                                     framesInOut,
                                     oldMultiFrame,
                                     T_Sold_Snew,
                                     H,
                                     40)) {
            attempts++;
            continue;
          }
          attempts++;

          estimator.T_AiS_[StateId(framesInOut->id())][c] =
            components_.at(c).fullGraph_->pose(std::get<0>(id)) * T_Sold_Snew;

          break;
        }
      }
    }
  }

  /*LOOP CLOSURES*/
  if(params.estimator.do_loop_closures && !estimator.isLoopClosing()
      && !estimator.isLoopClosureAvailable()
      && !estimator.needsFullGraphOptimisation() && isInitialized_) {
    TimerSwitchable matchDBoWTimer("2.03 loop closure query");
    std::vector<std::tuple<StateId, double, bool, bool>> stateIds;

    if (dBowBrisk_) {
      getFilteredDBoWResult(dBowBrisk_, featuresImages, stateIds, params.estimator.p_dbow);
    }
    if (dBowSE_) {
      getFilteredDBoWResult(dBowSE_, featuresEvents, stateIds, params.estimator.p_dbow);
    }
    matchDBoWTimer.stop();
    TimerSwitchable attemptLoopClosureTimer("2.07 attempt loop closure", true);
    // nonmax suppression
    int attempts = 0;
    for(const auto & id : stateIds) {
      // start with oldest keyframe match
      const double p = std::get<1>(id);
      // get old multiframe
      const int dbowSize = std::max(
        dBowBrisk_ ? dBowBrisk_->poseIds.size() : 0,
        dBowSE_ ? dBowSE_->poseIds.size() : 0);
      if(attempts > std::max(10, int(dbowSize / 20))) break;
      if(p > params.estimator.p_dbow) {

        const std::shared_ptr<const MultiFrame> oldFrame = estimator.multiFrame(std::get<0>(id));
        /// \todo move to separate thread
        // check if already existing loop closure or matching against current frame
        if(!estimator.isPoseGraphFrame(std::get<0>(id))) {
          continue;
        }
        if(estimator.isLoopClosureFrame(std::get<0>(id))) {
          continue;
        }
        if(estimator.isRecentLoopClosureFrame(std::get<0>(id))) {
          continue;
        }
        if(!estimator.isPlaceRecognitionFrame(std::get<0>(id))) {
          continue;
        }
        // verify with RANSAC and refine
        kinematics::Transformation T_Sold_Snew;
        Eigen::Matrix<double, 6, 6> H;
        if (!verifyRecognisedPlace(estimator, params, framesInOut, oldFrame, T_Sold_Snew, H, 10)) {
          attempts++;
          continue;
        }
        attempts++;
        // enforce relative transformation
        attemptLoopClosureTimer.start();
        bool skipFullGraphOptimisation = false;
        const uint64_t frameId = framesInOut->id();
        bool loopClosureAttemptSuccessful =
            estimator.attemptLoopClosure(
              StateId(oldFrame->id()), StateId(frameId), T_Sold_Snew, H,
              skipFullGraphOptimisation,
              params.estimator.drift_percentage_heuristic);
        if(!loopClosureAttemptSuccessful) {
          LOG(INFO) << "unsuccessful loop closure frame "<< std::get<0>(id).value();
          attemptLoopClosureTimer.stop();
          continue;
        }
        attemptLoopClosureTimer.stop();
        // bring back old landmarks
        TimerSwitchable addLoopClosureTimer("2.08 add loop closure");
        std::set<LandmarkId> loopClosureLandmarks;
        estimator.addLoopClosureFrame(StateId(oldFrame->id()), loopClosureLandmarks,
                                      skipFullGraphOptimisation);
        addLoopClosureTimer.stop();
        // properly match against all loopClosure frame points
        TimerSwitchable matchLoopClosureTimer("2.09 match loop closure");
        int loopClosureMatches = 0;
        std::set<LandmarkId> usedLmIds;
        switch (distortionType) {
          case okvis::cameras::NCameraSystem::RadialTangential: {
            loopClosureMatches =
                matchToMap<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
                    estimator, params, framesInOut->id(), &loopClosureLandmarks, &usedLmIds);
            break;
          }
          case okvis::cameras::NCameraSystem::Equidistant: {
            loopClosureMatches = matchToMap<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
                estimator, params, framesInOut->id(), &loopClosureLandmarks, &usedLmIds);
            break;
          }
          case okvis::cameras::NCameraSystem::RadialTangential8: {
            loopClosureMatches =
                matchToMap<cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
                    estimator, params, framesInOut->id(), &loopClosureLandmarks, &usedLmIds);
            break;
          }
          case okvis::cameras::NCameraSystem::NoDistortion: {
            loopClosureMatches = matchToMap<cameras::EucmCamera>(
                    estimator, params, framesInOut->id(), &loopClosureLandmarks, &usedLmIds);
            break;
          }
          default:
            OKVIS_THROW(Exception, "Unsupported distortion type.")
            break;
        }
        const std::string loopClosureSourceLog =
            std::get<2>(id) ? (std::get<3>(id) ? "images and events": "images") : "events";
        LOG(INFO) << "LOOP CLOSURE: current frame " << framesInOut->id()
                  << ", matching to keyframe " << oldFrame->id() << ", "
                  << loopClosureMatches << " matches, p=" << p
                  << " (found in " << loopClosureSourceLog << ").";

        #ifndef NDEBUG
        cv::Mat curDebugImage = drawLoopclosureLandmarks(*framesInOut, usedLmIds);
        cv::Mat oldDebugImage = drawLoopclosureLandmarks(*oldFrame, usedLmIds);
        cv::Mat loopDebugImage;
        cv::vconcat(curDebugImage, oldDebugImage, loopDebugImage);
        std::string savePath = std::to_string(framesInOut->id()) + "-" + std::to_string(oldFrame->id()) + ".png";
        LOG(INFO) << "Save loop-closure debug image: " << savePath;
        cv::imwrite(savePath, loopDebugImage);
        #endif

        matchLoopClosureTimer.stop();
        // re-decide keyframe:
        if(kfPrior){
          *asKeyframe = true;
        }
        else{
          *asKeyframe = doWeNeedANewKeyframe(estimator, framesInOut);
        }

        break; // only consider oldest keyframe match.
      }
    }
    // if keyframe, we add to respective relocalisation database
    if(*asKeyframe && !kfPrior) {
      if (dBowBrisk_ && !featuresImages.empty()) {
        dBowBrisk_->database.add(featuresImages);
        dBowBrisk_->poseIds.push_back(framesInOut->id());
      }
      if (dBowSE_ && !featuresEvents.empty()) {
        dBowSE_->database.add(featuresEvents);
        dBowSE_->poseIds.push_back(framesInOut->id());
      }
    }
  }


#ifdef OKVIS_USE_NN
  // This needs to be after keyframe re-decision, otherwise we might delete a frame before the CNN
  // finishes. This could obviously be done in a smarter way though.
  if(params.frontend.use_cnn && isInitialized_) {
    if(*asKeyframe) {
      // clean up threads if still running
      std::set<StateId> toDelete;
      for(auto threads = cnnThreads_.begin(); threads != cnnThreads_.end(); ++threads) {
        bool deleting = true;
        for(size_t i=0; i<threads->second.size(); ++i) {
          //if(threads->second[i] && estimator.multiFrame(StateId(threads->first))->isClassified(i)) {
            threads->second[i]->join();
            delete threads->second[i];
            threads->second[i] = nullptr;
          //} else {
          //  deleting = false;
          //}
        }
        if(deleting) {
          toDelete.insert(StateId(threads->first));
        }
      }
      for(const auto & deleting : toDelete) {
        cnnThreads_.erase(deleting);
      }

      // launch classification in background
      cnnThreads_[StateId(framesInOut->id())] = std::vector<std::thread*>(
            params.nCameraSystem.numCameras(), nullptr);
      for (size_t i = 0; i < params.nCameraSystem.numCameras(); ++i) {
        cnnThreads_[StateId(framesInOut->id())].at(i) =
            new std::thread(&MultiFrame::computeClassifications,framesInOut.get(), i,
                  64*(framesInOut->geometry(i)->imageWidth()/64),
                  64*(framesInOut->geometry(i)->imageHeight()/64));
      }
    }
  }
#else
  OKVIS_ASSERT_TRUE(Exception, !params.frontend.use_cnn,
                    "Requested CNN classification, but not compiled with USE_NN option.")
#endif

  // do stereo match -- get new landmarks only when this is a keyframe
  if(*asKeyframe) {
    TimerSwitchable matchStereoTimer("2.10 match stereo");
    switch (distortionType) {
      case okvis::cameras::NCameraSystem::RadialTangential: {
        matchStereo<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
              estimator, framesInOut, params, *asKeyframe);
        break;
      }
      case okvis::cameras::NCameraSystem::Equidistant: {
        matchStereo<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
              estimator, framesInOut, params, *asKeyframe);
        break;
      }
      case okvis::cameras::NCameraSystem::RadialTangential8: {
        matchStereo<okvis::cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
              estimator, framesInOut, params, *asKeyframe);
        break;
      }
      case okvis::cameras::NCameraSystem::NoDistortion: {
        matchStereo<okvis::cameras::EucmCamera>(
                estimator, framesInOut, params, *asKeyframe);
        break;
        }
      default:
        OKVIS_THROW(Exception, "Unsupported distortion type.")
        break;
    }
    matchStereoTimer.stop();
    //OKVIS_ASSERT_TRUE(Exception, estimator.areLandmarksInFrontOfCameras(), "after stereo")

  }

  // remove outliers, as the last matching step may have introduced some:
  switch (distortionType) {
  case okvis::cameras::NCameraSystem::RadialTangential: {
    removeOutliers<cameras::PinholeCamera<cameras::RadialTangentialDistortion>>(
      estimator, params.nCameraSystem, framesInOut);
    break;
  }
  case okvis::cameras::NCameraSystem::Equidistant: {
    removeOutliers<cameras::PinholeCamera<cameras::EquidistantDistortion>>(
      estimator, params.nCameraSystem, framesInOut);
    break;
  }
  case okvis::cameras::NCameraSystem::RadialTangential8: {
    removeOutliers<okvis::cameras::PinholeCamera<cameras::RadialTangentialDistortion8>>(
      estimator, params.nCameraSystem, framesInOut);
    break;
  }
  default:
    OKVIS_THROW(Exception, "Unsupported distortion type.")
    break;
  } //ToDo:EUCM

#ifdef OKVIS_USE_NN
  if(params.frontend.use_cnn) {
    // remove matches into dynamic areas
    // get all landmarks
    MapPoints pointMap;
    estimator.getLandmarks(pointMap);
    for(MapPoints::iterator it = pointMap.begin(); it != pointMap.end(); ++it) {
      bool remove = false;
      if(it->second.classification == 10 || it->second.classification == 11) {
        remove = true;
      } else {
      for(auto& obs : it->second.observations) {
        if(!estimator.isKeyframe(StateId(obs.frameId))) continue;
        auto frame = estimator.multiFrame(StateId(obs.frameId));
        if(!frame->isClassified(obs.cameraIndex)) continue;
        cv::Mat classification;
        if(frame->getClassification(obs.cameraIndex, obs.keypointIndex, classification)) {
          if(classification.at<float>(10) > 3.5f) { // Sky
            remove = true;
            Eigen::Vector2d kpt;
            frame->getKeypoint(obs.cameraIndex, obs.keypointIndex, kpt);
            estimator.setLandmarkClassification(it->first, 10);
            break;
          }
          if(classification.at<float>(11) > 53.5f) { // Person
            remove = true;
            estimator.setLandmarkClassification(it->first, 11);
            break;
          }
        }
      }
      }
      if(remove) {
        std::set<KeypointIdentifier> observations = it->second.observations;
        for(auto& obs : observations) {
          estimator.setObservationInformation(
                StateId(obs.frameId), obs.cameraIndex, obs.keypointIndex,
                Eigen::Matrix2d::Identity()*0.0001);
        }
      }
    }
  }
#endif
  estimator.cleanUnobservedLandmarks();

  return trackingQuality >= 0.01;
}

// Propagates pose, speeds and biases with given IMU measurements.
bool Frontend::propagation(
    const okvis::ImuMeasurementDeque& imuMeasurements, const okvis::ImuParameters& imuParams,
    okvis::kinematics::Transformation& T_WS_propagated, okvis::SpeedAndBias& speedAndBiases,
    const okvis::Time& t_start, const okvis::Time& t_end, Eigen::Matrix<double, 15, 15>* covariance,
    Eigen::Matrix<double, 15, 15>* jacobian) const {

  if (imuMeasurements.size() < 2) {
    LOG(WARNING) << "- Skipping propagation as only one IMU measurement has been given to frontend."
                 << " Normal when starting up.";
    return 0;
  }
  int measurements_propagated =
      okvis::ceres::ImuError::propagation(imuMeasurements, imuParams, T_WS_propagated,
                                          speedAndBiases, t_start, t_end, covariance, jacobian);

  return measurements_propagated > 0;
}

void Frontend::endCnnThreads() {
  for(auto & threads : cnnThreads_) {
    for(auto & thread : threads.second) {
      if(thread) {
        thread->join();
        delete thread;
        thread = nullptr;
      }
    }
  }
}

void Frontend::clear()
{
  endCnnThreads();
  isInitialized_ = false;        // Is the pose initialised?
  if (dBowBrisk_) {
    dBowBrisk_->database.clear();
    dBowBrisk_->poseIds.clear(); // Store the multiframe IDs corresponsind to the dBow ones
  }
  if (dBowSE_) {
    dBowSE_->database.clear();
    dBowSE_->poseIds.clear(); // Store the multiframe IDs corresponsind to the dBow ones
  }
  trackingLost_ = false; // Is the tracking currently lost?
}

// Decision whether a new frame should be keyframe or not.
bool Frontend::doWeNeedANewKeyframe(const Estimator &estimator,
                                    std::shared_ptr<okvis::MultiFrame> currentFrame) {
  if (estimator.numFrames() < 4) {
    // just starting, so yes, we need this as a new keyframe
    return true;
  }

  if (!isInitialized_) return false;

  int intersectionCount = 0;
  int unionCount = 0;

  size_t numKeypoints = 0;
  size_t numCamerasWithData = 0;

  // go through all the frames and try to match the initialized keypoints
  std::set<uint64_t> lmIds;
  for (size_t im = 0; im < currentFrame->numFrames(); ++im) {
    const int rows = currentFrame->geometry(im)->imageHeight()/10;
    const int cols = currentFrame->geometry(im)->imageWidth()/10;

    cv::Mat matches = cv::Mat::zeros(rows, cols, CV_8UC1);
    cv::Mat detections = cv::Mat::zeros(rows, cols, CV_8UC1);

    const size_t numB = currentFrame->numKeypoints(im);
    numKeypoints += numB;
    numCamerasWithData += currentFrame->getFrameType(im) != Frame::FrameType::None;
    const double radius = double(std::min(rows,cols))*kptrad;
    cv::KeyPoint keypoint;
    for (size_t k = 0; k < numB; ++k) {
      currentFrame->getCvKeypoint(im, k, keypoint);
      cv::circle(detections, keypoint.pt*0.1, int(radius), cv::Scalar(255), cv::FILLED);
      uint64_t lmId = currentFrame->landmarkId(im, k);
      if (lmId != 0) {
        cv::circle(matches, keypoint.pt*0.1, int(radius), cv::Scalar(255), cv::FILLED);
        lmIds.insert(lmId);
      }
    }

    // IoU
    cv::Mat intersectionMask, unionMask;
    cv::bitwise_and(matches, detections, intersectionMask);
    cv::bitwise_or(matches, detections, unionMask);
    intersectionCount += cv::countNonZero(intersectionMask);
    unionCount += cv::countNonZero(unionMask);
  }

  double overlap = double(intersectionCount)/double(unionCount);

  std::set<StateId> allFrames = estimator.keyFrames();
  allFrames.insert(estimator.loopClosureFrames().begin(), estimator.loopClosureFrames().end());
  for(size_t age = 0; age < estimator.numFrames(); ++age) {
    auto id = estimator.stateIdByAge(age);
    if(!estimator.isInImuWindow(id)) {
      break;
    }
    if(estimator.isKeyframe(id)) {
      allFrames.insert(id);
    }
  }
  double overlapOthers = 0.0;
  for(auto frame : allFrames) {
    int intersectionCount = 0;
    int unionCount = 0;

    // go through all the frames and try to match the initialized keypoints
    auto otherFrame = estimator.multiFrame(frame);
    for (size_t im = 0; im < otherFrame->numFrames(); ++im) {
      const int rows = currentFrame->geometry(im)->imageHeight()/10;
      const int cols = currentFrame->geometry(im)->imageWidth()/10;

      cv::Mat matches = cv::Mat::zeros(rows, cols, CV_8UC1);
      cv::Mat detections = cv::Mat::zeros(rows, cols, CV_8UC1);

      const size_t numB = otherFrame->numKeypoints(im);

      const double radius = double(std::min(rows,cols))*kptrad;
      cv::KeyPoint keypoint;
      for (size_t k = 0; k < numB; ++k) {
        otherFrame->getCvKeypoint(im, k, keypoint);
        cv::circle(detections, keypoint.pt*0.1, int(radius), cv::Scalar(255), cv::FILLED);
        uint64_t lmId = otherFrame->landmarkId(im, k);
        if (lmId != 0 && lmIds.count(lmId)) {
          cv::circle(matches, keypoint.pt*0.1, int(radius), cv::Scalar(255), cv::FILLED);
        }
      }

      // IoU
      cv::Mat intersectionMask, unionMask;
      cv::bitwise_and(matches, detections, intersectionMask);
      cv::bitwise_or(matches, detections, unionMask);
      intersectionCount += cv::countNonZero(intersectionMask);
      unionCount += cv::countNonZero(unionMask);
    }

    overlapOthers = std::max(overlapOthers, double(intersectionCount)/double(unionCount));
  }

  overlap = std::min(overlapOthers, overlap);

  // take a decision
  if(numKeypoints < 7 * numCamerasWithData) {
    // a respectable keyframe needs some detections...
    return false;
  }
  if (float(overlap) > keyframeInsertionOverlapThreshold_
      /*&& double(numMatches)/double(numKeypoints) > 0.35*/) {
    return false;
  } else {
    return true;
  }
}

// Match a new multiframe to existing keyframes
template <class CAMERA_GEOMETRY>
int Frontend::matchToMap(Estimator &estimator, const okvis::ViParameters& params,
                         const uint64_t currentFrameId,
                         const std::set<LandmarkId>* loopClosureLandmarksToUseExclusively,
                         std::set<LandmarkId>* usedLmIds) {

  if (estimator.numFrames() < 2) {
    // just starting, so yes, we need this as a new keyframe
    return 0;
  }

  // get all landmarks
  MapPoints pointMap;
  estimator.getLandmarks(pointMap);

  // these may be needed for loop-closure map fusion
  std::vector<LandmarkId> oldIds, newIds;

  // store the map to be matched
  std::vector<AlignedMap<LandmarkId, LandmarkToMatch>>
      landmarksToMatchVec(params.nCameraSystem.numCameras());

  // match
  int ctr = 0;
  std::vector<cv::Mat> descriptorPool(params.nCameraSystem.numCameras());
  kinematics::Transformation T_WS1 = estimator.pose(StateId(currentFrameId));
  double reprErr = 0.0;
  for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {

    // the current frame to match
    const MultiFramePtr multiFrame = estimator.multiFrame(StateId(currentFrameId));

    const double f = 0.5*(multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthU()
                            + multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthV());
    const double reprThreshold = params.imu.use ? 3.0+f*0.06 : 3.0+f*0.34;

    const size_t numKeypoints = multiFrame->numKeypoints(im);
    const int descByteLen = multiFrame->getDescriptorByteLength(im);
    if(numKeypoints == 0) {
      continue; // no points -- bad!
    }

    // for checks if in image
    const double maxU = multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->imageWidth() + reprThreshold;
    const double maxV = multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->imageHeight() + reprThreshold;

    // prepare landmarks as visible in this frame
    AlignedMap<LandmarkId, LandmarkToMatch> landmarksToMatch;
    const kinematics::Transformation T_SC = *multiFrame->T_SC(im);
    const kinematics::Transformation T_WC1 = T_WS1 * T_SC;
    const kinematics::Transformation T_CW1 = T_WC1.inverse();

    const double focalLength =
        multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthU()
        + multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthV();

    // go through all landmarks
    const size_t numDescriptorsToKeep = 3; // use only best 3
    descriptorPool[im] = cv::Mat(
        int(numDescriptorsToKeep)*pointMap.size(), descByteLen, CV_8UC1);
    uint8_t* dataPtr = descriptorPool[im].data;
    for(MapPoints::const_iterator it = pointMap.begin(); it != pointMap.end(); ++it) {
      if(loopClosureLandmarksToUseExclusively) {
        if(!loopClosureLandmarksToUseExclusively->count(it->first)) {
          continue; // skip non-loop-closure points in this case
        }
      }
      // create landmark
      LandmarkToMatch landmarkToMatch;
      landmarkToMatch.is3d = false;

      // FoV check
      const Eigen::Vector4d hp_W = it->second.point;
      landmarkToMatch.p_W = hp_W.head<3>()/hp_W[3];
      const Eigen::Vector3d r_W = landmarkToMatch.p_W- T_WC1.r();
      const Eigen::Vector3d e_W = r_W.normalized();
      const double r = std::max(0.01, r_W.norm());

      const Eigen::Vector4d hp_C = T_CW1*hp_W;
      Eigen::Vector2d kp;
      const cameras::ProjectionStatus status = multiFrame->geometryAs<CAMERA_GEOMETRY>(im)
                                                 ->projectHomogeneous(hp_C, &kp);
      if(status == cameras::ProjectionStatus::Invalid
          || status == cameras::ProjectionStatus::Behind) {
        continue;
      }

      if (kp[0] < -reprThreshold)
        continue;
      if (kp[1] < -reprThreshold)
        continue;
      if (kp[0] > maxU)
        continue;
      if (kp[1] > maxV)
        continue;

      landmarkToMatch.projection = kp;

      // distinguish whether to consider as 3D point or not.
      const double quality = it->second.quality;

      // obtain map point descriptor, and do some pruning.
      std::vector<double> bestScores(numDescriptorsToKeep, 1.0);
      landmarkToMatch.descriptors = cv::Mat(
          int(numDescriptorsToKeep), descByteLen, CV_8UC1, dataPtr);
      landmarkToMatch.e_W.resize(3,numDescriptorsToKeep);
      landmarkToMatch.r_W.resize(3,numDescriptorsToKeep);
      landmarkToMatch.kids.reserve(numDescriptorsToKeep);
      const LandmarkId landmarkId = it->first;
      size_t o=0;
      for (auto obsiter = it->second.observations.rbegin();
           obsiter != it->second.observations.rend();
           ++obsiter) {

        const KeypointIdentifier kid = *obsiter;

        // Skip if not same descriptor length (we no not match frame with event keypoints)
        if (numEventCameras_ > 0 && numEventCameras_ < numCameras_ &&
            descByteLen != estimator.multiFrame(StateId(kid.frameId))->getDescriptorByteLength(kid.cameraIndex)) {
          continue;
        }

        // remove some descriptors that are unlikely to match
        const kinematics::Transformation T_SC_old =
            *multiFrame->T_SC(kid.cameraIndex);
        const kinematics::Transformation T_WS_old =
            estimator.pose(StateId(kid.frameId));
        const kinematics::Transformation T_WC_old = T_WS_old * T_SC_old;
        const Eigen::Vector3d r_W_old = hp_W.head<3>()/hp_W[3] - T_WC_old.r();

        // check if 3D
        if(!landmarkToMatch.is3d) {
          const Eigen::Vector3d r_close_W = r_W-(0.2/focalLength/quality*r_W_old);
          const double cosA = r_W.normalized().dot(r_close_W.normalized());
          if(cosA > cos(10.0/focalLength)) {
            landmarkToMatch.is3d = true;
          }
        }

        // over 35 degree viewpoint change
        const double cosViewpointChnage = e_W.dot(r_W_old.normalized());
        if(cosViewpointChnage < cos(0.6)
            && !loopClosureLandmarksToUseExclusively) {
          continue;
        }

        // scale change over 50%
        const double scaleChange = fabs(r-r_W_old.norm())/r;
        if((scaleChange > 0.5)
            && !loopClosureLandmarksToUseExclusively) {
          continue;
        }

        const double score = 0.5*(acos(cosViewpointChnage)/0.6+scaleChange/0.5);
        double worstScore = 0.0;
        size_t worstIdx = 0;
        // find location in buffer to write to
        for(size_t n=0; n<numDescriptorsToKeep; ++n) {
          if(bestScores[n] > worstScore) {
            worstScore = bestScores[n];
            worstIdx = n;
          }
        }
        // store if better
        if(score<bestScores[worstIdx]) {
          // copy over descriptors
          const MultiFramePtr oldFrame =
              estimator.multiFrame(StateId(kid.frameId));
          std::memcpy(
              landmarkToMatch.descriptors.data+descByteLen*worstIdx,
              oldFrame->keypointDescriptor(
                  kid.cameraIndex, kid.keypointIndex), descByteLen);

          // remember some other stuff for efficiency
          Eigen::Vector3d e_C;
          oldFrame->getBackProjection(kid.cameraIndex, kid.keypointIndex, e_C);
          landmarkToMatch.e_W.col(worstIdx) = T_WC_old.C()*e_C.normalized();
          landmarkToMatch.r_W.col(worstIdx) = T_WC_old.r();
          landmarkToMatch.kids.push_back(kid);

          // remember which were used
          o = std::max(o, worstIdx);
          bestScores[worstIdx] = score;
        }
      }

      // crop unused bottom rows / right cols
      landmarkToMatch.descriptors = landmarkToMatch.descriptors(cv::Rect(0, 0, descByteLen, o + 1));
      landmarkToMatch.e_W.conservativeResize(3,o + 1);
      landmarkToMatch.r_W.conservativeResize(3,o + 1);
      dataPtr += (o + 1)*descByteLen;

      if(landmarkToMatch.descriptors.rows==0) {
        // no observations -- weird.
        continue;
      }

      // check classification
      if (it->second.classification == 10 || it->second.classification == 11) {
        landmarkToMatch.ignore = true;
      }

      // insert
      landmarksToMatch[landmarkId] = landmarkToMatch;
    }
    landmarksToMatchVec[im] = landmarksToMatch;

    // multithreaded matching
    const size_t num_matching_threads = size_t(params.frontend.num_matching_threads);

    const float distInitVal = multiFrame->getFrameType(im) == Frame::FrameType::Events
                                ? static_cast<float>(superEventParameters_.matching_threshold)
                                : briskMatchingThreshold_;
    std::vector<float> distances(numKeypoints, distInitVal);
    std::vector<LandmarkId> lmIds(numKeypoints);
    AlignedVector<Eigen::Vector4d> hps_W(numKeypoints, Eigen::Vector4d::Zero());
    std::vector<size_t> ctrs(num_matching_threads);
    std::vector<double> reprErrors(num_matching_threads);

    std::vector<std::thread*> threads(num_matching_threads, nullptr);
    for(size_t t = 0; t<num_matching_threads; ++t) {
      threads[t] = new std::thread(
          &Frontend::matchToMapByThread<CAMERA_GEOMETRY>, this, t, num_matching_threads,
              std::cref(estimator), std::cref(params), currentFrameId,
              loopClosureLandmarksToUseExclusively, std::cref(T_WS1),
              std::cref(landmarksToMatch), numKeypoints,
              std::cref(pointMap), im, std::cref(multiFrame), std::ref(distances),
              std::ref(lmIds), std::ref(hps_W), std::ref(ctrs), std::ref(reprErrors));
    }

    for(size_t t = 0; t<num_matching_threads; ++t) {
      threads[t]->join();
      delete threads[t];
      reprErr += reprErrors[t];
    }

    // now insert observations
    for(size_t k = 0; k < numKeypoints; ++k) {
      uint64_t previousId = multiFrame->landmarkId(im,k);
      if(lmIds[k].isInitialised()) {

        if(previousId && loopClosureLandmarksToUseExclusively) {
          // remove
          estimator.removeObservation(StateId(currentFrameId), im, k);
          oldIds.push_back(LandmarkId(previousId));
          newIds.push_back(lmIds[k]);
        }

        multiFrame->setLandmarkId(im, k, lmIds[k].value());
        estimator.addObservation<CAMERA_GEOMETRY>(
              lmIds[k], StateId(currentFrameId), im, k);
        if (landmarksToMatch[lmIds[k]].ignore) {
          estimator.setObservationInformation(StateId(currentFrameId), im, k,
                                              Eigen::Matrix2d::Identity()*0.00001);
        }
        ctr++;
      }
    }
  }
  //OKVIS_ASSERT_TRUE(Exception, estimator.areLandmarksInFrontOfCameras(), "before ransac")
  reprErr /= double(params.frontend.num_matching_threads * params.nCameraSystem.numCameras());

  // remove outliers -- initialise pose only without IMU or when matching with large repr. err.
  MultiFramePtr multiFrame = estimator.multiFrame(StateId(currentFrameId));
  int numInitIter = 2;
  const bool ransacRemoveOutliers = true;
  bool runRansac = !params.imu.use;
  const double f = 0.5*(multiFrame->geometryAs<CAMERA_GEOMETRY>(0)->focalLengthU()
                        + multiFrame->geometryAs<CAMERA_GEOMETRY>(0)->focalLengthV());
  const double strictReprThreshold = 3.0 + f*0.006;
  if (reprErr > strictReprThreshold && params.frontend.ransac_outlier_rejection) {
    if (params.imu.use) {
      LOG(INFO) << "large reprojection error (" << reprErr << "): run RANSAC";
      runRansac = true;
    }
    numInitIter += 2;
  }
  bool secondRansac = false;
  if(runRansac) {
    const bool ransacSuccess = runRansac3d2d(estimator, multiFrame->cameraSystem(), multiFrame,
                                             runRansac, ransacRemoveOutliers);
    T_WS1 = estimator.pose(StateId(currentFrameId));
    if (!ransacSuccess && params.frontend.ransac_outlier_rejection) {
      numInitIter += 4;
      secondRansac = true;
    }
  }

  // do optimisation
  std::vector<StateId> updatedStatesRealtime;
  if(!loopClosureLandmarksToUseExclusively && ctr > 3) {
    estimator.optimiseRealtimeGraph(
        numInitIter, updatedStatesRealtime, params.estimator.realtime_num_threads,
        false, true, isInitialized_);
    if (params.frontend.reprojection_outlier_rejection) {
      /*int numInliers = */removeOutliers<CAMERA_GEOMETRY>(estimator,
                                      params.nCameraSystem,
                                      estimator.multiFrame(StateId(currentFrameId)));
      estimator.optimiseRealtimeGraph(
        2, updatedStatesRealtime, params.estimator.realtime_num_threads,
        false, true, isInitialized_);
    }
    T_WS1 = estimator.pose(StateId(currentFrameId));
  }
  if (ctr <= 3 && isInitialized_ && params.frontend.ransac_outlier_rejection) {
    secondRansac = true;
  }

  // now the non-initialised ones
  for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
    // the current frame to match
    const MultiFramePtr multiFrame = estimator.multiFrame(StateId(currentFrameId));
    const size_t numKeypoints = multiFrame->numKeypoints(im);
    if(numKeypoints == 0) {
      continue; // no points -- bad!
    }

    // prepare landmarks as visible in this frame
    AlignedMap<LandmarkId, LandmarkToMatch> landmarksToMatch;
    const kinematics::Transformation T_SC = *multiFrame->T_SC(im);
    const kinematics::Transformation T_WC1 = T_WS1 * T_SC;
    const kinematics::Transformation T_CW1 = T_WC1.inverse();

    // multithreaded matching
    const size_t num_matching_threads = size_t(params.frontend.num_matching_threads);

    const float distInitVal = multiFrame->getFrameType(im) == Frame::FrameType::Events
                                ? static_cast<float>(superEventParameters_.matching_threshold)
                                : briskMatchingThreshold_;
    std::vector<float> distances(numKeypoints, distInitVal);
    std::vector<LandmarkId> lmIds(numKeypoints);
    AlignedVector<Eigen::Vector4d> hps_W(numKeypoints, Eigen::Vector4d::Zero());
    std::vector<size_t> ctrs(num_matching_threads);

    std::vector<std::thread*> threads(num_matching_threads, nullptr);
    for(size_t t = 0; t<num_matching_threads; ++t) {
      threads[t] = new std::thread(
          &Frontend::matchToMapByThreadUnitialised<CAMERA_GEOMETRY>, this, t, num_matching_threads,
              std::cref(estimator), std::cref(params), currentFrameId,
              loopClosureLandmarksToUseExclusively, std::cref(T_WS1),
              std::cref(landmarksToMatchVec[im]), numKeypoints,
              std::cref(pointMap), im, std::cref(multiFrame), std::ref(distances),
              std::ref(lmIds), std::ref(hps_W), std::ref(ctrs));
    }

    for(size_t t = 0; t<num_matching_threads; ++t) {
      threads[t]->join();
      delete threads[t];
    }

    // now insert observations
    for(size_t k = 0; k < numKeypoints; ++k) {
      uint64_t previousId = multiFrame->landmarkId(im,k);
      if(lmIds[k].isInitialised()) {

        if(previousId && loopClosureLandmarksToUseExclusively) {
          // remove
          estimator.removeObservation(StateId(currentFrameId), im, k);
          oldIds.push_back(LandmarkId(previousId));
          newIds.push_back(lmIds[k]);
        }

        // check bad reprojections into existing frames
        MapPoint2 mpt;
        estimator.getLandmark(lmIds[k], mpt);
        if (hps_W[k].norm() > 1.0e-22) {
          bool badReprojections = false;
          for (const auto &obs : mpt.observations) {
            Eigen::Vector2d ptp;
            Eigen::Vector2d pt;
            const auto &mf = estimator.multiFrame(StateId(obs.frameId));
            mf->getKeypoint(obs.cameraIndex, obs.keypointIndex, pt);
            const auto &cam = mf->geometryAs<CAMERA_GEOMETRY>(obs.cameraIndex);
            const kinematics::Transformation T_WS = estimator.pose(StateId(obs.frameId));
            const kinematics::Transformation T_SC = estimator.extrinsics(StateId(obs.frameId),
                                                                         obs.cameraIndex);
            //Eigen::Vector4d hpW = mpt.point;
            Eigen::Vector4d hpC = T_SC.inverse() * T_WS.inverse() * hps_W[k];
            auto s = cam->projectHomogeneous(hpC, &ptp);
            if (!(s == cameras::ProjectionStatus::Successful && (pt - ptp).norm() < 4.0)) {
              badReprojections = true;
              break;
            }
          }
          if (badReprojections) {
            continue;
          }
        }

        Eigen::Vector2d pt1;
        Eigen::Vector2d pt1p;
        multiFrame->getKeypoint(im, k, pt1);
        const auto &cam1 = multiFrame->geometryAs<CAMERA_GEOMETRY>(im);
        if (hps_W[k].norm() > 1.0e-22 && !estimator.isLandmarkInitialised(lmIds[k])) { //ugly
          // check current reprojection
          auto s1 = cam1->projectHomogeneous(T_WC1.inverse() * hps_W[k], &pt1p);
          if (!(s1 == cameras::ProjectionStatus::Successful && (pt1 - pt1p).norm() < 4.0)) {
            continue;
          }

          // accept and set position
          estimator.setLandmark(lmIds[k], hps_W[k], true);
        } else {
          auto s1 = cam1->projectHomogeneous(T_WC1.inverse() * Eigen::Vector4d(mpt.point), &pt1p);
          if (!(s1 == cameras::ProjectionStatus::Successful && (pt1 - pt1p).norm() < 4.0)) {
            continue;
          }
        }

        // accept and set observation
        multiFrame->setLandmarkId(im, k, lmIds[k].value());
        estimator.addObservation<CAMERA_GEOMETRY>(
            lmIds[k], StateId(currentFrameId), im, k);
        if (landmarksToMatch[lmIds[k]].ignore) {
          estimator.setObservationInformation(StateId(currentFrameId), im, k,
                                              Eigen::Matrix2d::Identity()*0.00001);
        }
        if (usedLmIds) {
          usedLmIds->insert(lmIds[k]);
        }
        ctr++;
      }
    }
  }
  //OKVIS_ASSERT_TRUE(Exception, estimator.areLandmarksInFrontOfCameras(), "after non-initialised match to map")

  // merge landmarks, if loop-closure matching
  if(loopClosureLandmarksToUseExclusively) {
    estimator.mergeLandmarks(oldIds, newIds);
  }

  // final two steps optimisation
  if (secondRansac) {
    LOG(INFO) << "Running RANSAC also with uninitialised landmarks";
    const bool ransacSuccess = runRansac3d2d(estimator, multiFrame->cameraSystem(), multiFrame,
                                             secondRansac, ransacRemoveOutliers);
    T_WS1 = estimator.pose(StateId(currentFrameId));
    if (!ransacSuccess) {
      numInitIter += 4;
    }
    estimator.optimiseRealtimeGraph(
    numInitIter, updatedStatesRealtime, params.estimator.realtime_num_threads,
        false, true, isInitialized_);
  }
  //OKVIS_ASSERT_TRUE(Exception, estimator.areLandmarksInFrontOfCameras(), "after match to map")

  return ctr;
}

// Match a new multiframe to existing keyframes:
template <class CAMERA_GEOMETRY>
void Frontend::matchToMapByThread(
    size_t threadIdx, size_t numThreads, const Estimator &estimator,
    const okvis::ViParameters& params, const uint64_t currentFrameId,
    const std::set<LandmarkId>* loopClosureLandmarksToUseExclusively,
    const kinematics::Transformation& T_WS1,
    const AlignedMap<LandmarkId, LandmarkToMatch>& landmarksToMatch,
    size_t numKeypoints, const MapPoints& pointMap,
    size_t im, const MultiFramePtr&  multiFrame, std::vector<float>& distances,
    std::vector<LandmarkId>& lmIds, AlignedVector<Eigen::Vector4d>& hps_W,
    std::vector<size_t>& ctrs,
    std::vector<double>& reprErrors) const {

  const kinematics::Transformation T_SC = *multiFrame->T_SC(im);
  const kinematics::Transformation T_WC1 = T_WS1 * T_SC;
  const kinematics::Transformation T_CW1 = T_WC1.inverse();

  const double f = 0.5*(multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthU()
                   + multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthV());

  const double reprojectionThreshold = params.imu.use ? 3.0+f*0.06 : 3.0+f*0.34;
  const double reprojectionThresholdSq = reprojectionThreshold * reprojectionThreshold;

  ctrs[threadIdx] = 0;

  // go through all landmarks
  const size_t segment = numKeypoints/numThreads;
  const size_t startK = segment*threadIdx;
  const size_t endK = threadIdx+1 == numThreads ? numKeypoints : startK + segment;
  const uint8_t* ddata = multiFrame->keypointDescriptor(im, 0);
  const int descByteLen = multiFrame->getDescriptorByteLength(im);
  const Frame::FrameType frameType = multiFrame->getFrameType(im);
  Eigen::Matrix2Xd keypoints(2,numKeypoints);
  std::vector<bool> use(numKeypoints, true);
  for(size_t k = startK; k < endK; k++) {
    Eigen::Vector2d keypoint;
    multiFrame->getKeypoint(im, k, keypoint);
    keypoints.col(k) = keypoint;
    const uint64_t previousId = multiFrame->landmarkId(im,k);
    if(previousId&&!loopClosureLandmarksToUseExclusively) {
      use[k] = false; // I don't remember why this could happen -- just being paranoid.
      continue; // already matched
    }
  }
  for(auto it = landmarksToMatch.begin(); it != landmarksToMatch.end(); ++it) {
    if (it->second.descriptors.cols != descByteLen) {
      // We do not match event and frame descriptors (different length)
      continue;
    }

    if(!it->second.is3d) {
      continue;
    }

    if(loopClosureLandmarksToUseExclusively) {
      if(!loopClosureLandmarksToUseExclusively->count(it->first)) {
        continue; // skip non-loop-closure points in this case
      }
    }

    // match all present descriptors
    const Eigen::Vector2d projection = it->second.projection;
    for(size_t k = startK; k < endK; k++) {

      if(!use[k]) {
        continue;
      }

      // also check image distance, unless tracking lost.
      const Eigen::Vector2d reprDist = projection - keypoints.col(k);
      if (reprDist.dot(reprDist) > reprojectionThresholdSq) {
        continue;
      }

      const uint8_t* descriptorK = ddata + k*descByteLen;
      for(int d = 0; d<it->second.descriptors.rows; ++d) {
        float dist;
        if (frameType == Frame::FrameType::Events)  {
          dist = static_cast<float>(superevent::cos_distance(descriptorK,
              it->second.descriptors.ptr<uint8_t>() + d*descByteLen));
        } else {
          dist = brisk::Hamming::PopcntofXORed(descriptorK,
              it->second.descriptors.ptr<uint8_t>() + d*descByteLen, 3);
        }
        if(dist < distances[k]) {
          distances[k] = dist;
          lmIds[k] = it->first;
          ctrs[threadIdx]++;
          reprErrors[threadIdx] += sqrt(reprDist.dot(reprDist));
        }
      }
    }
  }
  reprErrors[threadIdx] /= double(ctrs[threadIdx]);
}

// Match a new multiframe to existing keyframes:
template <class CAMERA_GEOMETRY>
void Frontend::matchToMapByThreadUnitialised(
    size_t threadIdx, size_t numThreads, const Estimator &estimator,
    const okvis::ViParameters& params, const uint64_t currentFrameId,
    const std::set<LandmarkId>* loopClosureLandmarksToUseExclusively,
    const kinematics::Transformation& T_WS1,
    const AlignedMap<LandmarkId, LandmarkToMatch>& landmarksToMatch,
    size_t numKeypoints, const MapPoints& pointMap,
    size_t im, const MultiFramePtr&  multiFrame, std::vector<float>& distances,
    std::vector<LandmarkId>& lmIds, AlignedVector<Eigen::Vector4d>& hps_W,
    std::vector<size_t>& ctrs) const {

  const kinematics::Transformation T_SC = *multiFrame->T_SC(im);
  const kinematics::Transformation T_WC1 = T_WS1 * T_SC;
  const kinematics::Transformation T_CW1 = T_WC1.inverse();

  ctrs[threadIdx] = 0;

  const double focalLength =
      0.5*(multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthU()
      + multiFrame->geometryAs<CAMERA_GEOMETRY>(im)->focalLengthV());

  // go through all landmarks
  const size_t segment = numKeypoints/numThreads;
  const size_t startK = segment*threadIdx;
  const size_t endK = threadIdx+1 == numThreads ? numKeypoints : startK + segment;
  const uint8_t* ddata = multiFrame->keypointDescriptor(im, 0);
  const int descByteLen = multiFrame->getDescriptorByteLength(im);
  const Frame::FrameType frameType = multiFrame->getFrameType(im);
  Eigen::Matrix3Xd e_Ws(3,numKeypoints);
  std::vector<uint64_t> previousIds(numKeypoints,0);
  std::vector<bool> use(numKeypoints,false);
  for(size_t k = startK; k < endK; k++) {
    Eigen::Vector3d e1_C;
    if(multiFrame->getBackProjection(im, k, e1_C)){
      const Eigen::Vector3d e1_W = T_WC1.C()*e1_C.normalized();
      e_Ws.col(k) = e1_W;
      const uint64_t previousId = multiFrame->landmarkId(im,k);
      previousIds[k] = previousId;
      if(previousId&&!loopClosureLandmarksToUseExclusively) {
        continue; // already matched
      }
      use[k] = true;
    }
  }
  const double sigma = 1.0/focalLength;
  const double cos6Sigma = cos(6.0*sigma);
  for(auto it = landmarksToMatch.begin(); it != landmarksToMatch.end(); ++it) {
    if (it->second.descriptors.cols != descByteLen) {
      // We do not match event and frame descriptors (different length)
      continue;
    }

    if(it->second.is3d) {
      continue;
    }

    if(loopClosureLandmarksToUseExclusively) {
      if(!loopClosureLandmarksToUseExclusively->count(it->first)) {
        continue; // skip non-loop-closure points in this case
      }
    }

    // match all present descriptors
    for(size_t k = startK; k < endK; k++) {

      if(!use[k]) {
        continue;
      }

      // also check epipolar distance (later)
      const Eigen::Vector3d e1_W=e_Ws.col(k);
      const uint8_t* descriptorK = ddata + k*descByteLen;
      for(int d = 0; d<it->second.descriptors.rows; ++d) {
        float dist;
        if (frameType == Frame::FrameType::Events)  {
          dist = static_cast<float>(superevent::cos_distance(descriptorK,
              it->second.descriptors.ptr<uint8_t>() + d*descByteLen));
        } else {
          dist = brisk::Hamming::PopcntofXORed(descriptorK,
              it->second.descriptors.ptr<uint8_t>() + d*descByteLen, 3);
        }

        if(dist < distances[k]) {

          // epipolar distance check
          const Eigen::Vector3d e0_W = it->second.e_W.col(d);
          const Eigen::Vector3d r0_W = it->second.r_W.col(d);

          if(e0_W.dot(e1_W)<cos6Sigma) { // otherwise parallel... will be OK.
            const Eigen::Vector3d et_W = (T_WC1.r() - r0_W).normalized();
            const Eigen::Vector3d n0_W = e0_W.cross(et_W).normalized();
            const Eigen::Vector3d n1_W = e1_W.cross(et_W).normalized();
            if((n0_W.dot(n1_W) < cos6Sigma)) {
              continue; // not in epipolar plane
            }
            if((e0_W.cross(e1_W)).dot((n0_W + n0_W).normalized())>0.0) {
              continue; // divergent rays
            }
          }

          // try triangulation
          bool isValid = false;
          bool isParallel = false;
          Eigen::Vector4d hp_W = triangulation::triangulateFast(
              r0_W, e0_W, T_WC1.r(), e1_W, sigma, isValid, isParallel);

          if(!isValid) {
            continue;
          }

          // check if too close (out of focus)
          const Eigen::Vector3d p_W = hp_W.head<3>()/hp_W[3];
          if((p_W-r0_W).norm() < 0.2) {
            isValid = false;
          }
          if((p_W-T_WC1.r()).norm() < 0.2) {
            isValid = false;
          }
          if(!isValid) {
            continue;
          }

          if(it->first.value()==previousIds[k]) {
            ctrs[threadIdx]++; // still counts, already correct match...
            break; // the match is already done...
          }

          distances[k] = dist;
          lmIds[k] = it->first;
          ctrs[threadIdx]++;
          if(!isParallel) {
            hps_W[k] = hp_W;
          }
        }
      }
    }
  }
}

/// \brief Temporary match info storage.
struct MatchInfo {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector4d hp_W; ///< 3D point.
  size_t k1 = 0; ///< Match idx.
  bool matching = false; ///< Does it match?
  bool initialisable = false; ///< Initialisable?
  double quality = 0.0; ///< 3D quality.
};

template <class CAMERA_GEOMETRY>
int Frontend::matchMotionStereo(Estimator& estimator, const ViParameters &params,
                                 const uint64_t currentFrameId, bool& rotationOnly) {
  int retCtr = 0;
  rotationOnly = true;

  kinematics::Transformation T_WS1 = estimator.pose(StateId(currentFrameId));

  // find close frames
  TimerSwitchable matchMotionStereoTimer2("2.02.1 match motion stereo: prepare");
  std::set<StateId> allFrames;
  allFrames.insert(estimator.keyFrames().begin(), estimator.keyFrames().end());
  allFrames.insert(estimator.imuFrames().begin(), estimator.imuFrames().end());
  for(const auto & id : estimator.imuFrames()) {
    if(!estimator.isKeyframe(id)) {
      allFrames.erase(id);
    }
  }
  // use same camera modality (frame or event) as reference
  const MultiFramePtr currentFrame = estimator.multiFrame(StateId(currentFrameId));
  StateId previousFrameId = estimator.stateIdByAge(1);
  for(size_t age = 1; age < estimator.numFrames(); ++age) {
    const StateId id = estimator.stateIdByAge(age);
    const MultiFramePtr frame = estimator.multiFrame(id);
    bool sameKind = false;
    for(size_t im = 0; frame && im < frame->numFrames() && !sameKind; ++im) {
      sameKind = frame->getFrameType(im) != Frame::FrameType::None
                 && frame->getFrameType(im) == currentFrame->getFrameType(im);
    }
    if(sameKind) {
      previousFrameId = id;
      break;
    }
  }
  std::vector<std::pair<double, StateId>> overlaps;
  for(auto & id : allFrames) {
    if(id == previousFrameId) {
      overlaps.push_back(std::pair<double, StateId>(1.0, id));
      continue;
    }
    const double overlap = estimator.overlapFraction(
          estimator.multiFrame(previousFrameId),estimator.multiFrame(id));
    overlaps.push_back(std::pair<double, StateId>(overlap, id));
  }
  std::sort(overlaps.begin(), overlaps.end());
  std::vector<StateId> matchFrameIds;

  for(size_t i=0; i<overlaps.size(); ++i) {
    if(overlaps[overlaps.size()-i-1].first <= 1.0e-8) break;
    matchFrameIds.push_back(overlaps[overlaps.size()-i-1].second);
  }

  matchMotionStereoTimer2.stop();

  kinematics::Transformation T_WS0;
  bool firstFrame = true;
  for (auto olderFrameId : matchFrameIds) {
    T_WS0 = estimator.pose(olderFrameId);
    for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
      const kinematics::Transformation T_SC0 = estimator.extrinsics(StateId(olderFrameId), im);
      const kinematics::Transformation T_SC1 = estimator.extrinsics(StateId(currentFrameId), im);
      const kinematics::Transformation T_WC0 = T_WS0 * T_SC0;
      const kinematics::Transformation T_WC1 = T_WS1 * T_SC1;
      // match
      MultiFramePtr multiFrame0 = estimator.multiFrame(olderFrameId);
      MultiFramePtr multiFrame1 = estimator.multiFrame(StateId(currentFrameId));
      const int descByteLen0 = multiFrame0->getDescriptorByteLength(im);
      const int descByteLen1 = multiFrame1->getDescriptorByteLength(im);
      if (descByteLen0 != descByteLen1) continue;  // We do not match event and frame descriptors
      const Frame::FrameType frameType = multiFrame0->getFrameType(im);
      const float matchingThreshold = frameType == Frame::FrameType::Events ? superEventParameters_.matching_threshold : briskMatchingThreshold_;
      const size_t k0Size = multiFrame0->numKeypoints(im);
      const size_t k1Size = multiFrame1->numKeypoints(im);
      const auto camera = multiFrame0->geometryAs<CAMERA_GEOMETRY>(im);
      const double f0 = 0.5* (camera->focalLengthU() + camera->focalLengthV());

      // preprocess matchable set, get descriptors close in memory
      std::vector<size_t> k1s;
      k1s.reserve(k1Size);
      cv::Mat desc1(k1Size, descByteLen0, CV_8UC1);
      for(size_t k1 = 0; k1 < k1Size; ++k1) {
        const uint64_t id1 = multiFrame1->landmarkId(im, k1);
        if(id1) {
          continue; // already matched
        }
        std::memcpy(
          desc1.ptr<uint8_t>()+descByteLen0*k1s.size(),
          multiFrame1->keypointDescriptor(im, k1), descByteLen0);
        k1s.push_back(k1);
      }
      desc1 = desc1(cv::Rect(0,0,descByteLen0,k1s.size()));

      AlignedVector<MatchInfo> matchInfos(k0Size);

      // vector container stores threads
      std::vector<std::thread> workers;
      for (size_t t = 0; t < size_t(params.frontend.num_matching_threads); t++) {
        workers.push_back(std::thread([this, t, k0Size, im, &multiFrame0, &estimator, f0, k1s,
                                      &T_WC0, &T_WC1, &multiFrame1, &olderFrameId, &matchInfos,
                                       &params, &camera, desc1, descByteLen0, frameType,
                                       matchingThreshold]() {
          for(size_t k0 = t; k0 < k0Size; k0 += size_t(params.frontend.num_matching_threads)) {
            uint64_t id0 = multiFrame0->landmarkId(im, k0);
            if(id0) {
              if(!estimator.isLandmarkAdded(LandmarkId(id0))) {
                continue; // weird
              }
              if(estimator.isLandmarkInitialised(LandmarkId(id0))) {
                continue; // already matched
              }
            }

            float distances = matchingThreshold;
            bool initialisable = false;
            double quality = 0.0;
            Eigen::Vector4d hps_W(0,0,0,0);
            size_t k1_max=1000;

            // pre-fetch frame 0 stuff
            const uint8_t* d0 = multiFrame0->keypointDescriptor(im, k0);
            double size0;
            multiFrame0->getKeypointSize(im, k0, size0);
            Eigen::Vector2d pt0;
            multiFrame0->getKeypoint(im, k0, pt0);
            Eigen::Vector3d e0_C;
            if(!multiFrame0->getBackProjection(im, k0, e0_C)) continue;
            const Eigen::Vector3d e0_W = (T_WC0.C()*e0_C).normalized();
            const double sigma = size0/f0 * 0.125;

            if(estimator.isObserved(KeypointIdentifier{olderFrameId.value(), im, k0})) {
              continue; // already matched
            }

            for(size_t kk = 0; kk < k1s.size(); ++kk) {
              const size_t k1 = k1s[kk];
              float dist;
              if (frameType == Frame::FrameType::Events) {
                dist = static_cast<float>(superevent::cos_distance(d0,
                    desc1.ptr<uint8_t>()+kk*descByteLen0));
              } else {
                dist = brisk::Hamming::PopcntofXORed(d0,
                    desc1.ptr<uint8_t>()+kk*descByteLen0, 3);
              }
              if(dist < distances) {
                // it's a match!

                // triangulate
                bool isValid = false;
                bool isParallel = false;
                Eigen::Vector3d e1_C;
                if(!multiFrame1->getBackProjection(im, k1, e1_C)) continue;
                const Eigen::Vector3d e1_W = (T_WC1.C()*e1_C).normalized();
                if(e0_W.dot(e1_W) < 0.5) continue;

                Eigen::Vector4d hp_W = triangulation::triangulateFast(
                      T_WC0.r(), e0_W, T_WC1.r(), e1_W, sigma, isValid, isParallel);

                if(!isValid) {
                  continue;
                }

                // check if too close (out of focus)
                const Eigen::Vector4d hp_C0 = (T_WC0.inverse()*hp_W);
                const Eigen::Vector4d hp_C1 = (T_WC1.inverse()*hp_W);

                if(e0_W.transpose()*e1_W < 0.8) {
                  isValid = false;
                }

                hp_W = hp_W/hp_W[3];
                if(hp_C0[2]/hp_C0[3] < 0.2) {
                  isValid = false;
                }
                if(hp_C1[2]/hp_C1[3] < 0.2) {
                  isValid = false;
                }

                // remember
                if(/*dist<distances && */isValid) {
                  k1_max = k1;
                  distances=dist;
                  quality = acos((hp_W.head<3>()-T_WC0.r()).normalized()
                                 .dot((hp_W.head<3>()-T_WC1.r()).normalized()));
                  hps_W = hp_W;
                  initialisable = !isParallel;
                }
              }
            }

            // add observations and initialise
            if(distances < matchingThreshold) {
              Eigen::Vector2d pt1p;
              Eigen::Vector2d pt1;
              multiFrame1->getKeypoint(im, k1_max, pt1);
              auto s1 = camera->projectHomogeneous(T_WC1.inverse()*hps_W, &pt1p);
              if(s1 == cameras::ProjectionStatus::Successful && (pt1-pt1p).norm()<4.0) {
                matchInfos[k0] = MatchInfo{hps_W, k1_max, true, initialisable, quality};
              }
            }
          }
        }));
      }

      // join all matcher threads
      std::for_each(workers.begin(), workers.end(), [](std::thread &worker) {
          worker.join();
      });

      // finally insert the actual matches
      for(size_t k0=0; k0<k0Size; ++k0) {
        const MatchInfo & mInfo = matchInfos.at(k0);
        uint64_t id0 = multiFrame0->landmarkId(im, k0);
        if(!mInfo.matching) {
          continue;
        }

        if(id0) {
          if(estimator.isLandmarkInitialised(LandmarkId(id0))) {
            continue; // already matched
          }
          if(!estimator.isLandmarkAdded(LandmarkId(id0))) {
            continue; // weird!
          }
        }
        if(estimator.isObserved(KeypointIdentifier{olderFrameId.value(), im, k0})) {
          continue; // already matched
        }

        const uint64_t id1 = multiFrame1->landmarkId(im, mInfo.k1);
        if(id1) {
          continue; // already matched
        }

        if(id0){
          MapPoint2 lm;
          estimator.getLandmark(LandmarkId(id0), lm);
          if(lm.quality<mInfo.quality) {
            estimator.setLandmark(LandmarkId(id0), mInfo.hp_W, mInfo.initialisable);
          }
        } else {
          id0 = estimator.addLandmark(mInfo.hp_W, mInfo.initialisable).value();
          multiFrame0->setLandmarkId(im, k0, id0);
          OKVIS_ASSERT_TRUE_DBG(Exception, estimator.isLandmarkAdded(LandmarkId(id0)),
                              id0<<" not added, bug")
          estimator.addObservation<CAMERA_GEOMETRY>(LandmarkId(id0), StateId(olderFrameId), im, k0);
        }

        multiFrame1->setLandmarkId(im, mInfo.k1, id0);
        estimator.addObservation<CAMERA_GEOMETRY>(
              LandmarkId(id0), StateId(currentFrameId), im, mInfo.k1);
        retCtr++;
      }
    }

    bool rotationOnly_tmp = false;
    static const bool removeOutliers = true;

    // do RANSAC 2D2D for initialization only
    const bool initialisePose =  (!isInitialized_);
    if(!isInitialized_) {
      runRansac2d2d(estimator, params, currentFrameId, olderFrameId.value(), initialisePose,
                    removeOutliers, rotationOnly_tmp);
    }

    if (firstFrame) {
      rotationOnly = rotationOnly_tmp;
      firstFrame = false;
    }
  }

  return retCtr;
}

// Match the frames inside the multiframe to each other to initialise new landmarks.
template <class CAMERA_GEOMETRY>
void Frontend::matchStereo(Estimator &estimator, std::shared_ptr<okvis::MultiFrame> multiFrame,
                           const okvis::ViParameters& params, bool asKeyframe) {
  const size_t camNumber = multiFrame->numFrames();
  const uint64_t mfId = multiFrame->id();

  // needed later:
  kinematics::Transformation T_WS = estimator.pose(StateId(mfId));

  for (size_t im0 = 0; im0 < camNumber; im0++) {
    const kinematics::Transformation T_SC0 = *multiFrame->T_SC(im0);

    for (size_t im1 = im0 + 1; im1 < camNumber; im1++) {
      // first, check the possibility for overlap
      // FIXME: implement this in the Multiframe...!!

      // check overlap
      if (!multiFrame->hasOverlap(im0, im1)) {
        continue;
      }

      // useful later:
      const kinematics::Transformation T_SC1 = *multiFrame->T_SC(im1);
      const kinematics::Transformation T_WC0 = T_WS * T_SC0;
      const kinematics::Transformation T_WC1 = T_WS * T_SC1;

      {
        // match
        MultiFramePtr multiFrame = estimator.multiFrame(StateId(mfId));
        const size_t k0Size = multiFrame->numKeypoints(im0);
        const size_t k1Size = multiFrame->numKeypoints(im1);
        if (multiFrame->getDescriptorByteLength(im0) != multiFrame->getDescriptorByteLength(im1)) continue;  // We do not match event and frame descriptors
        const Frame::FrameType frameType = multiFrame->getFrameType(im0);
        const float matchingThreshold = frameType == Frame::FrameType::Events ? superEventParameters_.matching_threshold : briskMatchingThreshold_;
        const auto camera0 = multiFrame->geometryAs<CAMERA_GEOMETRY>(im0);
        const auto camera1 = multiFrame->geometryAs<CAMERA_GEOMETRY>(im1);
        const double f0 = 0.5* (camera0->focalLengthU() + camera0->focalLengthV());
        const double f1 = 0.5* (camera1->focalLengthU() + camera1->focalLengthV());
        for(size_t k0 = 0; k0 < k0Size; ++k0) {
          float distances = matchingThreshold;
          bool initialisable=  false;
          Eigen::Vector4d hps_W;
          size_t k1_match = 0;

          for(size_t k1 = 0; k1 < k1Size; ++k1) {
            float dist;
            if (frameType == Frame::FrameType::Events) {
              dist = static_cast<float>(superevent::cos_distance(
                  multiFrame->keypointDescriptor(im0, k0),
                  multiFrame->keypointDescriptor(im1, k1)));
            } else {
              dist = brisk::Hamming::PopcntofXORed(
                  multiFrame->keypointDescriptor(im0, k0),
                  multiFrame->keypointDescriptor(im1, k1), 3);
            }
            if(dist < distances) {
              // it's a match!
              double size0, size1;
              multiFrame->getKeypointSize(im0, k0, size0);
              multiFrame->getKeypointSize(im1, k1, size1);
              Eigen::Vector2d pt0, pt1;
              multiFrame->getKeypoint(im0, k0, pt0);
              multiFrame->getKeypoint(im1, k1, pt1);
              const double sigma = std::max(size0/f0, size1/f1) * 0.125;

              // triangulate
              bool isValid = false;
              bool isParallel = false;
              Eigen::Vector3d e0_C, e1_C;
              if(!multiFrame->getBackProjection(im0, k0, e0_C)) continue;
              if(!multiFrame->getBackProjection(im1, k1, e1_C)) continue;
              Eigen::Vector3d e0_W = (T_WC0.C()*e0_C).normalized();
              Eigen::Vector3d e1_W = (T_WC1.C()*e1_C).normalized();
              Eigen::Vector4d hp_W = triangulation::triangulateFast(
                    T_WC0.r(), e0_W, T_WC1.r(), e1_W, sigma, isValid, isParallel);

              // check if too close
              const Eigen::Vector4d hp_C0 = (T_WC0.inverse()*hp_W);
              const Eigen::Vector4d hp_C1 = (T_WC1.inverse()*hp_W);

              hp_W = hp_W/hp_W[3];

              if(hp_C0[2]/hp_C0[3] < 0.1) {
                isValid = false;
              }
              if(hp_C1[2]/hp_C1[3] <  0.1) {
                isValid = false;
              }

              if(e0_W.transpose()*e1_W < 0.8) {
                isValid = false;
              }

              // add observations and initialise
              if(isValid) {
                distances = dist;
                hps_W = hp_W;
                k1_match = k1;
                initialisable = !isParallel;
              }
            }
          }

          if(distances<matchingThreshold) {
            Eigen::Vector2d pt0, pt1;
            multiFrame->getKeypoint(im0, k0, pt0);
            multiFrame->getKeypoint(im1, k1_match, pt1);
            uint64_t lmId = 0;
            const uint64_t id0 = multiFrame->landmarkId(im0, k0); // may change!!
            uint64_t id1 = multiFrame->landmarkId(im1, k1_match);
            bool add0 = false;
            bool add1 = false;
            if(id0 && id1) {
              if (id0 != id1) {
                estimator.mergeLandmark(LandmarkId(id1), LandmarkId(id0));
                id1 = id0;
              }
              if(!estimator.isLandmarkInitialised(LandmarkId(id0))) {
                // only re-assess initialisation
                if(initialisable) {
                  //estimator.setLandmarkInitialized(id0, initialiseable);
                  estimator.setLandmark(LandmarkId(id0), hps_W, true); /// \todo check true
                }
              } // else we do nothing, because already initialised and matched.
            } else if(id1) {
              // only add observation into frame0
              lmId = id1;
              add0 = true;

            } else if(id0) {
              // only add observation into frame1
              lmId = id0;
              add1 = true;
            } else {
              if(!asKeyframe){
                continue; // we don't want to create new stuff from non-keyframes
              }
              add0 = true;
              add1 = true;
              // need new point

              lmId = estimator.addLandmark(hps_W, initialisable).value();
              OKVIS_ASSERT_TRUE_DBG(
                  Exception, estimator.isLandmarkAdded(LandmarkId(lmId)),
                  lmId<<" not added, bug")
            }
            if(add0) {
              // verify (again, because landmark may not have been reset)
              Eigen::Vector2d pt0p;
              MapPoint2 mapPoint;
              estimator.getLandmark(LandmarkId(lmId), mapPoint);
              Eigen::Vector4d hp_eff_W = mapPoint.point;
              auto s0 = camera0->projectHomogeneous(T_WC0.inverse()*hp_eff_W, &pt0p);
              if(s0 == cameras::ProjectionStatus::Successful && (pt0-pt0p).norm()<4.0) {
                // safe to add.
                multiFrame->setLandmarkId(im0, k0, lmId);
                estimator.addObservation<CAMERA_GEOMETRY>(LandmarkId(lmId), StateId(mfId), im0, k0);
              }
            }
            if(add1) {
              // verify (again, because landmark may not have been reset)
              Eigen::Vector2d pt1p;
              MapPoint2 mapPoint;
              estimator.getLandmark(LandmarkId(lmId), mapPoint);
              Eigen::Vector4d hp_eff_W = mapPoint.point;
              auto s1 = camera1->projectHomogeneous(T_WC1.inverse()*hp_eff_W, &pt1p);
              if(s1 == cameras::ProjectionStatus::Successful && (pt1-pt1p).norm()<4.0) {
                multiFrame->setLandmarkId(im1, k1_match, lmId);
                estimator.addObservation<CAMERA_GEOMETRY>(
                  LandmarkId(lmId), StateId(mfId), im1, k1_match);
              }
            }
          }
        }
      }
    }
  }

  // TODO: for more than 2 cameras check that there were no duplications!

  // TODO: ensure 1-1 matching.
}
template<class CAMERA_GEOMETRY>
int Frontend::removeOutliers(Estimator &estimator,
                             const okvis::cameras::NCameraSystem &nCameraSystem,
                             std::shared_ptr<okvis::MultiFrame> currentFrame)
{
  const size_t camNumber = currentFrame->numFrames();
  const uint64_t mfId = currentFrame->id();

  // needed later:
  kinematics::Transformation T_WS = estimator.pose(StateId(mfId));

  int ctr = 0;

  for (size_t im = 0; im < camNumber; im++) {
    const kinematics::Transformation T_SC = *currentFrame->T_SC(im);
    const kinematics::Transformation T_WCi = T_WS * T_SC;
    const kinematics::Transformation T_CiW = T_WCi.inverse();
    const size_t kSize = currentFrame->numKeypoints(im);
    for (size_t k = 0; k < kSize; ++k) {
      uint64_t lmId = currentFrame->landmarkId(im, k);
      if (lmId) {
        Eigen::Vector2d pt, proj;
        if (currentFrame->getKeypoint(im, k, pt)) {
          //Eigen::Vector3d e_Ci;
          //if (currentFrame->getBackProjection(im, k, e_Ci)) {
          MapPoint2 lm;
          if (estimator.getLandmark(LandmarkId(lmId), lm)) {
            bool remove = false;
            const Eigen::Vector4d hp_W = lm.point;
            Eigen::Vector4d hp_Ci = T_CiW * hp_W;
            const auto camera = currentFrame->geometryAs<CAMERA_GEOMETRY>(im);
            if (cameras::ProjectionStatus::Successful == camera->projectHomogeneous(hp_Ci, &proj)) {
              if ((proj - pt).norm() > 4.0) {
                remove = true;
              }
            } else {
              remove = true;
            }
            if (!remove) {
              ctr++;
            } else {
              estimator.removeObservation(StateId(mfId), im, k);
            }
          }
        }
      }
    }
  }
  return ctr;
}

// Perform 3D/2D RANSAC.
bool Frontend::runRansac3d2d(
    Estimator &estimator, const okvis::cameras::NCameraSystem& nCameraSystem,
    std::shared_ptr<okvis::MultiFrame> currentFrame, bool initializePose, bool removeOutliers) {
  if (estimator.numFrames() < 2) {
    // nothing to match against, we are just starting up.
    return false;
  }

  /////////////////////
  //   KNEIP RANSAC
  /////////////////////
  int numInliers = 0;

  // absolute pose adapter for Kneip toolchain
  opengv::absolute_pose::FrameNoncentralAbsoluteAdapter adapter(
    estimator, nCameraSystem, currentFrame);

  size_t numCorrespondences = adapter.getNumberCorrespondences();
  if (numCorrespondences < 10) return int(numCorrespondences);

  // create a RelativePoseSac problem and RANSAC
  typedef opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem<
        opengv::absolute_pose::FrameNoncentralAbsoluteAdapter> AbsoluteModel;
  opengv::sac::Ransac<AbsoluteModel> ransac;
  std::shared_ptr<AbsoluteModel> absposeproblem_ptr(
        new AbsoluteModel(adapter, AbsoluteModel::Algorithm::GP3P));
  ransac.sac_model_ = absposeproblem_ptr;
  ransac.threshold_ = 16;
  ransac.max_iterations_ = 50;
  // initial guess not needed...
  // run the ransac
  ransac.computeModel(0);

  // deal with outliers and assign transformation
  numInliers = int(ransac.inliers_.size());
  if (numInliers >= 10
      && double(ransac.inliers_.size())/double(numCorrespondences) > ransac_threshold_) {
    // kick out outliers:
    if(removeOutliers) {
      std::vector<bool> inliers(numCorrespondences, false);
      for (size_t k = 0; k < ransac.inliers_.size(); ++k) {
        inliers.at(size_t(ransac.inliers_.at(k))) = true;
      }

      for (size_t k = 0; k < numCorrespondences; ++k) {
        if (!inliers[k]) {
          // get the landmark id:
          size_t camIdx = size_t(adapter.camIndex(k));
          size_t keypointIdx = size_t(adapter.keypointIndex(k));

          // remove observation
          estimator.removeObservation(StateId(currentFrame->id()), camIdx, keypointIdx);
        }
      }
    }

    // assign transformation
    Eigen::Matrix4d T_WS_mat = Eigen::Matrix4d::Identity();
    T_WS_mat.topLeftCorner<3, 4>() = ransac.model_coefficients_;
    kinematics::Transformation T_WS = kinematics::Transformation(T_WS_mat);
    if(initializePose) {
      estimator.setPose(StateId(currentFrame->id()), T_WS);
    }
    return true;
  } else {
    LOG(INFO) << "RANSAC FAIL: " << numInliers << " inliers, ratio = "
              << double(ransac.inliers_.size())/double(numCorrespondences);
  }
  return false;
}

// Perform 2D/2D RANSAC.
int Frontend::runRansac2d2d(Estimator &estimator, const okvis::ViParameters& params,
                            uint64_t currentFrameId, uint64_t olderFrameId,
                            bool initializePose, bool removeOutliers, bool& rotationOnly) {
  // match 2d2d
  rotationOnly = false;
  const size_t numCameras = params.nCameraSystem.numCameras();

  int totalInlierNumber = 0;
  bool rotation_only_success = false;
  bool rel_pose_success = false;

  // run relative RANSAC
  for (size_t im = 0; im < numCameras; ++im) {
    // relative pose adapter for Kneip toolchain
    opengv::relative_pose::FrameRelativeAdapter adapter(estimator, params.nCameraSystem,
                                                        olderFrameId, im, currentFrameId, im);

    size_t numCorrespondences = adapter.getNumberCorrespondences();

    if (numCorrespondences < 10)
      continue;  // won't generate meaningful results. let's hope the few corresp. are inliers!!

    // try both the rotation-only RANSAC and the relative one:

    // create a RelativePoseSac problem and RANSAC
    typedef opengv::sac_problems::relative_pose::FrameRotationOnlySacProblem
        FrameRotationOnlySacProblem;
    opengv::sac::Ransac<FrameRotationOnlySacProblem> rotation_only_ransac;
    std::shared_ptr<FrameRotationOnlySacProblem> rotation_only_problem_ptr(
          new FrameRotationOnlySacProblem(adapter));
    rotation_only_ransac.sac_model_ = rotation_only_problem_ptr;
    rotation_only_ransac.threshold_ = 9;
    rotation_only_ransac.max_iterations_ = 50;

    // run the ransac
    rotation_only_ransac.computeModel(0);

    // get quality
    int rotation_only_inliers = int(rotation_only_ransac.inliers_.size());
    float rotation_only_ratio = float(rotation_only_inliers) / float(numCorrespondences);

    // now the rel_pose one:
    typedef opengv::sac_problems::relative_pose::FrameRelativePoseSacProblem
        FrameRelativePoseSacProblem;
    opengv::sac::Ransac<FrameRelativePoseSacProblem> rel_pose_ransac;
    std::shared_ptr<FrameRelativePoseSacProblem> rel_pose_problem_ptr(
          new FrameRelativePoseSacProblem(adapter, FrameRelativePoseSacProblem::STEWENIUS));
    rel_pose_ransac.sac_model_ = rel_pose_problem_ptr;
    rel_pose_ransac.threshold_ = 9;  //(1.0 - cos(0.5/600));
    rel_pose_ransac.max_iterations_ = 50;

    // run the ransac
    rel_pose_ransac.computeModel(0);

    // assess success
    int rel_pose_inliers = int(rel_pose_ransac.inliers_.size());
    float rel_pose_ratio = float(rel_pose_inliers) / float(numCorrespondences);

    // decide on success and fill inliers
    std::vector<bool> inliers(numCorrespondences, false);
    if (rotation_only_ratio > rel_pose_ratio || rotation_only_ratio > 0.8f) {
      if (rotation_only_inliers > 10) {
        rotation_only_success = true;
      }
      rotationOnly = true;
      totalInlierNumber += rotation_only_inliers;
      for (size_t k = 0; k < rotation_only_ransac.inliers_.size(); ++k) {
        inliers.at(size_t(rotation_only_ransac.inliers_.at(k))) = true;
      }
    } else {
      if (rel_pose_inliers > 10 && rel_pose_ratio > 0.8f) {
        rel_pose_success = true;
      }
      totalInlierNumber += rel_pose_inliers;
      for (size_t k = 0; k < rel_pose_ransac.inliers_.size(); ++k) {
        inliers.at(size_t(rel_pose_ransac.inliers_.at(k))) = true;
      }
    }

    // failure?
    if (!rotation_only_success && !rel_pose_success) {
      continue;
    }

    // otherwise: kick out outliers!
    std::shared_ptr<okvis::MultiFrame> multiFrame = estimator.multiFrame(StateId(currentFrameId));
    for (size_t k = 0; k < numCorrespondences; ++k) {
      size_t idxB = adapter.getMatchKeypointIdxB(k);
      if (removeOutliers && !inliers[k]) {
        uint64_t lmIdB = multiFrame->landmarkId(im, idxB);
        if(lmIdB !=0) {
          estimator.removeObservation(StateId(currentFrameId), im, idxB);
        }
      }
    }

    // initialize pose if necessary
    if (initializePose && !isInitialized_) {
      if (rel_pose_success) {
        //LOG(INFO) << "Initializing pose from 2D-2D RANSAC"; #Sebastian
      } else {
        //LOG(INFO) << "Initializing pose from 2D-2D RANSAC: orientation only";
      }
    }
  }

  if (rel_pose_success || rotation_only_success) {
    return totalInlierNumber;
  }

  rotationOnly = true;  // hack...
  return -1;

}

// (re)instantiates feature detectors and descriptor extractors. Used after settings changed or at
// startup.
void Frontend::initialiseBriskFeatureDetectors() {
  for (auto it = featureDetectorMutexes_.begin(); it != featureDetectorMutexes_.end(); ++it) {
    (*it)->lock();
  }
  //mClahe = cv::createCLAHE(3.0, cv::Size(8, 8));
  featureDetectors_.clear();
  descriptorExtractors_.clear();
  for (size_t i = 0; i < numCameras_; ++i) {
    featureDetectors_.push_back(std::shared_ptr<cv::FeatureDetector>(
        new brisk::ScaleSpaceFeatureDetector<brisk::HarrisScoreCalculator>(
            briskDetectionThreshold_, briskDetectionOctaves_,
            briskDetectionAbsoluteThreshold_, briskDetectionMaximumKeypoints_)));
    descriptorExtractors_.push_back(std::shared_ptr<cv::DescriptorExtractor>(
        new brisk::BriskDescriptorExtractor(
            briskDescriptionRotationInvariance_, briskDescriptionScaleInvariance_)));
  }
  for (auto it = featureDetectorMutexes_.begin(); it != featureDetectorMutexes_.end(); ++it) {
    (*it)->unlock();
  }
}

cv::Mat Frontend::drawLoopclosureLandmarks(const MultiFrame& frame, const std::set<LandmarkId>& lmIds) {
  std::vector<cv::Mat> vizImages;
  // Loop over all cameras.
  for (size_t camIdx = 0; camIdx < frame.numFrames(); camIdx ++) {
    // old images are released, so they cannot be displayed
    cv::Mat vizImage = cv::Mat::zeros(
      int(frame.geometry(camIdx)->imageHeight()), int(frame.geometry(camIdx)->imageWidth()), CV_8UC3);

    // Loop over all keypoints.
    for (size_t k = 0; k < frame.numKeypoints(camIdx); ++k) {
      uint64_t lmId_k = frame.landmarkId(camIdx, k);

      // Decide whether it is loop-closed landmarks.
      if (lmIds.find(LandmarkId(lmId_k)) != lmIds.end()) {
        Eigen::Vector2d kpt_k;
        frame.getKeypoint(camIdx, k, kpt_k);
        cv::Point2f cvPt(float(kpt_k(0)), float(kpt_k(1)));

        // Draw Keypoint, landmark id, frame id.
        cv::circle(vizImage, cvPt, 3, cv::Scalar(0,0,255), cv::FILLED);
        cv::putText(vizImage, std::to_string(lmId_k),
          cvPt + cv::Point2f(10,5),
          cv::FONT_HERSHEY_COMPLEX, 0.5, cv::Scalar(0,0,255), 1, cv::LINE_AA);
        cv::putText(vizImage, "Frame_id: "+std::to_string(frame.id()), cv::Point2f(0,25),
          cv::FONT_HERSHEY_COMPLEX, 1.0, cv::Scalar(255,255,0), 1, cv::LINE_AA);
      }
    }
    vizImages.push_back(vizImage);
  }
  cv::Mat vizDebugImages;
  cv::hconcat(vizImages, vizDebugImages);

  return vizDebugImages;
}

void Frontend::initialiseSuperEvent() {
#ifdef OKVIS_HAVE_SUPEREVENT
  if (superEventParameters_.spatial_resolution[0] <= 0 || superEventParameters_.spatial_resolution[1] <= 0) {
    LOG(INFO) << "Skipping SuperEvent initialization, spatial resolution not set.";
    return;
  }
  const cv::Size2i superevent_shape{superEventParameters_.spatial_resolution[0],
                                    superEventParameters_.spatial_resolution[1]};
  std::optional<cv::Size2i> event_stream_resolution_in = std::nullopt;
  if (superevent_shape.width  < superEventParameters_.resolution_before_downsampling[0] ||
      superevent_shape.height < superEventParameters_.resolution_before_downsampling[1]) {
    event_stream_resolution_in.emplace(superEventParameters_.resolution_before_downsampling[0],
                                       superEventParameters_.resolution_before_downsampling[1]);
  }
  eventFeatureDetectorAndDescriptorPtr_ = std::make_shared<superevent::SuperEvent>(superevent_shape, 2,
                                                                                   superEventParameters_.detection_threshold,
                                                                                   superEventParameters_.max_num_keypoints,
                                                                                   event_stream_resolution_in);
#else
  superevent::throwMissingSuperEvent();
#endif
}

}  // namespace okvis
