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

#ifndef STEREO_DEPTH_PROCESSOR_HPP
#define STEREO_DEPTH_PROCESSOR_HPP

#include <string>

#include <okvis/Parameters.hpp>
#include <okvis/mapTypedefs.hpp>
#include <okvis/SubmappingInterface.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/ViInterface.hpp>
#include <okvis/DeepLearningProcessor.hpp>
#include <okvis/Stereo2DepthProcessor.hpp>
#include <okvis/DepthFusionProcessor.hpp>
#include <okvis/mapTypedefs.hpp>

namespace okvis {

/// \brief Facade around a ThreadedSlam estimator, a SubmappingInterface and a
///        DeepLearningProcessor.
class Processor {

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /**
   * \brief Constructor.
   * \param parameters Parameters and settings.
   * @param dBowDir The directory to the DBoW vocabulary.
   */
  Processor(okvis::ViParameters& parameters, 
            okvis::DeepLearningProcessor* const dlProcessor,
            std::string dBowDir,
            const okvis::SupereightMapType::Config &mapConfig,
            const SupereightMapType::DataType::Config &dataConfig,
            const se::SubMapConfig &submapConfig);

  ~Processor() = default;

  /// @brief Display some visualisation.
  void display(std::map<std::string, cv::Mat> & images);

  /// @brief Print information about the current processing.
  void collectInfo();

  /// @brief Finish processing.
  void finish();

  /// \brief Indicats whether the add functions block. This only supports blocking.
  void setBlocking(bool blocking);

  void setT_BS(const okvis::kinematics::Transformation& T_BS);

  /// \brief Runs main processing iteration, call in your main loop.
  bool processFrame();

  /// \brief The underlying estimator, for consumers that expect a plain ViInterface.
  /// \note Images must not be added through this: use Processor::addImages(), which also feeds
  ///       the deep learning processor.
  okvis::ViInterface& estimator() {return slam_;}

  /// \name Add measurements to the algorithm.
  /**
   * \brief              Add a set of new image.
   * \param stamp        The image timestamp.
   * \param images       The images.
   * \return             Returns true normally. False, if the previous one has not been processed yet.
   */
  bool addImages(const std::map<size_t, std::pair<okvis::Time, cv::Mat>> & images,
                 const std::map<size_t, std::pair<okvis::Time, cv::Mat>> & depthImages
                         = std::map<size_t, std::pair<okvis::Time, cv::Mat>>());

  /// \note All other measurements (IMU, LiDAR, depth) go straight to estimator(): only images
  ///       need to pass through here to reach the deep learning processor as well.

  /// @brief Set function that handles submaps visualization (blocks version).
  void setSubmapCallback(const okvis::submapCallback &callback);

  /// @brief Set function that handles field slice visualization (blocks version).
  void setFieldSliceCallback(const okvis::fieldCallback &callback);

  /// @brief Set function that handles point cloud visulaization
  void setAlignmentPublishCallback(const okvis::alignmentPublishCallback &callback);

  /// @brief Set optimized graph callback.
  void setOptimizedGraphCallback(const okvis::ViInterface::OptimisedGraphCallback &callback);

  /// @brief Submapping interface.
  okvis::SubmappingInterface se_interface_;

  /// @brief OKVIS2 threads
  okvis::ThreadedSlam slam_;

private:
  // TODO: internal graph callback with se update and external callback
  void internalOptimizedGraphCallback(
    const okvis::State &state, 
    const okvis::TrackingState &trackingState,
    std::shared_ptr<const okvis::AlignedMap<okvis::StateId, okvis::State>> alignedMapPtr,
    std::shared_ptr<const okvis::MapPointVector> mapPointVectorPtr);

  DeepLearningProcessor* const deepLearningProcessor_;

  okvis::ViInterface::OptimisedGraphCallback optimizedGraphCallback_;
};

}

#endif //STEREO_DEPTH_PROCESSOR_HPP
