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
 * @file cameras/CameraBase.hpp
 * @brief Header file for the CameraBase class.
 * @author Stefan Leutenegger
 */


#ifndef INCLUDE_OKVIS_CAMERAS_CAMERABASE_HPP_
#define INCLUDE_OKVIS_CAMERAS_CAMERABASE_HPP_

#include <vector>
#include <stdint.h>
#include <Eigen/Core>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnon-virtual-dtor"
#include <opencv2/core/core.hpp> // Code that causes warning goes here
#pragma GCC diagnostic pop

/// \brief okvis Main namespace of this package.
namespace okvis {
/// \brief cameras Namespace for camera-related functionality.
namespace cameras {

/// \enum ProjectionStatus
/// \brief Indicates what happened when applying any of the project functions.
enum class ProjectionStatus
{
  Successful,
  OutsideImage,
  Masked,
  Behind,
  Invalid
};

/// \class CameraBase
/// \brief Base class for all camera models.
class CameraBase
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /// \brief default Constructor -- does nothing serious
  inline CameraBase()
      : imageWidth_(0),
        imageHeight_(0),
        imageWidthBeforeDownsampling_(0),
        imageHeightBeforeDownsampling_(0),
        id_(0)
  {
  }

  /// \brief Constructor for width, height and Id
  inline CameraBase(int imageWidth, int imageHeight, uint64_t id = 0)
        : imageWidth_(imageWidth),
          imageHeight_(imageHeight),
          imageWidthBeforeDownsampling_(imageWidth_),
          imageHeightBeforeDownsampling_(imageHeight_),
          id_(id)
  {
  }

  /// \brief Destructor -- does nothing
  inline virtual ~CameraBase()
  {
  }

  //////////////////////////////////////////////////////////////
  /// \name Methods related to masking a certain image area as invalid.
  /// @{

  /// \brief Set the mask. It must be the same size as the image and
  /// comply with OpenCV: 0 == masked, nonzero == valid.
  /// Type must be CV_8U1C.
  /// @param[in] mask The actual mask.
  /// @return True if the requirements were followed.
  inline bool setMask(const cv::Mat & mask);

  /// \brief Was a nonzero mask set?
  inline bool hasMask() const;

  /// \brief stop masking
  inline bool removeMask();

  /// \brief Get the mask.
  inline const cv::Mat & mask() const;

  /// @}

  //////////////////////////////////////////////////////////////
  /// \name Methods related Ids of this camera.
  /// @{

  /// \brief Set an Id.
  inline void setId(uint64_t id)
  {
    id_ = id;
  }

  /// \brief Obtain the Id.
  inline uint64_t id() const
  {
    return id_;
  }

  /// @}

  /// \brief The width of the image in pixels.
  inline uint32_t imageWidth() const
  {
    return imageWidth_;
  }
  /// \brief The height of the image in pixels.
  inline uint32_t imageHeight() const
  {
    return imageHeight_;
  }

  /// \brief Get the width of the image in pixels before the downsampling operation.
  inline uint32_t getImageWidthBeforeDownsampling() const
  {
    return imageWidthBeforeDownsampling_;
  }
  /// \brief Get the height of the image in pixels before the downsampling operation.
  inline uint32_t getImageHeightBeforeDownsampling() const
  {
    return imageHeightBeforeDownsampling_;
  }

  /// \brief Set the width of the image in pixels before the downsampling operation.
  inline void setImageWidthBeforeDownsampling(const uint32_t width_in)
  {
    imageWidthBeforeDownsampling_ = width_in;
  }
  /// \brief Set the height of the image in pixels before the downsampling operation.
  inline void setImageHeightBeforeDownsampling(const uint32_t height_in)
  {
    imageHeightBeforeDownsampling_ = height_in;
  }

  /// \brief obtain all intrinsics
  virtual void getIntrinsics(Eigen::VectorXd & intrinsics) const = 0;

  /// \brief overwrite all intrinsics - use with caution !
  virtual bool setIntrinsics(const Eigen::VectorXd & intrinsics) = 0;

  /// \brief set rectification map
  virtual void setRectifyMap(const cv::Mat & map1, const cv::Mat & map2) = 0;

  /// \brief get rectification map
  virtual void getRectifyMap(cv::Mat & map1, cv::Mat & map2) const = 0;

  //////////////////////////////////////////////////////////////
  /// \name Methods to project points
  /// @{

  /// \brief Projects a Euclidean point to a 2d image point (projection).
  ///        Uses projection including distortion models.
  /// @param[in]  point      The point in Euclidean coordinates.
  /// @param[out] imagePoint The image point.
  /// @return     Get information about the success of the projection. See
  ///             \ref ProjectionStatus for more information.
  virtual ProjectionStatus project(const Eigen::Vector3d & point,
                                   Eigen::Vector2d * imagePoint) const = 0;

  /// \brief Projects a Euclidean point to a 2d image point (projection).
  ///        Uses projection including distortion models.
  /// @param[in]  point              The point in Euclidean coordinates.
  /// @param[out] imagePoint         The image point.
  /// @param[out] pointJacobian      The Jacobian of the projection function w.r.t. the point..
  /// @param[out] intrinsicsJacobian The Jacobian of the projection function w.r.t. the intinsics.
  /// @return     Get information about the success of the projection. See
  ///             \ref ProjectionStatus for more information.
  virtual ProjectionStatus project(
      const Eigen::Vector3d & point, Eigen::Vector2d * imagePoint,
      Eigen::Matrix<double, 2, 3> * pointJacobian,
      Eigen::Matrix2Xd * intrinsicsJacobian = nullptr) const = 0;

  /// \brief Projects a Euclidean point to a 2d image point (projection).
  ///        Uses projection including distortion models.
  /// @param[in]  point              The point in Euclidean coordinates.
  /// @param[in]  parameters         The intrinsics.
  /// @param[out] imagePoint         The image point.
  /// @param[out] pointJacobian      The Jacobian of the projection function w.r.t. the point..
  /// @param[out] intrinsicsJacobian The Jacobian of the projection function w.r.t. the intinsics.
  /// @return     Get information about the success of the projection. See
  ///             \ref ProjectionStatus for more information.
  virtual ProjectionStatus projectWithExternalParameters(
      const Eigen::Vector3d & point, const Eigen::VectorXd & parameters,
      Eigen::Vector2d * imagePoint, Eigen::Matrix<double, 2, 3> * pointJacobian = nullptr,
      Eigen::Matrix2Xd * intrinsicsJacobian = nullptr) const = 0;

  /// \brief Projects Euclidean points to 2d image points (projection) in a batch.
  ///        Uses projection including distortion models.
  /// @param[in]  points      The points in Euclidean coordinates (one point per column).
  /// @param[out] imagePoints The image points (one point per column).
  /// @param[out] stati       Get information about the success of the projections. See
  ///                         \ref ProjectionStatus for more information.
  virtual void projectBatch(const Eigen::Matrix3Xd & points,
                            Eigen::Matrix2Xd * imagePoints,
                            std::vector<ProjectionStatus> * stati) const = 0;

  /// \brief Projects a point in homogenous coordinates to a 2d image point (projection).
  ///        Uses projection including distortion models.
  /// @param[in]  point      The point in Homogeneous coordinates.
  /// @param[out] imagePoint The image point.
  /// @return     Get information about the success of the projection. See
  ///             \ref ProjectionStatus for more information.
  virtual ProjectionStatus projectHomogeneous(
      const Eigen::Vector4d & point, Eigen::Vector2d * imagePoint) const = 0;

  /// \brief Projects a point in homogenous coordinates to a 2d image point (projection).
  ///        Uses projection including distortion models.
  /// @param[in]  point              The point in Homogeneous coordinates.
  /// @param[out] imagePoint         The image point.
  /// @param[out] pointJacobian      The Jacobian of the projection function w.r.t. the point.
  /// @param[out] intrinsicsJacobian The Jacobian of the projection function w.r.t. the intrinsics.
  /// @return     Get information about the success of the projection. See
  ///             \ref ProjectionStatus for more information.
  virtual ProjectionStatus projectHomogeneous(
      const Eigen::Vector4d & point, Eigen::Vector2d * imagePoint,
      Eigen::Matrix<double, 2, 4> * pointJacobian,
      Eigen::Matrix2Xd * intrinsicsJacobian = nullptr) const = 0;

  /// \brief Projects a point in homogenous coordinates to a 2d image point (projection).
  ///        Uses projection including distortion models.
  /// @param[in]  point              The point in Homogeneous coordinates.
  /// @param[in]  parameters         The intrinsics.
  /// @param[out] imagePoint         The image point.
  /// @param[out] pointJacobian      The Jacobian of the projection function w.r.t. the point.
  /// @param[out] intrinsicsJacobian The Jacobian of the projection function w.r.t. the intrinsics.
  /// @return     Get information about the success of the projection. See
  ///             \ref ProjectionStatus for more information.
  virtual ProjectionStatus projectHomogeneousWithExternalParameters(
      const Eigen::Vector4d & point, const Eigen::VectorXd & parameters,
      Eigen::Vector2d * imagePoint,
      Eigen::Matrix<double, 2, 4> * pointJacobian = nullptr,
      Eigen::Matrix2Xd * intrinsicsJacobian = nullptr) const = 0;

  /// \brief Projects points in homogenous coordinates to 2d image points (projection) in a batch.
  ///        Uses projection including distortion models.
  /// @param[in]  points      The points in homogeneous coordinates (one point per column).
  /// @param[out] imagePoints The image points (one point per column).
  /// @param[out] stati       Get information about the success of the projections. See
  ///                         \ref ProjectionStatus for more information.
  virtual void projectHomogeneousBatch(
      const Eigen::Matrix4Xd & points, Eigen::Matrix2Xd * imagePoints,
      std::vector<ProjectionStatus> * stati) const = 0;
  /// @}

  //////////////////////////////////////////////////////////////
  /// \name Methods to backproject points
  /// @{

  /// \brief Back-project a 2d image point into Euclidean space (direction vector).
  /// @param[in]  imagePoint The image point.
  /// @param[out] direction  The Euclidean direction vector.
  /// @return     true on success.
  virtual bool backProject(const Eigen::Vector2d & imagePoint,
                           Eigen::Vector3d * direction) const = 0;

  /// \brief Back-project a 2d image point into Euclidean space (direction vector).
  /// @param[in]  imagePoint         The image point.
  /// @param[out] direction          The Euclidean direction vector.
  /// @param[out] pointJacobian      Jacobian of the back-projection function  w.r.t. the point.
  /// @return     true on success.
  virtual bool backProject(
      const Eigen::Vector2d & imagePoint, Eigen::Vector3d * direction,
      Eigen::Matrix<double, 3, 2> * pointJacobian) const = 0;

  /// \brief Back-project 2d image points into Euclidean space (direction vectors).
  /// @param[in]  imagePoints The image points (one point per column).
  /// @param[out] directions  The Euclidean direction vectors (one point per column).
  /// @param[out] success     Success of each of the back-projection
  virtual bool backProjectBatch(const Eigen::Matrix2Xd & imagePoints,
                                Eigen::Matrix3Xd * directions,
                                std::vector<bool> * success) const = 0;

  /// \brief Back-project a 2d image point into homogeneous point (direction vector).
  /// @param[in]  imagePoint The image point.
  /// @param[out] direction  The homogeneous point as direction vector.
  /// @return     true on success.
  virtual bool backProjectHomogeneous(const Eigen::Vector2d & imagePoint,
                                      Eigen::Vector4d * direction) const = 0;

  /// \brief Back-project a 2d image point into homogeneous point (direction vector).
  /// @param[in]  imagePoint         The image point.
  /// @param[out] direction          The homogeneous point as direction vector.
  /// @param[out] pointJacobian      Jacobian of the back-projection function.
  /// @return     true on success.
  virtual bool backProjectHomogeneous(
      const Eigen::Vector2d & imagePoint, Eigen::Vector4d * direction,
      Eigen::Matrix<double, 4, 2> * pointJacobian) const = 0;

  /// \brief Back-project 2d image points into homogeneous points (direction vectors).
  /// @param[in]  imagePoints The image points (one point per column).
  /// @param[out] directions  The homogeneous points as direction vectors (one point per column).
  /// @param[out] success     Success of each of the back-projection
  virtual bool backProjectHomogeneousBatch(
      const Eigen::Matrix2Xd & imagePoints, Eigen::Matrix4Xd * directions,
      std::vector<bool> * success) const = 0;
  /// @}

  //////////////////////////////////////////////////////////////
  /// \name Methods to facilitate unit testing
  /// @{

  /// \brief Creates a random (uniform distribution) image point.
  /// @return A random image point.
  virtual Eigen::Vector2d createRandomImagePoint() const;

  /// \brief Creates a random visible point in Euclidean coordinates.
  /// @param[in] minDist The minimal distance of this point.
  /// @param[in] maxDist The maximum distance of this point.
  /// @return    A random Euclidean point.
  virtual Eigen::Vector3d createRandomVisiblePoint(double minDist = 0.0,
                                                   double maxDist = 10.0) const;

  /// \brief Creates a random visible point in homogeneous coordinates.
  /// @param[in] minDist The minimal distance of this point.
  /// @param[in] maxDist The maximum distance of this point.
  /// @return    A random homogeneous point.
  virtual Eigen::Vector4d createRandomVisibleHomogeneousPoint(double minDist =
                                                                  0.0,
                                                              double maxDist =
                                                                  10.0) const;
  /// @}

  /// \brief Obtain the number of intrinsics parameters.
  virtual int noIntrinsicsParameters() const = 0;

  /// \brief Obtain the type
  virtual std::string type() const = 0;

  /// \brief Obtain the projection type
  virtual const std::string distortionType() const = 0;

  /// \brief Generate camera awareness maps as required by BRISK 2.
  /// \return True on success.
  virtual bool initialiseCameraAwarenessMaps() = 0;

  /// \brief Get camera awareness maps as required by BRISK 2.
  /// @param[out] rays Rays per pixel.
  /// @param[out] imageJacobians Jacobian per pixel.
  /// \return True on success.
  virtual bool getCameraAwarenessMaps(cv::Mat& rays, cv::Mat& imageJacobians) const = 0;

 protected:

  /// \brief Check if the keypoint is masked.
  inline bool isMasked(const Eigen::Vector2d& imagePoint) const;

  /// \brief Check if the keypoint is in the image.
  inline bool isInImage(const Eigen::Vector2d& imagePoint) const;

  cv::Mat mask_;  ///< The mask -- empty by default

  int imageWidth_;  ///< image width in pixels
  int imageHeight_;  ///< image height in pixels
  int imageWidthBeforeDownsampling_;  ///< image width in pixels before downsampling operation
  int imageHeightBeforeDownsampling_;  ///< image height in pixels before downsampling operation

  uint64_t id_;  ///< an Id

};

}  // namespace cameras
}  // namespace drltools

#include "implementation/CameraBase.hpp"

#endif /* INCLUDE_OKVIS_CAMERAS_CAMERABASE_HPP_ */
