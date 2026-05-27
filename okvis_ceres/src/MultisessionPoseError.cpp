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
 * @file MultisessionPoseError.cpp
 * @brief Source file for the MultisessionPoseError class.
 * @author Jaehyung Jung
 * @author Stefan Leutenegger
 */

#include <okvis/ceres/MultisessionPoseError.hpp>
#include <okvis/ceres/PoseLocalParameterization.hpp>

/// \brief okvis Main namespace of this package.
namespace okvis {
/// \brief ceres Namespace for ceres-related functionality implemented in okvis.
namespace ceres {

// Construct with measurement and information matrix.
MultisessionPoseError::MultisessionPoseError(const okvis::kinematics::Transformation & measurement,
                     const Eigen::Matrix<double, 6, 6> & information) {
  setMeasurement(measurement);
  setInformation(information);
}

MultisessionPoseError::MultisessionPoseError(const okvis::kinematics::Transformation & measurement,
          const Eigen::Matrix<double,6,1> & informationDiagonal) {
  setMeasurement(measurement);
  information_ = informationDiagonal.asDiagonal();
  squareRootInformation_ = informationDiagonal.array().sqrt().matrix().asDiagonal();
}

// Construct with measurement and variance.
MultisessionPoseError::MultisessionPoseError(const okvis::kinematics::Transformation & measurement,
                     double translationVariance, double rotationVariance) {
  setMeasurement(measurement);

  information_t information;
  information.setZero();
  information.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 1.0
      / translationVariance;
  information.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * 1.0
      / rotationVariance;

  setInformation(information);
}

// Set the information.
void MultisessionPoseError::setInformation(const information_t & information) {
  information_ = information;
  covariance_ = information.inverse();
  // perform the Cholesky decomposition on order to obtain the correct error weighting
  Eigen::LLT<information_t> lltOfInformation(information_);
  squareRootInformation_ = lltOfInformation.matrixL().transpose();
}

// This evaluates the error term and additionally computes the Jacobians.
bool MultisessionPoseError::Evaluate(double const* const * parameters, double* residuals,
                         double** jacobians) const {
  return EvaluateWithMinimalJacobians(parameters, residuals, jacobians, nullptr);
}

// This evaluates the error term and additionally computes
// the Jacobians in the minimal internal representation.
bool MultisessionPoseError::EvaluateWithMinimalJacobians(double const* const * parameters,
                                             double* residuals,
                                             double** jacobians,
                                             double** jacobiansMinimal) const {
  /* Notation definition
  {Wp} = {World frame of the previous session}
  {Wc} = {World frame of the current session}
  {Sp} = {Sensor frame of the previous session}
  {Sc} = {Sensor frame of the current session}
  */
  // t_WcSc = Wc_t_WcSc
  Eigen::Map<const Eigen::Vector3d> t_WcSc(&parameters[0][0]);
  Eigen::Quaterniond q_WcSc(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);
  q_WcSc.normalize();

  // t_WpWc = Wp_t_WpWc
  Eigen::Map<const Eigen::Vector3d> t_WpWc(&parameters[1][0]);
  Eigen::Quaterniond q_WpWc(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);
  q_WpWc.normalize();

  // Precompute some necessary values.
  Eigen::Matrix3d C_WpWc = q_WpWc.toRotationMatrix();
  Eigen::Matrix3d C_WcSc = q_WcSc.toRotationMatrix();
  Eigen::Matrix3d C_WpSc = C_WpWc * C_WcSc;
  Eigen::Matrix3d C_ScWp = C_WpSc.transpose();
  Eigen::Vector3d t_WpSc = C_WpWc * t_WcSc + t_WpWc;

  // delta rotation
  Eigen::Quaterniond q_delta(measurement_.C() * C_ScWp);
  q_delta.normalize();

  // get the error
  Eigen::Matrix<double, 6, 1> error;
  const Eigen::Vector3d dtheta = 2 * q_delta.coeffs().head<3>();
  error.head<3>() = measurement_.r() - t_WpSc;
  error.tail<3>() = dtheta;

  // weigh it
  Eigen::Map<Eigen::Matrix<double, 6, 1> > weighted_error(residuals);
  weighted_error = squareRootInformation_ * error;

  // compute Jacobian...
  if (jacobians != nullptr) {
    if (jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor> > J0(
          jacobians[0]);
      Eigen::Matrix<double, 6, 6, Eigen::RowMajor> J0_minimal;
      J0_minimal.setZero();
      J0_minimal.block<3,3>(0,0) = -C_WpWc;
      J0_minimal.block<3,3>(3,3) = -okvis::kinematics::plus(q_delta).topLeftCorner<3, 3>() * C_WpWc;
      J0_minimal = (squareRootInformation_ * J0_minimal).eval();

      // pseudo inverse of the local parametrization Jacobian:
      Eigen::Matrix<double, 6, 7, Eigen::RowMajor> J0_lift;
      PoseManifold::minusJacobian(parameters[0], J0_lift.data());

      // hallucinate Jacobian w.r.t. state
      J0 = J0_minimal * J0_lift;

      if (jacobiansMinimal != nullptr) {
        if (jacobiansMinimal[0] != nullptr) {
          Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor> > J0_minimal_mapped(
              jacobiansMinimal[0]);
          J0_minimal_mapped = J0_minimal;
        }
      }
    }

    if (jacobians[1] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor> > J1(
          jacobians[1]);
      Eigen::Matrix<double, 6, 6, Eigen::RowMajor> J1_minimal;
      J1_minimal.setZero();
      J1_minimal.block<3,3>(0,0) = -Eigen::Matrix3d::Identity();
      J1_minimal.block<3,3>(0,3) = okvis::kinematics::crossMx(C_WpWc*t_WcSc);
      J1_minimal.block<3,3>(3,3) = -Eigen::Matrix3d::Identity();
      J1_minimal.block<3,3>(3,3) = -okvis::kinematics::plus(q_delta).topLeftCorner<3, 3>();
      J1_minimal = (squareRootInformation_ * J1_minimal).eval();

      // pseudo inverse of the local parametrization Jacobian:
      Eigen::Matrix<double, 6, 7, Eigen::RowMajor> J1_lift;
      PoseManifold::minusJacobian(parameters[1], J1_lift.data());

      // hallucinate Jacobian w.r.t. state
      J1 = J1_minimal * J1_lift;

      if (jacobiansMinimal != nullptr) {
        if (jacobiansMinimal[1] != nullptr) {
          Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor> > J1_minimal_mapped(
              jacobiansMinimal[1]);
          J1_minimal_mapped = J1_minimal;
        }
      }
    }
  }

  return true;
}

}  // namespace ceres
}  // namespace okvis
