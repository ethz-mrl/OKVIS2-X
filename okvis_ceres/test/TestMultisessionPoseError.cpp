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

#include <memory>
#include <sys/time.h>

#include <gtest/gtest.h>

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

#include <okvis/ceres/MultisessionPoseError.hpp>
#include <okvis/ceres/PoseError.hpp>
#include <okvis/ceres/PoseParameterBlock.hpp>
#include <okvis/kinematics/Transformation.hpp>
#include <okvis/Time.hpp>
#include <okvis/FrameTypedefs.hpp>
#include <okvis/assert_macros.hpp>

TEST(okvisTestSuite, MultisessionPoseError)
{
  // initialize random number generator
  //srand((unsigned int) time(0)); // disabled: make unit tests deterministic...

  OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

  ::ceres::Problem problem;

  // let's use our own local quaternion perturbation
  okvis::ceres::PoseManifold* poseLocalParameterization = new okvis::ceres::PoseManifold;

  //
  okvis::kinematics::Transformation dT0, dT1;
  dT0.setRandom(0.1,0.01); // a realistic disturbance
  dT1.setRandom(0.1,0.01);

  // create pose and measurement of it
  okvis::kinematics::Transformation T_WcSc;
  T_WcSc.setRandom(); // get a random transformation
  okvis::kinematics::Transformation T_WpWc;
  T_WpWc.setRandom();
  okvis::kinematics::Transformation T_WcSc_perturb;
  T_WcSc_perturb = dT0 * T_WcSc;
  okvis::kinematics::Transformation T_WpWc_perturb;
  T_WpWc_perturb = dT1 * T_WpWc;
  okvis::kinematics::Transformation T_measured = T_WpWc * T_WcSc;

  std::shared_ptr<okvis::ceres::PoseParameterBlock> poseParameterBlock(
        new okvis::ceres::PoseParameterBlock(T_WcSc_perturb, 1, okvis::Time(0)));
  std::shared_ptr<okvis::ceres::PoseParameterBlock> extrinsicParameterBlock(
        new okvis::ceres::PoseParameterBlock(T_WpWc_perturb, 1, okvis::Time(0)));

  problem.AddParameterBlock(poseParameterBlock->parameters(), 7, poseLocalParameterization);
  problem.AddParameterBlock(extrinsicParameterBlock->parameters(), 7, poseLocalParameterization);

  // Set up the multi-session cost function.
  Eigen::Matrix<double,6,6> information = Eigen::Matrix<double,6,6>::Identity();
  ::ceres::CostFunction* costFunction = new okvis::ceres::MultisessionPoseError(T_measured, information);
  auto id0 = problem.AddResidualBlock(costFunction, nullptr,
      poseParameterBlock->parameters(), extrinsicParameterBlock->parameters());

  // Set up the prior.
  ::ceres::CostFunction* priorCost = new okvis::ceres::PoseError(T_WpWc, information);
  auto id1 = problem.AddResidualBlock(priorCost, nullptr, extrinsicParameterBlock->parameters());

  // check Jacobian
  OKVIS_ASSERT_TRUE(
        Exception, okvis::ceres::jacobiansCorrect(&problem, id0), "Jacobian (multi-session) verification failed")
  OKVIS_ASSERT_TRUE(
        Exception, okvis::ceres::jacobiansCorrect(&problem, id1), "Jacobian (prior) verification failed")

  // Optimize the graph.
  ::ceres::Solver::Options options;
  options.max_num_iterations = 10;
  ::ceres::Solver::Summary summary;
  ::ceres::Solve(options, &problem, &summary);
  std::cout << summary.FullReport() << std::endl;

  // check
  OKVIS_ASSERT_TRUE(Exception,
                    summary.termination_type != ::ceres::TerminationType::FAILURE,
                    "optimisation failed")

  // print some infos about the optimization
	std::cout << "true T_WcSc : " << T_WcSc.T() << "\n"
      << "T_WcSc_perturb : " << T_WcSc_perturb.T() << "\n"
			<< "Optimized T_WcSc : " << poseParameterBlock->estimate().T() << "\n" << std::endl;

  std::cout  << "true T_WpWc : " << T_WpWc.T() << "\n"
      << "T_WpWc_perturb : " << T_WpWc_perturb.T() << "\n"
			<< "Optimized T_WpWc : " << extrinsicParameterBlock->estimate().T() << "\n" << std::endl;

  // make sure it converged
  OKVIS_ASSERT_TRUE(Exception,
                    2*(T_WcSc.q()*poseParameterBlock->estimate().q().inverse()).vec().norm()<1e-3,
                    "T_WcSc: quaternions not close enough")
  OKVIS_ASSERT_TRUE(Exception,
                    (T_WcSc.r()-poseParameterBlock->estimate().r()).norm()<1e-2,
                    "T_WcSc: translation not close enough")
  OKVIS_ASSERT_TRUE(Exception,
                    2*(T_WpWc.q()*extrinsicParameterBlock->estimate().q().inverse()).vec().norm()<1e-3,
                    "T_WcSc: quaternions not close enough")
  OKVIS_ASSERT_TRUE(Exception,
                    (T_WpWc.r()-extrinsicParameterBlock->estimate().r()).norm()<1e-2,
                    "T_WcSc: translation not close enough")
}

