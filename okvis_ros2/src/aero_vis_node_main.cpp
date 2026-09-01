/**
 * AERO-VIS: Asynchronous Event-based Real-time Onboard Visual-Inertial SLAM
 *
 * Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 * Copyright (c) 2020, Smart Robotics Lab / Imperial College London
 * Copyright (c) 2025, Mobile Robotics Lab / Technical University of Munich 
 * and ETH Zurich
 *
 * SPDX-License-Identifier: BSD-3-Clause, see LICENESE file for details
 */

/**
 * @file aero_vis_node_main.cpp
 * @brief Entry point for the AERO-VIS ROS 2 node.
 * @author Yannick Burkhardt
 */

#include "aero_vis_node.cpp"

#include <csignal>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

#include <rclcpp/executors/multi_threaded_executor.hpp>

static AeroVisNode* aero_vis_node = nullptr;

static void aeroVisSignalHandler(int) {
  if (aero_vis_node) {
    aero_vis_node->requestShutdown();
  }
}

int main(int argc, char **argv) {

  google::InitGoogleLogging(argv[0]);
  FLAGS_stderrthreshold = 0;  // INFO: 0, WARNING: 1, ERROR: 2, FATAL: 3
  FLAGS_colorlogtostderr = 1;

  // ros2 setup
  rclcpp::init(argc, argv);

  try {

    // set up the node
    auto node = std::make_shared<AeroVisNode>();
    aero_vis_node = node.get();

    // require a special termination handler to properly close
    signal(SIGINT, aeroVisSignalHandler);

    // Main loop
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 1);
    executor.add_node(node);
    std::thread executor_thread([&executor]() { executor.spin(); });

    while (rclcpp::ok() && !node->shutdownRequested()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    executor.cancel();
    if (executor_thread.joinable()) {
      executor_thread.join();
    }
    node->shutdown();
    executor.remove_node(node);
    rclcpp::shutdown();
  }

  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
