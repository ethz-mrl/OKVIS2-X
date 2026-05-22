#include "okvis_node_realsense_publisher.cpp"

#include <cstdlib>
#include <csignal>
#include <chrono>
#include <iostream>
#include <thread>

#include <rclcpp/executors/multi_threaded_executor.hpp>

static OkvisRealsensePublisherNode* okvis_realsense_publisher_node = nullptr;

static void okvisRealsensePublisherSignalHandler(int) {
  if (okvis_realsense_publisher_node) {
    okvis_realsense_publisher_node->requestShutdown();
  }
}

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_stderrthreshold = 0;  // INFO: 0, WARNING: 1, ERROR: 2, FATAL: 3
  FLAGS_colorlogtostderr = 1;

  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<OkvisRealsensePublisherNode>(
        rclcpp::NodeOptions(), argv[0]);
    okvis_realsense_publisher_node = node.get();

    signal(SIGINT, okvisRealsensePublisherSignalHandler);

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
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
