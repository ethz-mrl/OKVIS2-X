#include "okvis2x_network_node.cpp"

#include <cstdlib>
#include <csignal>
#include <chrono>
#include <iostream>
#include <thread>

#include <rclcpp/executors/multi_threaded_executor.hpp>

static Okvis2xNetworkNode* okvis2x_network_node = nullptr;

static void okvis2xNetworkSignalHandler(int) {
  if (okvis2x_network_node) {
    okvis2x_network_node->requestShutdown();
  }
}

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_stderrthreshold = 0;  // INFO: 0, WARNING: 1, ERROR: 2, FATAL: 3
  FLAGS_colorlogtostderr = 1;

  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<Okvis2xNetworkNode>(rclcpp::NodeOptions());
    okvis2x_network_node = node.get();

    signal(SIGINT, okvis2xNetworkSignalHandler);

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
