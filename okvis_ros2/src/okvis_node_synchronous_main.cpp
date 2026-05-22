#include "okvis_node_synchronous.cpp"

#include <cstdlib>
#include <csignal>
#include <iostream>

#include <rclcpp/executors/multi_threaded_executor.hpp>

static OkvisSynchronousNode* okvis_synchronous_node = nullptr;

static void okvisSynchronousSignalHandler(int) {
  if (okvis_synchronous_node) {
    okvis_synchronous_node->requestShutdown();
  }
}

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  FLAGS_stderrthreshold = 0;  // INFO: 0, WARNING: 1, ERROR: 2, FATAL: 3
  FLAGS_colorlogtostderr = 1;

  rclcpp::init(argc, argv);

  try {
    auto node =
        std::make_shared<OkvisSynchronousNode>(rclcpp::NodeOptions(), argv[0]);
    okvis_synchronous_node = node.get();

    signal(SIGINT, okvisSynchronousSignalHandler);

    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);

    while (true) {
      executor.spin_some();
      if (node->shutdownRequested()) {
        break;
      }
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
