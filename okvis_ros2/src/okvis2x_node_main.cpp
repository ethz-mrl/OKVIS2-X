#include "okvis2x_node.cpp"
#include <csignal>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <thread>

static Okvis2xNode* okvis2x_node = nullptr;

static void okvis2xSignalHandler(int) {
  if(okvis2x_node) {
    okvis2x_node->requestShutdown();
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
    auto node = std::make_shared<Okvis2xNode>(rclcpp::NodeOptions(), argv[0]);
    okvis2x_node = node.get();

    // require a special termination handler to properly close
    signal(SIGINT, okvis2xSignalHandler);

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
