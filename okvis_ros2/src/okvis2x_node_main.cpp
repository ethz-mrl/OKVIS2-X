#include "okvis2x_node.cpp"
#include <rclcpp/executors/multi_threaded_executor.hpp>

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
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    while (true) {
      executor.spin_some();
      if(node->shutdownRequested()) {
        break;
      }
    }

    node->shutdown();
    executor.remove_node(node);
  }

  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
