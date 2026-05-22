#ifndef INCLUDE_OKVIS_ROS2_EXECUTOR_UTILS_HPP_
#define INCLUDE_OKVIS_ROS2_EXECUTOR_UTILS_HPP_

#include <atomic>
#include <cerrno>
#include <cstring>
#include <string>
#include <thread>
#include <utility>

#include <glog/logging.h>

#include <rclcpp/callback_group.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/node_interfaces/node_base_interface.hpp>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace okvis {
namespace ros2 {

inline void setCurrentThreadNameBestEffort(const std::string& thread_name) {
#if defined(__linux__)
  constexpr std::size_t kMaxThreadNameLength = 15;
  const std::string truncated_name = thread_name.substr(0, kMaxThreadNameLength);
  const int rc = pthread_setname_np(pthread_self(), truncated_name.c_str());
  if (rc != 0) {
    LOG(WARNING) << "Failed to set thread name '" << truncated_name
                 << "': " << std::strerror(rc);
  }
#else
  (void)thread_name;
#endif
}

inline bool setCurrentThreadHighPriorityBestEffort(
    const std::string& thread_name) {
#if defined(__linux__)
  sched_param scheduler_parameters{};
  const int max_priority = sched_get_priority_max(SCHED_FIFO);
  if (max_priority < 0) {
    LOG(WARNING) << "Failed to query SCHED_FIFO priority range for thread '"
                 << thread_name << "': " << std::strerror(errno);
    return false;
  }

  scheduler_parameters.sched_priority =
      max_priority > 1 ? max_priority - 1 : max_priority;
  const int rc =
      pthread_setschedparam(pthread_self(), SCHED_FIFO, &scheduler_parameters);
  if (rc != 0) {
    LOG(WARNING) << "Failed to elevate thread '" << thread_name
                 << "' to SCHED_FIFO priority "
                 << scheduler_parameters.sched_priority << ": "
                 << std::strerror(rc);
    return false;
  }

  LOG(INFO) << "Elevated thread '" << thread_name << "' to SCHED_FIFO priority "
            << scheduler_parameters.sched_priority;
  return true;
#else
  (void)thread_name;
  return false;
#endif
}

class DedicatedCallbackGroupExecutor {
 public:
  explicit DedicatedCallbackGroupExecutor(std::string thread_name,
                                          bool elevate_thread_priority = false)
      : thread_name_(std::move(thread_name)),
        elevate_thread_priority_(elevate_thread_priority) {}

  ~DedicatedCallbackGroupExecutor() { stop(); }

  void add_callback_group(
      const rclcpp::CallbackGroup::SharedPtr& callback_group,
      const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr&
          node_base_interface) {
    executor_.add_callback_group(callback_group, node_base_interface);
  }

  void start() {
    if (running_.exchange(true)) {
      return;
    }

    executor_thread_ = std::thread([this]() {
      setCurrentThreadNameBestEffort(thread_name_);
      if (elevate_thread_priority_) {
        setCurrentThreadHighPriorityBestEffort(thread_name_);
      }
      executor_.spin();
    });
  }

  void stop() {
    if (!running_.exchange(false)) {
      return;
    }

    executor_.cancel();
    if (executor_thread_.joinable()) {
      if (executor_thread_.get_id() == std::this_thread::get_id()) {
        executor_thread_.detach();
      } else {
        executor_thread_.join();
      }
    }
  }

 private:
  std::string thread_name_;
  bool elevate_thread_priority_ = false;
  std::atomic_bool running_{false};
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread executor_thread_;
};

}  // namespace ros2
}  // namespace okvis

#endif  // INCLUDE_OKVIS_ROS2_EXECUTOR_UTILS_HPP_
