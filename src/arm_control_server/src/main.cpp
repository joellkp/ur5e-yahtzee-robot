#include <atomic>
#include <chrono>
#include <csignal>
#include <exception>
#include <memory>

#include "arm_control_server/arm_control_server.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace
{
std::atomic<bool> stopping{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void on_signal(int)
{
  stopping.store(true, std::memory_order_relaxed);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  int result = 0;
  try {
    auto server = std::make_shared<arm_control_server::ArmControlServer>(stopping);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(server);
    if (auto model_node = server->model_node()) {
      executor.add_node(model_node);
    }
    while (rclcpp::ok() && (!stopping || server->busy())) {
      executor.spin_once(50ms);
    }
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("arm_control_ur"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
