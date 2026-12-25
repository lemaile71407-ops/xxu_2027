#include <chrono>
#include <memory>

#include <nav2_collision_monitor/collision_monitor_node.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char * argv[])
{
  using namespace std::chrono_literals;

  // Jazzy TF waits check the global rclcpp::ok(). Keep signal handling there
  // so a pending lookup can return even when simulation time has stopped.
  rclcpp::init(argc, argv);

  // Nav2 preshutdown destroys publishers used by the velocity callback.
  // Only the executor thread may shut down the monitor's context.
  auto monitor_context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init_options;
  init_options.shutdown_on_signal = false;
  init_options.auto_initialize_logging(false);
  monitor_context->init(argc, argv, init_options);

  rclcpp::NodeOptions node_options;
  node_options.context(monitor_context);
  auto monitor = std::make_shared<nav2_collision_monitor::CollisionMonitor>(node_options);
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = monitor_context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(monitor->get_node_base_interface());

  // Keep the normal continuous executor. A wall timer also wakes an idle
  // executor if shutdown was requested before spin() or /clock is paused.
  const auto stop_timer = monitor->create_wall_timer(50ms, [&executor]() {
    if (!rclcpp::ok()) {
      executor.cancel();
    }
  });
  executor.spin();
  stop_timer->cancel();
  executor.remove_node(monitor->get_node_base_interface());
  // The global context already stopped. Leave its signal handlers installed
  // through destruction: the terminal and launch can both deliver SIGINT.
  monitor_context->shutdown("Collision monitor executor stopped");
  return 0;
}
