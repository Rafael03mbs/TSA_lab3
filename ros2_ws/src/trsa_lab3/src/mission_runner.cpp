#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <behaviortree_cpp/loggers/bt_file_logger_v2.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <rclcpp/rclcpp.hpp>

#include "trsa_lab3/bt_nodes.hpp"
#include "trsa_lab3/mission_types.hpp"

namespace fs = std::filesystem;

namespace
{
std::atomic<bool> g_shutdown_signal{false};

void signalHandler(int /*signum*/)
{
  g_shutdown_signal.store(true);
}

void copyIfExists(const std::string & src, const fs::path & dst_dir, const std::string & dst_name = "")
{
  if (src.empty() || !fs::exists(src)) return;
  fs::path dst = dst_dir / (dst_name.empty() ? fs::path(src).filename() : fs::path(dst_name));
  fs::copy_file(src, dst, fs::copy_options::overwrite_existing);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  auto node = std::make_shared<rclcpp::Node>("trsa_lab3_mission_runner");
  const std::string pkg_share = ament_index_cpp::get_package_share_directory("trsa_lab3");

  const std::string mission_config_path = node->declare_parameter<std::string>(
    "mission_config", pkg_share + "/config/mission.yaml");
  const std::string bt_xml_path = node->declare_parameter<std::string>(
    "bt_xml", pkg_share + "/behavior_trees/mission_four_tables.xml");
  const std::string subtree_xml_path = node->declare_parameter<std::string>(
    "subtree_xml", pkg_share + "/behavior_trees/transfer_table_subtree.xml");
  const std::string run_dir = node->declare_parameter<std::string>("run_dir", "");
  const std::string nav_config_snapshot = node->declare_parameter<std::string>(
    "nav_config_snapshot", "");
  const bool enable_groot2 = node->declare_parameter<bool>("enable_groot2", true);
  const int groot2_port = node->declare_parameter<int>("groot2_port", 1667);
  const double tick_rate_hz = node->declare_parameter<double>("tick_rate_hz", 20.0);
  const bool validate_only = node->declare_parameter<bool>("validate_only", false);

  auto ctx = std::make_shared<trsa_lab3::MissionContext>();
  ctx->config = trsa_lab3::loadMissionConfig(mission_config_path);
  ctx->mission_yaml_path = mission_config_path;
  ctx->bt_xml_path = bt_xml_path;
  ctx->run_dir = run_dir;
  ctx->setupRosInterfaces(node);

  if (!run_dir.empty()) {
    fs::create_directories(run_dir);
    copyIfExists(mission_config_path, run_dir, "mission.yaml");
    copyIfExists(bt_xml_path, run_dir);
    copyIfExists(subtree_xml_path, run_dir);
    copyIfExists(nav_config_snapshot, run_dir, "nav2_config.yaml");
  }

  if (validate_only) {
    auto res = trsa_lab3::validateAllocation(ctx->config, ctx->config.jobs.size());
    for (const auto & c : res.checks) RCLCPP_INFO(node->get_logger(), "CHECK: %s", c.c_str());
    for (const auto & e : res.errors) RCLCPP_ERROR(node->get_logger(), "ERROR: %s", e.c_str());
    rclcpp::shutdown();
    return res.valid ? 0 : 1;
  }

  // Spin ROS executor on background thread so subscriptions/actions stay live during BT ticks
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  // Wait briefly for /clock, /odom, /joint_states to arrive
  RCLCPP_INFO(node->get_logger(), "Waiting for /clock, /odom, and /joint_states...");
  auto wait_start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !g_shutdown_signal.load()) {
    bool ready = false;
    {
      std::lock_guard<std::mutex> lk(ctx->mutex);
      ready = ctx->clock_received && ctx->odom.valid && ctx->lift.valid;
    }
    if (ready) break;
    if (std::chrono::steady_clock::now() - wait_start > std::chrono::seconds(20)) {
      RCLCPP_WARN(node->get_logger(), "Timed out waiting for initial sensor snapshots; proceeding anyway.");
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  BT::BehaviorTreeFactory factory;
  trsa_lab3::registerMissionNodes(factory, ctx);

  if (!subtree_xml_path.empty() && fs::exists(subtree_xml_path)) {
    factory.registerBehaviorTreeFromFile(subtree_xml_path);
  }
  factory.registerBehaviorTreeFromFile(bt_xml_path);

  auto tree = factory.createTree("MainTree");
  BT::StdCoutLogger cout_logger(tree);

  std::unique_ptr<BT::FileLogger2> file_logger;
  if (!run_dir.empty()) {
    file_logger = std::make_unique<BT::FileLogger2>(tree, run_dir + "/bt_trace.btlog");
  }

  std::unique_ptr<BT::Groot2Publisher> groot2_pub;
  if (enable_groot2) {
    try {
      groot2_pub = std::make_unique<BT::Groot2Publisher>(tree, static_cast<unsigned>(groot2_port));
      RCLCPP_INFO(node->get_logger(), "Groot2Publisher listening on TCP port %d", groot2_port);
    } catch (const std::exception & ex) {
      RCLCPP_WARN(node->get_logger(), "Groot2Publisher could not bind port %d: %s", groot2_port, ex.what());
    }
  }

  RCLCPP_INFO(node->get_logger(), "Starting Behavior Tree execution from %s", bt_xml_path.c_str());

  const auto period = std::chrono::milliseconds(
    static_cast<int>(1000.0 / std::max(1.0, tick_rate_hz)));

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (status == BT::NodeStatus::RUNNING && rclcpp::ok() && !g_shutdown_signal.load()) {
    status = tree.tickOnce();
    if (status == BT::NodeStatus::RUNNING) {
      std::this_thread::sleep_for(period);
    }
  }

  if (g_shutdown_signal.load() || !rclcpp::ok()) {
    RCLCPP_WARN(node->get_logger(), "Shutdown/cancellation signal received — halting Behavior Tree cleanly!");
    ctx->cancel_requested.store(true);
    tree.haltTree();
    ctx->publishZeroCmdVel();
    {
      std::lock_guard<std::mutex> lk(ctx->mutex);
      ctx->mission_end_sim_s = ctx->latest_sim_time_s;
      ctx->mission_status = "canceled";
      if (ctx->failure_reason.empty()) {
        ctx->failure_reason = "mission_canceled_by_signal";
      }
    }
  } else {
    {
      std::lock_guard<std::mutex> lk(ctx->mutex);
      ctx->mission_end_sim_s = ctx->latest_sim_time_s;
      if (status == BT::NodeStatus::SUCCESS) {
        ctx->mission_status = "completed";
      } else {
        ctx->mission_status = "failed";
      }
    }
  }

  if (!run_dir.empty()) {
    ctx->writeReportJson(run_dir + "/mission_result.json");
    RCLCPP_INFO(node->get_logger(), "Saved BT mission report to %s/mission_result.json", run_dir.c_str());
  }

  RCLCPP_INFO(
    node->get_logger(), "Behavior Tree finished with status: %s",
    BT::toStr(status).c_str());

  groot2_pub.reset();
  file_logger.reset();
  executor.cancel();
  if (spin_thread.joinable()) spin_thread.join();
  if (rclcpp::ok()) rclcpp::shutdown();

  return (status == BT::NodeStatus::SUCCESS) ? 0 : 1;
}
