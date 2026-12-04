#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <behaviortree_cpp/basic_types.h>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

namespace trsa_lab3
{

enum class PayloadState
{
  Empty,
  Loaded,
  Uncertain
};

enum class SlotState
{
  Free,
  Reserved,
  Occupied
};

enum class JobStatus
{
  Pending,
  Active,
  Completed,
  Failed
};

std::string toString(PayloadState s);
std::string toString(SlotState s);
std::string toString(JobStatus s);
PayloadState payloadStateFromString(const std::string & s);

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  geometry_msgs::msg::PoseStamped toPoseStamped(
    const std::string & frame_id,
    const rclcpp::Time & stamp) const;
};

struct ZoneBounds
{
  std::string id;
  double inner_x_min{0.0};
  double inner_x_max{0.0};
  double inner_y_min{0.0};
  double inner_y_max{0.0};
  double outer_x_min{0.0};
  double outer_x_max{0.0};
  double outer_y_min{0.0};
  double outer_y_max{0.0};
};

struct FootprintSpec
{
  std::string name;
  std::vector<std::pair<double, double>> points;

  geometry_msgs::msg::Polygon toPolygonMsg() const;
  void boundingBox(double & x_min, double & x_max, double & y_min, double & y_max) const;
};

struct JobSpec
{
  std::string table_id;
  std::string gazebo_model;
  std::string slot_id;
  std::string zone_id;
  std::string bb_approach_key;
  std::string bb_pickup_key;
  std::string bb_pre_dropoff_key;
  std::string bb_dropoff_key;
  std::string bb_exit_key;
  Pose2D approach_pose;
  Pose2D pickup_pose;
  Pose2D pre_dropoff_pose;
  Pose2D dropoff_pose;
  Pose2D exit_pose;
};

struct MissionConfig
{
  std::string map_frame{"map"};
  double table_length_x{2.02};
  double table_width_y{0.84};
  double min_slot_clearance{0.20};
  double min_zone_margin{0.10};

  double lift_up_m{0.115};
  double lift_down_m{0.012};
  double lift_tolerance_m{0.018};
  double lift_hold_s{0.5};
  double lift_timeout_s{12.0};
  int lift_retry_limit{2};

  double stop_lin_tol{0.02};
  double stop_ang_tol{0.04};
  double stop_settle_s{0.4};
  double stop_timeout_s{8.0};

  double footprint_timeout_s{8.0};
  double footprint_tol_m{0.06};

  double nav_timeout_s{120.0};
  int nav_retry_limit{2};

  FootprintSpec empty_footprint;
  FootprintSpec loaded_footprint;
  Pose2D home_pose;
  std::map<std::string, ZoneBounds> zones;
  std::vector<JobSpec> jobs;
};

struct AllocationValidationResult
{
  bool valid{false};
  std::vector<std::string> errors;
  std::vector<std::string> checks;
};

MissionConfig loadMissionConfig(const std::string & yaml_path);
AllocationValidationResult validateAllocation(const MissionConfig & cfg, size_t active_job_count);

struct NavLegEvidence
{
  std::string leg_name;
  double start_sim_s{0.0};
  double end_sim_s{0.0};
  double duration_s{0.0};
  Pose2D target_pose;
  std::string result{"unknown"};
  int attempts{0};
  std::string note;
};

struct LiftEvidence
{
  std::string phase;
  double start_sim_s{0.0};
  double end_sim_s{0.0};
  double initial_pos_m{0.0};
  double commanded_m{0.0};
  double final_pos_m{0.0};
  int fresh_samples{0};
  bool confirmed{false};
  std::string note;
};

struct FootprintEvidence
{
  std::string phase;
  std::string mode;
  double start_sim_s{0.0};
  double end_sim_s{0.0};
  double req_width_x{0.0};
  double req_width_y{0.0};
  double local_pub_width_x{0.0};
  double local_pub_width_y{0.0};
  double global_pub_width_x{0.0};
  double global_pub_width_y{0.0};
  bool local_confirmed{false};
  bool global_confirmed{false};
};

struct StopEvidence
{
  std::string phase;
  double sim_time_s{0.0};
  double linear_speed{0.0};
  double angular_speed{0.0};
  bool confirmed{false};
};

struct JobEvidence
{
  std::string table_id;
  std::string gazebo_model;
  std::string slot_id;
  std::string zone_id;
  double start_sim_s{0.0};
  double pickup_sim_s{0.0};
  double release_sim_s{0.0};
  double exit_sim_s{0.0};
  double end_sim_s{0.0};
  JobStatus status{JobStatus::Pending};
  PayloadState last_payload_state{PayloadState::Empty};
  std::string failure_reason;
  std::vector<NavLegEvidence> nav_legs;
  std::vector<LiftEvidence> lift_events;
  std::vector<FootprintEvidence> footprint_events;
  std::vector<StopEvidence> stop_events;
};

struct TimedSample
{
  uint64_t seq{0};
  double sim_time_s{0.0};
};

struct OdomSnapshot : TimedSample
{
  double x{0.0};
  double y{0.0};
  double lin_speed{0.0};
  double ang_speed{0.0};
  bool valid{false};
};

struct LiftSnapshot : TimedSample
{
  double position_m{0.0};
  bool valid{false};
};

struct FootprintSnapshot : TimedSample
{
  double short_side{0.0};
  double long_side{0.0};
  size_t num_points{0};
  bool valid{false};
};

struct MissionContext
{
  rclcpp::Node::SharedPtr node;
  MissionConfig config;
  std::string run_dir;
  std::string bt_xml_path;
  std::string mission_yaml_path;
  size_t expected_job_count{4};

  // Publishers
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lift_pub;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr local_fp_pub;
  rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr global_fp_pub;

  // Subscriptions
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr local_pub_fp_sub;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr global_pub_fp_sub;

  // Thread-safe runtime sensor snapshots & evidence
  mutable std::mutex mutex;
  double latest_sim_time_s{0.0};
  bool clock_received{false};
  OdomSnapshot odom;
  LiftSnapshot lift;
  FootprintSnapshot local_pub_fp;
  FootprintSnapshot global_pub_fp;

  // Mission tracking (BT completion record)
  AllocationValidationResult validation;
  double mission_start_sim_s{0.0};
  double mission_end_sim_s{0.0};
  std::string mission_status{"initialized"};
  std::string failure_reason;
  bool home_reached{false};
  PayloadState payload_state{PayloadState::Empty};
  std::set<std::string> completed_ids;
  std::map<std::string, SlotState> slot_states;
  std::map<std::string, JobEvidence> job_evidence;
  std::vector<NavLegEvidence> mission_nav_legs;
  std::vector<StopEvidence> mission_stop_events;
  std::atomic<bool> cancel_requested{false};

  void setupRosInterfaces(const rclcpp::Node::SharedPtr & ros_node);
  double nowSimSec() const;
  void publishZeroCmdVel() const;
  JobEvidence & getOrCreateJobEvidenceLocked(const std::string & table_id);
  void writeReportJson(const std::string & output_path) const;
};

}  // namespace trsa_lab3

namespace BT
{
template<>
inline trsa_lab3::PayloadState convertFromString<trsa_lab3::PayloadState>(StringView str)
{
  return trsa_lab3::payloadStateFromString(std::string(str.data(), str.size()));
}
}  // namespace BT
