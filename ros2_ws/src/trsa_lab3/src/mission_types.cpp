#include "trsa_lab3/mission_types.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include <nlohmann/json.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <yaml-cpp/yaml.h>

namespace trsa_lab3
{

std::string toString(PayloadState s)
{
  switch (s) {
    case PayloadState::Empty: return "empty";
    case PayloadState::Loaded: return "loaded";
    case PayloadState::Uncertain: return "uncertain";
  }
  return "uncertain";
}

std::string toString(SlotState s)
{
  switch (s) {
    case SlotState::Free: return "free";
    case SlotState::Reserved: return "reserved";
    case SlotState::Occupied: return "occupied";
  }
  return "free";
}

std::string toString(JobStatus s)
{
  switch (s) {
    case JobStatus::Pending: return "pending";
    case JobStatus::Active: return "active";
    case JobStatus::Completed: return "completed";
    case JobStatus::Failed: return "failed";
  }
  return "pending";
}

PayloadState payloadStateFromString(const std::string & s)
{
  if (s == "empty" || s == "EMPTY") return PayloadState::Empty;
  if (s == "loaded" || s == "LOADED") return PayloadState::Loaded;
  return PayloadState::Uncertain;
}

geometry_msgs::msg::PoseStamped Pose2D::toPoseStamped(
  const std::string & frame_id,
  const rclcpp::Time & stamp) const
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.pose.position.x = x;
  msg.pose.position.y = y;
  msg.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  msg.pose.orientation = tf2::toMsg(q);
  return msg;
}

geometry_msgs::msg::Polygon FootprintSpec::toPolygonMsg() const
{
  geometry_msgs::msg::Polygon poly;
  poly.points.reserve(points.size());
  for (const auto & pt : points) {
    geometry_msgs::msg::Point32 p;
    p.x = static_cast<float>(pt.first);
    p.y = static_cast<float>(pt.second);
    p.z = 0.0f;
    poly.points.push_back(p);
  }
  return poly;
}

void FootprintSpec::boundingBox(
  double & x_min, double & x_max, double & y_min, double & y_max) const
{
  if (points.empty()) {
    x_min = x_max = y_min = y_max = 0.0;
    return;
  }
  x_min = x_max = points[0].first;
  y_min = y_max = points[0].second;
  for (const auto & pt : points) {
    x_min = std::min(x_min, pt.first);
    x_max = std::max(x_max, pt.first);
    y_min = std::min(y_min, pt.second);
    y_max = std::max(y_max, pt.second);
  }
}

namespace
{
Pose2D parsePose(const YAML::Node & n)
{
  Pose2D p;
  p.x = n["x"].as<double>();
  p.y = n["y"].as<double>();
  p.yaw = n["yaw"].as<double>();
  return p;
}

FootprintSpec parseFootprint(const std::string & name, const YAML::Node & n)
{
  FootprintSpec fp;
  fp.name = name;
  for (const auto & pt : n) {
    fp.points.emplace_back(pt[0].as<double>(), pt[1].as<double>());
  }
  return fp;
}

void tableOutlineBoundsAtDropoff(
  const Pose2D & dropoff, double table_len, double table_wid,
  double & xmin, double & xmax, double & ymin, double & ymax)
{
  // Broadside pickup: table long axis (table_len) is perpendicular to robot X (aligned with robot Y),
  // table short axis (table_wid) is along robot X.
  const double hx = 0.5 * table_wid;
  const double hy = 0.5 * table_len;
  const double c = std::cos(dropoff.yaw);
  const double s = std::sin(dropoff.yaw);
  const double corners[4][2] = {
    { hx,  hy}, { hx, -hy}, {-hx, -hy}, {-hx,  hy}
  };
  xmin = ymin = 1e9;
  xmax = ymax = -1e9;
  for (const auto & corner : corners) {
    const double wx = dropoff.x + c * corner[0] - s * corner[1];
    const double wy = dropoff.y + s * corner[0] + c * corner[1];
    xmin = std::min(xmin, wx);
    xmax = std::max(xmax, wx);
    ymin = std::min(ymin, wy);
    ymax = std::max(ymax, wy);
  }
}
}  // namespace

MissionConfig loadMissionConfig(const std::string & yaml_path)
{
  YAML::Node root = YAML::LoadFile(yaml_path);
  MissionConfig cfg;
  if (root["map_frame"]) cfg.map_frame = root["map_frame"].as<std::string>();

  if (auto td = root["table_dimensions"]) {
    cfg.table_length_x = td["length_m"].as<double>(cfg.table_length_x);
    cfg.table_width_y = td["width_m"].as<double>(cfg.table_width_y);
  }
  if (auto val = root["validation"]) {
    cfg.min_slot_clearance = val["min_slot_clearance_m"].as<double>(cfg.min_slot_clearance);
    cfg.min_zone_margin = val["min_zone_margin_m"].as<double>(cfg.min_zone_margin);
  }
  if (auto lift = root["lift"]) {
    cfg.lift_up_m = lift["up_m"].as<double>(cfg.lift_up_m);
    cfg.lift_down_m = lift["down_m"].as<double>(cfg.lift_down_m);
    cfg.lift_tolerance_m = lift["tolerance_m"].as<double>(cfg.lift_tolerance_m);
    cfg.lift_hold_s = lift["hold_s"].as<double>(cfg.lift_hold_s);
    cfg.lift_timeout_s = lift["timeout_s"].as<double>(cfg.lift_timeout_s);
    cfg.lift_retry_limit = lift["retry_limit"].as<int>(cfg.lift_retry_limit);
  }
  if (auto st = root["stop_check"]) {
    cfg.stop_lin_tol = st["max_lin_vel_mps"].as<double>(cfg.stop_lin_tol);
    cfg.stop_ang_tol = st["max_ang_vel_radps"].as<double>(cfg.stop_ang_tol);
    cfg.stop_settle_s = st["settle_s"].as<double>(cfg.stop_settle_s);
    cfg.stop_timeout_s = st["timeout_s"].as<double>(cfg.stop_timeout_s);
  }
  if (auto fp = root["footprints"]) {
    cfg.empty_footprint = parseFootprint("empty", fp["empty"]);
    cfg.loaded_footprint = parseFootprint("loaded", fp["loaded"]);
    cfg.footprint_timeout_s = fp["confirm_timeout_s"].as<double>(cfg.footprint_timeout_s);
    cfg.footprint_tol_m = fp["confirm_tolerance_m"].as<double>(cfg.footprint_tol_m);
  }
  if (auto nav = root["navigation"]) {
    cfg.nav_timeout_s = nav["goal_timeout_s"].as<double>(cfg.nav_timeout_s);
    cfg.nav_retry_limit = nav["retry_limit"].as<int>(cfg.nav_retry_limit);
  }
  if (root["home_pose"]) {
    cfg.home_pose = parsePose(root["home_pose"]);
  }
  if (auto zones = root["zones"]) {
    for (const auto & z : zones) {
      ZoneBounds zb;
      zb.id = z["id"].as<std::string>();
      zb.inner_x_min = z["inner"]["x_min"].as<double>();
      zb.inner_x_max = z["inner"]["x_max"].as<double>();
      zb.inner_y_min = z["inner"]["y_min"].as<double>();
      zb.inner_y_max = z["inner"]["y_max"].as<double>();
      zb.outer_x_min = z["outer"]["x_min"].as<double>();
      zb.outer_x_max = z["outer"]["x_max"].as<double>();
      zb.outer_y_min = z["outer"]["y_min"].as<double>();
      zb.outer_y_max = z["outer"]["y_max"].as<double>();
      cfg.zones[zb.id] = zb;
    }
  }
  if (auto jobs = root["jobs"]) {
    for (const auto & j : jobs) {
      JobSpec js;
      js.table_id = j["table_id"].as<std::string>();
      js.gazebo_model = j["gazebo_model"].as<std::string>();
      js.slot_id = j["slot_id"].as<std::string>();
      js.zone_id = j["zone_id"].as<std::string>();
      js.bb_approach_key = j["bb_keys"]["approach"].as<std::string>();
      js.bb_pickup_key = j["bb_keys"]["pickup"].as<std::string>();
      js.bb_pre_dropoff_key = j["bb_keys"]["pre_dropoff"].as<std::string>();
      js.bb_dropoff_key = j["bb_keys"]["dropoff"].as<std::string>();
      js.bb_exit_key = j["bb_keys"]["exit"].as<std::string>();
      js.approach_pose = parsePose(j["approach_pose"]);
      js.pickup_pose = parsePose(j["pickup_pose"]);
      js.pre_dropoff_pose = parsePose(j["pre_dropoff_pose"]);
      js.dropoff_pose = parsePose(j["dropoff_pose"]);
      js.exit_pose = parsePose(j["exit_pose"]);
      cfg.jobs.push_back(js);
    }
  }
  return cfg;
}

AllocationValidationResult validateAllocation(const MissionConfig & cfg, size_t active_job_count)
{
  AllocationValidationResult res;
  const size_t n = std::min(active_job_count, cfg.jobs.size());
  if (n == 0) {
    res.errors.push_back("No jobs configured");
    res.valid = false;
    return res;
  }

  std::set<std::string> seen_tables;
  std::set<std::string> seen_models;
  std::set<std::string> seen_slots;
  std::set<std::string> used_zones;

  struct Rect { std::string slot; double x0, x1, y0, y1; };
  std::vector<Rect> rects;

  for (size_t i = 0; i < n; ++i) {
    const auto & j = cfg.jobs[i];
    if (!seen_tables.insert(j.table_id).second) {
      res.errors.push_back("Duplicate table_id: " + j.table_id);
    }
    if (!seen_models.insert(j.gazebo_model).second) {
      res.errors.push_back("Duplicate gazebo_model: " + j.gazebo_model);
    }
    if (!seen_slots.insert(j.slot_id).second) {
      res.errors.push_back("Duplicate slot_id: " + j.slot_id);
    }

    auto zit = cfg.zones.find(j.zone_id);
    if (zit == cfg.zones.end()) {
      res.errors.push_back("Unknown zone_id '" + j.zone_id + "' for slot " + j.slot_id);
      continue;
    }
    used_zones.insert(j.zone_id);
    const auto & z = zit->second;

    double x0, x1, y0, y1;
    tableOutlineBoundsAtDropoff(j.dropoff_pose, cfg.table_length_x, cfg.table_width_y, x0, x1, y0, y1);
    rects.push_back({j.slot_id, x0, x1, y0, y1});

    const double ml = x0 - z.inner_x_min;
    const double mr = z.inner_x_max - x1;
    const double mb = y0 - z.inner_y_min;
    const double mt = z.inner_y_max - y1;
    const double min_m = std::min({ml, mr, mb, mt});
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << j.slot_id << " (" << j.table_id << "/" << j.gazebo_model << ") in " << j.zone_id
        << ": outline x=[" << x0 << "," << x1 << "] y=[" << y0 << "," << y1
        << "] min_inner_margin=" << min_m << "m";
    res.checks.push_back(oss.str());
    if (min_m < cfg.min_zone_margin) {
      res.errors.push_back("Slot " + j.slot_id + " violates inner zone margin: " + oss.str());
    }
  }

  for (size_t i = 0; i < rects.size(); ++i) {
    for (size_t k = i + 1; k < rects.size(); ++k) {
      const double gx = std::max(0.0, std::max(rects[i].x0 - rects[k].x1, rects[k].x0 - rects[i].x1));
      const double gy = std::max(0.0, std::max(rects[i].y0 - rects[k].y1, rects[k].y0 - rects[i].y1));
      const double gap = std::hypot(gx, gy);
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(3)
          << "Clearance " << rects[i].slot << " <-> " << rects[k].slot << " = " << gap << "m";
      res.checks.push_back(oss.str());
      if (gap < cfg.min_slot_clearance) {
        res.errors.push_back("Insufficient clearance: " + oss.str());
      }
    }
  }

  if (n >= 2) {
    if (used_zones.count("Z1") == 0 || used_zones.count("Z2") == 0) {
      res.errors.push_back("Multi-table allocation must use both Z1 and Z2");
    }
  }
  if (cfg.empty_footprint.points.size() < 3 || cfg.loaded_footprint.points.size() < 3) {
    res.errors.push_back("Empty and loaded footprints must have at least 3 vertices");
  }
  if (cfg.lift_down_m < 0.01 || cfg.lift_up_m > 0.13 || cfg.lift_up_m <= cfg.lift_down_m) {
    res.errors.push_back("Lift targets must lie within [0.01, 0.13] with up_m > down_m");
  }

  res.valid = res.errors.empty();
  return res;
}

void MissionContext::setupRosInterfaces(const rclcpp::Node::SharedPtr & ros_node)
{
  node = ros_node;
  lift_pub = node->create_publisher<std_msgs::msg::Float64>("/lift/command", 10);
  cmd_vel_pub = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  local_fp_pub = node->create_publisher<geometry_msgs::msg::Polygon>("/local_costmap/footprint", 10);
  global_fp_pub = node->create_publisher<geometry_msgs::msg::Polygon>("/global_costmap/footprint", 10);

  auto clock_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
  clock_sub = node->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", clock_qos,
    [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mutex);
      latest_sim_time_s = static_cast<double>(msg->clock.sec) +
                          static_cast<double>(msg->clock.nanosec) * 1e-9;
      clock_received = true;
    });

  odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 20,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mutex);
      odom.seq++;
      odom.sim_time_s = latest_sim_time_s;
      odom.x = msg->pose.pose.position.x;
      odom.y = msg->pose.pose.position.y;
      odom.lin_speed = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
      odom.ang_speed = std::abs(msg->twist.twist.angular.z);
      odom.valid = true;
    });

  joint_sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 20,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
        if (msg->name[i] == "lift_joint") {
          std::lock_guard<std::mutex> lk(mutex);
          lift.seq++;
          lift.sim_time_s = latest_sim_time_s;
          lift.position_m = msg->position[i];
          lift.valid = true;
          break;
        }
      }
    });

  auto handle_fp = [this](FootprintSnapshot & target,
                          const geometry_msgs::msg::PolygonStamped::SharedPtr & msg) {
    const auto & pts = msg->polygon.points;
    if (pts.size() < 3) return;
    double min_edge = 1e9;
    double max_edge = 0.0;
    for (size_t i = 0; i < pts.size(); ++i) {
      const auto & a = pts[i];
      const auto & b = pts[(i + 1) % pts.size()];
      const double d = std::hypot(
        static_cast<double>(b.x - a.x), static_cast<double>(b.y - a.y));
      if (d > 1e-4) {
        min_edge = std::min(min_edge, d);
        max_edge = std::max(max_edge, d);
      }
    }
    std::lock_guard<std::mutex> lk(mutex);
    target.seq++;
    target.sim_time_s = latest_sim_time_s;
    target.short_side = (min_edge < 1e8) ? min_edge : 0.0;
    target.long_side = max_edge;
    target.num_points = pts.size();
    target.valid = true;
  };

  local_pub_fp_sub = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "/local_costmap/published_footprint", 10,
    [this, handle_fp](const geometry_msgs::msg::PolygonStamped::SharedPtr msg) {
      handle_fp(local_pub_fp, msg);
    });

  global_pub_fp_sub = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "/global_costmap/published_footprint", 10,
    [this, handle_fp](const geometry_msgs::msg::PolygonStamped::SharedPtr msg) {
      handle_fp(global_pub_fp, msg);
    });
}

double MissionContext::nowSimSec() const
{
  std::lock_guard<std::mutex> lk(mutex);
  if (clock_received) return latest_sim_time_s;
  if (node) return node->now().seconds();
  return 0.0;
}

void MissionContext::publishZeroCmdVel() const
{
  if (cmd_vel_pub) {
    geometry_msgs::msg::Twist zero;
    cmd_vel_pub->publish(zero);
  }
}

JobEvidence & MissionContext::getOrCreateJobEvidenceLocked(const std::string & table_id)
{
  auto it = job_evidence.find(table_id);
  if (it != job_evidence.end()) return it->second;
  JobEvidence ev;
  ev.table_id = table_id;
  for (const auto & j : config.jobs) {
    if (j.table_id == table_id) {
      ev.gazebo_model = j.gazebo_model;
      ev.slot_id = j.slot_id;
      ev.zone_id = j.zone_id;
      break;
    }
  }
  auto res = job_evidence.emplace(table_id, ev);
  return res.first->second;
}

void MissionContext::writeReportJson(const std::string & output_path) const
{
  using json = nlohmann::json;
  std::lock_guard<std::mutex> lk(mutex);
  json j;
  j["record_type"] = "behavior_tree_completion_record";
  j["note"] = "This file records BT execution, navigation results, lift joint feedback, and costmap footprint confirmations. Physical table verification is recorded separately in physical_verification.json.";
  j["bt_xml"] = bt_xml_path;
  j["mission_yaml"] = mission_yaml_path;
  j["mission_status"] = mission_status;
  j["failure_reason"] = failure_reason;
  j["mission_start_sim_s"] = mission_start_sim_s;
  j["mission_end_sim_s"] = mission_end_sim_s;
  j["mission_duration_s"] = (mission_end_sim_s > mission_start_sim_s) ? (mission_end_sim_s - mission_start_sim_s) : 0.0;
  j["home_reached"] = home_reached;
  j["final_payload_state"] = toString(payload_state);
  j["completed_ids"] = completed_ids;

  json slots_j = json::object();
  for (const auto & kv : slot_states) {
    slots_j[kv.first] = toString(kv.second);
  }
  j["slot_states"] = slots_j;

  j["allocation_validation"] = {
    {"valid", validation.valid},
    {"errors", validation.errors},
    {"checks", validation.checks}
  };

  auto serialize_legs = [](const std::vector<NavLegEvidence> & legs) {
    json arr = json::array();
    for (const auto & l : legs) {
      arr.push_back({
        {"leg_name", l.leg_name},
        {"start_sim_s", l.start_sim_s},
        {"end_sim_s", l.end_sim_s},
        {"duration_s", l.duration_s},
        {"target_pose", {{"x", l.target_pose.x}, {"y", l.target_pose.y}, {"yaw", l.target_pose.yaw}}},
        {"result", l.result},
        {"attempts", l.attempts},
        {"note", l.note}
      });
    }
    return arr;
  };

  auto serialize_stops = [](const std::vector<StopEvidence> & stops) {
    json arr = json::array();
    for (const auto & s : stops) {
      arr.push_back({
        {"phase", s.phase},
        {"sim_time_s", s.sim_time_s},
        {"linear_speed_mps", s.linear_speed},
        {"angular_speed_radps", s.angular_speed},
        {"confirmed", s.confirmed}
      });
    }
    return arr;
  };

  json jobs_arr = json::array();
  for (const auto & spec : config.jobs) {
    auto it = job_evidence.find(spec.table_id);
    if (it == job_evidence.end()) continue;
    const auto & ev = it->second;
    json lifts = json::array();
    for (const auto & lf : ev.lift_events) {
      lifts.push_back({
        {"phase", lf.phase},
        {"start_sim_s", lf.start_sim_s},
        {"end_sim_s", lf.end_sim_s},
        {"initial_pos_m", lf.initial_pos_m},
        {"commanded_m", lf.commanded_m},
        {"final_pos_m", lf.final_pos_m},
        {"fresh_samples", lf.fresh_samples},
        {"confirmed", lf.confirmed},
        {"note", lf.note}
      });
    }
    json fps = json::array();
    for (const auto & fp : ev.footprint_events) {
      fps.push_back({
        {"phase", fp.phase},
        {"mode", fp.mode},
        {"start_sim_s", fp.start_sim_s},
        {"end_sim_s", fp.end_sim_s},
        {"req_width_x", fp.req_width_x},
        {"req_width_y", fp.req_width_y},
        {"local_pub_width_x", fp.local_pub_width_x},
        {"local_pub_width_y", fp.local_pub_width_y},
        {"global_pub_width_x", fp.global_pub_width_x},
        {"global_pub_width_y", fp.global_pub_width_y},
        {"local_confirmed", fp.local_confirmed},
        {"global_confirmed", fp.global_confirmed}
      });
    }
    jobs_arr.push_back({
      {"table_id", ev.table_id},
      {"gazebo_model", ev.gazebo_model},
      {"slot_id", ev.slot_id},
      {"zone_id", ev.zone_id},
      {"status", toString(ev.status)},
      {"failure_reason", ev.failure_reason},
      {"last_payload_state", toString(ev.last_payload_state)},
      {"start_sim_s", ev.start_sim_s},
      {"pickup_sim_s", ev.pickup_sim_s},
      {"release_sim_s", ev.release_sim_s},
      {"exit_sim_s", ev.exit_sim_s},
      {"end_sim_s", ev.end_sim_s},
      {"duration_s", (ev.end_sim_s > ev.start_sim_s) ? (ev.end_sim_s - ev.start_sim_s) : 0.0},
      {"nav_legs", serialize_legs(ev.nav_legs)},
      {"lift_events", lifts},
      {"footprint_events", fps},
      {"stop_events", serialize_stops(ev.stop_events)}
    });
  }
  j["jobs"] = jobs_arr;
  j["mission_nav_legs"] = serialize_legs(mission_nav_legs);
  j["mission_stop_events"] = serialize_stops(mission_stop_events);

  std::ofstream ofs(output_path);
  ofs << j.dump(2) << std::endl;
}

}  // namespace trsa_lab3
