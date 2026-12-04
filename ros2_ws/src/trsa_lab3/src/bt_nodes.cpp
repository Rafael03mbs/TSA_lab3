#include "trsa_lab3/bt_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace trsa_lab3
{

namespace
{
void rectSides(const FootprintSpec & spec, double & short_side, double & long_side)
{
  double x0, x1, y0, y1;
  spec.boundingBox(x0, x1, y0, y1);
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  short_side = std::min(dx, dy);
  long_side = std::max(dx, dy);
}

Pose2D pose2dFromStamped(const geometry_msgs::msg::PoseStamped & ps)
{
  Pose2D p;
  p.x = ps.pose.position.x;
  p.y = ps.pose.position.y;
  p.yaw = tf2::getYaw(ps.pose.orientation);
  return p;
}
}  // namespace

// ======================== ValidateAndInitMission ========================

ValidateAndInitMission::ValidateAndInitMission(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList ValidateAndInitMission::providedPorts()
{
  return {
    BT::InputPort<int>("job_count", 4, "Number of transfer jobs in this mission"),
    BT::OutputPort<PayloadState>("payload_state", "Initialized payload state"),
    BT::OutputPort<std::set<std::string>>("completed_ids", "Initialized completed table IDs"),
    BT::OutputPort<std::map<std::string, SlotState>>("slot_states", "Initialized slot state map"),
    BT::OutputPort<JobStatus>("job_status", "Initialized job status"),
    BT::OutputPort<std::string>("failure_reason", "Failure diagnostics"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("home_pose", "Calibrated home pose in map frame")
  };
}

BT::NodeStatus ValidateAndInitMission::tick()
{
  int job_count = static_cast<int>(ctx_->expected_job_count);
  getInput("job_count", job_count);
  ctx_->expected_job_count = static_cast<size_t>(std::max(1, job_count));

  const auto val = validateAllocation(ctx_->config, ctx_->expected_job_count);
  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    ctx_->validation = val;
    ctx_->mission_start_sim_s = ctx_->latest_sim_time_s;
    ctx_->mission_status = val.valid ? "running" : "validation_failed";
    ctx_->payload_state = PayloadState::Empty;
    ctx_->completed_ids.clear();
    ctx_->slot_states.clear();
    for (const auto & j : ctx_->config.jobs) {
      ctx_->slot_states[j.slot_id] = SlotState::Free;
    }
  }

  for (const auto & c : val.checks) {
    RCLCPP_INFO(ctx_->node->get_logger(), "[ValidateMission] %s", c.c_str());
  }
  if (!val.valid) {
    std::string combined;
    for (const auto & e : val.errors) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "[ValidateMission] ERROR: %s", e.c_str());
      if (!combined.empty()) combined += "; ";
      combined += e;
    }
    setOutput("failure_reason", combined);
    {
      std::lock_guard<std::mutex> lk(ctx_->mutex);
      ctx_->failure_reason = combined;
    }
    return BT::NodeStatus::FAILURE;
  }

  // Populate blackboard entries for all configured jobs + home pose
  const auto stamp = ctx_->node->now();
  const auto & frame = ctx_->config.map_frame;
  auto bb = config().blackboard;
  for (const auto & j : ctx_->config.jobs) {
    bb->set(j.bb_approach_key, j.approach_pose.toPoseStamped(frame, stamp));
    bb->set(j.bb_pickup_key, j.pickup_pose.toPoseStamped(frame, stamp));
    bb->set(j.bb_pre_dropoff_key, j.pre_dropoff_pose.toPoseStamped(frame, stamp));
    bb->set(j.bb_dropoff_key, j.dropoff_pose.toPoseStamped(frame, stamp));
    bb->set(j.bb_exit_key, j.exit_pose.toPoseStamped(frame, stamp));
  }

  auto home_ps = ctx_->config.home_pose.toPoseStamped(frame, stamp);
  setOutput("home_pose", home_ps);
  setOutput("payload_state", PayloadState::Empty);
  setOutput("completed_ids", std::set<std::string>{});
  std::map<std::string, SlotState> slots;
  for (const auto & j : ctx_->config.jobs) {
    slots[j.slot_id] = SlotState::Free;
  }
  setOutput("slot_states", slots);
  setOutput("job_status", JobStatus::Pending);
  setOutput("failure_reason", std::string{});

  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[ValidateMission] Allocation valid for %zu job(s); blackboard initialized.",
    ctx_->expected_job_count);
  return BT::NodeStatus::SUCCESS;
}

// ======================== ReserveJobSlot ========================

ReserveJobSlot::ReserveJobSlot(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList ReserveJobSlot::providedPorts()
{
  return {
    BT::InputPort<std::string>("table_id"),
    BT::InputPort<std::string>("slot_id"),
    BT::BidirectionalPort<std::set<std::string>>("completed_ids"),
    BT::BidirectionalPort<std::map<std::string, SlotState>>("slot_states"),
    BT::OutputPort<JobStatus>("job_status"),
    BT::OutputPort<std::string>("failure_reason")
  };
}

BT::NodeStatus ReserveJobSlot::tick()
{
  std::string table_id, slot_id;
  if (!getInput("table_id", table_id) || !getInput("slot_id", slot_id)) {
    setOutput("failure_reason", std::string("ReserveJobSlot missing table_id or slot_id"));
    return BT::NodeStatus::FAILURE;
  }

  std::set<std::string> completed;
  getInput("completed_ids", completed);
  if (completed.count(table_id) > 0) {
    std::string msg = "Table " + table_id + " is already in completed_ids";
    RCLCPP_ERROR(ctx_->node->get_logger(), "[ReserveJobSlot] %s", msg.c_str());
    setOutput("job_status", JobStatus::Failed);
    setOutput("failure_reason", msg);
    return BT::NodeStatus::FAILURE;
  }

  std::map<std::string, SlotState> slots;
  getInput("slot_states", slots);
  auto it = slots.find(slot_id);
  if (it != slots.end() && it->second != SlotState::Free) {
    std::string msg = "Slot " + slot_id + " is not free (state=" + toString(it->second) + ")";
    RCLCPP_ERROR(ctx_->node->get_logger(), "[ReserveJobSlot] %s", msg.c_str());
    setOutput("job_status", JobStatus::Failed);
    setOutput("failure_reason", msg);
    return BT::NodeStatus::FAILURE;
  }

  slots[slot_id] = SlotState::Reserved;
  setOutput("slot_states", slots);
  setOutput("job_status", JobStatus::Active);
  setOutput("failure_reason", std::string{});

  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    ctx_->slot_states[slot_id] = SlotState::Reserved;
    auto & ev = ctx_->getOrCreateJobEvidenceLocked(table_id);
    ev.slot_id = slot_id;
    ev.status = JobStatus::Active;
    ev.start_sim_s = ctx_->latest_sim_time_s;
  }

  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[ReserveJobSlot] Reserved slot %s for table %s (t=%.2fs)",
    slot_id.c_str(), table_id.c_str(), ctx_->nowSimSec());
  return BT::NodeStatus::SUCCESS;
}

// ======================== NavigateToPoseLeaf ========================

NavigateToPoseLeaf::NavigateToPoseLeaf(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
{
  client_ = rclcpp_action::create_client<NavigateToPose>(ctx_->node, "/navigate_to_pose");
}

BT::PortsList NavigateToPoseLeaf::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Target PoseStamped in map frame"),
    BT::InputPort<std::string>("leg_name", "nav", "Name of this navigation leg"),
    BT::InputPort<std::string>("table_id", "", "Table ID for evidence logging (empty for home)"),
    BT::InputPort<double>("timeout_sec", 120.0, "Goal timeout in simulation seconds"),
    BT::OutputPort<std::string>("failure_reason")
  };
}

BT::NodeStatus NavigateToPoseLeaf::onStart()
{
  geometry_msgs::msg::PoseStamped goal_pose;
  if (!getInput("goal", goal_pose)) {
    setOutput("failure_reason", std::string("NavigateToPoseLeaf missing goal port"));
    return BT::NodeStatus::FAILURE;
  }
  getInput("leg_name", leg_name_);
  getInput("table_id", table_id_);
  timeout_s_ = ctx_->config.nav_timeout_s;
  getInput("timeout_sec", timeout_s_);
  target_pose_ = pose2dFromStamped(goal_pose);
  start_sim_s_ = ctx_->nowSimSec();
  attempt_count_++;

  if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
    std::string msg = "Nav2 action server /navigate_to_pose unavailable for leg " + leg_name_;
    RCLCPP_ERROR(ctx_->node->get_logger(), "[NavigateToPose] %s", msg.c_str());
    setOutput("failure_reason", msg);
    recordLeg("server_unavailable", msg);
    return BT::NodeStatus::FAILURE;
  }

  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    active_goal_.reset();
    goal_accepted_ = false;
    goal_rejected_ = false;
    goal_done_ = false;
    result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  }

  goal_pose.header.frame_id = ctx_->config.map_frame;
  goal_pose.header.stamp = ctx_->node->now();

  NavigateToPose::Goal goal_msg;
  goal_msg.pose = goal_pose;

  auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  opts.goal_response_callback = [this](const GoalHandle::SharedPtr & gh) {
    std::lock_guard<std::mutex> lk(state_mutex_);
    if (!gh) {
      goal_rejected_ = true;
    } else {
      active_goal_ = gh;
      goal_accepted_ = true;
    }
  };
  opts.result_callback = [this](const GoalHandle::WrappedResult & res) {
    std::lock_guard<std::mutex> lk(state_mutex_);
    result_code_ = res.code;
    goal_done_ = true;
  };

  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[NavigateToPose:%s] Sending goal (%.2f, %.2f, yaw=%.2f) for table='%s' (attempt %d, timeout %.0fs)",
    leg_name_.c_str(), target_pose_.x, target_pose_.y, target_pose_.yaw,
    table_id_.c_str(), attempt_count_, timeout_s_);

  client_->async_send_goal(goal_msg, opts);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateToPoseLeaf::onRunning()
{
  if (ctx_->cancel_requested.load()) {
    cancelActiveGoal("mission_cancel_requested");
    setOutput("failure_reason", std::string("Mission canceled during " + leg_name_));
    return BT::NodeStatus::FAILURE;
  }

  const double elapsed = ctx_->nowSimSec() - start_sim_s_;
  if (elapsed > timeout_s_) {
    std::string msg = "Navigation timeout (" + std::to_string(timeout_s_) + "s) on leg " + leg_name_;
    RCLCPP_WARN(ctx_->node->get_logger(), "[NavigateToPose:%s] %s", leg_name_.c_str(), msg.c_str());
    cancelActiveGoal(msg);
    setOutput("failure_reason", msg);
    return BT::NodeStatus::FAILURE;
  }

  bool rejected = false;
  bool done = false;
  rclcpp_action::ResultCode code = rclcpp_action::ResultCode::UNKNOWN;
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    rejected = goal_rejected_;
    done = goal_done_;
    code = result_code_;
  }

  if (rejected) {
    std::string msg = "Goal rejected by /navigate_to_pose on leg " + leg_name_;
    RCLCPP_ERROR(ctx_->node->get_logger(), "[NavigateToPose:%s] %s", leg_name_.c_str(), msg.c_str());
    setOutput("failure_reason", msg);
    recordLeg("rejected", msg);
    return BT::NodeStatus::FAILURE;
  }

  if (!done) {
    return BT::NodeStatus::RUNNING;
  }

  if (code == rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_INFO(
      ctx_->node->get_logger(),
      "[NavigateToPose:%s] SUCCEEDED in %.2fs", leg_name_.c_str(), elapsed);
    recordLeg("succeeded", "");
    return BT::NodeStatus::SUCCESS;
  }

  std::string status_str = (code == rclcpp_action::ResultCode::CANCELED) ? "canceled" : "aborted";
  std::string msg = "Nav2 goal " + status_str + " on leg " + leg_name_;
  RCLCPP_WARN(ctx_->node->get_logger(), "[NavigateToPose:%s] %s (%.2fs)", leg_name_.c_str(), msg.c_str(), elapsed);
  ctx_->publishZeroCmdVel();
  setOutput("failure_reason", msg);
  recordLeg(status_str, msg);
  return BT::NodeStatus::FAILURE;
}

void NavigateToPoseLeaf::onHalted()
{
  RCLCPP_WARN(ctx_->node->get_logger(), "[NavigateToPose:%s] Halted — canceling active Nav2 goal", leg_name_.c_str());
  cancelActiveGoal("bt_halted");
}

void NavigateToPoseLeaf::cancelActiveGoal(const std::string & reason)
{
  GoalHandle::SharedPtr gh;
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    gh = active_goal_;
    active_goal_.reset();
  }
  if (gh) {
    try {
      auto fut = client_->async_cancel_goal(gh);
      fut.wait_for(std::chrono::seconds(2));
    } catch (...) {
    }
  }
  ctx_->publishZeroCmdVel();
  recordLeg("canceled", reason);
}

void NavigateToPoseLeaf::recordLeg(const std::string & result, const std::string & note)
{
  NavLegEvidence leg;
  leg.leg_name = leg_name_;
  leg.start_sim_s = start_sim_s_;
  leg.end_sim_s = ctx_->nowSimSec();
  leg.duration_s = std::max(0.0, leg.end_sim_s - leg.start_sim_s);
  leg.target_pose = target_pose_;
  leg.result = result;
  leg.attempts = attempt_count_;
  leg.note = note;

  std::lock_guard<std::mutex> lk(ctx_->mutex);
  if (!table_id_.empty()) {
    ctx_->getOrCreateJobEvidenceLocked(table_id_).nav_legs.push_back(leg);
  } else {
    ctx_->mission_nav_legs.push_back(leg);
  }
}

// ======================== VerifyStopped ========================

VerifyStopped::VerifyStopped(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList VerifyStopped::providedPorts()
{
  return {
    BT::InputPort<std::string>("table_id", "", "Table identifier"),
    BT::InputPort<std::string>("phase", "stop", "Mission phase label"),
    BT::InputPort<double>("max_lin_vel", 0.02, "Max linear speed m/s"),
    BT::InputPort<double>("max_ang_vel", 0.04, "Max angular speed rad/s"),
    BT::InputPort<double>("settle_sec", 0.4, "Stationary settle window s"),
    BT::InputPort<double>("timeout_sec", 8.0, "Timeout in simulation seconds"),
    BT::OutputPort<std::string>("failure_reason")
  };
}

BT::NodeStatus VerifyStopped::onStart()
{
  getInput("table_id", table_id_);
  getInput("phase", phase_);
  max_lin_ = ctx_->config.stop_lin_tol;
  max_ang_ = ctx_->config.stop_ang_tol;
  settle_s_ = ctx_->config.stop_settle_s;
  timeout_s_ = ctx_->config.stop_timeout_s;
  getInput("max_lin_vel", max_lin_);
  getInput("max_ang_vel", max_ang_);
  getInput("settle_sec", settle_s_);
  getInput("timeout_sec", timeout_s_);

  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    initial_odom_seq_ = ctx_->odom.seq;
    start_sim_s_ = ctx_->latest_sim_time_s;
  }
  still_since_s_ = -1.0;
  ctx_->publishZeroCmdVel();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus VerifyStopped::onRunning()
{
  OdomSnapshot snap;
  double now_s = 0.0;
  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    snap = ctx_->odom;
    now_s = ctx_->latest_sim_time_s;
  }

  if (snap.seq <= initial_odom_seq_ || !snap.valid) {
    if (now_s - start_sim_s_ > timeout_s_) {
      std::string msg = "VerifyStopped timeout: no fresh /odom sample in phase " + phase_;
      setOutput("failure_reason", msg);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  const bool is_still = (snap.lin_speed <= max_lin_) && (snap.ang_speed <= max_ang_);
  if (is_still) {
    if (still_since_s_ < 0.0) still_since_s_ = now_s;
    if (now_s - still_since_s_ >= settle_s_) {
      StopEvidence ev;
      ev.phase = phase_;
      ev.sim_time_s = now_s;
      ev.linear_speed = snap.lin_speed;
      ev.angular_speed = snap.ang_speed;
      ev.confirmed = true;
      {
        std::lock_guard<std::mutex> lk(ctx_->mutex);
        if (!table_id_.empty()) {
          ctx_->getOrCreateJobEvidenceLocked(table_id_).stop_events.push_back(ev);
          if (phase_ == "exit") {
            ctx_->getOrCreateJobEvidenceLocked(table_id_).exit_sim_s = now_s;
          }
        } else {
          ctx_->mission_stop_events.push_back(ev);
        }
      }
      RCLCPP_INFO(
        ctx_->node->get_logger(),
        "[VerifyStopped:%s] Confirmed stationary (v=%.4f m/s, w=%.4f rad/s)",
        phase_.c_str(), snap.lin_speed, snap.ang_speed);
      return BT::NodeStatus::SUCCESS;
    }
  } else {
    still_since_s_ = -1.0;
    ctx_->publishZeroCmdVel();
  }

  if (now_s - start_sim_s_ > timeout_s_) {
    std::string msg = "VerifyStopped timeout in phase " + phase_ +
      " (v=" + std::to_string(snap.lin_speed) + ", w=" + std::to_string(snap.ang_speed) + ")";
    RCLCPP_ERROR(ctx_->node->get_logger(), "[VerifyStopped:%s] %s", phase_.c_str(), msg.c_str());
    setOutput("failure_reason", msg);
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void VerifyStopped::onHalted()
{
  ctx_->publishZeroCmdVel();
}

// ======================== OperateLift ========================

OperateLift::OperateLift(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList OperateLift::providedPorts()
{
  return {
    BT::InputPort<std::string>("table_id", "", "Table identifier"),
    BT::InputPort<std::string>("phase", "lift", "Lift operation phase"),
    BT::InputPort<double>("target_height", 0.012, "Lift target in metres [0.01, 0.13]"),
    BT::InputPort<double>("tolerance", 0.018, "Lift position tolerance m"),
    BT::InputPort<double>("hold_sec", 0.5, "Confirmation hold duration s"),
    BT::InputPort<double>("timeout_sec", 12.0, "Lift timeout s"),
    BT::InputPort<PayloadState>("expected_payload_state", PayloadState::Empty, "Expected payload state after lift"),
    BT::OutputPort<PayloadState>("payload_state"),
    BT::OutputPort<std::string>("failure_reason")
  };
}

void OperateLift::publishCommand()
{
  std_msgs::msg::Float64 msg;
  msg.data = std::clamp(target_m_, 0.01, 0.13);
  ctx_->lift_pub->publish(msg);
}

BT::NodeStatus OperateLift::onStart()
{
  getInput("table_id", table_id_);
  getInput("phase", phase_);
  target_m_ = ctx_->config.lift_down_m;
  tolerance_m_ = ctx_->config.lift_tolerance_m;
  hold_s_ = ctx_->config.lift_hold_s;
  timeout_s_ = ctx_->config.lift_timeout_s;
  getInput("target_height", target_m_);
  getInput("tolerance", tolerance_m_);
  getInput("hold_sec", hold_s_);
  getInput("timeout_sec", timeout_s_);
  getInput("expected_payload_state", expected_state_);
  target_m_ = std::clamp(target_m_, 0.01, 0.13);

  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    initial_joint_seq_ = ctx_->lift.seq;
    initial_pos_m_ = ctx_->lift.valid ? ctx_->lift.position_m : -1.0;
    start_sim_s_ = ctx_->latest_sim_time_s;
  }
  in_tol_since_s_ = -1.0;

  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[OperateLift:%s] Commanding /lift/command=%.3fm (init=%.4fm, tol=%.3fm, expected=%s)",
    phase_.c_str(), target_m_, initial_pos_m_, tolerance_m_, toString(expected_state_).c_str());
  publishCommand();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus OperateLift::onRunning()
{
  publishCommand();

  LiftSnapshot snap;
  double now_s = 0.0;
  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    snap = ctx_->lift;
    now_s = ctx_->latest_sim_time_s;
  }

  const int fresh = (snap.seq > initial_joint_seq_) ? static_cast<int>(snap.seq - initial_joint_seq_) : 0;
  if (fresh > 0 && snap.valid) {
    const double err = std::abs(snap.position_m - target_m_);
    // Also accept slightly sagged raised lift (>= target - tolerance) or lowered (<= target + tolerance)
    const bool in_tol = (err <= tolerance_m_);
    if (in_tol) {
      if (in_tol_since_s_ < 0.0) in_tol_since_s_ = now_s;
      if (now_s - in_tol_since_s_ >= hold_s_) {
        LiftEvidence ev;
        ev.phase = phase_;
        ev.start_sim_s = start_sim_s_;
        ev.end_sim_s = now_s;
        ev.initial_pos_m = initial_pos_m_;
        ev.commanded_m = target_m_;
        ev.final_pos_m = snap.position_m;
        ev.fresh_samples = fresh;
        ev.confirmed = true;
        ev.note = "lift_joint feedback confirmed within tolerance";
        {
          std::lock_guard<std::mutex> lk(ctx_->mutex);
          ctx_->payload_state = expected_state_;
          if (!table_id_.empty()) {
            auto & jev = ctx_->getOrCreateJobEvidenceLocked(table_id_);
            jev.lift_events.push_back(ev);
            jev.last_payload_state = expected_state_;
            if (expected_state_ == PayloadState::Loaded) {
              jev.pickup_sim_s = now_s;
            } else if (expected_state_ == PayloadState::Empty) {
              jev.release_sim_s = now_s;
            }
          }
        }
        setOutput("payload_state", expected_state_);
        RCLCPP_INFO(
          ctx_->node->get_logger(),
          "[OperateLift:%s] CONFIRMED lift_joint=%.4fm (target=%.3fm, fresh=%d, state=%s)",
          phase_.c_str(), snap.position_m, target_m_, fresh, toString(expected_state_).c_str());
        return BT::NodeStatus::SUCCESS;
      }
    } else {
      in_tol_since_s_ = -1.0;
    }
  }

  if (now_s - start_sim_s_ > timeout_s_) {
    std::string msg = "OperateLift timeout in phase " + phase_ +
      " (target=" + std::to_string(target_m_) + ", actual=" + std::to_string(snap.position_m) +
      ", fresh=" + std::to_string(fresh) + ")";
    RCLCPP_ERROR(ctx_->node->get_logger(), "[OperateLift:%s] %s", phase_.c_str(), msg.c_str());
    LiftEvidence ev;
    ev.phase = phase_;
    ev.start_sim_s = start_sim_s_;
    ev.end_sim_s = now_s;
    ev.initial_pos_m = initial_pos_m_;
    ev.commanded_m = target_m_;
    ev.final_pos_m = snap.position_m;
    ev.fresh_samples = fresh;
    ev.confirmed = false;
    ev.note = msg;
    {
      std::lock_guard<std::mutex> lk(ctx_->mutex);
      ctx_->payload_state = PayloadState::Uncertain;
      if (!table_id_.empty()) {
        auto & jev = ctx_->getOrCreateJobEvidenceLocked(table_id_);
        jev.lift_events.push_back(ev);
        jev.last_payload_state = PayloadState::Uncertain;
      }
    }
    setOutput("payload_state", PayloadState::Uncertain);
    setOutput("failure_reason", msg);
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void OperateLift::onHalted()
{
  RCLCPP_WARN(ctx_->node->get_logger(), "[OperateLift:%s] Halted", phase_.c_str());
}

// ======================== UpdateFootprint ========================

UpdateFootprint::UpdateFootprint(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList UpdateFootprint::providedPorts()
{
  return {
    BT::InputPort<std::string>("table_id", "", "Table identifier"),
    BT::InputPort<std::string>("phase", "footprint", "Footprint switch phase"),
    BT::InputPort<std::string>("mode", "empty", "'empty' or 'loaded'"),
    BT::InputPort<double>("timeout_sec", 8.0, "Timeout in simulation seconds"),
    BT::OutputPort<std::string>("failure_reason")
  };
}

void UpdateFootprint::publishFootprints()
{
  auto poly = spec_.toPolygonMsg();
  ctx_->local_fp_pub->publish(poly);
  ctx_->global_fp_pub->publish(poly);
}

bool UpdateFootprint::matchesRequest(const FootprintSnapshot & snap) const
{
  if (!snap.valid || snap.num_points < 3) return false;
  // Published footprint may include 2 * footprint_padding (typically +0.02 m)
  const double ds = std::abs(snap.short_side - req_short_);
  const double dl = std::abs(snap.long_side - req_long_);
  return (ds <= tol_m_) && (dl <= tol_m_);
}

BT::NodeStatus UpdateFootprint::onStart()
{
  getInput("table_id", table_id_);
  getInput("phase", phase_);
  getInput("mode", mode_);
  timeout_s_ = ctx_->config.footprint_timeout_s;
  tol_m_ = ctx_->config.footprint_tol_m;
  getInput("timeout_sec", timeout_s_);

  spec_ = (mode_ == "loaded") ? ctx_->config.loaded_footprint : ctx_->config.empty_footprint;
  rectSides(spec_, req_short_, req_long_);
  local_ok_ = false;
  global_ok_ = false;

  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    init_local_seq_ = ctx_->local_pub_fp.seq;
    init_global_seq_ = ctx_->global_pub_fp.seq;
    start_sim_s_ = ctx_->latest_sim_time_s;
  }

  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[UpdateFootprint:%s] Applying '%s' footprint (short=%.2fm, long=%.2fm) to local+global costmaps",
    phase_.c_str(), mode_.c_str(), req_short_, req_long_);
  publishFootprints();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus UpdateFootprint::onRunning()
{
  publishFootprints();

  FootprintSnapshot lsnap, gsnap;
  double now_s = 0.0;
  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    lsnap = ctx_->local_pub_fp;
    gsnap = ctx_->global_pub_fp;
    now_s = ctx_->latest_sim_time_s;
  }

  if (lsnap.seq > init_local_seq_ && matchesRequest(lsnap)) local_ok_ = true;
  if (gsnap.seq > init_global_seq_ && matchesRequest(gsnap)) global_ok_ = true;

  if (local_ok_ && global_ok_) {
    FootprintEvidence ev;
    ev.phase = phase_;
    ev.mode = mode_;
    ev.start_sim_s = start_sim_s_;
    ev.end_sim_s = now_s;
    ev.req_width_x = req_short_;
    ev.req_width_y = req_long_;
    ev.local_pub_width_x = lsnap.short_side;
    ev.local_pub_width_y = lsnap.long_side;
    ev.global_pub_width_x = gsnap.short_side;
    ev.global_pub_width_y = gsnap.long_side;
    ev.local_confirmed = true;
    ev.global_confirmed = true;
    {
      std::lock_guard<std::mutex> lk(ctx_->mutex);
      if (!table_id_.empty()) {
        ctx_->getOrCreateJobEvidenceLocked(table_id_).footprint_events.push_back(ev);
      }
    }
    RCLCPP_INFO(
      ctx_->node->get_logger(),
      "[UpdateFootprint:%s] CONFIRMED '%s' on both costmaps: local=(%.2fx%.2f), global=(%.2fx%.2f)",
      phase_.c_str(), mode_.c_str(),
      lsnap.short_side, lsnap.long_side, gsnap.short_side, gsnap.long_side);
    return BT::NodeStatus::SUCCESS;
  }

  if (now_s - start_sim_s_ > timeout_s_) {
    std::string msg = "UpdateFootprint timeout for mode '" + mode_ + "' in phase " + phase_ +
      " (local_ok=" + std::to_string(local_ok_) + ", global_ok=" + std::to_string(global_ok_) +
      ", local=" + std::to_string(lsnap.short_side) + "x" + std::to_string(lsnap.long_side) +
      ", global=" + std::to_string(gsnap.short_side) + "x" + std::to_string(gsnap.long_side) + ")";
    RCLCPP_ERROR(ctx_->node->get_logger(), "[UpdateFootprint:%s] %s", phase_.c_str(), msg.c_str());
    setOutput("failure_reason", msg);
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void UpdateFootprint::onHalted()
{}

// ======================== CommitDelivery ========================

CommitDelivery::CommitDelivery(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList CommitDelivery::providedPorts()
{
  return {
    BT::InputPort<std::string>("table_id"),
    BT::InputPort<std::string>("slot_id"),
    BT::BidirectionalPort<std::set<std::string>>("completed_ids"),
    BT::BidirectionalPort<std::map<std::string, SlotState>>("slot_states"),
    BT::OutputPort<JobStatus>("job_status")
  };
}

BT::NodeStatus CommitDelivery::tick()
{
  std::string table_id, slot_id;
  getInput("table_id", table_id);
  getInput("slot_id", slot_id);

  std::set<std::string> completed;
  getInput("completed_ids", completed);
  completed.insert(table_id);
  setOutput("completed_ids", completed);

  std::map<std::string, SlotState> slots;
  getInput("slot_states", slots);
  slots[slot_id] = SlotState::Occupied;
  setOutput("slot_states", slots);
  setOutput("job_status", JobStatus::Completed);

  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    ctx_->completed_ids.insert(table_id);
    ctx_->slot_states[slot_id] = SlotState::Occupied;
    auto & ev = ctx_->getOrCreateJobEvidenceLocked(table_id);
    ev.status = JobStatus::Completed;
    ev.end_sim_s = ctx_->latest_sim_time_s;
  }

  if (!ctx_->run_dir.empty()) {
    ctx_->writeReportJson(ctx_->run_dir + "/mission_result.json");
  }

  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[CommitDelivery] Job COMPLETED: table=%s -> slot=%s (occupied). Total completed=%zu",
    table_id.c_str(), slot_id.c_str(), completed.size());
  return BT::NodeStatus::SUCCESS;
}

// ======================== RecordJobFailure ========================

RecordJobFailure::RecordJobFailure(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList RecordJobFailure::providedPorts()
{
  return {
    BT::InputPort<std::string>("table_id"),
    BT::InputPort<std::string>("slot_id"),
    BT::InputPort<std::string>("failure_reason", "transfer_failed", "Failure diagnostic message"),
    BT::BidirectionalPort<std::map<std::string, SlotState>>("slot_states"),
    BT::OutputPort<JobStatus>("job_status")
  };
}

BT::NodeStatus RecordJobFailure::tick()
{
  std::string table_id, slot_id, reason;
  getInput("table_id", table_id);
  getInput("slot_id", slot_id);
  getInput("failure_reason", reason);
  if (reason.empty()) reason = "transfer_subtree_failed";

  ctx_->publishZeroCmdVel();

  std::map<std::string, SlotState> slots;
  getInput("slot_states", slots);

  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    auto & ev = ctx_->getOrCreateJobEvidenceLocked(table_id);
    ev.status = JobStatus::Failed;
    ev.failure_reason = reason;
    ev.end_sim_s = ctx_->latest_sim_time_s;
    ctx_->failure_reason = "Job " + table_id + "->" + slot_id + ": " + reason;
    // Release reservation only if robot never released a table in the slot
    if (ev.release_sim_s <= 0.0 && ctx_->slot_states[slot_id] == SlotState::Reserved) {
      ctx_->slot_states[slot_id] = SlotState::Free;
      slots[slot_id] = SlotState::Free;
    } else if (ev.release_sim_s > 0.0) {
      ctx_->slot_states[slot_id] = SlotState::Occupied;
      slots[slot_id] = SlotState::Occupied;
    }
  }

  setOutput("slot_states", slots);
  setOutput("job_status", JobStatus::Failed);
  if (!ctx_->run_dir.empty()) {
    ctx_->writeReportJson(ctx_->run_dir + "/mission_result.json");
  }

  RCLCPP_ERROR(
    ctx_->node->get_logger(),
    "[RecordJobFailure] Job FAILED: table=%s slot=%s reason='%s'",
    table_id.c_str(), slot_id.c_str(), reason.c_str());
  return BT::NodeStatus::SUCCESS;
}

// ======================== RecordHomeReached ========================

RecordHomeReached::RecordHomeReached(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList RecordHomeReached::providedPorts()
{
  return {
    BT::InputPort<PayloadState>("payload_state", PayloadState::Empty, "Current payload state")
  };
}

BT::NodeStatus RecordHomeReached::tick()
{
  PayloadState ps = PayloadState::Empty;
  getInput("payload_state", ps);
  if (ps != PayloadState::Empty) {
    RCLCPP_ERROR(
      ctx_->node->get_logger(),
      "[RecordHomeReached] Robot reached home but payload_state=%s (expected empty)",
      toString(ps).c_str());
    return BT::NodeStatus::FAILURE;
  }
  {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    ctx_->home_reached = true;
    ctx_->mission_end_sim_s = ctx_->latest_sim_time_s;
    ctx_->mission_status = "completed";
  }
  if (!ctx_->run_dir.empty()) {
    ctx_->writeReportJson(ctx_->run_dir + "/mission_result.json");
  }
  RCLCPP_INFO(
    ctx_->node->get_logger(),
    "[RecordHomeReached] Mission COMPLETED! Empty robot stopped at home (t=%.2fs).",
    ctx_->nowSimSec());
  return BT::NodeStatus::SUCCESS;
}

// ======================== CheckPayloadState ========================

CheckPayloadState::CheckPayloadState(
  const std::string & name,
  const BT::NodeConfig & config,
  std::shared_ptr<MissionContext> ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx))
{}

BT::PortsList CheckPayloadState::providedPorts()
{
  return {
    BT::InputPort<PayloadState>("expected", PayloadState::Empty, "Expected payload state"),
    BT::InputPort<PayloadState>("actual", PayloadState::Empty, "Actual payload state")
  };
}

BT::NodeStatus CheckPayloadState::tick()
{
  PayloadState expected = PayloadState::Empty;
  PayloadState actual = PayloadState::Empty;
  getInput("expected", expected);
  if (!getInput("actual", actual)) {
    std::lock_guard<std::mutex> lk(ctx_->mutex);
    actual = ctx_->payload_state;
  }
  return (actual == expected) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ======================== Factory Registration ========================

void registerMissionNodes(
  BT::BehaviorTreeFactory & factory,
  std::shared_ptr<MissionContext> ctx)
{
  factory.registerNodeType<ValidateAndInitMission>("ValidateAndInitMission", ctx);
  factory.registerNodeType<ReserveJobSlot>("ReserveJobSlot", ctx);
  factory.registerNodeType<NavigateToPoseLeaf>("NavigateToPoseLeaf", ctx);
  factory.registerNodeType<VerifyStopped>("VerifyStopped", ctx);
  factory.registerNodeType<OperateLift>("OperateLift", ctx);
  factory.registerNodeType<UpdateFootprint>("UpdateFootprint", ctx);
  factory.registerNodeType<CommitDelivery>("CommitDelivery", ctx);
  factory.registerNodeType<RecordJobFailure>("RecordJobFailure", ctx);
  factory.registerNodeType<RecordHomeReached>("RecordHomeReached", ctx);
  factory.registerNodeType<CheckPayloadState>("CheckPayloadState", ctx);
}

}  // namespace trsa_lab3
