#pragma once

#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/condition_node.h>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "trsa_lab3/mission_types.hpp"

namespace trsa_lab3
{

class ValidateAndInitMission : public BT::SyncActionNode
{
public:
  ValidateAndInitMission(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<MissionContext> ctx_;
};

class ReserveJobSlot : public BT::SyncActionNode
{
public:
  ReserveJobSlot(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<MissionContext> ctx_;
};

class NavigateToPoseLeaf : public BT::StatefulActionNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  NavigateToPoseLeaf(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void cancelActiveGoal(const std::string & reason);
  void recordLeg(const std::string & result, const std::string & note);

  std::shared_ptr<MissionContext> ctx_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  std::mutex state_mutex_;
  GoalHandle::SharedPtr active_goal_;
  bool goal_accepted_{false};
  bool goal_rejected_{false};
  bool goal_done_{false};
  rclcpp_action::ResultCode result_code_{rclcpp_action::ResultCode::UNKNOWN};
  std::string table_id_;
  std::string leg_name_;
  Pose2D target_pose_;
  double start_sim_s_{0.0};
  double timeout_s_{120.0};
  int attempt_count_{0};
};

class VerifyStopped : public BT::StatefulActionNode
{
public:
  VerifyStopped(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::shared_ptr<MissionContext> ctx_;
  std::string table_id_;
  std::string phase_;
  uint64_t initial_odom_seq_{0};
  double start_sim_s_{0.0};
  double still_since_s_{-1.0};
  double max_lin_{0.02};
  double max_ang_{0.04};
  double settle_s_{0.4};
  double timeout_s_{8.0};
};

class OperateLift : public BT::StatefulActionNode
{
public:
  OperateLift(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void publishCommand();

  std::shared_ptr<MissionContext> ctx_;
  std::string table_id_;
  std::string phase_;
  double target_m_{0.012};
  double tolerance_m_{0.018};
  double hold_s_{0.5};
  double timeout_s_{12.0};
  PayloadState expected_state_{PayloadState::Empty};
  uint64_t initial_joint_seq_{0};
  double initial_pos_m_{0.0};
  double start_sim_s_{0.0};
  double in_tol_since_s_{-1.0};
};

class UpdateFootprint : public BT::StatefulActionNode
{
public:
  UpdateFootprint(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  void publishFootprints();
  bool matchesRequest(const FootprintSnapshot & snap) const;

  std::shared_ptr<MissionContext> ctx_;
  std::string table_id_;
  std::string phase_;
  std::string mode_;
  FootprintSpec spec_;
  double req_short_{0.0};
  double req_long_{0.0};
  double tol_m_{0.06};
  double timeout_s_{8.0};
  uint64_t init_local_seq_{0};
  uint64_t init_global_seq_{0};
  double start_sim_s_{0.0};
  bool local_ok_{false};
  bool global_ok_{false};
};

class CommitDelivery : public BT::SyncActionNode
{
public:
  CommitDelivery(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<MissionContext> ctx_;
};

class RecordJobFailure : public BT::SyncActionNode
{
public:
  RecordJobFailure(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<MissionContext> ctx_;
};

class RecordHomeReached : public BT::SyncActionNode
{
public:
  RecordHomeReached(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<MissionContext> ctx_;
};

class CheckPayloadState : public BT::ConditionNode
{
public:
  CheckPayloadState(
    const std::string & name,
    const BT::NodeConfig & config,
    std::shared_ptr<MissionContext> ctx);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<MissionContext> ctx_;
};

void registerMissionNodes(
  BT::BehaviorTreeFactory & factory,
  std::shared_ptr<MissionContext> ctx);

}  // namespace trsa_lab3
