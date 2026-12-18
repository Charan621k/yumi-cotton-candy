// Cotton-candy demo for the ABB YuMi (IRB 14000) with MoveIt 2 (ROS 2 Jazzy).
//
// Sequential, one arm at a time:
//   RIGHT arm: pick the sugar cup -> pour over the spinner head -> put the cup back -> ready
//   LEFT  arm: pick a stick from the holder -> dip it into the bowl -> spin it (wrist roll)
//              while the floss grows -> lift out -> hand it to the customer -> ready
//
// Physics is NOT simulated: sugar is a cup with a scripted pour, floss is a sphere attached
// to the stick that grows after every wrist sweep. Everything else (IK, collision-free
// planning, attached-object checking, trajectory execution on ros2_control) is real MoveIt.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
// Newer Jazzy binaries ship .hpp headers (the .h ones still work but warn).
#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#endif
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "yumi_candy_task/scene_generated.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using namespace std::chrono_literals;

namespace candy
{

static geometry_msgs::msg::Pose toPose(const PoseSpec& p)
{
  geometry_msgs::msg::Pose out;
  out.position.x = p.x;
  out.position.y = p.y;
  out.position.z = p.z;
  out.orientation.x = p.qx;
  out.orientation.y = p.qy;
  out.orientation.z = p.qz;
  out.orientation.w = p.qw;
  return out;
}

static geometry_msgs::msg::Quaternion yawQuat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

// Give up (with a clear error) if move_group is not reachable, instead of waiting forever.
static const rclcpp::Duration kServerWait = rclcpp::Duration::from_seconds(15.0);

class CandyTask
{
public:
  explicit CandyTask(const rclcpp::Node::SharedPtr& node)
    : node_(node)
    , log_(node->get_logger())
    , left_(node, "left_arm", nullptr, kServerWait)
    , right_(node, "right_arm", nullptr, kServerWait)
    , left_hand_(node, "left_gripper", nullptr, kServerWait)
    , right_hand_(node, "right_gripper", nullptr, kServerWait)
  {
    speed_ = param("speed", 0.4);
    spin_sweeps_ = static_cast<int>(param("spin_sweeps", 6.0));
    pour_seconds_ = param("pour_seconds", 2.5);

    for (auto* g : { &left_, &right_, &left_hand_, &right_hand_ })
    {
      g->setPoseReferenceFrame("world");
      g->setPlanningTime(5.0);
      g->setNumPlanningAttempts(5);
      g->setMaxVelocityScalingFactor(speed_);
      g->setMaxAccelerationScalingFactor(speed_);
    }
    left_.setEndEffectorLink("gripper_l_tcp");
    right_.setEndEffectorLink("gripper_r_tcp");

    markers_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("candy_markers", rclcpp::QoS(10).transient_local());
  }

  bool run()
  {
    status("Setting up the stand");
    // Clear any objects left from a previous run FIRST, so the robot (which may still stand where the
    // last run stopped) is collision-free; go to ready; only then build the scene.
    clearScene();
    if (!openGripper(right_hand_) || !openGripper(left_hand_))
      return fail("could not open the grippers");
    if (!named(right_, "ready") || !named(left_, "ready"))
      return fail("could not reach the ready pose");
    addScene();

    // ------------------------------------------------------------------ RIGHT ARM: sugar
    status("Right arm: fetching sugar");
    if (!poseMove(right_, R_PREGRASP, "sugar pre-grasp"))
      return fail("sugar pre-grasp");
    if (!linearMove(right_, R_GRASP, "approach cup"))
      return fail("approach cup");
    // Attach first: the fingers are touch links of the attached cup, so closing onto it is not a collision.
    right_.attachObject("sugar_cup", "gripper_r_tcp", rightTouchLinks());
    waitForScene();
    if (!setGripper(right_hand_, "gripper_r_joint", kGripCup))
      return fail("close on cup");
    if (!linearMove(right_, R_LIFT, "lift cup"))
      return fail("lift cup");
    if (!poseMove(right_, R_OVER, "move over spinner head"))
      return fail("over spinner head");

    status("Right arm: pouring sugar");
    const auto before_pour = right_.getCurrentJointValues();
    if (!rollWrist(right_, "yumi_joint_6_r", 2.1, "pour"))
      return fail("pour");
    sugarStream(true);
    std::this_thread::sleep_for(std::chrono::duration<double>(pour_seconds_));
    sugarStream(false);
    right_.setStartStateToCurrentState();
    right_.setJointValueTarget(before_pour);
    if (!execPlan(right_, "un-tilt cup"))
      return fail("un-tilt cup");

    status("Right arm: returning the cup");
    if (!poseMove(right_, R_LIFT, "back over cup spot"))
      return fail("back over cup spot");
    if (!linearMove(right_, R_GRASP, "lower cup"))
      return fail("lower cup");
    if (!openGripper(right_hand_))
      return fail("release cup");
    right_.detachObject("sugar_cup");
    if (!linearMove(right_, R_PREGRASP, "retreat from cup"))
      return fail("retreat from cup");
    if (!named(right_, "ready"))
      return fail("right ready");

    // ------------------------------------------------------------------ LEFT ARM: stick + floss
    status("Left arm: taking a stick");
    if (!poseMove(left_, L_PREGRASP, "stick pre-grasp"))
      return fail("stick pre-grasp");
    if (!linearMove(left_, L_GRASP, "approach stick"))
      return fail("approach stick");
    left_.attachObject("stick", "gripper_l_tcp", leftTouchLinks());
    waitForScene();
    if (!setGripper(left_hand_, "gripper_l_joint", kGripStick))
      return fail("close on stick");
    if (!linearMove(left_, L_LIFT, "pull stick out of holder"))
      return fail("pull stick out");

    status("Left arm: dipping into the bowl");
    // Free-space move to a point above the bowl on the stick axis, then straight down the axis,
    // so the stick never sweeps across the rim.
    if (!poseMove(left_, L_ABOVE, "above the bowl"))
      return fail("above the bowl");
    if (!linearMove(left_, L_SPIN, "into the bowl"))
      return fail("into the bowl");

    // Replace the plain stick by a composite "cotton_candy" (stick + floss sphere) and grow it.
    left_.detachObject("stick");
    psi_.removeCollisionObjects({ "stick" });
    waitForScene();
    double radius = 0.015;
    attachCandy(radius);

    status("Left arm: spinning, floss is collecting");
    const double step = (kFlossMaxRadius - radius) / std::max(1, spin_sweeps_);
    for (int i = 0; i < spin_sweeps_; ++i)
    {
      if (!sweepWrist(left_, "yumi_joint_6_l", i % 2 == 0))
        return fail("spin sweep");
      radius += step;
      attachCandy(radius);
    }

    status("Left arm: lifting the cotton candy out");
    {
      // straight back along the stick axis, out of the bowl
      auto p = left_.getCurrentPose("gripper_l_tcp").pose;
      const double qx = p.orientation.x, qy = p.orientation.y, qz = p.orientation.z, qw = p.orientation.w;
      // third column of the rotation matrix = TCP z axis in world
      const double zx = 2 * (qx * qz + qw * qy), zy = 2 * (qy * qz - qw * qx), zz = 1 - 2 * (qx * qx + qy * qy);
      const double d = kExitDistance;  // from gen_scene.py: lifts the full-size floss clear of the rim
      PoseSpec out{ p.position.x - d * zx, p.position.y - d * zy, p.position.z - d * zz, qx, qy, qz, qw };
      if (!linearMove(left_, out, "out of the bowl"))
        return fail("out of the bowl");
    }

    status("Left arm: serving");
    if (!poseMove(left_, L_SERVE, "serve"))
      return fail("serve");
    if (!openGripper(left_hand_))
      return fail("release stick");
    left_.detachObject("cotton_candy");
    status("Enjoy your cotton candy!");
    std::this_thread::sleep_for(2s);
    psi_.removeCollisionObjects({ "cotton_candy" });
    flossMarker(0.0);
    waitForScene();

    if (!named(left_, "ready"))
      return fail("left ready");
    status("Done");
    RCLCPP_INFO(log_, "Cotton candy served.");
    return true;
  }

private:
  // Works whether or not the value was passed in from the launch file (overrides are auto-declared).
  double param(const std::string& name, double fallback)
  {
    if (!node_->has_parameter(name))
      node_->declare_parameter(name, fallback);
    const auto p = node_->get_parameter(name);
    return p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? static_cast<double>(p.as_int()) : p.as_double();
  }

  // ------------------------------------------------------------------ motion helpers
  bool execPlan(MoveGroupInterface& g, const std::string& what)
  {
    for (int attempt = 1; attempt <= 3; ++attempt)
    {
      MoveGroupInterface::Plan plan;
      if (g.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS)
      {
        if (g.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS)
          return true;
        RCLCPP_WARN(log_, "[%s] execution failed (attempt %d)", what.c_str(), attempt);
      }
      else
      {
        RCLCPP_WARN(log_, "[%s] planning failed (attempt %d)", what.c_str(), attempt);
      }
    }
    return false;
  }

  bool named(MoveGroupInterface& g, const std::string& state)
  {
    g.setStartStateToCurrentState();
    g.setNamedTarget(state);
    return execPlan(g, g.getName() + " -> " + state);
  }

  bool poseMove(MoveGroupInterface& g, const PoseSpec& spec, const std::string& what)
  {
    RCLCPP_INFO(log_, "%s: %s", g.getName().c_str(), what.c_str());
    g.setStartStateToCurrentState();
    g.setPoseTarget(toPose(spec));
    return execPlan(g, what);
  }

  // Straight-line TCP motion; falls back to a free-space plan if the line is blocked.
  bool linearMove(MoveGroupInterface& g, const PoseSpec& spec, const std::string& what)
  {
    RCLCPP_INFO(log_, "%s: %s (linear)", g.getName().c_str(), what.c_str());
    g.setStartStateToCurrentState();
    std::vector<geometry_msgs::msg::Pose> waypoints{ toPose(spec) };
    moveit_msgs::msg::RobotTrajectory traj;
    const double fraction = g.computeCartesianPath(waypoints, 0.005, traj);
    if (fraction > 0.98 && g.execute(traj) == moveit::core::MoveItErrorCode::SUCCESS)
      return true;
    RCLCPP_WARN(log_, "[%s] only %.0f%% of the straight line is feasible, planning freely instead", what.c_str(),
                fraction * 100.0);
    return poseMove(g, spec, what);
  }

  bool setGripper(MoveGroupInterface& hand, const std::string& joint, double value)
  {
    hand.setStartStateToCurrentState();
    hand.setJointValueTarget(std::map<std::string, double>{ { joint, value } });
    return execPlan(hand, hand.getName() + " -> " + std::to_string(value));
  }

  bool openGripper(MoveGroupInterface& hand)
  {
    return setGripper(hand, hand.getName() == "left_gripper" ? "gripper_l_joint" : "gripper_r_joint", kGripOpen);
  }

  // Rotate only the last wrist joint by `delta` (sign flipped if it would leave the limits).
  bool rollWrist(MoveGroupInterface& g, const std::string& joint, double delta, const std::string& what)
  {
    g.setStartStateToCurrentState();
    auto state = g.getCurrentState(2.0);
    if (!state)
      return false;
    const auto* jm = state->getJointModel(joint);
    const auto& b = jm->getVariableBounds()[0];
    const double q = state->getVariablePosition(joint);
    double target = q + delta;
    if (target > b.max_position_ - 0.1 || target < b.min_position_ + 0.1)
      target = q - delta;
    std::vector<double> joints;
    state->copyJointGroupPositions(g.getName(), joints);
    const auto& names = state->getJointModelGroup(g.getName())->getVariableNames();
    const auto idx = std::find(names.begin(), names.end(), joint) - names.begin();
    joints[idx] = target;
    g.setJointValueTarget(joints);
    return execPlan(g, what);
  }

  // One full wrist sweep from one end of the joint range to the other (~440 deg on YuMi).
  bool sweepWrist(MoveGroupInterface& g, const std::string& joint, bool to_max)
  {
    auto state = g.getCurrentState(2.0);
    if (!state)
      return false;
    const auto& b = state->getJointModel(joint)->getVariableBounds()[0];
    const double target = to_max ? b.max_position_ - 0.15 : b.min_position_ + 0.15;
    const double q = state->getVariablePosition(joint);
    return rollWrist(g, joint, target - q, "spin sweep");
  }

  std::vector<std::string> leftTouchLinks() const
  {
    return { "gripper_l_base", "gripper_l_finger_l", "gripper_l_finger_r", "yumi_link_7_l" };
  }
  std::vector<std::string> rightTouchLinks() const
  {
    return { "gripper_r_base", "gripper_r_finger_l", "gripper_r_finger_r", "yumi_link_7_r" };
  }

  // ------------------------------------------------------------------ scene helpers
  void clearScene()
  {
    // Clean up anything left from a previous run.
    for (const auto& id : { "sugar_cup", "stick", "cotton_candy" })
    {
      moveit_msgs::msg::AttachedCollisionObject aco;
      aco.object.id = id;
      aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      psi_.applyAttachedCollisionObject(aco);
    }
    std::vector<std::string> ids{ "cotton_candy" };
    for (const auto& o : kSceneObjects)
      ids.push_back(o.id);
    psi_.removeCollisionObjects(ids);
    waitForScene();
    flossMarker(0.0);
    sugarStream(false);
  }

  void addScene()
  {
    std::vector<moveit_msgs::msg::CollisionObject> objs;
    for (const auto& o : kSceneObjects)
    {
      moveit_msgs::msg::CollisionObject co;
      co.id = o.id;
      co.header.frame_id = "world";
      shape_msgs::msg::SolidPrimitive prim;
      if (o.is_box)
      {
        prim.type = shape_msgs::msg::SolidPrimitive::BOX;
        prim.dimensions = { o.dims[0], o.dims[1], o.dims[2] };
      }
      else
      {
        prim.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
        prim.dimensions = { o.dims[0], o.dims[1] };  // height, radius
      }
      geometry_msgs::msg::Pose pose;
      pose.position.x = o.pos[0];
      pose.position.y = o.pos[1];
      pose.position.z = o.pos[2];
      pose.orientation = yawQuat(o.yaw);
      co.primitives.push_back(prim);
      co.primitive_poses.push_back(pose);
      co.operation = moveit_msgs::msg::CollisionObject::ADD;
      objs.push_back(co);
    }
    psi_.applyCollisionObjects(objs);
    waitForScene();
    flossMarker(0.0);
    sugarStream(false);
  }

  // Composite attached object: stick + floss sphere, both on the TCP z axis.
  void attachCandy(double floss_radius)
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = "gripper_l_tcp";
    aco.touch_links = leftTouchLinks();
    auto& co = aco.object;
    co.id = "cotton_candy";
    co.header.frame_id = "gripper_l_tcp";
    co.operation = moveit_msgs::msg::CollisionObject::ADD;

    shape_msgs::msg::SolidPrimitive stick;
    stick.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    stick.dimensions = { kStickLength, kStickRadius };
    geometry_msgs::msg::Pose stick_pose;
    stick_pose.orientation.w = 1.0;
    stick_pose.position.z = kStickBeyondTcp - kStickLength / 2.0;  // stick runs from -0.02 to +0.23 m
    co.primitives.push_back(stick);
    co.primitive_poses.push_back(stick_pose);

    shape_msgs::msg::SolidPrimitive floss;
    floss.type = shape_msgs::msg::SolidPrimitive::SPHERE;
    floss.dimensions = { floss_radius };
    geometry_msgs::msg::Pose floss_pose;
    floss_pose.orientation.w = 1.0;
    floss_pose.position.z = kFlossCentre;
    co.primitives.push_back(floss);
    co.primitive_poses.push_back(floss_pose);

    psi_.applyAttachedCollisionObject(aco);
    waitForScene();
    flossMarker(floss_radius);
  }

  void waitForScene()
  {
    std::this_thread::sleep_for(300ms);
  }

  // ------------------------------------------------------------------ visuals
  void status(const std::string& text)
  {
    RCLCPP_INFO(log_, "=== %s ===", text.c_str());
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = node_->now();
    m.ns = "candy";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = 0.1;
    m.pose.position.z = 0.8;
    m.pose.orientation.w = 1.0;
    m.scale.z = 0.05;
    m.color.r = m.color.g = m.color.b = m.color.a = 1.0f;
    m.text = text;
    publish(m);
  }

  void flossMarker(double radius)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "gripper_l_tcp";
    m.ns = "candy";
    m.id = 1;
    m.frame_locked = true;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = radius > 0 ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    m.pose.position.z = kFlossCentre;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 2.0 * radius + 0.004;  // slightly larger than the collision sphere
    m.color.r = 1.0f;
    m.color.g = 0.55f;
    m.color.b = 0.8f;
    m.color.a = 0.85f;
    publish(m);
  }

  void sugarStream(bool on)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "world";
    m.ns = "candy";
    m.id = 2;
    m.type = visualization_msgs::msg::Marker::CYLINDER;
    m.action = on ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    const auto& head = std::find_if(kSceneObjects.begin(), kSceneObjects.end(),
                                    [](const ObjSpec& o) { return o.id == "spinner_head"; });
    const double top = head->pos[2] + head->dims[0] / 2.0;
    const double bottom_of_cup = R_OVER.z - 0.03;
    m.pose.position.x = head->pos[0];
    m.pose.position.y = head->pos[1];
    m.pose.position.z = (top + bottom_of_cup) / 2.0;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = 0.006;
    m.scale.z = bottom_of_cup - top;
    m.color.r = m.color.g = m.color.b = 0.95f;
    m.color.a = 0.9f;
    publish(m);
  }

  void publish(const visualization_msgs::msg::Marker& m)
  {
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(m);
    markers_->publish(arr);
  }

  bool fail(const std::string& step)
  {
    status("FAILED: " + step);
    RCLCPP_ERROR(log_, "Task stopped at step: %s", step.c_str());
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  MoveGroupInterface left_, right_, left_hand_, right_hand_;
  PlanningSceneInterface psi_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  double speed_{ 0.4 };
  int spin_sweeps_{ 6 };
  double pour_seconds_{ 2.5 };
};

}  // namespace candy

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("candy_task", opts);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() { exec.spin(); });

  bool ok = false;
  try
  {
    candy::CandyTask task(node);
    ok = task.run();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(node->get_logger(),
                 "%s\n-> Is demo.launch.py running and showing 'You can start planning now!'? "
                 "Check with: ros2 action list | grep move_action",
                 e.what());
  }

  exec.cancel();
  spinner.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
