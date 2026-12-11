#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <tuple>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_ros2/bt_topic_pub_node.hpp>
#include <behaviortree_ros2/bt_topic_sub_node.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <turtlesim/action/rotate_absolute.hpp>
#include <turtlesim/msg/pose.hpp>
#include <turtlesim/srv/set_pen.hpp>

using namespace BT;

struct SharedState
{
  std::optional<turtlesim::msg::Pose> pose;
  std::optional<std::tuple<int, int, int, int>> last_pen;
};

// 1. PRIORITAS 1: Emergency Stop Subscriber (/emergency_stop)
class CheckEmergencyStop : public RosTopicSubNode<std_msgs::msg::Bool>
{
public:
  CheckEmergencyStop(const std::string& name, const NodeConfig& conf,
                     const RosNodeParams& params)
    : RosTopicSubNode<std_msgs::msg::Bool>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({});
  }

  NodeStatus onTick(const std::shared_ptr<std_msgs::msg::Bool>& last_msg) override
  {
    if (last_msg) {
      emergency_active_ = last_msg->data;
    }
    return emergency_active_ ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }

private:
  bool emergency_active_ = false;
};

// 2. PRIORITAS 2: Battery Level Subscriber (/battery_level)
class CheckBatteryLow : public RosTopicSubNode<std_msgs::msg::Float32>
{
public:
  CheckBatteryLow(const std::string& name, const NodeConfig& conf,
                  const RosNodeParams& params)
    : RosTopicSubNode<std_msgs::msg::Float32>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<float>("threshold", 20.0f, "Critical battery threshold"),
    });
  }

  NodeStatus onTick(const std::shared_ptr<std_msgs::msg::Float32>& last_msg) override
  {
    if (last_msg) {
      battery_level_ = last_msg->data;
    }
    float threshold = 20.0f;
    getInput("threshold", threshold);
    return (battery_level_ <= threshold) ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }

private:
  float battery_level_ = 100.0f;
};

// 3. CheckAtHome & Compute {home_theta} (/turtle1/pose)
class CheckAtHome : public RosTopicSubNode<turtlesim::msg::Pose>
{
public:
  CheckAtHome(const std::string& name, const NodeConfig& conf,
              const RosNodeParams& params)
    : RosTopicSubNode<turtlesim::msg::Pose>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<double>("target_x", 5.5, "Home X"),
      InputPort<double>("target_y", 5.5, "Home Y"),
      InputPort<double>("tolerance", 0.5, "Arrival radius"),
      OutputPort<double>("home_theta", "Heading toward home (rad)"),
    });
  }

  NodeStatus onTick(const std::shared_ptr<turtlesim::msg::Pose>& last_msg) override
  {
    if (last_msg) {
      cached_pose_ = *last_msg;
    }
    if (!cached_pose_.has_value()) {
      setOutput("home_theta", 0.0);
      return NodeStatus::FAILURE;
    }

    double tx = 5.5, ty = 5.5, tol = 0.5;
    getInput("target_x", tx);
    getInput("target_y", ty);
    getInput("tolerance", tol);

    const auto& p = cached_pose_.value();
    const double dx = tx - p.x;
    const double dy = ty - p.y;
    const double dist = std::hypot(dx, dy);
    const double heading = std::atan2(dy, dx);

    setOutput("home_theta", heading);
    return (dist < tol) ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }

private:
  std::optional<turtlesim::msg::Pose> cached_pose_;
};

// 4. DriveToHome (StatefulActionNode agar mendukung onHalted saat preempt)
class DriveToHome : public StatefulActionNode
{
public:
  DriveToHome(const std::string& name, const NodeConfig& conf,
              rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub,
              std::shared_ptr<SharedState> state)
    : StatefulActionNode(name, conf), cmd_pub_(cmd_pub), state_(state)
  {}

  static PortsList providedPorts()
  {
    return {
      InputPort<double>("target_x", 5.5, "Home X"),
      InputPort<double>("target_y", 5.5, "Home Y"),
      InputPort<double>("tolerance", 0.5, "Arrival radius"),
      InputPort<double>("speed", 2.0, "RTH linear velocity"),
    };
  }

  NodeStatus onStart() override
  {
    return onRunning();
  }

  NodeStatus onRunning() override
  {
    if (!state_->pose.has_value()) {
      return NodeStatus::RUNNING;
    }

    double tx = 5.5, ty = 5.5, tol = 0.5, speed = 2.0;
    getInput("target_x", tx);
    getInput("target_y", ty);
    getInput("tolerance", tol);
    getInput("speed", speed);

    const auto& p = state_->pose.value();
    const double dx = tx - p.x;
    const double dy = ty - p.y;
    const double dist = std::hypot(dx, dy);

    geometry_msgs::msg::Twist cmd;
    if (dist < tol) {
      cmd_pub_->publish(cmd);
      return NodeStatus::SUCCESS;
    }

    const double desired_theta = std::atan2(dy, dx);
    const double err_theta = std::atan2(
      std::sin(desired_theta - p.theta),
      std::cos(desired_theta - p.theta));

    cmd.linear.x = speed;
    cmd.angular.z = 2.5 * err_theta;
    cmd_pub_->publish(cmd);
    return NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  std::shared_ptr<SharedState> state_;
};

// 5. PRIORITAS 3: CheckInsideBounds (/turtle1/pose)
class CheckInsideBounds : public RosTopicSubNode<turtlesim::msg::Pose>
{
public:
  CheckInsideBounds(const std::string& name, const NodeConfig& conf,
                    const RosNodeParams& params)
    : RosTopicSubNode<turtlesim::msg::Pose>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<double>("margin", 2.0, "Distance kept away from arena walls"),
      OutputPort<double>("escape_theta", "Heading back toward center (rad)"),
    });
  }

  NodeStatus onTick(const std::shared_ptr<turtlesim::msg::Pose>& last_msg) override
  {
    if (last_msg) {
      cached_pose_ = *last_msg;
    }
    if (!cached_pose_.has_value()) {
      return NodeStatus::SUCCESS;
    }

    double margin = 2.0;
    getInput("margin", margin);

    constexpr double kPi = 3.14159265358979323846;
    const auto& p = cached_pose_.value();
    const double min_xy = margin;
    const double max_xy = 11.08 - margin;
    const double dx = std::cos(p.theta);
    const double dy = std::sin(p.theta);

    if (p.x > max_xy + 0.5 && dx > -0.5) {
      setOutput("escape_theta", kPi);
      return NodeStatus::FAILURE;
    }
    if (p.x < min_xy - 0.5 && dx < 0.5) {
      setOutput("escape_theta", 0.0);
      return NodeStatus::FAILURE;
    }
    if (p.y > max_xy + 0.5 && dy > -0.5) {
      setOutput("escape_theta", -kPi / 2.0);
      return NodeStatus::FAILURE;
    }
    if (p.y < min_xy - 0.5 && dy < 0.5) {
      setOutput("escape_theta", kPi / 2.0);
      return NodeStatus::FAILURE;
    }

    if (p.x >= max_xy && dx > 0.1) {
      setOutput("escape_theta", (p.y >= max_xy) ? kPi : (kPi / 2.0));
      return NodeStatus::FAILURE;
    }
    if (p.y >= max_xy && dy > 0.1) {
      setOutput("escape_theta", (p.x <= min_xy) ? (-kPi / 2.0) : kPi);
      return NodeStatus::FAILURE;
    }
    if (p.x <= min_xy && dx < -0.1) {
      setOutput("escape_theta", (p.y <= min_xy) ? 0.0 : (-kPi / 2.0));
      return NodeStatus::FAILURE;
    }
    if (p.y <= min_xy && dy < -0.1) {
      setOutput("escape_theta", (p.x >= max_xy) ? (kPi / 2.0) : 0.0);
      return NodeStatus::FAILURE;
    }

    return NodeStatus::SUCCESS;
  }

private:
  std::optional<turtlesim::msg::Pose> cached_pose_;
};

// 6. DriveForward Publisher (/turtle1/cmd_vel)
class DriveForward : public RosTopicPubNode<geometry_msgs::msg::Twist>
{
public:
  DriveForward(const std::string& name, const NodeConfig& conf,
               const RosNodeParams& params)
    : RosTopicPubNode<geometry_msgs::msg::Twist>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<double>("speed", 2.0, "Forward linear velocity"),
    });
  }

  bool setMessage(geometry_msgs::msg::Twist& msg) override
  {
    getInput("speed", msg.linear.x);
    msg.angular.z = 0.0;
    return true;
  }
};

// 7. SetPenColor Service Client (/turtle1/set_pen) dengan State Caching
class SetPenColor : public SyncActionNode
{
public:
  SetPenColor(const std::string& name, const NodeConfig& conf,
              rclcpp::Node::SharedPtr node,
              std::shared_ptr<SharedState> state)
    : SyncActionNode(name, conf), state_(state)
  {
    client_ = node->create_client<turtlesim::srv::SetPen>("/turtle1/set_pen");
  }

  static PortsList providedPorts()
  {
    return {
      InputPort<int>("r", 0, "Red (0-255)"),
      InputPort<int>("g", 255, "Green (0-255)"),
      InputPort<int>("b", 0, "Blue (0-255)"),
      InputPort<int>("width", 3, "Line width"),
    };
  }

  NodeStatus tick() override
  {
    int r = 0, g = 255, b = 0, width = 3;
    getInput("r", r);
    getInput("g", g);
    getInput("b", b);
    getInput("width", width);

    const auto desired = std::make_tuple(r, g, b, width);
    if (state_->last_pen.has_value() && state_->last_pen.value() == desired) {
      return NodeStatus::SUCCESS;
    }

    if (client_->service_is_ready()) {
      auto req = std::make_shared<turtlesim::srv::SetPen::Request>();
      req->r = static_cast<uint8_t>(r);
      req->g = static_cast<uint8_t>(g);
      req->b = static_cast<uint8_t>(b);
      req->width = static_cast<uint8_t>(width);
      req->off = 0;
      client_->async_send_request(req);
      state_->last_pen = desired;
    }
    return NodeStatus::SUCCESS;
  }

private:
  rclcpp::Client<turtlesim::srv::SetPen>::SharedPtr client_;
  std::shared_ptr<SharedState> state_;
};

// 8. RotateTurtle Action Client (/turtle1/rotate_absolute)
class RotateTurtle : public RosActionNode<turtlesim::action::RotateAbsolute>
{
public:
  using RosActionNode<turtlesim::action::RotateAbsolute>::onFailure;

  RotateTurtle(const std::string& name, const NodeConfig& conf,
               const RosNodeParams& params)
    : RosActionNode<turtlesim::action::RotateAbsolute>(name, conf, params)
  {}

  static PortsList providedPorts()
  {
    return providedBasicPorts({
      InputPort<double>("theta", "Target absolute heading in radians"),
    });
  }

  bool setGoal(Goal& goal) override
  {
    double theta = 0.0;
    if (!getInput("theta", theta)) {
      return false;
    }
    goal.theta = static_cast<float>(theta);
    return true;
  }

  NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
  {
    RCLCPP_DEBUG(logger(), "Remaining rotation: %.2f rad", feedback->remaining);
    return NodeStatus::RUNNING;
  }

  NodeStatus onResultReceived(const WrappedResult& wr) override
  {
    return (wr.code == rclcpp_action::ResultCode::SUCCEEDED)
             ? NodeStatus::SUCCESS
             : NodeStatus::FAILURE;
  }

  NodeStatus onFailure(ActionNodeErrorCode error) override
  {
    RCLCPP_WARN(logger(), "RotateTurtle interrupted/failed: %s", toStr(error));
    return NodeStatus::FAILURE;
  }
};

// MAIN
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("auv_mission_bt");
  auto shared_state = std::make_shared<SharedState>();

  auto cmd_pub = node->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
  auto pose_sub = node->create_subscription<turtlesim::msg::Pose>(
    "/turtle1/pose", 10,
    [shared_state](const turtlesim::msg::Pose::SharedPtr msg) {
      shared_state->pose = *msg;
    });

  BehaviorTreeFactory factory;

  RosNodeParams estop_params{node, "/emergency_stop"};
  factory.registerNodeType<CheckEmergencyStop>("CheckEmergencyStop", estop_params);

  RosNodeParams batt_params{node, "/battery_level"};
  factory.registerNodeType<CheckBatteryLow>("CheckBatteryLow", batt_params);

  RosNodeParams pose_params{node, "/turtle1/pose"};
  factory.registerNodeType<CheckAtHome>("CheckAtHome", pose_params);
  factory.registerNodeType<CheckInsideBounds>("CheckInsideBounds", pose_params);

  factory.registerNodeType<DriveToHome>("DriveToHome", cmd_pub, shared_state);

  RosNodeParams vel_params{node, "/turtle1/cmd_vel"};
  factory.registerNodeType<DriveForward>("DriveForward", vel_params);

  factory.registerNodeType<SetPenColor>("SetPenColor", node, shared_state);

  RosNodeParams rot_params{node, "/turtle1/rotate_absolute"};
  factory.registerNodeType<RotateTurtle>("RotateTurtle", rot_params);

  const std::string pkg_dir =
    ament_index_cpp::get_package_share_directory("auv_mission_bt");
  auto tree = factory.createTreeFromFile(pkg_dir + "/trees/auv_mission.xml");

  Groot2Publisher groot_pub(tree, 1667);

  RCLCPP_INFO(node->get_logger(), "Starting AUV Safe Patrol & RTH Behavior Tree...");
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    tree.tickOnce();
    tree.sleep(std::chrono::milliseconds(10));
  }

  rclcpp::shutdown();
  return 0;
}