// mission_executor: runs a list of named stations through Nav2's NavigateToPose action.
//
//   ros2 run amr_nav mission_executor --ros-args -p use_sim_time:=true
//   ros2 topic pub --once /mission std_msgs/msg/String "{data: 'loading dropoff home'}"
//   ros2 topic echo /mission_status
//
// A failed goal is retried once, then skipped. An empty mission cancels the current one.
// A new mission replaces the running one.

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "amr_nav/stations.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

class MissionExecutor : public rclcpp::Node
{
public:
  using Nav = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav>;

  MissionExecutor()
  : Node("mission_executor")
  {
    stations_ = amr_nav::load_stations(
      ament_index_cpp::get_package_share_directory("amr_nav") + "/config/stations.yaml");
    client_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    // transient_local: a late `ros2 topic echo` still sees the last status
    status_pub_ = create_publisher<std_msgs::msg::String>("mission_status", rclcpp::QoS(10).transient_local());
    mission_sub_ = create_subscription<std_msgs::msg::String>(
      "mission", 10, [this](std_msgs::msg::String::ConstSharedPtr msg) {on_mission(msg->data);});

    std::string names;
    for (const auto & kv : stations_) {names += " " + kv.first;}
    report("idle, stations:" + names);
  }

private:
  void report(const std::string & text)
  {
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
  }

  void on_mission(const std::string & text)
  {
    std::vector<std::string> names;
    try {
      names = amr_nav::parse_mission(text, stations_);
    } catch (const std::exception & e) {
      report(std::string("rejected: ") + e.what());  // running mission, if any, keeps going
      return;
    }

    ++mission_id_;  // callbacks of the previous mission see a stale id and do nothing
    if (names.empty()) {
      if (goal_) {client_->async_cancel_goal(goal_);}
      goal_.reset();
      queue_.clear();
      report("cancelled");
      return;
    }
    // Replacing: no cancel here. Nav2 pre-empts the old goal itself; a late cancel would hit the new goal.
    if (!queue_.empty()) {report("replaced");}
    goal_.reset();
    queue_.clear();
    if (!client_->action_server_is_ready()) {
      report("rejected: Nav2 navigate_to_pose is not up yet");
      return;
    }
    queue_ = names;
    index_ = 0;
    reached_ = 0;
    retried_ = false;
    send_current();
  }

  void send_current()
  {
    const auto & station = stations_.at(queue_[index_]);
    Nav::Goal goal;
    goal.pose.header.frame_id = "map";
    // stamp left at 0 = "use the latest transform", so wall/sim clock mismatch cannot break TF lookups
    goal.pose.pose.position.x = station.x;
    goal.pose.pose.position.y = station.y;
    goal.pose.pose.orientation.z = std::sin(station.yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(station.yaw / 2.0);

    const auto id = mission_id_;
    rclcpp_action::Client<Nav>::SendGoalOptions opts;
    opts.goal_response_callback = [this, id](GoalHandle::SharedPtr handle) {
        if (id != mission_id_) {return;}
        if (!handle) {
          finish_current(false);  // Nav2 rejected the goal
        } else {
          goal_ = handle;
        }
      };
    opts.feedback_callback = [this, id](GoalHandle::SharedPtr, std::shared_ptr<const Nav::Feedback> fb) {
        if (id == mission_id_) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "%s: %.1f m left",
            queue_[index_].c_str(), fb->distance_remaining);
        }
      };
    opts.result_callback = [this, id](const GoalHandle::WrappedResult & result) {
        if (id != mission_id_) {return;}
        goal_.reset();
        finish_current(result.code == rclcpp_action::ResultCode::SUCCEEDED);
      };

    started_ = now();
    client_->async_send_goal(goal, opts);
  }

  void finish_current(bool ok)
  {
    const std::string tag = std::to_string(index_ + 1) + "/" + std::to_string(queue_.size()) + " " + queue_[index_];
    const double secs = (now() - started_).seconds();
    if (!ok && !retried_) {
      retried_ = true;
      report(tag + ": failed after " + fixed1(secs) + " s, retrying once");
      send_current();
      return;
    }
    if (ok) {++reached_;}
    report(tag + (ok ? ": reached in " + fixed1(secs) + " s" : ": FAILED twice, skipped"));
    retried_ = false;
    if (++index_ < queue_.size()) {
      send_current();
    } else {
      report("done: " + std::to_string(reached_) + "/" + std::to_string(queue_.size()) + " reached");
      queue_.clear();
    }
  }

  static std::string fixed1(double v)
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return buf;
  }

  amr_nav::Stations stations_;
  rclcpp_action::Client<Nav>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_sub_;
  GoalHandle::SharedPtr goal_;
  std::vector<std::string> queue_;
  size_t index_ = 0;
  size_t reached_ = 0;
  bool retried_ = false;
  unsigned mission_id_ = 0;
  rclcpp::Time started_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionExecutor>());
  rclcpp::shutdown();
  return 0;
}
