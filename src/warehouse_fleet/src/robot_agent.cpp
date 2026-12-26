// One robot's supervisor: publishes occupancy evidence, executes jobs through Nav2, and holds the
// robot outside the aisle unless a current grant says otherwise.
//
// mode "guarded" and "baseline" drive the same waypoints; baseline only skips the reservation.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>

#include "fleet_core/schedule.hpp"
#include "fleet_core/zone_geometry.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "warehouse_msgs/msg/fleet_event.hpp"
#include "warehouse_msgs/msg/heartbeat.hpp"
#include "warehouse_msgs/msg/zone_state.hpp"
#include "warehouse_msgs/srv/assign_job.hpp"
#include "warehouse_msgs/srv/execute_leg.hpp"
#include "warehouse_msgs/srv/zone_command.hpp"

using namespace std::chrono_literals;
using fleet_core::Occupancy;
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using warehouse_msgs::msg::FleetEvent;
using warehouse_msgs::msg::Heartbeat;
using warehouse_msgs::msg::ZoneState;
using fleet_core::LegState;
using warehouse_msgs::srv::AssignJob;
using warehouse_msgs::srv::ExecuteLeg;
using warehouse_msgs::srv::ZoneCommand;

class RobotAgent : public rclcpp::Node {
 public:
  RobotAgent() : Node("agent"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    robot_ = declare_parameter<std::string>("robot");
    guarded_ = declare_parameter<std::string>("mode") == "guarded";
    clearance_ = declare_parameter("clearance", 0.10);
    max_sigma_ = declare_parameter("max_position_sigma", 0.12);
    hold_west_ = declare_parameter<std::string>("hold_west", "west_hold");
    hold_east_ = declare_parameter<std::string>("hold_east", "east_hold");
    nav_attempts_ = static_cast<int>(declare_parameter("nav_attempts", 2));
    const auto names = declare_parameter<std::vector<std::string>>("pose_names");
    const auto values = declare_parameter<std::vector<double>>("pose_values");
    if (values.size() != 3 * names.size()) throw std::runtime_error("pose_values size");
    for (std::size_t i = 0; i < names.size(); ++i)
      poses_[names[i]] = {values[3 * i], values[3 * i + 1], values[3 * i + 2]};
    const auto zone = declare_parameter<std::vector<double>>("zone", std::vector<double>{});
    has_zone_ = zone.size() == 4;
    if (has_zone_) zone_ = {zone[0], zone[1], zone[2], zone[3]};
    const double l = declare_parameter("length", 0.50) / 2, w = declare_parameter("width", 0.46) / 2;
    footprint_ = {{l, w}, {-l, w}, {-l, -w}, {l, -w}};

    events_ = create_publisher<FleetEvent>("/fleet/events",
                                           rclcpp::QoS(200).reliable().transient_local());
    heartbeats_ = create_publisher<Heartbeat>("/fleet/heartbeats", rclcpp::QoS(20).reliable());
    amcl_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "amcl_pose", rclcpp::QoS(1).reliable().transient_local(),
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped& m) {
          const auto& c = m.pose.covariance;
          const double mean = (c[0] + c[7]) / 2, diff = (c[0] - c[7]) / 2;
          sigma_ = std::sqrt(std::max(0.0, mean + std::hypot(diff, c[1])));  // largest axis
        });
    zone_state_sub_ = create_subscription<ZoneState>(
        "/zone/state", rclcpp::QoS(1).reliable(), [this](const ZoneState& m) { zone_state_ = m; });
    zone_client_ = create_client<ZoneCommand>("/zone/command");
    navigate_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    relocalize_ = create_client<std_srvs::srv::Empty>("request_nomotion_update");
    assign_ = create_service<AssignJob>(
        "assign_job", [this](const std::shared_ptr<AssignJob::Request> in,
                             std::shared_ptr<AssignJob::Response> out) { accept(*in, *out); });
    leg_service_ = create_service<ExecuteLeg>(
        "execute_leg", [this](const std::shared_ptr<ExecuteLeg::Request> in,
                              std::shared_ptr<ExecuteLeg::Response> out) {
          out->state = static_cast<std::uint8_t>(onLeg(*in));
          out->gate_version = gate_.version();
        });
    timer_ = create_timer(50ms, [this] { tick(); });
  }

  /// Best effort: stop the robot when this supervisor goes away.
  void cancelNavigation() {
    if (goal_) navigate_->async_cancel_goal(goal_);
  }

 private:
  enum class Kind { kNavigate, kAcquire, kTraverse, kRelease, kReport, kWithdraw, kLegEnd };
  struct Step {
    Kind kind;
    std::string target;  // pose name, or event type for kReport
  };
  static constexpr const char* kLegPose = "leg target";
  enum class Nav { kNone, kSending, kActive, kSucceeded, kFailed };

  static bool west(double x) { return x < 0.0; }

  void event(const std::string& type, const std::string& detail = {}) {
    FleetEvent m;
    m.stamp = now();
    m.source = "agent";
    m.type = type;
    m.robot = robot_;
    m.id = job_;
    m.generation = grant_;
    m.detail = detail;
    events_->publish(m);
    RCLCPP_INFO(get_logger(), "%s %s %s", job_.c_str(), type.c_str(), detail.c_str());
  }

  void plan(const std::string& station, bool& on_west) {
    const bool goal_west = west(poses_.at(station).x);
    if (has_zone_ && goal_west != on_west) {
      const std::string near = on_west ? "west" : "east", far = on_west ? "east" : "west";
      steps_.push_back({Kind::kNavigate, on_west ? hold_west_ : hold_east_});
      steps_.push_back({Kind::kAcquire, ""});
      steps_.push_back({Kind::kNavigate, near + "_gate"});
      steps_.push_back({Kind::kTraverse, far + "_exit"});
      steps_.push_back({Kind::kRelease, ""});
      on_west = goal_west;
    }
    steps_.push_back({Kind::kNavigate, station});
  }

  /// Give back an uncollected job. The robot stops, returns any reservation and then confirms.
  void giveBack(const std::string& id, AssignJob::Response& out) {
    if (id == cancelled_job_) { out.accepted = true; out.reason = "already returned"; return; }
    if (id != job_) { out.reason = "not my job"; return; }
    const Kind kind = steps_.empty() ? Kind::kReport : steps_.front().kind;
    if (collected_) { out.reason = "load is on board"; return; }
    if (inside_ || kind == Kind::kRelease || !pose_valid_ || (has_zone_ && touchesZone(clearance_))) {
      out.reason = "in or near the aisle";
      return;
    }
    stopNavigation();
    steps_.clear();
    if (!request_.empty()) {
      released_ = false;
      steps_.push_back({Kind::kWithdraw, ""});
    }
    steps_.push_back({Kind::kReport, "cancelled"});
    cancelled_job_ = id;
    out.accepted = true;
  }

  void accept(const AssignJob::Request& in, AssignJob::Response& out) {
    if (in.cancel) return giveBack(in.job_id, out);
    if (in.job_id == job_ || in.job_id == last_job_) {
      out.accepted = true;  // idempotent retry
      out.reason = "already known";
      return;
    }
    if (!job_.empty()) { out.reason = "busy"; return; }
    if (out_of_service_) { out.reason = "out of service"; return; }
    if (!poses_.count(in.pickup) || !poses_.count(in.dropoff)) { out.reason = "unknown station"; return; }
    if (!pose_valid_) { out.reason = "not localized"; return; }
    job_ = in.job_id;
    collected_ = false;
    bool on_west = west(pose_.x);
    steps_.clear();
    plan(in.pickup, on_west);
    steps_.push_back({Kind::kReport, "picked_up"});
    plan(in.dropoff, on_west);
    steps_.push_back({Kind::kReport, "completed"});
    out.accepted = true;
    event("accepted", in.pickup + "->" + in.dropoff);
  }

  /// Schedule interface: legs arrive one at a time and are admitted by fleet_core::LegGate.
  LegState onLeg(const ExecuteLeg::Request& in) {
    if (in.hold) {
      const LegState state = gate_.hold(in.version, in.seq);
      if (state == LegState::kRunning) withdrawCrossing();
      return gate_.seq() == in.seq ? gate_.state() : state;
    }
    if (in.seq != gate_.seq() && !job_.empty()) return LegState::kRejected;  // still finishing
    if (out_of_service_) return LegState::kFailed;
    if (!poses_.count(in.origin) || !poses_.count(in.target)) return LegState::kRejected;
    const auto admission = gate_.execute(in.version, in.seq);
    if (admission.state == LegState::kRejected) event("stale_leg", legName(in.version, in.seq));
    if (!admission.fresh) return admission.state;
    job_ = legName(in.version, in.seq);
    leg_origin_ = in.origin;
    steps_.clear();
    // Arrive facing the direction of travel; a station's own heading only matters for jobs.
    const auto from = poses_.at(in.origin);
    auto goal = poses_.at(in.target);
    goal.yaw = in.origin == in.target ? pose_.yaw : std::atan2(goal.y - from.y, goal.x - from.x);
    poses_[kLegPose] = goal;
    if (in.cross) {
      steps_.push_back({Kind::kAcquire, ""});
      steps_.push_back({Kind::kTraverse, kLegPose});
      steps_.push_back({Kind::kRelease, ""});
    } else {
      steps_.push_back({Kind::kNavigate, kLegPose});
    }
    steps_.push_back({Kind::kLegEnd, "done"});
    event("leg_accepted", in.origin + "->" + in.target + (in.cross ? " crossing" : ""));
    return admission.state;
  }

  static std::string legName(std::uint64_t version, std::uint64_t seq) {
    return "v" + std::to_string(version) + "/" + std::to_string(seq);
  }

  /// Give up a crossing that has not entered yet. A plain move simply finishes its leg.
  void withdrawCrossing() {
    if (steps_.empty() || inside_) return;
    const Kind kind = steps_.front().kind;
    if (kind != Kind::kAcquire && kind != Kind::kTraverse) return;
    if (kind == Kind::kTraverse && (!pose_valid_ || touchesZone(clearance_))) return;  // entering
    const bool left = nav_ != Nav::kNone;
    stopNavigation();
    steps_.clear();
    if (!request_.empty()) steps_.push_back({Kind::kWithdraw, ""});
    if (left) steps_.push_back({Kind::kNavigate, leg_origin_});  // back to the confirmed vertex
    steps_.push_back({Kind::kLegEnd, "held"});
    event("crossing_withdrawn", leg_origin_);
  }

  void updatePose() {
    try {
      const auto t = tf_buffer_.lookupTransform("map", robot_ + "/base_link", tf2::TimePointZero);
      const auto& q = t.transform.rotation;
      pose_ = {t.transform.translation.x, t.transform.translation.y,
               std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
      pose_stamp_ = t.header.stamp;
      pose_valid_ = (now() - rclcpp::Time(pose_stamp_, get_clock()->get_clock_type())).seconds() < 1.0;
    } catch (const tf2::TransformException& e) {
      pose_valid_ = false;  // the heartbeat then goes stale and the coordinator fails closed
      RCLCPP_WARN_THROTTLE(get_logger(), wall_clock_, 5000, "no pose: %s", e.what());
      return;
    }
    if (!pose_valid_)
      RCLCPP_WARN_THROTTLE(get_logger(), wall_clock_, 5000, "pose is stale: stamp %.2f, now %.2f",
                           rclcpp::Time(pose_stamp_).seconds(), now().seconds());
    else if (sigma_ > max_sigma_)
      RCLCPP_WARN_THROTTLE(get_logger(), wall_clock_, 5000, "position sigma %.3f is too large", sigma_);
  }

  void publishHeartbeat() {
    if (!pose_valid_) return;
    Heartbeat m;
    m.stamp = pose_stamp_;
    m.robot = robot_;
    m.x = pose_.x;
    m.y = pose_.y;
    m.yaw = pose_.yaw;
    m.position_sigma = sigma_;
    m.idle = job_.empty() && !out_of_service_;
    const Occupancy o = has_zone_ ? classifyOccupancy(pose_, footprint_, zone_, clearance_, sigma_,
                                                      max_sigma_)
                                  : Occupancy::kOutside;
    m.occupancy = o == Occupancy::kOutside  ? Heartbeat::OUTSIDE
                  : o == Occupancy::kInside ? Heartbeat::INSIDE
                                            : Heartbeat::UNCERTAIN;
    heartbeats_->publish(m);
    refreshParkedEstimate(sigma_ > max_sigma_ || o == Occupancy::kUncertain);
  }

  /// AMCL only updates while the robot moves. A robot that parks with a poor estimate would stay
  /// uncertain, and so block the aisle, for ever. Ask for single scan updates until it is good
  /// enough. The uncertainty limit itself is never relaxed.
  void refreshParkedEstimate(bool uncertain) {
    if (!uncertain || nav_ != Nav::kNone || out_of_service_) {
      refreshing_ = false;
      return;
    }
    if ((now() - last_refresh_).seconds() < 1.0 || !relocalize_->service_is_ready()) return;
    last_refresh_ = now();
    if (!refreshing_) event("localization_refresh", "sigma " + std::to_string(sigma_));
    refreshing_ = true;
    relocalize_->prune_pending_requests();
    relocalize_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  }

  /// Body plus a fixed braking margin, independent of the covariance.
  bool touchesZone(double margin) const {
    return classifyOccupancy(pose_, footprint_, zone_, margin, 0.0, 1.0) != Occupancy::kOutside;
  }

  bool grantCurrent() const {
    return grant_ != 0 && zone_state_.holder == robot_ && zone_state_.generation == grant_ &&
           zone_state_.request_id == request_ && !zone_state_.blocked &&
           (now() - rclcpp::Time(zone_state_.stamp, get_clock()->get_clock_type())).seconds() < 0.5;
  }

  void command(std::uint8_t type) {
    // Retried once per second; the coordinator treats repeats of one request id as the same request.
    if ((now() - last_command_).seconds() < 1.0 || !zone_client_->service_is_ready()) return;
    last_command_ = now();
    auto request = std::make_shared<ZoneCommand::Request>();
    request->command = type;
    request->robot = robot_;
    request->request_id = request_;
    request->generation = grant_;
    zone_client_->prune_pending_requests();
    zone_client_->async_send_request(
        request, [this, type, id = request_](rclcpp::Client<ZoneCommand>::SharedFuture f) {
          if (id == request_ && type == ZoneCommand::Request::CANCEL) released_ = true;
          if (id != request_ || type != ZoneCommand::Request::RELEASE) return;
          // A release is only sent from outside the zone. A rejection means that the coordinator no
          // longer knows this grant (it restarted), so there is nothing left to give back.
          const auto reply = f.get()->reply;
          if (reply == ZoneCommand::Response::REJECTED) event("release_rejected", "grant unknown");
          if (reply == ZoneCommand::Response::ACCEPTED || reply == ZoneCommand::Response::REJECTED)
            released_ = true;
        });
  }

  void send(const std::string& target) {
    if (now() < next_send_ || !navigate_->action_server_is_ready()) return;
    Navigate::Goal goal;
    const auto& p = poses_.at(target);
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = p.x;
    goal.pose.pose.position.y = p.y;
    goal.pose.pose.orientation.z = std::sin(p.yaw / 2);
    goal.pose.pose.orientation.w = std::cos(p.yaw / 2);
    nav_ = Nav::kSending;
    const auto serial = ++nav_serial_;
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this, serial](GoalHandle::SharedPtr handle) {
      if (serial != nav_serial_) {  // superseded while in flight
        if (handle) navigate_->async_cancel_goal(handle);
        return;
      }
      goal_ = handle;
      if (handle) {
        nav_ = Nav::kActive;
        rejections_ = 0;
      } else if (++rejections_ <= 30) {
        nav_ = Nav::kNone;  // Nav2 is still activating: nothing moved, so this is not an attempt
        next_send_ = now() + rclcpp::Duration(1, 0);
      } else {
        nav_ = Nav::kFailed;
      }
    };
    options.result_callback = [this, serial](const GoalHandle::WrappedResult& r) {
      if (serial != nav_serial_) return;
      goal_.reset();
      nav_ = r.code == rclcpp_action::ResultCode::SUCCEEDED ? Nav::kSucceeded : Nav::kFailed;
      nav_error_ = r.result ? r.result->error_code : 0;
    };
    navigate_->async_send_goal(goal, options);
    event("nav_goal", target);
  }

  void stopNavigation() {
    if (goal_) navigate_->async_cancel_goal(goal_);
    goal_.reset();
    ++nav_serial_;
    nav_ = Nav::kNone;
  }

  /// Returns true when the robot has arrived. Bounded retries, then the job fails.
  bool navigate(const std::string& target) {
    if (nav_ == Nav::kNone) send(target);
    if (nav_ == Nav::kSucceeded) {
      nav_ = Nav::kNone;
      attempts_ = 0;
      return true;
    }
    if (nav_ == Nav::kFailed) {
      nav_ = Nav::kNone;
      if (++attempts_ >= nav_attempts_) {
        fail("navigation to " + target + " failed, code " + std::to_string(nav_error_));
      } else {
        event("nav_retry", target + " code " + std::to_string(nav_error_));
      }
    }
    return false;
  }

  void fail(const std::string& reason) {
    stopNavigation();
    event("failed", reason);
    // A held grant is kept: this robot may be standing in the aisle, so the zone must stay closed.
    // An operator has to recover the robot before it can take new work.
    out_of_service_ = true;
    gate_.update(LegState::kFailed);
    last_job_ = job_;
    job_.clear();
    steps_.clear();
    attempts_ = 0;
  }

  void tick() {
    updatePose();
    publishHeartbeat();
    if (steps_.empty()) return;
    // Guard: any motion that brings the body near the zone without a current grant is stopped.
    const bool traversing = steps_.front().kind == Kind::kTraverse;
    if (has_zone_ && guarded_ && nav_ == Nav::kActive && !inside_) {
      const bool near = !pose_valid_ || touchesZone(clearance_);
      if (near && !(traversing && grantCurrent())) {
        stopNavigation();
        event("guard_stop", "no current grant near the zone");
        return;
      }
    }
    if (has_zone_ && traversing && pose_valid_ && touchesZone(0.0)) {
      if (!inside_ && gate_.state() == LegState::kRunning) gate_.update(LegState::kInside);
      inside_ = true;
    }

    const Step step = steps_.front();
    bool done = false;
    switch (step.kind) {
      case Kind::kNavigate:
        done = navigate(step.target);
        break;
      case Kind::kAcquire:
        if (!guarded_) { done = true; break; }
        if (request_.empty()) {
          request_ = job_ + "/" + robot_ + "/" + std::to_string(++request_serial_);
          grant_ = 0;
          released_ = false;
          event("waiting", request_);
        }
        if (zone_state_.holder == robot_ && zone_state_.request_id == request_) {
          grant_ = zone_state_.generation;
          grant_time_ = rclcpp::Time(zone_state_.stamp);
          event("grant_received", request_);
          done = true;
        } else {
          command(ZoneCommand::Request::REQUEST);
        }
        break;
      case Kind::kTraverse:
        // Do not even start without a live grant. Once inside, always drive on to clear the aisle.
        if (guarded_ && !inside_ && nav_ == Nav::kNone && !grantCurrent()) {
          if (zone_state_.generation != grant_ && rclcpp::Time(zone_state_.stamp) > grant_time_) {
            event("grant_void", "asking again");  // e.g. the coordinator restarted
            request_.clear();
            grant_ = 0;
            steps_.push_front({Kind::kAcquire, ""});
          }
          break;
        }
        done = navigate(step.target);
        if (done) inside_ = false;
        break;
      case Kind::kRelease:
        if (!guarded_) { done = true; break; }
        if (released_) {
          event("released", request_);
          request_.clear();
          grant_ = 0;
          done = true;
        } else if (pose_valid_ && !touchesZone(clearance_)) {
          command(ZoneCommand::Request::RELEASE);
        }
        break;
      case Kind::kWithdraw:
        if (released_) {
          request_.clear();
          grant_ = 0;
          done = true;
        } else {
          command(ZoneCommand::Request::CANCEL);
        }
        break;
      case Kind::kLegEnd:
        gate_.update(step.target == "done" ? LegState::kDone : LegState::kHeld);
        event("leg_" + step.target);
        done = true;
        break;
      case Kind::kReport:
        event(step.target);
        if (step.target == "picked_up") collected_ = true;
        done = true;
        break;
    }
    if (!done || steps_.empty()) return;
    steps_.pop_front();
    if (steps_.empty()) {
      last_job_ = job_;
      job_.clear();
    }
  }

  fleet_core::LegGate gate_;
  std::string robot_, job_, last_job_, request_, leg_origin_, cancelled_job_, hold_west_, hold_east_;
  bool guarded_ = true, has_zone_ = false, pose_valid_ = false, inside_ = false, released_ = false;
  bool refreshing_ = false;
  bool out_of_service_ = false, collected_ = false;
  double clearance_ = 0.1, max_sigma_ = 0.12, sigma_ = 1.0;
  int nav_attempts_ = 2, attempts_ = 0, rejections_ = 0, request_serial_ = 0;
  std::uint64_t grant_ = 0, nav_serial_ = 0;
  std::uint16_t nav_error_ = 0;
  std::map<std::string, fleet_core::Pose> poses_;
  fleet_core::ZoneRect zone_;
  std::vector<fleet_core::Point> footprint_;
  fleet_core::Pose pose_;
  builtin_interfaces::msg::Time pose_stamp_;
  std::deque<Step> steps_;
  Nav nav_ = Nav::kNone;
  GoalHandle::SharedPtr goal_;
  ZoneState zone_state_;
  rclcpp::Time last_command_{0, 0, RCL_ROS_TIME}, last_refresh_{0, 0, RCL_ROS_TIME}, next_send_{0, 0, RCL_ROS_TIME},
      grant_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Clock wall_clock_{RCL_STEADY_TIME};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<FleetEvent>::SharedPtr events_;
  rclcpp::Publisher<Heartbeat>::SharedPtr heartbeats_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_;
  rclcpp::Subscription<ZoneState>::SharedPtr zone_state_sub_;
  rclcpp::Client<ZoneCommand>::SharedPtr zone_client_;
  rclcpp_action::Client<Navigate>::SharedPtr navigate_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr relocalize_;
  rclcpp::Service<AssignJob>::SharedPtr assign_;
  rclcpp::Service<ExecuteLeg>::SharedPtr leg_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RobotAgent>();
  auto context = rclcpp::contexts::get_global_default_context();
  // Weak: the context outlives the node, and a strong reference would destroy it too late.
  context->add_pre_shutdown_callback([weak = std::weak_ptr<RobotAgent>(node)] {
    if (auto agent = weak.lock()) agent->cancelNavigation();
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
