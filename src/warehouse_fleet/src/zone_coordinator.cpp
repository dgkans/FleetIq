// ROS adapter for fleet_core::ZoneCoordinator. All decisions live in the tested library.
#include <chrono>
#include <memory>

#include "fleet_core/zone_coordinator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "warehouse_msgs/msg/fleet_event.hpp"
#include "warehouse_msgs/msg/heartbeat.hpp"
#include "warehouse_msgs/msg/zone_state.hpp"
#include "warehouse_msgs/srv/zone_command.hpp"

using warehouse_msgs::msg::FleetEvent;
using warehouse_msgs::msg::Heartbeat;
using warehouse_msgs::msg::ZoneState;
using warehouse_msgs::srv::ZoneCommand;

class CoordinatorNode : public rclcpp::Node {
 public:
  CoordinatorNode() : Node("zone_coordinator") {
    robots_ = declare_parameter<std::vector<std::string>>("robots");
    config_.heartbeat_timeout = declare_parameter("heartbeat_timeout", 1.0);
    config_.entry_timeout = declare_parameter("entry_timeout", 45.0);
    config_.traverse_timeout = declare_parameter("traverse_timeout", 60.0);
    // Host uptime in ms, shifted: every restart begins above all generations used before it. Not the
    // wall clock, which can be stepped backwards. Agents must not outlive a reboot of this host.
    config_.first_generation = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count()) << 20;
    state_pub_ = create_publisher<ZoneState>("/zone/state", rclcpp::QoS(1).reliable());
    event_pub_ = create_publisher<FleetEvent>("/fleet/events",
                                              rclcpp::QoS(200).reliable().transient_local());
    heartbeat_sub_ = create_subscription<Heartbeat>(
        "/fleet/heartbeats", rclcpp::QoS(20).reliable(), [this](const Heartbeat& m) {
          if (!core_) return;
          const auto occupancy = m.occupancy == Heartbeat::OUTSIDE  ? fleet_core::Occupancy::kOutside
                                 : m.occupancy == Heartbeat::INSIDE ? fleet_core::Occupancy::kInside
                                                                    : fleet_core::Occupancy::kUncertain;
          core_->heartbeat(m.robot, occupancy, rclcpp::Time(m.stamp).seconds(), now().seconds());
          step();
        });
    service_ = create_service<ZoneCommand>(
        "/zone/command", [this](const std::shared_ptr<ZoneCommand::Request> in,
                                std::shared_ptr<ZoneCommand::Response> out) {
          out->reply = ZoneCommand::Response::REJECTED;
          if (!core_) return;
          const double t = now().seconds();
          fleet_core::Reply reply = fleet_core::Reply::kRejected;
          if (in->command == ZoneCommand::Request::REQUEST)
            reply = core_->request(in->robot, in->request_id, t);
          else if (in->command == ZoneCommand::Request::RELEASE)
            reply = core_->release(in->robot, in->request_id, in->generation, t);
          else if (in->command == ZoneCommand::Request::CANCEL)
            reply = core_->cancel(in->robot, in->request_id, t);
          out->reply = static_cast<std::uint8_t>(reply);
          step();
        });
    timer_ = create_timer(std::chrono::milliseconds(100), [this] {
      if (!core_) {
        if (now().nanoseconds() == 0) return;  // wait for /clock before starting the epoch
        core_ = std::make_unique<fleet_core::ZoneCoordinator>(robots_, config_, now().seconds());
      }
      step();
      publishState();
    });
  }

 private:
  void step() {
    core_->tick(now().seconds());
    const auto& events = core_->events();
    if (published_ == events.size()) return;
    for (; published_ < events.size(); ++published_) {
      const auto& e = events[published_];
      FleetEvent m;
      m.stamp = rclcpp::Time(static_cast<std::int64_t>(e.time * 1e9));
      m.source = "zone";
      m.type = e.type;
      m.robot = e.robot;
      m.id = e.request_id;
      m.generation = e.generation;
      m.detail = e.detail;
      event_pub_->publish(m);
      RCLCPP_INFO(get_logger(), "%s %s %s %s", e.type.c_str(), e.robot.c_str(),
                  e.request_id.c_str(), e.detail.c_str());
    }
    publishState();
  }

  void publishState() {
    ZoneState m;
    m.stamp = now();
    m.holder = core_->holder();
    m.request_id = core_->holderRequest();
    m.generation = core_->generation();
    m.blocked = core_->blocked();
    m.block_reason = core_->blockReason();
    m.queue = core_->queue();
    m.robots = robots_;
    for (const auto& r : robots_) m.phases.push_back(toString(core_->phase(r)));
    state_pub_->publish(m);
  }

  std::vector<std::string> robots_;
  fleet_core::ZoneConfig config_;
  std::unique_ptr<fleet_core::ZoneCoordinator> core_;
  std::size_t published_ = 0;
  rclcpp::Publisher<ZoneState>::SharedPtr state_pub_;
  rclcpp::Publisher<FleetEvent>::SharedPtr event_pub_;
  rclcpp::Subscription<Heartbeat>::SharedPtr heartbeat_sub_;
  rclcpp::Service<ZoneCommand>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CoordinatorNode>());
  rclcpp::shutdown();
}
